#include "can.h"
#include "cfg.h"
#include "logbuf.h"
#include "ble_key.h"        /* bleSubmit */
#include "byd_frame.h"      /* BYD_CMD_UNLOCK */
#include "hid_phone.h"      /* hidConnected */
#include "authwin.h"        /* 指示灯反馈（不接电脑也能看出触发） */

#include <driver/twai.h>
#include <Preferences.h>

/* ══════════════════════════════════════════════════════════════════════
 * 门把手微动开关 → 解锁（规格：只监听 0x299，标准帧，DLC=8）
 * ──────────────────────────────────────────────────────────────────────
 *   byte2(data[1]) bit6 0x40 = 主驾微动按下
 *   byte2(data[1]) bit7 0x80 = 副驾微动按下
 *   byte8(data[7]) bit1 0x02 = 汇总确认（松开瞬间立刻清零）
 *   byte4(data[3]) == 0x04   = 健全性参考，不硬性拒绝
 *
 * 规则：上升沿 + 距上次触发 >500ms，且必须同时满足汇总位。
 *      byte2 的位在松开后还会保持约 1 秒，所以**绝对不能用电平触发**。
 * ══════════════════════════════════════════════════════════════════════ */
#define DOOR_CAN_ID        0x299u
#define LOCK_CAN_ID        0x407u   /* 门锁状态帧：data[0] 高半字节 A=已锁 5=已解锁 */
#define DOOR_DEBOUNCE_MS   1500  /* ★ 必须大于 byte2 的 1 秒保持期：
                                    否则长按中途位掉一下再起来，会产生第二个上升沿
                                    → 一次按压执行两次（先车锁、我们再解）。
                                    可用 CANDEB= 调。 */
#define DOOR_BIT_MAIN      0x40
#define DOOR_BIT_PASS      0x80
#define DOOR_BIT_ANY       0x02
#define DOOR_SANITY_BYTE   0x04
#define LOCK_NIBBLE_MASK   0xF0u
#define LOCK_NIBBLE_LOCKED 0xA0u

/* ────────────────────────────────────────────────────────────────────
 * 参数
 * ──────────────────────────────────────────────────────────────────── */
#if defined(CONFIG_IDF_TARGET_ESP32S3)
/* ★ 2.2.5.17：S3 排查 CAN 无数据 —— 默认接收脚从 GPIO5 换到 GPIO6，
   接线时把 TJA1057 RXD 分压后的线从 GPIO5 挪到 GPIO6 即可。 */
#define CAN_RX_PIN_DEFAULT   6      /* S3 DevKitC-1：GPIO6 空闲，避开 SD/Flash/PSRAM/USB */
#else
#define CAN_RX_PIN_DEFAULT   5      /* SuperMini：GPIO5 空闲，别用 9(BOOT)/8(LED)/18/19(USB) */
#endif
/* ★ IDF 的 twai_driver_install 会校验 tx_io 必须是有效输出脚（即使 listen-only）。
   所以这里给一个真实存在、但**不接线**的脚；监听模式永远不会驱动它。 */
#define CAN_TX_PIN_DEFAULT   4
#define CAN_RING_N           400    /* 环形缓冲帧数：400 × 24B ≈ 9.6KB */
#define CAN_STAT_N           48     /* 统计表大小（按 ID） */
#define CAN_DRAIN_MAX        64     /* 每次 canLoop 最多搬多少帧，避免饿死蓝牙/主循环 */

struct CanFrame {
  uint32_t ms;
  uint32_t id;
  uint8_t  dlc;
  uint8_t  ext;
  uint8_t  d[8];
};

struct CanStatItem {
  uint32_t id;
  uint32_t cnt;
  uint32_t lastMs;
  uint32_t gapMs;      /* 相邻两帧间隔（最近一次） */
  uint8_t  last[8];    /* 最近一帧数据（找锁状态帧用） */
  uint8_t  base[8];    /* CANMARK 的基线 */
  bool     hasBase;
};

static CanFrame      g_ring[CAN_RING_N];
static volatile uint16_t g_head = 0;      /* 下一个写入位置 */
static volatile uint16_t g_count = 0;
static CanStatItem   g_stat[CAN_STAT_N];
static volatile uint32_t g_rxTotal = 0;
static volatile uint32_t g_rxAny = 0;     /* v1.75：任何 ID 都计数（台面调试用） */
static volatile uint32_t g_dropped = 0;   /* 驱动侧队列溢出/错误帧计数 */

/* 门把手触发状态 */
static bool     g_prevMain = false;
static bool     g_prevPass = false;
static uint32_t g_lastMainTrig = 0;
static uint32_t g_lastPassTrig = 0;
static uint32_t g_debounceMs = DOOR_DEBOUNCE_MS;

/* ── 0x407 门锁状态 ── */
static uint32_t g_lockSeen = 0;
static uint32_t g_lockLastMs = 0;
static uint32_t g_lockChanges = 0;
static bool     g_lockKnown = false;
static bool     g_locked = false;
static uint8_t  g_lockD[8];

/* ── 指令回读确认 ── */
static uint8_t  g_pendCmd = 0;         /* 0=无 1=等解锁 2=等上锁 */
static uint32_t g_pendAt = 0;
static uint32_t g_pendUntil = 0;
static uint32_t g_pendOk = 0;
static uint32_t g_pendFail = 0;
/* ── 门把手指令的补发（2026-12-12）──────────────────────────────────
   门把手发出去的那一条，3 秒内还没看到 0x407 翻转就**补发同一条**。
   · 只补一次，避免刷屏；
   · 绝不反向：解锁常常要 1~2 秒，反向补发会在车刚解锁时又把它锁上。
   为什么需要：车机链路偶发丢帧 / 门把手按下时车机刚被唤醒，
   第一帧可能被上层判定成"没执行"，补一条就过去了（plan 链里锁车早就有这个逻辑）。 */
static uint8_t  g_doorCmd = 0;         /* 0=无 1=解锁 2=上锁 */
static uint32_t g_doorSentAt = 0;
static bool     g_doorRetried = false;
static uint32_t g_doorMainCnt = 0;     /* 累计触发次数（主驾） */
static uint32_t g_doorPassCnt = 0;     /* 累计触发次数（副驾，默认关闭） */
static uint32_t g_doorSeen = 0;        /* 收到 0x299 的帧数 */
static uint32_t g_doorLastMs = 0;      /* 最近一次 0x299 的时刻 */
static uint8_t  g_doorLastD[8];        /* 最近一帧原始数据 */

/* 配置：bit0=主驾启用 bit1=副驾启用；canall=1 时不过滤（排线用） */
/* ★★★ v2.2.5.11 根因：这里原来声明成 bool —— 读 NVS 的 3 会被截成 true(1)，
   canSetDoorMask(3) 写进去也变 1，导致 `g_doorMask & 0x02` 永远为 0，
   副驾门把手整条分支永远进不去（日志永远显示 doorMask=0x01）。
   必须是 uint8_t 才能同时保住 bit0（主驾）和 bit1（副驾）。 */
static uint8_t  g_doorMask = 0x03;   /* 默认主驾+副驾都启用 */
static bool     g_allFrames = false;
/* ★ v1.83：隔离开关。CANDBG=1 时 canLoop **只数帧**，不存环形、不跑
   doorTick/lockTick/powerTick、不做 statTouch —— 用来把「我们的处理逻辑」
   和「CAN 收帧这件事本身」彻底分开。 */
static bool     g_canSkipProc = false;
/* ── 2.2.10：CAN 风暴自愈状态（原来 s_stormN/s_retryAt 是 canLoop 内 static，
   重装失败一次 s_retryAt 就归零且 g_storm 永不清 → 永久停摆；
   g_stormTries 又从不自增 → App 显示「已熔断 ×0」。统一提到文件级修复）── */
static bool     g_storm = false;        /* 风暴熔断中（重装成功后清 false） */
static uint32_t g_stormCnt = 0;         /* 连续风暴次数（健康运行 10 分钟归零） */
static uint32_t g_stormRetryAt = 0;     /* 下次重装时刻（0 = 未排程） */
static uint32_t g_stormWaitMs = 0;      /* 下次重装退避时长（失败一次翻倍，封顶 15 秒） */
static uint32_t g_stormChkMs = 0;       /* 上次检查 busErr 的时刻 */
static uint32_t g_stormBusErrPrev = 0;  /* 上次的 bus_error_count */
static uint32_t g_stormRxErrPrev = 0;   /* 上次的 rx_error_counter */
static uint32_t g_stormRxAnyPrev = 0;   /* 上次的 g_rxAny（判总线静默粘滞用） */
static uint32_t g_stormUpAt = 0;        /* 最近一次 CAN 起来的时刻 */
/* 最近一次风暴快照（写 NVS，重启/拔插后仍可查） */
static uint32_t g_stormSnapN = 0, g_stormSnapD = 0, g_stormSnapRxErr = 0,
                g_stormSnapTxErr = 0, g_stormSnapBusErr = 0,
                g_stormSnapState = 0, g_stormSnapUp = 0;
static uint32_t g_stormSnapSavedMs = 0; /* 上次写 NVS 的时刻（2.2.11 写入节流） */
static bool     g_stormSnapLoaded = false;
/* ★ v1.86：台面 ACK 模式。LISTEN_ONLY 从不回 ACK，台面上只有分析仪一个发送方时，
   它会一直「无应答 + 重传」，我们这边就是满屏位错误（真机 busErr=262232）。
   打开后 TWAI 用 NORMAL 模式 —— 只 ACK，**仍然不发任何数据帧**（固件里没有
   twai_transmit 调用）。上车前务必关回 0。 */
static bool     g_normMode = false;
static uint8_t  g_spPct = 80;    /* v1.87：500k 采样点 80（车上）/ 87（台面分析仪） */

static uint32_t g_speedKbps = 500;
static int      g_rxPin = CAN_RX_PIN_DEFAULT;
static bool     g_up = false;
static int      g_lastErr = 0;   /* 最近一次安装/启动失败的错误码（0=正常） */

static Preferences g_canPrefs;
static bool g_prefsOpen = false;

/* ── v1.73：解锁后自动上电 ──────────────────────────────────────────
   触发源（都来自用户 CAN 分析仪的实测）：
     · 0x4FE data[0]：主驾车门，(b & 0x0C) == 0x04 为开（0x88 关 / 0x84 开）
     · 0x342 data[1]：刹车深度 0~100%（data[0] 是油门）
   两条「允许启动」位（0x123 B5 bit3 / 0x242 B4 bit5）在解锁后一段时间就不动了，
   不能当触发源，只做参考。
   上电指令默认 0x03（开空调）—— 这台老车发开空调即上电。 */
#define DOOR_STATE_ID   0x4FEu
#define PEDAL_ID        0x342u

static bool     g_pwrDoorEn  = false;   /* 主驾开门上电 */
static bool     g_pwrBrakeEn = false;   /* 踩刹车上电 */
static bool     g_lockOffEn  = false;   /* 锁车后下电（发 0x08 关空调） */
/* ★ 2.2.5.15：已解锁状态按门把手微动锁车前，先发一条熄火/关空调指令。
   默认关；DK 车发 0x09 熄火，老钥匙车发 0x08 关空调（老钥匙不认 0x09）。
   发完等「动作链间隔 stepGapMs」再发锁车 —— 实测锁车后 40ms 发熄火会被车端拒。 */
/* ★ 2.2.7：微动锁车下电功能增加总开关 g_doorPreEn。
   必须先打开总开关，子开关 doorPreOff（锁车前先熄火/关空调）才允许生效。 */
static bool     g_doorPreEn    = false; /* 总开关：微动锁车下电 */
static bool     g_doorPreOffEn = false; /* 子开关：锁车前先熄火/关空调 */
static bool     g_doorPreBusy  = false; /* 预指令 job 已入队，等它完成 */
static bool     g_doorPreWait  = false; /* 预指令已完成，等间隔到点发锁车 */
static uint32_t g_doorPreJob   = 0;
static uint32_t g_doorPreAt    = 0;     /* 预指令提交/完成时刻（超时兜底用） */
static uint32_t g_doorPreLockAt = 0;    /* 到点发锁车的时刻 */
static uint8_t  g_doorPreWho   = 0;
static uint8_t  g_doorPreB0    = 0;
static uint8_t  g_pwrCmd     = 0x03;    /* 上电指令：0x03 开空调 / 0x02 启动 */
static uint8_t  g_brakePct   = 8;       /* 刹车深度阈值（%） */

static bool     g_doorOpenPrev = false;
static bool     g_brakePrev    = false;
static uint32_t g_pwrAt        = 0;     /* 上次上电时刻（冷却用） */
static uint32_t g_pwrCnt       = 0;     /* 累计触发次数 */
static uint32_t g_offAt        = 0;     /* 上次下电时刻（冷却用） */
static uint32_t g_offCnt       = 0;     /* 累计下电次数 */
static uint32_t g_doorStateSeen = 0;    /* 收到 0x4FE 的帧数 */
static uint32_t g_pedalSeen     = 0;    /* 收到 0x342 的帧数 */
static uint8_t  g_brakeLast     = 0;    /* 最近一次刹车深度 */
static uint8_t  g_doorStateLast = 0;    /* 最近一次 0x4FE b0 */

/* ── v2.05：0x36E 电源/启动状态（用户实车采样，2026-12-14）─────────────
   8 字节样本（尾两字节一直在变，不看）：
     下电 / 锁车   : 02 80 50 00 00 21 xx xx
     通电、未启动  : 02 80 00 00 00 22 xx xx   ← 上电后 2~3 秒稳定到这个
     已启动        : 02 80 00 00 A4 22 xx xx   ← 启动瞬间就变（多次验证）
   判据只用三字节：
     d[2] 阶段位：0x50 下电 / 0x00 通电
     d[4] 启动位：0x00 未启动 / 0xA4 已启动
     d[5] 电源位：0x21 下电 / 0x22 通电或已启动
   对不上任何一组 = 过渡帧 → 按「未知」处理，不参与判定。

   用途（用户要求）：
     · **发启动（开空调）前的前置条件**：`0x36E` 必须是「未通电」或「通电未启动」，
       并且稳定 PWR_IG_DWELL_MS —— **只要不是「已启动」，踩刹车就发**；
     · **启动成功的结果**：发完 PWR_OK_MS 内看到 d[4]=0xA4 就算成功（pwrOk+1）；
     · **上电后不重复触发**：一旦看到已启动（或本轮已发过并成功），
       `g_pwrDone=true`，所有触发都被忽略；直到再看到「下电」（d[5]=0x21 /
       d[2]=0x50）才复位成新的一轮。 */
#define PWR_STATE_ID    0x36Eu
#define PWR_IG_DWELL_MS 400      /* 「通电未启动」要稳定这么久才允许发启动指令 */
#define PWR_WANT_MS     30000    /* 触发后最多等这么久（等不到「通电」就放弃） */
#define PWR_OK_MS       20000    /* 发完指令后多久内看到 A4 算启动成功 */
/* ★ 2.2.12：0x36E 状态时效。原来 g_pwrState 是「最后一次看到就永久保持」：
   车下电/休眠后 0x36E 不再发、或 CAN 风暴重装漏掉下电帧，就会一直卡在
   上一次的 IG（App 显示「已上电」、H:reboot/定时重启被 pwr==1 拒绝）。
   超过这个时间没收到 0x36E（或总线太久没有任何帧 / CAN down），按未知处理。 */
#define PWR_STALE_MS    15000UL
static uint32_t g_lastRxMs     = 0;      /* 最近收到任意 CAN 帧的时刻 */

enum { PWR_ST_UNKNOWN = -1, PWR_ST_OFF = 0, PWR_ST_IG = 1, PWR_ST_RUN = 2 };

static uint32_t g_pwrStateSeen = 0;      /* 0x36E 帧数 */
static uint32_t g_pwrStateMs   = 0;      /* 最近一帧 0x36E 的时刻 */
static int8_t   g_pwrState     = PWR_ST_UNKNOWN;
static uint8_t  g_pwrD[8]      = {0};
static uint32_t g_pwrIgSince   = 0;      /* 进入「通电未启动」的时刻 */
static uint32_t g_pwrOffSince  = 0;      /* 进入「下电」的时刻 */
static bool     g_pwrWant      = false;  /* 有触发在等「通电未启动」 */
static uint32_t g_pwrWantAt    = 0;
static const char* g_pwrWhy    = "";
static bool     g_pwrDone      = false;  /* 本轮已启动，等下次下电才复位 */
static bool     g_pwrCmdPend   = false;  /* 发出去的启动指令还在等结果 */
static uint32_t g_pwrLastCmdMs = 0;
static uint32_t g_pwrOkCnt     = 0;      /* A4 确认成功次数 */
static uint32_t g_pwrFailCnt   = 0;      /* 发了但 PWR_OK_MS 内没看到 A4 */
static uint32_t g_pwrGateMiss  = 0;      /* 因为「车还没通电」而放弃的次数 */
static bool     g_pwrGate      = true;   /* 1 = 必须先看到「通电未启动」才发（默认） */

/* 2.2.9：最近一次控车/门把手/上电动作的时刻（用于定时重启的「安静 10 分钟」判定） */
static uint32_t g_lastActMs    = 0;
static void actTouch(uint32_t now) { g_lastActMs = now; }

static void prefsOpen() {
  if (!g_prefsOpen) {
    g_prefsOpen = g_canPrefs.begin("carkey", false);
  }
}

/* ── 2.2.10：风暴恢复退避 & 快照持久化 ─────────────────────────────── */
#define CAN_STORM_HEALTHY_MS 600000UL   /* 连续健康 10 分钟 → 连续风暴计数归零 */
#define CAN_STORM_BACKOFF_N  3
static uint32_t stormBackoffMs() {
  /* 绝不永久关死：2.2.11 起退避 5s/10s/15s，封顶 15 秒。
     持续故障时每 15 秒重装一次，每次风暴 20~25ms 就再次熔断，代价可忽略。 */
  static const uint32_t tbl[CAN_STORM_BACKOFF_N] = {5000UL, 10000UL, 15000UL};
  uint32_t i = (g_stormCnt > 0) ? (g_stormCnt - 1) : 0;
  if (i >= CAN_STORM_BACKOFF_N) i = CAN_STORM_BACKOFF_N - 1;
  return tbl[i];
}
static void stormSnapLoad() {
  if (g_stormSnapLoaded || !g_prefsOpen) return;
  g_stormSnapLoaded  = true;
  g_stormSnapN       = g_canPrefs.getUInt("stN", 0);
  g_stormSnapD       = g_canPrefs.getUInt("stD", 0);
  g_stormSnapRxErr   = g_canPrefs.getUInt("stRxE", 0);
  g_stormSnapTxErr   = g_canPrefs.getUInt("stTxE", 0);
  g_stormSnapBusErr  = g_canPrefs.getUInt("stBE", 0);
  g_stormSnapState   = g_canPrefs.getUInt("stSt", 0);
  g_stormSnapUp      = g_canPrefs.getUInt("stUp", 0);
}
static void stormSnapSave() {
  if (!g_prefsOpen) return;
  g_canPrefs.putUInt("stN", g_stormSnapN);
  g_canPrefs.putUInt("stD", g_stormSnapD);
  g_canPrefs.putUInt("stRxE", g_stormSnapRxErr);
  g_canPrefs.putUInt("stTxE", g_stormSnapTxErr);
  g_canPrefs.putUInt("stBE", g_stormSnapBusErr);
  g_canPrefs.putUInt("stSt", g_stormSnapState);
  g_canPrefs.putUInt("stUp", g_stormSnapUp);
}

uint32_t canSpeedKbps() { return g_speedKbps; }
uint32_t canRxCount()   { return g_rxTotal; }

bool canLockKnown() { return g_lockKnown; }
bool canLocked()    { return g_locked; }
uint32_t canLockSeen() { return g_lockSeen; }
uint32_t canLockAgeMs() {
  if (g_lockLastMs == 0) return 0;          /* 从来没收到过 */
  return (uint32_t)(millis() - g_lockLastMs);
}

/* ────────────────────────────────────────────────────────────────────
 * 速率表
 * ──────────────────────────────────────────────────────────────────── */
static bool timingFor(uint32_t kbps, twai_timing_config_t* out) {
  /* ★ v1.87：采样点可切换。台面分析仪（创芯科技）默认 16 TQ / 采样点 87.5%，
     而 ESP32 的 500K 标准配置是 20 TQ / 80% —— 每帧采错一位就会「一帧一个
     总线错误、整帧丢弃」（busErr 与发送帧数一比一）。`CANSP=87` 用 16 TQ、
     brp=10 精确对齐 87.5%，只影响 500k，默认仍是 80%（车上总线用这个）。 */
  if (kbps == 500 && g_spPct == 87) {
    out->brp = 10;            /* 80MHz / (10 × 16) = 500k */
    out->tseg_1 = 13;         /* 传播 6 + 相位1 7 → 采样点在 14/16 = 87.5% */
    out->tseg_2 = 2;
    out->sjw = 1;
    out->triple_sampling = false;
    return true;
  }
  switch (kbps) {
    case 125: *out = TWAI_TIMING_CONFIG_125KBITS(); return true;
    case 250: *out = TWAI_TIMING_CONFIG_250KBITS(); return true;
    case 500: *out = TWAI_TIMING_CONFIG_500KBITS(); return true;
    case 1000: *out = TWAI_TIMING_CONFIG_1MBITS(); return true;
    default: return false;
  }
}

static void canInstall() {
  /* ★★★ 2026-12-12（v1.92）：CAN 驱动配置**恢复成原版**。
     1.84~1.91 为了排查「收帧卡死」改过：告警关掉、中断级别 LEVEL1→LEVEL3、
     接收队列 128→32、只读模式下强拉 TX 脚。用户换回 TJA1057（5V）要对照，
     先把驱动配置放回「在车上跑了一个月都正常」的那套：
       alerts = RX_QUEUE_FULL|ERR_PASS|BUS_ERROR, intr = LEVEL1, queue = 128,
       并且**不碰 TX 脚**（原接线里 TXD 本来就不接）。
     下面 CANNORM / CANSP 两个运行期开关保留（默认只读/80%，就是原行为）。 */
  if (g_up) {
    twai_stop();
    twai_driver_uninstall();
    g_up = false;
  }
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN_DEFAULT,
                                                        (gpio_num_t)g_rxPin,
                                                        g_normMode ? TWAI_MODE_NORMAL
                                                                   : TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 128;
  g.tx_queue_len = 0;
  g.alerts_enabled = TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_ERR_PASS | TWAI_ALERT_BUS_ERROR;
  g.intr_flags = ESP_INTR_FLAG_LEVEL1;
  g.alerts_enabled = TWAI_ALERT_NONE;
  g.intr_flags = ESP_INTR_FLAG_LEVEL3;

  twai_timing_config_t t;
  if (!timingFor(g_speedKbps, &t)) {
    logf("CAN: bad speed %u", (unsigned)g_speedKbps);
    return;
  }
  /* ★ 硬件验收过滤器：默认**只放 0x299**（标准帧 11-bit）。
     canall=1 时才全放行 —— 那个开关只用于第一次接线排查（确认有帧、速率对不对）。 */
  /* ★ 硬件全放行，ID 过滤放软件里做（canLoop 里只处理 0x299/0x407）。
     原来用 SJA1000 双过滤器，实测在 C3 上 0x407 收不到 —— 不可靠，弃用。 */
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t e = twai_driver_install(&g, &t, &f);
  if (e != ESP_OK) {
    g_lastErr = (int)e;
    logf("CAN: install failed err=%d", (int)e);
    return;
  }
  e = twai_start();
  if (e != ESP_OK) {
    g_lastErr = (int)e;
    logf("CAN: start failed err=%d", (int)e);
    twai_driver_uninstall();
    return;
  }
  g_lastErr = 0;
  g_up = true;
  /* 2.2.10：任何一次成功安装都视为恢复健康 —— 清熔断态并重启风暴监测 */
  g_storm = false;
  g_stormRetryAt = 0;
  g_stormWaitMs = 0;
  g_stormUpAt = millis();
  g_stormChkMs = millis();
  g_stormBusErrPrev = 0;
  g_stormRxErrPrev = 0;
  g_stormRxAnyPrev = g_rxAny;
  logf("CAN: listen-only up, %uk, rx=GPIO%d", (unsigned)g_speedKbps, g_rxPin);
}

void canBegin() {
  g_lastActMs = millis();
  prefsOpen();
  stormSnapLoad();
  if (g_prefsOpen) {
    g_speedKbps = g_canPrefs.getUInt("canspd", 500);
    g_rxPin = (int)g_canPrefs.getChar("canrx", (int8_t)CAN_RX_PIN_DEFAULT);
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    /* 旧测试若在 NVS 里存过 canrx=5，会覆盖新默认脚；S3 上遇到 5 自动迁到 GPIO6 */
    if (g_rxPin == 5 && CAN_RX_PIN_DEFAULT != 5) {
      g_rxPin = CAN_RX_PIN_DEFAULT;
      g_canPrefs.putChar("canrx", (int8_t)g_rxPin);
      logf("CAN rx migrate 5 -> GPIO%d (S3)", g_rxPin);
    }
#endif
    g_doorMask = g_canPrefs.getUChar("candoor", 0x03);   /* 默认主驾+副驾 */
    /* ★★★ v2.2.5.12（用户要求：doorMask 只要是 1，主驾副驾微动都要起作用）：
       NVS 里遗留的 candoor=1 一律按「主驾+副驾都开」处理并改写为 3，不再依赖
       doorv 一次性标记（2.2.5.10 已把 doorv 写成 2，导致 2.2.5.11 的迁移被跳过、
       NVS 里的 candoor=1 一直留着，副驾仍被挡）。之后每次开机都会纠正，
       串口/App 看到的就是 3。2.2.5.9 实测确认副驾微动在 0x299 上就是
       b1=0x80 + b7=0x02，与主驾同构。 */
    if (g_doorMask == 0x01) {
      g_doorMask = 0x03;
      g_canPrefs.putUChar("candoor", g_doorMask);
      g_canPrefs.putUChar("doorv", 3);
      logAdd("door mask normalize 1 -> 3 (main+pass)");
    } else if (g_canPrefs.getUChar("doorv", 0) < 3) {
      g_canPrefs.putUChar("doorv", 3);
    }
    g_allFrames = g_canPrefs.getBool("canall", false);   /* 默认只放 0x299 */
    g_debounceMs = g_canPrefs.getUInt("candeb", DOOR_DEBOUNCE_MS);
    if (g_debounceMs < 50) g_debounceMs = 50;
    /* ★ v2.2.5.9：启动时把门把手配置打出来（排查副驾微动不触发时先看这行：
       mask=3 主副都开，mask=1 只开了主驾）。 */
    logf("CAN cfg doorMask=0x%02X deb=%u spd=%u", (unsigned)g_doorMask,
         (unsigned)g_debounceMs, (unsigned)g_speedKbps);
    /* v1.73：解锁后自动上电（默认都关，App 里手动开） */
    g_pwrDoorEn = g_canPrefs.getBool("pwrDoor", false);
    g_pwrBrakeEn = g_canPrefs.getBool("pwrBrake", false);
    g_lockOffEn = g_canPrefs.getBool("pwrOff", false);
    g_doorPreEn = g_canPrefs.getBool("doorPreEn", false);
    g_doorPreOffEn = g_doorPreEn && g_canPrefs.getBool("doorPreOff", false);
    if (!g_doorPreEn && g_canPrefs.getBool("doorPreOff", false)) {
      g_canPrefs.putBool("doorPreOff", false);
    }
    g_pwrCmd = g_canPrefs.getUChar("pwrCmd", 0x03);
    if (g_pwrCmd != 0x02 && g_pwrCmd != 0x03) g_pwrCmd = 0x03;
    g_brakePct = g_canPrefs.getUChar("brakePct", 8);
    if (g_brakePct < 1 || g_brakePct > 60) g_brakePct = 8;
    /* v2.05：启动前置门控（默认开）。关掉就回到「触发即发」的老行为，用来兜底。 */
    g_pwrGate = g_canPrefs.getBool("pwrGate", true);
    if (g_pwrDoorEn || g_pwrBrakeEn || g_lockOffEn) {
      logf("PWR door=%d brake=%d off=%d cmd=0x%02X pct=%u gate=%d", (int)g_pwrDoorEn,
           (int)g_pwrBrakeEn, (int)g_lockOffEn, (unsigned)g_pwrCmd, (unsigned)g_brakePct,
           (int)g_pwrGate);
    }
    if (g_doorPreEn) logf("DOOR lock pre master=1 sub=%d", (int)g_doorPreOffEn);
  }
  twai_timing_config_t probe;
  if (!timingFor(g_speedKbps, &probe)) {
    g_speedKbps = 500;      /* 配置里存了非法速率就回默认 */
  }
  canInstall();
}

bool canSetSpeed(uint32_t kbps) {
  twai_timing_config_t t;
  if (!timingFor(kbps, &t)) return false;
  if (kbps == g_speedKbps && g_up) return true;
  g_speedKbps = kbps;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putUInt("canspd", kbps);
  canInstall();
  return g_up;
}

/** 门把手触发开关：bit0 主驾、bit1 副驾（默认 0x03）。
 *  ★ v2.2.5.12：传 1 也按「主驾+副驾都开」处理（用户要求 doorMask 只要为 1 两边都生效）。 */
bool canSetDoorMask(uint8_t m) {  g_doorMask = (uint8_t)(m & 0x03);
  if (g_doorMask == 0x01) g_doorMask = 0x03;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putUChar("candoor", g_doorMask);
  logf("CAN door mask=0x%02X", g_doorMask);
  return true;
}

uint8_t canDoorMask() { return g_doorMask; }

/* v1.83：隔离开关（CANDBG=1 时只数帧、不处理） */
bool canSetSkipProc(bool on) {
  g_canSkipProc = on;
  logf("CAN skip-proc -> %d", on ? 1 : 0);
  return true;
}
bool canSkipProc() { return g_canSkipProc; }

/* v1.86：台面 ACK 模式（normal 模式，只 ACK 不发数据帧） */
bool canSetNormalMode(bool on) {
  if (g_normMode == on) return true;
  g_normMode = on;
  g_storm = false;
  g_stormCnt = 0;
  g_stormRetryAt = 0;
  g_stormWaitMs = 0;
  logf("CAN normal-mode(ack only) -> %d", on ? 1 : 0);
  canInstall();                    /* 换了模式必须重装驱动 */
  return true;
}
bool canNormalMode() { return g_normMode; }

/* v1.87：500k 采样点切换（80 默认 / 87 对齐创芯科技分析仪） */
bool canSetSamplePoint(uint8_t pct) {
  if (pct != 80 && pct != 87) return false;
  g_spPct = pct;
  logf("CAN sample-point -> %u%%", (unsigned)pct);
  canInstall();
  return true;
}
uint8_t canSamplePoint() { return g_spPct; }

/* ── v1.73：解锁后自动上电的配置 ────────────────────────────────── */
bool canSetDoorPwr(bool on) {
  g_pwrDoorEn = on;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putBool("pwrDoor", on);
  logf("PWR door -> %d", (int)on);
  return true;
}
bool canDoorPwr() { return g_pwrDoorEn; }

bool canSetBrakePwr(bool on) {
  g_pwrBrakeEn = on;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putBool("pwrBrake", on);
  logf("PWR brake -> %d", (int)on);
  return true;
}
bool canBrakePwr() { return g_pwrBrakeEn; }

bool canSetBrakePct(uint8_t pct) {
  if (pct < 1 || pct > 60) return false;
  g_brakePct = pct;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putUChar("brakePct", pct);
  return true;
}
uint8_t canBrakePct() { return g_brakePct; }

bool canSetPwrCmd(uint8_t cmd) {
  if (cmd != 0x02 && cmd != 0x03) return false;   /* 只允许「启动」和「开空调」 */
  g_pwrCmd = cmd;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putUChar("pwrCmd", cmd);
  return true;
}
uint8_t canPwrCmd() { return g_pwrCmd; }

/* ── v2.05：0x36E 电源状态只读接口 + 启动门控开关 ─────────────────── */
static const char* pwrStateName(int8_t st) {
  switch (st) {
    case PWR_ST_OFF: return "off";
    case PWR_ST_IG:  return "ig";
    case PWR_ST_RUN: return "run";
    default:         return "?";
  }
}
/* ★ 2.2.12：对外的电源状态必须「新鲜」。canTicks 会定期把过期的 g_pwrState
   清成 UNKNOWN；这里再做一层兜底（CAN down / 刚重装完时的调用方直接问）。 */
int8_t   canPwrState()  {
  if (!g_up || g_pwrState == PWR_ST_UNKNOWN || g_pwrStateMs == 0) return PWR_ST_UNKNOWN;
  uint32_t now = millis();
  if ((int32_t)(now - g_pwrStateMs) > (int32_t)PWR_STALE_MS) return PWR_ST_UNKNOWN;
  if (g_lastRxMs != 0 && (int32_t)(now - g_lastRxMs) > (int32_t)PWR_STALE_MS) return PWR_ST_UNKNOWN;
  return g_pwrState;
}
const char* canPwrStateName() { return pwrStateName(canPwrState()); }
uint32_t canPwrSeen()   { return g_pwrStateSeen; }
uint32_t canPwrAgeMs()  { return g_pwrStateMs ? (uint32_t)(millis() - g_pwrStateMs) : 0; }
bool     canPwrDone()   { return g_pwrDone; }
bool     canPwrWant()   { return g_pwrWant; }
bool canSetPwrGate(bool on) {
  g_pwrGate = on;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putBool("pwrGate", on);
  logf("PWR gate -> %d", (int)on);
  return true;
}
bool canPwrGate() { return g_pwrGate; }

/* v1.74：锁车后下电（状态翻到「已锁」时发 0x08 关空调） */
bool canSetLockOff(bool on) {
  g_lockOffEn = on;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putBool("pwrOff", on);
  logf("PWR lockOff -> %d", (int)on);
  return true;
}
bool canLockOff() { return g_lockOffEn; }
uint32_t canOffCount() { return g_offCnt; }

/* ★ 2.2.7：微动锁车下电总开关 */
bool canSetDoorPreEn(bool on) {
  g_doorPreEn = on;
  bool clearSub = !on && g_doorPreOffEn;
  if (clearSub) g_doorPreOffEn = false;
  prefsOpen();
  if (g_prefsOpen) {
    g_canPrefs.putBool("doorPreEn", on);
    if (clearSub) g_canPrefs.putBool("doorPreOff", false);
  }
  logf("DOOR lock pre master -> %d sub=%d", (int)on, (int)g_doorPreOffEn);
  return true;
}
bool canDoorPreEn() { return g_doorPreEn; }

/* ★ 2.2.5.15 / 2.2.7：微动锁车前先熄火/关空调（必须先开总开关） */
bool canSetDoorPreOff(bool on) {
  if (on && !g_doorPreEn) {
    logAdd("DOOR lock preOff rejected: master off");
    return false;
  }
  g_doorPreOffEn = on;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putBool("doorPreOff", on);
  logf("DOOR lock preOff -> %d (master=%d)", (int)on, (int)g_doorPreEn);
  return true;
}
bool canDoorPreOff() { return g_doorPreOffEn; }

/** true = 硬件过滤全放行（只用于接线排查） */
bool canSetAllFrames(bool on) {
  if (on == g_allFrames) return true;
  g_allFrames = on;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putBool("canall", on);
  canInstall();                       /* 过滤器变了要重装 */
  return g_up;
}

bool canSetRxPin(int pin) {
  if (pin < 0 || pin > 21) return false;
  if (pin == 9 || pin == 8 || pin == 18 || pin == 19) return false;  /* 保留脚 */
  if (pin == g_rxPin && g_up) return true;
  g_rxPin = pin;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putChar("canrx", (int8_t)pin);
  canInstall();
  return g_up;
}

/* ────────────────────────────────────────────────────────────────────
 * 统计
 * ──────────────────────────────────────────────────────────────────── */
static void statTouch(uint32_t id, uint32_t ms, const uint8_t* d, uint8_t dlc) {
  int freeIdx = -1;
  for (int i = 0; i < CAN_STAT_N; i++) {
    if (g_stat[i].cnt == 0) { freeIdx = i; break; }
    if (g_stat[i].id == id) {
      if (g_stat[i].lastMs != 0 && ms >= g_stat[i].lastMs) {
        g_stat[i].gapMs = ms - g_stat[i].lastMs;
      }
      g_stat[i].lastMs = ms;
      g_stat[i].cnt++;
      for (int k = 0; k < 8; k++) g_stat[i].last[k] = (k < dlc) ? d[k] : 0;
      return;
    }
  }
  if (freeIdx < 0) {
    /* 表满：淘汰最久没出现的 */
    uint32_t oldest = 0xFFFFFFFF;
    for (int i = 0; i < CAN_STAT_N; i++) {
      if (g_stat[i].lastMs < oldest) { oldest = g_stat[i].lastMs; freeIdx = i; }
    }
  }
  if (freeIdx >= 0) {
    g_stat[freeIdx].id = id;
    g_stat[freeIdx].cnt = 1;
    g_stat[freeIdx].lastMs = ms;
    g_stat[freeIdx].gapMs = 0;
    g_stat[freeIdx].hasBase = false;
    for (int k = 0; k < 8; k++) {
      g_stat[freeIdx].last[k] = (k < dlc) ? d[k] : 0;
      g_stat[freeIdx].base[k] = 0;
    }
  }
}

/* ────────────────────────────────────────────────────────────────────
 * 门把手微动开关 → 锁/解锁切换（分支 feat/door-toggle）
 * ──────────────────────────────────────────────────────────────────── */
/* ────────────────────────────────────────────────────────────────────
 * 0x407 门锁状态
 *   解锁: 55 16 04 10 ...
 *   上锁: AA 1A 04 20 ...
 *   上锁状态拉门: A9 ...（只变低两位，高半字节仍是 A）
 *   锁→解锁过渡: A5 16 04 10 ...（实测会夹一发，按"未知"跳过）
 *   → AA/A9 都算"已锁"，55 算"已解锁"，其它值不改状态
 * ──────────────────────────────────────────────────────────────────── */
/* ── 门把手：延迟决策 ────────────────────────────────────────────────
   车锁着时 0x407 往往不广播（车机休眠），手里的锁状态是"熄火前那一帧"，
   直接判会永远偏向同一个方向。所以：触发时若状态过期，先挂起，
   等下一帧 0x407 到了再决定；最多等 1500ms。 */
static bool     g_trigPend = false;
static uint8_t  g_trigWho = 0;      /* 1=主驾 2=副驾 */
static uint8_t  g_trigB0 = 0;
static uint32_t g_trigAt = 0;

static void doorSendCmd(bool wantLock, uint8_t who, uint8_t b0) {
  g_lastActMs = millis();
  bool mainDoor = (who == 1);
  uint32_t id = 0;
  bool ok = bleSubmit(wantLock ? BYD_CMD_LOCK : BYD_CMD_UNLOCK, &id);
  if (ok) {
    g_doorCmd = wantLock ? 2 : 1;
    g_doorSentAt = millis();
    g_doorRetried = false;
  }
  logf("DOOR %s -> %s job=%u ok=%d b0=%02X lk=%d known=%d",
       mainDoor ? "main" : "pass", wantLock ? "lock" : "unlock",
       (unsigned)id, ok ? 1 : 0, (unsigned)b0, (int)g_locked, (int)g_lockKnown);
  authLedPulse(wantLock ? 2 : 1);
}

static void doorDispatch(bool wantLock, uint8_t who, uint8_t b0, uint32_t now) {
  g_lastActMs = now;
  bool mainDoor = (who == 1);
#if defined(CARKEY_DOOR_TEST)
  /* ★ 测试分支 test/lock-led（2026-12-12）：门把手只**记录**，绝不下发控车帧。
     这样按下微动开关时车辆状态不会被我们改掉，才能干净地看：
       · 按下那一刻 0x407 到底来不来（lockSeen / lockAge 有没有归零）
       · 来的值是不是和车的真实状态一致（locked 对不对）
     切换版（feat/door-toggle）没有这个宏，走下面真正的切换逻辑。 */
  (void)wantLock;
  (void)now;
  logf("DOOR %s: test mode (no control), locked=%d known=%d b0=%02X",
       mainDoor ? "main" : "pass", (int)g_locked, (int)g_lockKnown, (unsigned)b0);
  return;
#endif
  /* ★★★ 2026-12-12（分支 feat/door-toggle）：门把手 = 锁/解锁**切换**。
     wantLock 由调用方按当前锁状态算好：
       已锁   → false → 发 BYD_CMD_UNLOCK
       已解锁 → true  → 发 BYD_CMD_LOCK
     这里只兜底「状态未知」（一帧有效 0x407 都没收到）：按解锁处理 ——
     人站在车外按门把手，最合理的默认是把门打开，不是把车锁上。

     旧版本这里写死 `wantLock = false;`（只解锁）+「已解锁就 no-action」提前返回，
     所以按下去永远只会解锁 —— 这就是「车外按微动开关只会解锁」的来路，
     跟 0x407 收不收得到无关。 */
  if (!g_lockKnown) wantLock = false;
  if (!hidConnected()) {
    logAdd(mainDoor ? "DOOR main: no BLE peer" : "DOOR pass: no BLE peer");
    authLedPulse(4);
    return;
  }
  /* ★ 2.2.5.15：已解锁 → 微动锁车且开了「锁车前先熄火/关空调」：
     先发预指令，canLoop 等它完成 + stepGapMs 后再发锁车。
     预指令失败/超时也照常继续发锁车，不把上锁本身卡死。 */
  if (wantLock && g_doorPreEn && g_doorPreOffEn) {
    if (g_doorPreBusy || g_doorPreWait) {
      logAdd("DOOR lock pre busy, ignore");
      return;
    }
    uint8_t pre = cfgLegacy() ? BYD_AC_OFF : BYD_STALL_VEHICLE;
    uint32_t id = 0;
    bool ok = bleSubmit(pre, &id);
    if (ok) {
      g_doorPreBusy = true;
      g_doorPreWait = false;
      g_doorPreJob = id;
      g_doorPreAt = millis();
      g_doorPreWho = who;
      g_doorPreB0 = b0;
    }
    logf("DOOR %s -> lock pre 0x%02X job=%u ok=%d gap=%ums b0=%02X lk=%d known=%d",
         mainDoor ? "main" : "pass", (unsigned)pre, (unsigned)id, ok ? 1 : 0,
         (unsigned)cfgStepGapMs(), (unsigned)b0, (int)g_locked, (int)g_lockKnown);
    if (!ok) logAdd("DOOR lock pre submit failed");
    authLedPulse(2);
    return;
  }
  doorSendCmd(wantLock, who, b0);
}

static bool lockFresh(uint32_t now) {
  return g_lockLastMs != 0 && (now - g_lockLastMs) < 1200;
}

static void lockCommit(bool locked, uint32_t now) {
  if (g_lockKnown && g_locked == locked) return;
  actTouch(now);
  bool first = !g_lockKnown;
  g_lockKnown = true;
  g_locked = locked;
  if (!first) g_lockChanges++;
  g_lockLastMs = now;
  logf("LOCK -> %s", locked ? "locked" : "unlocked");

  /* 指令回读确认 */
  if (g_pendCmd != 0) {
    bool wantUnlock = (g_pendCmd == 1);
    if ((wantUnlock && !locked) || (!wantUnlock && locked)) {
      g_pendCmd = 0;
      g_pendOk++;
      g_doorCmd = 0;            /* 已确认，不用再补发 */
      authLedPulse(3);          /* 灯码 3 下 = 车已确认执行 */
      logf("LOCK confirm %s ok", wantUnlock ? "unlock" : "lock");
    }
  }

  /* ★ v1.74：锁车后下电 —— 状态翻到「已锁」的上升沿发一条关空调（0x08）。
     这台车「开空调 = 上电」，所以关空调就是下电。
     只在真的是从解锁→上锁时发（first 表示刚收到第一帧，不触发），
     并且 8 秒冷却，避免和锁车动作链里的关空调步骤重复刷。 */
  if (!first && locked && g_lockOffEn) {
    if (g_offAt == 0 || (uint32_t)(now - g_offAt) >= 8000) {
      g_offAt = now;
      g_offCnt++;
      uint32_t oid = 0;
      bool ok = bleSubmit(BYD_AC_OFF, &oid);
      logf("PWR lock -> 0x08 job=%u ok=%d", (unsigned)oid, ok ? 1 : 0);
    }
  }
}

static void lockTick(const twai_message_t* m, uint32_t now) {
  /* ★★★ 2026-12-12 实车修：这里原来只挡了扩展帧和 DLC<8，**没挡 ID** ——
     总线上任意一条 8 字节标准帧都被当成锁状态帧：
       · g_lockSeen 乱涨（#STATE 的 seen 一会儿几万）
       · lockD 记下的是别的 ID 的报文
       · 万一某帧 data[0] 正好是 AA/A9/55，锁状态会被判错
     现象就是串口里几百条 `0x407 unknown d0=XX` 刷屏，数据却是随机值
     （那其实是不同 ID 各自最后一帧）。ID 是对的，是这里漏了过滤。 */
  if (m->extd) return;
  if (m->identifier != LOCK_CAN_ID) return;
  if (m->data_length_code < 8) return;
  g_lockSeen++;
  g_lockLastMs = now;
  for (int i = 0; i < 8; i++) g_lockD[i] = m->data[i];
  /* ★ 按实测帧值精确判定：AA=已锁、A9=已锁(车内拉门)、55=已解锁。
     其他值一律视为**未知**（不改状态），避免被无关报文带偏。 */
  uint8_t b0 = m->data[0];
  if (b0 != 0xAA && b0 != 0xA9 && b0 != 0x55) {
#if defined(CARKEY_LOCK_LED)
    /* 测试分支：把「不认识」的 0x407 也打出来（值变了才打，且最多 1 秒一次）。
       如果车上 0x407 的 data[0] 不是 AA/A9/55，这里会给出真实值。 */
    static uint8_t s_lastUnknown = 0xFF;
    static uint32_t s_lastUnknownMs = 0;
    if (b0 != s_lastUnknown && (now - s_lastUnknownMs) > 1000) {
      s_lastUnknown = b0;
      s_lastUnknownMs = now;
      logf("0x407 unknown d0=%02X raw=%02X %02X %02X %02X %02X %02X %02X %02X",
           (unsigned)b0, m->data[0], m->data[1], m->data[2], m->data[3],
           m->data[4], m->data[5], m->data[6], m->data[7]);
    }
#endif
    return;
  }
  bool locked = (b0 == 0xAA) || (b0 == 0xA9);
  lockCommit(locked, now);
  if (g_trigPend) {
    g_trigPend = false;
    doorDispatch((g_lockKnown && !g_locked), g_trigWho, g_trigB0, now);
  }
}

/** 提交一条指令后，等 0x407 回读确认（超时算失败） */
/* 注：指令挂确认已统一收到 bleSubmit→canArmConfirm，这里保留备用 */
static void pendArm(uint8_t cmd, uint32_t now) {
  g_pendCmd = cmd;
  g_pendAt = now;
  g_pendUntil = now + 10000;     /* 10 秒内没看到状态翻转就判失败（老钥匙解锁要 1~2s，留足余量） */
}

static void doorTick(const twai_message_t* m, uint32_t now) {
  if (m->extd) return;                       /* 只看标准帧 */
  if (m->identifier != DOOR_CAN_ID) return;
  if (m->data_length_code != 8) return;

  g_doorSeen++;
  g_doorLastMs = now;
  for (int i = 0; i < 8; i++) g_doorLastD[i] = m->data[i];

  /* ★ v2.2.5.9：0x299 的 data[1] / data[7] 一变就记一条原始帧 —— 排查副驾微动
     不触发用：按下任一门把手时能直接看到 pMain(0x40)/pPass(0x80)/any(0x02)
     三个位到底怎么变、当前 doorMask 是多少。只在变化时记，不刷屏。 */
  {
    static uint8_t s_l1 = 0xFF, s_l7 = 0xFF;
    uint8_t b1 = m->data[1], b7 = m->data[7];
    if (b1 != s_l1 || b7 != s_l7) {
      s_l1 = b1; s_l7 = b7;
      logf("DOOR raw b0=%02X b1=%02X b3=%02X b7=%02X main=%d pass=%d any=%d mask=0x%02X",
           (unsigned)m->data[0], (unsigned)b1, (unsigned)m->data[3], (unsigned)b7,
           (b1 & DOOR_BIT_MAIN) ? 1 : 0, (b1 & DOOR_BIT_PASS) ? 1 : 0,
           (b7 & DOOR_BIT_ANY) ? 1 : 0, (unsigned)g_doorMask);
    }
  }

  /* 忙保护：上一条控车指令还在跑（3 秒内）忽略本次触发 ——
     否则连按两下会"先锁又解"来回切。注意仍要更新边沿状态，
     不然这条按下会被当成"一直按着"，松手后再按也触发不了。 */
  if ((g_pendCmd != 0 && (now - g_pendAt) < 3000) || g_doorPreBusy || g_doorPreWait) {
    g_prevMain = (m->data[1] & DOOR_BIT_MAIN) != 0;
    g_prevPass = (m->data[1] & DOOR_BIT_PASS) != 0;
    return;
  }

  const uint8_t* d = m->data;
  bool mainPressed = (d[1] & DOOR_BIT_MAIN) != 0;
  bool passPressed = (d[1] & DOOR_BIT_PASS) != 0;
  bool anyPressed  = (d[7] & DOOR_BIT_ANY) != 0;

  /* 主驾：上升沿 + 汇总位 + 去抖 */
  if ((g_doorMask & 0x01) && mainPressed && anyPressed && !g_prevMain &&
      (g_lastMainTrig == 0 || (now - g_lastMainTrig) > g_debounceMs)) {
    g_lastMainTrig = now;
    actTouch(now);
    g_doorMainCnt++;
    /* ★ 切换语义：已锁 → 解锁；已解锁 → 上锁。
       锁状态过期时（车机休眠不发 0x407）先挂起，等新帧再决定。 */
    if (lockFresh(now)) {
      doorDispatch((g_lockKnown && !g_locked), 1, d[0], now);
    } else {
      g_trigPend = true;
      g_trigWho = 1;
      g_trigB0 = d[0];
      g_trigAt = now;
      logAdd("DOOR main: lock state stale, wait 0x407");
    }
  }

  /* 副驾：mask bit1 或旧值 0x01（按主副都开兼容）都生效 */
  if (((g_doorMask & 0x02) || g_doorMask == 0x01) && passPressed && anyPressed && !g_prevPass &&
      (g_lastPassTrig == 0 || (now - g_lastPassTrig) > g_debounceMs)) {
    g_lastPassTrig = now;
    actTouch(now);
    g_doorPassCnt++;
    if (lockFresh(now)) {
      doorDispatch((g_lockKnown && !g_locked), 2, d[0], now);
    } else {
      g_trigPend = true;
      g_trigWho = 2;
      g_trigB0 = d[0];
      g_trigAt = now;
      logAdd("DOOR pass: lock state stale, wait 0x407");
    }
  }

  /* 边沿状态必须在最后统一更新（中间任何 return 都会破坏上升沿语义） */
  g_prevMain = mainPressed;
  g_prevPass = passPressed;
}

/* ────────────────────────────────────────────────────────────────────
 * v1.73：解锁后自动上电
 * v2.05：改成「触发 → 等 0x36E 的『通电未启动』 → 发 → 等 A4 确认」
 * ──────────────────────────────────────────────────────────────────── */
static void pwrSend(const char* why, uint32_t now) {
  actTouch(now);
  g_pwrAt = now;
  g_pwrLastCmdMs = now;
  g_pwrCmdPend = true;
  g_pwrCnt++;
  uint32_t id = 0;
  bool ok = bleSubmit(g_pwrCmd, &id);
  if (!ok) g_pwrCmdPend = false;
  logf("PWR %s -> 0x%02X job=%u ok=%d st=%s", why, (unsigned)g_pwrCmd,
       (unsigned)id, ok ? 1 : 0, pwrStateName(g_pwrState));
}

/* 条件齐了才真发。返回 true = 这次调用把指令发出去了 */
static bool pwrTryFire(uint32_t now) {
  if (!g_pwrWant) return false;
  if (g_pwrDone) { g_pwrWant = false; return false; }      /* 本轮已启动过 */
  if (g_pwrGate) {
    if (g_pwrState == PWR_ST_RUN) {
      /* 车已经在跑了：不需要发，也不允许再发 */
      g_pwrWant = false;
      logAdd("PWR want drop (already run)");
      return false;
    }
    if (g_pwrState == PWR_ST_UNKNOWN) {
      /* 还没收到 0x36E / 正处于过渡帧：等（超时才放弃） */
      if ((uint32_t)(now - g_pwrWantAt) > PWR_WANT_MS) {
        g_pwrWant = false;
        g_pwrGateMiss++;
        logf("PWR want timeout state=%s", pwrStateName(g_pwrState));
      }
      return false;
    }
    /* ★★★ 2026-12-14（用户：「0x36E 要满足未通电和通电两个状态，只要不是已上电，
       踩下都要发」）：**未通电（OFF）也允许发**，不再只等「通电未启动」。
       踩刹车时车往往还是下电的，开空调本身就会把它带起来（通电 → 启动 → A4）。
       唯一不允许的是「已经在跑」，以及「状态还没收到/过渡帧」。
       两种允许的状态都要求稳定 PWR_IG_DWELL_MS，避开 50→00 的过渡帧。 */
    uint32_t since = (g_pwrState == PWR_ST_IG) ? g_pwrIgSince : g_pwrOffSince;
    if ((uint32_t)(now - since) < PWR_IG_DWELL_MS) return false;
  }
  /* 冷却 8 秒：一次开门/一脚刹车只发一条，避免连发 */
  if (g_pwrAt != 0 && (uint32_t)(now - g_pwrAt) < 8000) return false;
  g_pwrWant = false;
  pwrSend(g_pwrWhy, now);
  return true;
}

/* 门/刹车触发的统一入口：不直接发，先挂起，由 0x36E 状态决定能不能发 */
static void pwrArm(const char* why, uint32_t now) {
  /* ★★★ 2026-12-14（用户：「条件 链路在 + 已解锁 + 未上电」）：**补上「链路在」**。
     原来这里只查「锁状态已知且已解锁」，没查可信手机链路 —— 车丢在修理厂、门开着
     （已解锁）时，别人一脚刹车就能把这台车启动。现在和门把手那条保持一致：
     没有「已加密 + 可信」的手机链路就一律不发。 */
  if (!hidConnected()) {
    logf("PWR %s ignored (no phone link)", why);
    return;
  }
  if (g_pwrDone) {
    logf("PWR %s ignored (already started this cycle)", why);
    return;
  }
  if (g_pwrCmdPend) {
    logf("PWR %s ignored (cmd pending)", why);
    return;
  }
  if (g_pwrAt != 0 && (uint32_t)(now - g_pwrAt) < 8000) {
    logf("PWR %s ignored (cooldown %ums)", why, (unsigned)(now - g_pwrAt));
    return;
  }
  /* 新触发覆盖旧的挂起原因（例如先开门、后踩刹车，都算同一次上电请求） */
  actTouch(now);
  g_pwrWant = true;
  g_pwrWantAt = now;
  g_pwrWhy = why;
  logf("PWR %s armed st=%s", why, pwrStateName(g_pwrState));
  pwrTryFire(now);
}

/* 主循环每拍调一次：处理「发出去等 A4」的成功/超时，以及挂起触发的超时 */
static void pwrTick(uint32_t now) {
  if (g_pwrCmdPend) {
    if (g_pwrDone) {
      g_pwrCmdPend = false;           /* 已在 RUN 分支里记过成功 */
    } else if ((uint32_t)(now - g_pwrLastCmdMs) > PWR_OK_MS) {
      g_pwrCmdPend = false;
      g_pwrFailCnt++;
      logAdd("PWR no-start (no A4)");
    }
  }
  if (g_pwrWant) pwrTryFire(now);     /* 帧停的时候也能等到超时/补发 */
}

static void powerTick(const twai_message_t* m, uint32_t now) {
  /* ── 0x36E：电源 / 启动状态（判据见文件上方注释）────────────────── */
  if (m->identifier == PWR_STATE_ID && m->data_length_code >= 6) {
    g_pwrStateSeen++;
    g_pwrStateMs = now;
    for (int i = 0; i < 8; i++) {
      g_pwrD[i] = (i < m->data_length_code) ? m->data[i] : 0;
    }
    uint8_t d2 = m->data[2], d4 = m->data[4], d5 = m->data[5];
    int8_t st = PWR_ST_UNKNOWN;
    if (d5 == 0x21 || d2 == 0x50) {
      st = PWR_ST_OFF;
    } else if (d5 == 0x22 && d4 == 0xA4) {
      st = PWR_ST_RUN;
    } else if (d5 == 0x22 && d4 == 0x00) {
      st = PWR_ST_IG;
    }
    if (st != g_pwrState) {
      logf("PWR st %s->%s d=%02X %02X %02X",
           pwrStateName(g_pwrState), pwrStateName(st), d2, d4, d5);
      g_pwrState = st;
      if (st == PWR_ST_IG) {
        g_pwrIgSince = now;
      } else if (st == PWR_ST_OFF) {
        g_pwrOffSince = now;
        /* 下电 = 新的一轮：允许下一次触发 */
        g_pwrDone = false;
        g_pwrCmdPend = false;
        g_pwrWant = false;
      } else if (st == PWR_ST_RUN) {
        g_pwrWant = false;
        if (!g_pwrDone) {
          g_pwrDone = true;
          if (g_pwrCmdPend) {
            g_pwrCmdPend = false;
            g_pwrOkCnt++;
            logAdd("PWR ok (A4)");
          } else {
            logAdd("PWR run (A4, not by us)");
          }
        }
      }
    }
    if (g_pwrWant) pwrTryFire(now);
    return;
  }
  /* 主驾车门：0x4FE b0，(b0 & 0x0C) == 0x04 为开（0x88 关 / 0x84 开） */
  if (m->identifier == DOOR_STATE_ID && m->data_length_code >= 1) {
    g_doorStateSeen++;
    g_doorStateLast = m->data[0];
    bool open = ((m->data[0] & 0x0C) == 0x04);
    bool edge = open && !g_doorOpenPrev;
    g_doorOpenPrev = open;
    if (edge && g_pwrDoorEn) {
      if (g_lockKnown && !g_locked) {
        pwrArm("door", now);
      } else {
        logf("PWR door ignored (locked=%d known=%d)", (int)g_locked, (int)g_lockKnown);
      }
    }
    return;
  }
  /* 刹车深度：0x342 b1（b0 是油门），0~100% */
  if (m->identifier == PEDAL_ID && m->data_length_code >= 2) {
    g_pedalSeen++;
    g_brakeLast = m->data[1];
    bool pressed = (m->data[1] >= g_brakePct);
    bool edge = pressed && !g_brakePrev;
    g_brakePrev = pressed;
    /* ★ v2.2.5.12：刹车诊断（用户反馈「刹车不上电」但日志里一条 PWR brake 都没有）：
       记下每次踩刹车的深度包络（峰值）以及是否达到阈值 —— 能直接区分
       「没收到 0x342 / 深度没到阈值」和「触发了但被条件挡掉」。 */
    {
      static uint8_t s_peak = 0;      /* 本次踩下的峰值深度 */
      static bool s_armedLog = false; /* 本次踩下是否已记过「过阈值」 */
      static uint8_t s_lightPeak = 0; /* 未过阈值的轻踩峰值 */
      uint8_t bv = m->data[1];
      if (bv > s_peak) s_peak = bv;
      if (bv > s_lightPeak) s_lightPeak = bv;
      if (bv >= g_brakePct && !s_armedLog) {
        s_armedLog = true;
        s_lightPeak = 0;
        logf("PWR brake raw=%u thr=%u pressed=1", (unsigned)bv, (unsigned)g_brakePct);
      }
      if (bv == 0) {
        if (s_armedLog) {
          logf("PWR brake release peak=%u thr=%u", (unsigned)s_peak, (unsigned)g_brakePct);
          s_armedLog = false;
          s_peak = 0;
        } else if (s_lightPeak > 0) {
          logf("PWR brake light peak=%u thr=%u (<thr)", (unsigned)s_lightPeak,
               (unsigned)g_brakePct);
          s_lightPeak = 0;
          s_peak = 0;
        }
      }
    }
    if (edge && g_pwrBrakeEn) {
      logf("PWR brake edge raw=%u st=%s done=%d pend=%d", (unsigned)m->data[1],
           pwrStateName(g_pwrState), (int)g_pwrDone, (int)g_pwrCmdPend);
      if (g_lockKnown && !g_locked) {
        pwrArm("brake", now);
      } else {
        logf("PWR brake ignored (locked=%d known=%d)", (int)g_locked, (int)g_lockKnown);
      }
    }
  }
}

/* ────────────────────────────────────────────────────────────────────
 * 定时清理（2.2.10：从 canLoop 末尾抽出来，CAN down 时也必须跑）
 * 原来这些逻辑都在 `if (!g_up) return;` 之后 —— CAN 一挂，g_pendCmd /
 * g_pwrWant / g_doorPre* 的超时永远不执行 → canBusy() 恒 true →
 * App 的 H:reboot 永远被 deny busy。抽成独立函数，两条路径都调用。
 * ──────────────────────────────────────────────────────────────────── */
static void canTicks(uint32_t now) {
  /* ★ 2.2.12：0x36E 电源状态过期清理。
     车下电/休眠后 0x36E 会停发；如果下电帧正好被 CAN 风暴/重装漏掉，
     g_pwrState 会永远停在 IG（App 显示「已上电」、重启被 deny pwr）。
     CAN down、0x36E 超时、或总线整体静默超时 → 一律清回 UNKNOWN。 */
  if (g_pwrState != PWR_ST_UNKNOWN) {
    bool canDown  = !g_up;
    /* ★ 2.2.13：必须用有符号差值！canLoop 开头取的 now 比他后面 drain 里
       millis() 写进 g_pwrStateMs / g_lastRxMs 的时刻可能小 1~2ms，无符号减法
       会溢出成 ~42 亿 → 每一帧都把状态清成 unknown，再被下一帧设回来，
       日志 off↔unknown 刷屏（2.2.12 真机日志实锤）。 */
    bool pwrStale = (g_pwrStateMs == 0) ||
                    ((int32_t)(now - g_pwrStateMs) > (int32_t)PWR_STALE_MS);
    bool rxSilent = (g_lastRxMs != 0) &&
                    ((int32_t)(now - g_lastRxMs) > (int32_t)PWR_STALE_MS);
    if (canDown || pwrStale || rxSilent) {
      logf("PWR st %s->unknown (%s pwrAgo=%ums rxAgo=%ums)",
           pwrStateName(g_pwrState),
           canDown ? "can-down" : (pwrStale ? "pwr-stale" : "rx-silent"),
           (unsigned)canPwrAgeMs(),
           (unsigned)(g_lastRxMs ? (uint32_t)(millis() - g_lastRxMs) : 0));
      g_pwrState = PWR_ST_UNKNOWN;
      g_pwrWant = false;
      g_pwrCmdPend = false;
      g_pwrDone = false;
    }
  }
  /* ★ v2.05：上电状态机的定时部分（等 A4 超时 / 挂起触发超时）。
     帧停了也要跑，所以放在 drain 循环之外、每拍都过。 */
  pwrTick(now);
  /* 门把手挂起的决策：等 0x407 最多 1500ms，超时就用当前状态勉强决定。
     ★ 2026-12-12：原来 400ms 太短 —— 按下微动开关后车机被唤醒，
       0x407 往往要 0.5~1.2 秒才出来（实测 age 在锁/解锁瞬间会跳一下）。
       等不到就只能按「手里这个可能过期的状态」做决定，宁可多等。 */
  if (g_trigPend && (uint32_t)(now - g_trigAt) > 1500) {
    g_trigPend = false;
    doorDispatch((g_lockKnown && !g_locked), g_trigWho, g_trigB0, now);
  }
  /* ★ 2.2.5.15：微动锁车前的熄火/关空调预指令 → 等完成 → 等 stepGapMs → 发锁车。
     预指令没有回执/超时也照样继续锁车（上锁本身不能因为预指令丢掉）。 */
  if (g_doorPreBusy) {
    bool done = (!bleBusy() && bleLastJobId() >= g_doorPreJob);
    bool timeout = (uint32_t)(now - g_doorPreAt) > 8000;
    if (done || timeout) {
      uint8_t res = done ? bleLastResult() : 0xFF;
      g_doorPreBusy = false;
      g_doorPreWait = true;
      g_doorPreLockAt = now + cfgStepGapMs();
      logf("DOOR pre done res=%u timeout=%d -> lock in %ums",
           (unsigned)res, timeout ? 1 : 0, (unsigned)cfgStepGapMs());
    }
  } else if (g_doorPreWait && (int32_t)(now - g_doorPreLockAt) >= 0) {
    g_doorPreWait = false;
    logAdd("DOOR pre gap done -> lock");
    doorSendCmd(true, g_doorPreWho, g_doorPreB0);
  }
  /* 门把手的补发：3 秒没确认就再发**同一条**（只补一次，绝不反向）。
     放在超时判断之前 —— 超时(10s)一旦清了 g_pendCmd，这里就不该再发了。 */
  if (g_doorCmd != 0 && g_pendCmd == 0) {
    g_doorCmd = 0;                       /* 已经确认过了，收工 */
  } else if (g_doorCmd != 0 && !g_doorRetried &&
             (int32_t)(now - g_doorSentAt) > 3000) {
    /* ★ 2.2.12：必须用有符号比较。门把手是在同一轮 lockTick 里触发的，
       g_doorSentAt=millis() 可能比 canLoop 开头取的 now 大 1~2ms；
       无符号减法会溢出成 ~42 亿，3 秒补发变成「立刻再发一条」，
       日志里每次按键都是 job=30/31 连发两条，第二条常无回执。 */
    g_doorRetried = true;
    uint8_t cmd = (g_doorCmd == 2) ? BYD_CMD_LOCK : BYD_CMD_UNLOCK;
    uint32_t rid = 0;
    bool rok = bleSubmit(cmd, &rid);
    if (rok) { g_doorSentAt = now; actTouch(g_doorSentAt); }
    logf("DOOR retry %s job=%u ok=%d", (g_doorCmd == 2) ? "lock" : "unlock",
         (unsigned)rid, rok ? 1 : 0);
  }
  /* 指令回读确认超时 */
  if (g_pendCmd != 0 && (int32_t)(now - g_pendUntil) >= 0) {
    g_pendCmd = 0;
    g_pendFail++;
    logAdd("LOCK confirm timeout");
    /* 4 下 = 有状态帧但没翻转（车没执行）；5 下 = 压根没收到过 0x407 */
    authLedPulse(g_lockSeen == 0 ? 5 : 4);
  }
  /* 队列溢出告警（只清标志，不刷屏） */
  if (g_up) {
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) == ESP_OK) {
      if (alerts & TWAI_ALERT_RX_QUEUE_FULL) g_dropped++;
    }
  }
}

/* ────────────────────────────────────────────────────────────────────
 * 主循环
 * ──────────────────────────────────────────────────────────────────── */
void canLoop() {
  uint32_t now = millis();
  /* ★★★ 2026-12-14（真机 2.1.2：「CAN: down」一直不恢复）：
     现象：设备在车上插着，过一阵子 App 里 CAN 显示「已断开」、0x407/0x36E 全没有
     → 锁车确认超时、自动上电全失效，只有重启才回来。
     原因：`canBegin()` 里 `twai_start()` 失败一次就 `return`（g_up=false），
     之后**再没有人重试** —— 一次瞬时失败（上电时序 / 收发器还没准备好）就把 CAN
     永久判死。这里补一个自愈：没起来就每 5 秒重装一次，日志前 3 次 + 之后每 60 秒打一条。 */
  if (!g_up) {
    if (!g_storm) {
      static uint32_t s_retryMs = 0;
      static uint16_t s_retryN = 0;
      if (s_retryMs == 0 || (uint32_t)(now - s_retryMs) > 5000UL) {
        s_retryMs = now;
        s_retryN++;
        canBegin();                       /* 重读参数 + 重装驱动 + 重开 */
        if (s_retryN <= 3 || (s_retryN % 12) == 0) {
          logf("CAN retry #%u up=%d err=%d", (unsigned)s_retryN, (int)g_up, g_lastErr);
        }
      }
    } else if (g_stormRetryAt && (int32_t)(now - g_stormRetryAt) >= 0) {
      /* ★ 2.2.10：风暴熔断后的重装。失败不再永久停摆 —— 按退避表继续排下一次；
         成功则 canInstall() 已清 g_storm，恢复正常收帧与风暴监测。 */
      g_stormRetryAt = 0;
      canBegin();                         /* 成功会清 g_storm（见 canInstall） */
      if (g_up) {
        logf("CAN re-init ok (storm #%u)", (unsigned)g_stormCnt);
      } else {
        /* 退避翻倍，封顶 15 秒（2.2.11：原封顶 5 分钟），避免硬件真坏时刷屏/等太久 */
        g_stormWaitMs = (g_stormWaitMs >= 7500UL) ? 15000UL : (g_stormWaitMs * 2UL);
        if (g_stormWaitMs < 5000UL) g_stormWaitMs = 5000UL;
        g_stormRetryAt = now + g_stormWaitMs;
        logf("CAN re-init fail err=%d (storm #%u) retry in %ums",
             g_lastErr, (unsigned)g_stormCnt, (unsigned)g_stormWaitMs);
      }
    }
    canTicks(now);                        /* ★ 2.2.10：CAN down 也要释放挂起状态 */
    return;
  }
  twai_message_t m;
  int n = 0;
  while (n < CAN_DRAIN_MAX) {
    esp_err_t r = twai_receive(&m, 0);
    if (r != ESP_OK) break;
    n++;
    uint32_t t = millis();
    g_lastRxMs = t;
    if (g_canSkipProc) {
      /* v1.83 隔离：只数帧，别的什么都不做（连环形都不写）。 */
      g_rxAny++;
      continue;
    }
    uint16_t h = g_head;
    g_ring[h].ms = t;
    g_ring[h].id = m.identifier;
    g_ring[h].ext = m.extd ? 1 : 0;
    g_ring[h].dlc = (uint8_t)(m.data_length_code > 8 ? 8 : m.data_length_code);
    for (int i = 0; i < 8; i++) g_ring[h].d[i] = (i < g_ring[h].dlc) ? m.data[i] : 0;
    g_head = (uint16_t)((h + 1) % CAN_RING_N);
    if (g_count < CAN_RING_N) g_count++;
    bool target = (m.identifier == DOOR_CAN_ID) || (m.identifier == LOCK_CAN_ID);
    g_rxAny++;
    if (target) g_rxTotal++;
    doorTick(&m, t);
    lockTick(&m, t);
    powerTick(&m, t);
    if (g_allFrames || target) {
      statTouch(m.identifier, t, m.data, (uint8_t)(m.data_length_code > 8 ? 8 : m.data_length_code));
    }
  }
  canTicks(now);

  /* ★ 2.2.10：连续健康 10 分钟后把风暴计数归零，避免历史次数影响退避档位 */
  if (g_stormCnt && (uint32_t)(now - g_stormUpAt) >= CAN_STORM_HEALTHY_MS) {
    logf("CAN healthy %umin -> storm count %u -> 0",
         (unsigned)(CAN_STORM_HEALTHY_MS / 60000UL), (unsigned)g_stormCnt);
    g_stormCnt = 0;
    g_stormWaitMs = 0;
  }

  /* ★★★ 2026-12-14（真机 2.1.6 两次 panic 的符号表结果）：
       MEPC → twai_hal_decode_interrupt (twai_hal_iram.c:42)
       RA   → twai_intr_handler_main  (twai.c:222)
     即 **CAN 的中断里死循环**：总线错误风暴时（RX 悬空 / 收发器未上电 / 波特率不对 /
     对端没有 ACK 都会这样）ISR 连续重入，主循环被饿死，300ms 后中断看门狗直接打死芯片。
     现象就是「插着跑几秒~几十秒就重启」，按 BOOT 只是碰巧撞上。

     v1.85~1.89 本来有这个熔断，v1.92 因为「换了 TJA1057、总线应该干净」把它 #if 0 了 ——
     现在必须打开，而且要加强：
       · 每 20ms 看一眼错误计数（原来 100ms，太慢，风暴能在 300ms 内打死芯片）；
       · `bus_off` 状态也算风暴；
       · 熔断时 **stop + uninstall**（只 stop 不够，ISR 还挂在中断表上）；
       · ★ 2.2.10：阈值按实际检查间隔归一化；rxErr>96 仅在本周期确实收到帧时才判
         （避免车休眠、总线静默时 REC 粘滞在 >96 被误判）；熔断后按退避表持续重装，
         不再「连续 3 次就永久关死」；每次风暴快照持久化到 NVS。 */
  if ((uint32_t)(now - g_stormChkMs) >= 20UL) {
    uint32_t elapsed = now - g_stormChkMs;
    g_stormChkMs = now;
    uint32_t d = 0, rxE = 0, txE = 0, be = 0;
    int stateNow = -1;
    bool bad = false;
    bool rxAlive = (g_rxAny != g_stormRxAnyPrev);
    g_stormRxAnyPrev = g_rxAny;
    bool rxErrRising = false;             /* 2.2.10：本周期 REC 仍在涨 = 错误还在发生 */
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) {
      d = st.bus_error_count - g_stormBusErrPrev;
      g_stormBusErrPrev = st.bus_error_count;
      rxE = st.rx_error_counter;
      txE = st.tx_error_counter;
      be = st.bus_error_count;
      stateNow = (int)st.state;
      rxErrRising = (st.rx_error_counter > g_stormRxErrPrev);
      g_stormRxErrPrev = st.rx_error_counter;
      if (st.state == TWAI_STATE_BUS_OFF) bad = true;
      /* 收帧 or REC仍在涨 才认 rxErr>96：波特率不对/单发无人ACK 时一直没有有效帧，
         但 REC 持续累积，必须照判；总线静默、REC 粘滞不动时才跳过，避免误报 */
      else if (st.rx_error_counter > 96 && (rxAlive || rxErrRising)) bad = true;
    }
    /* 归一化：每 20ms 允许 200 个 -> 每 ms 10 个；主循环卡顿不会把累计误差当暴涨 */
    uint32_t dLim = (elapsed / 20UL) * 200UL;
    if (dLim < 200UL) dLim = 200UL;
    if (d > dLim || bad) {
      g_stormCnt++;
      g_stormWaitMs = stormBackoffMs();
      uint32_t wait = g_stormWaitMs;
      logf("CAN storm #%u +%u/%ums (lim %u) rxErr=%u txErr=%u busErr=%u state=%d bad=%d -> off, retry %ums",
           (unsigned)g_stormCnt, (unsigned)d, (unsigned)elapsed, (unsigned)dLim,
           (unsigned)rxE, (unsigned)txE, (unsigned)be, stateNow, (int)bad,
           (unsigned)wait);
      /* 持久化快照：200 行环形日志会把它冲掉，写 NVS 后 Q:canstat 可随时查 */
      g_stormSnapN = g_stormCnt;
      g_stormSnapD = d;
      g_stormSnapRxErr = rxE;
      g_stormSnapTxErr = txE;
      g_stormSnapBusErr = be;
      g_stormSnapState = (uint32_t)(stateNow < 0 ? 0 : stateNow);
      g_stormSnapUp = now / 1000UL;
      /* 2.2.11：写入节流 —— 前 3 次逐次写，之后最多每 10 分钟写一次 NVS，
         避免持续风暴每 30 秒重试时反复写 flash */
      if (g_stormCnt <= 3 || (uint32_t)(now - g_stormSnapSavedMs) >= 600000UL) {
        g_stormSnapSavedMs = now;
        stormSnapSave();
      }
      twai_stop();
      twai_driver_uninstall();         /* 只 stop 不够：ISR 还挂在中断表上 */
      g_up = false;
      g_storm = true;
      g_stormRetryAt = now + wait;
      g_stormBusErrPrev = 0;           /* 重装后计数归零，别立刻又判成风暴 */
      g_stormRxErrPrev = 0;
      g_stormRxAnyPrev = g_rxAny;
      canTicks(now);
      return;
    }
  }
}

/* ────────────────────────────────────────────────────────────────────
 * 输出
 * ──────────────────────────────────────────────────────────────────── */
String canDumpText(uint16_t n) {
  String s;
  uint16_t cnt = g_count;
  if (n > cnt) n = cnt;
  s.reserve(n * 32 + 64);
  s += "# CAN ";
  s += String(canSpeedKbps());
  s += "k  total=";
  s += String(g_rxTotal);
  s += "  inbuf=";
  s += String(cnt);
  s += "\r\n";
  /* 从最旧的那帧开始 */
  uint16_t start = (uint16_t)((g_head + CAN_RING_N - cnt) % CAN_RING_N);
  for (uint16_t i = 0; i < n; i++) {
    CanFrame* f = &g_ring[(start + i) % CAN_RING_N];
    s += String(f->ms);
    s += "  ";
    if (f->ext) {
      s += "0x"; s += String(f->id, HEX);
    } else {
      char b[12];
      snprintf(b, sizeof(b), "0x%03X", (unsigned)f->id);
      s += b;
    }
    s += " [";
    s += String(f->dlc);
    s += "] ";
    for (int k = 0; k < f->dlc; k++) {
      char b[4];
      snprintf(b, sizeof(b), "%02X ", f->d[k]);
      s += b;
    }
    s += "\r\n";
  }
  return s;
}

String canStatJson() {
  String j = "{";
  j += "\"up\":" + String(g_up ? "true" : "false") + ",";
  j += "\"err\":" + String(g_lastErr) + ",";
  j += "\"spd\":" + String(canSpeedKbps()) + ",";
  j += "\"rxPin\":" + String(g_rxPin) + ",";
  j += "\"rx\":" + String(g_rxTotal) + ",";
  /* v1.75：台面调试三件套 —— 任意帧计数 + 驱动状态 + 错误计数。
     rxAny 涨而 rx 不涨 = 总线通、只是发的 ID 不是 0x299/0x407；
     rxErr/busErr 涨 = 总线上有电平但波特率/极性对不上；全 0 不动 = 真没信号。 */
  j += "\"rxAny\":" + String(g_rxAny) + ",";
  j += "\"skipProc\":" + String(g_canSkipProc ? "true" : "false") + ",";
  j += "\"storm\":" + String(g_storm ? "true" : "false") + ",";
  j += "\"stormCnt\":" + String((unsigned)g_stormCnt) + ",";
  /* 2.2.11：熔断后距下次自动重装的剩余秒数（向上取整；未熔断/正常时为 0）—— App 倒计时显示用 */
  uint32_t retryIn = 0;
  if (g_storm && !g_up && g_stormRetryAt) {
    int32_t rem = (int32_t)(g_stormRetryAt - millis());
    retryIn = (rem > 0) ? (uint32_t)((rem + 999) / 1000) : 0;
  }
  j += "\"retryIn\":" + String((unsigned)retryIn) + ",";
  /* 2.2.10：最近一次风暴快照（NVS 持久化，重启/拔插后仍可查；字段名避开 App 已用的短键） */
  j += "\"stN\":" + String(g_stormSnapN) + ",";
  j += "\"stD\":" + String(g_stormSnapD) + ",";
  j += "\"stRxE\":" + String(g_stormSnapRxErr) + ",";
  j += "\"stTxE\":" + String(g_stormSnapTxErr) + ",";
  j += "\"stBE\":" + String(g_stormSnapBusErr) + ",";
  j += "\"stState\":" + String(g_stormSnapState) + ",";
  j += "\"stUp\":" + String(g_stormSnapUp) + ",";
  j += "\"norm\":" + String(g_normMode ? "true" : "false") + ",";
  j += "\"sp\":" + String((unsigned)g_spPct) + ",";
  {
    twai_status_info_t st;
    if (twai_get_status_info(&st) == ESP_OK) {
      j += "\"state\":" + String((int)st.state) + ",";
      j += "\"txErr\":" + String((unsigned)st.tx_error_counter) + ",";
      j += "\"rxErr\":" + String((unsigned)st.rx_error_counter) + ",";
      j += "\"busErr\":" + String((unsigned)st.bus_error_count) + ",";
      j += "\"arbLost\":" + String((unsigned)st.arb_lost_count) + ",";
      j += "\"rxMsgs\":" + String((unsigned)st.msgs_to_rx) + ",";
    }
  }
  j += "\"drop\":" + String(g_dropped) + ",";
  j += "\"buf\":" + String(g_count) + ",";
  /* ── 门把手 0x299 ── */
  j += "\"doorMask\":" + String((unsigned)g_doorMask) + ",";
  j += "\"deb\":" + String((unsigned)g_debounceMs) + ",";
  /* ── 0x407 门锁状态 ── */
  j += "\"lockKnown\":" + String(g_lockKnown ? "true" : "false") + ",";
  j += "\"locked\":" + String(g_locked ? "true" : "false") + ",";
  j += "\"lockSeen\":" + String(g_lockSeen) + ",";
  j += "\"lockChg\":" + String(g_lockChanges) + ",";
  j += "\"lockAgo\":" + String(g_lockLastMs ? (millis() - g_lockLastMs) : 0) + ",";
  j += "\"lockD\":\"";
  for (int i = 0; i < 8; i++) {
    char b[4];
    snprintf(b, sizeof(b), "%02X", g_lockD[i]);
    j += b;
    if (i < 7) j += " ";
  }
  j += "\",";
  j += "\"pend\":" + String((unsigned)g_pendCmd) + ",";
  /* ── v1.73 解锁后自动上电 ── */
  j += "\"pwrDoor\":" + String(g_pwrDoorEn ? "true" : "false") + ",";
  j += "\"pwrBrake\":" + String(g_pwrBrakeEn ? "true" : "false") + ",";
  j += "\"lockOff\":" + String(g_lockOffEn ? "true" : "false") + ",";
  j += "\"doorPreEn\":" + String(g_doorPreEn ? "true" : "false") + ",";
  j += "\"doorPreOff\":" + String(g_doorPreOffEn ? "true" : "false") + ",";
  j += "\"offCnt\":" + String(g_offCnt) + ",";
  j += "\"pwrCmd\":" + String((unsigned)g_pwrCmd) + ",";
  j += "\"brakePct\":" + String((unsigned)g_brakePct) + ",";
  j += "\"pwrCnt\":" + String(g_pwrCnt) + ",";
  /* ── v2.05：0x36E 电源/启动状态（2.2.12：过期/CAN down 时输出 -1） ── */
  {
    int8_t ps = canPwrState();
    j += "\"pwrSt\":" + String((int)ps) + ",";
    j += "\"pwrName\":\"" + String(pwrStateName(ps)) + "\",";
    j += "\"pwrRawSt\":" + String((int)g_pwrState) + ",";
  }
  j += "\"pwrSeen\":" + String(g_pwrStateSeen) + ",";
  j += "\"pwrAgo\":" + String(canPwrAgeMs()) + ",";
  j += "\"pwrDone\":" + String(g_pwrDone ? "true" : "false") + ",";
  j += "\"pwrWant\":" + String(g_pwrWant ? "true" : "false") + ",";
  j += "\"pwrOk\":" + String(g_pwrOkCnt) + ",";
  j += "\"pwrFail\":" + String(g_pwrFailCnt) + ",";
  j += "\"pwrGateMiss\":" + String(g_pwrGateMiss) + ",";
  j += "\"pwrGate\":" + String(g_pwrGate ? "true" : "false") + ",";
  j += "\"pwrD\":\"";
  for (int i = 0; i < 8; i++) {
    char b[4];
    snprintf(b, sizeof(b), "%02X", g_pwrD[i]);
    j += b;
    if (i < 7) j += " ";
  }
  j += "\",";
  j += "\"doorStateSeen\":" + String(g_doorStateSeen) + ",";
  j += "\"doorState\":\"" + String((unsigned)g_doorStateLast) + "\",";
  j += "\"pedalSeen\":" + String(g_pedalSeen) + ",";
  j += "\"brake\":" + String((unsigned)g_brakeLast) + ",";
  j += "\"pendOk\":" + String(g_pendOk) + ",";
  j += "\"pendFail\":" + String(g_pendFail) + ",";
  j += "\"all\":" + String(g_allFrames ? "true" : "false") + ",";
  j += "\"doorSeen\":" + String(g_doorSeen) + ",";
  j += "\"doorMain\":" + String(g_doorMainCnt) + ",";
  j += "\"doorPass\":" + String(g_doorPassCnt) + ",";
  j += "\"doorAgo\":" + String(g_doorLastMs ? (millis() - g_doorLastMs) : 0) + ",";
  j += "\"doorD\":\"";
  for (int i = 0; i < 8; i++) {
    char b[4];
    snprintf(b, sizeof(b), "%02X", i < 8 ? g_doorLastD[i] : 0);
    j += b;
    if (i < 7) j += " ";
  }
  j += "\",";
  j += "\"ids\":[";
  bool first = true;
  for (int i = 0; i < CAN_STAT_N; i++) {
    if (g_stat[i].cnt == 0) continue;
    if (!first) j += ",";
    first = false;
    j += "{\"id\":" + String(g_stat[i].id) + ",\"n\":" + String(g_stat[i].cnt) +
         ",\"gap\":" + String(g_stat[i].gapMs) + "}";
  }
  j += "]}";
  return j;
}

/** 把"每个 ID 当前最后一帧"记成基线（对比锁车/解锁前后用） */
/** 外部（自动解锁/锁车链）提交指令后调用：等 0x407 回读确认。lock=true 表示等上锁。 */
void canArmConfirm(bool lock) {
  g_lastActMs = millis();
  g_pendCmd = lock ? 2 : 1;
  g_pendAt = millis();
  g_pendUntil = g_pendAt + 10000;
}

void canMark() {
  int n = 0;
  for (int i = 0; i < CAN_STAT_N; i++) {
    if (g_stat[i].cnt == 0) continue;
    for (int k = 0; k < 8; k++) g_stat[i].base[k] = g_stat[i].last[k];
    g_stat[i].hasBase = true;
    n++;
  }
  logf("CAN: baseline %d ids", n);
}

/** 列出与基线不同的 ID（新旧数据并列）—— 找"锁状态帧"就靠它 */
String canChangedText() {
  String s = "# changed since CANMARK\r\n";
  int n = 0;
  for (int i = 0; i < CAN_STAT_N; i++) {
    if (!g_stat[i].hasBase) continue;
    bool diff = false;
    for (int k = 0; k < 8; k++) {
      if (g_stat[i].last[k] != g_stat[i].base[k]) { diff = true; break; }
    }
    if (!diff) continue;
    n++;
    char idb[16];
    snprintf(idb, sizeof(idb), "0x%03X", (unsigned)g_stat[i].id);
    s += idb;
    s += "  old:";
    for (int k = 0; k < 8; k++) {
      char b[5];
      snprintf(b, sizeof(b), " %02X", g_stat[i].base[k]);
      s += b;
    }
    s += "   new:";
    for (int k = 0; k < 8; k++) {
      char b[5];
      snprintf(b, sizeof(b), " %02X", g_stat[i].last[k]);
      s += b;
    }
    s += "\r\n";
  }
  s += "# changed ids: ";
  s += String(n);
  s += "\r\n";
  return s;
}

/** 去抖窗口（ms）：50~5000 */
bool canSetDebounce(uint32_t ms) {
  if (ms < 50) ms = 50;
  if (ms > 5000) ms = 5000;
  g_debounceMs = ms;
  prefsOpen();
  if (g_prefsOpen) g_canPrefs.putUInt("candeb", ms);
  logf("CAN: debounce=%ums", (unsigned)ms);
  return true;
}

void canClear() {
  g_head = 0;
  g_count = 0;
  g_rxTotal = 0;
  g_dropped = 0;
  for (int i = 0; i < CAN_STAT_N; i++) {
    g_stat[i].cnt = 0;
    g_stat[i].id = 0;
    g_stat[i].lastMs = 0;
    g_stat[i].gapMs = 0;
    g_stat[i].hasBase = false;
  }
  g_lockSeen = 0;
  g_lockChanges = 0;
  g_lockLastMs = 0;
  g_lockKnown = false;
  g_pendCmd = 0;
  g_pendOk = 0;
  g_pendFail = 0;
  g_doorSeen = 0;
  g_doorMainCnt = 0;
  g_doorPassCnt = 0;
  g_doorLastMs = 0;
  g_prevMain = false;
  g_prevPass = false;
  g_lastMainTrig = 0;
  g_lastPassTrig = 0;
  logAdd("CAN: buffers cleared");
}

/* 2.2.9：动作链忙 / 最近一次控车动作年龄（重启安全与静默判定用） */
bool canBusy() {
  return g_pendCmd != 0 || g_trigPend || g_doorCmd != 0 ||
         g_doorPreBusy || g_doorPreWait || g_pwrWant || g_pwrCmdPend;
}
/* 2.2.10：busy 明细（给 app reboot deny busy 日志定位用） */
String canBusyWhy() {
  String s;
  if (g_pendCmd) s += "pend=" + String((unsigned)g_pendCmd) + " ";
  if (g_trigPend) s += "trig ";
  if (g_doorCmd) s += "doorCmd=" + String((unsigned)g_doorCmd) + " ";
  if (g_doorPreBusy) s += "preBusy ";
  if (g_doorPreWait) s += "preWait ";
  if (g_pwrWant) s += "pwrWant ";
  if (g_pwrCmdPend) s += "pwrPend ";
  s.trim();
  if (!s.length()) s = "none";
  return s;
}
uint32_t canActAgeMs() {
  return g_lastActMs ? (uint32_t)(millis() - g_lastActMs) : 0xFFFFFFFFUL;
}
