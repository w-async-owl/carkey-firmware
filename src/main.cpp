#include <Arduino.h>
#include <stdarg.h>
#include "version.h"
#include "cfg.h"
#include "prox.h"
#include "ble_key.h"
#include "hid_phone.h"
#include "blectl.h"
#include "byd_frame.h"
#include "authwin.h"
#include "logbuf.h"
#include "plan.h"
#include "can.h"
#include <esp_system.h>
#include <esp_task_wdt.h>   /* v1.77：主循环看门狗 */

#define SCHED_REBOOT_UPTIME_MS (24UL * 3600UL * 1000UL)   /* 2.2.9：运行满 24 小时 */
#define SCHED_REBOOT_QUIET_MS  (10UL * 60UL * 1000UL)     /* 2.2.9：安静满 10 分钟 */

static uint32_t g_lastBeat = 0;

// ══════════════════════════════════════════════════════════════════════
// 决策踪迹（v1.19）
//
// 为什么单独记一份：开关锁已经搬到这台设备上，出了「没解锁」时 App 侧一条
// 证据都没有（App 只显示，不判定）。日志 logDump 里混着扫描/连接/心跳，
// 一个 48 行的环，翻起来费劲。这里只留判定相关的十来行，App 一读蓝牙特征
// 就能拿到上次为什么动 / 为什么没动。
// ══════════════════════════════════════════════════════════════════════
/* ★ v1.24（2026-12-01 用户：「这个指令动作完全可以在示波器上显示的呀 … 并且在操作
   记录里面显示」）：每条踪迹必须能换算成**真实发生时刻**，光有文本不够。
   设备没有 RTC，唯一可信的本地时钟是 millis()。所以每条带上
     · seq  —— 单调自增序号（App 用它去重，不靠文本比对）
     · sec  —— 该事件发生时的开机秒（App 用第一行的 up= 反推出手机本地时刻）
   App 每 5 秒读一次特征，靠这两个数就能把「解锁发生在 08:31:12.4」还原到 ±几十毫秒，
   波形上的竖线才会落在真正的那一刻，而不是"读到它的那一刻"。 */
#define TRACE_LINES 10
static char g_trace[TRACE_LINES][72];
static uint32_t g_traceSeq[TRACE_LINES];
static uint32_t g_traceMs[TRACE_LINES];
static uint32_t g_traceNext = 1;     // 下一条事件的序号（从 1 开始）
static uint8_t g_traceN = 0;
static uint8_t g_traceHead = 0;

static void traceAdd(const char* fmt, ...) {
  char b[60];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  uint8_t i = g_traceHead;
  g_traceSeq[i] = g_traceNext++;
  g_traceMs[i] = millis();
  snprintf(g_trace[i], sizeof(g_trace[0]), "%.56s", b);
  g_traceHead = (g_traceHead + 1) % TRACE_LINES;
  if (g_traceN < TRACE_LINES) g_traceN++;
}

#define LOCK_HOLD_MS  15000   // 上锁后的冷静期，期内不回解锁
static uint32_t g_holdUntil = 0;
/* ★ 2026-12-14：锁车指令真正发出的时刻。冷静期只对「锁完头几秒内的回连」生效 ——
   那时候是链路自己在抖（锁完 0.7 秒回连 → 立刻又开，自己打自己）；
   人走了几秒再回来是真回来，不该再罚他等满 15 秒。 */
static uint32_t g_lockAt = 0;
static bool g_holdPend = false;

/* ★ v1.61：本次开机第一条手机链路是第几毫秒连上的（0=还没连）。
   判规则③用：软复位后 5 秒内连上 ⇒ 手机本来就在旁边，本次开局不发指令。 */
static uint32_t g_linkUpAtBoot = 0;

// ══════════════════════════════════════════════════════════════════════
// 动作计划（2026-11-30）
//
// 以前这里只有一个 `g_pending`，一次一个指令，锁车就是锁车。现在手机 App
// 里的「锁车动作 / 执行顺序 / 步骤间隔 / 锁车复核 / 解锁上电」全部搬到本机，
// 所以需要一个小计划队列：一条链 = 若干步，每步一条控车帧。
//
// 为什么不把队列塞进 ble_key：那一层的职责是「连上 → 认证 → 发一帧 → 留连接」。
// 它天然一次只发一帧，会话会跨任务复用（20 秒内再操作就是纯发帧）。
// 序列编排放在这里，既不用动那条已经跑通的链路，也能让间隔精确落在毫秒上。
// ══════════════════════════════════════════════════════════════════════

#define PLAN_MAX 6

struct PlanStep {
  uint8_t cmd;
  uint16_t gapAfter;   // 这一步执行完后，等多久发下一步（ms）
};

static PlanStep g_plan[PLAN_MAX];
static uint8_t g_planN = 0;        // 计划总步数
static uint8_t g_planIdx = 0;      // 下一个要发的下标
static uint32_t g_planNextAt = 0;  // 下一步最早发送时刻
static uint8_t g_planTag = 0;      // 0=空闲 1=走近 2=离开

static bool g_inflight = false;        // 已入队，还没跑完
static uint32_t g_inflightJob = 0;     // 本次任务的 jobId（判断「这一笔」跑完没）
static uint32_t g_inflightAt = 0;      // 提交时刻，做超时兜底

static uint32_t g_recheckAt = 0;       // 锁车回执不来时的补发时刻（0=不补）
/* ★★★ v1.41（2026-12-02「取消订阅通道 不做车况判定」）：
   锁车链跑完之后不再等车机的 0x23 状态帧（那条订阅通道已停用），
   只看锁车帧自己的 0x24 回执：回过 res==1 ⇒ 收工；没回 ⇒ 3 秒后补发一次。 */
static uint32_t g_lockSubmitMs = 0;    // 本次链里锁车帧的提交时刻（判回执新鲜度用）
static uint32_t g_stepSubmitMs = 0;    // 当前这一步的提交时刻（判回执属于哪一步）
static uint8_t  g_arriveTry = 0;       // 走近解锁失败重试次数（v1.19）
/* ★ v1.42：每一步的失败重试计数（每步最多补一次）。以前只有「解锁」会重试，
   锁车链里的熄火/关窗丢一帧就永远丢了，用户看不出来。 */
static uint8_t g_stepRetry = 0;

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.61：计划快照（RTC 保留内存，跨 panic / 看门狗 / 软复位不丢）
   ──────────────────────────────────────────────────────────────────────
   用户口径：重启前有指令没发出去 ⇒ 重启后接着发；一条都没剩 ⇒ 不发。
   以前 g_plan/g_planIdx 全在 RAM，一崩就整条链丢掉（锁车发出了、关窗没发，
   重启后也不会补）。这里把「还剩哪几步」写进 RTC 慢内存，开机原样接上。

   同时记一个「复位前那一刻手机连没连」，给开机抑制用。
   ══════════════════════════════════════════════════════════════════════ */
#define PLAN_MAGIC 0x504C4E31UL        // 'PLN1'
RTC_NOINIT_ATTR static uint32_t g_pMagic;
RTC_NOINIT_ATTR static uint32_t g_pTag;
RTC_NOINIT_ATTR static uint32_t g_pIdx;
RTC_NOINIT_ATTR static uint32_t g_pN;
RTC_NOINIT_ATTR static uint32_t g_pCmd[PLAN_MAX];
RTC_NOINIT_ATTR static uint32_t g_pGap[PLAN_MAX];
RTC_NOINIT_ATTR static uint32_t g_pLink;   // 复位前手机连着=1

// ★ 只有「软件复位 / 崩溃 / 看门狗」才抑制开场解锁。
//   真正断电上电（车给电那一下）保持原行为 —— 那就是一次正常的走近解锁；
//   而 OTA 重启、崩了重启这种，不能顺手把车开开。
static bool bootIsSoftReset() {
  esp_reset_reason_t r = esp_reset_reason();
  return r != ESP_RST_POWERON && r != ESP_RST_EXT && r != ESP_RST_UNKNOWN;
}

/* ── v1.61：开机抑制 ───────────────────────────────────────────────
   软复位 / 崩溃重启后，只要没有未完成计划，并且
     ① 复位前手机就是连着的，或
     ② 开机 5 秒内手机连上了
   那么本次开机的开局 60 秒内不发任何自动车控（解锁、锁车都不发）。
   5 秒之后才连上 ⇒ 当作真的刚走过来，正常解锁；真断电上电也完全不受影响。 */
#define BOOT_SUPPRESS_MS 60000
static bool     g_bootSoft = false;
static bool     g_bootHadPlan = false;
static uint32_t g_bootSuppressUntil = 0;

static void planSave() {
  g_pMagic = PLAN_MAGIC;
  g_pTag = g_planTag;
  g_pIdx = g_planIdx;
  g_pN = g_planN;
  for (uint8_t i = 0; i < g_planN && i < PLAN_MAX; i++) {
    g_pCmd[i] = g_plan[i].cmd;
    g_pGap[i] = g_plan[i].gapAfter;
  }
}

/* 计划跑空：只清步数，保留 magic（g_pLink 还要用）。 */
static void planSaveClear() {
  g_pN = 0;
  g_pIdx = 0;
}

/* 开机调用：有没跑完的步骤就原样装回 g_plan，返回 true。 */
static bool planRestore() {
  if (g_pMagic != PLAN_MAGIC || g_pN == 0 || g_pN > PLAN_MAX || g_pIdx >= g_pN) {
    planSaveClear();
    return false;
  }
  for (uint8_t i = 0; i < g_pN; i++) {
    if (g_pCmd[i] == 0 || g_pCmd[i] > 0x7F) { planSaveClear(); return false; }
  }
  g_planN = (uint8_t)g_pN;
  g_planIdx = (uint8_t)g_pIdx;
  g_planTag = (uint8_t)g_pTag;
  for (uint8_t i = 0; i < g_planN; i++) {
    g_plan[i].cmd = (uint8_t)g_pCmd[i];
    g_plan[i].gapAfter = (uint16_t)g_pGap[i];
  }
  g_inflight = false;
  g_planNextAt = millis() + 1500;   // 先让蓝牙链路稳住，别一开机就抢射频
  logf("PLAN restore tag=%u step=%u/%u", (unsigned)g_planTag,
       (unsigned)g_planIdx, (unsigned)g_planN);
  traceAdd("PLAN restore %u/%u", (unsigned)g_planIdx, (unsigned)g_planN);
  return true;
}

static void planClear() {
  g_planN = 0;
  g_planIdx = 0;
  g_planNextAt = 0;
  g_planTag = 0;
  g_recheckAt = 0;
  g_lockSubmitMs = 0;
  g_stepSubmitMs = 0;
  g_arriveTry = 0;
  g_stepRetry = 0;
  planSaveClear();
}

static bool planPush(uint8_t cmd, uint16_t gapAfter) {
  if (g_planN >= PLAN_MAX) return false;
  g_plan[g_planN].cmd = cmd;
  g_plan[g_planN].gapAfter = gapAfter;
  g_planN++;
  planSave();
  return true;
}

static bool planIdle() {
  return !g_inflight && g_planIdx >= g_planN && g_recheckAt == 0;
}

bool planBusy() {
  return !planIdle() || g_holdPend;
}

/** 走近：解锁；勾了「解锁上电」就再接一条上电帧。 */
static void planArrive() {
  planClear();
  bool up = cfgUnlockStart();
  uint8_t pwr = cfgStartCmd();
  /* ★ 2026-11-30：老钥匙（keyFamily=legacy）车机不认 0x02。
     App 侧一直是「老钥匙的上电直接跳蓝牙、改走云端」（CarActionRunner.kt:535），
     固件这边以前不知道车型，恒发 0x02 —— 在老钥匙车上等于空放一帧还占着写通道。
     现在按同一个口径跳过；「开空调 0x03」不受影响，照发。 */
  /* ★ 老钥匙（keyFamily=legacy）车机不认 0x02 上电，但它认 0x03 开空调 ——
     在老钥匙车上「启动」这一步就是开空调（空调起来整车低压上电）。
     所以这里不是跳过，而是换成 0x03。旧写法直接跳过，等于用户勾了「解锁上电」没反应。 */
  if (cfgLegacy() && pwr == BYD_START_ENGINE) {
    pwr = BYD_AC_ON;
    logAdd("ARRIVE legacy: start -> 0x03 AC");
  }
  /* ★ v1.21：可选的「先闪灯再解锁」。
     闪灯（0x16）单独一帧，间隔 200ms 就发解锁 —— 用户要的是「立马」，
     但也不能同一毫秒连发两帧：车机会把第二帧当成上一帧的重发。
     200ms 在体感上就是「闪一下同时开门」，同时留够一帧的写通道间隙。 */
  bool fl = cfgUnlockFlash();
  if (fl) planPush(BYD_FLASH_LIGHT, 200);
  planPush(BYD_CMD_UNLOCK, up ? cfgUnlockStartMs() : 0);
  if (up) planPush(pwr, 0);
  g_planNextAt = millis();
  g_planTag = 1;
  logf("PLAN arrive steps=%u start=%d flash=%d legacy=%d", (unsigned)g_planN, up ? 1 : 0,
       fl ? 1 : 0, cfgLegacy() ? 1 : 0);
}

/**
 * 离开：按用户勾的动作和顺序，拼出锁车链。
 *
 * 顺序只有两种，关车窗永远是最后一步（云端关窗要求车已熄火，蓝牙这边同理：
 * 窗没关就锁车，部分车型会直接拒绝锁车帧）：
 *   order=0 → 锁车 → 熄火/关空调 → 关窗
 *   order=1 → 熄火/关空调 → 锁车 → 关窗
 */
static void planLeave() {
  planClear();

  uint8_t acts = cfgLockActs();
  uint16_t gap = cfgStepGapMs();

  // 「熄火」和「熄火候选（关空调）」是互斥的替代关系，不是两步。
  // 熄火优先：0x09 是真熄火，0x08 只是关空调（部分车型靠关空调熄火）。
  // ★ 2026-11-30：老钥匙（legacy）车机不认 0x09，App 侧一直是「熄火步改发 0x08」
  //   （BleLinkage.kt:244）。固件按同一口径替换，否则老钥匙车上熄火这一步空放。
  uint8_t second = 0;
  if (acts & 0x02) second = cfgLegacy() ? BYD_AC_OFF : BYD_STALL_VEHICLE;
  else if (acts & 0x04) second = BYD_AC_OFF;

  bool win = (acts & 0x08) != 0;
  bool lockFirst = (cfgLockOrder() == 0);

  // 收集到临时数组再按顺序入 plan，避免出现「关窗在中间」
  uint8_t seq[3];
  uint8_t n = 0;
  if (lockFirst) {
    seq[n++] = BYD_CMD_LOCK;
    if (second) seq[n++] = second;
  } else {
    if (second) seq[n++] = second;
    seq[n++] = BYD_CMD_LOCK;
  }

  for (uint8_t i = 0; i < n; i++) planPush(seq[i], gap);
  if (win) planPush(BYD_WIN_CLOSE, 0);
  else if (g_planN) g_plan[g_planN - 1].gapAfter = 0;

  g_planNextAt = millis();
  g_planTag = 2;
  logf("PLAN leave acts=0x%02X order=%u steps=%u gap=%u recheck=%u",
       acts, (unsigned)cfgLockOrder(), (unsigned)g_planN,
       (unsigned)gap, (unsigned)cfgLockRecheckSec());
}

/** 推进一步 / 收一次完成回执 / 处理复核。每轮 loop 都调。 */
static void planTick() {
  // ① 上一条跑完了吗
  //   ★ 判据用 jobId 而不是时间戳：两笔任务落在同一毫秒时 bleLastMs() 不变，
  //     光看时间戳会漏判（然后就卡到 30 秒兜底）。jobId 单调递增，不会撞。
  //   ★ 也不能只看 !bleBusy()：Web 页面上的「测试解锁」按钮会插队，
  //     它的任务跑完时 busy 一样是 false，会把我们的步骤误判成已完成。
  if (g_inflight) {
    bool done = (!bleBusy() && bleLastJobId() == g_inflightJob);
    if (done) {
      uint8_t doneCmd = (g_planIdx > 0 && g_planIdx <= g_planN) ? g_plan[g_planIdx - 1].cmd : 0;
      uint8_t res = bleLastResult();
      g_inflight = false;

      /* ★★★ v1.19：解锁失败要自己再试，不能静默。
         2026-11-30 现场：人走到车边（手机侧 -40 dBm），车没解。
         设备这边一次 bleSubmit 失败（扫不到车机 / 建连超时 / 认证失败）
         以前整条链就直接结束 —— 用户看到的只有「没反应」，日志里也没有下一步。

         ★★★ v1.26 / v1.27（2026-12-01「为什么会反复的解锁？连上第一次」）：
         现场 v1.25 的踪迹是「S 05 job=1 → UNLOCK fail r=1 retry 1 → S 05 job=2
         → UNLOCK fail r=1 retry 2」，固件日志里 ack 行是 `ack cmd=0x05 res=5`。
         r=1 是 BLE 任务结果 BLE_JOB_OK（帧已经写出去了）；判失败的是回执结果码。
         而那个 res=5 **不是结果码，是 0x24 帧里的指令回显**：
             a5 5a | 24 e5 | 05 | 01 | ...   → payload[2]=回显 0x05，payload[3]=结果 1
         固件以前把 payload[2] 当结果 ⇒ 解锁读成 5、上电 0x02 读成 2，永远 !=1
         ⇒ **每次解锁都判失败、每次都重发**（闪灯开着就跟着重闪）。v1.27 已按
         真机布局改成 payload[2]=回显、payload[3]=结果。

         另外两条也一并改了：
         ① 回执归属必须回显对得上（回显 0 = 老车机不填，退回旧判法），
            不再把晚到的闪灯 0x16 回执算到 0x05 头上。
         ② 重试只回到「解锁」这一步，不重跑闪灯，间隔 3 秒。

         帧写出去了但车机一个回执都不回的情况仍然不重试（那多半已经执行了）。 */
      bool failed = (res != BLE_JOB_OK);
      int ackSeen = -1;
      if (!failed && doneCmd == BYD_CMD_UNLOCK) {
        uint32_t ackMs = bleLastAckMs();
        uint8_t echo = bleLastAckEcho();
        bool mine = (echo == 0 || echo == doneCmd);
        if (mine && bleLastAckCmd() == doneCmd && ackMs >= g_stepSubmitMs) {
          ackSeen = (int)bleLastAckRes();
          if (ackSeen != 1) failed = true;
        }
      }
      if (failed && g_planTag == 1 && doneCmd == BYD_CMD_UNLOCK && g_arriveTry < 2) {
        g_arriveTry++;
        uint8_t retryFrom = 0;                 // 只回到「解锁」这一步，不重跑闪灯
        for (uint8_t i = 0; i < g_planN; i++) {
          if (g_plan[i].cmd == BYD_CMD_UNLOCK) { retryFrom = i; break; }
        }
        g_planIdx = retryFrom;
        g_planNextAt = millis() + 3000;
        planSave();
        logf("PLAN unlock fail job=%u ack=%d -> retry %u step=%u",
             (unsigned)res, ackSeen, (unsigned)g_arriveTry, (unsigned)(retryFrom + 1));
        traceAdd("UNLOCK fail r=%u ack=%d retry %u",
                 (unsigned)res, ackSeen, (unsigned)g_arriveTry);
        return;
      }
      /* ★ v1.42：任何一步失败都补发一次（不只是解锁）。
         v1.42 起 ble_key 会把「3 次发送都没回执」和「车机回了 res!=1」都报成失败，
         所以这一步是真正有信息的重试，不是盲发。
         间隔 1.5 秒：实测锁车后 40ms 发熄火必被车端拒（0x41），1.5 秒是下限。 */
      if (failed && doneCmd && !(g_planTag == 1 && doneCmd == BYD_CMD_UNLOCK)
          && g_stepRetry < 1 && g_planIdx > 0) {
        g_stepRetry++;
        g_planIdx = (uint8_t)(g_planIdx - 1);      // 退回这一步
        g_planNextAt = millis() + 1500;
        planSave();
        logf("PLAN step 0x%02X fail r=%u -> retry once", doneCmd, (unsigned)res);
        traceAdd("R %02X fail r=%u retry", doneCmd, (unsigned)res);
        return;
      }
      if (!failed) g_stepRetry = 0;

      if (res == BLE_JOB_OK) {
        traceAdd("R %02X ok", doneCmd);
      } else {
        /* 失败原因必须带上：auth=96 / no-rand / t1/0 这些是区分「车机不在」
           和「钥匙认证不过」的唯一线索，App 侧看不到。 */
        traceAdd("R %02X fail %s", doneCmd, bleLastDetail().c_str());
      }
      // 上一步的间隔从「本步完成」开始算，而不是从提交开始。
      // 车机受理 0x07 到真正锁上还有几十毫秒，从提交算会把间隔吃掉。
      if (g_planIdx > 0 && g_planIdx <= g_planN) {
        g_planNextAt = millis() + g_plan[g_planIdx - 1].gapAfter;
      }
    } else if (millis() - g_inflightAt > 30000) {
      // 兜底：连接卡死时不能把整条链永久挂住
      g_inflight = false;
      logAdd("PLAN inflight timeout");
      g_planNextAt = millis();
    }
  }

  // ② 链跑完了 → 锁车链只看 0x24 回执（v1.41：车况帧通道已停用）
  if (!g_inflight && g_planN > 0 && g_planIdx >= g_planN) {
    if (g_planTag == 2) {
      uint32_t ackMs = bleLastAckMs();
      bool ackOk = g_lockSubmitMs && ackMs && ackMs >= g_lockSubmitMs && bleLastAckRes() == 1;
      if (ackOk) {
        logAdd("PLAN chain done, lock ack ok");
      } else {
        /* 锁车那步没回过 res==1（没回执 / 回执失败 / 回执早于本次提交）。
           3 秒后由下面 ③ 补发一次；补发也只做一次，不无限重试。 */
        g_recheckAt = millis() + 3000;
        logAdd("PLAN chain done, no lock ack -> recheck 3s");
      }
    } else {
      logAdd("PLAN chain done");
    }
    // 保留 tag 供日志追溯，但步数清零，避免下一轮又进来
    g_planN = 0;
    g_planIdx = 0;
    planSaveClear();   // v1.61：计划跑完 ⇒ 清掉快照，重启后不再补发
  }

  // ③ 到点复核：**先看回执，再决定要不要补发**
  //
  //   车机对每条控车帧都回一个 0x24，payload[3] 就是结果（1 = 执行成功），
  //   这条回执在 ble_key 里已经抓下来了。
  //
  //   判据：
  //     · 锁车帧提交之后收到过 res==1 的回执 → 车机确认执行，**不补发**
  //     · 没回执 / 回执 res!=1 / 回执早于本次提交 → 补发一次
  //   比原来的盲发少一次射频，也不会出现"明明锁上了又锁一次"。
  //   v1.41：不再等车机状态帧（订阅通道已停用），只认回执。
  if (g_recheckAt && millis() >= g_recheckAt && !g_inflight && !bleBusy()) {
    g_recheckAt = 0;
    uint32_t ackMs = bleLastAckMs();
    uint8_t ackRes = bleLastAckRes();
    bool confirmed = g_lockSubmitMs && ackMs && ackMs >= g_lockSubmitMs && ackRes == 1;
    if (confirmed) {
      logf("PLAN recheck: ack ok res=%u at=%ums -> no resend",
           (unsigned)ackRes, (unsigned)(ackMs - g_lockSubmitMs));
      logAdd("PLAN recheck: ack ok");
    } else {
      uint32_t id = 0;
      if (bleSubmit(BYD_CMD_LOCK, &id)) {
        g_inflight = true;
        g_inflightJob = id;
        g_inflightAt = millis();
        // 复核也是一次锁车，冷静期同样要续上
        g_holdUntil = millis() + LOCK_HOLD_MS;
        g_lockAt = millis();
        logf("PLAN recheck: no ack (res=%u ms=%u) -> resend job=%u",
             (unsigned)ackRes, (unsigned)ackMs, (unsigned)id);
      }
    }
  }

  // ④ 发下一步
  if (!g_inflight && g_planIdx < g_planN && !bleBusy() && millis() >= g_planNextAt) {
    uint8_t c = g_plan[g_planIdx].cmd;
    uint32_t id = 0;
    if (bleSubmit(c, &id)) {
      g_inflight = true;
      g_inflightJob = id;
      g_inflightAt = millis();
      g_stepSubmitMs = millis();
      traceAdd("S %02X job=%u", c, (unsigned)id);
      // ★ 冷静期必须在**提交锁车帧**这一刻开始算：之后 15 秒内即使人还站着也不
      //   解开，否则「锁完 0.7 秒链路回连 → 立刻又开」会自己打自己。
      if (c == BYD_CMD_LOCK) {
        g_holdUntil = millis() + LOCK_HOLD_MS;
        g_lockAt = millis();
        g_lockSubmitMs = millis();   // 回执新鲜度的基准
      }
      Serial.printf("[PLAN] submit cmd=0x%02X job=%u (%u/%u)\n",
                    c, (unsigned)id, (unsigned)(g_planIdx + 1), (unsigned)g_planN);
      logf("PLAN submit 0x%02X job=%u step=%u/%u",
           c, (unsigned)id, (unsigned)(g_planIdx + 1), (unsigned)g_planN);
      g_planIdx++;
      planSave();   // v1.61：这一步已经交给 ble_key，快照里记下新的下标
    }
  }
}

static void hangTask(void* arg);   // v1.33：定义在文件尾，setup 里要用

/* ══════════════════════════════════════════════════════════════════════
 * 开机闪灯计数（C3 移植新增）
 * ──────────────────────────────────────────────────────────────────────
 * 串口在这块板上只有 ROM 的行（应用走的是 USB-CDC，主机那头不一定看得到），
 * 所以初始化每走完一步就闪一下灯：
 *   数到第 N 下就停/复位  → 死在第 N 步之后、第 N+1 步里
 *   一路闪完然后常亮      → 全部初始化完成（READY）
 *
 *   1 = 串口/芯片信息打印完   2 = cfgBegin     3 = proxBegin
 *   4 = bctlBegin             5 = bleBegin     6 = hidBegin
 *   7 = authWinBegin          8 = 看门狗任务起好 → READY
 * ══════════════════════════════════════════════════════════════════════ */
static void stageMark() {
#if defined(CONFIG_IDF_TARGET_ESP32C3) && defined(CARKEY_LED_PLAIN)
  digitalWrite(8, LOW);
  delay(90);
  digitalWrite(8, HIGH);
  delay(180);
#endif
}

void setup() {
  /* ★ 2026-11-30：CPU 固定在 80MHz（原来默认 240）。
     这台设备的时间都花在「等蓝牙事件」上，240MHz 纯属空转：
     BLE 的时序由 40MHz 晶振决定，WiFi 的最低要求就是 80MHz，降到 80 不影响
     连接质量和控车时延，静态电流却实打实少一截。
     配网页 / OTA 走 80MHz 也就慢一点，1.5MB 固件二十来秒。 */
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  setCpuFrequencyMhz(160);   // C3 单核，留够蓝牙时序余量
#else
  setCpuFrequencyMhz(80);
#endif
  /* ★ C3 移植：上电自检灯 —— 不接串口也能看出跑到哪一步。
       蓝常亮 = 进了 setup（此时若一直蓝并周期闪烁，说明卡在初始化里反复复位）
       闪一下绿后熄灭 = 初始化全过（正常待机）
       完全不亮 = setup 都没进来（镜像/供电/flash 参数） */
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #if defined(CARKEY_LED_PLAIN)
  pinMode(8, OUTPUT);
  digitalWrite(8, HIGH);            // 普通单色 LED：常亮 = 进了 setup
  #else
  neopixelWrite(8, 0, 0, 64);
  #endif
#else
  neopixelWrite(48, 0, 0, 64);
#endif
  Serial.begin(115200);
  /* ★★★ v1.76（真机「卡死」现场）：C3 的 USB CDC 在**主机不取数据/缓冲满**时，
     Serial.write 会一直阻塞。而 logAdd() 每条日志都实时 println 到串口 ——
     主循环一旦卡在这次写里，日志停了、蓝牙广播也没人重启，整机看起来就是死了
     （实测总是停在某一行的最后一条日志之后，只能断电）。
     setTxTimeoutMs(0) = 写不进去就丢，绝不阻塞。 */
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  /* ★★★ v1.77：主循环看门狗。真机出现过「发一帧 0x407 后整机静默、只能断电」，
     现场没任何输出、也没法判断卡在哪。现在 20 秒不喂狗就 panic：
     串口会打出触发任务和**回溯地址**，用本地 ELF 反查就能定位到函数/行号；
     而且 panic 后自动重启，不用再拔电。
     每个 loop() 开头喂一次 —— 正常一圈只要几毫秒。 */
  {
    esp_err_t tw = esp_task_wdt_init(20, true);
    if (tw == ESP_OK || tw == ESP_ERR_INVALID_STATE) {
      esp_task_wdt_add(NULL);      /* 订阅当前任务（loopTask） */
    }
  }
  delay(400);
  Serial.println();
  Serial.println("=== CarKey v" CARKEY_FW_VERSION " ===");
  /* ★ v1.78：上次是不是卡在某个同步蓝牙栈调用上（panic 重启后 RTC 里还留着）。 */
  {
    const char* stuck = hidLastBtCall();
    if (stuck[0]) {
      Serial.printf("[BLE] last stuck call: %s\n", stuck);
      logf("BLE stuck call: %s", stuck);
    }
  }
  /* ★ v1.29：开机先给「连续异常」计数 +1（跑满 60 秒才清零）。
     放在最前面 —— 它只写几个 RTC 变量，不碰任何外设。 */
  bcBootCount();
  Serial.printf("chip=%s cores=%d flash=%uMB cpu=%uMHz heap=%u\n",
                ESP.getChipModel(), ESP.getChipCores(),
                ESP.getFlashChipSize() / (1024 * 1024),
                (unsigned)getCpuFrequencyMhz(), ESP.getFreeHeap());
  stageMark();                       // 1

  cfgBegin();
  stageMark();                       // 2
  canBegin();                       // TWAI 只读嗅探（listen-only，与钥匙功能互不干扰）

  /* ★ v1.61：先接上「上次没发完的计划」，再决定要不要抑制本次开局。
       ① 有剩余步骤  ⇒ 接着发，不抑制
       ② 没有剩余步骤，且复位前手机就是连着的 ⇒ 抑制 60 秒（一发都不发）
       ③ 没有剩余步骤，但开机 5 秒内手机连上 ⇒ 同样抑制（在 loop 里判定）
     真断电上电（POWERON）完全不受影响，正常走近照常解锁。 */
  g_bootSoft = bootIsSoftReset();
  bool rtcValid = (g_pMagic == PLAN_MAGIC);
  bool preLinked = rtcValid && (g_pLink & 1);
  g_bootHadPlan = planRestore();
  /* ★★★ 2026-12-14（真机 2.1.9：「蓝牙链路连上了但没解锁」）：
     现象：`boot: reset while linked -> suppress 60s`，然后两次走近都是
     `ARRIVE suppress left=55s / 21s` —— 不是没判到 ARRIVE，是被这个「重启保护」压掉了。
     这段保护的本意是：**带着链路崩溃/被看门狗打死**之后，别一恢复就把人当成「刚走到」
     （可能人还在车里）。但 `ESP.restart()`（OTA 完成 / A:reboot / 恢复出厂）也会带着
     手机链路重启 —— 于是**每次刷完固件，接下来 60 秒内走近都不解锁**，用户看到的就是
     「升级成功，但走进去不解锁」。
     现在按复位原因区分：只有 panic / WDT / 掉电这类**非主动**重启才抑制；
     软件重启（ESP_RST_SW）直接放行。 */
  esp_reset_reason_t rr = esp_reset_reason();
  bool softReboot = (rr == ESP_RST_SW);
  if (!g_bootHadPlan && g_bootSoft && preLinked && !softReboot) {
    g_bootSuppressUntil = millis() + BOOT_SUPPRESS_MS;
    logAdd("boot: crash while linked -> suppress 60s");
    traceAdd("BOOT suppress (crash)");
  } else if (softReboot && preLinked) {
    logAdd("boot: soft reset while linked -> no suppress");
  }
  if (g_pMagic != PLAN_MAGIC) {   // 首次上电：把快照区初始化成有效状态
    g_pMagic = PLAN_MAGIC;
    g_pLink = 0;
    g_pN = 0;
    g_pIdx = 0;
  }
  logf("BOOT soft=%d hadPlan=%d preLink=%d suppress=%us",
       g_bootSoft ? 1 : 0, g_bootHadPlan ? 1 : 0, preLinked ? 1 : 0,
       (unsigned)(g_bootSuppressUntil ? BOOT_SUPPRESS_MS / 1000 : 0));

  proxBegin();
  stageMark();                       // 3
  bctlBegin();
  stageMark();                       // 4
  bleBegin();
  stageMark();                       // 5
  hidBegin();      // 必须排在 bleBegin 之后：共用同一个 BLEDevice/BLE 协议栈
  stageMark();                       // 6
  authWinBegin();  // v1.51：BOOT 键 + 指示灯（认证窗口）
  stageMark();                       // 7

  /* ★★★ v2.2.5.1：上电预热交给主循环的 bleKeepTick() 统一排。
     以前这里直接 bleSubmit(0) 绕过 g_keepNext 记账：第一次预热失败后
     bleKeepTick 看到 g_keepNext==0，会**立刻**再排一条预热，两次扫描背靠背，
     ESP32-C3 的蓝牙控制器会转死（btController 占满 CPU）→ Interrupt WDT 重启。
     现在首次预热也走 bleKeepTick，g_keepNext 从第一条任务开始就生效，
     失败后真正等 8/30/60/300 秒再试。 */
  /* v1.33：卡死看门狗 —— 优先级 6，比主循环(1)和蓝牙任务(1)都高，
     它们哪怕堵死也不会影响这一条每秒醒一次。栈 3072 够它打一行日志。 */
  xTaskCreatePinnedToCore(hangTask, "hangwd", 4096, nullptr, 6, nullptr, 0);
  stageMark();                       // 8

  logf("boot reason=%d heap=%u cpu=%u", (int)esp_reset_reason(), ESP.getFreeHeap(),
       (unsigned)getCpuFrequencyMhz());
  /* ★★★ v1.29：上一轮死在哪一步。
     last= 阶段号（见 logbuf.h 的 BC_*），heap=那一刻剩多少堆，
     ms=那一刻开机多久，streak=连续几次没活过一分钟。
     只要这里是 last=13 heap=xxxx ms=5400 streak=2 这种，就能直接对上代码。 */
  logf("LAST stage=%u heap=%u ms=%u streak=%u",
       (unsigned)bcLastStage(), (unsigned)bcLastHeap(),
       (unsigned)bcLastMs(), (unsigned)bcCrashStreak());
  /* ★ v1.30：最后 16 个动作，跨任务混排。看到的是「复位前那一刻各任务在干什么」，
     而不是只有一个不知道谁写的 stage 号。 */
  bcRingPrint();
  /* ★ v1.31：崩溃现场补充信息
     SOF = 上次是「栈溢出」结束的，后面就是溢出那条任务的名字（空 = 不是溢出）
     GAP = 最后一次蓝牙 GAP 事件编号（能对上 esp_gap_ble_cb_event_t 的枚举）
     HWM = 各类回调自报的栈水位最小值（字节，越接近 0 越危险） */
  logf("SOF=%s GAP=%u", bcSofGet(), (unsigned)bcGapGet());
  {
    String h = bcHwmLine();
    logAdd(h.c_str());
  }
  bcSrcPrint();   // v1.32：四个任务各自的最后一笔（不会被主循环刷掉）
  /* ★ v1.33：上一轮如果是「卡死」而不是崩溃，这一行才有内容。
     a=主循环心跳 b=蓝牙任务心跳 c=卡死被记录时的秒数。 */
  {
    String hh = bcHangLine();
    logAdd(hh.c_str());
  }
  logf("chain acts=0x%02X order=%u gap=%u recheck=%u ustart=%d/%u/%02X legacy=%d",
       cfgLockActs(), (unsigned)cfgLockOrder(), (unsigned)cfgStepGapMs(),
       (unsigned)cfgLockRecheckSec(), cfgUnlockStart() ? 1 : 0,
       (unsigned)cfgUnlockStartMs(), cfgStartCmd(), cfgLegacy() ? 1 : 0);
  logAdd("READY");
  planStatusCacheRefresh();   // v1.30：先把缓存填上，手机连上来立刻能读到
#if defined(CONFIG_IDF_TARGET_ESP32C3)
  #if defined(CARKEY_LED_PLAIN)
  digitalWrite(8, LOW);            // 灭一下再亮，肉眼能看出"走到 READY 了"
  delay(120);
  digitalWrite(8, HIGH);
  #else
  neopixelWrite(8, 0, 48, 0);
  #endif
#else
  neopixelWrite(48, 0, 48, 0);
#endif
  Serial.println("=== READY ===");
}

/* ── 发射功率（v1.56：统一一个档，取消「在场/不在场」自动切换）────────
   这一档现在就是唯一的「距离旋钮」：连接、广播、扫描、车机链路全用它。
   不再按 present 自动升降 —— 用户要调多远就调多远，行为必须可预期。 */


/* ── v1.46：热点按键已删除 ──────────────────────────────────────────
   用户口径 2026-12-02：「WiFi 彻底删除」。
   以前 BOOT 长按 2 秒开关热点，现在整块 WiFi（AP、射频、HTTP 服务）都不存在了，
   按键没有任何可做的事，连 GPIO0 也不再采样（少一条读引脚的开销）。
   配置 / 日志 / 刷固件全部走 BLE 控制通道（blectl）。 */

void loop() {
  esp_task_wdt_reset();   /* v1.77：喂主循环看门狗（卡死 20 秒会 panic + 重启） */
  /* ★ v1.32：先清延迟日志。
     蓝牙回调里不再做格式化（那里只剩 320 字节栈），只塞记录；
     每 5ms 在这里统一打印，用户看到的日志内容和以前完全一样。 */
  // serial config fallback: UART0 line "P:..." writes NVS directly
  {
    static char sbuf[512];
    static size_t slen = 0;
    while (Serial.available()) {
      int ch = Serial.read();
      if (ch < 0) break;
      if (ch == '\n' || ch == '\r') {
        if (slen > 0) { sbuf[slen] = 0; bctlSerialLine(sbuf); slen = 0; }
      } else if (slen < sizeof(sbuf) - 1) {
        sbuf[slen++] = (char)ch;
      }
    }
  }

  logDrain();
  bcLiveTick(0);          // v1.33：主循环心跳（卡死检测用）
  bcMark(BC_SRC_MAIN, BCM_LOOP);
  proxLoop();
  bcMark(BC_SRC_MAIN, BCM_WIFI_LOOP);
  bctlLoop();             // v1.46：BLE 控制通道（配置/日志/OTA）
  canLoop();              // CAN 只读嗅探：把硬件 RX 队列搬进环形缓冲
  /* v2.2.3：动作链（解锁/锁车）一旦排队或执行，后台车机预热必须让路。
     否则 keep 会在 ARRIVE 计划等待期间抢先补预热，把 BLE job 占死。 */
  bleSetControlPending(!planIdle());
  bleKeepTick();          // 车机长连接保活（掉线自动补偿预热任务）
  /* ★ 2.2.5.16（用户：开机 30 秒扫一遍 RSSI 打到日志）：
     开机满 30 秒且当前没有控车任务时扫 2 秒，只打印诊断，不改任何控车判定。 */
  {
    static bool s_rssiScanDone = false;
    static uint32_t s_rssiWaitLog = 0;
    if (!s_rssiScanDone && millis() >= 30000UL && !bctlOtaActive()) {
      if (!bleBusy() && planIdle()) {
        s_rssiScanDone = true;
        bleRssiScanLog(2000);
      } else if (millis() - s_rssiWaitLog > 5000UL) {
        s_rssiWaitLog = millis();
        logAdd("RSSI scan wait: BLE busy / plan active");
      }
    }
  }
  authWinTick();          // v1.51：BOOT 键采样 + 红绿灯（认证窗口）
  bcMark(BC_SRC_MAIN, BCM_WEB_LOOP);
  bleLoop();
  bcMark(BC_SRC_MAIN, BCM_BLE_LOOP);
  hidLoop();
  bcMark(BC_SRC_MAIN, BCM_HID_LOOP);

  /* ★ v1.30：状态字串在主循环算好，蓝牙读回调只取缓存
     （读回调跑在 3KB 栈的协议栈任务里，算不动 planStatusText） */
  static uint32_t g_statusCacheMs = 0;
  if (millis() - g_statusCacheMs > 400) {
    g_statusCacheMs = millis();
    planStatusCacheRefresh();
  }

  int evt = proxTakeEvent();
  bcMark(BC_SRC_MAIN, BCM_EVT_TAKE);

  /* ★ v1.46：OTA 独占期间不执行任何车控链。
     判定已经冻结（不会有新事件），但「已经在跑的那条链」还会被 planTick 推着走。
     刷固件时发解锁/锁车都是事故，这里直接吞掉。 */
  if (bctlOtaActive()) {
    if (evt != PROX_EVT_NONE) logAdd("evt dropped: ota");
    bcMark(BC_SRC_MAIN, BCM_SLEEP);
    delay(5);
    return;
  }

  /* ★ v1.39：记下「本次开机的第一条可信手机链路」是第几秒连上的。
     ★ v1.61：这也是规则③的判据 —— 软复位后 5 秒内就连上，说明手机本来就在
       旁边，本次开局不开任何指令；5 秒之后才连上，当作真的刚走过来，正常解锁。 */
  if (!g_linkUpAtBoot && hidConnected()) {
    g_linkUpAtBoot = millis();
    logf("link up at boot %ums", (unsigned)g_linkUpAtBoot);
    if (g_bootSoft && !g_bootHadPlan && g_bootSuppressUntil == 0
        && g_linkUpAtBoot <= 5000) {
      g_bootSuppressUntil = millis() + BOOT_SUPPRESS_MS;
      logAdd("boot: link<=5s -> suppress 60s");
      traceAdd("BOOT suppress (5s)");
    }
  }
  /* 每 200ms 记一次「此刻手机在不在」。下次重启后靠它判规则②。 */
  {
    static uint32_t lastLinkMs = 0;
    if (millis() - lastLinkMs > 200) {
      lastLinkMs = millis();
      g_pLink = hidConnected() ? 1 : 0;
    }
  }

  if (evt == PROX_EVT_ARRIVE) {
    Serial.println("[SM] ARRIVE");
    // 联动必须留痕：否则导出的日志里只有「leave win」，看不出到底触没触发
    logf("SM ARRIVE unlockEn=%d", (int)g_cfg.unlockEn);
    traceAdd("ARRIVE link=%us en=%d", (unsigned)proxLinkUpSec(),
             (int)g_cfg.unlockEn);
    if (g_bootSuppressUntil && millis() < g_bootSuppressUntil) {
      /* ★ v1.61：重启前手机就连着、或重启后 5 秒内连上 ⇒ 本次开局不发任何指令。
         窗口内只记日志，窗口一过恢复正常（不影响真正的走近解锁）。 */
      logf("ARRIVE suppress left=%us", (unsigned)((g_bootSuppressUntil - millis()) / 1000));
      traceAdd("ARRIVE -> boot-suppress");
    } else if (!g_cfg.unlockEn) {
      // 关着就不动作
      traceAdd("ARRIVE -> off");
    } else if (millis() < g_holdUntil && (uint32_t)(millis() - g_lockAt) < 2000UL) {
      // ★ 刚上完锁的冷静期：先记下来，等冷静期过了人还在再补解锁，
      //   防止「锁完 0.7 秒链路回连 → 立刻又开」这种自己打自己。
      //   ★ 2026-12-14：只压**锁后 2 秒内**的回连 —— 真正的抖动是链路层的自动回连
      //   （0.5~1.5 秒），而「人走开几秒又回来」是真回来，不该再罚等满 15 秒。
      //   真机现场（2.2.0）：锁完 4.9 秒回来，旧逻辑要等到 15 秒才解锁。
      g_holdPend = true;
      logAdd("ARRIVE hold");
      traceAdd("ARRIVE -> hold %us", (unsigned)((g_holdUntil - millis()) / 1000));
    } else if (!planIdle()) {
      // 上一条链还在跑（典型：刚离开锁完又回头）—— 别把锁车链打断，等它跑完再说
      g_holdPend = true;
      logAdd("ARRIVE busy");
      traceAdd("ARRIVE -> busy");
    } else {
      planArrive();
    }
  } else if (evt == PROX_EVT_LEAVE) {
    Serial.println("[SM] LEAVE");
    /* ★ v1.61：LEAVE 不抑制 —— 抑制只针对「解锁」（误解锁才是危险动作）。
       漏锁会留下没锁的车，所以上锁照发；人真在车里时链路不会断满 15 秒，
       这条几乎不会被误触发。 */
    logf("SM LEAVE lockEn=%d sup=%d", (int)g_cfg.lockEn,
         (g_bootSuppressUntil && millis() < g_bootSuppressUntil) ? 1 : 0);
    traceAdd("LEAVE en=%d", (int)g_cfg.lockEn);
    if (g_cfg.lockEn) {
      g_holdPend = false;
      planLeave();
    }
  }

  /* ★ v1.41：拉门上电 / 踩刹车上电已整体删除（连同车机状态帧订阅）。
     这台设备只做两件事：靠近解锁（可带上电、闪灯）、远离锁车（联动链）。 */

  // 冷静期到点：人还站在车边就补这次解锁（覆盖「锁完马上回头」）
  bool suppressNow = (g_bootSuppressUntil && millis() < g_bootSuppressUntil);
  if (g_holdPend && millis() >= g_holdUntil && planIdle()) {
    /* ★ v1.46：OTA 独占期间不补解锁（刷固件时绝不开门）。 */
    if (proxHeld() || suppressNow) {
      g_holdUntil = millis() + 3000;
      if (suppressNow) { g_holdPend = false; logAdd("hold over -> boot-suppress"); }
    } else {
      g_holdPend = false;
      /* v1.56：判据只剩一条 —— 此刻链路还在。presence 本身就是「链路连续
         在线」，没有旧读数这回事，不需要再验「新鲜/够近」。 */
      if (proxPresent() && g_cfg.unlockEn) {
        planArrive();
        logf("hold over -> unlock link=%us", (unsigned)proxLinkUpSec());
      } else {
        logf("hold over -> drop present=%d", (int)proxPresent());
      }
    }
  }

  planTick();

  /* ★ v1.56：车控链执行期间冻结判定。
     冻结的作用：连车机/认证要占射频，手机链路可能丢几个连接事件 —— 不冻结
     就会被判成「人走了」，操作完立刻锁车。释放时计时基准重置到当前。

     ★★★ v1.62（2026-12-03 21:14「反复解锁锁车」）：
     原来这里在链一结束就 bleReleaseLink()，主动断开车机链路。实测（1203 日志）
     这个动作会在 100ms 内把**手机那条 HID 连接一起带走**：

       215.6 PLAN chain done
       215.7 phone gone EE:F6  r=0x16   ← 车机
       215.7 phone gone 60:83  r=0x16   ← 手机（4 秒前刚连上）
       215.7 link down -> 5s 后 LEAVE -> 锁车 -> 重连 -> ARRIVE -> 解锁 -> 又断

     三次解锁/锁车循环全部卡在同一点；而 30~97 秒那段没有控车，链路稳定 86 秒。
     所以「省一条空闲车机链路」的电，换来的是整条在场判定被反复打断，不值。
     现在不再主动断，交给 keepIdleMs 超时回收（见 ble_key.cpp）。 */
  {
    static bool lastHold = false;
    bool holdWant = !planIdle() || bctlOtaActive();
    if (holdWant != lastHold) {
      lastHold = holdWant;
      proxSetHold(holdWant);
    }
  }
  bcMark(BC_SRC_MAIN, BCM_PLAN_TICK);

  /* ★ 2.2.9：定时兜底重启 —— 运行满 24 小时，且连续安静 10 分钟。
     安静 = 无手机链路 / 不在离开窗 / 无 OTA / 无配对窗口 / 无控车动作链 /
            距最近一次门把手或上电动作 >= 10 分钟 / 车辆非上电或行驶状态。
     49 天 millis() 回绕前就会执行；到点先打日志再延时重启。 */
  {
    static uint32_t s_quietSince = 0;
    static bool s_quietInit = false;
    uint32_t now = millis();
    if (!s_quietInit) {
      s_quietInit = true;
      s_quietSince = now;
    }
    int8_t pwr = canPwrState();
    bool busyNow = hidConnected() || proxPresent() || proxLeaving() ||
                   hidPairWindowActive() || bctlOtaActive() ||
                   planBusy() || bleControlPending() ||
                   canBusy() || canActAgeMs() < SCHED_REBOOT_QUIET_MS ||
                   pwr == 1 || pwr == 2;
    if (busyNow) s_quietSince = now;
    if (now >= SCHED_REBOOT_UPTIME_MS &&
        (uint32_t)(now - s_quietSince) >= SCHED_REBOOT_QUIET_MS && !busyNow) {
      logf("sched reboot up=%lus quiet=%lus heap=%u minh=%u pwr=%d",
           (unsigned)(now / 1000UL),
           (unsigned)((now - s_quietSince) / 1000UL),
           (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap(), (int)pwr);
      logDrain();
      delay(80);
      ESP.restart();
    }
  }

  if (millis() - g_lastBeat > 30000) {
    g_lastBeat = millis();
    bcMark(BC_SRC_MAIN, BCM_HB);
    // 心跳带上决策状态：拔掉串口之后，网页「查看日志」也能看出它当时在想什么
    /* ★ v1.29：心跳带上空闲堆与最小堆。
       如果是「跑一会儿堆被吃光」导致的 panic，minh 那一列会先掉到很低。
       minh 只增不减（ESP.getMinFreeHeap），是整段开机过程的最低水位。 */
    logf("HB p=%d lv=%d lk=%u pl=%d/%d car=%d c=%d a=%d lnk=%d h=%u minh=%u",
         (int)proxPresent(), (int)proxLeaving(), (unsigned)proxLinkUpSec(),
         (int)g_planTag, (int)g_planIdx, (int)bleLinked(), hidPeerCount(),
         hidAdvOn() ? 1 : 0, hidLinkCount(),
         (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());
    Serial.printf("[HB] heap=%u present=%d link=%us peers=%d\n",
                  ESP.getFreeHeap(), proxPresent(), (unsigned)proxLinkUpSec(), hidPeerCount());
    /* ★ v1.30：三条关键任务的栈水位（剩余字节，越接近 0 越危险）。
       panic 如果是栈溢出，这里会先掉到几百字节以内 —— 这是不用串口也能看出来的唯一证据。
       btc = 蓝牙协议栈回调任务（栈只有 3072，我们的读/写/扫描回调都跑在它上面）。 */
    {
      TaskHandle_t hb = xTaskGetHandle("blejob");
      TaskHandle_t ht = xTaskGetHandle("BTC_TASK");   // v1.55：IDF 4.4 里叫 BTC_TASK，之前写成小写一直是 0
      TaskHandle_t hl = xTaskGetHandle("loopTask");
      logf("HW loop=%u btc=%u ble=%u",
           (unsigned)(hl ? uxTaskGetStackHighWaterMark(hl) : 0),
           (unsigned)(ht ? uxTaskGetStackHighWaterMark(ht) : 0),
           (unsigned)(hb ? uxTaskGetStackHighWaterMark(hb) : 0));
      /* v1.31：这条才是真管用的 —— 每类回调自己量的栈水位（不依赖任务名） */
      bcHwmAuto(0);
      {
        String h = bcHwmLine();
        logAdd(h.c_str());
      }
    }
    /* 活过第一个心跳（30 秒）就算「站住了」，把连续崩溃计数清零。
       取 30 秒而不是 60：崩溃现场都在 5~6 秒，30 秒足够区分。 */
    if (bcCrashStreak() != 0) bcCleanBoot();
  }

  /* v1.31：标一下「主循环要睡 5ms 了」。如果崩溃现场最后一条是 M:sleep，
     说明崩的是别的任务（主循环当时什么都没在做）。 */
  bcMark(BC_SRC_MAIN, BCM_SLEEP);
  delay(5);
}

String planStatusText() {
  char l[200];
  uint32_t holdLeft = (int32_t)(g_holdUntil - millis()) > 0
                          ? (g_holdUntil - millis()) / 1000
                          : 0;
  /* ★ v1.24：末尾两个字段给 App 换算时间 ——
       up = 当前开机秒（App 读到这一刻的手机时间减去它 = 开机零点）
       e  = 环里最新一条事件的序号（App 用来判断"有没有新东西"，不必逐行比文本）
     ★ v1.56：br/ba/n/f 四个信号字段删除（不再获取任何信号值），
       换成 lk= 链路已在线秒数、st= 解锁稳定时间、lv= 离开窗。 */
  snprintf(l, sizeof(l),
           "v=1.56 p=%d lv=%d lk=%u st=%u win=%u hold=%u pl=%d/%d/%d car=%d c=%d b=%d k=%s up=%u e=%u",
           (int)proxPresent(), (int)proxLeaving(), (unsigned)proxLinkUpSec(),
           (unsigned)cfgUnlockStabSec(), (unsigned)cfgLeaveSec(), (unsigned)holdLeft,
           (int)g_planTag, (int)g_planIdx, (int)g_planN,
           (int)bleLinked(), hidPeerCount(), hidBonds(), hidKeysHex().c_str(),
           (unsigned)(millis() / 1000), (unsigned)g_traceNext - 1);
  String out(l);

  /* ★★ v1.25 关键修复（用户 2026-12-01「你可能做了，但是没有显示」）★
     ────────────────────────────────────────────────────────────────────
     旧写法是「超过 460 字节就从尾部截」(`substring(len-460)`)。头行 + 10 条
     踪迹实测约 470~520 字节，一超就把**头行**（含 up= e=）切掉了 ——
     App 拿不到 up= 就按「旧固件、宁可不标」整帧跳过，于是波形上一根动作线
     都不出现，看着就像功能没做。

     现在改成：头行无条件保留，只从**最旧的**踪迹往回裁，总长压在 460 以内
     （MTU 517 → 单次读 514 字节，留 50 字节余量）。宁可少两条旧踪迹，
     也不能丢头行。 */
  const int BUDGET = 460;
  String lines[TRACE_LINES];
  int cnt = 0;
  for (uint8_t k = 0; k < g_traceN && cnt < TRACE_LINES; k++) {
    uint8_t i = (g_traceHead + TRACE_LINES - g_traceN + k) % TRACE_LINES;
    char line[96];
    snprintf(line, sizeof(line), "#%u@%u %s",
             (unsigned)g_traceSeq[i], (unsigned)(g_traceMs[i] / 1000), g_trace[i]);
    lines[cnt++] = String(line);
  }
  int budget = BUDGET - (int)out.length();
  int from = cnt;                       // 从最新一条往回装
  while (from > 0) {
    int need = (int)lines[from - 1].length() + 1;
    if (need > budget) break;
    budget -= need;
    from--;
  }
  for (int k = from; k < cnt; k++) {
    out += '\n';
    out += lines[k];
  }
  return out;
}

/* ★★★ v1.30：配置特征读回调的缓存副本（详见 plan.h 的注释）
   主循环每 400ms 刷一次；蓝牙回调里只 memcpy，不再跑 planStatusText。 */
static char g_statusCache[480] = {0};

void planStatusCacheRefresh() {
  String s = planStatusText();
  size_t n = s.length();
  if (n > sizeof(g_statusCache) - 1) n = sizeof(g_statusCache) - 1;
  memcpy(g_statusCache, s.c_str(), n);
  g_statusCache[n] = 0;
}

const char* planStatusCached() { return g_statusCache; }

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.33：卡死看门狗（只管「谁不动了」，不碰控车逻辑）
   ─────────────────────────────────────────────────────────────────────
   为什么需要它：21:22 那份日志的上一轮是 `boot reason=7`（看门狗复位），
   但 38 秒里一个面包屑都没有 —— 崩溃和卡死的区别就在这。
   卡死时主循环不转，App 那边就永远是「已连接但什么都不响应」，用户只能断电。
   这里每秒看一次两个心跳：主循环 10 秒不动、蓝牙任务 20 秒不动 ⇒ 记名，
   再等 20 秒还不恢复 ⇒ 主动重启（比等看门狗快，而且下次开机带原因）。
   阈值说明：蓝牙任务一次完整控车链（连接 2.5s + 认证 3s + 回执 3s，含重试）
   实测 5~8 秒，给到 20 秒不会误判。空闲时任务每 0.5 秒跳一次心跳。
   ══════════════════════════════════════════════════════════════════════ */
static void hangTask(void*) {
  uint32_t lastMain = 0, lastJob = 0;
  int stallMain = 0, stallJob = 0;
  bool notedMain = false, notedJob = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    uint32_t a = bcLiveGet(0), b = bcLiveGet(1);
    if (a == lastMain) { if (stallMain < 600) stallMain++; } else { lastMain = a; stallMain = 0; notedMain = false; }
    if (b == lastJob)  { if (stallJob  < 600) stallJob++;  } else { lastJob  = b; stallJob  = 0; notedJob  = false; }

    if (!notedMain && stallMain >= 10) {
      notedMain = true;
      logf("HANG main stalled %ds", stallMain);
      bcHangSet(0, a, b, (uint32_t)(millis() / 1000));
    }
    /* ★ v1.56：job 阈值放宽。一条完整的车控链（建链 1.5s + 认证 3s + 多帧
       3s + 重试）合法就能跑到 20 秒以上，按 20 秒判「卡死」会在一半的
       操作里重启设备 —— 用户看到的就是「隔一阵自己重启一次」。
       现在只有真堵死（90 秒一个心跳都没有）才重启，中间只记名不动作。 */
    if (!notedJob && stallJob >= 45) {
      notedJob = true;
      logf("HANG job stalled %ds", stallJob);
      bcHangSet(1, a, b, (uint32_t)(millis() / 1000));
    }
    /* 主循环 40 秒不动 = 真的死了（它每秒必跳一次），照旧重启。
       重启后日志第一段会有 HANG=main/job，能直接看出是卡在哪条任务。 */
    if (stallMain >= 40 || stallJob >= 90) {
      /* ★ v2.2.5.2：恢复 2.1.2 的保护 —— 配对窗口开着或者还没指定手机时，
         看门狗不要自动重启。否则按 BOOT 打开窗口后，车机预热/BLE 卡住 90 秒，
         设备会把刚打开的配对窗口一起重启掉，手机端表现就是"搜不到/配不上"。 */
      if (hidPairWindowActive() || !hidTrustSet()) {
        if (!notedJob) {
          notedJob = true;
          logAdd("HANG(warn) pair window/locked, no restart");
        }
        delay(200);
        continue;
      }
      logAdd("HANG too long -> restart");
      delay(50);
      ESP.restart();
    }
  }
}

/* ══════════════════════════════════════════════════════════════════════
   ★ v1.31：接管 FreeRTOS 的栈溢出钩子（libfreertos.a 里它是 weak，我们覆盖）
   ─────────────────────────────────────────────────────────────────────
   栈溢出这一类 panic，ESP-IDF 只会往串口打一行「A stack overflow in task X」，
   用户不接串口就永远看不到。这里在复位之前先把任务名写进 RTC，
   下次开机日志第一段就会多出 `SOF=<任务名>`，一眼就知道是谁溢出的。
   ══════════════════════════════════════════════════════════════════════ */
extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask, char* pcTaskName) {
  (void)xTask;
  bcSofName(pcTaskName);
  abort();   // 交给 panic 处理器复位；RTC 里已经有任务名了
}
