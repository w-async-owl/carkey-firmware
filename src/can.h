#pragma once
#include <Arduino.h>

/* ══════════════════════════════════════════════════════════════════════
 * can.h —— TWAI（CAN 2.0）只读嗅探
 * ──────────────────────────────────────────────────────────────────────
 * 设计约束（很重要）：
 *   · 只用 LISTEN_ONLY 模式：不回 ACK、不发错误帧、不参与仲裁 ——
 *     对车来说这台设备就是个哑巴监听，物理上不可能干扰总线；
 *   · tx_io = TWAI_IO_UNUSED：**连 TX 脚都不分配**，从根上杜绝误发；
 *   · 只占一个 RX 引脚（默认 GPIO5）。
 *
 * 接线（只读）：
 *   TJA1057 VCC=5V, GND=GND, CANH/CANL 接总线
 *   TJA1057 RXD ──[10k/20k 分压]──> C3 GPIO5     ← 必须分压，TJA1057 是 5V 器件
 *   TJA1057 TXD ── 不接（内部上拉 = 隐性电平）
 *   C3 的 TX 脚不用
 * ══════════════════════════════════════════════════════════════════════ */

/** 安装并启动 TWAI（listen-only）。失败只记日志、不影响钥匙功能。 */
void canBegin();

/** 主循环里调用：把硬件队列里的帧搬进环形缓冲（非阻塞）。 */
void canLoop();

/** 当前速率（kbps） */
uint32_t canSpeedKbps();

/** 改速率（125/250/500/1000）；其它值忽略。返回是否生效。 */
bool canSetSpeed(uint32_t kbps);

/** 运行时改 RX 引脚（0~10 / 20 / 21）；返回是否生效 */
bool canSetRxPin(int pin);

/** 最近 N 帧，纯文本每行一帧（串口用）："<ms> 0xID [dlc] xx xx ..." */
String canDumpText(uint16_t n);

/** 状态 + 每 ID 统计（JSON，给 Q:canstat 用） */
String canStatJson();

/** 清空环形缓冲与统计 */
void canClear();

/** 自安装以来收到的总帧数（用于判断"到底有没有接到数据"） */
uint32_t canRxCount();

/** 门把手触发开关：bit0 主驾(默认开) / bit1 副驾(默认关) */
bool canSetDoorMask(uint8_t m);
uint8_t canDoorMask();

/** true = 硬件过滤全放行（仅接线排查用） */
bool canSetAllFrames(bool on);

/** 去抖窗口（ms，50~5000，默认 150） */
bool canSetDebounce(uint32_t ms);

/** 提交一条控车指令后调用：等 0x407 回读确认（lock=true 表示等上锁） */
void canArmConfirm(bool lock);

/* ── 解锁后自动上电（v1.73）───────────────────────────────────────────
   两路触发，都要求「锁状态已知且已解锁」才发指令（车锁着不能自己上电）：
     · 主驾开门：0x4FE data[0]，(b & 0x0C) == 0x04 为开（0x88 关 / 0x84 开）
     · 踩刹车  ：0x342 data[1] = 刹车深度 0~100%，超过阈值算踩下（默认 8%）
   上电指令默认 0x03（开空调）—— 这台老车发开空调就上电；可用 pwrCmd 改。 */
bool canSetDoorPwr(bool on);
bool canDoorPwr();
bool canSetBrakePwr(bool on);
bool canBrakePwr();
bool canSetBrakePct(uint8_t pct);      /* 1~60 */
uint8_t canBrakePct();
bool canSetPwrCmd(uint8_t cmd);        /* 只接受 0x02 启动 / 0x03 开空调 */
uint8_t canPwrCmd();

/* ── v2.05：0x36E 电源/启动状态（用户实车采样）────────────────────────
   8 字节：`02 80 50 00 00 21 xx xx` = 下电/锁车
           `02 80 00 00 00 22 xx xx` = 通电、未启动（上电后 2~3 秒稳定）
           `02 80 00 00 A4 22 xx xx` = 已启动（启动瞬间就变）
   判据：d[2] 50/00 阶段；d[4] 00/A4 启动位；d[5] 21/22 电源位。
   自动上电现在是：触发（开门/刹车）→ **确认 0x36E 不是「已启动」**
   （未通电 / 通电未启动 两种都放行）→ 发 `pwrCmd` → PWR_OK_MS 内看到 A4 算成功；
   一旦已启动就**不再重复触发**，直到再看到「下电」才复位成新的一轮。 */
/* -1 未知 / 0 下电 / 1 通电未启动 / 2 已启动（可用 canPwrStateName() 取字符串） */
int8_t   canPwrState();
const char* canPwrStateName();
uint32_t canPwrSeen();       /* 累计收到的 0x36E 帧数 */
uint32_t canPwrAgeMs();      /* 距最近一帧 0x36E 的毫秒数（0 = 从未收到） */
bool     canPwrDone();       /* 本轮已启动（等下次下电复位） */
bool     canPwrWant();       /* 有触发在等「通电未启动」 */
/* 2.2.9：动作链忙 / 距最近一次控车动作的毫秒数（重启安全与静默判定用） */
bool     canBusy();
String   canBusyWhy();   /* 2.2.10：busy 明细，日志定位用 */
uint32_t canActAgeMs();
/* 启动前置门控（默认 true）：false = 回到「触发即发」的老行为（兜底用） */
bool canSetPwrGate(bool on);
bool canPwrGate();

/** 锁车后下电（v1.74）：0x407 翻到「已锁」的上升沿发 0x08 关空调。 */
bool canSetLockOff(bool on);
bool canLockOff();
uint32_t canOffCount();

/** 2.2.5.15：已解锁时按门把手微动锁车前，先发熄火(0x09)/老钥匙关空调(0x08)，
    等动作链间隔后再发锁车。2.2.7 增加总开关 doorPreEn，总开关打开后子开关才可用。 */
bool canSetDoorPreEn(bool on);
bool canDoorPreEn();
bool canSetDoorPreOff(bool on);
bool canDoorPreOff();

/** v1.83 隔离开关：true = canLoop 只数帧、不做任何处理（台面排查用）。 */
bool canSetSkipProc(bool on);
bool canSkipProc();

/** v1.86 台面 ACK 模式：true = TWAI 用 NORMAL（只回 ACK，不发数据帧）。
    台面上只有分析仪一个发送方时必须打开，否则没人 ACK，对端无限重传。
    ⚠ 上车前必须关回 false（只读）。 */
bool canSetNormalMode(bool on);
bool canNormalMode();

/** v1.87 500k 采样点：80 = 车上（默认，20TQ）/ 87 = 台面对齐分析仪的 87.5%（16TQ） */
bool canSetSamplePoint(uint8_t pct);
uint8_t canSamplePoint();

/* ── 0x407 锁状态只读接口 ────────────────────────────────────────────
   只有收到 data[0] ∈ {AA, A9, 55} 的 0x407 才算「已知」：
     AA/A9 = 已锁（A9 是锁着从车内拉主驾门）  55 = 已解锁
   其它值、以及一帧都没收到时 known=false，locked 无意义。
   锁着且车机休眠时可能长时间收不到 0x407 —— 所以这里**不判断新鲜度**，
   调用方要新鲜度就自己看 canLockAgeMs()。 */
bool     canLockKnown();
bool     canLocked();
uint32_t canLockSeen();      /* 累计收到的 0x407 帧数 */
uint32_t canLockAgeMs();     /* 距最近一帧 0x407 的毫秒数（从未收到 = 0） */

/** 记下当前每 ID 的最后一帧作为基线 */
void canMark();

/** 列出与基线不同的 ID（新旧数据并列），用来找锁状态帧 */
String canChangedText();
