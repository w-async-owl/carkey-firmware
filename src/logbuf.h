#pragma once
#include <Arduino.h>

// 环形短日志：只留最近几十条，掉电即失（够定位"慢在哪一步/为什么没连"）
void logAdd(const char* s);
void logf(const char* fmt, ...);
String logDump();
/* v1.46：直接写进调用方的缓冲，避免为了 19KB 日志在堆上拼一个临时 String
   （读日志是反复动作，每次都分配 19KB 会把堆打碎）。 */
size_t logDumpTo(char* dst, size_t cap);

/* ★ v1.46：OTA 期间静默。刷固件时主循环每一拍都要写 flash，
   往环形缓冲写日志只会拖慢 BLE 收片，最后丢片重传。 */
void logSetQuiet(bool on);
bool logQuiet();
void logClear();

/* ★ v1.63：把环形日志实时镜像到串口 / 整段打印
   原来 logAdd 只存 RAM，串口什么都看不到，车上排障只能靠 Q:log。 */
void logSetLive(bool on);
bool logLive();
void logPrintAll();

/* ★★★ v1.29（2026-12-01「他现在反复重启，我没办法了」）：
   崩溃前最后一步 —— 面包屑。
   环形日志在 RAM 里，panic 一复位就整块没了，所以之前只能看到 boot reason=4，
   看不到「死在哪个动作」。这里把阶段号 + 当时的空闲堆写进 RTC 保留内存
   （软件复位不清），下次开机第一行就打出来。零风险，不加任何阻塞。 */
enum {
  BC_NONE      = 0,
  BC_BOOT      = 1,
  BC_JOB_IN    = 10,   // bleTask 接到任务
  BC_SCANNED   = 11,   // 扫完广播
  BC_CONNECTED = 12,   // 车机链路连上
  BC_NOTIFY    = 13,   // notify 订阅完成
  BC_WAKE_SENT = 14,   // 唤醒帧已写
  BC_WAIT_RAND = 15,   // 等随机数
  BC_RAND      = 16,   // 收到随机数
  BC_AUTH_SENT = 17,   // 认证帧已写
  BC_AUTH_OK   = 18,   // 认证通过
  BC_CMD_SENT  = 20,   // 控车帧已写
  BC_ACK       = 21,   // 收到 0x24 回执
  BC_DONE      = 22,   // 任务正常收尾
  BC_IDLE      = 30    // 空闲循环（跑满 60 秒后会置 clean）
};
/* ★★★ v1.30（2026-12-01 第二轮）：「最后一步」不够用了。
   v1.29 只记一个 stage，结果四次崩溃都是 stage=18 —— 那只说明**蓝牙任务**最后
   做到「认证通过」，完全看不出真正崩在哪。因为崩的可能根本是别的任务。
   这里改成环形队列：每个任务各自往同一个环里塞 (来源, 动作, 毫秒)，
   复位后能看到**时间上最后 16 个动作的先后顺序**，跨任务混排。
   仍然是几条赋值，不加锁、不分配、不阻塞。 */
#define BC_SRC_MAIN 0
#define BC_SRC_BLE  1   // blejob 任务
#define BC_SRC_BTC  2   // 蓝牙协议栈回调（BTC，栈只有 3KB）
#define BC_SRC_WEB  3   // HTTP / WiFi 事件

enum {
  BCM_LOOP = 1, BCM_WIFI_LOOP, BCM_WEB_LOOP, BCM_BLE_LOOP, BCM_HID_LOOP,
  BCM_EVT_TAKE, BCM_DOOR_BRAKE, BCM_PLAN_TICK, BCM_HB, BCM_SLEEP, BCM_BTN,

  BCB_JOB_IN = 20, BCB_SCAN_START, BCB_SCAN_DONE, BCB_CONN, BCB_SVC,
  BCB_NOTIFY, BCB_WAKE, BCB_WAIT_RAND, BCB_RAND, BCB_AUTH_SENT, BCB_AUTH_OK,
  BCB_CMD_SENT, BCB_ACK_WAIT, BCB_ACK_GOT, BCB_DONE, BCB_RET,

  BCT_NOTIFY = 40, BCT_SCAN_CB, BCT_GATTS_CONN, BCT_GATTS_DISC,
  BCT_CFG_READ, BCT_CFG_WRITE, BCT_ADV,

  BCW_REQ = 60, BCW_ROOT, BCW_STATUS, BCW_LOG, BCW_SCAN, BCW_ACTION,
  BCW_CONFIG, BCW_OTA, BCW_WIFI_EVT, BCW_AP_ON, BCW_AP_OFF
};

void bcMark(uint8_t src, uint8_t code);   // 往环里记一笔（跨复位保留）
void bcRingPrint();                       // 开机时把环里最后 16 笔打进日志

/* ★ v1.31：两个「只在崩溃时才有值」的现场记录
   - bcSofName：栈溢出钩子里写下的任务名（FreeRTOS 的钩子是 weak，被我们覆盖）
   - bcSetGapEvt / bcGapEvt：最后一次蓝牙 GAP 事件的编号 */
void bcSofName(const char* name);
const char* bcSofGet();
void bcSetGapEvt(uint32_t e);
uint32_t bcGapGet();

/* ★ v1.31：分任务的「栈最深用到哪」——在回调里自己量，不依赖任务名。
   槽位见 logbuf.cpp 的 bcHwmName()。hwm 传 uxTaskGetStackHighWaterMark(NULL)。 */
void bcHwm(uint8_t slot, uint32_t hwm);
void bcHwmAuto(uint8_t slot);   // 每秒最多量一次，量的是「当前任务」
String bcHwmLine();

/* ★★★ v1.32（2026-12-01「突然断开了」）：蓝牙回调里不许再做任何格式化。
   ─────────────────────────────────────────────────────────────────────
   v1.31 的 HWM 行把真相量出来了：`gap=320 cfgRd=320 conn=320` ——
   协议栈任务 btc_task 总共 3072 字节，进到我们的回调入口**只剩 320 字节**。
   而一次 logf() = char[80] + vsnprintf + logAdd 里再 snprintf(92)，
   保守要 300~400 字节栈 ⇒ 在回调里调 logf 就是自杀。
   崩的时候 `SOF=` 是空的（不是 FreeRTOS 钩子），而 `GAP=8` 正好是
   ESP_GAP_BLE_AUTH_CMPL_EVT —— 就是认证完成里那行 logf 把栈踩穿了，
   硬件栈溢出看门狗立刻 panic，连钩子都来不及走。

   所以：回调只往一个小环里塞 (码, 6 字节地址, 两个参数)，
   格式化统一回到主循环做（主循环栈 8KB，随便花）。 */
enum {
  DL_AUTH_OK = 1, DL_AUTH_FAIL, DL_AUTH_NOENT, DL_KEY_MISS,
  DL_PEER_GONE, DL_PEER_LINK, DL_PEER_FOREIGN, DL_ADV_FAIL, DL_BLE_AP,
  DL_WIFI_JOIN, DL_WIFI_LEFT
};
void logDefer(uint8_t code, const uint8_t* bda, uint8_t x, uint16_t aux);
void logDrain();                    // 主循环每拍调用：把延迟日志格式化进环
void bcSrcPrint();                  // 开机打印「每个任务最后一笔动作」

/* ★★★ v1.33（2026-12-01「远离车辆时没问题」）：
   ─────────────────────────────────────────────────────────────────────
   21:22 那份日志里上一轮复位是 `boot reason=7`（**看门狗**，不是 panic），
   而且 38 秒里所有任务一笔面包屑都没留下 —— 那不是崩溃，是**卡死**：
   某个任务堵在一个永不返回的 BLE 调用里，把整机拖到看门狗复位。
   卡死和崩溃不一样：崩溃有 GAP/栈水位可查，卡死什么都不留。
   所以这里补三样纯观测的东西：
     bcLiveTick/bcLiveGet —— 主循环和蓝牙任务各自每秒跳一次心跳；
     bcHangSet/bcHangLine  —— 谁心跳停了就写进 RTC，下次开机第一段打出来。 */
void bcLiveTick(uint8_t slot);        // 0=主循环 1=蓝牙任务
uint32_t bcLiveGet(uint8_t slot);
void bcHangSet(uint8_t who, uint32_t a, uint32_t b, uint32_t c);
String bcHangLine();                  // "HANG=-" 或 "HANG=job a=.. b=.. c=.."（打完自清）

void bcSet(uint8_t stage);          // 记一步（stage + 当前堆）
uint8_t  bcLastStage();
uint32_t bcLastHeap();
uint32_t bcLastMs();
uint8_t  bcCrashStreak();           // 连续「没跑满 60 秒就复位」的次数
void bcBootCount();                 // 开机时调用：计数 +1
void bcCleanBoot();                 // 跑够了，清零崩溃计数
