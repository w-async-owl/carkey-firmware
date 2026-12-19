#include "logbuf.h"
#include <stdarg.h>
#include <string.h>
#include <esp_attr.h>

/* ★ v1.25（用户 2026-12-01「日志功能会不会特别耗电？不耗电就做日志记录和导出」）
   200 条 × 92 字节 ≈ 18.4 KB，全部在 RAM 里。写 RAM 不额外耗电（就是几条指令），
   也不会像写 flash 那样有擦写寿命问题、不会在写的时候拉高电流。
   只有用户主动点「导出」时才把这些字节读出来 —— 不导出就完全不产生任何射频或存储动作。
   200 条按实战频率（一次进出车 10~20 条）够回看最近十几次行程。 */
#define LOG_LINES 200
#define LOG_COLS  92

static char g_line[LOG_LINES][LOG_COLS];
static volatile int g_head = 0;    // 下一条写入位置
static volatile int g_count = 0;
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
/* v1.46：OTA 期间日志静默。写 flash 每片都要关 cache，这时再往环形缓冲
   写日志只是白占 CPU，还会把主循环拖慢导致 BLE 丢包。 */
static volatile bool g_quiet = false;

void logSetQuiet(bool on) { g_quiet = on; }
bool logQuiet() { return g_quiet; }

static bool g_mirror = true;    /* ★ 默认开：环形日志实时镜像到串口（LOGLIVE=0 关） */

void logSetLive(bool on) { g_mirror = on; }
bool logLive() { return g_mirror; }

void logAdd(const char* s) {
  if (!s) return;
  if (g_quiet) return;      // v1.46：OTA 期间静默，主循环只服务 flash
  portENTER_CRITICAL(&g_mux);
  int i = g_head;
  // [   123.4] 前缀，方便看"卡了几秒"
  uint32_t ms = millis();
  snprintf(g_line[i], LOG_COLS, "[%6lu.%01lu] %.70s",
           (unsigned long)(ms / 1000), (unsigned long)((ms % 1000) / 100), s);
  g_head = (i + 1) % LOG_LINES;
  if (g_count < LOG_LINES) g_count++;
  portEXIT_CRITICAL(&g_mux);
  /* v1.63：实时镜像到串口（g_quiet 已在函数开头挡掉）
     ★ v1.76：**绝不能无条件 println**。USB CDC 缓冲满时 write 会阻塞，
     主循环就死在一条日志上（真机「串口和蓝牙一起静默」就是这么来的）。
     先看还有没有地方，写不下就丢这条 —— 日志丢一行无所谓，主循环不能死。 */
  if (g_mirror) {
    size_t n = strlen(g_line[i]) + 2;     /* +2 给 "\r\n"：HWCDC 是逐字节写，少算就会断行 */
    if (Serial.availableForWrite() >= (int)n) {
      Serial.println(g_line[i]);
    }
  }
}

void logf(const char* fmt, ...) {
  char b[80];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof(b), fmt, ap);
  va_end(ap);
  logAdd(b);
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.32：延迟日志（给蓝牙回调用）
   ─────────────────────────────────────────────────────────────────────
   写的一端：蓝牙协议栈任务，栈只剩 320 字节 —— 这里只做几次赋值和一次
   6 字节 memcpy，不调 printf、不碰 String、不取锁。
   读的一端：主循环，每拍 logDrain() 把记录格式化成正常日志行。
   两边是单写者单读者，用一个头尾下标就够；写满时丢最旧的一条，
   绝不阻塞回调（阻塞回调 = 蓝牙超时断开）。
   ══════════════════════════════════════════════════════════════════════ */
#define DQ_N 16
struct DRec {
  uint8_t  code;
  uint8_t  x;
  uint16_t aux;
  uint8_t  d[6];
};
static DRec g_dq[DQ_N];
static volatile uint8_t g_dqHead = 0;
static volatile uint8_t g_dqTail = 0;

void logDefer(uint8_t code, const uint8_t* bda, uint8_t x, uint16_t aux) {
  uint8_t h = g_dqHead;
  DRec* r = &g_dq[h];
  r->code = code;
  r->x = x;
  r->aux = aux;
  if (bda) memcpy(r->d, bda, 6);
  else memset(r->d, 0, 6);
  uint8_t nh = (uint8_t)((h + 1) % DQ_N);
  g_dqHead = nh;
  if (nh == g_dqTail) g_dqTail = (uint8_t)((g_dqTail + 1) % DQ_N);
}

/* 手写十六进制：不使用 snprintf（newlib 的格式化函数栈开销很大，
   而这段代码只会在主循环里跑，但保持简单也省得以后再被搬进回调）。 */
static void bda6(const uint8_t* b, char* out) {
  static const char* H = "0123456789ABCDEF";
  if (!b[0] && !b[1] && !b[2] && !b[3] && !b[4] && !b[5]) { out[0] = '-'; out[1] = 0; return; }
  int p = 0;
  for (int i = 0; i < 6; i++) {
    out[p++] = H[b[i] >> 4];
    out[p++] = H[b[i] & 0x0F];
    if (i != 5) out[p++] = ':';
  }
  out[p] = 0;
}

void logDrain() {
  /* v1.46：OTA 期间把延迟队列直接丢掉。
     这些记录来自蓝牙回调，格式化一次要几百字节栈 + 一次串口输出（115200 下
     一行约 1ms），在写 flash 的窗口里就是拖慢主循环、丢分片的直接原因。 */
  if (g_quiet) { g_dqTail = g_dqHead; return; }
  while (g_dqTail != g_dqHead) {
    uint8_t t = g_dqTail;
    DRec r = g_dq[t];
    g_dqTail = (uint8_t)((t + 1) % DQ_N);
    char b[18];
    bda6(r.d, b);
    switch (r.code) {
      case DL_AUTH_OK:      logf("auth ok %s enc=1 pair=%d", b, (int)r.x); break;
      case DL_AUTH_FAIL:    logf("auth fail %s r=0x%02X", b, (unsigned)r.x); break;
      case DL_AUTH_NOENT:   logf("auth %s noentry", b); break;
      case DL_KEY_MISS:     logf("auth key missing %s -> re-pair window", b); break;
      case DL_PEER_GONE:    logf("phone gone %s %lus r=0x%02X", b, (unsigned long)r.aux, (unsigned)r.x); break;
      case DL_PEER_LINK:    logf("phone link %s enc=0", b); break;
      case DL_PEER_FOREIGN: logf("peer foreign %s", b); break;
      case DL_ADV_FAIL:     logf("HID adv fail 0x%02X", (unsigned)r.x); break;
      case DL_BLE_AP:       logAdd("BLE 请求开热点"); break;
      case DL_WIFI_JOIN:    logf("wifi join %02X:%02X:%02X%02X", r.d[0], r.d[1], r.d[3], r.d[5]); break;
      case DL_WIFI_LEFT:    logf("wifi left %02X:%02X:%02X%02X", r.d[0], r.d[1], r.d[3], r.d[5]); break;
      default: break;
    }
  }
}

/* 把环形日志按时间顺序整段打到串口（LOG 命令用） */
void logPrintAll() {
  portENTER_CRITICAL(&g_mux);
  uint8_t n = g_count;
  uint8_t head = g_head;
  portEXIT_CRITICAL(&g_mux);
  if (n == 0) {
    Serial.println("# (log empty)");
    return;
  }
  Serial.print("# log lines=");
  Serial.println((unsigned)n);
  uint8_t start = (uint8_t)((head + LOG_LINES - n) % LOG_LINES);
  for (uint8_t k = 0; k < n; k++) {
    Serial.println(g_line[(start + k) % LOG_LINES]);
  }
  Serial.println("# end");
}

void logClear() {
  portENTER_CRITICAL(&g_mux);
  g_head = 0;
  g_count = 0;
  portEXIT_CRITICAL(&g_mux);
}

String logDump() {
  String out;
  out.reserve(LOG_LINES * (LOG_COLS + 1));
  portENTER_CRITICAL(&g_mux);
  int n = g_count, h = g_head;
  portEXIT_CRITICAL(&g_mux);

  int start = (h - n + LOG_LINES) % LOG_LINES;
  for (int k = 0; k < n; k++) {
    int i = (start + k) % LOG_LINES;
    out += g_line[i];
    out += '\n';
  }
  return out;
}

size_t logDumpTo(char* dst, size_t cap) {
  if (!dst || cap < 8) return 0;
  size_t n = 0;
  portENTER_CRITICAL(&g_mux);
  int cnt = g_count, h = g_head;
  int start = (h - cnt + LOG_LINES) % LOG_LINES;
  /* ★ v2.2.5.6：cap 装不下全部时丢掉最老的、保留最新的行。之前从头写、写满就 break，
     MTU 23 的小缓冲只能看到最老的日志，最需要的最近断链/配对日志反而被截掉。 */
  size_t total = 0;
  for (int k = 0; k < cnt; k++) {
    int i = (start + k) % LOG_LINES;
    total += strlen(g_line[i]) + 1;
  }
  int skip = 0;
  while (skip < cnt) {
    int i = (start + skip) % LOG_LINES;
    size_t lineLen = strlen(g_line[i]) + 1;
    if (total <= cap - 1) break;
    total -= lineLen;
    skip++;
  }
  for (int k = skip; k < cnt; k++) {
    int i = (start + k) % LOG_LINES;
    size_t len = strlen(g_line[i]);
    if (n + len + 2 > cap) break;
    memcpy(dst + n, g_line[i], len);
    n += len;
    dst[n++] = '\n';
  }
  portEXIT_CRITICAL(&g_mux);
  dst[n] = 0;
  return n;
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.29：崩溃面包屑（RTC 保留内存）
   ─────────────────────────────────────────────────────────────────────
   为什么必须这么干：panic 是「当场复位」，RAM 里的环形日志一条都留不下，
   串口又被用户拔了。唯一能跨 panic 活下来的就是 RTC 慢内存（RTC_NOINIT_ATTR），
   它只在真正断电时丢。

   记的东西刻意很少（阶段号 + 堆 + 毫秒），保证写一次就是几条指令，
   不会因为记录本身拖慢蓝牙时序。
   ══════════════════════════════════════════════════════════════════════ */
#define BC_MAGIC 0x434B5231UL   // 'CKR1'
RTC_NOINIT_ATTR static uint32_t g_bcMagic;
RTC_NOINIT_ATTR static uint32_t g_bcStage;
RTC_NOINIT_ATTR static uint32_t g_bcHeap;
RTC_NOINIT_ATTR static uint32_t g_bcMs;
RTC_NOINIT_ATTR static uint32_t g_bcStreak;

static void bcInit() {
  if (g_bcMagic != BC_MAGIC) {      // 第一次上电 / 真断电：整块是随机值，先归零
    g_bcMagic = BC_MAGIC;
    g_bcStage = BC_NONE;
    g_bcHeap = 0;
    g_bcMs = 0;
    g_bcStreak = 0;
  }
}

void bcSet(uint8_t stage) {
  bcInit();
  g_bcStage = stage;
  g_bcHeap = ESP.getFreeHeap();
  g_bcMs = millis();
}

uint8_t  bcLastStage() { bcInit(); return (uint8_t)g_bcStage; }
uint32_t bcLastHeap()  { bcInit(); return g_bcHeap; }
uint32_t bcLastMs()    { bcInit(); return g_bcMs; }

/* 连续异常计数：开机先 +1，跑满 60 秒再清零。
   ⇒ 开机第一行如果看到 streak=3，说明已经连着三次没活过一分钟。 */
uint8_t bcCrashStreak() { bcInit(); return (uint8_t)(g_bcStreak > 255 ? 255 : g_bcStreak); }

void bcBootCount() { bcInit(); if (g_bcStreak < 255) g_bcStreak++; }

void bcCleanBoot() { bcInit(); g_bcStreak = 0; }

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.30：动作环（跨复位保留，16 笔）
   ─────────────────────────────────────────────────────────────────────
   为什么还要再加一层：v1.29 的 stage 是「覆盖式」的，而且只有蓝牙任务在写，
   所以四次崩溃全都停在 stage=18，等于什么都没说。真正要回答的是
   「复位那一瞬间，哪个任务的哪一段代码还在跑」。

   这里每个动作写 8 字节（来源 2 + 动作 2 + 毫秒 4），16 笔共 128 字节，
   直接写 RTC 慢内存。不取锁、不分配内存、不加临界区 —— 在 3KB 栈的
   蓝牙回调里也绝对安全。
   ══════════════════════════════════════════════════════════════════════ */
#define BCR_MAGIC 0x434B5232UL   // 'CKR2'
#define BCR_N     16
RTC_NOINIT_ATTR static uint32_t g_bcrMagic;
RTC_NOINIT_ATTR static uint32_t g_bcrHead;
RTC_NOINIT_ATTR static uint16_t g_bcrSrc[BCR_N];
RTC_NOINIT_ATTR static uint16_t g_bcrCode[BCR_N];
RTC_NOINIT_ATTR static uint32_t g_bcrMs[BCR_N];

/* ★ v1.32：再加一张「每个来源最后一笔」的表。
   16 笔的环只够装 ~1.5 轮主循环（主循环每轮打 9 个点），上次崩的时候
   环里全是主循环自己的 mark，别的东西被冲掉了。这张表不受冲刷影响：
   主循环 / 蓝牙任务 / 协议栈回调 / 网络 各留一条，开机一起打。 */
#define BCS_N 4
RTC_NOINIT_ATTR static uint16_t g_srcCode[BCS_N];
RTC_NOINIT_ATTR static uint32_t g_srcMs[BCS_N];
RTC_NOINIT_ATTR static uint32_t g_srcMagic;

static void bcrInit() {
  if (g_bcrMagic != BCR_MAGIC) {
    g_bcrMagic = BCR_MAGIC;
    g_bcrHead = 0;
    for (int i = 0; i < BCR_N; i++) { g_bcrSrc[i] = 0; g_bcrCode[i] = 0; g_bcrMs[i] = 0; }
    for (int i = 0; i < BCS_N; i++) { g_srcCode[i] = 0; g_srcMs[i] = 0; }
    g_srcMagic = BCR_MAGIC;
  }
}

void bcMark(uint8_t src, uint8_t code) {
  if (g_bcrMagic != BCR_MAGIC) bcrInit();
  uint32_t now = millis();
  /* ★ v1.43：「每个来源最后一笔」这张表**先写**，不参与下面的限流。
     以前它写在限流之后，主循环每轮 9 个点里只有第一个（BCM_LOOP）能进表，
     崩溃后打出来的永远是 `main=loop@131439` —— 等于只知道「主循环里崩的」，
     和什么都没说差不多。现在这一行会精确到 loop 里具体哪一个子步骤。 */
  if (src < BCS_N) { g_srcCode[src] = code; g_srcMs[src] = now; }
  /* 主循环每 5ms 就打 9 个点，会把 16 格的环全冲成自己的。
     v1.32：主循环打点限流到 40ms 一条 —— 环里就能留下别的任务的痕迹。 */
  if (src == BC_SRC_MAIN) {
    static uint32_t lastMain = 0;
    if (lastMain && now - lastMain < 40) return;
    lastMain = now;
  }
  uint32_t h = g_bcrHead;
  if (h >= BCR_N) h = 0;
  g_bcrSrc[h] = src;
  g_bcrCode[h] = code;
  g_bcrMs[h] = now;
  g_bcrHead = (h + 1) % BCR_N;
}

static const char* bcToken(uint8_t code) {
  switch (code) {
    case BCM_LOOP: return "loop";
    case BCM_WIFI_LOOP: return "wifiLp";
    case BCM_WEB_LOOP: return "webLp";
    case BCM_BLE_LOOP: return "bleLp";
    case BCM_HID_LOOP: return "hidLp";
    case BCM_EVT_TAKE: return "evt";
    case BCM_DOOR_BRAKE: return "drBrk";
    case BCM_PLAN_TICK: return "plan";
    case BCM_HB: return "hb";
    case BCM_SLEEP: return "sleep";
    case BCM_BTN: return "btn";
    case BCB_JOB_IN: return "job.in";
    case BCB_SCAN_START: return "scan>|";
    case BCB_SCAN_DONE: return "scan<|";
    case BCB_CONN: return "conn";
    case BCB_SVC: return "svc";
    case BCB_NOTIFY: return "notify";
    case BCB_WAKE: return "wake";
    case BCB_WAIT_RAND: return "wrand";
    case BCB_RAND: return "rand";
    case BCB_AUTH_SENT: return "auth>";
    case BCB_AUTH_OK: return "authOK";
    case BCB_CMD_SENT: return "cmd>";
    case BCB_ACK_WAIT: return "ack?";
    case BCB_ACK_GOT: return "ack!";
    case BCB_DONE: return "done";
    case BCB_RET: return "ret";
    case BCT_NOTIFY: return "ntf";
    case BCT_SCAN_CB: return "scanCB";
    case BCT_GATTS_CONN: return "srvConn";
    case BCT_GATTS_DISC: return "srvDisc";
    case BCT_CFG_READ: return "cfgRd";
    case BCT_CFG_WRITE: return "cfgWr";
    case BCT_ADV: return "adv";
    case BCW_REQ: return "http";
    case BCW_ROOT: return "/";
    case BCW_STATUS: return "/status";
    case BCW_LOG: return "/log";
    case BCW_SCAN: return "/scan";
    case BCW_ACTION: return "/action";
    case BCW_CONFIG: return "/config";
    case BCW_OTA: return "/ota";
    case BCW_WIFI_EVT: return "wifiEv";
    case BCW_AP_ON: return "apOn";
    case BCW_AP_OFF: return "apOff";
  }
  return "?";
}

void bcRingPrint() {
  bcrInit();
  uint32_t h = g_bcrHead;
  if (h >= BCR_N) h = 0;
  /* 从最旧的开始，按时间顺序打；两行，每行 8 笔。
     格式：<毫秒> <来源字母><动作>  —— M=主循环 B=蓝牙任务 T=协议栈回调 W=网络 */
  char line[LOG_COLS];
  int pos = 0;
  line[0] = 0;
  int inLine = 0;
  for (int k = 0; k < BCR_N; k++) {
    int i = (int)((h + k) % BCR_N);
    if (g_bcrCode[i] == 0) continue;
    const char* src = "?";
    switch (g_bcrSrc[i]) {
      case BC_SRC_MAIN: src = "M"; break;
      case BC_SRC_BLE: src = "B"; break;
      case BC_SRC_BTC: src = "T"; break;
      case BC_SRC_WEB: src = "W"; break;
    }
    int n = snprintf(line + pos, sizeof(line) - pos, "%s%lu %s%s",
                     pos ? " | " : "BC ", (unsigned long)g_bcrMs[i], src,
                     bcToken((uint8_t)g_bcrCode[i]));
    if (n <= 0) break;
    pos += n;
    inLine++;
    if (inLine == 8 || pos > (int)sizeof(line) - 40) {
      logAdd(line);
      pos = 0;
      line[0] = 0;
      inLine = 0;
    }
  }
  if (pos > 0) logAdd(line);
}

/* ★ v1.32：四个来源各打印「最后一笔」——这行不会被主循环刷掉。 */
void bcSrcPrint() {
  bcrInit();
  if (g_srcMagic != BCR_MAGIC) return;
  char line[LOG_COLS];
  int p = snprintf(line, sizeof(line), "SRC");
  static const char* nm[BCS_N] = {"main", "ble", "btc", "web"};
  for (int i = 0; i < BCS_N; i++) {
    if (!g_srcCode[i]) continue;
    p += snprintf(line + p, sizeof(line) - p, " %s=%s@%lu", nm[i],
                  bcToken((uint8_t)g_srcCode[i]), (unsigned long)g_srcMs[i]);
    if (p > (int)sizeof(line) - 30) break;
  }
  logAdd(line);
}


/* ══════════════════════════════════════════════════════════════════════
   ★ v1.31：栈溢出现场 + 最后一次 GAP 事件
   ─────────────────────────────────────────────────────────────────────
   FreeRTOS 的 vApplicationStackOverflowHook 是 **weak** 符号（libfreertos.a 里
   确实是 W），所以我们自己定义一个就能接管：先把任务名写进 RTC，再复位。
   这样「栈溢出」这一类崩溃下次开机就能直接看到是哪个任务，不用猜。
   ══════════════════════════════════════════════════════════════════════ */
RTC_NOINIT_ATTR static char     g_sofName[20];
RTC_NOINIT_ATTR static uint32_t g_sofFlag;
RTC_NOINIT_ATTR static uint32_t g_gapEvt;

void bcSofName(const char* name) {
  g_sofFlag = 0x534F4631UL;   // 'SOF1'
  int i = 0;
  if (name) {
    for (; i < 19 && name[i]; i++) g_sofName[i] = name[i];
  }
  g_sofName[i] = 0;
}

const char* bcSofGet() {
  if (g_sofFlag != 0x534F4631UL) return "";
  g_sofName[19] = 0;
  return g_sofName;
}

void bcSetGapEvt(uint32_t e) { g_gapEvt = e; }
uint32_t bcGapGet() { return g_gapEvt; }

/* ══════════════════════════════════════════════════════════════════════
   ★ v1.31：分任务栈水位（在回调里自量）
   ─────────────────────────────────────────────────────────────────────
   为什么要这么绕：`xTaskGetHandle("btc_task")` 在实机日志里回 0 —— 拿不到句柄，
   就量不到蓝牙协议栈任务的栈。但 **每条回调里 `uxTaskGetStackHighWaterMark(NULL)`
   量到的就是「调用者自己这条任务」**，不需要名字、不需要句柄。
   于是每类回调进来自报一次，取历史最小值，开机一起打出来。
   只要某一格掉到几百字节以内，下次崩就基本可以锁定是它。
   ══════════════════════════════════════════════════════════════════════ */
#define HWM_SLOTS 8
RTC_NOINIT_ATTR static uint16_t g_hwm[HWM_SLOTS];
RTC_NOINIT_ATTR static uint32_t g_hwmMagic;

static const char* bcHwmName(int i) {
  switch (i) {
    case 0: return "main";
    case 1: return "gap";
    case 2: return "cfgRd";
    case 3: return "ntf";
    case 4: return "scan";
    case 5: return "conn";
    case 6: return "wifi";
    case 7: return "job";
  }
  return "?";
}

void bcHwm(uint8_t slot, uint32_t hwm) {
  if (slot >= HWM_SLOTS) return;
  if (g_hwmMagic != 0x48574D31UL) {          // 'HWM1'
    for (int i = 0; i < HWM_SLOTS; i++) g_hwm[i] = 0xFFFF;
    g_hwmMagic = 0x48574D31UL;
  }
  uint16_t v = (hwm > 0xFFFF) ? 0xFFFF : (uint16_t)hwm;
  if (v < g_hwm[slot]) g_hwm[slot] = v;
}

static uint32_t g_hwmLast[HWM_SLOTS];

void bcHwmAuto(uint8_t slot) {
  if (slot >= HWM_SLOTS) return;
  uint32_t now = millis();
  if (g_hwmLast[slot] && now - g_hwmLast[slot] < 1000) return;
  g_hwmLast[slot] = now;
  bcHwm(slot, uxTaskGetStackHighWaterMark(nullptr));
}

String bcHwmLine() {
  if (g_hwmMagic != 0x48574D31UL) return String("HWM -");
  String s = "HWM";
  for (int i = 0; i < HWM_SLOTS; i++) {
    if (g_hwm[i] == 0xFFFF) continue;
    s += " ";
    s += bcHwmName(i);
    s += "=";
    s += String((unsigned)g_hwm[i]);
  }
  return s;
}

/* ══════════════════════════════════════════════════════════════════════
   ★★★ v1.33：卡死检测（不是崩溃检测）
   ─────────────────────────────────────────────────────────────────────
   现象（用户 21:22 日志）：`boot reason=7` = 看门狗复位，但 38 秒里
   **一个任务的面包屑都没留下**。这说明机器不是"崩在某个回调里"，
   而是某个任务堵住不返回，把整机拖到看门狗。
   崩溃有现场可查，卡死什么都没有 —— 所以这里自己造一个现场：
     · 主循环、蓝牙任务各有一个心跳计数（bcLiveTick）
     · 一条高优先级小任务每秒看一次，谁 10 秒没动就记名
     · 记名后 20 秒还没恢复 ⇒ 主动重启（比等看门狗快，而且带原因）
   全部只在 RAM 里累加计数，没有锁、没有分配，主循环里只是一条 ++。
   ══════════════════════════════════════════════════════════════════════ */
static volatile uint32_t g_live[2] = {0, 0};

void bcLiveTick(uint8_t slot) {
  if (slot < 2) g_live[slot] = g_live[slot] + 1;
}

uint32_t bcLiveGet(uint8_t slot) {
  return (slot < 2) ? g_live[slot] : 0;
}

#define HANG_MAGIC 0x484E4731UL   /* 'HNG1' */
RTC_NOINIT_ATTR static uint32_t g_hangMagic;
RTC_NOINIT_ATTR static uint32_t g_hangWho;
RTC_NOINIT_ATTR static uint32_t g_hangA, g_hangB, g_hangC;

void bcHangSet(uint8_t who, uint32_t a, uint32_t b, uint32_t c) {
  g_hangWho = who;
  g_hangA = a;
  g_hangB = b;
  g_hangC = c;
  g_hangMagic = HANG_MAGIC;
}

String bcHangLine() {
  if (g_hangMagic != HANG_MAGIC) return String("HANG=-");
  g_hangMagic = 0;                 // 只报一次：下一次开机不带旧账
  String s = "HANG=";
  s += (g_hangWho == 0) ? "main" : (g_hangWho == 1 ? "job" : "btc");
  s += " a=";
  s += String((unsigned long)g_hangA);
  s += " b=";
  s += String((unsigned long)g_hangB);
  s += " c=";
  s += String((unsigned long)g_hangC);
  return s;
}
