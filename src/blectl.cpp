#include "blectl.h"
#include "can.h"
#include "version.h"
#include "cfg.h"
#include "prox.h"
#include "hid_phone.h"
#include "ble_key.h"
#include "byd_frame.h"
#include "logbuf.h"
#include "plan.h"

#include <esp_ota_ops.h>
#include <MD5Builder.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

/* ══════════════════════════════════════════════════════════════════════
   BLE 控制通道实现要点
   ──────────────────────────────────────────────────────────────────────
   1. 读/写回调跑在 btc_task（栈 3072）。回调里只有 memcpy 和置标志，
      任何 String 拼接、NVS 写入、flash 写入都在主循环做。
      （v1.30 的 PANIC 就是在这个回调里拼状态串拼出来的。）
   2. 响应放在一块 24KB 静态缓冲里，不碰堆 —— 日志 19KB、状态 2KB 都装得下。
      分片读：App 写 R<offset> 指定下一次读的起点，单次最多 480 字节。
   3. OTA 数据用队列交给主循环落盘。回调里直接 esp_ota_write 会关 cache、
      拉长中断延迟，BLE 必断。队列满就丢片，最终 MD5 不一致会失败重来 ——
      宁可失败重传，也不要在协议栈回调里写 flash。
   ══════════════════════════════════════════════════════════════════════ */

#define RESP_CAP     24576
#define RESP_HEAD    16
/* 配置写入是一条 k=v&k=v 串（十几个字段），实测 250~320 字节。
   200 会把它截断，后半段字段静默丢失 —— 界面改了不生效就是这么来的。 */
#define CMD_CAP      480
/* ★ 2026-12-13（提速第 1 步）：24 → 48。App 改用无响应写后瞬时速率会到 30~50 KB/s，
   12 KB 的队列只垫得住 0.3 秒。48 深 ≈ 24 KB；堆不够时 otaBegin 里自动退回 24。 */
#define OTA_QDEPTH   48
#define OTA_DATA_MAX 500

struct OtaBlk {
  uint16_t len;
  uint8_t  d[OTA_DATA_MAX];
};
/* ★ 这个结构体不能放在 btc_task 的栈上。BLE 协议栈任务总栈只有 3072 字节，
   进到写回调时实测余量只剩两三百 —— 再压 502 字节必溢出（v1.30 那次
   PANIC 就是这个机制）。用静态缓冲，队列只负责复制。 */
static OtaBlk g_otaBlk;

static char g_resp[RESP_CAP];
static volatile size_t   g_respLen = 0;
static volatile size_t   g_respOff = 0;
static volatile uint32_t g_respUntil = 0;    // 0 = 没有响应，读回状态文本

static char g_cmd[CMD_CAP];
static volatile bool g_cmdPend = false;
static volatile uint16_t g_cmdConn = 0xFFFF;   // v1.49：这条命令来自哪条链路

static QueueHandle_t g_otaQ = nullptr;

static struct {
  int      state;          // 0=空闲 1=接收中
  size_t   total;
  size_t   written;
  uint32_t errs;
  uint32_t rebootAt;
  volatile uint32_t lastAt;    /* v1.71：最后一次收到分片的时刻（看门狗用） */
  volatile uint32_t startedAt; /* v2.00：本次会话开始的时刻（3 秒保护期用） */
  /* ★ v1.98：背压计数（Q:status 的 otaDrop / otaWait）
     drops = 等了 60ms 还没进队列、只能丢（主循环卡死或会话刚中止）
     waits = 进队列时队列已过半，说明这批被背压过（手机端被压慢） */
  volatile uint32_t drops;
  volatile uint32_t waits;
  esp_ota_handle_t h;
  const esp_partition_t* part;
} g_ota;

/* ★ v1.46：MD5 上下文必须单独放。
   MD5Builder 内部持有 String/上下文对象，把它塞进会用 memset 清零的 struct
   里就是 UB（清零后内部指针失效，第一次 add 就崩）。 */
static MD5Builder g_otaMd5;

/* ── 响应缓冲 ──────────────────────────────────────────────────────── */
static void respBegin() {
  g_respLen = RESP_HEAD;      // 预留头部，最后回填总长
}
static bool respAdd(const char* s, size_t n) {
  if (g_respLen + n >= RESP_CAP) return false;
  memcpy(g_resp + g_respLen, s, n);
  g_respLen += n;
  return true;
}
static bool respAddStr(const String& s) { return respAdd(s.c_str(), s.length()); }
static void respCommit() {
  size_t body = g_respLen - RESP_HEAD;
  char h[RESP_HEAD + 1];
  snprintf(h, sizeof(h), "#%u\n", (unsigned)body);
  size_t hl = strlen(h);
  memmove(g_resp + hl, g_resp + RESP_HEAD, body);
  memcpy(g_resp, h, hl);
  g_respLen = hl + body;
  g_respOff = 0;
  g_respUntil = millis() + 60000;
}

/* ★ v1.50：没加密的链路允许「只读诊断」—— 状态 / 日志 / 功耗 / 客户端。
   目的只有一个：万一手机的加密谈不成，App 还能看见状态、把日志拉出来，
   不至于整台设备像掉线一样没法查。这几个命令不碰密钥、不动车。
   ★ v1.94：`Q:clients` **移出白名单** —— 它现在回的是真实名单（MAC + 备注名），
   未加密链路能读到"车主有几台手机、都叫什么"，没必要让陌生设备看。 */
static bool isSafeQuery(const char* s, size_t n) {
  /* ★ 2026-12-14（真机：手机链路加密卡住时，App 里「CAN: down / 电源: 未知 / 车辆状态: 未获取」
     全是假的）：`Q:canstat` 原来不在白名单里，未加密链路上这条写被直接丢弃，
     App 读不到就按「未知」显示。它只是只读诊断（ID / 计数 / 帧字节 / 上电状态），
     不含任何密钥，放进白名单没有副作用 —— 而且这正是排查「加密卡住」时最需要看的数据。 */
  static const char* kOk[] = { "Q:status", "Q:log", "Q:power", "Q:canstat" };
  for (size_t i = 0; i < sizeof(kOk) / sizeof(kOk[0]); i++) {
    size_t L = strlen(kOk[i]);
    if (n >= L && memcmp(s, kOk[i], L) == 0) return true;
  }
  return false;
}

/* 2.2.9：手动重启命令 H:reboot（兼容旧 A:reboot）。
   未加密/未配对链路也可以发，是否允许由 handleCmd 里的安全判定统一决定。 */
static bool isRebootCmd(const char* s, size_t n) {
  while (n && (s[n - 1] == '\0' || s[n - 1] == '\r' || s[n - 1] == '\n' || s[n - 1] == ' ')) n--;
  if (n != 8) return false;
  return memcmp(s, "H:reboot", 8) == 0 || memcmp(s, "A:reboot", 8) == 0;
}

/* 2.2.15：未配对恢复入口。只认 H:pair 或 H:pair=<纯数字>，避免把
   H:pairxxxx 之类的脏命令当成开窗命令放行。 */
static bool isPairCmd(const char* s, size_t n) {
  while (n && (s[n - 1] == '\0' || s[n - 1] == '\r' || s[n - 1] == '\n' || s[n - 1] == ' ')) n--;
  if (n < 6 || memcmp(s, "H:pair", 6) != 0) return false;
  if (n == 6) return true;
  if (s[6] != '=' || n == 7) return false;
  for (size_t i = 7; i < n; i++) {
    if (s[i] < '0' || s[i] > '9') return false;
  }
  return true;
}

/* ── 回调（btc_task）──────────────────────────────────────────────── */
/* ★ 诊断计数器：App 每写一次 +1。DSTATUS 的 "wr" 字段能看出
   「写有没有真的到达固件」—— 用来区分 App 侧写失败 与 固件侧拒收。 */
static volatile uint32_t g_wrCnt = 0;
static volatile uint32_t g_wrDropNoEnc = 0;
static volatile uint16_t g_wrLastLen = 0;

void bctlOnWrite(const uint8_t* d, size_t n, uint16_t connId) {
  if (!n) return;
  g_wrCnt++;
  g_wrLastLen = (uint16_t)n;
  /* ★ v1.50 安全闸：只接受「已完成加密」的链路。
     v1.49 是在特征上要求加密（协议栈直接拒），代价是绑定记录一旦对不上，
     手机连上来也读不了写不了，看上去像整台设备掉线。现在改成命令层拦：
     链路能连、能读，但没加密的写入一律丢弃，并立刻催一次加密（手机已绑定
     时拿 LTK 一加密就通，App 重试即可）。 */
  bool rbCmd = isRebootCmd((const char*)d, n);
  bool pairCmd = isPairCmd((const char*)d, n);
  bool safeQ = isSafeQuery((const char*)d, n);
  if (!hidConnEncrypted(connId)) {
    /* 2.2.15：H:pair / 只读诊断 / H:reboot 是未配对恢复通道，不能触发“催加密”；
       否则会和手机系统 HID 的 SMP 撞车，或把恢复链路弹成系统配对/0x06。
       只有真正需要加密的控制命令才催一次。 */
    if (!rbCmd && !pairCmd && !safeQ) {
      hidClearRecovery(connId);
      hidNudgeEncrypt(connId);
    } else {
      hidMarkRecovery(connId);
    }
    /* 还没指定「我的手机」= 出厂/刚刷完整包，这时候按老规矩全放行，
       否则新机永远配不进去（加密谈不成时连配置都写不了）。 */
    if (hidTrustSet() && !rbCmd && !pairCmd && !safeQ) { g_wrDropNoEnc++; return; }
  }

  /* 二进制片：0x01 | seq(4B LE) | data */
  if (d[0] == 0x01) {
    if (g_ota.state != 1 || !g_otaQ) return;
    if (n < 5) return;
    g_ota.lastAt = millis();          /* v1.71：喂看门狗 */
    size_t dl = n - 5;
    if (dl > OTA_DATA_MAX) dl = OTA_DATA_MAX;
    g_otaBlk.len = (uint16_t)dl;
    memcpy(g_otaBlk.d, d + 5, dl);
    /* ★ v1.99：退回"队列满立刻丢"，**不在协议栈回调里等**。
       v1.98 试过等 60ms 当背压，真机反而在 17% 就把会话搞没了 ——
       btc_task 只有 3 KB 栈、还要服务连接事件，阻塞它是这个项目反复踩的坑。
       丢片由 App 侧的「otaWr 对账 + 续传」兜底，那层已经在真机上救回过两次。 */
    if (xQueueSend(g_otaQ, &g_otaBlk, 0) != pdTRUE) {
      g_ota.drops++;
    } else if (uxQueueMessagesWaiting(g_otaQ) > (UBaseType_t)(OTA_QDEPTH / 2)) {
      g_ota.waits++;                  /* 队列过半的次数：Q:status 的 otaWait 能看到 */
    }
    return;
  }

  if (g_cmdPend) return;      // 上一条还没被主循环取走，丢弃（App 会重试）
  size_t k = n < (CMD_CAP - 1) ? n : (CMD_CAP - 1);
  memcpy(g_cmd, d, k);
  g_cmd[k] = 0;
  g_cmdConn = connId;
  g_cmdPend = true;
}

size_t bctlOnRead(char* out, size_t cap, uint16_t connId) {
  /* 读同样由特征权限（READ_ENCRYPTED）守着；这里不再按 conn_id 二次拦截 ——
     读的容错要求高（App 取日志分片中断一次就要重来），少一道状态依赖。 */
  (void)connId;
  if (!out || !cap) return 0;
  if (g_respUntil && millis() < g_respUntil && g_respLen) {
    size_t off = g_respOff;
    if (off > g_respLen) off = g_respLen;
    size_t k = g_respLen - off;
    if (k > BCTL_CHUNK) k = BCTL_CHUNK;
    if (k > cap - 1) k = cap - 1;
    memcpy(out, g_resp + off, k);
    out[k] = 0;
    g_respOff = off + k;
    g_respUntil = millis() + 60000;
    return k;
  }
  const char* s = planStatusCached();
  size_t k = strlen(s);
  if (k > cap - 1) k = cap - 1;
  memcpy(out, s, k);
  out[k] = 0;
  return k;
}

/* ── 配置写入（等价原 /api/config 的 k=v&k=v）──────────────────────── */
static String urlDec(const String& s) {
  String o;
  o.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '+') { o += ' '; continue; }
    if (c == '%' && i + 2 < s.length()) {
      auto hex = [](char x) -> int {
        if (x >= '0' && x <= '9') return x - '0';
        if (x >= 'a' && x <= 'f') return x - 'a' + 10;
        if (x >= 'A' && x <= 'F') return x - 'A' + 10;
        return -1;
      };
      int a = hex(s[i + 1]), b = hex(s[i + 2]);
      if (a >= 0 && b >= 0) { o += (char)((a << 4) | b); i += 2; continue; }
    }
    o += c;
  }
  return o;
}

static bool kvGet(const String& body, const char* key, String* out) {
  String pat = String(key) + "=";
  int p = 0;
  while (p <= (int)body.length()) {
    int e = body.indexOf('&', p);
    if (e < 0) e = body.length();
    if (e > p) {
      String kv = body.substring(p, e);
      if (kv.startsWith(pat)) {
        if (out) *out = urlDec(kv.substring(pat.length()));
        return true;
      }
    }
    if (e >= (int)body.length()) break;
    p = e + 1;
  }
  return false;
}
static int kvInt(const String& body, const char* key, int def) {
  String v;
  if (!kvGet(body, key, &v) || !v.length()) return def;
  return v.toInt();
}

static void copyStr(char* dst, size_t cap, const String& s) {
  size_t n = s.length();
  if (n >= cap) n = cap - 1;
  memcpy(dst, s.c_str(), n);
  dst[n] = 0;
}

static void doConfigSave(const String& body) {
  String v;
  if (kvGet(body, "dkey", &v)) {
    v.trim();
    v.toLowerCase();
    if (v.length() == 0 || v.length() == 32) copyStr(g_cfg.dkeyHex, sizeof(g_cfg.dkeyHex), v);
  }
  int n;
  n = kvInt(body, "keyNumber", -1);   if (n >= 0) g_cfg.keyNumber = (uint16_t)n;
  if (kvGet(body, "carMac", &v)) {
    v.trim();
    v.toUpperCase();
    /* ★ 2026-12-13（真机：App 里显示的车机地址变成一串 27~29 字符的垃圾，
       设备就此"老是连那个"）：这里原来只做 trim/toUpperCase，任何长度都照收，
       超长会被 copyStr 截成 17 个字符 —— 留下一个"看着像 MAC 但字节全错"的地址。
       现在严格校验：必须是标准的 AA:BB:CC:DD:EE:FF（17 字符），空串 = 清空，
       其它一律拒收并记进日志。 */
    bool okMac = (v.length() == 0);
    if (v.length() == 17) {
      okMac = true;
      for (int i = 0; i < 17; i++) {
        char c = v[i];
        if (i % 3 == 2) {
          if (c != ':') { okMac = false; break; }
        } else if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) {
          okMac = false;
          break;
        }
      }
    }
    if (!okMac) {
      logf("carMac rejected (len=%u)", (unsigned)v.length());
    } else {
      String oldCar = String(g_cfg.carMac);
      copyStr(g_cfg.carMac, sizeof(g_cfg.carMac), v);
      /* ★ v1.93：carMac 变了（换车，或 App「清除车辆信息」发空值）就一起作废
         「车机缓存地址」和「车机长连接」。只改 carMac 不清缓存的话，ble_key 的
         快速路径会拿旧车地址直连 —— 现象就是 App 上清完了、设备还去找旧车。 */
      if (!oldCar.equalsIgnoreCase(String(g_cfg.carMac))) {
        cfgClearCachedAddr();
        /* ★ v2.2.5.14（用户：写入设备要一次写全，不要手动再填车机地址）：
           写 carMac 时同步把它写进「车机缓存地址 caddr」，快速路径立即可用。
           地址类型默认 0（PUBLIC），之后真正连上会用实际类型刷新 ctype。
           清空 carMac（换车/清除车辆信息）时保持缓存为空。 */
        if (String(g_cfg.carMac).length() == 17) {
          cfgSetCachedAddr(String(g_cfg.carMac), 0);
          logf("carMac -> carAddr synced");
        }
        bleKeepDropReq();
        logf("carMac changed -> sync carAddr/drop keep");
      }
    }
  }
  /* ★ v1.93：缓存的车机地址。App 侧清除车辆信息时发空值。
     注意 cfgSetCachedAddr() 对 <17 位的值直接 return，所以清空走专用函数。 */
  if (kvGet(body, "caddr", &v)) {
    v.trim();
    if (v.length() < 17) cfgClearCachedAddr();
    else cfgSetCachedAddr(v, cfgCachedType());
  }
  n = kvInt(body, "leaveSec", -1);    if (n >= 0) g_cfg.leaveSec = (uint16_t)constrain(n, 0, 20);
  n = kvInt(body, "ustab", -1);       if (n >= 0) cfgSetUnlockStabSec((uint16_t)constrain(n, 0, 10));
  n = kvInt(body, "keepSec", -1);     if (n >= 0) g_cfg.keepSec = (uint16_t)constrain(n, 0, 3600);
  n = kvInt(body, "unlockEn", -1);    if (n >= 0) g_cfg.unlockEn = (n != 0);
  n = kvInt(body, "lockEn", -1);      if (n >= 0) g_cfg.lockEn = (n != 0);
  n = kvInt(body, "keepConn", -1);    if (n >= 0) g_cfg.keepConn = (n != 0);
  n = kvInt(body, "hiden", -1);       if (n >= 0) hidSetOn(n != 0);

  n = kvInt(body, "lockActs", -1);    if (n >= 0) cfgSetLockActs((uint8_t)constrain(n, 0, 15));
  n = kvInt(body, "lockOrder", -1);   if (n >= 0) cfgSetLockOrder((uint8_t)(n != 0));
  n = kvInt(body, "stepGapMs", -1);   if (n >= 0) cfgSetStepGapMs((uint16_t)constrain(n, 1500, 10000));
  n = kvInt(body, "unlockFlash", -1); if (n >= 0) cfgSetUnlockFlash(n != 0);
  n = kvInt(body, "txp", -1);
  if (n >= 0) { cfgSetTxPower((uint8_t)constrain(n, 0, 7)); hidSetTxPower(cfgTxPower()); }
  n = kvInt(body, "unlockStart", -1); if (n >= 0) cfgSetUnlockStart(n != 0);
  n = kvInt(body, "unlockStartMs", -1); if (n >= 0) cfgSetUnlockStartMs((uint16_t)constrain(n, 0, 30000));
  n = kvInt(body, "startCmd", -1);    if (n >= 0) cfgSetStartCmd((uint8_t)(n == 3 ? 0x03 : 0x02));
  n = kvInt(body, "legacy", -1);
  if (n >= 0) {
    bool wasLegacy = cfgLegacy();
    cfgSetLegacy(n != 0);
    /* ★ v1.93：老钥匙 ↔ DK 换了协议族，旧车那条链路的认证方式和 TEA 会话全都作废，
       必须重新建链 —— 否则第一条指令会拿旧会话去发帧。 */
    if (wasLegacy != cfgLegacy()) {
      bleKeepDropReq();
      logAdd("legacy changed -> drop keep");
    }
  }
  /* ★ 2026-12-12（v1.65）：车机长连接开关。以前 cfgSetCarKeep() 就有，
     但 P: 解析里没接这个键 —— App 写 carKeep 会被静默忽略
     （Q:config 能读出来，所以看起来"有配置但开关无效"）。 */
  n = kvInt(body, "carKeep", -1);     if (n >= 0) cfgSetCarKeep(n != 0);
  /* ★ v1.97：OTA 提速开关（默认关；只在真的要用时打开，见 cfg.h） */
  n = kvInt(body, "otafast", -1);     if (n >= 0) cfgSetOtaFast(n != 0);
  n = kvInt(body, "candoor", -1);     if (n >= 0) canSetDoorMask((uint8_t)n);
  n = kvInt(body, "candeb", -1);      if (n >= 0) canSetDebounce((uint32_t)n);
  n = kvInt(body, "canall", -1);      if (n >= 0) canSetAllFrames(n != 0);
  /* v1.73：解锁后自动上电（两路触发 + 阈值 + 上电指令） */
  n = kvInt(body, "doorPwr", -1);     if (n >= 0) canSetDoorPwr(n != 0);
  n = kvInt(body, "brakePwr", -1);    if (n >= 0) canSetBrakePwr(n != 0);
  n = kvInt(body, "brakePct", -1);    if (n >= 0) canSetBrakePct((uint8_t)constrain(n, 1, 60));
  n = kvInt(body, "pwrCmd", -1);      if (n >= 0) canSetPwrCmd((uint8_t)n);
  /* ★ v2.05：启动前置门控（0 = 关掉「必须先看到 0x36E 通电未启动」这条规则）。
     默认开；只有在某些车上 0x36E 语义对不上、导致一直不启动时才需要关。 */
  n = kvInt(body, "pwrGate", -1);     if (n >= 0) canSetPwrGate(n != 0);
  n = kvInt(body, "lockOff", -1);     if (n >= 0) canSetLockOff(n != 0);
  /* ★ 2.2.7：先解析微动锁车下电总开关，再解析子开关 */
  n = kvInt(body, "doorPreEn", -1);   if (n >= 0) canSetDoorPreEn(n != 0);
  n = kvInt(body, "doorPreOff", -1);  if (n >= 0) canSetDoorPreOff(n != 0);
  /* 老钥匙凭据：蓝牙密码 28 hex + 授权手机号。只有老钥匙车才需要，
     DK 车推空值也无害（不参与认证）。 */
  if (kvGet(body, "legacyPwd", &v)) cfgSetLegacyPwd(v);
  if (kvGet(body, "legacyPhone", &v)) cfgSetLegacyPhone(v);

  cfgSave();
}

/* ── 状态 / 功耗 ──────────────────────────────────────────────────── */
static String statusJson(uint16_t connId = 0xFFFF) {
  String j = "{";
  /* v1.59：固件版本。App 配置页进页面自动读，用来核对设备跑的是哪一版；
     老固件没有这个字段，App 会显示「未上报」而不是猜。 */
  j += "\"ver\":\"" CARKEY_FW_VERSION "\",";
  j += "\"prox\":" + proxStatusJson() + ",";
  j += "\"ble\":" + bleStatusJson() + ",";
  j += "\"phone\":" + hidStatusJson() + ",";
  j += "\"heap\":" + String(ESP.getFreeHeap()) + ",";
  j += "\"wr\":" + String((unsigned)g_wrCnt) + ",";
  j += "\"wrDrop\":" + String((unsigned)g_wrDropNoEnc) + ",";
  j += "\"wrLen\":" + String((unsigned)g_wrLastLen) + ",";
  j += "\"chip\":\"" + String(ESP.getChipModel()) + "\",";
  /* ★ 2026-12-12（v1.66）：A/B 分区状态。otaNext 为空说明分区表没有第二个槽，
     App 侧据此判断「这台设备能不能 OTA」，不用等发 B: 才发现失败。 */
  {
    const esp_partition_t* rp = esp_ota_get_running_partition();
    const esp_partition_t* np = esp_ota_get_next_update_partition(NULL);
    j += "\"otaRun\":\"" + String(rp ? rp->label : "") + "\",";
    j += "\"otaNext\":\"" + String(np ? np->label : "") + "\",";
  }
  j += "\"up\":" + String(millis() / 1000);
  /* ★ v1.96：OTA 现场可观测性（插着串口才能看的东西，改成 App 能读）：
     otaSt = 会话在不在（1 = 正在升级）、otaWr = 已写字节、otaTotal = 目标大小、
     itvRc = 上次「请求 15~30ms 连接间隔」的 esp_err_t（-1 = 还没试过，0 = 接受）。 */
  j += ",\"otaSt\":" + String((int)g_ota.state);
  j += ",\"otaWr\":" + String((unsigned)g_ota.written);
  j += ",\"otaTotal\":" + String((unsigned)g_ota.total);
  j += ",\"itvRc\":" + String(hidItvLastRc());
  /* ★ 2026-12-13：DLE / 2M PHY 的协商结果（-1 没试过，0 成功） */
  j += ",\"dleRc\":" + String(hidDleLastRc());
  j += ",\"phyRc\":" + String(hidPhyLastRc());
  /* ★ 2026-12-13：otaDrop>0 说明还在丢片（背压没救回来），
     otaWait>0 说明背压生效（手机端被压慢，这是好事）。 */
  j += ",\"otaDrop\":" + String((unsigned)g_ota.drops);
  j += ",\"otaWait\":" + String((unsigned)g_ota.waits);
  /* ★ 2026-12-13（用户：「App 做个配对开关，别每次都按 BOOT」）：
     配对窗口剩余秒数（0 = 关着）。App 用它显示倒计时、切换按钮文案。 */
  j += ",\"pairWin\":" + String((unsigned)(hidPairWindowLeftMs() / 1000));
  /* ★ 2.2.15：给 App 区分「当前这条控制链路」是否已加密/可信。
     未加密恢复链路仍可读 Q:status / Q:log / 发 H:pair，但不能读 Q:config/W:list；
     App 用这两个字段跳过必然失败/超时的配置/名单读取。 */
  bool linkEnc = hidConnEncrypted(connId);
  j += ",\"linkEnc\":" + String(linkEnc ? "true" : "false");
  j += ",\"linkTrust\":" + String(hidConnTrusted(connId) ? "true" : "false");
  j += "}";
  return j;
}

static String powerJson() {
  bool adv   = hidAdvOn();
  int  peers = hidPeerCount();
  int  txp   = (int)cfgTxPower();

  int cpuMa  = (getCpuFrequencyMhz() > 100) ? 40 : 30;
  int advMa  = adv ? (8 + txp * 2) : 0;
  int connMa = peers > 0 ? 12 : 0;
  int raw    = cpuMa + advMa + connMa;
  int total  = raw * 115 / 100;

  String j = "{";
  j += "\"cpu\":" + String(cpuMa) + ",";
  j += "\"ap\":0,";
  j += "\"apOn\":false,";
  j += "\"apCli\":0,";
  j += "\"adv\":" + String(advMa) + ",";
  j += "\"advOn\":" + String(adv ? "true" : "false") + ",";
  j += "\"conn\":" + String(connMa) + ",";
  j += "\"peers\":" + String(peers) + ",";
  j += "\"txp\":" + String(txp) + ",";
  j += "\"total\":" + String(total) + ",";
  j += "\"idle\":" + String((cpuMa + advMa) * 115 / 100) + ",";
  j += "\"up\":" + String(millis() / 1000) + ",";
  j += "\"heap\":" + String(ESP.getFreeHeap()) + ",";
  j += "\"mahDay\":" + String(total * 24L / 1000);
  j += "}";
  return j;
}

/* ── OTA ──────────────────────────────────────────────────────────── */
bool bctlOtaActive() { return g_ota.state == 1; }

static void otaAbort(const char* why) {
  if (g_ota.state == 1) {
    esp_ota_abort(g_ota.h);
    g_ota.state = 0;
  }
  proxSetHold(false);
  bleSuspend(false);
  hidOtaExclusive(false);
  hidRestartAdv();          /* v1.71：中止后把广播拉起来，别让设备"隐身" */
  logSetQuiet(false);
  /* 提频是 OTA 独占时开的（240MHz），失败退出必须降回常规 80MHz ——
     否则一次 md5 不匹配就让设备长期跑在 3 倍功耗上，谁也不知道。 */
  setCpuFrequencyMhz(80);
  logf("OTA abort: %s", why);
  logAdd("OTA abort");
  respBegin();
  respAddStr(String("ERR:") + why);
  respCommit();
}

static void otaBegin(const String& argRaw, uint16_t connId) {
  /* arg = "<size>:<md5>"（handleCmd 传进来时已经去掉首字母 B，剩下 ":<size>:<md5>"）
     ★ v1.48：必须先掐掉开头那个冒号。原来直接 indexOf(':') 拿到的是 0 号位，
       条件 c > 0 不成立 ⇒ 退回 arg.toInt()，而 ":1138624:..." 被 atol 解析成 0
       ⇒ 0 < 65536 ⇒ 恒回 ERR:size。3.26.129 现场「设备拒绝：ERR:size」就是这一条。
       v1.46 从没跑通过 OTA（第一次真机升级才发现）。 */
  String arg = argRaw;
  arg.trim();
  while (arg.startsWith(":")) arg = arg.substring(1);

  int c = arg.indexOf(':');
  size_t size = (c > 0) ? (size_t)arg.substring(0, c).toInt() : (size_t)arg.toInt();
  String md5 = (c > 0) ? arg.substring(c + 1) : String();
  md5.trim();

  if (g_ota.state == 1) { respBegin(); respAddStr("ERR:busy"); respCommit(); return; }
  if (size < 65536 || size > 8388608) { respBegin(); respAddStr("ERR:size"); respCommit(); return; }

  const esp_partition_t* p = esp_ota_get_next_update_partition(NULL);
  if (!p) { respBegin(); respAddStr("ERR:nopart"); respCommit(); return; }

  /* ★★★ 2026-12-12（v1.72，真机串口定案）：
     以前这里调 hidOtaExclusive(true) —— 它会停广播、改连接参数、踢非信任链路。
     真机串口：`[OTA] begin conn=1 keep=1` 之后立刻
     `[BLE] disc conn=0 reason=0x16` + `[BLE] disc conn=1 reason=0x16`，
     两条连接一起被本机断掉（0x16 = 本地主动断），之后串口再无输出 ——
     升级第一片永远写不进去，只能断电。
     现在 OTA 不再碰独占：不停广播、不踢人、不改连接参数。
     吞吐改由 bctlOnWrite 里每片调 hidLinkTouch() 把链路钉在 30ms 快档。 */
  proxSetHold(true);
  bleSuspend(true);
  hidOtaKeep(connId);
  #if defined(CONFIG_IDF_TARGET_ESP32C3)
        setCpuFrequencyMhz(160);   // C3 最高 160MHz
#else
        setCpuFrequencyMhz(240);
#endif
  logAdd("OTA begin");
  Serial.println("[OTA] begin");

  if (!g_otaQ) {
  if (!g_otaQ) {
    /* 48 深 ≈ 24 KB。空闲堆不够就退回 24 深（12 KB）——
       宁可慢一点，也不要在 OTA 中途因为分配失败把整包废掉。 */
    int depth = OTA_QDEPTH;
    if (ESP.getFreeHeap() < 45000) depth = 24;
    g_otaQ = xQueueCreate(depth, sizeof(OtaBlk));
    logf("ota queue depth=%d heap=%u", depth, (unsigned)ESP.getFreeHeap());
  }
  }
  if (!g_otaQ) { otaAbort("queue"); return; }
  /* 上一轮失败可能留了没写完的片，必须清掉 —— 否则会被写进这次的新镜像。 */
  xQueueReset(g_otaQ);

  /* ★★★ 2026-12-12（v1.68，真机「B: 之后第一片就写失败 ERR:write@0」）：
     以前用 OTA_SIZE_UNKNOWN —— IDF 的语义是**把整个分区先擦一遍**
     （1.875MB，几百个扇区，擦的时候 cache 被关、CPU 停转、蓝牙栈答不了 ATT），
     于是 App 紧接着发来的第一片 500 字节必失败。
     换成 OTA_WITH_SEQUENTIAL_WRITES：擦除推迟到 esp_ota_write 里按块进行，
     由主循环一拍搬 4 片，蓝牙始终能应答。
     注意：必须顺序写（App 就是按偏移顺序推的），不能乱序。 */
#if defined(OTA_WITH_SEQUENTIAL_WRITES)
  esp_err_t e = esp_ota_begin(p, OTA_WITH_SEQUENTIAL_WRITES, &g_ota.h);
#else
  esp_err_t e = esp_ota_begin(p, OTA_SIZE_UNKNOWN, &g_ota.h);
#endif
  if (e != ESP_OK) {
    char b[32];
    snprintf(b, sizeof(b), "begin%d", (int)e);
    otaAbort(b);
    return;
  }

  g_ota.part = p;
  g_ota.total = size;
  g_ota.written = 0;
  g_ota.errs = 0;
  g_ota.drops = 0;
  g_ota.waits = 0;
  g_ota.rebootAt = 0;
  g_ota.lastAt = millis();
  g_ota.startedAt = g_ota.lastAt;   /* v2.00：看门狗 3 秒保护期起点 */
  g_otaMd5.begin();
  g_ota.state = 1;
  logSetQuiet(true);          // 从这里开始不再写日志环，主循环只服务 flash

  respBegin();
  respAddStr(String("OTA:READY:") + String((unsigned)size));
  respCommit();
  /* ★ 2026-12-13：OTA 期间无条件请求「快参数」——15~30ms 间隔 + DLE + 2M PHY。
     以前这里受 cfgOtaFast() 开关控制，是因为当时怀疑提速把会话搞挂；
     后来真机日志证明是看门狗的符号回绕 bug（见 2.00 的注释），与提速无关，
     所以恢复成默认就开。App 侧如果发现提速不稳（md5 失败），会自动退回带响应写。 */
  hidReqFastIntervalOnce();
  /* v1.70：串口现场诊断（OTA 期间日志环静默，只能这样看）。 */
  Serial.printf("[OTA] begin conn=%u keep=%u size=%u\n", (unsigned)connId,
                (unsigned)hidOtaKeepConn(), (unsigned)size);
}

static void otaFinish(const String& arg) {
  if (g_ota.state != 1) { respBegin(); respAddStr("ERR:idle"); respCommit(); return; }

  String want = arg;
  want.trim();
  /* ★ v1.48：同上，E:<md5> 传进来是 ":<md5>"，不掐冒号就会和算出来的 MD5 比对失败，
     表现是写完 1.1MB 之后 abort("md5")，前面全白传。 */
  while (want.startsWith(":")) want = want.substring(1);

  g_otaMd5.calculate();
  String got = g_otaMd5.toString();

  if (g_ota.written != g_ota.total) {
    char b[40];
    snprintf(b, sizeof(b), "short%u/%u", (unsigned)g_ota.written, (unsigned)g_ota.total);
    otaAbort(b);
    return;
  }
  if (want.length() && !got.equalsIgnoreCase(want)) {
    otaAbort("md5");
    return;
  }

  esp_err_t e = esp_ota_end(g_ota.h);
  if (e != ESP_OK) {
    char b[32];
    snprintf(b, sizeof(b), "end%d", (int)e);
    g_ota.state = 0;
    otaAbort(b);
    return;
  }
  e = esp_ota_set_boot_partition(g_ota.part);
  if (e != ESP_OK) {
    char b[32];
    snprintf(b, sizeof(b), "set%d", (int)e);
    g_ota.state = 0;
    otaAbort(b);
    return;
  }

  g_ota.state = 0;
  respBegin();
  respAddStr("OTA:OK");
  respCommit();
  Serial.println("[OTA] ok -> restart");
  /* 留 1.2 秒让 App 把 OTA:OK 读走（消费掉最后一个响应片）。 */
  g_ota.rebootAt = millis() + 1200;
}

/* ★ 2026-12-14：恢复出厂（H:wipe）的延时执行时刻（0 = 没在等）。
   先回包、400ms 后在主循环里清数据并重启 —— 清配对会断链，回包就送不出去了。 */
static uint32_t g_wipeAt = 0;
/* 2.2.9：H:reboot 的延时执行时刻 / 上次允许重启的时刻（60 秒限频） */
static uint32_t g_rebootAt = 0;
static uint32_t g_rebootReqAt = 0;

/* ── 命令分发（主循环）───────────────────────────────────────────── */
static void handleCmd(const char* cmd, uint16_t connId) {
  String s(cmd);
  s.trim();
  if (!s.length()) return;
  /* v1.60：只要手机这条链路上有命令在跑，就把连接间隔切到快档
     （30ms），读完 20 秒没动静再回 1500ms。放在最前面 ——
     后面每一条分支都可以直接 return，不能漏掉提速。 */
  hidLinkTouch();

  /* ★ 2.2.9：手动重启 H:reboot（兼容 A:reboot）。
     独立安全判定：不要求链路已加密或已配对，但必须同时满足：
       · 没有正在进行的 OTA / 配对窗口；
       · 没有已授权手机处于加密在线状态（已配对可信链路本人不受限）；
       · 没有控车动作链 / 微动锁车下电 / BLE 后台任务在执行；
       · 车辆不处于上电/行驶状态（canPwrState 1=通电未启动 / 2=已启动拒绝；
         0=下电允许；-1=未知（台面没接 CAN）允许，便于台面测试）；
       · 60 秒内最多接受一次（开机不足 60 秒也拒绝）。 */
  bool rebootReq = (s == "H:reboot" || s == "A:reboot");
  if (rebootReq) {
    auto deny = [&](const char* why) {
      logf("app reboot deny %s conn=%u trust=%d enc=%d phone=%d pwr=%d busy=%d",
           why, (unsigned)connId, (int)hidConnTrusted(connId),
           (int)hidConnEncrypted(connId), (int)hidConnected(),
           (int)canPwrState(),
           (int)(!bleIdle() || planBusy() || bleControlPending() || canBusy()));
      respBegin();
      respAddStr("ERR:");
      respAddStr(why);
      respCommit();
    };
    bool trusted = hidConnTrusted(connId);
    int8_t pwr = canPwrState();
    if (bctlOtaActive()) { deny("ota"); return; }
    if (hidPairWindowActive()) { deny("pair"); return; }
    if (!trusted && (hidConnected() || hidConnEncrypted(connId))) { deny("auth"); return; }
    if (!bleIdle() || planBusy() || bleControlPending() || canBusy()) {
      /* 2.2.10：busy 拆开打，避免只看到 busy=1 没法定位是谁卡住 */
      logf("app reboot busy: idle=%d plan=%d ctl=%d can=%d canWhy=%s",
           (int)bleIdle(), (int)planBusy(), (int)bleControlPending(), (int)canBusy(),
           canBusyWhy().c_str());
      deny("busy");
      return;
    }
    if (pwr == 1 || pwr == 2) { deny("pwr"); return; }
    if (millis() < 60000UL ||
        (g_rebootReqAt && (uint32_t)(millis() - g_rebootReqAt) < 60000UL)) {
      deny("rate");
      return;
    }
    g_rebootReqAt = millis();
    logf("app reboot req conn=%u trust=%d enc=%d pwr=%d up=%lus",
         (unsigned)connId, (int)trusted, (int)hidConnEncrypted(connId), (int)pwr,
         (unsigned)(millis() / 1000UL));
    respBegin();
    respAddStr("{\"ok\":true,\"reboot\":1}");
    respCommit();
    g_rebootAt = millis() + 800;    /* 先让回包被 App 读走，主循环再重启 */
    return;
  }

  /* 没加密的链路只放行只读诊断（见 bctlOnWrite 的说明）。
     ★ v1.57：设备还没指定「我的手机」（出厂 / NVS 被整片覆盖）时全放行 ——
     这里原来比 bctlOnWrite 严：写能进、读被丢，于是 App 的「车钥匙配置」页
     永远读不到 Q:config，界面停在读取中，用户看到的就是「进不去」。
     空设备没有任何可保护的东西（dkey 本来就是空的），放开读才是自洽的。
     ★ 2.2.15：H:pair 是未配对手机的恢复入口，也允许从完全未加密的链路发送。 */
  char c0 = s[0];
  bool blankDev = !hidTrustSet();
  bool pairCmd = (c0 == 'H' && isPairCmd(s.c_str(), s.length()));
  if (!hidConnEncrypted(connId) && !blankDev && !pairCmd &&
      !isSafeQuery(s.c_str(), s.length())) return;

  /* 2.2.15：未加密链路开配对窗口的安全闸：
     ① OTA 期间不接；
     ② 只要有任意一条手机链路已经完成加密（说明车主/已授权手机在线），
        未加密的陌生链路不能抢开窗口。只有“手机丢了配对、当前没有任何
        加密手机在线”时才允许走未加密恢复入口。
     注意这里不能调用 hidConnected() —— 它会把当前这条未加密恢复链路
     自己也数进去，导致永远拒绝。hidEncCount() 只数已完成加密的链路。 */
  if (pairCmd && !hidConnEncrypted(connId)) {
    int pairSec = 120;
    int peq = s.indexOf('=');
    if (peq >= 0) pairSec = s.substring(peq + 1).toInt();
    bool pairClose = (peq >= 0 && pairSec <= 0);
    if (!pairClose && bctlOtaActive()) {
      respBegin();
      respAddStr("ERR:ota");
      respCommit();
      return;
    }
    if (!pairClose && hidEncCount() > 0) {
      logf("pair unenc deny encN=%d conn=%u", hidEncCount(), (unsigned)connId);
      respBegin();
      respAddStr("ERR:busy");
      respCommit();
      return;
    }
    logf("pair unenc %s conn=%u", pairClose ? "close" : "allow", (unsigned)connId);
  }

  /* ★ v1.49：高危命令必须来自「我的手机」。
     A:unlock 能直接开门、Q:config 能带走 dkey、B:/E: 能刷固件 —— 原来这些
     对任何连上来的手机都敞开（特征默认权限是 READ|WRITE 不加密）。
     现在：链路先过加密（上面那道），再要求 trusted（用已有 LTK 加密）
     或正处在配对窗口；设备还没指定「我的手机」时放行，否则新机配不进去。
     v2.2.14：H:pair 是恢复入口，允许从「已加密但暂不可信」的链路发送，
     否则手机被 pairQ 隔离后 App 无法开窗，只能去按装在车里的 BOOT。
     v2.2.15：未加密链路通过上面的 hidEncCount==0 安全闸后也放行。 */
  if (c0 == 'P' || c0 == 'W' || c0 == 'H' || c0 == 'A' || c0 == 'B' || c0 == 'E') {
    bool provision = blankDev;
    if (!pairCmd &&
        !(hidConnTrusted(connId) || hidPairWindowActive() || provision)) {
      logf("ctl deny %c conn=%u", c0, (unsigned)connId);
      respBegin();
      respAddStr("ERR:auth");
      respCommit();
      return;
    }
  }

  if (c0 == 'R') {                       // 分片读：只移指针
    long off = s.substring(1).toInt();
    if (off < 0) off = 0;
    g_respOff = (size_t)off;
    g_respUntil = millis() + 60000;
    return;
  }

  if (c0 == 'Q') {                       // 查询
    String what = s.substring(1);
    if (what.startsWith(":")) what = what.substring(1);
    what.trim();
    respBegin();
    if (what == "status") {
      respAddStr(statusJson(connId));
    } else if (what == "config") {
      respAddStr(cfgToJson());
    } else if (what == "power") {
      respAddStr(powerJson());
    } else if (what == "clients") {
      /* ★ v1.94：真正回名单（原来硬编码 "[]"）。每行一个扁平 JSON，见 hidClientsJson() */
      respAddStr(hidClientsJson());
    } else if (what == "can") {
      respAddStr(canStatJson());          /* 先给统计，帧明细走串口（BLE 只有 480 字节/片） */
    } else if (what == "canstat") {
      respAddStr(canStatJson());
    } else if (what == "log") {
      /* 直接写进响应缓冲，跳过 19KB 的临时 String。
         ★ v2.2.5.6：未配对/MTU 23 时 App 每次 GATT 读只有 20 字节，400 次上限
         读不完 10KB；按当前连接真实 MTU 收窄到最新 6KB（约 300 次读）。 */
      size_t cap = RESP_CAP - RESP_HEAD - 1;
      if (hidPeerMtu(connId) < 100) cap = 6000;
      size_t n = logDumpTo(g_resp + RESP_HEAD, cap);
      g_respLen = RESP_HEAD + n;
    } else if (what.startsWith("scan")) {
      if (bctlOtaActive()) {
        respAddStr("{\"err\":\"ota\"}");
      } else {
        int sec = 6;
        int p = what.indexOf(':');
        if (p > 0) sec = what.substring(p + 1).toInt();
        if (sec < 2) sec = 2;
        if (sec > 10) sec = 10;
        respAddStr(bleScanDevices((uint32_t)sec * 1000));
      }
    } else {
      respAddStr("ERR:cmd");
    }
    respCommit();
    return;
  }

  if (c0 == 'P') {                       // 保存配置
    /* ★ v1.48：App 发的是 "P:dkey=..&keyNumber=.."，原来把 ":dkey=.." 整段交给
       doConfigSave，kvGet 按 '&' 切片后第一段以 ':' 开头、startsWith("dkey=") 不成立
       ⇒ **dkey 从来没被写进去过**，而回包照样 ok:true（假成功）。
       后面几段（keyNumber/carMac/rssi…）位置靠后不受影响，所以只丢第一项。 */
    String body = s.substring(1);
    while (body.startsWith(":")) body = body.substring(1);
    doConfigSave(body);
    respBegin();
    respAddStr("{\"ok\":true}");
    respCommit();
    return;
  }

  if (c0 == 'W') {   /* ★ v1.94：已授权手机名单（原白名单，现在带备注名、容量 PHONE_MAX） */
    String a = s.substring(1);
    respBegin();
    if (a == ":list") {
      /* 每行一个扁平 JSON（App 侧 jsonStr 逐行取键）：mac/nm/on/tr/ltk/my/age */
      respAddStr(hidClientsJson());
    } else if (a.startsWith(":name,")) {
      /* W:name,AA:BB:CC:DD:EE:FF,<urlencoded 备注>（空备注 = 清掉名字） */
      String rest = a.substring(6);
      int c = rest.indexOf(',');
      String mac = (c > 0) ? rest.substring(0, c) : rest;
      String nm  = (c > 0) ? urlDec(rest.substring(c + 1)) : String("");
      mac.trim();
      respAddStr(cfgPhoneRename(mac.c_str(), nm.c_str())
                 ? "{\"ok\":true}" : "{\"ok\":false,\"err\":\"notinlist\"}");
    } else if (a.startsWith(":del,")) {
      /* 单台解绑：删 bond + 断开 + 移出名单（最后一台会顺手开配对窗口） */
      String mac = a.substring(5);
      mac.trim();
      respAddStr(hidUnpairOne(mac.c_str(), connId)
                 ? "{\"ok\":true}" : "{\"ok\":false,\"err\":\"badmac\"}");
    } else if (a.startsWith(":add,")) {
      /* 兼容老写法 W:add,AA:BB:..，可再跟 ,名字。名单满回 ERR:full（不再顶掉最早的） */
      String rest = a.substring(5);
      int c = rest.indexOf(',');
      String mac = (c > 0) ? rest.substring(0, c) : rest;
      String nm  = (c > 0) ? urlDec(rest.substring(c + 1)) : String("");
      mac.trim();
      int slot = cfgPhoneAdd(mac.c_str());
      if (slot >= 0) {
        if (nm.length()) cfgPhoneRename(mac.c_str(), nm.c_str());
        respAddStr("{\"ok\":true}");
      } else {
        respAddStr("{\"ok\":false,\"err\":\"full\"}");
      }
    } else if (a == ":clear") {
      /* 只清名单；要连绑定一起清用 H:unpair */
      cfgWlClear();
      respAddStr("{\"ok\":true}");
    } else {
      respAddStr("ERR:cmd");
    }
    respCommit();
    return;
  }

  if (c0 == 'H') {                       // HID 控制
    String a = s.substring(1);
    respBegin();
    String out = "{\"ok\":true}";
    if (a.startsWith(":on=")) {
      hidSetOn(a.substring(4).toInt() != 0);
    } else if (a == ":kick") {
      hidKick();
    } else if (a == ":restart") {
      hidRestartAdv();
    } else if (a == ":trust") {
      String e = hidSetTrustHere();
      if (e.length()) out = String("{\"ok\":false,\"err\":\"") + e + "\"}";
    } else if (a == ":untrust") {
      hidClearTrust();
    } else if (a == ":unpair") {
      int n = hidClearBonds();
      out = String("{\"ok\":true,\"n\":") + n + "}";
    } else if (a.startsWith(":pair")) {
      /* ★★★ 2026-12-13（用户：「App 做个配对开关，让我不用每次都按 BOOT」）：
         打开/关闭配对窗口。H:pair[=<秒>]（默认 120，0 = 关掉）。
         鉴权已经由上面的 H 统一做过了：可信链路 / 窗口已开 / 空白设备。
         注意**空白设备**这一条是关键 —— 新板子（没绑定任何手机）连上来
         就能开窗口，不然第一次配手机还是得按 BOOT。 */
      int secs = 120;
      if (a.startsWith(":pair=")) {
        secs = a.substring(6).toInt();
      }
      if (secs <= 0) {
        hidClosePairWindow();
        logAdd("pair win off (app)");
        out = "{\"ok\":true,\"sec\":0}";
      } else {
        if (secs < 20) secs = 20;
        if (secs > 180) secs = 180;
        hidOpenPairWindow((uint32_t)secs * 1000UL);
        hidRestartAdv();          /* 窗口开着的时候要确保在广播 */
        logf("pair win %ds (app) adv=%d", secs, (int)hidAdvOn());
        logAdd("pair win (app)");
        out = String("{\"ok\":true,\"sec\":") + secs + "}";
      }
    } else if (a == ":wipe") {
      /* ★★★ 2026-12-14（用户：「清除卡片太繁琐，能不能一个按键 + 二次确认直接清 NVS」）：
         恢复出厂。鉴权已由上面 H 统一做过（可信链路 / 配对窗口 / 空白设备）。
         要清的东西：AppConfig（dkey / legacy* / carMac / keyNumber / 行为参数）→ 默认值、
         车机缓存地址、已授权手机名单、我的手机信任、"我的手机"密钥副本、全部 BLE 配对。
         **先回包、再执行** —— 清配对会把这条链路一起断开，回包就送不出去了。
         执行放在主循环（bctlLoop），400ms 后动手，然后重启。 */
      out = "{\"ok\":true,\"wipe\":1}";
      g_wipeAt = millis() + 400;
      logAdd("factory wipe requested");
    } else {
      out = "ERR:cmd";
    }
    respAddStr(out);
    respCommit();
    return;
  }

  if (c0 == 'A') {                       // 动作
    String a = s.substring(1);
    respBegin();
    if (a == ":unlock" || a == ":lock") {
      uint32_t id = 0;
      bool ok = bleSubmit(a == ":unlock" ? BYD_CMD_UNLOCK : BYD_CMD_LOCK, &id);
      respAddStr(ok ? "{\"ok\":true}" : "{\"ok\":false,\"err\":\"busy\"}");
    } else if (a == ":reboot") {
      respAddStr("{\"ok\":true}");
      respCommit();
      delay(200);
      ESP.restart();
      return;
    } else {
      respAddStr("ERR:cmd");
    }
    respCommit();
    return;
  }

  if (c0 == 'B') {                       // OTA begin
    otaBegin(s.substring(1), connId);
    return;
  }
  if (c0 == 'E') {                       // OTA end
    otaFinish(s.substring(1));
    return;
  }

  respBegin();
  respAddStr("ERR:cmd");
  respCommit();
}

/* ── 初始化与主循环 ───────────────────────────────────────────────── */
void bctlBegin() {
  g_respLen = 0;
  g_respOff = 0;
  g_respUntil = 0;
  g_cmdPend = false;
  memset(&g_ota, 0, sizeof(g_ota));   // 纯 POD 字段，无对象成员
  logAdd("bctl: ble cfg/log/ota");
  /* ★ 2026-12-12（v1.66）：分区表改成 A/B 双槽后，这里打一行证明
     OTA 目标槽能被找到 —— 以前只有 app0，esp_ota_get_next_update_partition()
     返回空，B:/E: 一律失败。 */
  const esp_partition_t* rp = esp_ota_get_running_partition();
  const esp_partition_t* np = esp_ota_get_next_update_partition(NULL);
  logf("OTA run=%s next=%s", rp ? rp->label : "?", np ? np->label : "none");
}

/** 恢复出厂：清车辆密钥 / 车机地址 / 手机名单 / 信任 / 全部配对，然后重启。
    跑在主循环（bctlLoop 里），不碰协议栈回调。 */
static void factoryWipe() {
  logAdd("FACTORY WIPE: cfg+caddr+phones+trust+bonds");
  cfgReset();                 /* AppConfig 回默认：dkey / legacy* / carMac / keyNumber / 行为参数 */
  cfgClearCachedAddr();       /* 快速重连缓存 */
  for (int i = 0; i < PHONE_MAX + 1 && cfgPhoneCount() > 0; i++) {
    String m = cfgPhoneMac(0);
    if (m.length() < 17) break;
    cfgPhoneRemove(m.c_str());
  }
  cfgClearTrustAddr();        /* 「我的手机」地址 */
  cfgClearTrustKey();         /* 旧版存过的密钥副本 */
  int n = hidClearBonds();    /* 全部 BLE 配对（同步栈调用，主循环上下文安全） */
  logf("FACTORY WIPE done phones=%d bonds=%d heap=%u",
       (int)cfgPhoneCount(), n, (unsigned)ESP.getFreeHeap());
  delay(120);
  ESP.restart();
}

void bctlLoop() {
  /* ★ 2026-12-14：H:wipe 收尾（先回包，这里再动手，清配对会断链） */
  if (g_wipeAt && (int32_t)(millis() - g_wipeAt) >= 0) {
    g_wipeAt = 0;
    factoryWipe();            /* 不返回 */
  }
  /* ★ 2.2.9：H:reboot 收尾（先回包，800ms 后重启，留足 App 读取回包的时间） */
  if (g_rebootAt && (int32_t)(millis() - g_rebootAt) >= 0) {
    g_rebootAt = 0;
    logAdd("app reboot now");
    logDrain();
    delay(50);
    ESP.restart();
  }

  /* 1. OTA 片落盘。每圈最多 8 片（≈4KB），避免长时间占用主循环 ——
        BLE 连接事件要靠主循环空转来喂，一次写太多会断连。 */
  if (g_ota.state == 1 && g_otaQ) {
    /* ★★★ v1.71：App 一旦断线就再没机会发 E:，设备会一直卡在「升级中 + 独占」。
       所以有看门狗：多久没新分片就自己中止。
       ★ v1.96（真机 09:48 现场）：30 秒太短 —— 上传到 99% 时链路断一次（写尾块时
       主循环被 flash 占住，超过链路监督超时），App 重连 + 补发 E: 用了两分多钟，
       设备早在第 30 秒就把会话作废了，最后 `E:` 回 `ERR:idle`、整包白传。
       窗口放宽到 **120 秒**：App 侧 E: 重试 90 秒，正好落在窗口内；
       真要卡死（App 被杀）也还是两分钟后自愈，不会永久占着 OTA 态。 */
    /* ★★★ v2.00（真机 10:37 现场，这一行是**误判**）：
          [OTA] idle 1ms, abort
          [ 95.2] OTA abort: idle
       打印出来的 idle 只有 1ms，条件却是 `> 120000` —— 它本来就不该成立。
       真因是无符号回绕：`millis() - g_ota.lastAt` 两边都是 uint32，
       只要 lastAt 比 millis 大一点点（上一次开机 / 上一次会话留下的值），
       减法就回绕成 42 亿，`> 120000` 立刻成立，**B: 刚建好会话就被自己关掉**。
       （打印那一刻恰好有分片把 lastAt 刷成"现在"，所以显示 1ms。）
       现在改用**有符号差值**：lastAt 偏大时得到负数，条件自然不成立；
       再加 3 秒保护期，刚开完会话说啥都不中止。 */
    int32_t idleMs = (int32_t)(millis() - g_ota.lastAt);
    int32_t ageMs = (int32_t)(millis() - g_ota.startedAt);
    if (g_ota.lastAt && ageMs > 3000 && idleMs > 120000) {
      Serial.printf("[OTA] idle %ldms, abort\n", (long)idleMs);
      logf("OTA abort: idle idle=%ldms age=%ldms written=%u",
           (long)idleMs, (long)ageMs, (unsigned)g_ota.written);
      otaAbort("idle");
    }
  }
  if (g_ota.state == 1 && g_otaQ) {
    static OtaBlk b;
    /* ★ 2026-12-13（提速第 1 步）：4 → 8 片/拍（≈4 KB）。App 用无响应写后
       灌入速率会明显变高，队列加深的同时必须把排空速度也提上去。 */
    int budget = 8;
    bool any = false;
    while (budget-- > 0 && xQueueReceive(g_otaQ, &b, 0) == pdTRUE) {
      any = true;
      if (esp_ota_write(g_ota.h, b.d, b.len) == ESP_OK) {
        g_ota.written += b.len;
        g_otaMd5.add(b.d, (uint16_t)b.len);
      } else {
        g_ota.errs++;
      }
    }
    /* v1.72：吞吐靠这个 —— 每搬完一批就把连接间隔钉回 30ms（主循环上下文才安全）。 */
    if (any) hidLinkTouch();
  }

  /* 2. 命令 */
  if (g_cmdPend) {
    char buf[CMD_CAP];
    memcpy(buf, g_cmd, sizeof(buf));
    uint16_t cid = g_cmdConn;
    g_cmdPend = false;
    handleCmd(buf, cid);
  }

  /* 3. 升级成功后重启 */
  if (g_ota.rebootAt && (int32_t)(millis() - g_ota.rebootAt) >= 0) {
    g_ota.rebootAt = 0;
    ESP.restart();
  }
}
void bctlSerialLine(const char* s) {
  if (!s) return;
  String line(s);
  line.trim();
  if (line.length() == 0) return;
  if (line.startsWith("P:") || line.startsWith("p:")) {
    doConfigSave(line.substring(2));
    Serial.println("{\"ok\":true}");
    logAdd("serial cfg applied");
    return;
  }
  if (line.equalsIgnoreCase("DSTATUS")) {
    Serial.println(statusJson());
    return;
  }
  /* ★ C3 移植新增：串口侧也能回读配置 —— 没有 App 时用它核对凭据是否写进去。
     固件原本只有 BLE 的 Q:config 这条路。 */
  if (line.equalsIgnoreCase("DCONFIG")) {
    Serial.println(cfgToJson());
    return;
  }
  /* ── CAN 只读嗅探的串口命令 ───────────────────────────────────
     CAN            打印最近 100 帧（"<ms> 0xID [dlc] xx xx …"）
     CANSTAT        速率/总数/每 ID 统计（JSON）
     CANCLR         清空缓冲与统计
     CANSPD=500     改速率（125/250/500/1000）
     CANRX=5        改接收脚（避开 8/9/18/19） */
  if (line.equalsIgnoreCase("CAN")) {
    Serial.print(canDumpText(100));
    return;
  }
  if (line.equalsIgnoreCase("CANSTAT")) {
    Serial.println(canStatJson());
    return;
  }
  if (line.equalsIgnoreCase("CANCLR")) {
    canClear();
    Serial.println("{\"ok\":true}");
    return;
  }
  if (line.startsWith("CANSPD=") || line.startsWith("canspd=")) {
    uint32_t k = (uint32_t)line.substring(7).toInt();
    bool ok = canSetSpeed(k);
    Serial.println(ok ? "{\"ok\":true}" : "ERR:spd");
    return;
  }
  if (line.equalsIgnoreCase("LOG")) {
    logPrintAll();
    return;
  }
  if (line.startsWith("LOGLIVE=") || line.startsWith("loglive=")) {
    bool on = line.substring(8).toInt() != 0;
    logSetLive(on);
    Serial.println(on ? "{\"ok\":true,\"live\":1}" : "{\"ok\":true,\"live\":0}");
    return;
  }
  if (line.equalsIgnoreCase("CANMARK")) {
    canMark();
    Serial.println("{\"ok\":true}");
    return;
  }
  if (line.equalsIgnoreCase("CANCHG")) {
    Serial.print(canChangedText());
    return;
  }
  if (line.startsWith("CANDEB=") || line.startsWith("candeb=")) {
    canSetDebounce((uint32_t)line.substring(7).toInt());
    Serial.println("{\"ok\":true}");
    return;
  }
  /* v1.83：隔离用 —— CANDBG=1 时收到帧只计数、不做任何处理 */
  /* v1.87：500k 采样点 */
  if (line.startsWith("CANSP=") || line.startsWith("cansp=")) {
    uint8_t sp = (uint8_t)line.substring(6).toInt();
    canSetSamplePoint(sp);
    Serial.printf("{\"ok\":true,\"sp\":%u}\n", (unsigned)canSamplePoint());
    return;
  }
  /* v1.86：台面 ACK 模式开关 */
  if (line.startsWith("CANNORM=") || line.startsWith("cannorm=")) {
    canSetNormalMode(line.substring(8).toInt() != 0);
    Serial.println(canNormalMode() ? "{\"ok\":true,\"norm\":1}" : "{\"ok\":true,\"norm\":0}");
    return;
  }
  if (line.startsWith("CANDBG=") || line.startsWith("candbg=")) {
    canSetSkipProc(line.substring(7).toInt() != 0);
    Serial.println(canSkipProc() ? "{\"ok\":true,\"skip\":1}" : "{\"ok\":true,\"skip\":0}");
    return;
  }
  if (line.startsWith("CANDOOR=") || line.startsWith("candoor=")) {
    int m = line.substring(8).toInt();
    canSetDoorMask((uint8_t)m);
    Serial.println("{\"ok\":true}");
    return;
  }
  if (line.startsWith("CANALL=") || line.startsWith("canall=")) {
    bool on = line.substring(7).toInt() != 0;
    bool ok = canSetAllFrames(on);
    Serial.println(ok ? "{\"ok\":true}" : "ERR:canall");
    return;
  }
  if (line.startsWith("CANRX=") || line.startsWith("canrx=")) {
    int pin = line.substring(6).toInt();
    bool ok = canSetRxPin(pin);
    Serial.println(ok ? "{\"ok\":true}" : "ERR:pin");
    return;
  }
  Serial.println("ERR:cmd");
}