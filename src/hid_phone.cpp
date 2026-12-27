#include "hid_phone.h"
#include "authwin.h"
#include "ble_key.h"
#include "cfg.h"
#include "logbuf.h"
#include "prox.h"
#include "blectl.h"
#include "plan.h"

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
#include <esp_gap_ble_api.h>

// ── 为什么是键盘 ──────────────────────────────────────────────
// 手机系统只对「输入设备」做强制自动回连：键盘、鼠标、手写笔、耳机。
// 其中只有 HID（键盘/鼠标）走 BLE GATT，并且允许第三方设备自己实现。
// 耳机是经典蓝牙（S3 没有 Classic），手表是普通 GATT 外设（系统不会主动连）。
// 所以这里伪装成一把标准 BLE 键盘：配对一次，之后走近就自动连，不用掏手机。

// 标准键盘报告描述符（Report ID 1，8 字节：修饰键 + 保留 + 6 键位）
static const uint8_t kReportMap[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00,
    0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
    0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03,
    0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65,
    0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xC0};

static BLEServer* g_srv = nullptr;
static BLEHIDDevice* g_hid = nullptr;
static BLEAdvertising* g_adv = nullptr;
/* ★ v1.20：键盘 input report 的句柄要留下。
   以前 `g_hid->inputReport(1);` 的返回值被直接丢掉，于是这 8 个字节
   **永远是未初始化的**（库只 createCharacteristic，从不 setValue）。 */
static BLECharacteristic* g_inReport = nullptr;

// 「没有按键」的那 8 个字节：修饰键 0 + 保留 0 + 6 个键位 0。
static const uint8_t kNoKey[8] = {0, 0, 0, 0, 0, 0, 0, 0};

// ── 配置通道（2026-11-30）────────────────────────────────────────────
//
// 为什么要有它：热点默认关闭（待机电流），App 的「同步到车钥匙」就没了入口。
// 这条特征让 App 先用已经连着的那根蓝牙链路说一句「开热点」，再切 WiFi 去推参数。
// 不开热点的时候这条特征什么也不占 —— 它不走射频常开，只是 GATT 表里多两行。
#define CFG_SVC_UUID  "4259C001-4155-544F-E0A9-E50E24DCCA9E"
#define CFG_CHR_UUID  "4259C002-4155-544F-E0A9-E50E24DCCA9E"

static BLEService* g_cfgSvc = nullptr;
static BLECharacteristic* g_cfgChr = nullptr;

class CfgWriteCb : public BLECharacteristicCallbacks {
  /* ★ v1.49：必须带 conn_id 的版本 —— 控制通道要按「这条链路是不是可信手机」
     放行，没有来源就无从判断。库的默认实现会转调无参版本，这里直接覆盖。 */
  void onWrite(BLECharacteristic* c, esp_ble_gatts_cb_param_t* param) override {
    bcMark(BC_SRC_BTC, BCT_CFG_WRITE);
    bcHwmAuto(2);
    /* ★★★ v1.46：这里不再是「开热点」的一条命令，而是整条控制通道
       （状态 / 日志 / 配置 / HID / 白名单 / OTA）。回调跑在 btc_task，
       栈只有 3072 字节 —— 只把字节原样交给 blectl，解析全在主循环做。 */
    std::string sv = c->getValue();
    uint16_t cid = param ? param->write.conn_id : 0xFFFF;
    bctlOnWrite((const uint8_t*)sv.data(), sv.size(), cid);
  }

  /* 读这条特征 = 读响应片。没有待取响应时返回判定状态文本（旧行为，
     手机上的波形和台账继续用）。拷贝缓冲是静态的，不占协议栈栈空间。 */
  void onRead(BLECharacteristic* c, esp_ble_gatts_cb_param_t* param) override {
    bcMark(BC_SRC_BTC, BCT_CFG_READ);
    bcHwmAuto(2);
    static char rbuf[BCTL_CHUNK + 8];
    uint16_t cid = param ? param->read.conn_id : 0xFFFF;
    size_t n = bctlOnRead(rbuf, sizeof(rbuf), cid);
    c->setValue((uint8_t*)rbuf, n);
  }
};

static volatile bool g_on = true;       // 页面开关
/* ★ v1.46：OTA 独占。刷固件期间只保留「我的手机」这一条链路，
   别的（车机反向连的 HID、家人手机）一律踢掉，并且停止广播不接新连接。 */
static volatile bool g_otaExcl = false;
static volatile uint16_t g_otaKeepConn = 0xFFFF;   /* v1.69：升级中的那条连接 */

/* v1.75：蓝牙回调里只记数字，打印统一放主循环做（btc_task 栈太小）。 */
static volatile uint16_t g_discConn = 0xFFFF;
static volatile uint8_t  g_discReason = 0;
static volatile bool     g_discPend = false;
static volatile uint16_t g_authConn = 0xFFFF;
static volatile uint8_t  g_authReason = 0;
static volatile bool     g_authPend = false;
static volatile int g_links = 0;        // 累计建立连接次数（诊断）
static volatile uint32_t g_discMs = 0;
static volatile uint32_t g_advMs = 0;
static volatile uint32_t g_advTryMs = 0;
static volatile uint32_t g_advFail = 0;  // 广播启动失败次数（诊断）
static bool g_advCfg = false;
static volatile bool g_advOn = false;    // 我们认为在广播
static volatile bool g_advOk = false;    // controller 确认在广播（ADV_START_COMPLETE 成功）

/* ── v1.60：手机链路的连接间隔按需切换 ──────────────────────────────
   空闲 1500ms，App 一说话立刻切 30ms，20 秒没动静再回 1500ms。
   这条链路平时只用来「证明手机还在」，每秒 30 次空包纯烧电；
   但 App 读一次状态 700 多字节、分好几片，1500ms 一片要六七秒，必须有快档。 */
#define LINK_ITV_SLOW   1200      // 1200 × 1.25ms = 1500ms
#define LINK_ITV_FAST     24      //   24 × 1.25ms = 30ms
#define LINK_SUP_TOUT    600      // 600 × 10ms = 6s（规范要求 > 2×间隔）
#define LINK_IDLE_MS   20000UL    // 20 秒没有控制命令 → 回慢档
static volatile uint16_t g_itvWanted = 0;   // 0 = 本轮还没请求过
static volatile uint16_t g_itvActual = 0;   // 手机最后实际给的（1.25ms 单位）
static volatile bool     g_wantFast = false; // v1.79：App 说过话，等 linkTick 去请求快档
static volatile uint32_t g_linkTouchMs = 0; // 最后一次控制命令的时刻
static volatile bool g_linkHoldFast = false; // OTA 期间一直保持快档
static uint32_t g_itvReqMs = 0;
// 绑定条数缓存：esp_ble_get_bond_device_num() 会往蓝牙任务队列排队，
// 在 GAP 回调里调用有卡死风险，所以只在主循环里查，回调里只读这份缓存。
static volatile int g_bondCache = 0;

/* ★ v1.55：链路「真的在动」的证据计数。
   v1.56：读 RSSI 与 notify 保活整块删除（判定不再吃信号值），这里不再需要
   任何计数器 —— 判定只问「这条链路在不在」。 */

// ★ 每个客户端单独记一条：一台设备断开不等于人走了（之前是单个 bool，
//   家里第二台绑过的设备一断就把「在场」清掉，手机连着也照样判离开）。
#define HID_MAX_PEER 3
struct HidPeer {
  uint8_t bda[6];
  bool used;
  bool enc;           // ★ 链路已用绑定密钥加密（SMP 认证通过）—— 这是「不是冒充」的唯一凭据
  bool addrOk;        // 地址等于「我的手机」（手机地址会轮换，只能当辅助线索）
  bool addrChecked;   // v1.43：地址比对已做过（比对在主循环里做，不在协议栈回调里）
  bool trusted;       // 最终可信：钉住密钥后以密钥为准，没钉住时才看地址
  bool bondedBefore;  // 连上时绑定表里已有记录（地址可能轮换，只能当线索）
  bool pairSeen;      // 这条链路上真的跑过一轮 SMP 配对（收到 KEY_EVT）
  bool ltkOk;         // 本次是用「已经存在的那把绑定密钥」加密的，不是现场新配对
  bool newPair;       // 本次是现场新配对（密钥第一次生成）
  bool authPending;   // 认证刚过，等主循环查完绑定表再决定能不能信
  uint32_t authMs;
  uint32_t tryMs;     // 上次主动催加密的时间
  uint8_t tries;      // 催了几次
  uint8_t nudgeN;     // ★ 2026-12-14：由「App 写入」触发的加密催促次数（上限 3，防刷屏）
  bool authWin;       // ★ 2026-12-14：本次 AUTH_CMPL 成功时配对窗口是开着的（之后关窗不能翻案）
  uint64_t keyFp;     // ★ v2.2.5.5：本次链路的 LTK 指纹（配对实例身份，不随 RPA 变化）
  bool keyFpOk;       // 本次 AUTH_CMPL 是否带回了有效 key
  bool recovery;      // ★ 2.2.15：这条未加密链路正在走 App 恢复入口（Q:status/Q:log/H:pair），别再催加密
  uint16_t connId;
  uint16_t mtu;       // ★ v2.2.5.6：协商后的 MTU；未协商时 23
  uint32_t connMs;
};
static HidPeer g_peers[HID_MAX_PEER];

/* ★ v2.2.5：最近一次「动作侧主动断开」的时刻（只含手动 H:kick 和
   窗口外拒绝新配对这类明确动作；不再有未加密超时踢链）。 */
static volatile uint32_t g_lastKickMs = 0;
/* ★ 2026-12-14（走近解锁慢）：手机链路刚变可信 → 请求主循环去「预热车机会话」。
   ★ v2.2.5.12：不能在认证一成功就立刻预热 —— 现场 2.2.5.11 日志：
   4.6s 认证成功 → 4.6s 立刻排 cmd=0 扫广播（1s）→ 5.9s ARRIVE 刚好在扫描
   结束之后才到，g_controlPending 没来得及拦 → 预热去连车机卡 30 秒，
   把 ARRIVE 的 0x05 解锁饿死 32 秒，还在 30s 超时那拍把手机链路也带断
   （r=0x16）。ARRIVE 本身就要求链路稳定 2 秒，认证后 ~1.2s 就会触发；
   所以这里把预热推迟到认证后 3 秒，届时若 ARRIVE/动作链已排队就直接让路。 */
static volatile uint32_t g_prearmAt = 0;
/* ★ 2026-12-14：认证/踢链的记账（Q:status 里能看到，现场不用串口也能数） */
static volatile uint32_t g_authFail = 0;   /* AUTH_CMPL 失败总次数 */
static volatile uint32_t g_auth06   = 0;   /* 其中 reason=0x06（key missing）的次数 */
static volatile uint32_t g_kickCnt  = 0;   /* 手动踢链 + 窗口外拒绝新配对的次数 */

static HidPeer* peerFind(const uint8_t* bda) {  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && memcmp(g_peers[i].bda, bda, 6) == 0) return &g_peers[i];
  return nullptr;
}

/* ★ v2.2.5.5：用 LTK 生成配对实例指纹。手机 RPA 会变，但同一把 LTK 不变，
   所以白名单按这个指纹匹配，而不是按 BDA。 */
static uint64_t keyFingerprint(const uint8_t* k) {
  uint64_t h = 1469598103934665603ULL;   /* FNV-1a 64 */
  for (int i = 0; i < 16; i++) {
    h ^= (uint64_t)k[i];
    h *= 1099511628211ULL;
  }
  return h;
}
static void keyFpToHex(uint64_t v, char* out, size_t cap) {
  snprintf(out, cap, "%016llX", (unsigned long long)v);
}

/* ★ v2.2.5.7（补回 2.2.6 的快速回连认证事件暂存）：AUTH_CMPL / KEY_EVT 可能
   比 GATTS onConnect 更早到；peerFind 找不到时不能把成功结果丢掉，否则链路
   一直 enc=0，用户看到“连上了但不解锁”。按 BDA 暂存 5 秒，peer 建好后补记。 */
#define AUTH_PEND_MAX 4
#define AUTH_PEND_TTL_MS 5000
struct PendingAuth {
  uint8_t bda[6];
  bool used;
  bool hasAuth;
  bool success;
  bool pairSeen;
  bool authWin;
  uint64_t keyFp;
  bool keyFpOk;
  uint32_t ms;
};
static PendingAuth g_pendAuth[AUTH_PEND_MAX];
static portMUX_TYPE g_authPendMux = portMUX_INITIALIZER_UNLOCKED;

static void authPendTouch(const uint8_t* bda, bool hasAuth, bool success,
                          bool pairSeen, bool authWin, uint64_t keyFp, bool keyFpOk) {
  portENTER_CRITICAL(&g_authPendMux);
  int slot = -1;
  for (int i = 0; i < AUTH_PEND_MAX; i++) {
    if (g_pendAuth[i].used && memcmp(g_pendAuth[i].bda, bda, 6) == 0) {
      slot = i;
      break;
    }
  }
  if (slot < 0) {
    for (int i = 0; i < AUTH_PEND_MAX; i++) {
      if (!g_pendAuth[i].used) { slot = i; break; }
    }
  }
  if (slot >= 0) {
    PendingAuth& p = g_pendAuth[slot];
    if (!p.used) {
      memset(&p, 0, sizeof(p));
      memcpy(p.bda, bda, 6);
      p.used = true;
    }
    if (pairSeen) p.pairSeen = true;
    if (hasAuth) {
      p.hasAuth = true;
      p.success = success;
      p.authWin = authWin;
      p.keyFp = keyFp;
      p.keyFpOk = keyFpOk;
    }
    p.ms = millis();
  }
  portEXIT_CRITICAL(&g_authPendMux);
}

static void authPendApply() {
  portENTER_CRITICAL(&g_authPendMux);
  for (int i = 0; i < AUTH_PEND_MAX; i++) {
    PendingAuth& p = g_pendAuth[i];
    if (!p.used) continue;
    if (millis() - p.ms > AUTH_PEND_TTL_MS) {
      p.used = false;
      continue;
    }
    HidPeer* e = peerFind(p.bda);
    if (!e) continue;
    if (p.pairSeen) e->pairSeen = true;
    if (p.hasAuth && p.success && !e->enc) {
      e->enc = true;
      e->authPending = true;
      e->authMs = millis();
      e->authWin = p.authWin;
      if (p.keyFpOk) { e->keyFp = p.keyFp; e->keyFpOk = true; }
    }
    p.used = false;
  }
  portEXIT_CRITICAL(&g_authPendMux);
}

/* v2.2.14：断链时清掉同地址残留的暂存认证事件。
   以前 KEY_EVT 暂存 5 秒，上一条异常中断的新配对刚断开、同地址马上重连时，
   残留的 pairSeen 会把新连接误抬成 newPair。若同地址新链路已经建好则不清，
   避免旧连接的断开事件把新连接的事件误删。 */
static void authPendClear(const uint8_t* bda) {
  portENTER_CRITICAL(&g_authPendMux);
  for (int i = 0; i < AUTH_PEND_MAX; i++) {
    if (g_pendAuth[i].used && memcmp(g_pendAuth[i].bda, bda, 6) == 0) {
      memset(&g_pendAuth[i], 0, sizeof(PendingAuth));
    }
  }
  portEXIT_CRITICAL(&g_authPendMux);
}

// ★ 只认「我的手机」：车机、家人手机都可能把 CarKeyLink 当键盘绑走。
//   不认地址的话，关掉自己手机蓝牙，车机那条链路照样给出 -60 的信号，
//   于是一直「在场」，还会按阈值来回开关锁。
static void peerToStr(const uint8_t* b, char* out, size_t cap);

static bool trustSet() { return cfgTrustAddr().length() >= 17; }

// ★ 没指定「我的手机」时返回 false：宁可不解锁，也不允许任何连上的设备当钥匙。
//   以前空值等于「谁都算」，等于把车钥匙交给第一个连上来的设备。
/* ★ v1.32：这条判断会在蓝牙回调里被调用（onConnect）。
   原来每次都 cfgTrustAddr() 取一个 String 再 equalsIgnoreCase —— 两次堆分配、
   一堆内联代码，全在只剩 320 字节栈的协议栈任务上跑。
   改成主循环维护一份纯 char 缓存，回调里只做一次 17 字节比较。 */
static volatile bool g_trustSetCache = false;
static char g_trustBdaCache[18] = {0};

static void refreshTrustCache() {
  String t = cfgTrustAddr();
  bool on = t.length() >= 17;
  g_trustSetCache = on;
  if (on) {
    strncpy(g_trustBdaCache, t.c_str(), 17);
    g_trustBdaCache[17] = 0;
  } else {
    g_trustBdaCache[0] = 0;
  }
}

static bool bdaIsTrusted(const uint8_t* bda) {
  if (!g_trustSetCache) return false;
  char s[18];
  peerToStr(bda, s, sizeof(s));
  return strcasecmp(s, g_trustBdaCache) == 0;
}


// ★ 配对窗口：允许「现场新配对」的时间段。
//   绑定过手机之后，任何新配对都必须落在窗口里 —— 别人抄了地址在楼下重新配对，
//   不在窗口就当场断开并删掉他刚建的绑定。
//   窗口由「把这台设为我的手机」按钮打开（没连上加密链路时自动开 3 分钟）。
static volatile uint32_t g_pairUntil = 0;

static bool pairWindowOpen() {
  if (!g_pairUntil) return false;
  return (int32_t)(millis() - g_pairUntil) < 0;
}

/* v1.32：这个函数也会被蓝牙回调调用（认证失败 0x06 那条路），
   所以不能在这里格式化，只记下秒数，由 hidLoop 打印。 */
static volatile uint32_t g_pairWinLog = 0;

/* v1.32：给其它回调（WiFi 事件、蓝牙事件）用的「请求预热」入口。
   只写一个 bool，不碰 String，任何任务里都能安全调用。 */

void hidOpenPairWindow(uint32_t ms) {
  g_pairUntil = millis() + ms;
  if (!g_pairUntil) g_pairUntil = 1;
  g_pairWinLog = ms / 1000;
}

/* ★ v1.51：窗口也能用 BOOT 键关掉（再按一次），不必等它自己走完。 */
void hidClosePairWindow() {
  g_pairUntil = 0;
  g_pairWinLog = 0;
}

uint32_t hidPairWindowLeftMs() {
  if (!pairWindowOpen()) return 0;
  return (uint32_t)(g_pairUntil - millis());
}

/* ★ v1.50：有人在控制通道上敲门，但这条链路还没加密 —— 不等 1.2 秒的退避，
   下一圈主循环立刻向手机发起加密。手机是已绑定设备，拿 LTK 一加密就通了；
   没绑定就按正常配对流程走。只记 conn_id，回调（btc_task）里不调 GAP。 */
static volatile uint16_t g_nudgeConn = 0xFFFF;
void hidNudgeEncrypt(uint16_t connId) { g_nudgeConn = connId; }

/* ★ v2.2.14：保留诊断字段兼容 App（自动路径已不再删 bond，bondDel 正常恒为 0）。 */
static volatile uint8_t  g_bondDelWhy = 0;
static volatile uint32_t g_bondDel = 0;
static volatile uint32_t g_bondDelMs = 0;


// ★ 在场 = 已加密 + 是我的手机。只判地址不判加密的话，
//   别人把自己的蓝牙地址改成你的 MAC 就能连上来触发解锁。
static bool peerAny() {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && g_peers[i].trusted) return true;
  return false;
}

static int peerCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && g_peers[i].trusted) n++;
  return n;
}

// 诊断用：链路上到底连了几台、几台完成了加密。
// 绑定按钮失败时，页面要能说清是「没连上」还是「连上了但没加密」。
static int peerLinkCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used) n++;
  return n;
}

static bool isCarBda(const uint8_t* bda);

/* 2.2.15：只数“手机”的加密链路。车机偶尔会把 CarKeyLink 当键盘连上来，
   它也可能加密，但绝不能算成“已有加密手机在线”，否则未配对恢复会被它挡住。 */
static int peerPhoneEncCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && !isCarBda(g_peers[i].bda)) n++;
  return n;
}

static int peerEncCount() {
  int n = 0;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc) n++;
  return n;
}

// 有没有「用已保存的绑定密钥完成加密」的可信链路：
// 页面上的「密钥已验证」只看这个，不看有没有读过密钥字节。
static bool peerLtkAny() {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].enc && g_peers[i].trusted && g_peers[i].ltkOk) return true;
  return false;
}

// 用来清陈旧条目：任何「连着」的条目，不管加没加密
static bool peerUsedAny() {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used) return true;
  return false;
}

// 回调在蓝牙任务里写、网页任务里读：用定长缓冲 + 整体覆盖，别在跨任务共享 String
static char g_peerStr[18] = {0};

static void peerToStr(const uint8_t* b, char* out, size_t cap) {
  static const char* H = "0123456789ABCDEF";   // v1.32：不用 snprintf（回调栈只剩 320 字节）
  int p = 0;
  for (int i = 0; i < 6 && p + 3 < (int)cap; i++) {
    out[p++] = H[b[i] >> 4];
    out[p++] = H[b[i] & 0x0F];
    if (i != 5) out[p++] = ':';
  }
  out[p] = 0;
}

// 车机也会把 CarKeyLink 当键盘绑走。它连上来时不要主动发起配对
// （会在车机屏上弹配对框），交给未加密超时那条路断开即可。
static bool isCarBda(const uint8_t* bda) {
  char s[20];
  peerToStr(bda, s, sizeof(s));
  /* ★ v1.38：这里原来每次调用都要构造 3 个 String（含 bleLastAddr() 的返回值），
     而 bleLastAddr 背后是 blejob 任务在改写的字段 —— 一边 realloc 一边 memcpy，
     堆一旦被踩就是「连车机时莫名 panic」。改成读定长快照 + 手写大小写无关比较。 */
  char l[20];
  bleLastAddrInto(l, sizeof(l));
  auto eqi = [](const char* x, const char* y) {
    for (;; x++, y++) {
      char cx = *x, cy = *y;
      if (cx >= 'a' && cx <= 'z') cx = (char)(cx - 32);
      if (cy >= 'a' && cy <= 'z') cy = (char)(cy - 32);
      if (cx != cy) return false;
      if (!cx) return true;
    }
  };
  if (l[0] && eqi(l, s)) return true;
  String a = cfgCachedAddr();          // 配置项，改的频率极低，留着 String
  return a.length() >= 17 && a.equalsIgnoreCase(String(s));
}

class PhoneCb : public BLEServerCallbacks {
  void onConnect(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    bcMark(BC_SRC_BTC, BCT_GATTS_CONN);
    bcHwmAuto(5);
    char b[20];
    peerToStr(p->connect.remote_bda, b, sizeof(b));

    HidPeer* e = peerFind(p->connect.remote_bda);
    if (!e) {
      for (int i = 0; i < HID_MAX_PEER && !e; i++)
        if (!g_peers[i].used) e = &g_peers[i];
    }
    if (e) {
      memset(e, 0, sizeof(HidPeer));      // 复用槽位必须清干净，别把上一台的 ltk/enc 带过来
      memcpy(e->bda, p->connect.remote_bda, 6);
      e->used = true;
      e->connId = p->connect.conn_id;
      e->mtu = 23;                        // v2.2.5.6：等 GATTS MTU 事件更新真实值
      e->enc = false;                     // ★ 连上不等于可信：等 SMP 认证成功才算
      /* ★ v1.43：地址比对挪到主循环（见 hidLoop）。
         这条回调跑在 btc_task，进到这里的实测余量只有 284 字节；而
         bdaIsTrusted() 要拿 g_pubMux（portMAX_DELAY 阻塞）再构造两个 String。
         在一次「手机重连」的现场里（131146ms srvConn → 293ms 后 panic），
         这条是唯一还在协议栈任务里做堆分配 + 阻塞取锁的路径，先摘掉。 */
      e->addrOk = false;
      e->addrChecked = false;
      // 地址匹配只表示「应该是我的手机」，能不能信要等加密认证完（ltkOk）再定
      e->trusted = false;
      e->connMs = millis();
      /* v1.60：新链路从「现在」开始算空闲，间隔等主循环去请求 ——
         这条回调跑在协议栈任务里，不能在这里调 GAP 的更新接口。 */
      g_itvWanted = 0;
      g_linkTouchMs = millis();
          // v1.43：「陌生设备」那条日志也等主循环判完地址再打（见 hidLoop）
      // ★ 每条新连接都要主动发起加密，不再只在「地址对得上」时才做：
      //   ① 第一次绑定前还没存地址，不发起就永远等不到 AUTH_CMPL，按钮永远点不动；
      //   ② 手机用的是可解析随机地址，过一段时间就换一个，按地址判断会认不出自己手机。
      //   请求动作放到 hidLoop（主循环任务）里发：回调在蓝牙任务里，
      //   这里读车机地址缓存属于跨任务访问，放到主循环更稳。
      e->tryMs = 0;
      e->tries = 0;
    }
    // 列表只用来显示「最新一条」，真正判定走 g_peers
    strncpy(g_peerStr, b, sizeof(g_peerStr) - 1);
    g_peerStr[sizeof(g_peerStr) - 1] = 0;

    g_links++;
    /* ★ 2026-12-25（真机：车机把 CarKeyLink 当键盘连上来后，手机再也搜不到设备，
       走近不自动连，只有打开 App 直连才解锁）：
       控制器在任意连接建立时会停掉广播，但 onConnect 原来没把 g_advOk 清掉；
       车机那条未加密链路不算 peerAny()，hidLoop 以为广播还在跑，永远不重开。
       先在连接回调里把广播状态清掉，由 hidLoop 按 peerAny()/窗口重新决定是否广播；
       车机连着但手机没连时，广播会在下一拍自动恢复。 */
    g_advOn = false;
    g_advOk = false;
    g_advTryMs = millis() - 1500UL;
    /* v1.32：原来这里 Serial.printf + logf 双份格式化，在 3KB 协议栈任务里必炸，已删 */
    logDefer(DL_PEER_LINK, p->connect.remote_bda, 0, 0);   // v1.32：格式化留给主循环
    /* ★ v1.45：这里不再预热车机链路。
       预热 = 立刻扫广播 + 连车机 + 认证，整个过程占射频 1~2 秒，正好压在
       「手机刚连上、人正在走近」这段最需要稳定采样的时间上。
       车机地址是持久化缓存的（cfgCachedAddr），真到解锁那一步直接连，
       不用扫描，省下的这一两秒换的是采样不丢拍。 */
  }

  void onMtuChanged(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    /* ★ v2.2.5.6：记录每条连接协商后的 MTU，Q:log 才能按真实 MTU 收窄。 */
    for (int i = 0; i < HID_MAX_PEER; i++) {
      if (g_peers[i].used && g_peers[i].connId == p->mtu.conn_id) {
        g_peers[i].mtu = p->mtu.mtu;
        break;
      }
    }
  }

  void onDisconnect(BLEServer* s, esp_ble_gatts_cb_param_t* p) override {
    bcMark(BC_SRC_BTC, BCT_GATTS_DISC);
    /* ★ v1.75：这里**不能** Serial.printf。
       onDisconnect 跑在 btc_task（栈 3KB，进回调时余量只剩两三百字节），
       printf 的栈开销和 USB 写可能直接把协议栈任务搞崩 ——
       表现就是串口和蓝牙同时静默、只能断电。改成只记数字，主循环打印。 */
    g_discConn = p->disconnect.conn_id;
    g_discReason = p->disconnect.reason;
    g_discPend = true;
    char b[20];
    peerToStr(p->disconnect.remote_bda, b, sizeof(b));
    uint32_t dur = 0;
    HidPeer* e = peerFind(p->disconnect.remote_bda);
    // 地址类型对不上时 peerFind 会落空，用 conn_id 兜底
    for (int i = 0; i < HID_MAX_PEER && !e; i++)
      if (g_peers[i].used && g_peers[i].connId == p->disconnect.conn_id) e = &g_peers[i];
    if (e) {
      dur = millis() - e->connMs;
      memset(e, 0, sizeof(HidPeer));
    }
    g_discMs = millis();
    g_advOn = false;          // 广播随连接被系统停掉了，标记为待重开
    g_advOk = false;
    /* v2.2.14：没有新链路同地址还在时，清掉上一条连接遗留的暂存认证事件。 */
    bool sameAddrAlive = false;
    for (int i = 0; i < HID_MAX_PEER; i++) {
      if (g_peers[i].used && memcmp(g_peers[i].bda, p->disconnect.remote_bda, 6) == 0) {
        sameAddrAlive = true;
        break;
      }
    }
    if (!sameAddrAlive) authPendClear(p->disconnect.remote_bda);
    // ★ 记下 reason：0x16=对端主动断、0x08=连接超时、0x13=对端终止、0x3B=不可接受参数。
    //   没有这个码，20 秒一次的断链到底是谁断的只能猜。

    logDefer(DL_PEER_GONE, p->disconnect.remote_bda, (uint8_t)p->disconnect.reason,
             (uint16_t)(dur / 1000));
    // 还有别的客户端连着就不算人走了
    if (peerAny() && !g_peerStr[0]) strncpy(g_peerStr, b, sizeof(g_peerStr) - 1);
  }
};

// ★ GAP 事件（认证 / 密钥 / 广播状态）。setCustomGapHandler 是「追加」而不是替换，
//   不会影响 Arduino 自己的广播/扫描处理。
//   v1.56：read_rssi 的回包处理已删除 —— 判定不再读任何信号值。
static void onGap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t* p) {
  bcHwmAuto(1);                       // v1.31：这条回调跑在协议栈任务，栈有多紧只有这里能量
  bcSetGapEvt((uint32_t)event);
  // ★ 广播到底开没开，只有这个事件说了算。
  //   以前 start() 是 void，controller 拒绝（射频被车机链路占着、状态机还在
  //   disconnect 收尾）我们照样把 g_advOn 置 true，于是再也不重试 ——
  //   手机断开之后就永远搜不到这台设备。
  if (event == ESP_GAP_BLE_ADV_START_COMPLETE_EVT) {
    if (p->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
      g_advOn = true;
      g_advOk = true;
      g_advMs = millis();
    } else {
      g_advOn = false;
      g_advOk = false;
      g_advFail++;
      logDefer(DL_ADV_FAIL, nullptr, (uint8_t)p->adv_start_cmpl.status, 0);
    }
    return;
  }
  if (event == ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT) {
    g_advOn = false;
    g_advOk = false;
    return;
  }
  /* v1.60：连接间隔到底谈成了多少 —— 我们只能「请求」，手机可以不理。
     没有这条日志，「设了 1500ms 但没生效」永远只能靠猜。 */
  if (event == ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT) {
    g_itvActual = p->update_conn_params.conn_int;
    logf("conn itv=%ums lat=%u to=%ums st=%d",
         (unsigned)(p->update_conn_params.conn_int * 5 / 4),
         (unsigned)p->update_conn_params.latency,
         (unsigned)(p->update_conn_params.timeout * 10),
         (int)p->update_conn_params.status);
    return;
  }
  if (event == ESP_GAP_BLE_KEY_EVT) {
    // ★ 只有真跑过一轮 SMP 配对，才会收到这个事件。
    //   用它区分「用已有 LTK 重新加密」和「现场新配了一对密钥」，
    //   比拿地址去绑定表里比对可靠（安卓地址会轮换），也不依赖读到密钥字节。
    HidPeer* e = peerFind(p->ble_security.ble_key.bd_addr);
    if (e) e->pairSeen = true;
    else authPendTouch(p->ble_security.ble_key.bd_addr, false, false, true, false, 0, false);
    return;
  }
  if (event == ESP_GAP_BLE_AUTH_CMPL_EVT) {
    char b[20];
    peerToStr(p->ble_security.auth_cmpl.bd_addr, b, sizeof(b));
    /* 先把这次认证的 LTK 指纹算出来；peer 没建时也要连同成功结果一起暂存。 */
    uint64_t kfp = 0;
    bool kok = false;
    if (p->ble_security.auth_cmpl.success && p->ble_security.auth_cmpl.key_present) {
      const uint8_t* kk = (const uint8_t*)p->ble_security.auth_cmpl.key;
      bool nz = false;
      for (int i = 0; i < 16; i++) if (kk[i]) { nz = true; break; }
      if (nz) { kfp = keyFingerprint(kk); kok = true; }
    }
    HidPeer* e = peerFind(p->ble_security.auth_cmpl.bd_addr);
    if (!e) {
      if (p->ble_security.auth_cmpl.success)
        authPendTouch(p->ble_security.auth_cmpl.bd_addr, true, true, false,
                      pairWindowOpen(), kfp, kok);
      logDefer(DL_AUTH_NOENT, p->ble_security.auth_cmpl.bd_addr, 0, 0);
      return;
    }

    if (!p->ble_security.auth_cmpl.success) {
      // 地址对得上却过不了认证 = 有人冒充这个 MAC，或者双方配对记录已经不一致。
      // 这种连接一律作废，不给它任何「在场」时间。
      uint8_t reason = p->ble_security.auth_cmpl.fail_reason;
      g_authFail++;                     /* ★ 2026-12-14：Q:status 的 authF */
      /* ★ 2026-12-14：这条链路在这次事件之前**已经加密过**。
         正常情况下已经加密/可信的链路不会再收到 AUTH_CMPL；真收到也多是一次
         重加密/手机侧重新协商。无论原因是什么，都不能因为这次失败去删它的 bond
         —— 那正是用户看到的「已加密链路的配对被无缘无故踢掉」。 */
      bool wasEnc = e->enc;
      e->enc = false;
      e->trusted = false;
      e->keyFpOk = false;
      e->keyFp = 0;
      /* ★ v1.75：同 onDisconnect —— 回调里不打印，只记数字。 */
      g_authConn = e->connId;
      g_authReason = reason;
      g_authPend = true;
      logDefer(DL_AUTH_FAIL, p->ble_security.auth_cmpl.bd_addr, reason, 0);
      // 0x06 = PIN_OR_KEY_MISSING：手机里存着密钥，这边没有或对不上
      // （最典型的原因是用 USB 刷合并镜像，把 NVS 里的绑定一起覆盖了）。
      if (reason == 0x06) {
        /* ★★★ v2.2.5（用户要求：只有加密链路才能控车，非加密不控制即可，
           **不要踢配对**）：
           这里不删 bond、不断链。0x06 至少有三种来路：
             ① 真的密钥不匹配（整片刷过 NVS）；
             ② 手机 RPA 轮换后设备没能解析回身份地址；
             ③ 链路抖动 / OTA 把 SMP 打断（手机那边也会报这个码）。
           删 bond 会把好配对也毁掉；而断链会让手机以为配对失败，进一步删掉
           手机侧的 bond。现在只记账并打开配对窗口，让链路留着，等下一次认证。
           未加密期间它不会控车（hidConnected 要求 enc && trusted）。 */
        g_auth06++;
        bool kickedByUs = (g_lastKickMs != 0) && (millis() - g_lastKickMs < 5000UL);
        bool otaNow = bctlOtaActive();
        logf("auth 0x06 kept (kicked=%d ota=%d bonds=%d enc=%d)",
             (int)kickedByUs, (int)otaNow, (int)g_bondCache, (int)wasEnc);
        /* v2.2.5：不自动开配对窗口。用户要求只有 BOOT / App 开关才能开窗；
           这里保留链路、不删 bond，用户需要重配时自己按 BOOT 或 App 打开。 */
      }
      return;
    }

    /* ★★★ 2026-12-14（「已加密链路的配对又被踢」）：
       这条链路**已经**加密/可信了，又收到一次 AUTH_CMPL 成功（重复事件，
       或手机发起重新加密）。以前这里会把 authPending 再置一遍，hidLoop 里
       重新按 `pairSeen` / 绑定条数判成 `newPair`，窗口已经关了 → 删 bond + 断链。
       这就是一条好端端的加密链路被「重新审判」的入口。
       现在：已经加密的链路对成功事件保持幂等 —— 只记账，不再进入判定，
       更不会走删 bond 的分支。 */
    /* ★ v2.2.5.5：AUTH_CMPL 带回的 key 作为配对实例标识（密码学上应就是 LTK）。
       指纹已在上面的 GAP 入口算好；key 缺失/全零时 keyFpOk=false，回连退化为 MAC 匹配。 */
    if (e->enc) {
      if (kok && !e->keyFpOk) { e->keyFp = kfp; e->keyFpOk = true; }
      logDefer(DL_AUTH_OK, p->ble_security.auth_cmpl.bd_addr, (uint8_t)(e->pairSeen ? 1 : 0), 0);
      return;
    }
    e->keyFp = kfp;
    e->keyFpOk = kok;
    e->enc = true;
    // ★ 「这次是新配对还是老密钥」要查绑定表才能确认，而绑定表 API 会往
    //   蓝牙任务队列里排队 —— 在 GAP 回调里调用有卡死风险（回调本身就跑在
    //   蓝牙任务里）。所以这里只记账，判定统一交给 hidLoop。
    e->authPending = true;
    e->authMs = millis();
    /* ★ 配对窗口的状态必须按「认证发生的那一刻」记账：hidLoop 处理可能晚几拍，
       这期间窗口可能刚好被 H:trust / BOOT 关掉；不能因此把已合法完成的配对当作
       「窗口外新配对」删掉。 */
    e->authWin = pairWindowOpen();
    logDefer(DL_AUTH_OK, p->ble_security.auth_cmpl.bd_addr, (uint8_t)(e->pairSeen ? 1 : 0), 0);
    return;
  }

  /* v1.56：read_rssi 已整体删除。判定只看链路在不在，不再需要任何信号值。 */
}

static void configureAdvOnce() {
  if (g_advCfg) return;
  g_advCfg = true;
  g_adv = BLEDevice::getAdvertising();
  // ★ 只加一个 16 位服务 UUID：库会把每个 UUID 展开成 16 字节，
  //   加两个就 32 字节，超过 31 字节上限，广播配置直接失败。
  g_adv->addServiceUUID(BLEUUID((uint16_t)0x1812));
  g_adv->setAppearance(HID_KEYBOARD);
  g_adv->setScanResponse(true);   // 名字放扫描响应里，主广播只带 UUID + 外观
  /* ★★★ 2026-12-14（用户：「连上那步太慢，回连是手机蓝牙自己干的，以前没这么慢」）：
     **v1.60 把广播间隔从 60~100ms 改成 500ms，就是这里埋的雷。**
     当时的理由写的是「靠近解锁不看广播，看链路在不在」—— 这句话是错的：
     手机（central）要发 CONNECT_IND，前提是**先收到我们这一包 ADV_IND**。
     广播 500ms 一次意味着：
       · 手机第一次尝试最多要等 500ms 才碰到我们的广播包；
       · 手机扫描是占空比的（扫一阵停一阵），错过就要等它下一个扫描窗；
       · 几次错过就叠加成「站在车边等几秒」。
     现在回到 40ms（单位 0.625ms，0x40 = 64 → 40ms）：每秒 25 包。
     只有「没有可信手机连着」的时候才广播（有人连着时 hidLoop 会停掉广播），
     而设备是车上常电，这点空口开销无所谓 —— 换来的是回连延迟从「几百毫秒~几秒」
     变成「几十毫秒」。 */
  g_adv->setMinInterval(0x40);
  g_adv->setMaxInterval(0x40);
  /* 连接间隔的偏好值由 hidLinkTick 在连上之后用
     esp_ble_gap_update_conn_params 主动请求（这个库的 setMinPreferred
     只是存了个变量，从来没有下发过 —— 以前写在这的两行是死代码）。 */
  g_adv->setMinPreferred(0x04B0);   // 1500ms
  g_adv->setMaxPreferred(0x04B0);
}

/* ★ v1.22（2026-12-01「发射功率写成可调 放到 esp32 界面」「手机不在旁边必须低功率」）
   8 档映射到 ESP32 的功率等级。lvl 越大越强：
     0=-12dBm 1=-9 2=-6 3=-3 4=0 5=+3 6=+6 7=+9
   三个用途一起设：连接(DEFAULT)、广播(ADV)、扫描(SCAN) —— 只设一个的话，
   广播弱了手机根本发现不了设备，等于把自己藏起来。 */
void hidSetTxPower(uint8_t lvl) {
  static const esp_power_level_t kMap[8] = {
    ESP_PWR_LVL_N12, ESP_PWR_LVL_N9, ESP_PWR_LVL_N6, ESP_PWR_LVL_N3,
    ESP_PWR_LVL_N0,  ESP_PWR_LVL_P3, ESP_PWR_LVL_P6, ESP_PWR_LVL_P9
  };
  if (lvl > 7) lvl = 7;
  esp_power_level_t v = kMap[lvl];
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, v);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, v);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_SCAN, v);
}

static void startAdv() {
  if (!g_adv) return;
  g_advTryMs = millis();
  g_advOk = false;
  g_adv->start();
  g_advOn = true;   // 先按已开记；ADV_START_COMPLETE 失败会纠正回 false 再重试
  g_advMs = millis();
}

void hidBegin() {
  g_on = cfgHidEn();

  // ★ 发射功率：协议栈没设过时默认 +3dBm。这里拉到 +9dBm（BLE 档位上限普适值，
  //   再高的 +12/+15/+21 取决于芯片批次与供电，设了也只按实际能力出）。
  //   ADV 管广播包，DEFAULT 管连接（连接建立后不能按句柄设时走这条），SCAN 管扫描。
  /* v1.22：功率改由 hidSetTxPower 统一设（界面可调 + 人不在旁边自动降档）。
     这里只把初始值落到用户配置上，不再写死 +9dBm。 */
  hidSetTxPower(cfgTxPower());
  logf("HID tx pwr=%d", (int)esp_ble_tx_power_get(ESP_BLE_PWR_TYPE_ADV));  // 11 = +9dBm

  g_srv = BLEDevice::createServer();
  if (!g_srv) {
    Serial.println("[HID] server fail");
    return;
  }
  /* ★★★ v1.46：本机 MTU 必须显式设到 517。
     默认值是 23 —— 手机请求 517 时服务端会回「我只能 23」，协商结果还是 23，
     单包只剩 20 字节。那样日志要读 900 多次、OTA 要写 8 万片，彻底不可用。
     设成 517 后：单次读 480 字节、单次写 505 字节（OTA 片），是整条 BLE
     控制通道能工作的前提。 */
  BLEDevice::setMTU(517);
  g_srv->setCallbacks(new PhoneCb());
  BLEDevice::setCustomGapHandler(onGap);   // 认证/密钥事件 + 广播状态

  g_hid = new BLEHIDDevice(g_srv);
  g_hid->manufacturer()->setValue("CarKey");
  g_hid->pnp(0x02, 0x0A12, 0x0001, 0x0100);   // 厂商位随意，手机不校验
  /* ★ v1.20：flags 从 0x01 改成 0x00。
     0x01 = HIDInfoFlags bit0「RemoteWake」，等于告诉手机「我可以把你从睡眠里叫醒」。
     这台设备从头到尾不需要唤醒手机，关掉。 */
  g_hid->hidInfo(0x00, 0x00);
  g_hid->reportMap((uint8_t*)kReportMap, sizeof(kReportMap));

  /* ★★★ v1.20（2026-11-30 用户「我确定是 hid 问题导致的」）：
     真凶就在这里。BLEHIDDevice::inputReport() 只创建特征
     （PROPERTY_READ | PROPERTY_NOTIFY），**从不 setValue**。
     GATT 属性表里那 8 个字节就是堆上残留数据。

     安卓的 HID host 在配对/重连后必然会 READ 一次 input report 的当前值。
     读到的脏字节若落在修饰键位（0xE0 LeftCtrl / 0xE1 LShift / 0xE2 LAlt /
     0xE3 LeftGUI / 0xE7 RightGUI），系统就当成「有键按下」，而且是一直按着
     —— 表现就是屏幕自己动、弹助手/多任务、焦点乱跳，手指滑动被打断。
     这台设备根本不需要敲任何键，所以显式写 8 个 0：任何时刻被读都是「无按键」。
     写在本服务 start 之前，属性表一开始就是干净的。 */
  g_inReport = g_hid->inputReport(1);
  if (g_inReport) {
    g_inReport->setValue((uint8_t*)kNoKey, sizeof(kNoKey));
    /* v1.56：不再定期 notify（保活整块删除）。报告值只保留「全 0」，
       防止手机读属性时拿到脏字节被当成按键按下。 */
  }
  g_hid->outputReport(1);                     // 手机要写 LED 状态，给个落点免得报错
  g_hid->startServices();

  /* ★ v1.20：电池特征同样是「通知默认开、值从未设置」。
     明确定一个值，别让 host 读到未初始化字节。 */
  g_hid->setBatteryLevel(100);

  /* 配置通道：可写特征，App 写 "1" 就把热点开 5 分钟。
     ⚠ 必须排在 HID 之后创建 —— HID 那套句柄号是蓝牙栈按顺序分配的，
     插在前面会让手机把 HID 报告映射到错的句柄上（配对后按键全乱）。 */
  g_cfgSvc = g_srv->createService(BLEUUID(CFG_SVC_UUID));
  if (g_cfgSvc) {
    g_cfgChr = g_cfgSvc->createCharacteristic(
        BLEUUID(CFG_CHR_UUID),
        /* ★ 2026-12-13（OTA 提速）：加上 PROPERTY_WRITE_NR —— 允许「无响应写」。
           OTA 分片用它（500 字节/帧，不等 ATT 应答），文本命令仍然走带响应写
           （App 侧 writeRaw 不变），两者共用同一个特征，靠首字节 0x01 区分。
           注意：无响应写没有流控，丢包是静默的 —— 由 App 侧 otaWr 对账兜底。 */
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR |
        BLECharacteristic::PROPERTY_READ);
    /* 这版 BLE 库的 createCharacteristic 没有 maxLen 参数，值本身是
       BLEValue（动态长度），单包上限由协商后的 MTU 决定。手机端请求 517，
       实际单次读写 480 字节，安全。 */
    g_cfgChr->setCallbacks(new CfgWriteCb());
    /* ★ v1.50：这里**不再**用 setAccessPermissions 要求加密。
       v1.49 这么做过，结果把手机挡在门外：手机上的绑定记录一旦和设备对不上
       （USB 刷整片会清 NVS），链路就卡在「要求加密 → 拿不出密钥 → 拒绝」，
       表现是整台设备像掉线。鉴权改在命令层做（见 blectl.cpp），
       没加密的链路照样能连，只是发不动控车/配置/OTA 命令。 */
    g_cfgChr->setValue("READY");
    g_cfgSvc->start();
  }

  // Just Works 配对：手机不弹密码框，点一次「配对」就永久记住
  BLESecurity* sec = new BLESecurity();
  sec->setAuthenticationMode(ESP_LE_AUTH_BOND);
  sec->setCapability(ESP_IO_CAP_NONE);
  sec->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
  sec->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);

  configureAdvOnce();
  if (g_on) startAdv();

  g_bondCache = esp_ble_get_bond_device_num();
  if (g_bondCache < 0) g_bondCache = 0;
  Serial.printf("[HID] ready on=%d bonds=%d\n", (int)g_on, (int)g_bondCache);
  logf("HID on=%d bonds=%d", (int)g_on, (int)g_bondCache);
}

/* ★★★ v1.78（真机 panic 回溯定位）：
   回溯落在 `semphr_take_wrapper`（bt.c:579）—— 主循环卡在**同步蓝牙栈调用**上：
   取了控制器信号量等回执，控制器任务自己卡住就永远不回来，20 秒后被 WDT 干掉。
   这类调用（esp_ble_gap_update_conn_params / esp_ble_get_bond_device_num）在
   Arduino-ESP32 上都是「排队给 btc_task 再同步等回执」，controller 忙的时候就
   会整段挂住。这里做两件事：
     1) 每次调用前把名字写进 RTC 保留内存，panic 重启后能直接看到是哪一个；
     2) 把调用频率降下来（间隔请求最少 10 秒一次，绑定表 60 秒一次）。 */
RTC_NOINIT_ATTR static char g_btCallRtc[24];

static void btCall(const char* name) {
  strncpy(g_btCallRtc, name, sizeof(g_btCallRtc) - 1);
  g_btCallRtc[sizeof(g_btCallRtc) - 1] = 0;
}
static void btCallDone() { g_btCallRtc[0] = 0; }

/** 上一次卡死的蓝牙调用名（空串 = 没有） —— 开机时打印一次 */
const char* hidLastBtCall() {
  if (g_btCallRtc[0] == 0) return "";
  /* RTC 不对时是随机字节：只认可打印 ASCII */
  for (int i = 0; i < (int)sizeof(g_btCallRtc) && g_btCallRtc[i]; i++) {
    char c = g_btCallRtc[i];
    if (c < 0x20 || c > 0x7E) { g_btCallRtc[0] = 0; return ""; }
  }
  return g_btCallRtc;
}

/* 主动请求一条连接间隔。只能传「希望的」，最终由手机定 —— 手机拒绝的
   情况会在 UPDATE_CONN_PARAMS 事件的日志里看到实际值是原样没变。
   ★ v1.78：最快 10 秒一次（以前 2 秒，App 每条命令都可能触发一次同步栈调用）。 */
__attribute__((unused)) static void linkReqItv(uint16_t itv, bool force) {
  if (!peerAny()) { g_itvWanted = 0; return; }
  if (!force && millis() - g_itvReqMs < 10000) return;
  esp_ble_conn_update_params_t cp;
  bool any = false;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    memset(&cp, 0, sizeof(cp));
    memcpy(cp.bda, g_peers[i].bda, 6);
    cp.min_int = itv;
    cp.max_int = itv;
    cp.latency = 0;
    cp.timeout = LINK_SUP_TOUT;
    btCall("conn_params");
    esp_err_t e = esp_ble_gap_update_conn_params(&cp);
    btCallDone();
    if (e == ESP_OK) any = true;
  }
  if (any) {
    g_itvWanted = itv;
    g_itvReqMs = millis();
    logf("link itv -> %ums", (unsigned)(itv * 5 / 4));
  }
}

/* 有控制命令在链路上跑 → 记一下时刻（只更新空闲计时，不碰蓝牙栈）。 */
void hidLinkTouch() {
  g_linkTouchMs = millis();
}

/* ══════════════════════════════════════════════════════════════════════
 * v1.95：OTA 期间请求 15~30ms 的连接间隔（提速用）
 * ──────────────────────────────────────────────────────────────────────
 * 为什么必须单独起一个一次性任务，而不是在主循环里调：
 *   esp_ble_gap_update_conn_params() 是**同步蓝牙栈调用**（排队给 btc_task 再等
 *   信号量回执）。v1.78~v1.80 三次真机 panic 的回溯全落在 semphr_take_wrapper，
 *   全是「主循环在等这个回执、控制器一忙就永远等不到」。
 *   放到一条 4KB 栈的一次性任务里：真卡住也只是这条任务泄漏 —— 主循环、BLE
 *   协议栈、OTA 数据通路全都照跑，最坏结果就是「还是用手机原来给的间隔」。
 *
 * 为什么只在 OTA 开头请求：常电设备平时不需要低延迟；日常控车是几百字节的帧，
 * 30ms 与 100ms 的体感差不到 0.1 秒，为它冒一次同步栈调用的风险不值得。
 * ══════════════════════════════════════════════════════════════════════ */
static volatile bool g_itvTaskUp = false;
/* ★ v1.96：上一次请求的 esp_err_t（-1 = 还没请求过，0 = 手机接受了）。
   暴露到 Q:status 的 itvRc —— 没串口也能判断「提速没生效」是手机拒绝还是没发出去。 */
static volatile int g_itvRc = -1;
/* ★ 2026-12-13：DLE（251 字节 PDU）与 2M PHY 的请求结果，同样进 Q:status */
static volatile int g_dleRc = -1;
static volatile int g_phyRc = -1;

int hidItvLastRc() { return g_itvRc; }
int hidDleLastRc() { return g_dleRc; }
int hidPhyLastRc() { return g_phyRc; }

static void itvFastTask(void* arg) {
  (void)arg;
  /* B: 之后手机那条链路会断一次、几秒（有时几十秒）后才回连 —— 等它连上再请求。
     这里最多盯 40 秒：中途回连也能赶上，不必非在开头那一下。 */
  bool ok = false;
  bool tuned = false;
  for (int round = 0; round < 80 && !ok; round++) {
    vTaskDelay(pdMS_TO_TICKS(500));
    for (int i = 0; i < HID_MAX_PEER; i++) {
      if (!g_peers[i].used) continue;
      esp_ble_conn_update_params_t cp;
      memset(&cp, 0, sizeof(cp));
      memcpy(cp.bda, g_peers[i].bda, 6);
      cp.min_int = 12;      /* 12 × 1.25ms = 15ms */
      cp.max_int = 24;      /* 24 × 1.25ms = 30ms */
      cp.latency = 0;
      cp.timeout = 400;     /* 4 秒监督超时 */
      btCall("ota_conn_params");
      esp_err_t e = esp_ble_gap_update_conn_params(&cp);
      btCallDone();
      g_itvRc = (int)e;
      if (e == ESP_OK) ok = true;

      /* DLE / PHY 与连接参数无关，拿到第一条链路就调一次即可 */
      if (!tuned) {
        tuned = true;
        /* DLE：把 LL PDU 抬到 251 字节。500 字节的一帧从 ~19 个 27B 包压到 3 个。 */
        btCall("ota_dle");
        esp_err_t ed = esp_ble_gap_set_pkt_data_len(g_peers[i].bda, 251);
        btCallDone();
        g_dleRc = (int)ed;
        /* 2M PHY：IDF 4.4 里函数名是 prefered（少一个 r）。
           all_phys_mask=0 = 按 tx/rx mask 走；options 用 NO_PREF。 */
        btCall("ota_phy");
        esp_err_t ep = esp_ble_gap_set_prefered_phy(
            g_peers[i].bda, 0,
            ESP_BLE_GAP_PHY_2M_PREF_MASK, ESP_BLE_GAP_PHY_2M_PREF_MASK,
            ESP_BLE_GAP_PHY_OPTIONS_NO_PREF);
        btCallDone();
        g_phyRc = (int)ep;
        logf("ota tune itv=%d dle=%d phy=%d", (int)e, (int)ed, (int)ep);
      }
      logf("ota itv req p%d rc=%d", i, (int)e);
    }
  }
  if (!ok) logAdd("ota itv req: no peer/refused");
  g_itvTaskUp = false;
  vTaskDelete(nullptr);
}

/** OTA 开头调一次。只在任务没在跑时起一条。 */
void hidReqFastIntervalOnce(void) {
  if (g_itvTaskUp) return;
  g_itvTaskUp = true;
  if (xTaskCreatePinnedToCore(itvFastTask, "itvfast", 4096, nullptr, 1, nullptr, 0) != pdPASS) {
    g_itvTaskUp = false;
    logAdd("ota itv req: task create fail");
  } else {
    logAdd("ota itv req: 15~30ms task up");
  }
}

/* ★★★ 2026-12-12（v1.80，第三次真机死锁后彻底关掉）：
   这套「空闲拉慢档 / 说话切快档」的省电逻辑，每次落地都要调
   esp_ble_gap_update_conn_params() —— 那是**同步蓝牙栈调用**（排队给 btc_task
   再用信号量等回执）。真机三次 panic 的回溯全落在 semphr_take_wrapper(bt.c:579)，
   且都是「控制器任务在跑、主循环在等它」。
   这台设备在车上常电供电，为省这点功耗把主循环挂死不值得：
   **连接间隔完全交给手机决定**（HarmonyOS 自己在通话/轮询时会用低延迟参数）。
   linkReqItv() 保留但不再被调用，以后要恢复省电只需在 linkTick 里加回一句。 */
static void linkTick() {
  if (!peerAny()) { g_itvWanted = 0; g_itvActual = 0; g_wantFast = false; return; }
  g_linkTouchMs = millis();       /* 保持空闲计时不为 0，别让老逻辑误判 */
  g_wantFast = false;
}

void hidLoop() {
  static uint32_t last = 0;
  static uint32_t bootRetryAt = 0;
  static bool bootRetryDone = false;
  if (!bootRetryDone && bootRetryAt == 0) bootRetryAt = millis() + 8000;
  if (millis() - last < 500) return;
  refreshTrustCache();   // v1.32：信任地址缓存必须在任何提前 return 之前刷新
  last = millis();

  linkTick();            // v1.60：空闲拉长连接间隔，App 说话时切快档

  /* v2.2.5.3：不再因为配对窗口打开而主动断开任何手机连接。
     用户要求：已加密的配对设备不许踢；未加密的连接只拒绝控车操作，不主动断链。
     防卡死改由“窗口开着不催加密 + 不预热车机 + 看门狗不重启”承担。 */

  /* v1.75：蓝牙回调里攒下的断链/认证事件，挪到这里打印（主循环栈够用）。 */
  if (g_discPend) {
    g_discPend = false;
    Serial.printf("[BLE] disc conn=%u reason=0x%02x ota=%d keep=%u\n",
                  (unsigned)g_discConn, (unsigned)g_discReason,
                  (int)g_otaExcl, (unsigned)g_otaKeepConn);
  }
  if (g_authPend) {
    g_authPend = false;
    Serial.printf("[BLE] auth fail conn=%u reason=0x%02x ota=%d\n",
                  (unsigned)g_authConn, (unsigned)g_authReason,
                  bctlOtaActive() ? 1 : 0);
  }

  /* ★ v1.46：OTA 独占 —— 只留「我的手机」，其余全断，广播关掉。
     为什么不在 onConnect 里直接踢：那条回调跑在 btc_task，里面发 GATTS
     断连命令有死锁风险。这里在主循环做，安全。 */
  if (g_otaExcl) {
    if (g_advOn && g_adv) {
      g_adv->stop();
      g_advOn = false;
      g_advOk = false;
    }
    for (int i = 0; i < HID_MAX_PEER; i++) {
      HidPeer& e = g_peers[i];
      if (!e.used) continue;
      /* ★ v1.69：正在升级的那条连接必须留 —— 它往往既没加密也不在名单里。 */
      if (e.connId == g_otaKeepConn) continue;
      /* 保留「我的手机」：加密过（拿得出绑定密钥）就一定是它。
         手机可能同时开两条 GATT 连接（系统 HID + App 自己的客户端），
         地址类型可能不同、addrOk 未必判得上 —— 所以 enc 才是最硬的判据，
         只看地址会在 OTA 中途把 App 那条踢掉，升级直接断。 */
      if (e.enc || e.trusted || e.addrOk) continue;
      char b[20];
      peerToStr(e.bda, b, sizeof(b));
      logf("ota kick %s", b);
      Serial.printf("[OTA] kick %s conn=%u keep=%u\n", b, (unsigned)e.connId,
                    (unsigned)g_otaKeepConn);
      if (g_srv) g_srv->disconnect(e.connId);
      memset(&e, 0, sizeof(HidPeer));
    }
    return;
  }

  /* v1.32：把回调里「只置了标志」的两件事在这里落地 */
  if (g_pairWinLog) {
    uint32_t sec = g_pairWinLog;
    g_pairWinLog = 0;
    logf("pair window %lus", (unsigned long)sec);
  }

  if (!g_on) {
    if (g_advOn && g_adv) {
      g_adv->stop();
      g_advOn = false;
      logAdd("HID adv off");
    }
    return;
  }

  /* v2.2.14：不再有自动删 bond 的出口。删 bond 只保留用户主动操作
     （H:unpair / W:del / H:wipe），窗口外新配对只进 pairQ 隔离，不踢链。 */

  /* ★★★ v1.80：**不再定时查绑定表**。esp_ble_get_bond_device_num() 同样是同步
     栈调用（排队给 btc_task 再等回执），和连接间隔那条一起把主循环挂死过三次。
     绑定数只在开机（hidBegin）和认证完成时更新，够用了 —— 它只影响
     「这次是新配对还是老密钥」的判定，本来也不该每 10 秒查一次。 */
#if 0
  static uint32_t bondQMono = 0;
  if (!bondQMono || millis() - bondQMono > 60000) {
    bondQMono = millis();
    btCall("bond_num");
    g_bondCache = esp_ble_get_bond_device_num();
    btCallDone();
    if (g_bondCache < 0) g_bondCache = 0;
  }
#endif

  /* ★ v2.2.5.7：先把「比 onConnect 先到的 AUTH_CMPL 成功」补记到 peer 上，
     再走可信判定；否则这条链路会一直 enc=0，手机回连等于没连上。 */
  authPendApply();

  /* ★ v1.43：新连上的设备「地址对不对」在主循环里判。
     这一步要读跨任务的 pub 快照（互斥量）并构造 String，放在 btc_task 的
     onConnect 里做就是拿 284 字节的余量去换一条日志；放在这里毫无风险。 */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.addrChecked) continue;
    e.addrChecked = true;
    e.addrOk = bdaIsTrusted(e.bda);
    if (!e.addrOk && trustSet()) logDefer(DL_PEER_FOREIGN, e.bda, 0, 0);
  }

  // ★ 认证通过后的可信判定：只看「这条链路本身有没有真的跑过 SMP 配对」。
  //   e.pairSeen（KEY_EVT）= 本链路现场新配；没有 = 用已有 LTK 加密。
  //   ★ v2.2.5：删掉「全局 g_bondCache 比 bondsAtConn 多」这条证据。
  //   手机通常同时开系统 HID + App 两条 GATT 连接；另一条配对会把全局绑定数
  //   抬高，这条**已经绑定**的连接就会被误判成 newPair，然后被删 bond + 断链。
  //   这正是「配好的设备又被踢」的隐蔽口子；现在只看本链路的 pairSeen。
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || !e.authPending) continue;
    e.authPending = false;
    char b[20];
    peerToStr(e.bda, b, sizeof(b));

    if (!e.newPair && e.pairSeen) e.newPair = true;
    /* ★★★ 2026-12-14（审查发现：空设备第一次配对后，走近永远不解锁、重启才好）：
       `g_bondCache` 只在 hidBegin() 读一次（周期查询在 v1.80 被关掉了，怕同步栈调用
       把主循环挂死）。于是**新设备开机时 0 条绑定 → 第一次配对成功后它还是 0**，
       下一次回连：`newPair=false`、`g_bondCache=0` → `ltkOk=false` → `trusted=false`
       （配对窗口已经关了）→ `hidConnected()` 恒 false → 既不 ARRIVE 也不解锁。
       现在：已有 LTK 回连时直接把计数抬到 1；新配对要等窗口校验通过后才抬
       （窗口外被拒的新配对不能把计数留在 1，否则看起来像占了一个绑定槽）。 */
    if (!e.newPair && g_bondCache < 1) g_bondCache = 1;
    /* ★ 2026-12-14：手机一把变可信就请求预热车机会话。
       ★ v2.2.5.12：推迟 3 秒（等 ARRIVE 的 2 秒稳定判定先落地；如果 ARRIVE
       排了动作链，下面/blePrearm 会看到控制挂起而让路，避免预热卡 30s 饿死解锁）。 */
    g_prearmAt = millis() + 3000;
    e.ltkOk = !e.newPair && g_bondCache > 0;
    e.bondedBefore = e.ltkOk;

    /* ★ 用「认证那一刻」的窗口状态（或现在仍开着）判定，而不是只看现在。
       H:trust / BOOT 关窗可能就发生在 AUTH_CMPL 之后、这里处理之前。 */
    bool winOpen = e.authWin || pairWindowOpen();
    /* ★★★ v2.2.14（去自动踢配对）：
       · 已绑定设备回连（!newPair 且用已有 LTK 加密成功，ltkOk）→ trusted；
       · 窗口内 / 已授权地址的新配对 → 写 pairT、清 pairQ → trusted；
       · 窗口外陌生新配对 → 不删 bond、不断链，只写 pairQ 隔离名单并保持
         untrusted（不执行控车/高危操作）。以后回连命中 pairQ 或隔离名单存在
         而地址又不在手机名单/trust 里时，不能靠 byBond 自动翻成可信。
       · 除 App 主动 W:del / H:unpair / H:wipe 外，不在任何自动路径动 bond。 */
    char fphex[17];
    if (e.keyFpOk) keyFpToHex(e.keyFp, fphex, sizeof(fphex));
    else fphex[0] = 0;
    bool trustedNow = false;
    /* ★ v2.2.5.14：已授权地址（授权手机名单 / trust 地址）允许窗口外自动重新配对。
       v2.2.14：即使 RPA 轮换导致这里没匹配上，也只会被隔离，不再被删 bond/踢链。 */
    bool authAddr = (cfgPhoneFind(b) >= 0) ||
                    (cfgTrustAddr().length() >= 17 &&
                     cfgTrustAddr().equalsIgnoreCase(String(b)));
    if (e.newPair) {
      if (winOpen || authAddr) {
        cfgPairQuarantineRemove(String(b), String(fphex));
        cfgPairTrustedRemoveByMac(String(b));
        cfgPairTrustedAdd(String(b), String(fphex));
        trustedNow = true;
        logf("auth newpair %s -> trusted (%s)", b,
             winOpen ? "window" : "authorized");
      } else {
        trustedNow = false;
        cfgPairQuarantineAdd(String(b), String(fphex));
        logf("auth newpair %s -> untrusted (quarantined)", b);
        authLedDeny();
        e.pairSeen = false;          // 消费掉，别留给下一次认证再翻案
      }
    } else {
      /* ★ v2.2.5.8：已绑定设备永久信任；v2.2.14 在此基础上加 pairQ 隔离检查：
         窗口外被隔离过的绑定不能再靠 byBond 自动可信。若隔离名单非空，
         当前地址又不在手机名单/trust 里（RPA 轮换或隔离设备换地址），
         也保守地不允许 byBond 自动翻案。 */
      bool byBond = e.ltkOk;
      bool byPair = cfgPairTrustedMatch(String(b), e.keyFpOk, String(fphex));
      bool quarantined = cfgPairQuarantined(String(b), e.keyFpOk, String(fphex));
      bool qActive = cfgPairQuarantineCount() > 0;
      /* v2.2.14：App 没有“设为我的手机”入口，所以配对窗口（BOOT / App 打开配对）
         也是隔离设备的人工恢复出口：窗口内回连直接解除隔离并转为可信。 */
      if (winOpen && byBond && !byPair && (quarantined || qActive)) {
        cfgPairQuarantineRemove(String(b), String(fphex));
        cfgPairTrustedRemoveByMac(String(b));
        cfgPairTrustedAdd(String(b), String(fphex));
        logf("auth pairQ cleared %s -> trusted (window)", b);
      } else if (byBond && !byPair && (quarantined || (qActive && !authAddr))) {
        byBond = false;
        logf("auth trust %s blocked by pairQ (%s)", b,
             quarantined ? "match" : "active+unknown-addr");
      }
      trustedNow = byBond || byPair;
      if (trustedNow) logf("auth trust %s by %s", b, byBond ? "bond" : "pairT");
      else if (!quarantined && !qActive)
        logf("auth not trusted %s ltk=%d -> untrusted", b, (int)e.ltkOk);
      else
        logf("auth not trusted %s ltk=%d -> quarantined", b, (int)e.ltkOk);
    }

    /* 新配对保留 bond（不再删掉），所以绑定计数也抬到至少 1；
       它只影响 ltkOk/locked 判定，不代表 trusted。 */
    if (e.newPair && g_bondCache < 1) g_bondCache = 1;
    e.trusted = trustedNow;
    // 手机的蓝牙地址会轮换：只要本次已经判成可信（包括 BOOT 窗口里刚配好的
    // 新地址），就把「我的手机」同步成当前这个。以前要求 e.ltkOk 才更新，
    // 新配对首连 ltkOk=false → 旧离线 MAC 继续被标成我的手机、新在线行不是，
    // 必须重启一次等 LTK 回连才纠正。这里立即更新，和重启后的结果保持一致。
    if (e.trusted && !cfgTrustAddr().equalsIgnoreCase(String(b))) {
      cfgSetTrustAddr(String(b));
      logf("trust addr refresh %s ltk=%d pair=%d", b, (int)e.ltkOk, (int)e.newPair);
    }
    if (e.trusted) authLedOkay();

    /* ★ v1.94：授权成功的手机自动登记进名单（备注名留给用户在 App 里改）。
       只在 trusted 时登记 —— 配对窗口里刚配上、还没走完认证的不算。
       cfgPhoneAdd 里已存在就早退，所以这条不会每次重连都写 NVS。 */
    if (e.trusted) {
      char bb[20];
      peerToStr(e.bda, bb, sizeof(bb));
      if (cfgPhoneFind(bb) < 0) {
        int slot = cfgPhoneAdd(bb);
        if (slot >= 0) logf("phone book + %s slot=%d", bb, slot);
        else logf("phone book full, %s unlisted", bb);
      }
    }
    if (!e.keyFpOk) logf("auth key missing %s (AUTH_CMPL key_present=0)", b);
    logf("auth ok age=%ums tr=%d ltk=%d pair=%d bonds=%d pairQ=%d %s",
         (unsigned)(millis() - e.connMs),
         (int)e.trusted, (int)e.ltkOk, (int)e.newPair, (int)g_bondCache,
         (int)cfgPairQuarantineCount(), b);
    e.pairSeen = false;            // 本次已经判完：后续重加密不再复用这条证据
  }

  /* v2.2.14：配对窗口打开时，已加密但未可信的非车机链路直接视为窗口内重新认证：
     清掉它的 pairQ、写回 pairT、更新 trust/手机名单并转为可信。
     这样隔离后 App 点“打开配对”即可恢复，不必拆车按 BOOT。
     注意：H:pair 的 trusted 鉴权已在 blectl 中对加密链路放开，非加密链路仍挡在门外。 */
  if (pairWindowOpen()) {
    for (int i = 0; i < HID_MAX_PEER; i++) {
      HidPeer& e = g_peers[i];
      if (!e.used || !e.enc || e.trusted) continue;
      if (isCarBda(e.bda)) continue;
      char b[20];
      peerToStr(e.bda, b, sizeof(b));
      char fphex[17];
      if (e.keyFpOk) keyFpToHex(e.keyFp, fphex, sizeof(fphex));
      else fphex[0] = 0;
      cfgPairQuarantineRemove(String(b), String(fphex));
      cfgPairTrustedRemoveByMac(String(b));
      cfgPairTrustedAdd(String(b), String(fphex));
      cfgSetTrustAddr(String(b));
      if (cfgPhoneFind(b) < 0) cfgPhoneAdd(b);
      e.trusted = true;
      e.ltkOk = true;
      e.pairSeen = false;
      e.newPair = false;
      logf("auth window trust %s (pairQ cleared)", b);
      authLedOkay();
    }
  }

  // ★ 开机自检：说好了「我的手机」却一条绑定都没有 = 绑定记录丢了。
  //   用 USB 刷合并镜像（0x0 起）会把 NVS 一起覆盖，绑定就没了；OTA 不会。
  //   这种状态下没有密钥可比对，不开窗口手机永远连不上。
  static bool bondChkDone = false;
  if (!bondChkDone && millis() > 6000) {
    bondChkDone = true;
    // 说好了「我的手机」却一条绑定都没有 = 绑定记录丢了（多半是 USB 刷了合并镜像）。
    // 不按地址比：手机的蓝牙地址会轮换，按地址比会在换了地址之后误判。
    if (trustSet() && g_bondCache == 0) {
      /* ★ v1.51：不再自动开 5 分钟窗口。绑定丢了就是丢了 —— 让用户按 BOOT，
         按一下给 60 秒，灯在闪的时候才允许配对。自动开窗等于谁来都能配。 */
      logAdd("bond lost -> press BOOT");
    } else if (!trustSet()) {
      /* ★ v2.2.5：空白出厂设备也不再自动开 3 分钟窗口。
         用户要求只有 BOOT / App 开关才能开窗；按一下 BOOT 或 App 的配对开关即可。 */
      logAdd("blank device -> press BOOT/App to pair");
    }
  }

  /* v1.56：read_rssi + notify 保活整块删除。
     判定只问「链路在不在」，链路层自己会维持连接事件；不再为了测量信号
     每 200~500ms 往手机发一个空报告，也就没有「陈值」这件事了。
     这一改动同时消掉了三个高频动作：read_rssi 请求、notify、以及每 500ms
     一次的绑定表查询（见下方 10 秒节流）—— 它们都在往 btc_task 的队列里
     塞命令，是「跑一阵就重启」的机械来源。 */

  /* ★ 2026-12-14（走近解锁慢）：手机链路刚变可信时，把车机的老钥匙会话
     先握手备好（main loop 里才能读 NVS / 排队列）。
     ★ v2.2.5.12：认证后延迟 3 秒；到点若已在场/动作链在排队就不预热。 */
  if (g_prearmAt != 0 && (int32_t)(millis() - g_prearmAt) >= 0) {
    g_prearmAt = 0;
    if (!proxPresent()) blePrearm();
  }

  // ★ v1.50：控制通道有人写入但链路还没加密 —— 立刻发起加密，别让 App 干等。  //   ★★★ 2026-12-14（真机 2.1.2：`auth nudge` 每 2 秒刷屏、加密永远不成）：
  //   g_nudgeConn 是**每次写**都会置位的（App 未加密时每 2 秒重试 Q:status/canstat），
  //   所以这里会无限次对同一台设备发加密请求，日志刷满 200 行把真正的原因挤掉。
  //   现在每条链路最多催 3 次，之后交给下面的「卡住 → 开配对窗口」兜底。
  if (g_nudgeConn != 0xFFFF) {
    uint16_t cid = g_nudgeConn;
    g_nudgeConn = 0xFFFF;
    /* ★ v2.2.5.2：配对窗口开着时不从固件侧催加密，让手机自己发起 SMP。
       否则 App 连接的和手机系统配对会同时发加密请求，C3 控制器容易卡死。 */
    if (!pairWindowOpen()) for (int i = 0; i < HID_MAX_PEER; i++) {
      HidPeer& e = g_peers[i];
      if (!e.used || e.connId != cid || e.enc) continue;
      if (e.nudgeN >= 3) break;
      e.nudgeN++;
      char b[20];
      peerToStr(e.bda, b, sizeof(b));
      esp_err_t rc = esp_ble_set_encryption(e.bda, ESP_BLE_SEC_ENCRYPT);
      logf("auth nudge %s rc=%d n=%u", b, (int)rc, (unsigned)e.nudgeN);
      break;
    }
  }

  // ★ 未加密的链路不算在场，也不许长期占着连接。
  //   这里只负责催加密和兜底超时；认不认这台，等 AUTH_CMPL 之后按密钥判定。
  uint32_t nowMs = millis();
  /* ★ v1.51：非认证时段 = 已指定我的手机、且绑定表里有密钥、且没开窗口。
     这个时段里未加密链路只活 1.5 秒（见下面的 grace）。 */
  bool locked = trustSet() && g_bondCache > 0 && !pairWindowOpen();
  for (int i = 0; i < HID_MAX_PEER; i++) {
    HidPeer& e = g_peers[i];
    if (!e.used || e.enc) continue;
    uint32_t age = nowMs - e.connMs;

    // ★ 别抢在手机前面：安卓连上 HID 设备后会自己发起加密，
    //   两边同时发 SMP 会撞成「PIN 码或通行密钥不正确」。
    // 第一次等 1.2 秒（安卓连上 HID 后自己也会发起加密，别抢在它前面），
    // 之后按 3/6/12/24 秒退避，最多催 5 次。催太密会和手机那边的 SMP 撞车，
    // 撞出来就是手机上那句「PIN 码或通行密钥不正确」。
    /* ★★★ 2026-12-14（用户：「之前的版本正常：车机长连接保持、手机链路回连很快、
       无感解锁」）：这一段**整段回到 2.0.1 的时序**，参数一个不改。

       2.0.2 把它改成了「有绑定记录就给 6 秒」+「tries<=2 不踢人」。两处叠加的
       实际效果是第一次踢人从 1.5 秒被推到 **9.6 秒**（1.5s 那次和 3.6s 那次都被
       tries 挡掉，第三次催加密在 9.6s 才允许踢）—— 这就是用户量到的「到车边
       等十秒」：那段时间链路已经连上了、只是没加密，也就是「不算在场」。
       2.0.1 里 1.5 秒踢一脚，手机立刻重新 page 一次就加密好了，反而最快。
       代价是少数机型 SMP 要 2~4 秒、会被踢一次再重连，但那就是 2.0.1
       一直以来的行为 —— 先恢复成能用的，再谈优化。 */
    static const uint16_t kBackoff[5] = {1200, 3000, 6000, 12000, 24000};
    bool first = (e.tries == 0);
    uint8_t bi = e.tries < 5 ? e.tries : 4;
    // 非认证时段：别等 1.2 秒，600ms 就催 —— 绑定过的手机照样一催就通，
    // 没绑定的也来不及把链路当成「可用」。
    uint32_t firstMs = locked ? 600 : kBackoff[0];
    bool due = first ? (age >= firstMs) : (nowMs - e.tryMs >= kBackoff[bi]);
    /* 2.2.15：未配对恢复场景 —— 当前没有任何已加密手机在线，且这条链路的
       地址不是已保存的「我的手机」时，不要 600ms 抢发加密。手机侧配对
       已丢时，这一下会弹系统配对/触发 0x06，反而破坏 App 的未加密恢复链路；
       等它发 Q:status/Q:log/H:pair 时会被标记 recovery，彻底不再催。 */
    bool allowNudge = e.recovery ? false
                     : (bdaIsTrusted(e.bda) || hidEncCount() > 0 || e.tries > 0);
    if (!isCarBda(e.bda) && !pairWindowOpen() && allowNudge && due && e.tries < 5) {
      e.tryMs = nowMs;
      if (e.tries < 255) e.tries++;
      char b[20];
      peerToStr(e.bda, b, sizeof(b));
      if (first) {
        // 有绑定 → 这一步就是拿保存的 LTK 加密；没绑定 → 会现场配对一次。
        // 这里只用来看日志，真正的判定在认证回调之后按 KEY_EVT / 绑定条数做。
        logf("auth req %s bonds=%d", b, (int)g_bondCache);
      }
      esp_ble_set_encryption(e.bda, ESP_BLE_SEC_ENCRYPT);
      if (e.tries > 1 && e.tries <= 3) logf("auth retry %s #%d", b, (int)e.tries);
    }

    /* ★★★ v2.2.5（用户要求：只有加密链路能控车；非加密不控制即可，
       **绝不因为未加密而踢链路**）：
       未加密链路只保持连接、定期记账，不做任何 disconnect。
       车机那条 GATTS 链路同样绝不踢（同一地址的 GATTC/GATTS 双链路曾引发
       控制器 panic）。控车权限由 hidConnected()（enc && trusted）和
       bctlOnWrite 的加密闸控制；未加密链路最多只能做只读诊断。 */
    bool carPeer = isCarBda(e.bda);
    static uint32_t s_keepLogMs = 0;
    if (age > 5000 && (s_keepLogMs == 0 || (uint32_t)(nowMs - s_keepLogMs) > 30000UL)) {
      s_keepLogMs = nowMs;
      char bb[20];
      peerToStr(e.bda, bb, sizeof(bb));
      logf("unenc kept %s age=%ums car=%d tries=%u", bb, (unsigned)age,
           carPeer ? 1 : 0, (unsigned)e.tries);
    }
    continue;
  }

  // ★ 以 controller 的真实连接数为准，清掉陈旧条目。
  //   断连事件里的地址类型（public/random）万一和连接时不一致，peerFind 就找不到，
  //   条目永远挂着 —— 现象就是「蓝牙明明断了，页面还显示连着，而且再也搜不到设备」。
  uint32_t live = g_srv ? g_srv->getConnectedCount() : 0;
  if (live == 0 && peerUsedAny()) {
    int n = 0;
    for (int i = 0; i < HID_MAX_PEER; i++) {
      if (g_peers[i].used) n++;
      memset(&g_peers[i], 0, sizeof(HidPeer));
    }
    g_peerStr[0] = 0;
    logf("peer stale clear %d", n);
  }

  /* ★★★ 2026-12-14（用户：2.0.8「App 点打开配对，窗口开了，别的手机搜不到」）：
     **配对窗口开着时，即使我自己的手机（可信链路）正连着，也必须保证在广播。**

     根因：`H:pair` 会调 `hidRestartAdv()`，而它**只 stop、不 start**（把重开交给这里）；
     可这里原来无条件 `if (peerAny()) return;`，把下面「广播没起来就每 1.5 秒重试」
     整段挡掉了 —— 于是 App 一开窗口，广播被停掉后再也没人开回来，
     窗口是开了、灯也闪了，但设备根本不在广播，别的手机当然搜不到。
     （按 BOOT 能配上是因为 BOOT 那条路不会停广播。）

     现在：窗口开着就允许走到下面的广播重试；窗口关了才回到「有人在就不广播」。 */
  if (peerAny() && !pairWindowOpen()) {
    if (g_advOk && g_adv) {
      g_adv->stop();          /* 窗口关了、自己手机还连着 → 收掉广播（省电+不必要曝光） */
    }
    g_advOn = false;
    g_advOk = false;
    return;
  }

  // ★ 只在「不该在广播」的时候重开：重复 start 会让 adv 数据重配，
  //   可能有短暂空窗，反而害得手机回连不上。开机 8 秒补一次，防首次启动失败。
  //   判断用 g_advOk（controller 确认），不是 g_advOn（我们自己的意愿）：
  //   start() 没有返回值，被拒时只能靠这个事件知道。
  if (!g_advOk) {
    if (millis() - g_advTryMs >= 1500) {
      if (g_advOn && g_adv) g_adv->stop();   // 卡在「发了 start 却等不到确认」也要出手
      startAdv();
    }
    return;
  }
  // ★ 只补一次。以前这里把 bootRetryAt 清 0，下一拍又被重新武装，
  //   变成每 8 秒重启一次广播 —— 手机正想回连时广播被停掉重开，
  //   现象就是「明明配对过，就是不自动连」。
  if (!bootRetryDone && millis() >= bootRetryAt) {
    bootRetryDone = true;
    if (!g_advOk) {
      startAdv();
      logAdd("HID adv boot-retry");
    }
  }
}

bool hidConnected() { return peerAny(); }

/* ★ v1.49：按 conn_id 判断「这条链路能不能用控制通道」。
   只读 g_peers 里的 bool，不构造 String、不取锁 —— 这个函数会在 btc_task
   的写回调里被调用（栈只剩两三百字节），任何堆分配都会炸。 */
bool hidConnEncrypted(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].connId == connId) return g_peers[i].enc;
  return false;
}

/* 可信 = 用绑定表里已有的 LTK 加密（不是现场新配的密钥）。 */
bool hidConnTrusted(uint16_t connId) {
  if (connId == 0xFFFF) return false;
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].connId == connId)
      return g_peers[i].enc && g_peers[i].trusted;
  return false;
}

/* ★ 2.2.15：未加密链路上收到 App 的恢复命令（Q:status/Q:log/H:pair 等）后，
   标记这条 peer 为 recovery，主循环不再对它发 esp_ble_set_encryption。
   否则手机侧配对已丢时，固件的 600ms 催加密会先弹系统配对/触发 0x06，
   把本来要用来开窗的未加密恢复链路搅乱。可在 btc_task 写回调里安全调用。 */
void hidMarkRecovery(uint16_t connId) {
  if (connId == 0xFFFF) return;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (g_peers[i].used && g_peers[i].connId == connId) {
      /* 已保存的「我的手机」仍按原来的快路径催加密；只有“没有任何加密手机
         在线 + 地址不是我的手机”的未配对恢复链路才按恢复链路处理。 */
      if (bdaIsTrusted(g_peers[i].bda) || peerPhoneEncCount() > 0) return;
      g_peers[i].recovery = true;
      return;
    }
  }
}

void hidClearRecovery(uint16_t connId) {
  if (connId == 0xFFFF) return;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (g_peers[i].used && g_peers[i].connId == connId) {
      g_peers[i].recovery = false;
      return;
    }
  }
}

/* ★ v2.2.5.6：给控制通道用 —— 这条连接协商到的 MTU（没记录就按 23）。 */
uint16_t hidPeerMtu(uint16_t connId) {
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used && g_peers[i].connId == connId)
      return g_peers[i].mtu ? g_peers[i].mtu : 23;
  return 23;
}

/* 配对窗口：首次绑定 / 换手机时用户点了「设为我的手机」才会开，窗口内
   新配对的设备才允许写配置、信任、刷机这些高危命令。 */
bool hidPairWindowActive() { return pairWindowOpen(); }

/* 设备有没有指定「我的手机」。读的是主循环维护的缓存，btc_task 里也能安全调。 */
bool hidTrustSet() { return g_trustSetCache; }
bool hidOn() { return g_on; }

int hidPeerCount() { return peerCount(); }
bool hidAdvOn() { return g_advOn; }
int hidLinkCount() { return peerLinkCount(); }
int hidEncCount() { return peerPhoneEncCount(); }

/* ★ v1.56：链路连续在线时长（毫秒）。判定层的「到场」只看它。
   0 = 没有可信链路。多台可信设备时取最长的那条（先连上的那条没断，
   就不能因为第二台刚连上把计时打回 0）。 */
uint32_t hidLinkUpMs() {
  uint32_t now = millis(), best = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used || !g_peers[i].enc || !g_peers[i].trusted) continue;
    uint32_t d = now - g_peers[i].connMs;
    if (d > best) best = d;
  }
  return best;
}

/* 最后一条可信链路的地址（日志用：谁给的「在场」）。 */
String hidBestPeer() {
  int idx = -1;
  uint32_t newest = 0;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used || !g_peers[i].enc || !g_peers[i].trusted) continue;
    if (idx < 0 || g_peers[i].connMs >= newest) { newest = g_peers[i].connMs; idx = i; }
  }
  if (idx < 0) return String("");
  char s[20];
  peerToStr(g_peers[idx].bda, s, sizeof(s));
  return String(s);
}

// 把「最近完成认证的那台」记成我的手机。
// 只认加密完成的连接：连上但没通过认证的设备不能成为钥匙。
// 顺带排掉车机地址 —— 车机也会绑 CarKeyLink，它比手机先连上时别记错。
// 返回 ""=成功；"bound-no-key"=绑定成功但这次没拿到密钥；其余为失败原因码。
String hidSetTrustHere() {
  int idx = -1;
  uint32_t newest = 0;
  bool anyLink = false, onlyCar = true;

  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    anyLink = true;
    if (isCarBda(g_peers[i].bda)) continue;   // 车机不是手机
    onlyCar = false;
    if (!g_peers[i].enc) continue;
    // 取信号最强的那台（手机就在手上）；同强度时取后连上的
    /* v1.56：没有信号值了，按「最后连上的那台」取（手机就在手上，
       后连上的就是当前这台）。 */
    if (idx < 0 || g_peers[i].connMs >= newest) {
      newest = g_peers[i].connMs;
      idx = i;
    }
  }

  if (idx < 0) {
    if (!anyLink) { logAdd("trust fail: no peer"); return "no-peer"; }
    if (onlyCar) { logAdd("trust fail: car only"); return "car"; }
    // 连上了但没走完加密：开一个 3 分钟配对窗口，
    // 用户在手机里「忽略设备 → 重配」之后，新配对就能直接放行。
    hidOpenPairWindow(180000);
    logAdd("trust fail: no encrypted peer");
    return "no-enc";
  }

  char s[20];
  peerToStr(g_peers[idx].bda, s, sizeof(s));
  cfgSetTrustAddr(String(s));
  cfgClearTrustKey();        // 旧版存过的密钥字节作废，别再让它左右判定
  /* v2.2.14：用户明确“设为我的手机”，解除这台设备的隔离记录。 */
  cfgPairQuarantineRemove(String(s), String(""));
  // 这一台从此就是「我的手机」：它刚建的绑定就是以后比对的那把密钥。
  // 本次链路如果是现场刚配的（ltkOk=0），也当场按已验证处理，
  // 否则绑完还要再连一次才生效。
  g_peers[idx].ltkOk = true;
  /* ★★★ 2026-12-14：H:trust 是用户明确说「就认这一台」。
     如果这次认证的延迟判定（authPending）还没轮到主循环，它会在窗口关掉之后
     把这条刚被信任的链路误判成「窗口外新配对」→ 删 bond + 断链。
     用户已经拍板，直接消费掉待判定状态。 */
  g_peers[idx].authPending = false;
  g_peers[idx].newPair = false;
  g_peers[idx].pairSeen = false;
  g_peers[idx].authWin = false;
  g_pairUntil = 0;           // 绑定完成就立刻关窗口，别再放行新的配对
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    g_peers[i].addrOk = bdaIsTrusted(g_peers[i].bda);
    g_peers[i].trusted = (i == idx);
  }
  logf("trust set %s ltk=%d", s, (int)g_peers[idx].ltkOk);
  return String("");
}

void hidClearTrust() {
  cfgClearTrustAddr();
  cfgClearTrustKey();
  for (int i = 0; i < HID_MAX_PEER; i++)
    if (g_peers[i].used) g_peers[i].trusted = false;
  logAdd("trust cleared");
}

String hidTrust() { return cfgTrustAddr(); }

void hidSetOn(bool on) {
  if ((bool)g_on == on) return;
  g_on = on;
  cfgSetHidEn(on);
  logf("HID set on=%d", (int)on);
}

String hidPeer() { return String(g_peerStr); }
int hidLinks() { return g_links; }

uint32_t hidDiscAgoMs() {
  if (peerAny() || !g_discMs) return 0;
  return millis() - g_discMs;
}

void hidRestartAdv() {
  if (g_adv) { g_adv->stop(); }
  g_advOn = false;
  /* ★ 2026-12-14：不能只等 controller 的 ADV_STOP_COMPLETE 事件来复位 g_advOk ——
     事件万一没来（控制器忙/被拒），hidLoop 的「没在广播就重开」就不会触发，
     配对窗口就变成「开了但没人看得见」。这里直接把它标成 false，并让重试立刻可跑。 */
  g_advOk = false;
  g_advMs = 0;
  g_advTryMs = millis() - 2000UL;   /* 下一拍就能重开，不额外等 1.5 秒 */
  logAdd("HID adv restart");
}

/* ★ v1.46：OTA 独占。置位后 hidLoop 下一拍会停广播、踢掉非可信连接；
   升级成功重启 / 失败回退时由 blectl 复位。 */
void hidOtaKeep(uint16_t connId) {
  g_otaKeepConn = connId;
}

uint16_t hidOtaKeepConn() {
  return g_otaKeepConn;
}

void hidOtaExclusive(bool on) {
  g_otaExcl = on;
  if (!on) {
    g_otaKeepConn = 0xFFFF;
  }
  /* v1.60：刷固件要吞吐，整段 OTA 都锁在快档，别被 20 秒空闲打回 1500ms。 */
  g_linkHoldFast = on;
  if (on) {
    g_linkTouchMs = millis();
    linkReqItv(LINK_ITV_FAST, true);
  }
  if (on) logAdd("HID ota exclusive");
}

void hidKick() {
  bool any = false;
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    btCall("gap_disc");
    esp_ble_gap_disconnect(g_peers[i].bda);
    btCallDone();
    any = true;
  }
  if (any) {
    g_lastKickMs = millis();
    g_kickCnt++;
    logAdd("HID kick");
  }
}

int hidBonds() { return g_bondCache; }   // 主循环每拍刷新，页面读缓存

int hidClearBonds() {
  int n = esp_ble_get_bond_device_num();
  if (n <= 0) return 0;
  esp_ble_bond_dev_t* list = (esp_ble_bond_dev_t*)malloc(sizeof(esp_ble_bond_dev_t) * n);
  if (!list) return 0;
  int cnt = n;
  int done = 0;
  if (esp_ble_get_bond_device_list(&cnt, list) == ESP_OK) {
    for (int i = 0; i < cnt; i++) {
      if (esp_ble_remove_bond_device(list[i].bd_addr) == ESP_OK) done++;
    }
  }
  free(list);
  g_peerStr[0] = 0;
  cfgClearTrustAddr();
  cfgClearTrustKey();
  cfgPairTrustedClear();           /* v2.2.5.5：App 恢复出厂/清全部配对时清可信配对实例名单 */
  cfgPairQuarantineClear();        /* v2.2.14：隔离名单一起清 */
  cfgWlClear();                    /* ★ v1.94：名单一起清，别留 5 条"幽灵手机" */
  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used) continue;
    g_peers[i].trusted = false;
    g_peers[i].addrOk = false;
  }
  hidOpenPairWindow(300000);      // 清完就是准备重配，别再被新配对校验挡住
  g_bondCache = 0;
  logf("HID bonds cleared %d", done);
  return done;
}

/* ══════════════════════════════════════════════════════════════════════
 * v1.94：已授权手机名单（App 钥匙页「已授权手机」卡）
 *   名单本体在 cfg.cpp（独立 Preferences 键、容量 PHONE_MAX、带备注名），
 *   这里只负责把「名单 + 当前链路状态」拼成每行一个扁平 JSON。
 *   为什么是"每行一个对象"而不是一个数组：鸿蒙侧取值用的是扁平 key 查找
 *   （jsonStr），啃不了嵌套数组；一行一个对象刚好能逐行解析。
 * ══════════════════════════════════════════════════════════════════════ */

/* 备注名进 JSON 的转义。名字已被 cfgPhoneRename 限到 8 个字符。 */
static void jsonEscAppend(String& out, const String& s) {
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if ((unsigned char)c < 0x20) {
      out += ' ';
    } else {
      out += c;
    }
  }
}

/** 一台手机一行。idx = g_peers 里的槽位（-1 = 当前没连） */
static void appendClient(String& j, const String& mac, const String& nm, int idx) {
  j += "{\"mac\":\"";
  j += mac;
  j += "\",\"nm\":\"";
  jsonEscAppend(j, nm);
  j += "\",\"on\":";
  j += (idx >= 0) ? "1" : "0";
  j += ",\"tr\":";
  j += (idx >= 0 && g_peers[idx].trusted) ? "1" : "0";
  j += ",\"ltk\":";
  j += (idx >= 0 && g_peers[idx].ltkOk) ? "1" : "0";
  j += ",\"my\":";
  j += (strcasecmp(mac.c_str(), cfgTrustAddr().c_str()) == 0) ? "1" : "0";
  j += ",\"age\":";
  j += String(idx >= 0 ? (unsigned long)((millis() - g_peers[idx].connMs) / 1000) : 0UL);
  j += "}";
}

String hidClientsJson() {
  String j;
  int n = cfgPhoneCount();
  for (int i = 0; i < n; i++) {
    String mac = cfgPhoneMac(i);
    if (mac.length() < 17) continue;
    int idx = -1;
    for (int k = 0; k < HID_MAX_PEER; k++) {
      if (!g_peers[k].used) continue;
      char b[20];
      peerToStr(g_peers[k].bda, b, sizeof(b));
      if (strcasecmp(b, mac.c_str()) == 0) { idx = k; break; }
    }
    if (j.length()) j += "\n";
    appendClient(j, mac, cfgPhoneName(i), idx);
  }
  /* 在线但没登记进名单的（名单满 / 老版本绑过、还没重新连过的手机）也列出来，
     否则用户会看到「在线 1 台、名单 0 台」这种对不上的状态。 */
  for (int k = 0; k < HID_MAX_PEER; k++) {
    if (!g_peers[k].used) continue;
    if (isCarBda(g_peers[k].bda)) continue;      // 车机会把 CarKeyLink 当键盘绑走，不算手机
    char b[20];
    peerToStr(g_peers[k].bda, b, sizeof(b));
    if (cfgPhoneFind(b) >= 0) continue;
    if (j.length()) j += "\n";
    appendClient(j, String(b), String(""), k);
  }
  if (!j.length()) j = "{\"n\":0}";
  return j;
}

/* 单台解绑。返回 false = MAC 格式不对。
   ★ 必须"删 bond + 断开 + 清运行态"三件一起做：
     只删 bond 的话这条链路还连着、还 trusted，人走了照样算"在场"，车不锁。
   ★ keepConn：这条命令是从哪条链路来的。如果删的就是发起方自己（用另一台手机
     的 App 删自己，或者在本机 App 里删本机），不能立刻断 —— 响应还没被读走。 */
bool hidUnpairOne(const char* mac, uint16_t keepConn) {
  unsigned m[6] = {0, 0, 0, 0, 0, 0};
  if (sscanf(mac ? mac : "", "%2x:%2x:%2x:%2x:%2x:%2x",
             &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) return false;
  uint8_t bda[6] = { (uint8_t)m[0], (uint8_t)m[1], (uint8_t)m[2],
                     (uint8_t)m[3], (uint8_t)m[4], (uint8_t)m[5] };
  char txt[20];
  peerToStr(bda, txt, sizeof(txt));

  btCall("remove_bond1");                 // 和 hidClearBonds 一样：panic 后能看出卡在哪
  esp_ble_remove_bond_device(bda);
  btCallDone();

  for (int i = 0; i < HID_MAX_PEER; i++) {
    if (!g_peers[i].used || memcmp(g_peers[i].bda, bda, 6) != 0) continue;
    if (g_peers[i].connId == keepConn) {
      /* 就是发起方：链路留着（响应还得走这条读），只把"可信"撤掉。
         下一条命令会因为不再 trusted 被拒 → App 自己会重连/重配，符合预期。 */
      g_peers[i].trusted = false;
      g_peers[i].ltkOk = false;
      g_peers[i].addrOk = false;
      logf("unpair self %s kept link open", txt);
    } else {
      if (g_srv) g_srv->disconnect(g_peers[i].connId);
      memset(&g_peers[i], 0, sizeof(HidPeer));
    }
  }

  /* 删的是「我的手机」→ 信任地址一起清（信任只认一个地址） */
  if (strcasecmp(txt, cfgTrustAddr().c_str()) == 0) hidClearTrust();

  cfgPhoneRemove(txt);
  cfgPairTrustedRemoveByMac(txt);  /* v2.2.5.5：App 删除这台手机的配对时清它的可信实例 */
  cfgPairQuarantineRemove(txt, String(""));  /* v2.2.14：同时清掉它的隔离记录 */

  /* 删空了 → 开 3 分钟窗口。不开的话下一台手机在窗口外配对会被当场拒掉+删绑定，
     用户会觉得"删完再加不回去了"。 */
  if (cfgPhoneCount() == 0 && cfgTrustAddr().length() == 0) hidOpenPairWindow(180000);

  logf("unpair one %s left=%d", txt, cfgPhoneCount());
  return true;
}

/* ★ v1.20：键盘 input report 当前 8 字节，hex。
   作用只有一个 —— 「屏幕自己动」到底是不是这台设备发按键，看这里是不是全 00。 */
String hidKeysHex() {
  if (!g_inReport) return String("-");
  std::string v = g_inReport->getValue();
  String s = "";
  char hb[4];
  for (size_t i = 0; i < v.size() && i < 8; i++) {
    snprintf(hb, sizeof(hb), "%02X", (uint8_t)v[i]);
    s += hb;
  }
  return s.length() ? s : String("-");
}

String hidStatusJson() {
  String keysHex = hidKeysHex();

  String j = "{";
  j += "\"on\":" + String(g_on ? "true" : "false") + ",";
  j += "\"keys\":\"" + keysHex + "\",";
  j += "\"conn\":" + String(peerAny() ? "true" : "false") + ",";
  j += "\"link\":" + String(peerLinkCount()) + ",";
  j += "\"encN\":" + String(peerPhoneEncCount()) + ",";
  j += "\"peers\":" + String(peerCount()) + ",";
  j += "\"linkMs\":" + String(hidLinkUpMs()) + ",";
  j += "\"links\":" + String(g_links) + ",";
  j += "\"bonds\":" + String(hidBonds()) + ",";
  j += "\"peer\":\"" + String(g_peerStr) + "\",";
  j += "\"best\":\"" + hidBestPeer() + "\",";
  j += "\"trust\":\"" + cfgTrustAddr() + "\",";
  j += "\"ltk\":" + String(peerLtkAny() ? "true" : "false") + ",";
  j += "\"adv\":" + String(g_advOn ? "true" : "false") + ",";
  j += "\"advFail\":" + String(g_advFail) + ",";
  /* ★ 2026-12-14：认证/踢链记账 —— 「配对凭空没了」现场只要看这几个数：
     authF 一直在涨 = 有人在反复认证失败；auth06 = 其中 key missing；
     kick 涨得比 links 快 = 一直在踢链路（SMP 被我们打断）。 */
  j += "\"authF\":" + String(g_authFail) + ",";
  j += "\"auth06\":" + String(g_auth06) + ",";
  j += "\"kick\":" + String(g_kickCnt) + ",";
  /* v2.2.14：pairQ = 被隔离的窗口外新配对数量。bondDel 保留兼容，但自动路径
     已不再删 bond（只有用户主动删除配对/恢复出厂才会动 bond）。 */
  j += "\"pairQ\":" + String(cfgPairQuarantineCount()) + ",";
  j += "\"bondDel\":" + String(g_bondDel) + ",";
  j += "\"bondDelWhy\":" + String((unsigned)g_bondDelWhy) + ",";
  j += "\"bondDelAgo\":" +
       String(g_bondDelMs ? (millis() - g_bondDelMs) / 1000 : 0UL) + ",";
  j += "\"discAgo\":" + String(hidDiscAgoMs() / 1000);
  j += "}";
  return j;
}
