#include "ble_key.h"
#include "cfg.h"
#include "byd_frame.h"
#include "crypto_util.h"
#include "logbuf.h"
#include "hid_phone.h"
#include "legacy_crypto.h"
#include "can.h"
#include "prox.h"

#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLERemoteService.h>
#include <BLERemoteCharacteristic.h>

#define MAX_FOUND 20

/* ★ 2026-11-30：队列里带上任务 id。
   原来只排队一个 uint8_t cmd，完成时 `g_lastId = g_jobSeq` 取的是**全局当前值**——
   队列里若有两笔任务（例如 App 的锁车链 + 网页测试按钮插队），先跑完那笔记下的
   id 会变成后一笔的 id，调用方按 id 等结果就永远等不到。现在 id 随任务入队。 */
struct BleJob {
  uint8_t cmd;
  uint32_t id;
};

static QueueHandle_t g_q = nullptr;
static volatile bool g_busy = false;
/* ★ v1.46：OTA 挂起。刷固件期间车机链路整条停掉（断开 + 不再扫描/连接），
   把射频全部让给手机那条 BLE 链路。 */
static volatile bool g_suspend = false;
static uint32_t g_jobSeq = 0;
static uint32_t g_lastId = 0;
static uint8_t g_lastCmd = 0;
static uint8_t g_lastRes = 0;
static uint32_t g_lastMs = 0;

// 最近一条控车回执（0x24）。res=0xFF 表示还没收到过。
// 只给「锁车复核」用：有 result=1 就说明车机确实执行了这一帧。
static volatile uint8_t g_ackRes = 0xFF;
static volatile uint8_t g_ackCmd = 0;
// ★ v1.26：回执帧里的**指令回显**（payload[1]）。g_ackCmd 是我们自己填的，
//   回显才是车机说「我回的是哪条」。两者不一致就是串了帧（见 drainAcks 的坑）。
static volatile uint8_t g_ackEcho = 0;
static volatile uint32_t g_ackMs = 0;
static String g_gattDump;      // 只给 blejob 自己用的暂存，对外一律走 g_pubGatt
static String g_lastAddr;

/* ════ v1.38：跨任务只发「定长快照」，不发 String ════════════════════
   用户 2026-12-01：「我怀疑是我们的代码逻辑上面有冲突，导致他运行的时候可能会卡死」——
   猜对了。这几个字段是 blejob 任务在写、主循环/网页在读：
       g_detail / g_lastAddr / g_rxHex / g_rxNote / g_gattDump
   String 不是线程安全的。读方拿到 buffer 指针之后，写方只要一次 realloc
   （连车机时这几个字段全在重写），读方 memcpy 的来源就成了已释放的块 ——
   堆被踩坏，真正的 panic 往往要等到下一次 malloc/free 才爆出来，
   现场就成了「莫名其妙、偶发、但一连车机就容易犯」。
   现在：写方只写定长 buffer，读方在同一把自旋锁下拷走，谁也不碰谁。 */
/* ★ v1.42：这把锁从「关中断」改成互斥量。
   原来 pubSet 在 taskENTER_CRITICAL 里做最多 768 字节的 strncpy ——
   关中断期间蓝牙/WiFi 的收发都会被压住，g_gattDump 一次要连调好几回，
   是「偶发丢包、偶尔读不到回执」的一个来源。这些调用全在任务上下文
   （btc_task / blejob / 主循环 / 网页），用互斥量足够，也不怕关中断太久。 */
static SemaphoreHandle_t g_pubMux = nullptr;
static char g_pubAddr[20]   = "";
static char g_pubDetail[64] = "";
static char g_pubRx[128]    = "";
static char g_pubGatt[768]  = "";

static void pubSet(char* dst, size_t cap, const char* src) {
  if (!src) src = "";
  if (g_pubMux) xSemaphoreTake(g_pubMux, portMAX_DELAY);
  strncpy(dst, src, cap - 1);
  dst[cap - 1] = 0;
  if (g_pubMux) xSemaphoreGive(g_pubMux);
}

static void pubGet(char* dst, size_t cap, const char* src) {
  if (!dst || !cap) return;
  if (g_pubMux) xSemaphoreTake(g_pubMux, portMAX_DELAY);
  strncpy(dst, src, cap - 1);
  dst[cap - 1] = 0;
  if (g_pubMux) xSemaphoreGive(g_pubMux);
}

/* g_lastAddr 只有 blejob 能写；对外一律用 g_pubAddr 这份快照 */
static void lastAddrSet(const String& v) {
  g_lastAddr = v;
  pubSet(g_pubAddr, sizeof(g_pubAddr), v.c_str());
}

// 接收字节流（notify 分片/粘包统一在这里重组）
static uint8_t g_stream[512];
static size_t g_streamLen = 0;
static SemaphoreHandle_t g_streamMux = nullptr;

/* ★ v1.35：扫描回调里不许出现 String。
   回调跑在 btc_task（栈 3072，实测只剩 316 字节），而扫描时广播包 10~20ms 一个：
   `String a(ab)` + `String(dev.getName())` + `indexOf` 每包一次，栈和堆一起抖，
   日志 22:55 那次就是 TscanCB 连打 8 条后 panic（boot reason=4, stage=10）。
   改成定长 char，比较用 strcmp，拷贝用 strncpy —— 零分配。 */
static char g_foundAddr[MAX_FOUND][18];
static int g_foundRssi[MAX_FOUND];
static char g_foundName[MAX_FOUND][24];
static uint8_t g_foundType[MAX_FOUND];
static bool g_foundByd[MAX_FOUND];   // 广播里带车机 service UUID 或名字带 BYD
static int g_foundCount = 0;

// 车机(BYD BLE3)广播的 service UUID —— 比名字可靠，名字谁都能叫 "BYD BLE3"
static const char* BYD_SVC = "42594420-4155-544F-E0A9-E50E24DCCA9E";

// 最近一次任务的失败细节（给页面显示，别让用户只能看到"连接失败"三个字）
static String g_detail;

static volatile uint32_t g_rxDropCnt = 0;   // v1.37：回调抢不到锁丢掉的帧数（给诊断页看）

static void onNotify(BLERemoteCharacteristic* ch, uint8_t* data, size_t len, bool isNotify) {
  bcMark(BC_SRC_BTC, BCT_NOTIFY);
  bcHwmAuto(3);
  if (!data || len == 0 || !g_streamMux) return;
  /* ★★★ v1.37：**回调里永远不许阻塞**。
     这个回调跑在 btc_task（协议栈任务，栈 3072、实测只剩 300 多字节）。
     以前这里用 portMAX_DELAY 抢 g_streamMux，而持锁方（blejob 的 extractFrame）
     在锁内调用 rxNote()，那里 `g_rxHex = b` 要走堆分配 ——
     于是形成反向等待：
         btc_task  持堆锁做 String，等 g_streamMux
         blejob    持 g_streamMux，等堆锁
     两边互锁，整机卡死（boot reason=7，任务看门狗 40s 到点）。
     这正是「偶发卡死」的来源：只有车机刚好 5Hz 推帧、App 又恰好在读状态时才会撞上。
     现在：抢不到锁就丢掉这一帧（5Hz 的 0x23 丢一帧毫无影响），绝不在链路层等待。 */
  /* v1.42：给 2ms 而不是直接丢。持锁方现在只做 crc8 + memcpy（格式化早已移出
     临界区），2ms 足够，也不会形成互锁。0x24 回执丢一帧的代价是「误判无回执
     → 重发一次」，能不错过就别错过。 */
  if (xSemaphoreTake(g_streamMux, pdMS_TO_TICKS(2)) != pdTRUE) {
    g_rxDropCnt++;
    return;
  }
  if (g_streamLen + len > sizeof(g_stream)) {
    size_t drop = g_streamLen + len - sizeof(g_stream);
    if (drop >= g_streamLen) {
      g_streamLen = 0;
    } else {
      memmove(g_stream, g_stream + drop, g_streamLen - drop);
      g_streamLen -= drop;
    }
  }
  memcpy(g_stream + g_streamLen, data, len);
  g_streamLen += len;
  xSemaphoreGive(g_streamMux);
}

static void clearRx() {
  if (!g_streamMux) return;
  xSemaphoreTake(g_streamMux, portMAX_DELAY);
  g_streamLen = 0;
  xSemaphoreGive(g_streamMux);
}

// 最近一次收到车机帧的原始 20 字节（给页面做证据：到底有没有回帧、CRC 是哪种口径）
static String g_rxHex;
static String g_rxNote;
static uint32_t g_rxMs = 0;

static void rxNote(const char* note, const uint8_t* f) {
  // 车机在未认证时也会 5Hz 推 0x23/0x26 状态帧，这里限流，别把堆打碎
  uint32_t now = millis();
  if (g_rxMs && now - g_rxMs < 500 && g_rxNote == note) return;
  g_rxMs = now;
  g_rxNote = note;
  char b[64];
  snprintf(b, sizeof(b), "%02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X",
           f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9],
           f[10], f[11], f[12], f[13], f[14], f[15], f[16], f[17], f[18], f[19]);
  g_rxHex = b;
  /* v1.38：同一份内容再发一份定长快照给网页读，别让它去碰 g_rxHex 这个 String */
  char combo[128];
  snprintf(combo, sizeof(combo), "%s %s", note, b);
  pubSet(g_pubRx, sizeof(g_pubRx), combo);
}

// 从字节流中提取一个合法 20 字节帧，输出 16 字节 payload（frame[2..17]）
static bool extractFrame(uint8_t payload[16]) {
  bool found = false;
  size_t consumed = 0;

  /* ★ v1.37：证据帧先拷到栈上，出了临界区再格式化。
     rxNote() 里有一句 `g_rxHex = b`（String 赋值 → 堆分配），
     在持 g_streamMux 时做堆操作就是上面那条互锁的另一半。 */
  uint8_t noteRaw[20];
  uint8_t noteKind = 0;        // 1=crc17 2=crc16 3=bad-crc 0=无

  xSemaphoreTake(g_streamMux, portMAX_DELAY);
  size_t i = 0;
  while (i + 20 <= g_streamLen) {
    // ★ 收帧头是 A5 5A / B5 5B（车端→手机方向），不是发出方向的 5A A5。
    //   写成 5A A5 会把车机每一帧都当噪声丢掉，表现就是"连上了但一直握手失败"。
    uint16_t h = (uint16_t)((g_stream[i] << 8) | g_stream[i + 1]);
    bool headerOk = (h == 0xA55A || h == 0xB55B || h == 0x5AA5 || h == 0x5BB5);
    bool tailOk = (g_stream[i + 18] == 0xF5 && g_stream[i + 19] == 0xFA);
    if (headerOk && tailOk) {
      // ★ 车机帧 CRC 覆盖 [0..16] 共 17 字节（实测）。
      //   只按 16 字节算会把车机每一帧都判成坏帧 —— 表现就是"车明明回了，却报 no-rand"。
      uint8_t want17 = crc8(g_stream + i, 17);
      uint8_t want16 = crc8(g_stream + i, 16);
      if (want17 == g_stream[i + 17] || want16 == g_stream[i + 17]) {
        memcpy(payload, g_stream + i + 2, 16);
        memcpy(noteRaw, g_stream + i, 20);
        noteKind = (want17 == g_stream[i + 17]) ? 1 : 2;
        found = true;
        consumed = i + 20;
        break;
      }
      // 头尾都对但 CRC 不符：留证据，别当成没收到
      if (!noteKind) { memcpy(noteRaw, g_stream + i, 20); noteKind = 3; }
    }
    i++;
  }
  if (found) {
    if (consumed < g_streamLen)
      memmove(g_stream, g_stream + consumed, g_streamLen - consumed);
    g_streamLen -= consumed;
  } else if (g_streamLen > 40) {
    size_t keep = 19;
    memmove(g_stream, g_stream + g_streamLen - keep, keep);
    g_streamLen = keep;
  }
  xSemaphoreGive(g_streamMux);

  if (noteKind) {
    rxNote(noteKind == 1 ? "crc17" : (noteKind == 2 ? "crc16" : "bad-crc"), noteRaw);
  }
  return found;
}

static bool waitFrame(uint8_t payload[16], uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (extractFrame(payload)) return true;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return false;
}

/* ★★★ v1.30：扫描回调瘦身（第二个崩溃嫌疑点）
   这个 onResult 跑在**蓝牙协议栈任务**里，栈只有 3072 字节，而且开着
   wantDuplicates 时每秒会被调上百次。原来每次进来都要：
     · dev.getAddress().toString()  —— new 一个 std::string
     · BLEUUID(BYD_SVC)             —— 现场解析 36 字符 UUID，栈上开销不小
   两下一叠加，扫描期间偶发栈溢出 → PANIC（就是那次「死在 scan 阶段」）。
   现在改成：地址用固定缓冲区直接格式化，UUID 只解析一次留成静态对象。 */
static BLEUUID* bydSvcUuid() {
  static BLEUUID u(BYD_SVC);   // 整个运行期只构造一次
  return &u;
}

class ScanCb : public BLEAdvertisedDeviceCallbacks {
public:
  void onResult(BLEAdvertisedDevice dev) {
    bcMark(BC_SRC_BTC, BCT_SCAN_CB);
    bcHwmAuto(4);
    if (g_foundCount >= MAX_FOUND) return;
    /* v1.38：这里每 10~20ms 就跑一次（一条任务只剩 300 多字节栈），
       原来用的 snprintf 光 newlib 自己就要吃掉一百多字节栈 —— 换成查表拼串，
       一个临时对象都不产生。同时把「是不是车机」的判断挪到确认是新设备之后，
       重复包（占 90% 以上）不再走 UUID 比较。 */
    char ab[18];
    uint8_t nb[6];
    memcpy(nb, dev.getAddress().getNative(), 6);
    {
      static const char HX[] = "0123456789ABCDEF";
      int p = 0;
      for (int i = 0; i < 6; i++) {
        ab[p++] = HX[nb[i] >> 4];
        ab[p++] = HX[nb[i] & 0x0F];
        if (i != 5) ab[p++] = ':';
      }
      ab[p] = 0;
    }
    for (int i = 0; i < g_foundCount; i++)
      if (strcmp(g_foundAddr[i], ab) == 0) {
        g_foundRssi[i] = dev.getRSSI();
        g_foundType[i] = (uint8_t)dev.getAddressType();
        if (!g_foundByd[i] && dev.haveServiceUUID() &&
            dev.isAdvertisingService(*bydSvcUuid()))
          g_foundByd[i] = true;
        return;
      }
    bool byd = dev.haveServiceUUID() && dev.isAdvertisingService(*bydSvcUuid());
    strncpy(g_foundAddr[g_foundCount], ab, sizeof(g_foundAddr[0]) - 1);
    g_foundAddr[g_foundCount][sizeof(g_foundAddr[0]) - 1] = 0;
    g_foundRssi[g_foundCount] = dev.getRSSI();
    const char* nm = dev.haveName() ? dev.getName().c_str() : "";
    strncpy(g_foundName[g_foundCount], nm, sizeof(g_foundName[0]) - 1);
    g_foundName[g_foundCount][sizeof(g_foundName[0]) - 1] = 0;
    // ★ 地址类型必须原样记住：车机的 BLE3 用随机静态地址（首字节高两位 = 11），
    //   拿 PUBLIC 去连永远连不上（能扫到、连不上就是这个原因）。
    g_foundType[g_foundCount] = (uint8_t)dev.getAddressType();
    g_foundByd[g_foundCount] = byd || (strstr(g_foundName[g_foundCount], "BYD") != nullptr);
    g_foundCount++;
  }
};

static ScanCb g_scanCb;

static bool uuidFromStr(const char* s, BLEUUID& out) {
  if (!s || !*s) return false;
  String t(s);
  t.trim();
  t.toUpperCase();
  if (t.length() == 4) {
    uint16_t v = (uint16_t)strtol(t.c_str(), nullptr, 16);
    out = BLEUUID(v);
    return true;
  }
  if (t.length() == 36) {
    out = BLEUUID(t.c_str());
    return true;
  }
  return false;
}

static String upper(String s) {
  s.toUpperCase();
  return s;
}

/* ═══════════════════════════════════════════════════════════════════════
   ★★★ v1.38 —— 「一连车机就重启」的真正原因，就在这里。

   用户 2026-12-01：「为什么会在连接车辆的时候出现这种问题」「我怀疑是代码逻辑上有冲突」。

   原来的写法是三步走完立刻删对象：

       cli->disconnect();          // 只是**发起**关闭，立即返回
       esp_ble_gap_disconnect();   // 又发一次，同样立即返回
       delete cli;                 // ← 对象在这里就没了

   而 Arduino BLE 内部有一张 peerDevices 表（conn_id → BLEClient*），
   这张表里的指针**只有**在 btc_task 收到 ESP_GATTC_DISCONNECT_EVT 时才会被摘掉
   （BLEClient.cpp 的 gattClientEventHandler，removePeerDevice 就在那个分支里）。
   所以 delete 之后留下的是一条**悬空指针**，而它会在下一次任意 GATTC 事件时被遍历：

       BLEDevice::gattClientEventHandler
         → for (auto& p : getPeerDevices(true))
             → ((BLEClient*)p.peer_device)->getGattcIf()      ← 对已释放内存取字段

   新连一台车机要发 REG → OPEN → MTU → SEARCH → 订阅 → NOTIFY，事件一个接一个；
   中间只要有一次堆分配把这 200 多字节复用掉，读出来的 gattc_if 就是垃圾，
   一旦等于 0xFF（ESP_GATT_IF_NONE）就会被当成「自己的客户端」继续走进去，
   往 m_isConnected 写、给野信号量 give ⇒ 当场 panic（boot reason=4）。

   两个后果完全对得上现场：
     · 只在「连车机」的时候犯 —— 因为只有 GATTC 事件会遍历这张表；
     · 偶发但很常见 —— 取决于那块内存有没有被 String 及时复用；
     · 越用越勤 —— 见下面 keepDrop 的说明，收不干净的连接会累积成多条悬空项。

   修法：挂 onDisconnect 回调，等事件真的回来再删；等不到就**宁可漏一个客户端**，
   也绝不留下悬空指针。 */
static BLEClient* volatile g_discWho = nullptr;

class DiscWatch : public BLEClientCallbacks {
public:
  void onConnect(BLEClient*) override {}
  void onDisconnect(BLEClient* c) override { g_discWho = c; }
};
static DiscWatch g_discWatch;

static void closeClient(BLEClient* cli) {
  if (!cli) return;

  /* 已经处于「未注册」状态：库内部在注册失败 / open 失败 / 断开事件里
     都自己 removePeerDevice 过了，这时对象不在表里，直接删是安全的。 */
  if (cli->getGattcIf() == ESP_GATT_IF_NONE) {
    delete cli;
    return;
  }

  // ★ 按对端地址断，而不是只靠 conn_id：conn_id 在 client / server 两侧
  //   共用一套编号，回收车机链路时曾把手机的 HID 链路一起带走（20 秒整断一次）。
  BLEAddress a = cli->getPeerAddress();
  esp_bd_addr_t bda;
  memcpy(bda, a.getNative(), 6);

  g_discWho = nullptr;
  cli->setClientCallbacks(&g_discWatch);   // 静态对象，库不会删它

  /* ★★★ v2.2.5.7（回退到 2.2.5 时把 2.2.6 这条修丢了，现场“用了几个小时突然被踢”）：
     GATTC 已经掉了（keep gone）时不要再发 disconnect。这时 client 里的 conn_id
     可能已经被 controller 回收并复用给手机，再发一次 close 会把刚回连的手机一起带走。
     等它的 DISCONNECT 事件即可，等不到宁可漏一个对象。 */
  bool wasUp = cli->isConnected();
  if (wasUp) {
    /* ★ v1.62：先只走 GATTC close（带 gattc_if，天然隔离，不会碰到 GATTS 的手机链路）。
       以前这里紧跟着又发一次 esp_ble_gap_disconnect(bda)，两条断开命令几乎同时进
       controller：conn_id 回收后立刻被新链路复用，第二刀按地址断时很容易落到
       刚连上的手机身上 —— 1203 日志 215.7 车机、手机同一毫秒 gone 就是这个形状。
       现在只有 GATTC close 800ms 还没回断开事件，才补这一刀。 */
    cli->disconnect();
  } else {
    logf("close: GATTC already down, wait DISCONNECT only");
  }

  uint32_t t0 = millis();
  while (g_discWho != cli && millis() - t0 < 800) vTaskDelay(pdMS_TO_TICKS(20));

  if (g_discWho != cli && wasUp) {
    esp_ble_gap_disconnect(bda);           // 兜底：GATTC close 被拒/挂死时才按地址断
    while (g_discWho != cli && millis() - t0 < 1500) vTaskDelay(pdMS_TO_TICKS(20));
  }

  if (g_discWho != cli) {
    /* 1.5 秒都没等到断开事件。这种情况（链路被对端挂死、射频被车机独占）
       直接 delete 就是上面那个悬空指针，必崩。宁可漏掉这一个对象 ——
       一次几百字节，比整机重启便宜得多。 */
    logf("close: no DISC evt, leak client");
    return;
  }

  /* 事件已回来：BLEDevice 在调 onDisconnect **之前**就 removePeerDevice 过了，
     此时对象已经不在 peerDevices 表里。再等 40ms 让事件处理函数整条退栈，
     之后删就干净了（不在回调里 delete 自己，避免外层循环还拿着这份指针）。 */
  vTaskDelay(pdMS_TO_TICKS(40));
  delete cli;
}

static BLEClient* connectOne(const String& addr, esp_ble_addr_type_t type) {
  BLEClient* cli = BLEDevice::createClient();
  if (!cli) return nullptr;
  BLEAddress a(addr.c_str());
  if (!cli->connect(a, type)) {
    delete cli;
    return nullptr;
  }
  return cli;
}

// 先按扫描到的地址类型连；失败再换另一种类型试一次（手填 MAC 时不知道类型，靠这一步兜住）
// ★ v2.2.5.13：加 conn try/fail 日志，能看出卡在哪种地址类型、每次卡了多久。
static BLEClient* connectAddr(const String& addr, esp_ble_addr_type_t type, String& detail) {
  logf("conn try type=%d", (int)type);
  BLEClient* cli = connectOne(addr, type);
  if (cli) return cli;
  logf("conn fail type=%d", (int)type);
  esp_ble_addr_type_t alt =
      (type == BLE_ADDR_TYPE_PUBLIC) ? BLE_ADDR_TYPE_RANDOM : BLE_ADDR_TYPE_PUBLIC;
  logf("conn try type=%d", (int)alt);
  cli = connectOne(addr, alt);
  if (cli) return cli;
  logf("conn fail type=%d", (int)alt);
  detail = "t" + String((int)type) + "/" + String((int)alt);
  return nullptr;
}

// 写帧：优先「无应答写」。
// 原厂/手表链路（真机验证过的实现）写特征就是 WRITE_TYPE_NO_RESPONSE；
// 「有应答写」要等 ATT 确认，车机固件有的不回确认，会把整轮握手卡住。
static void writeFrame(BLERemoteCharacteristic* ch, const uint8_t* d, size_t n) {
  if (!ch) return;
  // 这个 core 的 writeValue 不返回结果，能判断的只有特征支持哪种写
  if (ch->canWriteNoResponse()) ch->writeValue((uint8_t*)d, n, false);
  else ch->writeValue((uint8_t*)d, n, true);
}

// ════════════════════════════════════════════════════════════════════
// 老钥匙（legacy）认证 —— TEA/DH 路线
//
// 与 DK 的 D6/D8 + SHA256/AES-CMAC 完全不同：老钥匙车云端不下发 dkey，
// 只给「蓝牙密码 shared_bt_password + 授权手机号」，走
//   唤醒帧 → 版本帧 → KA 帧(16 位 DH) → 推会话密钥
//   → TEA 密文 UserId → TEA 密文 Pwd → 车回 0x21E2 code=1
// 车控走 TEA 密文 Ctrl → 车回 0x24E5 code=1。
//
// 帧收发复用 DK 那套（writeFrame / extractFrame 对 20 字节帧通用，
// extractFrame 已认 A55A/B55B/5AA5/5BB5 四种帧头）。下行帧头是 A5 5A：
//   · 版本应答 0x22     → payload[0]==0x22
//   · KA   应答 0x20     → payload[0]==0x20, g2 = payload[3..4]
//   · 认证应答 0x21 E2   → payload[0]==0x21, payload[1]==0xE2, code=payload[2]
//   · 执行应答 0x24 E5   → payload[0]==0x24, payload[1]==0xE5, code=payload[3]
// ════════════════════════════════════════════════════════════════════

// 在 ms 内等到首字节 == c 的帧（老钥匙应答只看 cmd 字节），命中把 payload 拷出。
static bool waitCmd(uint8_t c, uint8_t payload[16], uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    uint8_t pl[16];
    if (waitFrame(pl, 40)) {
      if (pl[0] == c) { if (payload) memcpy(payload, pl, 16); return true; }
    }
  }
  return false;
}

// 等 0x21E2（认证应答），返回 code；-1 = 超时没匹配到。
// ★ v2.2.5.13：把原始 16 字节 payload 拷出来，供日志打原始帧（排查另一台车 code=40）。
static int waitLegacyAuthCode(uint32_t ms, uint8_t raw[16]) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    uint8_t pl[16];
    if (waitFrame(pl, 40)) {
      if (pl[0] == 0x21) {
        if (raw) memcpy(raw, pl, 16);
        if (pl[1] == 0xE2) return pl[2];
      }
    }
  }
  return -1;
}

/* ★ v2.2.5.13：把收到的 16 字节 payload 原样打一行日志（44 个可见字符 + 标签，< 70 列）。 */
static void logRaw16(const char* tag, const uint8_t p[16]) {
  char b[52];
  int o = 0;
  for (int i = 0; i < 16; i++) {
    b[o++] = "0123456789ABCDEF"[p[i] >> 4];
    b[o++] = "0123456789ABCDEF"[p[i] & 0x0F];
    if (i != 15) b[o++] = ' ';
  }
  b[o] = 0;
  logf("%s %s", tag, b);
}

/** 老钥匙完整认证。成功把会话密钥写入 key_out。调用前连接已建立、notify 已订阅。 */
static bool legacyAuthenticate(BLERemoteCharacteristic* w, uint32_t key_out[4], String& detail) {
  uint8_t pwd14[14];
  String pwdHex = cfgLegacyPwd();
  pwdHex.trim();
  if (lf_hex_to_bytes(pwdHex.c_str(), pwd14, 14) != 14) {
    detail = "legacy-pwd";
    return false;
  }
  char uid11[12];
  if (lf_norm_mobile(cfgLegacyPhone().c_str(), uid11) != 1) {
    detail = "legacy-phone";
    return false;
  }

  // 唤醒 → 版本 → 等 0x22
  clearRx();
  writeFrame(w, LEGACY_WAKE_FRAME, 7);
  vTaskDelay(pdMS_TO_TICKS(400));
  clearRx();
  writeFrame(w, LEGACY_VER_FRAME, 20);
  if (!waitCmd(0x22, nullptr, 1600)) {
    detail = "legacy-no-ver";
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(60));

  // KA 帧（一次，不能双发）→ 0x20 取 g2
  clearRx();
  lc_ka_t ka;
  lc_make_ka(&ka);
  writeFrame(w, ka.frame, 20);
  uint8_t kaPl[16];
  if (!waitCmd(0x20, kaPl, 1600)) {
    detail = "legacy-no-ka";
    return false;
  }
  logRaw16("legacy KA raw", kaPl);
  // g2 在整帧字节 5-6 = payload[3..4]
  uint16_t g2 = (uint16_t)((kaPl[3] << 8) | kaPl[4]);
  lc_derive_key(&ka, g2, key_out);
  logf("legacy KA g2=%04X", (unsigned)g2);
  vTaskDelay(pdMS_TO_TICKS(60));

  // UserId 密文 → Pwd 密文 → 0x21E2 code=1
  uint8_t fr[20];
  lc_enc_user_id(uid11, key_out, fr);
  clearRx();
  writeFrame(w, fr, 20);
  vTaskDelay(pdMS_TO_TICKS(45));
  lc_enc_pwd(pwd14, key_out, fr);
  writeFrame(w, fr, 20);
  uint8_t araw[16];
  memset(araw, 0, sizeof(araw));
  int code = waitLegacyAuthCode(1500, araw);
  logRaw16(code < 0 ? "legacy auth last21" : "legacy auth raw", araw);
  if (code != 1) {
    detail = "legacy-auth=" + String(code);
    logf("legacy auth code=%d", code);
    return false;
  }
  logf("legacy auth ok g2=%04X", (unsigned)g2);
  return true;
}

/**
 * 老钥匙发一条控车帧并等 0x24E5。
 * @return true 成功；res 回执码经 resOut 返回（-1 未收到）
 *
 * ★ cmd 必须原样透传。老钥匙车与 DK 车共用同一张码表：
 *   锁 0x07 / 解 0x05 / 开空调 0x03 / 关空调 0x08 / 关窗 0x0C。
 *   老实现写成「非 0x05 一律 0x07」，等于把空调和车窗全发成了锁车。
 *   seq 固定 1（原厂帧如此，不自增）。
 */
static bool legacyControl(uint8_t cmd, BLERemoteCharacteristic* w,
                          const uint32_t key[4], int* resOut) {
  uint8_t pwd14[14];
  lf_hex_to_bytes(cfgLegacyPwd().c_str(), pwd14, 14);
  char uid11[12];
  lf_norm_mobile(cfgLegacyPhone().c_str(), uid11);

  uint8_t fr[20];
  lc_enc_ctrl(cmd, 1, uid11, pwd14, key, fr);
  clearRx();
  writeFrame(w, fr, 20);

  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    uint8_t pl[16];
    if (waitFrame(pl, 60)) {
      if (pl[0] == 0x24 && pl[1] == 0xE5) {
        /* ★ 2.2.12：和 DK 分支对齐 —— 回执里 [2] 是命令回显，对不上的
           是上一条的晚到回执，不能算到当前这条头上。 */
        uint8_t echo = pl[2];
        if (echo != 0 && echo != cmd) continue;
        // 整帧字节 5 = payload[3]
        int r = pl[3];
        if (resOut) *resOut = r;
        return r == 1;
      }
    }
  }
  if (resOut) *resOut = -1;
  return false;
}

static BLERemoteCharacteristic* pickChar(std::map<std::string, BLERemoteService*>* svcs,
                                          bool wantWrite, const char* cfgUuid) {
  if (!svcs) return nullptr;
  BLEUUID want;
  bool hasWant = uuidFromStr(cfgUuid, want);

  if (hasWant) {
    for (auto& kv : *svcs) {
      BLERemoteCharacteristic* c = kv.second->getCharacteristic(want);
      if (c) {
        if (wantWrite && (c->canWrite() || c->canWriteNoResponse())) return c;
        if (!wantWrite && c->canNotify()) return c;
      }
    }
  }

  for (auto& kv : *svcs) {
    std::map<std::string, BLERemoteCharacteristic*>* chars = kv.second->getCharacteristics();
    if (!chars) continue;
    for (auto& c : *chars) {
      BLERemoteCharacteristic* ch = c.second;
      if (wantWrite && (ch->canWrite() || ch->canWriteNoResponse())) return ch;
      if (!wantWrite && ch->canNotify()) return ch;
    }
  }
  return nullptr;
}

static void dumpGatt(std::map<std::string, BLERemoteService*>* svcs) {
  String d;
  if (!svcs) return;
  for (auto& kv : *svcs) {
    d += "S ";
    d += kv.first.c_str();
    d += "\n";
    std::map<std::string, BLERemoteCharacteristic*>* chars = kv.second->getCharacteristics();
    if (!chars) continue;
    for (auto& c : *chars) {
      BLERemoteCharacteristic* ch = c.second;
      d += "  C ";
      d += c.first.c_str();
      if (ch->canWrite() || ch->canWriteNoResponse()) d += " W";
      if (ch->canNotify()) d += " N";
      if (ch->canRead()) d += " R";
      d += "\n";
    }
  }
  g_gattDump = d;
  pubSet(g_pubGatt, sizeof(g_pubGatt), d.c_str());   // v1.38：对外只发快照
}

// ── 连接保持：一条指令发完不断链，下一条直接复用 ────────────────
//  真车实测（v1.4 日志）：连接 + 服务发现 1.29s，占快速路径 55%。
//  车机做 peripheral，连接间隔由它定（一次 GATT 往返 30~50ms），
//  服务发现要几十次往返 —— 这段没有别的办法能省，只有别重复做。
/* ★ v1.56：车机链路改成「操作时连、操作完断」。
   一条动作链（闪灯→解锁→上电、或锁车→熄火→关窗）内部的几步共用一条连接，
   所以这里保留复用窗：只要链还没结束，下一步直接复用。

   ★★★ v1.62（1203 反复解锁锁车）：原来链一结束主循环就 bleReleaseLink() 立刻断，
   而这个断开动作会把手机那条 HID 连接一起带走（日志 215.7 两条同帧 gone，
   r=0x16 本地主动断）。手机一掉，5 秒后就判 LEAVE → 锁车 → 重连 → ARRIVE →
   解锁 → 再断，死循环。
   现在：不主动断，靠这里超时回收；窗口从 8 秒抬到 3 分钟，把人上车/下车的正常
   空档盖住（v1.60 把空闲连接间隔压到 1500ms，空转几乎不耗电，多养一会儿不亏）。 */
#define KEEP_CHAIN_MS 180000
static uint32_t keepIdleMs() { return KEEP_CHAIN_MS; }
#define KEEP_HOT_MS   8000   // 8 秒内刚认证过：直接拿旧会话发货，跳过握手
/* ★ 2026-12-14（审查）：车机长连接让链路可以活很久，热会话窗口不能跟着无限长 ——
   10 分钟前建立的会话如果已被车机作废，走近第一枪会被静默丢弃（3 次重发后才回落重握手，
   用户看到的是「第一下没反应」）。3 分钟足够覆盖「人在车边连续开关」，比 180s 空闲回收长一点。 */
#define KEEP_HOT_LONG_MS 180000UL  // 车机长连接模式下：3 分钟内复用会话，之后强制重握手
static uint32_t keepHotMs() { return cfgCarKeep() ? KEEP_HOT_LONG_MS : (uint32_t)KEEP_HOT_MS; }

static BLEClient* g_kCli = nullptr;
static BLERemoteCharacteristic* g_kW = nullptr;
static BLERemoteCharacteristic* g_kN = nullptr;
static String g_kAddr;
static BydSession g_kSess;
static bool g_kSessOk = false;
static uint32_t g_kAuthMs = 0;
static uint32_t g_kLast = 0;

/* 老钥匙（legacy）会话：TEA 四字密钥 + 是否已认证。
   与 DK 的 BydSession 完全独立 —— 两套状态机不共享任何字段，
   否则一条链走完另一条会拿到上一套的残余会话。 */
static uint32_t g_legacyKey[4];
static bool g_legacyKeyOk = false;
/* 2.2.9：长连接热会话后台预认证阈值（2 分钟）。
   老钥匙 TEA 握手约 0.74 秒；在手机链路回来 / 手机持续连着时提前做掉，
   避免停久了第一次微动解锁还要临时握手。 */
#define PREAUTH_AFTER_MS 120000UL
static bool legacyHot(uint32_t now) {
  return g_legacyKeyOk && (uint32_t)(now - g_kAuthMs) < keepHotMs();
}
static bool dkHot(uint32_t now) {
  return g_kSessOk && (uint32_t)(now - g_kAuthMs) < keepHotMs();
}
static uint32_t g_warmFailMs = 0;          // 预热失败后的冷却起点：别每拍都去连一次
static volatile bool g_warmPend = false;   // 已有一条预热在队列里，别重复排
static volatile bool g_controlPending = false; // v2.2.3：解锁/锁车动作链在排队，预热任务让路

void bleSetControlPending(bool pending) { g_controlPending = pending; }
bool bleControlPending() { return g_controlPending; }

static volatile bool g_kLinked = false;   // v1.38：主循环只读这个，不去解引用可能已被删的指针

/* ★★★ v1.42：这条长连接只允许**一个任务**碰。
   以前的写法是「谁想清谁就清」：bleLoop（主循环）调 keepDrop、网页扫描调 keepDrop、
   blejob 自己失败时也调 keepDrop。三边都能 delete g_kCli，而主循环/lbleLoop
   还会直接 g_kCli->isConnected() —— 只要 blejob 刚删完、主循环那一拍正好进来，
   就是 use-after-free（和 v1.38 修的悬空 peerDevice 是同一类，只是这条路径没堵）。
   现在：
     · g_workOwn 是一次性工作令牌，控车任务和网页扫描都靠它互斥；
     · 连接的建立/回收只在**持有令牌**的任务里做；
     · keepDrop 先把指针置空再删，重入也不会双重释放。 */
static portMUX_TYPE g_workMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_workOwn = false;

static bool workTake(uint32_t waitMs) {
  uint32_t t0 = millis();
  for (;;) {
    bool got = false;
    taskENTER_CRITICAL(&g_workMux);
    if (!g_workOwn) { g_workOwn = true; got = true; }
    taskEXIT_CRITICAL(&g_workMux);
    if (got) return true;
    if (millis() - t0 >= waitMs) return false;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
static void workGive() {
  taskENTER_CRITICAL(&g_workMux);
  g_workOwn = false;
  taskEXIT_CRITICAL(&g_workMux);
}

static void keepDrop() {
  g_kLinked = false;
  BLEClient* c = g_kCli;
  g_kCli = nullptr;          // 先摘指针，再关 —— 重入也拿不到第二次
  g_kW = nullptr;
  g_kN = nullptr;
  g_kAddr = "";
  g_kSessOk = false;
  g_legacyKeyOk = false;     // 连接没了，TEA 会话跟着作废（密钥只对这条链路有效）
  if (c) closeClient(c);
}

/* ★ v1.93：换车请求（由 blectl 的配置解析置位，blejob 消费）。
   为什么不在配置回调里直接 drop：那会在主循环里调 BLEClient::disconnect()，
   属于同步蓝牙栈调用，v1.78~v1.80 三次主循环挂死就是这么来的。 */
static volatile bool g_keepKillPend = false;

void bleKeepDropReq() { g_keepKillPend = true; }

static bool keepUsable(const String& want) {
  if (!g_kCli || !g_kW) return false;
  if (!g_kCli->isConnected()) { keepDrop(); return false; }
  // ★ v1.22：按用户设的窗口回收（不再用「手机还连着就不回收」那条）。
  //   实测服务发现 1.29s，是快速路径 55% 的开销 —— 保持窗口越长解锁越快，
  //   但也越费电、越占车机。这个取舍交给用户，界面上的秒数现在真的生效。
  /* v2.2.8.1（长连接真正生效）：carKeep=1 时链路只按实际断开回收，
     不再因为 g_kLast 时间戳超窗口而丢掉一条仍然连着的车机链路。 */
  if (!cfgCarKeep() && millis() - g_kLast > keepIdleMs()) { keepDrop(); return false; }
  if (want.length() >= 17 && g_kAddr != want) return false;
  return true;
}

static uint8_t doJob(uint8_t cmd) {
  /* 老钥匙车没有 dkey（云端只给蓝牙密码），不能拿 dkey 当唯一闸门 ——
     否则老钥匙车永远停在 NO_KEY，一条帧都发不出去。 */
  if (!cfgLegacy() && !cfgHasKey()) return BLE_JOB_NO_KEY;

  logf("start cmd=0x%02X", cmd);
  /* v2.2.3：预热任务发现动作链已经排队就立刻让路，不再抢连接。 */
  if (cmd == 0 && g_controlPending) {
    g_detail = "plan-pending";
    return BLE_JOB_NO_DEVICE;
  }
  bcSet(BC_JOB_IN);
  bcHwmAuto(7);
  bcMark(BC_SRC_BLE, BCB_JOB_IN);
  g_detail = "";
  String want = upper(String(g_cfg.carMac));
  want.trim();
  uint32_t tJob = millis();
  bool fastOk = false, reused = false;
  bool authOk = false;

  BLEClient* cli = nullptr;
  BLERemoteCharacteristic* w = nullptr;
  BLERemoteCharacteristic* n = nullptr;
  std::map<std::string, BLERemoteService*>* svcs = nullptr;
  bool anyConn = false;
  esp_ble_addr_type_t usedType = BLE_ADDR_TYPE_PUBLIC;

  // ── 0) 复用上一条指令留下的连接（最快路径，0 成本）──
  if (keepUsable(want)) {
    cli = g_kCli;
    w = g_kW;
    n = g_kN;
    lastAddrSet(g_kAddr);
    reused = true;
    logf("reuse %s hot=%d", g_kAddr.c_str(),
         (int)(cfgLegacy() ? legacyHot(millis()) : dkHot(millis())));
  }

  // ── 1) 快速路径：上次连过的车机地址直接用，跳过广播扫描 ──
  if (!reused) {
    String ca = cfgCachedAddr();
    uint8_t ct = cfgCachedType();
    // 缓存地址必须和配置的车机 MAC 一致才走快速路径，
    // 不然某些情况下缓存里是"同场另一台车机"，直接连过去就是把指令发错车。
    if (want.length() >= 17 && ca != want) ca = "";
    /* ★★★ v2.2.3（真机日志：解锁控制卡死、90 秒后被 hangTask 重启）：
       预热（cmd=0）不再对缓存地址盲连，先扫 1 秒确认车机 key server 真在广播。
       之前 v1.47 为了省 1 秒改成直连，但车机 key server 暂不广播时，一次
       `BLEClient::connect()` 会卡 36 秒；紧接着 keep 再补的预热又会卡死 90 秒，
       把真正的解锁计划饿死在队列里，同时还拖着手机/车机链路。
       现在预热扫不到就 1 秒快速失败并退出，交给 bleKeepTick 的 8/30/60/300s 退避重试。
       控制指令（cmd != 0）仍保留直连快速路径，保证解锁体感。 */
    if (cmd != 0 && ca.length() >= 17) {
      String d;
      BLEClient* c = connectAddr(ca, (esp_ble_addr_type_t)ct, d);
      if (c) {
        std::map<std::string, BLERemoteService*>* sm = c->getServices();
        BLERemoteCharacteristic* ww = pickChar(sm, true, g_cfg.writeUuid);
        if (ww) {
          cli = c;
          svcs = sm;
          w = ww;
          n = pickChar(sm, false, g_cfg.notifyUuid);
          lastAddrSet(ca);
          anyConn = true;
          fastOk = true;
          usedType = (esp_ble_addr_type_t)ct;
        } else {
          closeClient(c);
        }
      }
      logf("fast %s %s %lums", ca.c_str(), fastOk ? "ok" : "fail", (unsigned long)(millis() - tJob));
    }
  }

  // ── 2) 没有缓存地址 / 快速路径失败：扫广播找车机 ──
  if (!reused && !fastOk) {
    String addr[3];
    esp_ble_addr_type_t atyp[3];
    int nc = 0;

    g_foundCount = 0;
    BLEScan* scan = BLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&g_scanCb, true);
    /* ★ v1.45：占空比 80% -> 30%。
       扫描是这条链上最占射频的动作（窗口 80ms / 间隔 100ms），而它跑的时候，
       手机那条 HID 链路的连接事件只能挤在剩下的 20ms 里 —— 那几秒的 RSSI
       采样会明显变稀，正好赶上「人走到车边、最需要判准」的时刻。
       30% 仍然够：车机广播间隔 20~100ms，2 秒窗口里有效监听 600ms，
       足够抓到多次广播；只是「找到车」会慢半秒，换来采样不掉拍。 */
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(30);
    int scanSec = (cmd == 0) ? 1 : 2;   // 预热只扫一秒：扫不到就安静退出
    bcMark(BC_SRC_BLE, BCB_SCAN_START);
    scan->start(scanSec, false);
    logf("scan %ds found=%d", scanSec, g_foundCount);
    /* ★ 2026-12-13（用户：「这是扫不到了?」——扫到 9 台但目标 MAC 不在里面）：
       把扫到的设备逐台打出来（最多 8 台：地址 / 是否 BYD / 信号）。
       两种情况一眼可分：
         · 列表里没有"看着像车机"的 → 车机没通电/没在广播
         · 列表里有 BYD 设备但地址不同 → 车机用**随机地址**广播，
           按 MAC 永远匹配不上，得改成按服务 UUID/名字匹配 */
    {
      int lim = g_foundCount < 8 ? g_foundCount : 8;
      for (int k = 0; k < lim; k++) {
        logf("scan dev %s byd=%d rssi=%d", g_foundAddr[k], g_foundByd[k] ? 1 : 0, g_foundRssi[k]);
      }
    }
    bcSet(BC_SCANNED);
  bcMark(BC_SRC_BLE, BCB_SCAN_DONE);

    // 目标候选：MAC 命中就只认它（并补上同名的 BYD 设备做兜底），
    // 没配 / 没扫到就优先名字带 BYD 的，按信号从强到弱。
    int hit = -1;
    if (want.length() >= 17) {
      for (int k = 0; k < g_foundCount; k++)
        if (want.equals(g_foundAddr[k])) { hit = k; break; }
    }
    if (hit >= 0) {
      addr[nc] = want;
      atyp[nc] = (esp_ble_addr_type_t)g_foundType[hit];
      nc++;
    }
    /* ★★★ 2026-12-13（真机：指定了 C4:66，却每次都连到同场的另一台车机 4B:64，
       然后把缓存又写回 4B:64，DK 握手一直发给错误的那台车）：
       **配了车机地址就只认它**。扫不到就报 no-target 退出，
       绝不拿"信号最强的另一台 BYD 设备"顶替 —— 那等于把指令发错车。 */
    if (want.length() >= 17 && hit < 0) {
      g_detail = "no-target";
      logf("scan: target %s not found -> abort", want.c_str());
      return BLE_JOB_NO_DEVICE;
    }
    bool used[MAX_FOUND] = {false};
    for (int k = 0; k < g_foundCount; k++) used[k] = (k == hit);
    while (nc < 3) {
      int best = -999, bi = -1;
      for (int k = 0; k < g_foundCount; k++) {
        if (used[k]) continue;
        if (!g_foundByd[k]) continue;   // 广播带车机 service UUID 或名字带 BYD
        if (g_foundRssi[k] > best) { best = g_foundRssi[k]; bi = k; }
      }
      if (bi < 0) break;
      used[bi] = true;
      addr[nc] = String(g_foundAddr[bi]);
      atyp[nc] = (esp_ble_addr_type_t)g_foundType[bi];
      nc++;
    }
    bool macMiss = (want.length() >= 17 && hit < 0);
    if (macMiss && nc > 0) g_detail = "mac-miss";
    if (nc == 0) {
      if (want.length() >= 17) {
        // 配了车机 MAC 却一台车机广播都没扫到：不许乱连"信号最强的设备"
        g_detail = "no-target";
        return BLE_JOB_NO_DEVICE;
      }
      int best = -999, bi = -1;
      for (int k = 0; k < g_foundCount; k++)
        if (g_foundRssi[k] > best) { best = g_foundRssi[k]; bi = k; }
      if (bi >= 0) {
        addr[nc] = String(g_foundAddr[bi]);
        atyp[nc] = (esp_ble_addr_type_t)g_foundType[bi];
        nc++;
      }
    }
    if (nc == 0) return BLE_JOB_NO_DEVICE;

    /* v2.2.3：扫描这 1 秒里如果 ARRIVE 已经来了，预热别再连进去占着 BLE。 */
    if (cmd == 0 && g_controlPending) {
      g_detail = "plan-pending";
      return BLE_JOB_NO_DEVICE;
    }

    uint32_t tAll = millis();
    for (int ci = 0; ci < nc && !cli; ci++) {
      /* v2.2.5.12：真正发起连接前再查一次 —— ARRIVE 的控制挂起可能刚置位，
         预热绝不能在这个缝隙里去连车机（失败会卡 30 秒并带断手机链路）。 */
      if (cmd == 0 && g_controlPending) {
        g_detail = "plan-pending";
        return BLE_JOB_NO_DEVICE;
      }
      // 连错设备时单次可能要等 30 秒，总时长封顶，别让页面看起来像死了
      if (ci > 0 && millis() - tAll > 40000) { g_detail += " timeout"; break; }
      if (cmd == 0 && ci > 0) break;   // 预热只试第一台，不逐个重试
      String d;
      BLEClient* c;
      if (cmd == 0) {
        // 预热只试扫描到的地址类型，不换类型重试：失败就撤，别占着队列
        c = connectOne(addr[0], atyp[0]);
        if (!c) { g_detail = "warm-conn"; return BLE_JOB_CONNECT_FAIL; }
      } else {
        c = connectAddr(addr[ci], atyp[ci], d);
        if (!c) { if (g_detail.length()) g_detail += " "; g_detail += d; continue; }
      }
      anyConn = true;
      // ★ getServices() 每次调用都会清空并重建服务对象，所以一台设备只取一次，
      //   特征与 GATT 导出都从这一份里拿；取两次会让先拿到的指针变成野指针。
      std::map<std::string, BLERemoteService*>* sm = c->getServices();
      BLERemoteCharacteristic* ww = pickChar(sm, true, g_cfg.writeUuid);
      if (!ww) { if (g_detail.length()) g_detail += " "; g_detail += "no-write"; closeClient(c); continue; }
      cli = c;
      svcs = sm;
      w = ww;
      n = pickChar(sm, false, g_cfg.notifyUuid);
      lastAddrSet(addr[ci]);
      usedType = atyp[ci];
    }

    if (!cli) {
      if (g_detail.length() == 0) g_detail = "no-dev";
      return anyConn ? BLE_JOB_NO_CHAR : BLE_JOB_CONNECT_FAIL;
    }

    // 连上就记住地址与地址类型，下次跳过广播扫描
    cfgSetCachedAddr(g_lastAddr, (uint8_t)usedType);
    logf("conn %s %lums", g_lastAddr.c_str(), (unsigned long)(millis() - tJob));
    bcSet(BC_CONNECTED);
  bcMark(BC_SRC_BLE, BCB_CONN);

    dumpGatt(svcs);
  }

  // ★ 新建立的连接必须订阅 notify —— 车机的随机数、认证应答、控车回执全走 notify。
  //   v1.5 把这段放进了「扫描分支」，走缓存地址直连（fast）时没订阅，
  //   表现就是四个槽位全部 no-rand（车机其实回了，只是我们没在听）。
  //   复用的连接已经订阅过，重复注册会收到重复回调，所以只在 !reused 时做。
  if (!reused) {
    if (!n) {
      g_detail = "no-notify";
      closeClient(cli);      // 这条是新连的，得关；keep 里那条跟它无关
      return BLE_JOB_NO_CHAR;
    }
    n->registerForNotify(onNotify);
    vTaskDelay(pdMS_TO_TICKS(120));
    logf("notify %s %lums", g_lastAddr.c_str(), (unsigned long)(millis() - tJob));
    bcSet(BC_NOTIFY);
  bcMark(BC_SRC_BLE, BCB_NOTIFY);
  }

  // ══════════════════════════════════════════════════════════════
  // 老钥匙分流（TEA/DH）—— 与下方 DK 的 D6/D8 + AES-CMAC 完全独立。
  // 整段处理后提前返回，DK 路径一行不动，避免两套状态机互相污染。
  // ══════════════════════════════════════════════════════════════
  if (cfgLegacy()) {
    if (!cfgHasLegacyCred()) {
      keepDrop();
      /* ★★★ 2026-12-14（真机 2.1.4：一开机 20 秒必 panic，正好在 `legacy no-cred` 之后）：
         这里原来会 `closeClient(cli)`。车机同时以 **GATTS**（它连我们的 HID 键盘）和
         **GATTC**（我们连它做老钥匙握手）出现在同一个地址上；刚 notify 完就 close，
         controller 立刻 `Interrupt wdt timeout on CPU0` —— 和 2.0.8 那次 `kick unenc car`
         的 panic 同源（同一个地址两条链路时断开任意一条）。
         没有老钥匙凭据时这条链路本来也做不了任何事，**留着不花任何代价**
         （carKeep 还要用它保长连接），所以这里不再关它。 */
      g_detail = "legacy-no-cred";
      logf("legacy no-cred (link kept)");
      /* 不关这条链路（见上），但也不能让 `cli` 变成野指针：登记进 keep，
         下一条命令直接复用同一条 GATTC，避免每条命令新开一条连接把控制器占满
         （C3 上限 4 条，车机自己还要占 1 条 GATTS）。 */
      if (!reused) {
        g_kCli = cli; g_kW = w; g_kN = n; g_kAddr = g_lastAddr;
        g_kLast = millis();
        g_kSessOk = true;
      }
      return BLE_JOB_NO_KEY;
    }
    uint32_t tL = millis();
    // 8 秒内同一条连接：复用已认证的 TEA 会话密钥，跳过整轮握手。
    // 2.2.9：后台预认证任务（cmd=0）必须真正重握手，不能只把 g_kAuthMs 刷新成“假热”。
    if (!(reused && legacyHot(millis()) && cmd != 0)) {
      g_legacyKeyOk = false;
      if (!legacyAuthenticate(w, g_legacyKey, g_detail)) {
        keepDrop();
        if (!reused) closeClient(cli);
        return BLE_JOB_AUTH_FAIL;
      }
      cfgSetCachedAddr(g_lastAddr, (uint8_t)usedType);
      g_legacyKeyOk = true;
      g_kAuthMs = millis();
      logf("legacy auth %lums", (unsigned long)(millis() - tL));
    } else if (cmd != 0) {
      /* ★ 2.2.12：热会话复用跳过整轮握手，但也跳过了 LEGACY_WAKE_FRAME。
         真机日志（2026-12-19）：锁车后 4 秒按门把手，hot 复用的 0x05 在 63ms
         收到 0x24E5 res=1，但 0x407 一直不翻（车实际没解锁），疑似车身已休眠
         只剩蓝牙模块回执。复用热会话时补一枪唤醒帧再发控车帧。 */
      clearRx();
      writeFrame(w, LEGACY_WAKE_FRAME, 7);
      vTaskDelay(pdMS_TO_TICKS(250));
      clearRx();
      logAdd("legacy hot wake");
    }

    int res = -1;
    // 预热任务（cmd==0）：只把连接和 TEA 会话备好，不发车控帧
    if (cmd == 0) {
      g_kCli = cli; g_kW = w; g_kN = n; g_kAddr = g_lastAddr;
      g_kLast = millis(); g_kAuthMs = millis();
      g_detail = "legacy prewarm";
      logf("legacy prewarm %lums", (unsigned long)(millis() - tJob));
      return BLE_JOB_OK;
    }
    bool ok = legacyControl(cmd, w, g_legacyKey, &res);
    if (res >= 0) { g_ackRes = (uint8_t)res; g_ackCmd = cmd; g_ackMs = millis(); }
    g_detail = String(ok ? "legacy ok r" : "legacy ctrl r") + String(res);
    g_kCli = cli; g_kW = w; g_kN = n; g_kAddr = g_lastAddr;
    g_kLast = millis();
    logf("legacy done %lums %s", (unsigned long)(millis() - tJob), g_detail.c_str());
    if (ok) {
      g_kAuthMs = millis();
      return BLE_JOB_OK;
    }
    /* ★ 2.2.12：失败不再刷新 g_kAuthMs / 不再保持热会话。
       原来失败也把 g_kAuthMs 刷成当前时间，g_legacyKeyOk 仍为 true →
       每次微动解锁都继续复用同一条可能已僵死的会话，表现为「一直解不开，
       只有等 3 分钟热会话自然过期/重启才好」。失败后强制下一次重新握手。 */
    g_legacyKeyOk = false;
    logAdd("legacy ctrl fail -> reauth next");
    return (res < 0) ? BLE_JOB_NO_ACK : BLE_JOB_ACK_FAIL;
  }
  // ═══════════════════ 老钥匙分流结束 ═══════════════════

  uint8_t dkey[16];
  if (!cfgDkeyBytes(dkey)) {
    /* v1.42：没配钥匙时，新连上的这条也要关掉，否则它会一直挂着占射频
       （以前只 keepDrop 旧的，新连接直接漏了）。 */
    keepDrop();
    if (!reused) closeClient(cli);
    return BLE_JOB_NO_KEY;
  }

  BydSession s;
  int keyNo = g_cfg.keyNumber & 0xFF;
  bool authed = false;
  uint32_t tHs = millis();

  // 刚认证过（8 秒内、同一条连接）：直接拿旧会话发货，整轮握手都省掉。
  // 2.2.9：cmd=0 预认证要真握手，不能只刷新 g_kAuthMs。
  if (reused && dkHot(millis()) && cmd != 0) {
    s = g_kSess;
    authed = true;
    logf("session hot %lums", (unsigned long)(millis() - tJob));
  }

  if (!authed) {
    clearRx();
    uint8_t wk[7];
    bydBuildWake(wk);
    bcSet(BC_WAKE_SENT);
  bcMark(BC_SRC_BLE, BCB_WAKE);
    writeFrame(w, wk, 7);
    vTaskDelay(pdMS_TO_TICKS(160));
    clearRx();

    // keyNo 候选：先用手上的值，再 0/1/2/3 逐个试。
    // 车机上这把钥匙的槽位号和 App 里存的不一致时，车机会回 keyState=0 且随机数全 FF，
    // 死守一个槽位就会一直"认证失败"，原厂也是靠换槽位自愈的。
    int stored = g_cfg.keyNumber & 0xFF;
    int kn[5];
    int nk = 0;
    kn[nk++] = stored;
    for (int t = 0; t < 4; t++)
      if (t != stored) kn[nk++] = t;

    uint8_t pl[16];
    bool anyRandom = false;

    for (int ci = 0; ci < nk && !authed; ci++) {
      int k = kn[ci];

      uint8_t appRnd[8];
      for (int t = 0; t < 8; t++) appRnd[t] = (uint8_t)esp_random();
      uint8_t rf[20];
      bydBuildRandom(rf, appRnd, (uint8_t)k);

      clearRx();
      if (!w->canWrite() && !w->canWriteNoResponse()) { g_detail = "write-fail"; continue; }
      writeFrame(w, rf, 20);

      uint8_t carRnd[8], ks = 0xFF;
      bool got = false;
      bcSet(BC_WAIT_RAND);
  bcMark(BC_SRC_BLE, BCB_WAIT_RAND);
      uint32_t t0 = millis();
      uint32_t nextResend = 700;    // 原厂在没收到应答时也会把 AppRnd 再发一遍（最多两遍）
      while (millis() - t0 < 1800) {
        if (waitFrame(pl, 200)) {
          if (bydParse(pl, 16, carRnd, &authOk, &ks) == 1) { got = true; break; }
        }
        if (!got && nextResend <= 1400 && millis() - t0 >= nextResend) {
          writeFrame(w, rf, 20);
          nextResend += 700;
        }
      }
      if (!got) { g_detail = "no-rand k" + String(k); logf("no-rand k%d %lums", k, (unsigned long)(millis() - tHs)); continue; }
      anyRandom = true;
      bcSet(BC_RAND);
  bcMark(BC_SRC_BLE, BCB_RAND);
      logf("rand k%d ks=%d %lums", k, (int)ks, (unsigned long)(millis() - tHs));
      // 槽位不对：车机会立刻回 keyState=0，隔 200ms 再换下一个槽位（同一条连接复用）
      if (ks != 1) {
        g_detail = "ks=" + String((int)ks) + " k" + String(k);
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }

      BydSession ns;
      bydSessionClear(ns);
      bydMakeSession(ns, dkey, appRnd, carRnd);

      uint8_t af[20];
      bydBuildAuth(ns, af);
      clearRx();
      writeFrame(w, af, 20);

      uint8_t res = 0xFF;
      bool ok = false;
      t0 = millis();
      while (millis() - t0 < 3000) {
        if (waitFrame(pl, 320)) {
          if (bydParse(pl, 16, nullptr, &authOk, &ks) == 2) { ok = authOk; res = pl[2]; break; }
        }
      }
      if (!ok) {
        g_detail = "auth=" + String((int)res) + " k" + String(k);
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }

      s = ns;
      keyNo = k;
      authed = true;
      bcSet(BC_AUTH_OK);
  bcMark(BC_SRC_BLE, BCB_AUTH_OK);
      logf("auth ok k%d %lums", k, (unsigned long)(millis() - tHs));
    }

    if (!authed) {
      if (g_detail.length() == 0) g_detail = "auth-fail";
      keepDrop();
      if (!reused) closeClient(cli);   // v1.42：新连接没进 keep，必须自己关
      return anyRandom ? BLE_JOB_AUTH_FAIL : BLE_JOB_HANDSHAKE_FAIL;
    }
  }

  // ── 预热任务：只把连接和会话备好，不发控车帧，留着给下一条指令复用 ──
  if (cmd == 0) {
    g_kCli = cli;
    g_kW = w;
    g_kN = n;
    g_kAddr = g_lastAddr;
    g_kSess = s;
    g_kSessOk = true;
    g_kAuthMs = millis();
    g_kLast = millis();
    logf("prewarm ok %lums", (unsigned long)(millis() - tJob));
    return BLE_JOB_OK;
  }

  g_detail = "ok k" + String(keyNo);

  /* ════ v1.42：控车帧的「确认发送」═════════════════════════════════
     用户 2026-12-02：指令的发送必须要可靠。

     写特征用的是「无应答写」，底层把包塞进 controller 就返回 —— 丢没丢、
     车机收没收到，这一层根本不知道。旧代码写一次就开始等 600ms 回执，
     等不到只记一笔「没回执」，帧就这么没了：
       · 锁车链里「熄火 / 关窗」丢一帧，用户完全看不出来（车没熄火、窗没关）；
       · 解锁帧丢了会重试（那条有专门的重试），其它步骤没有。

     现在改成：一帧发出去 → 等 0x24 回执（回显必须对得上这条指令）→
     900ms 内没等到就重发同一帧，最多 3 次。控车帧全部幂等（锁/解锁/熄火/
     空调/关窗/闪灯），重发不会造成二次动作。
     回显对不上的 0x24 是**上一条**的晚到回执，丢掉继续等，不能算到这条头上。 */
  vTaskDelay(pdMS_TO_TICKS(60));
  bool acked = false;
  uint8_t ackRes = 0xFF, ackEcho = 0;
  uint8_t sends = 0;
  uint8_t pl2[16];
  for (sends = 1; sends <= 3 && !acked; sends++) {
    uint8_t cf[20];
    bydBuildCmd(s, cmd, cf);          // 每次重发都是新序号，不是原帧重放
    writeFrame(w, cf, 20);
    bcSet(BC_CMD_SENT);
    bcMark(BC_SRC_BLE, BCB_CMD_SENT);
    logf("cmd 0x%02X sent #%u %lums", cmd, (unsigned)sends,
         (unsigned long)(millis() - tJob));

    uint32_t t0 = millis();
    while (millis() - t0 < 900) {
      if (!waitFrame(pl2, 150)) continue;
      if (bydParse(pl2, 16, nullptr, &authOk, nullptr) != 3) continue;
      /* 0x24 布局（真机实证）：payload[0]=0x24 [1]=0xE5 [2]=指令回显 [3]=结果 */
      uint8_t echo = pl2[2];
      if (echo != 0 && echo != cmd) {
        logf("ack other echo=0x%02X (wait 0x%02X)", (unsigned)echo, (unsigned)cmd);
        continue;
      }
      acked = true;
      ackEcho = echo;
      ackRes = pl2[3];
      g_ackEcho = ackEcho;
      g_ackRes  = ackRes;
      g_ackCmd  = cmd;
      g_ackMs   = millis();
      bcSet(BC_ACK);
      bcMark(BC_SRC_BLE, BCB_ACK_GOT);
      logf("ack cmd=0x%02X echo=0x%02X res=%u", cmd,
           (unsigned)g_ackEcho, (unsigned)g_ackRes);
      break;
    }
    if (!acked) vTaskDelay(pdMS_TO_TICKS(120));
  }
  if (!acked) {
    /* 3 次都没回执。这条帧大概率没进车机 —— 把结果报成失败，
       让 planTick 按「这一步失败」再补一次（每条指令最多补一次）。
       注意：这里**不动** g_ack*，否则会把上一条的回执冒充成本条的。 */
    g_detail = "ok k" + String(keyNo) + " noack";
    logf("cmd 0x%02X no ack after %u sends", cmd, (unsigned)(sends - 1));
    if (reused) {
      /* 复用的会话连着却完全不回执 ⇒ 车机那边可能已经把会话作废了。
         丢掉会话，下一步会重新握手（同一根链路，不用重连）。 */
      g_kSessOk = false;
      logAdd("no ack on hot session -> reauth next");
    }
  } else {
    g_detail = "ok k" + String(keyNo);
  }

  // 不断链：留下给下一条指令复用（20 秒内再操作就是纯发帧）
  g_kCli = cli;
  g_kW = w;
  g_kN = n;
  g_kAddr = g_lastAddr;
  g_kSess = s;
  if (acked || !reused) g_kSessOk = true;   // 无回执的复用会话保持作废，等下一步重新握手
  g_kAuthMs = millis();
  g_kLast = millis();
  bcSet(BC_DONE);
  bcMark(BC_SRC_BLE, BCB_DONE);
  logf("done %lums ack=%d", (unsigned long)(millis() - tJob), acked ? 1 : 0);
  return acked ? (ackRes == 1 ? BLE_JOB_OK : BLE_JOB_ACK_FAIL) : BLE_JOB_NO_ACK;
}

static void drainAcks();      // 定义在下面
static void keepTick();       // 定义在下面

static void bleTask(void* arg) {
  BleJob job;
  for (;;) {
    /* ★ v1.46：OTA 独占。挂起时不扫描、不连车机，并且把已有连接放掉。
       这一条必须在取队列之前判 —— 否则 OTA 命令入队期间还会去连一次车机，
       正好撞在手机上刷固件的那几十秒里。 */
    if (g_suspend) {
      if (g_kCli) keepDrop();
      if (g_q) xQueueReset(g_q);
      g_busy = false;
      vTaskDelay(pdMS_TO_TICKS(200));
      bcLiveTick(1);
      continue;
    }
    /* ★ v1.33：不再永久阻塞 —— 每 0.5 秒醒一次跳心跳。
       空闲时心跳照跳（说明这条任务健康）；真堵在 BLE 调用里时心跳就停，
       主循环那条卡死看门狗据此判断「是蓝牙任务卡了」。 */
    if (xQueueReceive(g_q, &job, pdMS_TO_TICKS(500)) == pdTRUE) {
      g_busy = true;                 // v1.42：出队即在忙（等令牌也算），上层别当空闲
      /* v1.42：控车和网页扫描互斥（workTake）。拿不到令牌就等着 ——
         绝不允许两路同时动 controller，那正是「偶发连不上 / 偶发丢帧」。 */
      if (!workTake(12000)) {
        if (job.cmd != 0) {
          g_lastCmd = job.cmd;
          g_lastRes = BLE_JOB_TIMEOUT;
          g_lastMs = millis();
          g_lastId = job.id;
          pubSet(g_pubDetail, sizeof(g_pubDetail), "rf-busy");
          logAdd("job skipped: rf busy");
        }
        g_busy = false;
      } else {
        /* ★ v1.93：换车/换协议族的请求在这里落地（blejob 任务上下文，掉链合法）。
           必须在 doJob 之前 —— 否则这条任务会先复用旧车的热链路把帧发错车。 */
        if (g_keepKillPend) {
          g_keepKillPend = false;
          if (g_kCli) { logAdd("keep drop (car changed)"); keepDrop(); }
        }
        uint8_t cmd = job.cmd;
        uint8_t r = doJob(cmd);
        pubSet(g_pubDetail, sizeof(g_pubDetail), g_detail.c_str());   // v1.38
        if (cmd != 0) {              // cmd=0 是后台预热，别覆盖「最近一次指令」
          g_lastCmd = cmd;
          g_lastRes = r;
          g_lastMs = millis();
          g_lastId = job.id;   // 这一笔的真实编号，不是全局当前值
          Serial.printf("[BLE] job=%u cmd=0x%02X res=%u\n", (unsigned)job.id, cmd, r);
          logf("job cmd=0x%02X res=%u %s", cmd, r, g_detail.c_str());
        } else {
          /* v1.47：预热跑完要清排队标志，失败记冷却 —— 否则 WARM 每拍都会再排一条。 */
          g_warmPend = false;
          if (r != BLE_JOB_OK) {
            g_warmFailMs = millis();
            logf("car keep: prewarm fail res=%u %s", (unsigned)r, g_detail.c_str());
          } else {
            g_warmFailMs = 0;
          }
          g_detail = "";
        }
        g_busy = false;
        keepTick();
        workGive();
      }
    } else if (workTake(0)) {
      /* ★ v1.93：空闲拍也要消费一次 —— 换完车没人按门把手时，旧车那条热链路
         得尽快断掉（它占着一条 ACL，还会让 keepTick 一直续期）。 */
      if (g_keepKillPend) {
        g_keepKillPend = false;
        if (g_kCli) { logAdd("keep drop (car changed)"); keepDrop(); }
      }
      keepTick();       // 空闲拍：维护连接（断开检测、闲置回收、晚到回执）
      workGive();
    }
    bcLiveTick(1);   // v1.33：蓝牙任务心跳
  }
}

void bleBegin() {
  g_streamMux = xSemaphoreCreateMutex();
  g_pubMux = xSemaphoreCreateMutex();      // v1.42：快照锁（替代关中断）
  g_q = xQueueCreate(6, sizeof(BleJob));

  BLEDevice::init("CarKeyLink");
  /* ★ v1.19：64 → 517。配置特征现在要一次读出「判定状态 + 最近 10 条决策」，
     默认 MTU 23 一次只给 20 字节，读十次才能拼出一行。517 是 BLE 规范上限，
     手机端也 requestMtu(517)；谈不下来就退到手机给的值，不影响 HID。 */
  BLEDevice::setMTU(517);

  /* ★ v1.29：8192 → 16384。
     这条任务全程在做「BLE 客户端 + AES + 一堆 String 拼接」，8192 字节在
     Arduino 的 BLE 客户端里偏紧：一次服务发现会临时压不少栈，再叠一层
     logf 的 80 字节格式化和 String 临时对象，很容易踩到栈顶。
     栈溢出在 ESP32 上的表现就是 PANIC（boot reason=4），而且现场看不出原因。
     加 8KB 换「不再因为这个崩」，代价只是常驻内存多 8KB。 */
  xTaskCreatePinnedToCore(bleTask, "blejob", 16384, nullptr, 1, nullptr, 0);
  Serial.println("[BLE] ready");
}

/* ── 车机状态帧：v1.41 起一律不解析 ────────────────────────────────
   2026-12-02 用户口径：「取消订阅通道 不做车况判定」。
   车机连上之后会 1~2Hz 推 0x23/0x26/0x27/0x28/0x32/0x36 这些状态帧，
   以前用 0x23 的门位/刹车位做「拉门上电」「刹车上电」「锁车完成确认」。
   现在这些功能全部删掉，状态帧到手直接丢，连日志也不打 ——
   留着解析只会多一条误判来源，也白占蓝牙任务的栈和堆。 */

// 空闲时把流里剩下的帧读掉，专抓「发完之后才到」的控车回执。
// 车机的 0x24 有时比我们等的 600ms 更晚，不抓就会误判成「没回执」，
// 结果是明明锁上了还补发一次（幂等，但白烧一次射频）。
static void drainAcks() {
  uint8_t pl[16];
  int guard = 0;
  bool authOk = false;
  while (guard++ < 8 && extractFrame(pl)) {
    if (bydParse(pl, 16, nullptr, &authOk, nullptr) == 3) {
      /* v1.27：同上面的偏移 —— payload[2]=回显、payload[3]=结果。
         以前这里写死 g_lastCmd 当归属，晚到的 0x16 回执会被算到 0x05 头上。 */
      g_ackEcho = pl[2];
      g_ackRes  = pl[3];
      g_ackCmd  = g_ackEcho ? g_ackEcho : g_lastCmd;
      g_ackMs   = millis();
      logf("ack(late) echo=0x%02X res=%u", (unsigned)g_ackEcho, (unsigned)g_ackRes);
    }
    // v1.41：状态帧不再解析（拉门/刹车上电、车况确认都已删除），直接丢。
  }
}

/* ★ v1.42：连接的维护（断开检测 / 闲置回收 / 晚到回执）只在 blejob 里做，
   而且必须持有 work 令牌 —— 它和 doJob、网页扫描三者互斥，谁也不会
   在别人手里把 g_kCli delete 掉。主循环不再碰这个指针。 */
static void keepTick() {
  if (!g_kCli) { g_kLinked = false; return; }
  bool up = g_kCli->isConnected();
  g_kLinked = up;
  if (!up) {
    logAdd("keep gone -> drop");
    keepDrop();
    return;
  }
  drainAcks();
  if (millis() - g_kLast > keepIdleMs()) {
    /* ★ v1.62：手机还连着就**不回收**车机链路。
       1203 日志证明：断开这条 GATTC 会连带把手机那条 GATTS 一起断掉
       （215.7 两条同毫秒 gone），手机一掉 5 秒就判 LEAVE 锁车，重连又解锁。
       人在车边时车机链路本来就要用，多养它一会儿不费电（空闲间隔已压到 1500ms）；
       人走了手机自然会掉，那时再回收没有任何副作用。
       ★ 2026-12-14（用户：长连接要一直连）：carKeep=1 时**永远不因空闲回收** ——
       长连接的语义就是「人不在也连着」，手机一到就能直接发帧。
       掉线由本函数开头那条（`keep gone -> drop`）负责清掉，再由 bleKeepTick 补新的；
       只有 carKeep=0 才按老规矩「有人续期、没人就关」。 */
    if (cfgCarKeep() || hidConnected()) {
      g_kLast = millis();          // 长连接 / 有人在 → 续期
    } else {
      logAdd("keep idle close");
      keepDrop();
    }
  }
}

/* ★ v1.46：暂停/恢复车机链路（OTA 独占用）。置位后 bleTask 断连并清队列，
   主循环不再读流；复位后下一拍自动恢复扫描/连接。 */
void bleSuspend(bool on) {
  g_suspend = on;
  logf("ble suspend=%d", on ? 1 : 0);
}

void bleLoop() {
  /* ★ v1.46：OTA 独占期间整条车机链路停摆（blectl 先 bleSuspend(true)）。
     不断开的话，车机那条 central 链路会和手机 OTA 抢时隙，分片必丢。 */
  if (g_suspend) return;
  /* v1.42：主循环只负责「把晚到的 0x24 回执读进记录」。
     连接的生命周期全交给 blejob 的 keepTick（见上面那段）。
     以前这里直接 g_kCli->isConnected()，而 blejob 可能同一时刻刚 delete 它 ——
     和 v1.38 修的悬空 peerDevice 是同一类问题，只是没堵这条路径。

     ★ 但**正在跑的任务、或队列里还有任务**时绝对不能读流：
       取帧是「取出即消费」，主循环把这一帧读走，doJob 的等待循环就再也看不到了
       —— 于是「明明回了回执」被判成无回执，重发三次、再被上层补发一次。
       这就是「同一件事做了两遍」的来路。 */
  if (g_busy) return;
  if (g_q && uxQueueMessagesWaiting(g_q) > 0) return;
  drainAcks();
}

/* ★ v1.47：预热回来了，但触发条件换了。
   v1.45 删掉它是因为「WiFi 一连上就预热」往往发生在人刚停好车、判定最敏感的
   那几秒，扫广播 1~2 秒把手机链路的采样挤没了。现在两个前提都变了：
     ① WiFi 已经整块删除，射频只剩 BLE，挤占问题不存在；
     ② 触发点改成「人走进预警外圈（-78）」——那一拍之前已经攒够样本，
        而之后到门口还有 2~4 秒，正好拿来做连接+服务发现+握手。
   仍然只排一条：g_warmPend 由 blejob 跑完清掉；失败后 15 秒冷却。 */
/* v1.56：预热已删除（判定不再有「外圈预警」这一拍）。
   ARRIVE 之后直接连车机，代价是每次多 1.2~1.5 秒建链 + 认证。 */
/* ────────────────────────────────────────────────────────────────────
 * 车机长连接保活（v1.63）
 *   上电预热一次；之后只要链路掉了且队列空闲，就再排一条预处理任务
 *   （cmd=0 = 只建链 + 认证，不发控车帧），间隔 8 秒。
 *   这样门把手触发时多半已经连着，直接发帧（~0.4s）。
 * ──────────────────────────────────────────────────────────────────── */
static uint32_t g_keepNext = 0;
static uint32_t g_keepGap = 8000;    /* v1.82：当前重连间隔 */
static uint16_t g_keepFails = 0;     /* v1.82：连续失败次数 */

void bleKeepTick() {
  if (!cfgCarKeep()) return;

  /* ★★★ 2026-12-14：手机链路**刚回来**的那一拍要把退避清零 —— 这是「无感解锁」
     的最后一段：车机睡着时链路早掉光了，人一走近往往还卡在 300 秒退避里，
     等它自己到点就晚了。边沿检测（不是「现在有没有手机」）保证只触发一次，
     不会变成每拍都去砸车机。

     ★ 2026-12-14（审查）：这段必须在**所有提前 return 之前**。放在后面时，
     `g_busy`/队列非空/OTA 挂起 的那几拍会直接跳过边沿更新 —— 而这几拍正好是
     「解锁 job 刚入队」的时候，于是「人已经到车边」的那次边沿就丢了，
     退避没清零、预热没补上。现在边沿记进 pending，等有空再消费。 */
  static bool g_ownerSeen = false;
  static bool g_ownerBackPend = false;
  bool ownerNow = hidConnected();
  if (ownerNow && !g_ownerSeen) g_ownerBackPend = true;
  g_ownerSeen = ownerNow;

  if (g_suspend) return;
  if (g_busy) return;
  if (g_q == nullptr) return;
  if (uxQueueMessagesWaiting(g_q) > 0) return;

  /* ★★★ v1.82（台面 20~35 秒必卡死的现场）：车机不在跟前时，这里每 8 秒
     就排一个预热任务去扫+连+认证，全是失败。ESP32-C3 的蓝牙控制器在这种
     反复失败的连接下会把自己转死（btController 占满 CPU），而主循环正等着
     它的信号量 —— 20 秒后被 WDT 打死。真机上车机不在跟前（停远处/睡着）
     同样会这样。
     现在：连续失败就退避 8s → 30s → 60s → 300s，一旦连上立刻复位。 */
  if (bleLinked()) {
    g_keepFails = 0;
    g_keepGap = 8000;
    g_keepNext = 0;                 /* v2.2.8.1：已连上就清调度时刻，掉线后立刻补 */

    /* ★ 2.2.9：长连接还在时，后台提前刷新 TEA/DK 会话。
       1) 手机 HID 刚回来（ownerBack 边沿）且距上次认证 >= 2 分钟：立刻排一条
          cmd=0 预认证，把 ~0.74s 握手藏在用户走近车门的 2~3 秒里。
       2) 手机一直连着且车机长连接在线：只在 hidConnected() 为真时每 ~2 分钟
          低频刷新一次；手机不在场完全不刷，避免停车时无谓唤醒车机。 */
    bool preauthed = false;
    bool hasCred = cfgHasKey() || cfgHasLegacyCred();
    bool stale = (uint32_t)(millis() - g_kAuthMs) >= PREAUTH_AFTER_MS;
    if (g_ownerBackPend) {
      g_ownerBackPend = false;
      if (stale && hasCred && hidConnected() && !hidPairWindowActive() && !g_controlPending) {
        uint32_t id = 0;
        if (bleSubmit(0, &id)) {
          preauthed = true;
          logf("preauth ownerBack age=%lus job=%u",
               (unsigned)((millis() - g_kAuthMs) / 1000UL), (unsigned)id);
        }
      }
    }
    if (!preauthed && stale && hasCred && hidConnected() &&
        !hidPairWindowActive() && !g_controlPending) {
      uint32_t id = 0;
      if (bleSubmit(0, &id)) {
        logf("preauth keep age=%lus job=%u",
             (unsigned)((millis() - g_kAuthMs) / 1000UL), (unsigned)id);
      }
    }
    return;
  }

  /* v2.2.8.1（长连接真正生效）：
     carKeep=1 的语义就是「车机链路常连」，保活重连不再要求手机 HID 在线；
     手机不在时链路掉了也要按退避补回来，手机回来时 ownerBackPend 仍会把退避清零。
     配对窗口开着时依然不预热（优先保证手机配对）。 */
  if (hidPairWindowActive()) return;

  /* ★★★ v2.2.3：解锁/锁车动作链已经排上队，后台预热让路。
     真机现场：ARRIVE 计划在等 BLE job，keep 却抢先把下一条预热排进去，
     队列/执行权全被预热占住，计划永远轮不到；预热再卡死就只剩 90 秒重启。
     这里不补新预热，计划跑完后下一拍再按原有退避策略恢复。 */
  if (g_controlPending) return;
  /* v2.2.5.12：动作链排队时预热让路。
     v2.2.8.1：去掉 proxPresent() 拦截 —— 人已经在车边但车机链路掉了时，
     旧代码会一直 return，长连接从此补不回来；动作链真在排队时上面的
     g_controlPending 已经让路了，不会抢解锁。 */

  /* ★★★ 2026-12-14（用户：「长连接开关打开后，就要和车机一直连着 ——
     手机链路一到就能解锁，链路不在不发解锁指令，但要保持与车机的长连接」）：
     这里**不按「有没有手机在场」决定要不要保活**。carKeep=1 的语义就是常连：
     开机预热一次，掉线就按下面的退避（8/30/60/300s）一直补，直到连上为止。
     「手机不在就不解锁」不归这里管：解锁只看 prox 判定，而 prox 只认
     「已加密 + 可信」的手机链路（hidConnected）；车机链路再热也解不了锁，
     云端控车走官方云服务，也不经过这里。 */
  if (g_ownerBackPend) {
    g_ownerBackPend = false;
    g_keepFails = 0;
    g_keepGap = 8000;
    /* v2.2.5.12：手机刚回来时先等 3 秒 —— ARRIVE 稳定判定约 2 秒后就会触发，
       让解锁动作链先排上队并占 BLE；提前预热会在 ARRIVE 前一脚去连车机，
       连不上就卡 30 秒把解锁饿死（2.2.5.11 日志 49426.3 就是这样）。
       3 秒后若没有动作链（g_controlPending 在上面早退）再补预热。 */
    g_keepNext = millis() + 3000;
    logAdd("owner back -> keep in 3s");
  }

  /* ★ 2026-12-14（审查）：`g_keepNext==0` = 立刻可以跑。不能直接和 int32 比较 ——
     开机满 2^31 ms（≈24.86 天）后 `(int32_t)(millis() - 0)` 是负数，会永远 return，
     而 ownerBack 又不断把它清 0 → 长连接保活永久停摆。 */
  if (g_keepNext != 0 && (int32_t)(millis() - g_keepNext) < 0) return;

  /* 上一轮排了任务但到现在还没连上 = 失败一次 */
  if (g_keepGap != 8000 || g_keepFails > 0) {
    g_keepFails++;
  } else if (g_keepNext != 0) {
    g_keepFails = 1;
  }
  if (g_keepFails <= 2) {
    g_keepGap = 8000;
  } else if (g_keepFails <= 4) {
    g_keepGap = 30000;
  } else if (g_keepFails <= 8) {
    g_keepGap = 60000;
  } else {
    g_keepGap = 300000;
  }
  g_keepNext = millis() + g_keepGap;
  uint32_t id = 0;
  if (bleSubmit(0, &id)) {
    logf("car keep: rearm %us job=%u fails=%u", (unsigned)(g_keepGap / 1000),
         (unsigned)id, (unsigned)g_keepFails);
  }
}

void bleReleaseLink() {
  if (g_suspend) return;
  /* ★ 车机长连接模式：不发完就断，保持链路与会话。
     否则每条指令都要重新扫/建链/认证（1.2s + 0.8s）。 */
  if (cfgCarKeep()) return;
  if (g_busy) return;                              // 正在发帧，别抢
  if (g_q && uxQueueMessagesWaiting(g_q) > 0) return;
  if (!workTake(0)) return;                        // 拿不到令牌就不动
  keepDrop();
  workGive();
}

// 预热：预警触发后后台把 BLE 连接和会话备好，
// 人走到门边时直接发帧（0.4s），而不是从头连 + 握手（1.5s）。
bool bleSubmit(uint8_t cmd, uint32_t* jobIdOut) {
  /* ★★★ 2026-12-14（真机 2.1.5：清空 NVS 后仍会「连上→no-cred」往复，然后 WDT 重启）：
     **没有任何钥匙材料时，根本不要去连车机。**
     空 NVS 下这条 GATTC 链路什么都做不了（握手一进门就 legacy no-cred），
     而「连上 → 立刻放弃 → 断开 → keep 重排 → 重连」这个往复正是 controller
     把自己转死的触发条件（2.1.4 / 2.0.8 的两次 Interrupt WDT 都发生在这条路径上）。
     等用户扫码 / 写入设备把 dkey 或老钥匙凭据写回来，这里自然恢复。 */
  if (!cfgHasKey() && !cfgHasLegacyCred()) {
    static uint32_t s_logMs = 0;
    if (s_logMs == 0 || (uint32_t)(millis() - s_logMs) > 60000UL) {
      s_logMs = millis();
      logAdd("no cred -> skip car link");
    }
    return false;
  }
  // 不再因为 g_busy 直接拒绝：预热/上一条指令还在跑时，把这条排进队列，
  // 否则用户点在预热窗口里点解锁会直接看到「提交失败」。
  if (!g_q) return false;
  g_jobSeq++;
  if (jobIdOut) *jobIdOut = g_jobSeq;
  BleJob j = {cmd, g_jobSeq};
  bool ok = xQueueSend(g_q, &j, 0) == pdTRUE;
  /* ★ 入队成功就挂上「0x407 回读确认」：不论这条指令来自
       走近解锁 / 离开锁车 / 门把手 / A:unlock，都会在 5 秒内
       用门锁状态帧核对车到底动没动（见 can.cpp 的 lockCommit）。 */
  /* 只有真正的控车帧才挂确认。预热任务（cmd=0）什么都不发，
     挂上必然 5 秒后误报 LOCK confirm timeout。 */
  if (ok && (cmd == BYD_CMD_UNLOCK || cmd == BYD_CMD_LOCK)) {
    canArmConfirm(cmd == BYD_CMD_LOCK);
  }
  return ok;
}

void blePrearm() {
  /* ★ v2.2.5.2：配对窗口开着时不预热车机 —— 窗口期间要优先让手机完成配对，
     车机 GATTC 扫描/连接会占住控制器，且车机同地址双链路 + 手机 SMP 容易把
     C3 蓝牙控制器卡死。 */
  if (hidPairWindowActive()) return;
  /* v2.2.5.12：动作链已排队/在场时绝不预热（避免预热去连车机卡 30 秒饿死解锁）。 */
  if (g_controlPending) return;
  if (proxPresent()) return;
  /* 已经有任务在跑/排队就不重复排（预热本身要 0.7s，排一串只会互相拖） */
  if (!g_q) return;
  if (uxQueueMessagesWaiting(g_q) > 0) return;
  if (g_busy) return;
  if (!cfgCarKeep()) return;
  uint32_t id = 0;
  bleSubmit(0, &id);
}

String bleScanDevices(uint32_t ms) {
  /* v1.42：扫描也要令牌。以前只查 g_busy，而 g_busy 的「查-置」不是原子的：
     网页刚查完、blejob 正好出队置位，两路就同时在动 controller
     —— 扫描把连接踢了、控车帧发到一半，谁也说不清。 */
  if (!workTake(300)) return "[]";
  keepDrop();          // 扫描和保持中的连接会抢 controller，先放掉
  g_busy = true;
  g_foundCount = 0;

  BLEScan* scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&g_scanCb, true);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(80);
  scan->start(ms / 1000, false);

  String j = "[";
  for (int i = 0; i < g_foundCount; i++) {
    if (i) j += ",";
    j += "{\"addr\":\"" + String(g_foundAddr[i]) + "\",\"rssi\":" + String(g_foundRssi[i]) +
         ",\"name\":\"" + String(g_foundName[i]) + "\"}";
  }
  j += "]";
  g_busy = false;
  workGive();          // v1.42：令牌一定要还，否则控车任务会被卡住
  return j;
}

/* ★ 2.2.5.16（用户：开机 30 秒扫一遍 RSSI 打到日志）：
   只做诊断，不改控车流程；逐台打印地址/名字/RSSI/是否 BYD 广播。
   与网页扫描共用同一把 work 令牌和扫描回调，避免和 blejob 同时动 controller。 */
void bleRssiScanLog(uint32_t ms) {
  if (!workTake(300)) {
    logAdd("RSSI scan busy -> skip");
    return;
  }
  /* v2.2.8.1：carKeep=1 时开机 RSSI 扫描不再主动断开车机长连接
     （旧代码无条件 keepDrop()，等于开机 30 秒固定把长连接和手机链路拆一次）。 */
  if (!cfgCarKeep()) keepDrop();
  g_busy = true;
  g_foundCount = 0;

  BLEScan* scan = BLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&g_scanCb, true);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(80);
  logf("RSSI scan start %ums", (unsigned)ms);
  scan->start(ms / 1000, false);
  logf("RSSI scan done found=%d", g_foundCount);
  for (int i = 0; i < g_foundCount; i++) {
    logf("RSSI dev %s rssi=%d type=%u byd=%d name=\"%s\"",
         g_foundAddr[i], (int)g_foundRssi[i], (unsigned)g_foundType[i],
         g_foundByd[i] ? 1 : 0, g_foundName[i]);
  }

  g_busy = false;
  workGive();
}

bool bleBusy() { return g_busy; }
bool bleIdle() { return !g_busy && (g_q == nullptr || uxQueueMessagesWaiting(g_q) == 0); }

bool bleLinked() { return g_kLinked; }
uint32_t bleLastJobId() { return g_lastId; }
uint8_t bleLastCmd() { return g_lastCmd; }
uint8_t bleLastResult() { return g_lastRes; }
uint32_t bleLastMs() { return g_lastMs; }
uint8_t bleLastAckRes() { return g_ackRes; }
uint8_t bleLastAckCmd() { return g_ackCmd; }
uint8_t bleLastAckEcho() { return g_ackEcho; }
uint32_t bleLastAckMs() { return g_ackMs; }
/* v1.38：以下都是「读快照」，不再把 blejob 正在改写的 String 直接交出去 */
String bleGattDump() {
  char t[768];
  pubGet(t, sizeof(t), g_pubGatt);
  return String(t);
}
String bleLastAddr() {
  char t[20];
  pubGet(t, sizeof(t), g_pubAddr);
  return String(t);
}
void bleLastAddrInto(char* out, size_t cap) {
  if (!out || cap == 0) return;
  pubGet(out, cap, g_pubAddr);
}
String bleLastDetail() {
  char t[64];
  pubGet(t, sizeof(t), g_pubDetail);
  return String(t);
}

String bleStatusJson() {
  String j = "{";
  j += "\"busy\":" + String(g_busy ? "true" : "false") + ",";
  j += "\"lastCmd\":" + String(g_lastCmd) + ",";
  j += "\"lastRes\":" + String(g_lastRes) + ",";
  j += "\"lastMs\":" + String(g_lastMs) + ",";
  j += "\"lastAgo\":" + String(g_lastMs ? (millis() - g_lastMs) / 1000 : 0) + ",";
  {
    char a20[20], d64[64], r128[128];
    pubGet(a20, sizeof(a20), g_pubAddr);
    pubGet(d64, sizeof(d64), g_pubDetail);
    pubGet(r128, sizeof(r128), g_pubRx);
    j += "\"addr\":\"" + String(a20) + "\",";
    j += "\"detail\":\"" + String(d64) + "\",";
    j += "\"rx\":\"" + String(r128) + "\",";
  }
  j += "\"drop\":" + String((unsigned)g_rxDropCnt) + ",";
  /* hasKey 的语义是「本机有没有可用的钥匙材料」。老钥匙车没有 dkey，
     有蓝牙密码 + 手机号就够 —— 这里统一成同一口径，免得界面把老钥匙车
     误报成「未配钥匙」。 */
  j += "\"keep\":" + String(cfgCarKeep() ? "true" : "false") + ",";
  j += "\"hasKey\":" + String((cfgLegacy() ? cfgHasLegacyCred() : cfgHasKey()) ? "true" : "false");
  j += "}";
  return j;
}
