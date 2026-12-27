#pragma once
#include <Arduino.h>

// 手机自动回连通道：ESP32 以 BLE HID 键盘身份广播。
// 手机把它当成输入设备记住之后，靠近就由系统自己连回来 —— 不用 App 在前台，
// 也不用手机去连热点。固件只把「连着 / 断开」当近场证据，从不发送任何按键。

void hidBegin();   // 必须在 bleBegin() 之后调用（共用同一个 BLEDevice）
void hidLoop();

bool hidConnected();
bool hidOn();
void hidSetOn(bool on);

// 蓝牙发射功率档位 0..7 → -12/-9/-6/-3/0/+3/+6/+9 dBm。
// 同时作用于连接、广播、扫描三个用途（只设一个会让设备「藏起来」）。
void hidSetTxPower(uint8_t lvl);

int hidPeerCount();          // 当前连着几台（只算可信手机）
bool hidAdvOn();             // 广播是不是真的在跑（功耗透视要看它）
int hidLinkCount();          // 当前建立了几条链路（不管加没加密）
int hidEncCount();           // 其中已完成加密的条数
/* v1.56：判定只依赖这两个 —— 链路在不在、连续在线多久。 */
uint32_t hidLinkUpMs();
String hidPeer();
String hidBestPeer();        // 最近连上的可信设备地址，日志用
int hidLinks();
uint32_t hidDiscAgoMs();
String hidStatusJson();
// 键盘 input report 当前 8 字节（hex）。全 00 = 设备侧没按任何键。
String hidKeysHex();

// 唯一可信手机：车机/家人手机绑定 CarKeyLink 后也会自动回连，
// 不认地址就会「关了自己蓝牙，车还在自己开锁」。空 = 不限制。
String hidTrust();
String hidSetTrustHere();    // 把当前连着的设备记为我的手机；返回 ""=成功，否则为原因码
void hidClearTrust();

/* ══════════════════════════════════════════════════════════════════════
 * ★ v1.94：已授权手机名单（App 钥匙页「已授权手机」卡）
 * ──────────────────────────────────────────────────────────────────────
 * 名单本身存在 cfg.cpp（独立 Preferences 键，容量 PHONE_MAX=5，带备注名），
 * 这里负责把「名单 + 当前链路状态」拼成**每行一个扁平 JSON** ——
 * App 侧只解析标量，不做嵌套数组（鸿蒙那套 JSON 取值是扁平的）：
 *   {"mac":"AA:..","nm":"老婆","on":1,"tr":1,"ltk":1,"my":0,"age":123}
 *   on = 链路在；tr = 可信；ltk = 用已有绑定密钥加密；my = 我的手机；age = 在线秒
 * ══════════════════════════════════════════════════════════════════════ */
String hidClientsJson();

/** 单台解绑：删这条 bond + 断开该链路 + 若它是「我的手机」连信任一起清 + 移出名单。
    返回 false = MAC 不合法。删除最后一台时顺手开 3 分钟配对窗口，方便马上重配。
    ★ keepConn：发起这条命令的那条链路 id。删的就是自己时**不能立刻断** ——
      断开会把还没读走的响应一起丢掉，App 只会看到"删除失败"（其实已经删了）。 */
bool hidUnpairOne(const char* mac, uint16_t keepConn);

void hidRestartAdv();
/* ★ v1.60：手机链路有控制命令时调一次 —— 连接间隔切到 30ms，
   20 秒没命令自动回 1500ms。只能在主循环（非蓝牙回调）里调。 */
void hidLinkTouch();

/* ★ v1.95：OTA 期间请求 15~30ms 连接间隔（只在 OTA 开头调一次）。
   内部起一条一次性任务做同步栈调用 —— 卡住也只泄漏那条任务，不碰主循环。 */
void hidReqFastIntervalOnce();

/* ★ v1.96：上一次连接间隔请求的结果（esp_err_t；-1 = 还没请求过）。
   给 Q:status 的 itvRc 用 —— 没串口也能判断"提速没生效"是手机拒绝还是没发出去。 */
int hidItvLastRc();
/* ★ 2026-12-13：DLE（251 字节 PDU）与 2M PHY 的请求结果，同样上 Q:status。 */
int hidDleLastRc();
int hidPhyLastRc();
void hidKick();          // 断开当前手机（重新配对时用）
int hidClearBonds();     // 清除配对记录，下次需要重新配对
int hidBonds();
void hidOpenPairWindow(uint32_t ms);
void hidClosePairWindow();
uint32_t hidPairWindowLeftMs();

/* ★ v1.49：控制通道鉴权。写回调里按 conn_id 查这条链路的状态。
   hidConnEncrypted = 链路已完成 SMP 加密（拿得出绑定密钥，或正处在配对窗口）；
   hidConnTrusted   = 这一轮的加密用的是绑定表里已有的 LTK（陌生新配对为 false）。
   两个函数都不做堆分配、不加锁，可以在 btc_task 里安全调用。 */
bool hidConnEncrypted(uint16_t connId);
bool hidConnTrusted(uint16_t connId);
void hidMarkRecovery(uint16_t connId);    // 2.2.15：未加密恢复链路，停止催加密
void hidClearRecovery(uint16_t connId);   // 2.2.15：收到需要加密的控制命令，恢复正常催加密
uint16_t hidPeerMtu(uint16_t connId);     // v2.2.5.6：这条连接协商后的 MTU（未协商=23）
bool hidPairWindowActive();
bool hidTrustSet();                      // 是否已指定「我的手机」（缓存值）
void hidNudgeEncrypt(uint16_t connId);   // 控制通道被敲门 → 立刻发起加密

/* ★ v1.46：OTA 独占 —— 只保留可信手机这一条链路，停止广播、踢掉其余连接。
   刷固件期间不允许车机/陌生设备占用射频。 */
void hidOtaExclusive(bool on);
/* ★ v1.69：OTA 发起方的那条连接必须保留。
   真机：App 的 GATT 链路既没加密、也不在「我的手机」名单（设备没指定过），
   独占模式 2 秒内就把它踢了 —— 表现是 B: 刚 READY、第一片就写不进去
   （ERR:write@0:disconnected），而且再也连不回来。 */
void hidOtaKeep(uint16_t connId);
uint16_t hidOtaKeepConn();

/* v1.78：上一次卡死时正在调用的同步蓝牙 API 名（空串 = 没有）。
   panic 重启后开机打印一次，用来定位「主循环卡在哪个栈调用」。 */
const char* hidLastBtCall();
