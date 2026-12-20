#pragma once
#include <Arduino.h>
#include <Preferences.h>

#define MAX_WL 4

struct AppConfig {
  uint16_t ver;
  char apSsid[33];
  char apPass[65];

  uint8_t wlCount;
  uint8_t wl[MAX_WL][6];

  char dkeyHex[33];       // 32 hex chars = 16 bytes
  uint16_t keyNumber;
  char carMac[18];        // AA:BB:CC:DD:EE:FF
  char writeUuid[37];     // 可写特征 UUID（留空自动选）
  char notifyUuid[37];    // 通知特征 UUID（留空自动选）

  uint16_t leaveSec;      // 离开确认窗（秒，0~20）
  /* v1.56：rssiNear / rssiFar 已废弃，但**字段保留**。
     AppConfig 是整块二进制存 NVS 的，删掉这两个字节 sizeof 就变，
     cfgBegin 的 n == sizeof(AppConfig) 不成立 ⇒ 全量恢复默认 ⇒ dkey/车机 MAC
     全丢。这里只占位，代码里任何地方都不再读写。 */
  int8_t rssiNear;
  int8_t rssiFar;
  bool unlockEn;
  bool lockEn;
  bool keepConn;          // 操作后保持连接
  uint16_t keepSec;       // 保持连接秒数
};

extern AppConfig g_cfg;
extern SemaphoreHandle_t g_cfgMux;

void cfgBegin();
void cfgSave();
void cfgReset();

String cfgToJson();

bool cfgHasKey();
bool cfgDkeyBytes(uint8_t out[16]);
bool cfgWlHas(const uint8_t mac[6]);
void cfgWlAdd(const uint8_t mac[6]);
void cfgWlClear();
String cfgWlToText();

/* ══════════════════════════════════════════════════════════════════════
 * 已授权手机名单（v1.94）—— 带备注名，App 钥匙页「已授权手机」卡读写
 * ──────────────────────────────────────────────────────────────────────
 * ★ 容量为什么不加进 AppConfig（原来的 g_cfg.wl[4]）：
 *   AppConfig 是**整块二进制**存 NVS 的（key = "cfg"），sizeof 一变，
 *   cfgBegin() 的 `getBytesLength("cfg") == sizeof(AppConfig)` 就不成立
 *   ⇒ setDefault() ⇒ **用户的 dkey / 车机 MAC / 行为参数全被清空**。
 *   为了多存一台手机付这个代价完全不值。
 *   所以名单改存独立 Preferences 键，容量由 PHONE_MAX 决定：
 *     ph0..ph4 = MAC（17 字符，大写带冒号）
 *     nm0..nm4 = 备注名（UTF-8，最多 8 个字符）
 *   以后要加到 6 台，只改 PHONE_MAX 这一个常量就行，不动 NVS 里的老配置。
 *   旧的 g_cfg.wl[4] 字段保留占位（sizeof 不变），读写全部转到这份名单上。
 *
 * ⚠ 容量 ≠ 同时在线台数：在场判定只认 HID_MAX_PEER（3）条链路，
 *   第 4/5 台手机能连上但没有跟踪槽位，要等前一台断开才能成为"在场"。
 * ══════════════════════════════════════════════════════════════════════ */
#define PHONE_MAX 5

int  cfgPhoneCount();
String cfgPhoneMac(int i);                 // i 越界 → ""
String cfgPhoneName(int i);                // i 越界 → ""
int  cfgPhoneFind(const char* mac);        // -1 = 不在名单
int  cfgPhoneAdd(const char* mac);         // 已存在 → 返回原槽位；名单满 → -1
bool cfgPhoneRemove(const char* mac);      // 删除后后面的槽位前移（保持紧凑）
bool cfgPhoneRename(const char* mac, const char* name);   // name 空 = 清掉备注

// 手机蓝牙自动回连（HID 通道）开关，默认开
bool cfgHidEn();

/* ★ v2.2.5：不再提供“未加密踢链”/“严格配对踢链”开关。
   未加密链路只监听、不控制、不主动断开；配对只在用户手动清除时才删除。
   控制权限由 hidConnected()（enc && trusted）与 bctlOnWrite 的加密闸负责。 */

// 车机长连接：上电即连、断线自重连（独立 key，默认开）
bool cfgCarKeep();
void cfgSetCarKeep(bool on);
void cfgSetHidEn(bool on);

/* ★ v1.97：OTA 提速开关（默认**关**）。
   为什么默认关：2026-12-13 真机两次 OTA 失败都发生在"提速代码在跑"的那一版附近，
   在没排除嫌疑之前，可靠性优先 —— 默认走 1.94 那条已知能成的路径。
   打开后 B: 时请求 15~30ms 连接间隔（每帧 500 字节 ⇒ 理论 16~33 KB/s）。 */
bool cfgOtaFast();
void cfgSetOtaFast(bool on);

// 上次成功连上的车机地址/地址类型（单独存，不动 AppConfig 结构，避免旧配置被重置）
String cfgCachedAddr();
uint8_t cfgCachedType();
void cfgSetCachedAddr(const String& addr, uint8_t type);
/* ★ v1.93：清掉缓存的车机地址。App「清除车辆信息」要的 —— 只写 carMac 空值
   不清这个，ble_key 的快速路径还会拿旧车地址直连（看起来像"清不掉"）。
   cfgSetCachedAddr() 对 <17 位的值直接 return，所以清空必须走这个函数。 */
void cfgClearCachedAddr();

// 唯一可信的手机地址（HID）。空 = 任何连上的设备都算；一旦设了就只认这一台。
// 车机、家人手机都可能把 CarKeyLink 当键盘绑走，不认地址就会「关了自己蓝牙
// 车还在自己开锁」，或者断开后仍被别的设备顶着「在场」。
String cfgTrustAddr();
void cfgSetTrustAddr(const String& addr);
void cfgClearTrustAddr();

// 我的手机的绑定密钥（LTK）。空 = 还没钉住，第一次认证成功后自动写入。
String cfgTrustKey();
void cfgSetTrustKey(const uint8_t* k);
void cfgClearTrustKey();

// v2.2.5.5：可信配对实例白名单（只存 MAC + 密钥指纹，不碰 bond/手机名单）。
// 只有在配对窗口里完成的配对才写入；窗口外配对/旧绑定不在名单里 → 不可信。
// 回连时优先按密钥指纹匹配（RPA 变化不影响），密钥不可用时按 MAC 兜底。
bool cfgPairTrustedMatch(const String& mac, bool keyOk, const String& fp);
void cfgPairTrustedAdd(const String& mac, const String& fp);
void cfgPairTrustedRemoveByMac(const String& mac);
void cfgPairTrustedClear();

// v2.2.14：窗口外新配对隔离名单（不删 bond、不断链，只让该绑定保持不可信）。
// 条目格式与 pairT 相同：MAC|密钥指纹；只有在窗口/授权地址下重新配对或用户明确
// “设为我的手机”、删除配对/恢复出厂时才解除。
bool cfgPairQuarantined(const String& mac, bool keyOk, const String& fp);
void cfgPairQuarantineAdd(const String& mac, const String& fp);
void cfgPairQuarantineRemove(const String& mac, const String& fp);
void cfgPairQuarantineClear();
int cfgPairQuarantineCount();

// ══════════════════════════════════════════════════════════════════════
// 锁车动作链（2026-11-30）
//
// ★ 全部走**独立 Preferences key**，一个字都不加进 AppConfig。
//   上面 cfgCachedAddr 那段注释里的坑同样适用：AppConfig 一旦变长，
//   cfgBegin() 的 `n == sizeof(AppConfig)` 就不成立 ⇒ 整套 setDefault()
//   ⇒ 用户已经配好的 dkey / 车机 MAC / 白名单全部清空。这个代价不能付。
//
// 这些参数以前存在手机 App 里，由 App 自己发蓝牙帧执行；现在车锁由本机执行，
// 所以必须搬到这里 —— 手机不在、App 没启动，照样按这套动作锁车。
// ══════════════════════════════════════════════════════════════════════

// bit0 锁车(0x07) / bit1 熄火(0x09) / bit2 关空调(0x08) / bit3 关车窗(0x0C)
// 默认 0x01：只有锁车。多出来的动作必须是用户主动勾的，不能替人做主。
uint8_t cfgLockActs();
void cfgSetLockActs(uint8_t v);

// 0 = 先锁车再熄火（默认）；1 = 先熄火再锁车。关车窗恒为最后一步。
uint8_t cfgLockOrder();
void cfgSetLockOrder(uint8_t v);

// 相邻两步之间的间隔（ms）。实测：锁车后 40ms 发熄火 → 车端 0x41 失败；
// 隔 2 秒 → 成功。所以下限压到 500ms 也没意义，默认 2000。
uint16_t cfgStepGapMs();
void cfgSetStepGapMs(uint16_t v);

// 锁车复核：整条链跑完 N 秒后再补发一次锁车帧（幂等）。0 = 不复核。
// ⚠ 只能「补发锁车」，不能「查车况」—— 查车况要 0x3D 帧，那是原车 BLE 钥匙
//   通道才有的，本机这条通道拿不到。
uint16_t cfgLockRecheckSec();
void cfgSetLockRecheckSec(uint16_t v);

// 解锁后自动上电
bool cfgUnlockStart();
void cfgSetUnlockStart(bool v);
uint16_t cfgUnlockStartMs();      // 解锁到上电的延时
void cfgSetUnlockStartMs(uint16_t v);

// 上电指令：0 = 0x02 启动上电（默认）；1 = 0x03 开空调
uint8_t cfgStartCmd();
void cfgSetStartCmd(uint8_t v);

// 走近解锁前先闪一下灯（0x16），再立刻发解锁（0x05）。
// 用途：车在暗处/地库，解锁前先闪灯能看清车在哪，也顺手确认「这次是这台车」。
// 走独立 Preferences key，同样不动 AppConfig 结构。默认关。
bool cfgUnlockFlash();
void cfgSetUnlockFlash(bool v);

// ── 信号平滑度（EMA 系数）—— v1.56 起废弃 ────────────────────────────
// 判定不再读任何信号值，这个系数没有任何消费者。保留函数只为不让旧版
// App 的配置包解析失败；写入后不再影响判定。
uint16_t cfgEmaAlphaX100();          // 内部按 x100 整数存，避免 float 进 Preferences
void cfgSetEmaAlphaX100(uint16_t v);

// ── v1.56：连接态判定参数 ────────────────────────────────────────────
// 解锁稳定时间：链路连续在线多少秒才认为「人到了」。太短会被刚回连就
// 断开的抖动骗；太长则进车门时多等。默认 2 秒，范围 0~10。
uint16_t cfgUnlockStabSec();
void cfgSetUnlockStabSec(uint16_t v);

// 离开时间：链路断开持续多少秒才锁车。0~20，默认 15。0 = 断开即锁。
uint16_t cfgLeaveSec();
void cfgSetLeaveSec(uint16_t v);

// ── 蓝牙发射功率（2026-12-01）─────────────────────────────────────────
//
// 0..7 对应 ESP32 的 8 档：-12/-9/-6/-3/0/+3/+6/+9 dBm。
// 默认 7（+9dBm，最远）。这一档同时作用于手机链路、车机链路、广播和扫描 ——
// 它就是唯一的「距离旋钮」：调低 = 射频围栏缩小 = 更早断链。

uint8_t cfgTxPower();
void cfgSetTxPower(uint8_t v);

// ★ v1.41：拉门自动上电 / 踩刹车上电 已删除（连同上电指令的共用说明）。
// 这两个功能要靠车机状态帧判断，现在状态帧不解析了。

// ── 车型标志：老钥匙（keyFamily=legacy）──────────────────────────────
//
// 老钥匙车与 DK 车共用同一张车控码表，差别只在「启动/熄火」两条：
//   · 启动 = 开空调 0x03（老钥匙不认 0x02 上电）
//   · 熄火 = 关空调 0x08（老钥匙不认 0x09）
//   · 关车窗 0x0C 两边通用
// 认证路线也完全不同：走 TEA/DH（见 legacy_crypto.h），不是 dkey + AES。
// 由 App 同步过来，固件按同一口径分流。默认 false（DK 车）。
bool cfgLegacy();
void cfgSetLegacy(bool v);

// ── 老钥匙凭据（key_mode=legacy 时的 TEA/DH 认证用）──────────────
// 老钥匙车云端不下发 dkey，只给「蓝牙密码 + 授权手机号」。这两项走独立
// Preferences key，不进 AppConfig 二进制结构（进了会让老配置 size 不符被清空）。
//   · legacyPwd  ：shared_bt_password，14 字节 = 28 位 hex
//   · legacyPhone：蓝牙授权手机号 11 位（uid11）
String cfgLegacyPwd();
void cfgSetLegacyPwd(const String& v);
String cfgLegacyPhone();
void cfgSetLegacyPhone(const String& v);
/** 老钥匙认证所需的凭据是否齐备（密码 28 hex + 手机号 11 位）。 */
bool cfgHasLegacyCred();
