#include "cfg.h"
#include "can.h"             // v1.73：上电开关存在 can.cpp 的 Preferences 里
#include "legacy_crypto.h"   // lf_norm_mobile：老钥匙手机号归一化

AppConfig g_cfg;
SemaphoreHandle_t g_cfgMux = nullptr;

static Preferences prefs;

static void setDefault() {
  memset(&g_cfg, 0, sizeof(g_cfg));
  g_cfg.ver = 1;
  /* v1.46：apSsid/apPass 已废弃（WiFi 整块删除），但**字段必须留着**：
     AppConfig 是整块二进制存进 NVS 的，sizeof 一变，cfgBegin 的
     n == sizeof(AppConfig) 就不成立 ⇒ 全部恢复默认 ⇒ 用户的 dkey / 车机 MAC
     / 阈值全部清空。留两个空数组只是几十字节 RAM，代价远小于丢配置。 */
  g_cfg.apSsid[0] = 0;
  g_cfg.apPass[0] = 0;
  g_cfg.wlCount = 0;
  g_cfg.dkeyHex[0] = 0;
  g_cfg.keyNumber = 1;
  g_cfg.carMac[0] = 0;
  strcpy(g_cfg.writeUuid, "42590002-4155-544F-E0A9-E50E24DCCA9E");
  strcpy(g_cfg.notifyUuid, "42590003-4155-544F-E0A9-E50E24DCCA9E");
  g_cfg.leaveSec = 15;
  /* v1.56：两个 RSSI 门限字段已废弃（判定不再读信号），置 0 占位。
     字段不能删 —— 见 cfg.h 的说明：sizeof 一变就丢 dkey / 车机 MAC。 */
  g_cfg.rssiNear = 0;
  g_cfg.rssiFar = 0;
  g_cfg.unlockEn = true;
  g_cfg.lockEn = true;
  /* v1.56：车机链路改为「操作时连、操作完断」，不再有保活窗口。 */
  g_cfg.keepConn = false;
  g_cfg.keepSec = 0;
}

void cfgBegin() {
  if (!g_cfgMux) g_cfgMux = xSemaphoreCreateMutex();
  prefs.begin("carkey", false);
  size_t n = prefs.getBytesLength("cfg");
  if (n == sizeof(AppConfig)) {
    prefs.getBytes("cfg", &g_cfg, sizeof(AppConfig));
    if (g_cfg.ver != 1) setDefault();
  } else {
    setDefault();
    cfgSave();
  }
  /* v1.56：离开窗收到 0~20；老配置里的 5/15/120 都按这个范围归一。 */
  if (g_cfg.leaveSec > 20) g_cfg.leaveSec = 20;
  Serial.printf("[CFG] phones=%d key=%s leave=%us stab=%us txp=%u\n",
                cfgPhoneCount(),
                g_cfg.dkeyHex[0] ? "set" : "empty", (unsigned)g_cfg.leaveSec,
                (unsigned)cfgUnlockStabSec(), (unsigned)cfgTxPower());
}

void cfgSave() {
  if (g_cfgMux) xSemaphoreTake(g_cfgMux, portMAX_DELAY);
  prefs.putBytes("cfg", &g_cfg, sizeof(AppConfig));
  if (g_cfgMux) xSemaphoreGive(g_cfgMux);
}

void cfgReset() {
  setDefault();
  cfgSave();
}

bool cfgHasKey() {
  return strlen(g_cfg.dkeyHex) == 32;
}

static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool cfgDkeyBytes(uint8_t out[16]) {
  if (strlen(g_cfg.dkeyHex) != 32) return false;
  for (int i = 0; i < 16; i++) {
    int h = hexVal(g_cfg.dkeyHex[i * 2]);
    int l = hexVal(g_cfg.dkeyHex[i * 2 + 1]);
    if (h < 0 || l < 0) return false;
    out[i] = (uint8_t)((h << 4) | l);
  }
  return true;
}

/* ══════════════════════════════════════════════════════════════════════
 * 已授权手机名单（v1.94）—— 独立 Preferences 键，不碰 AppConfig
 *   见 cfg.h 顶部那段：把容量塞进 AppConfig 会让 sizeof 变化，
 *   老设备升级后 dkey / 车机 MAC / 参数会被 setDefault() 整套清掉。
 * ══════════════════════════════════════════════════════════════════════ */

/** 键名：ph0 / nm0 … */
static String phKey(const char* pfx, int i) { return String(pfx) + String(i); }

/** 把任意写法的 MAC 归一成 "AA:BB:CC:DD:EE:FF"（大写带冒号） */
static bool macNorm(const char* in, char out[18]) {
  if (!in) return false;
  unsigned m[6] = {0, 0, 0, 0, 0, 0};
  if (sscanf(in, "%2x:%2x:%2x:%2x:%2x:%2x",
             &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) return false;
  snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
           m[0], m[1], m[2], m[3], m[4], m[5]);
  return true;
}

/** 按**字符**截断 UTF-8（不是字节）—— 否则备注里会出现半个汉字，JSON 直接坏掉 */
static String utf8CutChars(const String& in, int maxChars) {
  int chars = 0;
  for (size_t i = 0; i < in.length(); i++) {
    unsigned char c = (unsigned char)in[i];
    if ((c & 0xC0) != 0x80) {          // 首字节 = 一个新字符的开始
      if (chars >= maxChars) return in.substring(0, i);
      chars++;
    }
  }
  return in;
}

int cfgPhoneCount() {
  int n = 0;
  for (int i = 0; i < PHONE_MAX; i++) {
    if (prefs.getString(phKey("ph", i).c_str(), "").length() < 17) break;   // 名单是紧凑的
    n++;
  }
  return n;
}

String cfgPhoneMac(int i) {
  if (i < 0 || i >= PHONE_MAX) return String("");
  return prefs.getString(phKey("ph", i).c_str(), "");
}

String cfgPhoneName(int i) {
  if (i < 0 || i >= PHONE_MAX) return String("");
  return prefs.getString(phKey("nm", i).c_str(), "");
}

int cfgPhoneFind(const char* mac) {
  char norm[18];
  if (!macNorm(mac, norm)) return -1;
  for (int i = 0; i < PHONE_MAX; i++) {
    String v = prefs.getString(phKey("ph", i).c_str(), "");
    if (v.length() < 17) break;
    if (strcasecmp(v.c_str(), norm) == 0) return i;
  }
  return -1;
}

int cfgPhoneAdd(const char* mac) {
  char norm[18];
  if (!macNorm(mac, norm)) return -1;
  int ex = cfgPhoneFind(norm);
  if (ex >= 0) return ex;                 // 已在名单里：不重复写 NVS
  int n = cfgPhoneCount();
  if (n >= PHONE_MAX) return -1;          // 满 = 拒绝，不悄悄顶掉别人的备注
  prefs.putString(phKey("ph", n).c_str(), norm);
  return n;
}

bool cfgPhoneRemove(const char* mac) {
  int idx = cfgPhoneFind(mac);
  if (idx < 0) return false;
  int n = cfgPhoneCount();
  for (int i = idx; i < n - 1; i++) {     // 后面的槽位前移（备注一起搬）
    prefs.putString(phKey("ph", i).c_str(), prefs.getString(phKey("ph", i + 1).c_str(), ""));
    prefs.putString(phKey("nm", i).c_str(), prefs.getString(phKey("nm", i + 1).c_str(), ""));
  }
  prefs.remove(phKey("ph", n - 1).c_str());
  prefs.remove(phKey("nm", n - 1).c_str());
  return true;
}

bool cfgPhoneRename(const char* mac, const char* name) {
  int idx = cfgPhoneFind(mac);
  if (idx < 0) return false;
  String s(name ? name : "");
  s.trim();
  s = utf8CutChars(s, 8);                 // 最多 8 个字符（汉字/字母都算一个）
  prefs.putString(phKey("nm", idx).c_str(), s);
  return true;
}

bool cfgWlHas(const uint8_t mac[6]) {
  char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return cfgPhoneFind(b) >= 0;
}

/* v1.94：W:add 也写进同一份名单（旧 g_cfg.wl 字段只保留占位）。 */
void cfgWlAdd(const uint8_t mac[6]) {
  char b[18];
  snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  cfgPhoneAdd(b);
}

void cfgWlClear() {
  for (int i = 0; i < PHONE_MAX; i++) {
    prefs.remove(phKey("ph", i).c_str());
    prefs.remove(phKey("nm", i).c_str());
  }
}

String cfgWlToText() {
  String s;
  for (int i = 0; i < cfgPhoneCount(); i++) {
    if (s.length()) s += ",";
    s += cfgPhoneMac(i);
  }
  return s;
}

static String jesc(const char* s) {
  String o;
  for (const char* p = s; *p; p++) {
    char c = *p;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((unsigned char)c < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
    else o += c;
  }
  return o;
}

String cfgToJson() {
  String j = "{";
  /* v1.46：ssid/pass 恒为空串 —— WiFi 已删除。保留这两个键只是为了不让
     旧版 App 的 JSON 解析因为缺字段而报错。 */
  j += "\"ssid\":\"\",";
  j += "\"pass\":\"\",";
  j += "\"wl\":\"" + cfgWlToText() + "\",";
  /* ★ v1.49：dkey 是这台钥匙的根密钥，拿到明文就能在任意设备上克隆一把 ——
     不再回明文，只回「有没有」。写配置时 dkey 仍由 App 的扫码授权流程带全，
     不依赖这条读接口。 */
  j += "\"dkey\":\"" + String(g_cfg.dkeyHex[0] ? "set" : "") + "\",";
  j += "\"keyNumber\":" + String(g_cfg.keyNumber) + ",";
  j += "\"carMac\":\"" + jesc(g_cfg.carMac) + "\",";
  /* ★ v1.93：缓存的车机地址（快速重连用）。App 侧「清除车辆信息」后靠这一项
     确认真的清掉了 —— 它和 carMac 是两处不同的状态，只有一个空不算干净。 */
  j += "\"carAddr\":\"" + jesc(cfgCachedAddr().c_str()) + "\",";
  j += "\"writeUuid\":\"" + jesc(g_cfg.writeUuid) + "\",";
  j += "\"notifyUuid\":\"" + jesc(g_cfg.notifyUuid) + "\",";
  j += "\"leaveSec\":" + String(g_cfg.leaveSec) + ",";
  j += "\"ustab\":" + String(cfgUnlockStabSec()) + ",";
  j += "\"unlockEn\":" + String(g_cfg.unlockEn ? "true" : "false") + ",";
  j += "\"lockEn\":" + String(g_cfg.lockEn ? "true" : "false") + ",";
  j += "\"keepConn\":" + String(g_cfg.keepConn ? "true" : "false") + ",";
  j += "\"keepSec\":" + String(g_cfg.keepSec) + ",";
  /* ★ 动作链（独立 key，不属于 AppConfig 结构）—— App 的一键配置要能读到
     当前值，否则每次打开都显示成默认值，用户以为没保存。 */
  j += "\"lockActs\":" + String(cfgLockActs()) + ",";
  j += "\"lockOrder\":" + String(cfgLockOrder()) + ",";
  j += "\"stepGapMs\":" + String(cfgStepGapMs()) + ",";
  j += "\"lockRecheckSec\":" + String(cfgLockRecheckSec()) + ",";
  j += "\"unlockStart\":" + String(cfgUnlockStart() ? "true" : "false") + ",";
  j += "\"unlockStartMs\":" + String(cfgUnlockStartMs()) + ",";
  j += "\"startCmd\":" + String(cfgStartCmd()) + ",";
  j += "\"unlockFlash\":" + String(cfgUnlockFlash() ? "true" : "false") + ",";
  /* v1.22：发射功率 —— 独立 key。v1.56 起它是唯一的「距离旋钮」。 */
  j += "\"txp\":" + String((int)cfgTxPower()) + ",";
  j += "\"carKeep\":" + String(cfgCarKeep() ? "true" : "false") + ",";
  /* ★ v1.97：OTA 提速开关（App 固件升级卡里的那个开关回读用） */
  j += "\"otaFast\":" + String(cfgOtaFast() ? "true" : "false") + ",";
  j += "\"legacy\":" + String(cfgLegacy() ? "true" : "false") + ",";
  /* 老钥匙凭据是否齐备：App 据此提示「缺蓝牙密码/手机号」，别让用户看一个
     「连上了不动」的哑状态。只报有无，不回显密码本身。 */
  j += "\"legacyCred\":" + String(cfgHasLegacyCred() ? "true" : "false") + ",";
  j += "\"legacyPhoneTail\":\"";
  String ph = cfgLegacyPhone();
  if (ph.length() >= 4) j += ph.substring(ph.length() - 4);
  j += "\",";
  /* v1.73：解锁后自动上电（存在 can.cpp 自己的 Preferences 里，
     不动 AppConfig 结构 —— 动了结构整块 NVS 会判尺寸不符 → 凭据全丢）。 */
  j += "\"doorPwr\":" + String(canDoorPwr() ? "true" : "false") + ",";
  j += "\"brakePwr\":" + String(canBrakePwr() ? "true" : "false") + ",";
  j += "\"brakePct\":" + String((unsigned)canBrakePct()) + ",";
  j += "\"pwrCmd\":" + String((unsigned)canPwrCmd()) + ",";
  j += "\"lockOff\":" + String(canLockOff() ? "true" : "false") + ",";
  j += "\"doorPreEn\":" + String(canDoorPreEn() ? "true" : "false") + ",";
  j += "\"doorPreOff\":" + String(canDoorPreOff() ? "true" : "false");
  j += "}";
  return j;
}

// ── 手机蓝牙自动回连（HID）开关，单独一个 key，不动 AppConfig 结构 ──
/* ── 车机长连接（v1.63，独立 Preferences key）────────────────────────
   目的：上电就连着车机并保持，控车时复用 TEA 会话 ——
   门把手触发到解锁不用再等 1.2s 建链 + 0.8s 认证。
   断开由车机侧或链路超时决定；固件这边只在掉了以后自动重连。 */
bool cfgCarKeep() { return prefs.getBool("ccan", true); }
void cfgSetCarKeep(bool v) {
  if (prefs.getBool("ccan", true) != v) prefs.putBool("ccan", v);
}

bool cfgHidEn() {
  return prefs.getBool("hiden", true);
}

void cfgSetHidEn(bool on) {
  if (prefs.getBool("hiden", true) != on) prefs.putBool("hiden", on);
}

/* ★ v1.97：OTA 提速开关（默认关，见 cfg.h 的说明） */
bool cfgOtaFast() { return prefs.getBool("otafast", false); }
void cfgSetOtaFast(bool on) {
  if (prefs.getBool("otafast", false) != on) prefs.putBool("otafast", on);
}

// ── 车机地址缓存（快速重连用）────────────────────────────────
// 单独用两个 key，不动 AppConfig 的二进制结构：
// 结构一变，老设备上的 dkey/白名单就会因为 size 不符被整套重置。
String cfgCachedAddr() {
  return prefs.getString("caddr", "");
}

uint8_t cfgCachedType() {
  return prefs.getUChar("ctype", 0);
}

void cfgSetCachedAddr(const String& addr, uint8_t type) {
  if (addr.length() < 17) return;
  if (prefs.getString("caddr") != addr) prefs.putString("caddr", addr);
  if (prefs.getUChar("ctype", 255) != type) prefs.putUChar("ctype", type);
}

/* ★ v1.93：清空缓存的车机地址（换车 / App「清除车辆信息」）。
   两个 key 一起删，别留半个 ctype —— 下次快速路径读到空地址自然跳过。 */
void cfgClearCachedAddr() {
  prefs.remove("caddr");
  prefs.remove("ctype");
}

// ── 唯一可信手机地址（HID）──────────────────────────────────
String cfgTrustAddr() {
  return prefs.getString("trust", "");
}

void cfgSetTrustAddr(const String& addr) {
  if (addr.length() < 17) return;
  if (prefs.getString("trust") != addr) prefs.putString("trust", addr);
}

void cfgClearTrustAddr() {
  prefs.remove("trust");
}

// ── 我的手机的绑定密钥（LTK，16 字节按十六进制存）──────────────
// 只认地址不够：知道 MAC 的人可以冒充这个地址重新配对，把密钥换成他自己的。
// 把第一次认证的 LTK 钉住，之后不一致就说明发生过重配对。
String cfgTrustKey() {
  return prefs.getString("trustk", "");
}

void cfgSetTrustKey(const uint8_t* k) {
  if (!k) return;
  char h[33];
  for (int i = 0; i < 16; i++) sprintf(h + i * 2, "%02x", k[i]);
  h[32] = 0;
  if (prefs.getString("trustk") != String(h)) prefs.putString("trustk", h);
}

void cfgClearTrustKey() {
  prefs.remove("trustk");
}

// ── v2.2.5.5 可信配对实例白名单 ──────────────────────────────
// 一个 NVS key（pairT），分号分隔；每条 = MAC|密钥指纹。
// 只有配对窗口内完成的新配对才写入；窗口外配对不写。
// 回连时优先按指纹匹配（手机随机地址变化也不影响），密钥不可用时按 MAC 兜底。
static bool pairTEntryMatch(const String& entry, const String& mac, bool keyOk, const String& fp) {
  int bar = entry.indexOf('|');
  String emac = (bar < 0) ? entry : entry.substring(0, bar);
  String efp = (bar < 0) ? String("") : entry.substring(bar + 1);
  if (keyOk && efp.length() > 0) return efp.equalsIgnoreCase(fp);
  /* 配对时没拿到 key 或这次没上报 key，只能用 MAC 兜底。 */
  return emac.equalsIgnoreCase(mac);
}

bool cfgPairTrustedMatch(const String& mac, bool keyOk, const String& fp) {
  if (mac.length() < 17) return false;
  String s = prefs.getString("pairT", "");
  int start = 0;
  while (start < (int)s.length()) {
    int semi = s.indexOf(';', start);
    String one = (semi < 0) ? s.substring(start) : s.substring(start, semi);
    if (one.length() > 0 && pairTEntryMatch(one, mac, keyOk, fp)) return true;
    if (semi < 0) break;
    start = semi + 1;
  }
  return false;
}

void cfgPairTrustedAdd(const String& mac, const String& fp) {
  if (mac.length() < 17) return;
  cfgPairTrustedRemoveByMac(mac);
  String s = prefs.getString("pairT", "");
  if (s.length() > 0) s += ";";
  s += mac;
  s += "|";
  s += fp;
  /* 最多保留 16 条配对实例；超过丢最老的，避免 NVS 值无限增长。 */
  int count = 0;
  for (int i = 0; i < (int)s.length(); i++) if (s.charAt(i) == ';') count++;
  count++;
  while (count > 16) {
    int semi = s.indexOf(';');
    if (semi < 0) break;
    s = s.substring(semi + 1);
    count--;
  }
  prefs.putString("pairT", s);
}

void cfgPairTrustedRemoveByMac(const String& mac) {
  if (mac.length() < 17) return;
  String s = prefs.getString("pairT", "");
  String out = "";
  int start = 0;
  while (start < (int)s.length()) {
    int semi = s.indexOf(';', start);
    String one = (semi < 0) ? s.substring(start) : s.substring(start, semi);
    int bar = one.indexOf('|');
    String emac = (bar < 0) ? one : one.substring(0, bar);
    if (one.length() > 0 && !emac.equalsIgnoreCase(mac)) {
      if (out.length() > 0) out += ";";
      out += one;
    }
    if (semi < 0) break;
    start = semi + 1;
  }
  if (out.length() > 0) prefs.putString("pairT", out);
  else prefs.remove("pairT");
}

void cfgPairTrustedClear() {
  prefs.remove("pairT");
}

// ── v2.2.14 窗口外新配对隔离名单（pairQ）───────────────────────
// 窗口外出现陌生新配对时不再删 bond / 断链，改为在 NVS 记一条隔离记录：
// MAC|LTK 指纹。以后回连哪怕 LTK 匹配（ltkOk=1），只要命中隔离记录也不可信；
// 不能靠 RPA 换地址绕过——只要隔离名单非空，当前地址又不在手机名单/trust 里，
// 也不允许按 byBond 自动信任。只有窗口内重配、授权地址重配、用户主动信任、
// 删除配对或恢复出厂才清除对应记录/整个名单。
static bool pairQEntryMatch(const String& entry, const String& mac, bool keyOk, const String& fp) {
  int bar = entry.indexOf('|');
  String emac = (bar < 0) ? entry : entry.substring(0, bar);
  String efp = (bar < 0) ? String("") : entry.substring(bar + 1);
  if (keyOk && efp.length() > 0) return efp.equalsIgnoreCase(fp);
  return emac.equalsIgnoreCase(mac);
}

bool cfgPairQuarantined(const String& mac, bool keyOk, const String& fp) {
  if (mac.length() < 17) return false;
  String s = prefs.getString("pairQ", "");
  int start = 0;
  while (start < (int)s.length()) {
    int semi = s.indexOf(';', start);
    String one = (semi < 0) ? s.substring(start) : s.substring(start, semi);
    if (one.length() > 0 && pairQEntryMatch(one, mac, keyOk, fp)) return true;
    if (semi < 0) break;
    start = semi + 1;
  }
  return false;
}

int cfgPairQuarantineCount() {
  String s = prefs.getString("pairQ", "");
  int count = 0;
  int start = 0;
  while (start < (int)s.length()) {
    int semi = s.indexOf(';', start);
    String one = (semi < 0) ? s.substring(start) : s.substring(start, semi);
    if (one.length() >= 17) count++;
    if (semi < 0) break;
    start = semi + 1;
  }
  return count;
}

void cfgPairQuarantineAdd(const String& mac, const String& fp) {
  if (mac.length() < 17) return;
  cfgPairQuarantineRemove(mac, fp);
  String s = prefs.getString("pairQ", "");
  if (s.length() > 0) s += ";";
  s += mac;
  s += "|";
  s += fp;
  int count = 0;
  for (int i = 0; i < (int)s.length(); i++) if (s.charAt(i) == ';') count++;
  count++;
  while (count > 16) {
    int semi = s.indexOf(';');
    if (semi < 0) break;
    s = s.substring(semi + 1);
    count--;
  }
  prefs.putString("pairQ", s);
}

void cfgPairQuarantineRemove(const String& mac, const String& fp) {
  String s = prefs.getString("pairQ", "");
  if (s.length() == 0) return;
  String out = "";
  int start = 0;
  while (start < (int)s.length()) {
    int semi = s.indexOf(';', start);
    String one = (semi < 0) ? s.substring(start) : s.substring(start, semi);
    int bar = one.indexOf('|');
    String emac = (bar < 0) ? one : one.substring(0, bar);
    String efp = (bar < 0) ? String("") : one.substring(bar + 1);
    bool hit = one.length() > 0 && mac.length() >= 17 && emac.equalsIgnoreCase(mac);
    if (!hit && fp.length() > 0 && efp.length() > 0) hit = efp.equalsIgnoreCase(fp);
    if (one.length() > 0 && !hit) {
      if (out.length() > 0) out += ";";
      out += one;
    }
    if (semi < 0) break;
    start = semi + 1;
  }
  if (out.length() > 0) prefs.putString("pairQ", out);
  else prefs.remove("pairQ");
}

void cfgPairQuarantineClear() {
  prefs.remove("pairQ");
}

// ── 锁车动作链 ────────────────────────────────────────────────
// 读的时候带默认值 + 钳位：万一有人在网页上填了 999999，别让主循环
// 卡在按毫秒算的间隔里。写的时候统一 cfgSave() —— 这些 key 都是本结构
// 之外的单值，puts 本身已经落盘，cfgSave() 只是把 AppConfig 再刷一遍
// （保持既有调用习惯，开销可忽略）。
uint8_t cfgLockActs() {
  return prefs.getUChar("lkActs", 0x01) & 0x0F;
}

void cfgSetLockActs(uint8_t v) {
  v &= 0x0F;
  if (v == 0) v = 0x01;          // 锁车是必选项，不允许整条链空转
  if (prefs.getUChar("lkActs", 0x01) != v) prefs.putUChar("lkActs", v);
}

uint8_t cfgLockOrder() {
  return prefs.getUChar("lkOrder", 0) ? 1 : 0;
}

void cfgSetLockOrder(uint8_t v) {
  v = v ? 1 : 0;
  if (prefs.getUChar("lkOrder", 0) != v) prefs.putUChar("lkOrder", v);
}

uint16_t cfgStepGapMs() {
  uint32_t v = prefs.getUShort("gapMs", 2000);
  if (v < 1500) v = 1500;      // 下限 1.5s，理由见 cfgSetStepGapMs
  if (v > 10000) v = 10000;
  return (uint16_t)v;
}

void cfgSetStepGapMs(uint16_t v) {
  /* ★ 下限是 1500ms，不是 0。
     实测：锁车受理后 40ms 发熄火 → 车端回 0x41「车端操作失败」；
           隔 2 秒再发 → result=1，车真熄火。
     1.5s 是给空口重传 + 车机内部状态机留的余量；再往下压就是在赌，
     赌输的表现是「锁了车但没熄火」，用户根本看不出来。 */
  if (v < 1500) v = 1500;
  if (v > 10000) v = 10000;
  if (prefs.getUShort("gapMs", 2000) != v) prefs.putUShort("gapMs", v);
}

uint16_t cfgLockRecheckSec() {
  uint32_t v = prefs.getUShort("lkRechk", 0);
  if (v > 120) v = 120;
  return (uint16_t)v;
}

void cfgSetLockRecheckSec(uint16_t v) {
  if (v > 120) v = 120;
  if (prefs.getUShort("lkRechk", 0) != v) prefs.putUShort("lkRechk", v);
}

bool cfgUnlockStart() {
  return prefs.getBool("uStart", false);
}

void cfgSetUnlockStart(bool v) {
  if (prefs.getBool("uStart", false) != v) prefs.putBool("uStart", v);
}

uint16_t cfgUnlockStartMs() {
  uint32_t v = prefs.getUShort("uStartMs", 1500);
  if (v > 30000) v = 30000;
  return (uint16_t)v;
}

void cfgSetUnlockStartMs(uint16_t v) {
  if (v > 30000) v = 30000;
  if (prefs.getUShort("uStartMs", 1500) != v) prefs.putUShort("uStartMs", v);
}

uint8_t cfgStartCmd() {
  return prefs.getUChar("startCmd", 0x02);
}

void cfgSetStartCmd(uint8_t v) {
  v = (v == 0x03) ? 0x03 : 0x02;   // 只认两个真值，别的一律回落到上电
  if (prefs.getUChar("startCmd", 0x02) != v) prefs.putUChar("startCmd", v);
}

// ── 解锁前先闪灯（2026-11-30）────────────────────────────────
// 单独一个 key；AppConfig 一变长，老设备的 dkey/车机 MAC 会被整套重置。
bool cfgUnlockFlash() {
  return prefs.getBool("uflash", false);
}
void cfgSetUnlockFlash(bool v) {
  if (prefs.getBool("uflash", false) != v) prefs.putBool("uflash", v);
}

bool cfgLegacy() {
  return prefs.getBool("legacy", true);
}

void cfgSetLegacy(bool v) {
  if (prefs.getBool("legacy", true) != v) prefs.putBool("legacy", v);
}

/* ── 老钥匙凭据（TEA/DH 认证用）────────────────────────────────
   shared_bt_password = 14 字节（28 hex）；手机号 = 11 位 uid11。
   独立 key，不进 AppConfig，避免老设备 size 不符被整套重置。 */
String cfgLegacyPwd() {
  return prefs.getString("lpwd", "");
}

void cfgSetLegacyPwd(const String& v) {
  String s = v;
  s.trim();
  s.toUpperCase();
  if (prefs.getString("lpwd", "") != s) prefs.putString("lpwd", s);
}

String cfgLegacyPhone() {
  return prefs.getString("lphone", "");
}

void cfgSetLegacyPhone(const String& v) {
  String s = v;
  s.trim();
  if (prefs.getString("lphone", "") != s) prefs.putString("lphone", s);
}

bool cfgHasLegacyCred() {
  String p = prefs.getString("lpwd", "");
  p.trim();
  if (p.length() != 28) return false;
  for (int i = 0; i < 28; i++) {
    char c = p[i];
    bool hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
    if (!hex) return false;
  }
  char uid[12];
  return lf_norm_mobile(prefs.getString("lphone", "").c_str(), uid) == 1;
}

// ── 信号平滑度 / 发射功率（2026-12-01）──────────────────────────────
// 全部独立 key，不碰 AppConfig 结构（理由见 cfg.h 顶部那段）。
uint16_t cfgEmaAlphaX100() {
  uint16_t v = prefs.getUShort("ema100", 20);
  if (v < 2) v = 2;
  if (v > 100) v = 100;
  return v;
}
void cfgSetEmaAlphaX100(uint16_t v) {
  if (v < 2) v = 2;
  if (v > 100) v = 100;
  if (prefs.getUShort("ema100", 20) != v) prefs.putUShort("ema100", v);
}

uint8_t cfgTxPower() {
  uint8_t v = prefs.getUChar("txp", 7);
  return v > 7 ? 7 : v;
}
void cfgSetTxPower(uint8_t v) {
  if (v > 7) v = 7;
  if (prefs.getUChar("txp", 7) != v) prefs.putUChar("txp", v);
}

/* v1.56：连接态判定的两个参数。走独立 key，不动 AppConfig 结构。 */
uint16_t cfgUnlockStabSec() {
  uint16_t v = prefs.getUShort("ustab", 2);
  return v > 10 ? 10 : v;
}
void cfgSetUnlockStabSec(uint16_t v) {
  if (v > 10) v = 10;
  if (prefs.getUShort("ustab", 2) != v) prefs.putUShort("ustab", v);
}

/* 离开时间 0~20 秒。0 = 一断链立刻锁（最激进，只建议在功率压得很低时用）。 */
uint16_t cfgLeaveSec() {
  uint16_t v = g_cfg.leaveSec;
  return v > 20 ? 20 : v;
}
void cfgSetLeaveSec(uint16_t v) {
  if (v > 20) v = 20;
  if (g_cfg.leaveSec != v) { g_cfg.leaveSec = v; cfgSave(); }
}


