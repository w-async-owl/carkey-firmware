#include "authwin.h"
#include "hid_phone.h"
#include "logbuf.h"
#include <Arduino.h>

/* ── 硬件假设（改板子只动这几行）──────────────────────────────────
   DevKitC-1 的板载 WS2812 在 GPIO48（v1.1）或 GPIO38（v1.0），两个脚同时
   输出同一帧：有灯的那块亮，没灯的脚只是空转，不影响蓝牙和任何外设。
   如果你的板子是「两颗普通 LED」（一红一绿各一个脚），
   把 AUTH_LED_KIND 改成 1，再把下面两个脚号填对。
   两种都不会影响蓝牙，写错脚最多是灯不亮。 */
#define AUTH_LED_KIND 0        // 0 = 单颗 WS2812(RGB)   1 = 红/绿两颗普通 LED
#define AUTH_LED_R_PIN 4
#define AUTH_LED_G_PIN 5
#if defined(CONFIG_IDF_TARGET_ESP32C3)
static const uint8_t kWsPins[] = {8};      // C3 DevKitM-1 板载 RGB 在 GPIO8
#else
static const uint8_t kWsPins[] = {48, 38};
#endif

#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define BOOT_PIN 9             // SuperMini 板载 BOOT = GPIO9（这块板上 GPIO0 不是按键）
#else
#define BOOT_PIN 0
#endif             // 开发板丝印 BOOT，按下接地
#define AUTH_WIN_MS 60000UL    // 按一下 = 认证窗口 60 秒

static uint8_t s_r = 255, s_g = 255, s_b = 255;   // 故意不等于初始态，逼第一次刷
static bool s_rr = false, s_gg = false;
static bool s_off = true;

static void ledWrite(uint8_t r, uint8_t g, uint8_t b) {
#if defined(CARKEY_LED_PLAIN)
  /* ★ 单色 LED（GPIO8，高电平点亮）：只看有没有颜色，非零即亮。
     以前这里走 neopixelWrite —— 对普通 LED 等于没输出，
     所以灯码（闪 N 下）在车上一片黑。 */
  static bool s_on = false;
  bool on = (r | g | b) != 0;
  if (on != s_on) {
    digitalWrite(kWsPins[0], on ? HIGH : LOW);
    s_on = on;
  }
  s_r = r; s_g = g; s_b = b;
  s_off = !on;
  return;
#elif AUTH_LED_KIND == 0
  if (s_off == (r == 0 && g == 0 && b == 0) && r == s_r && g == s_g && b == s_b) return;
  for (uint8_t i = 0; i < sizeof(kWsPins); i++) neopixelWrite(kWsPins[i], r, g, b);
  s_off = (r == 0 && g == 0 && b == 0);
#else
  bool rr = r > 0, gg = g > 0;
  if (rr == s_rr && gg == s_gg && !s_off) return;
  digitalWrite(AUTH_LED_R_PIN, rr ? HIGH : LOW);
  digitalWrite(AUTH_LED_G_PIN, gg ? HIGH : LOW);
  s_rr = rr;
  s_gg = gg;
  s_off = false;
#endif
  s_r = r;
  s_g = g;
  s_b = b;
}

void authWinBegin() {
  pinMode(BOOT_PIN, INPUT_PULLUP);
#if defined(CARKEY_LED_PLAIN)
  pinMode(kWsPins[0], OUTPUT);
  digitalWrite(kWsPins[0], LOW);        /* 先灭 */
#endif
#if AUTH_LED_KIND == 1
  pinMode(AUTH_LED_R_PIN, OUTPUT);
  pinMode(AUTH_LED_G_PIN, OUTPUT);
#endif
  ledWrite(0, 0, 0);
}

bool authWinOpen() { return hidPairWindowActive(); }
uint32_t authWinLeftMs() { return hidPairWindowLeftMs(); }

/* 一闪即过的反馈：绿 = 认了，红 = 拒了。用截止时刻表示，不排队。 */
static uint32_t s_denyUntil = 0;
static uint32_t s_okUntil = 0;
void authLedOkay() { s_okUntil = millis() + 220; }
void authLedDeny() { s_denyUntil = millis() + 700; }

/* BOOT 键：40ms 消抖，只在「按下的那一刻」动一次。
   开机前 2 秒不采 —— 上电瞬间手还搭在键上，别一上电就把窗口开出来。 */
static void bootTick() {
  static uint32_t t = 0;
  static bool raw = false, stable = false;
  static uint32_t chgMs = 0;
  uint32_t now = millis();
  if (now - t < 10) return;
  t = now;

  bool r = (digitalRead(BOOT_PIN) == LOW);
  if (r != raw) {
    raw = r;
    chgMs = now;
  }
  if (raw != stable && now - chgMs >= 40) {
    stable = raw;
    if (stable && now > 2000) {
      if (authWinOpen()) {
        hidClosePairWindow();
        logAdd("auth win off (key)");
        ledWrite(0, 0, 0);
      } else {
        hidOpenPairWindow(AUTH_WIN_MS);
        logf("auth win %lus (key)", (unsigned long)(AUTH_WIN_MS / 1000));
      }
    }
  }
}


/* 灯码：闪 N 下（1=去解锁 2=去上锁 4=无手机/出错） */
static uint8_t  s_pulse = 0;
static uint32_t s_pulseAt = 0;

void authLedPulse(uint8_t n) {
  /* 上一组没放完就先等它放完，再空 400ms 起新组，避免两组连成一片 */
  uint32_t now2 = millis();
  if (s_pulse > 0) {
    int32_t left = (int32_t)(s_pulse * 800) - (int32_t)(now2 - s_pulseAt);
    if (left < 0) left = 0;
    s_pulseAt = now2 + (uint32_t)left + 400;
  } else {
    s_pulseAt = now2;
  }
  s_pulse = n;
}

void authWinTick() {
  bootTick();

  static uint32_t t = 0;
  uint32_t now = millis();
  if (now - t < 40) return;
  t = now;

  /* 灯码优先：别的提示先让路 */
  if (s_pulse > 0) {
    const uint32_t PERIOD = 800;   /* 400 亮 + 400 灭，好数 */
    uint32_t e = now - s_pulseAt;
    uint32_t idx = e / PERIOD;
    if (idx >= s_pulse) {
      s_pulse = 0;
      ledWrite(0, 0, 0);
    } else if ((e % PERIOD) < 400) {
      ledWrite(48, 40, 0);
    } else {
      ledWrite(0, 0, 0);
    }
    return;
  }

  /* 亮度和闪速都压得很低：这东西在车里，晚上不能晃眼。 */
  const uint8_t R = 48, G = 40;

  if ((int32_t)(now - s_denyUntil) < 0) {
    ledWrite(((now / 90) & 1) ? 0 : R, 0, 0);
    return;
  }
  if ((int32_t)(now - s_okUntil) < 0) {
    ledWrite(0, G, 0);
    return;
  }

  if (authWinOpen()) {
    uint32_t left = authWinLeftMs();
    uint32_t per = left < 5000 ? 120 : 260;     // 最后 5 秒加速，提醒要关窗了
    ledWrite(((now / per) & 1) ? 0 : R, ((now / per) & 1) ? G : 0, 0);
    return;
  }
  ledWrite(0, 0, 0);
}
