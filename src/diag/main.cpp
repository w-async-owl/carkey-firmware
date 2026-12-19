/* ══════════════════════════════════════════════════════════════════════
 * diag/main.cpp —— 最小自检固件（不联网、不蓝牙，除非开 DIAG_BLE）
 *
 * 用途：主固件「上电就复位、串口一行都没有」时，用它把问题切开：
 *   ① 板子能不能跑起来（RGB 灯闪 + 串口有 [DIAG] 行）
 *   ② USB CDC 到底通不通（`while (!Serial)` 等 4 秒，主机一开串口就等得到）
 *   ③ 若都正常，再开 DIAG_BLE 看蓝牙协议栈能不能起来
 *
 * 编译/烧写：
 *   pio run -e diag      -t upload     # 纯点灯
 *   pio run -e diag-ble  -t upload     # 点灯 + 蓝牙栈自检
 * ══════════════════════════════════════════════════════════════════════ */
#include <Arduino.h>

#ifdef DIAG_BLE
#include <BLEDevice.h>
#include <BLEServer.h>
#endif

#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define DIAG_LED_PIN 8      // SuperMini 板载 WS2812
#else
#define DIAG_LED_PIN 48     // DevKitC-1 v1.1
#endif

static void led(uint8_t r, uint8_t g, uint8_t b) {
#if defined(CARKEY_LED_PLAIN)
  /* 普通单色 LED（GPIO8 → 高电平点亮）。r/g/b 只看"有没有颜色"，非零即亮。 */
  digitalWrite(DIAG_LED_PIN, ((r | g | b) != 0) ? HIGH : LOW);
#else
  neopixelWrite(DIAG_LED_PIN, r, g, b);
#endif
}

static void ledInit() {
#if defined(CARKEY_LED_PLAIN)
  pinMode(DIAG_LED_PIN, OUTPUT);
  digitalWrite(DIAG_LED_PIN, LOW);
#endif
}

void setup() {
  setCpuFrequencyMhz(160);
  ledInit();
  led(0, 40, 0);        // 灯亮 = 进了 setup（最早期证据）
  Serial.begin(115200);

  /* 等主机连上 USB CDC —— 这一步本身就在验证 USB 通不通。
     主机没开串口时 4 秒后继续（不会卡死）。 */
  const uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 4000) {
    delay(20);
  }

  led(0, 0, 60);            // 蓝：说明 setup 进来了

  Serial.println();
  Serial.println("=== DIAG v1 ===");
  Serial.printf("chip=%s cores=%d flash=%uMB cpu=%uMHz heap=%u\n",
                ESP.getChipModel(), ESP.getChipCores(),
                (unsigned)(ESP.getFlashChipSize() / (1024 * 1024)),
                (unsigned)getCpuFrequencyMhz(), (unsigned)ESP.getFreeHeap());
  Serial.printf("reset_reason=%d (1=上电 3=软复位/panic)\n", (int)esp_reset_reason());
  Serial.flush();
  delay(200);

#ifdef DIAG_BLE
  Serial.println("[DIAG] BLEDevice::init ...");
  Serial.flush();
  BLEDevice::init("CarKeyLink");
  Serial.printf("[DIAG] BLE stack up, heap=%u\n", (unsigned)ESP.getFreeHeap());
  Serial.flush();

  BLEDevice::setMTU(517);
  BLEServer* srv = BLEDevice::createServer();
  Serial.printf("[DIAG] server=%p heap=%u\n", srv, (unsigned)ESP.getFreeHeap());
  Serial.flush();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->start();
  Serial.println("[DIAG] advertising as CarKeyLink (should be visible on phone)");
  Serial.flush();
#endif

  led(0, 40, 0);            // 绿：初始化走完
  Serial.println("[DIAG] loop start — LED 闪烁 + 每秒心跳");
  Serial.flush();
}

void loop() {
  static uint32_t last = 0;
  static bool on = false;
  if (millis() - last >= 500) {
    last = millis();
    on = !on;
    led(0, on ? 50 : 0, 0);   // 绿闪
    if (on) {
      Serial.printf("[DIAG] up=%lus heap=%u\n",
                    (unsigned long)(millis() / 1000), (unsigned)ESP.getFreeHeap());
      Serial.flush();
    }
  }
  delay(10);
}
