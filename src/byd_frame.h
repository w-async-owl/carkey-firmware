#pragma once
#include <Arduino.h>

// 车机 BLE 帧（20 字节定长）
// [0]=5B [1]=B5 | AES-CBC(16B) | [18]=F5 [19]=FA
// 明文 16B:
//   认证: D8 FF*11 CMAC4
//   控车: E5 cmd seqHi seqLo FF*8 CMAC4
//
// ══════════════════════════════════════════════════════════════════════
// 控车码表（2026-11-30 校准）
//
// 下面这些码不是猜的，是逐条对出来的：
//   · 0x05 / 0x07 / 0x09 / 0x0C / 0x02 / 0x16 / 0x0A / 0x1A
//     —— 历史实测中真机受理过的原值（回执 result=1）；
//   · 0x03 / 0x08 —— 从车控码表里按同名接口取值，与 0x0C 出自同一张表。
//
// ⚠ 0x08 是**关空调**，不是熄火。之前项目里有一处注释把 0x08 写成熄火，
//   那是错的：熄火是 0x09。两者不能互换 —— 车已熄火时再发 0x09 车机完全不回，
//   而 0x08 只关空调，车照样着着。
// ⚠ 这张表里**没有**后视镜折叠、没有天窗。全表 55 个车控码里都不存在，
//   所以 App 里「折耳 / 关天窗」这类动作本机做不到，不要在界面上留假开关。
// ══════════════════════════════════════════════════════════════════════

#define BYD_CMD_UNLOCK       0x05   // 解锁四门
#define BYD_CMD_LOCK         0x07   // 锁四门
#define BYD_START_ENGINE     0x02   // 启动 / 上电（不进入可行驶挡）
#define BYD_AC_ON            0x03   // 开空调（按车机上次设定，帧里带不了温度）
#define BYD_AC_OFF           0x08   // 关空调（部分车型靠这个熄火）
#define BYD_STALL_VEHICLE    0x09   // 熄火
#define BYD_SEARCH           0x0A   // 寻车（闪灯鸣笛）
#define BYD_WIN_CLOSE        0x0C   // 关车窗
#define BYD_FLASH_LIGHT      0x16   // 闪灯
#define BYD_TRUNK_CLOSE      0x18   // 关后备箱
#define BYD_TRUNK_OPEN       0x1A   // 开后备箱

// 兼容旧名字：这两个在 hid_phone / webui 里被当默认指令用过
#define BYD_CMD_START BYD_START_ENGINE

struct BydSession {
  uint8_t key[16];
  uint8_t cmacKey[16];
  uint8_t iv[16];
  uint8_t appRnd[8];
  uint8_t carRnd[8];
  uint16_t seq;
  bool ready;
};

void bydSessionClear(BydSession& s);

// wake: 5A A5 D5 00 00 F5 FA
size_t bydBuildWake(uint8_t out[7]);

// 随机数帧: 5A A5 D6 appRnd8 keyNumber FF*5 CRC8 F5 FA
size_t bydBuildRandom(uint8_t out[20], const uint8_t appRnd[8], uint8_t keyNumber);

// 由 dkey + 双向随机数派生会话密钥
bool bydMakeSession(BydSession& s, const uint8_t dkey[16],
                    const uint8_t appRnd[8], const uint8_t carRnd[8]);

// 认证帧
size_t bydBuildAuth(BydSession& s, uint8_t out[20]);

// 控车帧
size_t bydBuildCmd(BydSession& s, uint8_t cmd, uint8_t out[20]);

// 解析: 返回 0=未知, 1=随机数应答(2A D6), 2=认证应答(2B D8), 3=状态帧
// keyStateOut: 随机数应答里的 keyState（d[2]）。1=车机受理该 keyNo；0=槽位不对，车机没给随机数（carRnd 全 FF）
int bydParse(const uint8_t* d, size_t n, uint8_t* carRndOut, bool* authOk,
             uint8_t* keyStateOut = nullptr);
