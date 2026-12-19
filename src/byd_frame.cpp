#include "byd_frame.h"
#include "crypto_util.h"

void bydSessionClear(BydSession& s) {
  memset(&s, 0, sizeof(s));
}

size_t bydBuildWake(uint8_t out[7]) {
  const uint8_t w[7] = {0x5A, 0xA5, 0xD5, 0x00, 0x00, 0xF5, 0xFA};
  memcpy(out, w, 7);
  return 7;
}

size_t bydBuildRandom(uint8_t out[20], const uint8_t appRnd[8], uint8_t keyNumber) {
  out[0] = 0x5A;
  out[1] = 0xA5;
  out[2] = 0xD6;
  memcpy(out + 3, appRnd, 8);
  out[11] = keyNumber;
  memset(out + 12, 0xFF, 5);
  // ★ CRC 覆盖 [0..16] 共 17 字节（含 keyNumber 和 5 字节 FF 填充），落在 [17]。
  //   实测：5AA5D6...01FFFFFFFFFFFF4DF5FA，crc8(17B)=0x4D；
  //   按 16 字节算得 0x53 → 车机判 CRC 错、静默丢帧，表现就是"连上了但一直 no-rand"。
  out[17] = crc8(out, 17);
  out[18] = 0xF5;
  out[19] = 0xFA;
  return 20;
}

bool bydMakeSession(BydSession& s, const uint8_t dkey[16],
                    const uint8_t appRnd[8], const uint8_t carRnd[8]) {
  uint8_t buf[32];
  memcpy(buf, dkey, 16);
  memcpy(buf + 16, carRnd, 8);
  memcpy(buf + 24, appRnd, 8);

  uint8_t h[32];
  sha256(buf, 32, h);

  memcpy(s.key, h, 16);
  memcpy(s.cmacKey, h + 16, 16);
  memcpy(s.appRnd, appRnd, 8);
  memcpy(s.carRnd, carRnd, 8);
  memcpy(s.iv, carRnd, 8);
  memcpy(s.iv + 8, appRnd, 8);
  s.seq = 1;
  s.ready = true;
  return true;
}

size_t bydBuildAuth(BydSession& s, uint8_t out[20]) {
  uint8_t plain[16];
  memset(plain, 0xFF, 16);
  plain[0] = 0xD8;
  uint8_t tag[16];
  aesCmac(s.cmacKey, plain, 12, tag);
  memcpy(plain + 12, tag, 4);

  out[0] = 0x5B;
  out[1] = 0xB5;
  aesCbcEnc16(s.key, s.iv, plain, out + 2);
  out[18] = 0xF5;
  out[19] = 0xFA;
  return 20;
}

size_t bydBuildCmd(BydSession& s, uint8_t cmd, uint8_t out[20]) {
  uint8_t plain[16];
  memset(plain, 0xFF, 16);
  plain[0] = 0xE5;
  plain[1] = cmd;
  plain[2] = (uint8_t)(s.seq >> 8);
  plain[3] = (uint8_t)(s.seq & 0xFF);
  s.seq++;

  uint8_t tag[16];
  aesCmac(s.cmacKey, plain, 12, tag);
  memcpy(plain + 12, tag, 4);

  out[0] = 0x5B;
  out[1] = 0xB5;
  aesCbcEnc16(s.key, s.iv, plain, out + 2);
  out[18] = 0xF5;
  out[19] = 0xFA;
  return 20;
}

// 输入是帧内 16 字节 payload（frame[2..17]）
int bydParse(const uint8_t* d, size_t n, uint8_t* carRndOut, bool* authOk,
             uint8_t* keyStateOut) {
  if (!d || n < 3) return 0;

  if (d[0] == 0x2A && d[1] == 0xD6) {
    if (keyStateOut) *keyStateOut = d[2];
    if (n >= 11 && carRndOut) memcpy(carRndOut, d + 3, 8);
    return 1;
  }

  if (d[0] == 0x2B && d[1] == 0xD8) {
    if (authOk) *authOk = (n >= 3 && d[2] == 0x01);
    return 2;
  }

  if (d[0] == 0x24) return 3;   // 控制应答
  if (d[0] == 0x2A || d[0] == 0x2B) return 4;

  return 0;
}
