#pragma once
#include <Arduino.h>

/**
 * 老钥匙（legacy）认证算法：CRC8/CRC32 + 16 位 DH + 4 轮 TEA。
 *
 * 老钥匙车云端不下发 dkey，只给「蓝牙密码 shared_bt_password + 授权手机号」。
 * 认证链：唤醒帧 → 版本帧 → KA 帧(DH) → 推会话密钥 → TEA 密文 UserId/Pwd
 *        → 车回 0x21E2 code=1；车控走 TEA 密文 Ctrl → 车回 0x24E5。
 *
 * 与 DK 完全独立：DK 是「D6 随机数 + SHA256 派生 + AES-CBC/CMAC」。
 * 两套共用同一条 GATT（20 字节帧、payload = frame[2..17]），只是帧头与密码学不同。
 */
uint8_t lf_crc8(const uint8_t* data, int len);
uint32_t lf_crc32(const uint8_t* data, int len);

/** 手机号归一化为 11 位 uid11（去前缀 86、去非数字）。成功返回 1。 */
int lf_norm_mobile(const char* raw, char out11[12]);

/** hex 字符串 → 字节。成功返回字节数，失败返回 -1。 */
int lf_hex_to_bytes(const char* hex, uint8_t* out, int cap);

/** 一次 KA（DH）会话参数。 */
typedef struct {
  uint8_t  frame[20];   /* KA 明文帧，直接发 */
  uint16_t g, p, a, pub;
} lc_ka_t;

/** 生成随机 KA 帧（g/p 为随机 16 位素数，a>=2）。 */
void lc_make_ka(lc_ka_t* ka);
/** 由 KA 应答里的 g2 推 4 个 32 位会话密钥字。 */
void lc_derive_key(const lc_ka_t* ka, uint16_t g2, uint32_t key[4]);

/** 明文帧 → TEA 密文帧（头 2 字节与尾 2 字节保持明文，中间 16 字节替换）。 */
void lc_encrypt_frame(const uint8_t frame20[20], const uint32_t key[4], uint8_t out20[20]);
void lc_enc_user_id(const char* uid11, const uint32_t key[4], uint8_t out20[20]);
void lc_enc_pwd(const uint8_t pwd14[14], const uint32_t key[4], uint8_t out20[20]);
void lc_enc_ctrl(uint8_t cmd, uint16_t seq, const char* uid11,
                 const uint8_t pwd14[14], const uint32_t key[4], uint8_t out20[20]);

/** 固定帧：唤醒帧与版本帧（明文可直接发）。 */
extern const uint8_t LEGACY_WAKE_FRAME[7];
extern const uint8_t LEGACY_VER_FRAME[20];

/** 上电自检：向量逐字节校验，失败返回提示串，全通过返回 nullptr。 */
const char* lc_self_test();
