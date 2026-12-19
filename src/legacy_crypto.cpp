#include "legacy_crypto.h"
#include <string.h>
#include <stdlib.h>
#include <esp_system.h>

/* ───────────────────── CRC ───────────────────── */
uint8_t lf_crc8(const uint8_t* d, int len) {
  uint8_t c = 0;
  for (int i = 0; i < len; i++) {
    c ^= (d[i] & 0xFF);
    for (int k = 0; k < 8; k++)
      c = (c & 0x80) ? (uint8_t)(((c << 1) ^ 0x07) & 0xFF) : (uint8_t)((c << 1) & 0xFF);
  }
  return c & 0xFF;
}

uint32_t lf_crc32(const uint8_t* d, int len) {
  uint32_t crc = 0xFFFFFFFFu;
  for (int i = 0; i < len; i++) {
    crc ^= (d[i] & 0xFF);
    for (int k = 0; k < 8; k++)
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
  }
  return crc ^ 0xFFFFFFFFu;
}

static int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

int lf_hex_to_bytes(const char* hex, uint8_t* out, int cap) {
  if (!hex) return -1;
  while (*hex == ' ' || *hex == '\n' || *hex == '\r' || *hex == '\t') hex++;
  int n = (int)strlen(hex);
  while (n > 0 && (hex[n - 1] == ' ' || hex[n - 1] == '\n' || hex[n - 1] == '\r' || hex[n - 1] == '\t')) n--;
  if (n == 0 || (n & 1) || (n / 2) > cap) return -1;
  for (int i = 0; i < n / 2; i++) {
    int h = hexval(hex[i * 2]), l = hexval(hex[i * 2 + 1]);
    if (h < 0 || l < 0) return -1;
    out[i] = (uint8_t)((h << 4) | l);
  }
  return n / 2;
}

int lf_norm_mobile(const char* raw, char out11[12]) {
  if (!raw) return 0;
  char d[32]; int n = 0;
  for (const char* p = raw; *p && n < (int)sizeof(d); p++)
    if (*p >= '0' && *p <= '9') d[n++] = *p;
  if (n > 11 && d[0] == '8' && d[1] == '6') { memmove(d, d + 2, n - 2); n -= 2; }
  if (n != 11 || d[0] != '1' || d[1] == '0') return 0;
  memcpy(out11, d, 11);
  out11[11] = 0;
  return 1;
}

static void fill_uid(const char* uid11, uint8_t out[11]) {
  memset(out, 0, 11);
  if (!uid11) return;
  size_t len = strlen(uid11);
  if (len > 11) len = 11;
  memcpy(out, uid11, len);
}

/* ───────────────────── 明文帧构造 ───────────────────── */
static void user_id_frame(const char* uid11, uint8_t out20[20]) {
  memset(out20, 0xFF, 20);
  out20[0] = 0x5B; out20[1] = 0xB5; out20[2] = 0xE1;
  uint8_t u[11]; fill_uid(uid11, u);
  memcpy(out20 + 3, u, 11);
  out20[14] = 0xFF; out20[15] = 0xFF; out20[16] = 0xFF;
  out20[17] = lf_crc8(out20, 17);
  out20[18] = 0xF5; out20[19] = 0xFA;
}
static void pwd_frame(const uint8_t pwd14[14], uint8_t out20[20]) {
  memset(out20, 0, 20);
  out20[0] = 0x5B; out20[1] = 0xB5; out20[2] = 0xE2;
  if (pwd14) memcpy(out20 + 3, pwd14, 14);
  out20[17] = lf_crc8(out20, 17);
  out20[18] = 0xF5; out20[19] = 0xFA;
}
static void ctrl_frame(uint8_t cmd, uint16_t seq, const char* uid11,
                       const uint8_t pwd14[14], uint8_t out20[20]) {
  memset(out20, 0xFF, 20);
  out20[0] = 0x5B; out20[1] = 0xB5; out20[2] = 0xE5;
  out20[3] = cmd & 0xFF;
  out20[4] = (seq >> 8) & 0xFF;
  out20[5] = seq & 0xFF;
  out20[6] = (cmd == 3) ? 0x00 : 0xFF;
  for (int i = 7; i <= 12; i++) out20[i] = 0xFF;
  uint8_t both[25];
  fill_uid(uid11, both);
  memset(both + 11, 0, 14);
  if (pwd14) memcpy(both + 11, pwd14, 14);
  uint32_t c = lf_crc32(both, 25);
  out20[13] = (c >> 24) & 0xFF;
  out20[14] = (c >> 16) & 0xFF;
  out20[15] = (c >> 8) & 0xFF;
  out20[16] = c & 0xFF;
  out20[17] = lf_crc8(out20, 17);
  out20[18] = 0xF5; out20[19] = 0xFA;
}

/* ───────────────────── 4 轮 TEA ───────────────────── */
static void tea_enc(uint32_t v0, uint32_t v1, const uint32_t k[4], uint32_t out[2]) {
  uint32_t s = 0;
  for (int i = 0; i < 4; i++) {
    s = s + 0x9E3779B9u;
    uint32_t t0 = (((v1 << 4) + k[0]) ^ (v1 + s) ^ ((v1 >> 5) + k[1]));
    v0 = v0 + t0;
    uint32_t t1 = (((v0 << 4) + k[2]) ^ (v0 + s) ^ ((v0 >> 5) + k[3]));
    v1 = v1 + t1;
  }
  out[0] = v0; out[1] = v1;
}
static uint32_t rd32be(const uint8_t* b) {
  return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | (uint32_t)b[3];
}
static void wr32be(uint8_t* o, uint32_t v) {
  o[0] = (v >> 24) & 0xFF; o[1] = (v >> 16) & 0xFF; o[2] = (v >> 8) & 0xFF; o[3] = v & 0xFF;
}
static void encrypt_block(const uint8_t blk[16], const uint32_t key[4], uint8_t out[16]) {
  uint32_t v[2];
  tea_enc(~rd32be(blk) & 0xFFFFFFFFu, ~rd32be(blk + 4) & 0xFFFFFFFFu, key, v);
  wr32be(out, v[0]); wr32be(out + 4, v[1]);
  uint32_t b0 = rd32be(blk + 8) ^ v[0];
  uint32_t b1 = rd32be(blk + 12) ^ v[1];
  tea_enc(b0, b1, key, v);
  wr32be(out + 8, v[0]); wr32be(out + 12, v[1]);
}
void lc_encrypt_frame(const uint8_t frame20[20], const uint32_t key[4], uint8_t out20[20]) {
  memcpy(out20, frame20, 20);
  uint8_t ciph[16];
  encrypt_block(frame20 + 2, key, ciph);
  memcpy(out20 + 2, ciph, 16);
}
void lc_enc_user_id(const char* uid11, const uint32_t key[4], uint8_t out20[20]) {
  uint8_t f[20]; user_id_frame(uid11, f); lc_encrypt_frame(f, key, out20);
}
void lc_enc_pwd(const uint8_t pwd14[14], const uint32_t key[4], uint8_t out20[20]) {
  uint8_t f[20]; pwd_frame(pwd14, f); lc_encrypt_frame(f, key, out20);
}
void lc_enc_ctrl(uint8_t cmd, uint16_t seq, const char* uid11,
                 const uint8_t pwd14[14], const uint32_t key[4], uint8_t out20[20]) {
  uint8_t f[20]; ctrl_frame(cmd, seq, uid11, pwd14, f); lc_encrypt_frame(f, key, out20);
}

/* ───────────────────── 16 位 DH ───────────────────── */
static uint8_t rnd8() { return (uint8_t)(esp_random() & 0xFF); }
static uint16_t mod_pow(uint32_t base, uint32_t exp, uint32_t mod) {
  uint32_t r = 1, b = base % mod;
  while (exp > 0) {
    if (exp & 1) r = (r * b) % mod;
    b = (b * b) % mod;
    exp >>= 1;
  }
  return (uint16_t)r;
}
static int is_prime(uint32_t n) {
  if (n < 2 || (n & 1) == 0) return n == 2;
  for (uint32_t d = 3; d * d <= n; d += 2) if (n % d == 0) return 0;
  return 1;
}
static uint16_t rand_prime16() {
  for (;;) {
    uint16_t n = (uint16_t)(0x8000u | ((uint16_t)rnd8() << 7) | (uint16_t)(rnd8() & 0x7F));
    if (is_prime(n)) return n;
  }
}
void lc_make_ka(lc_ka_t* ka) {
  uint16_t g = rand_prime16(), p = rand_prime16();
  while (p == g) p = rand_prime16();
  uint16_t a = (uint16_t)(2 + ((((uint16_t)rnd8() << 8) | rnd8()) % 0xFFFDu));
  uint16_t pub = mod_pow(g, a, p);
  uint8_t* f = ka->frame;
  f[0] = 0x5A; f[1] = 0xA5; f[2] = 0xD0;
  f[3] = rnd8(); f[4] = rnd8();
  f[5] = (g >> 8) & 0xFF; f[6] = g & 0xFF;
  f[7] = rnd8(); f[8] = rnd8();
  f[9] = (p >> 8) & 0xFF; f[10] = p & 0xFF;
  f[11] = rnd8(); f[12] = rnd8();
  f[13] = (pub >> 8) & 0xFF; f[14] = pub & 0xFF;
  f[15] = 0xFF; f[16] = 0xFF;
  f[17] = lf_crc8(f, 17);
  f[18] = 0xF5; f[19] = 0xFA;
  ka->g = g; ka->p = p; ka->a = a; ka->pub = pub;
}
void lc_derive_key(const lc_ka_t* ka, uint16_t g2, uint32_t key[4]) {
  uint16_t shared = mod_pow(g2, ka->a, ka->p);
  uint8_t b[2];
  b[0] = (shared >> 8) & 0xFF; b[1] = shared & 0xFF;
  key[0] = lf_crc32(b, 2);
  uint16_t pg = (uint16_t)((ka->p ^ ka->g) & 0xFFFF);
  b[0] = (pg >> 8) & 0xFF; b[1] = pg & 0xFF;
  key[1] = lf_crc32(b, 2);
  b[0] = (ka->pub >> 8) & 0xFF; b[1] = ka->pub & 0xFF;
  key[2] = lf_crc32(b, 2);
  b[0] = (g2 >> 8) & 0xFF; b[1] = g2 & 0xFF;
  key[3] = lf_crc32(b, 2);
}

/* ───────────────────── 固定帧 ───────────────────── */
const uint8_t LEGACY_WAKE_FRAME[7] = { 0x5A, 0xA5, 0xD5, 0x00, 0x00, 0xF5, 0xFA };
const uint8_t LEGACY_VER_FRAME[20] = {
  0x5A, 0xA5, 0xD1, 0x01, 0x73, 0x51, 0xFF, 0x4A, 0xEC, 0x29,
  0xCD, 0xBA, 0xAB, 0xF2, 0xFB, 0xE3, 0x46, 0xE0, 0xF5, 0xFA
};

/* ───────────────────── 向量自检 ───────────────────── */
static int hex_eq(const uint8_t* got, int n, const char* hex) {
  uint8_t exp[24];
  int m = lf_hex_to_bytes(hex, exp, (int)sizeof(exp));
  if (m != n) return 0;
  return memcmp(got, exp, n) == 0;
}
const char* lc_self_test() {
  if (lf_crc32((const uint8_t*)"123456789", 9) != 0xCBF43926u) return "crc32";
  uint8_t f[20];
  user_id_frame("00000000000", f);
  if (!hex_eq(f, 20, "5BB5E13030303030303030303030FFFFFF9FF5FA")) return "userIdFrame";
  uint8_t pwd_a[14];
  if (lf_hex_to_bytes("488A24B5704FD15C77E734B13B90", pwd_a, 14) != 14) return "hexPwd";
  pwd_frame(pwd_a, f);
  if (!hex_eq(f, 20, "5BB5E2488A24B5704FD15C77E734B13B903AF5FA")) return "pwdFrame";
  ctrl_frame(5, 1, "00000000000", pwd_a, f);
  if (!hex_eq(f, 20, "5BB5E5050001FFFFFFFFFFFFFF39E91B11C8F5FA")) return "ctrlFrame";
  uint8_t ka_hex[20];
  if (lf_hex_to_bytes("5AA5D0E08BAEE9BB8B9F05B9430FCEFFFF7AF5FA", ka_hex, 20) != 20) return "kaHex";
  if (lf_crc8(ka_hex, 17) != ka_hex[17]) return "ka.crc8";
  uint16_t g = (uint16_t)((ka_hex[5] << 8) | ka_hex[6]);
  uint16_t p = (uint16_t)((ka_hex[9] << 8) | ka_hex[10]);
  uint16_t pub = (uint16_t)((ka_hex[13] << 8) | ka_hex[14]);
  uint32_t a = 0;
  for (uint32_t c = 2; c < 0x10000u; c++) if (mod_pow(g, c, p) == pub) { a = c; break; }
  if (a == 0) return "dh.exp";
  lc_ka_t ka; memset(&ka, 0, sizeof(ka));
  ka.g = g; ka.p = p; ka.a = (uint16_t)a; ka.pub = pub;
  uint32_t key[4];
  lc_derive_key(&ka, 0x57B2, key);
  uint8_t pwd_b[14];
  if (lf_hex_to_bytes("11223344556677889900AABBCCDD", pwd_b, 14) != 14) return "pwdB";
  lc_enc_user_id("13000000000", key, f);
  if (!hex_eq(f, 20, "5BB5E58961E8FB0958332780FF8B27B78472F5FA")) return "encUserId";
  lc_enc_pwd(pwd_b, key, f);
  if (!hex_eq(f, 20, "5BB5D256EB452C2C716E397B0B0A91D2DEA2F5FA")) return "encPwd";
  return nullptr;
}
