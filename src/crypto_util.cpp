#include "crypto_util.h"
#include <mbedtls/aes.h>
#include <mbedtls/sha256.h>

uint8_t crc8(const uint8_t* d, size_t n) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) {
      if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x07);
      else            crc = (uint8_t)(crc << 1);
    }
  }
  return crc;
}

void sha256(const uint8_t* in, size_t n, uint8_t out[32]) {
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts_ret(&ctx, 0);
  mbedtls_sha256_update_ret(&ctx, in, n);
  mbedtls_sha256_finish_ret(&ctx, out);
  mbedtls_sha256_free(&ctx);
}

void aesEcbBlock(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]) {
  mbedtls_aes_context ctx;
  mbedtls_aes_init(&ctx);
  mbedtls_aes_setkey_enc(&ctx, key, 128);
  mbedtls_aes_crypt_ecb(&ctx, MBEDTLS_AES_ENCRYPT, in, out);
  mbedtls_aes_free(&ctx);
}

void aesCbcEnc16(const uint8_t key[16], const uint8_t iv[16], const uint8_t in[16], uint8_t out[16]) {
  uint8_t x[16];
  for (int i = 0; i < 16; i++) x[i] = (uint8_t)(in[i] ^ iv[i]);
  aesEcbBlock(key, x, out);
}

static void shiftLeft1(uint8_t out[16], const uint8_t in[16]) {
  uint8_t carry = 0;
  for (int i = 15; i >= 0; i--) {
    uint8_t next = (uint8_t)((in[i] >> 7) & 1);
    out[i] = (uint8_t)((in[i] << 1) | carry);
    carry = next;
  }
}

static void xor16(uint8_t* a, const uint8_t* b) {
  for (int i = 0; i < 16; i++) a[i] ^= b[i];
}

void aesCmac(const uint8_t key[16], const uint8_t* msg, size_t len, uint8_t tag[16]) {
  const uint8_t Rb = 0x87;
  uint8_t L[16] = {0}, K1[16], K2[16];
  aesEcbBlock(key, L, L);
  shiftLeft1(K1, L);
  if (L[0] & 0x80) K1[15] ^= Rb;
  shiftLeft1(K2, K1);
  if (K1[0] & 0x80) K2[15] ^= Rb;

  size_t n = (len + 15) / 16;
  bool complete = (len > 0 && (len % 16) == 0);
  if (n == 0) { n = 1; complete = false; }

  uint8_t X[16] = {0};
  for (size_t i = 0; i + 1 < n; i++) {
    xor16(X, msg + i * 16);
    aesEcbBlock(key, X, X);
  }

  uint8_t last[16] = {0};
  size_t rem = len - (n - 1) * 16;
  if (rem > 16) rem = 16;
  memcpy(last, msg + (n - 1) * 16, rem);
  if (complete) {
    xor16(last, K1);
  } else {
    last[rem] = 0x80;
    xor16(last, K2);
  }
  xor16(X, last);
  aesEcbBlock(key, X, tag);
}

void hexDump(const char* tag, const uint8_t* d, size_t n) {
  Serial.printf("[%s] ", tag);
  for (size_t i = 0; i < n; i++) Serial.printf("%02X", d[i]);
  Serial.println();
}

bool hexParse(const char* s, uint8_t* out, size_t outLen) {
  if (!s) return false;
  size_t L = strlen(s);
  if (L != outLen * 2) return false;
  auto hv = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  for (size_t i = 0; i < outLen; i++) {
    int h = hv(s[i * 2]), l = hv(s[i * 2 + 1]);
    if (h < 0 || l < 0) return false;
    out[i] = (uint8_t)((h << 4) | l);
  }
  return true;
}
