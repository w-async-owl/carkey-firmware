#pragma once
#include <Arduino.h>

uint8_t crc8(const uint8_t* d, size_t n);
void sha256(const uint8_t* in, size_t n, uint8_t out[32]);
void aesEcbBlock(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);
void aesCbcEnc16(const uint8_t key[16], const uint8_t iv[16], const uint8_t in[16], uint8_t out[16]);
void aesCmac(const uint8_t key[16], const uint8_t* msg, size_t len, uint8_t tag[16]);

void hexDump(const char* tag, const uint8_t* d, size_t n);
bool hexParse(const char* s, uint8_t* out, size_t outLen);
