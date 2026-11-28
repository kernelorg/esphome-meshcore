// rweather/Crypto AES128 interface used by MeshCore (single-block ECB), on mbedTLS (hardware AES on ESP32).
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <mbedtls/aes.h>

class AES128 {
 public:
  AES128();
  ~AES128();
  AES128(const AES128 &) = delete;
  AES128 &operator=(const AES128 &) = delete;

  size_t keySize() const { return 16; }
  size_t blockSize() const { return 16; }
  bool setKey(const uint8_t *key, size_t len);
  void encryptBlock(uint8_t *output, const uint8_t *input);
  void decryptBlock(uint8_t *output, const uint8_t *input);
  void clear();

 private:
  mbedtls_aes_context enc_;
  mbedtls_aes_context dec_;
};
