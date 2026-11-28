// rweather/Crypto SHA256 interface used by MeshCore, on mbedTLS (hardware SHA on ESP32).
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <mbedtls/sha256.h>

class SHA256 {
 public:
  static constexpr size_t HASH_SIZE = 32;
  static constexpr size_t BLOCK_SIZE = 64;

  SHA256();
  ~SHA256();
  SHA256(const SHA256 &) = delete;
  SHA256 &operator=(const SHA256 &) = delete;

  size_t hashSize() const { return HASH_SIZE; }
  size_t blockSize() const { return BLOCK_SIZE; }
  void reset();
  void update(const void *data, size_t len);
  void finalize(void *hash, size_t len);  // first len bytes of the digest
  void clear() { this->reset(); }

  // HMAC-SHA256: resetHMAC() starts it, update() adds the message, finalizeHMAC() ends it
  void resetHMAC(const void *key, size_t key_len);
  void finalizeHMAC(const void *key, size_t key_len, void *hash, size_t hash_len);

 private:
  void format_hmac_key_(uint8_t *block, const void *key, size_t key_len, uint8_t pad);
  mbedtls_sha256_context ctx_;
};
