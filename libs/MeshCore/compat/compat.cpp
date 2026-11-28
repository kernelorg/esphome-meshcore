// ESP-IDF implementation of the Arduino / rweather Crypto API subset declared in this directory.
#include "Arduino.h"
#include "Stream.h"
#include "SHA256.h"
#include "AES.h"

#include <esp_timer.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *const TAG = "meshcore.lib";

// ---------------------------------------------------------------- time

extern "C" unsigned long millis(void) { return (unsigned long) (esp_timer_get_time() / 1000ULL); }
extern "C" unsigned long micros(void) { return (unsigned long) esp_timer_get_time(); }
extern "C" void delay(unsigned long ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

// ---------------------------------------------------------------- number formatting

extern "C" char *ultoa(unsigned long value, char *buf, int radix) {
  char tmp[33];
  int i = 0;
  if (radix < 2 || radix > 36) {
    buf[0] = 0;
    return buf;
  }
  do {
    unsigned d = value % radix;
    tmp[i++] = (char) (d < 10 ? '0' + d : 'a' + d - 10);
    value /= radix;
  } while (value != 0);
  int j = 0;
  while (i > 0)
    buf[j++] = tmp[--i];
  buf[j] = 0;
  return buf;
}

extern "C" char *ltoa(long value, char *buf, int radix) {
  if (value < 0 && radix == 10) {
    buf[0] = '-';
    ultoa((unsigned long) (-(value + 1)) + 1, buf + 1, radix);
    return buf;
  }
  return ultoa((unsigned long) value, buf, radix);
}

// ---------------------------------------------------------------- Stream (text goes to the log)

size_t Stream::write(uint8_t c) {
  if (c == '\n' || this->line_len_ >= sizeof(this->line_) - 1) {
    this->flush();
    if (c == '\n')
      return 1;
  }
  if (c != '\r')
    this->line_[this->line_len_++] = (char) c;
  return 1;
}

size_t Stream::write(const uint8_t *buf, size_t len) {
  for (size_t i = 0; i < len; i++)
    this->write(buf[i]);
  return len;
}

void Stream::flush() {
  if (this->line_len_ == 0)
    return;
  this->line_[this->line_len_] = 0;
  ESP_LOGD(TAG, "%s", this->line_);
  this->line_len_ = 0;
}

size_t Stream::readBytes(uint8_t *buf, size_t len) {
  size_t n = 0;
  while (n < len) {
    int c = this->read();
    if (c < 0)
      break;
    buf[n++] = (uint8_t) c;
  }
  return n;
}

size_t Stream::print(const char *s) { return s ? this->write((const uint8_t *) s, strlen(s)) : 0; }
size_t Stream::print(int v) { return this->printf("%d", v); }
size_t Stream::print(unsigned int v) { return this->printf("%u", v); }
size_t Stream::print(long v) { return this->printf("%ld", v); }
size_t Stream::print(unsigned long v) { return this->printf("%lu", v); }
size_t Stream::print(double v, int digits) { return this->printf("%.*f", digits, v); }

size_t Stream::printf(const char *fmt, ...) {
  char buf[192];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  if (n <= 0)
    return 0;
  size_t len = (size_t) n < sizeof(buf) ? (size_t) n : sizeof(buf) - 1;
  return this->write((const uint8_t *) buf, len);
}

Stream Serial;

// ---------------------------------------------------------------- SHA256 / HMAC-SHA256

SHA256::SHA256() {
  mbedtls_sha256_init(&this->ctx_);
  this->reset();
}

SHA256::~SHA256() { mbedtls_sha256_free(&this->ctx_); }

void SHA256::reset() { mbedtls_sha256_starts(&this->ctx_, 0); }

void SHA256::update(const void *data, size_t len) {
  mbedtls_sha256_update(&this->ctx_, (const unsigned char *) data, len);
}

void SHA256::finalize(void *hash, size_t len) {
  uint8_t digest[HASH_SIZE];
  mbedtls_sha256_finish(&this->ctx_, digest);
  memcpy(hash, digest, len < HASH_SIZE ? len : HASH_SIZE);
}

// key padded to a block (hashed first if longer than a block), XORed with pad
void SHA256::format_hmac_key_(uint8_t *block, const void *key, size_t key_len, uint8_t pad) {
  memset(block, 0, BLOCK_SIZE);
  if (key_len > BLOCK_SIZE) {
    mbedtls_sha256((const unsigned char *) key, key_len, block, 0);
  } else {
    memcpy(block, key, key_len);
  }
  for (size_t i = 0; i < BLOCK_SIZE; i++)
    block[i] ^= pad;
}

void SHA256::resetHMAC(const void *key, size_t key_len) {
  uint8_t block[BLOCK_SIZE];
  this->format_hmac_key_(block, key, key_len, 0x36);
  this->reset();
  this->update(block, BLOCK_SIZE);
}

void SHA256::finalizeHMAC(const void *key, size_t key_len, void *hash, size_t hash_len) {
  uint8_t inner[HASH_SIZE];
  mbedtls_sha256_finish(&this->ctx_, inner);
  uint8_t block[BLOCK_SIZE];
  this->format_hmac_key_(block, key, key_len, 0x5c);
  this->reset();
  this->update(block, BLOCK_SIZE);
  this->update(inner, HASH_SIZE);
  this->finalize(hash, hash_len);
}

// ---------------------------------------------------------------- AES128 (ECB blocks)

AES128::AES128() {
  mbedtls_aes_init(&this->enc_);
  mbedtls_aes_init(&this->dec_);
}

AES128::~AES128() { this->clear(); }

bool AES128::setKey(const uint8_t *key, size_t len) {
  if (len != 16)
    return false;
  return mbedtls_aes_setkey_enc(&this->enc_, key, 128) == 0 && mbedtls_aes_setkey_dec(&this->dec_, key, 128) == 0;
}

void AES128::encryptBlock(uint8_t *output, const uint8_t *input) {
  mbedtls_aes_crypt_ecb(&this->enc_, MBEDTLS_AES_ENCRYPT, input, output);
}

void AES128::decryptBlock(uint8_t *output, const uint8_t *input) {
  mbedtls_aes_crypt_ecb(&this->dec_, MBEDTLS_AES_DECRYPT, input, output);
}

void AES128::clear() {
  mbedtls_aes_free(&this->enc_);
  mbedtls_aes_free(&this->dec_);
  mbedtls_aes_init(&this->enc_);
  mbedtls_aes_init(&this->dec_);
}
