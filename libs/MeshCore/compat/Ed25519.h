// rweather/Crypto Ed25519::verify used by MeshCore, on the orlp/ed25519 code MeshCore already ships
// (MeshCore uses the same function for verification on its hardware-crypto boards).
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <ed_25519.h>

class Ed25519 {
 public:
  static bool verify(const uint8_t *signature, const uint8_t *public_key, const void *message, size_t len) {
    return ed25519_verify(signature, (const unsigned char *) message, len, public_key) == 1;
  }
};
