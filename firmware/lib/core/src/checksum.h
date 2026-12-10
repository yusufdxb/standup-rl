#pragma once
#include <stddef.h>
#include <stdint.h>

namespace sc {

uint32_t crc32(const uint8_t* data, size_t len, uint32_t crc = 0);

struct Sha256 {
  uint32_t h[8];
  uint8_t buf[64];
  uint64_t total;
  size_t blen;
  void init();
  void update(const uint8_t* data, size_t len);
  void final(uint8_t out[32]);
};

void sha256_hex(const uint8_t* data, size_t len, char out[65]);

}  // namespace sc
