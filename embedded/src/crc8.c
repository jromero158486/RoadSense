#include "rs_ecu/crc8.h"

#include <stddef.h>

#include "rs_ecu_config.h"

#define RS_CRC8_POLY 0x1DU

uint8_t rs_crc8_update(uint8_t crc, const uint8_t* data, uint32_t len) {
  uint8_t c = crc;
  if (data != NULL) {
    for (uint32_t i = 0U; i < len; ++i) {
      c ^= data[i];
      for (uint32_t k = 0U; k < 8U; ++k) {
        if ((c & 0x80U) != 0U) {
          c = (uint8_t)((uint8_t)(c << 1U) ^ RS_CRC8_POLY);
        } else {
          c = (uint8_t)(c << 1U);
        }
      }
    }
  }
  return c;
}

uint8_t rs_crc8_j1850(const uint8_t* data, uint32_t len) {
  return (uint8_t)(rs_crc8_update(RS_CRC8_INIT, data, len) ^ RS_CRC8_XOR_OUT);
}
