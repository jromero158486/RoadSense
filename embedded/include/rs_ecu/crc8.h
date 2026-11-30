/* CRC-8 SAE J1850 (poly 0x1D, init 0xFF, final XOR 0xFF), as used by AUTOSAR E2E profile 1. */
#ifndef RS_ECU_CRC8_H
#define RS_ECU_CRC8_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS_CRC8_INIT 0xFFU
#define RS_CRC8_XOR_OUT 0xFFU

/* Raw update without init/final XOR, so a CRC can be computed over several buffers. */
uint8_t rs_crc8_update(uint8_t crc, const uint8_t* data, uint32_t len);
uint8_t rs_crc8_j1850(const uint8_t* data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_CRC8_H */
