/* CAN frame and DBC-style signal codec (C99, no heap, no floating point). */
#ifndef RS_ECU_CAN_H
#define RS_ECU_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS_CAN_MAX_DLC 8U

typedef struct {
  uint32_t id;
  uint8_t dlc;
  uint8_t data[RS_CAN_MAX_DLC];
} rs_can_frame_t;

typedef enum { RS_OK = 0, RS_E_ARG = 1, RS_E_RANGE = 2 } rs_status_t;

/* DBC conventions: Intel (little endian) start_bit = LSB; Motorola (big endian) start_bit = MSB,
 * bit numbering byte * 8 + bit_in_byte with bit 7 the MSB of each byte. */
typedef enum { RS_ORDER_INTEL = 0, RS_ORDER_MOTOROLA = 1 } rs_byte_order_t;

/* physical = raw * scale + offset, in integer base units (e.g. mm/s). */
typedef struct {
  uint8_t start_bit;
  uint8_t length; /* 1..32 */
  rs_byte_order_t order;
  bool is_signed;
  int32_t scale; /* != 0 */
  int32_t offset;
} rs_signal_t;

rs_status_t rs_can_get_raw(const rs_signal_t* sig, const uint8_t* data, uint8_t dlc, uint32_t* raw);
rs_status_t rs_can_set_raw(const rs_signal_t* sig, uint8_t* data, uint8_t dlc, uint32_t raw);

/* RS_E_RANGE when the physical value does not fit int32 (decode) or the raw field (encode). */
rs_status_t rs_can_decode(const rs_signal_t* sig, const rs_can_frame_t* frame, int32_t* phys);
rs_status_t rs_can_encode(const rs_signal_t* sig, int32_t phys, rs_can_frame_t* frame);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_CAN_H */
