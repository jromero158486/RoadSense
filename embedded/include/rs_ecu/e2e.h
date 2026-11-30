/* End-to-end protection of an 8-byte frame: byte 0 = CRC-8 over (data ID, bytes 1..7),
 * byte 1 bits 0..3 = alive counter (mod 16). Modelled on AUTOSAR E2E profile 1. */
#ifndef RS_ECU_E2E_H
#define RS_ECU_E2E_H

#include <stdbool.h>
#include <stdint.h>

#include "rs_ecu/can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS_E2E_COUNTER_MASK 0x0FU

typedef enum {
  RS_E2E_OK = 0,
  RS_E2E_INITIAL,        /* first frame accepted, counter synchronised */
  RS_E2E_OK_SOME_LOST,   /* 1 < counter delta <= max_delta: data valid, frames lost */
  RS_E2E_REPEATED,       /* same counter again: stale data */
  RS_E2E_WRONG_SEQUENCE, /* delta > max_delta: data rejected, counter resynchronised */
  RS_E2E_ERROR           /* wrong DLC or CRC mismatch: data rejected */
} rs_e2e_result_t;

typedef struct {
  uint8_t last_counter;
  bool synced;
  uint8_t last_delta;
} rs_e2e_rx_t;

uint8_t rs_e2e_crc(uint16_t data_id, const uint8_t* data);
void rs_e2e_protect(uint16_t data_id, uint8_t counter, rs_can_frame_t* frame);
void rs_e2e_reset(rs_e2e_rx_t* st);
rs_e2e_result_t rs_e2e_check(rs_e2e_rx_t* st, uint16_t data_id, uint8_t max_delta,
                             const rs_can_frame_t* frame);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_E2E_H */
