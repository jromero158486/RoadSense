#include "rs_ecu/e2e.h"

#include <stddef.h>

#include "rs_ecu/crc8.h"
#include "rs_ecu_config.h"

uint8_t rs_e2e_crc(uint16_t data_id, const uint8_t* data) {
  const uint8_t id[2] = {(uint8_t)(data_id & 0xFFU), (uint8_t)(data_id >> 8U)};
  uint8_t crc = rs_crc8_update(RS_CRC8_INIT, id, 2U);
  crc = rs_crc8_update(crc, &data[1], RS_CAN_MAX_DLC - 1U);
  return (uint8_t)(crc ^ RS_CRC8_XOR_OUT);
}

void rs_e2e_protect(uint16_t data_id, uint8_t counter, rs_can_frame_t* frame) {
  if (frame != NULL) {
    frame->dlc = (uint8_t)RS_CAN_MAX_DLC;
    frame->data[1] = (uint8_t)((frame->data[1] & 0xF0U) | (counter & RS_E2E_COUNTER_MASK));
    frame->data[0] = rs_e2e_crc(data_id, frame->data);
  }
}

void rs_e2e_reset(rs_e2e_rx_t* st) {
  if (st != NULL) {
    st->last_counter = 0U;
    st->synced = false;
    st->last_delta = 0U;
  }
}

rs_e2e_result_t rs_e2e_check(rs_e2e_rx_t* st, uint16_t data_id, uint8_t max_delta,
                             const rs_can_frame_t* frame) {
  rs_e2e_result_t result = RS_E2E_ERROR;
  if ((st != NULL) && (frame != NULL) && (frame->dlc == RS_CAN_MAX_DLC) &&
      (rs_e2e_crc(data_id, frame->data) == frame->data[0])) {
    const uint8_t counter = (uint8_t)(frame->data[1] & RS_E2E_COUNTER_MASK);
    const uint8_t delta = (uint8_t)((uint8_t)(counter - st->last_counter) & RS_E2E_COUNTER_MASK);
    if (!st->synced) {
      st->synced = true;
      result = RS_E2E_INITIAL;
    } else if (delta == 0U) {
      result = RS_E2E_REPEATED;
    } else if (delta == 1U) {
      result = RS_E2E_OK;
    } else if (delta <= max_delta) {
      result = RS_E2E_OK_SOME_LOST;
    } else {
      result = RS_E2E_WRONG_SEQUENCE;
    }
    st->last_delta = delta;
    if (result != RS_E2E_REPEATED) {
      st->last_counter = counter;
    }
  }
  return result;
}
