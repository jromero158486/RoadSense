#include "rs_ecu/vehicle_can.h"

#include "rs_ecu_config.h"

/* 100 Hz messages; timeout after 5 missed cycles; up to 2 lost frames tolerated. */
const rs_message_def_t rs_messages[RS_MSG_COUNT] = {
    {RS_MSG_VEH_DYN_1_ID, 0x00A0U, 8U, 3U, 10000U, 50000U},
    {RS_MSG_VEH_DYN_2_ID, 0x00A1U, 8U, 3U, 10000U, 50000U},
};

/* Debounce: 3 consecutive failures -> FAULT; 12 good samples back to VALID. Low-pass alpha 0.2. */
const rs_signal_def_t rs_signals[RS_SIG_COUNT] = {
    /* VEH_DYN_1.Speed: Intel, bits 16..31, 0.01 m/s, -15..70 m/s, max 0.2 m/s per cycle */
    {RS_MSG_VEH_DYN_1,
     {16U, 16U, RS_ORDER_INTEL, true, 10, 0},
     {-15000, 70000, 200, 4U, 12U},
     6554U},
    /* VEH_DYN_1.YawRate: Intel, bits 32..47, 0.0001 rad/s, +-2 rad/s, max 0.1 rad/s per cycle */
    {RS_MSG_VEH_DYN_1,
     {32U, 16U, RS_ORDER_INTEL, true, 100, 0},
     {-2000000, 2000000, 100000, 4U, 12U},
     6554U},
    /* VEH_DYN_2.AccelX: Motorola, MSB bit 23 (bytes 2..3), 0.001 m/s^2, +-15 m/s^2 */
    {RS_MSG_VEH_DYN_2,
     {23U, 16U, RS_ORDER_MOTOROLA, true, 1, 0},
     {-15000, 15000, 2000, 4U, 12U},
     6554U},
    /* VEH_DYN_2.AccelY: Motorola, MSB bit 39 (bytes 4..5), 0.001 m/s^2, +-15 m/s^2 */
    {RS_MSG_VEH_DYN_2,
     {39U, 16U, RS_ORDER_MOTOROLA, true, 1, 0},
     {-15000, 15000, 2000, 4U, 12U},
     6554U},
};

uint32_t rs_message_index(uint32_t can_id) {
  uint32_t idx = (uint32_t)RS_MSG_COUNT;
  uint32_t i;
  for (i = 0U; i < (uint32_t)RS_MSG_COUNT; ++i) {
    if (rs_messages[i].can_id == can_id) {
      idx = i;
    }
  }
  return idx;
}
