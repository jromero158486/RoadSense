/* Vehicle dynamics CAN message and signal definitions. */
#ifndef RS_ECU_VEHICLE_CAN_H
#define RS_ECU_VEHICLE_CAN_H

#include <stdint.h>

#include "rs_ecu/can.h"
#include "rs_ecu/monitor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS_MSG_VEH_DYN_1_ID 0x1A0U
#define RS_MSG_VEH_DYN_2_ID 0x1A1U

typedef enum { RS_MSG_VEH_DYN_1 = 0, RS_MSG_VEH_DYN_2, RS_MSG_COUNT } rs_message_id_t;

/* Base units: speed mm/s, yaw rate urad/s, accelerations mm/s^2. */
typedef enum {
  RS_SIG_SPEED = 0,
  RS_SIG_YAW_RATE,
  RS_SIG_ACCEL_X,
  RS_SIG_ACCEL_Y,
  RS_SIG_COUNT
} rs_signal_id_t;

typedef struct {
  uint32_t can_id;
  uint16_t data_id;
  uint8_t dlc;
  uint8_t max_delta;
  uint32_t cycle_us;
  uint32_t timeout_us;
} rs_message_def_t;

typedef struct {
  rs_message_id_t message;
  rs_signal_t codec;
  rs_monitor_cfg_t monitor;
  uint16_t lpf_alpha_q15;
} rs_signal_def_t;

extern const rs_message_def_t rs_messages[RS_MSG_COUNT];
extern const rs_signal_def_t rs_signals[RS_SIG_COUNT];

/* Index into rs_messages, or RS_MSG_COUNT for an unknown identifier. */
uint32_t rs_message_index(uint32_t can_id);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_VEHICLE_CAN_H */
