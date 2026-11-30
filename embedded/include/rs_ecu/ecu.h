/* Receiving ECU: ISR-side RX queue, cyclic task with E2E checks, timeout supervision,
 * plausibility/debounce and filtering. All state lives in one statically allocated rs_ecu_t. */
#ifndef RS_ECU_ECU_H
#define RS_ECU_ECU_H

#include <stdbool.h>
#include <stdint.h>

#include "rs_ecu/can.h"
#include "rs_ecu/e2e.h"
#include "rs_ecu/filter.h"
#include "rs_ecu/monitor.h"
#include "rs_ecu/vehicle_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RS_ECU_RX_QUEUE_LEN 16U /* power of two */

typedef struct {
  rs_can_frame_t frame;
  uint32_t t_us;
} rs_rx_entry_t;

typedef struct {
  uint32_t frames_rx;
  uint32_t unknown_id;
  uint32_t crc_errors; /* CRC mismatch or wrong DLC */
  uint32_t repeated;
  uint32_t lost_frames; /* sum over OK_SOME_LOST of (delta - 1) */
  uint32_t wrong_sequence;
  uint32_t timeouts;
  uint32_t range_errors;
  uint32_t gradient_errors;
  uint32_t queue_overflows;
  uint32_t fault_entries; /* signal transitions into FAULT */
} rs_ecu_stats_t;

typedef struct {
  int32_t value;    /* last plausible value (substitute while not VALID) */
  int32_t filtered; /* low-pass of value */
  rs_quality_t quality;
} rs_signal_out_t;

typedef struct {
  rs_e2e_rx_t e2e;
  uint32_t last_rx_us;
  bool seen;
  bool timed_out;
} rs_msg_state_t;

typedef struct {
  rs_monitor_t mon;
  rs_lpf_t lpf;
  rs_signal_out_t out;
} rs_sig_state_t;

typedef struct {
  rs_rx_entry_t queue[RS_ECU_RX_QUEUE_LEN];
  volatile uint32_t head; /* written only by rs_ecu_rx (ISR) */
  volatile uint32_t tail; /* written only by rs_ecu_step (task) */
  rs_msg_state_t msg[RS_MSG_COUNT];
  rs_sig_state_t sig[RS_SIG_COUNT];
  rs_ecu_stats_t stats;
} rs_ecu_t;

void rs_ecu_init(rs_ecu_t* ecu);
/* CAN RX interrupt: copies the frame into the queue. false (and a counted overflow) when full. */
bool rs_ecu_rx(rs_ecu_t* ecu, const rs_can_frame_t* frame, uint32_t t_us);
/* Cyclic task (10 ms): drains the queue, then supervises timeouts at now_us. */
void rs_ecu_step(rs_ecu_t* ecu, uint32_t now_us);
rs_signal_out_t rs_ecu_signal(const rs_ecu_t* ecu, rs_signal_id_t id);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_ECU_H */
