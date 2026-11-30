/* Replays a recorded frame log through the ECU at a fixed task period. Shared by the host tools
 * and the Cortex-M firmware so both compute the same checksum over every task output. */
#ifndef RS_ECU_REPLAY_H
#define RS_ECU_REPLAY_H

#include <stdint.h>

#include "rs_ecu/ecu.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t t_us; /* relative to the start of the log */
  uint32_t id;
  uint8_t dlc;
  uint8_t data[RS_CAN_MAX_DLC];
} rs_log_frame_t;

typedef struct {
  rs_ecu_stats_t stats;
  uint32_t steps;
  uint32_t checksum; /* FNV-1a over (value, filtered, quality) of every signal after each step */
} rs_replay_result_t;

typedef void (*rs_replay_hook_t)(void* ctx, const rs_ecu_t* ecu, uint32_t now_us);

#define RS_FNV1A_INIT 0x811C9DC5U

/* Frames must be sorted by t_us. Steps run at step_us, 2*step_us, ... until the last frame has
 * been processed. hook may be NULL. */
void rs_replay(rs_ecu_t* ecu, const rs_log_frame_t* frames, uint32_t n, uint32_t step_us,
               rs_replay_hook_t hook, void* ctx, rs_replay_result_t* out);
uint32_t rs_fnv1a_u32(uint32_t h, uint32_t v);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_REPLAY_H */
