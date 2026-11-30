#include "rs_ecu/replay.h"

#include <stddef.h>

#include "rs_ecu_config.h"

#define RS_FNV1A_PRIME 0x01000193U

uint32_t rs_fnv1a_u32(uint32_t h, uint32_t v) {
  uint32_t x = h;
  uint32_t k;
  for (k = 0U; k < 4U; ++k) {
    x ^= (v >> (8U * k)) & 0xFFU;
    x *= RS_FNV1A_PRIME;
  }
  return x;
}

void rs_replay(rs_ecu_t* ecu, const rs_log_frame_t* frames, uint32_t n, uint32_t step_us,
               rs_replay_hook_t hook, void* ctx, rs_replay_result_t* out) {
  if ((ecu != NULL) && (out != NULL) && (step_us > 0U) && ((frames != NULL) || (n == 0U))) {
    uint32_t next = 0U;
    uint32_t now = 0U;
    uint32_t h = RS_FNV1A_INIT;
    out->steps = 0U;
    while (next < n) {
      uint32_t s;
      now += step_us;
      while ((next < n) && (frames[next].t_us <= now)) {
        rs_can_frame_t f;
        uint32_t k;
        f.id = frames[next].id;
        f.dlc = frames[next].dlc;
        for (k = 0U; k < RS_CAN_MAX_DLC; ++k) {
          f.data[k] = frames[next].data[k];
        }
        (void)rs_ecu_rx(ecu, &f, frames[next].t_us);
        next++;
        if ((ecu->head - ecu->tail) >= RS_ECU_RX_QUEUE_LEN) {
          break; /* queue full: the task runs before more frames arrive */
        }
      }
      rs_ecu_step(ecu, now);
      out->steps++;
      for (s = 0U; s < (uint32_t)RS_SIG_COUNT; ++s) {
        const rs_signal_out_t o = rs_ecu_signal(ecu, (rs_signal_id_t)s);
        h = rs_fnv1a_u32(h, (uint32_t)o.value);
        h = rs_fnv1a_u32(h, (uint32_t)o.filtered);
        h = rs_fnv1a_u32(h, (uint32_t)o.quality);
      }
      if (hook != NULL) {
        hook(ctx, ecu, now);
      }
    }
    out->checksum = h;
    out->stats = ecu->stats;
  }
}
