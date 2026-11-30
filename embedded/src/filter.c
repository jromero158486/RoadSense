#include "rs_ecu/filter.h"

#include <stddef.h>

#include "rs_ecu_config.h"

#define RS_Q15_SHIFT 15U
#define RS_Q8_SHIFT 8U
#define RS_Q15_ONE 32768U

int64_t rs_div_pow2_round(int64_t v, uint32_t shift) {
  int64_t r;
  if (shift == 0U) {
    r = v;
  } else {
    const uint32_t half_shift = shift - 1U;
    const uint64_t half = (uint64_t)1U << half_shift;
    if (v >= 0) {
      const uint64_t q = ((uint64_t)v + half) >> shift;
      r = (int64_t)q;
    } else {
      const uint64_t q = ((uint64_t)(-v) + half) >> shift;
      r = -(int64_t)q;
    }
  }
  return r;
}

void rs_lpf_init(rs_lpf_t* f, uint16_t alpha_q15) {
  if (f != NULL) {
    f->y_q8 = 0;
    f->alpha_q15 =
        ((alpha_q15 == 0U) || (alpha_q15 > RS_Q15_ONE)) ? (uint16_t)RS_Q15_ONE : alpha_q15;
    f->primed = false;
  }
}

int32_t rs_lpf_step(rs_lpf_t* f, int32_t x) {
  int32_t out = 0;
  if (f != NULL) {
    int32_t xc = x;
    if (xc > RS_LPF_INPUT_LIMIT) {
      xc = RS_LPF_INPUT_LIMIT;
    } else if (xc < -RS_LPF_INPUT_LIMIT) {
      xc = -RS_LPF_INPUT_LIMIT;
    } else {
      /* in range */
    }
    if (!f->primed) {
      f->y_q8 = xc * RS_LPF_STATE_FRAC;
      f->primed = true;
    } else {
      const int64_t diff = ((int64_t)xc * RS_LPF_STATE_FRAC) - (int64_t)f->y_q8;
      f->y_q8 += (int32_t)rs_div_pow2_round(diff * (int64_t)f->alpha_q15, RS_Q15_SHIFT);
    }
    out = (int32_t)rs_div_pow2_round((int64_t)f->y_q8, RS_Q8_SHIFT);
  }
  return out;
}
