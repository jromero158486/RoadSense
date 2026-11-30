/* First-order IIR low-pass y += alpha * (x - y) in fixed point (alpha Q15, state Q8). */
#ifndef RS_ECU_FILTER_H
#define RS_ECU_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS_LPF_STATE_FRAC 256
/* |x| above this is clamped so x * 256 cannot overflow int32. */
#define RS_LPF_INPUT_LIMIT 8000000

typedef struct {
  int32_t y_q8;
  uint16_t alpha_q15; /* 1..32768 */
  bool primed;
} rs_lpf_t;

void rs_lpf_init(rs_lpf_t* f, uint16_t alpha_q15);
int32_t rs_lpf_step(rs_lpf_t* f, int32_t x);
/* Rounds v / 2^shift half away from zero without right-shifting a negative number. */
int64_t rs_div_pow2_round(int64_t v, uint32_t shift);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_FILTER_H */
