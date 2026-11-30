/* Signal plausibility (range, gradient) with a counter-based debounce (VALID/DEGRADED/FAULT). */
#ifndef RS_ECU_MONITOR_H
#define RS_ECU_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { RS_Q_INIT = 0, RS_Q_VALID, RS_Q_DEGRADED, RS_Q_FAULT } rs_quality_t;
typedef enum { RS_CHECK_PASS = 0, RS_CHECK_RANGE, RS_CHECK_GRADIENT } rs_check_t;

typedef struct {
  int32_t min;
  int32_t max;
  int32_t max_step; /* max |change| between two accepted samples */
  uint8_t fail_step;
  uint8_t fault_threshold; /* counter >= threshold -> FAULT; FAULT is left only at counter 0 */
} rs_monitor_cfg_t;

typedef struct {
  int32_t last_valid; /* substitute value while not VALID */
  bool has_ref;
  uint8_t counter;
  rs_quality_t quality;
} rs_monitor_t;

void rs_monitor_init(rs_monitor_t* m);
/* Checks a received value; a passing value becomes the new last_valid. */
rs_check_t rs_monitor_sample(rs_monitor_t* m, const rs_monitor_cfg_t* cfg, int32_t value);
/* Communication failure (CRC, sequence, timeout): no new value this cycle. */
void rs_monitor_fail(rs_monitor_t* m, const rs_monitor_cfg_t* cfg);
/* After a communication gap the next value is not gradient-checked against a stale reference. */
void rs_monitor_reset_reference(rs_monitor_t* m);

#ifdef __cplusplus
}
#endif

#endif /* RS_ECU_MONITOR_H */
