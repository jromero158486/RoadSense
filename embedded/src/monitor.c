#include "rs_ecu/monitor.h"

#include <stddef.h>

#include "rs_ecu_config.h"

static void debounce(rs_monitor_t* m, const rs_monitor_cfg_t* cfg, bool pass) {
  if (pass) {
    if (m->counter > 0U) {
      m->counter--;
    }
  } else {
    const uint32_t c = (uint32_t)m->counter + (uint32_t)cfg->fail_step;
    m->counter = (c > (uint32_t)cfg->fault_threshold) ? cfg->fault_threshold : (uint8_t)c;
  }
  if (m->counter >= cfg->fault_threshold) {
    m->quality = RS_Q_FAULT;
  } else if (m->counter == 0U) {
    m->quality = (m->has_ref || pass) ? RS_Q_VALID : m->quality;
  } else if (m->quality != RS_Q_FAULT) {
    m->quality = RS_Q_DEGRADED;
  } else {
    /* FAULT is held until the counter has decayed to zero (hysteresis) */
  }
}

void rs_monitor_init(rs_monitor_t* m) {
  if (m != NULL) {
    m->last_valid = 0;
    m->has_ref = false;
    m->counter = 0U;
    m->quality = RS_Q_INIT;
  }
}

rs_check_t rs_monitor_sample(rs_monitor_t* m, const rs_monitor_cfg_t* cfg, int32_t value) {
  rs_check_t check = RS_CHECK_PASS;
  if ((m != NULL) && (cfg != NULL)) {
    if ((value < cfg->min) || (value > cfg->max)) {
      check = RS_CHECK_RANGE;
    } else if (m->has_ref) {
      const int64_t step = (int64_t)value - (int64_t)m->last_valid;
      const int64_t mag = (step < 0) ? -step : step;
      if (mag > (int64_t)cfg->max_step) {
        check = RS_CHECK_GRADIENT;
      }
    } else {
      /* first value after init or a gap: range check only */
    }
    if (check == RS_CHECK_PASS) {
      m->last_valid = value;
      m->has_ref = true;
    }
    debounce(m, cfg, check == RS_CHECK_PASS);
  }
  return check;
}

void rs_monitor_fail(rs_monitor_t* m, const rs_monitor_cfg_t* cfg) {
  if ((m != NULL) && (cfg != NULL)) {
    debounce(m, cfg, false);
  }
}

void rs_monitor_reset_reference(rs_monitor_t* m) {
  if (m != NULL) {
    m->has_ref = false;
  }
}
