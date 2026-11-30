#include "rs_ecu/ecu.h"

#include <stddef.h>

#include "rs_ecu_config.h"

#define RS_QUEUE_MASK (RS_ECU_RX_QUEUE_LEN - 1U)

static void set_quality(rs_ecu_t* ecu, uint32_t s) {
  const rs_quality_t q = ecu->sig[s].mon.quality;
  if ((q == RS_Q_FAULT) && (ecu->sig[s].out.quality != RS_Q_FAULT)) {
    ecu->stats.fault_entries++;
  }
  ecu->sig[s].out.quality = q;
}

static void fail_message(rs_ecu_t* ecu, uint32_t m, bool reset_reference) {
  uint32_t s;
  for (s = 0U; s < (uint32_t)RS_SIG_COUNT; ++s) {
    if ((uint32_t)rs_signals[s].message == m) {
      rs_monitor_fail(&ecu->sig[s].mon, &rs_signals[s].monitor);
      if (reset_reference) {
        rs_monitor_reset_reference(&ecu->sig[s].mon);
      }
      set_quality(ecu, s);
    }
  }
}

static void reset_references(rs_ecu_t* ecu, uint32_t m) {
  uint32_t s;
  for (s = 0U; s < (uint32_t)RS_SIG_COUNT; ++s) {
    if ((uint32_t)rs_signals[s].message == m) {
      rs_monitor_reset_reference(&ecu->sig[s].mon);
    }
  }
}

static void accept_message(rs_ecu_t* ecu, uint32_t m, const rs_can_frame_t* frame) {
  uint32_t s;
  for (s = 0U; s < (uint32_t)RS_SIG_COUNT; ++s) {
    if ((uint32_t)rs_signals[s].message == m) {
      rs_sig_state_t* st = &ecu->sig[s];
      int32_t value = 0;
      if (rs_can_decode(&rs_signals[s].codec, frame, &value) != RS_OK) {
        rs_monitor_fail(&st->mon, &rs_signals[s].monitor);
        ecu->stats.range_errors++;
      } else {
        const rs_check_t c = rs_monitor_sample(&st->mon, &rs_signals[s].monitor, value);
        if (c == RS_CHECK_RANGE) {
          ecu->stats.range_errors++;
        } else if (c == RS_CHECK_GRADIENT) {
          ecu->stats.gradient_errors++;
        } else {
          /* plausible */
        }
      }
      if (st->mon.has_ref) {
        st->out.value = st->mon.last_valid;
        st->out.filtered = rs_lpf_step(&st->lpf, st->mon.last_valid);
      }
      set_quality(ecu, s);
    }
  }
}

static void process(rs_ecu_t* ecu, const rs_rx_entry_t* e) {
  const uint32_t m = rs_message_index(e->frame.id);
  ecu->stats.frames_rx++;
  if (m >= (uint32_t)RS_MSG_COUNT) {
    ecu->stats.unknown_id++;
  } else {
    rs_msg_state_t* ms = &ecu->msg[m];
    const rs_e2e_result_t r =
        rs_e2e_check(&ms->e2e, rs_messages[m].data_id, rs_messages[m].max_delta, &e->frame);
    if ((r == RS_E2E_OK) || (r == RS_E2E_INITIAL) || (r == RS_E2E_OK_SOME_LOST)) {
      if (r == RS_E2E_OK_SOME_LOST) {
        ecu->stats.lost_frames += (uint32_t)ms->e2e.last_delta - 1U;
      }
      ms->last_rx_us = e->t_us;
      ms->seen = true;
      if (ms->timed_out) {
        ms->timed_out = false;
        reset_references(ecu, m); /* do not gradient-check against values from before the gap */
      }
      accept_message(ecu, m, &e->frame);
    } else {
      if (r == RS_E2E_ERROR) {
        ecu->stats.crc_errors++;
      } else if (r == RS_E2E_REPEATED) {
        ecu->stats.repeated++;
      } else {
        ecu->stats.wrong_sequence++;
        ms->last_rx_us = e->t_us; /* the sender is alive; only the sequence was broken */
      }
      fail_message(ecu, m, r == RS_E2E_WRONG_SEQUENCE);
    }
  }
}

void rs_ecu_init(rs_ecu_t* ecu) {
  if (ecu != NULL) {
    uint32_t i;
    ecu->head = 0U;
    ecu->tail = 0U;
    for (i = 0U; i < RS_ECU_RX_QUEUE_LEN; ++i) {
      uint32_t k;
      ecu->queue[i].t_us = 0U;
      ecu->queue[i].frame.id = 0U;
      ecu->queue[i].frame.dlc = 0U;
      for (k = 0U; k < RS_CAN_MAX_DLC; ++k) {
        ecu->queue[i].frame.data[k] = 0U;
      }
    }
    for (i = 0U; i < (uint32_t)RS_MSG_COUNT; ++i) {
      rs_e2e_reset(&ecu->msg[i].e2e);
      ecu->msg[i].last_rx_us = 0U;
      ecu->msg[i].seen = false;
      ecu->msg[i].timed_out = false;
    }
    for (i = 0U; i < (uint32_t)RS_SIG_COUNT; ++i) {
      rs_monitor_init(&ecu->sig[i].mon);
      rs_lpf_init(&ecu->sig[i].lpf, rs_signals[i].lpf_alpha_q15);
      ecu->sig[i].out.value = 0;
      ecu->sig[i].out.filtered = 0;
      ecu->sig[i].out.quality = RS_Q_INIT;
    }
    ecu->stats.frames_rx = 0U;
    ecu->stats.unknown_id = 0U;
    ecu->stats.crc_errors = 0U;
    ecu->stats.repeated = 0U;
    ecu->stats.lost_frames = 0U;
    ecu->stats.wrong_sequence = 0U;
    ecu->stats.timeouts = 0U;
    ecu->stats.range_errors = 0U;
    ecu->stats.gradient_errors = 0U;
    ecu->stats.queue_overflows = 0U;
    ecu->stats.fault_entries = 0U;
  }
}

bool rs_ecu_rx(rs_ecu_t* ecu, const rs_can_frame_t* frame, uint32_t t_us) {
  bool ok = false;
  if ((ecu != NULL) && (frame != NULL)) {
    const uint32_t head = ecu->head;
    if ((head - ecu->tail) >= RS_ECU_RX_QUEUE_LEN) {
      ecu->stats.queue_overflows++;
    } else {
      rs_rx_entry_t* e = &ecu->queue[head & RS_QUEUE_MASK];
      uint32_t k;
      e->frame.id = frame->id;
      e->frame.dlc = frame->dlc;
      for (k = 0U; k < RS_CAN_MAX_DLC; ++k) {
        e->frame.data[k] = frame->data[k];
      }
      e->t_us = t_us;
      ecu->head = head + 1U; /* publish after the entry is complete */
      ok = true;
    }
  }
  return ok;
}

void rs_ecu_step(rs_ecu_t* ecu, uint32_t now_us) {
  if (ecu != NULL) {
    uint32_t m;
    while (ecu->tail != ecu->head) {
      const uint32_t tail = ecu->tail;
      process(ecu, &ecu->queue[tail & RS_QUEUE_MASK]);
      ecu->tail = tail + 1U;
    }
    for (m = 0U; m < (uint32_t)RS_MSG_COUNT; ++m) {
      rs_msg_state_t* ms = &ecu->msg[m];
      if (ms->seen && ((now_us - ms->last_rx_us) > rs_messages[m].timeout_us)) {
        if (!ms->timed_out) {
          ms->timed_out = true;
          ecu->stats.timeouts++;
        }
        fail_message(ecu, m, true);
      }
    }
  }
}

rs_signal_out_t rs_ecu_signal(const rs_ecu_t* ecu, rs_signal_id_t id) {
  rs_signal_out_t out = {0, 0, RS_Q_INIT};
  if ((ecu != NULL) && ((uint32_t)id < (uint32_t)RS_SIG_COUNT)) {
    out = ecu->sig[id].out;
  }
  return out;
}
