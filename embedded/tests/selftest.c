#include "selftest.h"

#include <stdbool.h>
#include <stddef.h>

#include "rs_ecu/can.h"
#include "rs_ecu/crc8.h"
#include "rs_ecu/e2e.h"
#include "rs_ecu/ecu.h"
#include "rs_ecu/filter.h"
#include "rs_ecu/monitor.h"
#include "rs_ecu/replay.h"
#include "rs_ecu/vehicle_can.h"

static uint32_t g_failed_line;

#define CHECK(cond)                         \
  do {                                      \
    if (!(cond) && (g_failed_line == 0U)) { \
      g_failed_line = (uint32_t)__LINE__;   \
    }                                       \
  } while (false)

static rs_ecu_t g_ecu; /* static: the ECU state is too large for a small target stack */

char* rs_fmt_u32(char* buf, uint32_t v) {
  char tmp[11];
  uint32_t n = 0U;
  uint32_t x = v;
  uint32_t i;
  do {
    tmp[n] = (char)('0' + (char)(x % 10U));
    n++;
    x /= 10U;
  } while (x != 0U);
  for (i = 0U; i < n; ++i) {
    buf[i] = tmp[n - 1U - i];
  }
  buf[n] = '\0';
  return buf;
}

char* rs_fmt_hex32(char* buf, uint32_t v) {
  static const char digits[] = "0123456789ABCDEF";
  uint32_t i;
  buf[0] = '0';
  buf[1] = 'x';
  for (i = 0U; i < 8U; ++i) {
    buf[2U + i] = digits[(v >> (28U - (4U * i))) & 0xFU];
  }
  buf[10] = '\0';
  return buf;
}

static rs_can_frame_t blank_frame(uint32_t id) {
  rs_can_frame_t f = {0U, 8U, {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}};
  f.id = id;
  return f;
}

static void test_crc8_check_value(void) {
  static const uint8_t msg[9] = {0x31U, 0x32U, 0x33U, 0x34U, 0x35U, 0x36U, 0x37U, 0x38U, 0x39U};
  CHECK(rs_crc8_j1850(msg, 9U) == 0x4BU); /* SAE J1850 check value of "123456789" */
  CHECK(rs_crc8_j1850(msg, 0U) == 0x00U);
}

static void test_intel_signal(void) {
  const rs_signal_t s = {16U, 16U, RS_ORDER_INTEL, true, 10, 0};
  rs_can_frame_t f = blank_frame(1U);
  int32_t v = 0;
  CHECK(rs_can_encode(&s, 12340, &f) == RS_OK); /* 12.34 m/s -> raw 1234 = 0x04D2 */
  CHECK((f.data[2] == 0xD2U) && (f.data[3] == 0x04U));
  CHECK((rs_can_decode(&s, &f, &v) == RS_OK) && (v == 12340));
  CHECK(rs_can_encode(&s, -50, &f) == RS_OK); /* raw -5 = 0xFFFB */
  CHECK((f.data[2] == 0xFBU) && (f.data[3] == 0xFFU));
  CHECK((rs_can_decode(&s, &f, &v) == RS_OK) && (v == -50));
}

static void test_motorola_signal(void) {
  const rs_signal_t s = {23U, 16U, RS_ORDER_MOTOROLA, true, 1, 0};
  rs_can_frame_t f = blank_frame(1U);
  int32_t v = 0;
  CHECK(rs_can_encode(&s, 0x1234, &f) == RS_OK);
  CHECK((f.data[2] == 0x12U) && (f.data[3] == 0x34U)); /* big endian, MSB in byte 2 */
  CHECK((rs_can_decode(&s, &f, &v) == RS_OK) && (v == 0x1234));
  CHECK(rs_can_encode(&s, -2, &f) == RS_OK);
  CHECK((f.data[2] == 0xFFU) && (f.data[3] == 0xFEU));
  CHECK((rs_can_decode(&s, &f, &v) == RS_OK) && (v == -2));
}

static void test_unaligned_signals(void) {
  const rs_signal_t a = {3U, 11U, RS_ORDER_INTEL, false, 1, 0};
  const rs_signal_t b = {20U, 7U, RS_ORDER_MOTOROLA, false, 1, 0}; /* bits 20..16, 31, 30 */
  rs_can_frame_t f = blank_frame(1U);
  uint32_t raw = 0U;
  CHECK(rs_can_set_raw(&a, f.data, 8U, 0x5A5U) == RS_OK);
  CHECK((rs_can_get_raw(&a, f.data, 8U, &raw) == RS_OK) && (raw == 0x5A5U));
  CHECK(rs_can_set_raw(&b, f.data, 8U, 0x55U) == RS_OK);
  CHECK((rs_can_get_raw(&b, f.data, 8U, &raw) == RS_OK) && (raw == 0x55U));
  CHECK((rs_can_get_raw(&a, f.data, 8U, &raw) == RS_OK) && (raw == 0x5A5U)); /* untouched */
}

static void test_codec_rejects_bad_input(void) {
  const rs_signal_t s = {16U, 16U, RS_ORDER_INTEL, true, 10, 0};
  const rs_signal_t beyond = {60U, 8U, RS_ORDER_INTEL, false, 1, 0};
  const rs_signal_t zero_len = {0U, 0U, RS_ORDER_INTEL, false, 1, 0};
  const rs_signal_t zero_scale = {0U, 8U, RS_ORDER_INTEL, false, 0, 0};
  rs_can_frame_t f = blank_frame(1U);
  int32_t v = 0;
  CHECK(rs_can_encode(&s, 400000, &f) == RS_E_RANGE); /* raw 40000 > int16 */
  CHECK(rs_can_decode(&beyond, &f, &v) == RS_E_ARG);
  CHECK(rs_can_decode(&zero_len, &f, &v) == RS_E_ARG);
  CHECK(rs_can_encode(&zero_scale, 1, &f) == RS_E_ARG);
  CHECK(rs_can_decode(&zero_scale, &f, &v) == RS_E_ARG);
  f.dlc = 3U;
  CHECK(rs_can_decode(&s, &f, &v) == RS_E_ARG); /* signal outside a short frame */
  CHECK(rs_can_decode(&s, NULL, &v) == RS_E_ARG);
}

static void test_e2e_sequence(void) {
  rs_e2e_rx_t st;
  rs_can_frame_t f = blank_frame(RS_MSG_VEH_DYN_1_ID);
  rs_e2e_reset(&st);
  rs_e2e_protect(0xA0U, 5U, &f);
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_INITIAL);
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_REPEATED);
  rs_e2e_protect(0xA0U, 6U, &f);
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_OK);
  rs_e2e_protect(0xA0U, 9U, &f);
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_OK_SOME_LOST);
  rs_e2e_protect(0xA0U, 1U, &f); /* 9 -> 1 wraps: delta 8 */
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_WRONG_SEQUENCE);
  rs_e2e_protect(0xA0U, 2U, &f);
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_OK); /* resynchronised */
}

static void test_e2e_detects_corruption(void) {
  rs_e2e_rx_t st;
  rs_can_frame_t f = blank_frame(RS_MSG_VEH_DYN_1_ID);
  uint32_t byte;
  uint32_t bit;
  uint32_t missed = 0U;
  f.data[4] = 0x5AU;
  rs_e2e_protect(0xA0U, 1U, &f);
  for (byte = 0U; byte < 8U; ++byte) {
    for (bit = 0U; bit < 8U; ++bit) {
      rs_can_frame_t g = f;
      g.data[byte] ^= (uint8_t)(1U << bit);
      rs_e2e_reset(&st);
      if (rs_e2e_check(&st, 0xA0U, 3U, &g) != RS_E2E_ERROR) {
        missed++;
      }
    }
  }
  CHECK(missed == 0U); /* every single-bit error is caught */
  rs_e2e_reset(&st);
  CHECK(rs_e2e_check(&st, 0xA1U, 3U, &f) == RS_E2E_ERROR); /* wrong data ID */
  f.dlc = 7U;
  CHECK(rs_e2e_check(&st, 0xA0U, 3U, &f) == RS_E2E_ERROR);
}

static void test_monitor_debounce(void) {
  const rs_monitor_cfg_t cfg = {-100, 100, 10, 4U, 12U};
  rs_monitor_t m;
  uint32_t i;
  rs_monitor_init(&m);
  CHECK(m.quality == RS_Q_INIT);
  CHECK((rs_monitor_sample(&m, &cfg, 50) == RS_CHECK_PASS) && (m.quality == RS_Q_VALID));
  CHECK(rs_monitor_sample(&m, &cfg, 200) == RS_CHECK_RANGE);
  CHECK((m.quality == RS_Q_DEGRADED) && (m.last_valid == 50));
  CHECK(rs_monitor_sample(&m, &cfg, 70) == RS_CHECK_GRADIENT);
  rs_monitor_fail(&m, &cfg);
  CHECK((m.quality == RS_Q_FAULT) && (m.counter == 12U));
  for (i = 0U; i < 11U; ++i) {
    (void)rs_monitor_sample(&m, &cfg, 50);
  }
  CHECK(m.quality == RS_Q_FAULT); /* hysteresis: held until the counter reaches 0 */
  (void)rs_monitor_sample(&m, &cfg, 50);
  CHECK(m.quality == RS_Q_VALID);
  rs_monitor_reset_reference(&m);
  CHECK(rs_monitor_sample(&m, &cfg, -90) == RS_CHECK_PASS); /* no gradient check after a gap */
}

static void test_lpf_fixed_point(void) {
  rs_lpf_t f;
  int32_t y = 0;
  uint32_t i;
  rs_lpf_init(&f, 6554U);
  CHECK(rs_lpf_step(&f, 1000) == 1000); /* primed with the first sample */
  for (i = 0U; i < 200U; ++i) {
    y = rs_lpf_step(&f, -1000);
  }
  CHECK(y == -1000); /* converges exactly, no limit cycle */
  rs_lpf_init(&f, 6554U);
  (void)rs_lpf_step(&f, 0);
  CHECK(rs_lpf_step(&f, 1000) == 200); /* y1 = 0.2 * 1000 */
  CHECK(rs_div_pow2_round(-3, 1U) == -2);
  CHECK(rs_div_pow2_round(3, 1U) == 2);
  CHECK(rs_lpf_step(&f, 2147483647) <= RS_LPF_INPUT_LIMIT); /* clamped, no overflow */
}

static void send_dyn1(rs_ecu_t* ecu, uint8_t counter, int32_t speed, uint32_t t_us) {
  rs_can_frame_t f = blank_frame(RS_MSG_VEH_DYN_1_ID);
  (void)rs_can_encode(&rs_signals[RS_SIG_SPEED].codec, speed, &f);
  (void)rs_can_encode(&rs_signals[RS_SIG_YAW_RATE].codec, 0, &f);
  rs_e2e_protect(rs_messages[RS_MSG_VEH_DYN_1].data_id, counter, &f);
  (void)rs_ecu_rx(ecu, &f, t_us);
}

static void test_ecu_end_to_end(void) {
  uint32_t t = 0U;
  uint8_t c = 0U;
  uint32_t i;
  rs_ecu_init(&g_ecu);
  for (i = 0U; i < 20U; ++i) {
    t += 10000U;
    send_dyn1(&g_ecu, c, 10000, t);
    c = (uint8_t)((c + 1U) & 0xFU);
    rs_ecu_step(&g_ecu, t);
  }
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).quality == RS_Q_VALID);
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).value == 10000);
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_ACCEL_X).quality == RS_Q_INIT); /* DYN_2 never sent */
  for (i = 0U; i < 10U; ++i) { /* 10 frames lost on the bus: 100 ms without reception */
    t += 10000U;
    c = (uint8_t)((c + 1U) & 0xFU);
    rs_ecu_step(&g_ecu, t);
  }
  CHECK(g_ecu.stats.timeouts == 1U);
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).quality == RS_Q_FAULT);
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).value == 10000); /* substitute = last valid */
  for (i = 0U; i < 20U; ++i) {
    t += 10000U;
    send_dyn1(&g_ecu, c, 12000, t);
    c = (uint8_t)((c + 1U) & 0xFU);
    rs_ecu_step(&g_ecu, t);
  }
  CHECK(g_ecu.stats.wrong_sequence == 1U); /* counter jumped over the gap */
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).quality == RS_Q_VALID);
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).value == 12000); /* no gradient error after the gap */
  CHECK((g_ecu.stats.gradient_errors == 0U) &&
        (g_ecu.stats.fault_entries == 2U)); /* speed + yaw rate */
}

static void test_ecu_queue_overflow(void) {
  uint32_t i;
  rs_ecu_init(&g_ecu);
  for (i = 0U; i < (RS_ECU_RX_QUEUE_LEN + 3U); ++i) {
    send_dyn1(&g_ecu, (uint8_t)(i & 0xFU), 1000, 1000U);
  }
  CHECK(g_ecu.stats.queue_overflows == 3U);
  rs_ecu_step(&g_ecu, 2000U);
  CHECK(g_ecu.stats.frames_rx == RS_ECU_RX_QUEUE_LEN);
  CHECK(g_ecu.head == g_ecu.tail);
}

static void test_ecu_unknown_and_corrupt(void) {
  rs_can_frame_t f = blank_frame(0x7FFU);
  rs_ecu_init(&g_ecu);
  (void)rs_ecu_rx(&g_ecu, &f, 10U);
  send_dyn1(&g_ecu, 0U, 1000, 20U);
  f = blank_frame(RS_MSG_VEH_DYN_1_ID); /* CRC 0 does not match */
  (void)rs_ecu_rx(&g_ecu, &f, 30U);
  rs_ecu_step(&g_ecu, 40U);
  CHECK((g_ecu.stats.unknown_id == 1U) && (g_ecu.stats.crc_errors == 1U));
  CHECK(rs_ecu_signal(&g_ecu, RS_SIG_SPEED).quality == RS_Q_DEGRADED);
}

static void test_replay_deterministic(void) {
  rs_log_frame_t log[40];
  rs_replay_result_t a;
  rs_replay_result_t b;
  uint32_t i;
  for (i = 0U; i < 40U; ++i) {
    rs_can_frame_t f = blank_frame(RS_MSG_VEH_DYN_1_ID);
    uint32_t k;
    (void)rs_can_encode(&rs_signals[RS_SIG_SPEED].codec, (int32_t)(i * 50U), &f);
    rs_e2e_protect(rs_messages[RS_MSG_VEH_DYN_1].data_id, (uint8_t)(i & 0xFU), &f);
    log[i].t_us = 10000U * i;
    log[i].id = f.id;
    log[i].dlc = f.dlc;
    for (k = 0U; k < 8U; ++k) {
      log[i].data[k] = f.data[k];
    }
  }
  rs_ecu_init(&g_ecu);
  rs_replay(&g_ecu, log, 40U, 10000U, NULL, NULL, &a);
  rs_ecu_init(&g_ecu);
  rs_replay(&g_ecu, log, 40U, 10000U, NULL, NULL, &b);
  CHECK((a.checksum == b.checksum) && (a.steps == 39U) && (a.stats.frames_rx == 40U));
  CHECK((a.stats.crc_errors + a.stats.gradient_errors + a.stats.timeouts) == 0U);
}

typedef struct {
  const char* name;
  void (*fn)(void);
} rs_test_t;

static const rs_test_t k_tests[] = {
    {"crc8_check_value", test_crc8_check_value},
    {"intel_signal", test_intel_signal},
    {"motorola_signal", test_motorola_signal},
    {"unaligned_signals", test_unaligned_signals},
    {"codec_rejects_bad_input", test_codec_rejects_bad_input},
    {"e2e_sequence", test_e2e_sequence},
    {"e2e_detects_corruption", test_e2e_detects_corruption},
    {"monitor_debounce", test_monitor_debounce},
    {"lpf_fixed_point", test_lpf_fixed_point},
    {"ecu_end_to_end", test_ecu_end_to_end},
    {"ecu_queue_overflow", test_ecu_queue_overflow},
    {"ecu_unknown_and_corrupt", test_ecu_unknown_and_corrupt},
    {"replay_deterministic", test_replay_deterministic},
};

uint32_t rs_selftest_count(void) { return (uint32_t)(sizeof(k_tests) / sizeof(k_tests[0])); }

static void print2(rs_print_fn print, char* line, const char* a, const char* b) {
  uint32_t n = 0U;
  uint32_t i;
  for (i = 0U; (a[i] != '\0') && (n < 95U); ++i) {
    line[n] = a[i];
    n++;
  }
  for (i = 0U; (b[i] != '\0') && (n < 95U); ++i) {
    line[n] = b[i];
    n++;
  }
  line[n] = '\0';
  print(line);
}

uint32_t rs_selftest_run(rs_print_fn print) {
  uint32_t failed = 0U;
  uint32_t i;
  char line[96];
  char num[12];
  for (i = 0U; i < rs_selftest_count(); ++i) {
    g_failed_line = 0U;
    k_tests[i].fn();
    if (g_failed_line == 0U) {
      print2(print, line, "PASS ", k_tests[i].name);
    } else {
      char name[64];
      uint32_t n = 0U;
      uint32_t k;
      for (k = 0U; (k_tests[i].name[k] != '\0') && (n < 50U); ++k) {
        name[n] = k_tests[i].name[k];
        n++;
      }
      name[n] = '\0';
      print2(print, line, "FAIL ", name);
      print2(print, line, "  at line ", rs_fmt_u32(num, g_failed_line));
      failed++;
    }
  }
  return failed;
}
