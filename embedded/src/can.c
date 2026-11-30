#include "rs_ecu/can.h"

#include <stddef.h>

#include "rs_ecu_config.h"

#define RS_BITS_PER_BYTE 8U

static uint32_t next_bit(rs_byte_order_t order, uint32_t bit) {
  uint32_t next;
  if (order == RS_ORDER_INTEL) {
    next = bit + 1U;
  } else if ((bit % RS_BITS_PER_BYTE) == 0U) {
    next = bit + 15U; /* Motorola: continue at the MSB of the next byte */
  } else {
    next = bit - 1U;
  }
  return next;
}

static bool valid_signal(const rs_signal_t* sig, uint8_t dlc) {
  return (sig != NULL) && (sig->length >= 1U) && (sig->length <= 32U) && (sig->scale != 0) &&
         (dlc <= RS_CAN_MAX_DLC);
}

rs_status_t rs_can_get_raw(const rs_signal_t* sig, const uint8_t* data, uint8_t dlc,
                           uint32_t* raw) {
  rs_status_t status = RS_OK;
  if ((!valid_signal(sig, dlc)) || (data == NULL) || (raw == NULL)) {
    status = RS_E_ARG;
  } else {
    const uint32_t nbits = (uint32_t)dlc * RS_BITS_PER_BYTE;
    uint32_t bit = sig->start_bit;
    uint32_t value = 0U;
    uint32_t i;
    for (i = 0U; (i < sig->length) && (status == RS_OK); ++i) {
      if (bit >= nbits) {
        status = RS_E_ARG;
      } else {
        const uint32_t b =
            ((uint32_t)data[bit / RS_BITS_PER_BYTE] >> (bit % RS_BITS_PER_BYTE)) & 1U;
        if (sig->order == RS_ORDER_INTEL) {
          value |= b << i;
        } else {
          value = (value << 1U) | b;
        }
        bit = next_bit(sig->order, bit);
      }
    }
    if (status == RS_OK) {
      *raw = value;
    }
  }
  return status;
}

rs_status_t rs_can_set_raw(const rs_signal_t* sig, uint8_t* data, uint8_t dlc, uint32_t raw) {
  rs_status_t status = RS_OK;
  if ((!valid_signal(sig, dlc)) || (data == NULL)) {
    status = RS_E_ARG;
  } else {
    const uint32_t nbits = (uint32_t)dlc * RS_BITS_PER_BYTE;
    uint32_t bit = sig->start_bit;
    uint32_t i;
    for (i = 0U; (i < sig->length) && (status == RS_OK); ++i) {
      if (bit >= nbits) {
        status = RS_E_ARG;
      } else {
        const uint32_t src = (sig->order == RS_ORDER_INTEL) ? i : ((uint32_t)sig->length - 1U - i);
        const uint8_t mask = (uint8_t)(1U << (bit % RS_BITS_PER_BYTE));
        if (((raw >> src) & 1U) != 0U) {
          data[bit / RS_BITS_PER_BYTE] |= mask;
        } else {
          data[bit / RS_BITS_PER_BYTE] &= (uint8_t)(~mask);
        }
        bit = next_bit(sig->order, bit);
      }
    }
  }
  return status;
}

rs_status_t rs_can_decode(const rs_signal_t* sig, const rs_can_frame_t* frame, int32_t* phys) {
  rs_status_t status = RS_E_ARG;
  uint32_t raw = 0U;
  if ((frame != NULL) && (phys != NULL)) {
    status = rs_can_get_raw(sig, frame->data, frame->dlc, &raw);
  }
  if (status == RS_OK) {
    int64_t value = (int64_t)raw;
    if (sig->is_signed && (sig->length < 32U) && (((raw >> (sig->length - 1U)) & 1U) != 0U)) {
      const uint64_t sign_span = (uint64_t)1U << sig->length;
      value -= (int64_t)sign_span;
    } else if (sig->is_signed && (sig->length == 32U)) {
      value = (int64_t)(int32_t)raw;
    } else {
      /* unsigned: value is already the raw field */
    }
    value = (value * (int64_t)sig->scale) + (int64_t)sig->offset;
    if ((value < (int64_t)INT32_MIN) || (value > (int64_t)INT32_MAX)) {
      status = RS_E_RANGE;
    } else {
      *phys = (int32_t)value;
    }
  }
  return status;
}

rs_status_t rs_can_encode(const rs_signal_t* sig, int32_t phys, rs_can_frame_t* frame) {
  rs_status_t status = RS_OK;
  if ((frame == NULL) || (!valid_signal(sig, frame->dlc))) {
    status = RS_E_ARG;
  } else {
    const int64_t diff = (int64_t)phys - (int64_t)sig->offset;
    const int64_t scale = (int64_t)sig->scale;
    const int64_t mag = (diff < 0) ? -diff : diff;
    const int64_t abs_scale = (scale < 0) ? -scale : scale;
    /* round half away from zero; |diff| < 2^33 so the 32-bit quotient path is exact */
    /* valid_signal() rejects zero scale; cppcheck 2.13 loses that constraint after the cast. */
    /* cppcheck-suppress zerodivcond */
    const int64_t q_mag = (mag + (abs_scale / 2)) / abs_scale;
    const int64_t q = (((diff < 0) != (scale < 0)) ? -q_mag : q_mag);
    const uint64_t uspan = (uint64_t)1U << sig->length;
    const int64_t span = (int64_t)uspan;
    const int64_t lo = sig->is_signed ? -(span / 2) : 0;
    const int64_t hi = sig->is_signed ? ((span / 2) - 1) : (span - 1);
    if ((q < lo) || (q > hi)) {
      status = RS_E_RANGE;
    } else {
      const uint64_t field = (uint64_t)q & (uspan - 1U);
      const uint32_t raw = (uint32_t)field;
      status = rs_can_set_raw(sig, frame->data, frame->dlc, raw);
    }
  }
  return status;
}
