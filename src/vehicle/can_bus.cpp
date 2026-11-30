#include "roadsense/vehicle/can_bus.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <utility>

#include "rs_ecu/e2e.h"
#include "rs_ecu/ecu.h"
#include "rs_ecu/vehicle_can.h"

namespace rs::veh {
namespace {

// Base units per SI unit: mm/s, urad/s, mm/s^2, mm/s^2.
constexpr std::array<double, kSignalCount> kBasePerSi = {1e3, 1e6, 1e3, 1e3};
constexpr std::array<const char*, kSignalCount> kSignalNames = {"speed", "yaw_rate", "accel_x",
                                                                "accel_y"};

double lerp(double a, double b, double w) { return a + ((b - a) * w); }

std::array<double, kSignalCount> signals_of(const io::OxtsPacket& p) {
  return {p.vf, p.wz, p.ax, p.ay};
}

std::int32_t saturate(std::size_t s, std::int32_t v) {
  const rs_monitor_cfg_t& m = rs_signals[s].monitor;
  return std::clamp(v, m.min, m.max);
}

LogFrame to_log(const rs_can_frame_t& f, std::uint32_t t_us) {
  LogFrame l{};
  l.t_us = t_us;
  l.id = f.id;
  l.dlc = f.dlc;
  std::copy(std::begin(f.data), std::end(f.data), std::begin(l.data));
  return l;
}

rs_can_frame_t to_can(const LogFrame& l) {
  rs_can_frame_t f{};
  f.id = l.id;
  f.dlc = l.dlc;
  std::copy(std::begin(l.data), std::end(l.data), std::begin(f.data));
  return f;
}

std::size_t message_of(const LogFrame& f) { return rs_message_index(f.id); }

void reprotect(LogFrame& l) {
  rs_can_frame_t f = to_can(l);
  const std::size_t m = message_of(l);
  rs_e2e_protect(rs_messages[m].data_id, static_cast<std::uint8_t>(f.data[1] & RS_E2E_COUNTER_MASK),
                 &f);
  l = to_log(f, l.t_us);
}

void set_signal(LogFrame& l, std::size_t s, std::int32_t base) {
  rs_can_frame_t f = to_can(l);
  (void)rs_can_encode(&rs_signals[s].codec, base, &f);
  l = to_log(f, l.t_us);
  reprotect(l);
}

std::int32_t get_signal(const LogFrame& l, std::size_t s) {
  const rs_can_frame_t f = to_can(l);
  std::int32_t v = 0;
  (void)rs_can_decode(&rs_signals[s].codec, &f, &v);
  return v;
}

std::size_t first_signal_of(std::size_t message) {
  for (std::size_t s = 0; s < kSignalCount; ++s) {
    if (static_cast<std::size_t>(rs_signals[s].message) == message) {
      return s;
    }
  }
  return 0;
}

void accumulate(SignalError& e, double err) {
  e.max_abs = std::max(e.max_abs, std::abs(err));
  e.rms += err * err;
  e.samples++;
}

void finish(SignalError& e) {
  e.rms = e.samples > 0 ? std::sqrt(e.rms / static_cast<double>(e.samples)) : 0.0;
}

// Cycle of the newest frame of `message` received at task time now_us, if any.
bool cycle_at(std::size_t message, std::uint32_t now_us, std::size_t cycles, std::size_t& out) {
  const std::uint32_t offset = message == RS_MSG_VEH_DYN_2 ? kDyn2OffsetUs : 0U;
  if (now_us < offset) {
    return false;
  }
  out = std::min<std::size_t>((now_us - offset) / kCycleUs, cycles - 1);
  return true;
}

struct CleanCtx {
  const BusLog* log = nullptr;
  CleanReport* report = nullptr;
};

void clean_hook(void* ctx, const rs_ecu_t* ecu, std::uint32_t now_us) {
  auto* c = static_cast<CleanCtx*>(ctx);
  bool all_valid = true;
  for (std::size_t s = 0; s < kSignalCount; ++s) {
    const rs_signal_out_t o = rs_ecu_signal(ecu, static_cast<rs_signal_id_t>(s));
    all_valid = all_valid && o.quality == RS_Q_VALID;
    std::size_t k = 0;
    if (o.quality == RS_Q_VALID && cycle_at(static_cast<std::size_t>(rs_signals[s].message), now_us,
                                            c->log->reference.size(), k)) {
      const double ref = c->log->reference[k].value[s];
      accumulate(c->report->decode_error[s], to_si(s, o.value) - ref);
      accumulate(c->report->filter_error[s], to_si(s, o.filtered) - ref);
    }
  }
  if (all_valid) {
    c->report->steps_all_valid++;
  }
}

std::uint32_t counter_for(const rs_ecu_stats_t& st, FaultKind kind) {
  switch (kind) {
    case FaultKind::kBitFlip:
      return st.crc_errors;
    case FaultKind::kShortLoss:
      return st.lost_frames;
    case FaultKind::kTimeout:
      return st.timeouts;
    case FaultKind::kFrozenCounter:
      return st.repeated;
    case FaultKind::kImplausible:
      return st.range_errors;
    case FaultKind::kValueJump:
      return st.gradient_errors;
  }
  return 0;
}

struct StepRecord {
  std::uint32_t now_us = 0;
  rs_ecu_stats_t stats{};
  bool all_valid = false;
};

void fault_hook(void* ctx, const rs_ecu_t* ecu, std::uint32_t now_us) {
  auto* steps = static_cast<std::vector<StepRecord>*>(ctx);
  StepRecord r{now_us, ecu->stats, true};
  for (std::size_t s = 0; s < kSignalCount; ++s) {
    r.all_valid =
        r.all_valid && rs_ecu_signal(ecu, static_cast<rs_signal_id_t>(s)).quality == RS_Q_VALID;
  }
  steps->push_back(r);
}

}  // namespace

std::int32_t to_base_units(std::size_t signal, double si) {
  return static_cast<std::int32_t>(std::lround(si * kBasePerSi.at(signal)));
}

double to_si(std::size_t signal, std::int32_t base) {
  return static_cast<double>(base) / kBasePerSi.at(signal);
}

const char* signal_name(std::size_t signal) { return kSignalNames.at(signal); }

const char* to_string(FaultKind kind) {
  switch (kind) {
    case FaultKind::kBitFlip:
      return "bit_flip";
    case FaultKind::kShortLoss:
      return "short_loss";
    case FaultKind::kTimeout:
      return "timeout";
    case FaultKind::kFrozenCounter:
      return "frozen_counter";
    case FaultKind::kImplausible:
      return "implausible";
    case FaultKind::kValueJump:
      return "value_jump";
  }
  return "?";
}

std::vector<io::OxtsSample> ping_pong(std::span<const io::OxtsSample> samples, double min_span_s) {
  std::vector<io::OxtsSample> out(samples.begin(), samples.end());
  if (samples.size() < 2) {
    return out;
  }
  const auto min_span_ns = static_cast<std::int64_t>(min_span_s * 1e9);
  bool backwards = true;
  while (out.back().t.ns - out.front().t.ns < min_span_ns) {
    for (std::size_t j = 1; j < samples.size(); ++j) {
      const std::size_t i = backwards ? samples.size() - 1 - j : j;
      const std::size_t prev = backwards ? i + 1 : i - 1;
      io::OxtsSample s = samples[i];
      s.t.ns = out.back().t.ns + std::abs(samples[i].t.ns - samples[prev].t.ns);
      out.push_back(s);
    }
    backwards = !backwards;
  }
  return out;
}

Result<BusLog> encode_oxts(std::span<const io::OxtsSample> samples) {
  if (samples.size() < 2) {
    return make_error(ErrorCode::kInvalidArgument, "CAN encoding needs at least 2 OXTS packets");
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    if (samples[i].t.ns <= samples[i - 1].t.ns) {
      return make_error(ErrorCode::kInconsistent, "OXTS timestamps are not strictly increasing");
    }
  }
  BusLog log;
  log.t0_ns = samples.front().t.ns;
  const std::int64_t span_us = (samples.back().t.ns - log.t0_ns) / 1000;
  const std::size_t cycles = static_cast<std::size_t>(span_us / kCycleUs) + 1;
  log.frames.reserve(2 * cycles);
  log.reference.reserve(cycles);
  std::size_t seg = 0;
  for (std::size_t k = 0; k < cycles; ++k) {
    const auto t_us = static_cast<std::uint32_t>(k * kCycleUs);
    const std::int64_t t_ns = log.t0_ns + (static_cast<std::int64_t>(t_us) * 1000);
    while (seg + 2 < samples.size() && samples[seg + 1].t.ns <= t_ns) {
      ++seg;
    }
    const auto& a = samples[seg];
    const auto& b = samples[seg + 1];
    const double w = std::clamp(
        static_cast<double>(t_ns - a.t.ns) / static_cast<double>(b.t.ns - a.t.ns), 0.0, 1.0);
    Reference ref{t_us, {}};
    const auto va = signals_of(a.packet);
    const auto vb = signals_of(b.packet);
    for (std::size_t s = 0; s < kSignalCount; ++s) {
      ref.value[s] = lerp(va[s], vb[s], w);
    }
    log.reference.push_back(ref);
    const auto counter = static_cast<std::uint8_t>(k & RS_E2E_COUNTER_MASK);
    for (std::size_t m = 0; m < RS_MSG_COUNT; ++m) {
      rs_can_frame_t f{};
      f.id = rs_messages[m].can_id;
      f.dlc = rs_messages[m].dlc;
      for (std::size_t s = 0; s < kSignalCount; ++s) {
        if (static_cast<std::size_t>(rs_signals[s].message) == m) {
          const std::int32_t base = saturate(s, to_base_units(s, ref.value[s]));
          if (rs_can_encode(&rs_signals[s].codec, base, &f) != RS_OK) {
            return make_error(ErrorCode::kOutOfRange,
                              std::string("cannot encode ") + signal_name(s));
          }
        }
      }
      rs_e2e_protect(rs_messages[m].data_id, counter, &f);
      log.frames.push_back(to_log(f, t_us + (m == RS_MSG_VEH_DYN_2 ? kDyn2OffsetUs : 0U)));
    }
  }
  return log;
}

std::string to_candump(std::span<const LogFrame> frames, std::int64_t t0_ns,
                       std::string_view iface) {
  std::string out;
  out.reserve(frames.size() * 48);
  char line[96];
  for (const auto& f : frames) {
    const std::int64_t us = (t0_ns / 1000) + f.t_us;
    int n = std::snprintf(line, sizeof line, "(%lld.%06lld) %.*s %03X#",
                          static_cast<long long>(us / 1'000'000),
                          static_cast<long long>(us % 1'000'000), static_cast<int>(iface.size()),
                          iface.data(), static_cast<unsigned>(f.id));
    out.append(line, static_cast<std::size_t>(n));
    for (std::size_t i = 0; i < f.dlc; ++i) {
      n = std::snprintf(line, sizeof line, "%02X", static_cast<unsigned>(f.data[i]));
      out.append(line, static_cast<std::size_t>(n));
    }
    out.push_back('\n');
  }
  return out;
}

Result<std::vector<LogFrame>> parse_candump(std::string_view text) {
  std::vector<LogFrame> frames;
  std::int64_t first_us = -1;
  std::size_t line_no = 0;
  std::size_t pos = 0;
  while (pos < text.size()) {
    const std::size_t end = std::min(text.find('\n', pos), text.size());
    const std::string line(text.substr(pos, end - pos));
    pos = end + 1;
    ++line_no;
    if (line.empty()) {
      continue;
    }
    long long sec = 0;
    long long usec = 0;
    char iface[32];
    char payload[64];
    unsigned id = 0;
    int consumed = 0;
    if (std::sscanf(line.c_str(), "(%lld.%6lld) %31s %x#%63s%n", &sec, &usec, iface, &id, payload,
                    &consumed) != 5 ||
        static_cast<std::size_t>(consumed) != line.size()) {
      return make_error(ErrorCode::kParse, "not a candump line", {}, line_no);
    }
    const std::string hex(payload);
    if (hex.size() % 2 != 0 || hex.size() > 2 * std::size_t{RS_CAN_MAX_DLC} || id > 0x7FFU) {
      return make_error(ErrorCode::kParse, "bad CAN identifier or payload", {}, line_no);
    }
    LogFrame f{};
    f.id = id;
    f.dlc = static_cast<std::uint8_t>(hex.size() / 2);
    for (std::size_t i = 0; i < f.dlc; ++i) {
      unsigned byte = 0;
      if (std::sscanf(hex.c_str() + (2 * i), "%2x", &byte) != 1) {
        return make_error(ErrorCode::kParse, "bad payload byte", {}, line_no);
      }
      f.data[i] = static_cast<std::uint8_t>(byte);
    }
    const std::int64_t t_us = (static_cast<std::int64_t>(sec) * 1'000'000) + usec;
    if (first_us < 0) {
      first_us = t_us;
    }
    if (t_us < first_us || (!frames.empty() && t_us - first_us < frames.back().t_us)) {
      return make_error(ErrorCode::kInconsistent, "timestamps go backwards", {}, line_no);
    }
    f.t_us = static_cast<std::uint32_t>(t_us - first_us);
    frames.push_back(f);
  }
  return frames;
}

std::string to_c_array(std::span<const LogFrame> frames) {
  std::string out =
      "/* Generated by `roadsense can --c-array`; do not edit. */\n"
      "#include \"rs_ecu/replay.h\"\n\n"
      "const rs_log_frame_t rs_log[] = {\n";
  char line[160];
  for (const auto& f : frames) {
    const int n = std::snprintf(
        line, sizeof line,
        "    {%uU, 0x%03XU, %uU, {0x%02XU, 0x%02XU, 0x%02XU, 0x%02XU, 0x%02XU, 0x%02XU, 0x%02XU, "
        "0x%02XU}},\n",
        static_cast<unsigned>(f.t_us), static_cast<unsigned>(f.id), static_cast<unsigned>(f.dlc),
        static_cast<unsigned>(f.data[0]), static_cast<unsigned>(f.data[1]),
        static_cast<unsigned>(f.data[2]), static_cast<unsigned>(f.data[3]),
        static_cast<unsigned>(f.data[4]), static_cast<unsigned>(f.data[5]),
        static_cast<unsigned>(f.data[6]), static_cast<unsigned>(f.data[7]));
    out.append(line, static_cast<std::size_t>(n));
  }
  if (frames.empty()) {
    out += "    {0U, 0U, 0U, {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}},\n";
  }
  out += "};\nconst uint32_t rs_log_len = " + std::to_string(frames.size()) + "U;\n";
  return out;
}

FaultyLog inject_faults(const BusLog& clean, const FaultPlan& plan) {
  FaultyLog out;
  std::vector<LogFrame> frames = clean.frames;
  std::vector<bool> keep(frames.size(), true);
  std::mt19937 rng(plan.seed);
  const std::uint32_t end_us = clean.frames.empty() ? 0U : clean.frames.back().t_us;
  std::size_t n = 0;
  // Leave the last 0.3 s fault-free so the ECU can show recovery.
  for (std::uint32_t t = plan.first_us; t + 300'000 <= end_us; t += plan.period_us, ++n) {
    const FaultEvent ev{static_cast<FaultKind>(n % kFaultKindCount), t, (n / kFaultKindCount) % 2};
    auto it = std::find_if(frames.begin(), frames.end(), [&](const LogFrame& f) {
      return f.t_us >= t && message_of(f) == ev.message;
    });
    if (it == frames.end()) {
      break;
    }
    std::vector<std::size_t> idx;  // the next frames of this message, starting at the event
    for (auto j = static_cast<std::size_t>(it - frames.begin());
         j < frames.size() && idx.size() < 9; ++j) {
      if (message_of(frames[j]) == ev.message) {
        idx.push_back(j);
      }
    }
    if (idx.size() < 9) {
      break;
    }
    const std::size_t sig = first_signal_of(ev.message);
    switch (ev.kind) {
      case FaultKind::kBitFlip: {
        std::uniform_int_distribution<unsigned> bit(0, 63);
        const unsigned b = bit(rng);
        frames[idx[0]].data[b / 8] ^= static_cast<std::uint8_t>(1U << (b % 8));
        break;
      }
      case FaultKind::kShortLoss:
        keep[idx[0]] = keep[idx[1]] = false;
        break;
      case FaultKind::kTimeout:
        for (std::size_t j = 0; j < 8; ++j) {
          keep[idx[j]] = false;
        }
        break;
      case FaultKind::kFrozenCounter: {
        const LogFrame& prev = frames[idx[0] - 2];  // previous frame of the same message
        for (std::size_t j = 0; j < 3; ++j) {
          const std::uint32_t t_us = frames[idx[j]].t_us;
          frames[idx[j]] = prev;
          frames[idx[j]].t_us = t_us;
        }
        break;
      }
      case FaultKind::kImplausible:
        set_signal(frames[idx[0]], sig,
                   rs_signals[sig].monitor.max + (rs_signals[sig].monitor.max / 2));
        break;
      case FaultKind::kValueJump:
        set_signal(
            frames[idx[0]], sig,
            get_signal(frames[idx[0]], sig) + (get_signal(frames[idx[0]], sig) > 0 ? -1 : 1) * 3 *
                                                  rs_signals[sig].monitor.max_step);
        break;
    }
    out.events.push_back(ev);
  }
  for (std::size_t j = 0; j < frames.size(); ++j) {
    if (keep[j]) {
      out.frames.push_back(frames[j]);
    }
  }
  return out;
}

CleanReport analyse_clean(const BusLog& log) {
  CleanReport report;
  static rs_ecu_t ecu;  // ~1 KiB of ECU state, like the firmware's .bss
  rs_ecu_init(&ecu);
  CleanCtx ctx{&log, &report};
  rs_replay(&ecu, log.frames.data(), static_cast<std::uint32_t>(log.frames.size()), kCycleUs,
            clean_hook, &ctx, &report.replay);
  for (auto& e : report.decode_error) {
    finish(e);
  }
  for (auto& e : report.filter_error) {
    finish(e);
  }
  return report;
}

FaultReport analyse_faults(const FaultyLog& log) {
  FaultReport report;
  static rs_ecu_t ecu;
  rs_ecu_init(&ecu);
  std::vector<StepRecord> steps;
  rs_replay(&ecu, log.frames.data(), static_cast<std::uint32_t>(log.frames.size()), kCycleUs,
            fault_hook, &steps, &report.replay);
  for (const auto& ev : log.events) {
    auto& k = report.by_kind[static_cast<std::size_t>(ev.kind)];
    k.injected++;
    report.injected++;
    std::uint32_t before = 0;
    bool detected = false;
    for (const auto& s : steps) {
      if (s.now_us < ev.t_us) {
        before = counter_for(s.stats, ev.kind);
      } else if (s.now_us <= ev.t_us + kDetectionWindowUs) {
        detected = detected || counter_for(s.stats, ev.kind) > before;
      }
    }
    if (detected) {
      k.detected++;
      report.detected++;
    }
  }
  for (const auto& s : steps) {
    report.steps_not_valid += s.all_valid ? 0 : 1;
  }
  report.recovered = !steps.empty() && steps.back().all_valid;
  return report;
}

}  // namespace rs::veh
