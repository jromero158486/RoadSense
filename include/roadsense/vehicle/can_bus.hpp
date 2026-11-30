#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "roadsense/core/result.hpp"
#include "roadsense/io/oxts.hpp"
#include "rs_ecu/replay.h"

namespace rs::veh {

using LogFrame = rs_log_frame_t;

inline constexpr std::uint32_t kCycleUs = 10'000;  // both messages are sent at 100 Hz
inline constexpr std::uint32_t kDyn2OffsetUs = 5'000;
inline constexpr std::size_t kSignalCount = RS_SIG_COUNT;

/// Physical value of every signal in one 10 ms cycle, before quantisation (SI units).
struct Reference {
  std::uint32_t t_us = 0;
  std::array<double, kSignalCount> value{};  // speed m/s, yaw rate rad/s, accel x/y m/s^2
};

/// The simulated vehicle bus of a drive: VEH_DYN_1 at k*10 ms, VEH_DYN_2 at k*10 ms + 5 ms.
struct BusLog {
  std::int64_t t0_ns = 0;  // recording time of t_us = 0
  std::vector<LogFrame> frames;
  std::vector<Reference> reference;  // one per cycle
};

/// Linearly resamples the 10 Hz OXTS packets to the 100 Hz CAN cycle and encodes them with the
/// C ECU codec and E2E protection (alive counter + CRC). Values beyond the plausible range are
/// saturated by the sender.
[[nodiscard]] Result<BusLog> encode_oxts(std::span<const io::OxtsSample> samples);

/// Plays the samples forwards, backwards, forwards, ... (keeping the original sample spacing)
/// until they span at least min_span_s, so a short drive still hosts a full fault campaign
/// without value discontinuities. Returns the input unchanged if it is long enough.
[[nodiscard]] std::vector<io::OxtsSample> ping_pong(std::span<const io::OxtsSample> samples,
                                                    double min_span_s);

/// SI value -> signal base unit (mm/s, urad/s, mm/s^2) and back.
[[nodiscard]] std::int32_t to_base_units(std::size_t signal, double si);
[[nodiscard]] double to_si(std::size_t signal, std::int32_t base);
[[nodiscard]] const char* signal_name(std::size_t signal);

/// Linux candump log format: "(1317376000.123456) vcan0 1A0#0011223344556677".
[[nodiscard]] std::string to_candump(std::span<const LogFrame> frames, std::int64_t t0_ns,
                                     std::string_view iface = "vcan0");
/// Times are returned relative to the first line.
[[nodiscard]] Result<std::vector<LogFrame>> parse_candump(std::string_view text);

/// C source with `const rs_log_frame_t rs_log[]` and `const uint32_t rs_log_len`, linked into the
/// Cortex-M firmware so it replays exactly the frames the host analysed.
[[nodiscard]] std::string to_c_array(std::span<const LogFrame> frames);

enum class FaultKind : std::uint8_t {
  kBitFlip,        // one bit of the payload inverted       -> CRC error
  kShortLoss,      // 2 consecutive frames lost             -> tolerated, counted as lost
  kTimeout,        // 8 frames lost (80 ms > 50 ms timeout) -> timeout
  kFrozenCounter,  // sender repeats its last frame 3 times -> repeated
  kImplausible,    // value outside the physical range      -> range error
  kValueJump,      // single-frame spike, valid E2E         -> gradient error
};
inline constexpr std::size_t kFaultKindCount = 6;
[[nodiscard]] const char* to_string(FaultKind kind);

struct FaultEvent {
  FaultKind kind = FaultKind::kBitFlip;
  std::uint32_t t_us = 0;
  std::size_t message = 0;  // rs_message_id_t
};

struct FaultPlan {
  std::uint32_t period_us = 500'000;  // one event every 0.5 s, cycling through the kinds
  std::uint32_t first_us = 300'000;
  std::uint32_t seed = 1;
};

struct FaultyLog {
  std::vector<LogFrame> frames;
  std::vector<FaultEvent> events;
};

[[nodiscard]] FaultyLog inject_faults(const BusLog& clean, const FaultPlan& plan = {});

struct SignalError {
  double max_abs = 0.0;  // SI units
  double rms = 0.0;
  std::size_t samples = 0;
};

struct CleanReport {
  rs_replay_result_t replay{};
  std::array<SignalError, kSignalCount> decode_error{};  // ECU value vs unquantised reference
  std::array<SignalError, kSignalCount> filter_error{};  // ECU low-pass vs reference
  std::size_t steps_all_valid = 0;                       // steps where every signal was VALID
};

/// Replays the fault-free bus through the C ECU at its 10 ms task period.
[[nodiscard]] CleanReport analyse_clean(const BusLog& log);

struct FaultKindReport {
  std::size_t injected = 0;
  std::size_t detected = 0;  // matching ECU counter rose within detection_window_us
};

struct FaultReport {
  rs_replay_result_t replay{};
  std::array<FaultKindReport, kFaultKindCount> by_kind{};
  std::size_t injected = 0;
  std::size_t detected = 0;
  std::size_t steps_not_valid = 0;
  bool recovered = false;  // every signal VALID again at the end of the log
};

inline constexpr std::uint32_t kDetectionWindowUs = 100'000;
inline constexpr double kFaultCampaignMinSpanS = 4.0;

[[nodiscard]] FaultReport analyse_faults(const FaultyLog& log);

}  // namespace rs::veh
