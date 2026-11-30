#pragma once

#include <filesystem>
#include <string_view>
#include <vector>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"

namespace rs::io {

/// Parses "YYYY-MM-DD HH:MM:SS.f" with 1..9 fractional digits (KITTI always writes 9).
/// Bad syntax -> kParse; impossible calendar/clock fields (month 13, Feb 30, 24:00) -> kOutOfRange.
[[nodiscard]] Result<Timestamp> parse_kitti_timestamp(std::string_view text);

enum class TimeOrder {
  kStrictlyIncreasing,  // default: every KITTI sensor stream
  kNonDecreasing,
  kAny,  // only syntax is checked (for diagnostics on broken logs)
};

struct TimestampReadOptions {
  TimeOrder order = TimeOrder::kStrictlyIncreasing;
};

/// Reads a KITTI timestamps.txt: one timestamp per line. Blank lines -> kMissing (KITTI uses one
/// line per data file, so a hole would silently shift every following frame); order violations
/// -> kInconsistent. Errors carry the 1-based line number.
[[nodiscard]] Result<std::vector<Timestamp>> parse_timestamps(
    std::string_view text, const std::string& path = {}, const TimestampReadOptions& opts = {});
[[nodiscard]] Result<std::vector<Timestamp>> read_timestamps(const std::filesystem::path& path,
                                                             const TimestampReadOptions& opts = {});

}  // namespace rs::io
