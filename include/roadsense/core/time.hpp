#pragma once

#include <compare>
#include <cstdint>
#include <string>

namespace rs {

inline constexpr std::int64_t kNsPerSecond = 1'000'000'000;

/// Nanoseconds since 1970-01-01 00:00:00 on the recording clock. KITTI logs wall-clock time
/// without a zone, so this is a naive (zone-less) instant.
struct Timestamp {
  std::int64_t ns = 0;

  // clang-tidy 14 flags the synthesized "<=> 0" comparison.
  // NOLINTBEGIN(modernize-use-nullptr)
  friend constexpr auto operator<=>(const Timestamp&, const Timestamp&) = default;
  // NOLINTEND(modernize-use-nullptr)
};

/// Calendar fields of a Timestamp; `nanosecond` is in [0, 1e9).
struct CivilTime {
  int year = 1970;
  int month = 1;
  int day = 1;
  int hour = 0;
  int minute = 0;
  int second = 0;
  std::int64_t nanosecond = 0;

  friend bool operator==(const CivilTime&, const CivilTime&) = default;
};

/// Days since 1970-01-01 for a proleptic Gregorian date (H. Hinnant's algorithm).
[[nodiscard]] std::int64_t days_from_civil(int year, int month, int day) noexcept;

[[nodiscard]] Timestamp from_civil(const CivilTime& civil) noexcept;
[[nodiscard]] CivilTime to_civil(Timestamp t) noexcept;

/// "YYYY-MM-DD HH:MM:SS.nnnnnnnnn", the format of KITTI raw timestamps.txt lines.
[[nodiscard]] std::string format_kitti_timestamp(Timestamp t);

[[nodiscard]] constexpr Timestamp add_ns(Timestamp t, std::int64_t delta_ns) noexcept {
  return Timestamp{t.ns + delta_ns};
}

/// Signed difference b - a in seconds.
[[nodiscard]] constexpr double seconds_between(Timestamp a, Timestamp b) noexcept {
  return static_cast<double>(b.ns - a.ns) * 1e-9;
}

/// Rounds seconds to the nearest nanosecond.
[[nodiscard]] std::int64_t seconds_to_ns(double seconds) noexcept;

}  // namespace rs
