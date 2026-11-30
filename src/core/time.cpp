#include "roadsense/core/time.hpp"

#include <cmath>

#include <fmt/format.h>

namespace rs {
namespace {

constexpr std::int64_t kNsPerDay = 86'400 * kNsPerSecond;

std::int64_t floor_div(std::int64_t a, std::int64_t b) noexcept {
  const std::int64_t q = a / b;
  return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
}

void civil_from_days(std::int64_t z, int& year, int& month, int& day) noexcept {
  z += 719'468;
  const std::int64_t era = floor_div(z, 146'097);
  const std::int64_t doe = z - era * 146'097;
  const std::int64_t yoe = (doe - doe / 1'460 + doe / 36'524 - doe / 146'096) / 365;
  const std::int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const std::int64_t mp = (5 * doy + 2) / 153;
  const std::int64_t d = doy - (153 * mp + 2) / 5 + 1;
  const std::int64_t m = mp < 10 ? mp + 3 : mp - 9;
  const std::int64_t y = yoe + era * 400 + (m <= 2 ? 1 : 0);
  year = static_cast<int>(y);
  month = static_cast<int>(m);
  day = static_cast<int>(d);
}

}  // namespace

std::int64_t days_from_civil(int year, int month, int day) noexcept {
  std::int64_t y = year;
  if (month <= 2) {
    --y;
  }
  const std::int64_t era = floor_div(y, 400);
  const std::int64_t yoe = y - era * 400;
  const std::int64_t mp = month > 2 ? month - 3 : month + 9;
  const std::int64_t doy = (153 * mp + 2) / 5 + day - 1;
  const std::int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146'097 + doe - 719'468;
}

Timestamp from_civil(const CivilTime& c) noexcept {
  const std::int64_t days = days_from_civil(c.year, c.month, c.day);
  const std::int64_t secs = static_cast<std::int64_t>(c.hour) * 3'600 +
                            static_cast<std::int64_t>(c.minute) * 60 + c.second;
  return Timestamp{days * kNsPerDay + secs * kNsPerSecond + c.nanosecond};
}

CivilTime to_civil(Timestamp t) noexcept {
  const std::int64_t days = floor_div(t.ns, kNsPerDay);
  std::int64_t rem = t.ns - days * kNsPerDay;
  CivilTime c;
  civil_from_days(days, c.year, c.month, c.day);
  const std::int64_t secs = rem / kNsPerSecond;
  rem -= secs * kNsPerSecond;
  c.hour = static_cast<int>(secs / 3'600);
  c.minute = static_cast<int>((secs / 60) % 60);
  c.second = static_cast<int>(secs % 60);
  c.nanosecond = rem;
  return c;
}

std::string format_kitti_timestamp(Timestamp t) {
  const CivilTime c = to_civil(t);
  return fmt::format("{:04d}-{:02d}-{:02d} {:02d}:{:02d}:{:02d}.{:09d}", c.year, c.month, c.day,
                     c.hour, c.minute, c.second, c.nanosecond);
}

std::int64_t seconds_to_ns(double seconds) noexcept {
  return std::llround(seconds * static_cast<double>(kNsPerSecond));
}

}  // namespace rs
