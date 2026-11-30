#include "roadsense/io/timestamps.hpp"

#include <array>

#include <fmt/format.h>

#include "roadsense/io/text.hpp"

namespace rs::io {
namespace {

bool is_digit(char c) noexcept { return c >= '0' && c <= '9'; }

/// Parses exactly `n` digits at s[pos..pos+n).
bool digits(std::string_view s, std::size_t pos, std::size_t n, int& out) noexcept {
  if (pos + n > s.size()) {
    return false;
  }
  int v = 0;
  for (std::size_t i = pos; i < pos + n; ++i) {
    if (!is_digit(s[i])) {
      return false;
    }
    v = v * 10 + (s[i] - '0');
  }
  out = v;
  return true;
}

bool is_leap(int y) noexcept { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

int days_in_month(int y, int m) noexcept {
  constexpr std::array<int, 12> kDays = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return (m == 2 && is_leap(y)) ? 29 : kDays.at(static_cast<std::size_t>(m - 1));
}

}  // namespace

Result<Timestamp> parse_kitti_timestamp(std::string_view text) {
  const std::string_view s = trim(text);
  // 0123456789012345678
  // YYYY-MM-DD HH:MM:SS.f...
  CivilTime c;
  const bool layout_ok = s.size() >= 21 && s.size() <= 29 && s[4] == '-' && s[7] == '-' &&
                         s[10] == ' ' && s[13] == ':' && s[16] == ':' && s[19] == '.';
  if (!layout_ok || !digits(s, 0, 4, c.year) || !digits(s, 5, 2, c.month) ||
      !digits(s, 8, 2, c.day) || !digits(s, 11, 2, c.hour) || !digits(s, 14, 2, c.minute) ||
      !digits(s, 17, 2, c.second)) {
    return make_error(ErrorCode::kParse,
                      fmt::format("expected 'YYYY-MM-DD HH:MM:SS.fffffffff', got '{}'", s));
  }
  std::int64_t frac = 0;
  const std::size_t frac_digits = s.size() - 20;
  for (std::size_t i = 20; i < s.size(); ++i) {
    if (!is_digit(s[i])) {
      return make_error(ErrorCode::kParse, fmt::format("bad fractional seconds in '{}'", s));
    }
    frac = frac * 10 + (s[i] - '0');
  }
  for (std::size_t i = frac_digits; i < 9; ++i) {
    frac *= 10;
  }
  c.nanosecond = frac;
  if (c.month < 1 || c.month > 12 || c.day < 1 || c.day > days_in_month(c.year, c.month) ||
      c.hour > 23 || c.minute > 59 || c.second > 59) {
    return make_error(ErrorCode::kOutOfRange, fmt::format("invalid date/time '{}'", s));
  }
  return from_civil(c);
}

Result<std::vector<Timestamp>> parse_timestamps(std::string_view text, const std::string& path,
                                                const TimestampReadOptions& opts) {
  std::vector<Timestamp> out;
  out.reserve(text.size() / 30 + 1);
  std::optional<Error> err;
  for_each_line(text, [&](std::string_view line, std::size_t line_no) {
    if (trim(line).empty()) {
      err = make_error(ErrorCode::kMissing, "blank timestamp line", path, line_no);
      return false;
    }
    auto t = parse_kitti_timestamp(line);
    if (!t) {
      err = make_error(t.error().code, t.error().message, path, line_no);
      return false;
    }
    if (!out.empty()) {
      const Timestamp prev = out.back();
      const bool bad = (opts.order == TimeOrder::kStrictlyIncreasing && *t <= prev) ||
                       (opts.order == TimeOrder::kNonDecreasing && *t < prev);
      if (bad) {
        err = make_error(ErrorCode::kInconsistent,
                         fmt::format("timestamp {} is not after previous {} (dt = {:.9f} s)",
                                     format_kitti_timestamp(*t), format_kitti_timestamp(prev),
                                     seconds_between(prev, *t)),
                         path, line_no);
        return false;
      }
    }
    out.push_back(*t);
    return true;
  });
  if (err) {
    return *err;
  }
  if (out.empty()) {
    return make_error(ErrorCode::kTruncated, "no timestamps", path);
  }
  return out;
}

Result<std::vector<Timestamp>> read_timestamps(const std::filesystem::path& path,
                                               const TimestampReadOptions& opts) {
  auto text = read_file(path);
  if (!text) {
    return text.error();
  }
  return parse_timestamps(*text, path.string(), opts);
}

}  // namespace rs::io
