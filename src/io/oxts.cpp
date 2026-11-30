#include "roadsense/io/oxts.hpp"

#include <array>
#include <cmath>
#include <numbers>

#include <fmt/format.h>

#include "roadsense/io/text.hpp"
#include "roadsense/io/timestamps.hpp"

namespace rs::io {
namespace {

constexpr double kAngleSlack = 1e-6;
constexpr std::array<const char*, kOxtsFieldCount> kNames = {
    "lat",          "lon",     "alt",     "roll",    "pitch",   "yaw",    "vn", "ve",
    "vf",           "vl",      "vu",      "ax",      "ay",      "az",     "af", "al",
    "au",           "wx",      "wy",      "wz",      "wf",      "wl",     "wu", "pos_accuracy",
    "vel_accuracy", "navstat", "numsats", "posmode", "velmode", "orimode"};

Error range_error(std::size_t field, double v, std::string_view why, const std::string& path) {
  return make_error(ErrorCode::kOutOfRange,
                    fmt::format("field {} ({}) = {} {}", field + 1, kNames.at(field), v, why), path,
                    1);
}

}  // namespace

Result<OxtsPacket> parse_oxts_line(std::string_view line, const std::string& path,
                                   const OxtsLimits& limits) {
  const auto tokens = split_ws(trim(line));
  if (tokens.size() != kOxtsFieldCount) {
    return make_error(
        tokens.size() < kOxtsFieldCount ? ErrorCode::kTruncated : ErrorCode::kInconsistent,
        fmt::format("expected {} values, got {}", kOxtsFieldCount, tokens.size()), path, 1);
  }
  std::array<double, kOxtsFieldCount> v{};
  for (std::size_t i = 0; i < kOxtsFieldCount; ++i) {
    const auto d = parse_double(tokens[i]);
    if (!d) {
      return make_error(
          ErrorCode::kParse,
          fmt::format("field {} ({}) is not a number: '{}'", i + 1, kNames.at(i), tokens[i]), path,
          1);
    }
    if (!std::isfinite(*d)) {
      return range_error(i, *d, "is not finite", path);
    }
    v.at(i) = *d;
  }

  OxtsPacket p;
  p.lat = v[0];
  p.lon = v[1];
  p.alt = v[2];
  p.roll = v[3];
  p.pitch = v[4];
  p.yaw = v[5];
  p.vn = v[6];
  p.ve = v[7];
  p.vf = v[8];
  p.vl = v[9];
  p.vu = v[10];
  p.ax = v[11];
  p.ay = v[12];
  p.az = v[13];
  p.af = v[14];
  p.al = v[15];
  p.au = v[16];
  p.wx = v[17];
  p.wy = v[18];
  p.wz = v[19];
  p.wf = v[20];
  p.wl = v[21];
  p.wu = v[22];
  p.pos_accuracy = v[23];
  p.vel_accuracy = v[24];

  if (std::abs(p.lat) > 90.0) {
    return range_error(0, p.lat, "outside [-90, 90] deg", path);
  }
  if (std::abs(p.lon) > 180.0) {
    return range_error(1, p.lon, "outside [-180, 180] deg", path);
  }
  if (p.alt < limits.min_alt_m || p.alt > limits.max_alt_m) {
    return range_error(2, p.alt, "is an implausible altitude", path);
  }
  constexpr double kPi = std::numbers::pi;
  if (std::abs(p.roll) > kPi + kAngleSlack) {
    return range_error(3, p.roll, "outside [-pi, pi]", path);
  }
  if (std::abs(p.pitch) > kPi / 2.0 + kAngleSlack) {
    return range_error(4, p.pitch, "outside [-pi/2, pi/2]", path);
  }
  if (std::abs(p.yaw) > kPi + kAngleSlack) {
    return range_error(5, p.yaw, "outside [-pi, pi]", path);
  }
  for (std::size_t i = 6; i <= 10; ++i) {
    if (std::abs(v.at(i)) > limits.max_speed_mps) {
      return range_error(i, v.at(i), "exceeds the speed limit", path);
    }
  }
  for (std::size_t i = 11; i <= 16; ++i) {
    if (std::abs(v.at(i)) > limits.max_accel_mps2) {
      return range_error(i, v.at(i), "exceeds the acceleration limit", path);
    }
  }
  for (std::size_t i = 17; i <= 22; ++i) {
    if (std::abs(v.at(i)) > limits.max_angular_rate_rps) {
      return range_error(i, v.at(i), "exceeds the angular-rate limit", path);
    }
  }
  for (std::size_t i = 23; i <= 24; ++i) {
    if (v.at(i) < 0.0) {
      return range_error(i, v.at(i), "is a negative accuracy", path);
    }
  }
  std::array<int, 5> status{};
  for (std::size_t i = 25; i < kOxtsFieldCount; ++i) {
    const double x = v.at(i);
    if (x < 0.0 || x > 1000.0 || x != std::floor(x)) {
      return range_error(i, x, "is not a small non-negative integer", path);
    }
    status.at(i - 25) = static_cast<int>(x);
  }
  p.navstat = status[0];
  p.numsats = status[1];
  p.posmode = status[2];
  p.velmode = status[3];
  p.orimode = status[4];
  return p;
}

Result<OxtsPacket> read_oxts_file(const std::filesystem::path& path, const OxtsLimits& limits) {
  auto text = read_file(path, 4096);
  if (!text) {
    return text.error();
  }
  const std::string_view body = trim(*text);
  if (body.find('\n') != std::string_view::npos) {
    return make_error(ErrorCode::kInconsistent, "expected a single OXTS line", path.string());
  }
  return parse_oxts_line(body, path.string(), limits);
}

Result<std::vector<OxtsSample>> read_oxts_sensor(const std::filesystem::path& oxts_dir,
                                                 const OxtsLimits& limits) {
  auto stamps = read_timestamps(oxts_dir / "timestamps.txt");
  if (!stamps) {
    return stamps.error();
  }
  std::vector<OxtsSample> out;
  out.reserve(stamps->size());
  for (std::size_t i = 0; i < stamps->size(); ++i) {
    const auto file = oxts_dir / "data" / frame_file_name(i, "txt");
    auto packet = read_oxts_file(file, limits);
    if (!packet) {
      if (packet.error().code == ErrorCode::kIo && !std::filesystem::exists(file)) {
        return make_error(ErrorCode::kInconsistent,
                          fmt::format("timestamps.txt lists {} packets but {} is missing",
                                      stamps->size(), file.filename().string()),
                          oxts_dir.string());
      }
      return packet.error();
    }
    out.push_back({(*stamps)[i], *packet});
  }
  const auto extra = oxts_dir / "data" / frame_file_name(stamps->size(), "txt");
  if (std::filesystem::exists(extra)) {
    return make_error(ErrorCode::kInconsistent,
                      fmt::format("more packet files than the {} timestamps", stamps->size()),
                      oxts_dir.string());
  }
  return out;
}

}  // namespace rs::io
