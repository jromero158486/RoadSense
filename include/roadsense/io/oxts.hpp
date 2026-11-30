#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"

namespace rs::io {

/// One OXTS RT3003 GPS/IMU packet, KITTI dataformat.txt order and units (deg, m, rad, m/s,
/// m/s^2, rad/s). Body axes: x forward, y left, z up. Yaw 0 = east, counter-clockwise positive.
struct OxtsPacket {
  double lat = 0.0;  // deg
  double lon = 0.0;  // deg
  double alt = 0.0;  // m
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  double vn = 0.0;  // velocity north
  double ve = 0.0;  // velocity east
  double vf = 0.0;  // forward, parallel to earth surface
  double vl = 0.0;  // leftward, parallel to earth surface
  double vu = 0.0;  // upward
  double ax = 0.0;  // body frame
  double ay = 0.0;
  double az = 0.0;
  double af = 0.0;  // earth-surface aligned
  double al = 0.0;
  double au = 0.0;
  double wx = 0.0;  // body frame
  double wy = 0.0;
  double wz = 0.0;
  double wf = 0.0;
  double wl = 0.0;
  double wu = 0.0;
  double pos_accuracy = 0.0;  // m
  double vel_accuracy = 0.0;  // m/s
  int navstat = 0;
  int numsats = 0;
  int posmode = 0;
  int velmode = 0;
  int orimode = 0;
};

inline constexpr std::size_t kOxtsFieldCount = 30;

/// Configurable plausibility limits. Values outside these bounds return kOutOfRange.
struct OxtsLimits {
  double max_speed_mps = 100.0;
  double max_accel_mps2 = 100.0;
  double max_angular_rate_rps = 20.0;
  double min_alt_m = -500.0;
  double max_alt_m = 9000.0;
};

/// Parses one data line (exactly 30 whitespace-separated numbers).
/// Wrong count -> kTruncated / kInconsistent, bad token -> kParse, NaN/Inf or implausible value
/// (|lat| > 90, |pitch| > pi/2, non-integer status fields, ...) -> kOutOfRange.
[[nodiscard]] Result<OxtsPacket> parse_oxts_line(std::string_view line,
                                                 const std::string& path = {},
                                                 const OxtsLimits& limits = {});
[[nodiscard]] Result<OxtsPacket> read_oxts_file(const std::filesystem::path& path,
                                                const OxtsLimits& limits = {});

struct OxtsSample {
  Timestamp t;
  OxtsPacket packet;
};

/// Reads <oxts_dir>/timestamps.txt and <oxts_dir>/data/NNNNNNNNNN.txt. The number of packets must
/// equal the number of timestamps (kInconsistent otherwise).
[[nodiscard]] Result<std::vector<OxtsSample>> read_oxts_sensor(
    const std::filesystem::path& oxts_dir, const OxtsLimits& limits = {});

}  // namespace rs::io
