#pragma once

#include <cmath>
#include <numbers>

#include <Eigen/Geometry>

#include "roadsense/io/oxts.hpp"

namespace rs::pre {

inline constexpr double kGravity = 9.80665;  // m/s^2, standard gravity

[[nodiscard]] constexpr double deg_to_rad(double deg) noexcept {
  return deg * std::numbers::pi / 180.0;
}
[[nodiscard]] constexpr double rad_to_deg(double rad) noexcept {
  return rad * 180.0 / std::numbers::pi;
}
[[nodiscard]] constexpr double kmh_to_mps(double kmh) noexcept { return kmh / 3.6; }
[[nodiscard]] constexpr double mps_to_kmh(double mps) noexcept { return mps * 3.6; }
/// Wraps an angle to (-pi, pi].
[[nodiscard]] inline double wrap_angle(double rad) noexcept {
  const double w = std::remainder(rad, 2.0 * std::numbers::pi);
  return w <= -std::numbers::pi ? w + 2.0 * std::numbers::pi : w;
}

/// OXTS packet in SI units and explicit frames. KITTI angles are already radians, but the frame
/// conventions are implicit; this makes them typed: world = ENU, body = IMU (x fwd, y left, z up).
struct NavState {
  Eigen::Vector3d velocity_enu;  // m/s (ve, vn, vu)
  Eigen::Vector3d accel_body;    // m/s^2 (ax, ay, az), includes gravity reaction
  Eigen::Vector3d gyro_body;     // rad/s (wx, wy, wz)
  Eigen::Quaterniond world_from_body;
  double speed_mps = 0.0;  // horizontal speed |(vf, vl)|
};

/// KITTI devkit convention: R = Rz(yaw) * Ry(pitch) * Rx(roll), yaw 0 = east, counter-clockwise.
[[nodiscard]] Eigen::Quaterniond world_from_imu(double roll, double pitch, double yaw);
[[nodiscard]] NavState nav_from_oxts(const io::OxtsPacket& p);

}  // namespace rs::pre
