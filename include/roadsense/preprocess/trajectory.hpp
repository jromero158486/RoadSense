#pragma once

#include <optional>
#include <span>
#include <vector>

#include <Eigen/Geometry>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/preprocess/geodesy.hpp"

namespace rs::pre {

/// Pose of the IMU in the local world frame at time t.
struct Pose {
  Timestamp t;
  Eigen::Vector3d position = Eigen::Vector3d::Zero();  // m
  Eigen::Quaterniond world_from_imu = Eigen::Quaterniond::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  // m/s, world frame
};

enum class Projection {
  kWgs84Enu,      // exact ellipsoidal ENU tangent plane at the origin
  kKittiMercator  // devkit spherical Mercator, relative to the first packet
};

struct TrajectoryOptions {
  Projection projection = Projection::kWgs84Enu;
  std::optional<Geodetic> origin;  // default: first packet
};

class Trajectory {
 public:
  Trajectory() = default;
  Trajectory(Geodetic origin, std::vector<Pose> poses);

  [[nodiscard]] const std::vector<Pose>& poses() const noexcept { return poses_; }
  [[nodiscard]] const Geodetic& origin() const noexcept { return origin_; }
  [[nodiscard]] bool empty() const noexcept { return poses_.empty(); }
  [[nodiscard]] std::size_t size() const noexcept { return poses_.size(); }

  /// Linear position/velocity and slerp rotation between the two bracketing poses.
  /// kOutOfRange outside [front().t, back().t].
  [[nodiscard]] Result<Pose> at(Timestamp t) const;
  [[nodiscard]] double path_length_m() const noexcept;

 private:
  Geodetic origin_;
  std::vector<Pose> poses_;
};

/// Converts OXTS packets to a metric trajectory (unit conversion + geodetic projection).
[[nodiscard]] Result<Trajectory> trajectory_from_oxts(std::span<const io::OxtsSample> samples,
                                                      const TrajectoryOptions& opts = {});

/// Integrates the OXTS ENU velocity (trapezoidal rule) from the first pose, keeping the measured
/// attitude. Used to quantify how far the GNSS position and the integrated velocity disagree.
[[nodiscard]] Trajectory dead_reckon(std::span<const io::OxtsSample> samples,
                                     const Trajectory& reference);

}  // namespace rs::pre
