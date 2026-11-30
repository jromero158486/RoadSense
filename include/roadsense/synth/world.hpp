#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

namespace rs::synth {

/// Ground-truth motion of the synthetic vehicle: constant speed on a circular arc, flat ground.
/// World frame is ENU (x east, y north, z up) anchored at the geodetic origin; IMU frame is
/// KITTI's OXTS frame (x forward, y left, z up). Yaw 0 = east, counter-clockwise positive.
struct VehicleMotion {
  double speed_mps = 8.0;
  double yaw_rate_rps = 0.1;
  double yaw0_rad = 0.6;
  double imu_height_m = 0.93;

  [[nodiscard]] double yaw(double t) const;
  [[nodiscard]] Eigen::Vector3d position_enu(double t) const;
  [[nodiscard]] Eigen::Vector3d velocity_enu(double t) const;
  [[nodiscard]] Eigen::Isometry3d world_from_imu(double t) const;
};

struct Pole {
  int id = 0;
  Eigen::Vector2d center_en = Eigen::Vector2d::Zero();
  double radius_m = 0.25;
  double height_m = 3.5;
};

enum class Surface { kNone, kGround, kPole };

struct Hit {
  Surface surface = Surface::kNone;
  double range = 0.0;
  Eigen::Vector3d point = Eigen::Vector3d::Zero();
  int pole_id = -1;
};

/// Flat checkerboard ground (z = 0) plus vertical poles along the path.
struct World {
  std::vector<Pole> poles;
  double checker_m = 2.0;

  [[nodiscard]] Hit raycast(const Eigen::Vector3d& origin, const Eigen::Vector3d& unit_dir,
                            double max_range) const;

  /// Poles every `spacing_m` of arc length in [s_min, s_max], alternating 4.5 m left/right.
  [[nodiscard]] static World along_path(const VehicleMotion& motion, double s_min, double s_max,
                                        double spacing_m);
};

/// One camera in KITTI calib_cam_to_cam.txt semantics (cam i relative to cam 0).
struct SynthCamera {
  int width = 0;  // S_xx
  int height = 0;
  Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
  std::array<double, 5> D{};  // k1 k2 p1 p2 k3 (OpenCV order, as in KITTI D_xx)
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();  // p_cami = R * p_cam0 + T
  Eigen::Vector3d T = Eigen::Vector3d::Zero();
  int rect_width = 0;  // S_rect_xx
  int rect_height = 0;
  Eigen::Matrix3d R_rect = Eigen::Matrix3d::Identity();  // raw cam i -> rectified cam i
  Eigen::Matrix<double, 3, 4> P_rect = Eigen::Matrix<double, 3, 4>::Zero();
};

/// Synthetic calibration independent of KITTI's recorded values.
struct SynthCalibration {
  Eigen::Isometry3d velo_from_imu = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d cam0_from_velo = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d R_rect_00 = Eigen::Matrix3d::Identity();
  std::array<SynthCamera, 4> cameras{};

  [[nodiscard]] static SynthCalibration make(int image_downscale);

  /// Rectified camera i frame -> cam0 frame (devkit convention: R_rect_00 plus baseline).
  [[nodiscard]] Eigen::Isometry3d cam0_from_rect(int cam) const;
  [[nodiscard]] Eigen::Isometry3d cam0_from_raw(int cam) const;
};

/// Applies / inverts the OpenCV radial-tangential model on normalized coordinates.
[[nodiscard]] Eigen::Vector2d distort_normalized(const Eigen::Vector2d& p,
                                                 const std::array<double, 5>& D);
[[nodiscard]] Eigen::Vector2d undistort_normalized(const Eigen::Vector2d& p_distorted,
                                                   const std::array<double, 5>& D,
                                                   int iterations = 30);

struct GeodeticOrigin {
  double lat_deg = 49.011;
  double lon_deg = 8.423;
  double alt_m = 112.0;
};

/// ENU (metres, relative to origin) -> geodetic WGS84 (deg, deg, m). Iterative ECEF inverse;
/// the synthetic generator's own implementation, kept independent of the preprocessing module.
[[nodiscard]] Eigen::Vector3d geodetic_from_enu(const GeodeticOrigin& origin,
                                                const Eigen::Vector3d& enu);

}  // namespace rs::synth
