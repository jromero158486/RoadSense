#pragma once

#include <array>
#include <optional>

#include <Eigen/Geometry>

#include "roadsense/core/result.hpp"
#include "roadsense/io/calibration.hpp"

namespace rs::geo {

using Matrix34d = Eigen::Matrix<double, 3, 4>;

/// KITTI sensor rig assembled from the three calibration files.
///
/// Frames: imu (OXTS), velo (Velodyne), cam0 (unrectified reference camera), raw_i (unrectified
/// camera i, x_raw_i = R_i * x_cam0 + T_i), rect_i (rectified camera i). All rectified cameras
/// share the orientation R_rect_00 * cam0; rect_i only differs by the baseline encoded in
/// P_rect_i = K_rect_i * [I | t_i].
class Rig {
 public:
  /// Fails with kMissing when camera 0 (the reference for velo_to_cam) is absent.
  [[nodiscard]] static Result<Rig> from_calibration(const io::KittiCalibration& calib);

  [[nodiscard]] bool has_camera(int cam) const noexcept;
  [[nodiscard]] const io::CameraCalib& camera(int cam) const;  // precondition: has_camera(cam)

  [[nodiscard]] const Eigen::Isometry3d& velo_from_imu() const noexcept { return velo_from_imu_; }
  [[nodiscard]] const Eigen::Isometry3d& cam0_from_velo() const noexcept { return cam0_from_velo_; }
  [[nodiscard]] const Eigen::Matrix3d& R_rect_00() const noexcept { return R_rect_00_; }

  /// Euclidean pose of the unrectified camera `cam` relative to the Velodyne.
  [[nodiscard]] Result<Eigen::Isometry3d> raw_from_velo(int cam) const;
  /// Euclidean pose of the rectified camera `cam` relative to the Velodyne.
  [[nodiscard]] Result<Eigen::Isometry3d> rect_from_velo(int cam) const;
  /// Devkit projection P_rect_i * [R_rect_00 0; 0 1] * Tr_velo_to_cam (velo -> rectified pixels).
  [[nodiscard]] Result<Matrix34d> velo_to_image(int cam) const;
  /// Same chain starting from the IMU (OXTS) frame.
  [[nodiscard]] Result<Matrix34d> imu_to_image(int cam) const;

 private:
  [[nodiscard]] Result<int> check(int cam) const;

  Eigen::Isometry3d velo_from_imu_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d cam0_from_velo_ = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d R_rect_00_ = Eigen::Matrix3d::Identity();
  std::array<std::optional<io::CameraCalib>, 4> cams_;
};

/// Applies a homogeneous 3x4 matrix to a 3D point (no normalisation).
[[nodiscard]] inline Eigen::Vector3d apply(const Matrix34d& M, const Eigen::Vector3d& p) {
  return M.leftCols<3>() * p + M.col(3);
}

}  // namespace rs::geo
