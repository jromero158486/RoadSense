#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "roadsense/core/result.hpp"

namespace rs::io {

/// Raw "key: values" content of a KITTI calib_*.txt file.
struct CalibEntry {
  std::string text;            // everything after "key:" (trimmed)
  std::vector<double> values;  // numeric tokens, empty when the value is not numeric
  std::size_t line = 0;
};
using CalibEntries = std::map<std::string, CalibEntry, std::less<>>;

/// Duplicate key -> kInconsistent, line without ':' -> kParse, blank lines are allowed.
[[nodiscard]] Result<CalibEntries> parse_calib_entries(std::string_view text,
                                                       const std::string& path = {});

/// One camera of calib_cam_to_cam.txt (KITTI devkit naming).
struct CameraCalib {
  Eigen::Vector2i size;                // S_xx: unrectified width, height (px)
  Eigen::Matrix3d K;                   // K_xx: unrectified intrinsics
  Eigen::Matrix<double, 5, 1> D;       // D_xx: k1 k2 p1 p2 k3 (OpenCV radial-tangential)
  Eigen::Matrix3d R;                   // R_xx: rotation cam00 -> camxx
  Eigen::Vector3d T;                   // T_xx: translation cam00 -> camxx (m)
  Eigen::Vector2i rect_size;           // S_rect_xx
  Eigen::Matrix3d R_rect;              // R_rect_xx: rectifying rotation
  Eigen::Matrix<double, 3, 4> P_rect;  // P_rect_xx: projection after rectification
};

struct CamToCamCalib {
  std::string calib_time;
  double corner_dist = 0.0;
  std::array<std::optional<CameraCalib>, 4> cameras;  // image_00 .. image_03
};

/// calib_velo_to_cam.txt / calib_imu_to_velo.txt: x_to = R * x_from + T.
struct RigidCalib {
  std::string calib_time;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d T = Eigen::Vector3d::Zero();
  [[nodiscard]] Eigen::Isometry3d transform() const;
};

struct KittiCalibration {
  CamToCamCalib cam_to_cam;
  RigidCalib velo_to_cam;  // Velodyne -> unrectified cam00
  RigidCalib imu_to_velo;  // OXTS IMU -> Velodyne
};

/// Max |R^T R - I| accepted for a rotation. KITTI prints 7 significant digits (~1e-7 error).
inline constexpr double kRotationTolerance = 1e-5;

/// A camera is parsed when any of its keys is present; it must then be complete. Validation:
/// rotations orthonormal with det +1, K and P_rect upper triangular with fx, fy > 0 and
/// [0 0 1] last row, image sizes positive integers. Violations -> kOutOfRange / kInconsistent.
[[nodiscard]] Result<CamToCamCalib> parse_cam_to_cam(std::string_view text,
                                                     const std::string& path = {});
[[nodiscard]] Result<RigidCalib> parse_rigid(std::string_view text, const std::string& path = {});

[[nodiscard]] Result<CamToCamCalib> read_cam_to_cam(const std::filesystem::path& path);
[[nodiscard]] Result<RigidCalib> read_rigid(const std::filesystem::path& path);

/// Reads the three calib_*.txt files in a KITTI date folder (e.g. .../2011_09_26).
[[nodiscard]] Result<KittiCalibration> read_calibration(const std::filesystem::path& date_dir);

}  // namespace rs::io
