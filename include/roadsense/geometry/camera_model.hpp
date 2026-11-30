#pragma once

#include <optional>

#include <Eigen/Core>

#include "roadsense/io/calibration.hpp"

namespace rs::geo {

using Distortion = Eigen::Matrix<double, 5, 1>;  // KITTI/OpenCV order: k1 k2 p1 p2 k3

/// Brown-Conrady (radial k1,k2,k3 + tangential p1,p2) on normalised image coordinates.
[[nodiscard]] Eigen::Vector2d distort(const Eigen::Vector2d& xn, const Distortion& D) noexcept;

/// Inverse of distort() by fixed-point iteration (the scheme OpenCV's undistortPoints uses).
[[nodiscard]] Eigen::Vector2d undistort(const Eigen::Vector2d& xd, const Distortion& D,
                                        int iterations = 20) noexcept;

/// Largest radius r for which the radial model r * (1 + k1 r^2 + k2 r^4 + k3 r^6) is still
/// increasing. Beyond it the model folds back and far-off-axis points would project into the
/// image (KITTI's k1 ~ -0.37 folds at r ~ 1.1), so projections must reject them.
[[nodiscard]] double monotonic_radius(const Distortion& D, double r_max = 4.0) noexcept;

/// Projects a point given in the unrectified camera frame to raw (distorted) pixel coordinates.
/// nullopt behind the camera or outside the monotonic distortion range.
[[nodiscard]] std::optional<Eigen::Vector2d> project_raw(const io::CameraCalib& cam,
                                                         const Eigen::Vector3d& p_raw,
                                                         double r_limit);

}  // namespace rs::geo
