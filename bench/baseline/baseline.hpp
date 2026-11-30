#pragma once

// Reference implementations for benchmarks and equivalence tests.

#include <filesystem>
#include <span>

#include <Eigen/Geometry>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::baseline {

/// Per-line std::vector of tokens (split_ws), then std::from_chars.
[[nodiscard]] Result<io::PointCloud> read_velodyne_txt(const std::filesystem::path& path,
                                                       const io::VelodyneReadOptions& opts = {});

/// std::unordered_map<key, accumulator>, then sort of the cells by key.
[[nodiscard]] Result<io::PointCloud> voxel_downsample(std::span<const io::PointXYZI> in,
                                                      float voxel_m);

/// One Trajectory::at (binary search + slerp) and one Isometry3d inverse per point.
[[nodiscard]] Result<io::PointCloud> deskew(std::span<const io::PointXYZI> cloud,
                                            const geo::SweepTiming& timing, Timestamp ref,
                                            const pre::Trajectory& traj,
                                            const Eigen::Isometry3d& velo_from_imu,
                                            const geo::DeskewOptions& opts = {});

/// std::unordered_map<key, std::vector<index>> voxel hash.
[[nodiscard]] geo::ResidualStats scan_residual(std::span<const io::PointXYZI> query,
                                               std::span<const io::PointXYZI> reference,
                                               const Eigen::Isometry3d& ref_from_query,
                                               double max_dist_m);

}  // namespace rs::baseline
