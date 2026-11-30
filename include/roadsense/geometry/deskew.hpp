#pragma once

#include <cstddef>
#include <span>

#include <Eigen/Geometry>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::geo {

enum class SpinDirection {
  kClockwise,        // seen from above: back, left, front, right (KITTI HDL-64E)
  kCounterClockwise  // back, right, front, left
};

/// Fraction [0, 1) of the sweep elapsed when the beam pointing at (x, y) fired. KITTI sweeps
/// start and end facing backwards (timestamps_start/end) and face forward at mid-sweep.
[[nodiscard]] double sweep_fraction(float x, float y, SpinDirection dir) noexcept;

struct SweepTiming {
  Timestamp start;
  Timestamp end;
};

struct DeskewOptions {
  SpinDirection direction = SpinDirection::kClockwise;
  // Poses sampled over the sweep (pose_samples + 1 of them) and blended per point. 64 samples
  // keep the deviation from per-point trajectory interpolation far below a millimetre.
  std::size_t pose_samples = 64;
};

/// Pose of the Velodyne in the trajectory's world frame at time t.
[[nodiscard]] Result<Eigen::Isometry3d> world_from_velo(const pre::Trajectory& traj,
                                                        const Eigen::Isometry3d& velo_from_imu,
                                                        Timestamp t);

/// Motion compensation: each point was measured in the Velodyne frame at its own firing time
/// (start + fraction * (end - start)); re-expresses all of them in the Velodyne frame at `ref`.
/// kOutOfRange when the trajectory does not cover [start, end] and ref.
[[nodiscard]] Result<io::PointCloud> deskew(std::span<const io::PointXYZI> cloud,
                                            const SweepTiming& timing, Timestamp ref,
                                            const pre::Trajectory& traj,
                                            const Eigen::Isometry3d& velo_from_imu,
                                            const DeskewOptions& opts = {});

struct ResidualStats {
  std::size_t total = 0;    // query points
  std::size_t matched = 0;  // with a reference neighbour within max_dist
  double mean_m = 0.0;      // over matched points
  double median_m = 0.0;    // over matched points
};

/// Nearest-neighbour distance from each query point (mapped by ref_from_query) to the reference
/// cloud, searched in a voxel hash with cell = max_dist. Measures scan-to-scan consistency.
[[nodiscard]] ResidualStats scan_residual(std::span<const io::PointXYZI> query,
                                          std::span<const io::PointXYZI> reference,
                                          const Eigen::Isometry3d& ref_from_query,
                                          double max_dist_m);

}  // namespace rs::geo
