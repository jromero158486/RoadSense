#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "roadsense/core/result.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::pre {

/// Centred running median with an odd window; edges use the available samples.
[[nodiscard]] std::vector<double> median_filter(std::span<const double> x, std::size_t window);

/// 2nd-order Butterworth low-pass (bilinear transform with prewarping).
struct Biquad {
  double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;
  [[nodiscard]] static Result<Biquad> butterworth_lowpass(double cutoff_hz, double sample_hz);
  /// Direct form II transposed, initialised to the steady state of x[0] (no start-up transient).
  [[nodiscard]] std::vector<double> apply(std::span<const double> x) const;
  /// Forward-backward (filtfilt): zero phase, squared magnitude response.
  [[nodiscard]] std::vector<double> apply_zero_phase(std::span<const double> x) const;
};

/// Flags OXTS samples whose GNSS position jump disagrees with the measured velocity:
/// |dp - v dt| > max_innovation_m. Returns the indices of the rejected samples.
[[nodiscard]] std::vector<std::size_t> detect_position_outliers(const Trajectory& traj,
                                                                double max_innovation_m);
/// Replaces the flagged poses by linear interpolation between the nearest good neighbours.
[[nodiscard]] Trajectory repair_positions(const Trajectory& traj,
                                          std::span<const std::size_t> outliers);

struct CropBox {
  float min_range_m = 0.0F;
  float max_range_m = 120.0F;
  float min_z_m = -10.0F;
  float max_z_m = 10.0F;
  /// Ego-vehicle footprint (Velodyne frame, KITTI car); points inside are removed.
  float ego_x_min = -2.7F, ego_x_max = 1.5F, ego_y_half = 1.0F;
  bool remove_ego = true;
};

[[nodiscard]] io::PointCloud crop_points(std::span<const io::PointXYZI> in, const CropBox& box);

/// Voxel-grid downsampling: one centroid (and mean intensity) per occupied voxel. The output is
/// ordered by voxel key, so it is deterministic for a given input.
[[nodiscard]] Result<io::PointCloud> voxel_downsample(std::span<const io::PointXYZI> in,
                                                      float voxel_m);

}  // namespace rs::pre
