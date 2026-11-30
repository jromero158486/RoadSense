#pragma once

#include <cstddef>

#include <opencv2/core/mat.hpp>

#include "roadsense/core/result.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::geo {

/// Rectifies the unrectified *_extract image taken at the same instant as *_sync frame
/// `sync_frame` and compares it with KITTI's own rectified image.
struct RectifyCheck {
  int cam = 0;
  std::size_t sync_frame = 0;
  std::size_t extract_frame = 0;
  std::size_t valid_pixels = 0;         // rectified pixels whose source is inside the raw image
  double mae = 0.0;                     // mean |ours - official| in grey levels, all channels
  double mae_without_distortion = 0.0;  // same, ablation that ignores D
  cv::Mat rectified;
};

[[nodiscard]] Result<RectifyCheck> check_rectification(const io::Drive& extract,
                                                       const io::Drive& sync, const Rig& rig,
                                                       int cam, std::size_t sync_frame);

struct DeskewCheckOptions {
  std::size_t stride = 1;   // evaluate every stride-th sweep
  std::size_t gap = 5;      // compare sweep k with sweep k + gap
  double max_dist_m = 0.5;  // nearest-neighbour gate
  // Structure filter (Velodyne frame): the road surface matches itself under in-plane errors, so
  // only points above the ground and within range carry the skew signal.
  float min_z_m = -1.3F;  // sensor is ~1.73 m above the road
  float min_range_m = 3.0F;
  float max_range_m = 40.0F;
};

/// Scan-to-scan consistency: sweep k + gap is mapped into sweep k with the OXTS trajectory and
/// matched by nearest neighbour. Under near-constant velocity the skew of two consecutive sweeps
/// is almost the same warp, so a gap of several sweeps is used: the vehicle has moved and each
/// structure is seen at a different azimuth (hence a different capture-time offset) in each
/// sweep. Medians of the residual, averaged over the evaluated pairs.
struct DeskewCheck {
  std::size_t pairs = 0;
  double raw_median_m = 0.0;
  double deskewed_median_m = 0.0;
  double wrong_spin_median_m = 0.0;  // deskew assuming the opposite rotation direction
  double max_correction_m = 0.0;     // largest point displacement applied by deskew
};

[[nodiscard]] Result<DeskewCheck> check_deskew(const io::Drive& extract, const Rig& rig,
                                               const pre::Trajectory& traj,
                                               const DeskewCheckOptions& opts = {});

/// Reads one sweep of a drive's velodyne_points stream (.bin for *_sync, .txt for *_extract).
[[nodiscard]] Result<io::PointCloud> read_sweep(const io::Drive& drive, std::size_t index);

}  // namespace rs::geo
