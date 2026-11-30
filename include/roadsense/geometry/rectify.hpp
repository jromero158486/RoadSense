#pragma once

#include <vector>

#include <opencv2/core/mat.hpp>

#include "roadsense/io/calibration.hpp"

namespace rs::geo {

/// For each rectified pixel, the raw (distorted) pixel it samples. Negative = no source.
struct RectifyMap {
  int width = 0;
  int height = 0;
  std::vector<float> map_x;
  std::vector<float> map_y;
};

struct RectifyOptions {
  bool model_distortion = true;  // false: ablation that only rotates/re-projects
};

/// Builds the rectification lookup for one camera: rectified pixel -> K_rect^-1 -> rotate by
/// R_rect^T into the raw camera -> distort -> K. Equivalent to cv::initUndistortRectifyMap with
/// R = R_rect_i and newCameraMatrix = P_rect_i.
[[nodiscard]] RectifyMap make_rectify_map(const io::CameraCalib& cam,
                                          const RectifyOptions& opts = {});

/// Bilinear resampling of an 8-bit (1 or 3 channel) image through `map`. Pixels whose source
/// falls outside the raw image are 0.
[[nodiscard]] cv::Mat remap_bilinear(const cv::Mat& src, const RectifyMap& map);

}  // namespace rs::geo
