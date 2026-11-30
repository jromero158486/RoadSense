#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include <opencv2/core/mat.hpp>

#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/velodyne.hpp"

namespace rs::geo {

struct ProjectedPoint {
  float u = 0.0F;           // px, column
  float v = 0.0F;           // px, row
  float depth = 0.0F;       // m, along the optical axis
  std::uint32_t index = 0;  // index into the input cloud
};

struct ProjectionOptions {
  double min_depth_m = 0.5;  // rejects points behind / too close to the camera
};

/// Projects LiDAR points with a velo->pixel matrix (Rig::velo_to_image) into a rectified image
/// of width x height. Keeps only points in front of the camera and inside the image.
[[nodiscard]] std::vector<ProjectedPoint> project_points(std::span<const io::PointXYZI> cloud,
                                                         const Matrix34d& velo_to_image, int width,
                                                         int height,
                                                         const ProjectionOptions& opts = {});

/// Projects LiDAR points into the unrectified (distorted) image of camera `cam`.
[[nodiscard]] Result<std::vector<ProjectedPoint>> project_points_raw(
    std::span<const io::PointXYZI> cloud, const Rig& rig, int cam,
    const ProjectionOptions& opts = {});

/// Sparse depth image (CV_32FC1, 0 = no return). The nearest point wins per pixel.
[[nodiscard]] cv::Mat depth_image(std::span<const ProjectedPoint> pts, int width, int height);

}  // namespace rs::geo
