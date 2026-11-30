#include "roadsense/geometry/projection.hpp"

#include "roadsense/geometry/camera_model.hpp"

namespace rs::geo {
namespace {

bool inside(double u, double v, int width, int height) {
  return u >= 0.0 && v >= 0.0 && u < static_cast<double>(width) && v < static_cast<double>(height);
}

}  // namespace

std::vector<ProjectedPoint> project_points(std::span<const io::PointXYZI> cloud,
                                           const Matrix34d& velo_to_image, int width, int height,
                                           const ProjectionOptions& opts) {
  std::vector<ProjectedPoint> out;
  out.reserve(cloud.size() / 4);
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const io::PointXYZI& p = cloud[i];
    const Eigen::Vector3d h = apply(velo_to_image, Eigen::Vector3d(p.x, p.y, p.z));
    if (h.z() < opts.min_depth_m) {
      continue;
    }
    const double u = h.x() / h.z();
    const double v = h.y() / h.z();
    if (inside(u, v, width, height)) {
      out.push_back({static_cast<float>(u), static_cast<float>(v), static_cast<float>(h.z()),
                     static_cast<std::uint32_t>(i)});
    }
  }
  return out;
}

Result<std::vector<ProjectedPoint>> project_points_raw(std::span<const io::PointXYZI> cloud,
                                                       const Rig& rig, int cam,
                                                       const ProjectionOptions& opts) {
  auto raw_from_velo = rig.raw_from_velo(cam);
  if (!raw_from_velo) {
    return raw_from_velo.error();
  }
  const io::CameraCalib& c = rig.camera(cam);
  const double r_limit = monotonic_radius(c.D);
  std::vector<ProjectedPoint> out;
  out.reserve(cloud.size() / 4);
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const io::PointXYZI& p = cloud[i];
    const Eigen::Vector3d q = *raw_from_velo * Eigen::Vector3d(p.x, p.y, p.z);
    if (q.z() < opts.min_depth_m) {
      continue;
    }
    const auto uv = project_raw(c, q, r_limit);
    if (uv && inside(uv->x(), uv->y(), c.size.x(), c.size.y())) {
      out.push_back({static_cast<float>(uv->x()), static_cast<float>(uv->y()),
                     static_cast<float>(q.z()), static_cast<std::uint32_t>(i)});
    }
  }
  return out;
}

cv::Mat depth_image(std::span<const ProjectedPoint> pts, int width, int height) {
  cv::Mat depth = cv::Mat::zeros(height, width, CV_32FC1);
  for (const ProjectedPoint& p : pts) {
    const int col = static_cast<int>(p.u);
    const int row = static_cast<int>(p.v);
    if (col < 0 || row < 0 || col >= width || row >= height) {
      continue;
    }
    float& d = depth.at<float>(row, col);
    if (d == 0.0F || p.depth < d) {
      d = p.depth;
    }
  }
  return depth;
}

}  // namespace rs::geo
