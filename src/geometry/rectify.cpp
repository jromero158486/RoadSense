#include "roadsense/geometry/rectify.hpp"

#include <cmath>

#include <opencv2/core.hpp>

#include "roadsense/geometry/camera_model.hpp"

namespace rs::geo {

RectifyMap make_rectify_map(const io::CameraCalib& cam, const RectifyOptions& opts) {
  RectifyMap m;
  m.width = cam.rect_size.x();
  m.height = cam.rect_size.y();
  const auto n = static_cast<std::size_t>(m.width) * static_cast<std::size_t>(m.height);
  m.map_x.assign(n, -1.0F);
  m.map_y.assign(n, -1.0F);
  const Eigen::Matrix3d K_rect = cam.P_rect.leftCols<3>();
  const Eigen::Matrix3d raw_from_pixel = cam.R_rect.transpose() * K_rect.inverse();
  const double r_limit = monotonic_radius(cam.D);
  for (int v = 0; v < m.height; ++v) {
    for (int u = 0; u < m.width; ++u) {
      const Eigen::Vector3d ray = raw_from_pixel * Eigen::Vector3d(u, v, 1.0);
      if (ray.z() <= 0.0) {
        continue;
      }
      Eigen::Vector2d x = ray.head<2>() / ray.z();
      if (opts.model_distortion) {
        if (x.norm() >= r_limit) {
          continue;
        }
        x = distort(x, cam.D);
      }
      const auto i = static_cast<std::size_t>(v) * static_cast<std::size_t>(m.width) +
                     static_cast<std::size_t>(u);
      m.map_x[i] = static_cast<float>(cam.K(0, 0) * x.x() + cam.K(0, 1) * x.y() + cam.K(0, 2));
      m.map_y[i] = static_cast<float>(cam.K(1, 1) * x.y() + cam.K(1, 2));
    }
  }
  return m;
}

namespace {

template <int C>
void remap_impl(const cv::Mat& src, const RectifyMap& map, cv::Mat& dst) {
  using Px = cv::Vec<unsigned char, C>;
  const auto max_x = static_cast<float>(src.cols - 1);
  const auto max_y = static_cast<float>(src.rows - 1);
  for (int v = 0; v < map.height; ++v) {
    Px* out = dst.ptr<Px>(v);
    for (int u = 0; u < map.width; ++u) {
      const auto i = static_cast<std::size_t>(v) * static_cast<std::size_t>(map.width) +
                     static_cast<std::size_t>(u);
      const float x = map.map_x[i];
      const float y = map.map_y[i];
      if (!(x >= 0.0F && y >= 0.0F && x <= max_x && y <= max_y)) {
        continue;
      }
      const int x0 = static_cast<int>(x);
      const int y0 = static_cast<int>(y);
      const int x1 = std::min(x0 + 1, src.cols - 1);
      const int y1 = std::min(y0 + 1, src.rows - 1);
      const float fx = x - static_cast<float>(x0);
      const float fy = y - static_cast<float>(y0);
      const Px& a = src.ptr<Px>(y0)[x0];
      const Px& b = src.ptr<Px>(y0)[x1];
      const Px& c = src.ptr<Px>(y1)[x0];
      const Px& d = src.ptr<Px>(y1)[x1];
      for (int ch = 0; ch < C; ++ch) {
        const float top = static_cast<float>(a[ch]) + fx * static_cast<float>(b[ch] - a[ch]);
        const float bot = static_cast<float>(c[ch]) + fx * static_cast<float>(d[ch] - c[ch]);
        out[u][ch] = static_cast<unsigned char>(std::lround(top + fy * (bot - top)));
      }
    }
  }
}

}  // namespace

cv::Mat remap_bilinear(const cv::Mat& src, const RectifyMap& map) {
  if (src.empty() || (src.type() != CV_8UC1 && src.type() != CV_8UC3) ||
      map.map_x.size() !=
          static_cast<std::size_t>(map.width) * static_cast<std::size_t>(map.height) ||
      map.map_y.size() != map.map_x.size()) {
    return {};
  }
  cv::Mat dst = cv::Mat::zeros(map.height, map.width, src.type());
  if (src.channels() == 1) {
    remap_impl<1>(src, map, dst);
  } else {
    remap_impl<3>(src, map, dst);
  }
  return dst;
}

}  // namespace rs::geo
