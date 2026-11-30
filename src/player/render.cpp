#include "roadsense/player/render.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace rs::player {

namespace {

const std::array<cv::Vec3b, 256>& turbo_lut() {
  static const std::array<cv::Vec3b, 256> lut = [] {
    cv::Mat ramp(1, 256, CV_8UC1);
    for (int i = 0; i < 256; ++i) {
      ramp.at<unsigned char>(0, i) = static_cast<unsigned char>(i);
    }
    cv::Mat colours;
    cv::applyColorMap(ramp, colours, cv::COLORMAP_TURBO);
    std::array<cv::Vec3b, 256> out{};
    for (int i = 0; i < 256; ++i) {
      out[static_cast<std::size_t>(i)] = colours.at<cv::Vec3b>(0, i);
    }
    return out;
  }();
  return lut;
}

cv::Vec3b turbo(float t) {
  const float c = std::clamp(t, 0.0F, 1.0F);
  return turbo_lut()[static_cast<std::size_t>(std::lround(c * 255.0F))];
}

void put_dot(cv::Mat& img, int u, int v, int size, const cv::Vec3b& c) {
  for (int dv = 0; dv < size; ++dv) {
    for (int du = 0; du < size; ++du) {
      const int x = u + du;
      const int y = v + dv;
      if (x >= 0 && y >= 0 && x < img.cols && y < img.rows) {
        img.at<cv::Vec3b>(y, x) = c;
      }
    }
  }
}

}  // namespace

cv::Vec3b depth_colour(float depth_m, float max_depth_m) {
  // Near points red (turbo high end), far points blue.
  return turbo(1.0F - depth_m / std::max(max_depth_m, 1e-3F));
}

cv::Mat draw_projection(const FrameResult& r, int point_px) {
  cv::Mat out;
  if (r.image.channels() == 1) {
    cv::cvtColor(r.image, out, cv::COLOR_GRAY2BGR);
  } else {
    out = r.image.clone();
  }
  // Far points first so near ones stay on top.
  std::vector<const geo::ProjectedPoint*> order;
  order.reserve(r.projected.size());
  for (const auto& p : r.projected) {
    order.push_back(&p);
  }
  std::sort(order.begin(), order.end(),
            [](const auto* a, const auto* b) { return a->depth > b->depth; });
  const int half = point_px / 2;
  for (const auto* p : order) {
    put_dot(out, static_cast<int>(p->u) - half, static_cast<int>(p->v) - half, point_px,
            depth_colour(p->depth));
  }
  return out;
}

cv::Mat draw_bird_eye(const Session& s, const FrameResult& r, bool filtered,
                      const BevOptions& opts) {
  const BevPalette& pal = opts.palette;
  const int n = std::max(opts.size_px, 32);
  cv::Mat img(n, n, CV_8UC3, pal.paper);
  const double scale = static_cast<double>(n) / (2.0 * opts.half_extent_m);
  const cv::Point2d centre(0.5 * n, 0.62 * n);
  // Velodyne frame (x forward, y left) -> pixel, heading up.
  auto to_px = [&](double x, double y) {
    return cv::Point2d(centre.x - y * scale, centre.y - x * scale);
  };
  auto to_pt = [](const cv::Point2d& p) {
    return cv::Point(static_cast<int>(std::lround(p.x * 16.0)),
                     static_cast<int>(std::lround(p.y * 16.0)));
  };
  constexpr int kShift = 4;  // sub-pixel bits for the cv drawing calls above

  for (int ring = 10; ring <= 60; ring += 10) {
    cv::circle(img, to_pt(centre), static_cast<int>(std::lround(ring * scale * 16.0)), pal.faint, 1,
               cv::LINE_AA, kShift);
  }
  // Camera field of view (horizontal half-angle from the rectified intrinsics).
  const io::CameraCalib& cam = s.rig().camera(s.camera());
  const double fx = cam.P_rect(0, 0);
  const double half_fov = std::atan2(0.5 * cam.rect_size.x(), fx);
  for (const double side : {-1.0, 1.0}) {
    const double a = side * half_fov;
    cv::line(img, to_pt(centre), to_pt(to_px(80.0 * std::cos(a), 80.0 * std::sin(a))), pal.faint, 1,
             cv::LINE_AA, kShift);
  }

  // LiDAR points, coloured by height above the road (sensor ~1.73 m above ground).
  for (const io::PointXYZI& p : r.cloud) {
    const cv::Point2d q = to_px(p.x, p.y);
    const float h = p.z + 1.73F;
    put_dot(img, static_cast<int>(q.x), static_cast<int>(q.y), 2, turbo(0.15F + h / 3.0F));
  }

  // Trajectory in the current Velodyne frame.
  const pre::Trajectory& traj = s.trajectory(filtered);
  const Eigen::Isometry3d velo_from_world = r.world_from_velo.inverse();
  std::vector<cv::Point> past;
  std::vector<cv::Point> future;
  for (std::size_t i = 0; i < traj.size(); i += 2) {
    const pre::Pose& pose = traj.poses()[i];
    const Eigen::Vector3d q = velo_from_world * pose.position;
    (pose.t <= r.pose.t ? past : future).push_back(to_pt(to_px(q.x(), q.y())));
  }
  if (future.size() > 1) {
    cv::polylines(img, future, false, pal.ink * 0.35 + pal.paper * 0.65, 2, cv::LINE_AA, kShift);
  }
  if (past.size() > 1) {
    cv::polylines(img, past, false, pal.ink, 3, cv::LINE_AA, kShift);
  }

  // Ego vehicle: KITTI car footprint around the Velodyne (about 1.5 m ahead, 2.7 m behind).
  const std::array<cv::Point, 4> car = {to_pt(to_px(1.5, 0.8)), to_pt(to_px(1.5, -0.8)),
                                        to_pt(to_px(-2.7, -0.8)), to_pt(to_px(-2.7, 0.8))};
  cv::fillConvexPoly(img, car.data(), 4, pal.ink, cv::LINE_AA, kShift);
  const std::array<cv::Point, 3> nose = {to_pt(to_px(2.6, 0.0)), to_pt(to_px(1.7, 0.6)),
                                         to_pt(to_px(1.7, -0.6))};
  cv::fillConvexPoly(img, nose.data(), 3, pal.ink, cv::LINE_AA, kShift);
  return img;
}

}  // namespace rs::player
