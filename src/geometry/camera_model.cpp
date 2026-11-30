#include "roadsense/geometry/camera_model.hpp"

namespace rs::geo {

Eigen::Vector2d distort(const Eigen::Vector2d& xn, const Distortion& D) noexcept {
  const double x = xn.x();
  const double y = xn.y();
  const double r2 = x * x + y * y;
  const double radial = 1.0 + r2 * (D[0] + r2 * (D[1] + r2 * D[4]));
  return {x * radial + 2.0 * D[2] * x * y + D[3] * (r2 + 2.0 * x * x),
          y * radial + D[2] * (r2 + 2.0 * y * y) + 2.0 * D[3] * x * y};
}

Eigen::Vector2d undistort(const Eigen::Vector2d& xd, const Distortion& D, int iterations) noexcept {
  Eigen::Vector2d p = xd;
  for (int i = 0; i < iterations; ++i) {
    const double x = p.x();
    const double y = p.y();
    const double r2 = x * x + y * y;
    const double radial = 1.0 + r2 * (D[0] + r2 * (D[1] + r2 * D[4]));
    const double dx = 2.0 * D[2] * x * y + D[3] * (r2 + 2.0 * x * x);
    const double dy = D[2] * (r2 + 2.0 * y * y) + 2.0 * D[3] * x * y;
    p = Eigen::Vector2d((xd.x() - dx) / radial, (xd.y() - dy) / radial);
  }
  return p;
}

double monotonic_radius(const Distortion& D, double r_max) noexcept {
  // d/dr [r (1 + k1 r^2 + k2 r^4 + k3 r^6)] = 1 + 3 k1 r^2 + 5 k2 r^4 + 7 k3 r^6
  constexpr int kSteps = 40000;
  for (int i = 1; i <= kSteps; ++i) {
    const double r = r_max * static_cast<double>(i) / kSteps;
    const double r2 = r * r;
    if (1.0 + r2 * (3.0 * D[0] + r2 * (5.0 * D[1] + r2 * 7.0 * D[4])) <= 0.0) {
      return r;
    }
  }
  return r_max;
}

std::optional<Eigen::Vector2d> project_raw(const io::CameraCalib& cam, const Eigen::Vector3d& p_raw,
                                           double r_limit) {
  if (p_raw.z() <= 0.0) {
    return std::nullopt;
  }
  const Eigen::Vector2d xn = p_raw.head<2>() / p_raw.z();
  if (xn.norm() >= r_limit) {
    return std::nullopt;
  }
  const Eigen::Vector2d xd = distort(xn, cam.D);
  return Eigen::Vector2d(cam.K(0, 0) * xd.x() + cam.K(0, 1) * xd.y() + cam.K(0, 2),
                         cam.K(1, 1) * xd.y() + cam.K(1, 2));
}

}  // namespace rs::geo
