#include "roadsense/synth/world.hpp"

#include <cmath>
#include <numbers>

namespace rs::synth {
namespace {

constexpr double kPi = std::numbers::pi;

constexpr double deg(double d) { return d * kPi / 180.0; }

Eigen::Matrix3d rot_zyx(double rx, double ry, double rz) {
  return (Eigen::AngleAxisd(rz, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rx, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

}  // namespace

double VehicleMotion::yaw(double t) const { return yaw0_rad + yaw_rate_rps * t; }

Eigen::Vector3d VehicleMotion::position_enu(double t) const {
  if (std::abs(yaw_rate_rps) < 1e-12) {
    return {speed_mps * t * std::cos(yaw0_rad), speed_mps * t * std::sin(yaw0_rad), imu_height_m};
  }
  const double r = speed_mps / yaw_rate_rps;
  return {r * (std::sin(yaw(t)) - std::sin(yaw0_rad)), r * (std::cos(yaw0_rad) - std::cos(yaw(t))),
          imu_height_m};
}

Eigen::Vector3d VehicleMotion::velocity_enu(double t) const {
  return {speed_mps * std::cos(yaw(t)), speed_mps * std::sin(yaw(t)), 0.0};
}

Eigen::Isometry3d VehicleMotion::world_from_imu(double t) const {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw(t), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = position_enu(t);
  return T;
}

Hit World::raycast(const Eigen::Vector3d& origin, const Eigen::Vector3d& unit_dir,
                   double max_range) const {
  Hit hit;
  double best = max_range;
  if (unit_dir.z() < -1e-12) {
    const double t = -origin.z() / unit_dir.z();
    if (t > 0.0 && t < best) {
      best = t;
      hit.surface = Surface::kGround;
    }
  }
  const Eigen::Vector2d d2 = unit_dir.head<2>();
  const double a = d2.squaredNorm();
  if (a > 1e-12) {
    for (const Pole& pole : poles) {
      const Eigen::Vector2d o2 = origin.head<2>() - pole.center_en;
      const double b = 2.0 * o2.dot(d2);
      const double c = o2.squaredNorm() - pole.radius_m * pole.radius_m;
      const double disc = b * b - 4.0 * a * c;
      if (disc < 0.0) {
        continue;
      }
      const double t = (-b - std::sqrt(disc)) / (2.0 * a);
      if (t <= 1e-9 || t >= best) {
        continue;
      }
      const double z = origin.z() + t * unit_dir.z();
      if (z < 0.0 || z > pole.height_m) {
        continue;
      }
      best = t;
      hit.surface = Surface::kPole;
      hit.pole_id = pole.id;
    }
  }
  if (hit.surface != Surface::kNone) {
    hit.range = best;
    hit.point = origin + best * unit_dir;
  }
  return hit;
}

World World::along_path(const VehicleMotion& motion, double s_min, double s_max, double spacing_m) {
  World world;
  const auto count = static_cast<int>(std::floor((s_max - s_min) / spacing_m + 1e-9)) + 1;
  for (int id = 0; id < count; ++id) {
    const double s = s_min + spacing_m * static_cast<double>(id);
    const double t = s / motion.speed_mps;
    const Eigen::Vector3d p = motion.position_enu(t);
    const double yaw = motion.yaw(t);
    const Eigen::Vector2d left(-std::sin(yaw), std::cos(yaw));
    const double side = (id % 2 == 0) ? 4.5 : -4.5;
    Pole pole;
    pole.id = id;
    pole.center_en = p.head<2>() + side * left;
    world.poles.push_back(pole);
  }
  return world;
}

SynthCalibration SynthCalibration::make(int image_downscale) {
  const double f = 1.0 / static_cast<double>(image_downscale);
  SynthCalibration c;
  c.velo_from_imu.linear() = rot_zyx(deg(0.85), deg(-0.12), deg(0.04));
  c.velo_from_imu.translation() = Eigen::Vector3d(-0.81, 0.32, -0.80);

  Eigen::Matrix3d velo_to_cam_axes;
  velo_to_cam_axes << 0, -1, 0, 0, 0, -1, 1, 0, 0;
  c.cam0_from_velo.linear() = rot_zyx(deg(0.4), deg(-0.2), deg(0.1)) * velo_to_cam_axes;
  c.cam0_from_velo.translation() = Eigen::Vector3d(0.0, -0.08, -0.27);

  c.R_rect_00 = rot_zyx(deg(0.25), deg(-0.42), deg(0.56));

  const std::array<Eigen::Vector3d, 4> baselines = {
      Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(-0.537, 0.005, -0.012),
      Eigen::Vector3d(0.06, 0.0003, 0.0026), Eigen::Vector3d(-0.473, 0.0055, -0.0052)};
  const std::array<Eigen::Matrix3d, 4> rotations = {
      Eigen::Matrix3d::Identity(), rot_zyx(deg(0.5), deg(-1.75), deg(1.07)),
      rot_zyx(deg(-0.19), deg(-0.26), deg(0.3)), rot_zyx(deg(0.1), deg(-1.39), deg(0.97))};
  const std::array<double, 4> fx = {984, 990, 960, 904};
  const std::array<double, 4> fy = {981, 988, 957, 902};
  const std::array<double, 4> cx = {690, 702, 696, 696};
  const std::array<double, 4> cy = {233, 246, 224, 224};
  const std::array<std::array<double, 5>, 4> dist = {{{-0.373, 0.204, 0.0022, 0.0014, -0.072},
                                                      {-0.364, 0.179, 0.0011, -0.0006, -0.053},
                                                      {-0.369, 0.197, 0.0014, 0.0006, -0.068},
                                                      {-0.364, 0.179, 0.0006, -0.0004, -0.054}}};
  Eigen::Matrix3d K_rect;
  K_rect << 721.5 * f, 0, 609.6 * f, 0, 721.5 * f, 172.9 * f, 0, 0, 1;

  for (std::size_t i = 0; i < 4; ++i) {
    SynthCamera& cam = c.cameras[i];
    cam.width = static_cast<int>(std::lround(1392.0 * f));
    cam.height = static_cast<int>(std::lround(512.0 * f));
    cam.K << fx[i] * f, 0, cx[i] * f, 0, fy[i] * f, cy[i] * f, 0, 0, 1;
    cam.D = dist[i];
    cam.R = rotations[i];
    cam.T = baselines[i];
    cam.rect_width = static_cast<int>(std::lround(1242.0 * f));
    cam.rect_height = static_cast<int>(std::lround(375.0 * f));
    cam.R_rect = c.R_rect_00 * cam.R.transpose();
    const Eigen::Vector3d t_rect = c.R_rect_00 * cam.R.transpose() * cam.T;
    Eigen::Matrix<double, 3, 4> Rt;
    Rt.leftCols<3>().setIdentity();
    Rt.col(3) = t_rect;
    cam.P_rect = K_rect * Rt;
  }
  return c;
}

Eigen::Isometry3d SynthCalibration::cam0_from_rect(int cam) const {
  const SynthCamera& c = cameras.at(static_cast<std::size_t>(cam));
  const Eigen::Vector3d t_rect = R_rect_00 * c.R.transpose() * c.T;
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = R_rect_00.transpose();
  T.translation() = -R_rect_00.transpose() * t_rect;
  return T;
}

Eigen::Isometry3d SynthCalibration::cam0_from_raw(int cam) const {
  const SynthCamera& c = cameras.at(static_cast<std::size_t>(cam));
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = c.R.transpose();
  T.translation() = -c.R.transpose() * c.T;
  return T;
}

Eigen::Vector2d distort_normalized(const Eigen::Vector2d& p, const std::array<double, 5>& D) {
  const double x = p.x();
  const double y = p.y();
  const double r2 = x * x + y * y;
  const double radial = 1.0 + D[0] * r2 + D[1] * r2 * r2 + D[4] * r2 * r2 * r2;
  return {x * radial + 2.0 * D[2] * x * y + D[3] * (r2 + 2.0 * x * x),
          y * radial + D[2] * (r2 + 2.0 * y * y) + 2.0 * D[3] * x * y};
}

Eigen::Vector2d undistort_normalized(const Eigen::Vector2d& p_distorted,
                                     const std::array<double, 5>& D, int iterations) {
  Eigen::Vector2d p = p_distorted;
  for (int i = 0; i < iterations; ++i) {
    const double x = p.x();
    const double y = p.y();
    const double r2 = x * x + y * y;
    const double radial = 1.0 + D[0] * r2 + D[1] * r2 * r2 + D[4] * r2 * r2 * r2;
    const double dx = 2.0 * D[2] * x * y + D[3] * (r2 + 2.0 * x * x);
    const double dy = D[2] * (r2 + 2.0 * y * y) + 2.0 * D[3] * x * y;
    p = Eigen::Vector2d((p_distorted.x() - dx) / radial, (p_distorted.y() - dy) / radial);
  }
  return p;
}

Eigen::Vector3d geodetic_from_enu(const GeodeticOrigin& origin, const Eigen::Vector3d& enu) {
  constexpr double a = 6378137.0;
  constexpr double flat = 1.0 / 298.257223563;
  constexpr double e2 = flat * (2.0 - flat);
  const double phi0 = deg(origin.lat_deg);
  const double lam0 = deg(origin.lon_deg);
  const double n0 = a / std::sqrt(1.0 - e2 * std::sin(phi0) * std::sin(phi0));
  const Eigen::Vector3d ecef0((n0 + origin.alt_m) * std::cos(phi0) * std::cos(lam0),
                              (n0 + origin.alt_m) * std::cos(phi0) * std::sin(lam0),
                              (n0 * (1.0 - e2) + origin.alt_m) * std::sin(phi0));
  Eigen::Matrix3d enu_from_ecef;
  enu_from_ecef << -std::sin(lam0), std::cos(lam0), 0.0,                                   //
      -std::sin(phi0) * std::cos(lam0), -std::sin(phi0) * std::sin(lam0), std::cos(phi0),  //
      std::cos(phi0) * std::cos(lam0), std::cos(phi0) * std::sin(lam0), std::sin(phi0);
  const Eigen::Vector3d ecef = ecef0 + enu_from_ecef.transpose() * enu;

  const double lam = std::atan2(ecef.y(), ecef.x());
  const double p = std::hypot(ecef.x(), ecef.y());
  double phi = std::atan2(ecef.z(), p * (1.0 - e2));
  double h = 0.0;
  for (int i = 0; i < 10; ++i) {
    const double s = std::sin(phi);
    const double n = a / std::sqrt(1.0 - e2 * s * s);
    h = p / std::cos(phi) - n;
    phi = std::atan2(ecef.z(), p * (1.0 - e2 * n / (n + h)));
  }
  return {phi * 180.0 / kPi, lam * 180.0 / kPi, h};
}

}  // namespace rs::synth
