#include "roadsense/preprocess/geodesy.hpp"

#include <cmath>

#include "roadsense/preprocess/units.hpp"

namespace rs::pre {

Eigen::Vector3d ecef_from_geodetic(const Geodetic& g) noexcept {
  const double phi = deg_to_rad(g.lat_deg);
  const double lam = deg_to_rad(g.lon_deg);
  const double s = std::sin(phi);
  const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * s * s);
  return {(n + g.alt_m) * std::cos(phi) * std::cos(lam),
          (n + g.alt_m) * std::cos(phi) * std::sin(lam), (n * (1.0 - kWgs84E2) + g.alt_m) * s};
}

Geodetic geodetic_from_ecef(const Eigen::Vector3d& ecef) noexcept {
  // Heikkinen (1982), exact closed form as given by Zhu (1994).
  const double a = kWgs84A;
  const double b = a * (1.0 - kWgs84F);
  const double e2 = kWgs84E2;
  const double ep2 = (a * a - b * b) / (b * b);
  const double x = ecef.x();
  const double y = ecef.y();
  const double z = ecef.z();
  const double p = std::hypot(x, y);
  if (p < 1e-9) {  // on the polar axis
    return {z >= 0.0 ? 90.0 : -90.0, 0.0, std::abs(z) - b};
  }
  const double f = 54.0 * b * b * z * z;
  const double g = p * p + (1.0 - e2) * z * z - e2 * (a * a - b * b);
  const double c = e2 * e2 * f * p * p / (g * g * g);
  const double s = std::cbrt(1.0 + c + std::sqrt(c * c + 2.0 * c));
  const double k = s + 1.0 + 1.0 / s;
  const double pp = f / (3.0 * k * k * g * g);
  const double q = std::sqrt(1.0 + 2.0 * e2 * e2 * pp);
  const double r0 = -(pp * e2 * p) / (1.0 + q) +
                    std::sqrt(0.5 * a * a * (1.0 + 1.0 / q) -
                              pp * (1.0 - e2) * z * z / (q * (1.0 + q)) - 0.5 * pp * p * p);
  const double pe = p - e2 * r0;
  const double u = std::hypot(pe, z);
  const double v = std::sqrt(pe * pe + (1.0 - e2) * z * z);
  const double z0 = b * b * z / (a * v);
  return {rad_to_deg(std::atan2(z + ep2 * z0, p)), rad_to_deg(std::atan2(y, x)),
          u * (1.0 - b * b / (a * v))};
}

LocalEnu::LocalEnu(const Geodetic& origin) noexcept
    : origin_(origin), origin_ecef_(ecef_from_geodetic(origin)) {
  const double phi = deg_to_rad(origin.lat_deg);
  const double lam = deg_to_rad(origin.lon_deg);
  const double sp = std::sin(phi);
  const double cp = std::cos(phi);
  const double sl = std::sin(lam);
  const double cl = std::cos(lam);
  enu_from_ecef_ << -sl, cl, 0.0,  //
      -sp * cl, -sp * sl, cp,      //
      cp * cl, cp * sl, sp;
}

Eigen::Vector3d LocalEnu::to_enu(const Geodetic& g) const noexcept {
  return enu_from_ecef_ * (ecef_from_geodetic(g) - origin_ecef_);
}

Geodetic LocalEnu::to_geodetic(const Eigen::Vector3d& enu) const noexcept {
  return geodetic_from_ecef(origin_ecef_ + enu_from_ecef_.transpose() * enu);
}

double mercator_scale(double lat0_deg) noexcept { return std::cos(deg_to_rad(lat0_deg)); }

Eigen::Vector2d mercator_xy(double lat_deg, double lon_deg, double scale) noexcept {
  constexpr double kEarthRadius = 6378137.0;
  return {scale * lon_deg * std::numbers::pi * kEarthRadius / 180.0,
          scale * kEarthRadius * std::log(std::tan((90.0 + lat_deg) * std::numbers::pi / 360.0))};
}

}  // namespace rs::pre
