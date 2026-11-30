#pragma once

#include <Eigen/Core>

namespace rs::pre {

/// WGS84 ellipsoid.
inline constexpr double kWgs84A = 6378137.0;
inline constexpr double kWgs84F = 1.0 / 298.257223563;
inline constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);

struct Geodetic {
  double lat_deg = 0.0;
  double lon_deg = 0.0;
  double alt_m = 0.0;  // ellipsoidal height
};

[[nodiscard]] Eigen::Vector3d ecef_from_geodetic(const Geodetic& g) noexcept;
/// Closed-form inverse (Heikkinen / Zhu); sub-millimetre for |h| < 10 km.
[[nodiscard]] Geodetic geodetic_from_ecef(const Eigen::Vector3d& ecef) noexcept;

/// Local tangent plane anchored at `origin`: x east, y north, z up (metres).
class LocalEnu {
 public:
  explicit LocalEnu(const Geodetic& origin) noexcept;
  [[nodiscard]] Eigen::Vector3d to_enu(const Geodetic& g) const noexcept;
  [[nodiscard]] Geodetic to_geodetic(const Eigen::Vector3d& enu) const noexcept;
  [[nodiscard]] const Geodetic& origin() const noexcept { return origin_; }
  [[nodiscard]] const Eigen::Matrix3d& enu_from_ecef() const noexcept { return enu_from_ecef_; }

 private:
  Geodetic origin_;
  Eigen::Vector3d origin_ecef_;
  Eigen::Matrix3d enu_from_ecef_;
};

/// KITTI devkit (convertOxtsToPose.m) spherical Mercator: scale = cos(lat0),
/// x = scale * R * lon, y = scale * R * ln(tan((90 + lat) / 2)), R = 6378137 m.
[[nodiscard]] double mercator_scale(double lat0_deg) noexcept;
[[nodiscard]] Eigen::Vector2d mercator_xy(double lat_deg, double lon_deg, double scale) noexcept;

}  // namespace rs::pre
