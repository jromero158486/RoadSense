#include <gtest/gtest.h>

#include <numbers>

#include "roadsense/preprocess/geodesy.hpp"
#include "roadsense/preprocess/units.hpp"
#include "roadsense/synth/world.hpp"

namespace rs::pre {
namespace {

TEST(Units, Conversions) {
  EXPECT_DOUBLE_EQ(deg_to_rad(180.0), std::numbers::pi);
  EXPECT_DOUBLE_EQ(rad_to_deg(std::numbers::pi / 2.0), 90.0);
  EXPECT_DOUBLE_EQ(kmh_to_mps(36.0), 10.0);
  EXPECT_DOUBLE_EQ(mps_to_kmh(10.0), 36.0);
  EXPECT_NEAR(wrap_angle(3.0 * std::numbers::pi), std::numbers::pi, 1e-12);
  EXPECT_NEAR(wrap_angle(-std::numbers::pi), std::numbers::pi, 1e-12);
  EXPECT_NEAR(wrap_angle(0.5), 0.5, 1e-15);
}

TEST(Units, ImuRotationFollowsDevkitConvention) {
  // yaw = +90 deg: the IMU x axis (forward) points north.
  const Eigen::Vector3d fwd =
      world_from_imu(0.0, 0.0, std::numbers::pi / 2.0) * Eigen::Vector3d::UnitX();
  EXPECT_NEAR(fwd.y(), 1.0, 1e-12);
  // positive pitch (Ry) tilts the nose down in a z-up frame.
  const Eigen::Vector3d nose = world_from_imu(0.0, 0.1, 0.0) * Eigen::Vector3d::UnitX();
  EXPECT_LT(nose.z(), 0.0);
  const Eigen::Matrix3d r = world_from_imu(0.1, -0.2, 2.5).toRotationMatrix();
  const Eigen::Matrix3d expected = (Eigen::AngleAxisd(2.5, Eigen::Vector3d::UnitZ()) *
                                    Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
                                    Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX()))
                                       .toRotationMatrix();
  EXPECT_LT((r - expected).norm(), 1e-12);
}

TEST(Units, NavStateFromOxts) {
  io::OxtsPacket p;
  p.ve = 3.0;
  p.vn = 4.0;
  p.vf = 5.0;
  p.vl = 0.0;
  p.az = 9.8;
  p.wz = 0.1;
  const NavState s = nav_from_oxts(p);
  EXPECT_DOUBLE_EQ(s.velocity_enu.x(), 3.0);
  EXPECT_DOUBLE_EQ(s.velocity_enu.y(), 4.0);
  EXPECT_DOUBLE_EQ(s.speed_mps, 5.0);
  EXPECT_DOUBLE_EQ(s.accel_body.z(), 9.8);
  EXPECT_DOUBLE_EQ(s.gyro_body.z(), 0.1);
}

TEST(Geodesy, KnownEcefPoints) {
  const Eigen::Vector3d eq = ecef_from_geodetic({0.0, 0.0, 0.0});
  EXPECT_NEAR(eq.x(), kWgs84A, 1e-6);
  EXPECT_NEAR(eq.y(), 0.0, 1e-6);
  const Eigen::Vector3d pole = ecef_from_geodetic({90.0, 0.0, 0.0});
  EXPECT_NEAR(pole.z(), kWgs84A * (1.0 - kWgs84F), 1e-6);  // semi-minor axis 6356752.314 m
  EXPECT_NEAR(pole.z(), 6356752.314245, 1e-5);
}

TEST(Geodesy, EcefRoundTripIsSubMillimetre) {
  for (double lat = -89.0; lat <= 89.0; lat += 7.3) {
    for (double lon = -179.0; lon <= 179.0; lon += 23.7) {
      for (const double h : {-100.0, 0.0, 112.0, 3000.0}) {
        const Geodetic g = geodetic_from_ecef(ecef_from_geodetic({lat, lon, h}));
        EXPECT_NEAR(g.lat_deg, lat, 1e-9);
        EXPECT_NEAR(g.lon_deg, lon, 1e-9);
        EXPECT_NEAR(g.alt_m, h, 1e-4);
      }
    }
  }
  const Geodetic np = geodetic_from_ecef(ecef_from_geodetic({90.0, 0.0, 50.0}));
  EXPECT_DOUBLE_EQ(np.lat_deg, 90.0);
  EXPECT_NEAR(np.alt_m, 50.0, 1e-6);
}

TEST(Geodesy, LocalEnuAxes) {
  const LocalEnu enu({49.011, 8.423, 112.0});
  EXPECT_LT(enu.to_enu({49.011, 8.423, 112.0}).norm(), 1e-6);
  const Eigen::Vector3d north = enu.to_enu({49.012, 8.423, 112.0});
  EXPECT_NEAR(north.x(), 0.0, 1e-3);
  EXPECT_NEAR(north.y(), 111.2, 0.2);  // ~111.2 km per degree of latitude at 49 N
  const Eigen::Vector3d east = enu.to_enu({49.011, 8.424, 112.0});
  EXPECT_NEAR(east.x(), 73.1, 0.2);  // 111.3 km * cos(49 deg)
  const Eigen::Vector3d up = enu.to_enu({49.011, 8.423, 122.0});
  EXPECT_NEAR(up.z(), 10.0, 1e-6);
  const Eigen::Matrix3d r = enu.enu_from_ecef();
  EXPECT_LT((r * r.transpose() - Eigen::Matrix3d::Identity()).norm(), 1e-12);
}

TEST(Geodesy, AgreesWithIndependentSynthImplementation) {
  // The synthetic generator inverts ENU -> geodetic iteratively; our closed form must invert it.
  const synth::GeodeticOrigin o;
  const LocalEnu enu({o.lat_deg, o.lon_deg, o.alt_m});
  for (const Eigen::Vector3d& p :
       {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(100, -50, 1), Eigen::Vector3d(-2500, 4000, 30)}) {
    const Eigen::Vector3d lla = synth::geodetic_from_enu(o, p);
    EXPECT_LT((enu.to_enu({lla.x(), lla.y(), lla.z()}) - p).norm(), 1e-6);
    const Geodetic g = enu.to_geodetic(p);
    EXPECT_NEAR(g.lat_deg, lla.x(), 1e-10);
    EXPECT_NEAR(g.lon_deg, lla.y(), 1e-10);
  }
}

TEST(Geodesy, MercatorMatchesEnuLocally) {
  // Devkit Mercator and tangent-plane ENU agree to < 0.5 % within a few hundred metres.
  const double lat0 = 49.011;
  const double s = mercator_scale(lat0);
  const LocalEnu enu({lat0, 8.423, 0.0});
  const Eigen::Vector2d m0 = mercator_xy(lat0, 8.423, s);
  const Eigen::Vector2d m = mercator_xy(lat0 + 0.002, 8.426, s) - m0;
  const Eigen::Vector3d e = enu.to_enu({lat0 + 0.002, 8.426, 0.0});
  EXPECT_LT((m - e.head<2>()).norm(), 0.005 * e.norm());
}

}  // namespace
}  // namespace rs::pre
