#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

#include <fmt/format.h>

#include "geo_test_util.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/timestamps.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/synth/world.hpp"

namespace rs::geo {
namespace {

using test_util::tiny_date;
using test_util::tiny_drive;

TEST(Deskew, SweepFractionFollowsHdl64Rotation) {
  constexpr auto kCw = SpinDirection::kClockwise;
  constexpr auto kCcw = SpinDirection::kCounterClockwise;
  EXPECT_NEAR(sweep_fraction(-1.0F, 1e-6F, kCw), 0.0, 1e-6);  // starts facing backwards
  EXPECT_NEAR(sweep_fraction(0.0F, 1.0F, kCw), 0.25, 1e-9);   // left
  EXPECT_NEAR(sweep_fraction(1.0F, 0.0F, kCw), 0.5, 1e-9);    // front at mid-sweep
  EXPECT_NEAR(sweep_fraction(0.0F, -1.0F, kCw), 0.75, 1e-9);  // right
  EXPECT_NEAR(sweep_fraction(0.0F, 1.0F, kCcw), 0.75, 1e-9);
  EXPECT_NEAR(sweep_fraction(1.0F, 0.0F, kCcw), 0.5, 1e-9);
  for (const float y : {-1e-7F, 0.0F, 1e-7F}) {
    const double f = sweep_fraction(-1.0F, y, kCw);
    EXPECT_GE(f, 0.0);
    EXPECT_LT(f, 1.0);
  }
}

struct Pole {
  double e;
  double n;
  double r;
  double h;
};

/// Distance from a world point to the synthetic scene (flat ground z = 0 + vertical poles).
double scene_distance(const Eigen::Vector3d& q, const std::vector<Pole>& poles) {
  double best = std::abs(q.z());
  for (const Pole& p : poles) {
    const double radial = std::hypot(q.x() - p.e, q.y() - p.n) - p.r;
    const double dz = std::max(0.0, q.z() - p.h);
    const double dr = q.z() <= p.h ? std::abs(radial) : std::max(radial, 0.0);
    best = std::min(best, std::hypot(dr, dz));
  }
  return best;
}

double median(std::vector<double> v) {
  const auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
  std::nth_element(v.begin(), mid, v.end());
  return *mid;
}

class SynthDeskew : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto oxts = io::read_oxts_sensor(tiny_drive("_extract") / "oxts");
    ASSERT_TRUE(oxts.ok());
    const synth::GeodeticOrigin o;
    pre::TrajectoryOptions opts;
    opts.origin = pre::Geodetic{o.lat_deg, o.lon_deg, o.alt_m};
    traj_ = *pre::trajectory_from_oxts(*oxts, opts);
    const auto calib = io::read_calibration(tiny_date());
    ASSERT_TRUE(calib.ok());
    velo_from_imu_ = Rig::from_calibration(*calib)->velo_from_imu();
    const auto velo = tiny_drive("_extract") / "velodyne_points";
    starts_ = *io::read_timestamps(velo / "timestamps_start.txt");
    ends_ = *io::read_timestamps(velo / "timestamps_end.txt");
    mids_ = *io::read_timestamps(velo / "timestamps.txt");
    for (std::size_t k = 0; k < mids_.size(); ++k) {
      // Ground is flat and the motion planar, so ground returns hide skew; keep pole returns
      // (the generator encodes them as intensity >= 0.6).
      const auto cloud = io::read_velodyne_txt(velo / "data" / fmt::format("{:010d}.txt", k));
      ASSERT_TRUE(cloud.ok());
      io::PointCloud poles;
      for (const auto& p : *cloud) {
        if (p.intensity >= 0.55F) {
          poles.push_back(p);
        }
      }
      sweeps_.push_back(poles);
    }
    for (const auto& row : test_util::read_csv(tiny_drive("_truth") / "landmarks.csv")) {
      poles_.push_back({row[1], row[2], row[3], row[4]});
    }
  }

  [[nodiscard]] double scene_error(const io::PointCloud& cloud, Timestamp ref) const {
    const Eigen::Isometry3d w = *world_from_velo(traj_, velo_from_imu_, ref);
    std::vector<double> err;
    err.reserve(cloud.size());
    for (const auto& p : cloud) {
      err.push_back(scene_distance(w * Eigen::Vector3d(p.x, p.y, p.z), poles_));
    }
    return median(err);
  }

  pre::Trajectory traj_;
  Eigen::Isometry3d velo_from_imu_ = Eigen::Isometry3d::Identity();
  std::vector<Timestamp> starts_;
  std::vector<Timestamp> ends_;
  std::vector<Timestamp> mids_;
  std::vector<io::PointCloud> sweeps_;  // pole returns only
  std::vector<Pole> poles_;
};

TEST_F(SynthDeskew, RecoversRigidSceneGeometry) {
  ASSERT_GE(sweeps_.size(), 2U);
  ASSERT_GT(sweeps_[0].size(), 40U);
  for (std::size_t k = 0; k < sweeps_.size(); ++k) {
    const SweepTiming timing{starts_[k], ends_[k]};
    const auto cw = deskew(sweeps_[k], timing, mids_[k], traj_, velo_from_imu_);
    const auto ccw = deskew(sweeps_[k], timing, mids_[k], traj_, velo_from_imu_,
                            {.direction = SpinDirection::kCounterClockwise});
    ASSERT_TRUE(cw.ok() && ccw.ok());
    ASSERT_EQ(cw->size(), sweeps_[k].size());
    const double e_raw = scene_error(sweeps_[k], mids_[k]);
    const double e_cw = scene_error(*cw, mids_[k]);
    const double e_ccw = scene_error(*ccw, mids_[k]);
    std::cout << "[synthetic] sweep " << k << ": median scene error raw " << e_raw
              << " m, deskewed " << e_cw << " m, wrong spin " << e_ccw << " m\n";
    EXPECT_LT(e_cw, 0.02);
    EXPECT_GT(e_raw, 5.0 * e_cw);
    EXPECT_GT(e_ccw, 5.0 * e_cw);
  }
}

TEST_F(SynthDeskew, RejectsTimesOutsideTrajectory) {
  const Timestamp late = add_ns(traj_.poses().back().t, 1'000'000'000);
  const auto r = deskew(sweeps_[0], {starts_[0], late}, mids_[0], traj_, velo_from_imu_);
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().code, ErrorCode::kOutOfRange);
  EXPECT_FALSE(deskew(sweeps_[0], {ends_[0], starts_[0]}, mids_[0], traj_, velo_from_imu_).ok());
}

TEST(ScanResidual, BasicCases) {
  const io::PointCloud a = {{0, 0, 0, 0}, {1, 0, 0, 0}, {0, 1, 0, 0}, {5, 5, 5, 0}};
  const auto same = scan_residual(a, a, Eigen::Isometry3d::Identity(), 0.5);
  EXPECT_EQ(same.total, 4U);
  EXPECT_EQ(same.matched, 4U);
  EXPECT_DOUBLE_EQ(same.median_m, 0.0);
  Eigen::Isometry3d shift = Eigen::Isometry3d::Identity();
  shift.translation() = Eigen::Vector3d(0, 0, 0.1);
  const auto shifted = scan_residual(a, a, shift, 0.5);
  EXPECT_EQ(shifted.matched, 4U);
  EXPECT_NEAR(shifted.median_m, 0.1, 1e-6);
  EXPECT_NEAR(shifted.mean_m, 0.1, 1e-6);
  shift.translation() = Eigen::Vector3d(0, 0, 2.0);
  EXPECT_EQ(scan_residual(a, a, shift, 0.5).matched, 0U);
  EXPECT_EQ(scan_residual({}, a, shift, 0.5).total, 0U);
  EXPECT_EQ(scan_residual(a, {}, shift, 0.5).matched, 0U);
  const io::PointCloud neg = {{-0.05F, -0.05F, -0.05F, 0}};
  const io::PointCloud pos = {{0.05F, 0.05F, 0.05F, 0}};
  EXPECT_EQ(scan_residual(neg, pos, Eigen::Isometry3d::Identity(), 0.5).matched, 1U);
}

}  // namespace
}  // namespace rs::geo
