// Optimised hot paths against the reference implementations in bench/baseline.

#include <gtest/gtest.h>

#include <fmt/format.h>
#include <array>
#include <cmath>

#include "baseline/baseline.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/text.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/filters.hpp"
#include "roadsense/preprocess/trajectory.hpp"
#include "test_support.hpp"

namespace rs {
namespace {

std::filesystem::path tiny_date() {
  return std::filesystem::path(RS_FIXTURE_DIR) / "synth_tiny" / "2030_01_01";
}
std::filesystem::path tiny_extract() { return tiny_date() / "2030_01_01_drive_0001_extract"; }

bool same(const io::PointXYZI& a, const io::PointXYZI& b) {
  return a.x == b.x && a.y == b.y && a.z == b.z && a.intensity == b.intensity;
}

io::PointCloud sweep(std::size_t k) {
  const auto r = io::read_velodyne_txt(tiny_extract() / "velodyne_points" / "data" /
                                       fmt::format("{:010d}.txt", k));
  EXPECT_TRUE(r.ok());
  return r.ok() ? *r : io::PointCloud{};
}

TEST(OptimisedEquivalence, VelodyneTxtReaderIsBitIdentical) {
  for (std::size_t k = 0; k < 3; ++k) {
    const auto path = tiny_extract() / "velodyne_points" / "data" / fmt::format("{:010d}.txt", k);
    const auto a = baseline::read_velodyne_txt(path);
    const auto b = io::read_velodyne_txt(path);
    ASSERT_TRUE(a.ok() && b.ok());
    ASSERT_EQ(a->size(), b->size());
    for (std::size_t i = 0; i < a->size(); ++i) {
      ASSERT_TRUE(same((*a)[i], (*b)[i])) << i;
    }
  }
}

TEST(OptimisedEquivalence, SplitWsIntoMatchesSplitWs) {
  for (const std::string_view s : {"", "  ", "a", " a  b\tc ", "1 2 3 4 5 6", "\t\tx"}) {
    const auto ref = io::split_ws(s);
    std::array<std::string_view, 4> tok{};
    const std::size_t n = io::split_ws_into(s, tok);
    ASSERT_EQ(n, ref.size()) << s;
    for (std::size_t i = 0; i < std::min<std::size_t>(n, tok.size()); ++i) {
      EXPECT_EQ(tok.at(i), ref[i]);
    }
  }
}

TEST(OptimisedEquivalence, VoxelDownsampleIsBitIdentical) {
  const io::PointCloud cloud = sweep(0);
  for (const float voxel : {0.05F, 0.2F, 1.0F}) {
    const auto a = baseline::voxel_downsample(cloud, voxel);
    const auto b = pre::voxel_downsample(cloud, voxel);
    ASSERT_TRUE(a.ok() && b.ok());
    ASSERT_EQ(a->size(), b->size());
    for (std::size_t i = 0; i < a->size(); ++i) {
      ASSERT_TRUE(same((*a)[i], (*b)[i])) << voxel << " " << i;
    }
  }
}

TEST(OptimisedEquivalence, ScanResidualIsIdentical) {
  const io::PointCloud a = sweep(0);
  const io::PointCloud b = sweep(1);
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(0.3, -0.1, 0.02);
  for (const double gate : {0.2, 0.5, 2.0}) {
    const auto r0 = baseline::scan_residual(b, a, t, gate);
    const auto r1 = geo::scan_residual(b, a, t, gate);
    EXPECT_EQ(r0.matched, r1.matched);
    EXPECT_EQ(r0.total, r1.total);
    EXPECT_DOUBLE_EQ(r0.median_m, r1.median_m);
    EXPECT_NEAR(r0.mean_m, r1.mean_m, 1e-12);
  }
}

TEST(OptimisedEquivalence, DeskewMatchesPerPointInterpolation) {
  const auto oxts = io::read_oxts_sensor(tiny_extract() / "oxts");
  const auto calib = io::read_calibration(tiny_date());
  ASSERT_TRUE(oxts.ok() && calib.ok());
  const auto traj = pre::trajectory_from_oxts(*oxts);
  const auto rig = geo::Rig::from_calibration(*calib);
  const auto drive = io::open_drive(tiny_extract());
  ASSERT_TRUE(traj.ok() && rig.ok() && drive.ok());
  const io::SensorStream* velo = drive->find("velodyne_points");
  ASSERT_NE(velo, nullptr);
  for (std::size_t k = 0; k < velo->stamps.size(); ++k) {
    const io::PointCloud cloud = sweep(k);
    const geo::SweepTiming timing{velo->sweep_start[k], velo->sweep_end[k]};
    for (const auto dir : {geo::SpinDirection::kClockwise, geo::SpinDirection::kCounterClockwise}) {
      geo::DeskewOptions opts;
      opts.direction = dir;
      const auto a =
          baseline::deskew(cloud, timing, velo->stamps[k], *traj, rig->velo_from_imu(), opts);
      const auto b = geo::deskew(cloud, timing, velo->stamps[k], *traj, rig->velo_from_imu(), opts);
      ASSERT_EQ(a.ok(), b.ok());
      if (!a.ok()) {
        EXPECT_EQ(a.error().code, b.error().code);
        continue;
      }
      double max_err = 0.0;
      for (std::size_t i = 0; i < a->size(); ++i) {
        const io::PointXYZI& p = (*a)[i];
        const io::PointXYZI& q = (*b)[i];
        max_err = std::max(
            max_err, std::hypot(static_cast<double>(p.x - q.x), static_cast<double>(p.y - q.y),
                                static_cast<double>(p.z - q.z)));
        ASSERT_EQ(p.intensity, q.intensity);
      }
      EXPECT_LT(max_err, 1e-4) << "sweep " << k;
    }
  }
}

}  // namespace
}  // namespace rs
