#include <gtest/gtest.h>

#include <sstream>
#include <string>

#include "roadsense/io/oxts.hpp"
#include "roadsense/preprocess/trajectory.hpp"
#include "roadsense/synth/world.hpp"
#include "test_support.hpp"

namespace rs::pre {
namespace {

namespace fs = std::filesystem;

fs::path tiny_drive(const std::string& suffix) {
  return fs::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate /
         (std::string(test::kTinyDrive) + suffix);
}

struct TruthRow {
  std::int64_t t_ns = 0;
  Eigen::Vector3d enu;
  double yaw = 0.0;
};

std::vector<TruthRow> read_truth() {
  std::vector<TruthRow> rows;
  const auto lines = test::read_lines(tiny_drive("_truth") / "oxts_truth.csv");
  for (std::size_t i = 1; i < lines.size(); ++i) {
    std::string line = lines[i];
    for (char& c : line) {
      c = c == ',' ? ' ' : c;
    }
    std::istringstream in(line);
    int idx = 0;
    TruthRow r;
    double speed = 0.0;
    in >> idx >> r.t_ns >> r.enu.x() >> r.enu.y() >> r.enu.z() >> r.yaw >> speed;
    rows.push_back(r);
  }
  return rows;
}

io::OxtsSample sample(std::int64_t t_ns, double lat, double lon, double ve, double vn) {
  io::OxtsSample s;
  s.t.ns = t_ns;
  s.packet.lat = lat;
  s.packet.lon = lon;
  s.packet.ve = ve;
  s.packet.vn = vn;
  return s;
}

TEST(Trajectory, ReproducesSyntheticGroundTruth) {
  const auto oxts = io::read_oxts_sensor(tiny_drive("_extract") / "oxts");
  ASSERT_TRUE(oxts.ok()) << oxts.error().describe();
  const synth::GeodeticOrigin o;
  TrajectoryOptions opts;
  opts.origin = Geodetic{o.lat_deg, o.lon_deg, o.alt_m};
  const auto traj = trajectory_from_oxts(*oxts, opts);
  ASSERT_TRUE(traj.ok()) << traj.error().describe();
  const auto truth = read_truth();
  ASSERT_EQ(truth.size(), traj->size());
  double max_err = 0.0;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    const Pose& p = traj->poses()[i];
    EXPECT_EQ(p.t.ns, truth[i].t_ns);
    max_err = std::max(max_err, (p.position - truth[i].enu).norm());
    const Eigen::Vector3d fwd = p.world_from_imu * Eigen::Vector3d::UnitX();
    EXPECT_NEAR(std::atan2(fwd.y(), fwd.x()), truth[i].yaw, 1e-9);
  }
  EXPECT_LT(max_err, 1e-4);  // limited by the 12-digit OXTS text, not by the conversion
}

TEST(Trajectory, DefaultOriginIsFirstPacketAndMercatorAgrees) {
  const auto oxts = io::read_oxts_sensor(tiny_drive("_extract") / "oxts");
  ASSERT_TRUE(oxts.ok());
  const auto enu = trajectory_from_oxts(*oxts);
  TrajectoryOptions m;
  m.projection = Projection::kKittiMercator;
  const auto merc = trajectory_from_oxts(*oxts, m);
  ASSERT_TRUE(enu.ok() && merc.ok());
  EXPECT_LT(enu->poses().front().position.norm(), 1e-9);
  EXPECT_LT(merc->poses().front().position.norm(), 1e-9);
  for (std::size_t i = 0; i < enu->size(); ++i) {
    EXPECT_LT((enu->poses()[i].position - merc->poses()[i].position).norm(), 0.02);
  }
  EXPECT_NEAR(enu->path_length_m(), 8.0 * 0.55, 0.05);  // 8 m/s for 55 x 10 ms
}

TEST(Trajectory, DeadReckoningMatchesGnssOnCleanData) {
  const auto oxts = io::read_oxts_sensor(tiny_drive("_extract") / "oxts");
  ASSERT_TRUE(oxts.ok());
  const auto enu = trajectory_from_oxts(*oxts);
  ASSERT_TRUE(enu.ok());
  const Trajectory dr = dead_reckon(*oxts, *enu);
  ASSERT_EQ(dr.size(), enu->size());
  EXPECT_LT((dr.poses().back().position - enu->poses().back().position).norm(), 0.01);
}

TEST(Trajectory, InterpolatesBetweenPoses) {
  std::vector<io::OxtsSample> s{sample(0, 49.0, 8.0, 1.0, 0.0),
                                sample(1'000'000'000, 49.0, 8.0 + 1e-4, 3.0, 0.0)};
  s[1].packet.yaw = 1.0;
  const auto traj = trajectory_from_oxts(s);
  ASSERT_TRUE(traj.ok());
  const auto mid = traj->at(Timestamp{500'000'000});
  ASSERT_TRUE(mid.ok());
  EXPECT_NEAR(mid->position.x(), 0.5 * traj->poses()[1].position.x(), 1e-9);
  EXPECT_NEAR(mid->velocity.x(), 2.0, 1e-12);
  EXPECT_NEAR(Eigen::AngleAxisd(mid->world_from_imu).angle(), 0.5, 1e-9);
  const auto exact = traj->at(Timestamp{1'000'000'000});
  ASSERT_TRUE(exact.ok());
  EXPECT_EQ(exact->position, traj->poses()[1].position);
  EXPECT_EQ(traj->at(Timestamp{-1}).error().code, ErrorCode::kOutOfRange);
  EXPECT_EQ(traj->at(Timestamp{1'000'000'001}).error().code, ErrorCode::kOutOfRange);
}

TEST(Trajectory, RejectsBadInput) {
  EXPECT_EQ(trajectory_from_oxts({}).error().code, ErrorCode::kInvalidArgument);
  const std::vector<io::OxtsSample> dup{sample(5, 49.0, 8.0, 0, 0), sample(5, 49.0, 8.0, 0, 0)};
  EXPECT_EQ(trajectory_from_oxts(dup).error().code, ErrorCode::kInconsistent);
  const std::vector<io::OxtsSample> back{sample(5, 49.0, 8.0, 0, 0), sample(4, 49.0, 8.0, 0, 0)};
  EXPECT_EQ(trajectory_from_oxts(back).error().code, ErrorCode::kInconsistent);
  EXPECT_TRUE(Trajectory().at(Timestamp{0}).error().code == ErrorCode::kOutOfRange);
}

}  // namespace
}  // namespace rs::pre
