#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <utility>

#include <opencv2/core.hpp>

#include "geometry/geo_test_util.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/player/render.hpp"
#include "roadsense/player/session.hpp"
#include "roadsense/preprocess/filters.hpp"

namespace rs::player {
namespace {

using geo::test_util::tiny_drive;

const Session& tiny() {
  static const Session s = [] {
    auto r = Session::open(tiny_drive("_extract"));
    EXPECT_TRUE(r.ok()) << (r ? "" : r.error().describe());
    return std::move(*r);
  }();
  return s;
}

Stages all_off() {
  return {.sync = false,
          .rectify = false,
          .crop = false,
          .deskew = false,
          .voxel = false,
          .filter = false};
}

bool has_stage(const FrameResult& r, const std::string& name) {
  return std::any_of(r.timings.begin(), r.timings.end(),
                     [&](const StageTiming& t) { return t.name == name; });
}

TEST(PlayerSession, OpensExtractDriveOnly) {
  EXPECT_EQ(tiny().frame_count(), 6U);  // image_00 triggers of the fixture
  const auto sync = Session::open(tiny_drive("_sync"));
  ASSERT_FALSE(sync.ok());
  EXPECT_EQ(sync.error().code, ErrorCode::kInvalidArgument);
  EXPECT_EQ(Session::open(tiny_drive("_extract"), {.camera = 7}).error().code,
            ErrorCode::kInvalidArgument);
  EXPECT_FALSE(Session::open(tiny_drive("_missing")).ok());
}

TEST(PlayerSession, FrameOutOfRangeIsAnError) {
  const auto r = tiny().run(tiny().frame_count(), {});
  ASSERT_FALSE(r.ok());
  EXPECT_EQ(r.error().code, ErrorCode::kInvalidArgument);
}

TEST(PlayerSession, ReusesPreparedDataAndAssociatesWithoutReadingFiles) {
  const auto oxts = io::read_oxts_sensor(tiny().drive().dir / "oxts");
  ASSERT_TRUE(oxts.ok());
  io::Drive drive = tiny().drive();
  drive.dir /= "missing-directory";
  for (auto& stream : drive.streams) {
    stream.dir = drive.dir / stream.name;
  }
  const auto session =
      Session::open(std::move(drive), tiny().rig(), *oxts, tiny().trajectory(false));
  ASSERT_TRUE(session.ok());
  EXPECT_EQ(session->frame_count(), tiny().frame_count());
  EXPECT_EQ(session->trajectory(false).size(), tiny().trajectory(false).size());
  for (bool synced : {true, false}) {
    const auto info = session->associate(1, synced);
    const auto expected = tiny().load(1, synced);
    ASSERT_TRUE(info.ok() && expected.ok());
    EXPECT_EQ(info->image_index, expected->image_index);
    EXPECT_EQ(info->sweep_index, expected->sweep_index);
    EXPECT_EQ(info->sweep_offset_ms, expected->sweep_offset_ms);
    EXPECT_TRUE(info->image.empty());
    EXPECT_TRUE(info->cloud.empty());
    EXPECT_FALSE(session->load(1, synced).ok());
  }
}

TEST(PlayerSession, TimestampSyncBeatsIndexPairing) {
  // The extract has 6 camera triggers but only 4 sweeps: pairing the n-th files drifts apart.
  double synced_worst = 0.0;
  double naive_worst = 0.0;
  for (std::size_t f = 0; f < tiny().frame_count(); ++f) {
    const auto a = tiny().load(f, true);
    const auto b = tiny().load(f, false);
    ASSERT_TRUE(a.ok() && b.ok());
    EXPECT_LE(std::abs(a->image_offset_ms), 50.0);
    if (a->has_sweep) {
      EXPECT_LE(std::abs(a->sweep_offset_ms), 50.0);
      synced_worst = std::max(synced_worst, std::abs(a->sweep_offset_ms));
    }
    naive_worst = std::max(naive_worst, std::abs(b->sweep_offset_ms));
  }
  EXPECT_GT(naive_worst, 50.0);
  EXPECT_LT(synced_worst, naive_worst);
}

TEST(PlayerSession, SyncUsesEachSweepAtMostOnce) {
  std::set<std::size_t> used;
  for (std::size_t f = 0; f < tiny().frame_count(); ++f) {
    const auto in = tiny().load(f, true);
    ASSERT_TRUE(in.ok());
    if (in->has_sweep) {
      EXPECT_TRUE(used.insert(in->sweep_index).second) << "sweep reused at frame " << f;
    }
  }
  EXPECT_FALSE(used.empty());
}

TEST(PlayerSession, RectifyStageChangesImageGeometry) {
  const auto in = tiny().load(1, true);
  ASSERT_TRUE(in.ok());
  const io::CameraCalib& cam = tiny().rig().camera(2);
  const auto on = tiny().process(*in, {});
  Stages s;
  s.rectify = false;
  const auto off = tiny().process(*in, s);
  ASSERT_TRUE(on.ok() && off.ok());
  EXPECT_TRUE(on->rectified);
  EXPECT_EQ(on->image.cols, cam.rect_size.x());
  EXPECT_EQ(on->image.rows, cam.rect_size.y());
  EXPECT_FALSE(off->rectified);
  EXPECT_EQ(off->image.cols, cam.size.x());
  EXPECT_EQ(off->image.rows, cam.size.y());
  EXPECT_TRUE(has_stage(*on, "rectify"));
  EXPECT_FALSE(has_stage(*off, "rectify"));
  // Both paths project the same cloud consistently into their own image.
  for (const auto* r : {&*on, &*off}) {
    EXPECT_FALSE(r->projected.empty());
    for (const auto& p : r->projected) {
      EXPECT_GE(p.u, 0.0F);
      EXPECT_GE(p.v, 0.0F);
      EXPECT_LT(p.u, static_cast<float>(r->image.cols));
      EXPECT_LT(p.v, static_cast<float>(r->image.rows));
    }
  }
}

TEST(PlayerSession, CropAndVoxelOnlyRemovePoints) {
  const auto in = tiny().load(1, true);
  ASSERT_TRUE(in.ok() && in->has_sweep);
  const auto raw = tiny().process(*in, all_off());
  Stages crop = all_off();
  crop.crop = true;
  const auto cropped = tiny().process(*in, crop);
  Stages vox = crop;
  vox.voxel = true;
  vox.voxel_m = 1.0F;
  const auto voxel = tiny().process(*in, vox);
  ASSERT_TRUE(raw.ok() && cropped.ok() && voxel.ok());
  EXPECT_EQ(raw->cloud.size(), in->cloud.size());
  EXPECT_EQ(raw->raw_points, in->cloud.size());
  EXPECT_LE(cropped->cloud.size(), raw->cloud.size());  // fixture has no ego / > 120 m returns
  EXPECT_EQ(cropped->cloud.size(), pre::crop_points(in->cloud, {}).size());
  EXPECT_LT(voxel->cloud.size(), cropped->cloud.size());
}

TEST(PlayerSession, DeskewStageMatchesGeometryModule) {
  const auto in = tiny().load(1, true);
  ASSERT_TRUE(in.ok() && in->has_sweep);
  Stages s = all_off();
  s.sync = true;
  s.deskew = true;
  const auto r = tiny().process(*in, s);
  ASSERT_TRUE(r.ok());
  ASSERT_TRUE(r->warnings.empty()) << r->warnings.front();
  const auto expect = geo::deskew(in->cloud, in->sweep_timing, in->image_time,
                                  tiny().trajectory(false), tiny().rig().velo_from_imu());
  ASSERT_TRUE(expect.ok());
  ASSERT_EQ(r->cloud.size(), expect->size());
  for (std::size_t i = 0; i < r->cloud.size(); ++i) {
    EXPECT_EQ(r->cloud[i].x, (*expect)[i].x);
    EXPECT_EQ(r->cloud[i].y, (*expect)[i].y);
    EXPECT_EQ(r->cloud[i].z, (*expect)[i].z);
  }
  // 8 m/s for up to half a sweep (~0.05 s) moves points by centimetres to decimetres.
  EXPECT_GT(r->max_deskew_m, 0.05);
  EXPECT_LT(r->max_deskew_m, 2.0);
}

TEST(PlayerSession, FilterStageSmoothsImuTrace) {
  const SensorTrace& raw = tiny().trace(false);
  const SensorTrace& lp = tiny().trace(true);
  ASSERT_EQ(raw.t_s.size(), lp.t_s.size());
  ASSERT_GT(raw.t_s.size(), 10U);
  auto roughness = [](const std::vector<float>& x) {
    double sum = 0.0;
    for (std::size_t i = 1; i < x.size(); ++i) {
      sum += std::abs(static_cast<double>(x[i] - x[i - 1]));
    }
    return sum;
  };
  EXPECT_LT(roughness(lp.accel_mps2), 0.5 * roughness(raw.accel_mps2));
  // Synthetic drive: 8 m/s = 28.8 km/h, 0.1 rad/s = 5.73 deg/s.
  const auto r = tiny().run(2, {});
  ASSERT_TRUE(r.ok());
  EXPECT_NEAR(r->speed_kmh, 28.8, 0.5);
  EXPECT_NEAR(r->yaw_rate_dps, 5.73, 0.3);
}

TEST(PlayerSession, PoseFollowsTrajectoryAtImageTime) {
  const auto in = tiny().load(3, true);
  ASSERT_TRUE(in.ok());
  const auto r = tiny().process(*in, {});
  ASSERT_TRUE(r.ok());
  const auto expect = tiny().trajectory(true).at(in->image_time);
  ASSERT_TRUE(expect.ok());
  EXPECT_LT((r->pose.position - expect->position).norm(), 1e-9);
  const Eigen::Isometry3d imu = r->world_from_velo * tiny().rig().velo_from_imu();
  EXPECT_LT((imu.translation() - expect->position).norm(), 1e-9);
}

TEST(PlayerSession, ClampedPoseAndTraceSampling) {
  const pre::Trajectory& t = tiny().trajectory(false);
  const Timestamp before = add_ns(t.poses().front().t, -kNsPerSecond);
  const Timestamp after = add_ns(t.poses().back().t, kNsPerSecond);
  EXPECT_EQ(pose_at_clamped(t, before).t, t.poses().front().t);
  EXPECT_EQ(pose_at_clamped(t, after).t, t.poses().back().t);
  const std::vector<float> ts = {0.0F, 1.0F, 2.0F};
  const std::vector<float> v = {0.0F, 10.0F, 30.0F};
  EXPECT_DOUBLE_EQ(sample_trace(ts, v, -1.0), 0.0);
  EXPECT_DOUBLE_EQ(sample_trace(ts, v, 0.5), 5.0);
  EXPECT_DOUBLE_EQ(sample_trace(ts, v, 1.5), 20.0);
  EXPECT_DOUBLE_EQ(sample_trace(ts, v, 9.0), 30.0);
  EXPECT_DOUBLE_EQ(sample_trace({}, {}, 1.0), 0.0);
}

TEST(PlayerRender, ProjectionAndBirdEyeAreDeterministic) {
  const auto r = tiny().run(2, {});
  ASSERT_TRUE(r.ok());
  const cv::Mat a = draw_projection(*r);
  const cv::Mat b = draw_projection(*r);
  EXPECT_EQ(a.size(), r->image.size());
  EXPECT_EQ(a.type(), CV_8UC3);
  EXPECT_EQ(cv::norm(a, b, cv::NORM_INF), 0.0);
  ASSERT_EQ(r->image.type(), CV_8UC3);  // image_02 is the colour camera
  EXPECT_GT(cv::norm(a, r->image, cv::NORM_L1), 0.0);

  const cv::Mat bev = draw_bird_eye(tiny(), *r, true, {.size_px = 200});
  EXPECT_EQ(bev.rows, 200);
  EXPECT_EQ(bev.cols, 200);
  EXPECT_EQ(cv::norm(bev, draw_bird_eye(tiny(), *r, true, {.size_px = 200}), cv::NORM_INF), 0.0);
  // Ego vehicle is drawn in ink just ahead of the BEV centre.
  const cv::Vec3b ego = bev.at<cv::Vec3b>(static_cast<int>(0.62 * 200) - 1, 100);
  EXPECT_LT(ego[0] + ego[1] + ego[2], 150);
}

TEST(PlayerRender, DepthColourRunsNearRedToFarBlue) {
  const cv::Vec3b near = depth_colour(1.0F);
  const cv::Vec3b far = depth_colour(59.0F);
  EXPECT_GT(near[2], near[0]);  // BGR: red dominates
  EXPECT_GT(far[0], far[2]);
}

}  // namespace
}  // namespace rs::player
