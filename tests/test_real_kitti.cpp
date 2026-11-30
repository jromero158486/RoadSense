// Real-data tests. Skipped unless KITTI_RAW_DIR points at a folder containing 2011_09_26/
// with drive 0001. See README.md for the download command.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>

#include <Eigen/Core>
// opencv2/core/eigen.hpp requires Eigen to be included first.
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>

#include "baseline/baseline.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/evaluation.hpp"
#include "roadsense/geometry/projection.hpp"
#include "roadsense/geometry/rectify.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/player/session.hpp"
#include "roadsense/preprocess/filters.hpp"
#include "roadsense/preprocess/sync.hpp"
#include "roadsense/preprocess/trajectory.hpp"
#include "test_support.hpp"

namespace rs {
namespace {

namespace fs = std::filesystem;

class RealKitti : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto root = test::kitti_raw_dir();
    if (!root) {
      GTEST_SKIP() << "KITTI_RAW_DIR not set";
    }
    date_ = *root / "2011_09_26";
    if (!fs::is_directory(date_ / "2011_09_26_drive_0001_sync")) {
      GTEST_SKIP() << "drive 2011_09_26_drive_0001 not under KITTI_RAW_DIR";
    }
  }
  fs::path date_;
};

TEST_F(RealKitti, Drive0001LayoutIsComplete) {
  const auto sync = io::open_drive(date_ / "2011_09_26_drive_0001_sync");
  ASSERT_TRUE(sync.ok()) << sync.error().describe();
  ASSERT_EQ(sync->streams.size(), 6U);
  for (const auto& s : sync->streams) {
    EXPECT_EQ(s.size(), 108U) << s.name;
  }
  const auto ext = io::open_drive(date_ / "2011_09_26_drive_0001_extract");
  ASSERT_TRUE(ext.ok()) << ext.error().describe();
  EXPECT_EQ(ext->find("oxts")->size(), 1166U);
  EXPECT_EQ(ext->find("image_00")->size(), 114U);
  EXPECT_EQ(ext->find("velodyne_points")->size(), 111U);
}

TEST_F(RealKitti, CalibrationMatchesDevkitValues) {
  const auto c = io::read_calibration(date_);
  ASSERT_TRUE(c.ok()) << c.error().describe();
  const io::CameraCalib& cam2 = *c->cam_to_cam.cameras[2];
  EXPECT_EQ(cam2.size, Eigen::Vector2i(1392, 512));
  EXPECT_EQ(cam2.rect_size, Eigen::Vector2i(1242, 375));
  EXPECT_NEAR(cam2.P_rect(0, 0), 721.5377, 1e-4);
  EXPECT_NEAR(c->velo_to_cam.T.z(), -0.2717806, 1e-7);
  EXPECT_NEAR(c->imu_to_velo.T.x(), -0.8086759, 1e-7);
}

TEST_F(RealKitti, FirstFramesParse) {
  const fs::path sync = date_ / "2011_09_26_drive_0001_sync";
  const auto cloud = io::read_velodyne_bin(sync / "velodyne_points/data/0000000000.bin");
  ASSERT_TRUE(cloud.ok()) << cloud.error().describe();
  EXPECT_EQ(cloud->size(), 121015U);
  const auto packet = io::read_oxts_file(sync / "oxts/data/0000000000.txt");
  ASSERT_TRUE(packet.ok()) << packet.error().describe();
  EXPECT_NEAR(packet->lat, 49.015, 1e-3);
  const auto img = io::read_image(sync / "image_02/data/0000000000.png", {1242, 375, 3});
  ASSERT_TRUE(img.ok()) << img.error().describe();
}

TEST_F(RealKitti, EveryTenthFileValidates) {
  const auto calib = io::read_calibration(date_);
  ASSERT_TRUE(calib.ok());
  for (const char* kind : {"sync", "extract"}) {
    const auto d = io::open_drive(date_ / (std::string("2011_09_26_drive_0001_") + kind));
    ASSERT_TRUE(d.ok()) << d.error().describe();
    const auto r = io::validate_drive(*d, *calib, {.stride = 10});
    EXPECT_TRUE(r.ok()) << io::format_report(*d, r);
  }
}

TEST_F(RealKitti, ExtractSyncReproducesOfficialSyncFolder) {
  const auto extract = io::open_drive(date_ / "2011_09_26_drive_0001_extract");
  const auto official = io::open_drive(date_ / "2011_09_26_drive_0001_sync");
  ASSERT_TRUE(extract.ok() && official.ok());
  std::vector<std::string> names;
  const auto r = pre::synchronize_drive(*extract, names);
  ASSERT_TRUE(r.ok()) << r.error().describe();
  const auto cmp = pre::compare_with_official(*extract, *official, *r, names);
  ASSERT_TRUE(cmp.ok());
  EXPECT_EQ(cmp->official_frames, 108U);
  EXPECT_EQ(cmp->official_unmapped, 0U);
  EXPECT_EQ(cmp->identical_frames, 108U);
  for (const auto& st : r->stats) {
    EXPECT_LE(st.max_abs_residual_ms, st.name == "oxts" ? 5.0 : 50.0) << st.name;
  }
}

TEST_F(RealKitti, OxtsTrajectoryIsConsistentWithVelocity) {
  const auto oxts = io::read_oxts_sensor(date_ / "2011_09_26_drive_0001_extract" / "oxts");
  ASSERT_TRUE(oxts.ok()) << oxts.error().describe();
  const auto traj = pre::trajectory_from_oxts(*oxts);
  ASSERT_TRUE(traj.ok());
  EXPECT_GT(traj->path_length_m(), 100.0);
  EXPECT_LT(traj->path_length_m(), 130.0);
  const pre::Trajectory dr = pre::dead_reckon(*oxts, *traj);
  EXPECT_LT((dr.poses().back().position - traj->poses().back().position).norm(), 2.0);
}

TEST_F(RealKitti, RectificationReproducesOfficialSyncImages) {
  const auto ext = io::open_drive(date_ / "2011_09_26_drive_0001_extract");
  const auto sync = io::open_drive(date_ / "2011_09_26_drive_0001_sync");
  const auto calib = io::read_calibration(date_);
  ASSERT_TRUE(ext.ok() && sync.ok() && calib.ok());
  const auto rig = geo::Rig::from_calibration(*calib);
  ASSERT_TRUE(rig.ok());
  for (int cam = 0; cam < 4; ++cam) {
    for (const std::size_t frame : {std::size_t{0}, std::size_t{60}}) {
      const auto r = geo::check_rectification(*ext, *sync, *rig, cam, frame);
      ASSERT_TRUE(r.ok()) << r.error().describe();
      EXPECT_LT(r->mae, 2.0) << "cam " << cam << " frame " << frame;
      EXPECT_GT(r->mae_without_distortion, 10.0 * r->mae) << "cam " << cam;
      EXPECT_GT(r->valid_pixels, 400000U);
    }
  }
}

TEST_F(RealKitti, RectifyMapMatchesOpenCv) {
  const auto calib = io::read_calibration(date_);
  ASSERT_TRUE(calib.ok());
  for (const auto& cam : calib->cam_to_cam.cameras) {
    ASSERT_TRUE(cam.has_value());
    const geo::RectifyMap ours = geo::make_rectify_map(*cam);
    cv::Mat K;
    cv::Mat D;
    cv::Mat R;
    cv::Mat P;
    cv::eigen2cv(cam->K, K);
    cv::eigen2cv(Eigen::Matrix<double, 1, 5>(cam->D.transpose()), D);
    cv::eigen2cv(cam->R_rect, R);
    cv::eigen2cv(cam->P_rect, P);
    cv::Mat mx;
    cv::Mat my;
    cv::initUndistortRectifyMap(K, D, R, P, cv::Size(ours.width, ours.height), CV_32FC1, mx, my);
    double max_err = 0.0;
    for (int v = 0; v < ours.height; ++v) {
      for (int u = 0; u < ours.width; ++u) {
        const auto i = static_cast<std::size_t>(v * ours.width + u);
        max_err =
            std::max({max_err, static_cast<double>(std::abs(ours.map_x[i] - mx.at<float>(v, u))),
                      static_cast<double>(std::abs(ours.map_y[i] - my.at<float>(v, u)))});
      }
    }
    EXPECT_LT(max_err, 1e-2);
  }
}

TEST_F(RealKitti, LidarProjectsIntoCamera2) {
  const auto sync = io::open_drive(date_ / "2011_09_26_drive_0001_sync");
  const auto calib = io::read_calibration(date_);
  ASSERT_TRUE(sync.ok() && calib.ok());
  const auto rig = geo::Rig::from_calibration(*calib);
  const auto cloud = geo::read_sweep(*sync, 0);
  ASSERT_TRUE(rig.ok() && cloud.ok());
  const auto pts = geo::project_points(*cloud, *rig->velo_to_image(2), 1242, 375);
  EXPECT_GT(pts.size(), 15000U);
  const auto raw = geo::project_points_raw(*cloud, *rig, 2);
  ASSERT_TRUE(raw.ok());
  EXPECT_GT(raw->size(), pts.size());  // the raw image has a wider field of view
}

TEST_F(RealKitti, DeskewImprovesScanConsistencyOnlyWithTheRightSpin) {
  const auto ext = io::open_drive(date_ / "2011_09_26_drive_0001_extract");
  const auto calib = io::read_calibration(date_);
  ASSERT_TRUE(ext.ok() && calib.ok());
  const auto rig = geo::Rig::from_calibration(*calib);
  const auto oxts = io::read_oxts_sensor(ext->dir / "oxts");
  ASSERT_TRUE(rig.ok() && oxts.ok());
  const auto traj = pre::trajectory_from_oxts(*oxts);
  ASSERT_TRUE(traj.ok());
  const auto dk = geo::check_deskew(*ext, *rig, *traj, {.stride = 10});
  ASSERT_TRUE(dk.ok()) << dk.error().describe();
  EXPECT_GE(dk->pairs, 10U);
  EXPECT_LT(dk->deskewed_median_m, dk->raw_median_m);
  EXPECT_LT(dk->raw_median_m, dk->wrong_spin_median_m);
  EXPECT_GT(dk->max_correction_m, 0.5);  // ~10 m/s * 0.1 s sweep
}

TEST_F(RealKitti, OptimisedPathsMatchBaselineOnRealSweeps) {
  const auto ext = io::open_drive(date_ / "2011_09_26_drive_0001_extract");
  const auto calib = io::read_calibration(date_);
  ASSERT_TRUE(ext.ok() && calib.ok());
  const auto rig = geo::Rig::from_calibration(*calib);
  const auto oxts = io::read_oxts_sensor(ext->dir / "oxts");
  ASSERT_TRUE(rig.ok() && oxts.ok());
  const auto traj = pre::trajectory_from_oxts(*oxts);
  ASSERT_TRUE(traj.ok());
  const io::SensorStream* velo = ext->find("velodyne_points");
  ASSERT_NE(velo, nullptr);
  constexpr std::array<std::size_t, 2> kSamples{64, 256};
  std::array<double, 2> max_dev{};
  for (std::size_t k = 0; k < velo->size(); k += 10) {
    const auto a = baseline::read_velodyne_txt(velo->file(k));
    const auto cloud = io::read_velodyne_txt(velo->file(k));
    ASSERT_TRUE(a.ok() && cloud.ok());
    ASSERT_EQ(a->size(), cloud->size());
    ASSERT_TRUE(std::equal(a->begin(), a->end(), cloud->begin(), [](const auto& p, const auto& q) {
      return p.x == q.x && p.y == q.y && p.z == q.z && p.intensity == q.intensity;
    }));
    const auto va = baseline::voxel_downsample(*cloud, 0.2F);
    const auto vb = pre::voxel_downsample(*cloud, 0.2F);
    ASSERT_TRUE(va.ok() && vb.ok());
    ASSERT_EQ(va->size(), vb->size());
    const geo::SweepTiming timing{velo->sweep_start[k], velo->sweep_end[k]};
    const auto da = baseline::deskew(*cloud, timing, velo->stamps[k], *traj, rig->velo_from_imu());
    ASSERT_TRUE(da.ok());
    for (std::size_t m = 0; m < kSamples.size(); ++m) {
      geo::DeskewOptions opts;
      opts.pose_samples = kSamples.at(m);
      const auto db =
          geo::deskew(*cloud, timing, velo->stamps[k], *traj, rig->velo_from_imu(), opts);
      ASSERT_TRUE(db.ok());
      for (std::size_t i = 0; i < da->size(); ++i) {
        const io::PointXYZI& p = (*da)[i];
        const io::PointXYZI& q = (*db)[i];
        max_dev.at(m) =
            std::max(max_dev.at(m),
                     (Eigen::Vector3d(p.x, p.y, p.z) - Eigen::Vector3d(q.x, q.y, q.z)).norm());
      }
    }
  }
  for (std::size_t m = 0; m < kSamples.size(); ++m) {
    std::printf("deskew, %zu pose samples: max deviation from per-point interpolation %.3g m\n",
                kSamples.at(m), max_dev.at(m));
  }
  // OXTS is piecewise linear at 100 Hz; blending 3x4 matrices between 64 samples per sweep stays
  // a few millimetres from per-point interpolation even at 80 m (HDL-64E accuracy: ~2 cm).
  EXPECT_LT(max_dev[0], 5e-3);
  EXPECT_LT(max_dev[1], max_dev[0]);
}

TEST_F(RealKitti, PlayerStagesOnDrive0001) {
  const auto s = player::Session::open(date_ / "2011_09_26_drive_0001_extract");
  ASSERT_TRUE(s.ok()) << s.error().describe();
  EXPECT_EQ(s->frame_count(), 114U);
  double synced_worst = 0.0;
  double naive_worst = 0.0;
  for (std::size_t f = 0; f < s->frame_count(); f += 10) {
    const auto a = s->load(f, true);
    const auto b = s->load(f, false);
    ASSERT_TRUE(a.ok() && b.ok());
    if (a->has_sweep) {
      synced_worst = std::max(synced_worst, std::abs(a->sweep_offset_ms));
    }
    naive_worst = std::max(naive_worst, std::abs(b->sweep_offset_ms));
  }
  std::cout << "player LiDAR-camera offset: synced <= " << synced_worst
            << " ms, index pairing <= " << naive_worst << " ms\n";
  EXPECT_LT(synced_worst, 25.0);  // within the 50 ms association gate
  EXPECT_GT(naive_worst, 50.0);

  const auto r = s->run(50, {});
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r->warnings.empty());
  EXPECT_EQ(r->image.cols, 1242);
  EXPECT_EQ(r->image.rows, 375);
  EXPECT_GT(r->projected.size(), 10000U);
  EXPECT_GT(r->max_deskew_m, 0.1);
  EXPECT_LT(r->max_deskew_m, 1.5);
  EXPECT_GT(r->speed_kmh, 20.0);
}

}  // namespace
}  // namespace rs
