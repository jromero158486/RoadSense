#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "roadsense/synth/synthetic_drive.hpp"
#include "roadsense/synth/world.hpp"
#include "test_support.hpp"

namespace rs::synth {
namespace {

namespace fs = std::filesystem;

std::vector<float> read_floats(const fs::path& p) {
  const std::string bytes = test::read_file(p);
  std::vector<float> v(bytes.size() / sizeof(float));
  std::memcpy(v.data(), bytes.data(), v.size() * sizeof(float));
  return v;
}

class SynthTiny : public ::testing::Test {
 protected:
  void SetUp() override {
    auto res = write_synthetic_drive(dir_.path(), cfg_);
    ASSERT_TRUE(res.ok()) << res.error().describe();
    summary_ = *res;
  }
  test::TempDir dir_{"synth"};
  SynthConfig cfg_ = tiny_preset();
  SynthSummary summary_;
};

TEST_F(SynthTiny, WritesKittiLayoutWithConsistentCounts) {
  const fs::path& sync = summary_.sync_dir;
  const fs::path& ext = summary_.extract_dir;
  EXPECT_TRUE(fs::exists(summary_.date_dir / "calib_cam_to_cam.txt"));
  EXPECT_TRUE(fs::exists(summary_.date_dir / "calib_velo_to_cam.txt"));
  EXPECT_TRUE(fs::exists(summary_.date_dir / "calib_imu_to_velo.txt"));
  EXPECT_EQ(summary_.sync_frames, cfg_.num_sweeps);
  for (const char* cam : {"image_00", "image_02"}) {
    EXPECT_EQ(test::count_files(sync / cam / "data"), static_cast<std::size_t>(cfg_.num_sweeps));
    EXPECT_EQ(test::read_lines(sync / cam / "timestamps.txt").size(),
              static_cast<std::size_t>(cfg_.num_sweeps));
    EXPECT_EQ(test::count_files(ext / cam / "data"),
              static_cast<std::size_t>(summary_.extract_camera_frames));
  }
  EXPECT_FALSE(fs::exists(sync / "image_01"));
  EXPECT_EQ(test::count_files(ext / "velodyne_points" / "data"),
            static_cast<std::size_t>(cfg_.num_sweeps));
  EXPECT_EQ(test::count_files(ext / "oxts" / "data"),
            static_cast<std::size_t>(summary_.extract_oxts));
  EXPECT_EQ(test::read_lines(ext / "oxts" / "timestamps.txt").size(),
            static_cast<std::size_t>(summary_.extract_oxts));
  EXPECT_GT(summary_.extract_oxts, 10 * cfg_.num_sweeps);  // ~100 Hz vs ~10 Hz
}

TEST_F(SynthTiny, TimestampsAreStrictlyIncreasing) {
  // Fixed-width "YYYY-MM-DD HH:MM:SS.nnnnnnnnn": lexicographic order is chronological order.
  for (const fs::path& base : {summary_.sync_dir, summary_.extract_dir}) {
    for (const char* f : {"image_00/timestamps.txt", "image_02/timestamps.txt",
                          "oxts/timestamps.txt", "velodyne_points/timestamps.txt"}) {
      const auto lines = test::read_lines(base / f);
      ASSERT_FALSE(lines.empty()) << f;
      EXPECT_EQ(lines.front().size(), 29U);
      EXPECT_TRUE(std::adjacent_find(lines.begin(), lines.end(), std::greater_equal<>()) ==
                  lines.end())
          << base / f;
    }
    const auto start = test::read_lines(base / "velodyne_points/timestamps_start.txt");
    const auto mid = test::read_lines(base / "velodyne_points/timestamps.txt");
    const auto end = test::read_lines(base / "velodyne_points/timestamps_end.txt");
    ASSERT_EQ(start.size(), mid.size());
    ASSERT_EQ(end.size(), mid.size());
    for (std::size_t k = 0; k < mid.size(); ++k) {
      EXPECT_LT(start[k], mid[k]);
      EXPECT_LT(mid[k], end[k]);
    }
  }
}

TEST_F(SynthTiny, SyncOxtsAreASubsetOfExtractOxts) {
  const auto ext = test::read_lines(summary_.extract_dir / "oxts/timestamps.txt");
  for (const auto& t : test::read_lines(summary_.sync_dir / "oxts/timestamps.txt")) {
    EXPECT_NE(std::find(ext.begin(), ext.end(), t), ext.end()) << t;
  }
  const auto line = test::read_file(summary_.sync_dir / "oxts/data/0000000000.txt");
  std::size_t tokens = 0;
  bool in_token = false;
  for (const char ch : line) {
    const bool space = ch == ' ' || ch == '\n';
    tokens += (!space && !in_token) ? 1U : 0U;
    in_token = !space;
  }
  EXPECT_EQ(tokens, 30U);
}

TEST_F(SynthTiny, ImagesMatchCalibratedSizes) {
  const SynthCalibration calib = SynthCalibration::make(cfg_.image_downscale);
  const cv::Mat raw0 = cv::imread((summary_.extract_dir / "image_00/data/0000000000.png").string(),
                                  cv::IMREAD_UNCHANGED);
  const cv::Mat raw2 = cv::imread((summary_.extract_dir / "image_02/data/0000000000.png").string(),
                                  cv::IMREAD_UNCHANGED);
  const cv::Mat rect2 = cv::imread((summary_.sync_dir / "image_02/data/0000000000.png").string(),
                                   cv::IMREAD_UNCHANGED);
  EXPECT_EQ(raw0.cols, calib.cameras[0].width);
  EXPECT_EQ(raw0.rows, calib.cameras[0].height);
  EXPECT_EQ(raw0.channels(), 1);
  EXPECT_EQ(raw2.channels(), 3);
  EXPECT_EQ(rect2.cols, calib.cameras[2].rect_width);
  EXPECT_EQ(rect2.rows, calib.cameras[2].rect_height);
}

TEST_F(SynthTiny, SweepsAreFloat32QuadruplesWithGroundBelowTheSensor) {
  for (const auto& e : fs::directory_iterator(summary_.sync_dir / "velodyne_points/data")) {
    EXPECT_EQ(fs::file_size(e.path()) % 16, 0U) << e.path();
  }
  const auto v = read_floats(summary_.sync_dir / "velodyne_points/data/0000000000.bin");
  ASSERT_GT(v.size(), 400U);
  // Velodyne sits ~1.73 m above flat ground (IMU 0.93 m + 0.80 m mount). Use the median of
  // near-range low returns: far returns tilt with the small velo_from_imu rotation and
  // poles/noise produce outliers.
  std::vector<float> ground_z;
  for (std::size_t i = 0; i + 3 < v.size(); i += 4) {
    const float r = std::hypot(v[i], v[i + 1]);
    if (r < 12.0F && v[i + 2] < -1.2F) {
      ground_z.push_back(v[i + 2]);
    }
  }
  ASSERT_GT(ground_z.size(), 50U);
  const auto mid = ground_z.begin() + static_cast<std::ptrdiff_t>(ground_z.size() / 2);
  std::nth_element(ground_z.begin(), mid, ground_z.end());
  EXPECT_NEAR(*mid, -1.73F, 0.05F);
  const auto txt_lines =
      test::read_lines(summary_.extract_dir / "velodyne_points/data/0000000000.txt");
  EXPECT_EQ(txt_lines.size() * 4, v.size());
}

TEST(Synth, IsDeterministicPerSeed) {
  test::TempDir a("synth_a");
  test::TempDir b("synth_b");
  test::TempDir c("synth_c");
  SynthConfig cfg = tiny_preset();
  cfg.num_sweeps = 2;
  ASSERT_TRUE(write_synthetic_drive(a.path(), cfg).ok());
  ASSERT_TRUE(write_synthetic_drive(b.path(), cfg).ok());
  cfg.seed = 7;
  ASSERT_TRUE(write_synthetic_drive(c.path(), cfg).ok());
  std::size_t compared = 0;
  for (const auto& e : fs::recursive_directory_iterator(a.path())) {
    if (!e.is_regular_file()) {
      continue;
    }
    const fs::path rel = fs::relative(e.path(), a.path());
    EXPECT_EQ(test::read_file(e.path()), test::read_file(b.path() / rel)) << rel;
    ++compared;
  }
  EXPECT_GT(compared, 20U);
  const std::string rel = "2030_01_01/2030_01_01_drive_0001_extract/oxts/timestamps.txt";
  EXPECT_NE(test::read_file(a.path() / rel), test::read_file(c.path() / rel));
}

TEST(Synth, DroppedCameraFrameRemovesThatSweepFromSync) {
  test::TempDir dir("synth_drop");
  SynthConfig cfg = tiny_preset();
  cfg.drop_image_02_frame = 2;
  const auto res = write_synthetic_drive(dir.path(), cfg);
  ASSERT_TRUE(res.ok()) << res.error().describe();
  EXPECT_EQ(res->sync_frames, cfg.num_sweeps - 1);
  EXPECT_EQ(test::count_files(res->extract_dir / "image_02/data"),
            static_cast<std::size_t>(res->extract_camera_frames - 1));
  EXPECT_EQ(test::count_files(res->extract_dir / "image_00/data"),
            static_cast<std::size_t>(res->extract_camera_frames));
  EXPECT_EQ(test::read_lines(res->truth_dir / "frames.csv").size(),
            static_cast<std::size_t>(res->sync_frames) + 1);
}

TEST(Synth, RejectsInvalidConfig) {
  test::TempDir dir("synth_bad");
  SynthConfig cfg = tiny_preset();
  cfg.lidar_beams = 1;
  EXPECT_FALSE(write_synthetic_drive(dir.path(), cfg).ok());
  cfg = tiny_preset();
  cfg.date = "2030-01-01";
  const auto res = write_synthetic_drive(dir.path(), cfg);
  ASSERT_FALSE(res.ok());
  EXPECT_EQ(res.error().code, ErrorCode::kInvalidArgument);
}

TEST(SynthWorld, GeodeticInverseIsConsistentWithLocalScale) {
  const GeodeticOrigin o;
  const Eigen::Vector3d at_origin = geodetic_from_enu(o, Eigen::Vector3d::Zero());
  EXPECT_NEAR(at_origin.x(), o.lat_deg, 1e-10);
  EXPECT_NEAR(at_origin.y(), o.lon_deg, 1e-10);
  EXPECT_NEAR(at_origin.z(), o.alt_m, 1e-6);
  // 1 km north ~ 0.009 deg of latitude at 49 deg.
  const Eigen::Vector3d north = geodetic_from_enu(o, Eigen::Vector3d(0, 1000, 0));
  EXPECT_NEAR((north.x() - o.lat_deg) * 111'200.0, 1000.0, 5.0);
}

TEST(SynthWorld, UndistortInvertsDistort) {
  const std::array<double, 5> D = {-0.37, 0.2, 0.002, 0.001, -0.07};
  for (const Eigen::Vector2d& p :
       {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.3, -0.2), Eigen::Vector2d(-0.6, 0.25)}) {
    const Eigen::Vector2d back = undistort_normalized(distort_normalized(p, D), D);
    EXPECT_NEAR((back - p).norm(), 0.0, 1e-6);
  }
}

}  // namespace
}  // namespace rs::synth
