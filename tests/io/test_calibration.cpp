#include <gtest/gtest.h>

#include <regex>
#include <string>

#include "roadsense/io/calibration.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

namespace fs = std::filesystem;

const fs::path kDate = fs::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate;

std::string cam_text() { return test::read_file(kDate / "calib_cam_to_cam.txt"); }

/// Replaces the value of `key` in a calib text.
std::string set_key(const std::string& text, const std::string& key, const std::string& value) {
  return std::regex_replace(text, std::regex("(^|\n)" + key + ":[^\n]*"),
                            "$1" + key + ": " + value);
}

std::string drop_key(const std::string& text, const std::string& key) {
  return std::regex_replace(text, std::regex("(^|\n)" + key + ":[^\n]*"), "");
}

TEST(Calibration, ReadsFixtureDateFolder) {
  const auto c = read_calibration(kDate);
  ASSERT_TRUE(c.ok()) << c.error().describe();
  ASSERT_TRUE(c->cam_to_cam.cameras[0].has_value());
  ASSERT_TRUE(c->cam_to_cam.cameras[2].has_value());
  const CameraCalib& cam2 = *c->cam_to_cam.cameras[2];
  EXPECT_EQ(cam2.size, Eigen::Vector2i(174, 64));
  EXPECT_EQ(cam2.rect_size, Eigen::Vector2i(155, 47));
  EXPECT_DOUBLE_EQ(cam2.P_rect(2, 2), 1.0);
  EXPECT_NEAR(c->imu_to_velo.T.x(), -0.81, 1e-9);
  EXPECT_NEAR(c->velo_to_cam.R.determinant(), 1.0, 1e-6);
  EXPECT_DOUBLE_EQ(c->cam_to_cam.corner_dist, 0.0995);
  EXPECT_EQ(c->imu_to_velo.calib_time, "01-Jan-2030 00:00:00");
}

TEST(Calibration, KittiRowMajorOrder) {
  const auto r = parse_rigid("R: 0 -1 0 0 0 -1 1 0 0\nT: 1 2 3\n");
  ASSERT_TRUE(r.ok()) << r.error().describe();
  EXPECT_DOUBLE_EQ(r->R(0, 1), -1.0);
  EXPECT_DOUBLE_EQ(r->R(2, 0), 1.0);
  const Eigen::Vector3d p = r->transform() * Eigen::Vector3d(1, 0, 0);
  EXPECT_TRUE(p.isApprox(Eigen::Vector3d(1, 2, 4)));
}

struct Corruption {
  const char* name;
  const char* key;
  const char* value;  // nullptr = delete the key
  ErrorCode code;
};

class CamToCamCorruption : public ::testing::TestWithParam<Corruption> {};

TEST_P(CamToCamCorruption, IsRejectedWithLine) {
  const Corruption& c = GetParam();
  const std::string text =
      c.value == nullptr ? drop_key(cam_text(), c.key) : set_key(cam_text(), c.key, c.value);
  const auto r = parse_cam_to_cam(text, "calib_cam_to_cam.txt");
  ASSERT_FALSE(r.ok()) << c.name;
  EXPECT_EQ(r.error().code, c.code) << c.name << ": " << r.error().describe();
  EXPECT_NE(r.error().message.find(c.key), std::string::npos) << r.error().message;
  if (c.value != nullptr) {
    EXPECT_GT(r.error().line, 0U);
  }
}

INSTANTIATE_TEST_SUITE_P(
    Keys, CamToCamCorruption,
    ::testing::Values(
        Corruption{"missing_K", "K_02", nullptr, ErrorCode::kMissing},
        Corruption{"short_K", "K_02", "1 0 2 0 1 3 0 0", ErrorCode::kTruncated},
        Corruption{"long_D", "D_00", "1 2 3 4 5 6", ErrorCode::kInconsistent},
        Corruption{"nan_T", "T_02", "0 nan 0", ErrorCode::kOutOfRange},
        Corruption{"scaled_R", "R_02", "2 0 0 0 1 0 0 0 1", ErrorCode::kOutOfRange},
        Corruption{"reflection", "R_rect_00", "1 0 0 0 1 0 0 0 -1", ErrorCode::kOutOfRange},
        Corruption{"negative_fx", "K_00", "-100 0 80 0 100 30 0 0 1", ErrorCode::kOutOfRange},
        Corruption{"skewed_K", "K_00", "100 0 80 5 100 30 0 0 1", ErrorCode::kOutOfRange},
        Corruption{"bad_P", "P_rect_02", "90 0 76 5 0 90 21 0 0 0 2 0", ErrorCode::kOutOfRange},
        Corruption{"fractional_size", "S_02", "174.5 64", ErrorCode::kOutOfRange},
        Corruption{"zero_size", "S_rect_00", "0 47", ErrorCode::kOutOfRange},
        Corruption{"text_value", "K_00", "one two three", ErrorCode::kTruncated}),
    [](const auto& param_info) { return std::string(param_info.param.name); });

TEST(Calibration, StructuralErrors) {
  EXPECT_EQ(parse_cam_to_cam("").error().code, ErrorCode::kTruncated);
  EXPECT_EQ(parse_cam_to_cam("calib_time: x\ncorner_dist: 0.1\n").error().code,
            ErrorCode::kMissing);
  const auto no_colon = parse_rigid("R 1 0 0 0 1 0 0 0 1\n");
  ASSERT_FALSE(no_colon.ok());
  EXPECT_EQ(no_colon.error().code, ErrorCode::kParse);
  EXPECT_EQ(no_colon.error().line, 1U);
  const auto dup = parse_rigid("R: 1 0 0 0 1 0 0 0 1\nT: 0 0 0\nT: 1 1 1\n");
  ASSERT_FALSE(dup.ok());
  EXPECT_EQ(dup.error().code, ErrorCode::kInconsistent);
  EXPECT_EQ(dup.error().line, 3U);
  EXPECT_EQ(read_calibration("/nonexistent").error().code, ErrorCode::kIo);
}

TEST(Calibration, CameraSubsetIsAllowed) {
  std::string text = cam_text();
  for (const char* k : {"S", "K", "D", "R", "T", "S_rect", "R_rect", "P_rect"}) {
    text = drop_key(text, std::string(k) + "_01");
  }
  const auto r = parse_cam_to_cam(text);
  ASSERT_TRUE(r.ok()) << r.error().describe();
  EXPECT_FALSE(r->cameras[1].has_value());
  EXPECT_TRUE(r->cameras[3].has_value());
}

}  // namespace
}  // namespace rs::io
