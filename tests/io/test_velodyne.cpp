#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "roadsense/io/velodyne.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

namespace fs = std::filesystem;

std::string bytes_of(const std::vector<PointXYZI>& pts) {
  std::string s(pts.size() * sizeof(PointXYZI), '\0');
  std::memcpy(s.data(), pts.data(), s.size());
  return s;
}

class Velodyne : public ::testing::Test {
 protected:
  test::TempDir dir_{"velo"};
  std::vector<PointXYZI> pts_ = {
      {1.0F, 2.0F, -1.7F, 0.5F}, {10.0F, -3.0F, 0.2F, 0.0F}, {-40.0F, 0.0F, 1.0F, 0.99F}};
  fs::path write(const std::string& name, const std::string& content) {
    test::write_file(dir_.path() / name, content);
    return dir_.path() / name;
  }
};

TEST_F(Velodyne, BinRoundTrip) {
  ASSERT_TRUE(write_velodyne_bin(dir_.path() / "a.bin", pts_).ok());
  const auto cloud = read_velodyne_bin(dir_.path() / "a.bin");
  ASSERT_TRUE(cloud.ok()) << cloud.error().describe();
  ASSERT_EQ(cloud->size(), 3U);
  EXPECT_FLOAT_EQ((*cloud)[2].x, -40.0F);
  EXPECT_FLOAT_EQ((*cloud)[2].intensity, 0.99F);
}

TEST_F(Velodyne, TruncatedRecordIsDetectedForEveryCutPoint) {
  const std::string full = bytes_of(pts_);
  for (std::size_t cut = 1; cut < full.size(); ++cut) {
    const auto p = write("cut.bin", full.substr(0, cut));
    const auto cloud = read_velodyne_bin(p);
    if (cut % 16 == 0) {
      EXPECT_TRUE(cloud.ok()) << cut;
      EXPECT_EQ(cloud->size(), cut / 16);
    } else {
      ASSERT_FALSE(cloud.ok()) << cut;
      EXPECT_EQ(cloud.error().code, ErrorCode::kTruncated) << cut;
    }
  }
}

TEST_F(Velodyne, EmptyAndMissingFiles) {
  const auto empty = write("empty.bin", "");
  EXPECT_EQ(read_velodyne_bin(empty).error().code, ErrorCode::kTruncated);
  VelodyneReadOptions allow;
  allow.allow_empty = true;
  EXPECT_TRUE(read_velodyne_bin(empty, allow).ok());
  EXPECT_EQ(read_velodyne_bin(dir_.path() / "nope.bin").error().code, ErrorCode::kIo);
  EXPECT_EQ(read_velodyne_bin(dir_.path()).error().code, ErrorCode::kIo);
}

TEST_F(Velodyne, InvalidPointsAreReportedWithTheirIndex) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (const PointXYZI bad : {PointXYZI{nan, 0, 0, 0}, PointXYZI{0, 0, 0, 1.5F},
                              PointXYZI{0, 0, 0, -0.1F}, PointXYZI{300.0F, 0, 0, 0}}) {
    auto pts = pts_;
    pts[1] = bad;
    const auto cloud = read_velodyne_bin(write("bad.bin", bytes_of(pts)));
    ASSERT_FALSE(cloud.ok());
    EXPECT_EQ(cloud.error().code, ErrorCode::kOutOfRange);
    EXPECT_NE(cloud.error().message.find("point 1"), std::string::npos) << cloud.error().message;
    VelodyneReadOptions raw;
    raw.validate = false;
    EXPECT_TRUE(read_velodyne_bin(dir_.path() / "bad.bin", raw).ok());
  }
}

TEST_F(Velodyne, ReusesCapacityAndClearsOnError) {
  const auto good = dir_.path() / "good.bin";
  ASSERT_TRUE(write_velodyne_bin(good, pts_).ok());
  PointCloud cloud;
  ASSERT_TRUE(read_velodyne_bin(good, cloud).ok());
  const PointXYZI* data = cloud.data();
  ASSERT_TRUE(read_velodyne_bin(good, cloud).ok());
  EXPECT_EQ(cloud.data(), data);  // same buffer, no reallocation
  EXPECT_FALSE(read_velodyne_bin(write("odd.bin", "12345"), cloud).ok());
  EXPECT_TRUE(cloud.empty());
}

TEST_F(Velodyne, TextSweep) {
  const auto ok = read_velodyne_txt(write("a.txt", "74.536 9.937 2.752 0.00\n1 2 3 0.5\n"));
  ASSERT_TRUE(ok.ok()) << ok.error().describe();
  EXPECT_EQ(ok->size(), 2U);
  EXPECT_FLOAT_EQ((*ok)[0].x, 74.536F);

  struct Case {
    const char* text;
    ErrorCode code;
    std::size_t line;
  };
  for (const Case c : {Case{"1 2 3 0.5\n1 2 3\n", ErrorCode::kTruncated, 2},
                       Case{"1 2 3 0.5 9\n", ErrorCode::kInconsistent, 1},
                       Case{"1 2 3 0.5\n\n1 2 3 0.5\n", ErrorCode::kMissing, 2},
                       Case{"1 2 z 0.5\n", ErrorCode::kParse, 1},
                       Case{"1 2 3 0.5\n1 2 3 7\n", ErrorCode::kOutOfRange, 2},
                       Case{"", ErrorCode::kTruncated, 0}}) {
    const auto r = read_velodyne_txt(write("bad.txt", c.text));
    ASSERT_FALSE(r.ok()) << c.text;
    EXPECT_EQ(r.error().code, c.code) << c.text;
    EXPECT_EQ(r.error().line, c.line) << c.text;
  }
}

TEST(VelodyneFixture, SyncBinMatchesExtractTextForSweepZero) {
  const fs::path date = fs::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate;
  const std::string drive = test::kTinyDrive;
  const auto bin =
      read_velodyne_bin(date / (drive + "_sync") / "velodyne_points/data/0000000000.bin");
  const auto txt =
      read_velodyne_txt(date / (drive + "_extract") / "velodyne_points/data/0000000000.txt");
  ASSERT_TRUE(bin.ok()) << bin.error().describe();
  ASSERT_TRUE(txt.ok()) << txt.error().describe();
  ASSERT_EQ(bin->size(), txt->size());
  for (std::size_t i = 0; i < bin->size(); ++i) {
    ASSERT_NEAR((*bin)[i].x, (*txt)[i].x, 1e-3F) << i;  // text has 3 decimals
    ASSERT_NEAR((*bin)[i].z, (*txt)[i].z, 1e-3F) << i;
  }
}

}  // namespace
}  // namespace rs::io
