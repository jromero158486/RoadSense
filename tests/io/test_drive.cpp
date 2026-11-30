#include <gtest/gtest.h>

#include <string>

#include "roadsense/io/drive.hpp"
#include "roadsense/synth/synthetic_drive.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

namespace fs = std::filesystem;

class DriveTest : public ::testing::Test {
 protected:
  void SetUp() override { date_ = test::copy_tiny_fixture(dir_.path()); }
  fs::path sync() const { return date_ / (std::string(test::kTinyDrive) + "_sync"); }
  fs::path extract() const { return date_ / (std::string(test::kTinyDrive) + "_extract"); }
  ValidationReport validate(const fs::path& drive_dir) const {
    auto d = open_drive(drive_dir);
    EXPECT_TRUE(d.ok()) << d.error().describe();
    auto c = read_calibration(date_);
    EXPECT_TRUE(c.ok()) << c.error().describe();
    return validate_drive(*d, *c);
  }
  test::TempDir dir_{"drive"};
  fs::path date_;
};

TEST_F(DriveTest, OpensBothLayouts) {
  const auto s = open_drive(sync());
  ASSERT_TRUE(s.ok()) << s.error().describe();
  EXPECT_EQ(s->kind, DriveKind::kSync);
  EXPECT_EQ(s->name, test::kTinyDrive);
  EXPECT_EQ(s->streams.size(), 4U);
  EXPECT_EQ(s->find("velodyne_points")->extension, "bin");
  EXPECT_EQ(s->find("image_01"), nullptr);

  const auto e = open_drive(extract());
  ASSERT_TRUE(e.ok()) << e.error().describe();
  EXPECT_EQ(e->kind, DriveKind::kExtract);
  EXPECT_EQ(e->find("velodyne_points")->extension, "txt");
  EXPECT_EQ(e->find("velodyne_points")->sweep_start.size(), 4U);
  EXPECT_EQ(e->find("oxts")->size(), 56U);
}

TEST_F(DriveTest, CleanFixtureValidates) {
  for (const fs::path& d : {sync(), extract()}) {
    const auto r = validate(d);
    EXPECT_TRUE(r.ok()) << format_report(*open_drive(d), r);
    EXPECT_TRUE(r.warnings.empty()) << r.warnings.front();
  }
}

TEST_F(DriveTest, MissingDataFileIsDetectedAtOpen) {
  fs::remove(sync() / "image_02/data/0000000002.png");
  const auto d = open_drive(sync());
  ASSERT_FALSE(d.ok());
  EXPECT_EQ(d.error().code, ErrorCode::kMissing);
  EXPECT_NE(d.error().message.find("0000000002.png"), std::string::npos);
}

TEST_F(DriveTest, ExtraDataFileIsDetectedAtOpen) {
  fs::copy_file(sync() / "oxts/data/0000000000.txt", sync() / "oxts/data/0000000009.txt");
  EXPECT_EQ(open_drive(sync()).error().code, ErrorCode::kInconsistent);
}

TEST_F(DriveTest, BadTimestampFileFailsOpen) {
  test::write_file(extract() / "oxts/timestamps.txt", "2030-01-01 12:00:00.0\n\n");
  const auto d = open_drive(extract());
  ASSERT_FALSE(d.ok());
  EXPECT_EQ(d.error().code, ErrorCode::kMissing);
  EXPECT_EQ(d.error().line, 2U);
}

TEST_F(DriveTest, SweepBoundsMustBracketTheTimestamp) {
  auto lines = test::read_lines(extract() / "velodyne_points/timestamps.txt");
  std::string text;
  for (const auto& l : lines) {
    text += l + "\n";
  }
  test::write_file(extract() / "velodyne_points/timestamps_start.txt", text);
  const auto r = validate(extract());
  ASSERT_EQ(r.issues.size(), 1U);
  EXPECT_EQ(r.issues[0].code, ErrorCode::kInconsistent);
}

TEST_F(DriveTest, CollectsEveryCorruptFileNotJustTheFirst) {
  const auto velo = sync() / "velodyne_points/data/0000000001.bin";
  const std::string bin = test::read_file(velo);
  test::write_file(velo, bin.substr(0, bin.size() - 3));
  test::write_file(sync() / "oxts/data/0000000003.txt", "1 2 3\n");
  const std::string png = test::read_file(sync() / "image_00/data/0000000000.png");
  test::write_file(sync() / "image_00/data/0000000000.png", png.substr(0, png.size() / 2));
  const auto r = validate(sync());
  ASSERT_EQ(r.issues.size(), 3U) << format_report(*open_drive(sync()), r);
  for (const auto& e : r.issues) {
    EXPECT_EQ(e.code, ErrorCode::kTruncated) << e.describe();
  }
  EXPECT_NE(format_report(*open_drive(sync()), r).find("FAILED (3 issue(s))"), std::string::npos);
}

TEST_F(DriveTest, ImageSizeIsCheckedAgainstCalibrationLayout) {
  // A raw (unrectified) image in the sync folder has the wrong size for S_rect.
  fs::copy_file(extract() / "image_02/data/0000000000.png", sync() / "image_02/data/0000000000.png",
                fs::copy_options::overwrite_existing);
  const auto r = validate(sync());
  ASSERT_EQ(r.issues.size(), 1U);
  EXPECT_EQ(r.issues[0].code, ErrorCode::kInconsistent);
}

TEST_F(DriveTest, DroppedCameraFrameShowsAsGapWarning) {
  test::TempDir other("drive_drop");
  synth::SynthConfig cfg = synth::tiny_preset();
  cfg.drop_image_02_frame = 2;
  const auto s = synth::write_synthetic_drive(other.path(), cfg);
  ASSERT_TRUE(s.ok());
  const auto d = open_drive(s->extract_dir);
  ASSERT_TRUE(d.ok()) << d.error().describe();
  const auto r = validate_drive(*d, *read_calibration(s->date_dir));
  EXPECT_TRUE(r.ok());
  ASSERT_EQ(r.warnings.size(), 1U);
  EXPECT_NE(r.warnings[0].find("image_02: gap"), std::string::npos) << r.warnings[0];
}

TEST(Drive, RejectsUnknownFolders) {
  test::TempDir dir("drive_bad");
  EXPECT_EQ(open_drive(dir.path() / "nope_sync").error().code, ErrorCode::kIo);
  fs::create_directories(dir.path() / "x_drive_0001");
  EXPECT_EQ(open_drive(dir.path() / "x_drive_0001").error().code, ErrorCode::kInvalidArgument);
  fs::create_directories(dir.path() / "x_drive_0001_sync");
  EXPECT_EQ(open_drive(dir.path() / "x_drive_0001_sync").error().code, ErrorCode::kMissing);
}

}  // namespace
}  // namespace rs::io
