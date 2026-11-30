#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "roadsense/io/oxts.hpp"
#include "roadsense/io/text.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

// First packet of KITTI 2011_09_26_drive_0001_extract (30 values).
constexpr const char* kLine =
    "49.015003823272 8.4342971002335 116.43032836914 0.035752 0.00903 -1.7230215826 "
    "-3.4339289325 -10.629398808 11.165378393 0.025032628 0.10220000648 -0.33618396418 "
    "0.093826130524 9.6896103251 -0.18768119848 0.0074883683005 9.7021047604 -0.0087008136975 "
    "0.0082108575105 -0.0054043098498 -0.0089305066232 0.0062437318713 -0.0053846961255 "
    "0.040572 0.027658633371879 4 11 6 6 6";

std::string with_field(std::size_t index, const std::string& value) {
  auto tok = split_ws(kLine);
  std::string out;
  for (std::size_t i = 0; i < tok.size(); ++i) {
    out += (i == index ? value : std::string(tok[i])) + (i + 1 < tok.size() ? " " : "");
  }
  return out;
}

TEST(Oxts, ParsesAllThirtyFieldsInOrder) {
  const auto p = parse_oxts_line(kLine);
  ASSERT_TRUE(p.ok()) << p.error().describe();
  EXPECT_DOUBLE_EQ(p->lat, 49.015003823272);
  EXPECT_DOUBLE_EQ(p->lon, 8.4342971002335);
  EXPECT_DOUBLE_EQ(p->yaw, -1.7230215826);
  EXPECT_DOUBLE_EQ(p->vf, 11.165378393);
  EXPECT_DOUBLE_EQ(p->az, 9.6896103251);
  EXPECT_DOUBLE_EQ(p->wu, -0.0053846961255);
  EXPECT_DOUBLE_EQ(p->vel_accuracy, 0.027658633371879);
  EXPECT_EQ(p->navstat, 4);
  EXPECT_EQ(p->numsats, 11);
  EXPECT_EQ(p->orimode, 6);
}

TEST(Oxts, WrongFieldCount) {
  const std::string line(kLine);
  const auto short_line = parse_oxts_line(line.substr(0, line.rfind(' ')));
  ASSERT_FALSE(short_line.ok());
  EXPECT_EQ(short_line.error().code, ErrorCode::kTruncated);
  const auto long_line = parse_oxts_line(line + " 7");
  ASSERT_FALSE(long_line.ok());
  EXPECT_EQ(long_line.error().code, ErrorCode::kInconsistent);
  EXPECT_EQ(parse_oxts_line("").error().code, ErrorCode::kTruncated);
}

TEST(Oxts, NonNumericTokenNamesTheField) {
  const auto p = parse_oxts_line(with_field(8, "11.1x"));
  ASSERT_FALSE(p.ok());
  EXPECT_EQ(p.error().code, ErrorCode::kParse);
  EXPECT_NE(p.error().message.find("field 9 (vf)"), std::string::npos) << p.error().message;
}

struct BadField {
  std::size_t index;
  const char* value;
};

class OxtsOutOfRange : public ::testing::TestWithParam<BadField> {};

TEST_P(OxtsOutOfRange, IsRejected) {
  const auto p = parse_oxts_line(with_field(GetParam().index, GetParam().value));
  ASSERT_FALSE(p.ok()) << GetParam().index << " = " << GetParam().value;
  EXPECT_EQ(p.error().code, ErrorCode::kOutOfRange);
}

INSTANTIATE_TEST_SUITE_P(Fields, OxtsOutOfRange,
                         ::testing::Values(BadField{0, "nan"}, BadField{0, "90.5"},
                                           BadField{1, "-180.01"}, BadField{2, "inf"},
                                           BadField{2, "12000"}, BadField{3, "3.2"},
                                           BadField{4, "1.6"}, BadField{5, "-3.15"},
                                           BadField{8, "150"}, BadField{13, "-250"},
                                           BadField{19, "30"}, BadField{23, "-0.1"},
                                           BadField{25, "4.5"}, BadField{26, "-1"}));

TEST(Oxts, SensorFolderCountsMustMatch) {
  test::TempDir dir("oxts");
  const auto oxts = dir.path() / "oxts";
  test::write_file(oxts / "timestamps.txt",
                   "2011-09-26 13:02:25.0\n2011-09-26 13:02:25.01\n2011-09-26 13:02:25.02\n");
  test::write_file(oxts / "data/0000000000.txt", kLine);
  test::write_file(oxts / "data/0000000001.txt", std::string(kLine) + "\n");
  const auto missing = read_oxts_sensor(oxts);
  ASSERT_FALSE(missing.ok());
  EXPECT_EQ(missing.error().code, ErrorCode::kInconsistent);

  test::write_file(oxts / "data/0000000002.txt", kLine);
  const auto ok = read_oxts_sensor(oxts);
  ASSERT_TRUE(ok.ok()) << ok.error().describe();
  EXPECT_EQ(ok->size(), 3U);

  test::write_file(oxts / "data/0000000003.txt", kLine);
  EXPECT_EQ(read_oxts_sensor(oxts).error().code, ErrorCode::kInconsistent);
}

TEST(Oxts, TwoPacketsInOneFileAreRejected) {
  test::TempDir dir("oxts2");
  test::write_file(dir.path() / "p.txt", std::string(kLine) + "\n" + kLine + "\n");
  EXPECT_EQ(read_oxts_file(dir.path() / "p.txt").error().code, ErrorCode::kInconsistent);
}

TEST(Oxts, ReadsEveryPacketOfTheFixture) {
  const auto ext =
      read_oxts_sensor(std::filesystem::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate /
                       (std::string(test::kTinyDrive) + "_extract") / "oxts");
  ASSERT_TRUE(ext.ok()) << ext.error().describe();
  EXPECT_EQ(ext->size(), 56U);
}

}  // namespace
}  // namespace rs::io
