#include <gtest/gtest.h>

#include <string>

#include "roadsense/io/text.hpp"
#include "roadsense/io/timestamps.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

TEST(ParseTimestamp, AcceptsKittiFormatWithNanoseconds) {
  const auto t = parse_kitti_timestamp("2011-09-26 13:02:25.594360375");
  ASSERT_TRUE(t.ok()) << t.error().describe();
  EXPECT_EQ(format_kitti_timestamp(*t), "2011-09-26 13:02:25.594360375");
}

TEST(ParseTimestamp, ShortFractionIsScaledAndCrlfTrimmed) {
  const auto t = parse_kitti_timestamp("2011-09-26 13:02:25.5\r");
  ASSERT_TRUE(t.ok());
  EXPECT_EQ(format_kitti_timestamp(*t), "2011-09-26 13:02:25.500000000");
}

TEST(ParseTimestamp, RejectsBadSyntax) {
  for (const char* s : {"", "2011-09-26", "2011-09-26 13:02:25", "2011/09/26 13:02:25.1",
                        "2011-09-26T13:02:25.123", "2011-09-26 13:02:25.1234567890",
                        "2011-09-26 13:02:2x.123", "2011-09-26 13:02:25.12a", "garbage"}) {
    const auto t = parse_kitti_timestamp(s);
    ASSERT_FALSE(t.ok()) << s;
    EXPECT_EQ(t.error().code, ErrorCode::kParse) << s;
  }
}

TEST(ParseTimestamp, RejectsImpossibleCalendarFields) {
  for (const char* s : {"2011-13-01 00:00:00.0", "2011-02-29 00:00:00.0", "2011-04-31 00:00:00.0",
                        "2011-00-10 00:00:00.0", "2011-09-26 24:00:00.0", "2011-09-26 12:60:00.0",
                        "2011-09-26 12:00:60.0"}) {
    const auto t = parse_kitti_timestamp(s);
    ASSERT_FALSE(t.ok()) << s;
    EXPECT_EQ(t.error().code, ErrorCode::kOutOfRange) << s;
  }
  EXPECT_TRUE(parse_kitti_timestamp("2012-02-29 00:00:00.0").ok());  // leap year
}

TEST(ParseTimestamps, ReportsLineOfBlankAndOutOfOrderEntries) {
  const std::string a = "2011-09-26 13:02:25.0\n";
  const std::string b = "2011-09-26 13:02:25.1\n";
  const auto blank = parse_timestamps(a + "\n" + b, "ts.txt");
  ASSERT_FALSE(blank.ok());
  EXPECT_EQ(blank.error().code, ErrorCode::kMissing);
  EXPECT_EQ(blank.error().line, 2U);

  const auto backwards = parse_timestamps(b + a, "ts.txt");
  ASSERT_FALSE(backwards.ok());
  EXPECT_EQ(backwards.error().code, ErrorCode::kInconsistent);
  EXPECT_EQ(backwards.error().line, 2U);

  const auto dup = parse_timestamps(a + a);
  ASSERT_FALSE(dup.ok());
  EXPECT_TRUE(parse_timestamps(a + a, {}, {TimeOrder::kNonDecreasing}).ok());
  EXPECT_TRUE(parse_timestamps(b + a, {}, {TimeOrder::kAny}).ok());

  const auto bad = parse_timestamps(a + b + "2011-09-26 13:0", "ts.txt");
  ASSERT_FALSE(bad.ok());
  EXPECT_EQ(bad.error().code, ErrorCode::kParse);
  EXPECT_EQ(bad.error().line, 3U);
}

TEST(ParseTimestamps, EmptyFileIsTruncatedAndMissingFileIsIo) {
  const auto empty = parse_timestamps("");
  ASSERT_FALSE(empty.ok());
  EXPECT_EQ(empty.error().code, ErrorCode::kTruncated);
  const auto missing = read_timestamps("/nonexistent/timestamps.txt");
  ASSERT_FALSE(missing.ok());
  EXPECT_EQ(missing.error().code, ErrorCode::kIo);
}

TEST(ParseTimestamps, NoTrailingNewlineIsAccepted) {
  const auto t = parse_timestamps("2011-09-26 13:02:25.0\n2011-09-26 13:02:25.1");
  ASSERT_TRUE(t.ok());
  EXPECT_EQ(t->size(), 2U);
}

TEST(Text, StrictNumberParsing) {
  EXPECT_EQ(parse_double("1.5e-3"), 1.5e-3);
  EXPECT_FALSE(parse_double("1.5x").has_value());
  EXPECT_FALSE(parse_double("").has_value());
  EXPECT_FALSE(parse_double(" 1").has_value());
  EXPECT_EQ(parse_int("-42"), -42);
  EXPECT_FALSE(parse_int("4.2").has_value());
  EXPECT_EQ(split_ws("  a\tb  c ").size(), 3U);
  EXPECT_EQ(frame_file_name(42, "bin"), "0000000042.bin");
}

TEST(Text, ReadFileRejectsDirectoriesAndOversizedFiles) {
  test::TempDir dir("text");
  EXPECT_EQ(read_file(dir.path()).error().code, ErrorCode::kIo);
  test::write_file(dir.path() / "big.txt", std::string(100, 'x'));
  EXPECT_EQ(read_file(dir.path() / "big.txt", 99).error().code, ErrorCode::kOutOfRange);
  EXPECT_EQ(read_file(dir.path() / "big.txt", 100)->size(), 100U);
}

}  // namespace
}  // namespace rs::io
