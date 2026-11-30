#include <gtest/gtest.h>

#include "roadsense/core/time.hpp"

namespace rs {
namespace {

TEST(Time, EpochIsDayZero) {
  EXPECT_EQ(days_from_civil(1970, 1, 1), 0);
  EXPECT_EQ(days_from_civil(1969, 12, 31), -1);
  EXPECT_EQ(days_from_civil(2000, 3, 1), 11'017);
}

TEST(Time, FormatsKittiTimestamp) {
  const Timestamp t = from_civil({2011, 9, 26, 13, 2, 25, 964'389'445});
  EXPECT_EQ(format_kitti_timestamp(t), "2011-09-26 13:02:25.964389445");
}

TEST(Time, CivilRoundTripAcrossLeapDayAndYearEnd) {
  for (const CivilTime c :
       {CivilTime{2012, 2, 29, 23, 59, 59, 999'999'999}, CivilTime{2011, 12, 31, 23, 59, 59, 0},
        CivilTime{2030, 1, 1, 0, 0, 0, 1}, CivilTime{1969, 12, 31, 23, 59, 59, 500'000'000}}) {
    EXPECT_EQ(to_civil(from_civil(c)), c);
  }
}

TEST(Time, OrderingAndDifferences) {
  const Timestamp a = from_civil({2011, 9, 26, 13, 2, 25, 0});
  const Timestamp b = add_ns(a, 103'000'000);
  EXPECT_LT(a, b);
  EXPECT_DOUBLE_EQ(seconds_between(a, b), 0.103);
  EXPECT_EQ(seconds_to_ns(0.1032), 103'200'000);
  EXPECT_EQ(seconds_to_ns(-1e-9), -1);
}

}  // namespace
}  // namespace rs
