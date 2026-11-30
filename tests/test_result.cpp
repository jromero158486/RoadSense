#include <gtest/gtest.h>

#include <string>
#include <variant>

#include "roadsense/core/result.hpp"

namespace rs {
namespace {

TEST(Result, HoldsValueOrError) {
  const Result<int> ok = 42;
  ASSERT_TRUE(ok.ok());
  EXPECT_EQ(*ok, 42);

  const Result<int> bad = make_error(ErrorCode::kTruncated, "short read", "a.bin", 3);
  ASSERT_FALSE(bad.ok());
  EXPECT_EQ(bad.error().code, ErrorCode::kTruncated);
  EXPECT_EQ(bad.error().describe(), "[truncated] short read (a.bin:3)");
  EXPECT_THROW((void)bad.value(), std::bad_variant_access);
}

TEST(Result, StatusDefaultsToOk) {
  const Status st;
  EXPECT_TRUE(st.ok());
  const Status err = make_error(ErrorCode::kMissing, "no calib");
  EXPECT_FALSE(err.ok());
  EXPECT_EQ(err.error().describe(), "[missing] no calib");
}

}  // namespace
}  // namespace rs
