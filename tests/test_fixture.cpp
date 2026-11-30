// The committed fixture tests/fixtures/synth_tiny must be reproducible from the generator.
// Text and .bin files are compared numerically (libm may differ in the last ulp across
// platforms); PNGs are compared after decoding.
#include <gtest/gtest.h>

#include <charconv>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "roadsense/synth/synthetic_drive.hpp"
#include "test_support.hpp"

namespace rs::synth {
namespace {

namespace fs = std::filesystem;

std::vector<std::string> tokens(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  for (const char ch : s) {
    if (ch == ' ' || ch == '\n' || ch == ',' || ch == '\r') {
      if (!cur.empty()) {
        out.push_back(cur);
        cur.clear();
      }
    } else {
      cur += ch;
    }
  }
  if (!cur.empty()) {
    out.push_back(cur);
  }
  return out;
}

bool numbers_close(const std::string& a, const std::string& b) {
  double x = 0.0;
  double y = 0.0;
  const auto ra = std::from_chars(a.data(), a.data() + a.size(), x);
  const auto rb = std::from_chars(b.data(), b.data() + b.size(), y);
  if (ra.ec != std::errc() || rb.ec != std::errc() || ra.ptr != a.data() + a.size() ||
      rb.ptr != b.data() + b.size()) {
    return a == b;
  }
  return std::abs(x - y) <= 1e-6 * std::max(1.0, std::abs(x)) + 2e-3;
}

TEST(Fixture, CommittedTinyFixtureMatchesGenerator) {
  const fs::path committed = fs::path(RS_FIXTURE_DIR) / "synth_tiny";
  ASSERT_TRUE(fs::is_directory(committed)) << "run: roadsense synth --out " << committed;
  test::TempDir fresh("fixture");
  ASSERT_TRUE(write_synthetic_drive(fresh.path(), tiny_preset()).ok());

  std::size_t files = 0;
  for (const auto& e : fs::recursive_directory_iterator(fresh.path())) {
    if (!e.is_regular_file()) {
      continue;
    }
    ++files;
    const fs::path rel = fs::relative(e.path(), fresh.path());
    const fs::path other = committed / rel;
    ASSERT_TRUE(fs::exists(other)) << "missing in committed fixture: " << rel;
    const std::string ext = rel.extension().string();
    if (ext == ".png") {
      const cv::Mat a = cv::imread(e.path().string(), cv::IMREAD_UNCHANGED);
      const cv::Mat b = cv::imread(other.string(), cv::IMREAD_UNCHANGED);
      ASSERT_EQ(a.size(), b.size()) << rel;
      ASSERT_EQ(a.type(), b.type()) << rel;
      cv::Mat diff;
      cv::absdiff(a, b, diff);
      const auto changed = static_cast<double>(cv::countNonZero(diff.reshape(1)));
      EXPECT_LE(changed / static_cast<double>(a.total() * a.elemSize()), 0.01) << rel;
    } else if (ext == ".bin") {
      const std::string a = test::read_file(e.path());
      const std::string b = test::read_file(other);
      ASSERT_EQ(a.size(), b.size()) << rel;
      std::vector<float> fa(a.size() / 4);
      std::vector<float> fb(b.size() / 4);
      std::memcpy(fa.data(), a.data(), a.size());
      std::memcpy(fb.data(), b.data(), b.size());
      for (std::size_t i = 0; i < fa.size(); ++i) {
        ASSERT_NEAR(fa[i], fb[i], 1e-4F) << rel << " float " << i;
      }
    } else {
      const auto ta = tokens(test::read_file(e.path()));
      const auto tb = tokens(test::read_file(other));
      ASSERT_EQ(ta.size(), tb.size()) << rel;
      for (std::size_t i = 0; i < ta.size(); ++i) {
        ASSERT_TRUE(numbers_close(ta[i], tb[i]))
            << rel << " token " << i << ": " << ta[i] << " vs " << tb[i];
      }
    }
  }
  EXPECT_GT(files, 40U);
}

}  // namespace
}  // namespace rs::synth
