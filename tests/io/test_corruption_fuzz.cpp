// Deterministic mutation fuzzing of every reader with the committed fixture as seed corpus:
// truncations at many offsets, random byte flips and random byte insertions. The readers must
// return a value or an Error, never crash, hang or touch invalid memory (run under ASan/UBSan).
#include <gtest/gtest.h>

#include <cstdint>
#include <functional>
#include <random>
#include <string>

#include "roadsense/io/calibration.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/timestamps.hpp"
#include "roadsense/io/velodyne.hpp"
#include "test_support.hpp"

namespace rs::io {
namespace {

namespace fs = std::filesystem;

struct Target {
  const char* name;
  const char* relative;
  std::function<bool(const fs::path&)> read;  // returns ok()
};

class Fuzz : public ::testing::TestWithParam<Target> {};

TEST_P(Fuzz, MutatedInputsNeverCrash) {
  const Target& t = GetParam();
  const fs::path seed = fs::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate / t.relative;
  const std::string original = test::read_file(seed);
  ASSERT_FALSE(original.empty());
  ASSERT_TRUE(t.read(seed)) << "seed must be valid";

  test::TempDir dir("fuzz");
  const fs::path p = dir.path() / seed.filename();
  std::mt19937_64 rng(1234);
  std::size_t rejected = 0;
  std::size_t runs = 0;
  const std::size_t step = std::max<std::size_t>(1, original.size() / 64);
  for (std::size_t cut = 0; cut < original.size(); cut += step, ++runs) {
    test::write_file(p, original.substr(0, cut));
    rejected += t.read(p) ? 0U : 1U;
  }
  for (int i = 0; i < 150; ++i, ++runs) {
    std::string m = original;
    const int edits = 1 + static_cast<int>(rng() % 4);
    for (int e = 0; e < edits; ++e) {
      const std::size_t pos = rng() % m.size();
      if (rng() % 3 == 0) {
        m.insert(pos, 1, static_cast<char>(rng() % 256));
      } else {
        m[pos] = static_cast<char>(rng() % 256);
      }
    }
    test::write_file(p, m);
    rejected += t.read(p) ? 0U : 1U;
  }
  RecordProperty("rejected", static_cast<int>(rejected));
  EXPECT_GT(rejected, runs / 4) << "most mutations should be detected";
}

INSTANTIATE_TEST_SUITE_P(
    Readers, Fuzz,
    ::testing::Values(Target{"timestamps", "2030_01_01_drive_0001_extract/oxts/timestamps.txt",
                             [](const fs::path& p) { return read_timestamps(p).ok(); }},
                      Target{"oxts", "2030_01_01_drive_0001_extract/oxts/data/0000000000.txt",
                             [](const fs::path& p) { return read_oxts_file(p).ok(); }},
                      Target{"velodyne_txt",
                             "2030_01_01_drive_0001_extract/velodyne_points/data/0000000000.txt",
                             [](const fs::path& p) { return read_velodyne_txt(p).ok(); }},
                      Target{"velodyne_bin",
                             "2030_01_01_drive_0001_sync/velodyne_points/data/0000000000.bin",
                             [](const fs::path& p) { return read_velodyne_bin(p).ok(); }},
                      Target{"cam_to_cam", "calib_cam_to_cam.txt",
                             [](const fs::path& p) { return read_cam_to_cam(p).ok(); }},
                      Target{"velo_to_cam", "calib_velo_to_cam.txt",
                             [](const fs::path& p) { return read_rigid(p).ok(); }},
                      Target{"png", "2030_01_01_drive_0001_sync/image_02/data/0000000000.png",
                             [](const fs::path& p) {
                               return read_image(p, {155, 47, 3}).ok();
                             }}),
    [](const auto& param_info) { return std::string(param_info.param.name); });

}  // namespace
}  // namespace rs::io
