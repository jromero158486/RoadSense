#pragma once

#include <cstdlib>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rs::test {

/// Fresh, empty directory under the system temp dir, removed by the destructor.
class TempDir {
 public:
  explicit TempDir(const std::string& tag);
  ~TempDir();
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  TempDir(TempDir&&) = delete;
  TempDir& operator=(TempDir&&) = delete;
  [[nodiscard]] const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
};

[[nodiscard]] std::string read_file(const std::filesystem::path& p);
[[nodiscard]] std::vector<std::string> read_lines(const std::filesystem::path& p);
[[nodiscard]] std::size_t count_files(const std::filesystem::path& dir);

/// $KITTI_RAW_DIR if set and existing; real-data tests GTEST_SKIP() otherwise.
[[nodiscard]] std::optional<std::filesystem::path> kitti_raw_dir();

}  // namespace rs::test

namespace rs::test {

void write_file(const std::filesystem::path& p, std::string_view content);

/// Copies the committed tests/fixtures/synth_tiny tree into `dst` and returns the date folder.
std::filesystem::path copy_tiny_fixture(const std::filesystem::path& dst);

inline constexpr const char* kTinyDate = "2030_01_01";
inline constexpr const char* kTinyDrive = "2030_01_01_drive_0001";

}  // namespace rs::test
