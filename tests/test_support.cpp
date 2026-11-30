#include "test_support.hpp"

#include <atomic>
#include <fstream>
#include <sstream>

#include <unistd.h>

namespace rs::test {

TempDir::TempDir(const std::string& tag) {
  static std::atomic<int> counter{0};
  path_ = std::filesystem::temp_directory_path() /
          ("roadsense_" + tag + "_" + std::to_string(::getpid()) + "_" + std::to_string(counter++));
  std::filesystem::remove_all(path_);
  std::filesystem::create_directories(path_);
}

TempDir::~TempDir() {
  std::error_code ec;
  std::filesystem::remove_all(path_, ec);
}

std::string read_file(const std::filesystem::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::vector<std::string> read_lines(const std::filesystem::path& p) {
  std::ifstream in(p);
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);) {
    lines.push_back(line);
  }
  return lines;
}

std::size_t count_files(const std::filesystem::path& dir) {
  std::size_t n = 0;
  for (const auto& e : std::filesystem::directory_iterator(dir)) {
    n += e.is_regular_file() ? 1U : 0U;
  }
  return n;
}

std::optional<std::filesystem::path> kitti_raw_dir() {
  const char* env = std::getenv("KITTI_RAW_DIR");  // NOLINT(concurrency-mt-unsafe)
  if (env == nullptr || *env == '\0' || !std::filesystem::is_directory(env)) {
    return std::nullopt;
  }
  return std::filesystem::path(env);
}

}  // namespace rs::test

namespace rs::test {

void write_file(const std::filesystem::path& p, std::string_view content) {
  std::filesystem::create_directories(p.parent_path());
  std::ofstream out(p, std::ios::binary | std::ios::trunc);
  out.write(content.data(), static_cast<std::streamsize>(content.size()));
}

std::filesystem::path copy_tiny_fixture(const std::filesystem::path& dst) {
  std::filesystem::copy(std::filesystem::path(RS_FIXTURE_DIR) / "synth_tiny", dst,
                        std::filesystem::copy_options::recursive);
  return dst / kTinyDate;
}

}  // namespace rs::test
