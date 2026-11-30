#include "roadsense/io/text.hpp"

#include <charconv>
#include <fstream>
#include <system_error>

#include <fmt/format.h>

namespace rs::io {

Result<std::string> read_file(const std::filesystem::path& path, std::uintmax_t max_bytes) {
  std::error_code ec;
  const auto status = std::filesystem::status(path, ec);
  if (ec || !std::filesystem::exists(status)) {
    return make_error(ErrorCode::kIo, "file does not exist", path.string());
  }
  if (!std::filesystem::is_regular_file(status)) {
    return make_error(ErrorCode::kIo, "not a regular file", path.string());
  }
  const std::uintmax_t size = std::filesystem::file_size(path, ec);
  if (ec) {
    return make_error(ErrorCode::kIo, "cannot stat file: " + ec.message(), path.string());
  }
  if (size > max_bytes) {
    return make_error(ErrorCode::kOutOfRange,
                      fmt::format("file is {} bytes, limit is {}", size, max_bytes), path.string());
  }
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return make_error(ErrorCode::kIo, "cannot open file", path.string());
  }
  std::string data(static_cast<std::size_t>(size), '\0');
  in.read(data.data(), static_cast<std::streamsize>(size));
  if (static_cast<std::uintmax_t>(in.gcount()) != size) {
    return make_error(ErrorCode::kTruncated,
                      fmt::format("short read: {} of {} bytes", in.gcount(), size), path.string());
  }
  return data;
}

std::vector<std::string_view> split_ws(std::string_view s) {
  std::vector<std::string_view> out;
  std::size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) {
      ++i;
    }
    const std::size_t start = i;
    while (i < s.size() && s[i] != ' ' && s[i] != '\t') {
      ++i;
    }
    if (i > start) {
      out.push_back(s.substr(start, i - start));
    }
  }
  return out;
}

std::size_t split_ws_into(std::string_view s, std::span<std::string_view> out) noexcept {
  std::size_t n = 0;
  std::size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) {
      ++i;
    }
    const std::size_t start = i;
    while (i < s.size() && s[i] != ' ' && s[i] != '\t') {
      ++i;
    }
    if (i > start) {
      if (n < out.size()) {
        out[n] = s.substr(start, i - start);
      }
      ++n;
    }
  }
  return n;
}

std::string_view trim(std::string_view s) noexcept {
  constexpr std::string_view kWs = " \t\r\n";
  const std::size_t first = s.find_first_not_of(kWs);
  if (first == std::string_view::npos) {
    return {};
  }
  const std::size_t last = s.find_last_not_of(kWs);
  return s.substr(first, last - first + 1);
}

namespace {
template <typename T>
std::optional<T> parse_whole(std::string_view token) noexcept {
  if (token.empty()) {
    return std::nullopt;
  }
  T value{};
  const char* end = token.data() + token.size();
  const auto [ptr, ec] = std::from_chars(token.data(), end, value);
  if (ec != std::errc() || ptr != end) {
    return std::nullopt;
  }
  return value;
}
}  // namespace

std::optional<double> parse_double(std::string_view token) noexcept {
  return parse_whole<double>(token);
}
std::optional<float> parse_float(std::string_view token) noexcept {
  return parse_whole<float>(token);
}
std::optional<std::int64_t> parse_int(std::string_view token) noexcept {
  return parse_whole<std::int64_t>(token);
}

std::string frame_file_name(std::size_t index, std::string_view extension) {
  return fmt::format("{:010d}.{}", index, extension);
}

}  // namespace rs::io
