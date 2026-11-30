#pragma once

#include <charconv>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string_view>

#include <spdlog/spdlog.h>

namespace rs::app {

template <typename T>
std::optional<T> parse_number(std::string_view text) {
  T value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc() || end != text.data() + text.size()) {
    return std::nullopt;
  }
  return value;
}

inline bool write_text(const std::filesystem::path& path, std::string_view text) {
  std::ofstream out(path, std::ios::binary);
  out << text;
  out.close();
  if (!out) {
    spdlog::error("cannot write {}", path.string());
    return false;
  }
  spdlog::info("wrote {}", path.string());
  return true;
}

}  // namespace rs::app
