#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "roadsense/core/result.hpp"

namespace rs::io {

/// Upper bound for any text file we read; a KITTI extract Velodyne sweep is ~4 MB.
inline constexpr std::uintmax_t kMaxTextFileBytes = std::uintmax_t{64} * 1024U * 1024U;

/// Reads the whole file. Missing/unreadable -> kIo, larger than `max_bytes` -> kOutOfRange.
[[nodiscard]] Result<std::string> read_file(const std::filesystem::path& path,
                                            std::uintmax_t max_bytes = kMaxTextFileBytes);

/// Splits on ASCII spaces/tabs; never returns empty tokens.
[[nodiscard]] std::vector<std::string_view> split_ws(std::string_view s);

/// Allocation-free split_ws: stores the first out.size() tokens and returns the total count.
std::size_t split_ws_into(std::string_view s, std::span<std::string_view> out) noexcept;

/// Strips leading/trailing spaces, tabs, '\r' and '\n'.
[[nodiscard]] std::string_view trim(std::string_view s) noexcept;

/// Parses the whole token as a double (std::from_chars, locale independent). "nan"/"inf" are
/// accepted here; callers decide whether non-finite values are valid.
[[nodiscard]] std::optional<double> parse_double(std::string_view token) noexcept;
[[nodiscard]] std::optional<float> parse_float(std::string_view token) noexcept;
[[nodiscard]] std::optional<std::int64_t> parse_int(std::string_view token) noexcept;

/// Calls f(line, line_number) for each '\n'-separated line (1-based, '\r' stripped). A final
/// line without '\n' is included; the empty remainder after a trailing '\n' is not.
template <typename F>
void for_each_line(std::string_view text, F&& f) {
  std::size_t line_no = 0;
  while (!text.empty()) {
    const std::size_t nl = text.find('\n');
    std::string_view line = text.substr(0, nl);
    if (!line.empty() && line.back() == '\r') {
      line.remove_suffix(1);
    }
    ++line_no;
    if (!f(line, line_no)) {
      return;
    }
    if (nl == std::string_view::npos) {
      return;
    }
    text.remove_prefix(nl + 1);
  }
}

/// KITTI data file name for frame `index`: 10-digit zero-padded, e.g. "0000000042.bin".
[[nodiscard]] std::string frame_file_name(std::size_t index, std::string_view extension);

}  // namespace rs::io
