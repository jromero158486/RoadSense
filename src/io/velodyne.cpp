#include "roadsense/io/velodyne.hpp"

#include <array>
#include <bit>
#include <cmath>
#include <fstream>
#include <system_error>

#include <fmt/format.h>

#include "roadsense/io/text.hpp"

namespace rs::io {

static_assert(std::endian::native == std::endian::little,
              "KITTI .bin files are little-endian; big-endian hosts need byte swapping");

namespace {

/// 1 GiB: ~67 M points, far above a 120 k-point HDL-64E sweep.
constexpr std::uintmax_t kMaxBinBytes = 1ULL << 30U;

Status check_point(const PointXYZI& p, std::size_t index, const VelodyneReadOptions& opts,
                   const std::string& path, std::size_t line) {
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(p.intensity)) {
    return make_error(ErrorCode::kOutOfRange, fmt::format("point {} is not finite", index), path,
                      line);
  }
  if (p.intensity < 0.0F || p.intensity > 1.0F) {
    return make_error(ErrorCode::kOutOfRange,
                      fmt::format("point {} reflectance {} outside [0, 1]", index, p.intensity),
                      path, line);
  }
  const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
  if (r2 > opts.max_range_m * opts.max_range_m) {
    return make_error(ErrorCode::kOutOfRange,
                      fmt::format("point {} range {:.2f} m exceeds {:.0f} m", index, std::sqrt(r2),
                                  opts.max_range_m),
                      path, line);
  }
  return {};
}

}  // namespace

Status validate_points(std::span<const PointXYZI> points, const VelodyneReadOptions& opts,
                       const std::string& path) {
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (Status st = check_point(points[i], i, opts, path, 0); !st) {
      return st;
    }
  }
  return {};
}

Status read_velodyne_bin(const std::filesystem::path& path, PointCloud& out,
                         const VelodyneReadOptions& opts) {
  out.clear();
  std::error_code ec;
  if (!std::filesystem::is_regular_file(path, ec)) {
    return make_error(ErrorCode::kIo, "file does not exist", path.string());
  }
  const std::uintmax_t bytes = std::filesystem::file_size(path, ec);
  if (ec) {
    return make_error(ErrorCode::kIo, "cannot stat file: " + ec.message(), path.string());
  }
  if (bytes > kMaxBinBytes) {
    return make_error(ErrorCode::kOutOfRange, fmt::format("{} bytes is too large", bytes),
                      path.string());
  }
  if (bytes % sizeof(PointXYZI) != 0) {
    return make_error(ErrorCode::kTruncated,
                      fmt::format("{} bytes is not a multiple of the 16-byte point record "
                                  "({} trailing bytes)",
                                  bytes, bytes % sizeof(PointXYZI)),
                      path.string());
  }
  if (bytes == 0 && !opts.allow_empty) {
    return make_error(ErrorCode::kTruncated, "empty sweep", path.string());
  }
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return make_error(ErrorCode::kIo, "cannot open file", path.string());
  }
  out.resize(static_cast<std::size_t>(bytes / sizeof(PointXYZI)));
  // PointXYZI is a standard-layout aggregate of four floats: reading the bytes straight into it
  // is the documented on-disk format.
  in.read(
      reinterpret_cast<char*>(out.data()),  // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
      static_cast<std::streamsize>(bytes));
  if (static_cast<std::uintmax_t>(in.gcount()) != bytes) {
    const auto got = in.gcount();
    out.clear();
    return make_error(ErrorCode::kTruncated, fmt::format("short read: {} of {} bytes", got, bytes),
                      path.string());
  }
  if (opts.validate) {
    if (Status st = validate_points(out, opts, path.string()); !st) {
      out.clear();
      return st;
    }
  }
  return {};
}

Result<PointCloud> read_velodyne_bin(const std::filesystem::path& path,
                                     const VelodyneReadOptions& opts) {
  PointCloud cloud;
  if (Status st = read_velodyne_bin(path, cloud, opts); !st) {
    return st.error();
  }
  return cloud;
}

Result<PointCloud> read_velodyne_txt(const std::filesystem::path& path,
                                     const VelodyneReadOptions& opts) {
  auto text = read_file(path);
  if (!text) {
    return text.error();
  }
  PointCloud cloud;
  cloud.reserve(text->size() / 28 + 1);  // "xx.xxx yy.yyy z.zzz 0.00\n" ~ 28 bytes
  std::optional<Error> err;
  const std::string p = path.string();
  for_each_line(*text, [&](std::string_view line, std::size_t line_no) {
    std::array<std::string_view, 4> tok{};
    const std::size_t count = split_ws_into(line, tok);
    if (count == 0) {
      err = make_error(ErrorCode::kMissing, "blank line", p, line_no);
      return false;
    }
    if (count != 4) {
      err = make_error(count < 4 ? ErrorCode::kTruncated : ErrorCode::kInconsistent,
                       fmt::format("expected 4 values, got {}", count), p, line_no);
      return false;
    }
    PointXYZI pt;
    float* fields[4] = {&pt.x, &pt.y, &pt.z, &pt.intensity};  // NOLINT(*-avoid-c-arrays)
    for (std::size_t k = 0; k < 4; ++k) {
      const auto f = parse_float(tok.at(k));
      if (!f) {
        err =
            make_error(ErrorCode::kParse,
                       fmt::format("value {} is not a number: '{}'", k + 1, tok.at(k)), p, line_no);
        return false;
      }
      *fields[k] = *f;  // NOLINT(cppcoreguidelines-pro-bounds-constant-array-index)
    }
    if (opts.validate) {
      if (Status st = check_point(pt, cloud.size(), opts, p, line_no); !st) {
        err = st.error();
        return false;
      }
    }
    cloud.push_back(pt);
    return true;
  });
  if (err) {
    return *err;
  }
  if (cloud.empty() && !opts.allow_empty) {
    return make_error(ErrorCode::kTruncated, "empty sweep", p);
  }
  return cloud;
}

Status write_velodyne_bin(const std::filesystem::path& path, std::span<const PointXYZI> points) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) {
    return make_error(ErrorCode::kIo, "cannot open for writing", path.string());
  }
  out.write(reinterpret_cast<const char*>(points.data()),  // NOLINT(*-reinterpret-cast)
            static_cast<std::streamsize>(points.size_bytes()));
  if (!out) {
    return make_error(ErrorCode::kIo, "write failed", path.string());
  }
  return {};
}

}  // namespace rs::io
