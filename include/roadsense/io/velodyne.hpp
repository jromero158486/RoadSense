#pragma once

#include <filesystem>
#include <span>
#include <vector>

#include "roadsense/core/result.hpp"

namespace rs::io {

/// One Velodyne HDL-64E return in the sensor frame (x forward, y left, z up; metres) with
/// reflectance in [0, 1]. Same memory layout as a KITTI .bin record (4 x little-endian float32).
struct PointXYZI {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
};
static_assert(sizeof(PointXYZI) == 16, "PointXYZI must match the KITTI .bin record");

using PointCloud = std::vector<PointXYZI>;

struct VelodyneReadOptions {
  bool validate = true;        // finite coordinates, reflectance in [0, 1], range <= max_range_m
  float max_range_m = 200.0F;  // HDL-64E spec is 120 m
  bool allow_empty = false;    // a 0-byte sweep is reported as kTruncated unless set
};

/// Reads a KITTI .bin sweep into `out`, reusing its capacity (no allocation once warmed up).
/// Size not a multiple of 16 bytes -> kTruncated; invalid point -> kOutOfRange naming its index.
/// On error `out` is left empty.
[[nodiscard]] Status read_velodyne_bin(const std::filesystem::path& path, PointCloud& out,
                                       const VelodyneReadOptions& opts = {});
[[nodiscard]] Result<PointCloud> read_velodyne_bin(const std::filesystem::path& path,
                                                   const VelodyneReadOptions& opts = {});

/// Reads an extract-layout ASCII sweep: one "x y z reflectance" line per point. Errors carry the
/// line number.
[[nodiscard]] Result<PointCloud> read_velodyne_txt(const std::filesystem::path& path,
                                                   const VelodyneReadOptions& opts = {});

[[nodiscard]] Status validate_points(std::span<const PointXYZI> points,
                                     const VelodyneReadOptions& opts, const std::string& path = {});

[[nodiscard]] Status write_velodyne_bin(const std::filesystem::path& path,
                                        std::span<const PointXYZI> points);

}  // namespace rs::io
