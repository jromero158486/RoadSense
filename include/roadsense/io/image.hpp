#pragma once

#include <cstdint>
#include <filesystem>
#include <span>

#include <opencv2/core.hpp>

#include "roadsense/core/result.hpp"

namespace rs::io {

/// Zero means "do not check".
struct ImageExpectation {
  int width = 0;
  int height = 0;
  int channels = 0;  // 1 = grayscale (image_00/01), 3 = colour (image_02/03)
};

struct PngHeader {
  int width = 0;
  int height = 0;
  int bit_depth = 0;
  int color_type = 0;  // 0 gray, 2 RGB, 3 palette, 4 gray+alpha, 6 RGBA
};

/// Validates the PNG container without decoding pixels: signature, IHDR, chunk lengths, and a
/// final IEND chunk (a truncated download has none). Not a PNG -> kParse, cut short ->
/// kTruncated, absurd dimensions -> kOutOfRange.
[[nodiscard]] Result<PngHeader> inspect_png(std::span<const std::uint8_t> bytes,
                                            const std::string& path = {});

/// Reads a KITTI PNG: container check, dimension check against `expect` before decoding, decode
/// with OpenCV, then 8-bit depth and channel check. Colour images are returned as BGR.
[[nodiscard]] Result<cv::Mat> read_image(const std::filesystem::path& path,
                                         const ImageExpectation& expect = {});

}  // namespace rs::io
