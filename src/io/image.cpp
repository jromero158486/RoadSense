#include "roadsense/io/image.hpp"

#include <array>
#include <vector>

#include <fmt/format.h>
#include <opencv2/imgcodecs.hpp>

#include "roadsense/io/text.hpp"

namespace rs::io {
namespace {

constexpr std::array<std::uint8_t, 8> kPngSignature = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
constexpr int kMaxDimension = 16384;
constexpr std::uintmax_t kMaxPngBytes = std::uintmax_t{256} * 1024U * 1024U;

std::uint32_t be32(std::span<const std::uint8_t> b, std::size_t off) {
  return (static_cast<std::uint32_t>(b[off]) << 24U) |
         (static_cast<std::uint32_t>(b[off + 1]) << 16U) |
         (static_cast<std::uint32_t>(b[off + 2]) << 8U) | static_cast<std::uint32_t>(b[off + 3]);
}

int channels_for(const PngHeader& h) {
  switch (h.color_type) {
    case 0:
      return 1;
    case 2:  // RGB
    case 3:  // palette, decodes to BGR
      return 3;
    case 4:
      return 2;
    case 6:
      return 4;
    default:
      return 0;
  }
}

}  // namespace

Result<PngHeader> inspect_png(std::span<const std::uint8_t> bytes, const std::string& path) {
  if (bytes.size() < kPngSignature.size() ||
      !std::equal(kPngSignature.begin(), kPngSignature.end(), bytes.begin())) {
    return make_error(bytes.empty() ? ErrorCode::kTruncated : ErrorCode::kParse,
                      bytes.empty() ? "empty file" : "not a PNG (bad signature)", path);
  }
  // Walk the chunk list: length(4) type(4) data(length) crc(4).
  std::size_t off = kPngSignature.size();
  PngHeader h;
  bool first = true;
  while (true) {
    if (off + 12 > bytes.size()) {
      return make_error(ErrorCode::kTruncated,
                        fmt::format("PNG ends at byte {} without an IEND chunk", bytes.size()),
                        path);
    }
    const std::uint32_t len = be32(bytes, off);
    const std::string_view type(reinterpret_cast<const char*>(&bytes[off + 4]),  // NOLINT
                                4);
    if (len > bytes.size() || off + 12 + len > bytes.size()) {
      return make_error(ErrorCode::kTruncated,
                        fmt::format("PNG chunk '{}' at byte {} needs {} bytes, file has {}", type,
                                    off, len + 12, bytes.size() - off),
                        path);
    }
    if (first) {
      if (type != "IHDR" || len != 13) {
        return make_error(ErrorCode::kParse, "PNG does not start with an IHDR chunk", path);
      }
      const std::uint32_t w = be32(bytes, off + 8);
      const std::uint32_t hgt = be32(bytes, off + 12);
      if (w == 0 || hgt == 0 || w > kMaxDimension || hgt > kMaxDimension) {
        return make_error(ErrorCode::kOutOfRange,
                          fmt::format("PNG dimensions {}x{} are invalid", w, hgt), path);
      }
      h.width = static_cast<int>(w);
      h.height = static_cast<int>(hgt);
      h.bit_depth = bytes[off + 16];
      h.color_type = bytes[off + 17];
      first = false;
    }
    if (type == "IEND") {
      return h;
    }
    off += 12 + len;
  }
}

Result<cv::Mat> read_image(const std::filesystem::path& path, const ImageExpectation& expect) {
  auto data = read_file(path, kMaxPngBytes);
  if (!data) {
    return data.error();
  }
  const std::span<const std::uint8_t> bytes(
      reinterpret_cast<const std::uint8_t*>(data->data()),  // NOLINT(*-reinterpret-cast)
      data->size());
  const std::string p = path.string();
  auto header = inspect_png(bytes, p);
  if (!header) {
    return header.error();
  }
  if ((expect.width != 0 && header->width != expect.width) ||
      (expect.height != 0 && header->height != expect.height)) {
    return make_error(ErrorCode::kInconsistent,
                      fmt::format("image is {}x{}, calibration says {}x{}", header->width,
                                  header->height, expect.width, expect.height),
                      p);
  }
  if (header->bit_depth != 8) {
    return make_error(ErrorCode::kInconsistent,
                      fmt::format("expected 8-bit PNG, got {}-bit", header->bit_depth), p);
  }
  if (expect.channels != 0 && channels_for(*header) != expect.channels) {
    return make_error(ErrorCode::kInconsistent,
                      fmt::format("expected {} channel(s), PNG colour type {} has {}",
                                  expect.channels, header->color_type, channels_for(*header)),
                      p);
  }
  const cv::Mat raw(1, static_cast<int>(bytes.size()), CV_8UC1,
                    const_cast<std::uint8_t*>(bytes.data()));  // NOLINT(*-const-cast)
  cv::Mat img = cv::imdecode(raw, cv::IMREAD_UNCHANGED);
  if (img.empty()) {
    return make_error(ErrorCode::kParse, "PNG data could not be decoded", p);
  }
  if (img.cols != header->width || img.rows != header->height || img.depth() != CV_8U) {
    return make_error(ErrorCode::kParse, "decoded image disagrees with its PNG header", p);
  }
  return img;
}

}  // namespace rs::io
