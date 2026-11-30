#pragma once

#include <filesystem>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>

#include "roadsense/geometry/rectify.hpp"
#include "test_support.hpp"

namespace rs::geo::test_util {

inline std::filesystem::path tiny_date() {
  return std::filesystem::path(RS_FIXTURE_DIR) / "synth_tiny" / test::kTinyDate;
}

inline std::filesystem::path tiny_drive(const std::string& suffix) {
  return tiny_date() / (std::string(test::kTinyDrive) + suffix);
}

/// Rows of a numeric CSV with a header line.
inline std::vector<std::vector<double>> read_csv(const std::filesystem::path& p) {
  std::vector<std::vector<double>> rows;
  const auto lines = test::read_lines(p);
  for (std::size_t i = 1; i < lines.size(); ++i) {
    std::string line = lines[i];
    for (char& c : line) {
      c = c == ',' ? ' ' : c;
    }
    std::istringstream in(line);
    std::vector<double> row;
    double v = 0.0;
    while (in >> v) {
      row.push_back(v);
    }
    if (!row.empty()) {
      rows.push_back(row);
    }
  }
  return rows;
}

/// Bilinear lookup into a rectification map (test oracle).
inline Eigen::Vector2d sample_map(const RectifyMap& m, double u, double v) {
  const int u0 = static_cast<int>(u);
  const int v0 = static_cast<int>(v);
  const int u1 = std::min(u0 + 1, m.width - 1);
  const int v1 = std::min(v0 + 1, m.height - 1);
  const double fu = u - u0;
  const double fv = v - v0;
  auto at = [&](const std::vector<float>& a, int uu, int vv) {
    return static_cast<double>(a[static_cast<std::size_t>(vv * m.width + uu)]);
  };
  auto lerp = [&](const std::vector<float>& a) {
    const double top = at(a, u0, v0) + fu * (at(a, u1, v0) - at(a, u0, v0));
    const double bot = at(a, u0, v1) + fu * (at(a, u1, v1) - at(a, u0, v1));
    return top + fv * (bot - top);
  };
  return {lerp(m.map_x), lerp(m.map_y)};
}

/// Mean absolute difference over pixels where `mask` (CV_8UC1) is non-zero, all channels.
inline double masked_mae(const cv::Mat& a, const cv::Mat& b, const cv::Mat& mask) {
  double sum = 0.0;
  std::size_t n = 0;
  for (int r = 0; r < a.rows; ++r) {
    for (int c = 0; c < a.cols; ++c) {
      if (mask.at<unsigned char>(r, c) == 0) {
        continue;
      }
      for (int ch = 0; ch < a.channels(); ++ch) {
        const int ia = a.ptr<unsigned char>(r)[c * a.channels() + ch];
        const int ib = b.ptr<unsigned char>(r)[c * b.channels() + ch];
        sum += std::abs(ia - ib);
        ++n;
      }
    }
  }
  return n == 0 ? 0.0 : sum / static_cast<double>(n);
}

/// Pixels whose rectification source lies inside the raw image.
inline cv::Mat valid_mask(const RectifyMap& m, int raw_w, int raw_h) {
  cv::Mat mask = cv::Mat::zeros(m.height, m.width, CV_8UC1);
  for (int v = 0; v < m.height; ++v) {
    for (int u = 0; u < m.width; ++u) {
      const auto i = static_cast<std::size_t>(v * m.width + u);
      const float x = m.map_x[i];
      const float y = m.map_y[i];
      if (x >= 0.0F && y >= 0.0F && x <= static_cast<float>(raw_w - 1) &&
          y <= static_cast<float>(raw_h - 1)) {
        mask.at<unsigned char>(v, u) = 255;
      }
    }
  }
  return mask;
}

}  // namespace rs::geo::test_util
