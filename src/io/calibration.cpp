#include "roadsense/io/calibration.hpp"

#include <cmath>

#include <fmt/format.h>

#include "roadsense/io/text.hpp"

namespace rs::io {
namespace {

struct Ctx {
  const CalibEntries& entries;
  const std::string& path;
};

const CalibEntry* find(const Ctx& c, std::string_view key) {
  const auto it = c.entries.find(key);
  return it == c.entries.end() ? nullptr : &it->second;
}

Result<std::vector<double>> numbers(const Ctx& c, std::string_view key, std::size_t count) {
  const CalibEntry* e = find(c, key);
  if (e == nullptr) {
    return make_error(ErrorCode::kMissing, fmt::format("missing key '{}'", key), c.path);
  }
  if (e->values.size() != count) {
    return make_error(e->values.size() < count ? ErrorCode::kTruncated : ErrorCode::kInconsistent,
                      fmt::format("'{}' needs {} numbers, got {}", key, count, e->values.size()),
                      c.path, e->line);
  }
  for (const double v : e->values) {
    if (!std::isfinite(v)) {
      return make_error(ErrorCode::kOutOfRange, fmt::format("'{}' has a non-finite value", key),
                        c.path, e->line);
    }
  }
  return e->values;
}

template <int R, int C>
Result<Eigen::Matrix<double, R, C>> matrix(const Ctx& c, std::string_view key) {
  auto v = numbers(c, key, static_cast<std::size_t>(R * C));
  if (!v) {
    return v.error();
  }
  // KITTI stores matrices row-major.
  Eigen::Matrix<double, R, C> m;
  for (int r = 0; r < R; ++r) {
    for (int k = 0; k < C; ++k) {
      m(r, k) = (*v)[static_cast<std::size_t>(r) * C + static_cast<std::size_t>(k)];
    }
  }
  return m;
}

Error at(const Ctx& c, std::string_view key, ErrorCode code, const std::string& msg) {
  const CalibEntry* e = find(c, key);
  return make_error(code, fmt::format("'{}' {}", key, msg), c.path, e != nullptr ? e->line : 0);
}

Result<Eigen::Matrix3d> rotation(const Ctx& c, std::string_view key) {
  auto m = matrix<3, 3>(c, key);
  if (!m) {
    return m;
  }
  const double err = ((*m).transpose() * *m - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff();
  if (err > kRotationTolerance) {
    return at(c, key, ErrorCode::kOutOfRange,
              fmt::format("is not orthonormal (max |R^T R - I| = {:.2e})", err));
  }
  if (m->determinant() < 0.0) {
    return at(c, key, ErrorCode::kOutOfRange, "is a reflection (det < 0)");
  }
  return m;
}

Result<Eigen::Vector2i> image_size(const Ctx& c, std::string_view key) {
  auto v = numbers(c, key, 2);
  if (!v) {
    return v.error();
  }
  Eigen::Vector2i s;
  for (int i = 0; i < 2; ++i) {
    const double x = (*v)[static_cast<std::size_t>(i)];
    if (x < 1.0 || x > 100000.0 || x != std::floor(x)) {
      return at(c, key, ErrorCode::kOutOfRange, "must be two positive integers");
    }
    s[i] = static_cast<int>(x);
  }
  return s;
}

/// Upper-triangular pinhole block with positive focal lengths and [0 0 1] last row.
bool valid_pinhole(const Eigen::Matrix3d& k) {
  return k(0, 0) > 0.0 && k(1, 1) > 0.0 && k(1, 0) == 0.0 && k(2, 0) == 0.0 && k(2, 1) == 0.0 &&
         std::abs(k(2, 2) - 1.0) < 1e-9;
}

#define RS_TRY_ASSIGN(lhs, expr) \
  do {                           \
    auto _r = (expr);            \
    if (!_r) {                   \
      return _r.error();         \
    }                            \
    (lhs) = *_r;                 \
  } while (false)

Result<CameraCalib> camera(const Ctx& c, int index) {
  const auto key = [index](std::string_view name) { return fmt::format("{}_{:02d}", name, index); };
  CameraCalib cam;
  RS_TRY_ASSIGN(cam.size, image_size(c, key("S")));
  RS_TRY_ASSIGN(cam.K, (matrix<3, 3>(c, key("K"))));
  RS_TRY_ASSIGN(cam.D, (matrix<5, 1>(c, key("D"))));
  RS_TRY_ASSIGN(cam.R, rotation(c, key("R")));
  RS_TRY_ASSIGN(cam.T, (matrix<3, 1>(c, key("T"))));
  RS_TRY_ASSIGN(cam.rect_size, image_size(c, key("S_rect")));
  RS_TRY_ASSIGN(cam.R_rect, rotation(c, key("R_rect")));
  RS_TRY_ASSIGN(cam.P_rect, (matrix<3, 4>(c, key("P_rect"))));
  if (!valid_pinhole(cam.K)) {
    return at(c, key("K"), ErrorCode::kOutOfRange,
              "is not an upper-triangular intrinsic matrix with fx, fy > 0");
  }
  // P_rect = K' [I | t]: the last column is K' t, so P(2,3) = t_z can be non-zero.
  if (!valid_pinhole(cam.P_rect.leftCols<3>())) {
    return at(c, key("P_rect"), ErrorCode::kOutOfRange,
              "left 3x3 block is not an upper-triangular K' with fx, fy > 0");
  }
  return cam;
}

}  // namespace

Eigen::Isometry3d RigidCalib::transform() const {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = R;
  t.translation() = T;
  return t;
}

Result<CalibEntries> parse_calib_entries(std::string_view text, const std::string& path) {
  CalibEntries out;
  std::optional<Error> err;
  for_each_line(text, [&](std::string_view raw, std::size_t line_no) {
    const std::string_view line = trim(raw);
    if (line.empty()) {
      return true;
    }
    const std::size_t colon = line.find(':');
    if (colon == std::string_view::npos || colon == 0) {
      err = make_error(ErrorCode::kParse, "expected 'key: values'", path, line_no);
      return false;
    }
    std::string key(trim(line.substr(0, colon)));
    CalibEntry e;
    e.text = std::string(trim(line.substr(colon + 1)));
    e.line = line_no;
    for (const auto tok : split_ws(e.text)) {
      const auto v = parse_double(tok);
      if (!v) {
        e.values.clear();
        break;
      }
      e.values.push_back(*v);
    }
    if (!out.emplace(key, std::move(e)).second) {
      err = make_error(ErrorCode::kInconsistent, fmt::format("duplicate key '{}'", key), path,
                       line_no);
      return false;
    }
    return true;
  });
  if (err) {
    return *err;
  }
  if (out.empty()) {
    return make_error(ErrorCode::kTruncated, "no calibration entries", path);
  }
  return out;
}

Result<CamToCamCalib> parse_cam_to_cam(std::string_view text, const std::string& path) {
  auto entries = parse_calib_entries(text, path);
  if (!entries) {
    return entries.error();
  }
  const Ctx c{*entries, path};
  CamToCamCalib out;
  if (const CalibEntry* t = find(c, "calib_time")) {
    out.calib_time = t->text;
  }
  if (find(c, "corner_dist") != nullptr) {
    auto v = numbers(c, "corner_dist", 1);
    if (!v) {
      return v.error();
    }
    out.corner_dist = (*v)[0];
  }
  bool any = false;
  for (int i = 0; i < 4; ++i) {
    const std::string suffix = fmt::format("_{:02d}", i);
    bool present = false;
    for (const auto& [key, value] : *entries) {
      present = present || (key.size() > suffix.size() && key.ends_with(suffix));
    }
    if (!present) {
      continue;
    }
    auto cam = camera(c, i);
    if (!cam) {
      return cam.error();
    }
    out.cameras.at(static_cast<std::size_t>(i)) = *cam;
    any = true;
  }
  if (!any) {
    return make_error(ErrorCode::kMissing, "no camera (S_00 .. S_03) in calibration", path);
  }
  return out;
}

Result<RigidCalib> parse_rigid(std::string_view text, const std::string& path) {
  auto entries = parse_calib_entries(text, path);
  if (!entries) {
    return entries.error();
  }
  const Ctx c{*entries, path};
  RigidCalib out;
  if (const CalibEntry* t = find(c, "calib_time")) {
    out.calib_time = t->text;
  }
  RS_TRY_ASSIGN(out.R, rotation(c, "R"));
  RS_TRY_ASSIGN(out.T, (matrix<3, 1>(c, "T")));
  return out;
}

#undef RS_TRY_ASSIGN

Result<CamToCamCalib> read_cam_to_cam(const std::filesystem::path& path) {
  auto text = read_file(path, 1U << 20U);
  if (!text) {
    return text.error();
  }
  return parse_cam_to_cam(*text, path.string());
}

Result<RigidCalib> read_rigid(const std::filesystem::path& path) {
  auto text = read_file(path, 1U << 20U);
  if (!text) {
    return text.error();
  }
  return parse_rigid(*text, path.string());
}

Result<KittiCalibration> read_calibration(const std::filesystem::path& date_dir) {
  KittiCalibration out;
  auto cam = read_cam_to_cam(date_dir / "calib_cam_to_cam.txt");
  if (!cam) {
    return cam.error();
  }
  auto velo = read_rigid(date_dir / "calib_velo_to_cam.txt");
  if (!velo) {
    return velo.error();
  }
  auto imu = read_rigid(date_dir / "calib_imu_to_velo.txt");
  if (!imu) {
    return imu.error();
  }
  out.cam_to_cam = std::move(*cam);
  out.velo_to_cam = *velo;
  out.imu_to_velo = *imu;
  return out;
}

}  // namespace rs::io
