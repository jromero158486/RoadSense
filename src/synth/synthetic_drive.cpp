#include "roadsense/synth/synthetic_drive.hpp"

#include <array>
#include <bit>
#include <charconv>
#include <cmath>
#include <fstream>
#include <numbers>
#include <vector>

#include <fmt/format.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "roadsense/core/time.hpp"
#include "roadsense/synth/world.hpp"

namespace rs::synth {
namespace {

namespace fs = std::filesystem;
using Eigen::Isometry3d;
using Eigen::Vector3d;

static_assert(std::endian::native == std::endian::little,
              "velodyne .bin files are written as little-endian float32");

constexpr double kPi = std::numbers::pi;
constexpr double kSweepPeriod = 0.1032;
constexpr double kOxtsPeriod = 0.01;
constexpr double kFirstSweepStart = 0.05;
constexpr std::array<double, 4> kCameraTriggerDelay = {0.0166, 0.0166, 0.0105, 0.0105};
constexpr double kLidarMinRange = 1.0;
constexpr double kLidarMaxRange = 80.0;
constexpr double kElevationTopDeg = 2.0;
constexpr double kElevationBottomDeg = -24.8;

/// SplitMix64 keeps fixtures reproducible across platforms.
class Rng {
 public:
  explicit Rng(std::uint64_t seed) : state_(seed) {}
  std::uint64_t next() {
    state_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31U);
  }
  /// Uniform in [-1, 1).
  double symmetric() { return static_cast<double>(next() >> 11U) * 0x1.0p-52 - 1.0; }

 private:
  std::uint64_t state_;
};

struct LidarPoint {
  float x;
  float y;
  float z;
  float intensity;
};

struct Sweep {
  double start = 0.0;
  double end = 0.0;
  double mid = 0.0;
  std::vector<LidarPoint> points;
};

Status write_text(const fs::path& path, const std::string& content) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    return make_error(ErrorCode::kIo, "cannot open for writing", path.string());
  }
  out.write(content.data(), static_cast<std::streamsize>(content.size()));
  if (!out) {
    return make_error(ErrorCode::kIo, "write failed", path.string());
  }
  return {};
}

Status write_points_bin(const fs::path& path, const std::vector<LidarPoint>& pts) {
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    return make_error(ErrorCode::kIo, "cannot open for writing", path.string());
  }
  for (const LidarPoint& p : pts) {
    const std::array<float, 4> v = {p.x, p.y, p.z, p.intensity};
    out.write(reinterpret_cast<const char*>(v.data()),  // NOLINT
              static_cast<std::streamsize>(sizeof(v)));
  }
  if (!out) {
    return make_error(ErrorCode::kIo, "write failed", path.string());
  }
  return {};
}

Status write_png(const fs::path& path, const cv::Mat& img) {
  if (!cv::imwrite(path.string(), img, {cv::IMWRITE_PNG_COMPRESSION, 9})) {
    return make_error(ErrorCode::kIo, "cv::imwrite failed", path.string());
  }
  return {};
}

std::string frame_name(int index, const char* ext) { return fmt::format("{:010d}.{}", index, ext); }

template <typename Derived>
std::string fmt_mat(const Eigen::MatrixBase<Derived>& m) {
  std::string out;
  for (Eigen::Index r = 0; r < m.rows(); ++r) {
    for (Eigen::Index c = 0; c < m.cols(); ++c) {
      if (!out.empty()) {
        out += ' ';
      }
      out += fmt::format("{:.6e}", static_cast<double>(m(r, c)));
    }
  }
  return out;
}

std::string calib_cam_to_cam(const SynthCalibration& calib) {
  std::string s = "calib_time: 01-Jan-2030 00:00:00\ncorner_dist: 9.950000e-02\n";
  for (std::size_t i = 0; i < 4; ++i) {
    const SynthCamera& c = calib.cameras[i];
    const Eigen::Vector2d size(c.width, c.height);
    const Eigen::Vector2d rect_size(c.rect_width, c.rect_height);
    const Eigen::Matrix<double, 1, 5> d(c.D[0], c.D[1], c.D[2], c.D[3], c.D[4]);
    s += fmt::format("S_0{0}: {1}\nK_0{0}: {2}\nD_0{0}: {3}\nR_0{0}: {4}\nT_0{0}: {5}\n", i,
                     fmt_mat(size.transpose()), fmt_mat(c.K), fmt_mat(d), fmt_mat(c.R),
                     fmt_mat(c.T.transpose()));
    s += fmt::format("S_rect_0{0}: {1}\nR_rect_0{0}: {2}\nP_rect_0{0}: {3}\n", i,
                     fmt_mat(rect_size.transpose()), fmt_mat(c.R_rect), fmt_mat(c.P_rect));
  }
  return s;
}

std::string calib_rigid(const Isometry3d& T, bool with_deltas) {
  std::string s = fmt::format("calib_time: 01-Jan-2030 00:00:00\nR: {}\nT: {}\n",
                              fmt_mat(T.linear()), fmt_mat(T.translation().transpose()));
  if (with_deltas) {
    s += "delta_f: 0.000000e+00 0.000000e+00\ndelta_c: 0.000000e+00 0.000000e+00\n";
  }
  return s;
}

int checker_parity(const Vector3d& p, double size) {
  const auto cx = static_cast<long long>(std::floor(p.x() / size));
  const auto cy = static_cast<long long>(std::floor(p.y() / size));
  return static_cast<int>(((cx + cy) % 2 + 2) % 2);
}

cv::Vec3b shade(const Hit& hit, const World& world) {
  static constexpr std::array<std::array<unsigned char, 3>, 6> kPalette = {{{40, 40, 220},
                                                                            {40, 180, 40},
                                                                            {220, 120, 30},
                                                                            {30, 200, 230},
                                                                            {200, 60, 200},
                                                                            {200, 200, 40}}};
  switch (hit.surface) {
    case Surface::kGround: {
      const unsigned char g = checker_parity(hit.point, world.checker_m) == 0 ? 92 : 150;
      return {g, g, g};
    }
    case Surface::kPole: {
      const auto& c = kPalette[static_cast<std::size_t>(hit.pole_id) % kPalette.size()];
      return {c[0], c[1], c[2]};
    }
    case Surface::kNone:
      break;
  }
  return {235, 206, 135};
}

/// Ray-cast image. `D == nullptr` renders an ideal pinhole (rectified) view.
cv::Mat render(const World& world, const Isometry3d& world_from_cam, const Eigen::Matrix3d& K,
               const std::array<double, 5>* D, int width, int height, bool color) {
  cv::Mat img(height, width, color ? CV_8UC3 : CV_8UC1);
  const Eigen::Matrix3d K_inv = K.inverse();
  const Eigen::Matrix3d R = world_from_cam.linear();
  const Vector3d origin = world_from_cam.translation();
  for (int v = 0; v < height; ++v) {
    for (int u = 0; u < width; ++u) {
      const Vector3d pn = K_inv * Vector3d(u, v, 1.0);
      Eigen::Vector2d xy(pn.x() / pn.z(), pn.y() / pn.z());
      if (D != nullptr) {
        xy = undistort_normalized(xy, *D);
      }
      const Vector3d dir = R * Vector3d(xy.x(), xy.y(), 1.0).normalized();
      const cv::Vec3b bgr = shade(world.raycast(origin, dir, 300.0), world);
      if (color) {
        img.at<cv::Vec3b>(v, u) = bgr;
      } else {
        const double y = 0.114 * bgr[0] + 0.587 * bgr[1] + 0.299 * bgr[2];
        img.at<unsigned char>(v, u) = static_cast<unsigned char>(std::lround(y));
      }
    }
  }
  return img;
}

std::vector<LidarPoint> scan(const World& world, const VehicleMotion& motion,
                             const SynthCalibration& calib, double start, double period,
                             const SynthConfig& cfg, Rng& rng) {
  std::vector<LidarPoint> pts;
  const Isometry3d imu_from_velo = calib.velo_from_imu.inverse();
  const double elev_step =
      (kElevationTopDeg - kElevationBottomDeg) / static_cast<double>(cfg.lidar_beams - 1);
  for (int j = 0; j < cfg.lidar_azimuth_steps; ++j) {
    // Sweep starts facing backwards and rotates clockwise (seen from above): back, left,
    // front at mid-sweep, right. Each column is captured at its own instant (no deskew).
    const double frac = (j + 0.5) / static_cast<double>(cfg.lidar_azimuth_steps);
    const double t = start + frac * period;
    const double azimuth = kPi - frac * 2.0 * kPi;
    const Isometry3d world_from_velo = motion.world_from_imu(t) * imu_from_velo;
    for (int b = 0; b < cfg.lidar_beams; ++b) {
      const double elev = (kElevationTopDeg - b * elev_step) * kPi / 180.0;
      const Vector3d dir_v(std::cos(elev) * std::cos(azimuth), std::cos(elev) * std::sin(azimuth),
                           std::sin(elev));
      const Hit hit = world.raycast(world_from_velo.translation(), world_from_velo.linear() * dir_v,
                                    kLidarMaxRange);
      if (hit.surface == Surface::kNone || hit.range < kLidarMinRange) {
        continue;
      }
      const double r = hit.range + cfg.lidar_range_noise_m * rng.symmetric();
      const Vector3d p = dir_v * r;
      const double intensity = hit.surface == Surface::kGround
                                   ? (checker_parity(hit.point, world.checker_m) == 0 ? 0.2 : 0.35)
                                   : 0.6 + 0.05 * (hit.pole_id % 5);
      pts.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()),
                     static_cast<float>(p.z()), static_cast<float>(intensity)});
    }
  }
  return pts;
}

Result<CivilTime> parse_date(const std::string& date) {
  // "YYYY_MM_DD"
  CivilTime c;
  c.hour = 12;
  auto field = [&](std::size_t pos, std::size_t len, int& out) {
    const char* first = date.data() + pos;
    const auto [ptr, ec] = std::from_chars(first, first + len, out);
    return ec == std::errc() && ptr == first + len;
  };
  if (date.size() != 10 || date[4] != '_' || date[7] != '_' || !field(0, 4, c.year) ||
      !field(5, 2, c.month) || !field(8, 2, c.day) || c.month < 1 || c.month > 12 || c.day < 1 ||
      c.day > 31) {
    return make_error(ErrorCode::kInvalidArgument, "date must be YYYY_MM_DD, got '" + date + "'");
  }
  return c;
}

Status validate(const SynthConfig& cfg) {
  if (cfg.num_sweeps < 1 || cfg.lidar_beams < 2 || cfg.lidar_azimuth_steps < 8 ||
      cfg.image_downscale < 1 || cfg.image_downscale > 16 || cfg.drive < 0 || cfg.drive > 9999 ||
      cfg.speed_mps <= 0.0 || cfg.drop_image_02_frame > cfg.num_sweeps + 1) {
    return make_error(ErrorCode::kInvalidArgument, "synthetic drive config out of range");
  }
  return {};
}

std::string oxts_line(const GeodeticOrigin& origin, const VehicleMotion& motion, double t,
                      const SynthConfig& cfg, Rng& rng) {
  const Vector3d lla = geodetic_from_enu(origin, motion.position_enu(t));
  const double yaw = std::remainder(motion.yaw(t), 2.0 * kPi);
  const double v = motion.speed_mps;
  const double w = motion.yaw_rate_rps;
  const double n = cfg.accel_noise_mps2;
  const double ax = n * rng.symmetric();
  const double ay = v * w + n * rng.symmetric();
  const double az = 9.81 + n * rng.symmetric();
  const double wz = w + 0.001 * rng.symmetric();
  const std::array<double, 25> f = {lla.x(),
                                    lla.y(),
                                    lla.z(),
                                    0.0,
                                    0.0,
                                    yaw,
                                    v * std::sin(yaw),
                                    v * std::cos(yaw),
                                    v,
                                    0.0,
                                    0.0,
                                    ax,
                                    ay,
                                    az,
                                    ax,
                                    ay,
                                    az,
                                    0.0,
                                    0.0,
                                    wz,
                                    0.0,
                                    0.0,
                                    wz,
                                    0.35,
                                    0.04};
  std::string s;
  for (const double x : f) {
    s += fmt::format("{:.14g} ", x);
  }
  s += "4 10 6 6 6";
  return s;
}

constexpr const char* kDataFormat =
    "lat lon alt roll pitch yaw vn ve vf vl vu ax ay az af al au wx wy wz wf wl wu "
    "pos_accuracy vel_accuracy navstat numsats posmode velmode orimode\n"
    "(synthetic RoadSense fixture; field semantics follow the KITTI raw OXTS format)\n";

}  // namespace

SynthConfig tiny_preset() { return SynthConfig{}; }

SynthConfig demo_preset() {
  SynthConfig cfg;
  cfg.num_sweeps = 100;
  cfg.lidar_beams = 32;
  cfg.lidar_azimuth_steps = 720;
  cfg.image_downscale = 2;
  return cfg;
}

std::string drive_name(const SynthConfig& cfg) {
  return fmt::format("{}_drive_{:04d}", cfg.date, cfg.drive);
}

Result<SynthSummary> write_synthetic_drive(const fs::path& root, const SynthConfig& cfg) {
  if (Status st = validate(cfg); !st) {
    return st.error();
  }
  Result<CivilTime> civil = parse_date(cfg.date);
  if (!civil) {
    return civil.error();
  }
  const Timestamp t_ref = from_civil(*civil);
  auto stamp = [&](double t) { return format_kitti_timestamp(add_ns(t_ref, seconds_to_ns(t))); };

  Rng rng(cfg.seed);
  VehicleMotion motion;
  motion.speed_mps = cfg.speed_mps;
  motion.yaw_rate_rps = cfg.yaw_rate_rps;
  const GeodeticOrigin origin;
  const SynthCalibration calib = SynthCalibration::make(cfg.image_downscale);

  const auto num_sweeps = static_cast<std::size_t>(cfg.num_sweeps);
  std::vector<double> boundaries(num_sweeps + 1);
  for (std::size_t k = 0; k <= num_sweeps; ++k) {
    boundaries[k] = kFirstSweepStart + static_cast<double>(k) * kSweepPeriod +
                    cfg.timestamp_jitter_s * rng.symmetric();
  }
  const std::vector<int> cams =
      cfg.all_cameras ? std::vector<int>{0, 1, 2, 3} : std::vector<int>{0, 2};
  const std::size_t num_cam_frames = num_sweeps + 2;  // one extra before and after the sweeps
  std::array<std::vector<double>, 4> trigger;
  for (const int c : cams) {
    auto& tr = trigger.at(static_cast<std::size_t>(c));
    tr.resize(num_cam_frames);
    for (std::size_t n = 0; n < num_cam_frames; ++n) {
      const double mid = (n >= 1 && n <= num_sweeps)
                             ? 0.5 * (boundaries[n - 1] + boundaries[n])
                             : kFirstSweepStart + (static_cast<double>(n) - 0.5) * kSweepPeriod;
      tr[n] = mid + kCameraTriggerDelay.at(static_cast<std::size_t>(c)) +
              0.5 * cfg.timestamp_jitter_s * rng.symmetric();
    }
  }
  double t_end = 0.0;
  for (const int c : cams) {
    t_end = std::max(t_end, trigger.at(static_cast<std::size_t>(c)).back());
  }
  t_end += 0.03;
  std::vector<double> oxts_t;
  for (int i = 0;; ++i) {
    const double t = 0.003 + i * kOxtsPeriod + 0.2 * cfg.timestamp_jitter_s * rng.symmetric();
    if (t > t_end) {
      break;
    }
    oxts_t.push_back(t);
  }
  const World world = World::along_path(motion, -20.0, cfg.speed_mps * t_end + 60.0, 5.0);

  SynthSummary summary;
  summary.date_dir = root / cfg.date;
  const std::string drive = drive_name(cfg);
  summary.sync_dir = summary.date_dir / (drive + "_sync");
  summary.extract_dir = summary.date_dir / (drive + "_extract");
  summary.truth_dir = summary.date_dir / (drive + "_truth");

  std::error_code ec;
  for (const fs::path& base : {summary.sync_dir, summary.extract_dir}) {
    for (const int c : cams) {
      fs::create_directories(base / fmt::format("image_0{}", c) / "data", ec);
    }
    fs::create_directories(base / "velodyne_points" / "data", ec);
    fs::create_directories(base / "oxts" / "data", ec);
  }
  fs::create_directories(summary.truth_dir, ec);
  if (ec) {
    return make_error(ErrorCode::kIo, "cannot create directories: " + ec.message(),
                      summary.date_dir.string());
  }

  std::vector<Status> statuses;
  auto put = [&](Status st) { statuses.push_back(std::move(st)); };

  put(write_text(summary.date_dir / "calib_cam_to_cam.txt", calib_cam_to_cam(calib)));
  put(write_text(summary.date_dir / "calib_velo_to_cam.txt",
                 calib_rigid(calib.cam0_from_velo, true)));
  put(write_text(summary.date_dir / "calib_imu_to_velo.txt",
                 calib_rigid(calib.velo_from_imu, false)));

  const Isometry3d velo_from_cam0 = calib.cam0_from_velo.inverse();
  const Isometry3d imu_from_velo = calib.velo_from_imu.inverse();
  auto world_from_cam0 = [&](double t) {
    return motion.world_from_imu(t) * imu_from_velo * velo_from_cam0;
  };

  // Extract: unrectified images, ASCII sweeps, 100 Hz OXTS.
  std::array<std::vector<int>, 4> extract_index;
  std::string truth_triggers = "camera,extract_index,t_ns\n";
  for (const int c : cams) {
    const auto ci = static_cast<std::size_t>(c);
    const SynthCamera& cam = calib.cameras.at(ci);
    const fs::path dir = summary.extract_dir / fmt::format("image_0{}", c);
    std::string ts;
    int next = 0;
    extract_index.at(ci).assign(num_cam_frames, -1);
    for (std::size_t n = 0; n < num_cam_frames; ++n) {
      if (c == 2 && cfg.drop_image_02_frame == static_cast<int>(n)) {
        continue;
      }
      const double t = trigger.at(ci)[n];
      const cv::Mat img = render(world, world_from_cam0(t) * calib.cam0_from_raw(c), cam.K, &cam.D,
                                 cam.width, cam.height, c >= 2);
      put(write_png(dir / "data" / frame_name(next, "png"), img));
      ts += stamp(t) + "\n";
      truth_triggers += fmt::format("{},{},{}\n", c, next, add_ns(t_ref, seconds_to_ns(t)).ns);
      extract_index.at(ci)[n] = next++;
    }
    put(write_text(dir / "timestamps.txt", ts));
  }

  std::vector<Sweep> sweeps(num_sweeps);
  {
    const fs::path dir = summary.extract_dir / "velodyne_points";
    std::string ts;
    std::string ts_start;
    std::string ts_end;
    for (std::size_t k = 0; k < num_sweeps; ++k) {
      Sweep& sw = sweeps[k];
      sw.start = boundaries[k];
      sw.end = boundaries[k + 1];
      sw.mid = 0.5 * (sw.start + sw.end);
      sw.points = scan(world, motion, calib, sw.start, sw.end - sw.start, cfg, rng);
      std::string txt;
      txt.reserve(sw.points.size() * 32);
      for (const LidarPoint& p : sw.points) {
        txt += fmt::format("{:.3f} {:.3f} {:.3f} {:.2f}\n", p.x, p.y, p.z, p.intensity);
      }
      put(write_text(dir / "data" / frame_name(static_cast<int>(k), "txt"), txt));
      ts += stamp(sw.mid) + "\n";
      ts_start += stamp(sw.start) + "\n";
      ts_end += stamp(sw.end) + "\n";
    }
    put(write_text(dir / "timestamps.txt", ts));
    put(write_text(dir / "timestamps_start.txt", ts_start));
    put(write_text(dir / "timestamps_end.txt", ts_end));
  }

  std::vector<std::string> oxts_lines;
  std::string truth_oxts = "oxts_index,t_ns,east_m,north_m,up_m,yaw_rad,speed_mps\n";
  {
    const fs::path dir = summary.extract_dir / "oxts";
    std::string ts;
    for (std::size_t i = 0; i < oxts_t.size(); ++i) {
      const double t = oxts_t[i];
      oxts_lines.push_back(oxts_line(origin, motion, t, cfg, rng));
      put(write_text(dir / "data" / frame_name(static_cast<int>(i), "txt"), oxts_lines.back()));
      ts += stamp(t) + "\n";
      const Vector3d p = motion.position_enu(t);
      truth_oxts += fmt::format("{},{},{:.9f},{:.9f},{:.9f},{:.12f},{:.6f}\n", i,
                                add_ns(t_ref, seconds_to_ns(t)).ns, p.x(), p.y(), p.z(),
                                motion.yaw(t), motion.speed_mps);
    }
    put(write_text(dir / "timestamps.txt", ts));
    put(write_text(dir / "dataformat.txt", kDataFormat));
  }

  // Sync: one frame per sweep captured by every camera; rectified images, .bin sweeps.
  std::string truth_frames = "sync_index,velodyne_index";
  for (const int c : cams) {
    truth_frames += fmt::format(",image_0{}_index", c);
  }
  truth_frames += ",oxts_index\n";
  {
    std::array<std::string, 4> cam_ts;
    std::string velo_ts;
    std::string velo_start;
    std::string velo_end;
    std::string oxts_ts;
    int s = 0;
    for (std::size_t k = 0; k < num_sweeps; ++k) {
      const std::size_t n = k + 1;
      bool complete = true;
      for (const int c : cams) {
        complete = complete && extract_index.at(static_cast<std::size_t>(c))[n] >= 0;
      }
      if (!complete) {
        continue;
      }
      for (const int c : cams) {
        const auto ci = static_cast<std::size_t>(c);
        const SynthCamera& cam = calib.cameras.at(ci);
        const double t = trigger.at(ci)[n];
        const cv::Mat img =
            render(world, world_from_cam0(t) * calib.cam0_from_rect(c), cam.P_rect.leftCols<3>(),
                   nullptr, cam.rect_width, cam.rect_height, c >= 2);
        put(write_png(
            summary.sync_dir / fmt::format("image_0{}", c) / "data" / frame_name(s, "png"), img));
        cam_ts.at(ci) += stamp(t) + "\n";
      }
      const Sweep& sw = sweeps[k];
      put(write_points_bin(summary.sync_dir / "velodyne_points" / "data" / frame_name(s, "bin"),
                           sw.points));
      velo_ts += stamp(sw.mid) + "\n";
      velo_start += stamp(sw.start) + "\n";
      velo_end += stamp(sw.end) + "\n";

      // Matched OXTS packet: the one nearest to the image_00 trigger (as observed in KITTI).
      const double t_cam0 = trigger[0][n];
      std::size_t best = 0;
      for (std::size_t i = 1; i < oxts_t.size(); ++i) {
        if (std::abs(oxts_t[i] - t_cam0) < std::abs(oxts_t[best] - t_cam0)) {
          best = i;
        }
      }
      put(write_text(summary.sync_dir / "oxts" / "data" / frame_name(s, "txt"), oxts_lines[best]));
      oxts_ts += stamp(oxts_t[best]) + "\n";

      truth_frames += fmt::format("{},{}", s, k);
      for (const int c : cams) {
        truth_frames += fmt::format(",{}", extract_index.at(static_cast<std::size_t>(c))[n]);
      }
      truth_frames += fmt::format(",{}\n", best);
      ++s;
    }
    for (const int c : cams) {
      put(write_text(summary.sync_dir / fmt::format("image_0{}", c) / "timestamps.txt",
                     cam_ts.at(static_cast<std::size_t>(c))));
    }
    put(write_text(summary.sync_dir / "velodyne_points" / "timestamps.txt", velo_ts));
    put(write_text(summary.sync_dir / "velodyne_points" / "timestamps_start.txt", velo_start));
    put(write_text(summary.sync_dir / "velodyne_points" / "timestamps_end.txt", velo_end));
    put(write_text(summary.sync_dir / "oxts" / "timestamps.txt", oxts_ts));
    put(write_text(summary.sync_dir / "oxts" / "dataformat.txt", kDataFormat));
    summary.sync_frames = s;
  }

  // Ground truth (not a KITTI file).
  std::string truth_sweeps = "velodyne_index,start_ns,end_ns,mid_ns,num_points\n";
  for (std::size_t k = 0; k < num_sweeps; ++k) {
    truth_sweeps +=
        fmt::format("{},{},{},{},{}\n", k, add_ns(t_ref, seconds_to_ns(sweeps[k].start)).ns,
                    add_ns(t_ref, seconds_to_ns(sweeps[k].end)).ns,
                    add_ns(t_ref, seconds_to_ns(sweeps[k].mid)).ns, sweeps[k].points.size());
  }
  std::string truth_landmarks = "id,east_m,north_m,radius_m,height_m\n";
  for (const Pole& p : world.poles) {
    truth_landmarks += fmt::format("{},{:.6f},{:.6f},{:.3f},{:.3f}\n", p.id, p.center_en.x(),
                                   p.center_en.y(), p.radius_m, p.height_m);
  }
  put(write_text(summary.truth_dir / "frames.csv", truth_frames));
  put(write_text(summary.truth_dir / "camera_triggers.csv", truth_triggers));
  put(write_text(summary.truth_dir / "sweeps.csv", truth_sweeps));
  put(write_text(summary.truth_dir / "oxts_truth.csv", truth_oxts));
  put(write_text(summary.truth_dir / "landmarks.csv", truth_landmarks));
  put(write_text(
      summary.truth_dir / "motion.txt",
      fmt::format("t_ref_ns {}\nspeed_mps {:.9f}\nyaw_rate_rps {:.9f}\nyaw0_rad {:.9f}\n"
                  "imu_height_m {:.9f}\nlat0_deg {:.9f}\nlon0_deg {:.9f}\nalt0_m {:.6f}\n",
                  t_ref.ns, motion.speed_mps, motion.yaw_rate_rps, motion.yaw0_rad,
                  motion.imu_height_m, origin.lat_deg, origin.lon_deg, origin.alt_m)));

  for (const Status& st : statuses) {
    if (!st) {
      return st.error();
    }
  }
  summary.extract_sweeps = cfg.num_sweeps;
  summary.extract_camera_frames = static_cast<int>(num_cam_frames);
  summary.extract_oxts = static_cast<int>(oxts_t.size());
  return summary;
}

}  // namespace rs::synth
