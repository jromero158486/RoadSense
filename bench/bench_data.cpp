#include "bench_data.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <numbers>
#include <stdexcept>
#include <vector>

#include <fmt/format.h>

#include "roadsense/io/drive.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/oxts.hpp"

namespace rs::bench {
namespace {

template <typename T>
T value_or_throw(Result<T> r) {
  if (!r) {
    throw std::runtime_error(r.error().describe());
  }
  return std::move(*r);
}

BenchData load_kitti(const std::filesystem::path& root) {
  BenchData d;
  d.source = "KITTI 2011_09_26_drive_0001";
  const auto date = root / "2011_09_26";
  const io::Drive ext = value_or_throw(io::open_drive(date / "2011_09_26_drive_0001_extract"));
  const io::Drive sync = value_or_throw(io::open_drive(date / "2011_09_26_drive_0001_sync"));
  const geo::Rig rig =
      value_or_throw(geo::Rig::from_calibration(value_or_throw(io::read_calibration(date))));
  const io::SensorStream* velo = ext.find("velodyne_points");
  constexpr std::size_t kSweep = 10;
  constexpr std::size_t kNext = 15;
  d.sweep_txt = velo->file(kSweep);
  d.sweep_bin = sync.find("velodyne_points")->file(kSweep);
  d.cloud = value_or_throw(io::read_velodyne_txt(d.sweep_txt));
  d.next_cloud = value_or_throw(io::read_velodyne_txt(velo->file(kNext)));
  const auto oxts = value_or_throw(io::read_oxts_sensor(ext.dir / "oxts"));
  d.traj = value_or_throw(pre::trajectory_from_oxts(oxts));
  d.velo_from_imu = rig.velo_from_imu();
  d.timing = {velo->sweep_start[kSweep], velo->sweep_end[kSweep]};
  d.ref = velo->stamps[kSweep];
  const auto w0 = value_or_throw(geo::world_from_velo(d.traj, d.velo_from_imu, d.ref));
  const auto w1 =
      value_or_throw(geo::world_from_velo(d.traj, d.velo_from_imu, velo->stamps[kNext]));
  d.cloud_from_next = w0.inverse() * w1;
  d.velo_to_image = value_or_throw(rig.velo_to_image(2));
  d.cam = rig.camera(2);
  d.raw_image = value_or_throw(io::read_image(ext.find("image_02")->file(kSweep)));
  return d;
}

/// HDL-64E-like ray pattern inside a 80 m x 30 m box with a flat road 1.73 m below the sensor.
io::PointCloud procedural_sweep(double jitter) {
  io::PointCloud cloud;
  constexpr int kRings = 64;
  constexpr int kSteps = 2000;
  cloud.reserve(static_cast<std::size_t>(kRings) * static_cast<std::size_t>(kSteps));
  for (int r = 0; r < kRings; ++r) {
    const double elev = (-24.8 + 26.8 * r / (kRings - 1)) * std::numbers::pi / 180.0;
    for (int j = 0; j < kSteps; ++j) {
      const double az = std::numbers::pi - 2.0 * std::numbers::pi * (j + 0.5) / kSteps;
      const Eigen::Vector3d dir(std::cos(elev) * std::cos(az), std::cos(elev) * std::sin(az),
                                std::sin(elev));
      double t = 80.0;
      if (dir.z() < 0.0) {
        t = std::min(t, 1.73 / -dir.z());
      }
      if (std::abs(dir.x()) > 1e-9) {
        t = std::min(t, 40.0 / std::abs(dir.x()));
      }
      if (std::abs(dir.y()) > 1e-9) {
        t = std::min(t, 15.0 / std::abs(dir.y()));
      }
      const Eigen::Vector3d p = (t + jitter * std::sin(13.0 * j + 7.0 * r)) * dir;
      cloud.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()),
                       static_cast<float>(p.z()), static_cast<float>((r * 7 + j) % 100) / 100.0F});
    }
  }
  return cloud;
}

BenchData make_synthetic() {
  BenchData d;
  d.source = "synthetic (set KITTI_RAW_DIR for real data)";
  d.cloud = procedural_sweep(0.0);
  d.next_cloud = procedural_sweep(0.02);
  const auto dir = std::filesystem::temp_directory_path() / "roadsense_bench";
  std::filesystem::create_directories(dir);
  d.sweep_txt = dir / "sweep.txt";
  d.sweep_bin = dir / "sweep.bin";
  {
    std::ofstream out(d.sweep_txt);
    for (const auto& p : d.cloud) {
      out << fmt::format("{:.3f} {:.3f} {:.3f} {:.2f}\n", p.x, p.y, p.z, p.intensity);
    }
  }
  if (Status st = io::write_velodyne_bin(d.sweep_bin, d.cloud); !st) {
    throw std::runtime_error(st.error().describe());
  }
  d.cloud = value_or_throw(io::read_velodyne_txt(d.sweep_txt));  // same rounding as the file
  // 10 m/s along x with a gentle 0.2 rad/s turn, 100 Hz, 1 s.
  std::vector<pre::Pose> poses;
  for (int i = 0; i <= 100; ++i) {
    const double t = 0.01 * i;
    pre::Pose p;
    p.t = Timestamp{static_cast<std::int64_t>(i) * 10'000'000};
    p.position = {10.0 * t, 0.5 * 0.2 * 10.0 * t * t, 0.0};
    p.world_from_imu = Eigen::Quaterniond(Eigen::AngleAxisd(0.2 * t, Eigen::Vector3d::UnitZ()));
    p.velocity = {10.0, 2.0 * t, 0.0};
    poses.push_back(p);
  }
  d.traj = pre::Trajectory({48.2, 16.37, 180.0}, std::move(poses));
  d.timing = {Timestamp{300'000'000}, Timestamp{400'000'000}};
  d.ref = Timestamp{350'000'000};
  // KITTI-like camera 2 (values of the 2011_09_26 calibration, rounded).
  io::CameraCalib& c = d.cam;
  c.size = {1392, 512};
  c.K << 959.8, 0.0, 696.0, 0.0, 956.9, 224.2, 0.0, 0.0, 1.0;
  c.D << -0.369, 0.197, 0.00135, 0.000568, -0.0681;
  c.R.setIdentity();
  c.T.setZero();
  c.rect_size = {1242, 375};
  c.R_rect.setIdentity();
  c.P_rect << 721.5, 0.0, 609.6, 44.86, 0.0, 721.5, 172.9, 0.216, 0.0, 0.0, 1.0, 0.00274;
  Eigen::Matrix4d cam_from_velo = Eigen::Matrix4d::Zero();
  cam_from_velo(0, 1) = -1.0;  // x_cam = -y_velo
  cam_from_velo(1, 2) = -1.0;  // y_cam = -z_velo
  cam_from_velo(2, 0) = 1.0;   // z_cam = x_velo
  cam_from_velo(3, 3) = 1.0;
  d.velo_to_image = c.P_rect * cam_from_velo;
  d.raw_image.create(c.size.y(), c.size.x(), CV_8UC3);
  for (int v = 0; v < d.raw_image.rows; ++v) {
    for (int u = 0; u < d.raw_image.cols; ++u) {
      const auto g = static_cast<unsigned char>((u * 7 + v * 13 + (u * v) % 31) & 0xFF);
      d.raw_image.at<cv::Vec3b>(v, u) = {g, static_cast<unsigned char>(255 - g), g};
    }
  }
  return d;
}

}  // namespace

const BenchData& data() {
  static const BenchData d = [] {
    BenchData out;
    if (const char* root = std::getenv("KITTI_RAW_DIR"); root != nullptr && *root != '\0') {
      out = load_kitti(root);
    } else {
      out = make_synthetic();
    }
    out.sweep_txt_bytes = std::filesystem::file_size(out.sweep_txt);
    return out;
  }();
  return d;
}

}  // namespace rs::bench
