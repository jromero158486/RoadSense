#pragma once

#include <filesystem>
#include <string>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "roadsense/core/time.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::bench {

/// Inputs shared by all benchmarks. With KITTI_RAW_DIR set: 2011_09_26_drive_0001 (extract sweep
/// 10 and 15, sync sweep 10, raw image_02 frame 10, OXTS trajectory). Otherwise a procedural
/// HDL-64E-like sweep (64 x 2000 rays), a straight 10 m/s trajectory and a KITTI-sized camera.
struct BenchData {
  std::string source;
  std::filesystem::path sweep_txt;
  std::filesystem::path sweep_bin;
  std::uintmax_t sweep_txt_bytes = 0;
  io::PointCloud cloud;       // sweep_txt parsed
  io::PointCloud next_cloud;  // a later sweep, for scan-to-scan matching
  Eigen::Isometry3d cloud_from_next = Eigen::Isometry3d::Identity();
  pre::Trajectory traj;
  geo::SweepTiming timing;
  Timestamp ref;
  Eigen::Isometry3d velo_from_imu = Eigen::Isometry3d::Identity();
  geo::Matrix34d velo_to_image = geo::Matrix34d::Zero();
  io::CameraCalib cam;  // camera 2
  cv::Mat raw_image;    // camera 2, unrectified
};

[[nodiscard]] const BenchData& data();

}  // namespace rs::bench
