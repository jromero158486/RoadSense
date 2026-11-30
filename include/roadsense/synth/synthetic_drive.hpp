#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

#include "roadsense/core/result.hpp"

namespace rs::synth {

/// Parameters for a synthetic drive written in KITTI raw layout:
///   <root>/<date>/calib_{cam_to_cam,velo_to_cam,imu_to_velo}.txt
///   <root>/<date>/<date>_drive_<NNNN>_sync/     rectified images, .bin sweeps, matched OXTS
///   <root>/<date>/<date>_drive_<NNNN>_extract/  unrectified images, .txt sweeps, 100 Hz OXTS
///   <root>/<date>/<date>_drive_<NNNN>_truth/    ground truth (not part of KITTI)
struct SynthConfig {
  std::string date = "2030_01_01";
  int drive = 1;
  int num_sweeps = 4;
  int lidar_beams = 8;
  int lidar_azimuth_steps = 180;
  int image_downscale = 8;   // 1392x512 raw / 1242x375 rect divided by this
  bool all_cameras = false;  // image_00..03, otherwise image_00 (gray) + image_02 (colour)
  double speed_mps = 8.0;
  double yaw_rate_rps = 0.1;
  double timestamp_jitter_s = 0.0005;
  double accel_noise_mps2 = 0.05;
  double lidar_range_noise_m = 0.01;
  int drop_image_02_frame = -1;  // extract frame index removed from image_02, -1 = none
  std::uint64_t seed = 42;
};

[[nodiscard]] SynthConfig tiny_preset();  // committed test fixture (~0.5 MB)
[[nodiscard]] SynthConfig demo_preset();  // longer, denser drive for the player (not committed)

struct SynthSummary {
  std::filesystem::path date_dir;
  std::filesystem::path sync_dir;
  std::filesystem::path extract_dir;
  std::filesystem::path truth_dir;
  int sync_frames = 0;
  int extract_sweeps = 0;
  int extract_camera_frames = 0;  // image_00
  int extract_oxts = 0;
};

[[nodiscard]] std::string drive_name(const SynthConfig& cfg);  // "<date>_drive_<NNNN>"

[[nodiscard]] Result<SynthSummary> write_synthetic_drive(const std::filesystem::path& root,
                                                         const SynthConfig& cfg);

}  // namespace rs::synth
