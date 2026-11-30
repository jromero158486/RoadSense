#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/projection.hpp"
#include "roadsense/geometry/rectify.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/sync.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::player {

/// Preprocessing stages of the player. Each one can be switched off to see what it contributes.
struct Stages {
  bool sync = true;     // nearest-timestamp association (off: pair the n-th file of every stream)
  bool rectify = true;  // undistort + rectify the image (off: raw image, distortion on the points)
  bool crop = true;     // range / height / ego-vehicle crop
  bool deskew = true;   // LiDAR motion compensation to the camera exposure time
  bool voxel = false;   // voxel-grid downsampling
  bool filter = true;   // GNSS outlier repair + zero-phase IMU low-pass
  float voxel_m = 0.2F;

  friend bool operator==(const Stages&, const Stages&) = default;
};

struct StageTiming {
  std::string name;
  double ms = 0.0;
};

/// Sensor data associated with one reference frame (an image_00 trigger of the extract drive).
struct FrameInputs {
  std::size_t frame = 0;
  bool synced = true;
  Timestamp reference_time;
  std::size_t image_index = 0;
  std::size_t sweep_index = 0;
  Timestamp image_time;
  geo::SweepTiming sweep_timing;
  double image_offset_ms = 0.0;  // image time - reference time
  double sweep_offset_ms = 0.0;  // sweep mid time (timestamps.txt) - reference time
  bool has_sweep = true;         // false when sync finds no sweep within 50 ms
  cv::Mat image;                 // as stored (unrectified)
  io::PointCloud cloud;          // as stored, Velodyne frame
  std::vector<StageTiming> timings;
};

struct FrameResult {
  cv::Mat image;  // rectified, or raw when the rectify stage is off
  bool rectified = true;
  io::PointCloud cloud;  // after crop / deskew / voxel, Velodyne frame
  std::size_t raw_points = 0;
  std::vector<geo::ProjectedPoint> projected;  // into `image`
  pre::Pose pose;                              // IMU pose at the image time
  Eigen::Isometry3d world_from_velo = Eigen::Isometry3d::Identity();
  double speed_kmh = 0.0;
  double yaw_rate_dps = 0.0;
  double accel_mps2 = 0.0;
  double max_deskew_m = 0.0;  // largest point displacement applied by deskew
  std::vector<StageTiming> timings;
  std::vector<std::string> warnings;
};

/// OXTS signals over the whole drive, in display units.
struct SensorTrace {
  std::vector<float> t_s;  // seconds since the first reference frame
  std::vector<float> speed_kmh;
  std::vector<float> yaw_rate_dps;
  std::vector<float> accel_mps2;  // forward, body frame
};

struct SessionOptions {
  int camera = 2;           // displayed camera (image_02 = left colour)
  double lowpass_hz = 2.0;  // IMU low-pass cut-off for the filter stage
  double outlier_m = 1.0;   // GNSS innovation gate for the filter stage
};

/// A KITTI *_extract drive opened for playback: streams, calibration, trajectory and the
/// association computed once; frames are then loaded and processed on demand.
class Session {
 public:
  [[nodiscard]] static Result<Session> open(const std::filesystem::path& extract_dir,
                                            const SessionOptions& opts = {});
  /// Reuses a drive, calibration rig and trajectory already prepared by the caller.
  [[nodiscard]] static Result<Session> open(io::Drive drive, geo::Rig rig,
                                            std::span<const io::OxtsSample> oxts,
                                            pre::Trajectory trajectory,
                                            const SessionOptions& opts = {});

  [[nodiscard]] std::size_t frame_count() const noexcept { return reference().size(); }
  [[nodiscard]] const io::Drive& drive() const noexcept { return drive_; }
  [[nodiscard]] const geo::Rig& rig() const noexcept { return rig_; }
  [[nodiscard]] int camera() const noexcept { return opts_.camera; }
  [[nodiscard]] const pre::Trajectory& trajectory(bool filtered) const noexcept {
    return filtered ? traj_filtered_ : traj_raw_;
  }
  [[nodiscard]] const SensorTrace& trace(bool filtered) const noexcept {
    return filtered ? trace_filtered_ : trace_raw_;
  }
  [[nodiscard]] std::size_t gnss_outliers() const noexcept { return outliers_; }
  [[nodiscard]] double sync_ms() const noexcept { return sync_ms_; }
  [[nodiscard]] Timestamp start_time() const noexcept { return reference().stamps.front(); }
  [[nodiscard]] double seconds(Timestamp t) const noexcept {
    return seconds_between(start_time(), t);
  }

  /// Picks the image and sweep without reading image or point-cloud files.
  [[nodiscard]] Result<FrameInputs> associate(std::size_t frame, bool sync) const;
  /// Associates the frame and reads its image and point cloud.
  [[nodiscard]] Result<FrameInputs> load(std::size_t frame, bool sync) const;
  /// Runs the enabled stages on loaded inputs. Inputs must come from load(..., stages.sync).
  [[nodiscard]] Result<FrameResult> process(const FrameInputs& in, const Stages& stages) const;
  [[nodiscard]] Result<FrameResult> run(std::size_t frame, const Stages& stages) const;

 private:
  Session() = default;

  SessionOptions opts_;
  io::Drive drive_;
  geo::Rig rig_;
  [[nodiscard]] const io::SensorStream& reference() const noexcept {
    return drive_.streams[reference_];
  }
  [[nodiscard]] const io::SensorStream& image_stream() const noexcept {
    return drive_.streams[image_];
  }
  [[nodiscard]] const io::SensorStream& velo_stream() const noexcept {
    return drive_.streams[velo_];
  }

  // Indices into drive_.streams (stable when the session is moved).
  std::size_t reference_ = 0;  // image_00
  std::size_t image_ = 0;
  std::size_t velo_ = 0;
  std::vector<std::optional<std::size_t>> sync_image_;  // per reference frame
  std::vector<std::optional<std::size_t>> sync_sweep_;
  double sync_ms_ = 0.0;
  geo::RectifyMap rectify_map_;
  geo::Matrix34d velo_to_rect_ = geo::Matrix34d::Zero();
  pre::Trajectory traj_raw_;
  pre::Trajectory traj_filtered_;
  std::size_t outliers_ = 0;
  SensorTrace trace_raw_;
  SensorTrace trace_filtered_;
};

/// IMU pose at t, clamped to the first / last pose outside the trajectory time range.
[[nodiscard]] pre::Pose pose_at_clamped(const pre::Trajectory& traj, Timestamp t);

/// Linear interpolation of a trace channel at time t_s (clamped at the ends).
[[nodiscard]] double sample_trace(const std::vector<float>& t_s, const std::vector<float>& v,
                                  double t);

}  // namespace rs::player
