#include "roadsense/player/session.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include <fmt/format.h>

#include "roadsense/geometry/evaluation.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/preprocess/filters.hpp"
#include "roadsense/preprocess/units.hpp"

namespace rs::player {

namespace {

constexpr std::int64_t kSensorToleranceNs = 50'000'000;  // KITTI camera / LiDAR association

class StageTimer {
 public:
  StageTimer(std::vector<StageTiming>& out, std::string name)
      : out_(out), name_(std::move(name)), t0_(std::chrono::steady_clock::now()) {}
  StageTimer(const StageTimer&) = delete;
  StageTimer& operator=(const StageTimer&) = delete;
  StageTimer(StageTimer&&) = delete;
  StageTimer& operator=(StageTimer&&) = delete;
  ~StageTimer() {
    const std::chrono::duration<double, std::milli> dt = std::chrono::steady_clock::now() - t0_;
    out_.push_back({std::move(name_), dt.count()});
  }

 private:
  std::vector<StageTiming>& out_;
  std::string name_;
  std::chrono::steady_clock::time_point t0_;
};

std::optional<std::size_t> stream_index(const io::Drive& d, std::string_view name) {
  for (std::size_t i = 0; i < d.streams.size(); ++i) {
    if (d.streams[i].name == name) {
      return i;
    }
  }
  return std::nullopt;
}

SensorTrace make_trace(std::span<const io::OxtsSample> oxts, Timestamp t0) {
  SensorTrace tr;
  tr.t_s.reserve(oxts.size());
  tr.speed_kmh.reserve(oxts.size());
  tr.yaw_rate_dps.reserve(oxts.size());
  tr.accel_mps2.reserve(oxts.size());
  for (const io::OxtsSample& s : oxts) {
    const pre::NavState nav = pre::nav_from_oxts(s.packet);
    tr.t_s.push_back(static_cast<float>(seconds_between(t0, s.t)));
    tr.speed_kmh.push_back(static_cast<float>(pre::mps_to_kmh(nav.speed_mps)));
    tr.yaw_rate_dps.push_back(static_cast<float>(pre::rad_to_deg(nav.gyro_body.z())));
    tr.accel_mps2.push_back(static_cast<float>(nav.accel_body.x()));
  }
  return tr;
}

std::vector<float> lowpass(const pre::Biquad& f, const std::vector<float>& x) {
  const std::vector<double> xd(x.begin(), x.end());
  const std::vector<double> y = f.apply_zero_phase(xd);
  std::vector<float> out(y.size());
  std::transform(y.begin(), y.end(), out.begin(), [](double v) { return static_cast<float>(v); });
  return out;
}

}  // namespace

pre::Pose pose_at_clamped(const pre::Trajectory& traj, Timestamp t) {
  if (traj.empty()) {
    return {.t = t};
  }
  if (t <= traj.poses().front().t) {
    return traj.poses().front();
  }
  if (t >= traj.poses().back().t) {
    return traj.poses().back();
  }
  auto p = traj.at(t);
  return p ? *p : traj.poses().front();
}

double sample_trace(const std::vector<float>& t_s, const std::vector<float>& v, double t) {
  if (t_s.empty() || v.size() != t_s.size()) {
    return 0.0;
  }
  const auto it = std::lower_bound(t_s.begin(), t_s.end(), static_cast<float>(t));
  if (it == t_s.begin()) {
    return v.front();
  }
  if (it == t_s.end()) {
    return v.back();
  }
  const auto i = static_cast<std::size_t>(it - t_s.begin());
  const double ta = t_s[i - 1];
  const double tb = t_s[i];
  const double w = tb > ta ? (t - ta) / (tb - ta) : 0.0;
  return static_cast<double>(v[i - 1]) + w * static_cast<double>(v[i] - v[i - 1]);
}

Result<Session> Session::open(const std::filesystem::path& extract_dir,
                              const SessionOptions& opts) {
  if (opts.camera < 0 || opts.camera > 3) {
    return make_error(ErrorCode::kInvalidArgument, "camera must be 0..3");
  }
  auto drive = io::open_drive(extract_dir);
  if (!drive) {
    return drive.error();
  }
  if (drive->kind != io::DriveKind::kExtract) {
    return make_error(ErrorCode::kInvalidArgument,
                      "the player needs an *_extract drive (raw, unsynchronised data)",
                      extract_dir.string());
  }
  auto calib = io::read_calibration(drive->date_dir);
  if (!calib) {
    return calib.error();
  }
  auto rig = geo::Rig::from_calibration(*calib);
  if (!rig) {
    return rig.error();
  }
  auto oxts = io::read_oxts_sensor(drive->dir / "oxts");
  if (!oxts) {
    return oxts.error();
  }
  auto traj = pre::trajectory_from_oxts(*oxts);
  if (!traj) {
    return traj.error();
  }
  return open(std::move(*drive), std::move(*rig), *oxts, std::move(*traj), opts);
}

Result<Session> Session::open(io::Drive drive, geo::Rig rig, std::span<const io::OxtsSample> oxts,
                              pre::Trajectory trajectory, const SessionOptions& opts) {
  if (opts.camera < 0 || opts.camera > 3 || drive.kind != io::DriveKind::kExtract || oxts.empty() ||
      trajectory.empty()) {
    return make_error(ErrorCode::kInvalidArgument,
                      "player needs an extract drive, camera 0..3 and OXTS trajectory");
  }
  Session s;
  s.opts_ = opts;
  s.drive_ = std::move(drive);
  const auto ref = stream_index(s.drive_, "image_00");
  const auto img = stream_index(s.drive_, fmt::format("image_0{}", opts.camera));
  const auto velo = stream_index(s.drive_, "velodyne_points");
  if (!ref || !img || !velo) {
    return make_error(
        ErrorCode::kMissing,
        fmt::format("drive needs image_00, image_0{} and velodyne_points", opts.camera),
        s.drive_.dir.string());
  }
  s.reference_ = *ref;
  s.image_ = *img;
  s.velo_ = *velo;
  if (s.reference().size() == 0) {
    return make_error(ErrorCode::kMissing, "image_00 has no frames", s.drive_.dir.string());
  }

  s.rig_ = std::move(rig);
  if (!s.rig_.has_camera(opts.camera)) {
    return make_error(ErrorCode::kMissing,
                      fmt::format("calibration has no camera {}", opts.camera));
  }
  auto p = s.rig_.velo_to_image(opts.camera);
  if (!p) {
    return p.error();
  }
  s.velo_to_rect_ = *p;
  s.rectify_map_ = geo::make_rectify_map(s.rig_.camera(opts.camera));

  // Association: every reference trigger gets the nearest image and sweep within 50 ms.
  const auto t0 = std::chrono::steady_clock::now();
  const pre::StreamTimes streams[] = {
      {"image", s.image_stream().stamps, kSensorToleranceNs},
      {"velodyne_points", s.velo_stream().stamps, kSensorToleranceNs}};
  auto sync =
      pre::synchronize(s.reference().stamps, streams, {.require_all = false, .one_to_one = true});
  if (!sync) {
    return sync.error();
  }
  s.sync_image_.assign(s.frame_count(), std::nullopt);
  s.sync_sweep_.assign(s.frame_count(), std::nullopt);
  for (const pre::SyncedFrame& f : sync->frames) {
    s.sync_image_[f.reference_index] = f.match[0];
    s.sync_sweep_[f.reference_index] = f.match[1];
  }
  s.sync_ms_ =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

  s.traj_raw_ = std::move(trajectory);
  const auto outliers = pre::detect_position_outliers(s.traj_raw_, opts.outlier_m);
  s.outliers_ = outliers.size();
  s.traj_filtered_ = pre::repair_positions(s.traj_raw_, outliers);

  s.trace_raw_ = make_trace(oxts, s.start_time());
  s.trace_filtered_ = s.trace_raw_;
  if (oxts.size() > 8) {
    const double span = seconds_between(oxts.front().t, oxts.back().t);
    const double fs_hz = static_cast<double>(oxts.size() - 1) / span;
    const auto lp = pre::Biquad::butterworth_lowpass(opts.lowpass_hz, fs_hz);
    if (lp) {
      s.trace_filtered_.speed_kmh = lowpass(*lp, s.trace_raw_.speed_kmh);
      s.trace_filtered_.yaw_rate_dps = lowpass(*lp, s.trace_raw_.yaw_rate_dps);
      s.trace_filtered_.accel_mps2 = lowpass(*lp, s.trace_raw_.accel_mps2);
    }
  }
  return s;
}

Result<FrameInputs> Session::associate(std::size_t frame, bool sync) const {
  if (frame >= frame_count()) {
    return make_error(ErrorCode::kInvalidArgument,
                      fmt::format("frame {} out of range (drive has {})", frame, frame_count()));
  }
  const io::SensorStream& cam = image_stream();
  const io::SensorStream& velo = velo_stream();
  FrameInputs in;
  in.frame = frame;
  in.synced = sync;
  in.reference_time = reference().stamps[frame];
  if (sync) {
    if (!sync_image_[frame]) {
      return make_error(ErrorCode::kMissing,
                        fmt::format("no {} image within 50 ms of frame {}", cam.name, frame));
    }
    in.image_index = *sync_image_[frame];
    in.has_sweep = sync_sweep_[frame].has_value();
    in.sweep_index = sync_sweep_[frame].value_or(0);
  } else {
    in.image_index = std::min(frame, cam.size() - 1);
    in.has_sweep = velo.size() > 0;
    in.sweep_index = velo.size() > 0 ? std::min(frame, velo.size() - 1) : 0;
  }
  in.image_time = cam.stamps[in.image_index];
  in.image_offset_ms = seconds_between(in.reference_time, in.image_time) * 1e3;
  if (in.has_sweep) {
    const std::size_t k = in.sweep_index;
    const Timestamp mid = velo.stamps[k];
    in.sweep_offset_ms = seconds_between(in.reference_time, mid) * 1e3;
    in.sweep_timing = velo.sweep_start.size() == velo.size() && velo.sweep_end.size() == velo.size()
                          ? geo::SweepTiming{velo.sweep_start[k], velo.sweep_end[k]}
                          : geo::SweepTiming{mid, mid};
  }
  return in;
}

Result<FrameInputs> Session::load(std::size_t frame, bool sync) const {
  auto associated = associate(frame, sync);
  if (!associated) {
    return associated.error();
  }
  FrameInputs in = std::move(*associated);
  const io::SensorStream& cam = image_stream();
  {
    const io::CameraCalib& c = rig_.camera(opts_.camera);
    const StageTimer timer(in.timings, "read image");
    auto img =
        io::read_image(cam.file(in.image_index), {.width = c.size.x(), .height = c.size.y()});
    if (!img) {
      return img.error();
    }
    in.image = std::move(*img);
  }
  if (in.has_sweep) {
    const StageTimer timer(in.timings, "read sweep");
    auto cloud = geo::read_sweep(drive_, in.sweep_index);
    if (!cloud) {
      return cloud.error();
    }
    in.cloud = std::move(*cloud);
  }
  return in;
}

Result<FrameResult> Session::process(const FrameInputs& in, const Stages& stages) const {
  FrameResult r;
  r.timings = in.timings;
  r.rectified = stages.rectify;
  if (stages.rectify) {
    const StageTimer timer(r.timings, "rectify");
    r.image = geo::remap_bilinear(in.image, rectify_map_);
  } else {
    r.image = in.image;
  }

  const pre::Trajectory& traj = trajectory(stages.filter);
  r.raw_points = in.cloud.size();
  r.cloud = in.cloud;
  if (!in.has_sweep) {
    r.warnings.emplace_back("no LiDAR sweep within 50 ms");
  }
  if (stages.crop) {
    const StageTimer timer(r.timings, "crop");
    r.cloud = pre::crop_points(r.cloud, pre::CropBox{});
  }
  if (stages.deskew && !r.cloud.empty()) {
    if (in.sweep_timing.start == in.sweep_timing.end) {
      r.warnings.emplace_back("sweep has no start/end timestamps: deskew skipped");
    } else {
      const StageTimer timer(r.timings, "deskew");
      auto d = geo::deskew(r.cloud, in.sweep_timing, in.image_time, traj, rig_.velo_from_imu());
      if (d) {
        for (std::size_t i = 0; i < d->size(); ++i) {
          const io::PointXYZI& a = r.cloud[i];
          const io::PointXYZI& b = (*d)[i];
          const double dist = std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
          r.max_deskew_m = std::max(r.max_deskew_m, dist);
        }
        r.cloud = std::move(*d);
      } else {
        r.warnings.push_back("deskew skipped: " + d.error().message);
      }
    }
  }
  if (stages.voxel && !r.cloud.empty()) {
    const StageTimer timer(r.timings, "voxel");
    auto v = pre::voxel_downsample(r.cloud, stages.voxel_m);
    if (!v) {
      return v.error();
    }
    r.cloud = std::move(*v);
  }
  {
    const StageTimer timer(r.timings, "project");
    if (stages.rectify) {
      r.projected = geo::project_points(r.cloud, velo_to_rect_, r.image.cols, r.image.rows);
    } else {
      auto raw = geo::project_points_raw(r.cloud, rig_, opts_.camera);
      if (!raw) {
        return raw.error();
      }
      r.projected = std::move(*raw);
    }
  }

  r.pose = pose_at_clamped(traj, in.image_time);
  Eigen::Isometry3d world_from_imu = Eigen::Isometry3d::Identity();
  world_from_imu.linear() = r.pose.world_from_imu.toRotationMatrix();
  world_from_imu.translation() = r.pose.position;
  r.world_from_velo = world_from_imu * rig_.velo_from_imu().inverse();

  const SensorTrace& tr = trace(stages.filter);
  const double t = seconds(in.image_time);
  r.speed_kmh = sample_trace(tr.t_s, tr.speed_kmh, t);
  r.yaw_rate_dps = sample_trace(tr.t_s, tr.yaw_rate_dps, t);
  r.accel_mps2 = sample_trace(tr.t_s, tr.accel_mps2, t);
  return r;
}

Result<FrameResult> Session::run(std::size_t frame, const Stages& stages) const {
  auto in = load(frame, stages.sync);
  if (!in) {
    return in.error();
  }
  return process(*in, stages);
}

}  // namespace rs::player
