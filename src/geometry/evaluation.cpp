#include "roadsense/geometry/evaluation.hpp"

#include <fmt/format.h>
#include <cmath>
#include <cstdlib>

#include "roadsense/geometry/rectify.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/sync.hpp"

namespace rs::geo {
namespace {

struct MaskedDiff {
  double mae = 0.0;
  std::size_t pixels = 0;
};

MaskedDiff masked_mae(const cv::Mat& ours, const cv::Mat& official, const RectifyMap& map,
                      int raw_w, int raw_h) {
  MaskedDiff d;
  double sum = 0.0;
  const int ch = ours.channels();
  for (int v = 0; v < ours.rows; ++v) {
    const unsigned char* a = ours.ptr<unsigned char>(v);
    const unsigned char* b = official.ptr<unsigned char>(v);
    for (int u = 0; u < ours.cols; ++u) {
      const auto i = static_cast<std::size_t>(v) * static_cast<std::size_t>(map.width) +
                     static_cast<std::size_t>(u);
      const float x = map.map_x[i];
      const float y = map.map_y[i];
      if (!(x >= 0.0F && y >= 0.0F && x <= static_cast<float>(raw_w - 1) &&
            y <= static_cast<float>(raw_h - 1))) {
        continue;
      }
      ++d.pixels;
      for (int c = 0; c < ch; ++c) {
        const auto k = static_cast<std::size_t>(u) * static_cast<std::size_t>(ch) +
                       static_cast<std::size_t>(c);
        sum += std::abs(static_cast<int>(a[k]) - static_cast<int>(b[k]));
      }
    }
  }
  d.mae = d.pixels == 0 ? 0.0 : sum / static_cast<double>(d.pixels * static_cast<std::size_t>(ch));
  return d;
}

}  // namespace

Result<io::PointCloud> read_sweep(const io::Drive& drive, std::size_t index) {
  const io::SensorStream* velo = drive.find("velodyne_points");
  if (velo == nullptr || index >= velo->stamps.size()) {
    return make_error(ErrorCode::kMissing,
                      fmt::format("velodyne_points sweep {} not in {}", index, drive.dir.string()));
  }
  const auto path = velo->file(index);
  return path.extension() == ".txt" ? io::read_velodyne_txt(path) : io::read_velodyne_bin(path);
}

Result<RectifyCheck> check_rectification(const io::Drive& extract, const io::Drive& sync,
                                         const Rig& rig, int cam, std::size_t sync_frame) {
  if (!rig.has_camera(cam)) {
    return make_error(ErrorCode::kInvalidArgument,
                      fmt::format("no calibration for camera {}", cam));
  }
  const std::string name = fmt::format("image_0{}", cam);
  const io::SensorStream* raw_stream = extract.find(name);
  const io::SensorStream* rect_stream = sync.find(name);
  if (raw_stream == nullptr || rect_stream == nullptr || sync_frame >= rect_stream->stamps.size()) {
    return make_error(ErrorCode::kMissing,
                      fmt::format("{} frame {} not available", name, sync_frame));
  }
  const Timestamp t = rect_stream->stamps[sync_frame];
  const auto idx = pre::nearest_index(raw_stream->stamps, t);
  if (!idx || std::llabs(raw_stream->stamps[*idx].ns - t.ns) > 1'000'000) {
    return make_error(
        ErrorCode::kInconsistent,
        fmt::format("no {} extract frame within 1 ms of sync frame {}", name, sync_frame));
  }
  const io::CameraCalib& c = rig.camera(cam);
  auto raw = io::read_image(raw_stream->file(*idx), {.width = c.size.x(), .height = c.size.y()});
  if (!raw) {
    return raw.error();
  }
  auto official = io::read_image(rect_stream->file(sync_frame),
                                 {.width = c.rect_size.x(), .height = c.rect_size.y()});
  if (!official) {
    return official.error();
  }
  RectifyCheck out;
  out.cam = cam;
  out.sync_frame = sync_frame;
  out.extract_frame = *idx;
  const RectifyMap map = make_rectify_map(c);
  out.rectified = remap_bilinear(*raw, map);
  if (out.rectified.type() != official->type()) {
    return make_error(ErrorCode::kInconsistent, name + ": extract and sync image types differ");
  }
  const MaskedDiff d = masked_mae(out.rectified, *official, map, raw->cols, raw->rows);
  out.mae = d.mae;
  out.valid_pixels = d.pixels;
  const cv::Mat plain = remap_bilinear(*raw, make_rectify_map(c, {.model_distortion = false}));
  out.mae_without_distortion = masked_mae(plain, *official, map, raw->cols, raw->rows).mae;
  return out;
}

namespace {

struct DeskewedSweep {
  io::PointCloud raw;
  io::PointCloud cw;
  io::PointCloud ccw;
  Eigen::Isometry3d world_from_ref = Eigen::Isometry3d::Identity();
  double max_correction_m = 0.0;
};

Result<DeskewedSweep> load_deskewed(const io::Drive& extract, const io::SensorStream& velo,
                                    std::size_t k, const Rig& rig, const pre::Trajectory& traj,
                                    const DeskewCheckOptions& opts) {
  auto raw = read_sweep(extract, k);
  if (!raw) {
    return raw.error();
  }
  const SweepTiming timing{velo.sweep_start[k], velo.sweep_end[k]};
  auto cw = deskew(*raw, timing, velo.stamps[k], traj, rig.velo_from_imu());
  if (!cw) {
    return cw.error();
  }
  auto ccw = deskew(*raw, timing, velo.stamps[k], traj, rig.velo_from_imu(),
                    {.direction = SpinDirection::kCounterClockwise});
  auto w = world_from_velo(traj, rig.velo_from_imu(), velo.stamps[k]);
  if (!ccw || !w) {
    return ccw ? w.error() : ccw.error();
  }
  DeskewedSweep out;
  out.world_from_ref = *w;
  for (std::size_t i = 0; i < raw->size(); ++i) {
    const io::PointXYZI& p = (*raw)[i];
    const io::PointXYZI& q = (*cw)[i];
    const Eigen::Vector3f d(p.x - q.x, p.y - q.y, p.z - q.z);
    out.max_correction_m = std::max(out.max_correction_m, static_cast<double>(d.norm()));
    const float range = std::hypot(p.x, p.y);
    if (p.z > opts.min_z_m && range >= opts.min_range_m && range <= opts.max_range_m) {
      out.raw.push_back(p);
      out.cw.push_back(q);
      out.ccw.push_back((*ccw)[i]);
    }
  }
  return out;
}

}  // namespace

Result<DeskewCheck> check_deskew(const io::Drive& extract, const Rig& rig,
                                 const pre::Trajectory& traj, const DeskewCheckOptions& opts) {
  const io::SensorStream* velo = extract.find("velodyne_points");
  const std::size_t gap = std::max<std::size_t>(opts.gap, 1);
  if (velo == nullptr || velo->sweep_start.size() != velo->stamps.size() ||
      velo->sweep_end.size() != velo->stamps.size() || velo->stamps.size() <= gap) {
    return make_error(ErrorCode::kMissing,
                      "deskew needs > gap velodyne_points sweeps with timestamps_start/end "
                      "(an *_extract drive)");
  }
  const std::size_t stride = std::max<std::size_t>(opts.stride, 1);
  DeskewCheck out;
  for (std::size_t k = 0; k + gap < velo->stamps.size(); k += stride) {
    const auto a = load_deskewed(extract, *velo, k, rig, traj, opts);
    const auto b = load_deskewed(extract, *velo, k + gap, rig, traj, opts);
    if (!a || !b) {
      if ((!a && a.error().code != ErrorCode::kOutOfRange) ||
          (!b && b.error().code != ErrorCode::kOutOfRange)) {
        return a ? b.error() : a.error();
      }
      continue;  // sweep outside the OXTS time range
    }
    const Eigen::Isometry3d a_from_b = a->world_from_ref.inverse() * b->world_from_ref;
    out.raw_median_m += scan_residual(b->raw, a->raw, a_from_b, opts.max_dist_m).median_m;
    out.deskewed_median_m += scan_residual(b->cw, a->cw, a_from_b, opts.max_dist_m).median_m;
    out.wrong_spin_median_m += scan_residual(b->ccw, a->ccw, a_from_b, opts.max_dist_m).median_m;
    out.max_correction_m =
        std::max({out.max_correction_m, a->max_correction_m, b->max_correction_m});
    ++out.pairs;
  }
  if (out.pairs == 0) {
    return make_error(ErrorCode::kOutOfRange, "no sweep pair is covered by the trajectory");
  }
  const auto n = static_cast<double>(out.pairs);
  out.raw_median_m /= n;
  out.deskewed_median_m /= n;
  out.wrong_spin_median_m /= n;
  return out;
}

}  // namespace rs::geo
