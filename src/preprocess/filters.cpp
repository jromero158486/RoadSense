#include "roadsense/preprocess/filters.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <numeric>

#include "roadsense/core/cell_index.hpp"

namespace rs::pre {

std::vector<double> median_filter(std::span<const double> x, std::size_t window) {
  std::vector<double> out(x.size());
  const std::size_t half = window / 2;
  std::vector<double> buf;
  buf.reserve(window);
  for (std::size_t i = 0; i < x.size(); ++i) {
    const std::size_t lo = i >= half ? i - half : 0;
    const std::size_t hi = std::min(x.size(), i + half + 1);
    buf.assign(x.begin() + static_cast<std::ptrdiff_t>(lo),
               x.begin() + static_cast<std::ptrdiff_t>(hi));
    const auto mid = buf.begin() + static_cast<std::ptrdiff_t>(buf.size() / 2);
    std::nth_element(buf.begin(), mid, buf.end());
    double m = *mid;
    if (buf.size() % 2 == 0) {
      m = 0.5 * (m + *std::max_element(buf.begin(), mid));
    }
    out[i] = m;
  }
  return out;
}

Result<Biquad> Biquad::butterworth_lowpass(double cutoff_hz, double sample_hz) {
  if (!(sample_hz > 0.0) || !(cutoff_hz > 0.0) || cutoff_hz >= 0.5 * sample_hz) {
    return make_error(ErrorCode::kInvalidArgument, "cutoff must be in (0, fs/2)");
  }
  const double k = std::tan(std::numbers::pi * cutoff_hz / sample_hz);
  const double q = std::numbers::sqrt2 / 2.0;
  const double norm = 1.0 / (1.0 + k / q + k * k);
  Biquad f;
  f.b0 = k * k * norm;
  f.b1 = 2.0 * f.b0;
  f.b2 = f.b0;
  f.a1 = 2.0 * (k * k - 1.0) * norm;
  f.a2 = (1.0 - k / q + k * k) * norm;
  return f;
}

std::vector<double> Biquad::apply(std::span<const double> x) const {
  std::vector<double> y(x.size());
  if (x.empty()) {
    return y;
  }
  // Steady state for constant input x0 (unit DC gain): y = x0.
  const double x0 = x.front();
  double z1 = x0 * (1.0 - b0);
  double z2 = x0 * (b2 - a2);
  for (std::size_t i = 0; i < x.size(); ++i) {
    const double out = b0 * x[i] + z1;
    z1 = b1 * x[i] - a1 * out + z2;
    z2 = b2 * x[i] - a2 * out;
    y[i] = out;
  }
  return y;
}

std::vector<double> Biquad::apply_zero_phase(std::span<const double> x) const {
  std::vector<double> y = apply(x);
  std::reverse(y.begin(), y.end());
  y = apply(y);
  std::reverse(y.begin(), y.end());
  return y;
}

std::vector<std::size_t> detect_position_outliers(const Trajectory& traj, double max_innovation_m) {
  std::vector<std::size_t> out;
  const auto& p = traj.poses();
  if (p.size() < 2) {
    return out;
  }
  std::size_t last_good = 0;
  for (std::size_t i = 1; i < p.size(); ++i) {
    const double dt = seconds_between(p[last_good].t, p[i].t);
    const Eigen::Vector3d predicted =
        p[last_good].position + 0.5 * dt * (p[last_good].velocity + p[i].velocity);
    if ((p[i].position - predicted).norm() > max_innovation_m) {
      out.push_back(i);
    } else {
      last_good = i;
    }
  }
  return out;
}

Trajectory repair_positions(const Trajectory& traj, std::span<const std::size_t> outliers) {
  std::vector<Pose> poses = traj.poses();
  std::vector<bool> bad(poses.size(), false);
  for (const std::size_t i : outliers) {
    if (i < bad.size()) {
      bad[i] = true;
    }
  }
  for (std::size_t i = 0; i < poses.size(); ++i) {
    if (!bad[i]) {
      continue;
    }
    std::size_t lo = i;
    while (lo > 0 && bad[lo]) {
      --lo;
    }
    std::size_t hi = i;
    while (hi + 1 < poses.size() && bad[hi]) {
      ++hi;
    }
    if (bad[lo] && bad[hi]) {
      continue;  // nothing good to interpolate from
    }
    if (bad[lo] || bad[hi]) {
      poses[i].position = poses[bad[lo] ? hi : lo].position;
      continue;
    }
    const double s =
        seconds_between(poses[lo].t, poses[i].t) / seconds_between(poses[lo].t, poses[hi].t);
    poses[i].position = poses[lo].position + s * (poses[hi].position - poses[lo].position);
  }
  return {traj.origin(), std::move(poses)};
}

io::PointCloud crop_points(std::span<const io::PointXYZI> in, const CropBox& box) {
  io::PointCloud out;
  out.reserve(in.size());
  const float r2_min = box.min_range_m * box.min_range_m;
  const float r2_max = box.max_range_m * box.max_range_m;
  for (const io::PointXYZI& p : in) {
    const float r2 = p.x * p.x + p.y * p.y + p.z * p.z;
    if (r2 < r2_min || r2 > r2_max || p.z < box.min_z_m || p.z > box.max_z_m) {
      continue;
    }
    if (box.remove_ego && p.x > box.ego_x_min && p.x < box.ego_x_max &&
        std::abs(p.y) < box.ego_y_half) {
      continue;
    }
    out.push_back(p);
  }
  return out;
}

Result<io::PointCloud> voxel_downsample(std::span<const io::PointXYZI> in, float voxel_m) {
  if (!(voxel_m > 0.0F)) {
    return make_error(ErrorCode::kInvalidArgument, "voxel size must be positive");
  }
  constexpr std::int64_t kBias = 1 << 20;  // 21 bits per axis, +-1e6 voxels
  struct Acc {
    double x = 0.0, y = 0.0, z = 0.0, i = 0.0;
    std::uint32_t n = 0;
  };
  CellIndex cells(in.size() / 4);
  std::vector<Acc> acc;
  acc.reserve(in.size() / 4);
  const double inv = 1.0 / static_cast<double>(voxel_m);
  for (const io::PointXYZI& p : in) {
    const auto ix = static_cast<std::int64_t>(std::floor(static_cast<double>(p.x) * inv)) + kBias;
    const auto iy = static_cast<std::int64_t>(std::floor(static_cast<double>(p.y) * inv)) + kBias;
    const auto iz = static_cast<std::int64_t>(std::floor(static_cast<double>(p.z) * inv)) + kBias;
    if (ix < 0 || iy < 0 || iz < 0 || ix >= 2 * kBias || iy >= 2 * kBias || iz >= 2 * kBias) {
      return make_error(ErrorCode::kOutOfRange, "point outside voxel grid range");
    }
    const std::uint64_t key = (static_cast<std::uint64_t>(ix) << 42U) |
                              (static_cast<std::uint64_t>(iy) << 21U) |
                              static_cast<std::uint64_t>(iz);
    const auto [id, inserted] = cells.insert(key);
    if (inserted) {
      acc.emplace_back();
    }
    Acc& a = acc[id];
    a.x += static_cast<double>(p.x);
    a.y += static_cast<double>(p.y);
    a.z += static_cast<double>(p.z);
    a.i += static_cast<double>(p.intensity);
    ++a.n;
  }
  std::vector<std::uint32_t> order(acc.size());
  std::iota(order.begin(), order.end(), 0U);
  const std::vector<std::uint64_t>& keys = cells.keys();
  std::sort(order.begin(), order.end(),
            [&keys](std::uint32_t a, std::uint32_t b) { return keys[a] < keys[b]; });
  io::PointCloud out;
  out.reserve(acc.size());
  for (const std::uint32_t id : order) {
    const Acc& a = acc[id];
    const double n = static_cast<double>(a.n);
    out.push_back({static_cast<float>(a.x / n), static_cast<float>(a.y / n),
                   static_cast<float>(a.z / n), static_cast<float>(a.i / n)});
  }
  return out;
}

}  // namespace rs::pre
