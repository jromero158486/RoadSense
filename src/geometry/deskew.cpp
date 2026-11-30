#include "roadsense/geometry/deskew.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <utility>
#include <vector>

#include "roadsense/core/cell_index.hpp"

namespace rs::geo {

double sweep_fraction(float x, float y, SpinDirection dir) noexcept {
  const double az = std::atan2(static_cast<double>(y), static_cast<double>(x));  // (-pi, pi]
  constexpr double kTwoPi = 2.0 * std::numbers::pi;
  double f = dir == SpinDirection::kClockwise ? (std::numbers::pi - az) / kTwoPi
                                              : (az + std::numbers::pi) / kTwoPi;
  if (f >= 1.0) {
    f -= 1.0;
  }
  return std::clamp(f, 0.0, std::nextafter(1.0, 0.0));
}

Result<Eigen::Isometry3d> world_from_velo(const pre::Trajectory& traj,
                                          const Eigen::Isometry3d& velo_from_imu, Timestamp t) {
  auto pose = traj.at(t);
  if (!pose) {
    return pose.error();
  }
  Eigen::Isometry3d world_from_imu = Eigen::Isometry3d::Identity();
  world_from_imu.linear() = pose->world_from_imu.toRotationMatrix();
  world_from_imu.translation() = pose->position;
  return world_from_imu * velo_from_imu.inverse();
}

Result<io::PointCloud> deskew(std::span<const io::PointXYZI> cloud, const SweepTiming& timing,
                              Timestamp ref, const pre::Trajectory& traj,
                              const Eigen::Isometry3d& velo_from_imu, const DeskewOptions& opts) {
  if (timing.end < timing.start) {
    return make_error(ErrorCode::kInvalidArgument, "sweep end before start");
  }
  auto world_from_ref = world_from_velo(traj, velo_from_imu, ref);
  if (!world_from_ref) {
    return world_from_ref.error();
  }
  const Eigen::Isometry3d ref_from_world = world_from_ref->inverse();
  // ref_from_velo(t) sampled at n + 1 evenly spaced times over the sweep; each point blends the
  // two neighbouring 3x4 matrices instead of doing its own trajectory search + slerp.
  using Matrix34d = Eigen::Matrix<double, 3, 4>;
  const std::size_t n = std::max<std::size_t>(opts.pose_samples, 1);
  const auto duration = static_cast<double>(timing.end.ns - timing.start.ns);
  std::vector<Matrix34d> lut(n + 1);
  for (std::size_t k = 0; k <= n; ++k) {
    const double f = static_cast<double>(k) / static_cast<double>(n);
    auto w = world_from_velo(traj, velo_from_imu, add_ns(timing.start, std::llround(f * duration)));
    if (!w) {
      return w.error();
    }
    lut[k] = (ref_from_world * *w).matrix().topRows<3>();
  }
  const auto last = static_cast<double>(n - 1);
  io::PointCloud out;
  out.resize(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const io::PointXYZI& p = cloud[i];
    const double s = sweep_fraction(p.x, p.y, opts.direction) * static_cast<double>(n);
    const double k = std::min(std::floor(s), last);
    const auto ki = static_cast<std::size_t>(k);
    const Matrix34d m = lut[ki] + (s - k) * (lut[ki + 1] - lut[ki]);
    const Eigen::Vector3d q = m.leftCols<3>() * Eigen::Vector3d(p.x, p.y, p.z) + m.col(3);
    out[i] = {static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()),
              p.intensity};
  }
  return out;
}

namespace {

std::uint64_t cell_key(std::int64_t x, std::int64_t y, std::int64_t z) {
  constexpr std::int64_t kOffset = 1 << 20;
  constexpr std::uint64_t kMask = (1U << 21U) - 1U;
  return ((static_cast<std::uint64_t>(x + kOffset) & kMask) << 42U) |
         ((static_cast<std::uint64_t>(y + kOffset) & kMask) << 21U) |
         (static_cast<std::uint64_t>(z + kOffset) & kMask);
}

std::int64_t cell_of(double v, double cell) {
  return static_cast<std::int64_t>(std::floor(v / cell));
}

}  // namespace

ResidualStats scan_residual(std::span<const io::PointXYZI> query,
                            std::span<const io::PointXYZI> reference,
                            const Eigen::Isometry3d& ref_from_query, double max_dist_m) {
  ResidualStats s;
  s.total = query.size();
  if (query.empty() || reference.empty() || !(max_dist_m > 0.0)) {
    return s;
  }
  // Reference points bucketed into a flat cell index with CSR storage (points of a cell are
  // contiguous), so a query touches 27 hash slots and a few cache lines.
  CellIndex index(reference.size() / 4);
  std::vector<std::uint32_t> cell(reference.size());
  std::vector<std::uint32_t> begin;
  for (std::size_t i = 0; i < reference.size(); ++i) {
    const io::PointXYZI& p = reference[i];
    const auto [id, inserted] = index.insert(
        cell_key(cell_of(p.x, max_dist_m), cell_of(p.y, max_dist_m), cell_of(p.z, max_dist_m)));
    if (inserted) {
      begin.push_back(0);
    }
    ++begin[id];
    cell[i] = id;
  }
  begin.push_back(0);
  std::uint32_t total = 0;
  for (std::uint32_t& b : begin) {
    total += std::exchange(b, total);
  }
  std::vector<std::array<float, 3>> pts(reference.size());
  std::vector<std::uint32_t> fill(begin.begin(), std::prev(begin.end()));
  for (std::size_t i = 0; i < reference.size(); ++i) {
    const io::PointXYZI& r = reference[i];
    pts[fill[cell[i]]++] = {r.x, r.y, r.z};
  }
  std::vector<double> dists;
  dists.reserve(query.size());
  const double max_d2 = max_dist_m * max_dist_m;
  for (const io::PointXYZI& p : query) {
    const Eigen::Vector3d q = ref_from_query * Eigen::Vector3d(p.x, p.y, p.z);
    const std::int64_t cx = cell_of(q.x(), max_dist_m);
    const std::int64_t cy = cell_of(q.y(), max_dist_m);
    const std::int64_t cz = cell_of(q.z(), max_dist_m);
    double best = max_d2;
    bool found = false;
    for (std::int64_t dx = -1; dx <= 1; ++dx) {
      for (std::int64_t dy = -1; dy <= 1; ++dy) {
        for (std::int64_t dz = -1; dz <= 1; ++dz) {
          const std::uint32_t id = index.find(cell_key(cx + dx, cy + dy, cz + dz));
          if (id == CellIndex::kNone) {
            continue;
          }
          for (std::uint32_t j = begin[id]; j < begin[id + 1]; ++j) {
            const std::array<float, 3>& r = pts[j];
            const double d2 = (Eigen::Vector3d(r[0], r[1], r[2]) - q).squaredNorm();
            if (d2 <= best) {
              best = d2;
              found = true;
            }
          }
        }
      }
    }
    if (found) {
      dists.push_back(std::sqrt(best));
    }
  }
  s.matched = dists.size();
  if (dists.empty()) {
    return s;
  }
  double sum = 0.0;
  for (const double d : dists) {
    sum += d;
  }
  s.mean_m = sum / static_cast<double>(dists.size());
  const auto mid = dists.begin() + static_cast<std::ptrdiff_t>(dists.size() / 2);
  std::nth_element(dists.begin(), mid, dists.end());
  s.median_m = *mid;
  return s;
}

}  // namespace rs::geo
