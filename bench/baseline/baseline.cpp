#include "baseline/baseline.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <fmt/format.h>

#include "roadsense/io/text.hpp"

namespace rs::baseline {

Result<io::PointCloud> read_velodyne_txt(const std::filesystem::path& path,
                                         const io::VelodyneReadOptions& opts) {
  auto text = io::read_file(path);
  if (!text) {
    return text.error();
  }
  io::PointCloud cloud;
  cloud.reserve(text->size() / 28 + 1);
  std::optional<Error> err;
  const std::string p = path.string();
  io::for_each_line(*text, [&](std::string_view line, std::size_t line_no) {
    const auto tok = io::split_ws(line);
    if (tok.size() != 4) {
      err = make_error(tok.size() < 4 ? ErrorCode::kTruncated : ErrorCode::kInconsistent,
                       fmt::format("expected 4 values, got {}", tok.size()), p, line_no);
      return false;
    }
    io::PointXYZI pt;
    float* fields[4] = {&pt.x, &pt.y, &pt.z, &pt.intensity};  // NOLINT(*-avoid-c-arrays)
    for (std::size_t k = 0; k < 4; ++k) {
      const auto f = io::parse_float(tok[k]);
      if (!f) {
        err = make_error(ErrorCode::kParse, "not a number", p, line_no);
        return false;
      }
      *fields[k] = *f;  // NOLINT(cppcoreguidelines-pro-bounds-constant-array-index)
    }
    if (opts.validate) {
      if (Status st = io::validate_points(std::span(&pt, 1), opts, p); !st) {
        err = st.error();
        return false;
      }
    }
    cloud.push_back(pt);
    return true;
  });
  if (err) {
    return *err;
  }
  return cloud;
}

Result<io::PointCloud> voxel_downsample(std::span<const io::PointXYZI> in, float voxel_m) {
  if (!(voxel_m > 0.0F)) {
    return make_error(ErrorCode::kInvalidArgument, "voxel size must be positive");
  }
  constexpr std::int64_t kBias = 1 << 20;
  struct Acc {
    double x = 0.0, y = 0.0, z = 0.0, i = 0.0;
    std::uint32_t n = 0;
  };
  std::unordered_map<std::uint64_t, Acc> grid;
  grid.reserve(in.size() / 2 + 1);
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
    Acc& a = grid[key];
    a.x += static_cast<double>(p.x);
    a.y += static_cast<double>(p.y);
    a.z += static_cast<double>(p.z);
    a.i += static_cast<double>(p.intensity);
    ++a.n;
  }
  std::vector<std::pair<std::uint64_t, Acc>> cells(grid.begin(), grid.end());
  std::sort(cells.begin(), cells.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  io::PointCloud out;
  out.reserve(cells.size());
  for (const auto& [key, a] : cells) {
    const double n = static_cast<double>(a.n);
    out.push_back({static_cast<float>(a.x / n), static_cast<float>(a.y / n),
                   static_cast<float>(a.z / n), static_cast<float>(a.i / n)});
  }
  return out;
}

Result<io::PointCloud> deskew(std::span<const io::PointXYZI> cloud, const geo::SweepTiming& timing,
                              Timestamp ref, const pre::Trajectory& traj,
                              const Eigen::Isometry3d& velo_from_imu,
                              const geo::DeskewOptions& opts) {
  if (timing.end < timing.start) {
    return make_error(ErrorCode::kInvalidArgument, "sweep end before start");
  }
  for (const Timestamp t : {timing.start, timing.end}) {
    if (auto pose = traj.at(t); !pose) {
      return pose.error();
    }
  }
  auto world_from_ref = geo::world_from_velo(traj, velo_from_imu, ref);
  if (!world_from_ref) {
    return world_from_ref.error();
  }
  const Eigen::Isometry3d ref_from_world = world_from_ref->inverse();
  const auto duration = static_cast<double>(timing.end.ns - timing.start.ns);
  io::PointCloud out;
  out.reserve(cloud.size());
  for (const io::PointXYZI& p : cloud) {
    const double f = geo::sweep_fraction(p.x, p.y, opts.direction);
    const Timestamp t = add_ns(timing.start, std::llround(f * duration));
    auto world_from_t = geo::world_from_velo(traj, velo_from_imu, t);
    if (!world_from_t) {
      return world_from_t.error();
    }
    const Eigen::Vector3d q = ref_from_world * (*world_from_t * Eigen::Vector3d(p.x, p.y, p.z));
    out.push_back({static_cast<float>(q.x()), static_cast<float>(q.y()), static_cast<float>(q.z()),
                   p.intensity});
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

geo::ResidualStats scan_residual(std::span<const io::PointXYZI> query,
                                 std::span<const io::PointXYZI> reference,
                                 const Eigen::Isometry3d& ref_from_query, double max_dist_m) {
  geo::ResidualStats s;
  s.total = query.size();
  if (query.empty() || reference.empty() || !(max_dist_m > 0.0)) {
    return s;
  }
  std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> grid;
  grid.reserve(reference.size());
  for (std::size_t i = 0; i < reference.size(); ++i) {
    const io::PointXYZI& p = reference[i];
    grid[cell_key(cell_of(p.x, max_dist_m), cell_of(p.y, max_dist_m), cell_of(p.z, max_dist_m))]
        .push_back(static_cast<std::uint32_t>(i));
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
          const auto it = grid.find(cell_key(cx + dx, cy + dy, cz + dz));
          if (it == grid.end()) {
            continue;
          }
          for (const std::uint32_t j : it->second) {
            const io::PointXYZI& r = reference[j];
            const double d2 = (Eigen::Vector3d(r.x, r.y, r.z) - q).squaredNorm();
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

}  // namespace rs::baseline
