#include <benchmark/benchmark.h>

#include "alloc_counter.hpp"
#include "baseline/baseline.hpp"
#include "bench_data.hpp"
#include "roadsense/preprocess/filters.hpp"

namespace rs::bench {
namespace {

constexpr float kVoxel = 0.2F;

void BM_VoxelDownsample_Baseline(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto out = baseline::voxel_downsample(d.cloud, kVoxel);
    benchmark::DoNotOptimize(out);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
}
BENCHMARK(BM_VoxelDownsample_Baseline)->Unit(benchmark::kMillisecond);

void BM_VoxelDownsample(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto out = pre::voxel_downsample(d.cloud, kVoxel);
    benchmark::DoNotOptimize(out);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
}
BENCHMARK(BM_VoxelDownsample)->Unit(benchmark::kMillisecond);

void BM_CropPoints(benchmark::State& st) {
  const BenchData& d = data();
  const pre::CropBox box;
  const AllocScope mem;
  for (auto _ : st) {
    auto out = pre::crop_points(d.cloud, box);
    benchmark::DoNotOptimize(out);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
}
BENCHMARK(BM_CropPoints)->Unit(benchmark::kMicrosecond);

void BM_TrajectoryAt(benchmark::State& st) {
  const BenchData& d = data();
  const std::int64_t t0 = d.timing.start.ns;
  const std::int64_t span = d.timing.end.ns - t0;
  std::int64_t i = 0;
  for (auto _ : st) {
    auto pose = d.traj.at(Timestamp{t0 + (i * 7919) % span});
    benchmark::DoNotOptimize(pose);
    ++i;
  }
  st.SetItemsProcessed(scaled(st, 1));
}
BENCHMARK(BM_TrajectoryAt);

}  // namespace
}  // namespace rs::bench
