#include <benchmark/benchmark.h>

#include "alloc_counter.hpp"
#include "baseline/baseline.hpp"
#include "bench_data.hpp"
#include "roadsense/io/velodyne.hpp"

namespace rs::bench {
namespace {

void BM_ReadVelodyneTxt_Baseline(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto cloud = baseline::read_velodyne_txt(d.sweep_txt);
    benchmark::DoNotOptimize(cloud);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
  st.SetBytesProcessed(scaled(st, d.sweep_txt_bytes));
}
BENCHMARK(BM_ReadVelodyneTxt_Baseline)->Unit(benchmark::kMillisecond);

void BM_ReadVelodyneTxt(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto cloud = io::read_velodyne_txt(d.sweep_txt);
    benchmark::DoNotOptimize(cloud);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
  st.SetBytesProcessed(scaled(st, d.sweep_txt_bytes));
}
BENCHMARK(BM_ReadVelodyneTxt)->Unit(benchmark::kMillisecond);

/// arg 0: validate, arg 1: reuse the output buffer across iterations.
void BM_ReadVelodyneBin(benchmark::State& st) {
  const BenchData& d = data();
  io::VelodyneReadOptions opts;
  opts.validate = st.range(0) != 0;
  const bool reuse = st.range(1) != 0;
  io::PointCloud buf;
  std::size_t points = 0;
  const AllocScope mem;
  for (auto _ : st) {
    if (!reuse) {
      buf = io::PointCloud{};
    }
    if (!io::read_velodyne_bin(d.sweep_bin, buf, opts)) {
      st.SkipWithError("read failed");
      break;
    }
    points = buf.size();
    benchmark::DoNotOptimize(buf.data());
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, points));
  st.SetBytesProcessed(scaled(st, points * sizeof(io::PointXYZI)));
}
BENCHMARK(BM_ReadVelodyneBin)
    ->ArgNames({"validate", "reuse"})
    ->Args({1, 0})
    ->Args({1, 1})
    ->Args({0, 1})
    ->Unit(benchmark::kMicrosecond);

}  // namespace
}  // namespace rs::bench
