#include <benchmark/benchmark.h>
#include <opencv2/imgproc.hpp>

#include "alloc_counter.hpp"
#include "baseline/baseline.hpp"
#include "bench_data.hpp"
#include "roadsense/geometry/deskew.hpp"
#include "roadsense/geometry/projection.hpp"
#include "roadsense/geometry/rectify.hpp"

namespace rs::bench {
namespace {

void BM_Deskew_Baseline(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto out = baseline::deskew(d.cloud, d.timing, d.ref, d.traj, d.velo_from_imu);
    benchmark::DoNotOptimize(out);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
}
BENCHMARK(BM_Deskew_Baseline)->Unit(benchmark::kMillisecond);

void BM_Deskew(benchmark::State& st) {
  const BenchData& d = data();
  geo::DeskewOptions opts;
  opts.pose_samples = static_cast<std::size_t>(st.range(0));
  const AllocScope mem;
  for (auto _ : st) {
    auto out = geo::deskew(d.cloud, d.timing, d.ref, d.traj, d.velo_from_imu, opts);
    benchmark::DoNotOptimize(out);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
}
BENCHMARK(BM_Deskew)
    ->ArgName("pose_samples")
    ->Arg(16)
    ->Arg(64)
    ->Arg(256)
    ->Unit(benchmark::kMillisecond);

void BM_ScanResidual_Baseline(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto r = baseline::scan_residual(d.next_cloud, d.cloud, d.cloud_from_next, 0.5);
    benchmark::DoNotOptimize(r);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.next_cloud.size()));
}
BENCHMARK(BM_ScanResidual_Baseline)->Unit(benchmark::kMillisecond);

void BM_ScanResidual(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto r = geo::scan_residual(d.next_cloud, d.cloud, d.cloud_from_next, 0.5);
    benchmark::DoNotOptimize(r);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.next_cloud.size()));
}
BENCHMARK(BM_ScanResidual)->Unit(benchmark::kMillisecond);

void BM_ProjectPoints(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto pts =
        geo::project_points(d.cloud, d.velo_to_image, d.cam.rect_size.x(), d.cam.rect_size.y());
    benchmark::DoNotOptimize(pts);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, d.cloud.size()));
}
BENCHMARK(BM_ProjectPoints)->Unit(benchmark::kMicrosecond);

void BM_MakeRectifyMap(benchmark::State& st) {
  const BenchData& d = data();
  const AllocScope mem;
  for (auto _ : st) {
    auto map = geo::make_rectify_map(d.cam);
    benchmark::DoNotOptimize(map);
  }
  mem.report(st);
  st.SetItemsProcessed(scaled(st, static_cast<std::uint64_t>(d.cam.rect_size.x()) *
                                      static_cast<std::uint64_t>(d.cam.rect_size.y())));
}
BENCHMARK(BM_MakeRectifyMap)->Unit(benchmark::kMillisecond);

void BM_RemapBilinear(benchmark::State& st) {
  const BenchData& d = data();
  const geo::RectifyMap map = geo::make_rectify_map(d.cam);
  const AllocScope mem;
  for (auto _ : st) {
    cv::Mat out = geo::remap_bilinear(d.raw_image, map);
    benchmark::DoNotOptimize(out.data);
  }
  mem.report(st);
  st.SetItemsProcessed(
      scaled(st, static_cast<std::uint64_t>(map.width) * static_cast<std::uint64_t>(map.height)));
}
BENCHMARK(BM_RemapBilinear)->Unit(benchmark::kMillisecond);

/// Reference point: OpenCV's SIMD remap on the same map (not used by the library).
void BM_RemapOpenCv(benchmark::State& st) {
  const BenchData& d = data();
  const geo::RectifyMap map = geo::make_rectify_map(d.cam);
  // NOLINTBEGIN(cppcoreguidelines-pro-type-const-cast)
  const cv::Mat mx(map.height, map.width, CV_32FC1, const_cast<float*>(map.map_x.data()));
  const cv::Mat my(map.height, map.width, CV_32FC1, const_cast<float*>(map.map_y.data()));
  // NOLINTEND(cppcoreguidelines-pro-type-const-cast)
  cv::Mat out;
  for (auto _ : st) {
    cv::remap(d.raw_image, out, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    benchmark::DoNotOptimize(out.data);
  }
  st.SetItemsProcessed(
      scaled(st, static_cast<std::uint64_t>(map.width) * static_cast<std::uint64_t>(map.height)));
}
BENCHMARK(BM_RemapOpenCv)->Unit(benchmark::kMillisecond);

}  // namespace
}  // namespace rs::bench
