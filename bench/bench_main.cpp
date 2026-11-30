#include <sys/resource.h>

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <new>

#include <benchmark/benchmark.h>
#include <fmt/format.h>

#include "alloc_counter.hpp"
#include "bench_data.hpp"

namespace {
std::atomic<std::uint64_t> g_count{0};
std::atomic<std::uint64_t> g_bytes{0};
}  // namespace

namespace rs::bench {
std::uint64_t allocation_count() noexcept { return g_count.load(std::memory_order_relaxed); }
std::uint64_t allocated_bytes() noexcept { return g_bytes.load(std::memory_order_relaxed); }
}  // namespace rs::bench

// Counting replacements of the global (non-aligned) allocation functions.
void* operator new(std::size_t n) {
  g_count.fetch_add(1, std::memory_order_relaxed);
  g_bytes.fetch_add(n, std::memory_order_relaxed);
  if (void* p = std::malloc(n == 0 ? 1 : n)) {  // NOLINT(*-no-malloc, *-owning-memory)
    return p;
  }
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return ::operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }  // NOLINT(*-no-malloc, *-owning-memory)
void operator delete(void* p, std::size_t /*n*/) noexcept {
  std::free(p);  // NOLINT(*-no-malloc, *-owning-memory)
}
void operator delete[](void* p) noexcept { std::free(p); }  // NOLINT(*-no-malloc, *-owning-memory)
void operator delete[](void* p, std::size_t /*n*/) noexcept {
  std::free(p);  // NOLINT(*-no-malloc, *-owning-memory)
}

int main(int argc, char** argv) {
  try {
    benchmark::Initialize(&argc, argv);
    if (benchmark::ReportUnrecognizedArguments(argc, argv)) {
      return 1;
    }
    const rs::bench::BenchData& d = rs::bench::data();
    fmt::print(stderr, "data: {} ({} points per sweep, image {}x{})\n", d.source, d.cloud.size(),
               d.raw_image.cols, d.raw_image.rows);
    benchmark::RunSpecifiedBenchmarks();
    benchmark::Shutdown();
    rusage ru{};
    getrusage(RUSAGE_SELF, &ru);
    fmt::print(stderr, "peak RSS: {:.1f} MB\n", static_cast<double>(ru.ru_maxrss) / 1024.0);
    return 0;
  } catch (const std::exception& e) {
    fmt::print(stderr, "error: {}\n", e.what());
    return 1;
  }
}
