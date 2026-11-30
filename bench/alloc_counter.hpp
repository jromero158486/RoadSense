#pragma once

#include <atomic>
#include <cstdint>

#include <benchmark/benchmark.h>

namespace rs::bench {

/// Totals updated by the global operator new replacement in bench_main.cpp.
std::uint64_t allocation_count() noexcept;
std::uint64_t allocated_bytes() noexcept;

/// st.iterations() * n as the int64 that SetItemsProcessed / SetBytesProcessed expect.
inline std::int64_t scaled(const benchmark::State& st, std::uint64_t n) {
  return static_cast<std::int64_t>(static_cast<std::uint64_t>(st.iterations()) * n);
}

/// Measures heap traffic over the benchmark loop and reports it per iteration.
class AllocScope {
 public:
  AllocScope() : count0_(allocation_count()), bytes0_(allocated_bytes()) {}

  void report(benchmark::State& st) const {
    const auto it = static_cast<double>(st.iterations());
    st.counters["allocs/iter"] = static_cast<double>(allocation_count() - count0_) / it;
    st.counters["heapMB/iter"] = static_cast<double>(allocated_bytes() - bytes0_) / it / 1e6;
  }

 private:
  std::uint64_t count0_;
  std::uint64_t bytes0_;
};

}  // namespace rs::bench
