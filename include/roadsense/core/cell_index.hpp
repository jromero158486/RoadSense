#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace rs {

/// Open-addressing (linear probing) map from a 64-bit voxel key to a dense id assigned in
/// insertion order. Flat arrays instead of std::unordered_map's per-node allocations; used by the
/// voxel grid and the nearest-neighbour cell lookup.
class CellIndex {
 public:
  static constexpr std::uint32_t kNone = 0xFFFFFFFFU;

  explicit CellIndex(std::size_t expected_cells = 16) {
    rehash(std::bit_ceil(std::max<std::size_t>(16, 2 * expected_cells)));
    keys_.reserve(expected_cells);
  }

  /// {id, true} for a new key, {existing id, false} otherwise.
  std::pair<std::uint32_t, bool> insert(std::uint64_t key) {
    if (2 * (keys_.size() + 1) > slots_.size()) {
      rehash(2 * slots_.size());
    }
    for (std::size_t i = mix(key) & mask_;; i = (i + 1) & mask_) {
      Slot& s = slots_[i];
      if (s.id == kNone) {
        s = {key, static_cast<std::uint32_t>(keys_.size())};
        keys_.push_back(key);
        return {s.id, true};
      }
      if (s.key == key) {
        return {s.id, false};
      }
    }
  }

  [[nodiscard]] std::uint32_t find(std::uint64_t key) const noexcept {
    for (std::size_t i = mix(key) & mask_;; i = (i + 1) & mask_) {
      const Slot& s = slots_[i];
      if (s.id == kNone || s.key == key) {
        return s.id;
      }
    }
  }

  [[nodiscard]] std::size_t size() const noexcept { return keys_.size(); }
  [[nodiscard]] const std::vector<std::uint64_t>& keys() const noexcept { return keys_; }

 private:
  struct Slot {
    std::uint64_t key = 0;
    std::uint32_t id = kNone;
  };

  static std::size_t mix(std::uint64_t k) noexcept {  // murmur3 fmix64
    k ^= k >> 33U;
    k *= 0xff51afd7ed558ccdULL;
    k ^= k >> 33U;
    k *= 0xc4ceb9fe1a85ec53ULL;
    k ^= k >> 33U;
    return static_cast<std::size_t>(k);
  }

  void rehash(std::size_t capacity) {
    slots_.assign(capacity, Slot{});
    mask_ = capacity - 1;
    for (std::size_t id = 0; id < keys_.size(); ++id) {
      std::size_t i = mix(keys_[id]) & mask_;
      while (slots_[i].id != kNone) {
        i = (i + 1) & mask_;
      }
      slots_[i] = {keys_[id], static_cast<std::uint32_t>(id)};
    }
  }

  std::vector<Slot> slots_;
  std::vector<std::uint64_t> keys_;
  std::size_t mask_ = 0;
};

}  // namespace rs
