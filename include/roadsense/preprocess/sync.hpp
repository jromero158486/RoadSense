#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"
#include "roadsense/io/drive.hpp"

namespace rs::pre {

/// Index of the timestamp in `sorted` closest to `t` (ties go to the earlier one).
[[nodiscard]] std::optional<std::size_t> nearest_index(std::span<const Timestamp> sorted,
                                                       Timestamp t) noexcept;

struct StreamTimes {
  std::string name;
  std::span<const Timestamp> stamps;  // strictly increasing
  std::int64_t tolerance_ns = 50'000'000;
};

struct SyncOptions {
  /// Drop reference frames where any stream has no sample within its tolerance
  /// (the KITTI *_sync folders only contain complete frames).
  bool require_all = true;
  /// A stream sample may be used by at most one reference frame; the closer one wins.
  bool one_to_one = true;
};

struct SyncedFrame {
  std::size_t reference_index = 0;
  std::vector<std::optional<std::size_t>> match;  // per stream
  std::vector<std::int64_t> residual_ns;          // stream time - reference time
};

struct StreamSyncStats {
  std::string name;
  std::size_t matched = 0;
  std::size_t unmatched = 0;  // reference frames with no sample within tolerance
  double mean_abs_residual_ms = 0.0;
  double max_abs_residual_ms = 0.0;
};

struct SyncResult {
  std::vector<SyncedFrame> frames;
  std::vector<StreamSyncStats> stats;
  std::size_t reference_frames = 0;
  std::size_t dropped_frames = 0;
};

/// Nearest-neighbour association of every stream to the reference clock.
[[nodiscard]] Result<SyncResult> synchronize(std::span<const Timestamp> reference,
                                             std::span<const StreamTimes> streams,
                                             const SyncOptions& opts = {});

/// KITTI-style sync of an *_extract drive: reference = image_00 trigger times, every other
/// sensor matched to it (OXTS within 5 ms, cameras/LiDAR within 50 ms).
[[nodiscard]] Result<SyncResult> synchronize_drive(const io::Drive& extract,
                                                   std::vector<std::string>& stream_names,
                                                   const SyncOptions& opts = {});

/// How our association compares with an official *_sync folder of the same drive. Official
/// timestamps are copied verbatim from the extract, so each one is mapped back to its extract
/// index by exact equality.
struct SyncComparison {
  std::size_t official_frames = 0;
  std::size_t ours_frames = 0;
  std::size_t common_frames = 0;          // same image_00 extract index in both
  std::size_t identical_frames = 0;       // every stream picks the same extract index
  std::vector<std::string> names;         // compared streams
  std::vector<std::size_t> stream_agree;  // per stream, over common frames
  std::size_t official_unmapped = 0;      // official timestamps not found in the extract
};

[[nodiscard]] Result<SyncComparison> compare_with_official(
    const io::Drive& extract, const io::Drive& official, const SyncResult& ours,
    const std::vector<std::string>& stream_names);

}  // namespace rs::pre
