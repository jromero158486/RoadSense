#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "roadsense/core/result.hpp"
#include "roadsense/core/time.hpp"
#include "roadsense/io/calibration.hpp"

namespace rs::io {

enum class DriveKind { kSync, kExtract };

/// One sensor folder of a KITTI drive (image_0x, oxts or velodyne_points).
struct SensorStream {
  std::string name;
  std::filesystem::path dir;
  std::vector<Timestamp> stamps;       // timestamps.txt
  std::vector<Timestamp> sweep_start;  // velodyne_points/timestamps_start.txt (may be empty)
  std::vector<Timestamp> sweep_end;    // velodyne_points/timestamps_end.txt (may be empty)
  std::string extension;               // "png", "txt" or "bin"
  [[nodiscard]] std::filesystem::path file(std::size_t index) const;
  [[nodiscard]] std::size_t size() const noexcept { return stamps.size(); }
};

struct Drive {
  std::filesystem::path dir;  // .../2011_09_26/2011_09_26_drive_0001_sync
  std::filesystem::path date_dir;
  std::string name;  // 2011_09_26_drive_0001
  DriveKind kind = DriveKind::kSync;
  std::vector<SensorStream> streams;
  [[nodiscard]] const SensorStream* find(std::string_view sensor) const;
};

/// Opens a drive folder: infers sync/extract from the "_sync"/"_extract" suffix, reads every
/// timestamps file, and checks that data/ holds exactly files 0000000000 .. N-1 for N timestamps.
/// Only sensors that exist are loaded; at least one is required. Does not parse data files.
[[nodiscard]] Result<Drive> open_drive(const std::filesystem::path& drive_dir);

struct SensorSummary {
  std::string name;
  std::size_t frames = 0;
  std::size_t files_checked = 0;
  double duration_s = 0.0;
  double rate_hz = 0.0;
  double min_dt_s = 0.0;
  double max_dt_s = 0.0;
  std::size_t points = 0;  // Velodyne only: total points over the checked sweeps
};

struct ValidationOptions {
  /// Parse every data file. When false, only every `stride`-th file is parsed.
  std::size_t stride = 1;
  /// A gap larger than this multiple of the median period is reported (dropped frames).
  double gap_factor = 1.5;
};

struct ValidationReport {
  std::vector<SensorSummary> sensors;
  std::vector<Error> issues;  // every problem found, not just the first
  std::vector<std::string> warnings;
  [[nodiscard]] bool ok() const noexcept { return issues.empty(); }
};

/// Parses data files of every stream with the format readers, checks image sizes against the
/// calibration (unrectified S_xx for extract, S_rect_xx for sync), Velodyne sweep timestamps
/// (start < mid < end), and timing gaps. Collects all issues.
[[nodiscard]] ValidationReport validate_drive(const Drive& drive,
                                              const std::optional<KittiCalibration>& calib,
                                              const ValidationOptions& opts = {});

[[nodiscard]] std::string format_report(const Drive& drive, const ValidationReport& report);

}  // namespace rs::io
