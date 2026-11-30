#include "roadsense/io/drive.hpp"

#include <algorithm>
#include <array>
#include <set>

#include <fmt/format.h>

#include "roadsense/io/image.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/text.hpp"
#include "roadsense/io/timestamps.hpp"
#include "roadsense/io/velodyne.hpp"

namespace rs::io {
namespace fs = std::filesystem;

namespace {

constexpr std::array<std::string_view, 6> kSensors = {"image_00", "image_01", "image_02",
                                                      "image_03", "oxts",     "velodyne_points"};

/// Checks that data/ contains exactly <0..n-1>.<ext> and nothing else of that extension.
Status check_data_files(const SensorStream& s) {
  const fs::path data = s.dir / "data";
  std::error_code ec;
  if (!fs::is_directory(data, ec)) {
    return make_error(ErrorCode::kMissing, "missing data/ folder", s.dir.string());
  }
  std::set<std::string> names;
  for (const auto& e : fs::directory_iterator(data, ec)) {
    if (e.is_regular_file() && e.path().extension() == "." + s.extension) {
      names.insert(e.path().filename().string());
    }
  }
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (names.erase(frame_file_name(i, s.extension)) == 0) {
      return make_error(ErrorCode::kMissing,
                        fmt::format("{} timestamps but data/{} is missing", s.size(),
                                    frame_file_name(i, s.extension)),
                        s.dir.string());
    }
  }
  if (!names.empty()) {
    return make_error(
        ErrorCode::kInconsistent,
        fmt::format("{} data file(s) without a timestamp, first: {}", names.size(), *names.begin()),
        s.dir.string());
  }
  return {};
}

std::string detect_extension(const fs::path& data_dir, std::string_view sensor) {
  if (sensor.starts_with("image_")) {
    return "png";
  }
  if (sensor == "oxts") {
    return "txt";
  }
  const fs::path first_bin = data_dir / frame_file_name(0, "bin");
  return fs::exists(first_bin) ? "bin" : "txt";
}

}  // namespace

fs::path SensorStream::file(std::size_t index) const {
  return dir / "data" / frame_file_name(index, extension);
}

const SensorStream* Drive::find(std::string_view sensor) const {
  const auto it = std::find_if(streams.begin(), streams.end(),
                               [&](const SensorStream& s) { return s.name == sensor; });
  return it == streams.end() ? nullptr : &*it;
}

Result<Drive> open_drive(const fs::path& drive_dir) {
  std::error_code ec;
  const fs::path dir = fs::weakly_canonical(drive_dir, ec);
  if (ec || !fs::is_directory(dir)) {
    return make_error(ErrorCode::kIo, "drive folder does not exist", drive_dir.string());
  }
  Drive drive;
  drive.dir = dir;
  drive.date_dir = dir.parent_path();
  const std::string folder = dir.filename().string();
  if (folder.ends_with("_sync")) {
    drive.kind = DriveKind::kSync;
    drive.name = folder.substr(0, folder.size() - 5);
  } else if (folder.ends_with("_extract")) {
    drive.kind = DriveKind::kExtract;
    drive.name = folder.substr(0, folder.size() - 8);
  } else {
    return make_error(ErrorCode::kInvalidArgument, "drive folder must end in _sync or _extract",
                      dir.string());
  }
  for (const std::string_view sensor : kSensors) {
    const fs::path sdir = dir / sensor;
    if (!fs::is_directory(sdir)) {
      continue;
    }
    SensorStream s;
    s.name = std::string(sensor);
    s.dir = sdir;
    s.extension = detect_extension(sdir / "data", sensor);
    auto stamps = read_timestamps(sdir / "timestamps.txt");
    if (!stamps) {
      return stamps.error();
    }
    s.stamps = std::move(*stamps);
    if (sensor == "velodyne_points") {
      for (auto [file, out] : {std::pair{"timestamps_start.txt", &s.sweep_start},
                               std::pair{"timestamps_end.txt", &s.sweep_end}}) {
        if (!fs::exists(sdir / file)) {
          continue;
        }
        auto t = read_timestamps(sdir / file);
        if (!t) {
          return t.error();
        }
        if (t->size() != s.size()) {
          return make_error(
              ErrorCode::kInconsistent,
              fmt::format("{} has {} lines, timestamps.txt has {}", file, t->size(), s.size()),
              sdir.string());
        }
        *out = std::move(*t);
      }
    }
    if (Status st = check_data_files(s); !st) {
      return st.error();
    }
    drive.streams.push_back(std::move(s));
  }
  if (drive.streams.empty()) {
    return make_error(ErrorCode::kMissing, "no sensor folders found", dir.string());
  }
  return drive;
}

ValidationReport validate_drive(const Drive& drive, const std::optional<KittiCalibration>& calib,
                                const ValidationOptions& opts) {
  ValidationReport report;
  const std::size_t stride = std::max<std::size_t>(1, opts.stride);
  PointCloud cloud;
  for (const SensorStream& s : drive.streams) {
    SensorSummary sum;
    sum.name = s.name;
    sum.frames = s.size();
    if (s.size() >= 2) {
      std::vector<double> dts;
      dts.reserve(s.size() - 1);
      for (std::size_t i = 1; i < s.size(); ++i) {
        dts.push_back(seconds_between(s.stamps[i - 1], s.stamps[i]));
      }
      sum.duration_s = seconds_between(s.stamps.front(), s.stamps.back());
      sum.rate_hz = static_cast<double>(s.size() - 1) / sum.duration_s;
      sum.min_dt_s = *std::min_element(dts.begin(), dts.end());
      sum.max_dt_s = *std::max_element(dts.begin(), dts.end());
      std::vector<double> sorted = dts;
      std::nth_element(sorted.begin(),
                       sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2),
                       sorted.end());
      const double median = sorted[sorted.size() / 2];
      std::size_t gaps = 0;
      for (std::size_t i = 0; i < dts.size(); ++i) {
        if (dts[i] > opts.gap_factor * median) {
          if (gaps++ == 0) {
            report.warnings.push_back(
                fmt::format("{}: gap of {:.4f} s ({:.1f}x median period) before frame {}", s.name,
                            dts[i], dts[i] / median, i + 1));
          }
        }
      }
      if (gaps > 1) {
        report.warnings.push_back(fmt::format("{}: {} gaps in total", s.name, gaps));
      }
    }
    if (!s.sweep_start.empty() && !s.sweep_end.empty()) {
      for (std::size_t i = 0; i < s.size(); ++i) {
        if (!(s.sweep_start[i] < s.stamps[i] && s.stamps[i] < s.sweep_end[i])) {
          report.issues.push_back(make_error(
              ErrorCode::kInconsistent,
              fmt::format("sweep {}: expected start < timestamp < end", i), s.dir.string()));
          break;
        }
      }
    }

    ImageExpectation expect;
    if (s.name.starts_with("image_")) {
      const auto cam_index = static_cast<std::size_t>(s.name.back() - '0');
      expect.channels = cam_index >= 2 ? 3 : 1;
      if (calib && cam_index < 4 && calib->cam_to_cam.cameras.at(cam_index)) {
        const CameraCalib& cam = *calib->cam_to_cam.cameras.at(cam_index);
        const Eigen::Vector2i size = drive.kind == DriveKind::kSync ? cam.rect_size : cam.size;
        expect.width = size.x();
        expect.height = size.y();
      } else if (calib) {
        report.warnings.push_back(fmt::format("{}: no calibration for this camera", s.name));
      }
    }
    for (std::size_t i = 0; i < s.size(); i += stride) {
      const fs::path f = s.file(i);
      Status st;
      if (s.name.starts_with("image_")) {
        auto img = read_image(f, expect);
        if (!img) {
          st = img.error();
        }
      } else if (s.name == "oxts") {
        auto p = read_oxts_file(f);
        if (!p) {
          st = p.error();
        }
      } else if (s.extension == "bin") {
        st = read_velodyne_bin(f, cloud);
        sum.points += cloud.size();
      } else {
        auto c = read_velodyne_txt(f);
        if (c) {
          sum.points += c->size();
        } else {
          st = c.error();
        }
      }
      ++sum.files_checked;
      if (!st) {
        report.issues.push_back(st.error());
      }
    }
    report.sensors.push_back(sum);
  }
  return report;
}

std::string format_report(const Drive& drive, const ValidationReport& report) {
  std::string out = fmt::format("{} ({})\n", drive.dir.string(),
                                drive.kind == DriveKind::kSync ? "sync" : "extract");
  out += fmt::format("{:<16} {:>7} {:>8} {:>9} {:>9} {:>9} {:>9} {:>12}\n", "sensor", "frames",
                     "checked", "dur [s]", "rate[Hz]", "min dt", "max dt", "points");
  for (const auto& s : report.sensors) {
    out += fmt::format("{:<16} {:>7} {:>8} {:>9.3f} {:>9.3f} {:>9.4f} {:>9.4f} {:>12}\n", s.name,
                       s.frames, s.files_checked, s.duration_s, s.rate_hz, s.min_dt_s, s.max_dt_s,
                       s.points);
  }
  for (const auto& w : report.warnings) {
    out += "warning: " + w + "\n";
  }
  for (const auto& e : report.issues) {
    out += "error: " + e.describe() + "\n";
  }
  out += report.ok() ? "OK\n" : fmt::format("FAILED ({} issue(s))\n", report.issues.size());
  return out;
}

}  // namespace rs::io
