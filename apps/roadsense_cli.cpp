#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <spdlog/spdlog.h>

#include <opencv2/imgcodecs.hpp>

#include "can.hpp"
#include "cli.hpp"
#include "metrics.hpp"
#include "roadsense/geometry/evaluation.hpp"
#include "roadsense/geometry/projection.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/io/image.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/io/velodyne.hpp"
#include "roadsense/preprocess/filters.hpp"
#include "roadsense/preprocess/sync.hpp"
#include "roadsense/preprocess/trajectory.hpp"
#include "roadsense/synth/synthetic_drive.hpp"

namespace {

constexpr const char* kUsage = R"(usage: roadsense <command> [options]

commands:
  synth --out DIR [--preset tiny|demo] [--seed N] [--sweeps N] [--drop-image02-frame N]
        write a synthetic drive in KITTI raw layout (sync + extract + ground truth)
  validate DRIVE_DIR [--stride N] [--no-calib]
        parse and validate every file of a *_sync or *_extract drive; exit 1 on any issue
  preprocess EXTRACT_DIR [--official SYNC_DIR] [--csv OUT.csv]
        time-sync an *_extract drive (compared with the official *_sync if present), build the
        OXTS ENU trajectory, and report filtering statistics
  geometry EXTRACT_DIR [--frame N] [--stride N] [--out DIR]
        calibration chain, LiDAR -> camera projection, rectification of the raw images vs the
        official *_sync images, and deskew scan-to-scan consistency; --out writes PNGs
  metrics EXTRACT_DIR [--out FILE.json] [--stride N]
        run every stage and write one JSON document of quality and timing metrics
        (input of tools/rsverify)
  can DRIVE_DIR [--json FILE] [--candump FILE] [--faulty-candump FILE]
                [--c-array FILE] [--faulty-c-array FILE] [--seed N]
        encode OXTS as a 100 Hz vehicle CAN bus (E2E counter + CRC-8), replay it clean and with
        injected faults through the C99 ECU, and report decode error and fault detection
)";

using rs::app::parse_number;

int run_synth(std::span<const std::string_view> args) {
  std::filesystem::path out;
  rs::synth::SynthConfig cfg = rs::synth::tiny_preset();
  std::optional<std::uint64_t> seed;
  std::optional<int> sweeps;
  std::optional<int> drop;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    const bool has_value = i + 1 < args.size();
    if (a == "--out" && has_value) {
      out = std::filesystem::path(std::string(args[++i]));
    } else if (a == "--preset" && has_value) {
      const std::string_view p = args[++i];
      if (p == "tiny") {
        cfg = rs::synth::tiny_preset();
      } else if (p == "demo") {
        cfg = rs::synth::demo_preset();
      } else {
        spdlog::error("unknown preset '{}'", p);
        return 2;
      }
    } else if (a == "--seed" && has_value) {
      seed = parse_number<std::uint64_t>(args[++i]);
      if (!seed) {
        spdlog::error("--seed expects an unsigned integer");
        return 2;
      }
    } else if (a == "--sweeps" && has_value) {
      sweeps = parse_number<int>(args[++i]);
      if (!sweeps) {
        spdlog::error("--sweeps expects an integer");
        return 2;
      }
    } else if (a == "--drop-image02-frame" && has_value) {
      drop = parse_number<int>(args[++i]);
      if (!drop) {
        spdlog::error("--drop-image02-frame expects an integer");
        return 2;
      }
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return 2;
    }
  }
  if (out.empty()) {
    spdlog::error("synth: --out is required");
    return 2;
  }
  if (seed) {
    cfg.seed = *seed;
  }
  if (sweeps) {
    cfg.num_sweeps = *sweeps;
  }
  if (drop) {
    cfg.drop_image_02_frame = *drop;
  }
  const auto summary = rs::synth::write_synthetic_drive(out, cfg);
  if (!summary) {
    spdlog::error("synth failed: {}", summary.error().describe());
    return 1;
  }
  spdlog::info("wrote {} (sync frames {}, extract sweeps {}, camera frames {}, oxts {})",
               summary->date_dir.string(), summary->sync_frames, summary->extract_sweeps,
               summary->extract_camera_frames, summary->extract_oxts);
  return 0;
}

int run_validate(std::span<const std::string_view> args) {
  std::filesystem::path dir;
  rs::io::ValidationOptions opts;
  bool use_calib = true;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "--stride" && i + 1 < args.size()) {
      const auto n = parse_number<std::size_t>(args[++i]);
      if (!n || *n == 0) {
        spdlog::error("--stride expects a positive integer");
        return 2;
      }
      opts.stride = *n;
    } else if (a == "--no-calib") {
      use_calib = false;
    } else if (dir.empty() && !a.starts_with("--")) {
      dir = std::filesystem::path(std::string(a));
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return 2;
    }
  }
  if (dir.empty()) {
    spdlog::error("validate: DRIVE_DIR is required");
    return 2;
  }
  const auto drive = rs::io::open_drive(dir);
  if (!drive) {
    fmt::print("error: {}\nFAILED\n", drive.error().describe());
    return 1;
  }
  std::optional<rs::io::KittiCalibration> calib;
  if (use_calib) {
    auto c = rs::io::read_calibration(drive->date_dir);
    if (!c) {
      fmt::print("error: {}\nFAILED\n", c.error().describe());
      return 1;
    }
    calib = std::move(*c);
  }
  const auto report = rs::io::validate_drive(*drive, calib, opts);
  fmt::print("{}", rs::io::format_report(*drive, report));
  return report.ok() ? 0 : 1;
}

double stddev_of_diff(std::span<const double> x) {
  if (x.size() < 3) {
    return 0.0;
  }
  double mean = 0.0;
  for (std::size_t i = 1; i < x.size(); ++i) {
    mean += x[i] - x[i - 1];
  }
  mean /= static_cast<double>(x.size() - 1);
  double var = 0.0;
  for (std::size_t i = 1; i < x.size(); ++i) {
    const double d = x[i] - x[i - 1] - mean;
    var += d * d;
  }
  return std::sqrt(var / static_cast<double>(x.size() - 2));
}

int run_preprocess(std::span<const std::string_view> args) {
  namespace fs = std::filesystem;
  fs::path dir;
  fs::path official_dir;
  fs::path csv;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "--official" && i + 1 < args.size()) {
      official_dir = std::string(args[++i]);
    } else if (a == "--csv" && i + 1 < args.size()) {
      csv = std::string(args[++i]);
    } else if (dir.empty() && !a.starts_with("--")) {
      dir = std::string(a);
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return 2;
    }
  }
  if (dir.empty()) {
    spdlog::error("preprocess: EXTRACT_DIR is required");
    return 2;
  }
  const auto drive = rs::io::open_drive(dir);
  if (!drive) {
    fmt::print("error: {}\n", drive.error().describe());
    return 1;
  }
  if (drive->kind != rs::io::DriveKind::kExtract) {
    fmt::print("error: preprocess expects an *_extract drive\n");
    return 1;
  }
  if (official_dir.empty()) {
    const fs::path sibling = drive->date_dir / (drive->name + "_sync");
    if (fs::is_directory(sibling)) {
      official_dir = sibling;
    }
  }

  // Time synchronisation.
  std::vector<std::string> names;
  const auto sync = rs::pre::synchronize_drive(*drive, names);
  if (!sync) {
    fmt::print("error: {}\n", sync.error().describe());
    return 1;
  }
  fmt::print("time sync (reference image_00): {} reference frames, {} synced, {} dropped\n",
             sync->reference_frames, sync->frames.size(), sync->dropped_frames);
  fmt::print("  {:<16} {:>8} {:>10} {:>14} {:>13}\n", "stream", "matched", "unmatched",
             "mean|dt| [ms]", "max|dt| [ms]");
  for (const auto& st : sync->stats) {
    fmt::print("  {:<16} {:>8} {:>10} {:>14.3f} {:>13.3f}\n", st.name, st.matched, st.unmatched,
               st.mean_abs_residual_ms, st.max_abs_residual_ms);
  }
  if (!official_dir.empty()) {
    const auto official = rs::io::open_drive(official_dir);
    if (!official) {
      fmt::print("error: {}\n", official.error().describe());
      return 1;
    }
    const auto cmp = rs::pre::compare_with_official(*drive, *official, *sync, names);
    if (!cmp) {
      fmt::print("error: {}\n", cmp.error().describe());
      return 1;
    }
    fmt::print("  vs official {}: official {}, ours {}, common {}, identical {}, unmapped {}\n",
               official->name + "_sync", cmp->official_frames, cmp->ours_frames, cmp->common_frames,
               cmp->identical_frames, cmp->official_unmapped);
    for (std::size_t k = 0; k < cmp->names.size(); ++k) {
      fmt::print("    {:<16} same extract index in {}/{} common frames\n", cmp->names[k],
                 cmp->stream_agree[k], cmp->common_frames);
    }
  }

  // OXTS -> ENU trajectory.
  const auto oxts = rs::io::read_oxts_sensor(drive->dir / "oxts");
  if (!oxts) {
    fmt::print("error: {}\n", oxts.error().describe());
    return 1;
  }
  rs::pre::TrajectoryOptions merc_opts;
  merc_opts.projection = rs::pre::Projection::kKittiMercator;
  const auto enu = rs::pre::trajectory_from_oxts(*oxts);
  const auto merc = rs::pre::trajectory_from_oxts(*oxts, merc_opts);
  if (!enu || !merc) {
    fmt::print("error: {}\n", (enu ? merc.error() : enu.error()).describe());
    return 1;
  }
  double max_merc = 0.0;
  for (std::size_t i = 0; i < enu->size(); ++i) {
    max_merc =
        std::max(max_merc, (enu->poses()[i].position - merc->poses()[i].position).head<2>().norm());
  }
  const rs::pre::Trajectory dr = rs::pre::dead_reckon(*oxts, *enu);
  const double drift = (dr.poses().back().position - enu->poses().back().position).norm();
  const auto outliers = rs::pre::detect_position_outliers(*enu, 1.0);
  const auto& last = enu->poses().back();
  fmt::print(
      "trajectory: {} OXTS packets, {:.2f} s, path {:.2f} m, end ENU ({:.2f}, {:.2f}, {:.2f}) m\n",
      enu->size(), rs::seconds_between(enu->poses().front().t, last.t), enu->path_length_m(),
      last.position.x(), last.position.y(), last.position.z());
  fmt::print("  WGS84-ENU vs devkit Mercator: max horizontal difference {:.3f} m\n", max_merc);
  fmt::print("  velocity dead-reckoning vs GNSS: end drift {:.3f} m\n", drift);
  fmt::print("  GNSS position outliers (>1 m innovation): {}\n", outliers.size());

  // IMU filtering.
  std::vector<double> ax;
  ax.reserve(oxts->size());
  for (const auto& s : *oxts) {
    ax.push_back(s.packet.ax);
  }
  const double fs_hz =
      static_cast<double>(oxts->size() - 1) / rs::seconds_between(oxts->front().t, oxts->back().t);
  const auto lp = rs::pre::Biquad::butterworth_lowpass(5.0, fs_hz);
  if (lp) {
    const auto f = lp->apply_zero_phase(ax);
    fmt::print(
        "IMU ax: Butterworth 5 Hz zero-phase @ {:.1f} Hz, sample-to-sample std {:.4f} -> "
        "{:.4f} m/s^2\n",
        fs_hz, stddev_of_diff(ax), stddev_of_diff(f));
  }

  // LiDAR filtering (first sweep).
  const rs::io::SensorStream* velo = drive->find("velodyne_points");
  if (velo != nullptr && velo->size() > 0) {
    const auto cloud = velo->extension == "bin" ? rs::io::read_velodyne_bin(velo->file(0))
                                                : rs::io::read_velodyne_txt(velo->file(0));
    if (cloud) {
      const auto cropped = rs::pre::crop_points(*cloud, {});
      const auto vox = rs::pre::voxel_downsample(cropped, 0.2F);
      fmt::print("LiDAR sweep 0: {} points, {} after range/ego crop, {} after 0.2 m voxel grid\n",
                 cloud->size(), cropped.size(), vox ? vox->size() : 0U);
    }
  }

  if (!csv.empty()) {
    std::FILE* f = std::fopen(csv.string().c_str(), "w");
    if (f == nullptr) {
      fmt::print("error: cannot write {}\n", csv.string());
      return 1;
    }
    fmt::print(f, "t_ns,east_m,north_m,up_m,qw,qx,qy,qz,ve,vn,vu\n");
    for (const auto& p : enu->poses()) {
      const auto& q = p.world_from_imu;
      fmt::print(f, "{},{:.4f},{:.4f},{:.4f},{:.7f},{:.7f},{:.7f},{:.7f},{:.4f},{:.4f},{:.4f}\n",
                 p.t.ns, p.position.x(), p.position.y(), p.position.z(), q.w(), q.x(), q.y(), q.z(),
                 p.velocity.x(), p.velocity.y(), p.velocity.z());
    }
    std::fclose(f);
    fmt::print("wrote {}\n", csv.string());
  }
  return 0;
}

/// Depth -> BGR (near = red, far = blue) for the projection overlay.
cv::Vec3b depth_colour(float depth) {
  const float t = std::clamp((depth - 3.0F) / 47.0F, 0.0F, 1.0F);
  return {static_cast<unsigned char>(255.0F * t),
          static_cast<unsigned char>(255.0F * (1.0F - std::abs(2.0F * t - 1.0F))),
          static_cast<unsigned char>(255.0F * (1.0F - t))};
}

int run_geometry(std::span<const std::string_view> args) {
  namespace fs = std::filesystem;
  fs::path dir;
  fs::path out_dir;
  std::size_t frame = 0;
  std::size_t stride = 1;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "--frame" && i + 1 < args.size()) {
      const auto v = parse_number<std::size_t>(args[++i]);
      if (!v) {
        spdlog::error("--frame expects a non-negative integer");
        return 2;
      }
      frame = *v;
    } else if (a == "--stride" && i + 1 < args.size()) {
      const auto v = parse_number<std::size_t>(args[++i]);
      if (!v || *v == 0) {
        spdlog::error("--stride expects a positive integer");
        return 2;
      }
      stride = *v;
    } else if (a == "--out" && i + 1 < args.size()) {
      out_dir = std::string(args[++i]);
    } else if (dir.empty() && !a.starts_with("--")) {
      dir = std::string(a);
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return 2;
    }
  }
  if (dir.empty()) {
    spdlog::error("geometry: EXTRACT_DIR is required");
    return 2;
  }
  const auto extract = rs::io::open_drive(dir);
  if (!extract || extract->kind != rs::io::DriveKind::kExtract) {
    fmt::print("error: {}\n",
               extract ? "geometry expects an *_extract drive" : extract.error().describe());
    return 1;
  }
  const auto sync = rs::io::open_drive(extract->date_dir / (extract->name + "_sync"));
  if (!sync) {
    fmt::print("error: {}\n", sync.error().describe());
    return 1;
  }
  const auto calib = rs::io::read_calibration(extract->date_dir);
  if (!calib) {
    fmt::print("error: {}\n", calib.error().describe());
    return 1;
  }
  const auto rig = rs::geo::Rig::from_calibration(*calib);
  if (!rig) {
    fmt::print("error: {}\n", rig.error().describe());
    return 1;
  }
  if (!out_dir.empty()) {
    fs::create_directories(out_dir);
  }

  // Calibration chain.
  fmt::print("calibration chain (P_rect_i * R_rect_00 * Tr_velo_to_cam):\n");
  for (int cam = 0; cam < 4; ++cam) {
    if (!rig->has_camera(cam)) {
      continue;
    }
    const auto T = rig->rect_from_velo(cam);
    const Eigen::Vector3d c = T->inverse().translation();
    fmt::print("  cam {}: rectified centre in velo frame ({:+.3f}, {:+.3f}, {:+.3f}) m\n", cam,
               c.x(), c.y(), c.z());
  }

  // Rectification.
  fmt::print("rectification of extract images vs official sync frame {}:\n", frame);
  fmt::print("  {:<9} {:>8} {:>12} {:>16} {:>10}\n", "camera", "extract", "MAE [grey]",
             "MAE without D", "pixels");
  for (int cam = 0; cam < 4; ++cam) {
    if (!rig->has_camera(cam) || extract->find(fmt::format("image_0{}", cam)) == nullptr) {
      continue;
    }
    const auto r = rs::geo::check_rectification(*extract, *sync, *rig, cam, frame);
    if (!r) {
      fmt::print("  image_0{}: {}\n", cam, r.error().describe());
      continue;
    }
    fmt::print("  image_0{} {:>8} {:>12.2f} {:>16.2f} {:>10}\n", cam, r->extract_frame, r->mae,
               r->mae_without_distortion, r->valid_pixels);
    if (!out_dir.empty()) {
      cv::imwrite((out_dir / fmt::format("rectified_image_0{}.png", cam)).string(), r->rectified);
    }
  }

  // Projection.
  const auto cloud = rs::geo::read_sweep(*sync, frame);
  const rs::io::SensorStream* img_stream = sync->find("image_02");
  if (cloud && img_stream != nullptr && rig->has_camera(2) && frame < img_stream->stamps.size()) {
    const auto img = rs::io::read_image(img_stream->file(frame));
    if (img) {
      const auto pts =
          rs::geo::project_points(*cloud, *rig->velo_to_image(2), img->cols, img->rows);
      float dmin = 1e9F;
      float dmax = 0.0F;
      cv::Mat overlay = img->clone();
      for (const auto& p : pts) {
        dmin = std::min(dmin, p.depth);
        dmax = std::max(dmax, p.depth);
        const int u = static_cast<int>(p.u);
        const int v = static_cast<int>(p.v);
        for (int dv = 0; dv < 2; ++dv) {
          for (int du = 0; du < 2; ++du) {
            if (u + du < overlay.cols && v + dv < overlay.rows && overlay.channels() == 3) {
              overlay.at<cv::Vec3b>(v + dv, u + du) = depth_colour(p.depth);
            }
          }
        }
      }
      const auto raw_pts = rs::geo::project_points_raw(*cloud, *rig, 2);
      fmt::print(
          "projection of sync sweep {} ({} points) into image_02: {} in rectified image "
          "(depth {:.1f}-{:.1f} m), {} in raw image\n",
          frame, cloud->size(), pts.size(), dmin, dmax, raw_pts ? raw_pts->size() : 0U);
      if (!out_dir.empty()) {
        cv::imwrite((out_dir / "projection_image_02.png").string(), overlay);
      }
    }
  }

  // Deskew.
  const auto oxts = rs::io::read_oxts_sensor(extract->dir / "oxts");
  if (!oxts) {
    fmt::print("error: {}\n", oxts.error().describe());
    return 1;
  }
  const auto traj = rs::pre::trajectory_from_oxts(*oxts);
  if (!traj) {
    fmt::print("error: {}\n", traj.error().describe());
    return 1;
  }
  const auto dk = rs::geo::check_deskew(*extract, *rig, *traj, {.stride = stride});
  if (!dk) {
    fmt::print("error: {}\n", dk.error().describe());
    return 1;
  }
  fmt::print(
      "deskew: sweep k+5 mapped into sweep k with the OXTS trajectory, {} pairs\n"
      "  (above-ground points 3-40 m, median nearest-neighbour residual, 0.5 m gate):\n"
      "  raw {:.4f} m, deskewed {:.4f} m, wrong spin direction {:.4f} m; largest "
      "correction {:.3f} m\n",
      dk->pairs, dk->raw_median_m, dk->deskewed_median_m, dk->wrong_spin_median_m,
      dk->max_correction_m);
  return 0;
}

int run(int argc, char** argv) {
  const std::vector<std::string_view> args(argv + 1, argv + argc);
  if (args.empty() || args[0] == "-h" || args[0] == "--help") {
    fmt::print("{}", kUsage);
    return args.empty() ? 2 : 0;
  }
  const std::span<const std::string_view> rest(args.data() + 1, args.size() - 1);
  if (args[0] == "synth") {
    return run_synth(rest);
  }
  if (args[0] == "validate") {
    return run_validate(rest);
  }
  if (args[0] == "preprocess") {
    return run_preprocess(rest);
  }
  if (args[0] == "geometry") {
    return run_geometry(rest);
  }
  if (args[0] == "metrics") {
    return rs::app::run_metrics(rest);
  }
  if (args[0] == "can") {
    return rs::app::run_can(rest);
  }
  spdlog::error("unknown command '{}'", args[0]);
  fmt::print("{}", kUsage);
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::fputs("fatal: ", stderr);
    std::fputs(e.what(), stderr);
    std::fputs("\n", stderr);
    return 1;
  } catch (...) {
    std::fputs("fatal: unknown exception\n", stderr);
    return 1;
  }
}
