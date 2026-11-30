#include "metrics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <spdlog/spdlog.h>
#include <nlohmann/json.hpp>

#include "can.hpp"
#include "cli.hpp"
#include "roadsense/geometry/evaluation.hpp"
#include "roadsense/geometry/projection.hpp"
#include "roadsense/geometry/rig.hpp"
#include "roadsense/io/calibration.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/io/oxts.hpp"
#include "roadsense/player/session.hpp"
#include "roadsense/preprocess/filters.hpp"
#include "roadsense/preprocess/sync.hpp"
#include "roadsense/preprocess/trajectory.hpp"

namespace rs::app {
namespace {

namespace fs = std::filesystem;
using Json = nlohmann::json;

Json error_json(const Error& e) {
  return Json{{"error", e.describe()}, {"code", to_string(e.code)}};
}

Json validation_json(const io::Drive& d, const std::optional<io::KittiCalibration>& calib,
                     std::size_t stride) {
  const io::ValidationReport r = io::validate_drive(d, calib, {.stride = stride});
  Json sensors = Json::array();
  for (const io::SensorSummary& s : r.sensors) {
    sensors.push_back(Json{{"name", s.name},
                           {"frames", s.frames},
                           {"files_checked", s.files_checked},
                           {"rate_hz", s.rate_hz},
                           {"max_dt_s", s.max_dt_s},
                           {"points", s.points}});
  }
  Json issues = Json::array();
  for (const Error& e : r.issues) {
    issues.push_back(e.describe());
  }
  return Json{{"ok", r.ok()},
              {"issue_count", r.issues.size()},
              {"warning_count", r.warnings.size()},
              {"issues", std::move(issues)},
              {"sensors", std::move(sensors)}};
}

Json sync_json(const io::Drive& extract, const std::optional<io::Drive>& official) {
  std::vector<std::string> names;
  const auto sync = pre::synchronize_drive(extract, names);
  if (!sync) {
    return error_json(sync.error());
  }
  Json streams = Json::array();
  double worst_ms = 0.0;
  for (const pre::StreamSyncStats& st : sync->stats) {
    worst_ms = std::max(worst_ms, st.max_abs_residual_ms);
    streams.push_back(Json{{"name", st.name},
                           {"matched", st.matched},
                           {"unmatched", st.unmatched},
                           {"mean_abs_residual_ms", st.mean_abs_residual_ms},
                           {"max_abs_residual_ms", st.max_abs_residual_ms}});
  }
  Json out = Json{{"reference_frames", sync->reference_frames},
                  {"synced_frames", sync->frames.size()},
                  {"dropped_frames", sync->dropped_frames},
                  {"max_abs_residual_ms", worst_ms},
                  {"streams", std::move(streams)}};
  if (official) {
    const auto cmp = pre::compare_with_official(extract, *official, *sync, names);
    if (cmp) {
      out["official"] = Json{{"official_frames", cmp->official_frames},
                             {"common_frames", cmp->common_frames},
                             {"identical_frames", cmp->identical_frames},
                             {"unmapped", cmp->official_unmapped},
                             {"all_identical", cmp->identical_frames == cmp->official_frames &&
                                                   cmp->official_unmapped == 0}};
    } else {
      out["official"] = error_json(cmp.error());
    }
  } else {
    out["official"] = Json();
  }
  return out;
}

Json trajectory_json(std::span<const io::OxtsSample> oxts, const pre::Trajectory& enu) {
  const auto merc = pre::trajectory_from_oxts(
      oxts, {.projection = pre::Projection::kKittiMercator, .origin = std::nullopt});
  if (!merc) {
    return error_json(merc.error());
  }
  double max_merc = 0.0;
  for (std::size_t i = 0; i < enu.size(); ++i) {
    max_merc =
        std::max(max_merc, (enu.poses()[i].position - merc->poses()[i].position).head<2>().norm());
  }
  const pre::Trajectory dr = pre::dead_reckon(oxts, enu);
  return Json{
      {"packets", enu.size()},
      {"duration_s", seconds_between(enu.poses().front().t, enu.poses().back().t)},
      {"path_length_m", enu.path_length_m()},
      {"dead_reckon_drift_m", (dr.poses().back().position - enu.poses().back().position).norm()},
      {"mercator_max_diff_m", max_merc},
      {"gnss_outliers", pre::detect_position_outliers(enu, 1.0).size()}};
}

Json rectification_json(const io::Drive& extract, const io::Drive& official, const geo::Rig& rig) {
  Json cams = Json::array();
  double worst = 0.0;
  for (int cam = 0; cam < 4; ++cam) {
    if (!rig.has_camera(cam) || extract.find(fmt::format("image_0{}", cam)) == nullptr ||
        official.find(fmt::format("image_0{}", cam)) == nullptr) {
      continue;
    }
    const auto r = geo::check_rectification(extract, official, rig, cam, 0);
    if (!r) {
      cams.push_back(
          Json{{"error", r.error().describe()}, {"code", to_string(r.error().code)}, {"cam", cam}});
      continue;
    }
    worst = std::max(worst, r->mae);
    cams.push_back(Json{{"cam", cam},
                        {"mae", r->mae},
                        {"mae_without_distortion", r->mae_without_distortion},
                        {"valid_pixels", r->valid_pixels}});
  }
  return Json{{"max_mae", worst}, {"cameras", std::move(cams)}};
}

Json projection_json(const io::Drive& official, const geo::Rig& rig) {
  const auto cloud = geo::read_sweep(official, 0);
  const io::SensorStream* img = official.find("image_02");
  if (!cloud || img == nullptr || !rig.has_camera(2)) {
    return cloud ? Json{{"error", "no image_02 / camera 2"}} : error_json(cloud.error());
  }
  const io::CameraCalib& c = rig.camera(2);
  const auto pts =
      geo::project_points(*cloud, *rig.velo_to_image(2), c.rect_size.x(), c.rect_size.y());
  return Json{{"sweep_points", cloud->size()},
              {"in_image", pts.size()},
              {"in_image_fraction", cloud->empty() ? 0.0
                                                   : static_cast<double>(pts.size()) /
                                                         static_cast<double>(cloud->size())}};
}

Json deskew_json(const io::Drive& extract, const geo::Rig& rig, const pre::Trajectory& traj,
                 std::size_t stride) {
  const std::size_t sweeps = extract.find("velodyne_points")->size();
  const std::size_t gap = std::min<std::size_t>(5, std::max<std::size_t>(sweeps, 2) - 1);
  const auto dk = geo::check_deskew(extract, rig, traj, {.stride = stride, .gap = gap});
  if (!dk) {
    return error_json(dk.error());
  }
  return Json{{"pairs", dk->pairs},
              {"gap", gap},
              {"raw_median_m", dk->raw_median_m},
              {"deskewed_median_m", dk->deskewed_median_m},
              {"wrong_spin_median_m", dk->wrong_spin_median_m},
              {"max_correction_m", dk->max_correction_m}};
}

Json player_json(const Result<player::Session>& s, std::size_t stride) {
  if (!s) {
    return error_json(s.error());
  }
  double sum_ms = 0.0;
  double max_ms = 0.0;
  double synced_ms = 0.0;
  double index_ms = 0.0;
  std::size_t frames = 0;
  std::size_t warnings = 0;
  for (std::size_t f = 0; f < s->frame_count(); f += stride) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto a = s->load(f, true);
    if (!a) {
      return Json{
          {"error", a.error().describe()}, {"code", to_string(a.error().code)}, {"frame", f}};
    }
    const auto r = s->process(*a, {});
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (!r) {
      return Json{
          {"error", r.error().describe()}, {"code", to_string(r.error().code)}, {"frame", f}};
    }
    warnings += r->warnings.size();
    const auto b = s->associate(f, false);
    if (a->has_sweep) {
      synced_ms = std::max(synced_ms, std::abs(a->sweep_offset_ms));
    }
    if (b && b->has_sweep) {
      index_ms = std::max(index_ms, std::abs(b->sweep_offset_ms));
    }
    sum_ms += ms;
    max_ms = std::max(max_ms, ms);
    ++frames;
  }
  return Json{{"frames", s->frame_count()},
              {"frames_run", frames},
              {"warnings", warnings},
              {"mean_frame_ms", frames == 0 ? 0.0 : sum_ms / static_cast<double>(frames)},
              {"max_frame_ms", max_ms},
              {"max_sync_offset_ms", synced_ms},
              {"max_index_pairing_offset_ms", index_ms}};
}

}  // namespace

int run_metrics(std::span<const std::string_view> args) {
  fs::path dir;
  fs::path out_path;
  std::size_t stride = 10;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "--out" && i + 1 < args.size()) {
      out_path = std::string(args[++i]);
    } else if (a == "--stride" && i + 1 < args.size()) {
      const auto n = parse_number<std::size_t>(args[++i]);
      if (!n || *n == 0) {
        spdlog::error("--stride expects a positive integer");
        return 2;
      }
      stride = *n;
    } else if (dir.empty() && !a.starts_with("--")) {
      dir = std::string(a);
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return 2;
    }
  }
  if (dir.empty()) {
    spdlog::error("metrics: EXTRACT_DIR is required");
    return 2;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const auto extract = io::open_drive(dir);
  if (!extract || extract->kind != io::DriveKind::kExtract) {
    spdlog::error("{}",
                  extract ? "metrics expects an *_extract drive" : extract.error().describe());
    return 1;
  }
  std::optional<io::Drive> official;
  if (auto o = io::open_drive(extract->date_dir / (extract->name + "_sync")); o) {
    official = std::move(*o);
  }
  std::optional<io::KittiCalibration> calib;
  if (auto c = io::read_calibration(extract->date_dir); c) {
    calib = std::move(*c);
  }

  Json doc = Json::object();
  doc["schema"] = 1;
  doc["drive"] = extract->name;
  doc["extract_dir"] = extract->dir.string();
  doc["validation"] = Json{{"extract", validation_json(*extract, calib, stride)},
                           {"sync", official ? validation_json(*official, calib, stride) : Json()}};
  doc["sync"] = sync_json(*extract, official);

  const auto oxts = io::read_oxts_sensor(extract->dir / "oxts");
  std::optional<pre::Trajectory> traj;
  if (oxts) {
    auto t = pre::trajectory_from_oxts(*oxts);
    if (t) {
      traj = std::move(*t);
      doc["trajectory"] = trajectory_json(*oxts, *traj);
    } else {
      doc["trajectory"] = error_json(t.error());
    }
  } else {
    doc["trajectory"] = error_json(oxts.error());
  }

  std::optional<geo::Rig> rig;
  if (calib) {
    if (auto r = geo::Rig::from_calibration(*calib); r) {
      rig = std::move(*r);
    }
  }
  if (rig && official) {
    doc["rectification"] = rectification_json(*extract, *official, *rig);
    doc["projection"] = projection_json(*official, *rig);
  } else {
    doc["rectification"] = Json();
    doc["projection"] = Json();
  }
  doc["deskew"] = rig && traj
                      ? deskew_json(*extract, *rig, *traj, std::max<std::size_t>(stride / 2, 1))
                      : Json();
  doc["player"] = rig && traj
                      ? player_json(player::Session::open(*extract, *rig, *oxts, *traj), stride)
                      : error_json(make_error(ErrorCode::kMissing,
                                              "player needs calibration and OXTS trajectory"));
  if (oxts) {
    const auto bus = veh::encode_oxts(*oxts);
    const auto campaign = veh::encode_oxts(veh::ping_pong(*oxts, veh::kFaultCampaignMinSpanS));
    doc["can"] = bus && campaign ? can_json(*bus, *campaign, 1)
                                 : error_json(bus ? campaign.error() : bus.error());
  } else {
    doc["can"] = error_json(oxts.error());
  }
  doc["elapsed_s"] = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

  const std::string text = doc.dump(2) + '\n';
  if (out_path.empty()) {
    std::fputs(text.c_str(), stdout);
    return 0;
  }
  return write_text(out_path, text) ? 0 : 1;
}

}  // namespace rs::app
