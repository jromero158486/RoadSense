#include "can.hpp"

#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>

#include <fmt/format.h>
#include <spdlog/spdlog.h>

#include "cli.hpp"
#include "roadsense/io/drive.hpp"
#include "roadsense/io/oxts.hpp"

namespace rs::app {
namespace fs = std::filesystem;
using Json = nlohmann::json;

namespace {

std::int64_t error_total(const rs_ecu_stats_t& st) {
  return static_cast<std::int64_t>(st.unknown_id) + st.crc_errors + st.repeated + st.lost_frames +
         st.wrong_sequence + st.timeouts + st.range_errors + st.gradient_errors +
         st.queue_overflows + st.fault_entries;
}

Json stats_json(const rs_ecu_stats_t& st) {
  return Json{{"frames_rx", static_cast<std::int64_t>(st.frames_rx)},
              {"crc_errors", static_cast<std::int64_t>(st.crc_errors)},
              {"repeated", static_cast<std::int64_t>(st.repeated)},
              {"lost_frames", static_cast<std::int64_t>(st.lost_frames)},
              {"wrong_sequence", static_cast<std::int64_t>(st.wrong_sequence)},
              {"timeouts", static_cast<std::int64_t>(st.timeouts)},
              {"range_errors", static_cast<std::int64_t>(st.range_errors)},
              {"gradient_errors", static_cast<std::int64_t>(st.gradient_errors)},
              {"queue_overflows", static_cast<std::int64_t>(st.queue_overflows)},
              {"fault_entries", static_cast<std::int64_t>(st.fault_entries)},
              {"errors_total", error_total(st)}};
}

std::string hex32(std::uint32_t v) { return fmt::format("0x{:08X}", v); }

}  // namespace

Json can_json(const veh::BusLog& log, const veh::BusLog& campaign, std::uint32_t seed) {
  const veh::CleanReport clean = veh::analyse_clean(log);
  Json signals = Json::object();
  for (std::size_t s = 0; s < veh::kSignalCount; ++s) {
    signals[veh::signal_name(s)] = Json{{"samples", clean.decode_error[s].samples},
                                        {"max_abs_error", clean.decode_error[s].max_abs},
                                        {"rms_error", clean.decode_error[s].rms},
                                        {"filter_max_abs_error", clean.filter_error[s].max_abs},
                                        {"filter_rms_error", clean.filter_error[s].rms}};
  }
  const veh::FaultyLog faulty = veh::inject_faults(campaign, {.seed = seed});
  const veh::FaultReport fr = veh::analyse_faults(faulty);
  Json kinds = Json::object();
  for (std::size_t k = 0; k < veh::kFaultKindCount; ++k) {
    kinds[veh::to_string(static_cast<veh::FaultKind>(k))] =
        Json{{"injected", fr.by_kind[k].injected}, {"detected", fr.by_kind[k].detected}};
  }
  return Json{
      {"cycles", log.reference.size()},
      {"frames", log.frames.size()},
      {"clean",
       Json{{"steps", static_cast<std::int64_t>(clean.replay.steps)},
            {"steps_all_valid", clean.steps_all_valid},
            {"valid_ratio", clean.replay.steps == 0 ? 0.0
                                                    : static_cast<double>(clean.steps_all_valid) /
                                                          static_cast<double>(clean.replay.steps)},
            {"checksum", hex32(clean.replay.checksum)},
            {"stats", stats_json(clean.replay.stats)},
            {"signals", std::move(signals)}}},
      {"faults", Json{{"seed", static_cast<std::int64_t>(seed)},
                      {"campaign_cycles", campaign.reference.size()},
                      {"frames", faulty.frames.size()},
                      {"injected", fr.injected},
                      {"detected", fr.detected},
                      {"detection_rate", fr.injected == 0 ? 0.0
                                                          : static_cast<double>(fr.detected) /
                                                                static_cast<double>(fr.injected)},
                      {"recovered", fr.recovered},
                      {"steps_not_valid", fr.steps_not_valid},
                      {"checksum", hex32(fr.replay.checksum)},
                      {"stats", stats_json(fr.replay.stats)},
                      {"by_kind", std::move(kinds)}}}};
}

int run_can(std::span<const std::string_view> args) {
  fs::path dir;
  fs::path json_path;
  fs::path candump_path;
  fs::path faulty_candump_path;
  fs::path c_array_path;
  fs::path faulty_c_array_path;
  std::uint32_t seed = 1;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    const bool has_value = i + 1 < args.size();
    if (a == "--json" && has_value) {
      json_path = std::string(args[++i]);
    } else if (a == "--candump" && has_value) {
      candump_path = std::string(args[++i]);
    } else if (a == "--faulty-candump" && has_value) {
      faulty_candump_path = std::string(args[++i]);
    } else if (a == "--c-array" && has_value) {
      c_array_path = std::string(args[++i]);
    } else if (a == "--faulty-c-array" && has_value) {
      faulty_c_array_path = std::string(args[++i]);
    } else if (a == "--seed" && has_value) {
      const auto value = parse_number<std::uint32_t>(args[++i]);
      if (!value) {
        spdlog::error("--seed expects an unsigned integer");
        return 2;
      }
      seed = *value;
    } else if (dir.empty() && !a.starts_with("--")) {
      dir = std::string(a);
    } else {
      spdlog::error("unexpected argument '{}'", a);
      return 2;
    }
  }
  if (dir.empty()) {
    spdlog::error("can: DRIVE_DIR is required");
    return 2;
  }
  const auto drive = io::open_drive(dir);
  if (!drive) {
    spdlog::error("{}", drive.error().describe());
    return 1;
  }
  const auto oxts = io::read_oxts_sensor(drive->dir / "oxts");
  if (!oxts) {
    spdlog::error("{}", oxts.error().describe());
    return 1;
  }
  const auto bus = veh::encode_oxts(*oxts);
  if (!bus) {
    spdlog::error("{}", bus.error().describe());
    return 1;
  }
  const auto campaign = veh::encode_oxts(veh::ping_pong(*oxts, veh::kFaultCampaignMinSpanS));
  if (!campaign) {
    spdlog::error("{}", campaign.error().describe());
    return 1;
  }
  const veh::FaultyLog faulty = veh::inject_faults(*campaign, {.seed = seed});
  bool ok = true;
  if (!candump_path.empty()) {
    ok = write_text(candump_path, veh::to_candump(bus->frames, bus->t0_ns)) && ok;
  }
  if (!faulty_candump_path.empty()) {
    ok = write_text(faulty_candump_path, veh::to_candump(faulty.frames, bus->t0_ns)) && ok;
  }
  if (!c_array_path.empty()) {
    ok = write_text(c_array_path, veh::to_c_array(bus->frames)) && ok;
  }
  if (!faulty_c_array_path.empty()) {
    ok = write_text(faulty_c_array_path, veh::to_c_array(faulty.frames)) && ok;
  }
  const std::string text = can_json(*bus, *campaign, seed).dump(2) + '\n';
  if (json_path.empty()) {
    std::fputs(text.c_str(), stdout);
  } else {
    ok = write_text(json_path, text) && ok;
  }
  return ok ? 0 : 1;
}

}  // namespace rs::app
