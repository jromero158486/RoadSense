#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include <nlohmann/json.hpp>

#include "roadsense/vehicle/can_bus.hpp"

namespace rs::app {

nlohmann::json can_json(const veh::BusLog& log, const veh::BusLog& campaign, std::uint32_t seed);
int run_can(std::span<const std::string_view> args);

}  // namespace rs::app
