#pragma once

#include <span>
#include <string_view>

namespace rs::app {

/// `roadsense metrics EXTRACT_DIR [--out FILE] [--stride N]`: runs every pipeline stage on a drive
/// and writes one machine-readable JSON document (consumed by tools/rsverify).
int run_metrics(std::span<const std::string_view> args);

}  // namespace rs::app
