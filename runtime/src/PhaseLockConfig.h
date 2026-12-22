// SPDX-License-Identifier: MPL-2.0

#pragma once

#include "Config.h"
#include "PhaseLock.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace oxrsys::phase_lock
{

// The phase lock's settings from the settings file (read when streaming starts).
inline Settings FromConfig(const ConfigValues& config)
{
    Settings settings;
    settings.targetNs = static_cast<int64_t>(std::llround(static_cast<double>(config.phaseSyncTargetMs) * 1.0e6));
    // The target adapts between 1 and 5 ms, or around a target set outside that range.
    settings.minTargetNs = std::min<int64_t>(settings.minTargetNs, settings.targetNs);
    settings.maxTargetNs = std::max<int64_t>(settings.maxTargetNs, settings.targetNs);
    // phase_margin_extra_us: aim that much above the adapted target (pictures decoded earlier, latency + as much).
    settings.targetExtraNs = static_cast<int64_t>(config.phaseMarginExtraUs) * 1000;
    // phase_sync_target_fixed: the target stays at phase_sync_target_ms (no adaptation).
    settings.targetFixed = config.phaseSyncTargetFixed;
    // phase_sync_late_limit_us: a picture whose frame began later than this after its deadline gives no phase.
    settings.maxLateNs = static_cast<int64_t>(config.phaseSyncLateLimitUs) * 1000;
    return settings;
}

} // namespace oxrsys::phase_lock
