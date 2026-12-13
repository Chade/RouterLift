#pragma once

#include <algorithm>
#include <cmath>

#include "../storage/Types.hpp"

namespace RouterLift {

/// 1-step or 2-step overshoot move plan in machine coordinates.
struct BacklashMovePlan {
    bool needsPreApproach = false;
    float preApproachMachMm = 0.0f;
    float finalMachMm = 0.0f;
};

/// Plans backlash-compensated approach toward targetMachMm without exceeding [minMachMm, maxMachMm].
inline BacklashMovePlan planBacklashMove(float currentMachMm,
                                         float targetMachMm,
                                         float minMachMm,
                                         float maxMachMm,
                                         const BacklashConfig& cfg) {
    BacklashMovePlan plan;
    plan.finalMachMm = std::clamp(targetMachMm, minMachMm, maxMachMm);

    if (!cfg.enabled || cfg.overshootMm <= 0.0f) {
        return plan;
    }

    const float delta = plan.finalMachMm - currentMachMm;
    if (std::fabs(delta) < 1e-5f) {
        return plan;
    }

    const float approachDir = (cfg.approachDir >= 0) ? 1.0f : -1.0f;
    // Only pre-overshoot when moving opposite to the preferred approach direction.
    if ((delta * approachDir) < 0.0f) {
        const float pre = std::clamp(plan.finalMachMm - (approachDir * cfg.overshootMm),
                                     minMachMm, maxMachMm);
        if (std::fabs(pre - plan.finalMachMm) > 1e-4f) {
            plan.needsPreApproach = true;
            plan.preApproachMachMm = pre;
        }
    }

    return plan;
}

} // namespace RouterLift
