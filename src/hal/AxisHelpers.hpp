#pragma once

#include <algorithm>
#include <cmath>

#include "../storage/Types.hpp"

namespace RouterLift {

/// Clamps homing backoff distance to >= 0.0 mm (0.0 mm = stay on switch).
inline float clampHomingBackoffMm(float backoffMm) {
    if (!std::isfinite(backoffMm) || backoffMm < 0.0f) {
        return 0.0f;
    }
    return backoffMm;
}

/// Returns true when a relative move distance is effectively zero.
/// LinearAxis::run(LinearAxisTask) treats moveRelative && position == 0.0f as constant velocity mode,
/// so zero-distance jogs must return early instead of submitting a task.
inline bool isZeroRelativeDistance(float distanceMm) {
    return !std::isfinite(distanceMm) || std::fabs(distanceMm) < 1e-6f;
}

/// Returns true if Lift and Fence share a single hardware enable GPIO.
inline bool usesSharedEnablePin(const PinMapConfig& pins) {
    return pins.liftEnable >= 0 && pins.liftEnable == pins.fenceEnable;
}

struct CalibratedAxisRange {
    float minMm = 0.0f;
    float maxMm = 0.0f;
    float posMm = 0.0f;
};

/// Shifts a calibrated [min, max] range and current position so max == 0.0 mm and min == -(max - min).
inline CalibratedAxisRange normalizeMaxZeroRange(float currentMinMm,
                                                 float currentMaxMm,
                                                 float currentPosMm) {
    const float travel = currentMaxMm - currentMinMm;
    if (!std::isfinite(travel) || !(travel > 0.0f)) {
        return {currentMinMm, currentMaxMm, currentPosMm};
    }
    return {-travel, 0.0f, currentPosMm - currentMaxMm};
}

} // namespace RouterLift
