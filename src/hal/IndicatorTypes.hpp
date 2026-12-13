#pragma once

#include <algorithm>
#include <cstdint>

#include "../storage/Types.hpp"

namespace RouterLift {

/// Logical discrete indicator LED channels (pushbutton + panel LEDs).
enum class LedId : uint8_t {
    MenuBack = 0,
    AxisSwap = 1,
    Status = 2,
    StatusFault = 3,
    Zero = 4,
    Count = 5
};

/// Non-blocking visual patterns for discrete indicator LEDs.
enum class LedPattern : uint8_t {
    Off = 0,
    SolidOn,
    SlowBlink,
    FastBlink,
    Pulse
};

struct RgbColor {
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
};

/// Computes an 8-bit PWM duty (0..255) for the given pattern, timestamp, and IndicatorConfig.
inline uint8_t evaluateLedDuty(LedPattern pattern, uint32_t nowMs, const IndicatorConfig& cfg) {
    const uint8_t pct = std::min<uint8_t>(cfg.brightnessPct, 100);
    const uint8_t maxDuty = static_cast<uint8_t>((static_cast<uint16_t>(pct) * 255U) / 100U);
    if (maxDuty == 0) {
        return 0;
    }

    switch (pattern) {
        case LedPattern::Off:
            return 0;

        case LedPattern::SolidOn:
            return maxDuty;

        case LedPattern::SlowBlink: {
            const uint32_t period = (cfg.blinkSlowMs >= 100U) ? cfg.blinkSlowMs : 600U;
            return ((nowMs % period) < (period / 2U)) ? maxDuty : 0U;
        }

        case LedPattern::FastBlink: {
            const uint32_t period = (cfg.blinkFastMs >= 50U) ? cfg.blinkFastMs : 150U;
            return ((nowMs % period) < (period / 2U)) ? maxDuty : 0U;
        }

        case LedPattern::Pulse: {
            constexpr uint32_t kPulsePeriodMs = 1200U;
            const uint32_t phase = nowMs % kPulsePeriodMs;
            const uint32_t half = kPulsePeriodMs / 2U;
            const uint32_t tri = (phase < half) ? phase : (kPulsePeriodMs - phase);
            // Oscillate smoothly between 15% and 100% of maxDuty.
            const uint16_t minDuty = (maxDuty * 15U) / 100U;
            const uint16_t span = maxDuty - minDuty;
            return static_cast<uint8_t>(minDuty + (span * tri) / half);
        }
    }
    return 0;
}

} // namespace RouterLift
