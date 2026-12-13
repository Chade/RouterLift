#include "Validation.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>

namespace RouterLift {

namespace {

bool isFinitePositive(float v) {
    return std::isfinite(v) && v > 0.0f;
}

bool isFiniteNonNegative(float v) {
    return std::isfinite(v) && v >= 0.0f;
}

template <typename AxisCfg>
void validateAxisMotionAndLimits(const AxisCfg& axis,
                                 const char* label,
                                 ValidationResult& res) {
    const std::string prefix = std::string(label) + ".";

    if (axis.stepsPerRev == 0) {
        res.addError(prefix + "stepsPerRev must be > 0");
    }
    if (axis.microsteps == 0) {
        res.addError(prefix + "microsteps must be > 0");
    }
    if (!isFinitePositive(axis.gearRatio)) {
        res.addError(prefix + "gearRatio must be > 0");
    }
    if (!isFinitePositive(axis.mmPerRev)) {
        res.addError(prefix + "mmPerRev must be > 0");
    }
    if (!isFinitePositive(axis.jogVelocityMmS)) {
        res.addError(prefix + "jogVelocityMmS must be > 0");
    }
    if (!isFinitePositive(axis.moveVelocityMmS)) {
        res.addError(prefix + "moveVelocityMmS must be > 0");
    }
    if (!isFinitePositive(axis.accelMmS2)) {
        res.addError(prefix + "accelMmS2 must be > 0");
    }
    if (!isFinitePositive(axis.decelMmS2)) {
        res.addError(prefix + "decelMmS2 must be > 0");
    }
    if (!isFinitePositive(axis.fastStopDecelMmS2)) {
        res.addError(prefix + "fastStopDecelMmS2 must be > 0");
    }

    if (!std::isfinite(axis.minMm) || !std::isfinite(axis.maxMm) || axis.minMm >= axis.maxMm) {
        res.addError(prefix + "minMm must be < maxMm");
    } else if (!std::isfinite(axis.toolChangeMm) ||
               axis.toolChangeMm < axis.minMm ||
               axis.toolChangeMm > axis.maxMm) {
        res.addError(prefix + "toolChangeMm must be within [minMm, maxMm]");
    }

    if (!isFiniteNonNegative(axis.backlash.overshootMm)) {
        res.addError(prefix + "backlash.overshootMm must be >= 0");
    }
    if (axis.backlash.approachDir != 1 && axis.backlash.approachDir != -1) {
        res.addError(prefix + "backlash.approachDir must be 1 or -1");
    }

    if (!isFinitePositive(axis.homing.fastVelocityMmS)) {
        res.addError(prefix + "homing.fastVelocityMmS must be > 0");
    }
    if (!isFinitePositive(axis.homing.slowVelocityMmS)) {
        res.addError(prefix + "homing.slowVelocityMmS must be > 0");
    }
    if (!isFinitePositive(axis.homing.retractMm)) {
        res.addError(prefix + "homing.retractMm must be > 0");
    }
    if (!isFiniteNonNegative(axis.homing.backoffMm)) {
        res.addError(prefix + "homing.backoffMm must be >= 0");
    }
    if (!isFiniteNonNegative(axis.homing.maxTravelMm)) {
        res.addError(prefix + "homing.maxTravelMm must be >= 0");
    }
    if (!std::isfinite(axis.homing.homePosMm)) {
        res.addError(prefix + "homing.homePosMm must be finite");
    }
}

struct PinDescriptor {
    const char* name;
    int8_t pin;
    bool required;
};

void validatePinMap(const SystemConfig& cfg, ValidationResult& res) {
    const PinMapConfig& p = cfg.pins;
    const PinDescriptor entries[] = {
        {"lift_step",         p.liftStep,        true},
        {"lift_dir",          p.liftDir,         true},
        {"lift_enable",       p.liftEnable,      false},
        {"lift_endstop_min",  p.liftEndstopMin,  true},
        {"lift_endstop_max",  p.liftEndstopMax,  true},
        {"fence_step",        p.fenceStep,       true},
        {"fence_dir",         p.fenceDir,        true},
        {"fence_enable",      p.fenceEnable,     false},
        {"fence_endstop_min", p.fenceEndstopMin, true},
        {"fence_endstop_max", p.fenceEndstopMax, cfg.fence.hasMaxEndstop},
        {"oled_sda",          p.oledSda,         true},
        {"oled_scl",          p.oledScl,         true},
        {"encoder_a",         p.encoderA,        true},
        {"encoder_b",         p.encoderB,        true},
        {"encoder_sw",        p.encoderSw,       true},
        {"btn_menu_back",     p.btnMenuBack,     true},
        {"btn_axis_swap",     p.btnAxisSwap,     false},
        {"btn_zero",          p.btnZero,         false},
        {"estop",             p.estop,           true},
        {"probe",             p.probe,           true},
        {"spindle_run",       p.spindleRun,      true},
        {"led_menu_back",     p.ledMenuBack,     false},
        {"led_axis_swap",     p.ledAxisSwap,     false},
        {"led_status",        p.ledStatus,       false},
        {"led_status_fault",  p.ledStatusFault,  false},
        {"led_zero",          p.ledZero,         false},
        {"led_onboard_rgb",   p.ledOnboardRgb,   false}
    };

    std::array<const char*, 49> usedBy {};
    usedBy.fill(nullptr);

    for (const auto& entry : entries) {
        if (entry.pin == PIN_UNASSIGNED) {
            if (entry.required) {
                res.addError(std::string("pins.") + entry.name + " is required");
            }
            continue;
        }
        if (!isValidEsp32S3N16R8Pin(entry.pin)) {
            res.addError(std::string("pins.") + entry.name + " is invalid/reserved on ESP32-S3 N16R8");
            continue;
        }

        const size_t idx = static_cast<size_t>(entry.pin);
        if (usedBy[idx] != nullptr) {
            const bool allowedSharedEnable =
                (std::strcmp(entry.name, "fence_enable") == 0 &&
                 std::strcmp(usedBy[idx], "lift_enable") == 0);
            if (!allowedSharedEnable) {
                res.addError(std::string("pins.") + entry.name + " conflicts with pins." + usedBy[idx]);
            }
        } else {
            usedBy[idx] = entry.name;
        }
    }
}

template <typename AxisCfg>
void sanitizeAxisMotionAndLimits(AxisCfg& axis, const AxisCfg& defaults) {
    if (axis.stepsPerRev == 0) axis.stepsPerRev = defaults.stepsPerRev;
    if (axis.microsteps == 0) axis.microsteps = defaults.microsteps;
    if (!isFinitePositive(axis.gearRatio)) axis.gearRatio = defaults.gearRatio;
    if (!isFinitePositive(axis.mmPerRev)) axis.mmPerRev = defaults.mmPerRev;
    if (!isFinitePositive(axis.jogVelocityMmS)) axis.jogVelocityMmS = defaults.jogVelocityMmS;
    if (!isFinitePositive(axis.moveVelocityMmS)) axis.moveVelocityMmS = defaults.moveVelocityMmS;
    if (!isFinitePositive(axis.accelMmS2)) axis.accelMmS2 = defaults.accelMmS2;
    if (!isFinitePositive(axis.decelMmS2)) axis.decelMmS2 = defaults.decelMmS2;
    if (!isFinitePositive(axis.fastStopDecelMmS2)) axis.fastStopDecelMmS2 = defaults.fastStopDecelMmS2;

    if (!std::isfinite(axis.minMm) || !std::isfinite(axis.maxMm) || axis.minMm >= axis.maxMm) {
        axis.minMm = defaults.minMm;
        axis.maxMm = defaults.maxMm;
    }
    if (!std::isfinite(axis.toolChangeMm)) {
        axis.toolChangeMm = defaults.toolChangeMm;
    }
    axis.toolChangeMm = std::clamp(axis.toolChangeMm, axis.minMm, axis.maxMm);

    if (!isFiniteNonNegative(axis.backlash.overshootMm)) {
        axis.backlash.overshootMm = defaults.backlash.overshootMm;
    }
    if (axis.backlash.approachDir != 1 && axis.backlash.approachDir != -1) {
        axis.backlash.approachDir = defaults.backlash.approachDir;
    }

    if (!isFinitePositive(axis.homing.fastVelocityMmS)) {
        axis.homing.fastVelocityMmS = defaults.homing.fastVelocityMmS;
    }
    if (!isFinitePositive(axis.homing.slowVelocityMmS)) {
        axis.homing.slowVelocityMmS = defaults.homing.slowVelocityMmS;
    }
    if (!isFinitePositive(axis.homing.retractMm)) {
        axis.homing.retractMm = defaults.homing.retractMm;
    }
    if (!isFiniteNonNegative(axis.homing.backoffMm)) {
        axis.homing.backoffMm = defaults.homing.backoffMm;
    }
    if (!isFiniteNonNegative(axis.homing.maxTravelMm)) {
        axis.homing.maxTravelMm = defaults.homing.maxTravelMm;
    }
    if (!std::isfinite(axis.homing.homePosMm)) {
        axis.homing.homePosMm = defaults.homing.homePosMm;
    }
}

} // namespace

std::string trimName(const std::string& raw) {
    size_t start = 0;
    while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start]))) {
        ++start;
    }
    size_t end = raw.size();
    while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1]))) {
        --end;
    }
    return raw.substr(start, end - start);
}

ValidationResult validateConfig(const SystemConfig& cfg) {
    ValidationResult res;

    if (cfg.schemaVersion == 0 || cfg.schemaVersion > SystemConfig::CURRENT_SCHEMA_VERSION) {
        res.addError("schemaVersion unsupported");
    }

    // UI
    if (cfg.ui.menuExitHoldMs < 200 || cfg.ui.menuExitHoldMs > 5000) {
        res.addError("ui.menuExitHoldMs must be in [200, 5000]");
    }
    if (cfg.ui.toastDurationMs < 200 || cfg.ui.toastDurationMs > 10000) {
        res.addError("ui.toastDurationMs must be in [200, 10000]");
    }
    if (!isFinitePositive(cfg.ui.coarseStepMm)) {
        res.addError("ui.coarseStepMm must be > 0");
    }
    if (!isFinitePositive(cfg.ui.fineStepMm)) {
        res.addError("ui.fineStepMm must be > 0");
    }
    if (!isFinitePositive(cfg.ui.ultrafineStepMm)) {
        res.addError("ui.ultrafineStepMm must be > 0");
    }
    if (isFinitePositive(cfg.ui.coarseStepMm) &&
        isFinitePositive(cfg.ui.fineStepMm) &&
        cfg.ui.fineStepMm > cfg.ui.coarseStepMm) {
        res.addError("ui.fineStepMm must be <= ui.coarseStepMm");
    }
    if (isFinitePositive(cfg.ui.fineStepMm) &&
        isFinitePositive(cfg.ui.ultrafineStepMm) &&
        cfg.ui.ultrafineStepMm > cfg.ui.fineStepMm) {
        res.addError("ui.ultrafineStepMm must be <= ui.fineStepMm");
    }

    // Indicators
    if (cfg.indicators.brightnessPct > 100) {
        res.addError("indicators.brightnessPct must be <= 100");
    }
    if (cfg.indicators.blinkSlowMs < 100) {
        res.addError("indicators.blinkSlowMs must be >= 100");
    }
    if (cfg.indicators.blinkFastMs < 50) {
        res.addError("indicators.blinkFastMs must be >= 50");
    }

    // Lift & Fence common checks
    validateAxisMotionAndLimits(cfg.lift, "lift", res);
    validateAxisMotionAndLimits(cfg.fence, "fence", res);

    // Fence-specific geometry & endstop consistency
    if (cfg.fence.dirSign != 1 && cfg.fence.dirSign != -1) {
        res.addError("fence.dirSign must be 1 or -1");
    }
    if (!std::isfinite(cfg.fence.spindleCenterMachMm)) {
        res.addError("fence.spindleCenterMachMm must be finite");
    }
    if (std::isfinite(cfg.fence.minMm) && std::isfinite(cfg.fence.maxMm) &&
        cfg.fence.minMm < cfg.fence.maxMm) {
        if (!std::isfinite(cfg.fence.probePosMm) ||
            cfg.fence.probePosMm < cfg.fence.minMm ||
            cfg.fence.probePosMm > cfg.fence.maxMm) {
            res.addError("fence.probePosMm must be within [fence.minMm, fence.maxMm]");
        }
        if (!std::isfinite(cfg.fence.safePosMm) ||
            cfg.fence.safePosMm < cfg.fence.minMm ||
            cfg.fence.safePosMm > cfg.fence.maxMm) {
            res.addError("fence.safePosMm must be within [fence.minMm, fence.maxMm]");
        }
    }
    if (!cfg.fence.hasMaxEndstop &&
        (cfg.fence.homing.strategy == HomingStrategy::MinThenMax ||
         cfg.fence.homing.strategy == HomingStrategy::MaxThenMin)) {
        res.addError("fence.homing.strategy cannot use dual-endstop mode without fence.hasMaxEndstop");
    }

    // Probe
    if (!std::isfinite(cfg.probe.offsetMm)) {
        res.addError("probe.offsetMm must be finite");
    }
    if (std::isfinite(cfg.lift.minMm) && std::isfinite(cfg.lift.maxMm) &&
        cfg.lift.minMm < cfg.lift.maxMm) {
        if (!std::isfinite(cfg.probe.liftStartMm) ||
            cfg.probe.liftStartMm < cfg.lift.minMm ||
            cfg.probe.liftStartMm > cfg.lift.maxMm) {
            res.addError("probe.liftStartMm must be within [lift.minMm, lift.maxMm]");
        }
    }
    if (!isFinitePositive(cfg.probe.fastSpeedMmS)) {
        res.addError("probe.fastSpeedMmS must be > 0");
    }
    if (!isFinitePositive(cfg.probe.slowSpeedMmS)) {
        res.addError("probe.slowSpeedMmS must be > 0");
    }
    if (!isFinitePositive(cfg.probe.backoffMm)) {
        res.addError("probe.backoffMm must be > 0");
    }
    if (!isFiniteNonNegative(cfg.probe.retractMm)) {
        res.addError("probe.retractMm must be >= 0");
    }

    // Wi-Fi
    if (cfg.wifi.apSsid.empty() || cfg.wifi.apSsid.size() > 32) {
        res.addError("wifi.apSsid length must be 1..32");
    }
    if (!cfg.wifi.apPassword.empty() &&
        (cfg.wifi.apPassword.size() < 8 || cfg.wifi.apPassword.size() > 63)) {
        res.addError("wifi.apPassword must be empty (open) or 8..63 characters");
    }
    if (cfg.wifi.staSsid.size() > 32) {
        res.addError("wifi.staSsid length must be <= 32");
    }
    if (cfg.wifi.staPassword.size() > 63) {
        res.addError("wifi.staPassword length must be <= 63");
    }

    validatePinMap(cfg, res);
    return res;
}

void sanitizeConfig(SystemConfig& cfg) {
    const SystemConfig defaults = SystemConfig::makeDefaults();

    if (cfg.schemaVersion == 0 || cfg.schemaVersion > SystemConfig::CURRENT_SCHEMA_VERSION) {
        cfg.schemaVersion = SystemConfig::CURRENT_SCHEMA_VERSION;
    }

    // UI
    cfg.ui.menuExitHoldMs = std::clamp<uint32_t>(cfg.ui.menuExitHoldMs, 200, 5000);
    cfg.ui.toastDurationMs = std::clamp<uint32_t>(cfg.ui.toastDurationMs, 200, 10000);
    if (!isFinitePositive(cfg.ui.coarseStepMm)) cfg.ui.coarseStepMm = defaults.ui.coarseStepMm;
    if (!isFinitePositive(cfg.ui.fineStepMm)) cfg.ui.fineStepMm = defaults.ui.fineStepMm;
    if (!isFinitePositive(cfg.ui.ultrafineStepMm)) cfg.ui.ultrafineStepMm = defaults.ui.ultrafineStepMm;
    if (cfg.ui.fineStepMm > cfg.ui.coarseStepMm) cfg.ui.fineStepMm = cfg.ui.coarseStepMm;
    if (cfg.ui.ultrafineStepMm > cfg.ui.fineStepMm) cfg.ui.ultrafineStepMm = cfg.ui.fineStepMm;

    // Indicators
    if (cfg.indicators.brightnessPct > 100) cfg.indicators.brightnessPct = 100;
    if (cfg.indicators.blinkSlowMs < 100) cfg.indicators.blinkSlowMs = defaults.indicators.blinkSlowMs;
    if (cfg.indicators.blinkFastMs < 50) cfg.indicators.blinkFastMs = defaults.indicators.blinkFastMs;

    // Lift & Fence
    sanitizeAxisMotionAndLimits(cfg.lift, defaults.lift);
    sanitizeAxisMotionAndLimits(cfg.fence, defaults.fence);

    if (cfg.fence.dirSign != 1 && cfg.fence.dirSign != -1) {
        cfg.fence.dirSign = defaults.fence.dirSign;
    }
    if (!std::isfinite(cfg.fence.spindleCenterMachMm)) {
        cfg.fence.spindleCenterMachMm = defaults.fence.spindleCenterMachMm;
    }
    if (!std::isfinite(cfg.fence.probePosMm)) {
        cfg.fence.probePosMm = defaults.fence.probePosMm;
    }
    cfg.fence.probePosMm = std::clamp(cfg.fence.probePosMm, cfg.fence.minMm, cfg.fence.maxMm);

    if (!std::isfinite(cfg.fence.safePosMm)) {
        cfg.fence.safePosMm = defaults.fence.safePosMm;
    }
    cfg.fence.safePosMm = std::clamp(cfg.fence.safePosMm, cfg.fence.minMm, cfg.fence.maxMm);

    if (!cfg.fence.hasMaxEndstop &&
        (cfg.fence.homing.strategy == HomingStrategy::MinThenMax ||
         cfg.fence.homing.strategy == HomingStrategy::MaxThenMin)) {
        cfg.fence.homing.strategy = HomingStrategy::Min;
    }

    // Probe
    if (!std::isfinite(cfg.probe.offsetMm)) cfg.probe.offsetMm = defaults.probe.offsetMm;
    if (!std::isfinite(cfg.probe.liftStartMm)) cfg.probe.liftStartMm = defaults.probe.liftStartMm;
    cfg.probe.liftStartMm = std::clamp(cfg.probe.liftStartMm, cfg.lift.minMm, cfg.lift.maxMm);
    if (!isFinitePositive(cfg.probe.fastSpeedMmS)) cfg.probe.fastSpeedMmS = defaults.probe.fastSpeedMmS;
    if (!isFinitePositive(cfg.probe.slowSpeedMmS)) cfg.probe.slowSpeedMmS = defaults.probe.slowSpeedMmS;
    if (!isFinitePositive(cfg.probe.backoffMm)) cfg.probe.backoffMm = defaults.probe.backoffMm;
    if (!isFiniteNonNegative(cfg.probe.retractMm)) cfg.probe.retractMm = defaults.probe.retractMm;

    // Wi-Fi
    if (cfg.wifi.apSsid.empty() || cfg.wifi.apSsid.size() > 32) {
        cfg.wifi.apSsid = defaults.wifi.apSsid;
    }
    if (!cfg.wifi.apPassword.empty() &&
        (cfg.wifi.apPassword.size() < 8 || cfg.wifi.apPassword.size() > 63)) {
        cfg.wifi.apPassword = defaults.wifi.apPassword;
    }
    if (cfg.wifi.staSsid.size() > 32) {
        cfg.wifi.staSsid.resize(32);
    }
    if (cfg.wifi.staPassword.size() > 63) {
        cfg.wifi.staPassword.resize(63);
    }

    ValidationResult pinCheck;
    validatePinMap(cfg, pinCheck);
    if (!pinCheck.ok) {
        cfg.pins = defaults.pins;
        if (cfg.fence.hasMaxEndstop && cfg.pins.fenceEndstopMax == PIN_UNASSIGNED) {
            cfg.pins.fenceEndstopMax = 18;
        }
    }
}

bool isValidEsp32S3N16R8Pin(int8_t pin) {
    if (pin < 0 || pin > 48) {
        return false;
    }
    // Boot strapping pins: 0, 45, 46
    if (pin == 0 || pin == 45 || pin == 46) {
        return false;
    }
    // Native USB: 19, 20; Non-existent: 22..25; Flash + Octal PSRAM: 26..37; UART0: 43, 44
    if ((pin >= 19 && pin <= 20) ||
        (pin >= 22 && pin <= 37) ||
        (pin >= 43 && pin <= 44)) {
        return false;
    }
    return true;
}

ValidationResult validateTool(const ToolEntry& tool) {
    ValidationResult res;
    const std::string trimmed = trimName(tool.name);
    if (trimmed.empty() || trimmed.size() > MAX_NAME_LEN) {
        res.addError("tool name must be 1..32 characters");
    }
    if (!std::isfinite(tool.diameterMm) || tool.diameterMm <= 0.0f || tool.diameterMm > 200.0f) {
        res.addError("tool diameterMm must be in (0, 200]");
    }
    return res;
}

ValidationResult validatePreset(const PresetEntry& preset) {
    ValidationResult res;
    const std::string trimmed = trimName(preset.name);
    if (trimmed.empty() || trimmed.size() > MAX_NAME_LEN) {
        res.addError("preset name must be 1..32 characters");
    }
    if (!std::isfinite(preset.positionMm)) {
        res.addError("preset positionMm must be finite");
    }
    return res;
}

} // namespace RouterLift
