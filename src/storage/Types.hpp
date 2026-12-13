#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace RouterLift {

inline constexpr size_t MAX_NAME_LEN = 32;
inline constexpr size_t MAX_TOOLS = 64;
inline constexpr size_t MAX_PRESETS_PER_AXIS = 32;
inline constexpr int8_t PIN_UNASSIGNED = -1;

/// Logical motion axes controlled by RouterLift.
enum class AxisId : uint8_t {
    Lift = 0,
    Fence = 1
};

/// Homing strategies matching Stepper::Generic::Homing::Strategy.
enum class HomingStrategy : int8_t {
    MinThenMax = -2,
    Min = -1,
    Max = 1,
    MaxThenMin = 2
};

/// Wi-Fi operating modes for the configuration Web UI.
enum class WifiMode : uint8_t {
    AP = 0,
    STA = 1
};

inline const char* axisIdToString(AxisId axis) {
    return (axis == AxisId::Lift) ? "Lift" : "Fence";
}

inline const char* homingStrategyToString(HomingStrategy strategy) {
    switch (strategy) {
        case HomingStrategy::MinThenMax: return "MinThenMax";
        case HomingStrategy::Min:        return "Min";
        case HomingStrategy::Max:        return "Max";
        case HomingStrategy::MaxThenMin: return "MaxThenMin";
    }
    return "Min";
}

inline bool homingStrategyFromString(const std::string& text, HomingStrategy& out) {
    if (text == "MinThenMax") { out = HomingStrategy::MinThenMax; return true; }
    if (text == "Min")        { out = HomingStrategy::Min;        return true; }
    if (text == "Max")        { out = HomingStrategy::Max;        return true; }
    if (text == "MaxThenMin") { out = HomingStrategy::MaxThenMin; return true; }
    return false;
}

inline const char* wifiModeToString(WifiMode mode) {
    return (mode == WifiMode::STA) ? "STA" : "AP";
}

inline bool wifiModeFromString(const std::string& text, WifiMode& out) {
    if (text == "AP")  { out = WifiMode::AP;  return true; }
    if (text == "STA") { out = WifiMode::STA; return true; }
    return false;
}

/// UI interaction and jog step configuration.
struct UiConfig {
    uint32_t menuExitHoldMs = 700;
    uint32_t toastDurationMs = 2000;
    float coarseStepMm = 1.0f;
    float fineStepMm = 0.1f;
    float ultrafineStepMm = 0.01f;
};

/// Pushbutton and status indicator LED configuration.
struct IndicatorConfig {
    bool activeHigh = true;
    bool pwmEnabled = true;
    uint8_t brightnessPct = 80;
    uint32_t blinkSlowMs = 600;
    uint32_t blinkFastMs = 150;
};

/// Per-axis homing sequence parameters.
struct HomingConfig {
    HomingStrategy strategy = HomingStrategy::Min;
    float fastVelocityMmS = 15.0f;
    float slowVelocityMmS = 5.0f;
    float retractMm = 5.0f;
    float backoffMm = 10.0f;
    float maxTravelMm = 160.0f;
    float homePosMm = 0.0f;
};

/// Per-axis backlash compensation parameters.
struct BacklashConfig {
    bool enabled = true;
    float overshootMm = 1.5f;
    int8_t approachDir = 1;
    bool onJog = false;
};

/// Router Lift (Z) mechanical, limit, motion, backlash, and homing configuration.
struct LiftConfig {
    uint32_t stepsPerRev = 200;
    uint8_t microsteps = 16;
    float gearRatio = 1.0f;
    float mmPerRev = 5.0f;
    float jogVelocityMmS = 25.0f;
    float moveVelocityMmS = 30.0f;
    float accelMmS2 = 200.0f;
    float decelMmS2 = 200.0f;
    float fastStopDecelMmS2 = 1000.0f;
    float minMm = -160.0f;
    float maxMm = 0.0f;
    float toolChangeMm = -10.0f;
    BacklashConfig backlash {};
    HomingConfig homing {
        HomingStrategy::MinThenMax,
        15.0f,  // fastVelocityMmS
        5.0f,   // slowVelocityMmS
        10.0f,  // retractMm
        10.0f,  // backoffMm
        160.0f, // maxTravelMm
        0.0f    // homePosMm
    };
};

/// Router Fence (X) mechanical, geometry, limit, motion, backlash, and homing configuration.
struct FenceConfig {
    uint32_t stepsPerRev = 200;
    uint8_t microsteps = 16;
    float gearRatio = 1.0f;
    float mmPerRev = 5.0f;
    float jogVelocityMmS = 25.0f;
    float moveVelocityMmS = 30.0f;
    float accelMmS2 = 200.0f;
    float decelMmS2 = 200.0f;
    float fastStopDecelMmS2 = 1000.0f;
    bool hasMaxEndstop = false;
    float minMm = -10.0f;
    float maxMm = 150.0f;
    int8_t dirSign = 1;
    float spindleCenterMachMm = 0.0f;
    float probePosMm = 0.0f;
    float safePosMm = 50.0f;
    float toolChangeMm = 80.0f;
    BacklashConfig backlash {};
    HomingConfig homing {
        HomingStrategy::Min,
        15.0f,
        5.0f,
        10.0f,
        10.0f,
        160.0f,
        0.0f
    };
};

/// Two-stage tool-length probe configuration.
struct ProbeConfig {
    bool activeLow = false;     // NC switch to GND: closed=LOW (clear), opens=HIGH (triggered)
    bool pullUp = true;         // Internal pull-up (false => pull-down)
    uint32_t debounceMs = 15;
    float offsetMm = 19.0f;
    float liftStartMm = -30.0f;
    float fastSpeedMmS = 8.0f;
    float slowSpeedMmS = 1.5f;
    float backoffMm = 10.0f;
    float retractMm = 5.0f;
};

/// Safety input polarity, debounce, and interlock configuration.
struct SafetyConfig {
    bool estopActiveLow = false;        // NC E-Stop to GND: closed=LOW (clear), opens=HIGH (triggered)
    bool estopPullUp = true;            // Internal pull-up (false => pull-down)
    bool spindleSensorActiveLow = true; // Active-low open-collector/switch to GND by default
    bool spindleSensorPullUp = true;    // Internal pull-up (false => pull-down)
    uint32_t spindleDebounceMs = 50;
    bool blockJogWhileSpindleRunning = false;
};

/// Wi-Fi Web UI connectivity configuration.
struct WifiConfig {
    bool enabledOnBoot = false;
    WifiMode mode = WifiMode::AP;
    std::string apSsid = "RouterLift-Setup";
    std::string apPassword = "routerlift";
    std::string staSsid;
    std::string staPassword;
};

/// Configurable GPIO pinout and hardware polarity settings (default: ESP32-S3 N16R8).
struct PinMapConfig {
    // Lift stepper & endstops
    int8_t liftStep = 4;
    int8_t liftDir = 5;
    int8_t liftEnable = 6;       // PIN_UNASSIGNED (-1) to disable
    int8_t liftEndstopMin = 15;
    int8_t liftEndstopMax = 16;

    // Fence stepper & endstops
    int8_t fenceStep = 10;
    int8_t fenceDir = 11;
    int8_t fenceEnable = 6;      // Shared with liftEnable (GPIO6) to free GPIO12 for BTN_ZERO
    int8_t fenceEndstopMin = 17;
    int8_t fenceEndstopMax = PIN_UNASSIGNED; // Optional; e.g. 18 when fence.hasMaxEndstop == true

    // OLED I2C display
    int8_t oledSda = 8;
    int8_t oledScl = 9;

    // Rotary encoder & buttons
    int8_t encoderA = 1;
    int8_t encoderB = 2;
    int8_t encoderSw = 7;
    int8_t btnMenuBack = 13;
    int8_t btnAxisSwap = 14;     // Optional (-1 to disable)
    int8_t btnZero = 12;         // Dedicated Zero button (optional, -1 to disable)

    // Safety & probing inputs
    int8_t estop = 21;
    int8_t probe = 39;
    int8_t spindleRun = 40;

    // Indicator LEDs (all optional, -1 to disable)
    int8_t ledMenuBack = 41;
    int8_t ledAxisSwap = 42;
    int8_t ledStatus = 38;       // E-Stop Green status LED
    int8_t ledStatusFault = 47;  // E-Stop Red fault LED
    int8_t ledZero = 3;          // Zero button LED (GPIO3)
    int8_t ledOnboardRgb = 48;

    // Stepper driver pin polarity & endstop debounce
    bool liftStepInverse = false;
    bool liftDirInverse = false;
    bool liftEnableInverse = true;
    bool liftEndstopActiveLow = false; // NC endstops to GND: closed=LOW (clear), opens=HIGH (triggered)
    bool liftEndstopPullUp = true;
    uint32_t liftEndstopDebounceUs = 25000;

    bool fenceStepInverse = false;
    bool fenceDirInverse = false;
    bool fenceEnableInverse = true;
    bool fenceEndstopActiveLow = false; // NC endstops to GND: closed=LOW (clear), opens=HIGH (triggered)
    bool fenceEndstopPullUp = true;
    uint32_t fenceEndstopDebounceUs = 25000;
};

/// Top-level persistent configuration matching /config.json.
struct SystemConfig {
    static constexpr uint32_t CURRENT_SCHEMA_VERSION = 1;

    uint32_t schemaVersion = CURRENT_SCHEMA_VERSION;
    bool setupWizardDone = false;
    UiConfig ui {};
    IndicatorConfig indicators {};
    PinMapConfig pins {};
    LiftConfig lift {};
    FenceConfig fence {};
    ProbeConfig probe {};
    SafetyConfig safety {};
    WifiConfig wifi {};

    static SystemConfig makeDefaults() {
        return SystemConfig{};
    }
};

/// Router bit entry stored in the Tool Library (/tools.json).
struct ToolEntry {
    uint32_t id = 0;
    std::string name;
    float diameterMm = 0.0f;
};

/// Axis preset entry stored in /presets.json.
struct PresetEntry {
    std::string name;
    float positionMm = 0.0f;
};

/// Separate Lift and Fence preset lists.
struct PresetLists {
    std::vector<PresetEntry> lift;
    std::vector<PresetEntry> fence;
};

} // namespace RouterLift
