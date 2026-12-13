#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32) || __has_include(<cJSON.h>)

#include "JsonCodec.hpp"

#include <cJSON.h>
#include <cmath>
#include <limits>
#include <memory>

namespace RouterLift {

namespace {

struct CJsonDeleter {
    void operator()(cJSON* node) const {
        cJSON_Delete(node);
    }
};

struct CJsonStringDeleter {
    void operator()(char* str) const {
        cJSON_free(str);
    }
};

using CJsonPtr = std::unique_ptr<cJSON, CJsonDeleter>;
using CJsonStrPtr = std::unique_ptr<char, CJsonStringDeleter>;

std::string printJson(const cJSON* root) {
    if (!root) {
        return "{}";
    }
    CJsonStrPtr printed(cJSON_Print(root));
    if (!printed) {
        return "{}";
    }
    return std::string(printed.get());
}

void readBool(const cJSON* obj, const char* key, bool& target) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsBool(item)) {
        target = cJSON_IsTrue(item);
    }
}

void readFloat(const cJSON* obj, const char* key, float& target) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsNumber(item)) {
        target = static_cast<float>(item->valuedouble);
    }
}

void readUInt32(const cJSON* obj, const char* key, uint32_t& target) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsNumber(item)) {
        if (item->valuedouble >= 0.0 &&
            item->valuedouble <= static_cast<double>(std::numeric_limits<uint32_t>::max())) {
            target = static_cast<uint32_t>(std::llround(item->valuedouble));
        } else {
            target = 0;
        }
    }
}

void readUInt8(const cJSON* obj, const char* key, uint8_t& target) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsNumber(item)) {
        if (item->valuedouble >= 0.0 && item->valuedouble <= 255.0) {
            target = static_cast<uint8_t>(std::llround(item->valuedouble));
        } else {
            target = 255;
        }
    }
}

void readInt8(const cJSON* obj, const char* key, int8_t& target) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsNumber(item)) {
        const long long v = std::llround(item->valuedouble);
        if (v < -128) target = -128;
        else if (v > 127) target = 127;
        else target = static_cast<int8_t>(v);
    }
}

void readString(const cJSON* obj, const char* key, std::string& target) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsString(item) && item->valuestring != nullptr) {
        target = item->valuestring;
    }
}

void addHomingToObject(cJSON* parent, const HomingConfig& homing) {
    cJSON* obj = cJSON_AddObjectToObject(parent, "homing");
    if (!obj) {
        return;
    }
    cJSON_AddStringToObject(obj, "strategy", homingStrategyToString(homing.strategy));
    cJSON_AddNumberToObject(obj, "fast_velocity_mm_s", homing.fastVelocityMmS);
    cJSON_AddNumberToObject(obj, "slow_velocity_mm_s", homing.slowVelocityMmS);
    cJSON_AddNumberToObject(obj, "retract_mm", homing.retractMm);
    cJSON_AddNumberToObject(obj, "backoff_mm", homing.backoffMm);
    cJSON_AddNumberToObject(obj, "max_travel_mm", homing.maxTravelMm);
    cJSON_AddNumberToObject(obj, "home_pos_mm", homing.homePosMm);
}

void readHomingFromObject(const cJSON* parent, HomingConfig& homing) {
    const cJSON* obj = cJSON_GetObjectItemCaseSensitive(parent, "homing");
    if (!cJSON_IsObject(obj)) {
        return;
    }
    std::string strategyStr;
    readString(obj, "strategy", strategyStr);
    if (!strategyStr.empty()) {
        HomingStrategy parsed = homing.strategy;
        if (homingStrategyFromString(strategyStr, parsed)) {
            homing.strategy = parsed;
        }
    }
    readFloat(obj, "fast_velocity_mm_s", homing.fastVelocityMmS);
    readFloat(obj, "slow_velocity_mm_s", homing.slowVelocityMmS);
    readFloat(obj, "retract_mm", homing.retractMm);
    readFloat(obj, "backoff_mm", homing.backoffMm);
    readFloat(obj, "max_travel_mm", homing.maxTravelMm);
    readFloat(obj, "home_pos_mm", homing.homePosMm);
}

template <typename AxisCfg>
void addCommonAxisFields(cJSON* obj, const AxisCfg& axis) {
    cJSON_AddNumberToObject(obj, "steps_per_rev", axis.stepsPerRev);
    cJSON_AddNumberToObject(obj, "microsteps", axis.microsteps);
    cJSON_AddNumberToObject(obj, "gear_ratio", axis.gearRatio);
    cJSON_AddNumberToObject(obj, "mm_per_rev", axis.mmPerRev);
    cJSON_AddNumberToObject(obj, "jog_velocity_mm_s", axis.jogVelocityMmS);
    cJSON_AddNumberToObject(obj, "move_velocity_mm_s", axis.moveVelocityMmS);
    cJSON_AddNumberToObject(obj, "accel_mm_s2", axis.accelMmS2);
    cJSON_AddNumberToObject(obj, "decel_mm_s2", axis.decelMmS2);
    cJSON_AddNumberToObject(obj, "fast_stop_decel_mm_s2", axis.fastStopDecelMmS2);
    cJSON_AddNumberToObject(obj, "min_mm", axis.minMm);
    cJSON_AddNumberToObject(obj, "max_mm", axis.maxMm);
    cJSON_AddNumberToObject(obj, "tool_change_mm", axis.toolChangeMm);
    cJSON_AddBoolToObject(obj, "backlash_enabled", axis.backlash.enabled);
    cJSON_AddNumberToObject(obj, "backlash_overshoot_mm", axis.backlash.overshootMm);
    cJSON_AddNumberToObject(obj, "backlash_approach_dir", axis.backlash.approachDir);
    cJSON_AddBoolToObject(obj, "backlash_on_jog", axis.backlash.onJog);
}

template <typename AxisCfg>
void readCommonAxisFields(const cJSON* obj, AxisCfg& axis) {
    readUInt32(obj, "steps_per_rev", axis.stepsPerRev);
    readUInt8(obj, "microsteps", axis.microsteps);
    readFloat(obj, "gear_ratio", axis.gearRatio);
    readFloat(obj, "mm_per_rev", axis.mmPerRev);
    readFloat(obj, "jog_velocity_mm_s", axis.jogVelocityMmS);
    readFloat(obj, "move_velocity_mm_s", axis.moveVelocityMmS);
    readFloat(obj, "accel_mm_s2", axis.accelMmS2);
    readFloat(obj, "decel_mm_s2", axis.decelMmS2);
    readFloat(obj, "fast_stop_decel_mm_s2", axis.fastStopDecelMmS2);
    readFloat(obj, "min_mm", axis.minMm);
    readFloat(obj, "max_mm", axis.maxMm);
    readFloat(obj, "tool_change_mm", axis.toolChangeMm);
    readBool(obj, "backlash_enabled", axis.backlash.enabled);
    readFloat(obj, "backlash_overshoot_mm", axis.backlash.overshootMm);
    readInt8(obj, "backlash_approach_dir", axis.backlash.approachDir);
    readBool(obj, "backlash_on_jog", axis.backlash.onJog);
    readHomingFromObject(obj, axis.homing);
}

void addPresetArray(cJSON* root, const char* key, const std::vector<PresetEntry>& entries) {
    cJSON* arr = cJSON_AddArrayToObject(root, key);
    if (!arr) {
        return;
    }
    for (const auto& entry : entries) {
        cJSON* item = cJSON_CreateObject();
        if (!item) {
            continue;
        }
        cJSON_AddStringToObject(item, "name", entry.name.c_str());
        cJSON_AddNumberToObject(item, "position_mm", entry.positionMm);
        cJSON_AddItemToArray(arr, item);
    }
}

void readPresetArray(const cJSON* root, const char* key, std::vector<PresetEntry>& out) {
    out.clear();
    const cJSON* arr = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsArray(arr)) {
        return;
    }
    const cJSON* item = nullptr;
    cJSON_ArrayForEach(item, arr) {
        if (!cJSON_IsObject(item)) {
            continue;
        }
        PresetEntry entry;
        readString(item, "name", entry.name);
        readFloat(item, "position_mm", entry.positionMm);
        out.push_back(entry);
    }
}

} // namespace

std::string JsonCodec::serializeConfig(const SystemConfig& cfg) const {
    CJsonPtr root(cJSON_CreateObject());
    if (!root) {
        return "{}";
    }

    cJSON_AddNumberToObject(root.get(), "schema_version", cfg.schemaVersion);
    cJSON_AddBoolToObject(root.get(), "setup_wizard_done", cfg.setupWizardDone);

    if (cJSON* ui = cJSON_AddObjectToObject(root.get(), "ui")) {
        cJSON_AddNumberToObject(ui, "menu_exit_hold_ms", cfg.ui.menuExitHoldMs);
        cJSON_AddNumberToObject(ui, "toast_duration_ms", cfg.ui.toastDurationMs);
        cJSON_AddNumberToObject(ui, "coarse_step_mm", cfg.ui.coarseStepMm);
        cJSON_AddNumberToObject(ui, "fine_step_mm", cfg.ui.fineStepMm);
        cJSON_AddNumberToObject(ui, "ultrafine_step_mm", cfg.ui.ultrafineStepMm);
    }

    if (cJSON* ind = cJSON_AddObjectToObject(root.get(), "indicators")) {
        cJSON_AddBoolToObject(ind, "active_high", cfg.indicators.activeHigh);
        cJSON_AddBoolToObject(ind, "pwm_enabled", cfg.indicators.pwmEnabled);
        cJSON_AddNumberToObject(ind, "brightness_pct", cfg.indicators.brightnessPct);
        cJSON_AddNumberToObject(ind, "blink_slow_ms", cfg.indicators.blinkSlowMs);
        cJSON_AddNumberToObject(ind, "blink_fast_ms", cfg.indicators.blinkFastMs);
    }

    if (cJSON* pins = cJSON_AddObjectToObject(root.get(), "pins")) {
        cJSON_AddNumberToObject(pins, "lift_step", cfg.pins.liftStep);
        cJSON_AddNumberToObject(pins, "lift_dir", cfg.pins.liftDir);
        cJSON_AddNumberToObject(pins, "lift_enable", cfg.pins.liftEnable);
        cJSON_AddNumberToObject(pins, "lift_endstop_min", cfg.pins.liftEndstopMin);
        cJSON_AddNumberToObject(pins, "lift_endstop_max", cfg.pins.liftEndstopMax);
        cJSON_AddNumberToObject(pins, "fence_step", cfg.pins.fenceStep);
        cJSON_AddNumberToObject(pins, "fence_dir", cfg.pins.fenceDir);
        cJSON_AddNumberToObject(pins, "fence_enable", cfg.pins.fenceEnable);
        cJSON_AddNumberToObject(pins, "fence_endstop_min", cfg.pins.fenceEndstopMin);
        cJSON_AddNumberToObject(pins, "fence_endstop_max", cfg.pins.fenceEndstopMax);
        cJSON_AddNumberToObject(pins, "oled_sda", cfg.pins.oledSda);
        cJSON_AddNumberToObject(pins, "oled_scl", cfg.pins.oledScl);
        cJSON_AddNumberToObject(pins, "encoder_a", cfg.pins.encoderA);
        cJSON_AddNumberToObject(pins, "encoder_b", cfg.pins.encoderB);
        cJSON_AddNumberToObject(pins, "encoder_sw", cfg.pins.encoderSw);
        cJSON_AddNumberToObject(pins, "btn_menu_back", cfg.pins.btnMenuBack);
        cJSON_AddNumberToObject(pins, "btn_axis_swap", cfg.pins.btnAxisSwap);
        cJSON_AddNumberToObject(pins, "btn_zero", cfg.pins.btnZero);
        cJSON_AddNumberToObject(pins, "estop", cfg.pins.estop);
        cJSON_AddNumberToObject(pins, "probe", cfg.pins.probe);
        cJSON_AddNumberToObject(pins, "spindle_run", cfg.pins.spindleRun);
        cJSON_AddNumberToObject(pins, "led_menu_back", cfg.pins.ledMenuBack);
        cJSON_AddNumberToObject(pins, "led_axis_swap", cfg.pins.ledAxisSwap);
        cJSON_AddNumberToObject(pins, "led_status", cfg.pins.ledStatus);
        cJSON_AddNumberToObject(pins, "led_status_fault", cfg.pins.ledStatusFault);
        cJSON_AddNumberToObject(pins, "led_zero", cfg.pins.ledZero);
        cJSON_AddNumberToObject(pins, "led_onboard_rgb", cfg.pins.ledOnboardRgb);
        cJSON_AddBoolToObject(pins, "lift_step_inverse", cfg.pins.liftStepInverse);
        cJSON_AddBoolToObject(pins, "lift_dir_inverse", cfg.pins.liftDirInverse);
        cJSON_AddBoolToObject(pins, "lift_enable_inverse", cfg.pins.liftEnableInverse);
        cJSON_AddBoolToObject(pins, "lift_endstop_active_low", cfg.pins.liftEndstopActiveLow);
        cJSON_AddBoolToObject(pins, "lift_endstop_pull_up", cfg.pins.liftEndstopPullUp);
        cJSON_AddNumberToObject(pins, "lift_endstop_debounce_us", cfg.pins.liftEndstopDebounceUs);
        cJSON_AddBoolToObject(pins, "fence_step_inverse", cfg.pins.fenceStepInverse);
        cJSON_AddBoolToObject(pins, "fence_dir_inverse", cfg.pins.fenceDirInverse);
        cJSON_AddBoolToObject(pins, "fence_enable_inverse", cfg.pins.fenceEnableInverse);
        cJSON_AddBoolToObject(pins, "fence_endstop_active_low", cfg.pins.fenceEndstopActiveLow);
        cJSON_AddBoolToObject(pins, "fence_endstop_pull_up", cfg.pins.fenceEndstopPullUp);
        cJSON_AddNumberToObject(pins, "fence_endstop_debounce_us", cfg.pins.fenceEndstopDebounceUs);
    }

    if (cJSON* lift = cJSON_AddObjectToObject(root.get(), "lift")) {
        addCommonAxisFields(lift, cfg.lift);
        addHomingToObject(lift, cfg.lift.homing);
    }

    if (cJSON* fence = cJSON_AddObjectToObject(root.get(), "fence")) {
        addCommonAxisFields(fence, cfg.fence);
        cJSON_AddBoolToObject(fence, "has_max_endstop", cfg.fence.hasMaxEndstop);
        cJSON_AddNumberToObject(fence, "dir_sign", cfg.fence.dirSign);
        cJSON_AddNumberToObject(fence, "spindle_center_mach_mm", cfg.fence.spindleCenterMachMm);
        cJSON_AddNumberToObject(fence, "probe_pos_mm", cfg.fence.probePosMm);
        cJSON_AddNumberToObject(fence, "safe_pos_mm", cfg.fence.safePosMm);
        addHomingToObject(fence, cfg.fence.homing);
    }

    if (cJSON* probe = cJSON_AddObjectToObject(root.get(), "probe")) {
        cJSON_AddBoolToObject(probe, "active_low", cfg.probe.activeLow);
        cJSON_AddBoolToObject(probe, "pull_up", cfg.probe.pullUp);
        cJSON_AddNumberToObject(probe, "debounce_ms", cfg.probe.debounceMs);
        cJSON_AddNumberToObject(probe, "offset_mm", cfg.probe.offsetMm);
        cJSON_AddNumberToObject(probe, "lift_start_mm", cfg.probe.liftStartMm);
        cJSON_AddNumberToObject(probe, "fast_speed_mm_s", cfg.probe.fastSpeedMmS);
        cJSON_AddNumberToObject(probe, "slow_speed_mm_s", cfg.probe.slowSpeedMmS);
        cJSON_AddNumberToObject(probe, "backoff_mm", cfg.probe.backoffMm);
        cJSON_AddNumberToObject(probe, "retract_mm", cfg.probe.retractMm);
    }

    if (cJSON* safety = cJSON_AddObjectToObject(root.get(), "safety")) {
        cJSON_AddBoolToObject(safety, "estop_active_low", cfg.safety.estopActiveLow);
        cJSON_AddBoolToObject(safety, "estop_pull_up", cfg.safety.estopPullUp);
        cJSON_AddBoolToObject(safety, "spindle_sensor_active_low", cfg.safety.spindleSensorActiveLow);
        cJSON_AddBoolToObject(safety, "spindle_sensor_pull_up", cfg.safety.spindleSensorPullUp);
        cJSON_AddNumberToObject(safety, "spindle_debounce_ms", cfg.safety.spindleDebounceMs);
        cJSON_AddBoolToObject(safety, "block_jog_while_spindle_running", cfg.safety.blockJogWhileSpindleRunning);
    }

    if (cJSON* wifi = cJSON_AddObjectToObject(root.get(), "wifi")) {
        cJSON_AddBoolToObject(wifi, "enabled_on_boot", cfg.wifi.enabledOnBoot);
        cJSON_AddStringToObject(wifi, "mode", wifiModeToString(cfg.wifi.mode));
        cJSON_AddStringToObject(wifi, "ap_ssid", cfg.wifi.apSsid.c_str());
        cJSON_AddStringToObject(wifi, "ap_password", cfg.wifi.apPassword.c_str());
        cJSON_AddStringToObject(wifi, "sta_ssid", cfg.wifi.staSsid.c_str());
        cJSON_AddStringToObject(wifi, "sta_password", cfg.wifi.staPassword.c_str());
    }

    return printJson(root.get());
}

bool JsonCodec::deserializeConfig(const std::string& text,
                                  SystemConfig& outCfg,
                                  std::string* errOut) const {
    CJsonPtr root(cJSON_Parse(text.c_str()));
    if (!root || !cJSON_IsObject(root.get())) {
        if (errOut) *errOut = "invalid config JSON root object";
        return false;
    }

    SystemConfig cfg = SystemConfig::makeDefaults();
    readUInt32(root.get(), "schema_version", cfg.schemaVersion);
    readBool(root.get(), "setup_wizard_done", cfg.setupWizardDone);

    if (const cJSON* ui = cJSON_GetObjectItemCaseSensitive(root.get(), "ui"); cJSON_IsObject(ui)) {
        readUInt32(ui, "menu_exit_hold_ms", cfg.ui.menuExitHoldMs);
        readUInt32(ui, "toast_duration_ms", cfg.ui.toastDurationMs);
        readFloat(ui, "coarse_step_mm", cfg.ui.coarseStepMm);
        readFloat(ui, "fine_step_mm", cfg.ui.fineStepMm);
        readFloat(ui, "ultrafine_step_mm", cfg.ui.ultrafineStepMm);
    }

    if (const cJSON* ind = cJSON_GetObjectItemCaseSensitive(root.get(), "indicators"); cJSON_IsObject(ind)) {
        readBool(ind, "active_high", cfg.indicators.activeHigh);
        readBool(ind, "pwm_enabled", cfg.indicators.pwmEnabled);
        readUInt8(ind, "brightness_pct", cfg.indicators.brightnessPct);
        readUInt32(ind, "blink_slow_ms", cfg.indicators.blinkSlowMs);
        readUInt32(ind, "blink_fast_ms", cfg.indicators.blinkFastMs);
    }

    if (const cJSON* pins = cJSON_GetObjectItemCaseSensitive(root.get(), "pins"); cJSON_IsObject(pins)) {
        readInt8(pins, "lift_step", cfg.pins.liftStep);
        readInt8(pins, "lift_dir", cfg.pins.liftDir);
        readInt8(pins, "lift_enable", cfg.pins.liftEnable);
        readInt8(pins, "lift_endstop_min", cfg.pins.liftEndstopMin);
        readInt8(pins, "lift_endstop_max", cfg.pins.liftEndstopMax);
        readInt8(pins, "fence_step", cfg.pins.fenceStep);
        readInt8(pins, "fence_dir", cfg.pins.fenceDir);
        readInt8(pins, "fence_enable", cfg.pins.fenceEnable);
        readInt8(pins, "fence_endstop_min", cfg.pins.fenceEndstopMin);
        readInt8(pins, "fence_endstop_max", cfg.pins.fenceEndstopMax);
        readInt8(pins, "oled_sda", cfg.pins.oledSda);
        readInt8(pins, "oled_scl", cfg.pins.oledScl);
        readInt8(pins, "encoder_a", cfg.pins.encoderA);
        readInt8(pins, "encoder_b", cfg.pins.encoderB);
        readInt8(pins, "encoder_sw", cfg.pins.encoderSw);
        readInt8(pins, "btn_menu_back", cfg.pins.btnMenuBack);
        readInt8(pins, "btn_axis_swap", cfg.pins.btnAxisSwap);
        readInt8(pins, "btn_zero", cfg.pins.btnZero);
        readInt8(pins, "estop", cfg.pins.estop);
        readInt8(pins, "probe", cfg.pins.probe);
        readInt8(pins, "spindle_run", cfg.pins.spindleRun);
        readInt8(pins, "led_menu_back", cfg.pins.ledMenuBack);
        readInt8(pins, "led_axis_swap", cfg.pins.ledAxisSwap);
        readInt8(pins, "led_spindle_warn", cfg.pins.ledStatus); // Legacy fallback
        readInt8(pins, "led_status", cfg.pins.ledStatus);
        readInt8(pins, "led_status_fault", cfg.pins.ledStatusFault);
        readInt8(pins, "led_zero", cfg.pins.ledZero);
        readInt8(pins, "led_onboard_rgb", cfg.pins.ledOnboardRgb);
        readBool(pins, "lift_step_inverse", cfg.pins.liftStepInverse);
        readBool(pins, "lift_dir_inverse", cfg.pins.liftDirInverse);
        readBool(pins, "lift_enable_inverse", cfg.pins.liftEnableInverse);
        readBool(pins, "lift_endstop_active_low", cfg.pins.liftEndstopActiveLow);
        readBool(pins, "lift_endstop_pull_up", cfg.pins.liftEndstopPullUp);
        readUInt32(pins, "lift_endstop_debounce_us", cfg.pins.liftEndstopDebounceUs);
        readBool(pins, "fence_step_inverse", cfg.pins.fenceStepInverse);
        readBool(pins, "fence_dir_inverse", cfg.pins.fenceDirInverse);
        readBool(pins, "fence_enable_inverse", cfg.pins.fenceEnableInverse);
        readBool(pins, "fence_endstop_active_low", cfg.pins.fenceEndstopActiveLow);
        readBool(pins, "fence_endstop_pull_up", cfg.pins.fenceEndstopPullUp);
        readUInt32(pins, "fence_endstop_debounce_us", cfg.pins.fenceEndstopDebounceUs);
    }

    if (const cJSON* lift = cJSON_GetObjectItemCaseSensitive(root.get(), "lift"); cJSON_IsObject(lift)) {
        readCommonAxisFields(lift, cfg.lift);
    }

    if (const cJSON* fence = cJSON_GetObjectItemCaseSensitive(root.get(), "fence"); cJSON_IsObject(fence)) {
        readCommonAxisFields(fence, cfg.fence);
        readBool(fence, "has_max_endstop", cfg.fence.hasMaxEndstop);
        readInt8(fence, "dir_sign", cfg.fence.dirSign);
        readFloat(fence, "spindle_center_mach_mm", cfg.fence.spindleCenterMachMm);
        readFloat(fence, "probe_pos_mm", cfg.fence.probePosMm);
        readFloat(fence, "safe_pos_mm", cfg.fence.safePosMm);
    }

    if (const cJSON* probe = cJSON_GetObjectItemCaseSensitive(root.get(), "probe"); cJSON_IsObject(probe)) {
        readBool(probe, "active_low", cfg.probe.activeLow);
        readBool(probe, "pull_up", cfg.probe.pullUp);
        readUInt32(probe, "debounce_ms", cfg.probe.debounceMs);
        readFloat(probe, "offset_mm", cfg.probe.offsetMm);
        readFloat(probe, "lift_start_mm", cfg.probe.liftStartMm);
        readFloat(probe, "fast_speed_mm_s", cfg.probe.fastSpeedMmS);
        readFloat(probe, "slow_speed_mm_s", cfg.probe.slowSpeedMmS);
        readFloat(probe, "backoff_mm", cfg.probe.backoffMm);
        readFloat(probe, "retract_mm", cfg.probe.retractMm);
    }

    if (const cJSON* safety = cJSON_GetObjectItemCaseSensitive(root.get(), "safety"); cJSON_IsObject(safety)) {
        readBool(safety, "estop_active_low", cfg.safety.estopActiveLow);
        readBool(safety, "estop_pull_up", cfg.safety.estopPullUp);
        readBool(safety, "spindle_sensor_active_low", cfg.safety.spindleSensorActiveLow);
        readBool(safety, "spindle_sensor_pull_up", cfg.safety.spindleSensorPullUp);
        readUInt32(safety, "spindle_debounce_ms", cfg.safety.spindleDebounceMs);
        readBool(safety, "block_jog_while_spindle_running", cfg.safety.blockJogWhileSpindleRunning);
    }

    if (const cJSON* wifi = cJSON_GetObjectItemCaseSensitive(root.get(), "wifi"); cJSON_IsObject(wifi)) {
        readBool(wifi, "enabled_on_boot", cfg.wifi.enabledOnBoot);
        std::string modeStr;
        readString(wifi, "mode", modeStr);
        if (!modeStr.empty()) {
            WifiMode parsed = cfg.wifi.mode;
            if (wifiModeFromString(modeStr, parsed)) {
                cfg.wifi.mode = parsed;
            }
        }
        readString(wifi, "ap_ssid", cfg.wifi.apSsid);
        readString(wifi, "ap_password", cfg.wifi.apPassword);
        readString(wifi, "sta_ssid", cfg.wifi.staSsid);
        readString(wifi, "sta_password", cfg.wifi.staPassword);
    }

    outCfg = cfg;
    return true;
}

std::string JsonCodec::serializeTools(const std::vector<ToolEntry>& tools) const {
    CJsonPtr root(cJSON_CreateObject());
    if (!root) {
        return "{}";
    }

    cJSON_AddNumberToObject(root.get(), "schema_version", SystemConfig::CURRENT_SCHEMA_VERSION);
    cJSON* arr = cJSON_AddArrayToObject(root.get(), "tools");
    if (arr) {
        for (const auto& tool : tools) {
            cJSON* item = cJSON_CreateObject();
            if (!item) {
                continue;
            }
            cJSON_AddNumberToObject(item, "id", tool.id);
            cJSON_AddStringToObject(item, "name", tool.name.c_str());
            cJSON_AddNumberToObject(item, "diameter_mm", tool.diameterMm);
            cJSON_AddItemToArray(arr, item);
        }
    }

    return printJson(root.get());
}

bool JsonCodec::deserializeTools(const std::string& text,
                                 std::vector<ToolEntry>& outTools,
                                 std::string* errOut) const {
    CJsonPtr root(cJSON_Parse(text.c_str()));
    if (!root || !cJSON_IsObject(root.get())) {
        if (errOut) *errOut = "invalid tools JSON root object";
        return false;
    }

    const cJSON* arr = cJSON_GetObjectItemCaseSensitive(root.get(), "tools");
    if (!cJSON_IsArray(arr)) {
        if (errOut) *errOut = "missing tools array";
        return false;
    }

    outTools.clear();
    const cJSON* item = nullptr;
    cJSON_ArrayForEach(item, arr) {
        if (!cJSON_IsObject(item)) {
            continue;
        }
        ToolEntry entry;
        readUInt32(item, "id", entry.id);
        readString(item, "name", entry.name);
        readFloat(item, "diameter_mm", entry.diameterMm);
        outTools.push_back(entry);
    }
    return true;
}

std::string JsonCodec::serializePresets(const PresetLists& presets) const {
    CJsonPtr root(cJSON_CreateObject());
    if (!root) {
        return "{}";
    }

    cJSON_AddNumberToObject(root.get(), "schema_version", SystemConfig::CURRENT_SCHEMA_VERSION);
    addPresetArray(root.get(), "lift", presets.lift);
    addPresetArray(root.get(), "fence", presets.fence);
    return printJson(root.get());
}

bool JsonCodec::deserializePresets(const std::string& text,
                                   PresetLists& outPresets,
                                   std::string* errOut) const {
    CJsonPtr root(cJSON_Parse(text.c_str()));
    if (!root || !cJSON_IsObject(root.get())) {
        if (errOut) *errOut = "invalid presets JSON root object";
        return false;
    }

    const cJSON* liftArr = cJSON_GetObjectItemCaseSensitive(root.get(), "lift");
    const cJSON* fenceArr = cJSON_GetObjectItemCaseSensitive(root.get(), "fence");
    if (!cJSON_IsArray(liftArr) && !cJSON_IsArray(fenceArr)) {
        if (errOut) *errOut = "missing lift/fence preset arrays";
        return false;
    }

    PresetLists parsed;
    readPresetArray(root.get(), "lift", parsed.lift);
    readPresetArray(root.get(), "fence", parsed.fence);
    outPresets = std::move(parsed);
    return true;
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32 || __has_include(<cJSON.h>)
