#pragma once

#include <string>
#include <vector>

#include "Types.hpp"

namespace RouterLift {

/// Result of validating a configuration, tool, or preset object.
struct ValidationResult {
    bool ok = true;
    std::vector<std::string> errors;

    void addError(const std::string& msg) {
        ok = false;
        errors.push_back(msg);
    }
};

/// Trims leading and trailing ASCII whitespace from a user-supplied name.
std::string trimName(const std::string& raw);

/// Returns true if pin is a safe general-purpose GPIO on an ESP32-S3 N16R8 module.
bool isValidEsp32S3N16R8Pin(int8_t pin);

/// Validates all fields and cross-field constraints in a SystemConfig.
ValidationResult validateConfig(const SystemConfig& cfg);

/// Repairs invalid fields in cfg back to safe defaults/bounds so validateConfig(cfg).ok holds.
void sanitizeConfig(SystemConfig& cfg);

/// Validates a ToolLibrary entry (name length and finite positive diameter).
ValidationResult validateTool(const ToolEntry& tool);

/// Validates a PresetStore entry (name length and finite target position).
ValidationResult validatePreset(const PresetEntry& preset);

} // namespace RouterLift
