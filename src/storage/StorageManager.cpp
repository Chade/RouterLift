#include "StorageManager.hpp"

namespace RouterLift {

StorageManager::StorageManager(IFileSystem& fs, const IStorageCodec& codec)
    : fs_(fs), codec_(codec) {}

bool StorageManager::begin() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!fs_.begin()) {
        return false;
    }

    const bool cfgOk = loadOrInitConfigLocked();
    const bool toolsOk = loadOrInitToolsLocked();
    const bool presetsOk = loadOrInitPresetsLocked();
    return cfgOk && toolsOk && presetsOk;
}

bool StorageManager::loadOrInitConfigLocked() {
    std::string raw;
    if (fs_.exists(CONFIG_PATH) && fs_.readFile(CONFIG_PATH, raw)) {
        SystemConfig parsed;
        if (codec_.deserializeConfig(raw, parsed)) {
            if (!validateConfig(parsed).ok) {
                sanitizeConfig(parsed);
                config_ = parsed;
                return persistConfigLocked();
            }
            config_ = parsed;
            return true;
        }
    }

    config_ = SystemConfig::makeDefaults();
    return persistConfigLocked();
}

bool StorageManager::loadOrInitToolsLocked() {
    std::string raw;
    if (fs_.exists(TOOLS_PATH) && fs_.readFile(TOOLS_PATH, raw)) {
        std::vector<ToolEntry> parsed;
        if (codec_.deserializeTools(raw, parsed)) {
            tools_.loadEntries(parsed);
            return true;
        }
    }

    tools_.clear();
    return persistToolsLocked();
}

bool StorageManager::loadOrInitPresetsLocked() {
    std::string raw;
    if (fs_.exists(PRESETS_PATH) && fs_.readFile(PRESETS_PATH, raw)) {
        PresetLists parsed;
        if (codec_.deserializePresets(raw, parsed)) {
            presets_.load(parsed);
            return true;
        }
    }

    presets_.clearAll();
    return persistPresetsLocked();
}

bool StorageManager::persistConfigLocked() const {
    return fs_.writeFileAtomic(CONFIG_PATH, codec_.serializeConfig(config_));
}

bool StorageManager::persistToolsLocked() const {
    return fs_.writeFileAtomic(TOOLS_PATH, codec_.serializeTools(tools_.all()));
}

bool StorageManager::persistPresetsLocked() const {
    return fs_.writeFileAtomic(PRESETS_PATH, codec_.serializePresets(presets_.all()));
}

SystemConfig StorageManager::getConfig() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_;
}

ValidationResult StorageManager::updateConfig(const SystemConfig& newCfg, bool persist) {
    ValidationResult vr = validateConfig(newCfg);
    if (!vr.ok) {
        return vr;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const SystemConfig previous = config_;
    config_ = newCfg;
    if (persist && !persistConfigLocked()) {
        config_ = previous;
        vr.addError("failed to persist /config.json");
    }
    return vr;
}

bool StorageManager::saveConfig() {
    std::lock_guard<std::mutex> lock(mutex_);
    return persistConfigLocked();
}

bool StorageManager::resetConfigToDefaults() {
    std::lock_guard<std::mutex> lock(mutex_);
    const SystemConfig previous = config_;
    config_ = SystemConfig::makeDefaults();
    if (!persistConfigLocked()) {
        config_ = previous;
        return false;
    }
    return true;
}

std::string StorageManager::exportConfigJson() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return codec_.serializeConfig(config_);
}

ValidationResult StorageManager::importConfigJson(const std::string& json) {
    SystemConfig parsed;
    std::string err;
    if (!codec_.deserializeConfig(json, parsed, &err)) {
        ValidationResult vr;
        vr.addError(err.empty() ? "invalid config JSON" : err);
        return vr;
    }
    return updateConfig(parsed, true);
}

std::string StorageManager::exportToolsJson() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return codec_.serializeTools(tools_.all());
}

ValidationResult StorageManager::importToolsJson(const std::string& json) {
    ValidationResult vr;
    std::vector<ToolEntry> parsed;
    std::string err;
    if (!codec_.deserializeTools(json, parsed, &err)) {
        vr.addError(err.empty() ? "invalid tools JSON" : err);
        return vr;
    }
    if (parsed.size() > MAX_TOOLS) {
        vr.addError("tools exceed maximum capacity");
        return vr;
    }
    for (const auto& tool : parsed) {
        ValidationResult entryRes = validateTool(tool);
        if (!entryRes.ok) {
            return entryRes;
        }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const ToolLibrary previous = tools_;
    tools_.loadEntries(parsed);
    if (!persistToolsLocked()) {
        tools_ = previous;
        vr.addError("failed to persist /tools.json");
    }
    return vr;
}

std::string StorageManager::exportPresetsJson() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return codec_.serializePresets(presets_.all());
}

ValidationResult StorageManager::importPresetsJson(const std::string& json) {
    ValidationResult vr;
    PresetLists parsed;
    std::string err;
    if (!codec_.deserializePresets(json, parsed, &err)) {
        vr.addError(err.empty() ? "invalid presets JSON" : err);
        return vr;
    }
    if (parsed.lift.size() > MAX_PRESETS_PER_AXIS || parsed.fence.size() > MAX_PRESETS_PER_AXIS) {
        vr.addError("presets exceed maximum capacity");
        return vr;
    }
    for (const auto& entry : parsed.lift) {
        ValidationResult entryRes = validatePreset(entry);
        if (!entryRes.ok) {
            return entryRes;
        }
    }
    for (const auto& entry : parsed.fence) {
        ValidationResult entryRes = validatePreset(entry);
        if (!entryRes.ok) {
            return entryRes;
        }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const PresetStore previous = presets_;
    presets_.load(parsed);
    if (!persistPresetsLocked()) {
        presets_ = previous;
        vr.addError("failed to persist /presets.json");
    }
    return vr;
}

std::vector<ToolEntry> StorageManager::getTools() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return tools_.all();
}

std::optional<ToolEntry> StorageManager::findToolById(uint32_t id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const ToolEntry* found = tools_.findById(id);
    if (!found) {
        return std::nullopt;
    }
    return *found;
}

bool StorageManager::addTool(const std::string& name,
                             float diameterMm,
                             uint32_t* outId,
                             std::string* errOut) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ToolLibrary previous = tools_;
    uint32_t assignedId = 0;
    if (!tools_.add(name, diameterMm, &assignedId, errOut)) {
        return false;
    }
    if (!persistToolsLocked()) {
        tools_ = previous;
        if (errOut) *errOut = "failed to persist /tools.json";
        return false;
    }
    if (outId) *outId = assignedId;
    return true;
}

bool StorageManager::updateTool(uint32_t id,
                                const std::string& name,
                                float diameterMm,
                                std::string* errOut) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ToolLibrary previous = tools_;
    if (!tools_.update(id, name, diameterMm, errOut)) {
        return false;
    }
    if (!persistToolsLocked()) {
        tools_ = previous;
        if (errOut) *errOut = "failed to persist /tools.json";
        return false;
    }
    return true;
}

bool StorageManager::removeTool(uint32_t id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ToolLibrary previous = tools_;
    if (!tools_.remove(id)) {
        return false;
    }
    if (!persistToolsLocked()) {
        tools_ = previous;
        return false;
    }
    return true;
}

std::vector<PresetEntry> StorageManager::getPresets(AxisId axis) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return presets_.list(axis);
}

PresetLists StorageManager::getAllPresets() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return presets_.all();
}

std::optional<PresetEntry> StorageManager::findPresetByName(AxisId axis, const std::string& name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const PresetEntry* found = presets_.findByName(axis, name);
    if (!found) {
        return std::nullopt;
    }
    return *found;
}

bool StorageManager::upsertPreset(AxisId axis,
                                  const std::string& name,
                                  float positionMm,
                                  std::string* errOut) {
    std::lock_guard<std::mutex> lock(mutex_);
    const PresetStore previous = presets_;
    if (!presets_.upsert(axis, name, positionMm, errOut)) {
        return false;
    }
    if (!persistPresetsLocked()) {
        presets_ = previous;
        if (errOut) *errOut = "failed to persist /presets.json";
        return false;
    }
    return true;
}

bool StorageManager::renamePreset(AxisId axis,
                                  const std::string& oldName,
                                  const std::string& newName,
                                  std::string* errOut) {
    std::lock_guard<std::mutex> lock(mutex_);
    const PresetStore previous = presets_;
    if (!presets_.rename(axis, oldName, newName, errOut)) {
        return false;
    }
    if (!persistPresetsLocked()) {
        presets_ = previous;
        if (errOut) *errOut = "failed to persist /presets.json";
        return false;
    }
    return true;
}

bool StorageManager::removePreset(AxisId axis, const std::string& name) {
    std::lock_guard<std::mutex> lock(mutex_);
    const PresetStore previous = presets_;
    if (!presets_.remove(axis, name)) {
        return false;
    }
    if (!persistPresetsLocked()) {
        presets_ = previous;
        return false;
    }
    return true;
}

} // namespace RouterLift
