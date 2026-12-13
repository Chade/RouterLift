#pragma once

#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "IFileSystem.hpp"
#include "IStorageCodec.hpp"
#include "PresetStore.hpp"
#include "ToolLibrary.hpp"
#include "Types.hpp"
#include "Validation.hpp"

namespace RouterLift {

/// Thread-safe coordinator for persistent config, tool library, and axis presets.
class StorageManager {
public:
    static constexpr const char* CONFIG_PATH = "/config.json";
    static constexpr const char* TOOLS_PATH = "/tools.json";
    static constexpr const char* PRESETS_PATH = "/presets.json";

    StorageManager(IFileSystem& fs, const IStorageCodec& codec);

    /// Mounts filesystem and loads/initializes config, tools, and presets.
    bool begin();

    // Config API
    SystemConfig getConfig() const;
    ValidationResult updateConfig(const SystemConfig& newCfg, bool persist = true);
    bool saveConfig();
    bool resetConfigToDefaults();

    // Backup / Restore JSON API
    std::string exportConfigJson() const;
    ValidationResult importConfigJson(const std::string& json);
    std::string exportToolsJson() const;
    ValidationResult importToolsJson(const std::string& json);
    std::string exportPresetsJson() const;
    ValidationResult importPresetsJson(const std::string& json);

    // Tool Library API
    std::vector<ToolEntry> getTools() const;
    std::optional<ToolEntry> findToolById(uint32_t id) const;
    bool addTool(const std::string& name,
                 float diameterMm,
                 uint32_t* outId = nullptr,
                 std::string* errOut = nullptr);
    bool updateTool(uint32_t id,
                    const std::string& name,
                    float diameterMm,
                    std::string* errOut = nullptr);
    bool removeTool(uint32_t id);

    // Preset Store API
    std::vector<PresetEntry> getPresets(AxisId axis) const;
    PresetLists getAllPresets() const;
    std::optional<PresetEntry> findPresetByName(AxisId axis, const std::string& name) const;
    bool upsertPreset(AxisId axis,
                      const std::string& name,
                      float positionMm,
                      std::string* errOut = nullptr);
    bool renamePreset(AxisId axis,
                      const std::string& oldName,
                      const std::string& newName,
                      std::string* errOut = nullptr);
    bool removePreset(AxisId axis, const std::string& name);

private:
    bool loadOrInitConfigLocked();
    bool loadOrInitToolsLocked();
    bool loadOrInitPresetsLocked();
    bool persistConfigLocked() const;
    bool persistToolsLocked() const;
    bool persistPresetsLocked() const;

    IFileSystem& fs_;
    const IStorageCodec& codec_;
    mutable std::mutex mutex_;

    SystemConfig config_ = SystemConfig::makeDefaults();
    ToolLibrary tools_;
    PresetStore presets_;
};

} // namespace RouterLift
