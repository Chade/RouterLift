#pragma once

#include <string>
#include <vector>

#include "Types.hpp"

namespace RouterLift {

/// Serialization interface decoupling StorageManager from a specific text format or JSON library.
class IStorageCodec {
public:
    virtual ~IStorageCodec() = default;

    virtual std::string serializeConfig(const SystemConfig& cfg) const = 0;
    virtual bool deserializeConfig(const std::string& text,
                                   SystemConfig& outCfg,
                                   std::string* errOut = nullptr) const = 0;

    virtual std::string serializeTools(const std::vector<ToolEntry>& tools) const = 0;
    virtual bool deserializeTools(const std::string& text,
                                  std::vector<ToolEntry>& outTools,
                                  std::string* errOut = nullptr) const = 0;

    virtual std::string serializePresets(const PresetLists& presets) const = 0;
    virtual bool deserializePresets(const std::string& text,
                                    PresetLists& outPresets,
                                    std::string* errOut = nullptr) const = 0;
};

} // namespace RouterLift
