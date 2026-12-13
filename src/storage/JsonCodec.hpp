#pragma once

#include "IStorageCodec.hpp"

namespace RouterLift {

/// cJSON-based serializer matching the schema in PROJECT_OUTLINE.md Section 8.2.
class JsonCodec : public IStorageCodec {
public:
    std::string serializeConfig(const SystemConfig& cfg) const override;
    bool deserializeConfig(const std::string& text,
                           SystemConfig& outCfg,
                           std::string* errOut = nullptr) const override;

    std::string serializeTools(const std::vector<ToolEntry>& tools) const override;
    bool deserializeTools(const std::string& text,
                          std::vector<ToolEntry>& outTools,
                          std::string* errOut = nullptr) const override;

    std::string serializePresets(const PresetLists& presets) const override;
    bool deserializePresets(const std::string& text,
                            PresetLists& outPresets,
                            std::string* errOut = nullptr) const override;
};

} // namespace RouterLift
