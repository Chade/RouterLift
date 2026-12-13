#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "Types.hpp"

namespace RouterLift {

/// In-memory collection of router bit definitions with monotonic ID assignment.
class ToolLibrary {
public:
    void clear();

    /// Replaces current entries from deserialized storage, skipping invalid records.
    void loadEntries(const std::vector<ToolEntry>& entries);

    bool add(const std::string& name,
             float diameterMm,
             uint32_t* outId = nullptr,
             std::string* errOut = nullptr);

    bool update(uint32_t id,
                const std::string& name,
                float diameterMm,
                std::string* errOut = nullptr);

    bool remove(uint32_t id);

    const ToolEntry* findById(uint32_t id) const;
    const std::vector<ToolEntry>& all() const { return tools_; }
    size_t size() const { return tools_.size(); }

private:
    std::vector<ToolEntry> tools_;
    uint32_t nextId_ = 1;
};

} // namespace RouterLift
