#pragma once

#include <string>
#include <vector>

#include "Types.hpp"

namespace RouterLift {

/// Manages separate Lift and Fence preset lists.
class PresetStore {
public:
    void clear(AxisId axis);
    void clearAll();

    /// Replaces both lists from deserialized storage, skipping invalid entries.
    void load(const PresetLists& lists);

    const std::vector<PresetEntry>& list(AxisId axis) const;
    const PresetEntry* findByName(AxisId axis, const std::string& name) const;

    bool upsert(AxisId axis,
                const std::string& name,
                float positionMm,
                std::string* errOut = nullptr);

    bool rename(AxisId axis,
                const std::string& oldName,
                const std::string& newName,
                std::string* errOut = nullptr);

    bool remove(AxisId axis, const std::string& name);

    const PresetLists& all() const { return lists_; }

private:
    std::vector<PresetEntry>& mutableList(AxisId axis);
    static void loadAxisList(const std::vector<PresetEntry>& src,
                             std::vector<PresetEntry>& dst);

    PresetLists lists_;
};

} // namespace RouterLift
