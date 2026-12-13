#include "PresetStore.hpp"

#include <algorithm>

#include "Validation.hpp"

namespace RouterLift {

std::vector<PresetEntry>& PresetStore::mutableList(AxisId axis) {
    return (axis == AxisId::Lift) ? lists_.lift : lists_.fence;
}

const std::vector<PresetEntry>& PresetStore::list(AxisId axis) const {
    return (axis == AxisId::Lift) ? lists_.lift : lists_.fence;
}

void PresetStore::clear(AxisId axis) {
    mutableList(axis).clear();
}

void PresetStore::clearAll() {
    lists_.lift.clear();
    lists_.fence.clear();
}

void PresetStore::loadAxisList(const std::vector<PresetEntry>& src,
                               std::vector<PresetEntry>& dst) {
    dst.clear();
    for (const auto& raw : src) {
        if (dst.size() >= MAX_PRESETS_PER_AXIS) {
            break;
        }
        PresetEntry cleaned {trimName(raw.name), raw.positionMm};
        if (!validatePreset(cleaned).ok) {
            continue;
        }
        const bool duplicate = std::any_of(dst.begin(), dst.end(),
            [&cleaned](const PresetEntry& p) { return p.name == cleaned.name; });
        if (!duplicate) {
            dst.push_back(cleaned);
        }
    }
}

void PresetStore::load(const PresetLists& lists) {
    loadAxisList(lists.lift, lists_.lift);
    loadAxisList(lists.fence, lists_.fence);
}

const PresetEntry* PresetStore::findByName(AxisId axis, const std::string& name) const {
    const std::string trimmed = trimName(name);
    for (const auto& entry : list(axis)) {
        if (entry.name == trimmed) {
            return &entry;
        }
    }
    return nullptr;
}

bool PresetStore::upsert(AxisId axis,
                         const std::string& name,
                         float positionMm,
                         std::string* errOut) {
    PresetEntry candidate {trimName(name), positionMm};
    const ValidationResult vr = validatePreset(candidate);
    if (!vr.ok) {
        if (errOut) *errOut = vr.errors.front();
        return false;
    }

    auto& targetList = mutableList(axis);
    for (auto& existing : targetList) {
        if (existing.name == candidate.name) {
            existing.positionMm = candidate.positionMm;
            return true;
        }
    }

    if (targetList.size() >= MAX_PRESETS_PER_AXIS) {
        if (errOut) *errOut = "preset capacity reached";
        return false;
    }

    targetList.push_back(candidate);
    return true;
}

bool PresetStore::rename(AxisId axis,
                         const std::string& oldName,
                         const std::string& newName,
                         std::string* errOut) {
    const std::string oldTrimmed = trimName(oldName);
    const std::string newTrimmed = trimName(newName);
    if (newTrimmed.empty() || newTrimmed.size() > MAX_NAME_LEN) {
        if (errOut) *errOut = "preset name must be 1..32 characters";
        return false;
    }

    auto& targetList = mutableList(axis);
    auto oldIt = std::find_if(targetList.begin(), targetList.end(),
        [&oldTrimmed](const PresetEntry& p) { return p.name == oldTrimmed; });
    if (oldIt == targetList.end()) {
        if (errOut) *errOut = "preset not found";
        return false;
    }

    if (oldTrimmed != newTrimmed) {
        const bool conflict = std::any_of(targetList.begin(), targetList.end(),
            [&newTrimmed](const PresetEntry& p) { return p.name == newTrimmed; });
        if (conflict) {
            if (errOut) *errOut = "preset name already exists";
            return false;
        }
    }

    oldIt->name = newTrimmed;
    return true;
}

bool PresetStore::remove(AxisId axis, const std::string& name) {
    const std::string trimmed = trimName(name);
    auto& targetList = mutableList(axis);
    const auto it = std::remove_if(targetList.begin(), targetList.end(),
        [&trimmed](const PresetEntry& p) { return p.name == trimmed; });
    if (it == targetList.end()) {
        return false;
    }
    targetList.erase(it, targetList.end());
    return true;
}

} // namespace RouterLift
