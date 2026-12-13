#include "ToolLibrary.hpp"

#include <algorithm>

#include "Validation.hpp"

namespace RouterLift {

void ToolLibrary::clear() {
    tools_.clear();
    nextId_ = 1;
}

void ToolLibrary::loadEntries(const std::vector<ToolEntry>& entries) {
    tools_.clear();
    uint32_t maxId = 0;

    for (const auto& raw : entries) {
        if (tools_.size() >= MAX_TOOLS) {
            break;
        }
        ToolEntry cleaned = raw;
        cleaned.name = trimName(raw.name);
        if (!validateTool(cleaned).ok) {
            continue;
        }
        if (cleaned.id == 0 || findById(cleaned.id) != nullptr) {
            cleaned.id = maxId + 1;
        }
        maxId = std::max(maxId, cleaned.id);
        tools_.push_back(cleaned);
    }

    nextId_ = maxId + 1;
}

bool ToolLibrary::add(const std::string& name,
                      float diameterMm,
                      uint32_t* outId,
                      std::string* errOut) {
    if (tools_.size() >= MAX_TOOLS) {
        if (errOut) *errOut = "tool library capacity reached";
        return false;
    }

    ToolEntry candidate;
    candidate.id = nextId_;
    candidate.name = trimName(name);
    candidate.diameterMm = diameterMm;

    const ValidationResult vr = validateTool(candidate);
    if (!vr.ok) {
        if (errOut) *errOut = vr.errors.front();
        return false;
    }

    tools_.push_back(candidate);
    ++nextId_;
    if (outId) *outId = candidate.id;
    return true;
}

bool ToolLibrary::update(uint32_t id,
                         const std::string& name,
                         float diameterMm,
                         std::string* errOut) {
    for (auto& entry : tools_) {
        if (entry.id != id) {
            continue;
        }
        ToolEntry candidate {id, trimName(name), diameterMm};
        const ValidationResult vr = validateTool(candidate);
        if (!vr.ok) {
            if (errOut) *errOut = vr.errors.front();
            return false;
        }
        entry = candidate;
        return true;
    }

    if (errOut) *errOut = "tool id not found";
    return false;
}

bool ToolLibrary::remove(uint32_t id) {
    const auto it = std::remove_if(tools_.begin(), tools_.end(),
                                   [id](const ToolEntry& t) { return t.id == id; });
    if (it == tools_.end()) {
        return false;
    }
    tools_.erase(it, tools_.end());
    return true;
}

const ToolEntry* ToolLibrary::findById(uint32_t id) const {
    for (const auto& entry : tools_) {
        if (entry.id == id) {
            return &entry;
        }
    }
    return nullptr;
}

} // namespace RouterLift
