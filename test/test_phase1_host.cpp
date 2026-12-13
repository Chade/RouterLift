#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "storage/IFileSystem.hpp"
#include "storage/IStorageCodec.hpp"
#include "storage/PresetStore.hpp"
#include "storage/StorageManager.hpp"
#include "storage/ToolLibrary.hpp"
#include "storage/Types.hpp"
#include "storage/Validation.hpp"

using namespace RouterLift;

namespace {

int gTestsRun = 0;
int gTestsFailed = 0;

#define ASSERT_TRUE(cond)                                                     \
    do {                                                                      \
        ++gTestsRun;                                                          \
        if (!(cond)) {                                                        \
            ++gTestsFailed;                                                   \
            std::printf("FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                     \
    } while (0)

#define ASSERT_FALSE(cond) ASSERT_TRUE(!(cond))
#define ASSERT_EQ(a, b) ASSERT_TRUE((a) == (b))

class MemoryFileSystem : public IFileSystem {
public:
    bool mounted = false;
    bool failBegin = false;
    bool failNextWrite = false;
    std::map<std::string, std::string> files;

    bool begin() override {
        if (failBegin) {
            return false;
        }
        mounted = true;
        return true;
    }

    bool exists(const char* path) const override {
        if (!mounted || path == nullptr) return false;
        return files.find(path) != files.end();
    }

    bool readFile(const char* path, std::string& outContent) const override {
        if (!mounted || path == nullptr) return false;
        auto it = files.find(path);
        if (it == files.end()) return false;
        outContent = it->second;
        return true;
    }

    bool writeFileAtomic(const char* path, const std::string& content) override {
        if (!mounted || path == nullptr) return false;
        if (failNextWrite) {
            failNextWrite = false;
            return false;
        }
        files[path] = content;
        return true;
    }

    bool removeFile(const char* path) override {
        if (!mounted || path == nullptr) return false;
        files.erase(path);
        return true;
    }
};

// Lightweight line-based codec for host unit tests without external cJSON headers.
class TestCodec : public IStorageCodec {
public:
    std::string serializeConfig(const SystemConfig& cfg) const override {
        std::ostringstream oss;
        oss << "CFG\n"
            << "schema=" << cfg.schemaVersion << "\n"
            << "coarse=" << cfg.ui.coarseStepMm << "\n"
            << "fine=" << cfg.ui.fineStepMm << "\n"
            << "ultrafine=" << cfg.ui.ultrafineStepMm << "\n"
            << "lift_backoff=" << cfg.lift.homing.backoffMm << "\n"
            << "lift_min=" << cfg.lift.minMm << "\n"
            << "lift_max=" << cfg.lift.maxMm << "\n"
            << "fence_has_max=" << (cfg.fence.hasMaxEndstop ? 1 : 0) << "\n"
            << "fence_strategy=" << homingStrategyToString(cfg.fence.homing.strategy) << "\n"
            << "ap_ssid=" << cfg.wifi.apSsid << "\n";
        return oss.str();
    }

    bool deserializeConfig(const std::string& text,
                           SystemConfig& outCfg,
                           std::string* errOut) const override {
        std::istringstream iss(text);
        std::string line;
        if (!std::getline(iss, line) || line != "CFG") {
            if (errOut) *errOut = "bad config header";
            return false;
        }
        SystemConfig cfg = SystemConfig::makeDefaults();
        while (std::getline(iss, line)) {
            const auto eq = line.find('=');
            if (eq == std::string::npos) continue;
            const std::string k = line.substr(0, eq);
            const std::string v = line.substr(eq + 1);
            if (k == "schema") cfg.schemaVersion = static_cast<uint32_t>(std::stoul(v));
            else if (k == "coarse") cfg.ui.coarseStepMm = std::stof(v);
            else if (k == "fine") cfg.ui.fineStepMm = std::stof(v);
            else if (k == "ultrafine") cfg.ui.ultrafineStepMm = std::stof(v);
            else if (k == "lift_backoff") cfg.lift.homing.backoffMm = std::stof(v);
            else if (k == "lift_min") cfg.lift.minMm = std::stof(v);
            else if (k == "lift_max") cfg.lift.maxMm = std::stof(v);
            else if (k == "fence_has_max") cfg.fence.hasMaxEndstop = (v == "1");
            else if (k == "fence_strategy") {
                HomingStrategy s = cfg.fence.homing.strategy;
                if (homingStrategyFromString(v, s)) cfg.fence.homing.strategy = s;
            }
            else if (k == "ap_ssid") cfg.wifi.apSsid = v;
        }
        outCfg = cfg;
        return true;
    }

    std::string serializeTools(const std::vector<ToolEntry>& tools) const override {
        std::ostringstream oss;
        oss << "TOOLS\n";
        for (const auto& t : tools) {
            oss << t.id << "|" << t.name << "|" << t.diameterMm << "\n";
        }
        return oss.str();
    }

    bool deserializeTools(const std::string& text,
                          std::vector<ToolEntry>& outTools,
                          std::string* errOut) const override {
        std::istringstream iss(text);
        std::string line;
        if (!std::getline(iss, line) || line != "TOOLS") {
            if (errOut) *errOut = "bad tools header";
            return false;
        }
        outTools.clear();
        while (std::getline(iss, line)) {
            if (line.empty()) continue;
            const auto p1 = line.find('|');
            const auto p2 = line.find('|', p1 + 1);
            if (p1 == std::string::npos || p2 == std::string::npos) continue;
            ToolEntry entry;
            entry.id = static_cast<uint32_t>(std::stoul(line.substr(0, p1)));
            entry.name = line.substr(p1 + 1, p2 - p1 - 1);
            entry.diameterMm = std::stof(line.substr(p2 + 1));
            outTools.push_back(entry);
        }
        return true;
    }

    std::string serializePresets(const PresetLists& presets) const override {
        std::ostringstream oss;
        oss << "PRESETS\n";
        for (const auto& p : presets.lift) {
            oss << "L|" << p.name << "|" << p.positionMm << "\n";
        }
        for (const auto& p : presets.fence) {
            oss << "F|" << p.name << "|" << p.positionMm << "\n";
        }
        return oss.str();
    }

    bool deserializePresets(const std::string& text,
                            PresetLists& outPresets,
                            std::string* errOut) const override {
        std::istringstream iss(text);
        std::string line;
        if (!std::getline(iss, line) || line != "PRESETS") {
            if (errOut) *errOut = "bad presets header";
            return false;
        }
        PresetLists lists;
        while (std::getline(iss, line)) {
            if (line.size() < 4) continue;
            const auto p1 = line.find('|');
            const auto p2 = line.find('|', p1 + 1);
            if (p1 == std::string::npos || p2 == std::string::npos) continue;
            PresetEntry entry {line.substr(p1 + 1, p2 - p1 - 1), std::stof(line.substr(p2 + 1))};
            if (line[0] == 'L') lists.lift.push_back(entry);
            else if (line[0] == 'F') lists.fence.push_back(entry);
        }
        outPresets = std::move(lists);
        return true;
    }
};

void testConfigValidationAndSanitization() {
    SystemConfig cfg = SystemConfig::makeDefaults();
    ASSERT_TRUE(validateConfig(cfg).ok);

    // Allow zero homing backoff ("stay on switch"), reject negative backoff
    {
        SystemConfig zeroBackoff = cfg;
        zeroBackoff.lift.homing.backoffMm = 0.0f;
        ASSERT_TRUE(validateConfig(zeroBackoff).ok);

        SystemConfig bad = cfg;
        bad.lift.homing.backoffMm = -1.0f;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_TRUE(bad.lift.homing.backoffMm >= 0.0f);
    }

    // Reject min >= max
    {
        SystemConfig bad = cfg;
        bad.lift.minMm = 20.0f;
        bad.lift.maxMm = 10.0f;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_TRUE(bad.lift.minMm < bad.lift.maxMm);
    }

    // Reject out-of-range ui.toastDurationMs and clamp during sanitize
    {
        SystemConfig bad = cfg;
        bad.ui.toastDurationMs = 50;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_EQ(bad.ui.toastDurationMs, 200u);

        bad.ui.toastDurationMs = 50000;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_EQ(bad.ui.toastDurationMs, 10000u);
    }

    // Reject fineStep > coarseStep and ultrafineStep > fineStep
    {
        SystemConfig bad = cfg;
        bad.ui.coarseStepMm = 0.5f;
        bad.ui.fineStepMm = 1.0f;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_TRUE(bad.ui.fineStepMm <= bad.ui.coarseStepMm);
    }
    {
        SystemConfig bad = cfg;
        bad.ui.fineStepMm = 0.05f;
        bad.ui.ultrafineStepMm = 0.1f;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_TRUE(bad.ui.ultrafineStepMm <= bad.ui.fineStepMm);
    }

    // Reject dual-endstop homing when fence lacks max endstop
    {
        SystemConfig bad = cfg;
        bad.fence.hasMaxEndstop = false;
        bad.fence.homing.strategy = HomingStrategy::MinThenMax;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_EQ(bad.fence.homing.strategy, HomingStrategy::Min);
    }

    // Reject short non-empty Wi-Fi password and NaN values
    {
        SystemConfig bad = cfg;
        bad.wifi.apPassword = "123";
        bad.probe.offsetMm = std::numeric_limits<float>::quiet_NaN();
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_TRUE(std::isfinite(bad.probe.offsetMm));
    }
}

void testToolLibrary() {
    ToolLibrary lib;
    uint32_t id1 = 0, id2 = 0;
    std::string err;

    ASSERT_TRUE(lib.add("  6mm Straight  ", 6.0f, &id1, &err));
    ASSERT_TRUE(lib.add("12mm Dado", 12.0f, &id2, &err));
    ASSERT_EQ(lib.size(), 2u);
    ASSERT_TRUE(id2 > id1);

    const ToolEntry* found = lib.findById(id1);
    ASSERT_TRUE(found != nullptr);
    ASSERT_EQ(found->name, "6mm Straight");

    ASSERT_FALSE(lib.add("   ", 6.0f, nullptr, &err));
    ASSERT_FALSE(lib.add("ZeroDia", 0.0f, nullptr, &err));
    ASSERT_FALSE(lib.add(std::string(40, 'x'), 6.0f, nullptr, &err));

    ASSERT_TRUE(lib.update(id1, "6.35mm Spiral", 6.35f, &err));
    ASSERT_EQ(lib.findById(id1)->name, "6.35mm Spiral");

    ASSERT_TRUE(lib.remove(id1));
    ASSERT_TRUE(lib.findById(id1) == nullptr);
    ASSERT_EQ(lib.size(), 1u);

    // ID remains strictly monotonic after removal
    uint32_t id3 = 0;
    ASSERT_TRUE(lib.add("Chamfer", 20.0f, &id3, &err));
    ASSERT_TRUE(id3 > id2);
}

void testPresetStore() {
    PresetStore store;
    std::string err;

    ASSERT_TRUE(store.upsert(AxisId::Lift, "  Dado 6mm ", 6.0f, &err));
    ASSERT_TRUE(store.upsert(AxisId::Fence, "Dado 6mm", 25.0f, &err));
    ASSERT_EQ(store.list(AxisId::Lift).size(), 1u);
    ASSERT_EQ(store.list(AxisId::Fence).size(), 1u);
    ASSERT_EQ(store.findByName(AxisId::Lift, "Dado 6mm")->positionMm, 6.0f);
    ASSERT_EQ(store.findByName(AxisId::Fence, "Dado 6mm")->positionMm, 25.0f);

    // Upsert updates existing entry in place
    ASSERT_TRUE(store.upsert(AxisId::Lift, "Dado 6mm", 6.5f, &err));
    ASSERT_EQ(store.list(AxisId::Lift).size(), 1u);
    ASSERT_EQ(store.findByName(AxisId::Lift, "Dado 6mm")->positionMm, 6.5f);

    // Rename & conflict check
    ASSERT_TRUE(store.upsert(AxisId::Lift, "Flush", 0.0f, &err));
    ASSERT_FALSE(store.rename(AxisId::Lift, "Flush", "Dado 6mm", &err));
    ASSERT_TRUE(store.rename(AxisId::Lift, "Flush", "Table Zero", &err));
    ASSERT_TRUE(store.findByName(AxisId::Lift, "Table Zero") != nullptr);

    ASSERT_TRUE(store.remove(AxisId::Lift, "Table Zero"));
    ASSERT_EQ(store.list(AxisId::Lift).size(), 1u);
    ASSERT_EQ(store.list(AxisId::Fence).size(), 1u);
}

void testStorageManagerLifecycle() {
    MemoryFileSystem fs;
    TestCodec codec;

    // 1. First boot creates defaults on FS
    {
        StorageManager mgr(fs, codec);
        ASSERT_TRUE(mgr.begin());
        ASSERT_TRUE(fs.exists(StorageManager::CONFIG_PATH));
        ASSERT_TRUE(fs.exists(StorageManager::TOOLS_PATH));
        ASSERT_TRUE(fs.exists(StorageManager::PRESETS_PATH));
    }

    // 2. Mutations persist across restart
    uint32_t savedToolId = 0;
    {
        StorageManager mgr(fs, codec);
        ASSERT_TRUE(mgr.begin());

        SystemConfig cfg = mgr.getConfig();
        cfg.ui.coarseStepMm = 2.5f;
        cfg.wifi.apSsid = "WorkshopLift";
        ASSERT_TRUE(mgr.updateConfig(cfg).ok);

        ASSERT_TRUE(mgr.addTool("8mm Straight", 8.0f, &savedToolId));
        ASSERT_TRUE(mgr.upsertPreset(AxisId::Lift, "Rabbet", 10.0f));
        ASSERT_TRUE(mgr.upsertPreset(AxisId::Fence, "Fence 20", 20.0f));
    }

    // 3. Reload into fresh manager verifies persistence
    {
        StorageManager mgr(fs, codec);
        ASSERT_TRUE(mgr.begin());
        ASSERT_EQ(mgr.getConfig().ui.coarseStepMm, 2.5f);
        ASSERT_EQ(mgr.getConfig().wifi.apSsid, "WorkshopLift");
        ASSERT_TRUE(mgr.findToolById(savedToolId).has_value());
        ASSERT_EQ(mgr.findToolById(savedToolId)->name, "8mm Straight");
        ASSERT_EQ(mgr.getPresets(AxisId::Lift).size(), 1u);
        ASSERT_EQ(mgr.getPresets(AxisId::Fence).size(), 1u);

        // Invalid config update is rejected without mutating state
        SystemConfig invalid = mgr.getConfig();
        invalid.lift.homing.backoffMm = -1.0f;
        ASSERT_FALSE(mgr.updateConfig(invalid).ok);
        ASSERT_EQ(mgr.getConfig().lift.homing.backoffMm,
                  SystemConfig::makeDefaults().lift.homing.backoffMm);

        // Atomic write failure rolls back in-memory state
        fs.failNextWrite = true;
        SystemConfig valid2 = mgr.getConfig();
        valid2.ui.coarseStepMm = 5.0f;
        ASSERT_FALSE(mgr.updateConfig(valid2).ok);
        ASSERT_EQ(mgr.getConfig().ui.coarseStepMm, 2.5f);

        fs.failNextWrite = true;
        ASSERT_FALSE(mgr.addTool("RollbackBit", 4.0f));
        ASSERT_EQ(mgr.getTools().size(), 1u);
    }

    // 4. Corrupt files trigger automatic clean recovery
    fs.files[StorageManager::CONFIG_PATH] = "{BROKEN_DATA";
    fs.files[StorageManager::TOOLS_PATH] = "CORRUPT";
    fs.files[StorageManager::PRESETS_PATH] = "CORRUPT";
    {
        StorageManager mgr(fs, codec);
        ASSERT_TRUE(mgr.begin());
        ASSERT_TRUE(validateConfig(mgr.getConfig()).ok);
        ASSERT_EQ(mgr.getConfig().ui.coarseStepMm, 1.0f);
        ASSERT_EQ(mgr.getTools().size(), 0u);
        ASSERT_EQ(mgr.getPresets(AxisId::Lift).size(), 0u);
    }
}

void testPinMapValidation() {
    const SystemConfig defaults = SystemConfig::makeDefaults();
    ASSERT_TRUE(validateConfig(defaults).ok);

    // Forbidden pins on ESP32-S3 N16R8 are rejected and sanitized
    for (int8_t badPin : {int8_t(0), int8_t(19), int8_t(22), int8_t(33), int8_t(43), int8_t(45), int8_t(46)}) {
        ASSERT_FALSE(isValidEsp32S3N16R8Pin(badPin));
        SystemConfig bad = defaults;
        bad.pins.probe = badPin;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_EQ(bad.pins.probe, defaults.pins.probe);
    }

    // Duplicate non-enable pins are rejected
    {
        SystemConfig bad = defaults;
        bad.pins.probe = bad.pins.estop;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
    }

    // Shared enable pin between Lift and Fence is explicitly allowed
    {
        SystemConfig shared = defaults;
        shared.pins.fenceEnable = shared.pins.liftEnable;
        ASSERT_TRUE(validateConfig(shared).ok);
    }

    // Required pin missing or fence.hasMaxEndstop without fenceEndstopMax fails validation and sanitizes cleanly
    {
        SystemConfig bad = defaults;
        bad.pins.liftStep = PIN_UNASSIGNED;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
    }
    {
        SystemConfig bad = defaults;
        bad.fence.hasMaxEndstop = true;
        bad.pins.fenceEndstopMax = PIN_UNASSIGNED;
        ASSERT_FALSE(validateConfig(bad).ok);
        sanitizeConfig(bad);
        ASSERT_TRUE(validateConfig(bad).ok);
        ASSERT_TRUE(bad.pins.fenceEndstopMax >= 0);
    }

    // First-boot Setup Wizard defaults to not completed
    ASSERT_FALSE(defaults.setupWizardDone);

    // Default safety inputs (E-Stop, Probe, Endstops) are NC fail-safe to GND with internal pull-up
    ASSERT_FALSE(defaults.safety.estopActiveLow);
    ASSERT_TRUE(defaults.safety.estopPullUp);
    ASSERT_FALSE(defaults.probe.activeLow);
    ASSERT_TRUE(defaults.probe.pullUp);
    ASSERT_FALSE(defaults.pins.liftEndstopActiveLow);
    ASSERT_TRUE(defaults.pins.liftEndstopPullUp);
    ASSERT_FALSE(defaults.pins.fenceEndstopActiveLow);
    ASSERT_TRUE(defaults.pins.fenceEndstopPullUp);
    ASSERT_TRUE(defaults.safety.spindleSensorActiveLow);
    ASSERT_TRUE(defaults.safety.spindleSensorPullUp);
}

} // namespace

int main() {
    testConfigValidationAndSanitization();
    testPinMapValidation();
    testToolLibrary();
    testPresetStore();
    testStorageManagerLifecycle();

    std::printf("Phase 1 host tests: %d run, %d failed\n", gTestsRun, gTestsFailed);
    return (gTestsFailed == 0) ? 0 : 1;
}
