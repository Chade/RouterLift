#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "core/HomingOrchestrator.hpp"
#include "core/IMotionBackend.hpp"
#include "core/MotionController.hpp"
#include "core/ProbeOrchestrator.hpp"
#include "storage/IFileSystem.hpp"
#include "storage/IStorageCodec.hpp"
#include "storage/StorageManager.hpp"
#include "storage/Types.hpp"
#include "ui/IDisplayCanvas.hpp"
#include "ui/UiEngine.hpp"
#include "web/WebApiRouter.hpp"
#include "web/WebApiTypes.hpp"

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
#define ASSERT_NEAR(a, b, eps) ASSERT_TRUE(std::fabs((a) - (b)) <= (eps))

class MemoryFileSystem : public IFileSystem {
public:
    bool mounted = false;
    std::map<std::string, std::string> files;

    bool begin() override { mounted = true; return true; }
    bool exists(const char* path) const override {
        return mounted && path && files.find(path) != files.end();
    }
    bool readFile(const char* path, std::string& out) const override {
        if (!exists(path)) return false;
        out = files.at(path);
        return true;
    }
    bool writeFileAtomic(const char* path, const std::string& content) override {
        if (!mounted || !path) return false;
        files[path] = content;
        return true;
    }
    bool removeFile(const char* path) override {
        if (!mounted || !path) return false;
        files.erase(path);
        return true;
    }
};

class HostWebCodec : public IStorageCodec {
public:
    std::string serializeConfig(const SystemConfig& cfg) const override {
        return "{\"schema_version\":1,\"ui\":{\"coarse_step_mm\":" +
               std::to_string(cfg.ui.coarseStepMm) +
               "},\"pins\":{\"lift_step\":" + std::to_string(cfg.pins.liftStep) +
               "},\"wifi\":{\"enabled_on_boot\":" +
               std::string(cfg.wifi.enabledOnBoot ? "true" : "false") + "}}";
    }

    bool deserializeConfig(const std::string& text,
                           SystemConfig& outCfg,
                           std::string* errOut) const override {
        if (text == "BAD_SYNTAX") {
            if (errOut) *errOut = "invalid config JSON root object";
            return false;
        }
        outCfg = SystemConfig::makeDefaults();
        if (text.find("\"coarse_2.5\"") != std::string::npos) {
            outCfg.ui.coarseStepMm = 2.5f;
        }
        if (text.find("\"bad_pin_33\"") != std::string::npos) {
            outCfg.pins.liftStep = 33; // PSRAM pin, rejected by Validation
        }
        if (text.find("\"enabled_on_boot\":true") != std::string::npos) {
            outCfg.wifi.enabledOnBoot = true;
        }
        return text.find('{') != std::string::npos;
    }

    std::string serializeTools(const std::vector<ToolEntry>& tools) const override {
        return "{\"schema_version\":1,\"count\":" + std::to_string(tools.size()) + "}";
    }

    bool deserializeTools(const std::string& text,
                          std::vector<ToolEntry>& outTools,
                          std::string* errOut) const override {
        if (text == "BAD_TOOLS") {
            if (errOut) *errOut = "invalid tools JSON";
            return false;
        }
        outTools.clear();
        if (text.find("\"good_tool\"") != std::string::npos) {
            outTools.push_back({1, "12mm Bit", 12.0f});
        } else if (text.find("\"bad_tool\"") != std::string::npos) {
            outTools.push_back({1, "Zero Dia", 0.0f}); // rejected by Validation
        }
        return text.find('{') != std::string::npos;
    }

    std::string serializePresets(const PresetLists& presets) const override {
        return "{\"schema_version\":1,\"lift\":" + std::to_string(presets.lift.size()) +
               ",\"fence\":" + std::to_string(presets.fence.size()) + "}";
    }

    bool deserializePresets(const std::string& text,
                            PresetLists& outPresets,
                            std::string* errOut) const override {
        if (text == "BAD_PRESETS") {
            if (errOut) *errOut = "invalid presets JSON";
            return false;
        }
        outPresets = PresetLists{};
        if (text.find("\"good_preset\"") != std::string::npos) {
            outPresets.lift.push_back({"Dado", 6.5f});
        } else if (text.find("\"bad_preset_empty\"") != std::string::npos) {
            outPresets.lift.push_back({"", 5.0f});
        }
        return text.find('{') != std::string::npos;
    }
};

class FakeMotionBackend : public IMotionBackend {
public:
    struct AxisState {
        bool homed = true;
        bool homing = false;
        bool moving = false;
        bool paused = false;
        bool estop = false;
        bool minTriggered = false;
        bool maxTriggered = false;
        float posMm = 0.0f;
        float minLimitMm = -50.0f;
        float maxLimitMm = 75.0f;
        HomingDoneCallback homingCb;
    };

    AxisState lift {true, false, false, false, false, false, false, 14.5f, -50.0f, 75.0f, nullptr};
    AxisState fence {true, false, false, false, false, false, false, 22.0f, -10.0f, 150.0f, nullptr};

    AxisState& st(AxisId id) { return (id == AxisId::Lift) ? lift : fence; }
    const AxisState& st(AxisId id) const { return (id == AxisId::Lift) ? lift : fence; }

    bool isReady() const override { return true; }
    bool isHomed(AxisId id) const override { return st(id).homed; }
    bool isHoming(AxisId id) const override { return st(id).homing; }
    bool isMoving(AxisId id) const override { return st(id).moving && !st(id).paused; }
    bool isPaused(AxisId id) const override { return st(id).paused; }
    bool isEmergencyStopped(AxisId id) const override { return st(id).estop; }
    float getPositionMm(AxisId id) const override { return st(id).posMm; }
    float getMinLimitMm(AxisId id) const override { return st(id).minLimitMm; }
    float getMaxLimitMm(AxisId id) const override { return st(id).maxLimitMm; }
    bool isEndstopTriggered(AxisId id, bool isMax) const override {
        return isMax ? st(id).maxTriggered : st(id).minTriggered;
    }

    bool moveRelative(AxisId, float, float) override { return true; }
    bool moveAbsolute(AxisId, float, float) override { return true; }
    bool startHoming(AxisId id, HomingDoneCallback cb = nullptr) override {
        auto& s = st(id);
        s.homing = true;
        s.homed = false;
        s.homingCb = std::move(cb);
        return true;
    }
    void abortHoming(AxisId id) override {
        st(id).homing = false;
        st(id).homingCb = nullptr;
    }
    void finishHoming(AxisId id, bool success) {
        auto& s = st(id);
        s.homing = false;
        s.homed = success;
        auto cb = std::move(s.homingCb);
        s.homingCb = nullptr;
        if (cb) cb(success);
    }
    bool pause(AxisId) override { return true; }
    bool resume(AxisId) override { return true; }
    bool fastStop(AxisId) override { return true; }
    void fastStopAll() override {}
    void emergencyStopAll(bool) override {}
    void clearEmergencyStopAll(bool) override {}
};

class FakeWifiControl : public IWifiControl {
public:
    bool enabled = false;
    int resetCalls = 0;
    std::string mode = "OFF";
    std::string ssid;
    std::string ip;

    bool isEnabled() const override { return enabled; }

    bool setEnabled(bool enable) override {
        enabled = enable;
        if (enable) {
            mode = "AP";
            ssid = "RouterLift-Setup";
            ip = "192.168.4.1";
        } else {
            mode = "OFF";
            ssid.clear();
            ip.clear();
        }
        return true;
    }

    WifiRuntimeStatus status() const override {
        return {enabled, enabled && mode == "AP", enabled && mode == "STA", mode, ssid, ip};
    }

    bool resetToDefaultAp() override {
        ++resetCalls;
        return true;
    }
};

class MockDisplayCanvas : public IDisplayCanvas {
public:
    uint16_t width() const override { return 128; }
    uint16_t height() const override { return 64; }
    uint16_t lineHeight(FontSize size) const override {
        return (size == FontSize::Large) ? 20 : ((size == FontSize::Medium) ? 14 : 10);
    }
    uint16_t textWidth(FontSize, const char* t) const override {
        return t ? static_cast<uint16_t>(std::strlen(t) * 6) : 0;
    }
    void clear() override { texts.clear(); }
    void setDrawColor(uint8_t) override {}
    void drawText(int16_t, int16_t, FontSize, const char* text) override {
        if (text) texts.push_back(text);
    }
    void drawHLine(int16_t, int16_t, int16_t) override {}
    void drawFrame(int16_t, int16_t, int16_t, int16_t) override {}
    void drawBox(int16_t, int16_t, int16_t, int16_t) override {}
    void drawXbm(int16_t, int16_t, uint16_t, uint16_t, const uint8_t*) override {}
    void sendBuffer() override {}

    bool containsText(const std::string& needle) const {
        for (const auto& t : texts) {
            if (t.find(needle) != std::string::npos) return true;
        }
        return false;
    }

    std::vector<std::string> texts;
};

struct WebHarness {
    MemoryFileSystem fs;
    HostWebCodec codec;
    StorageManager storage {fs, codec};
    FakeMotionBackend backend;
    MotionController ctrl {backend, storage};
    HomingOrchestrator homing {backend, ctrl, storage};
    ProbeOrchestrator probe {backend, ctrl, storage};
    FakeWifiControl wifi;
    WebApiRouter router {storage, ctrl, homing, probe, &wifi};

    WebHarness() {
        storage.begin();
    }
};

void testReadOnlyStatusEndpointAndJsonEscaping() {
    WebHarness h;
    h.wifi.setEnabled(true);
    uint32_t toolId = 0;
    ASSERT_TRUE(h.storage.addTool("8mm \"Str\"\\Bit", 8.0f, &toolId));
    ASSERT_TRUE(h.ctrl.selectToolById(toolId));
    h.ctrl.setFenceRefMode(FenceRefMode::ToolOuterDiameter);
    h.ctrl.setLiftRealZeroMach(2.5f); // liftDisplayMm = 14.5 - 2.5 = 12.0 mm

    h.backend.lift.minTriggered = true;
    h.backend.fence.maxTriggered = true;

    SafetyInputsSnapshot safety {};
    safety.spindleRunning = true;
    h.ctrl.update(safety);

    const HttpResponse resp = h.router.handleRequest({"GET", "/api/status?t=123", ""});
    ASSERT_EQ(resp.statusCode, 200);
    ASSERT_EQ(resp.contentType, "application/json");
    ASSERT_TRUE(resp.body.find("\"state\":\"IDLE\"") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"mach_mm\":14.500") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"display_mm\":12.000") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"ref_mode\":\"TBL\"") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"endstop_min\":true,\"endstop_max\":false") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"ref_mode\":\"OD\"") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"endstop_min\":false,\"endstop_max\":true") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"display_mm\":26.000") != std::string::npos); // 22 + 8/2 = 26
    ASSERT_TRUE(resp.body.find("\"name\":\"8mm \\\"Str\\\"\\\\Bit\"") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"spindle_running\":true") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"ssid\":\"RouterLift-Setup\"") != std::string::npos);
    ASSERT_TRUE(resp.body.find("\"ip\":\"192.168.4.1\"") != std::string::npos);
}

void testConfigToolsPresetsEndpointsAndSafetyBoundary() {
    WebHarness h;

    // Config GET / PUT / Validation rejection / Reset
    const HttpResponse getCfg = h.router.handleRequest({"GET", "/api/config", ""});
    ASSERT_EQ(getCfg.statusCode, 200);
    ASSERT_TRUE(getCfg.body.find("\"schema_version\":1") != std::string::npos);

    const HttpResponse putGoodCfg = h.router.handleRequest({"PUT", "/api/config", "{\"coarse_2.5\"}"});
    ASSERT_EQ(putGoodCfg.statusCode, 200);
    ASSERT_TRUE(putGoodCfg.body.find("\"ok\":true") != std::string::npos);
    ASSERT_NEAR(h.storage.getConfig().ui.coarseStepMm, 2.5f, 1e-4f);

    const HttpResponse putBadPin = h.router.handleRequest({"PUT", "/api/config", "{\"bad_pin_33\"}"});
    ASSERT_EQ(putBadPin.statusCode, 400);
    ASSERT_TRUE(putBadPin.body.find("\"ok\":false") != std::string::npos);
    ASSERT_TRUE(putBadPin.body.find("\"errors\":[") != std::string::npos);
    // Stored config remains unchanged at 2.5
    ASSERT_NEAR(h.storage.getConfig().ui.coarseStepMm, 2.5f, 1e-4f);

    const HttpResponse resetResp = h.router.handleRequest({"POST", "/api/config/reset", ""});
    ASSERT_EQ(resetResp.statusCode, 200);
    ASSERT_NEAR(h.storage.getConfig().ui.coarseStepMm, 1.0f, 1e-4f);

    // Tools GET / PUT / Invalid rejection
    const HttpResponse putGoodTools = h.router.handleRequest({"PUT", "/api/tools", "{\"good_tool\"}"});
    ASSERT_EQ(putGoodTools.statusCode, 200);
    ASSERT_EQ(h.storage.getTools().size(), 1u);

    const HttpResponse putBadTools = h.router.handleRequest({"POST", "/api/tools", "{\"bad_tool\"}"});
    ASSERT_EQ(putBadTools.statusCode, 400);
    ASSERT_EQ(h.storage.getTools().size(), 1u); // Unchanged on failure

    const HttpResponse getTools = h.router.handleRequest({"GET", "/api/tools/", ""});
    ASSERT_EQ(getTools.statusCode, 200);
    ASSERT_TRUE(getTools.body.find("\"count\":1") != std::string::npos);

    // Presets GET / PUT / Invalid rejection
    const HttpResponse putGoodPresets = h.router.handleRequest({"PUT", "/api/presets", "{\"good_preset\"}"});
    ASSERT_EQ(putGoodPresets.statusCode, 200);
    ASSERT_EQ(h.storage.getPresets(AxisId::Lift).size(), 1u);

    const HttpResponse putBadPresets = h.router.handleRequest({"PUT", "/api/presets", "{\"bad_preset_empty\"}"});
    ASSERT_EQ(putBadPresets.statusCode, 400);
    ASSERT_EQ(h.storage.getPresets(AxisId::Lift).size(), 1u);

    // Unsupported HTTP methods -> 405
    ASSERT_EQ(h.router.handleRequest({"POST", "/api/status", ""}).statusCode, 405);
    ASSERT_EQ(h.router.handleRequest({"DELETE", "/api/config", ""}).statusCode, 405);
    ASSERT_EQ(h.router.handleRequest({"GET", "/api/config/reset", ""}).statusCode, 405);

    // Safety Boundary: no remote motor actuation / jogging / homing / probing endpoints exist!
    ASSERT_EQ(h.router.handleRequest({"POST", "/api/jog", "{\"delta\":1}"}).statusCode, 404);
    ASSERT_EQ(h.router.handleRequest({"POST", "/api/move", "{\"pos\":10}"}).statusCode, 404);
    ASSERT_EQ(h.router.handleRequest({"POST", "/api/home", ""}).statusCode, 404);
    ASSERT_EQ(h.router.handleRequest({"POST", "/api/probe", ""}).statusCode, 404);
}

void testUiEngineWifiSubmenuFlow() {
    MemoryFileSystem fs;
    HostWebCodec codec;
    StorageManager storage(fs, codec);
    storage.begin();

    FakeMotionBackend backend;
    MotionController ctrl(backend, storage);
    HomingOrchestrator homing(backend, ctrl, storage);
    ProbeOrchestrator probe(backend, ctrl, storage);
    FakeWifiControl wifi;
    MockDisplayCanvas canvas;
    UiEngine ui(canvas, ctrl, homing, probe, storage, &wifi);

    SafetyInputsSnapshot safety {};
    auto send = [&](InputEvent ev, uint32_t nowMs) {
        ui.handleEvent(ev, nowMs);
        ctrl.update(safety);
        ui.render(nowMs);
    };

    ui.render(0);
    // QuickMenu -> Menu/Settings tile (-1) -> TopMenu -> Settings (index 5)
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 10);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -1, 0}, 13);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 16);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 5, 0}, 20);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 30);
    ASSERT_EQ(ui.screen(), UiScreen::SettingsMenu);

    // Scroll to Wi-Fi & Web UI... (index 12 after adding Toast timeout)
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 12, 0}, 40);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 50);
    ASSERT_EQ(ui.screen(), UiScreen::WifiMenu);
    ASSERT_TRUE(canvas.containsText("WiFi: OFF"));

    // Toggle WiFi ON
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 60);
    ASSERT_TRUE(wifi.isEnabled());
    ASSERT_TRUE(canvas.containsText("WiFi: ON"));
    ASSERT_TRUE(canvas.containsText("RouterLift-Setup"));
    ASSERT_TRUE(canvas.containsText("192.168.4.1"));

    // Scroll to WiFi Boot (index 4: WiFi, Mode, SSID, IP, WiFi Boot) and toggle
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 4, 0}, 70);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 80);
    ASSERT_TRUE(storage.getConfig().wifi.enabledOnBoot);

    // Scroll to Reset AP Defaults (index 5) -> ConfirmDialog -> Yes
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 90);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 100);
    ASSERT_EQ(ui.screen(), UiScreen::ConfirmDialog);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 110);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 120);
    ASSERT_EQ(ui.screen(), UiScreen::WifiMenu);
    ASSERT_EQ(wifi.resetCalls, 1);

    // Back -> SettingsMenu -> TopMenu -> QuickMenu -> hold MenuBack -> MainOperating
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 130);
    ASSERT_EQ(ui.screen(), UiScreen::SettingsMenu);
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 140);
    ASSERT_EQ(ui.screen(), UiScreen::TopMenu);
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 145);
    ASSERT_EQ(ui.screen(), UiScreen::QuickMenu);
    send({InputEventType::ButtonLongPress, ButtonId::MenuBack, 0, 100}, 150);
    ASSERT_EQ(ui.screen(), UiScreen::MainOperating);
}

void testInputTestDiagnosticsMenu() {
    MemoryFileSystem fs;
    HostWebCodec codec;
    StorageManager storage(fs, codec);
    storage.begin();

    FakeMotionBackend backend;
    backend.lift.minTriggered = true;
    backend.lift.maxTriggered = false;
    backend.fence.minTriggered = true;

    MotionController ctrl(backend, storage);
    HomingOrchestrator homing(backend, ctrl, storage);
    ProbeOrchestrator probe(backend, ctrl, storage);
    MockDisplayCanvas canvas;
    UiEngine ui(canvas, ctrl, homing, probe, storage);

    SafetyInputsSnapshot safety {};
    auto send = [&](InputEvent ev, uint32_t nowMs) {
        ui.handleEvent(ev, nowMs);
        ctrl.update(safety);
        ui.render(nowMs);
    };

    ui.render(0);

    // QuickMenu -> Menu/Settings tile (-1) -> TopMenu -> Input Test (index 6)
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 10);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -1, 0}, 13);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 16);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 6, 0}, 20);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 30);
    ASSERT_EQ(ui.screen(), UiScreen::InputTestMenu);
    ASSERT_TRUE(canvas.containsText("INPUT TEST"));
    ASSERT_TRUE(canvas.containsText("Lift Min:  TRIG"));
    ASSERT_TRUE(canvas.containsText("Lift Max:  open"));
    ASSERT_TRUE(canvas.containsText("Fence Min: TRIG"));

    // Scroll down to inspect Fence Max (N/A), E-Stop, Spindle, Probe, Axis Btn, Enc Btn
    safety.estopActive = true;
    safety.spindleRunning = true;
    safety.probeTriggered = true;
    safety.btnAxisSwapPressed = true;
    safety.btnEncoderSwPressed = true;
    ctrl.update(safety);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 5, 0}, 40);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Estop);
    ASSERT_EQ(ui.screen(), UiScreen::InputTestMenu);
    ASSERT_TRUE(canvas.containsText("INPUT TEST [ESTOP]"));
    ASSERT_TRUE(canvas.containsText("Fence Max: N/A"));
    ASSERT_TRUE(canvas.containsText("E-Stop:    TRIG*"));
    ASSERT_TRUE(canvas.containsText("Spindle:   RUN"));

    // Scroll to bottom rows (Probe, Axis Btn, Enc Btn)
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 3, 0}, 50);
    ASSERT_TRUE(canvas.containsText("Probe:     TRIG"));
    ASSERT_TRUE(canvas.containsText("Axis Btn:  HELD"));
    ASSERT_TRUE(canvas.containsText("Enc Btn:   HELD"));

    // Release E-Stop physical switch and clear latch via OK while staying in InputTestMenu
    safety.estopActive = false;
    safety.spindleRunning = false;
    safety.probeTriggered = false;
    safety.btnAxisSwapPressed = false;
    safety.btnEncoderSwPressed = false;
    ctrl.update(safety);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 60);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);
    ASSERT_EQ(ui.screen(), UiScreen::InputTestMenu);
    ASSERT_TRUE(canvas.containsText("INPUT TEST"));

    // Exit InputTestMenu -> TopMenu -> QuickMenu -> hold MenuBack -> MainOperating
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 70);
    ASSERT_EQ(ui.screen(), UiScreen::TopMenu);
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 75);
    ASSERT_EQ(ui.screen(), UiScreen::QuickMenu);
    send({InputEventType::ButtonLongPress, ButtonId::MenuBack, 0, 100}, 80);
    ASSERT_EQ(ui.screen(), UiScreen::MainOperating);
}

void testSetupWizardFirstBootAndResetFlow() {
    MemoryFileSystem fs;
    HostWebCodec codec;
    StorageManager storage(fs, codec);
    storage.begin();

    FakeMotionBackend backend;
    MotionController ctrl(backend, storage);
    HomingOrchestrator homing(backend, ctrl, storage);
    ProbeOrchestrator probe(backend, ctrl, storage);
    MockDisplayCanvas canvas;
    UiEngine ui(canvas, ctrl, homing, probe, storage);

    int appliedCount = 0;
    SystemConfig lastApplied {};
    ui.setConfigAppliedCallback([&](const SystemConfig& cfg) {
        ++appliedCount;
        lastApplied = cfg;
    });

    SafetyInputsSnapshot safety {};
    auto send = [&](InputEvent ev, uint32_t nowMs) {
        ui.handleEvent(ev, nowMs);
        ctrl.update(safety);
        ui.render(nowMs);
    };

    // Fresh defaults -> startSetupWizardIfNeeded() opens Step 0
    const SystemConfig initialCfg = storage.getConfig();
    ASSERT_FALSE(initialCfg.setupWizardDone);
    ASSERT_TRUE(ui.startSetupWizardIfNeeded());
    ui.render(0);
    ASSERT_EQ(ui.screen(), UiScreen::SetupWizard);
    ASSERT_TRUE(canvas.containsText("SETUP WIZARD"));

    // Step 0 -> Step 1 (Lift steps/rev): 200 -> 400
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 10);
    ASSERT_TRUE(canvas.containsText("SETUP 1/8: Lift"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 20);
    ASSERT_TRUE(canvas.containsText("400"));

    // Step 2 (Lift microsteps): 16 -> 32
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 30);
    ASSERT_TRUE(canvas.containsText("SETUP 2/8: Lift"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 40);
    ASSERT_TRUE(canvas.containsText("32"));

    // Step 3 (Lift gear ratio): 1.00 -> 1.50
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 50);
    ASSERT_TRUE(canvas.containsText("SETUP 3/8: Lift"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 10, 0}, 60);
    ASSERT_TRUE(canvas.containsText("1.50"));

    // Step 4 (Lift mm/rev): +4 clicks = +1.00 mm
    const float expectedLiftMmRev = initialCfg.lift.mmPerRev + 1.00f;
    char expectedBuf[32];
    std::snprintf(expectedBuf, sizeof(expectedBuf), "%.2f mm", static_cast<double>(expectedLiftMmRev));
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 70);
    ASSERT_TRUE(canvas.containsText("SETUP 4/8: Lift"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 4, 0}, 80);
    ASSERT_TRUE(canvas.containsText(expectedBuf));

    // Step 5 (Fence steps/rev): keep 200
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 90);
    ASSERT_TRUE(canvas.containsText("SETUP 5/8: Fence"));
    ASSERT_TRUE(canvas.containsText("200"));

    // Step 6 (Fence microsteps): 16 -> 8
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 100);
    ASSERT_TRUE(canvas.containsText("SETUP 6/8: Fence"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -1, 0}, 110);
    ASSERT_TRUE(canvas.containsText("8"));

    // Step 7 (Fence gear ratio): 1.00 -> 2.00
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 120);
    ASSERT_TRUE(canvas.containsText("SETUP 7/8: Fence"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 20, 0}, 130);
    ASSERT_TRUE(canvas.containsText("2.00"));

    // Step 8 (Fence mm/rev): +8 clicks = +2.00 mm
    const float expectedFenceMmRev = initialCfg.fence.mmPerRev + 2.00f;
    std::snprintf(expectedBuf, sizeof(expectedBuf), "%.2f mm", static_cast<double>(expectedFenceMmRev));
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 140);
    ASSERT_TRUE(canvas.containsText("SETUP 8/8: Fence"));
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 8, 0}, 150);
    ASSERT_TRUE(canvas.containsText(expectedBuf));

    // Step 9 (Confirm) -> Save
    char expectedLiftSummary[32];
    char expectedFenceSummary[32];
    std::snprintf(expectedLiftSummary, sizeof(expectedLiftSummary), "Z:400/32 g1.5 %.2f",
                  static_cast<double>(expectedLiftMmRev));
    std::snprintf(expectedFenceSummary, sizeof(expectedFenceSummary), "X:200/8 g2.0 %.2f",
                  static_cast<double>(expectedFenceMmRev));
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 160);
    ASSERT_TRUE(canvas.containsText("SETUP: CONFIRM"));
    ASSERT_TRUE(canvas.containsText(expectedLiftSummary));
    ASSERT_TRUE(canvas.containsText(expectedFenceSummary));
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 170);

    ASSERT_EQ(ui.screen(), UiScreen::MainOperating);
    ASSERT_EQ(appliedCount, 1);
    const SystemConfig saved = storage.getConfig();
    ASSERT_TRUE(saved.setupWizardDone);
    ASSERT_EQ(saved.lift.stepsPerRev, 400u);
    ASSERT_EQ(saved.lift.microsteps, 32u);
    ASSERT_NEAR(saved.lift.gearRatio, 1.50f, 1e-4f);
    ASSERT_NEAR(saved.lift.mmPerRev, expectedLiftMmRev, 1e-4f);
    ASSERT_EQ(saved.fence.stepsPerRev, 200u);
    ASSERT_EQ(saved.fence.microsteps, 8u);
    ASSERT_NEAR(saved.fence.gearRatio, 2.00f, 1e-4f);
    ASSERT_NEAR(saved.fence.mmPerRev, expectedFenceMmRev, 1e-4f);
    ASSERT_NEAR(lastApplied.lift.mmPerRev, expectedLiftMmRev, 1e-4f);
    ASSERT_FALSE(ui.startSetupWizardIfNeeded());

    // QuickMenu -> Menu/Settings tile (-1) -> TopMenu -> Settings -> Reset Defaults (index 13) -> YES -> auto-launches SetupWizard
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 180);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -1, 0}, 183);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 186);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 5, 0}, 190); // Settings
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 200);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 13, 0}, 210); // Reset Defaults
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 220);
    ASSERT_EQ(ui.screen(), UiScreen::ConfirmDialog);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 230); // YES
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 240);

    ASSERT_EQ(ui.screen(), UiScreen::SetupWizard);
    ASSERT_FALSE(storage.getConfig().setupWizardDone);

    // Skipping at Step 0 via MenuBack marks setupWizardDone=true and returns to MainOperating
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 250);
    ASSERT_EQ(ui.screen(), UiScreen::MainOperating);
    ASSERT_TRUE(storage.getConfig().setupWizardDone);

    // Cycle step mode on MainOperating: Coarse -> Fine -> Ultrafine (renders 2 decimals + ULTRA)
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 260);
    ASSERT_TRUE(canvas.containsText("Step: 0.10mm (FINE)"));
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 270);
    ASSERT_TRUE(canvas.containsText("Step: 0.01mm (ULTRA)"));
    ASSERT_TRUE(canvas.containsText("+14.50 mm"));
}

void testHomingResultToastsAndAxisSpecificAbsError() {
    MemoryFileSystem fs;
    HostWebCodec codec;
    StorageManager storage(fs, codec);
    storage.begin();

    FakeMotionBackend backend;
    backend.lift.homed = false;
    backend.fence.homed = false;

    MotionController ctrl(backend, storage);
    HomingOrchestrator homing(backend, ctrl, storage);
    ProbeOrchestrator probe(backend, ctrl, storage);
    MockDisplayCanvas canvas;
    UiEngine ui(canvas, ctrl, homing, probe, storage);

    SafetyInputsSnapshot safety {};
    auto tick = [&](uint32_t nowMs) {
        ctrl.update(safety);
        homing.update(safety);
        probe.update(safety);
        ui.render(nowMs);
    };
    auto send = [&](InputEvent ev, uint32_t nowMs) {
        ui.handleEvent(ev, nowMs);
        tick(nowMs);
    };

    tick(0);

    // Trigger Lift homing failure -> OLED shows failure toast and ABS mode reports "Lift not homed"
    ASSERT_EQ(homing.startHomeAxis(AxisId::Lift), BlockReason::None);
    tick(10);
    ASSERT_TRUE(homing.isActive());
    backend.finishHoming(AxisId::Lift, false);
    tick(20);
    ASSERT_FALSE(homing.isActive());
    ASSERT_FALSE(backend.isHomed(AxisId::Lift));
    ASSERT_TRUE(canvas.containsText("Lift homing failed"));

    // Try switching Mode -> ABS via QuickMenu -> Menu/Settings tile -> TopMenu -> Mode: REL -> "Lift not homed"
    send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 30);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -1, 0}, 33);
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 36);
    send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 40); // Mode: REL
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 50);
    ASSERT_TRUE(canvas.containsText("Lift not homed"));

    // Successful Lift homing -> OLED shows "Homing OK!" and Mode switches cleanly to ABS
    ASSERT_EQ(homing.startHomeAxis(AxisId::Lift), BlockReason::None);
    tick(60);
    backend.finishHoming(AxisId::Lift, true);
    tick(70);
    ASSERT_TRUE(canvas.containsText("Homing OK!"));
    send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 80);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Absolute);
    ASSERT_TRUE(canvas.containsText("Mode -> ABS"));
}

} // namespace

int main() {
    testReadOnlyStatusEndpointAndJsonEscaping();
    testConfigToolsPresetsEndpointsAndSafetyBoundary();
    testUiEngineWifiSubmenuFlow();
    testInputTestDiagnosticsMenu();
    testSetupWizardFirstBootAndResetFlow();
    testHomingResultToastsAndAxisSpecificAbsError();

    std::printf("Phase 6 host tests: %d run, %d failed\n", gTestsRun, gTestsFailed);
    return (gTestsFailed == 0) ? 0 : 1;
}
