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

class MockDisplayCanvas : public IDisplayCanvas {
public:
    struct DrawnText {
        int16_t x;
        int16_t yTop;
        FontSize size;
        uint8_t color;
        std::string text;
    };

    uint16_t width() const override { return 128; }
    uint16_t height() const override { return 64; }

    uint16_t lineHeight(FontSize size) const override {
        switch (size) {
            case FontSize::Small:  return 10;
            case FontSize::Medium: return 14;
            case FontSize::Large:  return 20;
        }
        return 10;
    }

    uint16_t textWidth(FontSize size, const char* text) const override {
        if (!text) return 0;
        const uint16_t charW = (size == FontSize::Large) ? 10 : ((size == FontSize::Medium) ? 7 : 6);
        return static_cast<uint16_t>(std::strlen(text) * charW);
    }

    struct DrawnRect {
        int16_t x;
        int16_t y;
        int16_t w;
        int16_t h;
        uint8_t color;
    };

    struct DrawnBitmap {
        int16_t x;
        int16_t y;
        uint16_t w;
        uint16_t h;
        uint8_t color;
        const uint8_t* bits;
    };

    void clear() override {
        texts.clear();
        frames.clear();
        boxes.clear();
        bitmaps.clear();
        boxCount = 0;
        frameCount = 0;
        drawColor = 1;
    }

    void setDrawColor(uint8_t color) override { drawColor = color; }

    void drawText(int16_t x, int16_t yTop, FontSize size, const char* text) override {
        if (text) {
            texts.push_back({x, yTop, size, drawColor, text});
        }
    }

    void drawHLine(int16_t, int16_t, int16_t) override {}
    void drawFrame(int16_t x, int16_t y, int16_t w, int16_t h) override {
        ++frameCount;
        frames.push_back({x, y, w, h, drawColor});
    }
    void drawBox(int16_t x, int16_t y, int16_t w, int16_t h) override {
        ++boxCount;
        boxes.push_back({x, y, w, h, drawColor});
    }
    void drawXbm(int16_t x, int16_t y, uint16_t w, uint16_t h, const uint8_t* bits) override {
        bitmaps.push_back({x, y, w, h, drawColor, bits});
    }
    void sendBuffer() override { ++sendCount; }

    bool containsText(const std::string& needle) const {
        for (const auto& t : texts) {
            if (t.text.find(needle) != std::string::npos) {
                return true;
            }
        }
        return false;
    }

    bool hasBottomRectAt(int16_t rx, int16_t rw, bool filledWhite = false) const {
        const auto& vec = filledWhite ? boxes : frames;
        for (const auto& r : vec) {
            if (r.x == rx && r.y == 50 && r.w == rw && r.h == 14 && r.color == 1) {
                return true;
            }
        }
        return false;
    }

    bool hasSoftKeyText(const std::string& label, bool rightSide, uint8_t color = 1) const {
        for (const auto& t : texts) {
            if (t.text == label && t.yTop == 52 && t.color == color) {
                if (!rightSide && t.x >= 0 && t.x < 63) return true;
                if (rightSide && t.x >= 65 && t.x < 128) return true;
            }
        }
        return false;
    }

    bool upperContentClearsSoftKeyBar() const {
        for (const auto& t : texts) {
            if (t.yTop < 50) {
                const int16_t bottom = static_cast<int16_t>(t.yTop + lineHeight(t.size));
                if (bottom > 50) {
                    return false;
                }
            }
        }
        return true;
    }

    uint8_t drawColor = 1;
    int boxCount = 0;
    int frameCount = 0;
    int sendCount = 0;
    std::vector<DrawnText> texts;
    std::vector<DrawnRect> frames;
    std::vector<DrawnRect> boxes;
    std::vector<DrawnBitmap> bitmaps;
};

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

class MinimalTestCodec : public IStorageCodec {
public:
    std::string serializeConfig(const SystemConfig&) const override { return "CFG"; }
    bool deserializeConfig(const std::string& text, SystemConfig& out, std::string*) const override {
        if (text != "CFG") return false;
        out = SystemConfig::makeDefaults();
        return true;
    }
    std::string serializeTools(const std::vector<ToolEntry>&) const override { return "TOOLS"; }
    bool deserializeTools(const std::string& text, std::vector<ToolEntry>& out, std::string*) const override {
        if (text != "TOOLS") return false;
        out.clear();
        return true;
    }
    std::string serializePresets(const PresetLists&) const override { return "PRESETS"; }
    bool deserializePresets(const std::string& text, PresetLists& out, std::string*) const override {
        if (text != "PRESETS") return false;
        out = PresetLists{};
        return true;
    }
};

class FakeMotionBackend : public IMotionBackend {
public:
    struct AxisState {
        bool homed = false;
        bool homing = false;
        bool moving = false;
        bool paused = false;
        bool estop = false;
        float posMm = 0.0f;
        float targetMm = 0.0f;
        float minLimitMm = -50.0f;
        float maxLimitMm = 75.0f;
        HomingDoneCallback homingCb;
    };

    AxisState lift;
    AxisState fence;

    FakeMotionBackend() {
        lift = {false, false, false, false, false, 0.0f, 0.0f, -50.0f, 75.0f, nullptr};
        fence = {false, false, false, false, false, 0.0f, 0.0f, -10.0f, 150.0f, nullptr};
    }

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
    bool isEndstopTriggered(AxisId, bool) const override { return false; }

    bool moveRelative(AxisId id, float distanceMm, float) override {
        auto& s = st(id);
        if (s.estop) return false;
        s.targetMm = s.posMm + distanceMm;
        s.moving = true;
        s.paused = false;
        return true;
    }

    bool moveAbsolute(AxisId id, float targetMachMm, float) override {
        auto& s = st(id);
        if (s.estop || !s.homed) return false;
        s.targetMm = targetMachMm;
        s.moving = true;
        s.paused = false;
        return true;
    }

    bool startHoming(AxisId id, HomingDoneCallback callback = nullptr) override {
        auto& s = st(id);
        if (s.estop) return false;
        s.homing = true;
        s.homed = false;
        s.homingCb = std::move(callback);
        return true;
    }

    void abortHoming(AxisId id) override {
        st(id).homing = false;
        st(id).homingCb = nullptr;
    }

    bool pause(AxisId id) override {
        auto& s = st(id);
        if (!s.moving || s.paused) return false;
        s.paused = true;
        return true;
    }

    bool resume(AxisId id) override {
        auto& s = st(id);
        if (!s.paused) return false;
        s.paused = false;
        return true;
    }

    bool fastStop(AxisId id) override {
        auto& s = st(id);
        s.moving = false;
        s.paused = false;
        s.homing = false;
        return true;
    }

    void fastStopAll() override {
        fastStop(AxisId::Lift);
        fastStop(AxisId::Fence);
    }

    void emergencyStopAll(bool) override {
        for (AxisId id : {AxisId::Lift, AxisId::Fence}) {
            auto& s = st(id);
            s.estop = true;
            s.moving = false;
            s.paused = false;
            s.homing = false;
            s.homed = false;
        }
    }

    void clearEmergencyStopAll(bool) override {
        lift.estop = false;
        fence.estop = false;
    }

    void finishMove(AxisId id) {
        auto& s = st(id);
        s.posMm = s.targetMm;
        s.moving = false;
        s.paused = false;
    }
};

struct Harness {
    MemoryFileSystem fs;
    MinimalTestCodec codec;
    StorageManager storage {fs, codec};
    MockDisplayCanvas canvas;
    FakeMotionBackend backend;
    MotionController ctrl {backend, storage};
    HomingOrchestrator homing {backend, ctrl, storage};
    ProbeOrchestrator probe {backend, ctrl, storage};
    UiEngine ui {canvas, ctrl, homing, probe, storage};
    SafetyInputsSnapshot safety {};

    Harness() {
        storage.begin();
        tick(0);
    }

    void tick(uint32_t nowMs) {
        ctrl.update(safety);
        homing.update(safety);
        probe.update(safety);
        ui.render(nowMs);
    }

    void send(InputEvent ev, uint32_t nowMs) {
        ui.handleEvent(ev, nowMs);
        tick(nowMs);
    }
};

void testMainScreenAndHoldToExitGuard() {
    Harness h;
    ASSERT_EQ(h.ui.screen(), UiScreen::MainOperating);
    ASSERT_FALSE(h.ui.wantsMenuExitHoldBar());
    ASSERT_TRUE(h.canvas.containsText("[LIFT] REL"));
    ASSERT_TRUE(h.canvas.containsText("TBL"));
    ASSERT_TRUE(h.canvas.containsText("Step: 1.00mm"));

    // Idle unhomed on MainOperating: status=Pulse, statusFault=Off, axisSwap=Off, menuBack=Off
    {
        const auto d = h.ui.computeLedDirective(0);
        ASSERT_EQ(d.menuBack, LedPattern::Off);
        ASSERT_EQ(d.axisSwap, LedPattern::Off);
        ASSERT_EQ(d.status, LedPattern::Pulse);
        ASSERT_EQ(d.statusFault, LedPattern::Off);
    }

    // Swap axis to Fence -> axisSwap=SolidOn, swap back to Lift -> axisSwap=Off
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 50);
    ASSERT_EQ(h.ui.computeLedDirective(50).axisSwap, LedPattern::SolidOn);
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 70);
    ASSERT_EQ(h.ui.computeLedDirective(70).axisSwap, LedPattern::Off);

    // Enter QuickMenu -> wantsMenuExitHoldBar becomes true, LED MenuBack = SolidOn
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 100);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    ASSERT_TRUE(h.ui.wantsMenuExitHoldBar());
    ASSERT_EQ(h.ui.computeLedDirective(100).menuBack, LedPattern::SolidOn);

    // Short press MenuBack inside QuickMenu must NOT exit
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 120);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    ASSERT_TRUE(h.canvas.containsText("Hold Back to exit"));

    // Hold start + progress draws hold bar without toast overlap and uses XOR color (2) on text
    h.send({InputEventType::ButtonHoldStart, ButtonId::MenuBack, 0, 0}, 300);
    h.send({InputEventType::ButtonHoldProgress, ButtonId::MenuBack, 0, 50}, 500);
    ASSERT_FALSE(h.canvas.containsText("Hold Back to exit"));
    ASSERT_TRUE(h.canvas.containsText("Hold to exit menu..."));
    {
        bool foundXorText = false;
        for (const auto& t : h.canvas.texts) {
            if (t.text == "Hold to exit menu..." && t.color == 2) {
                foundXorText = true;
                break;
            }
        }
        ASSERT_TRUE(foundXorText);
    }
    ASSERT_EQ(h.ui.computeLedDirective(500).menuBack, LedPattern::Pulse);

    // Early release cancels exit and stays in QuickMenu
    h.send({InputEventType::ButtonHoldCancel, ButtonId::MenuBack, 0, 0}, 600);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    ASSERT_FALSE(h.canvas.containsText("Hold to exit menu"));

    // Full long press exits safely back to MainOperating
    h.send({InputEventType::ButtonLongPress, ButtonId::MenuBack, 0, 100}, 1000);
    ASSERT_EQ(h.ui.screen(), UiScreen::MainOperating);
    ASSERT_FALSE(h.ui.wantsMenuExitHoldBar());
    ASSERT_EQ(h.ui.computeLedDirective(1000).menuBack, LedPattern::Off);
}

void testMenusPresetsToolsAndSettings() {
    Harness h;
    h.backend.lift.homed = true;
    h.backend.fence.homed = true;
    h.backend.lift.posMm = 12.0f;
    h.ctrl.setLiftRealZeroMach(0.0f);
    h.tick(100);

    // LED ready state when both homed: eStop Green SolidOn, eStop Red Off
    {
        const auto d = h.ui.computeLedDirective(100);
        ASSERT_EQ(d.status, LedPattern::SolidOn);
        ASSERT_EQ(d.statusFault, LedPattern::Off);
    }

    // Open QuickMenu -> Menu/Settings tile (index 2) -> TopMenu -> Presets (item index 2) -> Save Current Pos
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 200);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 203);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 206);
    ASSERT_EQ(h.ui.screen(), UiScreen::TopMenu);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 210);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 220);
    ASSERT_EQ(h.ui.screen(), UiScreen::PresetsMenu);
    ASSERT_TRUE(h.canvas.containsText("PRESETS: Lift"));
    ASSERT_TRUE(h.canvas.containsText("+ Save Current Pos"));

    // Select "+ Save Current Pos" (index 0 since empty)
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 230);
    ASSERT_EQ(h.storage.getPresets(AxisId::Lift).size(), 1u);
    ASSERT_EQ(h.storage.getPresets(AxisId::Fence).size(), 0u);
    ASSERT_TRUE(h.canvas.containsText("Preset 1 (12.0)"));

    // Back to TopMenu -> Tools & Change (item index 4)
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 240);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 4, 0}, 250); // index 0 -> 4
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 260);
    ASSERT_EQ(h.ui.screen(), UiScreen::ToolsMenu);

    // "+ Add Tool (mm)" is index 3 -> opens NumberEditor
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 3, 0}, 270);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 280);
    ASSERT_EQ(h.ui.screen(), UiScreen::NumberEditor);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 4, 0}, 290); // 6.0 + 4*0.5 = 8.0
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 300);
    ASSERT_EQ(h.ui.screen(), UiScreen::ToolsMenu);
    ASSERT_EQ(h.storage.getTools().size(), 1u);
    ASSERT_NEAR(h.storage.getTools()[0].diameterMm, 8.0f, 1e-4f);

    // Select the new tool via ToolSelectMenu
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -3, 0}, 310); // index 0 ("Tool: None")
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 320);
    ASSERT_EQ(h.ui.screen(), UiScreen::ToolSelectMenu);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 330); // select 8.0mm Bit
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 340);
    ASSERT_EQ(h.ui.screen(), UiScreen::ToolsMenu);
    ASSERT_TRUE(h.ctrl.snapshot().activeTool.has_value());
    ASSERT_TRUE(h.ctrl.snapshot().recalibratePromptPending);
    ASSERT_TRUE(h.ctrl.snapshot().liftRealZeroSet);

    // Settings -> Coarse Step NumberEditor persists change to StorageManager
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 350); // TopMenu
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 5, 0}, 360);     // Settings
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 370);
    ASSERT_EQ(h.ui.screen(), UiScreen::SettingsMenu);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 380); // Coarse Step
    ASSERT_EQ(h.ui.screen(), UiScreen::NumberEditor);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 390);     // 1.0 + 2*0.5 = 2.0
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 400);
    ASSERT_NEAR(h.storage.getConfig().ui.coarseStepMm, 2.0f, 1e-4f);

    // Exit back to MainOperating -> RecalibratePrompt appears automatically and can be dismissed
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 410); // Settings -> TopMenu
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 415); // TopMenu -> QuickMenu
    h.send({InputEventType::ButtonLongPress, ButtonId::MenuBack, 0, 100}, 420); // QuickMenu -> MainOperating
    ASSERT_EQ(h.ui.screen(), UiScreen::RecalibratePrompt);
    ASSERT_TRUE(h.canvas.containsText("RECALIBRATE Z?"));
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 430); // Dismiss (Keep Zero)
    ASSERT_EQ(h.ui.screen(), UiScreen::MainOperating);
    ASSERT_FALSE(h.ctrl.snapshot().recalibratePromptPending);
    ASSERT_TRUE(h.ctrl.snapshot().liftRealZeroSet);
}

void testProbeConfirmEstopAndLedDirectives() {
    Harness h;
    h.backend.lift.homed = true;
    h.backend.fence.homed = true;
    h.tick(100);

    // Open QuickMenu -> Settings/Menu tile (index 2) -> TopMenu -> Zero & Calibrate (index 3) -> Auto Tool Probe (index 3) -> ConfirmDialog
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 200);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 203);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 206);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 3, 0}, 210);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 220);
    ASSERT_EQ(h.ui.screen(), UiScreen::ZeroMenu);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 3, 0}, 230);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 240);
    ASSERT_EQ(h.ui.screen(), UiScreen::ConfirmDialog);
    ASSERT_TRUE(h.probe.isWaitingConfirm());

    // Toggle NO -> YES and confirm -> starts Auto-Probe on MainOperating!
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 250);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 260);
    ASSERT_TRUE(h.probe.isActive());
    ASSERT_TRUE(h.canvas.containsText("AUTO PROBING"));
    {
        const auto d = h.ui.computeLedDirective(260);
        ASSERT_EQ(d.menuBack, LedPattern::Off);
        ASSERT_EQ(d.status, LedPattern::FastBlink);
        ASSERT_EQ(d.statusFault, LedPattern::Off);
    }

    // MenuBack aborts probing
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 270);
    ASSERT_FALSE(h.probe.isActive());

    // Moving & Paused states: Moving -> status=FastBlink, Paused -> both Green & Red SolidOn
    ASSERT_EQ(h.ctrl.jogRelative(AxisId::Lift, 5.0f), BlockReason::None);
    h.tick(280);
    ASSERT_EQ(h.ctrl.snapshot().state, SystemState::Moving);
    ASSERT_EQ(h.ui.computeLedDirective(280).status, LedPattern::FastBlink);
    ASSERT_EQ(h.ui.computeLedDirective(280).statusFault, LedPattern::Off);

    ASSERT_TRUE(h.ctrl.togglePauseResume());
    h.tick(285);
    ASSERT_EQ(h.ctrl.snapshot().state, SystemState::Paused);
    ASSERT_EQ(h.ui.computeLedDirective(285).status, LedPattern::SolidOn);
    ASSERT_EQ(h.ui.computeLedDirective(285).statusFault, LedPattern::SolidOn);

    h.ctrl.abortMotion();
    h.tick(290);
    ASSERT_EQ(h.ctrl.snapshot().state, SystemState::Idle);

    // Spindle running interlock: eStop Green Off, eStop Red FastBlink
    h.safety.spindleRunning = true;
    h.tick(300);
    {
        const auto d = h.ui.computeLedDirective(300);
        ASSERT_EQ(d.status, LedPattern::Off);
        ASSERT_EQ(d.statusFault, LedPattern::FastBlink);
    }
    // Requesting probe while spindle running shows spindle block toast & keeps Red FastBlink for 2s
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 310); // QuickMenu (Home=0)
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 320);     // Probe tile (1)
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 350);
    h.safety.spindleRunning = false;
    h.tick(400);
    ASSERT_EQ(h.ui.computeLedDirective(400).status, LedPattern::Off);
    ASSERT_EQ(h.ui.computeLedDirective(400).statusFault, LedPattern::FastBlink);
    // Exit QuickMenu back to MainOperating and verify after 2s window expires it returns to Ready
    h.send({InputEventType::ButtonLongPress, ButtonId::MenuBack, 0, 100}, 420);
    ASSERT_EQ(h.ui.computeLedDirective(2400).status, LedPattern::SolidOn);
    ASSERT_EQ(h.ui.computeLedDirective(2400).statusFault, LedPattern::Off);

    // E-Stop overlay & clear acknowledgement: eStop Green Off, eStop Red Pulse
    h.safety.estopActive = true;
    h.tick(2500);
    ASSERT_TRUE(h.canvas.containsText("!! E-STOP !!"));
    ASSERT_EQ(h.ui.computeLedDirective(2500).status, LedPattern::Off);
    ASSERT_EQ(h.ui.computeLedDirective(2500).statusFault, LedPattern::Pulse);
    h.safety.estopActive = false;
    h.tick(2520);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 2530);
    ASSERT_EQ(h.ctrl.snapshot().state, SystemState::Idle);
    ASSERT_EQ(h.ui.computeLedDirective(2530).status, LedPattern::Pulse); // E-Stop invalidated homing
    ASSERT_EQ(h.ui.computeLedDirective(2530).statusFault, LedPattern::Off);
}

void testSoftKeyFooterAcrossScreens() {
    Harness h;
    h.backend.lift.homed = true;
    h.backend.fence.homed = true;
    h.tick(50);

    // MainOperating Idle REL -> StepSize / Menu in two bottom boxes
    ASSERT_TRUE(h.canvas.hasBottomRectAt(0, 63));
    ASSERT_TRUE(h.canvas.hasBottomRectAt(65, 63));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("StepSize", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Menu", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());

    // Moving -> Pause / Abort; Paused -> Resume / Abort
    ASSERT_EQ(h.ctrl.jogRelative(AxisId::Lift, 4.0f), BlockReason::None);
    h.tick(60);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Pause", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Abort", true));
    ASSERT_TRUE(h.ctrl.togglePauseResume());
    h.tick(70);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Resume", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Abort", true));
    h.ctrl.abortMotion();
    h.tick(80);

    // Idle ABS -> Move / Menu
    ASSERT_EQ(h.ctrl.setControlMode(ControlMode::Absolute), BlockReason::None);
    h.tick(90);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Move", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Menu", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());

    // QuickMenu -> Home / Hold:Exit, then Settings tile -> TopMenu -> Select / Back
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 100);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    ASSERT_TRUE(h.canvas.hasBottomRectAt(0, 63));
    ASSERT_TRUE(h.canvas.hasBottomRectAt(65, 63));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Home", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Hold:Exit", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());

    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 103); // Menu tile (index 2)
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 106);
    ASSERT_EQ(h.ui.screen(), UiScreen::TopMenu);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Select", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Back", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());

    // Settings -> NumberEditor -> Save / Cancel, non-overlapping upper text
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 5, 0}, 110);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 120);
    ASSERT_EQ(h.ui.screen(), UiScreen::SettingsMenu);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Edit", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Back", true));
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 130);
    ASSERT_EQ(h.ui.screen(), UiScreen::NumberEditor);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Save", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Cancel", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 140); // back to Settings

    // ConfirmDialog via Zero -> Auto Tool Probe: No (Turn) / Cancel, then YES inverted / Cancel
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 150); // TopMenu
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 3, 0}, 160);     // Zero & Calibrate
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 170);
    ASSERT_EQ(h.ui.screen(), UiScreen::ZeroMenu);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 3, 0}, 180);     // Auto Tool Probe
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 190);
    ASSERT_EQ(h.ui.screen(), UiScreen::ConfirmDialog);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("No (Turn)", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Cancel", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());

    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 200);
    ASSERT_TRUE(h.canvas.hasBottomRectAt(0, 63, true));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("YES", false, 0));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Cancel", true));

    // Confirm -> SequenceProgress (Auto-Probing) -> Pause / Abort
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 210);
    ASSERT_TRUE(h.probe.isActive());
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Pause", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Abort", true));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 220);

    // EstopOverlay -> active: left empty, right empty; released: left Clear, right empty
    h.safety.estopActive = true;
    h.tick(230);
    {
        bool foundCenteredTitle = false;
        for (const auto& t : h.canvas.texts) {
            if (t.text == "!! E-STOP !!" && t.x == 22) {
                foundCenteredTitle = true;
                break;
            }
        }
        ASSERT_TRUE(foundCenteredTitle);
    }
    ASSERT_TRUE(h.canvas.hasBottomRectAt(0, 63));
    ASSERT_TRUE(h.canvas.hasBottomRectAt(65, 63));
    ASSERT_FALSE(h.canvas.hasSoftKeyText("Clear", false));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());

    h.safety.estopActive = false;
    h.tick(240);
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Clear", false));
    ASSERT_TRUE(h.canvas.upperContentClearsSoftKeyBar());
}

void testConfigurableToastTimeoutAndSpindleBlock() {
    Harness h;
    SystemConfig cfg = h.storage.getConfig();
    cfg.ui.toastDurationMs = 500;
    ASSERT_TRUE(h.storage.updateConfig(cfg, false).ok);

    // Trigger toast via showToast -> uses configured 500 ms timeout
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 1000);
    h.tick(1400);
    ASSERT_TRUE(h.canvas.containsText("Step: FINE"));
    {
        bool drewToastClearBox = false;
        for (const auto& b : h.canvas.boxes) {
            if (b.x == 0 && b.y == 50 && b.w == 128 && b.h == 14 && b.color == 0) {
                drewToastClearBox = true;
                break;
            }
        }
        ASSERT_TRUE(drewToastClearBox);
    }

    // At t = 1500 (>= 1000 + 500), toast expires revealing soft keys
    h.tick(1500);
    ASSERT_FALSE(h.canvas.containsText("Step: FINE"));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("StepSize", false));

    // Verify spindle-block LED stays active independently of the shorter 500 ms toast timeout
    cfg.safety.blockJogWhileSpindleRunning = true;
    ASSERT_TRUE(h.storage.updateConfig(cfg, false).ok);

    // Normal toast (axis swap) does NOT trigger spindle-block fault blink
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 2000);
    ASSERT_EQ(h.ui.computeLedDirective(2100).statusFault, LedPattern::Off);

    // Spindle-blocked jog triggers notifyBlockReason() -> toast (500 ms) + spindle block LED (2000 ms)
    h.safety.spindleRunning = true;
    h.tick(2150);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 2200);
    ASSERT_TRUE(h.canvas.containsText("Spindle is running"));
    ASSERT_EQ(h.ui.computeLedDirective(2200).statusFault, LedPattern::FastBlink);

    h.safety.spindleRunning = false;
    h.tick(2800); // > 2200 + 500 -> toast expired, but < 2200 + 2000 -> LED still FastBlink
    ASSERT_FALSE(h.canvas.containsText("Spindle is running"));
    ASSERT_EQ(h.ui.computeLedDirective(2800).statusFault, LedPattern::FastBlink);
    ASSERT_EQ(h.ui.computeLedDirective(4300).statusFault, LedPattern::Off);
}

void testDroAlwaysMatchesUltrafineDecimals() {
    Harness h;
    h.backend.lift.homed = true;
    h.backend.lift.posMm = 12.34f;
    h.ctrl.setLiftRealZeroMach(0.0f);

    // Default ultrafineStepMm = 0.01 -> 2 decimals in Coarse, Fine, Ultrafine, and Absolute target
    h.tick(100);
    ASSERT_EQ(h.ctrl.snapshot().jogAccuracy, JogAccuracy::Coarse);
    ASSERT_TRUE(h.canvas.containsText("+12.34 mm"));
    ASSERT_TRUE(h.canvas.containsText("Step: 1.00mm (COARSE)"));

    h.ctrl.setJogAccuracy(JogAccuracy::Fine);
    h.tick(110);
    ASSERT_TRUE(h.canvas.containsText("+12.34 mm"));
    ASSERT_TRUE(h.canvas.containsText("Step: 0.10mm (FINE)"));

    ASSERT_EQ(h.ctrl.setControlMode(ControlMode::Absolute), BlockReason::None);
    h.tick(120);
    ASSERT_TRUE(h.canvas.containsText("+12.34 mm"));
    ASSERT_TRUE(h.canvas.containsText("Tgt: +12.34 mm"));

    // Back to REL + Coarse, change ultrafineStepMm = 0.005 -> 3 decimals everywhere
    ASSERT_EQ(h.ctrl.setControlMode(ControlMode::Relative), BlockReason::None);
    h.ctrl.setJogAccuracy(JogAccuracy::Coarse);
    SystemConfig cfg = h.storage.getConfig();
    cfg.ui.ultrafineStepMm = 0.005f;
    ASSERT_TRUE(h.storage.updateConfig(cfg, false).ok);
    h.tick(130);
    ASSERT_TRUE(h.canvas.containsText("+12.340 mm"));
    ASSERT_TRUE(h.canvas.containsText("Step: 1.000mm (COARSE)"));

    // Change ultrafineStepMm = 0.1 -> 1 decimal everywhere
    cfg.ui.ultrafineStepMm = 0.1f;
    ASSERT_TRUE(h.storage.updateConfig(cfg, false).ok);
    h.tick(140);
    ASSERT_TRUE(h.canvas.containsText("+12.3 mm"));
    ASSERT_TRUE(h.canvas.containsText("Step: 1.0mm (COARSE)"));
}

void testMainScreenEncoderLongPressModeToggle() {
    Harness h;

    // 1. Unhomed Lift + EncoderSw long press -> stays REL and shows "Lift not homed"
    h.send({InputEventType::ButtonLongPress, ButtonId::EncoderSw, 0, 100}, 100);
    ASSERT_EQ(h.ctrl.snapshot().controlMode, ControlMode::Relative);
    ASSERT_TRUE(h.canvas.containsText("Lift not homed"));

    // 2. Home Lift -> EncoderSw long press switches Lift to ABS
    h.backend.lift.homed = true;
    h.tick(150);
    h.send({InputEventType::ButtonLongPress, ButtonId::EncoderSw, 0, 100}, 200);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Lift);
    ASSERT_EQ(h.ctrl.snapshot().controlMode, ControlMode::Absolute);
    ASSERT_TRUE(h.canvas.containsText("Lift -> ABS"));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Move", false));

    // 3. Swap to Fence -> Fence stays REL; swap back to Lift -> Lift stays ABS
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 300);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Fence);
    ASSERT_EQ(h.ctrl.snapshot().controlMode, ControlMode::Relative);
    ASSERT_TRUE(h.canvas.containsText("[FENCE] REL"));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("StepSize", false));

    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 400);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Lift);
    ASSERT_EQ(h.ctrl.snapshot().controlMode, ControlMode::Absolute);
    ASSERT_TRUE(h.canvas.containsText("[LIFT] ABS"));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Move", false));

    // 4. Moving state ignores EncoderSw long press
    ASSERT_EQ(h.ctrl.jogRelative(AxisId::Lift, 2.0f), BlockReason::None);
    h.tick(450);
    ASSERT_EQ(h.ctrl.snapshot().state, SystemState::Moving);
    h.send({InputEventType::ButtonLongPress, ButtonId::EncoderSw, 0, 100}, 460);
    ASSERT_EQ(h.ctrl.snapshot().controlMode, ControlMode::Absolute);
    h.ctrl.abortMotion();
    h.tick(470);

    // 5. EncoderSw long press while idle returns Lift to REL
    h.send({InputEventType::ButtonLongPress, ButtonId::EncoderSw, 0, 100}, 500);
    ASSERT_EQ(h.ctrl.snapshot().controlMode, ControlMode::Relative);
    ASSERT_TRUE(h.canvas.containsText("Lift -> REL"));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("StepSize", false));
}

void testMainScreenZeroButtonAndLed() {
    Harness h;
    h.backend.lift.homed = true;
    h.backend.fence.homed = true;
    h.backend.lift.posMm = -15.0f;
    h.backend.fence.posMm = 40.0f;
    h.tick(100);

    // 1. AxisSwap long-press no longer sets Work Zero
    h.send({InputEventType::ButtonLongPress, ButtonId::AxisSwap, 0, 100}, 110);
    ASSERT_EQ(h.ctrl.snapshot().liftRefMode, LiftRefMode::TableReal);
    ASSERT_EQ(h.ui.computeLedDirective(110).zero, LedPattern::Off);

    // 2. Zero short press on Lift sets temporary Work Zero and turns LED_ZERO SolidOn
    h.send({InputEventType::ButtonShortPress, ButtonId::Zero, 0, 0}, 120);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Lift);
    ASSERT_EQ(h.ctrl.snapshot().liftRefMode, LiftRefMode::WorkTemp);
    ASSERT_NEAR(h.ctrl.snapshot().liftDisplayMm, 0.0f, 1e-4f);
    ASSERT_TRUE(h.canvas.containsText("+0.00 mm"));
    ASSERT_TRUE(h.canvas.containsText("WRK"));
    ASSERT_TRUE(h.canvas.containsText("Lift Work Zero"));
    ASSERT_EQ(h.ui.computeLedDirective(120).zero, LedPattern::SolidOn);

    // 3. Zero long press on Lift when !liftRealZeroSet sets Real Zero (TBL) and turns LED_ZERO Off
    ASSERT_FALSE(h.ctrl.snapshot().liftRealZeroSet);
    h.send({InputEventType::ButtonLongPress, ButtonId::Zero, 0, 100}, 140);
    ASSERT_TRUE(h.ctrl.snapshot().liftRealZeroSet);
    ASSERT_EQ(h.ctrl.snapshot().liftRefMode, LiftRefMode::TableReal);
    ASSERT_NEAR(h.ctrl.snapshot().liftDisplayMm, 0.0f, 1e-4f);
    ASSERT_TRUE(h.canvas.containsText("TBL"));
    ASSERT_TRUE(h.canvas.containsText("Real Zero set"));
    ASSERT_EQ(h.ui.computeLedDirective(140).zero, LedPattern::Off);

    // 4. Move Lift 5mm below Real Zero, set Work Zero (LED On), then long press Zero -> recalls Real Zero (-5.00 mm, LED Off)
    h.backend.lift.posMm = -20.0f;
    h.tick(160);
    h.send({InputEventType::ButtonShortPress, ButtonId::Zero, 0, 0}, 170);
    ASSERT_EQ(h.ctrl.snapshot().liftRefMode, LiftRefMode::WorkTemp);
    ASSERT_NEAR(h.ctrl.snapshot().liftDisplayMm, 0.0f, 1e-4f);
    ASSERT_EQ(h.ui.computeLedDirective(170).zero, LedPattern::SolidOn);

    h.send({InputEventType::ButtonLongPress, ButtonId::Zero, 0, 100}, 180);
    ASSERT_EQ(h.ctrl.snapshot().liftRefMode, LiftRefMode::TableReal);
    ASSERT_NEAR(h.ctrl.snapshot().liftDisplayMm, -5.0f, 1e-4f);
    ASSERT_TRUE(h.canvas.containsText("Table Zero active"));
    ASSERT_EQ(h.ui.computeLedDirective(180).zero, LedPattern::Off);

    // 5. Fence: short press Zero sets Fence Work Zero (LED On); AxisSwap follows active axis LED state;
    //    long press Zero recalls Fence base ref (CTR, LED Off)
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 200);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Fence);
    ASSERT_EQ(h.ui.computeLedDirective(200).zero, LedPattern::Off);

    h.send({InputEventType::ButtonShortPress, ButtonId::Zero, 0, 0}, 220);
    ASSERT_EQ(h.ctrl.snapshot().fenceRefMode, FenceRefMode::WorkTemp);
    ASSERT_NEAR(h.ctrl.snapshot().fenceDisplayMm, 0.0f, 1e-4f);
    ASSERT_TRUE(h.canvas.containsText("Fence Work Zero"));
    ASSERT_EQ(h.ui.computeLedDirective(220).zero, LedPattern::SolidOn);

    // Swap back to Lift (at TableReal) -> LED Off; swap back to Fence (at WorkTemp) -> LED SolidOn
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 230);
    ASSERT_EQ(h.ui.computeLedDirective(230).zero, LedPattern::Off);
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 240);
    ASSERT_EQ(h.ui.computeLedDirective(240).zero, LedPattern::SolidOn);

    // Long press Zero recalls Fence base ref and turns LED Off
    h.send({InputEventType::ButtonLongPress, ButtonId::Zero, 0, 100}, 260);
    ASSERT_EQ(h.ctrl.snapshot().fenceRefMode, FenceRefMode::SpindleCenter);
    ASSERT_TRUE(h.canvas.containsText("Fence Ref active"));
    ASSERT_EQ(h.ui.computeLedDirective(260).zero, LedPattern::Off);

    // 6. Both short and long press of Zero are ignored while moving
    ASSERT_EQ(h.ctrl.jogRelative(AxisId::Fence, 2.0f), BlockReason::None);
    h.tick(300);
    ASSERT_EQ(h.ctrl.snapshot().state, SystemState::Moving);
    h.send({InputEventType::ButtonShortPress, ButtonId::Zero, 0, 0}, 310);
    h.send({InputEventType::ButtonLongPress, ButtonId::Zero, 0, 100}, 320);
    ASSERT_EQ(h.ctrl.snapshot().fenceRefMode, FenceRefMode::SpindleCenter);
    ASSERT_EQ(h.ui.computeLedDirective(320).zero, LedPattern::Off);
    h.ctrl.abortMotion();
    h.tick(330);
}

void testQuickSelectMenuTilesAndCyclicOrder() {
    Harness h;
    h.backend.lift.homed = true;
    h.backend.fence.homed = true;
    h.backend.lift.posMm = -12.0f;

    auto findBox = [&](int16_t x, int16_t y, int16_t w, int16_t ht, uint8_t color) {
        for (const auto& b : h.canvas.boxes) {
            if (b.x == x && b.y == y && b.w == w && b.h == ht && b.color == color) {
                return true;
            }
        }
        return false;
    };
    auto findFrame = [&](int16_t x, int16_t y, int16_t w, int16_t ht, uint8_t color) {
        for (const auto& f : h.canvas.frames) {
            if (f.x == x && f.y == y && f.w == w && f.h == ht && f.color == color) {
                return true;
            }
        }
        return false;
    };
    auto findBitmapInTile = [&](int16_t x, int16_t y, int16_t w, int16_t ht, uint8_t color) {
        for (const auto& bm : h.canvas.bitmaps) {
            if (bm.x >= x && bm.x + static_cast<int16_t>(bm.w) <= x + w &&
                bm.y >= y && bm.y + static_cast<int16_t>(bm.h) <= y + ht &&
                bm.color == color) {
                return true;
            }
        }
        return false;
    };
    auto findTextInTile = [&](const std::string& label, int16_t x, int16_t y, int16_t w, int16_t ht, uint8_t color) {
        for (const auto& t : h.canvas.texts) {
            if (t.text == label && t.color == color &&
                t.x >= x && t.x < x + w && t.yTop >= y && t.yTop < y + ht) {
                return true;
            }
        }
        return false;
    };

    // 1. Enter QuickMenu -> index 0 (UL Home) selected: black box + white frame + white icon/text;
    //    other 3 tiles: solid white fill + black icon/text
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 100);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    ASSERT_TRUE(h.ui.wantsMenuExitHoldBar());
    ASSERT_TRUE(findBox(0, 0, 63, 23, 0) && findFrame(0, 0, 63, 23, 1));
    ASSERT_TRUE(findBitmapInTile(0, 0, 63, 23, 1));
    ASSERT_TRUE(findTextInTile("Home", 0, 0, 63, 23, 1));
    ASSERT_TRUE(findBox(65, 0, 63, 23, 1) && findBitmapInTile(65, 0, 63, 23, 0) && findTextInTile("Probe", 65, 0, 63, 23, 0));
    ASSERT_TRUE(findBox(65, 25, 63, 23, 1) && findBitmapInTile(65, 25, 63, 23, 0) && findTextInTile("Menu", 65, 25, 63, 23, 0));
    ASSERT_TRUE(findBox(0, 25, 63, 23, 1) && findBitmapInTile(0, 25, 63, 23, 0) && findTextInTile("Zero", 0, 25, 63, 23, 0));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Home", false));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Hold:Exit", true));

    // 2. Cyclic clockwise traversal: UL(0) -> UR(1) -> LR(2) -> LL(3) -> UL(0)
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 110);
    ASSERT_TRUE(findBox(65, 0, 63, 23, 0) && findFrame(65, 0, 63, 23, 1) && findBitmapInTile(65, 0, 63, 23, 1));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Probe", false));

    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 120);
    ASSERT_TRUE(findBox(65, 25, 63, 23, 0) && findFrame(65, 25, 63, 23, 1) && findBitmapInTile(65, 25, 63, 23, 1));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Settings", false));

    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 130);
    ASSERT_TRUE(findBox(0, 25, 63, 23, 0) && findFrame(0, 25, 63, 23, 1) && findBitmapInTile(0, 25, 63, 23, 1));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("RealZero", false));

    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 140);
    ASSERT_TRUE(findBox(0, 0, 63, 23, 0) && findFrame(0, 0, 63, 23, 1));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("Home", false));

    // Counter-clockwise wrap: UL(0) -> LL(3) Zero
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, -1, 0}, 150);
    ASSERT_TRUE(findBox(0, 25, 63, 23, 0) && findFrame(0, 25, 63, 23, 1));
    ASSERT_TRUE(h.canvas.hasSoftKeyText("RealZero", false));

    // 3. Zero tile (index 3, already selected) sets Lift Real Zero and returns to MainOperating
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 170);
    ASSERT_EQ(h.ui.screen(), UiScreen::MainOperating);
    ASSERT_TRUE(h.ctrl.snapshot().liftRealZeroSet);
    ASSERT_NEAR(h.ctrl.snapshot().liftDisplayMm, 0.0f, 1e-4f);
    ASSERT_TRUE(h.canvas.containsText("Real Zero set"));

    // 4. Probe tile (index 1) opens ConfirmDialog; cancelling returns to QuickMenu
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 180);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 1, 0}, 190);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 200);
    ASSERT_EQ(h.ui.screen(), UiScreen::ConfirmDialog);
    ASSERT_TRUE(h.probe.isWaitingConfirm());
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 210);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    ASSERT_FALSE(h.probe.isWaitingConfirm());

    // 5. Home tile (already at index 0 after ConfirmDialog cancel) homes ONLY the active axis
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Lift);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 230);
    ASSERT_TRUE(h.homing.isActive());
    ASSERT_TRUE(h.backend.lift.homing);
    ASSERT_FALSE(h.backend.fence.homing);
    ASSERT_EQ(h.ui.screen(), UiScreen::MainOperating);
    h.homing.abort();
    h.tick(240);

    // Swap active axis to Fence right inside QuickMenu -> LED updates, toast appears, Home tile homes Fence only
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 242);
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 244);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Fence);
    ASSERT_EQ(h.ui.computeLedDirective(244).axisSwap, LedPattern::SolidOn);
    ASSERT_TRUE(h.canvas.containsText("Axis: Fence"));
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 246);
    ASSERT_TRUE(h.homing.isActive());
    ASSERT_TRUE(h.backend.fence.homing);
    ASSERT_FALSE(h.backend.lift.homing);
    h.homing.abort();
    h.tick(248);

    // 6. Settings tile (index 2, LR) opens full TopMenu list; AxisSwap works inside TopMenu & submenus
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 250);
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 260);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 270);
    ASSERT_EQ(h.ui.screen(), UiScreen::TopMenu);
    ASSERT_TRUE(h.canvas.containsText("Axis: Fence"));
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 272);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Lift);
    ASSERT_EQ(h.ui.computeLedDirective(272).axisSwap, LedPattern::Off);
    ASSERT_TRUE(h.canvas.containsText("Axis: Lift"));

    // Inside PresetsMenu -> AxisSwap switches to Fence live
    h.send({InputEventType::EncoderDelta, ButtonId::EncoderSw, 2, 0}, 274);
    h.send({InputEventType::ButtonShortPress, ButtonId::EncoderSw, 0, 0}, 276);
    ASSERT_EQ(h.ui.screen(), UiScreen::PresetsMenu);
    ASSERT_TRUE(h.canvas.containsText("PRESETS: Lift"));
    h.send({InputEventType::ButtonShortPress, ButtonId::AxisSwap, 0, 0}, 278);
    ASSERT_EQ(h.ctrl.snapshot().activeAxis, AxisId::Fence);
    ASSERT_TRUE(h.canvas.containsText("PRESETS: Fence"));

    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 279); // PresetsMenu -> TopMenu
    h.send({InputEventType::ButtonShortPress, ButtonId::MenuBack, 0, 0}, 280); // TopMenu -> QuickMenu
    ASSERT_EQ(h.ui.screen(), UiScreen::QuickMenu);
    h.send({InputEventType::ButtonLongPress, ButtonId::MenuBack, 0, 100}, 290);
    ASSERT_EQ(h.ui.screen(), UiScreen::MainOperating);
}

} // namespace

int main() {
    testMainScreenAndHoldToExitGuard();
    testMenusPresetsToolsAndSettings();
    testProbeConfirmEstopAndLedDirectives();
    testSoftKeyFooterAcrossScreens();
    testConfigurableToastTimeoutAndSpindleBlock();
    testDroAlwaysMatchesUltrafineDecimals();
    testMainScreenEncoderLongPressModeToggle();
    testMainScreenZeroButtonAndLed();
    testQuickSelectMenuTilesAndCyclicOrder();

    std::printf("Phase 5 host tests: %d run, %d failed\n", gTestsRun, gTestsFailed);
    return (gTestsFailed == 0) ? 0 : 1;
}
