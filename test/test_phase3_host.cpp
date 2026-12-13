#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "core/BacklashPlanner.hpp"
#include "core/CoordinateEngine.hpp"
#include "core/IMotionBackend.hpp"
#include "core/MotionController.hpp"
#include "core/SafetyGuard.hpp"
#include "storage/IFileSystem.hpp"
#include "storage/IStorageCodec.hpp"
#include "storage/StorageManager.hpp"
#include "storage/Types.hpp"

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

class MinimalTestCodec : public IStorageCodec {
public:
    std::string serializeConfig(const SystemConfig&) const override { return "CFG"; }
    bool deserializeConfig(const std::string& text, SystemConfig& out, std::string*) const override {
        if (text != "CFG") return false;
        out = SystemConfig::makeDefaults();
        return true;
    }
    std::string serializeTools(const std::vector<ToolEntry>& tools) const override {
        std::ostringstream oss;
        oss << "TOOLS\n";
        for (const auto& t : tools) oss << t.id << "|" << t.name << "|" << t.diameterMm << "\n";
        return oss.str();
    }
    bool deserializeTools(const std::string& text, std::vector<ToolEntry>& out, std::string*) const override {
        if (text.rfind("TOOLS", 0) != 0) return false;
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

struct MoveRecord {
    AxisId axis;
    bool relative;
    float valueMm;
    float velocityMmS;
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
    };

    AxisState lift {-50.0f == 0.0f};
    AxisState fence;
    std::vector<MoveRecord> moves;

    FakeMotionBackend() {
        lift = {false, false, false, false, false, 0.0f, 0.0f, -50.0f, 75.0f};
        fence = {false, false, false, false, false, 0.0f, 0.0f, -10.0f, 150.0f};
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

    bool moveRelative(AxisId id, float distanceMm, float velocityMmS = 0.0f) override {
        auto& s = st(id);
        if (s.estop) return false;
        s.targetMm = s.posMm + distanceMm;
        s.moving = true;
        s.paused = false;
        moves.push_back({id, true, distanceMm, velocityMmS});
        return true;
    }

    bool moveAbsolute(AxisId id, float targetMachMm, float velocityMmS = 0.0f) override {
        auto& s = st(id);
        if (s.estop || !s.homed) return false;
        s.targetMm = targetMachMm;
        s.moving = true;
        s.paused = false;
        moves.push_back({id, false, targetMachMm, velocityMmS});
        return true;
    }

    bool startHoming(AxisId id, HomingDoneCallback) override {
        auto& s = st(id);
        if (s.estop) return false;
        s.homing = true;
        return true;
    }

    void abortHoming(AxisId id) override {
        st(id).homing = false;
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

void testCoordinateEngine() {
    CoordinateEngine coords;
    FenceConfig fence;
    fence.dirSign = 1;
    fence.spindleCenterMachMm = 10.0f;

    // Lift 3-layer zeroing + recall real zero
    coords.setLiftRealZeroAtMach(-20.0f); // Table surface at machine -20 mm
    ASSERT_TRUE(coords.isLiftRealZeroSet());
    ASSERT_NEAR(coords.liftMachToDisplay(-15.0f), 5.0f, 1e-4f);
    ASSERT_NEAR(coords.liftDisplayToMach(5.0f), -15.0f, 1e-4f);

    coords.setLiftTempWorkZeroAtMach(-15.0f); // Work zero at +5 mm table height
    ASSERT_EQ(coords.liftRefMode(), LiftRefMode::WorkTemp);
    ASSERT_NEAR(coords.liftMachToDisplay(-15.0f), 0.0f, 1e-4f);
    ASSERT_NEAR(coords.liftMachToDisplay(-12.0f), 3.0f, 1e-4f);
    ASSERT_NEAR(coords.liftDisplayToMach(3.0f), -12.0f, 1e-4f);

    coords.recallLiftRealZero();
    ASSERT_EQ(coords.liftRefMode(), LiftRefMode::TableReal);
    ASSERT_NEAR(coords.liftMachToDisplay(-15.0f), 5.0f, 1e-4f);

    // Fence defaults to Spindle Center when no tool selected
    ASSERT_EQ(coords.fenceRefMode(), FenceRefMode::SpindleCenter);
    ASSERT_FALSE(coords.setFenceRefMode(FenceRefMode::ToolOuterDiameter));
    ASSERT_NEAR(coords.fenceMachToDisplay(15.0f, fence), 5.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceDisplayToMach(5.0f, fence), 15.0f, 1e-4f);

    // Outer diameter semantics with 10 mm bit (radius 5 mm):
    // 0 mm cut depth => spindle_center = -5 mm (mach 5 mm)
    // +5 mm cut depth => spindle_center = 0 mm (mach 10 mm)
    // +10 mm cut depth => spindle_center = +5 mm (mach 15 mm)
    coords.selectTool(ToolEntry{1, "10mm Straight", 10.0f});
    ASSERT_TRUE(coords.setFenceRefMode(FenceRefMode::ToolOuterDiameter));
    ASSERT_NEAR(coords.fenceDisplayToMach(0.0f, fence), 5.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceDisplayToMach(5.0f, fence), 10.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceDisplayToMach(10.0f, fence), 15.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceMachToDisplay(5.0f, fence), 0.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceMachToDisplay(15.0f, fence), 10.0f, 1e-4f);

    // Negative dirSign preserves cutting-depth semantics
    fence.dirSign = -1;
    ASSERT_NEAR(coords.fenceDisplayToMach(0.0f, fence), 15.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceDisplayToMach(10.0f, fence), 5.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceMachToDisplay(15.0f, fence), 0.0f, 1e-4f);

    // Fence WorkTemp zero & recall base reference (restores ToolOuterDiameter or SpindleCenter)
    fence.dirSign = 1;
    coords.setFenceTempWorkZeroAtMach(22.0f, fence);
    ASSERT_EQ(coords.fenceRefMode(), FenceRefMode::WorkTemp);
    ASSERT_NEAR(coords.fenceMachToDisplay(22.0f, fence), 0.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceMachToDisplay(27.0f, fence), 5.0f, 1e-4f);
    ASSERT_NEAR(coords.fenceDisplayToMach(5.0f, fence), 27.0f, 1e-4f);
    coords.recallFenceBaseRef();
    ASSERT_EQ(coords.fenceRefMode(), FenceRefMode::ToolOuterDiameter);

    // Clearing tool reverts Fence to Spindle Center while preserving Lift zero
    coords.selectTool(std::nullopt);
    ASSERT_EQ(coords.fenceRefMode(), FenceRefMode::SpindleCenter);
    ASSERT_TRUE(coords.isLiftRealZeroSet());
}

void testBacklashPlanner() {
    BacklashConfig bl;
    bl.enabled = true;
    bl.overshootMm = 2.0f;
    bl.approachDir = 1; // Always finish moving upward (+)

    // Moving upward (same dir): 1-step direct
    {
        const auto plan = planBacklashMove(10.0f, 20.0f, -50.0f, 75.0f, bl);
        ASSERT_FALSE(plan.needsPreApproach);
        ASSERT_NEAR(plan.finalMachMm, 20.0f, 1e-4f);
    }

    // Moving downward (opposite dir): 2-step overshoot to 18.0 -> 20.0
    {
        const auto plan = planBacklashMove(30.0f, 20.0f, -50.0f, 75.0f, bl);
        ASSERT_TRUE(plan.needsPreApproach);
        ASSERT_NEAR(plan.preApproachMachMm, 18.0f, 1e-4f);
        ASSERT_NEAR(plan.finalMachMm, 20.0f, 1e-4f);
    }

    // Overshoot clamped at soft min limit (-50 mm)
    {
        const auto plan = planBacklashMove(-40.0f, -49.0f, -50.0f, 75.0f, bl);
        ASSERT_TRUE(plan.needsPreApproach);
        ASSERT_NEAR(plan.preApproachMachMm, -50.0f, 1e-4f);
        ASSERT_NEAR(plan.finalMachMm, -49.0f, 1e-4f);
    }

    // Disabled backlash produces 1-step plan
    bl.enabled = false;
    {
        const auto plan = planBacklashMove(30.0f, 20.0f, -50.0f, 75.0f, bl);
        ASSERT_FALSE(plan.needsPreApproach);
    }
}

void testSafetyGuard() {
    SafetyConfig cfg;
    cfg.blockJogWhileSpindleRunning = false;

    // E-stop blocks everything
    SafetyCheckContext ctx {true, true, true, false, false};
    ASSERT_EQ(checkOperationSafety(OperationKind::RelativeJog, ctx, cfg), BlockReason::EstopLatched);

    // Spindle running blocks Homing/AutoProbe/ToolChange, allows Jog when configured
    ctx = {true, true, false, true, false};
    ASSERT_EQ(checkOperationSafety(OperationKind::Homing, ctx, cfg), BlockReason::SpindleRunning);
    ASSERT_EQ(checkOperationSafety(OperationKind::AutoProbe, ctx, cfg), BlockReason::SpindleRunning);
    ASSERT_EQ(checkOperationSafety(OperationKind::ToolChange, ctx, cfg), BlockReason::SpindleRunning);
    ASSERT_EQ(checkOperationSafety(OperationKind::RelativeJog, ctx, cfg), BlockReason::None);

    cfg.blockJogWhileSpindleRunning = true;
    ASSERT_EQ(checkOperationSafety(OperationKind::RelativeJog, ctx, cfg), BlockReason::SpindleRunning);

    // Unhomed blocks AbsoluteMove/Preset/AutoProbe, allows RelativeJog
    cfg.blockJogWhileSpindleRunning = false;
    ctx = {false, false, false, false, false};
    ASSERT_EQ(checkOperationSafety(OperationKind::RelativeJog, ctx, cfg), BlockReason::None);
    ASSERT_EQ(checkOperationSafety(OperationKind::AbsoluteMove, ctx, cfg), BlockReason::AxisNotHomed);
    ASSERT_EQ(checkOperationSafety(OperationKind::PresetMove, ctx, cfg), BlockReason::AxisNotHomed);
    ASSERT_EQ(checkOperationSafety(OperationKind::AutoProbe, ctx, cfg), BlockReason::AxisNotHomed);
}

void testMotionControllerLifecycle() {
    MemoryFileSystem fs;
    MinimalTestCodec codec;
    StorageManager storage(fs, codec);
    ASSERT_TRUE(storage.begin());

    FakeMotionBackend backend;
    MotionController ctrl(backend, storage);
    SafetyInputsSnapshot safety {};
    ctrl.update(safety);

    // 1. Unhomed RelativeJog works via encoder + accuracy cycles Coarse -> Fine -> Ultrafine -> Coarse
    ASSERT_EQ(ctrl.setControlMode(ControlMode::Absolute), BlockReason::AxisNotHomed);
    ASSERT_EQ(ctrl.handleEncoderDelta(2), BlockReason::None); // 2 * 1.0 mm = +2.0 mm
    ASSERT_EQ(backend.moves.size(), 1u);
    ASSERT_TRUE(backend.moves.back().relative);
    ASSERT_NEAR(backend.moves.back().valueMm, 2.0f, 1e-4f);
    backend.finishMove(AxisId::Lift);
    ctrl.update(safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);

    ASSERT_EQ(ctrl.toggleJogAccuracy(), JogAccuracy::Fine);
    ASSERT_NEAR(ctrl.snapshot().activeStepMm, 0.1f, 1e-4f);
    ASSERT_EQ(ctrl.toggleJogAccuracy(), JogAccuracy::Ultrafine);
    ASSERT_NEAR(ctrl.snapshot().activeStepMm, 0.01f, 1e-5f);
    ASSERT_EQ(ctrl.handleEncoderDelta(1), BlockReason::None); // 1 * 0.01 mm = +0.01 mm
    ASSERT_NEAR(backend.moves.back().valueMm, 0.01f, 1e-5f);
    backend.finishMove(AxisId::Lift);
    ctrl.update(safety);
    ASSERT_EQ(ctrl.toggleJogAccuracy(), JogAccuracy::Coarse);
    ASSERT_NEAR(ctrl.snapshot().activeStepMm, 1.0f, 1e-4f);

    // 2. Home both axes, set Lift Real Zero at 0.0 mm, test 2-step backlash move downward
    backend.lift.homed = true;
    backend.fence.homed = true;
    backend.lift.posMm = 30.0f;
    ctrl.setLiftRealZeroMach(0.0f);
    ctrl.update(safety);

    backend.moves.clear();
    ASSERT_EQ(ctrl.moveToDisplayPosition(AxisId::Lift, 10.0f), BlockReason::None);
    // Lift approachDir=+1, backlash overshoot=1.5 -> pre-approach 8.5 mm then final 10.0 mm
    ASSERT_EQ(backend.moves.size(), 1u);
    ASSERT_NEAR(backend.moves.back().valueMm, 8.5f, 1e-4f);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Moving);

    // Pause / Resume / Finish step 1 -> triggers step 2 automatically in update()
    ASSERT_TRUE(ctrl.togglePauseResume());
    ctrl.update(safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Paused);
    ASSERT_TRUE(ctrl.togglePauseResume());
    ctrl.update(safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Moving);

    backend.finishMove(AxisId::Lift);
    ctrl.update(safety);
    ASSERT_EQ(backend.moves.size(), 2u);
    ASSERT_NEAR(backend.moves.back().valueMm, 10.0f, 1e-4f);
    backend.finishMove(AxisId::Lift);
    ctrl.update(safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);

    // 3. Preset save & recall (separate per axis) + ABS preselect mode
    ASSERT_TRUE(ctrl.saveCurrentPositionAsPreset(AxisId::Lift, "TenMm"));
    ASSERT_EQ(storage.getPresets(AxisId::Fence).size(), 0u);
    ASSERT_EQ(ctrl.setControlMode(ControlMode::Absolute), BlockReason::None);
    ASSERT_EQ(ctrl.handleEncoderDelta(5), BlockReason::None); // Preview 10 + 5 = 15 mm
    ASSERT_NEAR(ctrl.snapshot().absTargetDisplayMm, 15.0f, 1e-4f);
    ASSERT_EQ(ctrl.executeAbsoluteTarget(), BlockReason::None);
    backend.finishMove(AxisId::Lift);
    ctrl.update(safety);
    ASSERT_NEAR(backend.lift.posMm, 15.0f, 1e-4f);

    // 4. Tool selection & Tool Change prompt retention
    uint32_t toolId = 0;
    ASSERT_TRUE(storage.addTool("8mm Bit", 8.0f, &toolId));
    ASSERT_TRUE(ctrl.selectToolById(toolId));
    ASSERT_TRUE(ctrl.snapshot().recalibratePromptPending);
    ASSERT_TRUE(ctrl.snapshot().liftRealZeroSet); // Calibration retained!
    ctrl.dismissRecalibratePrompt();
    ASSERT_FALSE(ctrl.snapshot().recalibratePromptPending);

    // 5. Spindle turning on during ToolChange aborts immediately
    ASSERT_EQ(ctrl.goToToolChangePosition(), BlockReason::None);
    ASSERT_TRUE(ctrl.snapshot().recalibratePromptPending);
    safety.spindleRunning = true;
    ctrl.update(safety);
    ASSERT_FALSE(backend.isMoving(AxisId::Lift));
    ASSERT_EQ(ctrl.snapshot().lastBlockReason, BlockReason::SpindleRunning);
    safety.spindleRunning = false;

    // 6. E-Stop latch blocks motion & clear requires physical switch release
    safety.estopActive = true;
    ctrl.update(safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Estop);
    ASSERT_EQ(ctrl.acknowledgeEstopClear(false), BlockReason::EstopInputActive);

    safety.estopActive = false;
    ctrl.update(safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Estop); // Still latched until acknowledged!
    ASSERT_EQ(ctrl.acknowledgeEstopClear(false), BlockReason::None);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);
    ASSERT_FALSE(backend.isHomed(AxisId::Lift)); // Re-home required after E-stop
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Relative);

    // 7. Per-axis ControlMode independence across Lift & Fence and reset on E-Stop
    backend.lift.homed = true;
    backend.fence.homed = false;
    ctrl.setActiveAxis(AxisId::Lift);
    ctrl.update(safety);
    ControlMode outMode = ControlMode::Relative;
    ASSERT_EQ(ctrl.toggleControlMode(&outMode), BlockReason::None);
    ASSERT_EQ(outMode, ControlMode::Absolute);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Absolute);

    // Switching to unhomed Fence sees Relative, while Lift remembers Absolute
    ASSERT_EQ(ctrl.toggleActiveAxis(), AxisId::Fence);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Relative);
    ASSERT_EQ(ctrl.toggleControlMode(&outMode), BlockReason::AxisNotHomed);
    ASSERT_EQ(ctrl.toggleActiveAxis(), AxisId::Lift);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Absolute);

    // Home Fence too and verify independent REL/ABS per axis, then E-Stop resets both to REL
    backend.fence.homed = true;
    ctrl.update(safety);
    ASSERT_EQ(ctrl.toggleActiveAxis(), AxisId::Fence);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Relative);
    safety.estopActive = true;
    ctrl.update(safety);
    safety.estopActive = false;
    ctrl.update(safety);
    ASSERT_EQ(ctrl.acknowledgeEstopClear(false), BlockReason::None);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Relative);
    ASSERT_EQ(ctrl.toggleActiveAxis(), AxisId::Lift);
    ASSERT_EQ(ctrl.snapshot().controlMode, ControlMode::Relative);

    // 8. Active-axis temporary work zero sets display to 0.0 on Lift and Fence independently
    backend.lift.homed = true;
    backend.fence.homed = true;
    backend.lift.posMm = -15.0f;
    backend.fence.posMm = 35.0f;
    ctrl.setActiveAxis(AxisId::Lift);
    ctrl.setActiveAxisWorkZeroHere();
    ASSERT_EQ(ctrl.snapshot().liftRefMode, LiftRefMode::WorkTemp);
    ASSERT_NEAR(ctrl.snapshot().liftDisplayMm, 0.0f, 1e-4f);
    ASSERT_NEAR(ctrl.snapshot().absTargetDisplayMm, 0.0f, 1e-4f);

    ctrl.setActiveAxis(AxisId::Fence);
    ASSERT_TRUE(ctrl.setFenceRefMode(FenceRefMode::ToolOuterDiameter));
    ctrl.setActiveAxisWorkZeroHere();
    ASSERT_EQ(ctrl.snapshot().fenceRefMode, FenceRefMode::WorkTemp);
    ASSERT_NEAR(ctrl.snapshot().fenceDisplayMm, 0.0f, 1e-4f);
    ASSERT_NEAR(ctrl.snapshot().absTargetDisplayMm, 0.0f, 1e-4f);
    ctrl.recallFenceBaseRef();
    ASSERT_EQ(ctrl.snapshot().fenceRefMode, FenceRefMode::ToolOuterDiameter);
}

} // namespace

int main() {
    testCoordinateEngine();
    testBacklashPlanner();
    testSafetyGuard();
    testMotionControllerLifecycle();

    std::printf("Phase 3 host tests: %d run, %d failed\n", gTestsRun, gTestsFailed);
    return (gTestsFailed == 0) ? 0 : 1;
}
