#include <cmath>
#include <cstdio>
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

struct MoveCall {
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
        HomingDoneCallback homingCb;
    };

    AxisState lift;
    AxisState fence;
    std::vector<MoveCall> moves;
    std::vector<AxisId> homingOrder;
    int fastStopCount = 0;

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

    bool startHoming(AxisId id, HomingDoneCallback callback = nullptr) override {
        auto& s = st(id);
        if (s.estop) return false;
        s.homing = true;
        s.homed = false;
        s.homingCb = std::move(callback);
        homingOrder.push_back(id);
        return true;
    }

    void abortHoming(AxisId id) override {
        auto& s = st(id);
        s.homing = false;
        s.homingCb = nullptr;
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
        ++fastStopCount;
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
            s.homingCb = nullptr;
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

    void completeHoming(AxisId id, bool success) {
        auto& s = st(id);
        s.homing = false;
        s.homed = success;
        if (success) {
            s.posMm = (id == AxisId::Lift) ? -50.0f : -10.0f;
        }
        if (s.homingCb) {
            auto cb = std::move(s.homingCb);
            s.homingCb = nullptr;
            cb(success);
        }
    }
};

void tickAll(MotionController& ctrl,
             HomingOrchestrator& homing,
             ProbeOrchestrator& probe,
             const SafetyInputsSnapshot& safety) {
    ctrl.update(safety);
    homing.update(safety);
    probe.update(safety);
}

void testHomingOrchestrator() {
    MemoryFileSystem fs;
    MinimalTestCodec codec;
    StorageManager storage(fs, codec);
    ASSERT_TRUE(storage.begin());

    FakeMotionBackend backend;
    MotionController ctrl(backend, storage);
    HomingOrchestrator homing(backend, ctrl, storage);
    ProbeOrchestrator probe(backend, ctrl, storage);
    SafetyInputsSnapshot safety {};
    tickAll(ctrl, homing, probe, safety);

    // 1. Spindle running blocks homing start
    safety.spindleRunning = true;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(homing.startHomeBoth(), BlockReason::SpindleRunning);
    ASSERT_FALSE(homing.isActive());
    safety.spindleRunning = false;
    tickAll(ctrl, homing, probe, safety);

    // 2. Sequential HomeBoth: Lift first -> Fence second
    ASSERT_EQ(homing.startHomeBoth(), BlockReason::None);
    ASSERT_TRUE(homing.isActive());
    ASSERT_EQ(homing.status().state, HomingSequenceState::HomingLift);
    ASSERT_EQ(backend.homingOrder.size(), 1u);
    ASSERT_EQ(backend.homingOrder[0], AxisId::Lift);

    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Homing);

    backend.completeHoming(AxisId::Lift, true);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(homing.status().state, HomingSequenceState::HomingFence);
    ASSERT_EQ(backend.homingOrder.size(), 2u);
    ASSERT_EQ(backend.homingOrder[1], AxisId::Fence);

    backend.completeHoming(AxisId::Fence, true);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(homing.status().state, HomingSequenceState::Succeeded);
    ASSERT_FALSE(homing.isActive());
    ASSERT_TRUE(backend.isHomed(AxisId::Lift));
    ASSERT_TRUE(backend.isHomed(AxisId::Fence));

    // 3. Lift failure stops HomeBoth without launching Fence
    backend.homingOrder.clear();
    ASSERT_EQ(homing.startHomeBoth(), BlockReason::None);
    backend.completeHoming(AxisId::Lift, false);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(homing.status().state, HomingSequenceState::Failed);
    ASSERT_EQ(backend.homingOrder.size(), 1u);

    // 4. Spindle turning on mid-homing aborts immediately
    ASSERT_EQ(homing.startHomeAxis(AxisId::Fence), BlockReason::None);
    safety.spindleRunning = true;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(homing.status().state, HomingSequenceState::Aborted);
    ASSERT_EQ(homing.status().lastBlockReason, BlockReason::SpindleRunning);
    ASSERT_FALSE(backend.isHoming(AxisId::Fence));
    safety.spindleRunning = false;
    tickAll(ctrl, homing, probe, safety);

    // 5. E-stop mid-homing aborts immediately
    ASSERT_EQ(homing.startHomeAxis(AxisId::Lift), BlockReason::None);
    safety.estopActive = true;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(homing.status().state, HomingSequenceState::Aborted);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Estop);
}

void testProbeOrchestratorHappyPathAndErrors() {
    MemoryFileSystem fs;
    MinimalTestCodec codec;
    StorageManager storage(fs, codec);
    ASSERT_TRUE(storage.begin());

    FakeMotionBackend backend;
    MotionController ctrl(backend, storage);
    HomingOrchestrator homing(backend, ctrl, storage);
    ProbeOrchestrator probe(backend, ctrl, storage);
    SafetyInputsSnapshot safety {};
    tickAll(ctrl, homing, probe, safety);

    // 1. Precondition blocks when unhomed
    ASSERT_EQ(probe.requestProbe(), BlockReason::AxisNotHomed);
    ASSERT_FALSE(probe.isWaitingConfirm());

    backend.lift.homed = true;
    backend.fence.homed = false;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.requestProbe(), BlockReason::AxisNotHomed);

    backend.fence.homed = true;
    tickAll(ctrl, homing, probe, safety);

    // Spindle running blocks probe request
    safety.spindleRunning = true;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.requestProbe(), BlockReason::SpindleRunning);
    safety.spindleRunning = false;
    tickAll(ctrl, homing, probe, safety);

    // 2. Confirm + cancel flow
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_TRUE(probe.isWaitingConfirm());
    probe.cancelPendingConfirm();
    ASSERT_EQ(probe.status().stage, ProbeStage::Idle);

    // Simulate recalibration prompt pending prior to probing
    ASSERT_EQ(ctrl.goToToolChangePosition(), BlockReason::None);
    while (backend.isMoving(AxisId::Lift)) {
        backend.finishMove(AxisId::Lift);
        tickAll(ctrl, homing, probe, safety);
    }
    ASSERT_TRUE(ctrl.snapshot().recalibratePromptPending);

    // 3. Full 8-step two-stage auto-probe happy path
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_EQ(probe.confirmAndStart(), BlockReason::None);
    ASSERT_EQ(probe.status().stage, ProbeStage::LoweringLift);
    ASSERT_TRUE(probe.isActive());

    // Step 1: LoweringLift -> liftStartMm (-30.0)
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Probing);
    backend.finishMove(AxisId::Lift);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_NEAR(backend.lift.posMm, -30.0f, 1e-4f);
    ASSERT_EQ(probe.status().stage, ProbeStage::PositioningFence);

    // Step 2: PositioningFence -> probePosMm (0.0)
    backend.finishMove(AxisId::Fence);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_NEAR(backend.fence.posMm, 0.0f, 1e-4f);
    ASSERT_EQ(probe.status().stage, ProbeStage::Stage1FastApproach);

    // Step 3: Stage 1 fast contact via onProbeEdge callback at mach = -12.0 mm
    backend.lift.posMm = -12.0f;
    probe.onProbeEdge(true);
    ASSERT_FALSE(backend.isMoving(AxisId::Lift));
    tickAll(ctrl, homing, probe, safety);
    ASSERT_NEAR(probe.status().stage1ContactMachMm, -12.0f, 1e-4f);
    ASSERT_EQ(probe.status().stage, ProbeStage::RetractingBetweenStages);

    // Step 4: Backoff (-probe.backoffMm from -12.0 mm) and probe releases
    backend.finishMove(AxisId::Lift);
    ASSERT_NEAR(backend.lift.posMm, -12.0f - storage.getConfig().probe.backoffMm, 1e-4f);
    safety.probeTriggered = false;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Stage2SlowApproach);

    // Step 5 & 6: Stage 2 slow contact (test pause/resume mid-Stage2 first!)
    ASSERT_TRUE(ctrl.togglePauseResume());
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Paused);
    ASSERT_TRUE(probe.isActive()); // Pause must NOT abort or fail probing
    ASSERT_TRUE(ctrl.togglePauseResume());
    tickAll(ctrl, homing, probe, safety);

    // Contact at mach = -12.2 mm -> Real Table Zero = -12.2 - 19.0 = -31.2 mm
    backend.lift.posMm = -12.2f;
    safety.probeTriggered = true;
    probe.onProbeEdge(true);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_NEAR(probe.status().stage2ContactMachMm, -12.2f, 1e-4f);
    ASSERT_NEAR(probe.status().computedRealZeroMachMm, -31.2f, 1e-4f);
    ASSERT_EQ(probe.status().stage, ProbeStage::RetractingAfterProbe);

    // Step 7: Retract Lift down by 5.0 mm -> -17.2 mm
    safety.probeTriggered = false;
    backend.finishMove(AxisId::Lift);
    ASSERT_NEAR(backend.lift.posMm, -17.2f, 1e-4f);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::MovingFenceToSafe);

    // Step 8: Move Fence to safe_pos_mm (50.0 mm)
    backend.finishMove(AxisId::Fence);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_NEAR(backend.fence.posMm, 50.0f, 1e-4f);
    ASSERT_EQ(probe.status().stage, ProbeStage::Succeeded);
    ASSERT_FALSE(probe.isActive());
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);
    ASSERT_TRUE(ctrl.snapshot().liftRealZeroSet);
    ASSERT_FALSE(ctrl.snapshot().recalibratePromptPending);
    // At mach = -17.2 mm with real zero at -31.2 mm => display height = +14.0 mm
    // (because contact at -12.2 mm was +19.0 mm above table, minus 5.0 mm retract = +14.0 mm)
    ASSERT_NEAR(ctrl.snapshot().liftDisplayMm, 14.0f, 1e-4f);

    // 4. Error case: Stage 1 probe not found preserves previous Real Zero (-31.2 mm)
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_EQ(probe.confirmAndStart(), BlockReason::None);
    backend.finishMove(AxisId::Lift);
    tickAll(ctrl, homing, probe, safety);
    backend.finishMove(AxisId::Fence);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Stage1FastApproach);
    backend.finishMove(AxisId::Lift); // Reaches max limit without contact
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Failed);
    ASSERT_FALSE(probe.isActive());
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);
    // Verify prior calibration preserved: mach=75 -> display = 75 - (-31.2) = 106.2
    ASSERT_NEAR(ctrl.snapshot().liftDisplayMm, 106.2f, 1e-4f);

    // 5. Error case: Probe already triggered before Stage 1 approach
    safety.probeTriggered = true;
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_EQ(probe.confirmAndStart(), BlockReason::None);
    backend.finishMove(AxisId::Lift);
    tickAll(ctrl, homing, probe, safety);
    backend.finishMove(AxisId::Fence);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Failed);
    safety.probeTriggered = false;

    // 6. Error case: Probe stuck triggered after Stage 1 backoff
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_EQ(probe.confirmAndStart(), BlockReason::None);
    backend.finishMove(AxisId::Lift);
    tickAll(ctrl, homing, probe, safety);
    backend.finishMove(AxisId::Fence);
    tickAll(ctrl, homing, probe, safety);
    backend.lift.posMm = -10.0f;
    probe.onProbeEdge(true);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::RetractingBetweenStages);
    safety.probeTriggered = true; // Still triggered after backoff
    backend.finishMove(AxisId::Lift);
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Failed);
    safety.probeTriggered = false;
    tickAll(ctrl, homing, probe, safety);

    // 7. Spindle turning on mid-probe aborts immediately
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_EQ(probe.confirmAndStart(), BlockReason::None);
    safety.spindleRunning = true;
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Aborted);
    ASSERT_EQ(probe.status().lastBlockReason, BlockReason::SpindleRunning);
    ASSERT_FALSE(probe.isActive());
    ASSERT_EQ(ctrl.snapshot().state, SystemState::Idle);
    safety.spindleRunning = false;
    tickAll(ctrl, homing, probe, safety);

    // 8. Manual abort mid-probe
    ASSERT_EQ(probe.requestProbe(), BlockReason::None);
    ASSERT_EQ(probe.confirmAndStart(), BlockReason::None);
    probe.abort();
    tickAll(ctrl, homing, probe, safety);
    ASSERT_EQ(probe.status().stage, ProbeStage::Aborted);
    ASSERT_FALSE(probe.isActive());
}

} // namespace

int main() {
    testHomingOrchestrator();
    testProbeOrchestratorHappyPathAndErrors();

    std::printf("Phase 4 host tests: %d run, %d failed\n", gTestsRun, gTestsFailed);
    return (gTestsFailed == 0) ? 0 : 1;
}
