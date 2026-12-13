#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "../hal/InputTypes.hpp"
#include "../storage/StorageManager.hpp"
#include "../storage/Types.hpp"
#include "CoordinateEngine.hpp"
#include "IMotionBackend.hpp"
#include "SafetyGuard.hpp"

namespace RouterLift {

/// High-level controller state exposed to OLED UI, LEDs, and Web UI.
enum class SystemState : uint8_t {
    Idle = 0,
    Moving,
    Paused,
    Homing,
    Probing,
    Estop,
    Error
};

/// Active manual encoder control mode.
enum class ControlMode : uint8_t {
    Relative = 0,
    Absolute = 1
};

/// Active step-size preset for encoder adjustments.
enum class JogAccuracy : uint8_t {
    Coarse = 0,
    Fine = 1,
    Ultrafine = 2
};

inline const char* systemStateToString(SystemState state) {
    switch (state) {
        case SystemState::Idle:    return "IDLE";
        case SystemState::Moving:  return "MOVING";
        case SystemState::Paused:  return "PAUSED";
        case SystemState::Homing:  return "HOMING";
        case SystemState::Probing: return "PROBING";
        case SystemState::Estop:   return "ESTOP";
        case SystemState::Error:   return "ERROR";
    }
    return "UNKNOWN";
}

inline const char* controlModeToString(ControlMode mode) {
    return (mode == ControlMode::Absolute) ? "ABS" : "REL";
}

inline const char* jogAccuracyToString(JogAccuracy acc) {
    switch (acc) {
        case JogAccuracy::Coarse:    return "COARSE";
        case JogAccuracy::Fine:      return "FINE";
        case JogAccuracy::Ultrafine: return "ULTRA";
    }
    return "COARSE";
}

/// Immutable status snapshot published by MotionController for UI and Web UI consumers.
struct SystemStatusSnapshot {
    SystemState state = SystemState::Idle;
    AxisId activeAxis = AxisId::Lift;
    ControlMode controlMode = ControlMode::Relative;
    JogAccuracy jogAccuracy = JogAccuracy::Coarse;
    float activeStepMm = 1.0f;

    float liftMachMm = 0.0f;
    float liftDisplayMm = 0.0f;
    LiftRefMode liftRefMode = LiftRefMode::TableReal;
    bool liftRealZeroSet = false;
    bool liftHomed = false;
    bool liftMoving = false;
    bool liftPaused = false;
    bool liftEndstopMin = false;
    bool liftEndstopMax = false;

    float fenceMachMm = 0.0f;
    float fenceDisplayMm = 0.0f;
    FenceRefMode fenceRefMode = FenceRefMode::SpindleCenter;
    bool fenceHomed = false;
    bool fenceMoving = false;
    bool fencePaused = false;
    bool fenceEndstopMin = false;
    bool fenceEndstopMax = false;

    float absTargetDisplayMm = 0.0f;
    std::optional<ToolEntry> activeTool;
    bool recalibratePromptPending = false;

    SafetyInputsSnapshot safety {};
    BlockReason lastBlockReason = BlockReason::None;
    std::string lastNotice;
};

/// Thread-safe coordinator for axis selection, modes, coordinates, backlash, presets, and safety interlocks.
class MotionController {
public:
    MotionController(IMotionBackend& backend, StorageManager& storage);

    /// Refreshes safety latches, spindle aborts, two-step backlash completion, and system state.
    void update(const SafetyInputsSnapshot& safety);

    // Mode, Axis & Step Accuracy
    void setActiveAxis(AxisId axis);
    AxisId toggleActiveAxis();

    BlockReason setControlMode(ControlMode mode);
    BlockReason toggleControlMode(ControlMode* outMode = nullptr);

    void setJogAccuracy(JogAccuracy accuracy);
    JogAccuracy toggleJogAccuracy();

    // Motion
    BlockReason handleEncoderDelta(int32_t clicks);
    BlockReason executeAbsoluteTarget();
    BlockReason jogRelative(AxisId axis, float deltaMm);
    BlockReason moveToDisplayPosition(AxisId axis,
                                      float displayMm,
                                      OperationKind op = OperationKind::AbsoluteMove);

    // Presets & Tool Change
    BlockReason recallPreset(AxisId axis, const std::string& name);
    bool saveCurrentPositionAsPreset(AxisId axis,
                                     const std::string& name,
                                     std::string* errOut = nullptr);
    BlockReason goToToolChangePosition();

    // Lift & Fence Zeroing
    void setLiftRealZeroHere();
    void setLiftRealZeroMach(float realZeroMachMm);
    void setLiftTempWorkZeroHere();
    void recallLiftRealZero();
    void setFenceTempWorkZeroHere();
    void recallFenceBaseRef();
    void setActiveAxisWorkZeroHere();

    // Tool Selection & Fence Reference
    bool selectToolById(uint32_t id);
    void clearActiveTool();
    void dismissRecalibratePrompt();
    bool setFenceRefMode(FenceRefMode mode);
    FenceRefMode toggleFenceRefMode();

    // Active Motion Control & E-Stop Recovery
    bool togglePauseResume();
    void abortMotion();
    BlockReason acknowledgeEstopClear(bool enableDrivers = false);

    /// Exposes runtime flags for Phase 4 homing/probing orchestrators.
    void setProbingActive(bool active, bool spindleBlocked = true);

    SystemStatusSnapshot snapshot() const;

private:
    struct PendingBacklashStep {
        bool active = false;
        AxisId axis = AxisId::Lift;
        float finalMachMm = 0.0f;
        float velocityMmS = 0.0f;
    };

    void refreshStateLocked();
    ControlMode& activeControlModeLocked();
    ControlMode activeControlModeLocked() const;
    void syncAbsTargetToActiveAxisLocked(const SystemConfig& cfg);
    SafetyCheckContext makeSafetyContextLocked(AxisId axis) const;
    BlockReason executeMachineMoveLocked(AxisId axis,
                                         float targetMachMm,
                                         float velocityMmS,
                                         const BacklashConfig& backlash,
                                         bool applyBacklash);
    BlockReason moveToDisplayLocked(AxisId axis,
                                    float displayMm,
                                    OperationKind op,
                                    const SystemConfig& cfg);
    BlockReason jogRelativeLocked(AxisId axis, float deltaMm, const SystemConfig& cfg);

    IMotionBackend& backend_;
    StorageManager& storage_;
    mutable std::mutex mutex_;

    CoordinateEngine coords_;
    SystemState state_ = SystemState::Idle;
    AxisId activeAxis_ = AxisId::Lift;
    ControlMode liftControlMode_ = ControlMode::Relative;
    ControlMode fenceControlMode_ = ControlMode::Relative;
    JogAccuracy jogAccuracy_ = JogAccuracy::Coarse;
    float absTargetDisplayMm_ = 0.0f;

    SafetyInputsSnapshot safety_ {};
    bool estopLatched_ = false;
    bool probingActive_ = false;
    bool activeOperationIsSpindleBlocked_ = false;
    bool recalibratePromptPending_ = false;

    PendingBacklashStep pendingBacklash_ {};
    BlockReason lastBlockReason_ = BlockReason::None;
    std::string lastNotice_;
};

} // namespace RouterLift
