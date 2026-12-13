#include "MotionController.hpp"

#include <algorithm>
#include <cmath>

#include "BacklashPlanner.hpp"

namespace RouterLift {

namespace {

float stepSizeForAccuracy(JogAccuracy acc, const UiConfig& ui) {
    switch (acc) {
        case JogAccuracy::Coarse:    return ui.coarseStepMm;
        case JogAccuracy::Fine:      return ui.fineStepMm;
        case JogAccuracy::Ultrafine: return ui.ultrafineStepMm;
    }
    return ui.coarseStepMm;
}

} // namespace

MotionController::MotionController(IMotionBackend& backend, StorageManager& storage)
    : backend_(backend), storage_(storage) {
    coords_.resetRuntimeState();
}

void MotionController::update(const SafetyInputsSnapshot& safety) {
    std::lock_guard<std::mutex> lock(mutex_);
    safety_ = safety;

    const bool driverEstop = backend_.isEmergencyStopped(AxisId::Lift) ||
                             backend_.isEmergencyStopped(AxisId::Fence);
    if (safety_.estopActive || driverEstop) {
        if (!estopLatched_) {
            if (!driverEstop) {
                backend_.emergencyStopAll(false);
            }
            estopLatched_ = true;
            liftControlMode_ = ControlMode::Relative;
            fenceControlMode_ = ControlMode::Relative;
            pendingBacklash_.active = false;
            activeOperationIsSpindleBlocked_ = false;
            probingActive_ = false;
            lastBlockReason_ = BlockReason::EstopLatched;
            lastNotice_ = "E-Stop active";
        }
        state_ = SystemState::Estop;
        return;
    }

    const bool anyActive = backend_.isMoving(AxisId::Lift) ||
                           backend_.isMoving(AxisId::Fence) ||
                           backend_.isPaused(AxisId::Lift) ||
                           backend_.isPaused(AxisId::Fence) ||
                           backend_.isHoming(AxisId::Lift) ||
                           backend_.isHoming(AxisId::Fence) ||
                           pendingBacklash_.active;

    if (safety_.spindleRunning && activeOperationIsSpindleBlocked_ && anyActive) {
        backend_.fastStopAll();
        pendingBacklash_.active = false;
        activeOperationIsSpindleBlocked_ = false;
        probingActive_ = false;
        lastBlockReason_ = BlockReason::SpindleRunning;
        lastNotice_ = "Aborted: spindle started";
    }

    if (pendingBacklash_.active &&
        !backend_.isMoving(pendingBacklash_.axis) &&
        !backend_.isPaused(pendingBacklash_.axis)) {
        const AxisId ax = pendingBacklash_.axis;
        const float finalMach = pendingBacklash_.finalMachMm;
        const float vel = pendingBacklash_.velocityMmS;
        pendingBacklash_.active = false;
        if (!backend_.moveAbsolute(ax, finalMach, vel)) {
            lastNotice_ = "Backlash final step rejected";
        }
    }

    refreshStateLocked();
}

void MotionController::refreshStateLocked() {
    if (estopLatched_) {
        state_ = SystemState::Estop;
        return;
    }
    if (backend_.isPaused(AxisId::Lift) || backend_.isPaused(AxisId::Fence)) {
        state_ = SystemState::Paused;
        return;
    }
    if (probingActive_) {
        state_ = SystemState::Probing;
        return;
    }
    if (backend_.isHoming(AxisId::Lift) || backend_.isHoming(AxisId::Fence)) {
        state_ = SystemState::Homing;
        return;
    }
    if (backend_.isMoving(AxisId::Lift) ||
        backend_.isMoving(AxisId::Fence) ||
        pendingBacklash_.active) {
        state_ = SystemState::Moving;
        return;
    }
    activeOperationIsSpindleBlocked_ = false;
    state_ = SystemState::Idle;
}

ControlMode& MotionController::activeControlModeLocked() {
    return (activeAxis_ == AxisId::Lift) ? liftControlMode_ : fenceControlMode_;
}

ControlMode MotionController::activeControlModeLocked() const {
    return (activeAxis_ == AxisId::Lift) ? liftControlMode_ : fenceControlMode_;
}

void MotionController::syncAbsTargetToActiveAxisLocked(const SystemConfig& cfg) {
    const float mach = backend_.getPositionMm(activeAxis_);
    absTargetDisplayMm_ = coords_.machToDisplay(activeAxis_, mach, cfg.fence);
}

SafetyCheckContext MotionController::makeSafetyContextLocked(AxisId axis) const {
    SafetyCheckContext ctx;
    ctx.axisHomed = backend_.isHomed(axis);
    ctx.bothAxesHomed = backend_.isHomed(AxisId::Lift) && backend_.isHomed(AxisId::Fence);
    ctx.estopLatched = estopLatched_ || safety_.estopActive;
    ctx.spindleRunning = safety_.spindleRunning;
    ctx.systemBusy = (state_ == SystemState::Moving ||
                      state_ == SystemState::Paused ||
                      state_ == SystemState::Homing ||
                      state_ == SystemState::Probing ||
                      pendingBacklash_.active);
    return ctx;
}

void MotionController::setActiveAxis(AxisId axis) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    if (activeAxis_ != axis) {
        activeAxis_ = axis;
        if (activeControlModeLocked() == ControlMode::Absolute && !backend_.isHomed(activeAxis_)) {
            activeControlModeLocked() = ControlMode::Relative;
        }
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

AxisId MotionController::toggleActiveAxis() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    activeAxis_ = (activeAxis_ == AxisId::Lift) ? AxisId::Fence : AxisId::Lift;
    if (activeControlModeLocked() == ControlMode::Absolute && !backend_.isHomed(activeAxis_)) {
        activeControlModeLocked() = ControlMode::Relative;
    }
    syncAbsTargetToActiveAxisLocked(cfg);
    return activeAxis_;
}

BlockReason MotionController::setControlMode(ControlMode mode) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode == ControlMode::Absolute && !backend_.isHomed(activeAxis_)) {
        lastBlockReason_ = BlockReason::AxisNotHomed;
        lastNotice_ = "Home axis before Absolute mode";
        return BlockReason::AxisNotHomed;
    }
    activeControlModeLocked() = mode;
    if (mode == ControlMode::Absolute) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
    lastBlockReason_ = BlockReason::None;
    return BlockReason::None;
}

BlockReason MotionController::toggleControlMode(ControlMode* outMode) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    ControlMode& axisMode = activeControlModeLocked();
    const ControlMode next = (axisMode == ControlMode::Relative)
                                 ? ControlMode::Absolute
                                 : ControlMode::Relative;
    if (next == ControlMode::Absolute && !backend_.isHomed(activeAxis_)) {
        lastBlockReason_ = BlockReason::AxisNotHomed;
        lastNotice_ = "Home axis before Absolute mode";
        if (outMode) *outMode = axisMode;
        return BlockReason::AxisNotHomed;
    }
    axisMode = next;
    if (next == ControlMode::Absolute) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
    if (outMode) *outMode = axisMode;
    lastBlockReason_ = BlockReason::None;
    return BlockReason::None;
}

void MotionController::setJogAccuracy(JogAccuracy accuracy) {
    std::lock_guard<std::mutex> lock(mutex_);
    jogAccuracy_ = accuracy;
}

JogAccuracy MotionController::toggleJogAccuracy() {
    std::lock_guard<std::mutex> lock(mutex_);
    switch (jogAccuracy_) {
        case JogAccuracy::Coarse:    jogAccuracy_ = JogAccuracy::Fine; break;
        case JogAccuracy::Fine:      jogAccuracy_ = JogAccuracy::Ultrafine; break;
        case JogAccuracy::Ultrafine: jogAccuracy_ = JogAccuracy::Coarse; break;
    }
    return jogAccuracy_;
}

BlockReason MotionController::handleEncoderDelta(int32_t clicks) {
    if (clicks == 0) {
        return BlockReason::None;
    }

    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    const float stepMm = stepSizeForAccuracy(jogAccuracy_, cfg.ui);
    const float deltaMm = static_cast<float>(clicks) * stepMm;

    if (activeControlModeLocked() == ControlMode::Relative) {
        return jogRelativeLocked(activeAxis_, deltaMm, cfg);
    }

    // Absolute preselect mode: update clamped target preview without moving motors.
    const float d1 = coords_.machToDisplay(activeAxis_, backend_.getMinLimitMm(activeAxis_), cfg.fence);
    const float d2 = coords_.machToDisplay(activeAxis_, backend_.getMaxLimitMm(activeAxis_), cfg.fence);
    const float minDisp = std::min(d1, d2);
    const float maxDisp = std::max(d1, d2);
    absTargetDisplayMm_ = std::clamp(absTargetDisplayMm_ + deltaMm, minDisp, maxDisp);
    return BlockReason::None;
}

BlockReason MotionController::executeAbsoluteTarget() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    return moveToDisplayLocked(activeAxis_, absTargetDisplayMm_, OperationKind::AbsoluteMove, cfg);
}

BlockReason MotionController::jogRelative(AxisId axis, float deltaMm) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    return jogRelativeLocked(axis, deltaMm, cfg);
}

BlockReason MotionController::jogRelativeLocked(AxisId axis, float deltaMm, const SystemConfig& cfg) {
    if (!std::isfinite(deltaMm)) {
        lastBlockReason_ = BlockReason::InvalidTarget;
        return BlockReason::InvalidTarget;
    }
    if (std::fabs(deltaMm) < 1e-6f) {
        return BlockReason::None;
    }

    const BlockReason reason = checkOperationSafety(
        OperationKind::RelativeJog, makeSafetyContextLocked(axis), cfg.safety);
    if (reason != BlockReason::None) {
        lastBlockReason_ = reason;
        lastNotice_ = blockReasonToString(reason);
        return reason;
    }

    const float jogVel = (axis == AxisId::Lift) ? cfg.lift.jogVelocityMmS : cfg.fence.jogVelocityMmS;
    const BacklashConfig& backlash = (axis == AxisId::Lift) ? cfg.lift.backlash : cfg.fence.backlash;

    if (backend_.isHomed(axis) && backlash.enabled && backlash.onJog) {
        const float dirSign = (axis == AxisId::Fence && cfg.fence.dirSign < 0) ? -1.0f : 1.0f;
        const float targetMach = backend_.getPositionMm(axis) + (deltaMm * dirSign);
        return executeMachineMoveLocked(axis, targetMach, jogVel, backlash, true);
    }

    const float dirSign = (axis == AxisId::Fence && cfg.fence.dirSign < 0) ? -1.0f : 1.0f;
    if (!backend_.moveRelative(axis, deltaMm * dirSign, jogVel)) {
        lastNotice_ = "Relative move rejected by driver";
        return BlockReason::InvalidTarget;
    }
    lastBlockReason_ = BlockReason::None;
    refreshStateLocked();
    return BlockReason::None;
}

BlockReason MotionController::executeMachineMoveLocked(AxisId axis,
                                                       float targetMachMm,
                                                       float velocityMmS,
                                                       const BacklashConfig& backlash,
                                                       bool applyBacklash) {
    const float minLimit = backend_.getMinLimitMm(axis);
    const float maxLimit = backend_.getMaxLimitMm(axis);
    if (!isWithinSoftLimits(targetMachMm, minLimit, maxLimit)) {
        lastBlockReason_ = BlockReason::OutOfSoftLimits;
        lastNotice_ = blockReasonToString(BlockReason::OutOfSoftLimits);
        return BlockReason::OutOfSoftLimits;
    }

    if (!applyBacklash) {
        const float clamped = std::clamp(targetMachMm, minLimit, maxLimit);
        if (!backend_.moveAbsolute(axis, clamped, velocityMmS)) {
            lastNotice_ = "Move rejected by driver";
            return BlockReason::InvalidTarget;
        }
        lastBlockReason_ = BlockReason::None;
        refreshStateLocked();
        return BlockReason::None;
    }

    const BacklashMovePlan plan = planBacklashMove(
        backend_.getPositionMm(axis), targetMachMm, minLimit, maxLimit, backlash);

    if (plan.needsPreApproach) {
        if (!backend_.moveAbsolute(axis, plan.preApproachMachMm, velocityMmS)) {
            lastNotice_ = "Backlash pre-approach rejected";
            return BlockReason::InvalidTarget;
        }
        pendingBacklash_ = {true, axis, plan.finalMachMm, velocityMmS};
    } else {
        pendingBacklash_.active = false;
        if (!backend_.moveAbsolute(axis, plan.finalMachMm, velocityMmS)) {
            lastNotice_ = "Move rejected by driver";
            return BlockReason::InvalidTarget;
        }
    }

    lastBlockReason_ = BlockReason::None;
    refreshStateLocked();
    return BlockReason::None;
}

BlockReason MotionController::moveToDisplayPosition(AxisId axis, float displayMm, OperationKind op) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    return moveToDisplayLocked(axis, displayMm, op, cfg);
}

BlockReason MotionController::moveToDisplayLocked(AxisId axis,
                                                  float displayMm,
                                                  OperationKind op,
                                                  const SystemConfig& cfg) {
    if (!std::isfinite(displayMm)) {
        lastBlockReason_ = BlockReason::InvalidTarget;
        return BlockReason::InvalidTarget;
    }

    const BlockReason reason = checkOperationSafety(op, makeSafetyContextLocked(axis), cfg.safety);
    if (reason != BlockReason::None) {
        lastBlockReason_ = reason;
        lastNotice_ = blockReasonToString(reason);
        return reason;
    }

    const float targetMach = coords_.displayToMach(axis, displayMm, cfg.fence);
    const float vel = (axis == AxisId::Lift) ? cfg.lift.moveVelocityMmS : cfg.fence.moveVelocityMmS;
    const BacklashConfig& backlash = (axis == AxisId::Lift) ? cfg.lift.backlash : cfg.fence.backlash;
    return executeMachineMoveLocked(axis, targetMach, vel, backlash, true);
}

BlockReason MotionController::recallPreset(AxisId axis, const std::string& name) {
    const auto preset = storage_.findPresetByName(axis, name);
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!preset.has_value()) {
        lastBlockReason_ = BlockReason::InvalidTarget;
        lastNotice_ = "Preset not found";
        return BlockReason::InvalidTarget;
    }
    return moveToDisplayLocked(axis, preset->positionMm, OperationKind::PresetMove, cfg);
}

bool MotionController::saveCurrentPositionAsPreset(AxisId axis,
                                                   const std::string& name,
                                                   std::string* errOut) {
    const SystemConfig cfg = storage_.getConfig();
    float displayPos = 0.0f;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        displayPos = coords_.machToDisplay(axis, backend_.getPositionMm(axis), cfg.fence);
    }
    return storage_.upsertPreset(axis, name, displayPos, errOut);
}

BlockReason MotionController::goToToolChangePosition() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);

    const BlockReason reason = checkOperationSafety(
        OperationKind::ToolChange, makeSafetyContextLocked(AxisId::Lift), cfg.safety);
    if (reason != BlockReason::None) {
        lastBlockReason_ = reason;
        lastNotice_ = blockReasonToString(reason);
        return reason;
    }

    const BlockReason moveRes = executeMachineMoveLocked(
        AxisId::Lift,
        cfg.lift.toolChangeMm,
        cfg.lift.moveVelocityMmS,
        cfg.lift.backlash,
        true);

    if (moveRes == BlockReason::None) {
        activeOperationIsSpindleBlocked_ = true;
        recalibratePromptPending_ = true;
        lastNotice_ = "Moving to tool change position";
    }
    return moveRes;
}

void MotionController::setLiftRealZeroHere() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    coords_.setLiftRealZeroAtMach(backend_.getPositionMm(AxisId::Lift));
    recalibratePromptPending_ = false;
    if (activeAxis_ == AxisId::Lift) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::setLiftRealZeroMach(float realZeroMachMm) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    coords_.setLiftRealZeroMach(realZeroMachMm);
    recalibratePromptPending_ = false;
    if (activeAxis_ == AxisId::Lift) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::setLiftTempWorkZeroHere() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    coords_.setLiftTempWorkZeroAtMach(backend_.getPositionMm(AxisId::Lift));
    if (activeAxis_ == AxisId::Lift) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::recallLiftRealZero() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    coords_.recallLiftRealZero();
    if (activeAxis_ == AxisId::Lift) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::setFenceTempWorkZeroHere() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    coords_.setFenceTempWorkZeroAtMach(backend_.getPositionMm(AxisId::Fence), cfg.fence);
    if (activeAxis_ == AxisId::Fence) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::recallFenceBaseRef() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    coords_.recallFenceBaseRef();
    if (activeAxis_ == AxisId::Fence) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::setActiveAxisWorkZeroHere() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    if (activeAxis_ == AxisId::Lift) {
        coords_.setLiftTempWorkZeroAtMach(backend_.getPositionMm(AxisId::Lift));
    } else {
        coords_.setFenceTempWorkZeroAtMach(backend_.getPositionMm(AxisId::Fence), cfg.fence);
    }
    syncAbsTargetToActiveAxisLocked(cfg);
}

bool MotionController::selectToolById(uint32_t id) {
    const auto tool = storage_.findToolById(id);
    if (!tool.has_value()) {
        return false;
    }
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    const bool toolChanged = !coords_.activeTool().has_value() || coords_.activeTool()->id != id;
    coords_.selectTool(tool);
    if (toolChanged) {
        recalibratePromptPending_ = true;
    }
    if (activeAxis_ == AxisId::Fence) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
    return true;
}

void MotionController::clearActiveTool() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    if (coords_.activeTool().has_value()) {
        recalibratePromptPending_ = true;
    }
    coords_.selectTool(std::nullopt);
    if (activeAxis_ == AxisId::Fence) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
}

void MotionController::dismissRecalibratePrompt() {
    std::lock_guard<std::mutex> lock(mutex_);
    recalibratePromptPending_ = false;
}

bool MotionController::setFenceRefMode(FenceRefMode mode) {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    const bool ok = coords_.setFenceRefMode(mode);
    if (ok && activeAxis_ == AxisId::Fence) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
    return ok;
}

FenceRefMode MotionController::toggleFenceRefMode() {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);
    const FenceRefMode mode = coords_.toggleFenceRefMode();
    if (activeAxis_ == AxisId::Fence) {
        syncAbsTargetToActiveAxisLocked(cfg);
    }
    return mode;
}

bool MotionController::togglePauseResume() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (estopLatched_) {
        return false;
    }

    bool acted = false;
    for (AxisId ax : {AxisId::Lift, AxisId::Fence}) {
        if (backend_.isPaused(ax)) {
            acted |= backend_.resume(ax);
        } else if (backend_.isMoving(ax)) {
            acted |= backend_.pause(ax);
        }
    }
    refreshStateLocked();
    return acted;
}

void MotionController::abortMotion() {
    std::lock_guard<std::mutex> lock(mutex_);
    pendingBacklash_.active = false;
    activeOperationIsSpindleBlocked_ = false;
    probingActive_ = false;
    backend_.fastStopAll();
    refreshStateLocked();
}

BlockReason MotionController::acknowledgeEstopClear(bool enableDrivers) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (safety_.estopActive) {
        lastBlockReason_ = BlockReason::EstopInputActive;
        lastNotice_ = blockReasonToString(BlockReason::EstopInputActive);
        return BlockReason::EstopInputActive;
    }
    backend_.clearEmergencyStopAll(enableDrivers);
    estopLatched_ = false;
    pendingBacklash_.active = false;
    activeOperationIsSpindleBlocked_ = false;
    probingActive_ = false;
    lastBlockReason_ = BlockReason::None;
    lastNotice_ = "E-Stop cleared; re-home required";
    refreshStateLocked();
    return BlockReason::None;
}

void MotionController::setProbingActive(bool active, bool spindleBlocked) {
    std::lock_guard<std::mutex> lock(mutex_);
    probingActive_ = active;
    activeOperationIsSpindleBlocked_ = active && spindleBlocked;
    refreshStateLocked();
}

SystemStatusSnapshot MotionController::snapshot() const {
    const SystemConfig cfg = storage_.getConfig();
    std::lock_guard<std::mutex> lock(mutex_);

    SystemStatusSnapshot snap;
    snap.state = state_;
    snap.activeAxis = activeAxis_;
    snap.controlMode = activeControlModeLocked();
    snap.jogAccuracy = jogAccuracy_;
    snap.activeStepMm = stepSizeForAccuracy(jogAccuracy_, cfg.ui);

    snap.liftMachMm = backend_.getPositionMm(AxisId::Lift);
    snap.liftDisplayMm = coords_.liftMachToDisplay(snap.liftMachMm);
    snap.liftRefMode = coords_.liftRefMode();
    snap.liftRealZeroSet = coords_.isLiftRealZeroSet();
    snap.liftHomed = backend_.isHomed(AxisId::Lift);
    snap.liftMoving = backend_.isMoving(AxisId::Lift);
    snap.liftPaused = backend_.isPaused(AxisId::Lift);
    snap.liftEndstopMin = backend_.isEndstopTriggered(AxisId::Lift, false);
    snap.liftEndstopMax = backend_.isEndstopTriggered(AxisId::Lift, true);

    snap.fenceMachMm = backend_.getPositionMm(AxisId::Fence);
    snap.fenceDisplayMm = coords_.fenceMachToDisplay(snap.fenceMachMm, cfg.fence);
    snap.fenceRefMode = coords_.fenceRefMode();
    snap.fenceHomed = backend_.isHomed(AxisId::Fence);
    snap.fenceMoving = backend_.isMoving(AxisId::Fence);
    snap.fencePaused = backend_.isPaused(AxisId::Fence);
    snap.fenceEndstopMin = backend_.isEndstopTriggered(AxisId::Fence, false);
    snap.fenceEndstopMax = backend_.isEndstopTriggered(AxisId::Fence, true);

    snap.absTargetDisplayMm = absTargetDisplayMm_;
    snap.activeTool = coords_.activeTool();
    snap.recalibratePromptPending = recalibratePromptPending_;
    snap.safety = safety_;
    snap.lastBlockReason = lastBlockReason_;
    snap.lastNotice = lastNotice_;
    return snap;
}

} // namespace RouterLift
