#include "ProbeOrchestrator.hpp"

#include <algorithm>
#include <cmath>

namespace RouterLift {

ProbeOrchestrator::ProbeOrchestrator(IMotionBackend& backend,
                                     MotionController& controller,
                                     StorageManager& storage)
    : backend_(backend), controller_(controller), storage_(storage) {}

bool ProbeOrchestrator::isActiveStage(ProbeStage stage) {
    return stage == ProbeStage::LoweringLift ||
           stage == ProbeStage::PositioningFence ||
           stage == ProbeStage::Stage1FastApproach ||
           stage == ProbeStage::RetractingBetweenStages ||
           stage == ProbeStage::Stage2SlowApproach ||
           stage == ProbeStage::RetractingAfterProbe ||
           stage == ProbeStage::MovingFenceToSafe;
}

BlockReason ProbeOrchestrator::validatePreconditions(const SystemConfig& cfg) const {
    const SystemStatusSnapshot snap = controller_.snapshot();
    SafetyCheckContext ctx;
    ctx.axisHomed = snap.liftHomed && snap.fenceHomed;
    ctx.bothAxesHomed = snap.liftHomed && snap.fenceHomed;
    ctx.estopLatched = (snap.state == SystemState::Estop) || snap.safety.estopActive;
    ctx.spindleRunning = snap.safety.spindleRunning;
    ctx.systemBusy = (snap.state != SystemState::Idle);
    return checkOperationSafety(OperationKind::AutoProbe, ctx, cfg.safety);
}

BlockReason ProbeOrchestrator::requestProbe() {
    const SystemConfig cfg = storage_.getConfig();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (isActiveStage(stage_)) {
            lastBlockReason_ = BlockReason::SystemBusy;
            message_ = blockReasonToString(BlockReason::SystemBusy);
            return BlockReason::SystemBusy;
        }
    }

    const BlockReason reason = validatePreconditions(cfg);
    if (reason != BlockReason::None) {
        std::lock_guard<std::mutex> lock(mutex_);
        lastBlockReason_ = reason;
        message_ = blockReasonToString(reason);
        return reason;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    stage_ = ProbeStage::WaitingConfirm;
    lastBlockReason_ = BlockReason::None;
    message_ = "Confirm router OFF & touch block ready";
    return BlockReason::None;
}

void ProbeOrchestrator::cancelPendingConfirm() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stage_ == ProbeStage::WaitingConfirm) {
        stage_ = ProbeStage::Idle;
        lastBlockReason_ = BlockReason::None;
        message_ = "Probe cancelled";
    }
}

BlockReason ProbeOrchestrator::confirmAndStart() {
    const SystemConfig cfg = storage_.getConfig();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (isActiveStage(stage_)) {
            return BlockReason::SystemBusy;
        }
    }

    const BlockReason reason = validatePreconditions(cfg);
    if (reason != BlockReason::None) {
        std::lock_guard<std::mutex> lock(mutex_);
        stage_ = ProbeStage::Idle;
        lastBlockReason_ = reason;
        message_ = blockReasonToString(reason);
        return reason;
    }

    contactWatchActive_.store(false, std::memory_order_release);
    contactLatched_.store(false, std::memory_order_release);

    const float targetZ = std::clamp(cfg.probe.liftStartMm,
                                     backend_.getMinLimitMm(AxisId::Lift),
                                     backend_.getMaxLimitMm(AxisId::Lift));
    controller_.setProbingActive(true, true);

    if (!backend_.moveAbsolute(AxisId::Lift, targetZ, cfg.lift.moveVelocityMmS)) {
        controller_.setProbingActive(false);
        std::lock_guard<std::mutex> lock(mutex_);
        failLocked("Failed to lower Lift");
        return BlockReason::InvalidTarget;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    stage_ = ProbeStage::LoweringLift;
    stage1ContactMachMm_ = 0.0f;
    stage2ContactMachMm_ = 0.0f;
    lastBlockReason_ = BlockReason::None;
    message_ = "1/8 Lowering Lift to clearance";
    return BlockReason::None;
}

void ProbeOrchestrator::onProbeEdge(bool triggered) {
    if (triggered && contactWatchActive_.load(std::memory_order_acquire)) {
        if (!contactLatched_.exchange(true, std::memory_order_acq_rel)) {
            backend_.fastStop(AxisId::Lift);
        }
    }
}

void ProbeOrchestrator::failLocked(const std::string& msg, BlockReason reason) {
    contactWatchActive_.store(false, std::memory_order_release);
    stage_ = ProbeStage::Failed;
    lastBlockReason_ = reason;
    message_ = msg;
}

void ProbeOrchestrator::abortLocked(const std::string& msg, BlockReason reason) {
    contactWatchActive_.store(false, std::memory_order_release);
    stage_ = ProbeStage::Aborted;
    lastBlockReason_ = reason;
    message_ = msg;
}

void ProbeOrchestrator::update(const SafetyInputsSnapshot& safety) {
    const SystemConfig cfg = storage_.getConfig();

    bool stopAllAndClearController = false;
    bool clearControllerOnly = false;
    bool setRealZero = false;
    float newRealZeroMachMm = 0.0f;

    struct PendingAxisMove {
        bool execute = false;
        AxisId axis = AxisId::Lift;
        bool relative = false;
        float targetOrDeltaMm = 0.0f;
        float velocityMmS = 0.0f;
        bool enableContactWatch = false;
    } nextMove;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!isActiveStage(stage_)) {
            return;
        }

        const bool estopNow = safety.estopActive ||
                              backend_.isEmergencyStopped(AxisId::Lift) ||
                              backend_.isEmergencyStopped(AxisId::Fence);
        if (estopNow) {
            abortLocked("Aborted: E-Stop active", BlockReason::EstopLatched);
            stopAllAndClearController = true;
        } else if (safety.spindleRunning) {
            abortLocked("Aborted: spindle started", BlockReason::SpindleRunning);
            stopAllAndClearController = true;
        } else if (backend_.isPaused(AxisId::Lift) || backend_.isPaused(AxisId::Fence)) {
            return;
        } else {
            // Polling fallback for contact detection during active probe approach stages.
            if ((stage_ == ProbeStage::Stage1FastApproach ||
                 stage_ == ProbeStage::Stage2SlowApproach) &&
                safety.probeTriggered &&
                !contactLatched_.exchange(true, std::memory_order_acq_rel)) {
                backend_.fastStop(AxisId::Lift);
            }

            const bool liftStopped = !backend_.isMoving(AxisId::Lift) && !backend_.isPaused(AxisId::Lift);
            const bool fenceStopped = !backend_.isMoving(AxisId::Fence) && !backend_.isPaused(AxisId::Fence);

            switch (stage_) {
                case ProbeStage::LoweringLift:
                    if (liftStopped) {
                        const float probeFenceMach = std::clamp(
                            cfg.fence.probePosMm,
                            backend_.getMinLimitMm(AxisId::Fence),
                            backend_.getMaxLimitMm(AxisId::Fence));
                        nextMove = {true, AxisId::Fence, false, probeFenceMach, cfg.fence.moveVelocityMmS, false};
                        stage_ = ProbeStage::PositioningFence;
                        message_ = "2/8 Positioning Fence over bit";
                    }
                    break;

                case ProbeStage::PositioningFence:
                    if (fenceStopped) {
                        if (safety.probeTriggered) {
                            failLocked("Probe already triggered before approach");
                            clearControllerOnly = true;
                            break;
                        }
                        const float searchDist = backend_.getMaxLimitMm(AxisId::Lift) -
                                                 backend_.getPositionMm(AxisId::Lift);
                        if (searchDist <= 0.05f) {
                            failLocked("Insufficient Lift upward travel for probe");
                            clearControllerOnly = true;
                            break;
                        }
                        contactLatched_.store(false, std::memory_order_release);
                        nextMove = {true, AxisId::Lift, true, searchDist, cfg.probe.fastSpeedMmS, true};
                        stage_ = ProbeStage::Stage1FastApproach;
                        message_ = "3/8 Stage 1 fast probe";
                    }
                    break;

                case ProbeStage::Stage1FastApproach:
                    if (liftStopped) {
                        contactWatchActive_.store(false, std::memory_order_release);
                        if (!contactLatched_.load(std::memory_order_acquire)) {
                            failLocked("Stage 1: probe not triggered");
                            clearControllerOnly = true;
                            break;
                        }
                        stage1ContactMachMm_ = backend_.getPositionMm(AxisId::Lift);
                        const float maxDown = stage1ContactMachMm_ - backend_.getMinLimitMm(AxisId::Lift);
                        const float backoff = std::min(cfg.probe.backoffMm, maxDown);
                        if (backoff <= 0.05f) {
                            failLocked("Insufficient downward travel for backoff");
                            clearControllerOnly = true;
                            break;
                        }
                        nextMove = {true, AxisId::Lift, true, -backoff, cfg.probe.fastSpeedMmS, false};
                        stage_ = ProbeStage::RetractingBetweenStages;
                        message_ = "4/8 Backing off probe";
                    }
                    break;

                case ProbeStage::RetractingBetweenStages:
                    if (liftStopped) {
                        if (safety.probeTriggered) {
                            failLocked("Probe still triggered after backoff");
                            clearControllerOnly = true;
                            break;
                        }
                        const float maxUp = backend_.getMaxLimitMm(AxisId::Lift) -
                                            backend_.getPositionMm(AxisId::Lift);
                        const float slowDist = std::min((cfg.probe.backoffMm * 2.0f) + 2.0f, maxUp);
                        if (slowDist <= 0.05f) {
                            failLocked("Insufficient Lift upward travel for Stage 2");
                            clearControllerOnly = true;
                            break;
                        }
                        contactLatched_.store(false, std::memory_order_release);
                        nextMove = {true, AxisId::Lift, true, slowDist, cfg.probe.slowSpeedMmS, true};
                        stage_ = ProbeStage::Stage2SlowApproach;
                        message_ = "5/8 Stage 2 slow precision probe";
                    }
                    break;

                case ProbeStage::Stage2SlowApproach:
                    if (liftStopped) {
                        contactWatchActive_.store(false, std::memory_order_release);
                        if (!contactLatched_.load(std::memory_order_acquire)) {
                            failLocked("Stage 2: probe not triggered");
                            clearControllerOnly = true;
                            break;
                        }
                        stage2ContactMachMm_ = backend_.getPositionMm(AxisId::Lift);
                        newRealZeroMachMm = stage2ContactMachMm_ - cfg.probe.offsetMm;
                        computedRealZeroMachMm_ = newRealZeroMachMm;
                        setRealZero = true;

                        const float maxDown = stage2ContactMachMm_ - backend_.getMinLimitMm(AxisId::Lift);
                        const float retract = std::min(cfg.probe.retractMm, maxDown);
                        if (retract > 0.05f) {
                            nextMove = {true, AxisId::Lift, true, -retract, cfg.lift.moveVelocityMmS, false};
                            stage_ = ProbeStage::RetractingAfterProbe;
                            message_ = "7/8 Retracting Lift";
                        } else {
                            const float safeFenceMach = std::clamp(
                                cfg.fence.safePosMm,
                                backend_.getMinLimitMm(AxisId::Fence),
                                backend_.getMaxLimitMm(AxisId::Fence));
                            nextMove = {true, AxisId::Fence, false, safeFenceMach, cfg.fence.moveVelocityMmS, false};
                            stage_ = ProbeStage::MovingFenceToSafe;
                            message_ = "8/8 Moving Fence to safe position";
                        }
                    }
                    break;

                case ProbeStage::RetractingAfterProbe:
                    if (liftStopped) {
                        const float safeFenceMach = std::clamp(
                            cfg.fence.safePosMm,
                            backend_.getMinLimitMm(AxisId::Fence),
                            backend_.getMaxLimitMm(AxisId::Fence));
                        nextMove = {true, AxisId::Fence, false, safeFenceMach, cfg.fence.moveVelocityMmS, false};
                        stage_ = ProbeStage::MovingFenceToSafe;
                        message_ = "8/8 Moving Fence to safe position";
                    }
                    break;

                case ProbeStage::MovingFenceToSafe:
                    if (fenceStopped) {
                        stage_ = ProbeStage::Succeeded;
                        lastBlockReason_ = BlockReason::None;
                        message_ = "Auto-probe complete";
                        clearControllerOnly = true;
                    }
                    break;

                default:
                    break;
            }
        }
    }

    if (setRealZero) {
        controller_.setLiftRealZeroMach(newRealZeroMachMm);
    }

    if (stopAllAndClearController) {
        backend_.fastStopAll();
        controller_.setProbingActive(false);
        return;
    }

    if (clearControllerOnly) {
        controller_.setProbingActive(false);
        return;
    }

    if (nextMove.execute) {
        if (nextMove.enableContactWatch) {
            contactWatchActive_.store(true, std::memory_order_release);
        }
        const bool ok = nextMove.relative
                            ? backend_.moveRelative(nextMove.axis, nextMove.targetOrDeltaMm, nextMove.velocityMmS)
                            : backend_.moveAbsolute(nextMove.axis, nextMove.targetOrDeltaMm, nextMove.velocityMmS);
        if (!ok) {
            contactWatchActive_.store(false, std::memory_order_release);
            controller_.setProbingActive(false);
            std::lock_guard<std::mutex> lock(mutex_);
            failLocked("Probe axis command rejected");
        }
    }
}

void ProbeOrchestrator::abort() {
    bool wasActive = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (isActiveStage(stage_)) {
            wasActive = true;
            abortLocked("Probe aborted", BlockReason::None);
        } else if (stage_ == ProbeStage::WaitingConfirm) {
            stage_ = ProbeStage::Idle;
            message_ = "Probe cancelled";
        }
    }

    if (wasActive) {
        backend_.fastStopAll();
        controller_.setProbingActive(false);
    }
}

bool ProbeOrchestrator::isActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return isActiveStage(stage_);
}

bool ProbeOrchestrator::isWaitingConfirm() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stage_ == ProbeStage::WaitingConfirm;
}

ProbeStatus ProbeOrchestrator::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {
        stage_,
        stage1ContactMachMm_,
        stage2ContactMachMm_,
        computedRealZeroMachMm_,
        lastBlockReason_,
        message_
    };
}

} // namespace RouterLift
