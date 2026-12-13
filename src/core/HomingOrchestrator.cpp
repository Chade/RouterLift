#include "HomingOrchestrator.hpp"

namespace RouterLift {

HomingOrchestrator::HomingOrchestrator(IMotionBackend& backend,
                                       MotionController& controller,
                                       StorageManager& storage)
    : backend_(backend), controller_(controller), storage_(storage) {}

BlockReason HomingOrchestrator::startHomeAxis(AxisId axis) {
    return startInternal(axis, false);
}

BlockReason HomingOrchestrator::startHomeBoth() {
    // Always home Lift before Fence so the bit clears safely before Fence moves.
    return startInternal(AxisId::Lift, true);
}

BlockReason HomingOrchestrator::startInternal(AxisId firstAxis, bool both) {
    const SystemStatusSnapshot snap = controller_.snapshot();
    const SystemConfig cfg = storage_.getConfig();

    SafetyCheckContext ctx;
    ctx.axisHomed = (firstAxis == AxisId::Lift) ? snap.liftHomed : snap.fenceHomed;
    ctx.bothAxesHomed = snap.liftHomed && snap.fenceHomed;
    ctx.estopLatched = (snap.state == SystemState::Estop) || snap.safety.estopActive;
    ctx.spindleRunning = snap.safety.spindleRunning;
    ctx.systemBusy = (snap.state != SystemState::Idle);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ == HomingSequenceState::HomingLift ||
            state_ == HomingSequenceState::HomingFence) {
            ctx.systemBusy = true;
        }
    }

    const BlockReason reason = checkOperationSafety(OperationKind::Homing, ctx, cfg.safety);
    if (reason != BlockReason::None) {
        std::lock_guard<std::mutex> lock(mutex_);
        lastBlockReason_ = reason;
        message_ = blockReasonToString(reason);
        return reason;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        pendingCompletion_ = {};
        homingBoth_ = both;
        currentAxis_ = firstAxis;
        state_ = (firstAxis == AxisId::Lift)
                     ? HomingSequenceState::HomingLift
                     : HomingSequenceState::HomingFence;
        lastBlockReason_ = BlockReason::None;
        message_ = std::string("Homing ") + axisIdToString(firstAxis);
    }

    if (!launchAxisHoming(firstAxis)) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = HomingSequenceState::Failed;
        homingBoth_ = false;
        lastBlockReason_ = BlockReason::InvalidTarget;
        message_ = std::string("Failed to start ") + axisIdToString(firstAxis) + " homing";
        return BlockReason::InvalidTarget;
    }

    return BlockReason::None;
}

bool HomingOrchestrator::launchAxisHoming(AxisId axis) {
    return backend_.startHoming(axis, [this, axis](bool success) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ != HomingSequenceState::HomingLift &&
            state_ != HomingSequenceState::HomingFence) {
            return;
        }
        if (axis == currentAxis_) {
            pendingCompletion_ = {true, axis, success};
        }
    });
}

void HomingOrchestrator::update(const SafetyInputsSnapshot& safety) {
    bool shouldAbortEstop = false;
    bool shouldAbortSpindle = false;
    bool chainFence = false;
    AxisId axisToAbort = AxisId::Lift;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ != HomingSequenceState::HomingLift &&
            state_ != HomingSequenceState::HomingFence) {
            return;
        }

        const bool estopNow = safety.estopActive ||
                              backend_.isEmergencyStopped(AxisId::Lift) ||
                              backend_.isEmergencyStopped(AxisId::Fence);
        if (estopNow) {
            axisToAbort = currentAxis_;
            state_ = HomingSequenceState::Aborted;
            homingBoth_ = false;
            pendingCompletion_ = {};
            lastBlockReason_ = BlockReason::EstopLatched;
            message_ = "Aborted: E-Stop active";
            shouldAbortEstop = true;
        } else if (safety.spindleRunning) {
            axisToAbort = currentAxis_;
            state_ = HomingSequenceState::Aborted;
            homingBoth_ = false;
            pendingCompletion_ = {};
            lastBlockReason_ = BlockReason::SpindleRunning;
            message_ = "Aborted: spindle started";
            shouldAbortSpindle = true;
        } else if (pendingCompletion_.pending && pendingCompletion_.axis == currentAxis_) {
            const bool success = pendingCompletion_.success;
            pendingCompletion_ = {};

            if (!success) {
                state_ = HomingSequenceState::Failed;
                homingBoth_ = false;
                message_ = std::string(axisIdToString(currentAxis_)) + " homing failed";
            } else if (homingBoth_ && currentAxis_ == AxisId::Lift) {
                currentAxis_ = AxisId::Fence;
                state_ = HomingSequenceState::HomingFence;
                message_ = "Homing Fence";
                chainFence = true;
            } else {
                state_ = HomingSequenceState::Succeeded;
                homingBoth_ = false;
                message_ = "Homing succeeded";
            }
        }
    }

    if (shouldAbortEstop) {
        backend_.abortHoming(axisToAbort);
        return;
    }
    if (shouldAbortSpindle) {
        backend_.abortHoming(axisToAbort);
        backend_.fastStopAll();
        return;
    }
    if (chainFence && !launchAxisHoming(AxisId::Fence)) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = HomingSequenceState::Failed;
        homingBoth_ = false;
        lastBlockReason_ = BlockReason::InvalidTarget;
        message_ = "Failed to start Fence homing";
    }
}

void HomingOrchestrator::abort() {
    AxisId axisToAbort = AxisId::Lift;
    bool wasActive = false;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ == HomingSequenceState::HomingLift ||
            state_ == HomingSequenceState::HomingFence) {
            wasActive = true;
            axisToAbort = currentAxis_;
            state_ = HomingSequenceState::Aborted;
            homingBoth_ = false;
            pendingCompletion_ = {};
            message_ = "Homing aborted";
        }
    }

    if (wasActive) {
        backend_.abortHoming(axisToAbort);
        backend_.fastStopAll();
    }
}

bool HomingOrchestrator::isActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_ == HomingSequenceState::HomingLift ||
           state_ == HomingSequenceState::HomingFence;
}

HomingStatus HomingOrchestrator::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {state_, homingBoth_, currentAxis_, lastBlockReason_, message_};
}

} // namespace RouterLift
