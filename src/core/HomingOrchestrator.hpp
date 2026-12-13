#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "../hal/InputTypes.hpp"
#include "../storage/StorageManager.hpp"
#include "../storage/Types.hpp"
#include "IMotionBackend.hpp"
#include "MotionController.hpp"
#include "SafetyGuard.hpp"

namespace RouterLift {

/// State of a single-axis or sequential two-axis homing sequence.
enum class HomingSequenceState : uint8_t {
    Idle = 0,
    HomingLift,
    HomingFence,
    Succeeded,
    Failed,
    Aborted
};

inline const char* homingSequenceStateToString(HomingSequenceState state) {
    switch (state) {
        case HomingSequenceState::Idle:        return "IDLE";
        case HomingSequenceState::HomingLift:  return "HOMING_LIFT";
        case HomingSequenceState::HomingFence: return "HOMING_FENCE";
        case HomingSequenceState::Succeeded:   return "SUCCEEDED";
        case HomingSequenceState::Failed:      return "FAILED";
        case HomingSequenceState::Aborted:     return "ABORTED";
    }
    return "UNKNOWN";
}

/// Snapshot of the homing orchestrator state.
struct HomingStatus {
    HomingSequenceState state = HomingSequenceState::Idle;
    bool homingBoth = false;
    AxisId currentAxis = AxisId::Lift;
    BlockReason lastBlockReason = BlockReason::None;
    std::string message;
};

/// Coordinates single-axis and sequential Lift-then-Fence homing with spindle/E-stop safety checks.
class HomingOrchestrator {
public:
    HomingOrchestrator(IMotionBackend& backend,
                       MotionController& controller,
                       StorageManager& storage);

    BlockReason startHomeAxis(AxisId axis);
    BlockReason startHomeBoth();

    void update(const SafetyInputsSnapshot& safety);
    void abort();

    bool isActive() const;
    HomingStatus status() const;

private:
    struct PendingCompletion {
        bool pending = false;
        AxisId axis = AxisId::Lift;
        bool success = false;
    };

    BlockReason startInternal(AxisId firstAxis, bool both);
    bool launchAxisHoming(AxisId axis);

    IMotionBackend& backend_;
    MotionController& controller_;
    StorageManager& storage_;
    mutable std::mutex mutex_;

    HomingSequenceState state_ = HomingSequenceState::Idle;
    bool homingBoth_ = false;
    AxisId currentAxis_ = AxisId::Lift;
    BlockReason lastBlockReason_ = BlockReason::None;
    std::string message_;
    PendingCompletion pendingCompletion_ {};
};

} // namespace RouterLift
