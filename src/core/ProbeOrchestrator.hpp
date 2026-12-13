#pragma once

#include <atomic>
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

/// Stages of the two-stage automatic tool-length probing sequence (PROJECT_OUTLINE.md Section 5).
enum class ProbeStage : uint8_t {
    Idle = 0,
    WaitingConfirm,
    LoweringLift,
    PositioningFence,
    Stage1FastApproach,
    RetractingBetweenStages,
    Stage2SlowApproach,
    RetractingAfterProbe,
    MovingFenceToSafe,
    Succeeded,
    Failed,
    Aborted
};

inline const char* probeStageToString(ProbeStage stage) {
    switch (stage) {
        case ProbeStage::Idle:                    return "IDLE";
        case ProbeStage::WaitingConfirm:          return "WAITING_CONFIRM";
        case ProbeStage::LoweringLift:            return "LOWERING_LIFT";
        case ProbeStage::PositioningFence:        return "POSITIONING_FENCE";
        case ProbeStage::Stage1FastApproach:      return "STAGE1_FAST";
        case ProbeStage::RetractingBetweenStages: return "BACKOFF";
        case ProbeStage::Stage2SlowApproach:      return "STAGE2_SLOW";
        case ProbeStage::RetractingAfterProbe:    return "RETRACT_LIFT";
        case ProbeStage::MovingFenceToSafe:       return "FENCE_SAFE";
        case ProbeStage::Succeeded:               return "SUCCEEDED";
        case ProbeStage::Failed:                  return "FAILED";
        case ProbeStage::Aborted:                 return "ABORTED";
    }
    return "UNKNOWN";
}

/// Snapshot of the auto tool-length probe orchestrator.
struct ProbeStatus {
    ProbeStage stage = ProbeStage::Idle;
    float stage1ContactMachMm = 0.0f;
    float stage2ContactMachMm = 0.0f;
    float computedRealZeroMachMm = 0.0f;
    BlockReason lastBlockReason = BlockReason::None;
    std::string message;
};

/// Orchestrates the 8-step two-stage auto tool-length probe sequence.
class ProbeOrchestrator {
public:
    ProbeOrchestrator(IMotionBackend& backend,
                      MotionController& controller,
                      StorageManager& storage);

    /// Checks preconditions and enters WaitingConfirm for user verification.
    BlockReason requestProbe();

    /// Re-verifies preconditions and begins Step 1 (LoweringLift).
    BlockReason confirmAndStart();

    /// Cancels WaitingConfirm back to Idle.
    void cancelPendingConfirm();

    /// Fast callback invoked from InputManager/Endstop debounce task on probe transitions.
    void onProbeEdge(bool triggered);

    /// Advances active probing stages and enforces continuous spindle/E-stop monitoring.
    void update(const SafetyInputsSnapshot& safety);

    /// Immediately stops motion and aborts the active probing sequence.
    void abort();

    bool isActive() const;
    bool isWaitingConfirm() const;
    ProbeStatus status() const;

private:
    static bool isActiveStage(ProbeStage stage);
    BlockReason validatePreconditions(const SystemConfig& cfg) const;
    void failLocked(const std::string& msg, BlockReason reason = BlockReason::InvalidTarget);
    void abortLocked(const std::string& msg, BlockReason reason);

    IMotionBackend& backend_;
    MotionController& controller_;
    StorageManager& storage_;
    mutable std::mutex mutex_;

    ProbeStage stage_ = ProbeStage::Idle;
    float stage1ContactMachMm_ = 0.0f;
    float stage2ContactMachMm_ = 0.0f;
    float computedRealZeroMachMm_ = 0.0f;
    BlockReason lastBlockReason_ = BlockReason::None;
    std::string message_;

    std::atomic<bool> contactWatchActive_ {false};
    std::atomic<bool> contactLatched_ {false};
};

} // namespace RouterLift
