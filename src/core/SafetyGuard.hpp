#pragma once

#include <cmath>
#include <cstdint>

#include "../storage/Types.hpp"

namespace RouterLift {

/// Categories of motion/setup operations gated by SafetyGuard.
enum class OperationKind : uint8_t {
    RelativeJog = 0,
    AbsoluteMove,
    PresetMove,
    Homing,
    AutoProbe,
    ToolChange
};

/// Reason an operation was blocked or aborted by safety interlocks.
enum class BlockReason : uint8_t {
    None = 0,
    EstopLatched,
    EstopInputActive,
    SpindleRunning,
    AxisNotHomed,
    OutOfSoftLimits,
    SystemBusy,
    InvalidTarget
};

inline const char* blockReasonToString(BlockReason reason) {
    switch (reason) {
        case BlockReason::None:             return "None";
        case BlockReason::EstopLatched:     return "E-Stop latched";
        case BlockReason::EstopInputActive: return "E-Stop switch active";
        case BlockReason::SpindleRunning:   return "Spindle is running";
        case BlockReason::AxisNotHomed:     return "Axis not homed";
        case BlockReason::OutOfSoftLimits:  return "Out of soft limits";
        case BlockReason::SystemBusy:       return "System busy";
        case BlockReason::InvalidTarget:    return "Invalid target";
    }
    return "Unknown";
}

struct SafetyCheckContext {
    bool axisHomed = false;
    bool bothAxesHomed = false;
    bool estopLatched = false;
    bool spindleRunning = false;
    bool systemBusy = false;
};

/// Evaluates spindle, E-stop, busy, and homing interlocks for the requested operation.
inline BlockReason checkOperationSafety(OperationKind op,
                                        const SafetyCheckContext& ctx,
                                        const SafetyConfig& cfg) {
    if (ctx.estopLatched) {
        return BlockReason::EstopLatched;
    }

    if (ctx.spindleRunning) {
        if (op == OperationKind::Homing ||
            op == OperationKind::AutoProbe ||
            op == OperationKind::ToolChange) {
            return BlockReason::SpindleRunning;
        }
        if (cfg.blockJogWhileSpindleRunning) {
            return BlockReason::SpindleRunning;
        }
    }

    if (ctx.systemBusy) {
        return BlockReason::SystemBusy;
    }

    if (op == OperationKind::AutoProbe) {
        if (!ctx.bothAxesHomed) {
            return BlockReason::AxisNotHomed;
        }
    } else if (op == OperationKind::AbsoluteMove ||
               op == OperationKind::PresetMove ||
               op == OperationKind::ToolChange) {
        if (!ctx.axisHomed) {
            return BlockReason::AxisNotHomed;
        }
    }

    return BlockReason::None;
}

inline bool isWithinSoftLimits(float machMm, float minMachMm, float maxMachMm) {
    constexpr float kEps = 1e-3f;
    return std::isfinite(machMm) &&
           machMm >= (minMachMm - kEps) &&
           machMm <= (maxMachMm + kEps);
}

} // namespace RouterLift
