#pragma once

#include <cstdint>
#include <optional>

#include "../storage/Types.hpp"

namespace RouterLift {

/// Active zero reference displayed for the Lift (Z) axis.
enum class LiftRefMode : uint8_t {
    TableReal = 0, // TBL: 0.0 mm = bit flush with router table surface
    WorkTemp = 1   // WRK: temporary work zero layered on top of TableReal
};

/// Active reference displayed for the Fence (X) axis.
enum class FenceRefMode : uint8_t {
    SpindleCenter = 0,     // CTR: 0.0 mm aligned with spindle centerline
    ToolOuterDiameter = 1, // OD:  0.0 mm flush with outer bit edge (+d = d mm cut depth)
    WorkTemp = 2           // WRK: temporary work zero layered on top of CTR/OD
};

inline const char* fenceRefModeToTag(FenceRefMode mode) {
    switch (mode) {
        case FenceRefMode::SpindleCenter:     return "CTR";
        case FenceRefMode::ToolOuterDiameter: return "OD";
        case FenceRefMode::WorkTemp:          return "WRK";
    }
    return "CTR";
}

/// Translates between machine coordinates and user/tool coordinates without mutating driver machine zero.
class CoordinateEngine {
public:
    void resetRuntimeState();

    // --- Lift 3-Layer Coordinate Model ---
    float liftMachToTable(float machMm) const;
    float liftTableToMach(float tableMm) const;
    float liftMachToDisplay(float machMm) const;
    float liftDisplayToMach(float displayMm) const;

    void setLiftRealZeroAtMach(float machMm);
    void setLiftRealZeroMach(float realZeroMachMm);
    void setLiftTempWorkZeroAtMach(float machMm);
    void recallLiftRealZero();

    bool isLiftRealZeroSet() const { return liftRealZeroSet_; }
    LiftRefMode liftRefMode() const { return liftRefMode_; }
    float liftRealZeroMachMm() const { return liftRealZeroMachMm_; }
    float liftWorkOffsetTableMm() const { return liftWorkOffsetTableMm_; }

    // --- Fence Dual Reference Model ---
    static float fenceMachToSpindleCenter(float machMm, const FenceConfig& fence);
    static float fenceSpindleCenterToMach(float centerMm, const FenceConfig& fence);

    float fenceMachToDisplay(float machMm, const FenceConfig& fence) const;
    float fenceDisplayToMach(float displayMm, const FenceConfig& fence) const;

    // --- Active Tool & Reference Switching ---
    void selectTool(const std::optional<ToolEntry>& tool);
    const std::optional<ToolEntry>& activeTool() const { return activeTool_; }

    FenceRefMode fenceRefMode() const { return fenceRefMode_; }
    bool setFenceRefMode(FenceRefMode mode);
    FenceRefMode toggleFenceRefMode();
    void setFenceTempWorkZeroAtMach(float machMm, const FenceConfig& fence);
    void recallFenceBaseRef();
    float fenceWorkOffsetCenterMm() const { return fenceWorkOffsetCenterMm_; }

    // --- Generic Axis Helpers ---
    float machToDisplay(AxisId axis, float machMm, const FenceConfig& fence) const;
    float displayToMach(AxisId axis, float displayMm, const FenceConfig& fence) const;

private:
    bool liftRealZeroSet_ = false;
    float liftRealZeroMachMm_ = 0.0f;
    float liftWorkOffsetTableMm_ = 0.0f;
    LiftRefMode liftRefMode_ = LiftRefMode::TableReal;

    std::optional<ToolEntry> activeTool_;
    FenceRefMode fenceRefMode_ = FenceRefMode::SpindleCenter;
    FenceRefMode fenceBaseRefMode_ = FenceRefMode::SpindleCenter;
    float fenceWorkOffsetCenterMm_ = 0.0f;
};

} // namespace RouterLift
