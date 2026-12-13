#include "CoordinateEngine.hpp"

namespace RouterLift {

void CoordinateEngine::resetRuntimeState() {
    liftRealZeroSet_ = false;
    liftRealZeroMachMm_ = 0.0f;
    liftWorkOffsetTableMm_ = 0.0f;
    liftRefMode_ = LiftRefMode::TableReal;
    activeTool_.reset();
    fenceRefMode_ = FenceRefMode::SpindleCenter;
    fenceBaseRefMode_ = FenceRefMode::SpindleCenter;
    fenceWorkOffsetCenterMm_ = 0.0f;
}

float CoordinateEngine::liftMachToTable(float machMm) const {
    return machMm - liftRealZeroMachMm_;
}

float CoordinateEngine::liftTableToMach(float tableMm) const {
    return tableMm + liftRealZeroMachMm_;
}

float CoordinateEngine::liftMachToDisplay(float machMm) const {
    const float tableMm = liftMachToTable(machMm);
    if (liftRefMode_ == LiftRefMode::WorkTemp) {
        return tableMm - liftWorkOffsetTableMm_;
    }
    return tableMm;
}

float CoordinateEngine::liftDisplayToMach(float displayMm) const {
    const float tableMm = (liftRefMode_ == LiftRefMode::WorkTemp)
                              ? (displayMm + liftWorkOffsetTableMm_)
                              : displayMm;
    return liftTableToMach(tableMm);
}

void CoordinateEngine::setLiftRealZeroAtMach(float machMm) {
    setLiftRealZeroMach(machMm);
}

void CoordinateEngine::setLiftRealZeroMach(float realZeroMachMm) {
    liftRealZeroMachMm_ = realZeroMachMm;
    liftRealZeroSet_ = true;
    liftWorkOffsetTableMm_ = 0.0f;
    liftRefMode_ = LiftRefMode::TableReal;
}

void CoordinateEngine::setLiftTempWorkZeroAtMach(float machMm) {
    liftWorkOffsetTableMm_ = liftMachToTable(machMm);
    liftRefMode_ = LiftRefMode::WorkTemp;
}

void CoordinateEngine::recallLiftRealZero() {
    liftRefMode_ = LiftRefMode::TableReal;
}

float CoordinateEngine::fenceMachToSpindleCenter(float machMm, const FenceConfig& fence) {
    const float sign = (fence.dirSign >= 0) ? 1.0f : -1.0f;
    return (machMm - fence.spindleCenterMachMm) * sign;
}

float CoordinateEngine::fenceSpindleCenterToMach(float centerMm, const FenceConfig& fence) {
    const float sign = (fence.dirSign >= 0) ? 1.0f : -1.0f;
    return fence.spindleCenterMachMm + centerMm * sign;
}

float CoordinateEngine::fenceMachToDisplay(float machMm, const FenceConfig& fence) const {
    const float centerMm = fenceMachToSpindleCenter(machMm, fence);
    if (fenceRefMode_ == FenceRefMode::WorkTemp) {
        return centerMm - fenceWorkOffsetCenterMm_;
    }
    if (fenceRefMode_ == FenceRefMode::ToolOuterDiameter && activeTool_.has_value()) {
        return centerMm + (activeTool_->diameterMm * 0.5f);
    }
    return centerMm;
}

float CoordinateEngine::fenceDisplayToMach(float displayMm, const FenceConfig& fence) const {
    float centerMm = displayMm;
    if (fenceRefMode_ == FenceRefMode::WorkTemp) {
        centerMm += fenceWorkOffsetCenterMm_;
    } else if (fenceRefMode_ == FenceRefMode::ToolOuterDiameter && activeTool_.has_value()) {
        centerMm -= (activeTool_->diameterMm * 0.5f);
    }
    return fenceSpindleCenterToMach(centerMm, fence);
}

void CoordinateEngine::selectTool(const std::optional<ToolEntry>& tool) {
    activeTool_ = tool;
    if (!activeTool_.has_value()) {
        fenceBaseRefMode_ = FenceRefMode::SpindleCenter;
        if (fenceRefMode_ == FenceRefMode::ToolOuterDiameter) {
            fenceRefMode_ = FenceRefMode::SpindleCenter;
        }
    }
}

bool CoordinateEngine::setFenceRefMode(FenceRefMode mode) {
    if (mode == FenceRefMode::ToolOuterDiameter && !activeTool_.has_value()) {
        return false;
    }
    if (mode == FenceRefMode::SpindleCenter || mode == FenceRefMode::ToolOuterDiameter) {
        fenceBaseRefMode_ = mode;
    }
    fenceRefMode_ = mode;
    return true;
}

FenceRefMode CoordinateEngine::toggleFenceRefMode() {
    if (!activeTool_.has_value()) {
        fenceBaseRefMode_ = FenceRefMode::SpindleCenter;
        fenceRefMode_ = FenceRefMode::SpindleCenter;
        return fenceRefMode_;
    }
    fenceBaseRefMode_ = (fenceBaseRefMode_ == FenceRefMode::SpindleCenter)
                            ? FenceRefMode::ToolOuterDiameter
                            : FenceRefMode::SpindleCenter;
    fenceRefMode_ = fenceBaseRefMode_;
    return fenceRefMode_;
}

void CoordinateEngine::setFenceTempWorkZeroAtMach(float machMm, const FenceConfig& fence) {
    fenceWorkOffsetCenterMm_ = fenceMachToSpindleCenter(machMm, fence);
    fenceRefMode_ = FenceRefMode::WorkTemp;
}

void CoordinateEngine::recallFenceBaseRef() {
    if (fenceBaseRefMode_ == FenceRefMode::ToolOuterDiameter && !activeTool_.has_value()) {
        fenceBaseRefMode_ = FenceRefMode::SpindleCenter;
    }
    fenceRefMode_ = fenceBaseRefMode_;
}

float CoordinateEngine::machToDisplay(AxisId axis, float machMm, const FenceConfig& fence) const {
    return (axis == AxisId::Lift) ? liftMachToDisplay(machMm) : fenceMachToDisplay(machMm, fence);
}

float CoordinateEngine::displayToMach(AxisId axis, float displayMm, const FenceConfig& fence) const {
    return (axis == AxisId::Lift) ? liftDisplayToMach(displayMm) : fenceDisplayToMach(displayMm, fence);
}

} // namespace RouterLift
