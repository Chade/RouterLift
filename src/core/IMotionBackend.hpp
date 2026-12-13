#pragma once

#include <cstdint>
#include <functional>

#include "../storage/Types.hpp"

namespace RouterLift {

/// Pure virtual motion backend decoupling MotionController from ESP32 hardware drivers.
class IMotionBackend {
public:
    using HomingDoneCallback = std::function<void(bool success)>;

    virtual ~IMotionBackend() = default;

    virtual bool isReady() const = 0;

    virtual bool isHomed(AxisId id) const = 0;
    virtual bool isHoming(AxisId id) const = 0;
    virtual bool isMoving(AxisId id) const = 0;
    virtual bool isPaused(AxisId id) const = 0;
    virtual bool isEmergencyStopped(AxisId id) const = 0;

    virtual float getPositionMm(AxisId id) const = 0;
    virtual float getMinLimitMm(AxisId id) const = 0;
    virtual float getMaxLimitMm(AxisId id) const = 0;
    virtual bool isEndstopTriggered(AxisId id, bool isMax) const = 0;

    virtual bool moveRelative(AxisId id, float distanceMm, float velocityMmS = 0.0f) = 0;
    virtual bool moveAbsolute(AxisId id, float targetMachMm, float velocityMmS = 0.0f) = 0;

    virtual bool startHoming(AxisId id, HomingDoneCallback callback = nullptr) = 0;
    virtual void abortHoming(AxisId id) = 0;

    virtual bool pause(AxisId id) = 0;
    virtual bool resume(AxisId id) = 0;
    virtual bool fastStop(AxisId id) = 0;
    virtual void fastStopAll() = 0;
    virtual void emergencyStopAll(bool disableDrivers = false) = 0;
    virtual void clearEmergencyStopAll(bool enableDrivers = false) = 0;
};

} // namespace RouterLift
