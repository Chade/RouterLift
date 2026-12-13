#pragma once

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include <ESP32_ModularStepper.h>
#include <cstdint>
#include <memory>

#include "../core/IMotionBackend.hpp"
#include "../storage/Types.hpp"

namespace RouterLift {

/// Hardware facade managing Lift and Fence LinearAxisAssemblies, StopController, and ESP32::Homing.
class AxisManager : public IMotionBackend {
public:
    static constexpr int16_t AXIS_ID_LIFT = 0;
    static constexpr int16_t AXIS_ID_FENCE = 1;

    AxisManager() = default;
    ~AxisManager() override;

    AxisManager(const AxisManager&) = delete;
    AxisManager& operator=(const AxisManager&) = delete;

    /// Initializes StopEventLoop, StopController, both LinearAxisAssemblies, and Homing helpers.
    bool begin(const SystemConfig& cfg);
    void shutdown();

    bool isReady() const override { return ready_; }

    Stepper::Generic::LinearAxis* axis(AxisId id);
    const Stepper::Generic::LinearAxis* axis(AxisId id) const;
    Stepper::Generic::StopController& stopController() { return stopController_; }

    static constexpr int16_t stopTargetId(AxisId id) {
        return (id == AxisId::Lift) ? AXIS_ID_LIFT : AXIS_ID_FENCE;
    }

    bool isHomed(AxisId id) const override;
    bool isHoming(AxisId id) const override;
    bool isMoving(AxisId id) const override;
    bool isPaused(AxisId id) const override;
    bool isEmergencyStopped(AxisId id) const override;

    float getPositionMm(AxisId id) const override;
    float getMinLimitMm(AxisId id) const override;
    float getMaxLimitMm(AxisId id) const override;
    bool isEndstopTriggered(AxisId id, bool isMax) const override;

    bool moveRelative(AxisId id, float distanceMm, float velocityMmS = 0.0f) override;
    bool moveAbsolute(AxisId id, float targetMachMm, float velocityMmS = 0.0f) override;

    bool startHoming(AxisId id, Stepper::ESP32::Homing::HomingCallback callback = nullptr) override;
    void abortHoming(AxisId id) override;

    bool pause(AxisId id) override;
    bool resume(AxisId id) override;
    bool fastStop(AxisId id) override;
    void fastStopAll() override;
    void emergencyStopAll(bool disableDrivers = false) override;
    void clearEmergencyStopAll(bool enableDrivers = false) override;

private:
    struct AxisMotionParams {
        float jogVelocityMmS = 25.0f;
        float moveVelocityMmS = 30.0f;
        float accelMmS2 = 200.0f;
        float decelMmS2 = 200.0f;
    };

    const AxisMotionParams& motionParams(AxisId id) const;
    Stepper::ESP32::Homing* homingFor(AxisId id);

    bool ready_ = false;
    bool attachedToStopLoop_ = false;
    HomingStrategy liftHomingStrategy_ = HomingStrategy::MinThenMax;
    AxisMotionParams liftParams_ {};
    AxisMotionParams fenceParams_ {};

    Stepper::Generic::StopController stopController_;
    std::unique_ptr<Stepper::ESP32::Pin> sharedEnablePin_;
    std::unique_ptr<Stepper::ESP32::LinearAxisAssembly> liftAssembly_;
    std::unique_ptr<Stepper::ESP32::LinearAxisAssembly> fenceAssembly_;
    std::unique_ptr<Stepper::ESP32::Homing> liftHoming_;
    std::unique_ptr<Stepper::ESP32::Homing> fenceHoming_;
};

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
