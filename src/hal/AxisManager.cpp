#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include "AxisManager.hpp"

#include <cmath>

#include "AxisHelpers.hpp"

namespace RouterLift {

namespace {

Stepper::Generic::Homing::Strategy toDriverStrategy(HomingStrategy s) {
    switch (s) {
        case HomingStrategy::MinThenMax: return Stepper::Generic::Homing::Strategy::MinThenMax;
        case HomingStrategy::Min:        return Stepper::Generic::Homing::Strategy::Min;
        case HomingStrategy::Max:        return Stepper::Generic::Homing::Strategy::Max;
        case HomingStrategy::MaxThenMin: return Stepper::Generic::Homing::Strategy::MaxThenMin;
    }
    return Stepper::Generic::Homing::Strategy::Min;
}

Stepper::Generic::EndstopConfig makeEndstopConfig(int8_t gpio,
                                                  bool enabled,
                                                  bool activeLow,
                                                  bool pullUp,
                                                  uint32_t debounceUs) {
    Stepper::Generic::EndstopConfig cfg;
    cfg.enabled = enabled && (gpio >= 0);
    cfg.pin.gpio = (gpio >= 0) ? static_cast<uint8_t>(gpio) : 0;
    cfg.pin.inverse = activeLow;
    cfg.pin.ioMode = Stepper::Generic::Pin::IoMode::Input;
    cfg.pin.pullMode = pullUp ? Stepper::Generic::Pin::PullMode::PullUp
                              : Stepper::Generic::Pin::PullMode::PullDown;
    cfg.debounceUs = debounceUs;
    cfg.limitProtection = true;
    return cfg;
}

Stepper::Generic::Homing::Config makeHomingConfig(const HomingConfig& src,
                                                  float accelMmS2,
                                                  float decelMmS2) {
    Stepper::Generic::Homing::Config dst;
    dst.strategy = toDriverStrategy(src.strategy);
    dst.fastVelocity = src.fastVelocityMmS;
    dst.slowVelocity = src.slowVelocityMmS;
    dst.acceleration = accelMmS2;
    dst.deceleration = decelMmS2;
    dst.retractDistance = src.retractMm;
    dst.backoffDistance = clampHomingBackoffMm(src.backoffMm);
    dst.maxTravelDistance = src.maxTravelMm;
    dst.homePosition = src.homePosMm;
    return dst;
}

template <typename AxisCfg>
Stepper::Generic::LinearAxisConfig buildLinearAxisConfig(int16_t id,
                                                         const AxisCfg& axis,
                                                         int8_t stepPin,
                                                         int8_t dirPin,
                                                         int8_t enablePin,
                                                         bool stepInv,
                                                         bool dirInv,
                                                         bool enableInv,
                                                         int8_t minEndstopPin,
                                                         bool minEndstopEnabled,
                                                         int8_t maxEndstopPin,
                                                         bool maxEndstopEnabled,
                                                         bool endstopActiveLow,
                                                         bool endstopPullUp,
                                                         uint32_t endstopDebounceUs,
                                                         bool useSharedEnable) {
    Stepper::Generic::LinearAxisConfig cfg;
    cfg.id = id;
    cfg.distanceMmPerRevolution = axis.mmPerRev;
    cfg.hasSoftLimits = true;
    cfg.minLimit = axis.minMm;
    cfg.maxLimit = axis.maxMm;
    cfg.fastStopDeceleration = axis.fastStopDecelMmS2;

    cfg.motor.id = -1; // Register the LinearAxis (not raw Motor) with StopController
    cfg.motor.stepsPerRevolution = axis.stepsPerRev;
    cfg.motor.gearRatio = axis.gearRatio;

    auto& drv = cfg.motor.driver;
    drv.type = Stepper::Generic::DriverConfig::Type::MCPWM;
    drv.microsteps = axis.microsteps;
    drv.mcpwmGroupId = -1;
    drv.stepPin = {static_cast<uint8_t>(stepPin), stepInv,
                   Stepper::Generic::Pin::IoMode::Output,
                   Stepper::Generic::Pin::PullMode::Floating};
    drv.directionPin = {static_cast<uint8_t>(dirPin), dirInv,
                        Stepper::Generic::Pin::IoMode::Output,
                        Stepper::Generic::Pin::PullMode::Floating};

    if (useSharedEnable || enablePin < 0) {
        drv.hasEnablePin = false;
    } else {
        drv.hasEnablePin = true;
        drv.enablePin = {static_cast<uint8_t>(enablePin), enableInv,
                         Stepper::Generic::Pin::IoMode::Output,
                         Stepper::Generic::Pin::PullMode::Floating};
    }

    cfg.endstopMin = makeEndstopConfig(minEndstopPin, minEndstopEnabled, endstopActiveLow, endstopPullUp, endstopDebounceUs);
    cfg.endstopMax = makeEndstopConfig(maxEndstopPin, maxEndstopEnabled, endstopActiveLow, endstopPullUp, endstopDebounceUs);
    return cfg;
}

} // namespace

AxisManager::~AxisManager() {
    shutdown();
}

bool AxisManager::begin(const SystemConfig& cfg) {
    shutdown();

    const esp_err_t loopErr = Stepper::ESP32::stopEventLoopCreate(16);
    if (loopErr != ESP_OK && loopErr != ESP_ERR_INVALID_STATE) {
        return false;
    }
    const esp_err_t attachErr = Stepper::ESP32::stopEventLoopAttachController(stopController_);
    if (attachErr != ESP_OK) {
        return false;
    }
    attachedToStopLoop_ = true;

    const bool sharedEnable = usesSharedEnablePin(cfg.pins);
    if (sharedEnable) {
        sharedEnablePin_ = std::make_unique<Stepper::ESP32::Pin>(
            static_cast<uint8_t>(cfg.pins.liftEnable),
            cfg.pins.liftEnableInverse,
            Stepper::Generic::Pin::IoMode::Output,
            Stepper::Generic::Pin::PullMode::Floating);
    }

    const auto liftAxisCfg = buildLinearAxisConfig(
        AXIS_ID_LIFT,
        cfg.lift,
        cfg.pins.liftStep,
        cfg.pins.liftDir,
        cfg.pins.liftEnable,
        cfg.pins.liftStepInverse,
        cfg.pins.liftDirInverse,
        cfg.pins.liftEnableInverse,
        cfg.pins.liftEndstopMin,
        true,
        cfg.pins.liftEndstopMax,
        true,
        cfg.pins.liftEndstopActiveLow,
        cfg.pins.liftEndstopPullUp,
        cfg.pins.liftEndstopDebounceUs,
        sharedEnable);

    const auto fenceAxisCfg = buildLinearAxisConfig(
        AXIS_ID_FENCE,
        cfg.fence,
        cfg.pins.fenceStep,
        cfg.pins.fenceDir,
        cfg.pins.fenceEnable,
        cfg.pins.fenceStepInverse,
        cfg.pins.fenceDirInverse,
        cfg.pins.fenceEnableInverse,
        cfg.pins.fenceEndstopMin,
        true,
        cfg.pins.fenceEndstopMax,
        cfg.fence.hasMaxEndstop && cfg.pins.fenceEndstopMax >= 0,
        cfg.pins.fenceEndstopActiveLow,
        cfg.pins.fenceEndstopPullUp,
        cfg.pins.fenceEndstopDebounceUs,
        sharedEnable);

    liftAssembly_ = Stepper::ESP32::LinearAxisAssembly::create(
        liftAxisCfg, &stopController_, sharedEnablePin_.get());
    fenceAssembly_ = Stepper::ESP32::LinearAxisAssembly::create(
        fenceAxisCfg, &stopController_, sharedEnablePin_.get());

    if (!liftAssembly_ || !fenceAssembly_) {
        shutdown();
        return false;
    }

    liftParams_ = {cfg.lift.jogVelocityMmS, cfg.lift.moveVelocityMmS, cfg.lift.accelMmS2, cfg.lift.decelMmS2};
    fenceParams_ = {cfg.fence.jogVelocityMmS, cfg.fence.moveVelocityMmS, cfg.fence.accelMmS2, cfg.fence.decelMmS2};
    liftHomingStrategy_ = cfg.lift.homing.strategy;

    liftHoming_ = std::make_unique<Stepper::ESP32::Homing>(
        makeHomingConfig(cfg.lift.homing, cfg.lift.accelMmS2, cfg.lift.decelMmS2));
    fenceHoming_ = std::make_unique<Stepper::ESP32::Homing>(
        makeHomingConfig(cfg.fence.homing, cfg.fence.accelMmS2, cfg.fence.decelMmS2));

    ready_ = true;
    return true;
}

void AxisManager::shutdown() {
    ready_ = false;
    if (liftHoming_) {
        liftHoming_->abortHoming();
        liftHoming_.reset();
    }
    if (fenceHoming_) {
        fenceHoming_->abortHoming();
        fenceHoming_.reset();
    }
    liftAssembly_.reset();
    fenceAssembly_.reset();
    sharedEnablePin_.reset();

    if (attachedToStopLoop_) {
        Stepper::ESP32::stopEventLoopDetachController();
        attachedToStopLoop_ = false;
    }
}

Stepper::Generic::LinearAxis* AxisManager::axis(AxisId id) {
    if (id == AxisId::Lift) {
        return liftAssembly_ ? &liftAssembly_->axis() : nullptr;
    }
    return fenceAssembly_ ? &fenceAssembly_->axis() : nullptr;
}

const Stepper::Generic::LinearAxis* AxisManager::axis(AxisId id) const {
    if (id == AxisId::Lift) {
        return liftAssembly_ ? &liftAssembly_->axis() : nullptr;
    }
    return fenceAssembly_ ? &fenceAssembly_->axis() : nullptr;
}

const AxisManager::AxisMotionParams& AxisManager::motionParams(AxisId id) const {
    return (id == AxisId::Lift) ? liftParams_ : fenceParams_;
}

Stepper::ESP32::Homing* AxisManager::homingFor(AxisId id) {
    return (id == AxisId::Lift) ? liftHoming_.get() : fenceHoming_.get();
}

bool AxisManager::isHomed(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->isHomed() : false;
}

bool AxisManager::isHoming(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->isHoming() : false;
}

bool AxisManager::isMoving(AxisId id) const {
    const auto* a = axis(id);
    if (!a) {
        return false;
    }
    const Stepper::State s = a->getState();
    return Stepper::compare_enums(s, Stepper::State::Running) && !a->isPaused();
}

bool AxisManager::isPaused(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->isPaused() : false;
}

bool AxisManager::isEmergencyStopped(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->isEmergencyStopped() : false;
}

float AxisManager::getPositionMm(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->getPositionMm() : 0.0f;
}

float AxisManager::getMinLimitMm(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->getMinPositionMm() : 0.0f;
}

float AxisManager::getMaxLimitMm(AxisId id) const {
    const auto* a = axis(id);
    return a ? a->getMaxPositionMm() : 0.0f;
}

bool AxisManager::isEndstopTriggered(AxisId id, bool isMax) const {
    const auto* a = axis(id);
    if (!a) {
        return false;
    }
    const auto pos = isMax ? Stepper::Generic::Axis::EndstopPosition::Max
                           : Stepper::Generic::Axis::EndstopPosition::Min;
    return a->isEndstopTriggered(pos);
}

bool AxisManager::moveRelative(AxisId id, float distanceMm, float velocityMmS) {
    if (!ready_) {
        return false;
    }
    if (isZeroRelativeDistance(distanceMm)) {
        return true;
    }
    auto* a = axis(id);
    if (!a) {
        return false;
    }
    const auto& params = motionParams(id);
    Stepper::Generic::LinearAxis::LinearAxisTask task;
    task.position = distanceMm;
    task.velocity = (velocityMmS > 0.0f) ? velocityMmS : params.jogVelocityMmS;
    task.acceleration = params.accelMmS2;
    task.deceleration = params.decelMmS2;
    task.moveRelative = true;
    return a->run(task);
}

bool AxisManager::moveAbsolute(AxisId id, float targetMachMm, float velocityMmS) {
    if (!ready_) {
        return false;
    }
    auto* a = axis(id);
    if (!a || !std::isfinite(targetMachMm)) {
        return false;
    }
    const auto& params = motionParams(id);
    Stepper::Generic::LinearAxis::LinearAxisTask task;
    task.position = targetMachMm;
    task.velocity = (velocityMmS > 0.0f) ? velocityMmS : params.moveVelocityMmS;
    task.acceleration = params.accelMmS2;
    task.deceleration = params.decelMmS2;
    task.moveRelative = false;
    return a->run(task);
}

bool AxisManager::startHoming(AxisId id, Stepper::ESP32::Homing::HomingCallback callback) {
    if (!ready_) {
        return false;
    }
    auto* a = axis(id);
    auto* h = homingFor(id);
    if (!a || !h) {
        return false;
    }
    if (id == AxisId::Lift &&
        (liftHomingStrategy_ == HomingStrategy::MinThenMax ||
         liftHomingStrategy_ == HomingStrategy::MaxThenMin)) {
        auto wrappedCb = [this, cb = std::move(callback)](bool success) mutable {
            if (success) {
                if (auto* liftAxis = axis(AxisId::Lift)) {
                    const auto norm = normalizeMaxZeroRange(
                        liftAxis->getMinLimit(),
                        liftAxis->getMaxLimit(),
                        liftAxis->getPositionMm());
                    liftAxis->setLimits(norm.minMm, norm.maxMm);
                    liftAxis->setPositionMm(norm.posMm);
                }
            }
            if (cb) {
                cb(success);
            }
        };
        return h->homeAsync(*a, std::move(wrappedCb));
    }
    return h->homeAsync(*a, std::move(callback));
}

void AxisManager::abortHoming(AxisId id) {
    auto* h = homingFor(id);
    if (h) {
        h->abortHoming();
    }
}

bool AxisManager::pause(AxisId id) {
    return stopController_.pause(stopTargetId(id));
}

bool AxisManager::resume(AxisId id) {
    return stopController_.resume(stopTargetId(id));
}

bool AxisManager::fastStop(AxisId id) {
    abortHoming(id);
    return stopController_.fastStop(stopTargetId(id));
}

void AxisManager::fastStopAll() {
    abortHoming(AxisId::Lift);
    abortHoming(AxisId::Fence);
    stopController_.fastStopAll();
}

void AxisManager::emergencyStopAll(bool disableDrivers) {
    abortHoming(AxisId::Lift);
    abortHoming(AxisId::Fence);
    stopController_.emergencyStopAll(disableDrivers);
}

void AxisManager::clearEmergencyStopAll(bool enableDrivers) {
    stopController_.clearEmergencyStopAll(enableDrivers);
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
