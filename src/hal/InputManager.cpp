#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include "InputManager.hpp"

#include <Arduino.h>
#include <driver/gpio.h>

namespace RouterLift {

InputManager::~InputManager() {
    shutdown();
}

bool InputManager::begin(const SystemConfig& cfg) {
    shutdown();

    pins_ = cfg.pins;
    safetyCfg_ = cfg.safety;
    probeCfg_ = cfg.probe;
    menuExitHoldMs_ = cfg.ui.menuExitHoldMs;

    // Install GPIO ISR service (already installed if Endstop initialized first).
    const esp_err_t isrErr = gpio_install_isr_service(0);
    if (isrErr != ESP_OK && isrErr != ESP_ERR_INVALID_STATE) {
        return false;
    }

    // Encoder A/B and optional integrated pushbutton using ESP32_ModularStepper
    if (pins_.encoderA < 0 || pins_.encoderB < 0) {
        return false;
    }

    Stepper::Generic::QuadratureEncoderConfig encCfg;
    encCfg.pinA = {
        static_cast<uint8_t>(pins_.encoderA),
        false,
        Stepper::Generic::Pin::IoMode::Input,
        Stepper::Generic::Pin::PullMode::PullUp
    };
    encCfg.pinB = {
        static_cast<uint8_t>(pins_.encoderB),
        false,
        Stepper::Generic::Pin::IoMode::Input,
        Stepper::Generic::Pin::PullMode::PullUp
    };
    encCfg.button.enabled = (pins_.encoderSw >= 0);
    if (encCfg.button.enabled) {
        encCfg.button.pin = {
            static_cast<uint8_t>(pins_.encoderSw),
            true,
            Stepper::Generic::Pin::IoMode::Input,
            Stepper::Generic::Pin::PullMode::PullUp
        };
        encCfg.button.debounceUs = 20000;
    }

    encoder_ = Stepper::ESP32::QuadratureEncoderAssembly::create(encCfg);
    if (!encoder_) {
        return false;
    }

    // Pushbuttons (active-low with internal pull-ups)
    const uint32_t nowMs = millis();
    menuBackInput_ = makeSwitchInput(
        pins_.btnMenuBack, true, Stepper::Generic::Pin::PullMode::PullUp);
    axisSwapInput_ = makeSwitchInput(
        pins_.btnAxisSwap, true, Stepper::Generic::Pin::PullMode::PullUp);
    zeroInput_ = makeSwitchInput(
        pins_.btnZero, true, Stepper::Generic::Pin::PullMode::PullUp);

    btnEncoderSw_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
    btnEncoderSw_.reset(encoder_->encoder().isButtonPressed(), nowMs);
    btnMenuBack_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
    btnMenuBack_.reset(menuBackInput_.isPressed(), nowMs);

    if (axisSwapInput_.isValid()) {
        btnAxisSwap_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
        btnAxisSwap_.reset(axisSwapInput_.isPressed(), nowMs);
    }
    if (zeroInput_.isValid()) {
        btnZero_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
        btnZero_.reset(zeroInput_.isPressed(), nowMs);
    }

    // Emergency Stop (Pin setup + hardware IRAM ISR + debounced UI tracker)
    if (pins_.estop >= 0) {
        const auto estopPull = safetyCfg_.estopPullUp
            ? Stepper::Generic::Pin::PullMode::PullUp
            : Stepper::Generic::Pin::PullMode::PullDown;
        estopPin_ = std::make_unique<Stepper::ESP32::Pin>(
            static_cast<uint8_t>(pins_.estop),
            safetyCfg_.estopActiveLow,
            Stepper::Generic::Pin::IoMode::Input,
            estopPull);
    }
    estopDebouncer_.setDebounceMs(15);
    const bool estopInitial = estopPin_ ? estopPin_->isEnabled() : false;
    estopDebouncer_.reset(estopInitial, nowMs);
    if (estopPin_) {
        gpio_set_intr_type(static_cast<gpio_num_t>(pins_.estop), GPIO_INTR_ANYEDGE);
        gpio_isr_handler_add(static_cast<gpio_num_t>(pins_.estop), estopIsrHandler, this);
        gpio_intr_enable(static_cast<gpio_num_t>(pins_.estop));
    }

    // If E-Stop is already active on boot, trigger emergency stop immediately.
    if (estopInitial) {
        Stepper::ESP32::StopEventData data;
        data.targetId = Stepper::ESP32::StopEventData::ALL_TARGETS;
        Stepper::ESP32::stopEventPost(Stepper::ESP32::StopEventId::EMERGENCY_STOP_EVENT, data);
    }

    // Spindle-Running sensor (ESP32_ModularStepper::ESP32::Switch with async debounce)
    const auto spindlePull = safetyCfg_.spindleSensorPullUp
        ? Stepper::Generic::Pin::PullMode::PullUp
        : Stepper::Generic::Pin::PullMode::PullDown;
    spindleInput_ = makeSwitchInput(
        pins_.spindleRun,
        safetyCfg_.spindleSensorActiveLow,
        spindlePull,
        static_cast<uint32_t>(safetyCfg_.spindleDebounceMs) * 1000U);
    const bool spindleInitial = spindleInput_.isPressed();
    spindleRunning_.store(spindleInitial);
    lastSpindleRunning_ = spindleInitial;
    if (spindleInput_.sw) {
        spindleInput_.sw->registerCallback(
            Stepper::Generic::Switch::Edge::Both,
            Stepper::Generic::Switch::VoidCallback([this]() {
                if (spindleInput_.sw) {
                    spindleRunning_.store(spindleInput_.isPressed());
                }
            }));
    }

    // Tool-Length Probe using ESP32_ModularStepper::ESP32::Endstop
    const auto pull = probeCfg_.pullUp ? Stepper::Generic::Pin::PullMode::PullUp
                                        : Stepper::Generic::Pin::PullMode::PullDown;
    probePin_ = std::make_unique<Stepper::ESP32::Pin>(
        static_cast<uint8_t>(pins_.probe),
        probeCfg_.activeLow,
        Stepper::Generic::Pin::IoMode::Input,
        pull);
    probeEndstop_ = std::make_unique<Stepper::ESP32::Endstop>(*probePin_);
    probeEndstop_->setDebounceUs(probeCfg_.debounceMs * 1000U);
    probeEndstop_->registerCallback(Stepper::Generic::Endstop::Edge::Both,
        [this](Stepper::Generic::Endstop::Edge) {
            if (probeCallback_ && probeEndstop_) {
                probeCallback_(probeEndstop_->isTriggered());
            }
        });

    lastProbeTriggered_ = probeEndstop_->isTriggered();
    safetySnapshot_ = {};
    safetySnapshot_.estopActive = estopInitial;
    safetySnapshot_.probeTriggered = lastProbeTriggered_;
    safetySnapshot_.spindleRunning = spindleInitial;
    safetySnapshot_.btnEncoderSwPressed = btnEncoderSw_.isPressed();
    safetySnapshot_.btnAxisSwapPressed = axisSwapInput_.isValid() ? btnAxisSwap_.isPressed() : false;
    safetySnapshot_.btnZeroPressed = zeroInput_.isValid() ? btnZero_.isPressed() : false;
    initialized_ = true;
    return true;
}

void InputManager::shutdown() {
    if (!initialized_) {
        return;
    }
    initialized_ = false;

    if (pins_.estop >= 0) {
        const auto g = static_cast<gpio_num_t>(pins_.estop);
        gpio_intr_disable(g);
        gpio_isr_handler_remove(g);
    }
    estopPin_.reset();

    menuBackInput_.reset();
    axisSwapInput_.reset();
    zeroInput_.reset();
    spindleInput_.reset();
    spindleRunning_.store(false);
    lastSpindleRunning_ = false;

    encoder_.reset();

    if (probeEndstop_) {
        probeEndstop_->unregisterCallback();
        probeEndstop_.reset();
    }
    probePin_.reset();
    probeCallback_ = nullptr;
}

void InputManager::setProbeCallback(ProbeCallback callback) {
    probeCallback_ = std::move(callback);
}

void InputManager::setMenuHoldProgressEnabled(bool enabled) {
    btnMenuBack_.setHoldBehavior(menuExitHoldMs_, enabled);
}

void InputManager::poll(uint32_t nowMs, std::vector<InputEvent>& outEvents) {
    if (!initialized_) {
        return;
    }

    const int32_t clicks = encoder_ ? encoder_->encoder().consumeDelta() : 0;
    if (clicks != 0) {
        outEvents.push_back({InputEventType::EncoderDelta, ButtonId::EncoderSw, clicks, 0});
    }

    const bool encoderSwPressed = encoder_ ? encoder_->encoder().isButtonPressed() : false;
    btnEncoderSw_.update(encoderSwPressed, nowMs, outEvents);
    btnMenuBack_.update(menuBackInput_.isPressed(), nowMs, outEvents);
    if (axisSwapInput_.isValid()) {
        btnAxisSwap_.update(axisSwapInput_.isPressed(), nowMs, outEvents);
    }
    if (zeroInput_.isValid()) {
        btnZero_.update(zeroInput_.isPressed(), nowMs, outEvents);
    }
    safetySnapshot_.btnEncoderSwPressed = btnEncoderSw_.isPressed();
    safetySnapshot_.btnAxisSwapPressed = axisSwapInput_.isValid() ? btnAxisSwap_.isPressed() : false;
    safetySnapshot_.btnZeroPressed = zeroInput_.isValid() ? btnZero_.isPressed() : false;

    const bool estopRaw = estopPin_ ? estopPin_->isEnabled() : false;
    if (estopDebouncer_.update(estopRaw, nowMs)) {
        safetySnapshot_.estopActive = estopDebouncer_.state();
        outEvents.push_back({
            safetySnapshot_.estopActive ? InputEventType::EstopTriggered
                                        : InputEventType::EstopReleased,
            ButtonId::EncoderSw, 0, 0
        });
    }

    const bool spindleNow = spindleRunning_.load();
    if (spindleNow != lastSpindleRunning_) {
        lastSpindleRunning_ = spindleNow;
        safetySnapshot_.spindleRunning = spindleNow;
        outEvents.push_back({
            spindleNow ? InputEventType::SpindleStarted
                       : InputEventType::SpindleStopped,
            ButtonId::EncoderSw, 0, 0
        });
    }

    const bool probeNow = probeEndstop_ ? probeEndstop_->isTriggered() : false;
    if (probeNow != lastProbeTriggered_) {
        lastProbeTriggered_ = probeNow;
        safetySnapshot_.probeTriggered = probeNow;
        outEvents.push_back({
            probeNow ? InputEventType::ProbeTriggered : InputEventType::ProbeReleased,
            ButtonId::EncoderSw, 0, 0
        });
    }
}

InputManager::SwitchInput InputManager::makeSwitchInput(
    int8_t gpio,
    bool inverse,
    Stepper::Generic::Pin::PullMode pullMode,
    uint32_t debounceUs) {
    SwitchInput input;
    if (gpio < 0) {
        return input;
    }
    input.pin = std::make_unique<Stepper::ESP32::Pin>(
        static_cast<uint8_t>(gpio),
        inverse,
        Stepper::Generic::Pin::IoMode::Input,
        pullMode);
    input.sw = std::make_unique<Stepper::ESP32::Switch>(*input.pin);
    if (debounceUs > 0) {
        input.sw->setDebounceUs(debounceUs);
    }
    return input;
}

void IRAM_ATTR InputManager::estopIsrHandler(void* arg) {
    auto* self = static_cast<InputManager*>(arg);
    if (!self || !self->initialized_ || self->pins_.estop < 0) {
        return;
    }
    const int level = gpio_get_level(static_cast<gpio_num_t>(self->pins_.estop));
    const bool active = self->safetyCfg_.estopActiveLow ? (level == 0) : (level != 0);
    if (active) {
        Stepper::ESP32::StopEventData data;
        data.targetId = Stepper::ESP32::StopEventData::ALL_TARGETS;
        BaseType_t woken = pdFALSE;
        Stepper::ESP32::stopEventPostISR(
            Stepper::ESP32::StopEventId::EMERGENCY_STOP_EVENT, data, &woken);
        if (woken == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
