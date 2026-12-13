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

    // Encoder A/B
    pinMode(pins_.encoderA, INPUT_PULLUP);
    pinMode(pins_.encoderB, INPUT_PULLUP);
    encoderClicks_.store(0, std::memory_order_relaxed);
    encoderDecoder_.reset(readEncoderAbState());

    gpio_set_intr_type(static_cast<gpio_num_t>(pins_.encoderA), GPIO_INTR_ANYEDGE);
    gpio_set_intr_type(static_cast<gpio_num_t>(pins_.encoderB), GPIO_INTR_ANYEDGE);
    gpio_isr_handler_add(static_cast<gpio_num_t>(pins_.encoderA), encoderIsrHandler, this);
    gpio_isr_handler_add(static_cast<gpio_num_t>(pins_.encoderB), encoderIsrHandler, this);
    gpio_intr_enable(static_cast<gpio_num_t>(pins_.encoderA));
    gpio_intr_enable(static_cast<gpio_num_t>(pins_.encoderB));

    // Pushbuttons (active-low with internal pull-ups)
    const uint32_t nowMs = millis();
    pinMode(pins_.encoderSw, INPUT_PULLUP);
    pinMode(pins_.btnMenuBack, INPUT_PULLUP);
    btnEncoderSw_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
    btnEncoderSw_.reset(readPinActive(pins_.encoderSw, true), nowMs);
    btnMenuBack_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
    btnMenuBack_.reset(readPinActive(pins_.btnMenuBack, true), nowMs);

    if (pins_.btnAxisSwap >= 0) {
        pinMode(pins_.btnAxisSwap, INPUT_PULLUP);
        btnAxisSwap_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
        btnAxisSwap_.reset(readPinActive(pins_.btnAxisSwap, true), nowMs);
    }
    if (pins_.btnZero >= 0) {
        pinMode(pins_.btnZero, INPUT_PULLUP);
        btnZero_.setHoldBehavior(cfg.ui.menuExitHoldMs, false);
        btnZero_.reset(readPinActive(pins_.btnZero, true), nowMs);
    }

    // Emergency Stop (hardware ISR + debounced UI tracker)
    pinMode(pins_.estop, safetyCfg_.estopPullUp ? INPUT_PULLUP : INPUT_PULLDOWN);
    estopDebouncer_.setDebounceMs(15);
    const bool estopInitial = readPinActive(pins_.estop, safetyCfg_.estopActiveLow);
    estopDebouncer_.reset(estopInitial, nowMs);
    gpio_set_intr_type(static_cast<gpio_num_t>(pins_.estop), GPIO_INTR_ANYEDGE);
    gpio_isr_handler_add(static_cast<gpio_num_t>(pins_.estop), estopIsrHandler, this);
    gpio_intr_enable(static_cast<gpio_num_t>(pins_.estop));

    // If E-Stop is already active on boot, trigger emergency stop immediately.
    if (estopInitial) {
        Stepper::ESP32::StopEventData data;
        data.targetId = Stepper::ESP32::StopEventData::ALL_TARGETS;
        Stepper::ESP32::stopEventPost(Stepper::ESP32::StopEventId::EMERGENCY_STOP_EVENT, data);
    }

    // Spindle-Running sensor
    pinMode(pins_.spindleRun, safetyCfg_.spindleSensorPullUp ? INPUT_PULLUP : INPUT_PULLDOWN);
    spindleDebouncer_.setDebounceMs(safetyCfg_.spindleDebounceMs);
    const bool spindleInitial = readPinActive(pins_.spindleRun, safetyCfg_.spindleSensorActiveLow);
    spindleDebouncer_.reset(spindleInitial, nowMs);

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
    safetySnapshot_.btnAxisSwapPressed = (pins_.btnAxisSwap >= 0) ? btnAxisSwap_.isPressed() : false;
    safetySnapshot_.btnZeroPressed = (pins_.btnZero >= 0) ? btnZero_.isPressed() : false;
    initialized_ = true;
    return true;
}

void InputManager::shutdown() {
    if (!initialized_) {
        return;
    }
    initialized_ = false;

    const int8_t isrPins[] = {pins_.encoderA, pins_.encoderB, pins_.estop};
    for (int8_t pin : isrPins) {
        if (pin >= 0) {
            const auto g = static_cast<gpio_num_t>(pin);
            gpio_intr_disable(g);
            gpio_isr_handler_remove(g);
        }
    }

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

    const int32_t clicks = encoderClicks_.exchange(0, std::memory_order_acq_rel);
    if (clicks != 0) {
        outEvents.push_back({InputEventType::EncoderDelta, ButtonId::EncoderSw, clicks, 0});
    }

    btnEncoderSw_.update(readPinActive(pins_.encoderSw, true), nowMs, outEvents);
    btnMenuBack_.update(readPinActive(pins_.btnMenuBack, true), nowMs, outEvents);
    if (pins_.btnAxisSwap >= 0) {
        btnAxisSwap_.update(readPinActive(pins_.btnAxisSwap, true), nowMs, outEvents);
    }
    if (pins_.btnZero >= 0) {
        btnZero_.update(readPinActive(pins_.btnZero, true), nowMs, outEvents);
    }
    safetySnapshot_.btnEncoderSwPressed = btnEncoderSw_.isPressed();
    safetySnapshot_.btnAxisSwapPressed = (pins_.btnAxisSwap >= 0) ? btnAxisSwap_.isPressed() : false;
    safetySnapshot_.btnZeroPressed = (pins_.btnZero >= 0) ? btnZero_.isPressed() : false;

    if (estopDebouncer_.update(readPinActive(pins_.estop, safetyCfg_.estopActiveLow), nowMs)) {
        safetySnapshot_.estopActive = estopDebouncer_.state();
        outEvents.push_back({
            safetySnapshot_.estopActive ? InputEventType::EstopTriggered
                                        : InputEventType::EstopReleased,
            ButtonId::EncoderSw, 0, 0
        });
    }

    if (spindleDebouncer_.update(readPinActive(pins_.spindleRun, safetyCfg_.spindleSensorActiveLow), nowMs)) {
        safetySnapshot_.spindleRunning = spindleDebouncer_.state();
        outEvents.push_back({
            safetySnapshot_.spindleRunning ? InputEventType::SpindleStarted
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

bool InputManager::readPinActive(int8_t gpio, bool activeLow) const {
    if (gpio < 0) {
        return false;
    }
    const int level = gpio_get_level(static_cast<gpio_num_t>(gpio));
    return activeLow ? (level == 0) : (level != 0);
}

uint8_t InputManager::readEncoderAbState() const {
    const uint8_t a = gpio_get_level(static_cast<gpio_num_t>(pins_.encoderA)) ? 1U : 0U;
    const uint8_t b = gpio_get_level(static_cast<gpio_num_t>(pins_.encoderB)) ? 1U : 0U;
    return static_cast<uint8_t>((a << 1U) | b);
}

void IRAM_ATTR InputManager::encoderIsrHandler(void* arg) {
    auto* self = static_cast<InputManager*>(arg);
    if (!self || !self->initialized_) {
        return;
    }
    const int32_t clicks = self->encoderDecoder_.update(self->readEncoderAbState());
    if (clicks != 0) {
        self->encoderClicks_.fetch_add(clicks, std::memory_order_acq_rel);
    }
}

void IRAM_ATTR InputManager::estopIsrHandler(void* arg) {
    auto* self = static_cast<InputManager*>(arg);
    if (!self || !self->initialized_) {
        return;
    }
    if (self->readPinActive(self->pins_.estop, self->safetyCfg_.estopActiveLow)) {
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
