#pragma once

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include <ESP32_ModularStepper.h>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "../storage/Types.hpp"
#include "InputTypes.hpp"

namespace RouterLift {

/// Hardware input manager handling rotary encoder, buttons, probe Endstop, spindle sensor, and E-Stop ISR.
class InputManager {
public:
    using ProbeCallback = std::function<void(bool triggered)>;

    InputManager() = default;
    ~InputManager();

    InputManager(const InputManager&) = delete;
    InputManager& operator=(const InputManager&) = delete;

    bool begin(const SystemConfig& cfg);
    void shutdown();

    /// Registers a fast callback invoked from the ESP32::Endstop debounce task on probe state changes.
    void setProbeCallback(ProbeCallback callback);

    /// Drains encoder clicks and polls buttons & safety inputs, appending InputEvents.
    void poll(uint32_t nowMs, std::vector<InputEvent>& outEvents);

    SafetyInputsSnapshot safetySnapshot() const { return safetySnapshot_; }

    /// Enables or disables the MenuBack hold-progress bar gesture mode.
    void setMenuHoldProgressEnabled(bool enabled);

private:
    struct SwitchInput {
        std::unique_ptr<Stepper::ESP32::Pin> pin;
        std::unique_ptr<Stepper::ESP32::Switch> sw;

        bool isValid() const { return pin != nullptr && sw != nullptr; }
        bool isPressed() const { return sw ? sw->isPressed() : false; }
        void reset() {
            if (sw) {
                sw->unregisterCallback();
                sw.reset();
            }
            pin.reset();
        }
    };

    static SwitchInput makeSwitchInput(int8_t gpio,
                                       bool inverse,
                                       Stepper::Generic::Pin::PullMode pullMode,
                                       uint32_t debounceUs = 0);
    static void IRAM_ATTR estopIsrHandler(void* arg);

    bool initialized_ = false;
    uint32_t menuExitHoldMs_ = 700;
    PinMapConfig pins_ {};
    SafetyConfig safetyCfg_ {};
    ProbeConfig probeCfg_ {};

    std::unique_ptr<Stepper::ESP32::QuadratureEncoderAssembly> encoder_;

    ButtonGestureTracker btnEncoderSw_ {ButtonId::EncoderSw, 20, 700, false};
    ButtonGestureTracker btnMenuBack_ {ButtonId::MenuBack, 20, 700, true};
    ButtonGestureTracker btnAxisSwap_ {ButtonId::AxisSwap, 20, 700, false};
    ButtonGestureTracker btnZero_ {ButtonId::Zero, 20, 700, false};

    DebouncedInput estopDebouncer_ {15};
    std::atomic<bool> spindleRunning_ {false};
    bool lastSpindleRunning_ = false;
    bool lastProbeTriggered_ = false;
    SafetyInputsSnapshot safetySnapshot_ {};

    SwitchInput menuBackInput_;
    SwitchInput axisSwapInput_;
    SwitchInput zeroInput_;
    SwitchInput spindleInput_;
    std::unique_ptr<Stepper::ESP32::Pin> estopPin_;
    std::unique_ptr<Stepper::ESP32::Pin> probePin_;
    std::unique_ptr<Stepper::ESP32::Endstop> probeEndstop_;
    ProbeCallback probeCallback_;
};

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
