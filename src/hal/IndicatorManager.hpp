#pragma once

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include <ESP32_ModularStepper.h>
#include <array>
#include <cstdint>
#include <memory>

#include "../storage/Types.hpp"
#include "IndicatorTypes.hpp"

namespace RouterLift {

/// Drives pushbutton and status LEDs (via LEDC PWM or digital GPIO) plus optional onboard WS2812 RGB LED.
class IndicatorManager {
public:
    IndicatorManager() = default;
    ~IndicatorManager();

    IndicatorManager(const IndicatorManager&) = delete;
    IndicatorManager& operator=(const IndicatorManager&) = delete;

    bool begin(const SystemConfig& cfg);
    void shutdown();

    void setPattern(LedId id, LedPattern pattern);
    LedPattern pattern(LedId id) const;

    void setRgbColor(RgbColor color);
    void update(uint32_t nowMs);

private:
    void writeChannel(size_t idx, uint8_t duty);
    void writeRgb(RgbColor color);

    bool initialized_ = false;
    IndicatorConfig cfg_ {};
    int8_t rgbPin_ = PIN_UNASSIGNED;
    RgbColor rgbColor_ {};
    bool rgbDirty_ = false;

    struct Channel {
        int8_t pin = PIN_UNASSIGNED;
        bool pwmAttached = false;
        std::unique_ptr<Stepper::ESP32::Pin> digitalPin;
        LedPattern pattern = LedPattern::Off;
        uint8_t lastDuty = 255;
    };

    std::array<Channel, static_cast<size_t>(LedId::Count)> channels_ {};
};

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
