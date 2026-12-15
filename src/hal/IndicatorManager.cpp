#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include "IndicatorManager.hpp"

#include <Arduino.h>

namespace RouterLift {

namespace {
constexpr uint32_t kLedcFreqHz = 5000;
constexpr uint8_t kLedcResBits = 8;
} // namespace

IndicatorManager::~IndicatorManager() {
    shutdown();
}

bool IndicatorManager::begin(const SystemConfig& cfg) {
    shutdown();

    cfg_ = cfg.indicators;
    rgbPin_ = cfg.pins.ledOnboardRgb;

    const int8_t pins[static_cast<size_t>(LedId::Count)] = {
        cfg.pins.ledMenuBack,
        cfg.pins.ledAxisSwap,
        cfg.pins.ledStatus,
        cfg.pins.ledStatusFault,
        cfg.pins.ledZero
    };

    for (size_t i = 0; i < channels_.size(); ++i) {
        channels_[i].pin = pins[i];
        channels_[i].pattern = LedPattern::Off;
        channels_[i].pwmAttached = false;
        channels_[i].digitalPin.reset();
        channels_[i].lastDuty = 255;

        if (pins[i] < 0) {
            continue;
        }
        const uint8_t gpio = static_cast<uint8_t>(pins[i]);
        if (cfg_.pwmEnabled) {
            channels_[i].pwmAttached = ledcAttach(gpio, kLedcFreqHz, kLedcResBits);
        }
        if (!channels_[i].pwmAttached) {
            channels_[i].digitalPin = std::make_unique<Stepper::ESP32::Pin>(
                gpio,
                !cfg_.activeHigh,
                Stepper::Generic::Pin::IoMode::Output,
                Stepper::Generic::Pin::PullMode::Floating);
        }
        writeChannel(i, 0);
    }

    rgbColor_ = {0, 0, 0};
    rgbDirty_ = (rgbPin_ >= 0);
    initialized_ = true;
    update(millis());
    return true;
}

void IndicatorManager::shutdown() {
    if (!initialized_) {
        return;
    }
    initialized_ = false;

    for (size_t i = 0; i < channels_.size(); ++i) {
        if (channels_[i].pin < 0) {
            continue;
        }
        writeChannel(i, 0);
        if (channels_[i].pwmAttached) {
            ledcDetach(static_cast<uint8_t>(channels_[i].pin));
            channels_[i].pwmAttached = false;
        }
        channels_[i].digitalPin.reset();
        channels_[i].pin = PIN_UNASSIGNED;
    }

    if (rgbPin_ >= 0) {
        writeRgb({0, 0, 0});
        rgbPin_ = PIN_UNASSIGNED;
    }
}

void IndicatorManager::setPattern(LedId id, LedPattern pattern) {
    const size_t idx = static_cast<size_t>(id);
    if (idx >= channels_.size()) {
        return;
    }
    channels_[idx].pattern = pattern;
}

LedPattern IndicatorManager::pattern(LedId id) const {
    const size_t idx = static_cast<size_t>(id);
    if (idx >= channels_.size()) {
        return LedPattern::Off;
    }
    return channels_[idx].pattern;
}

void IndicatorManager::setRgbColor(RgbColor color) {
    if (color.r != rgbColor_.r || color.g != rgbColor_.g || color.b != rgbColor_.b) {
        rgbColor_ = color;
        rgbDirty_ = true;
    }
}

void IndicatorManager::update(uint32_t nowMs) {
    if (!initialized_) {
        return;
    }
    for (size_t i = 0; i < channels_.size(); ++i) {
        if (channels_[i].pin < 0) {
            continue;
        }
        const uint8_t duty = evaluateLedDuty(channels_[i].pattern, nowMs, cfg_);
        if (duty != channels_[i].lastDuty) {
            writeChannel(i, duty);
        }
    }
    if (rgbDirty_ && rgbPin_ >= 0) {
        writeRgb(rgbColor_);
        rgbDirty_ = false;
    }
}

void IndicatorManager::writeChannel(size_t idx, uint8_t duty) {
    channels_[idx].lastDuty = duty;
    const uint8_t gpio = static_cast<uint8_t>(channels_[idx].pin);
    if (channels_[idx].pwmAttached) {
        const uint8_t hwDuty = cfg_.activeHigh ? duty : static_cast<uint8_t>(255U - duty);
        ledcWrite(gpio, hwDuty);
    } else if (channels_[idx].digitalPin) {
        const bool on = (duty >= 128U);
        if (on) {
            channels_[idx].digitalPin->enable();
        } else {
            channels_[idx].digitalPin->disable();
        }
    }
}

void IndicatorManager::writeRgb(RgbColor color) {
    if (rgbPin_ < 0) {
        return;
    }
    const uint8_t pct = std::min<uint8_t>(cfg_.brightnessPct, 100);
    const uint8_t r = static_cast<uint8_t>((static_cast<uint16_t>(color.r) * pct) / 100U);
    const uint8_t g = static_cast<uint8_t>((static_cast<uint16_t>(color.g) * pct) / 100U);
    const uint8_t b = static_cast<uint8_t>((static_cast<uint16_t>(color.b) * pct) / 100U);
    rgbLedWrite(static_cast<uint8_t>(rgbPin_), r, g, b);
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
