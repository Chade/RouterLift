#pragma once

#include <cstdint>
#include <vector>

namespace RouterLift {

/// Logical physical buttons managed by InputManager.
enum class ButtonId : uint8_t {
    EncoderSw = 0,
    MenuBack = 1,
    AxisSwap = 2,
    Zero = 3
};

/// Logical events emitted by InputManager for UI and Safety consumers.
enum class InputEventType : uint8_t {
    EncoderDelta = 0,
    ButtonShortPress,
    ButtonLongPress,
    ButtonHoldStart,
    ButtonHoldProgress,
    ButtonHoldCancel,
    EstopTriggered,
    EstopReleased,
    ProbeTriggered,
    ProbeReleased,
    SpindleStarted,
    SpindleStopped
};

struct InputEvent {
    InputEventType type;
    ButtonId button = ButtonId::EncoderSw;
    int32_t value = 0;       // Signed click delta for EncoderDelta
    uint8_t progressPct = 0; // 0..100 for ButtonHoldProgress
};

/// Current debounced state of safety & probing hardware inputs.
struct SafetyInputsSnapshot {
    bool estopActive = false;
    bool probeTriggered = false;
    bool spindleRunning = false;
    bool btnAxisSwapPressed = false;
    bool btnEncoderSwPressed = false;
    bool btnZeroPressed = false;
};

/// Settling-based digital input debouncer.
class DebouncedInput {
public:
    explicit DebouncedInput(uint32_t debounceMs = 20)
        : debounceMs_(debounceMs) {}

    void setDebounceMs(uint32_t debounceMs) { debounceMs_ = debounceMs; }

    void reset(bool initialActive, uint32_t nowMs = 0) {
        raw_ = initialActive;
        settled_ = initialActive;
        lastChangeMs_ = nowMs;
    }

    /// Updates debouncer with raw sample; returns true when settled state changes.
    bool update(bool rawActive, uint32_t nowMs) {
        if (rawActive != raw_) {
            raw_ = rawActive;
            lastChangeMs_ = nowMs;
            return false;
        }
        if (raw_ != settled_ && (nowMs - lastChangeMs_) >= debounceMs_) {
            settled_ = raw_;
            return true;
        }
        return false;
    }

    bool state() const { return settled_; }

private:
    uint32_t debounceMs_ = 20;
    bool raw_ = false;
    bool settled_ = false;
    uint32_t lastChangeMs_ = 0;
};

/// Tracks short presses, long presses, and optional hold-progress bars for a button.
class ButtonGestureTracker {
public:
    ButtonGestureTracker(ButtonId id,
                         uint32_t debounceMs = 20,
                         uint32_t holdDurationMs = 700,
                         bool emitHoldProgress = false,
                         uint32_t holdVisualDelayMs = 150)
        : id_(id),
          debouncer_(debounceMs),
          holdDurationMs_(holdDurationMs),
          emitHoldProgress_(emitHoldProgress),
          holdVisualDelayMs_(holdVisualDelayMs) {}

    void setHoldBehavior(uint32_t holdDurationMs,
                         bool emitHoldProgress,
                         uint32_t holdVisualDelayMs = 150) {
        holdDurationMs_ = holdDurationMs;
        emitHoldProgress_ = emitHoldProgress;
        holdVisualDelayMs_ = holdVisualDelayMs;
    }

    void reset(bool initialPressed, uint32_t nowMs = 0) {
        debouncer_.reset(initialPressed, nowMs);
        pressStartMs_ = nowMs;
        holdStarted_ = false;
        longPressFired_ = initialPressed;
        lastProgressPct_ = 0;
    }

    void update(bool rawPressed, uint32_t nowMs, std::vector<InputEvent>& outEvents) {
        const bool changed = debouncer_.update(rawPressed, nowMs);
        const bool pressed = debouncer_.state();

        if (changed) {
            if (pressed) {
                pressStartMs_ = nowMs;
                holdStarted_ = false;
                longPressFired_ = false;
                lastProgressPct_ = 0;
            } else {
                if (!longPressFired_) {
                    if (holdStarted_) {
                        outEvents.push_back({InputEventType::ButtonHoldCancel, id_, 0, 0});
                    } else {
                        outEvents.push_back({InputEventType::ButtonShortPress, id_, 0, 0});
                    }
                }
                holdStarted_ = false;
                longPressFired_ = false;
                lastProgressPct_ = 0;
            }
            return;
        }

        if (!pressed || longPressFired_ || holdDurationMs_ == 0) {
            return;
        }

        const uint32_t elapsed = nowMs - pressStartMs_;
        if (emitHoldProgress_ && elapsed >= holdVisualDelayMs_ && !holdStarted_) {
            holdStarted_ = true;
            outEvents.push_back({InputEventType::ButtonHoldStart, id_, 0, 0});
        }

        if (elapsed >= holdDurationMs_) {
            if (emitHoldProgress_ && lastProgressPct_ < 100) {
                lastProgressPct_ = 100;
                outEvents.push_back({InputEventType::ButtonHoldProgress, id_, 0, 100});
            }
            longPressFired_ = true;
            outEvents.push_back({InputEventType::ButtonLongPress, id_, 0, 100});
            return;
        }

        if (emitHoldProgress_ && holdStarted_) {
            const uint8_t pct = static_cast<uint8_t>((elapsed * 100U) / holdDurationMs_);
            if (pct >= lastProgressPct_ + 5U) {
                lastProgressPct_ = pct;
                outEvents.push_back({InputEventType::ButtonHoldProgress, id_, 0, pct});
            }
        }
    }

    bool isPressed() const { return debouncer_.state(); }

private:
    ButtonId id_;
    DebouncedInput debouncer_;
    uint32_t holdDurationMs_ = 700;
    bool emitHoldProgress_ = false;
    uint32_t holdVisualDelayMs_ = 150;
    uint32_t pressStartMs_ = 0;
    bool holdStarted_ = false;
    bool longPressFired_ = false;
    uint8_t lastProgressPct_ = 0;
};

/// 4-step Gray-code quadrature decoder returning signed detent clicks.
class QuadratureDecoder {
public:
    void reset(uint8_t initialAbState = 0) {
        prevState_ = initialAbState & 0x03U;
        accum_ = 0;
    }

    /// Processes a new 2-bit (A<<1 | B) sample; returns signed detent clicks (-1, 0, +1).
    int32_t update(uint8_t abState) {
        static constexpr int8_t kTransitionTable[16] = {
             0, -1, +1,  0,
            +1,  0,  0, -1,
            -1,  0,  0, +1,
             0, +1, -1,  0
        };
        const uint8_t curr = abState & 0x03U;
        const uint8_t idx = static_cast<uint8_t>((prevState_ << 2U) | curr);
        prevState_ = curr;
        accum_ += kTransitionTable[idx];

        const int32_t clicks = accum_ / 4;
        accum_ -= clicks * 4;
        return clicks;
    }

private:
    uint8_t prevState_ = 0;
    int32_t accum_ = 0;
};

} // namespace RouterLift
