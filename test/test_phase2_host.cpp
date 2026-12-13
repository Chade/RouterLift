#include <cstdint>
#include <cstdio>
#include <vector>

#include "hal/AxisHelpers.hpp"
#include "hal/IndicatorTypes.hpp"
#include "hal/InputTypes.hpp"
#include "storage/Types.hpp"

using namespace RouterLift;

namespace {

int gTestsRun = 0;
int gTestsFailed = 0;

#define ASSERT_TRUE(cond)                                                     \
    do {                                                                      \
        ++gTestsRun;                                                          \
        if (!(cond)) {                                                        \
            ++gTestsFailed;                                                   \
            std::printf("FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);     \
        }                                                                     \
    } while (0)

#define ASSERT_FALSE(cond) ASSERT_TRUE(!(cond))
#define ASSERT_EQ(a, b) ASSERT_TRUE((a) == (b))

void testDebouncedInput() {
    DebouncedInput debouncer(20);
    debouncer.reset(false, 0);
    ASSERT_FALSE(debouncer.state());

    // Short glitch < 20ms does not change settled state
    ASSERT_FALSE(debouncer.update(true, 5));
    ASSERT_FALSE(debouncer.update(true, 15));
    ASSERT_FALSE(debouncer.update(false, 18));
    ASSERT_FALSE(debouncer.state());

    // Stable high for >= 20ms settles to true
    ASSERT_FALSE(debouncer.update(true, 100));
    ASSERT_FALSE(debouncer.update(true, 119));
    ASSERT_TRUE(debouncer.update(true, 120));
    ASSERT_TRUE(debouncer.state());

    // No duplicate change event while staying true
    ASSERT_FALSE(debouncer.update(true, 150));
}

void testButtonGestures() {
    std::vector<InputEvent> events;

    // 1. Short press (< holdDuration) without visual hold progress
    ButtonGestureTracker btn(ButtonId::EncoderSw, 20, 700, false);
    btn.reset(false, 0);
    btn.update(true, 10, events);
    btn.update(true, 30, events);  // settled pressed at t=30
    btn.update(true, 200, events); // still held < 700ms
    btn.update(false, 220, events);
    btn.update(false, 240, events); // settled released -> ShortPress
    ASSERT_EQ(events.size(), 1u);
    ASSERT_EQ(events[0].type, InputEventType::ButtonShortPress);
    ASSERT_EQ(events[0].button, ButtonId::EncoderSw);

    // 2. MenuBack hold progress + early release cancel (must NOT fire ShortPress)
    events.clear();
    ButtonGestureTracker menuBtn(ButtonId::MenuBack, 20, 700, true, 150);
    menuBtn.reset(false, 0);
    menuBtn.update(true, 100, events);
    menuBtn.update(true, 120, events); // pressStart = 120
    menuBtn.update(true, 280, events); // elapsed 160 >= 150 -> HoldStart + progress
    menuBtn.update(true, 470, events); // elapsed 350 -> 50%
    menuBtn.update(false, 500, events);
    menuBtn.update(false, 520, events); // released early -> HoldCancel
    ASSERT_TRUE(events.size() >= 3u);
    ASSERT_EQ(events.front().type, InputEventType::ButtonHoldStart);
    ASSERT_EQ(events.back().type, InputEventType::ButtonHoldCancel);
    for (const auto& ev : events) {
        ASSERT_TRUE(ev.type != InputEventType::ButtonShortPress);
        ASSERT_TRUE(ev.type != InputEventType::ButtonLongPress);
    }

    // 3. Full long press completion (0..100% + ButtonLongPress)
    events.clear();
    menuBtn.update(true, 1000, events);
    menuBtn.update(true, 1020, events); // pressStart = 1020
    menuBtn.update(true, 1200, events);
    menuBtn.update(true, 1720, events); // elapsed 700 -> LongPress
    menuBtn.update(false, 1800, events);
    menuBtn.update(false, 1820, events); // release after LongPress emits nothing more
    bool sawLong = false;
    bool saw100 = false;
    for (const auto& ev : events) {
        if (ev.type == InputEventType::ButtonHoldProgress && ev.progressPct == 100) saw100 = true;
        if (ev.type == InputEventType::ButtonLongPress) sawLong = true;
        ASSERT_TRUE(ev.type != InputEventType::ButtonShortPress);
    }
    ASSERT_TRUE(saw100);
    ASSERT_TRUE(sawLong);
}

void testQuadratureDecoder() {
    QuadratureDecoder dec;
    dec.reset(0b00);

    // One full CW detent (00 -> 10 -> 11 -> 01 -> 00) -> +1
    ASSERT_EQ(dec.update(0b10), 0);
    ASSERT_EQ(dec.update(0b11), 0);
    ASSERT_EQ(dec.update(0b01), 0);
    ASSERT_EQ(dec.update(0b00), 1);

    // One full CCW detent (00 -> 01 -> 11 -> 10 -> 00) -> -1
    ASSERT_EQ(dec.update(0b01), 0);
    ASSERT_EQ(dec.update(0b11), 0);
    ASSERT_EQ(dec.update(0b10), 0);
    ASSERT_EQ(dec.update(0b00), -1);

    // Bounce back and forth on one edge produces 0 clicks
    ASSERT_EQ(dec.update(0b10), 0);
    ASSERT_EQ(dec.update(0b00), 0);
    ASSERT_EQ(dec.update(0b10), 0);
    ASSERT_EQ(dec.update(0b00), 0);
}

void testIndicatorPatterns() {
    IndicatorConfig cfg;
    cfg.brightnessPct = 80; // maxDuty = 204
    cfg.blinkSlowMs = 600;
    cfg.blinkFastMs = 200;

    ASSERT_EQ(evaluateLedDuty(LedPattern::Off, 100, cfg), 0);
    ASSERT_EQ(evaluateLedDuty(LedPattern::SolidOn, 100, cfg), 204);

    ASSERT_EQ(evaluateLedDuty(LedPattern::SlowBlink, 0, cfg), 204);
    ASSERT_EQ(evaluateLedDuty(LedPattern::SlowBlink, 300, cfg), 0);
    ASSERT_EQ(evaluateLedDuty(LedPattern::FastBlink, 50, cfg), 204);
    ASSERT_EQ(evaluateLedDuty(LedPattern::FastBlink, 150, cfg), 0);

    // Pulse varies smoothly between 15% and 100% of maxDuty
    const uint8_t pLow = evaluateLedDuty(LedPattern::Pulse, 0, cfg);
    const uint8_t pMid = evaluateLedDuty(LedPattern::Pulse, 300, cfg);
    const uint8_t pPeak = evaluateLedDuty(LedPattern::Pulse, 600, cfg);
    ASSERT_TRUE(pLow < pMid && pMid < pPeak);
    ASSERT_EQ(pPeak, 204);
}

void testAxisHelpers() {
    ASSERT_EQ(clampHomingBackoffMm(0.0f), 0.0f);
    ASSERT_EQ(clampHomingBackoffMm(-2.0f), 0.0f);
    ASSERT_EQ(clampHomingBackoffMm(2.5f), 2.5f);

    ASSERT_TRUE(isZeroRelativeDistance(0.0f));
    ASSERT_TRUE(isZeroRelativeDistance(1e-8f));
    ASSERT_FALSE(isZeroRelativeDistance(0.1f));

    PinMapConfig pins;
    ASSERT_TRUE(usesSharedEnablePin(pins)); // Default shares GPIO6
    pins.fenceEnable = 18;
    ASSERT_FALSE(usesSharedEnablePin(pins)); // 6 != 18
    pins.liftEnable = PIN_UNASSIGNED;
    pins.fenceEnable = PIN_UNASSIGNED;
    ASSERT_FALSE(usesSharedEnablePin(pins));

    // normalizeMaxZeroRange: MinThenMax result -> max == 0.0, min == -travel, pos == -backoff
    const auto r1 = normalizeMaxZeroRange(0.0f, 112.5f, 110.5f);
    ASSERT_EQ(r1.minMm, -112.5f);
    ASSERT_EQ(r1.maxMm, 0.0f);
    ASSERT_EQ(r1.posMm, -2.0f);

    const auto r2 = normalizeMaxZeroRange(-50.0f, 70.0f, 68.0f);
    ASSERT_EQ(r2.minMm, -120.0f);
    ASSERT_EQ(r2.maxMm, 0.0f);
    ASSERT_EQ(r2.posMm, -2.0f);

    const auto r3 = normalizeMaxZeroRange(-112.5f, 0.0f, -110.5f);
    ASSERT_EQ(r3.minMm, -112.5f);
    ASSERT_EQ(r3.maxMm, 0.0f);
    ASSERT_EQ(r3.posMm, -110.5f);
}

} // namespace

int main() {
    testDebouncedInput();
    testButtonGestures();
    testQuadratureDecoder();
    testIndicatorPatterns();
    testAxisHelpers();

    std::printf("Phase 2 host tests: %d run, %d failed\n", gTestsRun, gTestsFailed);
    return (gTestsFailed == 0) ? 0 : 1;
}
