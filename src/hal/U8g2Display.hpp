#pragma once

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include <U8g2lib.h>
#include <cstdint>

#include "../storage/Types.hpp"
#include "../ui/IDisplayCanvas.hpp"

namespace RouterLift {

/// Hardware I2C U8g2 adapter for a 128x64 SSD1309 OLED display.
class U8g2Display : public IDisplayCanvas {
public:
    bool begin(const PinMapConfig& pins);

    uint16_t width() const override { return 128; }
    uint16_t height() const override { return 64; }
    uint16_t lineHeight(FontSize size) const override;
    uint16_t textWidth(FontSize size, const char* text) const override;

    void clear() override;
    void setDrawColor(uint8_t color) override;
    void drawText(int16_t x, int16_t yTop, FontSize size, const char* text) override;
    void drawHLine(int16_t x, int16_t y, int16_t w) override;
    void drawFrame(int16_t x, int16_t y, int16_t w, int16_t h) override;
    void drawBox(int16_t x, int16_t y, int16_t w, int16_t h) override;
    void drawXbm(int16_t x, int16_t y, uint16_t w, uint16_t h, const uint8_t* bits) override;
    void sendBuffer() override;

private:
    static const uint8_t* fontFor(FontSize size);

    mutable U8G2_SSD1309_128X64_NONAME0_F_HW_I2C u8g2_ {U8G2_R0, U8X8_PIN_NONE};
    bool ready_ = false;
};

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
