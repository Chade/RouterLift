#pragma once

#include <cstdint>

namespace RouterLift {

/// Logical font tiers mapped to physical display fonts by IDisplayCanvas implementations.
enum class FontSize : uint8_t {
    Small = 0,
    Medium = 1,
    Large = 2
};

/// Resolution-independent monochrome display canvas interface for UiEngine.
class IDisplayCanvas {
public:
    virtual ~IDisplayCanvas() = default;

    virtual uint16_t width() const = 0;
    virtual uint16_t height() const = 0;
    virtual uint16_t lineHeight(FontSize size) const = 0;
    virtual uint16_t textWidth(FontSize size, const char* text) const = 0;

    virtual void clear() = 0;
    /// Color: 0 = clear/black, 1 = set/white, 2 = XOR/invert (for progress bars over text).
    virtual void setDrawColor(uint8_t color) = 0;
    virtual void drawText(int16_t x, int16_t yTop, FontSize size, const char* text) = 0;
    virtual void drawHLine(int16_t x, int16_t y, int16_t w) = 0;
    virtual void drawFrame(int16_t x, int16_t y, int16_t w, int16_t h) = 0;
    virtual void drawBox(int16_t x, int16_t y, int16_t w, int16_t h) = 0;
    /// Draws a 1-bit XBM bitmap (LSB-first per byte, row-major) in the active draw color (transparent background).
    virtual void drawXbm(int16_t x, int16_t y, uint16_t w, uint16_t h, const uint8_t* bits) = 0;
    virtual void sendBuffer() = 0;
};

} // namespace RouterLift
