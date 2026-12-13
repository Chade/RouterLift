#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)

#include "U8g2Display.hpp"

#include <Wire.h>

namespace RouterLift {

bool U8g2Display::begin(const PinMapConfig& pins) {
    if (pins.oledSda < 0 || pins.oledScl < 0) {
        ready_ = false;
        return false;
    }

    Wire.begin(pins.oledSda, pins.oledScl);
    Wire.setClock(400000);

    ready_ = u8g2_.begin();
    if (ready_) {
        u8g2_.setFontPosTop();
        u8g2_.setFontMode(1);
    }
    return ready_;
}

const uint8_t* U8g2Display::fontFor(FontSize size) {
    switch (size) {
        case FontSize::Small:  return u8g2_font_6x10_tf;
        case FontSize::Medium: return u8g2_font_7x14B_tf;
        case FontSize::Large:  return u8g2_font_10x20_tf;
    }
    return u8g2_font_6x10_tf;
}

uint16_t U8g2Display::lineHeight(FontSize size) const {
    switch (size) {
        case FontSize::Small:  return 10;
        case FontSize::Medium: return 14;
        case FontSize::Large:  return 20;
    }
    return 10;
}

uint16_t U8g2Display::textWidth(FontSize size, const char* text) const {
    if (!ready_ || text == nullptr) {
        return 0;
    }
    u8g2_.setFont(fontFor(size));
    return static_cast<uint16_t>(u8g2_.getStrWidth(text));
}

void U8g2Display::clear() {
    if (ready_) {
        u8g2_.clearBuffer();
    }
}

void U8g2Display::setDrawColor(uint8_t color) {
    if (ready_) {
        u8g2_.setDrawColor(color);
    }
}

void U8g2Display::drawText(int16_t x, int16_t yTop, FontSize size, const char* text) {
    if (!ready_ || text == nullptr) {
        return;
    }
    u8g2_.setFont(fontFor(size));
    u8g2_.setFontPosTop();
    u8g2_.setFontMode(1); // Transparent glyph background so XOR color (2) works over filled boxes
    u8g2_.drawStr(x, yTop, text);
}

void U8g2Display::drawHLine(int16_t x, int16_t y, int16_t w) {
    if (ready_ && w > 0) {
        u8g2_.drawHLine(x, y, w);
    }
}

void U8g2Display::drawFrame(int16_t x, int16_t y, int16_t w, int16_t h) {
    if (ready_ && w > 0 && h > 0) {
        u8g2_.drawFrame(x, y, w, h);
    }
}

void U8g2Display::drawBox(int16_t x, int16_t y, int16_t w, int16_t h) {
    if (ready_ && w > 0 && h > 0) {
        u8g2_.drawBox(x, y, w, h);
    }
}

void U8g2Display::drawXbm(int16_t x, int16_t y, uint16_t w, uint16_t h, const uint8_t* bits) {
    if (ready_ && bits != nullptr && w > 0 && h > 0) {
        u8g2_.setBitmapMode(1); // Transparent background so color 0/1 renders cleanly on filled tiles
        u8g2_.drawXBM(x, y, w, h, bits);
    }
}

void U8g2Display::sendBuffer() {
    if (ready_) {
        u8g2_.sendBuffer();
    }
}

} // namespace RouterLift

#endif // ESP32 || ARDUINO_ARCH_ESP32
