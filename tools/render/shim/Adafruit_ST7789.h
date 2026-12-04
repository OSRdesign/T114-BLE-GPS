// Mock panel: "drawRGBBitmap" hands the finished frame to the renderer.
#pragma once
#include <stdint.h>
#include "SPI.h"
void render_capture(const uint16_t *px, int w, int h);
class Adafruit_ST7789 {
public:
    Adafruit_ST7789(SPIClass *, int8_t, int8_t, int8_t) {}
    void init(uint16_t, uint16_t) {}
    void setSPISpeed(uint32_t) {}
    void setRotation(uint8_t) {}
    void fillScreen(uint16_t) {}
    void drawRGBBitmap(int16_t, int16_t, uint16_t *b, int16_t w, int16_t h) { render_capture(b, w, h); }
};
