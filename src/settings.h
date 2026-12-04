#pragma once
#include <Arduino.h>
#include "config.h"

// User settings, kept in the internal flash (/settings), written only when an edit is confirmed.
struct Settings {
    uint8_t rotation = TFT_ROTATION; // 0..3, ST7789 setRotation value
    uint8_t timeoutIdx = 1;          // index into kTimeoutMs
    bool fixLed = true;              // blink the LED while there is a GPS fix
};

extern Settings g_settings;
extern const uint32_t kTimeoutMs[4]; // 10 s, 30 s, 60 s, never (0)

void settingsLoad();
void settingsSave();
