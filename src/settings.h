#pragma once
#include <Arduino.h>
#include "config.h"
#include "geo.h"

// User settings, kept in the internal flash (/settings), written only when an edit is confirmed.
struct Settings {
    uint8_t rotation = TFT_ROTATION; // 0..3, ST7789 setRotation value
    uint8_t timeoutIdx = 1;          // index into kTimeoutMs
    bool fixLed = true;              // blink the LED while there is a GPS fix
    uint8_t brightIdx = 3;           // index into kBrightPct
    bool night = false;              // red night palette
    uint8_t coordFmt = CF_DD;        // CoordFormat
    uint8_t tzIdx = 14;              // index into kTzQuarter (14 = UTC)
    uint8_t speedIdx = 0;            // index into kSpeedLimitKmh (0 = off)
    uint8_t rateIdx = 0;             // index into kRateHz
    bool lowBatOff = true;           // power off automatically on an empty battery
    bool blePin = true;              // BLE needs pairing with a PIN shown on the screen
    bool trackLog = true;            // record the track while moving
};

extern Settings g_settings;

static const uint32_t kTimeoutMs[4] = {10000, 30000, 60000, 0};  // 10 s, 30 s, 60 s, never
static const uint8_t kBrightPct[4] = {25, 50, 75, 100};
static const int8_t kTzQuarter[] = {-48, -44, -40, -38, -36, -32, -28, -24, -20, -16, -14, -12, -8, -4, 0, 4, 8, 12, 14,
                                    16, 18, 20, 22, 23, 24, 26, 28, 32, 35, 36, 38, 40, 42, 44, 48, 51, 52, 56}; // quarter hours
static const uint8_t kTzCount = sizeof(kTzQuarter);
static const uint16_t kSpeedLimitKmh[] = {0, 30, 50, 70, 90, 110, 130};  // 0 = off
static const uint8_t kSpeedLimitCount = sizeof(kSpeedLimitKmh) / sizeof(kSpeedLimitKmh[0]);
static const uint8_t kRateHz[3] = {1, 5, 10};

void settingsLoad();
void settingsSave();
