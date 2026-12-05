#include "settings.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

using namespace Adafruit_LittleFS_Namespace;

Settings g_settings;

static const char *FILE_NAME = "/settings";
static const uint8_t MAGIC_V1 = 0xA5; // rotation, timeout, fixLed
static const uint8_t MAGIC_V2 = 0xA6; // + brightness, night, coordinates, time zone, speed alarm, GPS rate, low battery
static const uint8_t MAGIC_V3 = 0xA7; // + BLE PIN
static const uint8_t MAGIC_V4 = 0xA8; // + track log

void settingsLoad()
{
    InternalFS.begin();
    File f(InternalFS);
    if (!f.open(FILE_NAME, FILE_O_READ)) return;
    uint8_t b[13] = {0};
    int n = f.read(b, sizeof b);
    f.close();
    Settings &s = g_settings;
    if (n >= 4 && (b[0] == MAGIC_V1 || b[0] == MAGIC_V2 || b[0] == MAGIC_V3 || b[0] == MAGIC_V4) && b[1] < 4 && b[2] < 4 && b[3] < 2) {
        s.rotation = b[1];
        s.timeoutIdx = b[2];
        s.fixLed = b[3] != 0;
    }
    if (n >= 11 && (b[0] == MAGIC_V2 || b[0] == MAGIC_V3 || b[0] == MAGIC_V4) && b[4] < 4 && b[5] < 2 && b[6] < CF_COUNT && b[7] < kTzCount && b[8] < kSpeedLimitCount &&
        b[9] < 3 && b[10] < 2) {
        s.brightIdx = b[4];
        s.night = b[5] != 0;
        s.coordFmt = b[6];
        s.tzIdx = b[7];
        s.speedIdx = b[8];
        s.rateIdx = b[9];
        s.lowBatOff = b[10] != 0;
    }
    if (n >= 12 && (b[0] == MAGIC_V3 || b[0] == MAGIC_V4) && b[11] < 2) s.blePin = b[11] != 0;
    if (n >= 13 && b[0] == MAGIC_V4 && b[12] < 2) s.trackLog = b[12] != 0;
}

void settingsSave()
{
    InternalFS.remove(FILE_NAME);
    File f(InternalFS);
    if (!f.open(FILE_NAME, FILE_O_WRITE)) return;
    const Settings &s = g_settings;
    uint8_t b[13] = {MAGIC_V4, s.rotation, s.timeoutIdx, (uint8_t)s.fixLed, s.brightIdx, (uint8_t)s.night, s.coordFmt,
                     s.tzIdx, s.speedIdx, s.rateIdx, (uint8_t)s.lowBatOff, (uint8_t)s.blePin, (uint8_t)s.trackLog};
    f.write(b, sizeof b);
    f.close();
}
