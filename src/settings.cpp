#include "settings.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

using namespace Adafruit_LittleFS_Namespace;

Settings g_settings;
const uint32_t kTimeoutMs[4] = {10000, 30000, 60000, 0};

static const char *FILE_NAME = "/settings";
static const uint8_t MAGIC = 0xA5;

void settingsLoad()
{
    InternalFS.begin();
    File f(InternalFS);
    if (!f.open(FILE_NAME, FILE_O_READ)) return;
    uint8_t b[4] = {0, 0, 0, 0};
    if (f.read(b, 4) == 4 && b[0] == MAGIC && b[1] < 4 && b[2] < 4 && b[3] < 2) {
        g_settings.rotation = b[1];
        g_settings.timeoutIdx = b[2];
        g_settings.fixLed = b[3] != 0;
    }
    f.close();
}

void settingsSave()
{
    InternalFS.remove(FILE_NAME);
    File f(InternalFS);
    if (!f.open(FILE_NAME, FILE_O_WRITE)) return;
    uint8_t b[4] = {MAGIC, g_settings.rotation, g_settings.timeoutIdx, (uint8_t)(g_settings.fixLed ? 1 : 0)};
    f.write(b, 4);
    f.close();
}
