// Host-side renderer: runs the real Ui (src/ui.cpp) and the real GPS parser (src/gnss.cpp) on the PC
// against stubbed hardware, feeds them invented NMEA data, steps through the pages with simulated
// button presses and dumps every frame as raw RGB565 (build.py turns them into PNGs).
#include <string>
#include <vector>
#include <math.h>
#include <stdio.h>
#define private public // the stubs below set a few private fields (battery, BLE state)
#include "SPI.h"
#include "ui.h"
#include "gnss.h"
#include "battery.h"
#include "links.h"
#include "trip.h"
#include "settings.h"
#undef private

// ---- stubs for the hardware ---------------------------------------------------
static uint32_t g_ms = 100000;
static int g_btn = 0;
static std::string g_uart;
static size_t g_uartPos = 0;
FakeUart Serial1;
SPIClass SPI1;
uint32_t millis() { return g_ms; }
void delay(uint32_t) {}
void pinMode(uint8_t, uint8_t) {}
void analogWrite(uint8_t, int) {}
void digitalWrite(uint8_t, uint8_t) {}
int digitalRead(uint8_t p) { return (p == PIN_BUTTON1 && g_btn) ? LOW : HIGH; }
int FakeUart::available() { return (int)(g_uart.size() - g_uartPos); }
int FakeUart::read() { return (unsigned char)g_uart[g_uartPos++]; }

Settings g_settings;
void settingsSave() {}
void settingsLoad() {}

static bool s_usb = true, s_ble = true, s_stream = true;
bool Links::usbOpen() const { return s_usb; }
bool Links::bleConnected() const { return s_ble; }
bool Links::bleStreaming() const { return s_stream; }
static bool s_pair = false;
static int s_res = 0;
bool Links::bleSecured() const { return s_ble; }
bool Links::pairingActive() const { return s_pair; }
const char *Links::pairingPin() const { return "428913"; }
int Links::pairingResult() const { return s_res; }
int Links::pairingStatus() const { return 0x81; }
void Links::clearBonds() {}
void Links::shutdown() {}
bool Battery::usbPower() const { return false; }

// ---- frame capture ------------------------------------------------------------
static std::vector<uint16_t> g_frame;
static int g_fw = 0, g_fh = 0;
void render_capture(const uint16_t *px, int w, int h)
{
    g_fw = w;
    g_fh = h;
    g_frame.assign(px, px + (size_t)w * h);
}

static void save(const char *dir, const char *name)
{
    char path[256];
    snprintf(path, sizeof path, "%s/%s.bin", dir, name);
    FILE *f = fopen(path, "wb");
    if (!f) { fprintf(stderr, "cannot write %s\n", path); return; }
    int32_t hdr[2] = {g_fw, g_fh};
    fwrite(hdr, 4, 2, f);
    fwrite(g_frame.data(), 2, g_frame.size(), f);
    fclose(f);
}

// ---- invented GPS data -----------------------------------------------------------
static std::string nmea(const std::string &body)
{
    uint8_t cs = 0;
    for (char c : body) cs ^= (uint8_t)c;
    char t[16];
    snprintf(t, sizeof t, "*%02X\r\n", cs);
    return "$" + body + t;
}

static std::string ddmm(double v, bool lat)
{
    v = fabs(v);
    int d = (int)v;
    double m = (v - d) * 60.0;
    char b[32];
    snprintf(b, sizeof b, lat ? "%02d%08.5f" : "%03d%08.5f", d, m);
    return b;
}

static Gnss gnss;
static Battery bat;
static Links links;
static Trip trip;
static Ui ui;

static void feedFix(double lat, double lon, double alt, double kmh, double course, int sec)
{
    char t[16], d[16], b[256];
    snprintf(t, sizeof t, "%02d%02d%02d.00", 12 + sec / 3600, (sec / 60) % 60, sec % 60);
    snprintf(d, sizeof d, "041226");
    std::string la = ddmm(lat, true), lo = ddmm(lon, false);
    const char *ns = lat >= 0 ? "N" : "S", *ew = lon >= 0 ? "E" : "W";
    snprintf(b, sizeof b, "GNRMC,%s,A,%s,%s,%s,%s,%.1f,%.1f,%s,,,A,V", t, la.c_str(), ns, lo.c_str(), ew, kmh / 1.852, course, d);
    g_uart += nmea(b);
    snprintf(b, sizeof b, "GNGGA,%s,%s,%s,%s,%s,1,10,1.1,%.1f,M,48.0,M,,", t, la.c_str(), ns, lo.c_str(), ew, alt);
    g_uart += nmea(b);
    g_uart += nmea("GNGSA,A,3,01,03,06,11,14,17,19,22,28,30,,,1.8,1.1,1.4,1");
    g_uart += nmea("GPGSV,3,1,11,01,40,083,41,03,17,308,43,06,52,047,45,11,29,155,40");
    g_uart += nmea("GLGSV,2,1,06,65,40,083,41,66,17,308,43,72,52,047,45,81,29,155,40");
    g_uart += nmea("BDGSV,1,1,04,06,40,083,41,09,17,308,43,11,52,047,45,14,29,155,40");
    g_uart += nmea("GAGSV,1,1,03,02,40,083,41,07,17,308,43,12,52,047,45");
    gnss.poll(nullptr);
}

static void tick(Gnss &g)
{
    g.poll(nullptr);
    trip.update(g.gps, g.fix());
}

static void drive()
{
    // ~100 s drive around an invented spot near the Eiffel Tower
    double lat = 48.858370, lon = 2.294481;
    int sec = 0;
    for (int i = 0; i < 100; i++) {
        double kmh = 28 + 14 * sin(i / 9.0);
        double course = 245;
        double v = kmh / 3.6;
        lat += v * cos(course * M_PI / 180) / 111320.0;
        lon += v * sin(course * M_PI / 180) / (111320.0 * cos(lat * M_PI / 180));
        g_ms += 1000;
        sec++;
        feedFix(lat, lon, 36.0 + 3 * sin(i / 13.0), kmh, course, sec);
        tick(gnss);
    }
}

// ---- driving the UI -------------------------------------------------------------------
static void update() { ui.update(gnss, bat, links, trip); }

static void press(bool lng)
{
    g_btn = 1;
    update();
    g_ms += lng ? 900 : 120;
    update();
    g_btn = 0;
    g_ms += 60;
    update();
}

static void shot(const char *dir, const char *name)
{
    g_ms += 300;
    feedFix(48.8571, 2.2918, 36.0, 38, 245, 101); // keep the data fresh
    update();
    save(dir, name);
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : ".";
    bat._v = 3.92f;
    bat._pct = 78;
    gnss.openUart(false, 9600); // as Gnss::begin() would: sets the RX pin shown on the links page
    drive();
    g_ms += 2000;
    g_settings.tzIdx = 15; // UTC+1

    static const char *pages[] = {"position", "speed", "gnss", "time", "trip", "links", "ble", "settings"};
    const int rotations[2] = {1, 0}; // landscape, portrait
    const char *rotName[2] = {"land", "port"};
    for (int r = 0; r < 2; r++) {
        g_settings.rotation = rotations[r];
        ui = Ui();
        ui.begin();
        update();
        for (int p = 0; p < 8; p++) {
            char name[64];
            snprintf(name, sizeof name, "%s_%02d_%s", rotName[r], p, pages[p]);
            shot(dir, name);
            press(false);
        }
        if (r == 0) {
            // coordinate formats on the position page (landscape)
            for (int f = 0; f < CF_COUNT; f++) {
                g_settings.coordFmt = f;
                char name[64];
                snprintf(name, sizeof name, "coord_%d", f);
                shot(dir, name);
            }
            g_settings.coordFmt = CF_DD;
            // night palette, speed alarm and low battery banners on the position page
            g_settings.night = true;
            shot(dir, "alert_night");
            g_settings.night = false;
            g_ms = (g_ms / 1000 + 1) * 1000; // flashing banners: land on the lit half second
            g_settings.speedIdx = 1;         // 30 km/h limit, the car does 38
            shot(dir, "alert_speed");
            g_settings.speedIdx = 0;
            g_ms = (g_ms / 1000 + 1) * 1000;
            bat._pct = 10; bat._v = 3.55f;
            shot(dir, "alert_lowbat");
            bat._pct = 78; bat._v = 3.92f;
        }
        // pairing prompt and its result, over whatever page is showing
        {
            char name[64];
            s_pair = true;
            snprintf(name, sizeof name, "pair_%s_pin", rotName[r]);
            shot(dir, name);
            s_pair = false;
            s_res = 1;
            snprintf(name, sizeof name, "pair_%s_ok", rotName[r]);
            shot(dir, name);
            s_res = 2;
            snprintf(name, sizeof name, "pair_%s_fail", rotName[r]);
            shot(dir, name);
            s_res = 0;
        }
    }

    // settings carousel (landscape and portrait), with a few non-default values
    for (int r = 0; r < 2; r++) {
        g_settings.rotation = rotations[r];
        g_settings.timeoutIdx = 1;
        g_settings.fixLed = true;
        g_settings.coordFmt = CF_UTM;
        g_settings.speedIdx = 2;
        g_settings.rateIdx = 1;
        ui = Ui();
        ui.begin();
        update();
        for (int i = 0; i < 7; i++) press(false); // to the Settings page
        press(true);                              // open the carousel
        for (int s = 0; s < 15; s++) {
            char name[64];
            snprintf(name, sizeof name, "set_%s_%d", rotName[r], s);
            shot(dir, name);
            if (s != 14) {
                bool confirm = s == 9 || s == 12 || s == 13;
                press(true); // edit
                if (confirm) press(false); // NO -> YES
                snprintf(name, sizeof name, "set_%s_%d_edit", rotName[r], s);
                shot(dir, name);
                if (confirm) press(false); // YES -> NO, so the long press only cancels
                press(true);               // save / back
            }
            press(false); // next screen
        }
    }
    printf("frames written to %s\n", dir);
    return 0;
}
