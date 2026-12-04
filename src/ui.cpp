#include "ui.h"
#include "config.h"
#include "settings.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include <math.h>
#include "nrf.h"
#include "nrf_gpio.h"
#include "nrf_soc.h"

static Adafruit_ST7789 tft(&SPI1, PIN_TFT_CS, PIN_TFT_DC, PIN_TFT_RST);
static GFXcanvas16 *cv = nullptr; // logical size follows the rotation (240x135 or 135x240)

#define RGB(r, g, b) (uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
static const uint16_t C_BG = 0x0000;
static const uint16_t C_FG = RGB(235, 235, 235);
static const uint16_t C_DIM = RGB(120, 125, 135);
static const uint16_t C_ACC = RGB(80, 200, 255);
static const uint16_t C_OK = RGB(70, 220, 110);
static const uint16_t C_WARN = RGB(255, 190, 40);
static const uint16_t C_BAD = RGB(255, 80, 70);

enum { P_POS, P_SPEED, P_GNSS, P_TRIP, P_LINKS, P_BLE, P_SET, PAGES };
static const uint8_t SET_ITEMS = 5; // orientation, screen off, fix LED, power off, back

static int W() { return cv->width(); }
static int H() { return cv->height(); }
static bool portrait() { return cv->height() > cv->width(); }

static void text(int x, int y, uint8_t size, uint16_t col, const char *s)
{
    cv->setTextSize(size);
    cv->setTextColor(col);
    cv->setCursor(x, y);
    cv->print(s);
}

static void textR(int xRight, int y, uint8_t size, uint16_t col, const char *s)
{
    text(xRight - (int)strlen(s) * 6 * size, y, size, col, s);
}

static void textC(int xc, int y, uint8_t size, uint16_t col, const char *s)
{
    text(xc - (int)strlen(s) * 3 * size, y, size, col, s);
}

// The built-in font has no usable degree sign: draw the number followed by a small ring.
static int degWidth(const char *num, uint8_t sz) { return (int)strlen(num) * 6 * sz + 5 * sz; }

static void textDeg(int x, int y, uint8_t sz, uint16_t col, const char *num)
{
    text(x, y, sz, col, num);
    cv->drawCircle(x + (int)strlen(num) * 6 * sz + 2 * sz, y + 2 * sz, sz > 1 ? sz : 1, col);
}

static void textDegC(int xc, int y, uint8_t maxSize, uint16_t col, const char *num)
{
    uint8_t sz = maxSize;
    while (sz > 1 && degWidth(num, sz) > W() - 4) sz--;
    textDeg(xc - degWidth(num, sz) / 2, y, sz, col, num);
}

static uint8_t fitSize(int x, uint8_t maxSize, const char *s)
{
    uint8_t sz = maxSize;
    while (sz > 1 && (int)strlen(s) * 6 * sz > W() - x - 1) sz--;
    return sz;
}

static void textFit(int x, int y, uint8_t maxSize, uint16_t col, const char *s)
{
    text(x, y, fitSize(x, maxSize, s), col, s);
}

static void textCFit(int xc, int y, uint8_t maxSize, uint16_t col, const char *s)
{
    uint8_t sz = maxSize;
    while (sz > 1 && (int)strlen(s) * 6 * sz > W() - 2) sz--;
    textC(xc, y, sz, col, s);
}

// ---------------------------------------------------------------------------

void Ui::setBacklight(bool on)
{
    _bl = on;
    digitalWrite(PIN_TFT_BL, on ? LOW : HIGH);
}

void Ui::applyRotation()
{
    tft.setRotation(g_settings.rotation);
    int w = (g_settings.rotation & 1) ? 240 : 135;
    int h = (g_settings.rotation & 1) ? 135 : 240;
    if (cv && cv->width() == w && cv->height() == h) return;
    delete cv;
    cv = new GFXcanvas16(w, h);
    tft.fillScreen(C_BG);
    _lastFrame = 0;
}

void Ui::begin()
{
    pinMode(PIN_TFT_POWER, OUTPUT);
    digitalWrite(PIN_TFT_POWER, LOW);
    pinMode(PIN_TFT_BL, OUTPUT);
    digitalWrite(PIN_TFT_BL, HIGH); // off until the first frame is drawn
    pinMode(PIN_BUTTON1, INPUT_PULLUP);
    delay(50);

    SPI1.begin();
    tft.init(135, 240);
    tft.setSPISpeed(8000000);
    applyRotation();
    tft.fillScreen(C_BG);
    _lastActivity = millis();
    setBacklight(true);
}

void Ui::splash(const char *line2)
{
    if (!cv || !cv->getBuffer()) return;
    cv->fillScreen(C_BG);
    int xc = W() / 2;
    int y = portrait() ? 70 : 30;
    textCFit(xc, y, 3, C_ACC, "T114 GPS");
    textCFit(xc, y + 40, 1, C_FG, "NMEA over USB + BLE");
    textCFit(xc, y + 60, 1, C_DIM, "v" FW_VERSION);
    if (line2) textCFit(xc, y + 80, 1, C_WARN, line2);
    tft.drawRGBBitmap(0, 0, cv->getBuffer(), W(), H());
}

// ---------------------------------------------------------------------------
// Button: short = navigate, long = enter / back / page action.

void Ui::handleButton(Gnss &gnss, Battery &bat, Links &links, Trip &trip)
{
    bool down = digitalRead(PIN_BUTTON1) == LOW;
    uint32_t now = millis();
    if (down && !_down) {
        _down = true;
        _pressMs = now;
        _longDone = false;
    } else if (down && _down && !_longDone && now - _pressMs >= LONG_PRESS_MS) {
        _longDone = true;
        _lastActivity = now;
        _lastFrame = 0;
        if (!_bl) setBacklight(true); // a press on a dark screen only wakes it
        else onLong(gnss, bat, links, trip);
    } else if (!down && _down) {
        _down = false;
        if (!_longDone && now - _pressMs > 30) {
            _lastActivity = now;
            _lastFrame = 0;
            if (!_bl) setBacklight(true);
            else onShort();
        }
    }
}

void Ui::onShort()
{
    switch (_mode) {
    case MODE_MAIN: _page = (_page + 1) % PAGES; break;
    case MODE_SETTINGS: _sel = (_sel + 1) % SET_ITEMS; break;
    default: editNext(); break;
    }
}

void Ui::editNext()
{
    switch (_sel) {
    case 0:
        g_settings.rotation = (g_settings.rotation + 1) & 3;
        applyRotation();
        break;
    case 1: g_settings.timeoutIdx = (g_settings.timeoutIdx + 1) & 3; break;
    case 2: g_settings.fixLed = !g_settings.fixLed; break;
    case 3: _confirmOff = !_confirmOff; break;
    }
}

void Ui::onLong(Gnss &gnss, Battery &bat, Links &links, Trip &trip)
{
    switch (_mode) {
    case MODE_MAIN:
        if (_page == P_SET) {
            _mode = MODE_SETTINGS;
            _sel = 0;
        } else if (_page == P_SPEED) {
            _unit = (_unit + 1) % 3;
        } else if (_page == P_TRIP) {
            trip.reset();
        } else if (_page == P_BLE) {
            splash("switching BLE mode...");
            links.toggleBleMode();
        } else {
            setBacklight(false);
        }
        break;
    case MODE_SETTINGS:
        if (_sel == SET_ITEMS - 1) {
            _mode = MODE_MAIN; // Back
        } else {
            _mode = MODE_EDIT;
            _confirmOff = false;
        }
        break;
    default: // MODE_EDIT: confirm and go back
        if (_sel == 3 && _confirmOff) powerOff(gnss, links);
        if (_sel != 3) settingsSave();
        _mode = MODE_SETTINGS;
        break;
    }
}

// Everything off, then nRF52 System OFF. A single press of RST boots it again.
void Ui::powerOff(Gnss &gnss, Links &links)
{
    if (cv && cv->getBuffer()) {
        cv->fillScreen(C_BG);
        textCFit(W() / 2, H() / 2 - 16, 2, C_WARN, "POWER OFF");
        textCFit(W() / 2, H() / 2 + 8, 1, C_DIM, "press RST to restart");
        tft.drawRGBBitmap(0, 0, cv->getBuffer(), W(), H());
    }
    links.shutdown();
    gnss.powerOff();
    while (digitalRead(PIN_BUTTON1) == LOW) delay(10); // else it would wake at once
    delay(300);
    setBacklight(false);
    digitalWrite(PIN_TFT_POWER, HIGH); // TFT supply off
    digitalWrite(PIN_LED1, !LED_STATE_ON);
    digitalWrite(PIN_BAT_ADC_EN, LOW);
    // nRF52 System OFF (under 1 uA). The user button must not be the wake source: it is also
    // the bootloader's DFU button, and a wake-up by it reaches the bootloader with the button
    // still held, which starts OTA mode. A single press of RST (P0.18) wakes the board instead
    // (a pin reset, or a GPIO sense wake if the bootloader frees that pin); a double press
    // still enters the bootloader as usual.
    nrf_gpio_cfg_sense_input(18, NRF_GPIO_PIN_PULLUP, NRF_GPIO_PIN_SENSE_LOW);
    delay(50);
    sd_power_system_off();
    NVIC_SystemReset(); // not reached
}

void Ui::update(Gnss &gnss, Battery &bat, Links &links, Trip &trip)
{
    handleButton(gnss, bat, links, trip);
    uint32_t now = millis();
    uint32_t to = kTimeoutMs[g_settings.timeoutIdx];
    if (to && _bl && now - _lastActivity > to) setBacklight(false);
    if (!_bl) return;
    if (now - _lastFrame < UI_FRAME_MS) return;
    _lastFrame = now;
    draw(gnss, bat, links, trip);
}

void Ui::draw(Gnss &gnss, Battery &bat, Links &links, Trip &trip)
{
    if (!cv || !cv->getBuffer()) return;
    cv->fillScreen(C_BG);
    if (_mode != MODE_MAIN) {
        screenSettings();
    } else {
        switch (_page) {
        case P_POS: pagePosition(gnss); break;
        case P_SPEED: pageSpeed(gnss); break;
        case P_GNSS: pageGnss(gnss); break;
        case P_TRIP: pageTrip(trip); break;
        case P_LINKS: pageLinks(gnss, bat, links); break;
        case P_BLE: pageBle(links); break;
        default: pageSettingsEntry(); break;
        }
    }
    statusBar(gnss, bat, links);
    tft.drawRGBBitmap(0, 0, cv->getBuffer(), W(), H());
}

// ---------------------------------------------------------------------------

void Ui::statusBar(Gnss &gnss, Battery &bat, Links &links)
{
    bool pt = portrait();
    cv->fillRect(0, 0, W(), pt ? 28 : 15, RGB(20, 24, 32));
    char b[24];
    uint16_t col;
    if (!gnss.everSeen()) { strcpy(b, "NO GPS"); col = C_BAD; }
    else if (!gnss.fix()) { snprintf(b, sizeof b, "SEARCH %u", gnss.gps.satellites.isValid() ? (unsigned)gnss.gps.satellites.value() : 0u); col = C_WARN; }
    else {
        snprintf(b, sizeof b, "%s %u", gnss.fixMode() == 3 ? "3D" : "2D", (unsigned)gnss.gps.satellites.value());
        col = C_OK;
    }
    text(3, 4, 1, col, b);

    // page dots (the settings screens keep the Settings dot lit)
    uint8_t cur = _mode == MODE_MAIN ? _page : P_SET;
    int dx = pt ? W() - 3 - (PAGES * 8) + 4 : 76;
    int dy = pt ? 21 : 7;
    for (uint8_t i = 0; i < PAGES; i++)
        cv->fillCircle(dx + i * 8, dy, i == cur ? 3 : 2, i == cur ? C_FG : C_DIM);

    // links
    int x = pt ? 3 : 132;
    int ly = pt ? 18 : 4;
    if (links.usbOpen()) { text(x, ly, 1, C_ACC, "USB"); x += 22; }
    if (links.bleConnected()) text(x, ly, 1, links.bleStreaming() ? C_ACC : C_WARN, "BT");

    // battery
    snprintf(b, sizeof b, "%u%%", bat.percent());
    int right = W() - 18;
    textR(right, 4, 1, bat.percent() < 15 ? C_BAD : C_FG, b);
    int bx = W() - 16;
    cv->drawRect(bx, 3, 12, 9, C_FG);
    cv->fillRect(bx + 12, 5, 2, 5, C_FG);
    int w = bat.percent() * 8 / 100;
    cv->fillRect(bx + 2, 5, w, 5, bat.usbPower() ? C_ACC : (bat.percent() < 15 ? C_BAD : C_OK));
}

// compact (portrait): no space after the hemisphere, so "W123.456789" (11 chars) still fits at size 2
static void fmtCoord(char *out, size_t n, double v, char pos, char neg, bool compact)
{
    char h = v >= 0 ? pos : neg;
    snprintf(out, n, compact ? "%c%.6f" : "%c %.6f", h, fabs(v));
}

void Ui::pagePosition(Gnss &gnss)
{
    TinyGPSPlus &g = gnss.gps;
    bool fix = gnss.fix();
    bool pt = portrait();
    bool metric = _unit != 1;
    char b[32];
    int y0 = pt ? 33 : 20;
    uint16_t c = fix ? C_FG : C_DIM;

    text(4, y0, 1, C_DIM, "LATITUDE");
    if (g.location.isValid()) { fmtCoord(b, sizeof b, g.location.lat(), 'N', 'S', pt); textFit(pt ? 2 : 4, y0 + 9, 3, c, b); }
    else textFit(pt ? 2 : 4, y0 + 9, 3, C_DIM, "-- no fix --");
    int y1 = pt ? y0 + 40 : y0 + 42;
    text(4, y1, 1, C_DIM, "LONGITUDE");
    if (g.location.isValid()) { fmtCoord(b, sizeof b, g.location.lng(), 'E', 'W', pt); textFit(pt ? 2 : 4, y1 + 9, 3, c, b); }
    else textFit(pt ? 2 : 4, y1 + 9, 3, C_DIM, "-- no fix --");

    if (g.altitude.isValid()) snprintf(b, sizeof b, "%d %s", (int)(metric ? g.altitude.meters() : g.altitude.feet()), metric ? "m" : "ft");
    else strcpy(b, "-- m");
    if (!pt) {
        text(4, 104, 2, C_ACC, b);
        if (g.hdop.isValid()) snprintf(b, sizeof b, "HDOP %.1f", g.hdop.hdop()); else strcpy(b, "HDOP --");
        textR(236, 108, 1, C_DIM, b);
        if (g.location.isValid()) snprintf(b, sizeof b, "age %us", (unsigned)(g.location.age() / 1000)); else b[0] = 0;
        textR(236, 120, 1, C_DIM, b);
    } else {
        text(4, 108, 1, C_DIM, "ALTITUDE");
        text(4, 118, 2, C_ACC, b);
        text(4, 142, 1, C_DIM, "SPEED");
        static const char *un[] = {"km/h", "mph", "kn"};
        double v = !fix || !g.speed.isValid() ? -1 : _unit == 0 ? g.speed.kmph() : _unit == 1 ? g.speed.mph() : g.speed.knots();
        if (v < 0) strcpy(b, "--"); else snprintf(b, sizeof b, "%.1f %s", v, un[_unit]);
        text(4, 152, 2, C_ACC, b);
        text(4, 176, 1, C_DIM, "HEADING");
        if (fix && g.course.isValid()) {
            snprintf(b, sizeof b, "%d", (int)(g.course.deg() + 0.5) % 360);
            textDeg(4, 186, 2, C_ACC, b);
        } else {
            text(4, 186, 2, C_ACC, "--");
        }
        if (g.hdop.isValid()) snprintf(b, sizeof b, "HDOP %.1f", g.hdop.hdop()); else strcpy(b, "HDOP --");
        text(4, 214, 1, C_DIM, b);
        if (g.location.isValid()) snprintf(b, sizeof b, "age %us", (unsigned)(g.location.age() / 1000)); else b[0] = 0;
        textR(W() - 4, 214, 1, C_DIM, b);
    }
}

static const char *cardinal(double deg)
{
    static const char *n[] = {"N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW"};
    return n[(int)((deg + 11.25) / 22.5) & 15];
}

void Ui::pageSpeed(Gnss &gnss)
{
    TinyGPSPlus &g = gnss.gps;
    bool pt = portrait();
    bool fix = gnss.fix() && g.speed.isValid();
    static const char *unitName[] = {"km/h", "mph", "kn"};
    double v = 0;
    if (fix) v = _unit == 0 ? g.speed.kmph() : _unit == 1 ? g.speed.mph() : g.speed.knots();
    char b[24];
    snprintf(b, sizeof b, fix ? "%d" : "--", (int)(v + 0.5));
    bool moving = fix && g.speed.kmph() >= 2.0 && g.course.isValid();

    int cx, cy, r;
    if (!pt) {
        text(6, 28, 7, fix ? C_FG : C_DIM, b);
        text(6, 84, 2, C_ACC, unitName[_unit]);
        cx = 188; cy = 78; r = 38;
    } else {
        textCFit(W() / 2, 36, 7, fix ? C_FG : C_DIM, b);
        textC(W() / 2, 94, 2, C_ACC, unitName[_unit]);
        cx = W() / 2; cy = 186; r = 42;
    }
    cv->drawCircle(cx, cy, r, C_DIM);
    textC(cx, cy - r - 10, 1, C_DIM, "N");
    if (moving) {
        double a = g.course.deg() * DEG_TO_RAD;
        float s = sinf(a), c = cosf(a);
        int tx = cx + (int)(s * (r - 4)), ty = cy - (int)(c * (r - 4));
        int bx = cx - (int)(s * 14), by = cy + (int)(c * 14);
        int lx = cx + (int)(c * 9) - (int)(s * 2), ly = cy + (int)(s * 9) + (int)(c * 2);
        int rx = cx - (int)(c * 9) - (int)(s * 2), ry = cy - (int)(s * 9) + (int)(c * 2);
        cv->fillTriangle(tx, ty, lx, ly, rx, ry, C_ACC);
        cv->fillTriangle(bx, by, lx, ly, rx, ry, C_ACC);
        snprintf(b, sizeof b, "%d %s", (int)(g.course.deg() + 0.5) % 360, cardinal(g.course.deg()));
        if (!pt) text(6, 112, 2, C_FG, b); else textC(W() / 2, 112, 2, C_FG, b);
    } else {
        if (!pt) text(6, 112, 2, C_DIM, "HDG --"); else textC(W() / 2, 112, 2, C_DIM, "HDG --");
    }
    if (!pt) text(170, 122, 1, C_DIM, "hold: unit");
    else textC(W() / 2, H() - 10, 1, C_DIM, "hold: unit");
}

void Ui::pageGnss(Gnss &gnss)
{
    TinyGPSPlus &g = gnss.gps;
    bool pt = portrait();
    char b[40];
    const char *fx = !gnss.fix() ? "none" : gnss.fixMode() == 3 ? "3D" : "2D";
    uint16_t fc = gnss.fix() ? C_OK : C_WARN;
    unsigned used = g.satellites.isValid() ? (unsigned)g.satellites.value() : 0u;
    if (!pt) {
        snprintf(b, sizeof b, "FIX  %s   used %u", fx, used);
        text(6, 22, 2, fc, b);
        snprintf(b, sizeof b, "IN VIEW  GPS %u  GLO %u", gnss.satsGps(), gnss.satsGlonass());
        text(6, 46, 1, C_FG, b);
        snprintf(b, sizeof b, "         BDS %u  GAL %u", gnss.satsBeidou(), gnss.satsGalileo());
        text(6, 58, 1, C_FG, b);
        if (g.hdop.isValid()) snprintf(b, sizeof b, "HDOP %.1f", g.hdop.hdop()); else strcpy(b, "HDOP --");
        text(6, 76, 2, C_ACC, b);
        if (g.time.isValid()) snprintf(b, sizeof b, "%02u:%02u:%02u UTC", g.time.hour(), g.time.minute(), g.time.second());
        else strcpy(b, "--:--:-- UTC");
        text(6, 100, 2, C_FG, b);
        if (g.date.isValid()) snprintf(b, sizeof b, "%04u-%02u-%02u", g.date.year(), g.date.month(), g.date.day());
        else strcpy(b, "----/--/--");
        text(6, 120, 1, C_DIM, b);
    } else {
        snprintf(b, sizeof b, "FIX %s", fx);
        text(4, 36, 2, fc, b);
        snprintf(b, sizeof b, "USED %u", used);
        text(4, 58, 2, C_FG, b);
        text(4, 86, 1, C_DIM, "IN VIEW");
        snprintf(b, sizeof b, "GPS     %u", gnss.satsGps()); text(4, 98, 1, C_FG, b);
        snprintf(b, sizeof b, "GLONASS %u", gnss.satsGlonass()); text(4, 110, 1, C_FG, b);
        snprintf(b, sizeof b, "BEIDOU  %u", gnss.satsBeidou()); text(4, 122, 1, C_FG, b);
        snprintf(b, sizeof b, "GALILEO %u", gnss.satsGalileo()); text(4, 134, 1, C_FG, b);
        if (g.hdop.isValid()) snprintf(b, sizeof b, "HDOP %.1f", g.hdop.hdop()); else strcpy(b, "HDOP --");
        text(4, 158, 2, C_ACC, b);
        if (g.time.isValid()) snprintf(b, sizeof b, "%02u:%02u:%02u", g.time.hour(), g.time.minute(), g.time.second());
        else strcpy(b, "--:--:--");
        text(4, 188, 2, C_FG, b);
        text(4, 206, 1, C_DIM, "UTC");
        if (g.date.isValid()) snprintf(b, sizeof b, "%04u-%02u-%02u", g.date.year(), g.date.month(), g.date.day());
        else strcpy(b, "----/--/--");
        text(4, 220, 1, C_DIM, b);
    }
}

static void fmtDur(char *out, size_t n, uint32_t s)
{
    snprintf(out, n, "%u:%02u:%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
}

void Ui::pageTrip(Trip &trip)
{
    bool pt = portrait();
    char b[32], d[16];
    static const double perUnit[] = {1000.0, 1609.344, 1852.0};
    static const char *dName[] = {"km", "mi", "nm"};
    static const char *sName[] = {"km/h", "mph", "kn"};
    static const double sDiv[] = {1.0, 1.609344, 1.852};
    snprintf(b, sizeof b, "%.2f %s", trip.meters() / perUnit[_unit], dName[_unit]);
    if (!pt) {
        text(6, 22, 3, C_FG, b);
        snprintf(b, sizeof b, "MAX  %.1f %s", trip.maxKmh() / sDiv[_unit], sName[_unit]);
        text(6, 56, 2, C_ACC, b);
        snprintf(b, sizeof b, "AVG  %.1f %s", trip.avgKmh() / sDiv[_unit], sName[_unit]);
        text(6, 76, 2, C_ACC, b);
        fmtDur(d, sizeof d, trip.movingSec());
        snprintf(b, sizeof b, "MOVING  %s", d);
        text(6, 98, 1, C_FG, b);
        fmtDur(d, sizeof d, trip.elapsedSec());
        snprintf(b, sizeof b, "TOTAL   %s", d);
        text(6, 110, 1, C_FG, b);
        text(150, 122, 1, C_DIM, "hold: reset");
    } else {
        text(4, 34, 1, C_DIM, "DISTANCE");
        textFit(4, 44, 3, C_FG, b);
        text(4, 76, 1, C_DIM, "MAX SPEED");
        snprintf(b, sizeof b, "%.1f %s", trip.maxKmh() / sDiv[_unit], sName[_unit]);
        textFit(4, 86, 2, C_ACC, b);
        text(4, 112, 1, C_DIM, "AVG SPEED");
        snprintf(b, sizeof b, "%.1f %s", trip.avgKmh() / sDiv[_unit], sName[_unit]);
        textFit(4, 122, 2, C_ACC, b);
        text(4, 148, 1, C_DIM, "MOVING");
        fmtDur(d, sizeof d, trip.movingSec());
        text(4, 158, 2, C_FG, d);
        text(4, 184, 1, C_DIM, "TOTAL");
        fmtDur(d, sizeof d, trip.elapsedSec());
        text(4, 194, 2, C_FG, d);
        textC(W() / 2, H() - 10, 1, C_DIM, "hold: reset");
    }
}

void Ui::pageLinks(Gnss &gnss, Battery &bat, Links &links)
{
    bool pt = portrait();
    char b[48];
    const char *mode = links.bleMode() == BLE_LNS ? "LNS" : "NMEA";
    uint32_t s = millis() / 1000;
    uint16_t bc = links.bleStreaming() ? C_OK : links.bleConnected() ? C_WARN : C_DIM;
    if (!pt) {
        snprintf(b, sizeof b, "BLE  %s  [%s]", BLE_NAME, mode);
        text(6, 22, 1, C_FG, b);
        text(6, 34, 1, bc, links.bleStreaming() ? "     streaming" : links.bleConnected() ? "     connected, no notify" : "     advertising");
        snprintf(b, sizeof b, "USB  %s", links.usbOpen() ? "port open, streaming" : "no host");
        text(6, 52, 1, links.usbOpen() ? C_OK : C_DIM, b);
        snprintf(b, sizeof b, "GPS  %u sent/s  rx P1.%02u", gnss.sentencesPerSec(), gnss.rxPin() - 32);
        text(6, 70, 1, gnss.linkAlive() ? C_FG : C_BAD, b);
        snprintf(b, sizeof b, "     ok %lu  bad %lu", (unsigned long)gnss.sentences(), (unsigned long)gnss.badChecksums());
        text(6, 82, 1, C_DIM, b);
        snprintf(b, sizeof b, "BAT  %.2f V  %u%%  %s", bat.volts(), bat.percent(), bat.usbPower() ? "USB" : "battery");
        text(6, 100, 1, C_FG, b);
        snprintf(b, sizeof b, "UP   %u:%02u:%02u   v%s", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60), FW_VERSION);
        text(6, 112, 1, C_DIM, b);
    } else {
        text(4, 36, 1, C_DIM, "BLUETOOTH");
        snprintf(b, sizeof b, "%s [%s]", BLE_NAME, mode);
        text(4, 48, 1, C_FG, b);
        text(4, 60, 1, bc, links.bleStreaming() ? "streaming" : links.bleConnected() ? "connected, no notify" : "advertising");
        text(4, 84, 1, C_DIM, "USB");
        text(4, 96, 1, links.usbOpen() ? C_OK : C_DIM, links.usbOpen() ? "port open" : "no host");
        text(4, 120, 1, C_DIM, "GPS LINK");
        snprintf(b, sizeof b, "%u sent/s  rx P1.%02u", gnss.sentencesPerSec(), gnss.rxPin() - 32);
        text(4, 132, 1, gnss.linkAlive() ? C_FG : C_BAD, b);
        snprintf(b, sizeof b, "ok %lu  bad %lu", (unsigned long)gnss.sentences(), (unsigned long)gnss.badChecksums());
        text(4, 144, 1, C_DIM, b);
        text(4, 168, 1, C_DIM, "BATTERY");
        snprintf(b, sizeof b, "%.2f V  %u%%", bat.volts(), bat.percent());
        text(4, 180, 1, C_FG, b);
        text(4, 192, 1, C_DIM, bat.usbPower() ? "USB power" : "on battery");
        snprintf(b, sizeof b, "up %u:%02u:%02u  v%s", (unsigned)(s / 3600), (unsigned)(s / 60 % 60), (unsigned)(s % 60), FW_VERSION);
        text(4, 220, 1, C_DIM, b);
    }
}

void Ui::pageBle(Links &links)
{
    bool pt = portrait();
    bool lns = links.bleMode() == BLE_LNS;
    const char *st = links.bleStreaming() ? "client streaming" : links.bleConnected() ? "connected, no notify" : "advertising";
    uint16_t sc = links.bleStreaming() ? C_OK : links.bleConnected() ? C_WARN : C_FG;
    if (!pt) {
        text(6, 22, 2, C_ACC, "BLE MODE");
        text(6, 42, 2, lns ? C_DIM : C_OK, lns ? "  NMEA" : "> NMEA");
        text(6, 60, 1, C_DIM, "    Nordic UART, full NMEA text");
        text(6, 74, 2, lns ? C_OK : C_DIM, lns ? "> LOCATION/NAV" : "  LOCATION/NAV");
        text(6, 92, 1, C_DIM, "    standard service 0x1819, 1 Hz");
        text(6, 108, 1, sc, st);
        text(6, 122, 1, C_DIM, "hold: switch mode + reboot (USB: NMEA)");
    } else {
        text(4, 36, 2, C_ACC, "BLE MODE");
        text(4, 64, 2, lns ? C_DIM : C_OK, lns ? "  NMEA" : "> NMEA");
        text(4, 82, 1, C_DIM, "  Nordic UART text");
        text(4, 104, 2, lns ? C_OK : C_DIM, lns ? "> LOC/NAV" : "  LOC/NAV");
        text(4, 122, 1, C_DIM, "  svc 0x1819, 1 Hz");
        text(4, 150, 1, sc, st);
        text(4, 200, 1, C_DIM, "hold: switch mode");
        text(4, 212, 1, C_DIM, "(reboots; USB: NMEA)");
    }
}

void Ui::pageSettingsEntry()
{
    int top = portrait() ? 30 : 17;
    int cy = top + (H() - top) / 2;
    textCFit(W() / 2, cy - 22, 2, C_ACC, "SETTINGS");
    textCFit(W() / 2, cy + 4, 1, C_FG, "orientation");
    textCFit(W() / 2, cy + 16, 1, C_FG, "screen off, fix LED");
    textCFit(W() / 2, cy + 28, 1, C_FG, "power off");
    textCFit(W() / 2, H() - 12, 1, C_DIM, "hold: open");
}

// One screen per setting: the settings carousel (MODE_SETTINGS) and its editor (MODE_EDIT).
void Ui::screenSettings()
{
    bool edit = _mode == MODE_EDIT;
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    char b[24];
    static const char *names[SET_ITEMS] = {"ORIENTATION", "SCREEN OFF", "FIX LED", "POWER OFF", "BACK"};
    snprintf(b, sizeof b, "SETTINGS %u/%u", _sel + 1, SET_ITEMS);
    textC(xc, top + 4, 1, C_DIM, b);
    textCFit(xc, top + (portrait() ? 22 : 18), 2, C_ACC, names[_sel]);

    char v[16] = "";
    uint16_t vc = C_FG;
    switch (_sel) {
    case 0: snprintf(v, sizeof v, "%d", g_settings.rotation * 90); break;
    case 1:
        if (kTimeoutMs[g_settings.timeoutIdx]) snprintf(v, sizeof v, "%us", (unsigned)(kTimeoutMs[g_settings.timeoutIdx] / 1000));
        else strcpy(v, "NEVER");
        break;
    case 2: strcpy(v, g_settings.fixLed ? "ON" : "OFF"); vc = g_settings.fixLed ? C_OK : C_DIM; break;
    case 3:
        if (edit) { strcpy(v, _confirmOff ? "YES" : "NO"); vc = _confirmOff ? C_BAD : C_OK; }
        else strcpy(v, "...");
        break;
    default: strcpy(v, "<"); break;
    }
    int vy = top + (H() - top) / 2 - 4;
    if (_sel == 0) textDegC(xc, vy, 3, vc, v);
    else textCFit(xc, vy, 3, vc, v);
    if (edit) cv->drawRoundRect(4, vy - 8, W() - 8, 40, 6, C_WARN);

    const char *h1, *h2 = nullptr;
    if (edit) {
        if (_sel == 3) { h1 = "press: NO / YES"; h2 = _confirmOff ? "hold: POWER OFF" : "hold: cancel"; }
        else { h1 = "press: change"; h2 = "hold: save, back"; }
    } else if (_sel == SET_ITEMS - 1) {
        h1 = "press: next"; h2 = "hold: exit settings";
    } else {
        h1 = "press: next"; h2 = "hold: edit";
    }
    textCFit(xc, H() - 22, 1, C_DIM, h1);
    textCFit(xc, H() - 11, 1, C_DIM, h2);
}
