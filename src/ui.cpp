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
static uint16_t C_BG = 0x0000;
static uint16_t C_FG, C_DIM, C_ACC, C_OK, C_WARN, C_BAD, C_BAR;

// Day palette, or the red night palette (keeps night vision; status colours become shades of red).
static void applyPalette(bool night)
{
    if (!night) {
        C_FG = RGB(235, 235, 235); C_DIM = RGB(120, 125, 135); C_ACC = RGB(80, 200, 255);
        C_OK = RGB(70, 220, 110); C_WARN = RGB(255, 190, 40); C_BAD = RGB(255, 80, 70); C_BAR = RGB(20, 24, 32);
    } else {
        C_FG = RGB(255, 70, 50); C_DIM = RGB(120, 32, 24); C_ACC = RGB(235, 90, 40);
        C_OK = RGB(200, 60, 40); C_WARN = RGB(255, 110, 30); C_BAD = RGB(255, 40, 40); C_BAR = RGB(40, 8, 6);
    }
}

// entries of the navigation menu
enum { NM_PAUSE, NM_NEXT, NM_PREV, NM_REVERSE, NM_STOP, NM_BACK };
// entries of the position menu (hold on the POSITION page)
enum { PM_MARK, PM_LAST, PM_LIST, PM_TRACK, PM_OFF, PM_BACK };
// actions on a picked waypoint
enum { PA_GO, PA_DELETE, PA_BACK, PA_ITEMS };
enum { P_POS, P_NAV, P_SPEED, P_GNSS, P_TIME, P_TRIP, P_LINKS, P_BLE, P_SET, PAGES };
enum { S_ORIENT, S_BRIGHT, S_NIGHT, S_TIMEOUT, S_LED, S_COORD, S_TZ, S_SPEED, S_RATE, S_GPSRESET, S_LOWBAT, S_BLEPIN, S_TRACK, S_TRKCLEAR, S_FORGET, S_POWER, S_BACK, SET_ITEMS };
static bool isConfirmItem(uint8_t s) { return s == S_GPSRESET || s == S_FORGET || s == S_POWER || s == S_TRKCLEAR; }

static int W() { return cv->width(); }
static int H() { return cv->height(); }
static bool portrait() { return cv->height() > cv->width(); }

// Names arrive as UTF-8; the built-in font is CP437. Accented letters it has are mapped, the rest fall back to the plain
// letter (or '?'). Only strings with bytes >= 0x80 are touched.
static const char *fold(const char *s)
{
    static char bufs[4][44];
    static uint8_t next = 0;
    bool high = false;
    for (const char *p = s; *p; p++)
        if ((uint8_t)*p >= 0x80) { high = true; break; }
    if (!high) return s;
    // CP437 byte (or ASCII fallback) for U+00C0..U+00FF
    static const uint8_t l1[64] = {
        'A', 'A', 'A', 'A', 0x8E, 0x8F, 0x92, 0x80, 'E', 0x90, 'E', 'E', 'I', 'I', 'I', 'I',
        'D', 0xA5, 'O', 'O', 'O', 'O', 0x99, 'x', 'O', 'U', 'U', 'U', 0x9A, 'Y', 'P', 0xE1,
        0x85, 0xA0, 0x83, 'a', 0x84, 0x86, 0x91, 0x87, 0x8A, 0x82, 0x88, 0x89, 0x8D, 0xA1, 0x8C, 0x8B,
        'd', 0xA4, 0x95, 0xA2, 0x93, 'o', 0x94, '/', 'o', 0x97, 0xA3, 0x96, 0x81, 'y', 'p', 0x98};
    char *o = bufs[next++ & 3];
    size_t n = 0;
    const uint8_t *p = (const uint8_t *)s;
    while (*p && n < 43) {
        uint8_t c = *p;
        if (c < 0x80) { o[n++] = (char)c; p++; }
        else if (c == 0xC3 && p[1] >= 0x80 && p[1] <= 0xBF) { o[n++] = (char)l1[p[1] - 0x80]; p += 2; }
        else if (c == 0xC2 && p[1] == 0xB0) { o[n++] = (char)0xF8; p += 2; }           // degree sign
        else if (c == 0xC5 && p[1] == 0x93) { o[n++] = 'o'; if (n < 43) o[n++] = 'e'; p += 2; } // oe
        else if (c == 0xC5 && p[1] == 0x92) { o[n++] = 'O'; if (n < 43) o[n++] = 'E'; p += 2; }
        else {                                                                            // anything else: one '?' per character
            o[n++] = '?';
            p++;
            while ((*p & 0xC0) == 0x80) p++;
        }
    }
    o[n] = 0;
    return o;
}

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

// The built-in font has no usable degree sign: a '^' in the text is drawn as a small ring.
static int gWidth(const char *s, uint8_t sz)
{
    int w = 0;
    for (; *s; s++) w += (*s == '^' ? 5 : 6) * sz;
    return w;
}

static void drawG(int x, int y, uint8_t sz, uint16_t col, const char *s)
{
    for (; *s; s++) {
        if (*s == '^') {
            cv->drawCircle(x + 2 * sz, y + 2 * sz, sz > 1 ? sz : 1, col);
            x += 5 * sz;
        } else {
            cv->drawChar(x, y, *s, col, col, sz);
            x += 6 * sz;
        }
    }
}

static void textG(int x, int y, uint8_t maxSize, uint16_t col, const char *s)
{
    uint8_t sz = maxSize;
    while (sz > 1 && x + gWidth(s, sz) > W() - 1) sz--;
    drawG(x, y, sz, col, s);
}

static void textGC(int xc, int y, uint8_t maxSize, uint16_t col, const char *s)
{
    uint8_t sz = maxSize;
    while (sz > 1 && gWidth(s, sz) > W() - 2) sz--;
    drawG(xc - gWidth(s, sz) / 2, y, sz, col, s);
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
    // active low: duty 255 = off. PWM gives the brightness levels.
    int duty = on ? 255 * kBrightPct[g_settings.brightIdx & 3] / 100 : 0;
    analogWrite(PIN_TFT_BL, 255 - duty);
}

void Ui::applyRotation()
{
    tft.setRotation(g_settings.rotation);
    int w = (g_settings.rotation & 1) ? 240 : 135;
    int h = (g_settings.rotation & 1) ? 135 : 240;
    if (cv && cv->width() == w && cv->height() == h) return;
    delete cv;
    cv = new GFXcanvas16(w, h);
    cv->cp437(true); // CP437 glyph numbering (accented letters, degree sign)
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

    applyPalette(g_settings.night);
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
    case MODE_NAV: _navSel = (_navSel + 1) % navMenuCount(); break;
    case MODE_POS: _posSel = (_posSel + 1) % posMenuCount(); break;
    case MODE_PICK: _pickSel = (_pickSel + 1) % (_pickN + 1); break; // the last entry is BACK
    case MODE_PICK_ACT: _actSel = (_actSel + 1) % PA_ITEMS; break;
    case MODE_PICK_DEL: _confirm = !_confirm; break;
    default: editNext(); break;
    }
}

void Ui::editNext()
{
    Settings &g = g_settings;
    switch (_sel) {
    case S_ORIENT: g.rotation = (g.rotation + 1) & 3; applyRotation(); break;
    case S_BRIGHT: g.brightIdx = (g.brightIdx + 1) & 3; setBacklight(true); break;
    case S_NIGHT: g.night = !g.night; break;
    case S_TIMEOUT: g.timeoutIdx = (g.timeoutIdx + 1) & 3; break;
    case S_LED: g.fixLed = !g.fixLed; break;
    case S_COORD: g.coordFmt = (g.coordFmt + 1) % CF_COUNT; break;
    case S_TZ: g.tzIdx = (g.tzIdx + 1) % kTzCount; break;
    case S_SPEED: g.speedIdx = (g.speedIdx + 1) % kSpeedLimitCount; break;
    case S_RATE: g.rateIdx = (g.rateIdx + 1) % 3; break;
    case S_LOWBAT: g.lowBatOff = !g.lowBatOff; break;
    case S_BLEPIN: g.blePin = !g.blePin; break;
    case S_TRACK: g.trackLog = !g.trackLog; break;
    default: _confirm = !_confirm; break; // GPS reset, power off: NO / YES
    }
}

void Ui::onLong(Gnss &gnss, Battery &bat, Links &links, Trip &trip)
{
    switch (_mode) {
    case MODE_MAIN:
        if (_page == P_SET) {
            _mode = MODE_SETTINGS;
            _sel = 0;
        } else if (_page == P_POS && _nav) {
            _mode = MODE_POS;
            _posSel = 0;
            _hasMark = _nav->lastMark(_lastMark);
            NavSource::PickEntry tmp[1];
            _wpCount = _nav->pickList(tmp, 1, false, 0, 0); // are there any waypoints to list
        } else if (_page == P_NAV && _nav && !_nav->navState().active) {
            openPicker(gnss);
        } else if (_page == P_NAV && _nav && _nav->navState().active) {
            _mode = MODE_NAV;
            _navSel = 0;
        } else if (_page == P_SPEED) {
            _unit = (_unit + 1) % 3;
        } else if (_page == P_TRIP) {
            trip.reset();
        } else {
            setBacklight(false);
        }
        break;
    case MODE_NAV:
        if (_nav) {
            switch (navMenuId(_navSel)) {
            case NM_PAUSE: if (!_nav->navState().paused) _nav->pauseNav(); else _nav->resumeNav(); break;
            case NM_NEXT: _nav->nextPoint(); break;
            case NM_PREV: _nav->previousPoint(); break;
            case NM_REVERSE: _nav->reverseRoute(); break;
            case NM_STOP: _nav->stopNav(); break;
            default: break;
            }
        }
        _mode = MODE_MAIN;
        break;
    case MODE_POS:
        if (_nav) {
            switch (posMenuId(_posSel)) {
            case PM_MARK: {
                char name[28];
                NavSource::MarkResult r = _nav->markHere(name, sizeof name);
                if (r == NavSource::MARK_OK) {
                    char t[28];
                    snprintf(t, sizeof t, "MARKED %s", name);
                    showToast(t, C_OK);
                } else {
                    showToast(r == NavSource::MARK_NO_FIX ? "NO FIX" : r == NavSource::MARK_SAVE_FAILED ? "SAVE FAILED" : "WAYPOINTS FULL", C_BAD);
                }
                break;
            }
            case PM_TRACK:
                _nav->setTrackEnabled(!_nav->trackEnabled());
                showToast(_nav->trackEnabled() ? "TRACK LOG ON" : "TRACK LOG OFF", _nav->trackEnabled() ? C_OK : C_WARN);
                break;
            case PM_LAST:
                if (_hasMark && _nav->gotoWaypoint(_lastMark.id)) _page = P_NAV;
                break;
            case PM_LIST:
                openPicker(gnss);
                return; // the picker keeps the screen
            case PM_OFF: setBacklight(false); break;
            default: break;
            }
        }
        _mode = MODE_MAIN;
        break;
    case MODE_PICK:
        if (_nav && _pickSel < _pickN) { // a waypoint: what to do with it
            _mode = MODE_PICK_ACT;
            _actSel = 0;
        } else {
            _mode = MODE_MAIN;
        }
        break;
    case MODE_PICK_ACT:
        if (_actSel == PA_GO) {
            if (_nav && _pickSel < _pickN && _nav->gotoWaypoint(_pick[_pickSel].id)) _page = P_NAV;
            _mode = MODE_MAIN;
        } else if (_actSel == PA_DELETE) {
            _mode = MODE_PICK_DEL;
            _confirm = false;
        } else {
            _mode = MODE_PICK;
        }
        break;
    case MODE_PICK_DEL:
        if (_confirm && _nav && _pickSel < _pickN) {
            char t[28];
            snprintf(t, sizeof t, "DELETED %s", _pick[_pickSel].name);
            bool ok = _nav->deleteWaypoint(_pick[_pickSel].id);
            showToast(ok ? t : "DELETE FAILED", ok ? C_OK : C_BAD);
            refillPicker(gnss);
        }
        _mode = MODE_PICK;
        break;
    case MODE_SETTINGS:
        if (_sel == S_BACK) {
            _mode = MODE_MAIN;
        } else {
            _mode = MODE_EDIT;
            _confirm = false;
        }
        break;
    default: // MODE_EDIT: confirm and go back
        if (isConfirmItem(_sel)) {
            if (_confirm && _sel == S_POWER) powerOff(gnss, links);
            if (_confirm && _sel == S_GPSRESET) gnss.coldStart();
            if (_confirm && _sel == S_FORGET) links.clearBonds();
            if (_confirm && _sel == S_TRKCLEAR && _nav) {
                bool ok = _nav->clearTrack();
                showToast(ok ? "TRACK CLEARED" : "CLEAR FAILED", ok ? C_OK : C_BAD);
            }
        } else {
            settingsSave();
            if (_sel == S_RATE) gnss.applyRate();
        }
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

void Ui::update(Gnss &gnss, Battery &bat, Links &links, Trip &trip, NavSource &nav)
{
    _nav = &nav;
    handleButton(gnss, bat, links, trip);
    uint32_t now = millis();

    // navigation events: jump to the NAV page when guidance starts, wake the screen for news
    uint32_t es = nav.eventSerial();
    if (es != _navSerial) {
        _navSerial = es;
        nav::Event ev;
        if (nav.recentEvent(ev, 1000) && (ev.code == nav::EV_NAV_STARTED || ev.code == nav::EV_WP_REACHED || ev.code == nav::EV_DIST_ALERT ||
                                          ev.code == nav::EV_ROUTE_COMPLETE || ev.code == nav::EV_OFF_ROUTE || ev.code == nav::EV_BACK_ON_ROUTE)) {
            if (ev.code == nav::EV_NAV_STARTED && _mode == MODE_MAIN) _page = P_NAV;
            _lastActivity = now;
            if (!_bl) setBacklight(true);
        }
    }
    {
        char note[26];
        bool good;
        if (nav.takeNotice(note, sizeof note, good)) { showToast(note, good ? C_OK : C_BAD); _lastActivity = now; if (!_bl) setBacklight(true); }
    }
    if (_mode == MODE_POS && _page != P_POS) _mode = MODE_MAIN;
    if (_mode == MODE_NAV && !nav.navState().active) _mode = MODE_MAIN; // stopped from the host while the menu was open

    // Empty battery: warn, then power off after a minute (unless USB powers the board).
    bool empty = g_settings.lowBatOff && bat.percent() <= 2 && !bat.usbPower() && bat.volts() > 2.5f;
    if (!empty) _lowSince = 0;
    else if (!_lowSince) _lowSince = now ? now : 1;
    else if (now - _lowSince > 60000) powerOff(gnss, links);

    if (links.pairingActive() || links.pairingResult()) { // a pairing request wakes the screen and keeps it on
        _lastActivity = now;
        if (!_bl) setBacklight(true);
    }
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
    applyPalette(g_settings.night);
    cv->fillScreen(C_BG);
    if (_mode == MODE_NAV) {
        screenNavMenu();
    } else if (_mode == MODE_POS) {
        screenPosMenu(gnss);
    } else if (_mode == MODE_PICK) {
        screenPick(gnss);
    } else if (_mode == MODE_PICK_ACT) {
        screenPickAct();
    } else if (_mode == MODE_PICK_DEL) {
        screenPickDel();
    } else if (_mode != MODE_MAIN) {
        screenSettings();
    } else {
        switch (_page) {
        case P_POS: pagePosition(gnss); break;
        case P_NAV: pageNav(); break;
        case P_SPEED: pageSpeed(gnss); break;
        case P_GNSS: pageGnss(gnss); break;
        case P_TIME: pageTime(gnss); break;
        case P_TRIP: pageTrip(trip); break;
        case P_LINKS: pageLinks(gnss, bat, links); break;
        case P_BLE: pageBle(links); break;
        default: pageSettingsEntry(); break;
        }
        banner(gnss, bat);
    }
    statusBar(gnss, bat, links);
    drawToast();
    pairingOverlay(links);
    tft.drawRGBBitmap(0, 0, cv->getBuffer(), W(), H());
}

// Bottom banner, flashing: speed over the alarm limit first, then the battery.
static void fmtDistance(char *out, size_t n, uint32_t dm, bool imperial)
{
    double m = dm / 10.0;
    if (imperial) {
        double ft = m * 3.28084;
        if (ft < 1000) snprintf(out, n, "%d ft", (int)(ft + 0.5));
        else if (ft < 52800 * 10) snprintf(out, n, "%.2f mi", ft / 5280.0);
        else snprintf(out, n, "%d mi", (int)(ft / 5280.0 + 0.5));
    } else if (m < 1000) {
        snprintf(out, n, "%d m", (int)(m + 0.5));
    } else if (m < 10000) {
        snprintf(out, n, "%.2f km", m / 1000.0);
    } else if (m < 100000) {
        snprintf(out, n, "%.1f km", m / 1000.0);
    } else {
        snprintf(out, n, "%d km", (int)(m / 1000.0 + 0.5));
    }
}

static void fmtEta(char *out, size_t n, uint32_t s)
{
    if (s == nav::kEtaUnknown) snprintf(out, n, "ETA --");
    else if (s < 90) snprintf(out, n, "ETA %us", (unsigned)s);
    else if (s < 3600) snprintf(out, n, "ETA %u min", (unsigned)((s + 30) / 60));
    else snprintf(out, n, "ETA %uh%02u", (unsigned)(s / 3600), (unsigned)(s / 60 % 60));
}

// banners for these events (steady, a few seconds)
static bool navBannerEvent(const nav::Event &e)
{
    return e.code == nav::EV_WP_REACHED || e.code == nav::EV_DIST_ALERT || e.code == nav::EV_ROUTE_COMPLETE || e.code == nav::EV_BACK_ON_ROUTE;
}

uint8_t Ui::navMenuCount() const
{
    return _nav && _nav->navState().mode == nav::MODE_ROUTE ? 6 : 3;
}

uint8_t Ui::navMenuId(uint8_t i) const
{
    static const uint8_t route[6] = {NM_PAUSE, NM_NEXT, NM_PREV, NM_REVERSE, NM_STOP, NM_BACK};
    static const uint8_t go[3] = {NM_PAUSE, NM_STOP, NM_BACK};
    return navMenuCount() == 6 ? route[i % 6] : go[i % 3];
}

void Ui::banner(Gnss &gnss, Battery &bat)
{
    TinyGPSPlus &g = gnss.gps;
    uint16_t limit = kSpeedLimitKmh[g_settings.speedIdx % kSpeedLimitCount];
    char b[40];
    uint16_t bg = 0;
    bool steady = false;
    nav::Event ev;
    if (limit && gnss.fix() && g.speed.isValid() && g.speed.kmph() > limit) {
        static const char *un[] = {"km/h", "mph", "kn"};
        static const double div[] = {1.0, 1.609344, 1.852};
        snprintf(b, sizeof b, "SPEED %d  LIMIT %d %s", (int)(g.speed.kmph() / div[_unit] + 0.5), (int)(limit / div[_unit] + 0.5), un[_unit]);
        bg = C_BAD;
    } else if (_nav && _nav->navState().active && _nav->navState().offRoute) {
        char d[16];
        fmtDistance(d, sizeof d, (uint32_t)(abs(_nav->navState().xteCm) / 10), _unit == 1);
        snprintf(b, sizeof b, "OFF ROUTE %s %s", d, _nav->navState().xteCm > 0 ? "right" : "left");
        bg = C_BAD; // flashing: it stays until you are back
    } else if (_nav && _nav->recentEvent(ev, 6000) && navBannerEvent(ev)) {
        if (ev.code == nav::EV_WP_REACHED) { snprintf(b, sizeof b, "REACHED %s", fold(ev.name)); bg = C_OK; }
        else if (ev.code == nav::EV_ROUTE_COMPLETE) { snprintf(b, sizeof b, "ROUTE COMPLETE"); bg = C_OK; }
        else if (ev.code == nav::EV_BACK_ON_ROUTE) { snprintf(b, sizeof b, "BACK ON ROUTE"); bg = C_OK; }
        else {
            bool imp = _unit == 1;
            if (imp) snprintf(b, sizeof b, "%s in %d ft", fold(ev.name), (int)(ev.value * 3.28084 + 0.5));
            else snprintf(b, sizeof b, "%s in %d m", fold(ev.name), (int)ev.value);
            bg = C_WARN;
        }
        steady = true;
    } else if (g_settings.lowBatOff && _lowSince) {
        strcpy(b, "BATTERY EMPTY: POWER OFF");
        bg = C_BAD;
    } else if (bat.percent() <= 15 && !bat.usbPower()) {
        snprintf(b, sizeof b, "LOW BATTERY %u%%", bat.percent());
        bg = C_WARN;
    }
    if (!bg || (!steady && (millis() / 500) % 2)) return; // flashing: lit for half a second, dark for half
    int h = 14, y = H() - h;
    cv->fillRect(0, y, W(), h, bg);
    textCFit(W() / 2, y + 3, 1, g_settings.night ? C_BG : RGB(255, 255, 255), b);
}

// ---------------------------------------------------------------------------

void Ui::statusBar(Gnss &gnss, Battery &bat, Links &links)
{
    bool pt = portrait();
    cv->fillRect(0, 0, W(), pt ? 28 : 15, C_BAR);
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
    uint8_t cur = _mode == MODE_MAIN ? _page : _mode == MODE_NAV ? P_NAV : _mode == MODE_POS || _mode >= MODE_PICK ? _page : P_SET;
    int dx = pt ? W() - 3 - (PAGES * 8) + 4 : 70;
    int dy = pt ? 21 : 7;
    for (uint8_t i = 0; i < PAGES; i++)
        cv->fillCircle(dx + i * (pt ? 8 : 6), dy, i == cur ? 3 : 2, i == cur ? C_FG : C_DIM);

    // links
    int x = pt ? 3 : 134;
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
    int x0 = pt ? 2 : 4;
    uint16_t c = fix ? C_FG : C_DIM;
    CoordFormat cf = (CoordFormat)(g_settings.coordFmt % CF_COUNT);

    CoordText ct;
    bool have = g.location.isValid();
    formatCoord(cf, have ? g.location.lat() : 0.0, have ? g.location.lng() : 0.0, pt, ct);
    text(x0, y0, 1, C_DIM, ct.label1);
    textG(x0, y0 + 9, 3, have ? c : C_DIM, have ? ct.val1 : "-- no fix --");
    int y1 = pt ? y0 + 40 : y0 + 42;
    if (ct.label2[0]) {
        text(x0, y1, 1, C_DIM, ct.label2);
        textG(x0, y1 + 9, 3, have ? c : C_DIM, have ? ct.val2 : "-- no fix --");
    }

    if (g.altitude.isValid()) snprintf(b, sizeof b, "%d %s", (int)(metric ? g.altitude.meters() : g.altitude.feet()), metric ? "m" : "ft");
    else strcpy(b, "-- m");
    if (!pt) {
        text(4, 104, 2, C_ACC, b);
        if (g.hdop.isValid()) snprintf(b, sizeof b, "HDOP %.1f", g.hdop.hdop()); else strcpy(b, "HDOP --");
        textR(236, 108, 1, C_DIM, b);
        if (g.location.isValid()) snprintf(b, sizeof b, "age %us", (unsigned)(g.location.age() / 1000)); else b[0] = 0;
        textR(236, 120, 1, C_DIM, b);
        text(4, 124, 1, C_DIM, "hold: mark");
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
            snprintf(b, sizeof b, "%d^", (int)(g.course.deg() + 0.5) % 360);
            textG(4, 186, 2, C_ACC, b);
        } else {
            text(4, 186, 2, C_ACC, "--");
        }
        if (g.hdop.isValid()) snprintf(b, sizeof b, "HDOP %.1f", g.hdop.hdop()); else strcpy(b, "HDOP --");
        text(4, 214, 1, C_DIM, b);
        if (g.location.isValid()) snprintf(b, sizeof b, "age %us", (unsigned)(g.location.age() / 1000)); else b[0] = 0;
        textR(W() - 4, 214, 1, C_DIM, b);
        textC(W() / 2, H() - 10, 1, C_DIM, "hold: mark");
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

// Local time (UTC plus the time zone from the settings) and sunrise / sunset for the position.
void Ui::pageTime(Gnss &gnss)
{
    TinyGPSPlus &g = gnss.gps;
    bool pt = portrait();
    int tzMin = kTzQuarter[g_settings.tzIdx % kTzCount] * 15;
    char tz[16], b[40];
    formatTz(tz, sizeof tz, kTzQuarter[g_settings.tzIdx % kTzCount]);
    bool haveT = g.time.isValid() && g.date.isValid() && g.date.year() > 2000;
    DateTime utc = {0, 0, 0, 0, 0, 0}, loc = utc;
    if (haveT) {
        utc = {(int)g.date.year(), g.date.month(), g.date.day(), g.time.hour(), g.time.minute(), g.time.second()};
        loc = shiftMinutes(utc, tzMin);
    }
    char lt[16], ut[16], dt[24];
    if (haveT) {
        snprintf(lt, sizeof lt, "%02d:%02d:%02d", loc.hour, loc.minute, loc.second);
        snprintf(ut, sizeof ut, "%02d:%02d:%02d", utc.hour, utc.minute, utc.second);
        snprintf(dt, sizeof dt, "%s %04d-%02d-%02d", weekdayName(weekday(loc.year, loc.month, loc.day)), loc.year, loc.month, loc.day);
    } else {
        strcpy(lt, "--:--:--"); strcpy(ut, "--:--:--"); strcpy(dt, "no GPS time");
    }

    // sun, from the last known position
    char rs[12] = "--:--", ss[12] = "--:--", dl[32] = "";
    if (haveT && g.location.isValid()) {
        double rise, set;
        int st;
        sunTimes(g.location.lat(), g.location.lng(), utc.year, utc.month, utc.day, rise, set, st);
        if (st == 0) {
            auto fmt = [&](double utcH, char *out) {
                int m = (int)lround(utcH * 60.0) + tzMin;
                m = ((m % 1440) + 1440) % 1440;
                snprintf(out, 12, "%02d:%02d", m / 60, m % 60);
            };
            fmt(rise, rs);
            fmt(set, ss);
            int len = (int)lround((set - rise) * 60.0);
            len = ((len % 1440) + 1440) % 1440;
            snprintf(dl, sizeof dl, "daylight %dh%02dm", len / 60, len % 60);
        } else {
            strcpy(dl, st == 1 ? "polar day: no sunset" : "polar night: no sunrise");
        }
    }

    if (!pt) {
        snprintf(b, sizeof b, "LOCAL  %s", tz);
        text(6, 20, 1, C_DIM, b);
        snprintf(b, sizeof b, "UTC %s", ut);
        textR(236, 20, 1, C_DIM, b);
        text(6, 30, 3, haveT ? C_FG : C_DIM, lt);
        text(6, 58, 1, C_DIM, dt);
        text(6, 76, 1, C_DIM, "SUNRISE");
        text(126, 76, 1, C_DIM, "SUNSET");
        text(6, 87, 3, C_WARN, rs);
        text(126, 87, 3, C_WARN, ss);
        text(6, 118, 1, C_DIM, dl);
    } else {
        text(4, 34, 1, C_DIM, "LOCAL");
        text(4, 44, 1, C_DIM, tz);
        textFit(4, 56, 3, haveT ? C_FG : C_DIM, lt);
        text(4, 84, 1, C_DIM, dt);
        text(4, 98, 1, C_DIM, "UTC");
        text(4, 108, 2, C_DIM, ut);
        text(4, 140, 1, C_DIM, "SUNRISE");
        text(4, 150, 3, C_WARN, rs);
        text(4, 182, 1, C_DIM, "SUNSET");
        text(4, 192, 3, C_WARN, ss);
        textFit(4, 224, 1, C_DIM, dl);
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
        if (_nav) {
            snprintf(b, sizeof b, "LOG %lu pts", (unsigned long)_nav->trackCount());
            text(6, 122, 1, C_DIM, b);
        }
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
        if (_nav) {
            snprintf(b, sizeof b, "LOG %lu pts", (unsigned long)_nav->trackCount());
            text(4, 218, 1, C_DIM, b);
        }
        textC(W() / 2, H() - 10, 1, C_DIM, "hold: reset");
    }
}

void Ui::pageLinks(Gnss &gnss, Battery &bat, Links &links)
{
    bool pt = portrait();
    char b[48];
    const char *mode = "NMEA+LNS";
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
    bool pin = g_settings.blePin;
    const char *st = !links.bleConnected() ? "advertising"
                     : !links.bleSecured() ? (links.pairingActive() ? "pairing..." : "connected, not paired")
                     : links.bleStreaming() ? "client streaming" : "paired, no notify";
    uint16_t sc = links.bleStreaming() ? C_OK : links.bleConnected() ? C_WARN : C_FG;
    if (!pt) {
        text(6, 22, 2, C_ACC, "BLUETOOTH");
        text(6, 44, 1, C_FG, BLE_NAME);
        text(6, 58, 1, C_DIM, "Nordic UART  NMEA text");
        text(6, 70, 1, C_DIM, "Location/Nav 0x1819, 1 Hz");
        text(6, 88, 1, pin ? C_OK : C_WARN, pin ? "PIN pairing: ON (shown here)" : "PIN pairing: OFF (open)");
        text(6, 106, 2, sc, st);
    } else {
        text(4, 36, 2, C_ACC, "BLUETOOTH");
        textFit(4, 62, 1, C_FG, BLE_NAME);
        text(4, 84, 1, C_DIM, "Nordic UART");
        text(4, 96, 1, C_DIM, "NMEA text");
        text(4, 114, 1, C_DIM, "Location/Nav");
        text(4, 126, 1, C_DIM, "0x1819, 1 Hz");
        text(4, 150, 1, pin ? C_OK : C_WARN, pin ? "PIN pairing ON" : "PIN pairing OFF");
        text(4, 162, 1, C_DIM, pin ? "PIN is shown here" : "anyone can connect");
        textFit(4, 190, 1, sc, st);
    }
}

// Full-screen PIN prompt while a client is pairing, then a short result message.
void Ui::pairingOverlay(Links &links)
{
    int top = portrait() ? 28 : 15;
    int xc = W() / 2, h = H() - top;
    if (links.pairingActive()) {
        cv->fillRect(0, top, W(), h, C_BG);
        textCFit(xc, top + h * 12 / 100, 2, C_ACC, "PAIRING");
        textCFit(xc, top + h * 30 / 100, 1, C_DIM, "type this PIN");
        textCFit(xc, top + h * 30 / 100 + 11, 1, C_DIM, "on the other device");
        char pin[12];
        const char *p = links.pairingPin();
        snprintf(pin, sizeof pin, "%.3s %.3s", p, p + 3);
        textCFit(xc, top + h * 50 / 100, portrait() ? 3 : 4, C_FG, pin);
        textCFit(xc, top + h * 88 / 100, 1, C_DIM, "random, one time");
    } else if (int r = links.pairingResult()) {
        int bh = 30, y = H() - bh;
        cv->fillRect(0, y, W(), bh, r == 1 ? C_OK : C_BAD);
        if (r == 1) {
            textCFit(xc, y + 10, 2, C_BG, "PAIRED");
        } else {
            char m[24];
            snprintf(m, sizeof m, "PAIR FAIL 0x%02X", links.pairingStatus() & 0xFF); // SoftDevice status
            textCFit(xc, y + 10, 2, C_BG, m);
        }
    }
}

// Arrow pointing `deg` clockwise from straight up, inside a circle of radius r.
void Ui::drawArrow(int cx, int cy, int r, float deg, uint16_t color, bool filled)
{
    const float k = 3.14159265f / 180.0f;
    auto pt = [&](float a, float rad, int16_t &x, int16_t &y) {
        x = (int16_t)(cx + rad * sinf((deg + a) * k) + (rad * sinf((deg + a) * k) < 0 ? -0.5f : 0.5f));
        y = (int16_t)(cy - rad * cosf((deg + a) * k) + (-rad * cosf((deg + a) * k) < 0 ? -0.5f : 0.5f));
    };
    int16_t tx, ty, lx, ly, rx, ry, nx, ny;
    pt(0, (float)r, tx, ty);
    pt(-140, r * 0.85f, lx, ly);
    pt(140, r * 0.85f, rx, ry);
    pt(180, r * 0.35f, nx, ny);
    if (filled) {
        cv->fillTriangle(tx, ty, lx, ly, nx, ny, color);
        cv->fillTriangle(tx, ty, rx, ry, nx, ny, color);
    } else {
        cv->drawTriangle(tx, ty, lx, ly, nx, ny, color);
        cv->drawTriangle(tx, ty, rx, ry, nx, ny, color);
    }
}

// Guidance to the current target: an arrow (up = direction of travel while moving, north up otherwise),
// the distance, bearing, ETA.
void Ui::pageNav()
{
    const nav::State &s = _nav->navState();
    bool pt = portrait();
    int top = pt ? 28 : 15;
    int xc = W() / 2;
    if (!s.active) {
        int cy = top + (H() - top) / 2;
        textCFit(xc, cy - 26, 2, C_ACC, "NAVIGATE");
        textCFit(xc, cy, 1, C_FG, "no target");
        textCFit(xc, cy + 16, 1, C_FG, "hold: pick a waypoint");
        textCFit(xc, cy + 28, 1, C_DIM, "or send from the app");
        return;
    }
    bool imperial = _unit == 1;
    bool live = s.haveFix && s.gpsOk && !s.paused;
    uint16_t col = s.arrived ? C_OK : live ? C_ACC : C_DIM;
    char b[40];

    bool routeMode = s.mode == nav::MODE_ROUTE;
    int R = pt ? (routeMode ? 34 : 44) : 40;
    int cx = pt ? xc : 56;
    int cy = pt ? top + (routeMode ? 36 : 28) + R + 6 : top + (H() - top) / 2 - 2;
    cv->drawCircle(cx, cy, R + 5, C_DIM);
    nav::Event bev;
    bool route = s.mode == nav::MODE_ROUTE;
    bool bannerUp = (_nav->recentEvent(bev, 6000) && navBannerEvent(bev)) || s.offRoute;
    if (s.arrived) {
        cv->fillCircle(cx, cy, R * 3 / 4, C_OK); // a check mark: the bottom banner may be covering the status text
        for (int o = -1; o <= 1; o++) {
            cv->drawLine(cx - R * 35 / 100, cy + o, cx - R * 10 / 100, cy + R * 28 / 100 + o, C_BG);
            cv->drawLine(cx - R * 10 / 100, cy + R * 28 / 100 + o, cx + R * 40 / 100, cy - R * 30 / 100 + o, C_BG);
        }
    } else if (s.haveFix) {
        if (s.headingFresh) {
            drawArrow(cx, cy, R, s.bearingDeg - s.headingDeg, col, true);
            cv->fillTriangle(cx, cy - R - 9, cx - 3, cy - R - 4, cx + 3, cy - R - 4, C_DIM); // "straight ahead" mark
        } else {
            drawArrow(cx, cy, R, s.bearingDeg, col, false); // north up: needs movement for a heading
            textC(cx, cy - R - 14, 1, C_DIM, "N");
        }
    } else {
        textC(cx, cy - 4, 1, C_DIM, "no fix");
    }

    // text block
    int x0 = pt ? 4 : 116;
    int y = top + 4;
    if (route) { // route name, then the point being walked to: "3/9 Turn left"
        textFit(x0, y - 1, 1, C_DIM, fold(s.name));
        snprintf(b, sizeof b, "%u/%u %s", (unsigned)(s.leg + 1), (unsigned)s.legs, fold(s.label));
        textFit(x0, y + 10, 1, C_FG, b);
    } else {
        textFit(x0, y, 2, C_FG, fold(s.name));
    }
    int dy = pt ? cy + R + 14 : top + 26;
    if (s.haveFix) {
        fmtDistance(b, sizeof b, s.distanceDm, imperial);
        textFit(x0, dy, 3, col, b);
    } else {
        text(x0, dy + 4, 1, C_DIM, "waiting for GPS");
    }
    int ly = dy + (pt ? 30 : 30);
    if (s.haveFix && !s.arrived) {
        snprintf(b, sizeof b, "BRG %03d^", (int)(s.bearingDeg + 0.5f) % 360);
        textG(x0, ly, 1, C_FG, b);
        if (s.headingFresh) {
            snprintf(b, sizeof b, "HDG %03d^", (int)(s.headingDeg + 0.5f) % 360);
            textG(x0 + (pt ? 66 : 0), ly + (pt ? 0 : 12), 1, C_DIM, b);
        }
        fmtEta(b, sizeof b, s.etaS);
        if (route) { // and what is left of the whole route
            char rem[16];
            fmtDistance(rem, sizeof rem, s.remainingM * 10, imperial);
            size_t n = strlen(b);
            snprintf(b + n, sizeof b - n, "  %s", rem);
        }
        text(x0, ly + (pt ? 14 : 24), 1, C_DIM, b);
    }
    const char *st = s.arrived ? (route ? "ROUTE DONE" : "ARRIVED") : s.paused ? "PAUSED" : !s.gpsOk ? "GPS LOST" : nullptr;
    if (route && s.leg > 0 && s.haveFix && !st) { // cross-track: how far off the line, left or right
        int x1 = pt ? 4 : x0, x2 = W() - 5, bw = x2 - x1, by = H() - 21;
        double corr = s.corridorM ? s.corridorM : 50;
        double xt = s.xteCm / 100.0;
        bool onLine = fabs(xt) < 2.0;
        char d[16];
        fmtDistance(d, sizeof d, (uint32_t)(abs(s.xteCm) / 10), imperial);
        snprintf(b, sizeof b, onLine ? "on the line" : "%s %s", d, xt > 0 ? "right of line" : "left of line");
        uint16_t bc = fabs(xt) <= corr ? C_OK : C_BAD;
        text(x1, by - 11, 1, bc, b);
        cv->drawRect(x1, by, bw, 8, C_DIM);
        int half = bw / 2, cxm = x1 + half;
        int tick = (int)(half * 2.0 / 3.0); // the corridor edge sits at two thirds of the half width
        cv->drawFastVLine(cxm - tick, by, 8, C_DIM);
        cv->drawFastVLine(cxm + tick, by, 8, C_DIM);
        double f = xt / (corr * 1.5);
        if (f > 1) f = 1;
        if (f < -1) f = -1;
        int mx = cxm + (int)(f * (half - 3));
        cv->fillRect(mx - 2, by + 1, 5, 6, bc);
    }
    if (!bannerUp) { // the banner takes the bottom lines for a few seconds
        if (st) textCFit(pt ? xc : (x0 + W()) / 2, H() - 24, 2, s.arrived ? C_OK : s.paused ? C_WARN : C_BAD, st);
        textC(pt ? xc : (x0 + W()) / 2, H() - 10, 1, C_DIM, "hold: menu");
    }
}

void Ui::showToast(const char *text, uint16_t color)
{
    strncpy(_toast, text, sizeof _toast - 1);
    _toast[sizeof _toast - 1] = 0;
    _toastColor = color;
    _toastMs = millis() ? millis() : 1;
    _lastActivity = millis();
}

// A short confirmation over the bottom of whatever page is showing.
void Ui::drawToast()
{
    if (!_toastMs) return;
    if (millis() - _toastMs > 2500) { _toastMs = 0; return; }
    int h = 30, y = H() - h - 4;
    cv->fillRoundRect(6, y, W() - 12, h, 6, C_BG);
    cv->drawRoundRect(6, y, W() - 12, h, 6, _toastColor);
    textCFit(W() / 2, y + h / 2 - 7, 2, _toastColor, fold(_toast));
}

uint8_t Ui::posMenuCount() const
{
    return 4 + (_hasMark ? 1 : 0) + (_wpCount ? 1 : 0);
}

// MARK HERE, GO TO LAST MARK (when there is one), GO TO WAYPOINT (when there are some), TRACK, SCREEN OFF, BACK
uint8_t Ui::posMenuId(uint8_t i) const
{
    uint8_t ids[6], n = 0;
    ids[n++] = PM_MARK;
    if (_hasMark) ids[n++] = PM_LAST;
    if (_wpCount) ids[n++] = PM_LIST;
    ids[n++] = PM_TRACK;
    ids[n++] = PM_OFF;
    ids[n++] = PM_BACK;
    return ids[i % n];
}

void Ui::openPicker(Gnss &gnss)
{
    if (!_nav) return;
    bool have = gnss.fix() && gnss.gps.location.isValid();
    _pickN = _nav->pickList(_pick, NavSource::kPickMax, have, have ? gnss.gps.location.lat() : 0.0, have ? gnss.gps.location.lng() : 0.0);
    _pickSel = 0;
    _mode = MODE_PICK;
}

void Ui::refillPicker(Gnss &gnss)
{
    uint16_t keep = _pickSel;
    openPicker(gnss); // same ordering rules; opens in MODE_PICK
    _pickSel = keep < _pickN ? keep : (_pickN ? (uint16_t)(_pickN - 1) : 0);
}

// "250 m NE": distance and direction from here, or "no fix"
static void fmtTarget(char *out, size_t n, const NavSource::PickEntry &e, Gnss &gnss, bool imperial)
{
    if (!gnss.fix() || !gnss.gps.location.isValid()) {
        snprintf(out, n, "no fix");
        return;
    }
    double la = gnss.gps.location.lat(), lo = gnss.gps.location.lng();
    double d = nav::distanceM(la, lo, e.lat / 1e7, e.lon / 1e7);
    char ds[16];
    fmtDistance(ds, sizeof ds, (uint32_t)(d * 10.0 + 0.5), imperial);
    snprintf(out, n, "%s %s", ds, cardinal(nav::bearingDeg(la, lo, e.lat / 1e7, e.lon / 1e7)));
}

void Ui::screenPick(Gnss &gnss)
{
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    int mid = top + (H() - top) / 2 - 4;
    char b[40];
    if (_pickN == 0) {
        textC(xc, top + 4, 1, C_DIM, "GO TO");
        textCFit(xc, mid - 8, 2, C_WARN, "NO WAYPOINTS");
        textCFit(xc, mid + 14, 1, C_DIM, "send some from the app");
        textCFit(xc, H() - 11, 1, C_DIM, "hold: back");
        return;
    }
    if (_pickSel >= _pickN) {
        textC(xc, top + 4, 1, C_DIM, "GO TO");
        textGC(xc, mid, 3, C_FG, "BACK");
        textCFit(xc, H() - 22, 1, C_DIM, "press: first");
        textCFit(xc, H() - 11, 1, C_DIM, "hold: leave");
        return;
    }
    const NavSource::PickEntry &e = _pick[_pickSel];
    snprintf(b, sizeof b, "%s  %u/%u", e.mark ? "MARK" : "WAYPOINT", (unsigned)(_pickSel + 1), (unsigned)_pickN);
    textC(xc, top + 4, 1, e.mark ? C_OK : C_DIM, b);
    textCFit(xc, mid - 8, 2, e.mark ? C_OK : C_ACC, fold(e.name));
    fmtTarget(b, sizeof b, e, gnss, _unit == 1);
    textCFit(xc, mid + 16, 2, C_FG, b);
    textCFit(xc, H() - 22, 1, C_DIM, "press: next");
    textCFit(xc, H() - 11, 1, C_DIM, "hold: options");
}

void Ui::screenPickAct()
{
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    const NavSource::PickEntry &e = _pick[_pickSel < _pickN ? _pickSel : 0];
    textC(xc, top + 4, 1, C_DIM, e.mark ? "MARK" : "WAYPOINT");
    textCFit(xc, top + (portrait() ? 22 : 18), 2, e.mark ? C_OK : C_ACC, fold(e.name));
    static const char *names[PA_ITEMS] = {"GO THERE", "DELETE", "BACK"};
    textGC(xc, top + (H() - top) / 2 + 4, 3, _actSel == PA_DELETE ? C_BAD : C_FG, names[_actSel % PA_ITEMS]);
    textCFit(xc, H() - 22, 1, C_DIM, "press: next");
    textCFit(xc, H() - 11, 1, C_DIM, "hold: do it");
}

void Ui::screenPickDel()
{
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    const NavSource::PickEntry &e = _pick[_pickSel < _pickN ? _pickSel : 0];
    textC(xc, top + 4, 1, C_DIM, "DELETE?");
    textCFit(xc, top + (portrait() ? 22 : 18), 2, e.mark ? C_OK : C_ACC, fold(e.name));
    int vy = top + (H() - top) / 2 + 4;
    textGC(xc, vy, 3, _confirm ? C_BAD : C_OK, _confirm ? "YES" : "NO");
    cv->drawRoundRect(4, vy - 8, W() - 8, 40, 6, C_WARN);
    textCFit(xc, H() - 22, 1, C_DIM, "press: NO / YES");
    textCFit(xc, H() - 11, 1, C_DIM, _confirm ? "hold: DELETE" : "hold: cancel");
}

void Ui::screenPosMenu(Gnss &gnss)
{
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    char b[40];
    textC(xc, top + 4, 1, C_DIM, "POSITION");
    bool fix = gnss.fix();
    uint32_t n = _nav ? _nav->trackCount() : 0;
    snprintf(b, sizeof b, "%s  |  LOG %s %lu", fix ? "fix OK" : "no fix", _nav && _nav->trackEnabled() ? "ON" : "OFF", (unsigned long)n);
    textCFit(xc, top + (portrait() ? 22 : 18), 1, fix ? C_FG : C_WARN, b);
    static const char *names[] = {"MARK HERE", "LAST MARK", "GO TO...", "TRACK", "SCREEN OFF", "BACK"};
    uint8_t id = posMenuId(_posSel);
    char item[20];
    if (id == PM_TRACK) snprintf(item, sizeof item, "TRACK %s", _nav && _nav->trackEnabled() ? "OFF" : "ON");
    else strcpy(item, names[id]);
    textGC(xc, top + (H() - top) / 2 - 4, 3, id == PM_MARK || id == PM_LAST || id == PM_LIST ? C_ACC : C_FG, item);
    if (id == PM_LAST) { // which mark, and how far
        char d[24];
        fmtTarget(d, sizeof d, _lastMark, gnss, _unit == 1);
        snprintf(b, sizeof b, "%s: %s", fold(_lastMark.name), d);
        textCFit(xc, top + (H() - top) / 2 + 22, 1, C_OK, b);
    } else if (id == PM_LIST) {
        snprintf(b, sizeof b, "%u waypoints", (unsigned)_wpCount);
        textCFit(xc, top + (H() - top) / 2 + 22, 1, C_DIM, b);
    }
    textCFit(xc, H() - 22, 1, C_DIM, "press: next");
    textCFit(xc, H() - 11, 1, C_DIM, "hold: do it");
}

void Ui::screenNavMenu()
{
    const nav::State &s = _nav->navState();
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    textC(xc, top + 4, 1, C_DIM, "NAVIGATION");
    if (s.mode == nav::MODE_ROUTE) {
        char b[40];
        textCFit(xc, top + (portrait() ? 22 : 18), 1, C_FG, fold(s.name));
        snprintf(b, sizeof b, "point %u of %u", (unsigned)(s.leg + 1), (unsigned)s.legs);
        textCFit(xc, top + (portrait() ? 34 : 29), 1, C_DIM, b);
    } else {
        textCFit(xc, top + (portrait() ? 22 : 18), 1, C_FG, fold(s.name));
    }
    uint8_t id = navMenuId(_navSel % navMenuCount());
    static const char *names[] = {"PAUSE", "NEXT PT", "PREV PT", "REVERSE", "STOP", "BACK"};
    const char *item = id == NM_PAUSE && s.paused ? "RESUME" : names[id];
    textGC(xc, top + (H() - top) / 2 - 4, 3, id == NM_STOP ? C_BAD : C_ACC, item);
    textCFit(xc, H() - 22, 1, C_DIM, "press: next");
    textCFit(xc, H() - 11, 1, C_DIM, "hold: do it");
}

void Ui::pageSettingsEntry()
{
    int top = portrait() ? 30 : 17;
    int cy = top + (H() - top) / 2;
    textCFit(W() / 2, cy - 22, 2, C_ACC, "SETTINGS");
    textCFit(W() / 2, cy + 4, 1, C_FG, "display, units, GPS,");
    textCFit(W() / 2, cy + 16, 1, C_FG, "alerts, power off");
    textCFit(W() / 2, H() - 12, 1, C_DIM, "hold: open");
}

// One screen per setting: the settings carousel (MODE_SETTINGS) and its editor (MODE_EDIT).
void Ui::screenSettings()
{
    bool edit = _mode == MODE_EDIT;
    int top = portrait() ? 30 : 17;
    int xc = W() / 2;
    char b[24];
    static const char *names[SET_ITEMS] = {"ORIENTATION", "BRIGHTNESS", "NIGHT MODE", "SCREEN OFF", "FIX LED", "COORDINATES", "TIME ZONE",
                                          "SPEED ALARM", "GPS RATE", "GPS RESET", "LOW BATTERY", "BLE PIN", "TRACK LOG", "CLEAR TRACK", "FORGET PAIRED", "POWER OFF", "BACK"};
    snprintf(b, sizeof b, "SETTINGS %u/%u", _sel + 1, SET_ITEMS);
    textC(xc, top + 4, 1, C_DIM, b);
    textCFit(xc, top + (portrait() ? 22 : 18), 2, C_ACC, names[_sel]);

    Settings &g = g_settings;
    char v[24] = "";
    uint16_t vc = C_FG;
    switch (_sel) {
    case S_ORIENT: snprintf(v, sizeof v, "%d^", g.rotation * 90); break;
    case S_BRIGHT: snprintf(v, sizeof v, "%u%%", kBrightPct[g.brightIdx & 3]); break;
    case S_NIGHT: strcpy(v, g.night ? "ON" : "OFF"); vc = g.night ? C_OK : C_DIM; break;
    case S_TIMEOUT:
        if (kTimeoutMs[g.timeoutIdx & 3]) snprintf(v, sizeof v, "%us", (unsigned)(kTimeoutMs[g.timeoutIdx & 3] / 1000));
        else strcpy(v, "NEVER");
        break;
    case S_LED: strcpy(v, g.fixLed ? "ON" : "OFF"); vc = g.fixLed ? C_OK : C_DIM; break;
    case S_COORD: strcpy(v, kCoordName[g.coordFmt % CF_COUNT]); break;
    case S_TZ: formatTz(v, sizeof v, kTzQuarter[g.tzIdx % kTzCount]); break;
    case S_SPEED: {
        uint16_t lim = kSpeedLimitKmh[g.speedIdx % kSpeedLimitCount];
        static const char *un[] = {"km/h", "mph", "kn"};
        static const double div[] = {1.0, 1.609344, 1.852};
        if (!lim) { strcpy(v, "OFF"); vc = C_DIM; }
        else snprintf(v, sizeof v, "%d %s", (int)(lim / div[_unit] + 0.5), un[_unit]);
        break;
    }
    case S_RATE: snprintf(v, sizeof v, "%u Hz", kRateHz[g.rateIdx % 3]); break;
    case S_LOWBAT: strcpy(v, g.lowBatOff ? "AUTO OFF" : "WARN ONLY"); break;
    case S_BLEPIN: strcpy(v, g.blePin ? "ON" : "OFF"); vc = g.blePin ? C_OK : C_WARN; break;
    case S_TRACK: strcpy(v, g.trackLog ? "ON" : "OFF"); vc = g.trackLog ? C_OK : C_WARN; break;
    case S_GPSRESET:
    case S_FORGET:
    case S_TRKCLEAR:
    case S_POWER:
        if (edit) { strcpy(v, _confirm ? "YES" : "NO"); vc = _confirm ? C_BAD : C_OK; }
        else strcpy(v, "...");
        break;
    default: strcpy(v, "<"); break;
    }
    int vy = top + (H() - top) / 2 - 4;
    textGC(xc, vy, 3, vc, v);
    if (edit) cv->drawRoundRect(4, vy - 8, W() - 8, 40, 6, C_WARN);

    const char *h1, *h2 = nullptr;
    if (edit) {
        if (isConfirmItem(_sel)) {
            h1 = "press: NO / YES";
            h2 = !_confirm ? "hold: cancel" : _sel == S_POWER ? "hold: POWER OFF" : _sel == S_FORGET ? "hold: FORGET ALL" : _sel == S_TRKCLEAR ? "hold: CLEAR TRACK" : "hold: COLD START";
        } else {
            h1 = "press: change";
            h2 = "hold: save, back";
        }
    } else if (_sel == S_BACK) {
        h1 = "press: next"; h2 = "hold: exit settings";
    } else {
        h1 = "press: next"; h2 = "hold: edit";
    }
    textCFit(xc, H() - 22, 1, C_DIM, h1);
    textCFit(xc, H() - 11, 1, C_DIM, h2);
}
