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
#include "navsource.h"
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

// ---- navigation: the real engine behind the NavSource interface ----
struct FakeNav : NavSource {
    nav::Engine eng;
    nav::Event last;
    uint32_t lastMs = 0, serial = 0;
    const nav::State &navState() const override { return eng.state(); }
    bool recentEvent(nav::Event &e, uint32_t maxAge) const override
    {
        if (!serial || g_ms - lastMs > maxAge) return false;
        e = last;
        return true;
    }
    uint32_t eventSerial() const override { return serial; }
    bool pauseNav() override { return eng.pause(); }
    bool resumeNav() override { return eng.resume(g_ms); }
    void stopNav() override { eng.stop(g_ms); pump(); }
    bool nextPoint() override { return eng.next(g_ms); }
    bool previousPoint() override { return eng.previous(g_ms); }
    bool reverseRoute() override { return eng.reverseRoute(g_ms); }
    MarkResult markResult = MARK_OK;
    bool trkOn = true;
    uint32_t trkN = 1234;
    MarkResult markHere(char *name, size_t cap) override
    {
        if (markResult == MARK_OK) snprintf(name, cap, "Mark 4");
        return markResult;
    }
    uint32_t trackCount() const override { return trkN; }
    uint32_t trackCapacity() const override { return 8160; }
    bool trackEnabled() const override { return trkOn; }
    void setTrackEnabled(bool on) override { trkOn = on; }
    bool clearTrack() override { trkN = 0; return true; }
    std::vector<PickEntry> picks;
    uint32_t wentTo = 0;
    uint16_t pickList(PickEntry *out, uint16_t cap, bool, double, double) override
    {
        uint16_t n = 0;
        for (const PickEntry &p : picks) if (n < cap) out[n++] = p;
        return n;
    }
    bool lastMark(PickEntry &e) override
    {
        for (const PickEntry &p : picks) if (p.mark) { e = p; return true; }
        return false;
    }
    bool gotoWaypoint(uint32_t id) override { wentTo = id; return true; }
    bool takeNotice(char *, size_t, bool &) override { return false; }
    bool deleteWaypoint(uint32_t id) override
    {
        for (size_t i = 0; i < picks.size(); i++)
            if (picks[i].id == id) { picks.erase(picks.begin() + i); return true; }
        return false;
    }
    void pump()
    {
        nav::Event e;
        while (eng.popEvent(e)) { last = e; lastMs = g_ms; serial++; }
    }
    void post(uint8_t code, int32_t value, const char *name)
    {
        last = nav::Event();
        last.code = code; last.value = value;
        strncpy(last.name, name, 24);
        lastMs = g_ms; serial++;
    }
    void fix(double lat, double lon, double speed, double course)
    {
        nav::Fix f;
        f.valid = true; f.lat = lat; f.lon = lon; f.speedMs = (float)speed;
        f.courseValid = speed > 0.1; f.courseDeg = (float)course; f.hdop = 1.1f; f.ms = g_ms;
        eng.update(f);
        pump();
    }
};
static FakeNav fakeNav;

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
static void update() { ui.update(gnss, bat, links, trip, fakeNav); }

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
    fprintf(stderr, "shot %s page %d mode %d xte %d off %d ms %u\n", name, (int)ui._page, (int)ui._mode, (int)fakeNav.eng.state().xteCm, (int)fakeNav.eng.state().offRoute, (unsigned)g_ms);
    save(dir, name);
}

static void routeScenes(const char *dir, const char *rn)
{
    char name[64];
    // a hiking route north-east of the Eiffel Tower, 7 points
    std::vector<nav::RoutePoint> pts;
    const char *labels[] = {"Start", "Pont", "Turn left", "Lookout", "Col", "Hut", "Summit"};
    double la = 48.8571, lo = 2.2918;
    for (int i = 0; i < 7; i++) {
        nav::RoutePoint p;
        p.lat = (int32_t)llround(la * 1e7);
        p.lon = (int32_t)llround(lo * 1e7);
        strncpy(p.label, labels[i], 12);
        pts.push_back(p);
        nav::destination(la, lo, 20 + 15 * i, 380 + 40 * i, la, lo);
    }
    nav::ArrayPoints src(pts.data(), (uint16_t)pts.size());
    fakeNav.eng = nav::Engine();
    fakeNav.eng.startRoute(7, "Sentier des Crêtes", 40, false, src, false, nav::START_INDEX, 3, g_ms);
    fakeNav.pump();
    update();
    // standing on the leg line, then 35 m beside it, then 90 m beside it
    double a1 = pts[2].lat / 1e7, o1 = pts[2].lon / 1e7, a2 = pts[3].lat / 1e7, o2 = pts[3].lon / 1e7;
    double brg = nav::bearingDeg(a1, o1, a2, o2), len = nav::distanceM(a1, o1, a2, o2);
    double pl, po;
    nav::destination(a1, o1, brg, len * 0.45, pl, po);
    double sl, so;
    nav::destination(pl, po, brg + 90, 22, sl, so);
    for (int i = 0; i < 20; i++) { g_ms += 1000; fakeNav.fix(sl, so, 1.4, brg); ui._lastActivity = g_ms; }
    snprintf(name, sizeof name, "route_%s_track", rn); shot(dir, name);
    nav::destination(pl, po, brg - 90, 90, sl, so);
    for (int i = 0; i < 12; i++) { g_ms += 1000; fakeNav.fix(sl, so, 1.4, brg); ui._lastActivity = g_ms; }
    fprintf(stderr, "off: xte %d offRoute %d leg %d\n", (int)fakeNav.eng.state().xteCm, (int)fakeNav.eng.state().offRoute, (int)fakeNav.eng.state().leg);
    snprintf(name, sizeof name, "route_%s_off", rn); shot(dir, name);
    g_ms = (g_ms / 1000 + 1) * 1000;
    snprintf(name, sizeof name, "route_%s_off_lit", rn); shot(dir, name);
    press(true); // hold: route menu
    snprintf(name, sizeof name, "route_%s_menu", rn); shot(dir, name);
    press(false);
    snprintf(name, sizeof name, "route_%s_menu_next", rn); shot(dir, name);
    ui._lastActivity = g_ms;
    press(true); // NEXT PT: skips a point and closes the menu
    // arrive at the last point
    fakeNav.eng.restart(g_ms);
    while (fakeNav.eng.next(g_ms)) {}
    for (int i = 0; i < 6; i++) { g_ms += 1000; fakeNav.fix(pts[6].lat / 1e7, pts[6].lon / 1e7, 0.0, brg); ui._lastActivity = g_ms; }
    snprintf(name, sizeof name, "route_%s_done", rn); shot(dir, name);
    fakeNav.stopNav();
}

// go to from the device: the position menu entries and the waypoint picker
static void addPick(std::vector<NavSource::PickEntry> &v, uint32_t id, const char *name, double lat, double lon, bool mark)
{
    NavSource::PickEntry e;
    e.id = id;
    memset(e.name, 0, sizeof e.name);
    strncpy(e.name, name, 24);
    e.lat = (int32_t)(lat * 1e7);
    e.lon = (int32_t)(lon * 1e7);
    e.mark = mark;
    v.push_back(e);
}

static void pickScenes(const char *dir, const char *rn)
{
    char name[64];
    fakeNav.picks.clear();
    addPick(fakeNav.picks, 0x80000003u, "Mark 3", 48.8583, 2.2931, true);
    addPick(fakeNav.picks, 0x80000001u, "Mark 1", 48.8606, 2.3376, true);
    addPick(fakeNav.picks, 11, "Tour Eiffel", 48.8584, 2.2945, false);
    addPick(fakeNav.picks, 12, "Sacr\xC3\xA9-C\xC5\x93ur", 48.8867, 2.3431, false);
    ui = Ui();
    ui.begin();
    ui._lastActivity = g_ms;
    update();
    press(true);                       // position menu
    press(false);                      // LAST MARK
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_last", rn);
    shot(dir, name);
    press(false);                      // GO TO...
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_menu_list", rn);
    shot(dir, name);
    press(true);                       // the picker opens on the newest mark
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_mark", rn);
    shot(dir, name);
    press(false); press(false); press(false); // 4th entry: an accented name
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_wp", rn);
    shot(dir, name);
    press(false);                      // BACK
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_back", rn);
    shot(dir, name);
    press(false);                      // the first entry again
    press(true);                       // hold: what to do with it
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_act", rn);
    shot(dir, name);
    press(false);                      // DELETE
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_act_del", rn);
    shot(dir, name);
    press(true);                       // confirmation, NO first
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_confirm", rn);
    shot(dir, name);
    press(false);                      // YES
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_confirm_yes", rn);
    shot(dir, name);
    press(true);                       // deleted: back in the list, which is one shorter
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_deleted", rn);
    shot(dir, name);
    press(true);                       // options of the entry now showing, GO THERE
    press(true);
    fprintf(stderr, "went to %u\n", (unsigned)fakeNav.wentTo);
    // the NAVIGATE page with no target offers the picker
    fakeNav.eng.stop(g_ms);
    fakeNav.pump();
    ui = Ui();
    ui.begin();
    ui._lastActivity = g_ms;
    update();
    press(false);                      // NAV page
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_navpage", rn);
    shot(dir, name);
    fakeNav.picks.clear();
    press(true);                       // hold: picker without waypoints
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "pick_%s_empty", rn);
    shot(dir, name);
}

// mark here and the track log: the position menu, the confirmations
static void markScenes(const char *dir, const char *rn)
{
    char name[64];
    ui = Ui();
    ui.begin();
    ui._lastActivity = g_ms;
    update();
    press(true); // hold on the position page: menu
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "mark_%s_menu", rn);
    shot(dir, name);
    press(false);
    ui._lastActivity = g_ms;
    snprintf(name, sizeof name, "mark_%s_menu_track", rn);
    shot(dir, name);
    press(false); press(false); press(false); // screen off, back, mark here
    ui._lastActivity = g_ms;
    press(true);
    snprintf(name, sizeof name, "mark_%s_toast", rn);
    shot(dir, name);
    g_ms += 3000;
    ui._lastActivity = g_ms;
    fakeNav.markResult = NavSource::MARK_NO_FIX;
    press(true); press(true);   // menu again, mark: no fix
    snprintf(name, sizeof name, "mark_%s_nofix", rn);
    shot(dir, name);
    fakeNav.markResult = NavSource::MARK_OK;
    g_ms += 3000;
    ui._lastActivity = g_ms;
    update();
}

static void navScenes(const char *dir, const char *rn)
{
    char name[64];
    double plat = 48.8571, plon = 2.2918, tlat, tlon;
    nav::destination(plat, plon, 40, 850, tlat, tlon);
    auto start = [&](const char *who) {
        fakeNav.eng = nav::Engine();
        nav::Config c = fakeNav.eng.config();
        c.alertM[0] = 500; c.alertM[1] = 100;
        fakeNav.eng.setConfig(c);
        fakeNav.eng.startGoto(tlat, tlon, who, 0, g_ms);
        fakeNav.pump();
        update(); // the new target brings the screen to the NAV page
    };
    start("Cabane du Col");
    for (int i = 0; i < 15; i++) { g_ms += 1000; fakeNav.fix(plat, plon, 3.0, 15.0); ui._lastActivity = g_ms; }
    snprintf(name, sizeof name, "nav_%s_moving", rn); shot(dir, name);
    for (int i = 0; i < 14; i++) { g_ms += 1000; fakeNav.fix(plat, plon, 0.0, 15.0); ui._lastActivity = g_ms; }
    snprintf(name, sizeof name, "nav_%s_northup", rn); shot(dir, name);
    fakeNav.post(nav::EV_DIST_ALERT, 500, "Cabane du Col");
    snprintf(name, sizeof name, "nav_%s_alert", rn); shot(dir, name);
    fakeNav.pauseNav();
    snprintf(name, sizeof name, "nav_%s_paused", rn); shot(dir, name);
    press(true); // hold: navigation menu
    snprintf(name, sizeof name, "nav_%s_menu", rn); shot(dir, name);
    press(false);
    snprintf(name, sizeof name, "nav_%s_menu_stop", rn); shot(dir, name);
    press(false); press(false);   // back to the first entry
    press(true);                  // RESUME / PAUSE entry: resumes and leaves the menu
    for (int i = 0; i < 6; i++) { g_ms += 1000; fakeNav.fix(tlat, tlon, 0.0, 15.0); }
    snprintf(name, sizeof name, "nav_%s_arrived", rn); shot(dir, name);
    fakeNav.stopNav();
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

    static const char *pages[] = {"position", "nav", "speed", "gnss", "time", "trip", "links", "ble", "settings"};
    const int rotations[2] = {1, 0}; // landscape, portrait
    const char *rotName[2] = {"land", "port"};
    for (int r = 0; r < 2; r++) {
        g_settings.rotation = rotations[r];
        ui = Ui();
        ui.begin();
        update();
        for (int p = 0; p < 9; p++) {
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
        navScenes(dir, rotName[r]);
        routeScenes(dir, rotName[r]);
        markScenes(dir, rotName[r]);
        pickScenes(dir, rotName[r]);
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
        for (int i = 0; i < 8; i++) press(false); // to the Settings page
        press(true);                              // open the carousel
        for (int s = 0; s < 17; s++) {
            char name[64];
            snprintf(name, sizeof name, "set_%s_%d", rotName[r], s);
            shot(dir, name);
            if (s != 16) {
                bool confirm = s == 9 || s == 13 || s == 14 || s == 15;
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
