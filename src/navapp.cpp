#include "navapp.h"
#include "config.h"
#include "flashstore.h"
#include "settings.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

using namespace Adafruit_LittleFS_Namespace;

NavApp g_nav;

static FlashStore g_flash;
static navlink::RouteStore g_routes;

struct FlashSink : navlink::Sink {
    bool write(const uint8_t *d, size_t n) override { return g_flash.append(d, n); }
};

static bool persistThunk(void *) { return g_nav.persist(); }
static const char *NAV_FILE = "/nav"; // v0.4 location, read once to migrate
static const char *NAV_TMP = "/nav.tmp";
static const uint32_t USB_IDLE_MS = 30000; // frames go to USB only while the host keeps talking

static void emitThunk(void *ctx, uint8_t ch, const uint8_t *frame, size_t len)
{
    static_cast<NavApp *>(ctx)->emit(ch, frame, len);
}

static uint32_t freeBytesThunk() { return g_nav.freeBytes(); }

uint32_t NavApp::freeBytes() const
{
    size_t used = navlink::stateSize(_store, g_routes, _engine);
    return used >= FlashStore::capacity() ? 0 : FlashStore::capacity() - (uint32_t)used;
}

void NavApp::emit(uint8_t channel, const uint8_t *frame, size_t len)
{
    if (!_links) return;
    if (channel == 0 && millis() > _usbActiveUntil) return; // nobody on USB is speaking NavLink
    _links->navSend(channel, frame, len);
}

struct TrackAccessImpl : navlink::TrackAccess {
    NavApp &a;
    explicit TrackAccessImpl(NavApp &app) : a(app) {}
    void info(navlink::TrackInfo &i) override
    {
        i.count = a.trackCount();
        i.capacity = a.trackCapacity();
        i.enabled = a.trackEnabled();
        if (a._trkOk) {
            i.firstTime = a._trk.firstTime();
            i.lastTime = a._trk.lastTime();
        }
    }
    bool read(uint32_t index, navlink::TrackPoint15 &p) override
    {
        navlink::TrackPoint t;
        if (!a._trkOk || !a._trk.read(index, t)) return false;
        p.lat = t.lat; p.lon = t.lon; p.time = t.time; p.alt = t.alt; p.flags = t.flags;
        return true;
    }
    bool clear() override { return a.clearTrack(); }
    bool setEnabled(bool on) override { a.setTrackEnabled(on); return true; }
};
static TrackAccessImpl *g_trkAccess = nullptr;

bool NavApp::trackEnabled() const { return g_settings.trackLog; }

void NavApp::setTrackEnabled(bool on)
{
    if (g_settings.trackLog == on) return;
    g_settings.trackLog = on;
    settingsSave();
    _rec.breakSegment(); // the next point starts a new segment
}

bool NavApp::clearTrack()
{
    if (!_trkOk) return false;
    _rec.breakSegment();
    return _trk.clear();
}

static void fillPick(NavSource::PickEntry &e, const navlink::Waypoint &w)
{
    e.id = w.id;
    strncpy(e.name, w.name, sizeof e.name - 1);
    e.name[sizeof e.name - 1] = 0;
    e.lat = w.lat;
    e.lon = w.lon;
    e.mark = (w.id & 0x80000000u) != 0;
}

uint16_t NavApp::pickList(PickEntry *out, uint16_t cap, bool haveFix, double lat, double lon)
{
    static uint16_t order[NAVLINK_MAX_WP];
    size_t n = navlink::pickOrder(_store, haveFix, lat, lon, order, cap < NAVLINK_MAX_WP ? cap : NAVLINK_MAX_WP);
    for (size_t i = 0; i < n; i++) fillPick(out[i], *_store.at(order[i]));
    return (uint16_t)n;
}

bool NavApp::lastMark(PickEntry &e)
{
    const navlink::Waypoint *best = nullptr;
    for (size_t i = 0; i < _store.count(); i++) {
        const navlink::Waypoint *w = _store.at(i);
        if ((w->id & 0x80000000u) && !(w->flags & 1) && (!best || (w->id & 0x7FFFFFFFu) > (best->id & 0x7FFFFFFFu))) best = w;
    }
    if (!best) return false;
    fillPick(e, *best);
    return true;
}

bool NavApp::gotoWaypoint(uint32_t id) { return _server->gotoWaypoint(id, millis()); }

bool NavApp::deleteWaypoint(uint32_t id) { return _server->deleteWaypoint(id); }

void NavApp::setNotice(const char *text, bool good)
{
    strncpy(_notice, text, sizeof _notice - 1);
    _notice[sizeof _notice - 1] = 0;
    _noticeGood = good;
    _noticePending = true;
}

bool NavApp::takeNotice(char *text, size_t cap, bool &good)
{
    if (!_noticePending) return false;
    _noticePending = false;
    strncpy(text, _notice, cap - 1);
    text[cap - 1] = 0;
    good = _noticeGood;
    return true;
}

// A WPL or RTE sentence arrived on USB.
void NavApp::nmeaDone(navlink::NmeaIn::Kind k)
{
    using namespace navlink;
    char t[26];
    if (k == NmeaIn::K_WPL) {
        bool changed = false;
        Status st = _server->importWaypoint(_nmea.name, _nmea.lat, _nmea.lon, &changed);
        if (st == S_OK) { if (changed) { snprintf(t, sizeof t, "GOT %s", _nmea.name); setNotice(t, true); } }
        else setNotice(st == S_FULL ? "WAYPOINTS FULL" : "WPL REFUSED", false);
    } else if (k == NmeaIn::K_RTE) {
        Status st = _server->importRoute(_nmea.routeName, _nmea.names, _nmea.nNames);
        if (st == S_OK) { snprintf(t, sizeof t, "GOT ROUTE %s", _nmea.routeName); setNotice(t, true); }
        else setNotice(st == S_NOT_FOUND ? "ROUTE: UNKNOWN WP" : st == S_FULL ? "ROUTES FULL" : "ROUTE REFUSED", false);
    }
}

NavSource::MarkResult NavApp::markHere(char *name, size_t cap)
{
    if (!_fixMs || millis() - _fixMs > 3000) return MARK_NO_FIX;
    // Saved before anyone sees it (screen or host): a power cut can no longer let the next boot hand out the same id again.
    // A failed save undoes the mark (navlink::markAndSave).
    navlink::Waypoint w;
    navlink::Status st = navlink::markAndSave(_store, _fixLat, _fixLon, _fixAlt, _fixUnix, persistThunk, nullptr, &w);
    if (st == navlink::S_INTERNAL) return MARK_SAVE_FAILED;
    if (st != navlink::S_OK) return MARK_FULL;
    _pending = false;     // the save carried every earlier change as well
    _server->takeDirty();
    _server->announceStoreChange();
    if (name && cap) {
        strncpy(name, w.name, cap - 1);
        name[cap - 1] = 0;
    }
    return MARK_OK;
}

void NavApp::begin(Links &links)
{
    _links = &links;
    navlink::Caps caps;
    caps.model = "T114";
    caps.fw = FW_VERSION;
    caps.freeBytes = freeBytesThunk;
    caps.maxRt = NAVLINK_MAX_RT;
    caps.maxPts = NAV_MAX_ROUTE_PTS;
    caps.features |= navlink::F_ROUTES;
    caps.storeCapacity = FlashStore::capacity();
    uint32_t id0 = NRF_FICR->DEVICEID[0], id1 = NRF_FICR->DEVICEID[1];
    for (int i = 0; i < 4; i++) {
        caps.deviceId[i] = (id0 >> (8 * i)) & 0xFF;
        caps.deviceId[4 + i] = (id1 >> (8 * i)) & 0xFF;
    }
    _server = new navlink::Server(_store, g_routes, _engine, caps, emitThunk, this);
    _server->setPersist(persistThunk, nullptr);
    g_flash.begin();
    load();
    _trkOk = _trk.begin(_trkFlash, NrfTrackFlash::kPages);
    g_trkAccess = new TrackAccessImpl(*this);
    if (_trkOk) _server->setTrack(g_trkAccess);
}

void NavApp::load()
{
    size_t len = 0;
    const uint8_t *p = g_flash.data(len);
    if (p && navlink::loadState(_store, g_routes, _engine, p, len)) return;
    // nothing in the dedicated store yet: take over what v0.4 kept in the LittleFS, and move it
    File f(InternalFS);
    bool ok = f.open(NAV_FILE, FILE_O_READ);
    if (!ok) ok = f.open(NAV_TMP, FILE_O_READ); // a power cut between writing and renaming leaves the temp file
    if (!ok) return;
    static uint8_t buf[2048];
    size_t n = f.read(buf, sizeof buf);
    f.close();
    if (navlink::loadState(_store, g_routes, _engine, buf, n)) {
        saveNow();
        InternalFS.remove(NAV_FILE);
        InternalFS.remove(NAV_TMP);
    }
}

bool NavApp::saveNow()
{
    if (!g_flash.beginWrite()) return false;
    FlashSink sink;
    if (!navlink::saveState(sink, _store, g_routes, _engine) || !g_flash.finishWrite()) {
        g_flash.abortWrite();
        return false;
    }
    // the routes now live in the new slot; the old one is erased by the next save
    size_t len = 0;
    const uint8_t *p = g_flash.data(len);
    return p && navlink::reattachRoutes(g_routes, p, len);
}

bool NavApp::recentEvent(nav::Event &e, uint32_t maxAgeMs) const
{
    if (!_eventSerial || millis() - _lastMs > maxAgeMs) return false;
    e = _last;
    return true;
}

bool NavApp::arrivedRecently(uint32_t ms) const { return _arrivedMs && millis() - _arrivedMs < ms; }

bool NavApp::pauseNav()
{
    bool ok = _engine.pause();
    if (ok) _server->markDirty();
    return ok;
}

bool NavApp::resumeNav()
{
    bool ok = _engine.resume(millis());
    if (ok) _server->markDirty();
    return ok;
}

bool NavApp::nextPoint()
{
    bool ok = _engine.next(millis());
    if (ok) _server->markDirty();
    return ok;
}

bool NavApp::previousPoint()
{
    bool ok = _engine.previous(millis());
    if (ok) _server->markDirty();
    return ok;
}

bool NavApp::reverseRoute()
{
    bool ok = _engine.reverseRoute(millis());
    if (ok) _server->markDirty();
    return ok;
}

void NavApp::stopNav()
{
    _engine.stop(millis());
    _server->markDirty();
}

struct LnsHostImpl : navlink::LnsHost {
    NavApp &a;
    explicit LnsHostImpl(NavApp &app) : a(app) {}
    uint16_t routeCount() override { return (uint16_t)g_routes.count(); }
    bool routeName(uint16_t i, char *out, size_t cap) override
    {
        const navlink::RouteInfo *r = g_routes.at(i);
        if (!r) return false;
        strncpy(out, r->name, cap - 1);
        out[cap - 1] = 0;
        return true;
    }
    bool selectRoute(uint16_t i) override
    {
        const navlink::RouteInfo *r = g_routes.at(i);
        if (!r) return false;
        bool ok = a._engine.startRoute(r->id, r->name, r->corridor, (r->flags & 1) != 0, navlink::StoredPoints(*r), false,
                                       nav::START_FIRST, 0, millis());
        if (ok) a._server->markDirty();
        return ok;
    }
    bool navStop() override
    {
        if (!a._engine.state().active) return false;
        a.stopNav();
        return true;
    }
    bool navStart() override
    {
        const nav::State &s = a._engine.state();
        if (!s.active) return false;
        if (s.paused) return a.resumeNav();
        if (s.mode != nav::MODE_ROUTE) return true;
        bool ok = a._engine.restart(millis());
        if (ok) a._server->markDirty();
        return ok;
    }
    bool navPause() override { return a.pauseNav(); }
    bool navContinue() override { return a.resumeNav(); }
    bool navSkip() override { return a.nextPoint(); }
    bool navNearest() override
    {
        bool ok = a._engine.nearest(millis());
        if (ok) a._server->markDirty();
        return ok;
    }
};

void NavApp::pumpGuidance(Gnss &gnss, Links &links, uint32_t now)
{
    uint8_t req[20], resp[20];
    size_t len = 0;
    if (links.lnsTakeRequest(req, len)) {
        LnsHostImpl host(*this);
        size_t n = navlink::lnsControlPoint(req, len, host, resp, sizeof resp);
        if (n) links.lnsRespond(resp, n);
    }

    if (now - _guideMs < 1000) return;
    _guideMs = now;
    const nav::State &st = _engine.state();
    if (!st.active) return;

    navlink::NavNmea n;
    if (navlink::buildNavNmea(st, n)) {
        for (size_t i = 0; i < n.count; i++) links.sendNmea(n.line[i], n.len[i]);
    }

    TinyGPSPlus &g = gnss.gps;
    navlink::UtcTime t;
    if (g.date.isValid() && g.time.isValid() && g.date.year() > 2000) {
        t.valid = true;
        t.year = g.date.year();
        t.month = g.date.month();
        t.day = g.date.day();
        t.hour = g.time.hour();
        t.minute = g.time.minute();
        t.second = g.time.second();
    }
    uint8_t v[navlink::kLnsNavMax];
    size_t vl = navlink::encodeLnsNavigation(st, t, v, sizeof v);
    if (vl) links.notifyLnsNavigation(v, vl);
}

void NavApp::pumpChannel(uint8_t ch, Links &links, uint32_t now)
{
    uint8_t buf[128];
    navlink::Frame f;
    for (int round = 0; round < 4; round++) { // at most 512 bytes per pass, so the screen keeps its rhythm
        size_t n = links.navRead(ch, buf, sizeof buf);
        if (!n) return;
        for (size_t i = 0; i < n; i++) {
            if (ch == 0) {
                // NMEA text is only looked at between NavLink frames (a frame starts with 0xC0)
                if (_parser[0].idle() && buf[i] != navlink::kSof) nmeaDone(_nmea.feed(buf[i]));
                else _nmea.reset();
            }
            if (_parser[ch].feed(buf[i], f)) {
                if (ch == 0) _usbActiveUntil = now + USB_IDLE_MS;
                _server->handle(ch, f, now);
            }
        }
    }
}

void NavApp::update(Gnss &gnss, Links &links)
{
    uint32_t now = millis();
    pumpChannel(0, links, now);
    pumpChannel(1, links, now);

    // connection bookkeeping: a new client always starts with nothing subscribed
    bool bleReady = links.navBleReady();
    if (!bleReady && _bleWasReady) {
        _server->channelClosed(1);
        _parser[1] = navlink::FrameParser();
    }
    _bleWasReady = bleReady;
    if (_usbActiveUntil && now > _usbActiveUntil) {
        _usbActiveUntil = 0;
        _server->channelClosed(0);
        _parser[0] = navlink::FrameParser();
    }

    // feed the engine at most 5 times a second
    if (now - _lastFixMs >= 200) {
        _lastFixMs = now;
        nav::Fix f;
        TinyGPSPlus &g = gnss.gps;
        f.valid = gnss.fix() && g.location.isValid();
        if (f.valid) {
            f.lat = g.location.lat();
            f.lon = g.location.lng();
            f.speedMs = g.speed.isValid() ? (float)g.speed.mps() : 0.0f;
            f.courseValid = g.course.isValid();
            f.courseDeg = f.courseValid ? (float)g.course.deg() : 0.0f;
            f.hdop = g.hdop.isValid() ? (float)g.hdop.hdop() : 0.0f;
        }
        f.ms = now;
        _engine.update(f);
        uint32_t unixT = 0;
        if (g.date.isValid() && g.time.isValid())
            unixT = navlink::unixTime(g.date.year(), g.date.month(), g.date.day(), g.time.hour(), g.time.minute(), g.time.second());
        if (f.valid) {
            _fixMs = now;
            _fixLat = f.lat;
            _fixLon = f.lon;
            _fixAlt = g.altitude.isValid() ? (int)(g.altitude.meters() + (g.altitude.meters() < 0 ? -0.5 : 0.5)) : -32768;
            // the time of this fix for "mark here": only a fresh date and time (markWaypoint drops values before 2024)
            _fixUnix = (g.date.age() < 3000 && g.time.age() < 3000) ? unixT : 0;
        }
        if (_trkOk && g_settings.trackLog) {
            navlink::TrackPoint tp;
            if (_rec.feed(f.valid, f.lat, f.lon, f.speedMs, f.courseValid, f.courseDeg, f.hdop, _fixAlt, unixT, now, tp)) _trk.append(tp);
        }
    }

    pumpGuidance(gnss, links, now);

    nav::Event ev;
    while (_engine.popEvent(ev)) {
        _last = ev;
        _lastMs = now;
        _eventSerial++;
        if (ev.code == nav::EV_WP_REACHED || ev.code == nav::EV_ROUTE_COMPLETE) _arrivedMs = now;
        _server->onEvent(ev);
    }
    _server->tick(now);

    // persist changes after a short quiet time (fewer flash writes)
    if (_server->takeDirty()) {
        _pending = true;
        _dirtyMs = now;
    }
    if (_pending && now - _dirtyMs > 2000) {
        _pending = false;
        saveNow();
    }
}
