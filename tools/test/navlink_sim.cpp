// Host build of the real NavLink server and navigation engine, driven through stdin / stdout frames.
// Used by tools/test/navlink_e2e_test.py. Test-only frames (types 0x79 to 0x7F) control virtual time, the fix, saves and reboots.
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include <vector>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "nav.h"
#include "navlink.h"
#include "tracklog.h"
#include "nmeain.h"

static navlink::WaypointStore store;
static navlink::RouteStore routes;
static nav::Engine engine;
static nav::Fix fix;
static uint32_t now = 1000;

static void emit(void *, uint8_t, const uint8_t *frame, size_t n)
{
    fwrite(frame, 1, n, stdout);
    fflush(stdout);
}

static uint32_t capacity = 0; // NAVLINK_SIM_CAP: size limit of the saved state, like the flash slot of the device
static uint32_t freeBytes() { return capacity ? (uint32_t)(capacity - navlink::stateSize(store, routes, engine)) : 12345; }

// A fake flash: two slots written alternately, the index points into the one just written (as on the device).
struct VecSink : navlink::Sink {
    std::vector<uint8_t> v;
    bool write(const uint8_t *d, size_t n) override { v.insert(v.end(), d, d + n); return true; }
};
static std::vector<uint8_t> slot[2];
static int cur = -1;
static bool failNextSave = false;
static int saves = 0;

static bool persistNow(void *)
{
    if (failNextSave) { failNextSave = false; return false; }
    VecSink sink;
    if (!navlink::saveState(sink, store, routes, engine)) return false;
    if (capacity && sink.v.size() > capacity) return false;
    int target = cur == 0 ? 1 : 0;
    slot[target] = sink.v;
    if (!navlink::reattachRoutes(routes, slot[target].data(), slot[target].size())) return false;
    cur = target;
    saves++;
    return true;
}

static navlink::Caps makeCaps()
{
    navlink::Caps c;
    c.model = "sim";
    c.fw = "test";
    c.freeBytes = freeBytes;
    c.maxRt = NAVLINK_MAX_RT;
    c.maxPts = NAV_MAX_ROUTE_PTS;
    c.features |= navlink::F_ROUTES;
    if (const char *e = getenv("NAVLINK_SIM_CAP")) c.storeCapacity = capacity = (uint32_t)atoi(e);
    if (getenv("NAVLINK_SIM_V1")) c.features &= ~(navlink::F_WP_EXT | navlink::F_STORE_DIGEST); // answers like a 0.10 device
    for (int i = 0; i < 8; i++) c.deviceId[i] = (uint8_t)(0xA0 + i);
    return c;
}

// Track log over a fake flash that survives TEST_REBOOT, like the real region. The "enabled" flag is a setting on the device.
struct SimFlash : navlink::FlashIO {
    std::vector<uint8_t> m;
    explicit SimFlash(size_t pages) : m(pages * navlink::kTrkPage, 0xFF) {}
    const uint8_t *mem(uint32_t o) override { return m.data() + o; }
    bool erase(uint32_t o) override { memset(m.data() + o, 0xFF, navlink::kTrkPage); return true; }
    bool write(uint32_t o, const void *d, size_t n) override
    {
        for (size_t i = 0; i < n; i++) m[o + i] &= ((const uint8_t *)d)[i];
        return true;
    }
};
static uint8_t trkPages = 4;
static SimFlash simFlash(64);
static navlink::TrackLog trackLog;
static navlink::TrackRecorder recorder;
static bool trackEnabled = true;

struct SimTrack : navlink::TrackAccess {
    void info(navlink::TrackInfo &i) override
    {
        i.count = trackLog.count();
        i.capacity = trackLog.capacity();
        i.firstTime = trackLog.firstTime();
        i.lastTime = trackLog.lastTime();
        i.enabled = trackEnabled;
    }
    bool read(uint32_t index, navlink::TrackPoint15 &p) override
    {
        navlink::TrackPoint t;
        if (!trackLog.read(index, t)) return false;
        p.lat = t.lat; p.lon = t.lon; p.time = t.time; p.alt = t.alt; p.flags = t.flags;
        return true;
    }
    bool clear() override { recorder.breakSegment(); return trackLog.clear(); }
    bool setEnabled(bool on) override { trackEnabled = on; if (!on) recorder.breakSegment(); return true; }
};
static SimTrack simTrack;
static uint32_t simUnix = 1700000000u; // virtual UTC, advances with the virtual clock

static navlink::Server server(store, routes, engine, makeCaps(), emit, nullptr);

static void drainEvents()
{
    nav::Event e;
    while (engine.popEvent(e)) server.onEvent(e);
}

static void advance(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 100) {
        now += 100;
        fix.ms = now;
        engine.update(fix);
        drainEvents();
        server.tick(now);
        if (now % 1000 == 0) simUnix++;
        navlink::TrackPoint tp;
        if (trackEnabled && recorder.feed(fix.valid, fix.lat, fix.lon, fix.speedMs, fix.courseValid, fix.courseDeg, fix.hdop, 100, simUnix, now, tp))
            trackLog.append(tp);
    }
}

static void ack(uint8_t type, uint8_t seq)
{
    uint8_t buf[navlink::kMaxEncoded];
    uint8_t ok = 0;
    size_t n = navlink::encodeFrame(type | 0x80, seq, &ok, 1, buf, sizeof buf);
    emit(nullptr, 0, buf, n);
}

int main()
{
#ifdef _WIN32
    _setmode(0, _O_BINARY);
    _setmode(1, _O_BINARY);
#endif
    server.setPersist(persistNow, nullptr);
    server.setTrack(&simTrack);
    if (const char *e = getenv("NAVLINK_SIM_TRK_PAGES")) trkPages = (uint8_t)atoi(e);
    trackLog.begin(simFlash, trkPages);
    navlink::FrameParser parser;
    navlink::NmeaIn nmea;
    navlink::Frame f;
    int c;
    while ((c = getchar()) != EOF) {
        // the same split as the device: NMEA text is looked at only between frames
        if (parser.idle() && c != navlink::kSof) {
            navlink::NmeaIn::Kind k = nmea.feed((uint8_t)c);
            if (k == navlink::NmeaIn::K_WPL) server.importWaypoint(nmea.name, nmea.lat, nmea.lon);
            else if (k == navlink::NmeaIn::K_RTE) server.importRoute(nmea.routeName, nmea.names, nmea.nNames);
            if (k != navlink::NmeaIn::K_NONE) {
                drainEvents();
                if (server.takeDirty()) persistNow(nullptr);
            }
        } else {
            nmea.reset();
        }
        if (!parser.feed((uint8_t)c, f)) continue;
        if (f.type == 0x7E && f.len == 4) { // TEST_ADVANCE ms:u32
            navlink::Reader r(f.payload, f.len);
            advance(r.u32());
            ack(f.type, f.seq);
        } else if (f.type == 0x7F && f.len == 14) { // TEST_SET_FIX valid:u8 lat:i32 lon:i32 speed_cm_s:u16 course_cdeg:u16 hdop_x10:u8
            navlink::Reader r(f.payload, f.len);
            fix.valid = r.u8() != 0;
            fix.lat = r.i32() / 1e7;
            fix.lon = r.i32() / 1e7;
            fix.speedMs = r.u16() / 100.0f;
            uint16_t crs = r.u16();
            fix.courseValid = crs != 0xFFFF;
            fix.courseDeg = crs / 100.0f;
            fix.hdop = r.u8() / 10.0f;
            ack(f.type, f.seq);
        } else if (f.type == 0x79 && f.len == 4) { // TEST_SET_TIME utc:u32: the virtual GPS clock (date and time)
            navlink::Reader r(f.payload, f.len);
            simUnix = r.u32();
            ack(f.type, f.seq);
        } else if (f.type == 0x7D && f.len == 1) { // TEST_FAIL_SAVE: the next save fails
            failNextSave = f.payload[0] != 0;
            ack(f.type, f.seq);
        } else if (f.type == 0x7A && f.len == 4) { // TEST_DELETE_ID: the device deletes a waypoint itself; status 0 deleted, 1 unknown
            navlink::Reader r(f.payload, f.len);
            uint8_t st = server.deleteWaypoint(r.u32()) ? 0 : 1;
            drainEvents();
            if (server.takeDirty()) persistNow(nullptr);
            uint8_t buf[navlink::kMaxEncoded];
            size_t n = navlink::encodeFrame(f.type | 0x80, f.seq, &st, 1, buf, sizeof buf);
            emit(nullptr, 0, buf, n);
        } else if (f.type == 0x7B) { // TEST_MARK: the mark-here action with the current fix and the virtual UTC, saved at once
            uint8_t st = 0;          // like the device; reply status 0 ok, 1 no fix, 2 full, 3 save failed (the mark is undone)
            if (!fix.valid) st = 1;
            else {
                navlink::Status s = navlink::markAndSave(store, fix.lat, fix.lon, 100, simUnix, persistNow, nullptr);
                if (s == navlink::S_OK) { server.takeDirty(); server.announceStoreChange(); }
                else st = s == navlink::S_INTERNAL ? 3 : 2;
            }
            if (server.takeDirty()) persistNow(nullptr);
            uint8_t buf[navlink::kMaxEncoded];
            size_t n = navlink::encodeFrame(f.type | 0x80, f.seq, &st, 1, buf, sizeof buf);
            emit(nullptr, 0, buf, n);
        } else if (f.type == 0x7C) { // TEST_REBOOT: RAM is lost, the state comes back from the saved copy
            store = navlink::WaypointStore();
            routes = navlink::RouteStore();
            engine = nav::Engine();
            trackLog = navlink::TrackLog();
            trackLog.begin(simFlash, trkPages);
            recorder.breakSegment();
            bool ok = true;
            if (cur >= 0) ok = navlink::loadState(store, routes, engine, slot[cur].data(), slot[cur].size());
            uint8_t b[2] = {ok ? (uint8_t)0 : (uint8_t)1, (uint8_t)saves};
            uint8_t buf[navlink::kMaxEncoded];
            size_t n = navlink::encodeFrame(f.type | 0x80, f.seq, b, 2, buf, sizeof buf);
            emit(nullptr, 0, buf, n);
        } else {
            server.handle(0, f, now);
            drainEvents();
            if (server.takeDirty()) persistNow(nullptr);
        }
    }
    return 0;
}
