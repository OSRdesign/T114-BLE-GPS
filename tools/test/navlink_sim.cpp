// Host build of the real NavLink server and navigation engine, driven through stdin / stdout frames.
// Used by tools/test/navlink_e2e_test.py. Test-only frames (types >= 0x7C) control virtual time and the fix.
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
    for (int i = 0; i < 8; i++) c.deviceId[i] = (uint8_t)(0xA0 + i);
    return c;
}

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
    navlink::FrameParser parser;
    navlink::Frame f;
    int c;
    while ((c = getchar()) != EOF) {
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
        } else if (f.type == 0x7D && f.len == 1) { // TEST_FAIL_SAVE: the next save fails
            failNextSave = f.payload[0] != 0;
            ack(f.type, f.seq);
        } else if (f.type == 0x7C) { // TEST_REBOOT: RAM is lost, the state comes back from the saved copy
            store = navlink::WaypointStore();
            routes = navlink::RouteStore();
            engine = nav::Engine();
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
