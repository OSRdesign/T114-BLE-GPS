// Host build of the real NavLink server and navigation engine, driven through stdin / stdout frames.
// Used by tools/test/navlink_e2e_test.py. Test-only frames (types >= 0x7C) control virtual time and the fix.
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "nav.h"
#include "navlink.h"

static navlink::WaypointStore store;
static nav::Engine engine;
static nav::Fix fix;
static uint32_t now = 1000;

static void emit(void *, uint8_t, const uint8_t *frame, size_t n)
{
    fwrite(frame, 1, n, stdout);
    fflush(stdout);
}

static uint32_t freeBytes() { return 12345; }

static navlink::Caps makeCaps()
{
    navlink::Caps c;
    c.model = "sim";
    c.fw = "test";
    c.freeBytes = freeBytes;
    for (int i = 0; i < 8; i++) c.deviceId[i] = (uint8_t)(0xA0 + i);
    return c;
}

static navlink::Server server(store, engine, makeCaps(), emit, nullptr);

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
        } else {
            server.handle(0, f, now);
            drainEvents();
        }
    }
    return 0;
}
