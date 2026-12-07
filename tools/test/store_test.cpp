// NavLink v1.1 (firmware 0.11) checks: crc32 table, wp2 records, waypoint time rules, the mark sequence, the store digest, the
// image sections, compatibility with the 0.10.0 parser in both directions, and power cuts during a save through the real
// FlashStore (src/flashstore.cpp) on a fake flash that behaves like the Adafruit core's page cache.
// Built by run_nav_tests.py with NAVLINK_MAX_WP=128 / NAVLINK_MAX_RT=16 (the firmware's limits) and tools/test/shim.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <memory>
#include <vector>
#include "nav.h"
#include "navlink.h"
#include "flashstore.h"
#define navlink navlink010
#include "v010/navlink.h"
#undef navlink

static int failures = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

using navlink::Waypoint;
using navlink::WaypointStore;
using navlink::RouteStore;

// ---------------------------------------------------------------------------
// fake flash: two slots at FlashStore::kBase, NOR semantics (erase to 0xFF, programming only clears bits), the core's
// one page write cache, and a power cut after a given number of physical operations (a page erase or one programmed byte).

static const uint32_t kPage = FlashStore::kPage;
static std::vector<uint8_t> g_mem(2 * FlashStore::kSlotBytes, 0xFF);
static long g_cutAfter = -1; // -1: no cut
static long g_ops = 0;
static bool g_dead = false;  // the cut happened: nothing reaches the flash any more (RAM is thrown away at the reboot)
static uint32_t g_rng = 1;
static uint32_t rnd() { g_rng = g_rng * 1103515245u + 12345u; return g_rng >> 8; }

const uint8_t *fake_flash_mem(uint32_t addr) { return g_mem.data() + (addr - FlashStore::kBase); }
static uint8_t *memAt(uint32_t addr) { return g_mem.data() + (addr - FlashStore::kBase); }

static bool cutNow()
{
    if (g_dead) return true;
    g_ops++;
    if (g_cutAfter >= 0 && g_ops > g_cutAfter) { g_dead = true; return true; }
    return false;
}

static void physErase(uint32_t page)
{
    bool wasAlive = !g_dead;
    if (cutNow()) {
        if (wasAlive) for (uint32_t i = 0; i < kPage; i++) memAt(page)[i] = (uint8_t)rnd(); // an erase cut short: garbage
        return;
    }
    memset(memAt(page), 0xFF, kPage);
}

static void physProgram(uint32_t addr, const uint8_t *src, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        if (cutNow()) return;
        memAt(addr)[i] &= src[i];
    }
}

static const uint32_t kNoPage = 0xFFFFFFFFu;
static uint32_t g_cacheAddr = kNoPage;
static uint8_t g_cache[4096];

void flash_nrf5x_flush(void)
{
    if (g_cacheAddr == kNoPage) return;
    if (memcmp(memAt(g_cacheAddr), g_cache, kPage) != 0) { // the core skips a page that already holds the data
        physErase(g_cacheAddr);
        physProgram(g_cacheAddr, g_cache, kPage);
    }
    g_cacheAddr = kNoPage;
}

bool flash_nrf5x_erase(uint32_t addr)
{
    physErase(addr & ~(kPage - 1));
    return true;
}

int flash_nrf5x_write(uint32_t dst, void const *src, uint32_t len)
{
    const uint8_t *s = (const uint8_t *)src;
    uint32_t left = len;
    while (left) {
        uint32_t page = dst & ~(kPage - 1), off = dst - page, n = kPage - off;
        if (n > left) n = left;
        if (page != g_cacheAddr) {
            flash_nrf5x_flush();
            g_cacheAddr = page;
            memcpy(g_cache, memAt(page), kPage);
        }
        memcpy(g_cache + off, s, n);
        s += n; dst += n; left -= n;
    }
    return (int)len;
}

static void powerOn() { g_cacheAddr = kNoPage; g_dead = false; g_cutAfter = -1; g_ops = 0; }

// ---------------------------------------------------------------------------
// a device: RAM state plus the flash store, with the save of src/navapp.cpp (NavApp::saveNow)

struct Device {
    FlashStore fs;
    WaypointStore s;
    RouteStore r;
    nav::Engine e;
};
static Device *g_dev = nullptr;

struct FlashSink : navlink::Sink {
    bool write(const uint8_t *d, size_t n) override { return g_dev->fs.append(d, n); }
};

static bool saveNow(void *)
{
    Device &d = *g_dev;
    if (!d.fs.beginWrite()) return false;
    FlashSink sink;
    if (!navlink::saveState(sink, d.s, d.r, d.e) || !d.fs.finishWrite()) {
        d.fs.abortWrite();
        return false;
    }
    size_t len = 0;
    const uint8_t *p = d.fs.data(len);
    return p && navlink::reattachRoutes(d.r, p, len);
}

static std::unique_ptr<Device> boot(bool *loaded = nullptr)
{
    powerOn();
    std::unique_ptr<Device> d(new Device);
    g_dev = d.get();
    d->fs.begin();
    size_t len = 0;
    const uint8_t *p = d->fs.data(len);
    bool ok = p && navlink::loadState(d->s, d->r, d->e, p, len);
    if (loaded) *loaded = ok;
    return d;
}

// ---------------------------------------------------------------------------
// helpers

static uint32_t crcRef(const uint8_t *d, size_t n, uint32_t crc = 0) // bitwise zlib CRC-32, independent of the table version
{
    uint32_t c = ~crc;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1)));
    }
    return ~c;
}

struct VecSink : navlink::Sink {
    std::vector<uint8_t> v;
    bool write(const uint8_t *d, size_t n) override { v.insert(v.end(), d, d + n); return true; }
};
struct VecSink010 : navlink010::Sink {
    std::vector<uint8_t> v;
    bool write(const uint8_t *d, size_t n) override { v.insert(v.end(), d, d + n); return true; }
};

static Waypoint mkWp(uint32_t id, int32_t lat, int32_t lon, const char *name, uint32_t time = 0)
{
    Waypoint w;
    w.id = id; w.lat = lat; w.lon = lon; w.alt = 120; w.radius = 15; w.symbol = 3; w.flags = 0; w.time = time;
    snprintf(w.name, sizeof w.name, "%s", name);
    return w;
}

static navlink010::Waypoint to010(const Waypoint &w)
{
    navlink010::Waypoint o;
    o.id = w.id; o.lat = w.lat; o.lon = w.lon; o.alt = w.alt; o.radius = w.radius; o.symbol = w.symbol; o.flags = w.flags;
    memcpy(o.name, w.name, sizeof o.name);
    return o;
}

static bool sameFields(const Waypoint &a, const navlink010::Waypoint &b)
{
    return a.id == b.id && a.lat == b.lat && a.lon == b.lon && a.alt == b.alt && a.radius == b.radius && a.symbol == b.symbol &&
           a.flags == b.flags && strcmp(a.name, b.name) == 0;
}

static std::vector<uint8_t> routePoints(int n, int32_t lat0, int seed)
{
    std::vector<uint8_t> recs((size_t)n * navlink::kPointBytes);
    for (int i = 0; i < n; i++) {
        nav::RoutePoint p;
        p.lat = lat0 + i * 900; // about 100 m apart
        p.lon = 20000000 + seed * 1000;
        p.flags = (uint8_t)(i % 3 == 1 ? 1 : 0);
        snprintf(p.label, sizeof p.label, "P%d", i);
        navlink::packPoint(p, &recs[(size_t)i * navlink::kPointBytes]);
    }
    return recs;
}

template <class RS, class RI>
static void stageRoute(RS &rs, RI hdr, const std::vector<uint8_t> &recs, uint32_t lengthM)
{
    rs.begin(0, hdr);
    CHECK(rs.append(recs.data(), hdr.npoints));
    CHECK(rs.commitStaged(lengthM));
}

// ---------------------------------------------------------------------------

static void testCrc32()
{
    uint8_t buf[600];
    for (size_t i = 0; i < sizeof buf; i++) buf[i] = (uint8_t)rnd();
    CHECK(navlink::crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u);
    for (size_t n = 0; n < sizeof buf; n += 7) {
        CHECK(navlink::crc32(buf, n) == crcRef(buf, n));
        CHECK(navlink::crc32(buf + n / 2, n / 2, navlink::crc32(buf, n / 2)) == crcRef(buf, n / 2 * 2)); // continued
    }
}

static void testWp2Codec()
{
    Waypoint w = mkWp(0x80000007u, 488584000, 22945000, "Tour Eiffel", 1767225600u);
    uint8_t b[128];
    navlink::Writer wr(b, sizeof b);
    navlink::writeWaypoint2(wr, w);
    CHECK(wr.ok && wr.n == 1u + 19 + 11 + 4 && b[0] == 19 + 11 + 4);
    navlink::Reader rd(b, wr.n);
    Waypoint got;
    CHECK(navlink::readWaypoint2(rd, got) == navlink::S_OK && rd.i == wr.n);
    CHECK(got.id == w.id && got.lat == w.lat && got.time == w.time && strcmp(got.name, w.name) == 0 && got.symbol == 3);
    // the longest record: 48 bytes
    Waypoint lw = mkWp(1, 0, 0, "abcdefghijklmnopqrstuvwx");
    navlink::Writer w2(b, sizeof b);
    navlink::writeWaypoint2(w2, lw);
    CHECK(w2.n == navlink::kWp2MaxBytes && navlink::kWp2MaxBytes == 48);
    // a longer body (a later version's extra field) is skipped: the next record is read from the right place
    uint8_t ext[200];
    navlink::Writer we(ext, sizeof ext);
    navlink::Writer body(ext + 1, sizeof ext - 1);
    navlink::writeWaypoint2Body(body, w);
    body.u16(0xBEEF); body.u8(7);                 // unknown appended fields
    ext[0] = (uint8_t)body.n;
    we.n = 1 + body.n;
    navlink::writeWaypoint2(we, lw);
    navlink::Reader re(ext, we.n);
    Waypoint a, c;
    CHECK(navlink::readWaypoint2(re, a) == navlink::S_OK && a.time == w.time);
    CHECK(navlink::readWaypoint2(re, c) == navlink::S_OK && strcmp(c.name, lw.name) == 0 && re.left() == 0);
    // short len: the time does not fit
    uint8_t sh[64];
    memcpy(sh, b, 64);
    navlink::Writer ws(sh, sizeof sh);
    navlink::writeWaypoint2(ws, w);
    for (int cut = 1; cut <= 4; cut++) {
        sh[0] = (uint8_t)(19 + 11 + 4 - cut);
        navlink::Reader r(sh, ws.n);
        Waypoint x;
        CHECK(navlink::readWaypoint2(r, x) == navlink::S_MALFORMED);
    }
    sh[0] = 0;
    { navlink::Reader r(sh, ws.n); Waypoint x; CHECK(navlink::readWaypoint2(r, x) == navlink::S_MALFORMED); }
    // len past the end of the data
    sh[0] = (uint8_t)(19 + 11 + 4);
    { navlink::Reader r(sh, ws.n - 1); Waypoint x; CHECK(navlink::readWaypoint2(r, x) == navlink::S_MALFORMED && !r.ok); }
    { navlink::Reader r(sh, 0); Waypoint x; CHECK(navlink::readWaypoint2(r, x) == navlink::S_MALFORMED); }
    // a bad name inside a well formed record is BAD_PARAM, as in v1
    Waypoint bad = mkWp(2, 0, 0, "a\x01" "b");
    navlink::Writer wb(sh, sizeof sh);
    navlink::writeWaypoint2(wb, bad);
    { navlink::Reader r(sh, wb.n); Waypoint x; CHECK(navlink::readWaypoint2(r, x) == navlink::S_BAD_PARAM); }
}

static void testPutKeepsTime()
{
    WaypointStore s;
    CHECK(s.put(mkWp(5, 1, 1, "five", 1767225600u)) == navlink::S_OK);
    Waypoint v1 = mkWp(5, 2, 2, "five moved", 99);   // a v1 record has no time: whatever is in the struct is ignored
    CHECK(s.put(v1, true) == navlink::S_OK);
    CHECK(s.find(5)->time == 1767225600u && s.find(5)->lat == 2 && strcmp(s.find(5)->name, "five moved") == 0);
    CHECK(s.put(mkWp(6, 1, 1, "six", 1767225600u), true) == navlink::S_OK && s.find(6)->time == 0); // new id by v1: time 0
    CHECK(s.put(mkWp(5, 3, 3, "five", 0)) == navlink::S_OK && s.find(5)->time == 0);              // v1.1: the host's 0 wins
    uint32_t rev = s.rev();
    CHECK(s.put(mkWp(5, 3, 3, "five", 7)) == navlink::S_OK && s.rev() == rev + 1);
}

static void testMarkSequence()
{
    WaypointStore s;
    Waypoint w;
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000001u && strcmp(w.name, "Mark 1") == 0);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000002u);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000003u && s.markSeq() == 3);
    CHECK(s.del(0x80000003u) == 1);                                   // delete the newest: its number is not handed out again
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000004u);
    s.clear();                                                        // WP_DEL mode 1
    CHECK(s.count() == 0 && s.markSeq() == 4);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000005u);
    CHECK(s.put(mkWp(0x80000064u, 1, 1, "host mark")) == navlink::S_OK && s.markSeq() == 100); // a host's bit 31 id raises it
    CHECK(s.put(mkWp(0x80000010u, 1, 1, "lower")) == navlink::S_OK && s.markSeq() == 100);     // never lowers it
    CHECK(s.put(mkWp(0x00000200u, 1, 1, "host id")) == navlink::S_OK && s.markSeq() == 100);   // bit 31 clear: no effect
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000065u && strcmp(w.name, "Mark 101") == 0);
    // time: a GPS time before 2024 is stored as 0
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w, navlink::kMinMarkTime - 1) == navlink::S_OK && w.time == 0 && s.find(w.id)->time == 0);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w, navlink::kMinMarkTime) == navlink::S_OK && w.time == navlink::kMinMarkTime);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w, 1767225600u) == navlink::S_OK && s.find(w.id)->time == 1767225600u);
    // the end of the sequence: full, never wrapping
    CHECK(s.put(mkWp(0xFFFFFFFEu, 1, 1, "almost")) == navlink::S_OK && s.markSeq() == 0x7FFFFFFEu);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0xFFFFFFFFu && s.markSeq() == navlink::kMarkSeqMax);
    size_t n = s.count();
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_FULL && s.count() == n);
    s.del(0xFFFFFFFFu);
    CHECK(navlink::markWaypoint(s, 47.0, 3.0, 100, &w) == navlink::S_FULL);   // still used up after deleting it
    // a full store refuses without spending a number
    WaypointStore f;
    for (uint32_t i = 0; i < NAVLINK_MAX_WP; i++) f.put(mkWp(1000 + i, 1, 1, "w"));
    CHECK(navlink::markWaypoint(f, 47.0, 3.0, 100, &w) == navlink::S_FULL && f.markSeq() == 0);
    f.del(1000);
    CHECK(navlink::markWaypoint(f, 47.0, 3.0, 100, &w) == navlink::S_OK && w.id == 0x80000001u);
}

static bool g_saveResult = true;
static int g_saves = 0;
static bool fakeSave(void *) { g_saves++; return g_saveResult; }

static void testMarkAndSave()
{
    WaypointStore s;
    s.put(mkWp(1, 1, 1, "one"));
    Waypoint w;
    g_saveResult = true;
    CHECK(navlink::markAndSave(s, 47.0, 3.0, 5, 1767225600u, fakeSave, nullptr, &w) == navlink::S_OK && g_saves == 1 && w.id == 0x80000001u);
    uint32_t rev = s.rev(), seq = s.markSeq();
    size_t n = s.count();
    g_saveResult = false;
    Waypoint none;
    CHECK(navlink::markAndSave(s, 47.0, 3.0, 5, 1767225600u, fakeSave, nullptr, &none) == navlink::S_INTERNAL && g_saves == 2);
    CHECK(s.count() == n && s.rev() == rev && s.markSeq() == seq && !s.find(0x80000002u) && none.id == 0); // undone, out untouched
    CHECK(s.at(s.count() - 1)->id == 0x80000001u);                                                       // order as before
    g_saveResult = true;
    CHECK(navlink::markAndSave(s, 47.0, 3.0, 5, 0, fakeSave, nullptr, &w) == navlink::S_OK && w.id == 0x80000002u); // never shown: reused
}

static void testDigest()
{
    WaypointStore a, b;
    CHECK(navlink::waypointDigest(a) == 0);
    Waypoint ws[4] = {mkWp(1, 488584000, 22945000, "Tour Eiffel", 1767225600u), mkWp(0x80000002u, -338568000, 1512153000, "Op\xC3\xA9ra"),
                      mkWp(3, 0, 0, "Zero"), mkWp(4, 900000000, -1800000000, "Corner", 5)};
    uint32_t want = 0;
    for (int i = 0; i < 4; i++) {
        a.put(ws[i]);
        b.put(ws[3 - i]);
        uint8_t body[64];
        navlink::Writer w(body, sizeof body);
        // the v1 record by hand, then time
        w.u32(ws[i].id); w.i32(ws[i].lat); w.i32(ws[i].lon); w.i16(ws[i].alt); w.u16(ws[i].radius); w.u8(ws[i].symbol); w.u8(ws[i].flags);
        w.u8((uint8_t)strlen(ws[i].name)); w.bytes((const uint8_t *)ws[i].name, strlen(ws[i].name)); w.u32(ws[i].time);
        want += crcRef(body, w.n);
    }
    CHECK(navlink::waypointDigest(a) == want);
    CHECK(navlink::waypointDigest(b) == want); // order does not matter
    // every field changes it
    for (int field = 0; field < 9; field++) {
        WaypointStore c;
        for (int i = 0; i < 4; i++) {
            Waypoint w = ws[i];
            if (i == 2) {
                switch (field) {
                case 0: w.id ^= 0x100; break;
                case 1: w.lat += 1; break;
                case 2: w.lon -= 1; break;
                case 3: w.alt = -32768; break;
                case 4: w.radius += 1; break;
                case 5: w.symbol = 200; break;
                case 6: w.flags = 1; break;
                case 7: strcpy(w.name, "Zerp"); break;
                case 8: w.time = 1; break;
                }
            }
            c.put(w);
        }
        CHECK(navlink::waypointDigest(c) != want);
    }
    // routes: header and points count, length_m does not
    static RouteStore r1, r2;
    std::vector<uint8_t> pts = routePoints(5, 470000000, 1), pts2 = routePoints(3, 471000000, 2);
    navlink::RouteInfo h; h.id = 10; h.flags = 1; h.corridor = 40; h.npoints = 5; strcpy(h.name, "Ligne");
    navlink::RouteInfo h2; h2.id = 11; h2.npoints = 3; strcpy(h2.name, "Other");
    nav::Engine e;
    WaypointStore none;
    stageRoute(r1, h, pts, 1234);
    VecSink t; navlink::saveState(t, none, r1, e); std::vector<uint8_t> keep1 = t.v; navlink::reattachRoutes(r1, keep1.data(), keep1.size());
    stageRoute(r1, h2, pts2, 99);
    uint32_t rd = navlink::routeDigest(r1);
    uint32_t wantR = 0;
    {
        // independent: header bytes + wire points, from the inputs
        for (int k = 0; k < 2; k++) {
            const navlink::RouteInfo &hh = k ? h2 : h;
            const std::vector<uint8_t> &pp = k ? pts2 : pts;
            std::vector<uint8_t> rec;
            uint8_t tmp[64];
            navlink::Writer w(tmp, sizeof tmp);
            w.u32(hh.id); w.u8(hh.flags); w.u16(hh.corridor); w.u16(hh.npoints); w.u8((uint8_t)strlen(hh.name)); w.bytes((const uint8_t *)hh.name, strlen(hh.name));
            rec.insert(rec.end(), tmp, tmp + w.n);
            for (int i = 0; i < hh.npoints; i++) {
                nav::RoutePoint p;
                navlink::unpackPoint(&pp[(size_t)i * navlink::kPointBytes], p);
                navlink::Writer pw(tmp, sizeof tmp);
                pw.i32(p.lat); pw.i32(p.lon); pw.u8(p.flags); pw.u8((uint8_t)strlen(p.label)); pw.bytes((const uint8_t *)p.label, strlen(p.label));
                rec.insert(rec.end(), tmp, tmp + pw.n);
            }
            wantR += crcRef(rec.data(), rec.size());
        }
    }
    CHECK(rd == wantR);
    // the same routes the other way round, other length_m: same digest
    stageRoute(r2, h2, pts2, 5);
    VecSink t2; navlink::saveState(t2, none, r2, e); std::vector<uint8_t> keep2 = t2.v; navlink::reattachRoutes(r2, keep2.data(), keep2.size());
    stageRoute(r2, h, pts, 777777);
    CHECK(navlink::routeDigest(r2) == rd);
    // a different corridor or one label changes it
    std::vector<uint8_t> pts3 = pts;
    pts3[2 * navlink::kPointBytes + 9] ^= 0x01; // the label of point 2
    stageRoute(r2, h, pts3, 1);
    CHECK(navlink::routeDigest(r2) != rd);
    navlink::RouteInfo hc = h; hc.corridor = 41;
    stageRoute(r2, hc, pts, 1);
    CHECK(navlink::routeDigest(r2) != rd);
    RouteStore *empty = new RouteStore;
    CHECK(navlink::routeDigest(*empty) == 0);
    delete empty;
}

// a server whose answers are captured
static std::vector<navlink::Frame> g_answers;
static void capture(void *, uint8_t, const uint8_t *frame, size_t n)
{
    navlink::FrameParser p;
    navlink::Frame f;
    for (size_t i = 0; i < n; i++)
        if (p.feed(frame[i], f)) g_answers.push_back(f);
}

static navlink::Frame ask(navlink::Server &srv, uint8_t type, const uint8_t *pl, size_t n)
{
    navlink::Frame f;
    f.type = type; f.seq = 9; f.len = n;
    if (n) memcpy(f.payload, pl, n);
    g_answers.clear();
    srv.handle(0, f, 0);
    if (g_answers.empty()) { navlink::Frame none; none.len = 0; return none; }
    return g_answers.back();
}

static void testServerGating()
{
    static WaypointStore s;
    static RouteStore r;
    static nav::Engine e;
    navlink::Caps v11;
    navlink::Server a(s, r, e, v11, capture, nullptr);
    s.put(mkWp(1, 10, 10, "one", 1767225600u));
    navlink::Frame f = ask(a, navlink::T_HELLO, (const uint8_t *)"\x01\x00", 2);
    CHECK(f.len > 9 && f.payload[0] == 0);
    uint32_t feat = f.payload[4] | f.payload[5] << 8 | f.payload[6] << 16 | (uint32_t)f.payload[7] << 24;
    CHECK((feat & navlink::F_WP_EXT) && (feat & navlink::F_STORE_DIGEST));
    uint8_t which;
    f = ask(a, navlink::T_STORE_DIGEST, nullptr, 0);
    CHECK(f.len == 17 && f.payload[0] == 0);
    uint32_t wd = f.payload[9] | f.payload[10] << 8 | f.payload[11] << 16 | (uint32_t)f.payload[12] << 24;
    CHECK(wd == navlink::waypointDigest(s) && wd != 0);
    which = 2;
    f = ask(a, navlink::T_STORE_DIGEST, &which, 1);
    CHECK(f.len == 17 && f.payload[0] == 0 && f.payload[9] == 0 && f.payload[10] == 0 && f.payload[11] == 0 && f.payload[12] == 0);
    which = 0;
    f = ask(a, navlink::T_STORE_DIGEST, &which, 1);
    CHECK(f.len == 17 && f.payload[0] == 0 && f.payload[5] == 1); // counts are always there
    which = 4;
    f = ask(a, navlink::T_STORE_DIGEST, &which, 1);
    CHECK(f.len == 1 && f.payload[0] == navlink::S_BAD_PARAM);
    // a build without the v1.1 bits (what a 0.10 device answers)
    navlink::Caps v1;
    v1.features &= ~(navlink::F_WP_EXT | navlink::F_STORE_DIGEST);
    navlink::Server b(s, r, e, v1, capture, nullptr);
    uint8_t list[3] = {0, 0, 0};
    CHECK(ask(b, navlink::T_STORE_DIGEST, nullptr, 0).payload[0] == navlink::S_UNKNOWN_TYPE);
    CHECK(ask(b, navlink::T_WP_LIST2, list, 3).payload[0] == navlink::S_UNKNOWN_TYPE);
    uint8_t put[64];
    navlink::Writer w(put, sizeof put);
    w.u8(1);
    navlink::writeWaypoint2(w, mkWp(2, 1, 1, "two", 5));
    CHECK(ask(b, navlink::T_WP_PUT2, put, w.n).payload[0] == navlink::S_UNKNOWN_TYPE && !s.find(2));
    CHECK(ask(a, navlink::T_WP_PUT2, put, w.n).payload[0] == navlink::S_OK && s.find(2) && s.find(2)->time == 5);
}

// ---------------------------------------------------------------------------
// images

// A 0.10 style state built with the 0.10.0 code: host waypoints, marks 1 and 3 (2 deleted), two routes, a paused goto.
struct Img010 {
    std::vector<uint8_t> bytes;
};
static Img010 make010Image(uint32_t *revOut = nullptr)
{
    static navlink010::WaypointStore s;
    static navlink010::RouteStore r;
    static nav::Engine e;
    s = navlink010::WaypointStore();
    r = navlink010::RouteStore();
    e = nav::Engine();
    s.put(to010(mkWp(7, 488584000, 22945000, "Tour Eiffel")));
    s.put(to010(mkWp(8, -338568000, 1512153000, "Op\xC3\xA9ra")));
    navlink010::markWaypoint(s, 47.1, 3.2, 100);
    navlink010::markWaypoint(s, 47.2, 3.3, 101);
    navlink010::markWaypoint(s, 47.3, 3.4, 102);
    s.del(0x80000002u);
    std::vector<uint8_t> p1 = routePoints(6, 470000000, 1), p2 = routePoints(4, 480000000, 2);
    navlink010::RouteInfo h1; h1.id = 0x1234; h1.npoints = 6; h1.corridor = 40; strcpy(h1.name, "Route one");
    navlink010::RouteInfo h2; h2.id = 0x99; h2.npoints = 4; h2.flags = 1; strcpy(h2.name, "Loop");
    stageRoute(r, h1, p1, 500);
    static std::vector<uint8_t> step;
    VecSink010 k; navlink010::saveState(k, s, r, e); step = k.v; navlink010::reattachRoutes(r, step.data(), step.size());
    stageRoute(r, h2, p2, 300);
    e.startGoto(48.0, 2.0, "Target", 20, 0);
    e.pause();
    VecSink010 out;
    navlink010::saveState(out, s, r, e);
    if (revOut) *revOut = s.rev();
    Img010 img;
    img.bytes = out.v;
    return img;
}

static void testImage010To011()
{
    uint32_t rev = 0;
    Img010 img = make010Image(&rev);
    static WaypointStore s;
    static RouteStore r;
    static nav::Engine e;
    s = WaypointStore(); e = nav::Engine();
    CHECK(navlink::loadState(s, r, e, img.bytes.data(), img.bytes.size()));
    CHECK(s.count() == 4 && s.rev() == rev && r.count() == 2);
    for (size_t i = 0; i < s.count(); i++) CHECK(s.at(i)->time == 0);
    CHECK(s.find(7) && strcmp(s.find(7)->name, "Tour Eiffel") == 0 && s.find(8)->lat == -338568000);
    CHECK(s.find(0x80000003u) && !s.find(0x80000002u) && s.markSeq() == 3);       // the sequence starts at the highest mark
    CHECK(r.find(0x1234) && r.find(0x1234)->npoints == 6 && r.find(0x99)->flags == 1 && r.find(0x1234)->lengthM == 500);
    CHECK(e.state().active && e.state().paused && strcmp(e.state().name, "Target") == 0);
    // the first 0.11 save of that state is the same bytes plus the 'M' section
    VecSink v;
    CHECK(navlink::saveState(v, s, r, e));
    CHECK(v.v.size() == img.bytes.size() + 7 && memcmp(v.v.data(), img.bytes.data(), img.bytes.size()) == 0);
    CHECK(v.v[img.bytes.size()] == 'M' && v.v[img.bytes.size() + 1] == 4 && v.v[img.bytes.size() + 3] == 3);
    // with no marks and no times a 0.11 image is byte for byte a 0.10 image
    static navlink010::WaypointStore s0;
    static navlink010::RouteStore r0;
    static WaypointStore s1;
    static RouteStore r1;
    nav::Engine e0, e1;
    s0 = navlink010::WaypointStore(); s1 = WaypointStore();
    s0.put(to010(mkWp(7, 1, 2, "a"))); s1.put(mkWp(7, 1, 2, "a"));
    VecSink010 a; VecSink b;
    navlink010::saveState(a, s0, r0, e0);
    navlink::saveState(b, s1, r1, e1);
    CHECK(a.v == b.v);
}

static std::vector<uint8_t> make011Image(WaypointStore &s, RouteStore &r, nav::Engine &e, std::vector<uint8_t> &keep)
{
    s = WaypointStore(); e = nav::Engine();
    s.put(mkWp(7, 488584000, 22945000, "Tour Eiffel", 1767225600u));
    s.put(mkWp(8, -338568000, 1512153000, "Op\xC3\xA9ra"));
    Waypoint w;
    navlink::markWaypoint(s, 47.1, 3.2, 100, &w, 1767229200u);
    navlink::markWaypoint(s, 47.2, 3.3, 100, &w, 1767232800u);
    navlink::markWaypoint(s, 47.3, 3.4, 100, &w, 1767236400u);
    s.del(0x80000003u); // the newest mark deleted: the sequence (3) is above the highest live mark (2)
    std::vector<uint8_t> p1 = routePoints(6, 470000000, 1), p2 = routePoints(4, 480000000, 2);
    navlink::RouteInfo h1; h1.id = 0x1234; h1.npoints = 6; h1.corridor = 40; strcpy(h1.name, "Route one");
    navlink::RouteInfo h2; h2.id = 0x99; h2.npoints = 4; h2.flags = 1; strcpy(h2.name, "Loop");
    stageRoute(r, h1, p1, 500);
    VecSink k; navlink::saveState(k, s, r, e); keep = k.v; navlink::reattachRoutes(r, keep.data(), keep.size());
    stageRoute(r, h2, p2, 300);
    e.startGoto(48.0, 2.0, "Target", 20, 0);
    e.pause();
    VecSink out;
    navlink::saveState(out, s, r, e);
    return out.v;
}

static size_t routesEnd(const std::vector<uint8_t> &img) // offset just after the last route, found with the 0.11 writer
{
    // the sections are T (3 + 1 + 4n) and M (7) when present
    static WaypointStore s;
    static RouteStore r;
    nav::Engine e;
    s = WaypointStore();
    navlink::loadState(s, r, e, img.data(), img.size());
    size_t sec = 0;
    bool anyTime = false;
    for (size_t i = 0; i < s.count(); i++) anyTime |= s.at(i)->time != 0;
    if (anyTime) sec += 3 + 1 + 4 * s.count();
    if (s.markSeq()) sec += 7;
    return img.size() - sec;
}

static void testImage011To010()
{
    static WaypointStore s;
    static RouteStore r;
    nav::Engine e;
    std::vector<uint8_t> keep;
    std::vector<uint8_t> img = make011Image(s, r, e, keep);
    // 0.11 round trip
    static WaypointStore s2;
    static RouteStore r2;
    nav::Engine e2;
    s2 = WaypointStore();
    CHECK(navlink::loadState(s2, r2, e2, img.data(), img.size()));
    CHECK(s2.count() == 4 && s2.markSeq() == 3 && s2.rev() == s.rev() && r2.count() == 2);
    for (size_t i = 0; i < s.count(); i++) CHECK(s2.at(i)->time == s.at(i)->time && s2.at(i)->id == s.at(i)->id);
    CHECK(s2.find(7)->time == 1767225600u && s2.find(8)->time == 0 && s2.find(0x80000002u)->time == 1767232800u);
    CHECK(navlink::waypointDigest(s2) == navlink::waypointDigest(s) && navlink::routeDigest(r2) == navlink::routeDigest(r));
    // the 0.10.0 parser loads it: same waypoints (no time), routes, revision and target
    static navlink010::WaypointStore o;
    static navlink010::RouteStore orr;
    nav::Engine oe;
    o = navlink010::WaypointStore();
    CHECK(navlink010::loadState(o, orr, oe, img.data(), img.size()));
    CHECK(o.count() == s.count() && o.rev() == s.rev() && orr.count() == 2);
    for (size_t i = 0; i < s.count(); i++) CHECK(sameFields(*s.at(i), *o.at(i)));
    for (size_t i = 0; i < 2; i++) {
        const navlink::RouteInfo &a = *r.at(i);
        const navlink010::RouteInfo &b = *orr.at(i);
        CHECK(a.id == b.id && a.flags == b.flags && a.corridor == b.corridor && a.npoints == b.npoints && a.lengthM == b.lengthM &&
              strcmp(a.name, b.name) == 0 && memcmp(a.pts, b.pts, (size_t)a.npoints * navlink::kPointBytes) == 0);
    }
    CHECK(oe.state().active && oe.state().paused && strcmp(oe.state().name, "Target") == 0);
    // ... and if 0.10 saves it again, times and the sequence are gone (documented), waypoints and routes stay
    VecSink010 back;
    CHECK(navlink010::saveState(back, o, orr, oe));
    CHECK(back.v.size() == routesEnd(img) && memcmp(back.v.data(), img.data(), back.v.size()) == 0);
    static WaypointStore s3;
    static RouteStore r3;
    nav::Engine e3;
    s3 = WaypointStore();
    CHECK(navlink::loadState(s3, r3, e3, back.v.data(), back.v.size()));
    CHECK(s3.count() == 4 && s3.markSeq() == 2 && s3.find(7)->time == 0 && r3.count() == 2);
}

static void testSectionsRobust()
{
    static WaypointStore s;
    static RouteStore r;
    nav::Engine e;
    std::vector<uint8_t> keep;
    std::vector<uint8_t> img = make011Image(s, r, e, keep);
    size_t end = routesEnd(img);
    CHECK(end + 3 + 1 + 16 + 7 == img.size());
    // every cut: before the end of the routes the image is refused and the target untouched; after it, it loads
    int loadedCuts = 0;
    for (size_t cut = 0; cut <= img.size(); cut++) {
        static WaypointStore t;
        static RouteStore tr;
        nav::Engine te;
        t = WaypointStore();
        t.put(mkWp(1, 1, 1, "keep"));
        bool ok = navlink::loadState(t, tr, te, img.data(), cut);
        if (cut < end) { CHECK(!ok && t.count() == 1); continue; }
        CHECK(ok && t.count() == 4 && tr.count() == 2 && t.markSeq() >= 2);
        bool all = true, none = true;
        for (size_t i = 0; i < t.count(); i++) { all &= t.at(i)->time == s.at(i)->time; none &= t.at(i)->time == 0; }
        CHECK(all || none);
        if (cut == img.size()) CHECK(all && t.markSeq() == 3);
        loadedCuts++;
    }
    CHECK(loadedCuts == (int)(img.size() - end + 1));
    // random bytes after the routes never block the load
    for (int it = 0; it < 2000; it++) {
        std::vector<uint8_t> g(img.begin(), img.begin() + end);
        size_t extra = rnd() % 80;
        for (size_t i = 0; i < extra; i++) g.push_back((uint8_t)rnd());
        if (it % 3 == 0 && extra > 3) { g[end] = (uint8_t)"TMX"[rnd() % 3]; g[end + 1] = (uint8_t)(rnd() % 30); g[end + 2] = 0; }
        static WaypointStore t;
        static RouteStore tr;
        nav::Engine te;
        t = WaypointStore();
        CHECK(navlink::loadState(t, tr, te, g.data(), g.size()) && t.count() == 4 && tr.count() == 2);
        CHECK(t.markSeq() >= 2 && t.markSeq() <= navlink::kMarkSeqMax);
    }
    // hand made sections: an unknown tag is skipped, a T with the wrong count is ignored, M is never below the live marks
    auto withSections = [&](const std::vector<uint8_t> &sec) {
        std::vector<uint8_t> g(img.begin(), img.begin() + end);
        g.insert(g.end(), sec.begin(), sec.end());
        return g;
    };
    auto load = [&](const std::vector<uint8_t> &g, WaypointStore &t) {
        static RouteStore tr;
        nav::Engine te;
        t = WaypointStore();
        return navlink::loadState(t, tr, te, g.data(), g.size());
    };
    static WaypointStore t;
    std::vector<uint8_t> unk = {'X', 3, 0, 1, 2, 3, 'T', 17, 0, 4, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0};
    CHECK(load(withSections(unk), t) && t.at(0)->time == 1 && t.at(3)->time == 4);
    std::vector<uint8_t> wrongCount = {'T', 13, 0, 3, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0};
    CHECK(load(withSections(wrongCount), t) && t.at(0)->time == 0);
    std::vector<uint8_t> lowM = {'M', 4, 0, 1, 0, 0, 0};
    CHECK(load(withSections(lowM), t) && t.markSeq() == 2);
    std::vector<uint8_t> hugeM = {'M', 4, 0, 0xFF, 0xFF, 0xFF, 0xFF};
    CHECK(load(withSections(hugeM), t) && t.markSeq() == 2);
    std::vector<uint8_t> highM = {'M', 4, 0, 0x10, 0x27, 0, 0};
    CHECK(load(withSections(highM), t) && t.markSeq() == 10000);
    std::vector<uint8_t> longLen = {'M', 0xFF, 0x7F, 0x10, 0x27, 0, 0};
    CHECK(load(withSections(longLen), t) && t.markSeq() == 2);
    // bit flips anywhere: never a crash (a flip inside the waypoints or routes may be refused, that is fine)
    for (int it = 0; it < 3000; it++) {
        std::vector<uint8_t> g = img;
        int flips = 1 + (int)(rnd() % 3);
        for (int k = 0; k < flips; k++) g[rnd() % g.size()] ^= (uint8_t)(1u << (rnd() % 8));
        static WaypointStore u;
        static RouteStore ur;
        nav::Engine ue;
        u = WaypointStore();
        navlink::loadState(u, ur, ue, g.data(), g.size());
    }
}

// ---------------------------------------------------------------------------
// flash store: migration, power cuts, nearly full store

static void writeImage(const std::vector<uint8_t> &img)
{
    std::fill(g_mem.begin(), g_mem.end(), 0xFF);
    std::unique_ptr<Device> d = boot();
    CHECK(d->fs.commit(img.data(), img.size()));
    flash_nrf5x_flush();
}

// One power cut at every physical operation of "mark here" (mark, save at once) on top of `base`. After the reboot the state
// must be exactly the old one or exactly the new one, and a mark reported as made must have survived.
static void powerCutRound(const char *what, const std::vector<uint8_t> &base, int *oldOut, int *newOut)
{
    writeImage(base);
    uint32_t oldSeq, oldRev;
    size_t oldCount;
    uint32_t oldWd, oldRd;
    {
        std::unique_ptr<Device> d = boot();
        oldSeq = d->s.markSeq(); oldRev = d->s.rev(); oldCount = d->s.count();
        oldWd = navlink::waypointDigest(d->s); oldRd = navlink::routeDigest(d->r);
    }
    std::vector<uint8_t> snapshot = g_mem;
    // count the operations of one complete mark
    long total;
    {
        std::unique_ptr<Device> d = boot();
        Waypoint w;
        CHECK(navlink::markAndSave(d->s, 47.5, 3.5, 10, 1767225600u, saveNow, nullptr, &w) == navlink::S_OK);
        total = g_ops;
    }
    CHECK(total > 4096);
    int nOld = 0, nNew = 0, shownLost = 0, mixed = 0;
    for (long cut = 0; cut <= total; cut++) {
        g_mem = snapshot;
        bool shown;
        {
            std::unique_ptr<Device> d = boot();
            g_cutAfter = cut;
            Waypoint w;
            shown = navlink::markAndSave(d->s, 47.5, 3.5, 10, 1767225600u, saveNow, nullptr, &w) == navlink::S_OK;
            if (shown && w.id != (0x80000000u | (oldSeq + 1))) mixed++;
        }
        bool loaded;
        std::unique_ptr<Device> d = boot(&loaded); // RAM and the write cache are gone; the flash is what it is
        if (!loaded) { mixed++; continue; }
        bool isNew = d->s.count() == oldCount + 1 && d->s.find(0x80000000u | (oldSeq + 1)) && d->s.markSeq() == oldSeq + 1 &&
                     d->s.find(0x80000000u | (oldSeq + 1))->time == 1767225600u && d->s.rev() == oldRev + 1;
        bool isOld = d->s.count() == oldCount && d->s.markSeq() == oldSeq && d->s.rev() == oldRev && navlink::waypointDigest(d->s) == oldWd;
        if (navlink::routeDigest(d->r) != oldRd) mixed++;
        if (isNew) nNew++;
        else if (isOld) nOld++;
        else mixed++;
        if (shown && !isNew) shownLost++;
        // after any of these the next mark gets a number never handed out before
        Waypoint w2;
        CHECK(navlink::markAndSave(d->s, 47.6, 3.6, 10, 0, saveNow, nullptr, &w2) == navlink::S_OK);
        CHECK((w2.id & 0x7FFFFFFFu) == (isNew ? oldSeq + 2 : oldSeq + 1));
    }
    printf("power cut (%s): %ld cut points, %d old state, %d new state, %d mixed, %d reported but lost\n", what, total + 1, nOld, nNew, mixed, shownLost);
    CHECK(mixed == 0 && shownLost == 0 && nOld > 0 && nNew > 0);
    if (oldOut) *oldOut = nOld;
    if (newOut) *newOut = nNew;
}

static void testFlashMigrationAndPowerCut()
{
    // the 0.10 image in flash boots on 0.11 (times 0, sequence 3) ...
    Img010 img = make010Image();
    writeImage(img.bytes);
    {
        bool loaded;
        std::unique_ptr<Device> d = boot(&loaded);
        CHECK(loaded && d->s.count() == 4 && d->s.markSeq() == 3 && d->r.count() == 2 && d->s.at(0)->time == 0);
        CHECK(loaded && d->r.find(0x1234) && d->r.find(0x1234)->pts >= fake_flash_mem(FlashStore::kBase) && d->r.find(0x1234)->pts < fake_flash_mem(FlashStore::kBase) + g_mem.size());
    }
    // ... and survives a power cut at any point of the first 0.11 save (migration), then of a later one
    powerCutRound("first 0.11 save over a 0.10 image", img.bytes, nullptr, nullptr);
    static WaypointStore s;
    static RouteStore r;
    nav::Engine e;
    std::vector<uint8_t> keep;
    std::vector<uint8_t> img11 = make011Image(s, r, e, keep);
    powerCutRound("0.11 image with times and sequence", img11, nullptr, nullptr);
    // a failed save (the flash refuses) leaves the old copy and RAM as before
    writeImage(img11);
    std::unique_ptr<Device> d = boot();
    uint32_t seq = d->s.markSeq();
    size_t n = d->s.count();
    g_cutAfter = 0; // every operation is lost: the write check fails
    Waypoint w;
    CHECK(navlink::markAndSave(d->s, 47.5, 3.5, 10, 1767225600u, saveNow, nullptr, &w) == navlink::S_INTERNAL);
    CHECK(d->s.markSeq() == seq && d->s.count() == n);
}

// A store within a few hundred bytes of the 156 KB limit: the first 0.11 save adds the sections and may no longer fit;
// then the old copy stays valid and loads.
static void testNearlyFull()
{
    std::fill(g_mem.begin(), g_mem.end(), 0xFF);
    for (int slack = 0; slack < 2; slack++) {
        std::fill(g_mem.begin(), g_mem.end(), 0xFF);
        std::unique_ptr<Device> d = boot();
        for (uint32_t i = 0; i < NAVLINK_MAX_WP; i++) {
            char nm[25];
            snprintf(nm, sizeof nm, "Waypoint number %08u", (unsigned)i); // 24 bytes
            d->s.put(mkWp(5000 + i, 470000000 + (int32_t)i, 30000000, nm));
        }
        // fill with routes until a few hundred bytes are left
        uint32_t id = 1;
        for (;;) {
            size_t now = navlink::stateSize(d->s, d->r, d->e);
            size_t room = FlashStore::kPayloadMax - now;
            size_t hdr = 4 + 1 + 2 + 2 + 4 + 1 + 6;
            size_t want = slack ? 900 : 200; // bytes to leave free
            if (room < want + hdr + 2 * navlink::kPointBytes) break;
            size_t pts = (room - want - hdr) / navlink::kPointBytes;
            if (pts > NAV_MAX_ROUTE_PTS) pts = NAV_MAX_ROUTE_PTS;
            navlink::RouteInfo h; h.id = id; h.npoints = (uint16_t)pts; snprintf(h.name, sizeof h.name, "Big %02u", (unsigned)id);
            std::vector<uint8_t> recs = routePoints((int)pts, 400000000, (int)id);
            stageRoute(d->r, h, recs, 1);
            CHECK(saveNow(nullptr));
            id++;
        }
        size_t base = navlink::stateSize(d->s, d->r, d->e);
        size_t left = FlashStore::kPayloadMax - base;
        CHECK(slack ? (left > 523 && left < 1000) : (left < 523 && left > 100));
        uint32_t rd = navlink::routeDigest(d->r);
        // now the waypoints get times and a mark: 516 + 7 bytes of sections
        for (size_t i = 0; i < d->s.count(); i++) d->s.setTime(i, 1767225600u + (uint32_t)i);
        d->s.setMarkSeq(1);
        bool ok = saveNow(nullptr);
        CHECK(ok == (slack == 1));
        CHECK((navlink::stateSize(d->s, d->r, d->e) > FlashStore::kPayloadMax) == (slack == 0));
        d.reset();
        bool loaded;
        std::unique_ptr<Device> b = boot(&loaded);
        CHECK(loaded && b->s.count() == NAVLINK_MAX_WP && navlink::routeDigest(b->r) == rd);
        CHECK(loaded && b->s.at(5) && (slack ? (b->s.at(5)->time == 1767225605u && b->s.markSeq() == 1) : (b->s.at(5)->time == 0 && b->s.markSeq() == 0)));
        printf("nearly full store: %u bytes free before the sections, first 0.11 save %s\n", (unsigned)left, ok ? "fits" : "refused, old copy kept");
    }
}

int main()
{
    testCrc32();
    testWp2Codec();
    testPutKeepsTime();
    testMarkSequence();
    testMarkAndSave();
    testDigest();
    testServerGating();
    testImage010To011();
    testImage011To010();
    testSectionsRobust();
    testFlashMigrationAndPowerCut();
    testNearlyFull();
    if (failures) { printf("%d of %d store checks failed\n", failures, checks); return 1; }
    printf("store checks passed (%d checks)\n", checks);
    return 0;
}
