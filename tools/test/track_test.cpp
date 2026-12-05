// Host tests for the track log ring and the recorder policy (lib/navlink/tracklog.*).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include "tracklog.h"
#include "nav.h"

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); g_fail++; } } while (0)

using namespace navlink;

// Flash model: erase to 0xFF, writes may only clear bits (a write over a programmed word that sets a bit is a bug).
struct FakeFlash : FlashIO {
    std::vector<uint8_t> m;
    int erases = 0, writes = 0;
    long failAfterWrites = -1; // power cut: the write that reaches this count is torn (half of it lands), then all fail
    bool dead = false;
    explicit FakeFlash(size_t pages) : m(pages * kTrkPage, 0xFF) {}
    const uint8_t *mem(uint32_t o) override { return m.data() + o; }
    bool erase(uint32_t o) override
    {
        if (dead) return false;
        if (o % kTrkPage || o >= m.size()) { printf("bad erase %u\n", o); g_fail++; return false; }
        memset(m.data() + o, 0xFF, kTrkPage);
        erases++;
        return true;
    }
    bool write(uint32_t o, const void *d, size_t n) override
    {
        if (dead) return false;
        if (o % 4 || n % 4 || o + n > m.size()) { printf("bad write %u %zu\n", o, n); g_fail++; return false; }
        const uint8_t *s = (const uint8_t *)d;
        size_t land = n;
        if (failAfterWrites >= 0 && writes >= failAfterWrites) { land = n / 2 / 4 * 4; dead = true; }
        for (size_t i = 0; i < land; i++) {
            if ((m[o + i] & s[i]) != s[i]) { printf("write sets a bit at %u\n", (unsigned)(o + i)); g_fail++; }
            m[o + i] &= s[i];
        }
        writes++;
        return !dead;
    }
};

static TrackPoint pt(int i)
{
    TrackPoint p;
    p.lat = 480000000 + i * 100;
    p.lon = 20000000 - i * 37;
    p.time = 1700000000u + (uint32_t)i * 7;
    p.alt = (int16_t)(100 + i % 50);
    p.flags = i % 100 == 0 ? TRK_SEGMENT_START : 0;
    return p;
}

static void testRecord()
{
    TrackPoint p = pt(5), q;
    uint8_t rec[kTrkRecBytes];
    TrackLog::encode(p, rec);
    CHECK(TrackLog::decode(rec, q) && q.lat == p.lat && q.lon == p.lon && q.time == p.time && q.alt == p.alt && q.flags == p.flags);
    uint8_t ff[kTrkRecBytes];
    memset(ff, 0xFF, sizeof ff);
    CHECK(!TrackLog::decode(ff, q));
    rec[3] ^= 0x10;
    CHECK(!TrackLog::decode(rec, q)); // damaged
    // the extreme point must not look erased
    TrackPoint e;
    e.lat = -1; e.lon = -1; e.time = 0xFFFFFFFFu; e.alt = -1; e.flags = 0x7F;
    TrackLog::encode(e, rec);
    CHECK(!(rec[15] == 0xFF) && TrackLog::decode(rec, q) && q.lat == -1 && q.time == 0xFFFFFFFFu);
}

static void testRing()
{
    FakeFlash f(4);
    TrackLog log;
    CHECK(log.begin(f, 4) && log.count() == 0 && log.capacity() == 4 * kTrkPerPage);
    uint32_t n = 0;
    // fill within the first page, then check reads
    for (; n < 300; n++) CHECK(log.append(pt((int)n)));
    CHECK(log.count() == 300);
    TrackPoint p;
    for (uint32_t i = 0; i < 300; i++) CHECK(log.read(i, p) && p.lat == pt((int)i).lat && p.time == pt((int)i).time);
    CHECK(!log.read(300, p));
    // reboot: the state is rebuilt from flash alone
    TrackLog again;
    CHECK(again.begin(f, 4) && again.count() == 300);
    for (uint32_t i = 0; i < 300; i += 17) CHECK(again.read(i, p) && p.lat == pt((int)i).lat);
    // keep going past the ring: only the newest points are kept, oldest page is recycled
    for (; n < 2000; n++) CHECK(again.append(pt((int)n)));
    uint32_t c = again.count();
    CHECK(c >= 3 * kTrkPerPage && c <= 4 * kTrkPerPage);
    for (uint32_t i = 0; i < c; i++) {
        CHECK(again.read(i, p) && p.lat == pt((int)(n - c + i)).lat);
    }
    TrackLog third;
    CHECK(third.begin(f, 4) && third.count() == c);
    CHECK(third.read(0, p) && p.lat == pt((int)(n - c)).lat);
    CHECK(third.read(c - 1, p) && p.lat == pt((int)(n - 1)).lat);
    CHECK(third.firstTime() == pt((int)(n - c)).time && third.lastTime() == pt((int)(n - 1)).time);
    // erase accounting: one erase per page of data, not one per point
    CHECK(f.erases < 20);
    // clear
    int before = f.erases;
    CHECK(third.clear() && third.count() == 0);
    CHECK(f.erases > before);
    CHECK(third.append(pt(1)) && third.count() == 1 && third.read(0, p) && p.lat == pt(1).lat);
    TrackLog fourth;
    CHECK(fourth.begin(f, 4) && fourth.count() == 1);
    // clear on a blank log costs nothing
    FakeFlash blank(4);
    TrackLog b;
    b.begin(blank, 4);
    int e0 = blank.erases;
    CHECK(b.clear() && b.count() == 0);
    CHECK(blank.erases - e0 <= 2); // the page holding only a header, and begin() starting it again
}

// Power cut at every write of a long sequence: after each one the log reopens, holds a prefix of what was
// appended (with at most one damaged record at its end), and keeps working.
static void testPowerCut()
{
    for (long cut = 0; cut < 700; cut += 3) {
        FakeFlash f(3);
        TrackLog log;
        log.begin(f, 3);
        f.failAfterWrites = cut;
        int n = 0;
        for (; n < 1500; n++)
            if (!log.append(pt(n))) break;
        // reboot
        f.dead = false;
        f.failAfterWrites = -1;
        TrackLog r;
        CHECK(r.begin(f, 3));
        uint32_t c = r.count();
        CHECK(c <= (uint32_t)n + 1);
        TrackPoint p;
        int damaged = 0;
        long lastGood = -1;
        for (uint32_t i = 0; i < c; i++) {
            CHECK(r.read(i, p));
            if (p.flags & TRK_DAMAGED) damaged++;
            else {
                // points are consecutive and in order
                long idx = (long)((p.lat - 480000000) / 100);
                if (lastGood >= 0) CHECK(idx == lastGood + 1);
                lastGood = idx;
            }
        }
        CHECK(damaged <= 1);
        // and it still takes new points
        bool ok = r.append(pt(5000));
        CHECK(ok);
        if (ok) {
            CHECK(r.read(r.count() - 1, p) && p.lat == pt(5000).lat);
            TrackLog r2;
            CHECK(r2.begin(f, 3) && r2.count() == r.count());
        }
    }
}

static void testRecorder()
{
    TrackRecorder rec;
    TrackPoint o;
    double lat = 48.0, lon = 2.0;
    uint32_t t = 1000;
    CHECK(rec.feed(true, lat, lon, 0, false, 0, 1.0f, 100, 1700000000u, t, o) && (o.flags & TRK_SEGMENT_START));
    // standing still with a little jitter: nothing
    for (int i = 0; i < 100; i++) {
        t += 1000;
        CHECK(!rec.feed(true, lat + (i % 3) * 1e-6, lon + (i % 2) * 1e-6, 0.1f, false, 0, 1.0f, 100, 0, t, o));
    }
    // walking north at 1.4 m/s: one point about every 10 m
    int taken = 0;
    double d = 0;
    double ln = lat;
    for (int i = 0; i < 100; i++) {
        t += 1000;
        d += 1.4;
        ln = lat + d / 111194.9;
        if (rec.feed(true, ln, lon, 1.4f, true, 0.0f, 1.0f, 100, 1700000100u + i, t, o)) {
            taken++;
            CHECK(!(o.flags & TRK_SEGMENT_START));
        }
    }
    CHECK(taken >= 12 && taken <= 14); // 140 m / 10 m
    // a sharp turn logs sooner
    double lat0 = ln;
    double lon0 = lon;
    t += 1000;
    bool turned = rec.feed(true, lat0 + 0.0, lon0 + 4.0 / 74000.0, 1.4f, true, 90.0f, 1.0f, 100, 0, t, o);
    for (int i = 1; i < 6 && !turned; i++) {
        t += 1000;
        turned = rec.feed(true, lat0, lon0 + (4.0 + 1.4 * i) / 74000.0, 1.4f, true, 90.0f, 1.0f, 100, 0, t, o);
    }
    CHECK(turned);
    // poor HDOP is ignored
    t += 1000;
    CHECK(!rec.feed(true, lat0 + 0.01, lon0, 1.4f, true, 0, 9.0f, 100, 0, t, o));
    // a gap longer than gapMs starts a new segment, even where we stand
    t += 120000;
    CHECK(rec.feed(true, lat0, lon0 + 0.001, 0, false, 0, 1.0f, 100, 0, t, o) && (o.flags & TRK_SEGMENT_START));
    // no fix for a long time, back at the same place: new segment
    for (int i = 0; i < 70; i++) { t += 1000; rec.feed(false, 0, 0, 0, false, 0, 0, 0, 0, t, o); }
    CHECK(rec.feed(true, lat0, lon0 + 0.001, 0, false, 0, 1.0f, 100, 0, t, o) && (o.flags & TRK_SEGMENT_START));
    // altitude clamps
    CHECK(rec.feed(true, 10, 10, 0, false, 0, 1.0f, 99999, 0, t + 1, o) == false || o.alt == 32767);
}

static void testUnixTime()
{
    CHECK(unixTime(2023, 11, 14, 22, 13, 20) == 1700000000u);
    CHECK(unixTime(2000, 1, 1, 0, 0, 0) == 0);
    CHECK(unixTime(2026, 12, 5, 10, 0, 0) == 1796464800u);
    CHECK(unixTime(2024, 2, 29, 23, 59, 59) == 1709251199u);
}

int main()
{
    testRecord();
    testRing();
    testPowerCut();
    testRecorder();
    testUnixTime();
    if (g_fail) { printf("%d check(s) failed\n", g_fail); return 1; }
    printf("track log checks passed\n");
    return 0;
}
