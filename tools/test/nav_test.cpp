// Unit tests for the navigation engine and the NavLink state persistence.
//   nav_test                        run the checks
//   nav_test dist lat1 lon1 lat2 lon2        -> distance (m) and bearing (deg)
//   nav_test xt aLat aLon bLat bLon pLat pLon -> cross-track (m) and along-track (m)
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#include "nav.h"
#include "navlink.h"
#include "navnmea.h"
#include "lnsnav.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)
#define NEAR(a, b, tol) do { double _a = (a), _b = (b); if (fabs(_a - _b) > (tol)) { printf("FAIL line %d: %s = %.9g, expected %.9g (+-%g)\n", __LINE__, #a, _a, _b, (double)(tol)); failures++; } } while (0)

// ---- scenario helper: a walker ----
struct Walker {
    nav::Engine &e;
    uint32_t ms = 1000;
    double lat, lon;
    explicit Walker(nav::Engine &eng, double la, double lo) : e(eng), lat(la), lon(lo) {}
    void step(double bearing, double speed, uint32_t dtMs = 200, bool valid = true, float hdop = 1.0f)
    {
        ms += dtMs;
        if (speed > 0) nav::destination(lat, lon, bearing, speed * dtMs / 1000.0, lat, lon);
        nav::Fix f;
        f.valid = valid;
        f.lat = lat; f.lon = lon; f.speedMs = (float)speed;
        f.courseValid = speed > 0; f.courseDeg = (float)bearing;
        f.hdop = hdop; f.ms = ms;
        e.update(f);
    }
    void run(double bearing, double speed, double seconds, bool valid = true)
    {
        for (int i = 0; i < (int)(seconds * 5); i++) step(bearing, speed, 200, valid);
    }
};

static int drain(nav::Engine &e, nav::Event *out, int cap)
{
    int n = 0;
    nav::Event ev;
    while (e.popEvent(ev)) if (n < cap) out[n++] = ev;
    return n;
}

static void testGeodesy()
{
    NEAR(nav::distanceM(0, 0, 0, 1), 111195.08, 0.1);
    NEAR(nav::distanceM(0, 0, 1, 0), 111195.08, 0.1);
    NEAR(nav::distanceM(10, 20, 10, 20), 0, 1e-9);
    NEAR(nav::distanceM(0, 0, 0, 180), 3.14159265358979 * nav::kEarthR, 1e-3);
    NEAR(nav::bearingDeg(0, 0, 0, 1), 90, 1e-9);
    NEAR(nav::bearingDeg(0, 0, 1, 0), 0, 1e-9);
    NEAR(nav::bearingDeg(0, 0, 0, -1), 270, 1e-9);
    NEAR(nav::bearingDeg(1, 0, 0, 0), 180, 1e-9);
    for (int i = 0; i < 200; i++) { // destination and back
        double lat = -80 + 160.0 * rand() / RAND_MAX, lon = -179 + 358.0 * rand() / RAND_MAX;
        double b = 360.0 * rand() / RAND_MAX, d = 1 + 50000.0 * rand() / RAND_MAX, la2, lo2;
        nav::destination(lat, lon, b, d, la2, lo2);
        NEAR(nav::distanceM(lat, lon, la2, lo2), d, 1e-3);
        double back = nav::bearingDeg(lat, lon, la2, lo2);
        double diff = fabs(fmod(back - b + 540.0, 360.0) - 180.0);
        NEAR(diff, 0, 1e-4);
    }
    // antimeridian
    NEAR(nav::distanceM(0, 179.9, 0, -179.9), 22239.0, 1.0);
    NEAR(nav::bearingDeg(0, 179.9, 0, -179.9), 90, 1e-9);
    // track position: A -> B due east, P north of the line is on the left
    double xt, at;
    nav::trackPosition(0, 0, 0, 1, 0.001, 0.5, xt, at);
    NEAR(xt, -111.195, 0.01);
    NEAR(at, 55597.5, 1.0);
    nav::trackPosition(0, 0, 0, 1, -0.001, 0.5, xt, at);
    NEAR(xt, 111.195, 0.01);
    nav::trackPosition(0, 0, 0, 1, 0, -0.1, xt, at);
    NEAR(at, -11119.5, 0.5);
    NEAR(xt, 0, 1e-6);
    nav::trackPosition(0, 0, 0, 1, 0, 0.7, xt, at);
    NEAR(at, 0.7 * 111195.08, 0.5);
}

static void testGotoWalk()
{
    nav::Engine e;
    nav::Config c = e.config();
    c.alertM[0] = 500; c.alertM[1] = 100; c.alertM[2] = 0;
    e.setConfig(c);
    double tlat, tlon, slat, slon;
    nav::destination(48.0, 2.0, 0, 5000, tlat, tlon);       // target 5 km north
    nav::destination(tlat, tlon, 180, 1200, slat, slon);    // start 1200 m south of it
    Walker w(e, slat, slon);
    CHECK(e.startGoto(tlat, tlon, "Hut", 0, w.ms));
    nav::Event ev[32];
    int n = drain(e, ev, 32);
    CHECK(n == 1 && ev[0].code == nav::EV_NAV_STARTED && strcmp(ev[0].name, "Hut") == 0);

    w.run(0, 1.4, 5);
    const nav::State &s = e.state();
    CHECK(s.active && s.haveFix && !s.arrived);
    NEAR(s.bearingDeg, 0, 0.1);
    NEAR(s.distanceDm / 10.0, 1200 - 1.4 * 5, 1.0);
    CHECK(s.headingFresh && fabs(s.headingDeg) < 0.01);
    NEAR(s.speedMs, 1.4, 0.01);
    NEAR(s.etaS, (1200 - 7) / 1.4, 5);
    CHECK(drain(e, ev, 32) == 0); // nothing yet: no threshold crossed

    // walk in: expect the 500 m alert, the 100 m alert, then arrival, in that order and once each
    w.run(0, 1.4, 880); // 1200 m at 1.4 m/s takes about 857 s; it keeps walking past the target
    n = drain(e, ev, 32);
    CHECK(n == 3);
    if (n == 3) {
        CHECK(ev[0].code == nav::EV_DIST_ALERT && ev[0].value == 500);
        CHECK(ev[1].code == nav::EV_DIST_ALERT && ev[1].value == 100);
        CHECK(ev[2].code == nav::EV_WP_REACHED);
    }
    CHECK(s.arrived && s.etaS == nav::kEtaUnknown);
    w.run(0, 0, 30);
    CHECK(drain(e, ev, 32) == 0);

    e.stop(w.ms);
    n = drain(e, ev, 32);
    CHECK(n == 1 && ev[0].code == nav::EV_NAV_STOPPED);
    CHECK(!e.state().active);
    e.stop(w.ms);
    CHECK(drain(e, ev, 32) == 0); // stopping twice is silent
}

static void testAlertsRearm()
{
    nav::Engine e;
    nav::Config c;
    c.alertM[0] = 100; c.alertM[1] = 0; c.alertM[2] = 0;
    e.setConfig(c);
    double tlat = 10, tlon = 10, la, lo;
    nav::destination(tlat, tlon, 180, 300, la, lo);
    Walker w(e, la, lo);
    e.startGoto(tlat, tlon, "T", 5, w.ms);
    nav::Event ev[8];
    drain(e, ev, 8);
    w.run(0, 10, 25);   // 250 m: now 50 m away, inside 100 m
    CHECK(drain(e, ev, 8) == 1);
    w.run(180, 10, 6);  // back off to about 110 m: not past 125 m, no re-arm
    w.run(0, 10, 6);
    CHECK(drain(e, ev, 8) == 0);
    w.run(180, 10, 8);  // beyond 125 m
    w.run(0, 10, 8);    // approach again
    CHECK(drain(e, ev, 8) == 1);
}

static void testStartInsideAlertZone()
{
    nav::Engine e;
    nav::Config c;
    c.alertM[0] = 500; c.alertM[1] = 100; c.alertM[2] = 0;
    e.setConfig(c);
    double la, lo;
    nav::destination(0, 0, 90, 80, la, lo);
    Walker w(e, la, lo);
    e.startGoto(0, 0, "T", 0, w.ms);
    nav::Event ev[8];
    drain(e, ev, 8);
    w.run(0, 0, 3); // standing 80 m away: already inside both zones, so no alerts
    CHECK(drain(e, ev, 8) == 0);
}

static void testHeadingAndGps()
{
    nav::Engine e;
    Walker w(e, 45, 5);
    e.startGoto(45.01, 5, "N", 0, w.ms);
    nav::Event ev[8];
    drain(e, ev, 8);
    w.run(90, 2.0, 3);
    CHECK(e.state().headingFresh && e.state().headingKnown);
    NEAR(e.state().headingDeg, 90, 0.01);
    w.run(90, 0, 9);
    CHECK(e.state().headingFresh);   // 9 s: still fresh
    w.run(90, 0, 2);
    CHECK(!e.state().headingFresh && e.state().headingKnown); // stale after 10 s, value kept
    w.run(90, 0.5, 2);               // 1.8 km/h is below the 3 km/h threshold
    CHECK(!e.state().headingFresh);

    drain(e, ev, 8);
    w.run(0, 0, 8, false);           // no fix for 8 s: not yet lost
    CHECK(e.state().gpsOk && drain(e, ev, 8) == 0);
    w.run(0, 0, 4, false);
    CHECK(!e.state().gpsOk);
    CHECK(drain(e, ev, 8) == 1 && ev[0].code == nav::EV_GPS_LOST);
    w.run(0, 0, 5, false);
    CHECK(drain(e, ev, 8) == 0);     // only once
    w.run(0, 0, 2);
    CHECK(e.state().gpsOk);
    CHECK(drain(e, ev, 8) == 1 && ev[0].code == nav::EV_GPS_RECOVERED);
}

static void testPauseAndRadius()
{
    nav::Engine e;
    nav::Config c;
    c.alertM[0] = 0; c.alertM[1] = 0; c.alertM[2] = 0;
    e.setConfig(c);
    double la, lo;
    nav::destination(20, 20, 180, 200, la, lo);
    Walker w(e, la, lo);
    e.startGoto(20, 20, "P", 0, w.ms);
    nav::Event ev[8];
    drain(e, ev, 8);
    CHECK(e.pause() && e.state().paused);
    w.run(0, 10, 20); // walks onto the target while paused
    CHECK(!e.state().arrived && drain(e, ev, 8) == 0);
    CHECK(e.state().haveFix && e.state().distanceDm < 300); // the figures keep updating
    CHECK(e.resume(w.ms));
    w.run(0, 0, 4);
    CHECK(e.state().arrived);
    CHECK(drain(e, ev, 8) == 1 && ev[0].code == nav::EV_WP_REACHED);
    nav::Engine idle;
    CHECK(!idle.pause() && !idle.resume(0));

    // HDOP widens the radius: 40 m away, radius 25 m, HDOP 10 gives 50 m
    nav::Engine e2;
    nav::destination(30, 30, 90, 40, la, lo);
    Walker w2(e2, la, lo);
    e2.startGoto(30, 30, "H", 0, w2.ms);
    w2.run(0, 0, 3);
    CHECK(!e2.state().arrived);
    for (int i = 0; i < 15; i++) w2.step(0, 0, 200, true, 10.0f);
    CHECK(e2.state().arrived);
    // a per-target radius
    nav::Engine e3;
    Walker w3(e3, la, lo);
    e3.startGoto(30, 30, "R", 60, w3.ms);
    w3.run(0, 0, 3);
    CHECK(e3.state().arrived);
}

static void testQueueAndLimits()
{
    nav::Engine e;
    CHECK(!e.startGoto(91, 0, "x", 0, 0));
    CHECK(!e.startGoto(0, 181, "x", 0, 0));
    CHECK(!e.state().active);
    for (int i = 0; i < 20; i++) {
        e.startGoto(1, 1, "q", 0, 0);
        e.stop(0);
    }
    nav::Event ev[40];
    int n = drain(e, ev, 40);
    CHECK(n == 16);
    char longName[64];
    memset(longName, 'x', 63); longName[63] = 0;
    e.startGoto(1, 1, longName, 0, 0);
    CHECK(strlen(e.state().name) == 24);
}

// ---- NavLink pieces ----
struct VecSink : navlink::Sink {
    std::vector<uint8_t> v;
    size_t limit = (size_t)-1;
    bool write(const uint8_t *d, size_t n) override
    {
        if (v.size() + n > limit) return false;
        v.insert(v.end(), d, d + n);
        return true;
    }
};
static navlink::RouteStore g_routes; // big: kept off the stack

// Adds a route (points as nav::RoutePoint) through the same staging path the protocol uses.
static void addRoute(navlink::RouteStore &rs, uint32_t id, const char *name, bool loop, uint16_t corridor, const std::vector<nav::RoutePoint> &pts)
{
    navlink::RouteInfo h;
    h.id = id; h.flags = loop ? 1 : 0; h.corridor = corridor; h.npoints = (uint16_t)pts.size();
    strncpy(h.name, name, 24);
    rs.begin(0, h);
    std::vector<uint8_t> recs(pts.size() * navlink::kPointBytes);
    for (size_t i = 0; i < pts.size(); i++) navlink::packPoint(pts[i], &recs[i * navlink::kPointBytes]);
    CHECK(rs.append(recs.data(), (uint16_t)pts.size()));
    CHECK(rs.commitStaged(1234));
}

static void testStorePersistence()
{
    navlink::WaypointStore s;
    nav::Engine e;
    for (uint32_t i = 0; i < 5; i++) {
        navlink::Waypoint w;
        w.id = 100 + i;
        w.lat = 480000000 + (int32_t)i * 1000; w.lon = 20000000; w.alt = (int16_t)(i * 10); w.radius = 30; w.symbol = (uint8_t)i;
        snprintf(w.name, sizeof w.name, "wp\xC3\xA9%u", (unsigned)i);
        CHECK(s.put(w) == navlink::S_OK);
    }
    nav::Config c;
    c.radiusM = 40; c.corridorM = 80; c.alertM[0] = 700; c.alertM[1] = 200; c.alertM[2] = 50; c.autoAdvance = 0; c.minHeadingKmh10 = 20;
    e.setConfig(c);
    e.startGoto(48.8584, 2.2945, "Tour", 33, 0);
    e.pause();
    g_routes.clear();
    VecSink sink;
    CHECK(navlink::saveState(sink, s, g_routes, e));
    uint8_t buf[4096];
    size_t n = sink.v.size();
    CHECK(n > 0 && n < sizeof buf);
    memcpy(buf, sink.v.data(), n);
    VecSink tiny;
    tiny.limit = 10;
    CHECK(!navlink::saveState(tiny, s, g_routes, e)); // a sink that refuses makes the save fail
    CHECK(navlink::stateSize(s, g_routes, e) == n);

    navlink::WaypointStore s2;
    nav::Engine e2;
    CHECK(navlink::loadState(s2, g_routes, e2, buf, n));
    CHECK(s2.count() == 5 && s2.rev() == s.rev());
    CHECK(s2.find(103) && s2.find(103)->symbol == 3 && strcmp(s2.find(102)->name, "wp\xC3\xA9" "2") == 0);
    CHECK(e2.config().radiusM == 40 && e2.config().alertM[2] == 50 && e2.config().autoAdvance == 0 && e2.config().minHeadingKmh10 == 20);
    CHECK(e2.state().active && e2.state().paused && strcmp(e2.state().name, "Tour") == 0 && e2.state().radiusM == 33);
    NEAR(e2.state().targetLat, 48.8584, 1e-7);
    nav::Event ev;
    CHECK(!e2.popEvent(ev)); // restoring is silent

    // every truncation and many corruptions are rejected without touching the target state
    for (size_t cut = 0; cut < n; cut++) {
        navlink::WaypointStore s3;
        nav::Engine e3;
        navlink::Waypoint w; w.id = 1; w.lat = 1; w.lon = 1; strcpy(w.name, "keep");
        s3.put(w);
        CHECK(!navlink::loadState(s3, g_routes, e3, buf, cut));
        CHECK(s3.count() == 1 && !e3.state().active);
    }
    for (int i = 0; i < 3000; i++) {
        uint8_t bad[2048];
        memcpy(bad, buf, n);
        int flips = 1 + rand() % 3;
        for (int k = 0; k < flips; k++) bad[rand() % n] ^= (uint8_t)(1 << (rand() % 8));
        navlink::WaypointStore s3;
        nav::Engine e3;
        navlink::loadState(s3, g_routes, e3, bad, n); // may accept a harmless flip; must not crash
    }
    // empty state round trip
    navlink::WaypointStore s4; nav::Engine e4;
    VecSink sink4;
    CHECK(navlink::saveState(sink4, s4, g_routes, e4));
    n = sink4.v.size();
    navlink::WaypointStore s5; nav::Engine e5;
    CHECK(n > 0 && navlink::loadState(s5, g_routes, e5, sink4.v.data(), n) && s5.count() == 0 && !e5.state().active);
    // a version 1 image (what firmware 0.4 saved) still loads: it has no route fields
    {
        uint8_t v1[64];
        navlink::Writer w(v1, sizeof v1);
        w.u8('N'); w.u8('L'); w.u8(1); w.u32(7); w.u8(0);                         // header, revision 7, no waypoints
        w.u16(25); w.u16(50); w.u16(500); w.u16(100); w.u16(0); w.u8(1); w.u16(30); // config
        w.u8(0); w.u8(0); w.i32(0); w.i32(0); w.u16(0); w.str("");               // no target
        navlink::WaypointStore s6; nav::Engine e6;
        CHECK(navlink::loadState(s6, g_routes, e6, v1, w.n) && s6.rev() == 7 && e6.config().alertM[0] == 500 && !e6.state().active);
    }
}

// ---- routes ----
static std::vector<nav::RoutePoint> northLine(double lat0, double lon0, std::initializer_list<double> distsM, uint8_t flagsMid = 0)
{
    std::vector<nav::RoutePoint> v;
    size_t i = 0;
    for (double d : distsM) {
        double la, lo;
        nav::destination(lat0, lon0, 0, d, la, lo);
        nav::RoutePoint p;
        p.lat = (int32_t)llround(la * 1e7); p.lon = (int32_t)llround(lo * 1e7);
        p.flags = (i > 0 && i + 1 < distsM.size()) ? flagsMid : 0;
        snprintf(p.label, sizeof p.label, "P%u", (unsigned)i);
        v.push_back(p);
        i++;
    }
    return v;
}

static bool hasEvent(nav::Engine &e, uint8_t code, nav::Event *out = nullptr)
{
    nav::Event ev;
    bool found = false;
    while (e.popEvent(ev))
        if (ev.code == code && !found) { found = true; if (out) *out = ev; }
    return found;
}

static void testRouteFollowing()
{
    const double lat0 = 48.0, lon0 = 2.0;
    auto pts = northLine(lat0, lon0, {0, 500, 1000, 1500}, nav::RP_ANNOUNCE);
    nav::ArrayPoints src(pts.data(), (uint16_t)pts.size());
    {
        nav::Engine e;
        CHECK(e.startRoute(77, "Line", 0, false, src, false, nav::START_FIRST, 0, 0));
        CHECK(e.state().mode == nav::MODE_ROUTE && e.state().legs == 4 && e.state().leg == 0 && strcmp(e.state().name, "Line") == 0);
        CHECK(hasEvent(e, nav::EV_NAV_STARTED));
        Walker w(e, lat0, lon0 - 0.0002); // starts a little west of P0
        w.run(90, 2.0, 6);
        // walks north along the line with a small offset: legs advance, announced points raise events
        w.run(0, 2.0, 10);
        w.lat = lat0; w.lon = lon0;
        int reached = 0;
        nav::Event ev;
        bool complete = false;
        for (int i = 0; i < 5 * 900 && !complete; i++) {
            w.step(0, 3.0);
            while (e.popEvent(ev)) {
                if (ev.code == nav::EV_WP_REACHED) { reached++; CHECK(ev.name[0] == 'P'); }
                if (ev.code == nav::EV_ROUTE_COMPLETE) complete = true;
            }
        }
        CHECK(complete);
        CHECK(reached == 2); // P1 and P2 are announced, P3 is the end
        CHECK(e.state().arrived && e.state().leg == 3);
        CHECK(e.state().xteCm < 200 && e.state().xteCm > -200);
    }
    { // remaining distance and ETA span the whole route
        nav::Engine e;
        e.startRoute(1, "Line", 0, false, src, false, nav::START_FIRST, 0, 0);
        Walker w(e, lat0, lon0);
        w.run(0, 0, 3); // standing on P0 -> arrives there, moves to P1
        w.run(0, 2.0, 60); // the speed average needs about 30 s to follow
        double rem = e.state().remainingM;
        CHECK(rem > 1300 && rem < 1450);
        CHECK(e.state().etaS != nav::kEtaUnknown && e.state().etaS > rem / 2.2 && e.state().etaS < rem);
    }
    { // off route: 80 m east of a leg with the default 50 m corridor
        nav::Engine e;
        e.startRoute(1, "Line", 0, false, src, false, nav::START_INDEX, 1, 0);
        double la, lo;
        nav::destination(lat0, lon0, 0, 200, la, lo);
        nav::destination(la, lo, 90, 80, la, lo);
        Walker w(e, la, lo);
        nav::Event ev;
        bool off = false;
        for (int i = 0; i < 5 * 8; i++) { w.step(0, 1.0); if (e.state().offRoute) off = true; }
        CHECK(off);
        CHECK(e.state().xteCm > 7000 && e.state().xteCm < 9000); // east of a northbound line = right = positive
        bool got = false;
        while (e.popEvent(ev)) if (ev.code == nav::EV_OFF_ROUTE) { got = true; CHECK(ev.value > 7000); }
        CHECK(got);
        // back to 20 m: below 80 % of the corridor for 5 s
        nav::destination(lat0, lon0, 0, 300, w.lat, w.lon);
        nav::destination(w.lat, w.lon, 90, 20, w.lat, w.lon);
        for (int i = 0; i < 5 * 8; i++) w.step(0, 0.0);
        CHECK(!e.state().offRoute && hasEvent(e, nav::EV_BACK_ON_ROUTE));
    }
    { // abeam: passing 35 m beside P2 (radius 25) moves on, unless the point must be reached
        for (int must = 0; must < 2; must++) {
            auto p2 = northLine(lat0, lon0, {0, 500, 1000, 1500}, must ? nav::RP_MUST_REACH : 0);
            nav::ArrayPoints s2(p2.data(), (uint16_t)p2.size());
            nav::Engine e;
            e.startRoute(1, "Line", 0, false, s2, false, nav::START_INDEX, 2, 0); // heading for P2 (1000 m)
            double la, lo;
            nav::destination(lat0, lon0, 0, 900, la, lo);
            nav::destination(la, lo, 90, 35, la, lo);
            Walker w(e, la, lo);
            w.run(0, 5.0, 40); // 200 m further north, beside and past P2
            CHECK(e.state().leg == (must ? 2 : 3));
        }
    }
    { // controls
        nav::Engine e;
        CHECK(!e.next(0) && !e.previous(0) && !e.restart(0) && !e.reverseRoute(0));
        e.startRoute(1, "Line", 0, false, src, false, nav::START_FIRST, 0, 0);
        CHECK(!e.previous(0));
        CHECK(e.next(0) && e.next(0) && e.next(0) && e.state().leg == 3);
        CHECK(!e.next(0) && e.state().leg == 3);
        CHECK(e.previous(0) && e.state().leg == 2);
        CHECK(e.restart(0) && e.state().leg == 0);
        e.startGoto(48.5, 2.0, "g", 0, 0);
        CHECK(!e.next(0) && !e.previous(0) && !e.restart(0) && !e.reverseRoute(0));
    }
    { // reverse: joins the nearest leg of the opposite direction
        nav::Engine e;
        e.startRoute(1, "Line", 0, false, src, false, nav::START_FIRST, 0, 0);
        double la, lo;
        nav::destination(lat0, lon0, 0, 700, la, lo); // between P1 and P2
        Walker w(e, la, lo);
        CHECK(e.reverseRoute(0));
        w.step(0, 1.0);
        CHECK(e.state().reversed && e.state().leg == 2); // reversed order is P3 P2 P1 P0; the line from P2 to P1 is leg 2
        NEAR(e.state().targetLat, pts[1].lat / 1e7, 1e-6);
    }
    { // nearest start picks the leg the walker is on, or the nearest point when far from every leg
        nav::Engine e;
        e.startRoute(1, "Line", 0, false, src, false, nav::START_NEAREST, 0, 0);
        double la, lo;
        nav::destination(lat0, lon0, 0, 1200, la, lo);
        Walker w(e, la, lo);
        w.step(0, 1.0);
        CHECK(e.state().leg == 3);
        nav::Engine e2;
        e2.startRoute(1, "Line", 0, false, src, false, nav::START_NEAREST, 0, 0);
        nav::destination(lat0, lon0, 0, -300, la, lo); // south of the start: before every leg
        Walker w2(e2, la, lo);
        w2.step(0, 1.0);
        CHECK(e2.state().leg == 0);
    }
    { // loop: a closing leg back to the first point
        auto sq = northLine(lat0, lon0, {0, 300, 600});
        nav::ArrayPoints s3(sq.data(), 3);
        nav::Engine e;
        e.startRoute(1, "Loop", 0, true, s3, false, nav::START_FIRST, 0, 0);
        CHECK(e.state().legs == 4);
        e.next(0); e.next(0); e.next(0);
        CHECK(e.state().leg == 3);
        NEAR(e.state().targetLat, sq[0].lat / 1e7, 1e-6); // the closing leg targets point 0
        Walker w(e, lat0, lon0);
        w.run(0, 0, 4);
        CHECK(e.state().arrived && hasEvent(e, nav::EV_ROUTE_COMPLETE));
    }
    { // manual advance when auto advance is off
        nav::Engine e;
        nav::Config c;
        c.autoAdvance = 0;
        e.setConfig(c);
        e.startRoute(1, "Line", 0, false, src, false, nav::START_FIRST, 0, 0);
        Walker w(e, lat0, lon0);
        w.run(0, 0, 4);
        CHECK(e.state().arrived && e.state().leg == 0 && hasEvent(e, nav::EV_WP_REACHED));
        CHECK(e.next(0) && !e.state().arrived && e.state().leg == 1);
    }
    { // invalid input is refused
        nav::Engine e;
        nav::ArrayPoints none(nullptr, 0);
        CHECK(!e.startRoute(1, "x", 0, false, none, false, nav::START_FIRST, 0, 0) && !e.state().active);
        std::vector<nav::RoutePoint> bad = pts;
        bad[2].lat = 950000000;
        nav::ArrayPoints sb(bad.data(), (uint16_t)bad.size());
        CHECK(!e.startRoute(1, "x", 0, false, sb, false, nav::START_FIRST, 0, 0) && !e.state().active);
        CHECK(e.startRoute(1, "x", 0, false, src, false, nav::START_INDEX, 99, 0) && e.state().leg == 3); // clamped
    }
}

static void testRoutePersistence()
{
    const double lat0 = 48.0, lon0 = 2.0;
    auto a = northLine(lat0, lon0, {0, 500, 1000, 1500}, nav::RP_ANNOUNCE);
    auto b = northLine(lat0 + 0.1, lon0, {0, 250, 800});
    navlink::WaypointStore s;
    nav::Engine e;
    g_routes.clear();
    addRoute(g_routes, 10, "Route \xC3\xA9t\xC3\xA9", false, 60, a);
    addRoute(g_routes, 11, "Second", true, 0, b);
    CHECK(g_routes.count() == 2 && g_routes.find(10)->npoints == 4 && g_routes.find(11)->flags == 1);
    navlink::StoredPoints sp(*g_routes.find(10));
    CHECK(e.startRoute(10, g_routes.find(10)->name, 60, false, sp, true, nav::START_INDEX, 2, 0));
    e.pause();
    e.resume(0);

    VecSink sink;
    CHECK(navlink::saveState(sink, s, g_routes, e));
    CHECK(navlink::stateSize(s, g_routes, e) == sink.v.size());
    std::vector<uint8_t> img = sink.v; // the "flash"

    navlink::WaypointStore s2;
    nav::Engine e2;
    static navlink::RouteStore r2;
    CHECK(navlink::loadState(s2, r2, e2, img.data(), img.size()));
    CHECK(r2.count() == 2 && strcmp(r2.find(10)->name, "Route \xC3\xA9t\xC3\xA9") == 0 && r2.find(10)->corridor == 60 && r2.find(11)->npoints == 3);
    CHECK(e2.state().active && e2.state().mode == nav::MODE_ROUTE && e2.state().routeId == 10 && e2.state().reversed);
    CHECK(e2.state().leg == 2 && e2.state().paused && e2.state().legs == 4); // restored paused, at the same leg
    CHECK(e2.state().corridorM == 60);
    nav::Event ev;
    CHECK(!e2.popEvent(ev));
    nav::RoutePoint p;
    CHECK(navlink::unpackPoint(r2.find(10)->pts + 2 * navlink::kPointBytes, p) && strcmp(p.label, "P2") == 0);

    // the engine kept its own copy: it does not care when the stored route goes away
    r2.clear();
    CHECK(e2.state().active && e2.state().legs == 4);
    // reattach points a fresh index into a newer image
    CHECK(navlink::reattachRoutes(r2, img.data(), img.size()) && r2.count() == 2);
    // a route that was deleted: the saved navigation cannot come back, the rest loads
    g_routes.del(10);
    VecSink sink2;
    CHECK(navlink::saveState(sink2, s, g_routes, e));
    navlink::WaypointStore s3; nav::Engine e3; static navlink::RouteStore r3;
    CHECK(navlink::loadState(s3, r3, e3, sink2.v.data(), sink2.v.size()) && r3.count() == 1 && !e3.state().active);

    // truncations and corruptions never crash or half-apply
    for (size_t cut = 0; cut < img.size(); cut += 1 + img.size() / 400) {
        navlink::WaypointStore sx; nav::Engine ex; static navlink::RouteStore rx;
        rx.clear();
        CHECK(!navlink::loadState(sx, rx, ex, img.data(), cut));
        CHECK(rx.count() == 0 && !ex.state().active);
    }
    for (int i = 0; i < 2000; i++) {
        std::vector<uint8_t> bad = img;
        int flips = 1 + rand() % 4;
        for (int k = 0; k < flips; k++) bad[rand() % bad.size()] ^= (uint8_t)(1 << (rand() % 8));
        navlink::WaypointStore sx; nav::Engine ex; static navlink::RouteStore rx;
        navlink::loadState(sx, rx, ex, bad.data(), bad.size());
    }
    // a point with a latitude of 95 degrees makes the image invalid
    {
        std::vector<uint8_t> bad = img;
        size_t off = bad.size() - 3 * navlink::kPointBytes; // second route, first point
        bad[off + 3] = 0x7F;
        navlink::WaypointStore sx; nav::Engine ex; static navlink::RouteStore rx;
        CHECK(!navlink::loadState(sx, rx, ex, bad.data(), bad.size()));
    }
}

// ---- NMEA output and LNS ----
static nav::State makeState(int argc, char **argv, int from)
{
    nav::State st;
    st.active = true;
    st.mode = nav::MODE_GOTO;
    st.legs = 1;
    st.haveFix = true;
    st.gpsOk = true;
    for (int i = from; i < argc; i++) {
        char *eq = strchr(argv[i], '=');
        if (!eq) continue;
        std::string k(argv[i], eq - argv[i]);
        const char *v = eq + 1;
        if (k == "lat") st.targetLat = atof(v);
        else if (k == "lon") st.targetLon = atof(v);
        else if (k == "brg") st.bearingDeg = (float)atof(v);
        else if (k == "hdg") { st.headingKnown = st.headingFresh = atof(v) >= 0; st.headingDeg = (float)atof(v); }
        else if (k == "spd") st.speedMs = (float)atof(v);
        else if (k == "dist") st.distanceDm = (uint32_t)atoll(v);
        else if (k == "xte") st.xteCm = atoi(v);
        else if (k == "leg") st.leg = (uint16_t)atoi(v);
        else if (k == "legs") st.legs = (uint16_t)atoi(v);
        else if (k == "mode") st.mode = (nav::Mode)atoi(v);
        else if (k == "arrived") st.arrived = atoi(v) != 0;
        else if (k == "gps") st.gpsOk = atoi(v) != 0;
        else if (k == "fix") st.haveFix = atoi(v) != 0;
        else if (k == "paused") st.paused = atoi(v) != 0;
        else if (k == "name") strncpy(st.name, v, 24);
        else if (k == "namehex" || k == "labelhex" || k == "prevhex") { // the same, as hex bytes (arguments cannot carry UTF-8 on Windows)
            char *dst = k == "namehex" ? st.name : k == "labelhex" ? st.label : st.prevLabel;
            size_t cap = k == "namehex" ? 24 : 12, n = 0;
            for (const char *h = v; h[0] && h[1] && n < cap; h += 2, n++) { char t[3] = {h[0], h[1], 0}; dst[n] = (char)strtol(t, nullptr, 16); }
            dst[n] = 0;
        }
        else if (k == "label") strncpy(st.label, v, 12);
        else if (k == "prev") strncpy(st.prevLabel, v, 12);
        else if (k == "rem") st.remainingM = (uint32_t)atoll(v);
        else if (k == "eta") st.etaS = (uint32_t)atoll(v);
    }
    return st;
}

static bool startsWith(const char *s, const char *prefix) { return strncmp(s, prefix, strlen(prefix)) == 0; }

static void testNmeaAndLns()
{
    CHECK(navlink::nmeaChecksum("GPGLL,4916.45,N,12311.12,W,225444,A", 35) == 0x31); // the textbook example
    char id[32];
    CHECK(navlink::nmeaId("Tour Eiffel", id, 12) == 11 && strcmp(id, "Tour_Eiffel") == 0);
    CHECK(navlink::nmeaId("Caf\xC3\xA9 d'\xC3\x89t\xC3\xA9, \xC5\x93uvre*!", id, 30) == 20 && strcmp(id, "Cafe_d'Ete__oeuvre__") == 0);
    CHECK(navlink::nmeaId("\xF0\x9F\x8E\xAD", id, 8) == 1 && strcmp(id, "_") == 0);
    CHECK(navlink::nmeaId("abcdefghijklmnop", id, 5) == 5 && strcmp(id, "abcde") == 0);

    navlink::NavNmea n;
    nav::State st;
    CHECK(navlink::buildNavNmea(st, n) == 0); // no target
    const char *a[] = {"x", "lat=48.8584", "lon=2.2945", "brg=254.0", "hdg=240", "spd=1.5", "dist=18520", "name=Tour Eiffel"};
    st = makeState(8, (char **)a, 1);
    CHECK(navlink::buildNavNmea(st, n) == 2);
    CHECK(startsWith(n.line[0], "$GPWPL,4851.5040,N,00217.6700,E,Tour_Eiffel*"));
    CHECK(startsWith(n.line[1], "$GPRMB,A,,,,Tour_Eiffel,4851.5040,N,00217.6700,E,1.00,254.0,2.8,V,A*"));
    for (size_t i = 0; i < n.count; i++) { // checksums are right and the lines respect the limit
        const char *l = n.line[i];
        const char *star = strchr(l, '*');
        CHECK(l[0] == '$' && star && n.len[i] == strlen(l) && n.len[i] <= 82 && l[n.len[i] - 2] == '\r' && l[n.len[i] - 1] == '\n');
        unsigned cs = 0;
        sscanf(star + 1, "%2x", &cs);
        CHECK(navlink::nmeaChecksum(l + 1, star - l - 1) == cs);
    }
    // route leg: XTE sentence, origin ID, steer direction (right of the line -> steer left)
    const char *b[] = {"x", "lat=-33.8568", "lon=-151.2153", "mode=2", "leg=3", "legs=7", "label=Lookout", "prev=Pont", "xte=7500", "brg=10", "dist=500", "hdg=-1"};
    st = makeState(12, (char **)b, 1);
    CHECK(navlink::buildNavNmea(st, n) == 3);
    CHECK(startsWith(n.line[1], "$GPRMB,A,0.04,L,Pont,Lookout,3351.4080,S,15112.9180,W,0.03,10.0,,V,A*"));
    CHECK(startsWith(n.line[2], "$GPXTE,A,A,0.04,L,N,A*"));
    st.xteCm = -100000; // far to the left: clipped to 9.99 nm, steer right
    navlink::buildNavNmea(st, n);
    CHECK(startsWith(n.line[2], "$GPXTE,A,A,0.54,R,N,A*"));
    st.xteCm = 0x7FFFFFF;
    navlink::buildNavNmea(st, n);
    CHECK(startsWith(n.line[2], "$GPXTE,A,A,9.99,L,N,A*"));
    // the first leg has no line to be off: no XTE
    st.leg = 0; st.label[0] = 0; st.prevLabel[0] = 0;
    CHECK(navlink::buildNavNmea(st, n) == 2 && strstr(n.line[1], ",WP1,") != nullptr);
    // no fix: RMB with the warning flag and no figures
    st.haveFix = false;
    CHECK(navlink::buildNavNmea(st, n) == 2 && startsWith(n.line[1], "$GPRMB,V,,,,WP1,") && strstr(n.line[1], ",V,N*") != nullptr);
    st.paused = true;
    CHECK(navlink::buildNavNmea(st, n) == 0);
    // arrival flag
    st = makeState(8, (char **)a, 1);
    st.arrived = true;
    navlink::buildNavNmea(st, n);
    CHECK(strstr(n.line[1], ",A,A*") != nullptr);
    // very long names shrink so the sentence still fits 82 characters
    const char *c[] = {"x", "lat=-33.8568", "lon=-151.2153", "mode=2", "leg=1", "legs=3", "label=ABCDEFGHIJKL", "prev=MNOPQRSTUVWX", "xte=100", "brg=359.9", "dist=99999999", "hdg=359"};
    st = makeState(12, (char **)c, 1);
    CHECK(navlink::buildNavNmea(st, n) == 3 && n.len[1] <= 82 && n.len[0] <= 82);

    // ---- UTC arithmetic ----
    navlink::UtcTime t;
    t.valid = true; t.year = 2024; t.month = 2; t.day = 28; t.hour = 23; t.minute = 59; t.second = 59;
    navlink::UtcTime r = navlink::utcAdd(t, 2);
    CHECK(r.year == 2024 && r.month == 2 && r.day == 29 && r.hour == 0 && r.minute == 0 && r.second == 1);
    t.year = 2023; t.month = 12; t.day = 31;
    r = navlink::utcAdd(t, 1);
    CHECK(r.year == 2024 && r.month == 1 && r.day == 1 && r.hour == 0 && r.second == 0);
    t.valid = false;
    CHECK(!navlink::utcAdd(t, 5).valid);

    // ---- Navigation characteristic ----
    nav::State ns;
    ns.active = true; ns.mode = nav::MODE_GOTO; ns.legs = 1; ns.haveFix = true; ns.gpsOk = true;
    ns.bearingDeg = 123.45f; ns.headingKnown = ns.headingFresh = true; ns.headingDeg = 200.0f;
    ns.remainingM = 1234; ns.etaS = 90;
    navlink::UtcTime now;
    now.valid = true; now.year = 2026; now.month = 12; now.day = 5; now.hour = 10; now.minute = 0; now.second = 0;
    uint8_t buf[32];
    size_t len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    const uint8_t want[] = {0x4D, 0x00, 0x39, 0x30, 0x20, 0x4E, 0x34, 0x30, 0x00, 0xEA, 0x07, 0x0C, 0x05, 0x0A, 0x01, 0x1E};
    CHECK(len == sizeof want && memcmp(buf, want, len) == 0);
    ns.etaS = nav::kEtaUnknown; // no ETA field, flag clear
    len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    CHECK(len == 9 && buf[0] == 0x49);
    ns.arrived = true;
    len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    CHECK((buf[1] & 1) == 1); // destination reached (bit 8)
    ns.mode = nav::MODE_ROUTE; ns.leg = 1; ns.legs = 4; // an intermediate point reached: bit 7, indicator "to waypoint"
    len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    CHECK((buf[0] & 0x80) && !(buf[0] & 0x40) && !(buf[1] & 1));
    ns.gpsOk = false;
    len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    CHECK(((buf[0] >> 3) & 3) == 3); // last known position
    ns.haveFix = false;
    len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    CHECK(((buf[0] >> 3) & 3) == 0 && !(buf[0] & 1) && len == 6);
    ns.active = false;
    CHECK(navlink::encodeLnsNavigation(ns, now, buf, sizeof buf) == 0);
    ns.active = true; ns.haveFix = true; ns.gpsOk = true; ns.remainingM = 5000000; // beyond 24 bits of 0.1 m: saturates
    len = navlink::encodeLnsNavigation(ns, now, buf, sizeof buf);
    CHECK(buf[6] == 0xFF && buf[7] == 0xFF && buf[8] == 0xFF);

    // ---- LN Control Point ----
    struct Host : navlink::LnsHost {
        int calls[8] = {0};
        bool ok = true;
        uint16_t routeCount() override { return 3; }
        bool routeName(uint16_t i, char *out, size_t cap) override { snprintf(out, cap, i == 1 ? "Sentier des Cr\xC3\xAAtes d'\xC3\x89t\xC3\xA9 tres long" : "R%u", i + 1); return true; }
        bool selectRoute(uint16_t i) override { calls[6] = i + 1; return ok; }
        bool navStop() override { calls[0]++; return ok; }
        bool navStart() override { calls[1]++; return ok; }
        bool navPause() override { calls[2]++; return ok; }
        bool navContinue() override { calls[3]++; return ok; }
        bool navSkip() override { calls[4]++; return ok; }
        bool navNearest() override { calls[5]++; return ok; }
    } host;
    uint8_t rq[8], rs[32];
    auto ask = [&](std::initializer_list<uint8_t> bytes, size_t maxResp = 20) {
        size_t k = 0;
        for (uint8_t b : bytes) rq[k++] = b;
        return navlink::lnsControlPoint(rq, k, host, rs, maxResp);
    };
    size_t r1 = ask({0x04});
    CHECK(r1 == 5 && rs[0] == 0x20 && rs[1] == 0x04 && rs[2] == 1 && rs[3] == 3 && rs[4] == 0);
    r1 = ask({0x05, 0x01, 0x00});
    CHECK(r1 == 3 + 2 && rs[2] == 1 && memcmp(rs + 3, "R1", 2) == 0);
    r1 = ask({0x05, 0x02, 0x00}); // long UTF-8 name, response limited to 20 bytes: cut on a character boundary
    CHECK(r1 <= 20 && r1 > 3 && rs[2] == 1);
    for (size_t i = 3; i < r1; i++) CHECK(!((uint8_t)rs[i] >= 0x80 && i + 1 == r1 && ((uint8_t)rs[i] & 0xC0) != 0x80 && ((uint8_t)rs[i] >= 0xC0)));
    r1 = ask({0x05, 0x00, 0x00});
    CHECK(r1 == 3 && rs[2] == 3);
    r1 = ask({0x05, 0x04, 0x00});
    CHECK(r1 == 3 && rs[2] == 3);
    r1 = ask({0x06, 0x03, 0x00});
    CHECK(r1 == 3 && rs[2] == 1 && host.calls[6] == 3);
    host.ok = false;
    r1 = ask({0x06, 0x01, 0x00});
    CHECK(rs[2] == 4);
    host.ok = true;
    r1 = ask({0x06, 0x09, 0x00});
    CHECK(rs[2] == 3);
    for (uint8_t cmd = 0; cmd <= 5; cmd++) {
        r1 = ask({0x03, cmd});
        CHECK(r1 == 3 && rs[0] == 0x20 && rs[1] == 0x03 && rs[2] == 1 && host.calls[cmd] == 1);
    }
    host.ok = false;
    r1 = ask({0x03, 0x04});
    CHECK(rs[2] == 4);
    r1 = ask({0x03, 0x06});
    CHECK(rs[2] == 3);
    r1 = ask({0x03});
    CHECK(rs[2] == 3);
    for (uint8_t op : {0x01, 0x02, 0x07, 0x08, 0x20, 0x55}) {
        r1 = ask({op, 0, 0, 0});
        CHECK(r1 == 3 && rs[0] == 0x20 && rs[1] == op && rs[2] == 2);
    }
    r1 = navlink::lnsControlPoint(rq, 0, host, rs, 20); // empty write
    CHECK(r1 == 3 && rs[2] == 2);
    r1 = ask({0x04, 0x00});
    CHECK(rs[2] == 3); // extra bytes
}

static void testWriterReader()
{
    uint8_t b[8];
    navlink::Writer w(b, sizeof b);
    w.u32(0x12345678); w.u32(1); w.u8(7);
    CHECK(!w.ok); // overflow is flagged, nothing written past the end
    navlink::Reader r(b, 4);
    CHECK(r.u32() == 0x12345678 && r.ok);
    r.u8();
    CHECK(!r.ok);
    uint8_t sb[] = {3, 'a', 0x01, 'b'}; // control character
    navlink::Reader r2(sb, sizeof sb);
    char out[8];
    CHECK(!r2.str(out, 7) && r2.badText);
    uint8_t sb2[] = {2, 0xC3, 0x28}; // invalid UTF-8
    navlink::Reader r3(sb2, sizeof sb2);
    CHECK(!r3.str(out, 7) && r3.badText);
    uint8_t sb3[] = {5, 'a', 'b'}; // longer than the buffer
    navlink::Reader r4(sb3, sizeof sb3);
    CHECK(!r4.str(out, 7) && !r4.ok);
    CHECK(navlink::validUtf8Text("Caf\xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80"));
    CHECK(!navlink::validUtf8Text("\xC0\x80") && !navlink::validUtf8Text("\xED\xA0\x80") && !navlink::validUtf8Text("\xF5\x80\x80\x80"));
}

static void testFraming()
{
    CHECK(navlink::crc16((const uint8_t *)"123456789", 9) == 0x29B1);
    srand(7);
    for (int i = 0; i < 2000; i++) {
        uint8_t pl[navlink::kMaxPayload];
        size_t len = rand() % (navlink::kMaxPayload + 1);
        for (size_t k = 0; k < len; k++) pl[k] = (uint8_t)(rand() % 5 ? rand() : 0);
        uint8_t buf[navlink::kMaxEncoded];
        size_t n = navlink::encodeFrame((uint8_t)(rand() % 128), (uint8_t)rand(), pl, len, buf, sizeof buf);
        CHECK(n > 2 && buf[0] == navlink::kSof && buf[n - 1] == 0);
        for (size_t k = 1; k + 1 < n; k++) CHECK(buf[k] != 0);
        navlink::FrameParser p;
        navlink::Frame f;
        bool got = false;
        for (size_t k = 0; k < n; k++) got = p.feed(buf[k], f);
        CHECK(got && f.len == len && memcmp(f.payload, pl, len) == 0);
    }
    uint8_t big[navlink::kMaxPayload + 1] = {0}, buf[navlink::kMaxEncoded + 8];
    CHECK(navlink::encodeFrame(1, 1, big, sizeof big, buf, sizeof buf) == 0); // too large is refused
    // garbage never produces a frame or a crash; a valid frame after garbage is found
    navlink::FrameParser p;
    navlink::Frame f;
    for (int i = 0; i < 100000; i++) p.feed((uint8_t)rand(), f); // may rarely complete a frame by chance: tolerated, CRC makes it ~impossible
    uint8_t ok[navlink::kMaxEncoded];
    size_t n = navlink::encodeFrame(2, 9, (const uint8_t *)"hi", 2, ok, sizeof ok);
    bool got = false;
    for (int k = 0; k < 3; k++) p.feed(0, f);  // flush any half frame
    for (size_t k = 0; k < n; k++) got = p.feed(ok[k], f);
    CHECK(got && f.type == 2 && f.seq == 9);
    // a runaway frame is dropped and the next one is accepted
    navlink::FrameParser p2;
    p2.feed(navlink::kSof, f);
    for (int i = 0; i < 600; i++) p2.feed(0x55, f);
    p2.feed(0, f);
    got = false;
    for (size_t k = 0; k < n; k++) got = p2.feed(ok[k], f);
    CHECK(got && p2.dropped == 1);
}

int main(int argc, char **argv)
{
    if (argc == 6 && !strcmp(argv[1], "dist")) {
        double a = atof(argv[2]), b = atof(argv[3]), c = atof(argv[4]), d = atof(argv[5]);
        printf("%.9f %.9f\n", nav::distanceM(a, b, c, d), nav::bearingDeg(a, b, c, d));
        return 0;
    }
    if (argc == 8 && !strcmp(argv[1], "xt")) {
        double xt, at;
        nav::trackPosition(atof(argv[2]), atof(argv[3]), atof(argv[4]), atof(argv[5]), atof(argv[6]), atof(argv[7]), xt, at);
        printf("%.9f %.9f\n", xt, at);
        return 0;
    }
    if (argc >= 2 && !strcmp(argv[1], "nmea")) {
        nav::State st = makeState(argc, argv, 2);
        navlink::NavNmea n;
        navlink::buildNavNmea(st, n);
        for (size_t i = 0; i < n.count; i++) fputs(n.line[i], stdout);
        return 0;
    }
    if (argc == 9 && !strcmp(argv[1], "utc")) { // y m d h mi s seconds -> "y m d h mi s"
        navlink::UtcTime t;
        t.valid = true; t.year = (uint16_t)atoi(argv[2]); t.month = (uint8_t)atoi(argv[3]); t.day = (uint8_t)atoi(argv[4]);
        t.hour = (uint8_t)atoi(argv[5]); t.minute = (uint8_t)atoi(argv[6]); t.second = (uint8_t)atoi(argv[7]);
        navlink::UtcTime r = navlink::utcAdd(t, (uint32_t)atoll(argv[8]));
        printf("%u %u %u %u %u %u\n", r.year, r.month, r.day, r.hour, r.minute, r.second);
        return 0;
    }
    srand(12345);
    testGeodesy();
    testGotoWalk();
    testAlertsRearm();
    testStartInsideAlertZone();
    testHeadingAndGps();
    testPauseAndRadius();
    testQueueAndLimits();
    testStorePersistence();
    testRouteFollowing();
    testRoutePersistence();
    testNmeaAndLns();
    testWriterReader();
    testFraming();
    if (failures) { printf("%d check(s) failed\n", failures); return 1; }
    printf("nav checks passed\n");
    return 0;
}
