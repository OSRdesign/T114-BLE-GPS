// Unit tests for the navigation engine and the NavLink state persistence.
//   nav_test                        run the checks
//   nav_test dist lat1 lon1 lat2 lon2        -> distance (m) and bearing (deg)
//   nav_test xt aLat aLon bLat bLon pLat pLon -> cross-track (m) and along-track (m)
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include "nav.h"
#include "navlink.h"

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
    testWriterReader();
    testFraming();
    if (failures) { printf("%d check(s) failed\n", failures); return 1; }
    printf("nav checks passed\n");
    return 0;
}
