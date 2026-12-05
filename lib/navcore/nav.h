// Navigation engine: geodesy helpers and the guidance state machine.
// Portable C++ (no Arduino): built into the firmware and into the PC tests.
#pragma once
#include <stddef.h>
#include <stdint.h>

#ifndef NAV_MAX_ROUTE_PTS
#define NAV_MAX_ROUTE_PTS 1000 // points of the route being followed (copied to RAM)
#endif

namespace nav {

constexpr double kEarthR = 6371008.8; // metres, mean radius

double distanceM(double lat1, double lon1, double lat2, double lon2);  // great circle (haversine)
double bearingDeg(double lat1, double lon1, double lat2, double lon2); // initial bearing, 0..360, true north
void destination(double lat, double lon, double bearing, double distM, double &outLat, double &outLon);
// Position P against the leg A -> B: xteM > 0 when P is right of the line, atM is the distance along it
// from A (negative before A).
void trackPosition(double aLat, double aLon, double bLat, double bLon, double pLat, double pLon, double &xteM, double &atM);

struct Fix {
    bool valid = false;
    double lat = 0, lon = 0;
    float speedMs = 0;
    bool courseValid = false;
    float courseDeg = 0;
    float hdop = 0; // 0 = unknown
    uint32_t ms = 0;
};

struct Config {
    uint16_t radiusM = 25;       // default arrival radius
    uint16_t corridorM = 50;     // default route corridor
    uint16_t alertM[3] = {500, 100, 0}; // distance alerts, 0 = off
    uint8_t autoAdvance = 1;
    uint16_t minHeadingKmh10 = 30; // speed for a valid heading, 0.1 km/h
};

enum EventCode : uint8_t {
    EV_WP_REACHED = 1, EV_ROUTE_COMPLETE, EV_OFF_ROUTE, EV_BACK_ON_ROUTE, EV_DIST_ALERT,
    EV_NAV_STARTED, EV_NAV_STOPPED, EV_GPS_LOST, EV_GPS_RECOVERED, EV_STORE_CHANGED
};

struct Event {
    uint8_t code = 0;
    uint16_t leg = 0;
    int32_t value = 0;
    char name[25] = "";
};

enum Mode : uint8_t { MODE_NONE = 0, MODE_GOTO = 1, MODE_ROUTE = 2 };

// A route point as the engine uses it (the same fields as the NavLink record).
enum PointFlags : uint8_t { RP_ANNOUNCE = 1, RP_MUST_REACH = 2 };
struct RoutePoint {
    int32_t lat = 0, lon = 0; // degrees x 1e7
    uint8_t flags = 0;
    char label[13] = "";
};
// Where the engine reads the points of a route from (it copies them once).
struct PointSource {
    virtual uint16_t count() const = 0;
    virtual bool get(uint16_t i, RoutePoint &out) const = 0;
    virtual ~PointSource() {}
};
struct ArrayPoints : PointSource {
    const RoutePoint *p;
    uint16_t n;
    ArrayPoints(const RoutePoint *pts, uint16_t cnt) : p(pts), n(cnt) {}
    uint16_t count() const override { return n; }
    bool get(uint16_t i, RoutePoint &out) const override { if (i >= n) return false; out = p[i]; return true; }
};

enum StartMode : uint8_t { START_FIRST = 0, START_NEAREST = 1, START_INDEX = 2 };

constexpr uint32_t kEtaUnknown = 0xFFFFFFFFu;

struct State {
    bool active = false, paused = false, gpsOk = false, arrived = false, offRoute = false;
    Mode mode = MODE_NONE;
    uint32_t routeId = 0;
    uint16_t leg = 0, legs = 0;
    double targetLat = 0, targetLon = 0;
    uint16_t radiusM = 0; // arrival radius of the target, 0 = default
    char name[25] = "";  // goto: target name; route: route name
    char label[13] = ""; // route: label of the target point
    char prevLabel[13] = ""; // route: label of the point before it (the leg starts there), empty for the first
    bool loop = false, reversed = false;
    uint16_t corridorM = 0; // effective corridor of the route
    bool haveFix = false;      // distance and bearing are valid
    float bearingDeg = 0;
    float headingDeg = 0;
    bool headingKnown = false; // a heading was ever measured
    bool headingFresh = false; // ... and it is recent
    uint32_t distanceDm = 0;   // decimetres
    int32_t xteCm = 0;
    uint32_t remainingM = 0;
    uint32_t etaS = kEtaUnknown;
    float speedMs = 0;         // smoothed
};

class Engine {
public:
    void setConfig(const Config &c) { cfg_ = c; }
    const Config &config() const { return cfg_; }

    bool startGoto(double lat, double lon, const char *name, uint16_t radiusM, uint32_t nowMs);
    void restoreGoto(double lat, double lon, const char *name, uint16_t radiusM, bool paused); // after a reboot, no event
    // Route following. The points are copied: the caller's storage may go away afterwards.
    // n >= 1 and <= NAV_MAX_ROUTE_PTS. A loop route ends with a closing leg back to its first point.
    bool startRoute(uint32_t id, const char *name, uint16_t corridorM, bool loop, const PointSource &pts, bool reverse,
                    uint8_t startMode, uint16_t startIdx, uint32_t nowMs);
    bool restoreRoute(uint32_t id, const char *name, uint16_t corridorM, bool loop, const PointSource &pts, bool reverse,
                      uint16_t leg); // after a reboot: paused, no event
    bool next(uint32_t nowMs);     // skip to the next point (route only)
    bool previous(uint32_t nowMs);
    bool restart(uint32_t nowMs);  // back to the first point
    bool reverseRoute(uint32_t nowMs); // walk it the other way, from the leg nearest to the next fix
    bool nearest(uint32_t nowMs);      // rejoin the route at the leg nearest to the next fix
    void stop(uint32_t nowMs);
    bool pause();  // false when there is nothing to pause
    bool resume(uint32_t nowMs);
    void update(const Fix &f);

    const State &state() const { return st_; }
    bool popEvent(Event &e);

    static constexpr uint32_t kGpsLostMs = 10000, kArriveHoldMs = 2000, kHeadingStaleMs = 10000;

private:
    void push(uint8_t code, uint16_t leg, int32_t value);
    void rearm(double distM, bool silent);
    bool setupRoute(uint32_t id, const char *name, uint16_t corridorM, bool loop, const PointSource &pts, bool reverse, uint32_t nowMs);
    uint16_t legCount() const { return (uint16_t)(nPts_ + (st_.loop ? 1 : 0)); }
    const RoutePoint &pt(uint16_t j) const;
    void buildRemaining();
    void setTarget();
    void advanceTo(uint16_t leg, bool announce);
    void chooseNearest(double lat, double lon);

    Config cfg_;
    State st_;
    Event q_[16];
    uint8_t qHead_ = 0, qCount_ = 0;
    uint32_t lastValidMs_ = 0, lastMs_ = 0, headingMs_ = 0, inSinceMs_ = 0;
    bool lostSent_ = false, baselined_ = false, haveEma_ = false;
    bool fired_[3] = {false, false, false};
    double ema_ = 0;
    // route in progress
    RoutePoint rp_[NAV_MAX_ROUTE_PTS];
    uint32_t remAfter_[NAV_MAX_ROUTE_PTS + 1];
    uint16_t nPts_ = 0;
    bool pendingNearest_ = false;
    uint8_t abeam_ = 0;
    uint32_t offSince_ = 0, backSince_ = 0;
};

} // namespace nav
