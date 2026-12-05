// Navigation engine: geodesy helpers and the guidance state machine.
// Portable C++ (no Arduino): built into the firmware and into the PC tests.
#pragma once
#include <stddef.h>
#include <stdint.h>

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

constexpr uint32_t kEtaUnknown = 0xFFFFFFFFu;

struct State {
    bool active = false, paused = false, gpsOk = false, arrived = false, offRoute = false;
    Mode mode = MODE_NONE;
    uint32_t routeId = 0;
    uint16_t leg = 0, legs = 0;
    double targetLat = 0, targetLon = 0;
    uint16_t radiusM = 0; // arrival radius of the target, 0 = default
    char name[25] = "";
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

    Config cfg_;
    State st_;
    Event q_[16];
    uint8_t qHead_ = 0, qCount_ = 0;
    uint32_t lastValidMs_ = 0, lastMs_ = 0, headingMs_ = 0, inSinceMs_ = 0;
    bool lostSent_ = false, baselined_ = false, haveEma_ = false;
    bool fired_[3] = {false, false, false};
    double ema_ = 0;
};

} // namespace nav
