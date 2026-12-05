#include "nav.h"
#include <math.h>
#include <string.h>

namespace nav {

static const double kRad = 3.14159265358979323846 / 180.0;

static double norm360(double d)
{
    d = fmod(d, 360.0);
    return d < 0 ? d + 360.0 : d;
}

double distanceM(double lat1, double lon1, double lat2, double lon2)
{
    double p1 = lat1 * kRad, p2 = lat2 * kRad, dp = p2 - p1, dl = (lon2 - lon1) * kRad;
    double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
    return 2.0 * kEarthR * atan2(sqrt(a), sqrt(fmax(0.0, 1.0 - a)));
}

double bearingDeg(double lat1, double lon1, double lat2, double lon2)
{
    double p1 = lat1 * kRad, p2 = lat2 * kRad, dl = (lon2 - lon1) * kRad;
    double y = sin(dl) * cos(p2);
    double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
    return norm360(atan2(y, x) / kRad);
}

void destination(double lat, double lon, double bearing, double distM, double &outLat, double &outLon)
{
    double d = distM / kEarthR, b = bearing * kRad, p1 = lat * kRad, l1 = lon * kRad;
    double p2 = asin(sin(p1) * cos(d) + cos(p1) * sin(d) * cos(b));
    double l2 = l1 + atan2(sin(b) * sin(d) * cos(p1), cos(d) - sin(p1) * sin(p2));
    outLat = p2 / kRad;
    outLon = fmod(l2 / kRad + 540.0, 360.0) - 180.0;
}

void trackPosition(double aLat, double aLon, double bLat, double bLon, double pLat, double pLon, double &xteM, double &atM)
{
    double d13 = distanceM(aLat, aLon, pLat, pLon) / kEarthR;
    double t13 = bearingDeg(aLat, aLon, pLat, pLon) * kRad;
    double t12 = bearingDeg(aLat, aLon, bLat, bLon) * kRad;
    double s = sin(d13) * sin(t13 - t12);
    s = fmax(-1.0, fmin(1.0, s));
    double xt = asin(s);
    xteM = xt * kEarthR;
    double c = cos(d13) / cos(xt);
    c = fmax(-1.0, fmin(1.0, c));
    atM = acos(c) * kEarthR;
    if (cos(t13 - t12) < 0) atM = -atM;
}

// ---------------------------------------------------------------------------

void Engine::push(uint8_t code, uint16_t leg, int32_t value)
{
    Event e;
    e.code = code;
    e.leg = leg;
    e.value = value;
    strncpy(e.name, st_.name, sizeof e.name - 1);
    e.name[sizeof e.name - 1] = 0;
    if (qCount_ == 16) { // full: drop the oldest
        qHead_ = (qHead_ + 1) % 16;
        qCount_--;
    }
    uint8_t idx = (qHead_ + qCount_) % 16;
    qCount_++;
    q_[idx] = e;
}

bool Engine::popEvent(Event &e)
{
    if (!qCount_) return false;
    e = q_[qHead_];
    qHead_ = (qHead_ + 1) % 16;
    qCount_--;
    return true;
}

static void copyName(char *dst, const char *src)
{
    strncpy(dst, src ? src : "", 24);
    dst[24] = 0;
}

bool Engine::startGoto(double lat, double lon, const char *name, uint16_t radiusM, uint32_t nowMs)
{
    if (!(lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180)) return false;
    st_ = State();
    st_.active = true;
    st_.mode = MODE_GOTO;
    st_.legs = 1;
    st_.targetLat = lat;
    st_.targetLon = lon;
    st_.radiusM = radiusM;
    copyName(st_.name, name);
    st_.gpsOk = true; // grace period: "lost" is declared after kGpsLostMs without a fix
    lastValidMs_ = nowMs;
    lastMs_ = 0;
    inSinceMs_ = 0;
    lostSent_ = baselined_ = haveEma_ = false;
    ema_ = 0;
    push(EV_NAV_STARTED, 0, 0);
    return true;
}

void Engine::restoreGoto(double lat, double lon, const char *name, uint16_t radiusM, bool paused)
{
    if (!startGoto(lat, lon, name, radiusM, 0)) return;
    qCount_ = 0; // restoring is not news
    st_.paused = paused;
}

void Engine::stop(uint32_t nowMs)
{
    (void)nowMs;
    if (!st_.active) return;
    push(EV_NAV_STOPPED, st_.leg, 0);
    State keep;
    st_ = keep;
}

bool Engine::pause()
{
    if (!st_.active) return false;
    st_.paused = true;
    return true;
}

bool Engine::resume(uint32_t nowMs)
{
    if (!st_.active) return false;
    st_.paused = false;
    baselined_ = false; // alerts re-arm from the current distance
    inSinceMs_ = 0;
    lastValidMs_ = nowMs;
    return true;
}

// Mark thresholds that are already inside as fired, so only an inward crossing raises an alert.
void Engine::rearm(double distM, bool silent)
{
    (void)silent;
    for (int i = 0; i < 3; i++) {
        double t = cfg_.alertM[i];
        if (t > 0) fired_[i] = distM <= t;
        else fired_[i] = true;
    }
    baselined_ = true;
}

void Engine::update(const Fix &f)
{
    if (!st_.active) return;
    uint32_t now = f.ms;

    // GPS presence
    if (f.valid) {
        lastValidMs_ = now;
        if (!st_.gpsOk || lostSent_) {
            if (lostSent_ && !st_.paused) push(EV_GPS_RECOVERED, st_.leg, 0);
            lostSent_ = false;
        }
        st_.gpsOk = true;
    } else if (now - lastValidMs_ > kGpsLostMs) {
        if (!lostSent_ && !st_.paused) push(EV_GPS_LOST, st_.leg, 0);
        lostSent_ = true;
        st_.gpsOk = false;
    }
    if (!f.valid) return; // keep the last figures

    double dist = distanceM(f.lat, f.lon, st_.targetLat, st_.targetLon);
    st_.haveFix = true;
    st_.bearingDeg = (float)bearingDeg(f.lat, f.lon, st_.targetLat, st_.targetLon);
    st_.distanceDm = (uint32_t)(dist * 10.0 + 0.5);
    st_.remainingM = (uint32_t)(dist + 0.5);
    st_.xteCm = 0;

    // heading from the course over ground, only when moving fast enough
    if (f.courseValid && f.speedMs * 3.6f >= cfg_.minHeadingKmh10 / 10.0f) {
        st_.headingDeg = f.courseDeg;
        st_.headingKnown = true;
        headingMs_ = now;
    }
    st_.headingFresh = st_.headingKnown && (now - headingMs_) <= kHeadingStaleMs;

    // smoothed speed (30 s time constant) and ETA
    double dt = lastMs_ ? (now - lastMs_) / 1000.0 : 0.0;
    lastMs_ = now;
    if (!haveEma_) { ema_ = f.speedMs; haveEma_ = true; }
    else if (dt > 0) { if (dt > 5) dt = 5; ema_ += dt / (30.0 + dt) * (f.speedMs - ema_); }
    st_.speedMs = (float)ema_;
    st_.etaS = (ema_ >= 0.5 && !st_.arrived) ? (uint32_t)(dist / ema_ + 0.5) : kEtaUnknown;

    if (st_.paused) return;
    if (!baselined_) rearm(dist, true);

    // arrival: inside the radius for kArriveHoldMs
    double r = st_.radiusM ? st_.radiusM : cfg_.radiusM;
    double eff = f.hdop > 0 ? fmax(r, 5.0 * f.hdop) : r;
    if (!st_.arrived) {
        if (dist <= eff) {
            if (!inSinceMs_) inSinceMs_ = now ? now : 1;
            if (now - inSinceMs_ >= kArriveHoldMs) {
                st_.arrived = true;
                st_.etaS = kEtaUnknown;
                push(EV_WP_REACHED, st_.leg, (int32_t)st_.distanceDm);
            }
        } else {
            inSinceMs_ = 0;
        }
    }

    // distance alerts: once per approach, re-armed when the distance grows 25 % past the threshold
    for (int i = 0; i < 3; i++) {
        double t = cfg_.alertM[i];
        if (t <= 0) continue;
        if (dist > t * 1.25) fired_[i] = false;
        else if (dist <= t && !fired_[i] && !st_.arrived) {
            fired_[i] = true;
            push(EV_DIST_ALERT, st_.leg, (int32_t)t);
        }
    }
}

} // namespace nav
