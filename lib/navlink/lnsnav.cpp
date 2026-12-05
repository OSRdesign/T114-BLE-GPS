#include "lnsnav.h"
#include <string.h>

namespace navlink {

// ---- UTC arithmetic (proleptic Gregorian, days from civil) ----
static int64_t daysFromCivil(int64_t y, unsigned m, unsigned d)
{
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void civilFromDays(int64_t z, int &y, unsigned &m, unsigned &d)
{
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    unsigned doe = (unsigned)(z - era * 146097);
    unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int64_t yy = (int64_t)yoe + era * 400;
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    unsigned mp = (5 * doy + 2) / 153;
    d = doy - (153 * mp + 2) / 5 + 1;
    m = mp + (mp < 10 ? 3 : -9);
    y = (int)(yy + (m <= 2));
}

UtcTime utcAdd(const UtcTime &t, uint32_t seconds)
{
    if (!t.valid) return t;
    int64_t days = daysFromCivil(t.year, t.month, t.day);
    int64_t secs = days * 86400 + t.hour * 3600 + t.minute * 60 + t.second + seconds;
    int64_t dd = secs / 86400;
    uint32_t rem = (uint32_t)(secs - dd * 86400);
    int y;
    unsigned m, d;
    civilFromDays(dd, y, m, d);
    UtcTime r;
    r.valid = true;
    r.year = (uint16_t)y;
    r.month = (uint8_t)m;
    r.day = (uint8_t)d;
    r.hour = (uint8_t)(rem / 3600);
    r.minute = (uint8_t)(rem / 60 % 60);
    r.second = (uint8_t)(rem % 60);
    return r;
}

static void put16(uint8_t *&p, uint16_t v) { *p++ = v & 0xFF; *p++ = v >> 8; }
static void put24(uint8_t *&p, uint32_t v) { *p++ = v & 0xFF; *p++ = (v >> 8) & 0xFF; *p++ = (v >> 16) & 0xFF; }

static uint16_t cdeg(float deg)
{
    int v = (int)(deg * 100.0f + 0.5f);
    return (uint16_t)(((v % 36000) + 36000) % 36000);
}

size_t encodeLnsNavigation(const nav::State &st, const UtcTime &now, uint8_t *out, size_t cap)
{
    if (!st.active || cap < kLnsNavMax) return 0;
    uint16_t flags = 0;
    uint8_t body[kLnsNavMax];
    uint8_t *p = body;

    bool last = st.mode != nav::MODE_ROUTE || st.leg + 1 >= st.legs;
    uint16_t pos = !st.haveFix ? 0 : st.gpsOk ? 1 : 3; // none, ok, last known
    flags |= (uint16_t)(pos << 3);
    if (last) flags |= 1 << 6; // indicator: to destination
    if (st.arrived) flags |= last ? (1 << 8) : (1 << 7);

    put16(p, st.haveFix ? cdeg(st.bearingDeg) : 0);
    put16(p, st.headingKnown ? cdeg(st.headingDeg) : 0);
    if (st.haveFix) {
        uint32_t d10 = st.remainingM > 1677721u ? 0xFFFFFFu : st.remainingM * 10u; // 0.1 m units, 24 bits
        put24(p, d10);
        flags |= 1 << 0;
    }
    if (st.haveFix && st.etaS != nav::kEtaUnknown && now.valid) {
        UtcTime eta = utcAdd(now, st.etaS);
        put16(p, eta.year);
        *p++ = eta.month;
        *p++ = eta.day;
        *p++ = eta.hour;
        *p++ = eta.minute;
        *p++ = eta.second;
        flags |= 1 << 2;
    }
    out[0] = flags & 0xFF;
    out[1] = flags >> 8;
    memcpy(out + 2, body, (size_t)(p - body));
    return 2 + (size_t)(p - body);
}

// ---- LN Control Point ----

static size_t reply(uint8_t *resp, uint8_t op, uint8_t value)
{
    resp[0] = LNOP_RESPONSE;
    resp[1] = op;
    resp[2] = value;
    return 3;
}

size_t lnsControlPoint(const uint8_t *req, size_t len, LnsHost &host, uint8_t *resp, size_t maxResp)
{
    if (maxResp < 3) return 0;
    uint8_t op = len ? req[0] : 0;
    switch (op) {
    case LNOP_NAV_CONTROL: {
        if (len != 2 || req[1] > LNNAV_NEAREST_WAYPOINT) return reply(resp, op, LNRSP_INVALID_PARAMETER);
        bool ok = false;
        switch (req[1]) {
        case LNNAV_STOP: ok = host.navStop(); break;
        case LNNAV_START: ok = host.navStart(); break;
        case LNNAV_PAUSE: ok = host.navPause(); break;
        case LNNAV_CONTINUE: ok = host.navContinue(); break;
        case LNNAV_SKIP_WAYPOINT: ok = host.navSkip(); break;
        case LNNAV_NEAREST_WAYPOINT: ok = host.navNearest(); break;
        }
        return reply(resp, op, ok ? LNRSP_SUCCESS : LNRSP_FAILED);
    }
    case LNOP_REQ_NUM_ROUTES: {
        if (len != 1) return reply(resp, op, LNRSP_INVALID_PARAMETER);
        if (maxResp < 5) return reply(resp, op, LNRSP_FAILED);
        size_t n = reply(resp, op, LNRSP_SUCCESS);
        uint16_t c = host.routeCount();
        resp[n++] = c & 0xFF;
        resp[n++] = c >> 8;
        return n;
    }
    case LNOP_REQ_NAME_OF_ROUTE: {
        if (len != 3) return reply(resp, op, LNRSP_INVALID_PARAMETER);
        uint16_t number = (uint16_t)(req[1] | req[2] << 8);
        if (number < 1 || number > host.routeCount()) return reply(resp, op, LNRSP_INVALID_PARAMETER);
        char name[32];
        if (!host.routeName((uint16_t)(number - 1), name, sizeof name)) return reply(resp, op, LNRSP_FAILED);
        size_t room = maxResp - 3, n = strlen(name);
        if (n > room) { // cut on a UTF-8 character boundary
            n = room;
            while (n > 0 && ((uint8_t)name[n] & 0xC0) == 0x80) n--;
        }
        size_t w = reply(resp, op, LNRSP_SUCCESS);
        memcpy(resp + w, name, n);
        return w + n;
    }
    case LNOP_SELECT_ROUTE: {
        if (len != 3) return reply(resp, op, LNRSP_INVALID_PARAMETER);
        uint16_t number = (uint16_t)(req[1] | req[2] << 8);
        if (number < 1 || number > host.routeCount()) return reply(resp, op, LNRSP_INVALID_PARAMETER);
        return reply(resp, op, host.selectRoute((uint16_t)(number - 1)) ? LNRSP_SUCCESS : LNRSP_FAILED);
    }
    default:
        return reply(resp, op, LNRSP_NOT_SUPPORTED); // set cumulative value, mask content, fix rate, elevation, unknown
    }
}

} // namespace navlink
