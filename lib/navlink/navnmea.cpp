#include "navnmea.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace navlink {

uint8_t nmeaChecksum(const char *body, size_t n)
{
    uint8_t c = 0;
    for (size_t i = 0; i < n; i++) c ^= (uint8_t)body[i];
    return c;
}

size_t nmeaId(const char *s, char *out, size_t maxLen)
{
    // U+00C0..U+00FF without their accents
    static const char l1[65] = "AAAAAAACEEEEIIIIDNOOOOO*OUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";
    size_t n = 0;
    const uint8_t *p = (const uint8_t *)s;
    while (*p && n < maxLen) {
        uint8_t c = *p;
        char o = 0;
        const char *extra = nullptr;
        if (c < 0x80) {
            o = (char)c;
            p++;
        } else if (c == 0xC3 && p[1] >= 0x80 && p[1] <= 0xBF) {
            o = l1[p[1] - 0x80];
            p += 2;
        } else if (c == 0xC5 && (p[1] == 0x93 || p[1] == 0x92)) {
            o = p[1] == 0x93 ? 'o' : 'O';
            extra = p[1] == 0x93 ? "e" : "E";
            p += 2;
        } else {
            o = '_';
            p++;
            while ((*p & 0xC0) == 0x80) p++;
        }
        if (o == ' ') o = '_';
        if (o < 0x21 || o > 0x7E || strchr(",*^!~$\\", o)) o = '_';
        out[n++] = o;
        if (extra && n < maxLen) out[n++] = *extra;
    }
    out[n] = 0;
    return n;
}

// ddmm.mmmm / dddmm.mmmm from a coordinate in degrees, integer arithmetic so 59.99996 minutes carries correctly
static void fmtCoord(char *out, size_t cap, double deg, bool lat)
{
    bool neg = deg < 0;
    int m4 = (int)lround(fabs(deg) * 600000.0); // minutes x 10000, at most 1.08e8: fits 32 bits (the device printf has no %lld)
    int d = m4 / 600000, rem = m4 % 600000;
    if (lat) snprintf(out, cap, "%02d%02d.%04d,%c", d, rem / 10000, rem % 10000, neg ? 'S' : 'N');
    else snprintf(out, cap, "%03d%02d.%04d,%c", d, rem / 10000, rem % 10000, neg ? 'W' : 'E');
}

static void finish(char *line, size_t cap, size_t &len, const char *body)
{
    // body is everything between '$' and '*'
    int n = snprintf(line, cap, "$%s*%02X\r\n", body, nmeaChecksum(body, strlen(body)));
    len = n > 0 && (size_t)n < cap ? (size_t)n : 0;
}

size_t buildNavNmea(const nav::State &st, NavNmea &out)
{
    out.count = 0;
    if (!st.active || st.paused) return 0;
    const char *destSrc = st.mode == nav::MODE_ROUTE && st.label[0] ? st.label : st.name;
    char fallback[16];
    if (st.mode == nav::MODE_ROUTE && !st.label[0]) {
        snprintf(fallback, sizeof fallback, "WP%u", (unsigned)(st.leg + 1));
        destSrc = fallback;
    }
    bool ok = st.haveFix && st.gpsOk;
    bool onLeg = st.mode == nav::MODE_ROUTE && st.leg > 0;

    char lat[16], lon[16];
    fmtCoord(lat, sizeof lat, st.targetLat, true);
    fmtCoord(lon, sizeof lon, st.targetLon, false);

    char xtePart[24] = ","; // two empty fields
    double xtNm = 0;
    if (ok && onLeg) {
        xtNm = fabs(st.xteCm) / 100.0 / 1852.0;
        if (xtNm > 9.99) xtNm = 9.99;
        snprintf(xtePart, sizeof xtePart, "%.2f,%c", xtNm, st.xteCm > 0 ? 'L' : 'R'); // steer back: left of a line you are right of
    }

    // The IDs are shortened until the longest sentence fits the 82 character limit.
    for (size_t maxId = 12; maxId >= 3; maxId--) {
        char dest[16], orig[16], body[96];
        nmeaId(destSrc, dest, maxId);
        nmeaId(st.mode == nav::MODE_ROUTE ? st.prevLabel : "", orig, maxId);
        if (!dest[0]) strcpy(dest, "TARGET");
        char rest[40] = ",,"; // range, bearing, closing speed: three empty fields
        if (ok) {
            double rangeNm = st.distanceDm / 10.0 / 1852.0;
            char vmg[16] = "";
            if (st.headingFresh) {
                double v = st.speedMs * cos((st.bearingDeg - st.headingDeg) * 3.14159265358979 / 180.0) * 1.943844;
                snprintf(vmg, sizeof vmg, "%.1f", v);
            }
            snprintf(rest, sizeof rest, "%.2f,%.1f,%s", rangeNm > 9999.99 ? 9999.99 : rangeNm, st.bearingDeg, vmg);
        }
        snprintf(body, sizeof body, "GPRMB,%c,%s,%s,%s,%s,%s,%s,%c,%c", ok ? 'A' : 'V', xtePart, orig, dest, lat, lon, rest,
                 st.arrived ? 'A' : 'V', ok ? 'A' : 'N');
        if (strlen(body) + 6 > 82) continue; // '$' + '*hh' + CR LF would pass 82
        finish(out.line[1], kNmeaMax, out.len[1], body);
        snprintf(body, sizeof body, "GPWPL,%s,%s,%s", lat, lon, dest);
        finish(out.line[0], kNmeaMax, out.len[0], body);
        out.count = 2;
        if (ok && onLeg) {
            snprintf(body, sizeof body, "GPXTE,A,A,%.2f,%c,N,A", xtNm, st.xteCm > 0 ? 'L' : 'R');
            finish(out.line[2], kNmeaMax, out.len[2], body);
            out.count = 3;
        }
        return out.count;
    }
    return 0;
}

} // namespace navlink
