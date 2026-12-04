#include "geo.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const char *const kCoordName[CF_COUNT] = {"DD", "DDM", "DMS", "UTM", "MGRS", "MAIDEN"};

// ---- degrees ------------------------------------------------------------------------------

static void fmtDeg(char *out, int n, double v, char pos, char neg, CoordFormat f, bool compact)
{
    char h = v >= 0 ? pos : neg;
    double a = fabs(v);
    const char *sp = compact ? "" : " ";
    if (f == CF_DD) {
        snprintf(out, n, "%c%s%.6f", h, sp, a);
    } else if (f == CF_DDM) {
        long tm = lround(a * 60.0 * 10000.0); // ten-thousandths of a minute
        snprintf(out, n, "%c%s%ld^%02ld.%04ld'", h, sp, tm / 600000, (tm / 10000) % 60, tm % 10000);
    } else {
        long cs = lround(a * 3600.0 * 100.0); // hundredths of a second
        snprintf(out, n, "%c%s%ld^%02ld'%02ld.%02ld\"", h, sp, cs / 360000, (cs / 6000) % 60, (cs / 100) % 60, cs % 100);
    }
}

// ---- UTM / MGRS ------------------------------------------------------------------------------

bool toUtm(double lat, double lon, int &zone, char &band, double &easting, double &northing)
{
    if (lat < -80.0 || lat > 84.0) return false;
    while (lon < -180.0) lon += 360.0;
    while (lon >= 180.0) lon -= 360.0;
    zone = (int)floor((lon + 180.0) / 6.0) + 1;
    if (lat >= 56.0 && lat < 64.0 && lon >= 3.0 && lon < 12.0) zone = 32; // Norway
    if (lat >= 72.0 && lat < 84.0) {                                      // Svalbard
        if (lon >= 0.0 && lon < 9.0) zone = 31;
        else if (lon >= 9.0 && lon < 21.0) zone = 33;
        else if (lon >= 21.0 && lon < 33.0) zone = 35;
        else if (lon >= 33.0 && lon < 42.0) zone = 37;
    }
    static const char *bands = "CDEFGHJKLMNPQRSTUVWXX";
    int bi = (int)floor((lat + 80.0) / 8.0);
    band = bands[bi < 0 ? 0 : bi > 20 ? 20 : bi];

    const double a = 6378137.0, f = 1.0 / 298.257223563, k0 = 0.9996;
    const double e2 = f * (2 - f), ep2 = e2 / (1 - e2);
    double lon0 = ((zone - 1) * 6 - 180 + 3) * M_PI / 180.0;
    double phi = lat * M_PI / 180.0, lam = lon * M_PI / 180.0;
    double s = sin(phi), c = cos(phi), t = tan(phi);
    double N = a / sqrt(1 - e2 * s * s);
    double T = t * t, C = ep2 * c * c, A = c * (lam - lon0);
    double e4 = e2 * e2, e6 = e4 * e2;
    double M = a * ((1 - e2 / 4 - 3 * e4 / 64 - 5 * e6 / 256) * phi - (3 * e2 / 8 + 3 * e4 / 32 + 45 * e6 / 1024) * sin(2 * phi) +
                    (15 * e4 / 256 + 45 * e6 / 1024) * sin(4 * phi) - (35 * e6 / 3072) * sin(6 * phi));
    easting = k0 * N * (A + (1 - T + C) * pow(A, 3) / 6 + (5 - 18 * T + T * T + 72 * C - 58 * ep2) * pow(A, 5) / 120) + 500000.0;
    northing = k0 * (M + N * t * (A * A / 2 + (5 - T + 9 * C + 4 * C * C) * pow(A, 4) / 24 +
                                  (61 - 58 * T + T * T + 600 * C - 330 * ep2) * pow(A, 6) / 720));
    if (lat < 0) northing += 10000000.0;
    return true;
}

static bool toMgrs(double lat, double lon, char *zoneBand, char *square, char *eStr, char *nStr)
{
    int zone;
    char band;
    double e, n;
    if (!toUtm(lat, lon, zone, band, e, n)) return false;
    static const char *colSets[3] = {"ABCDEFGH", "JKLMNPQR", "STUVWXYZ"};
    static const char *rows = "ABCDEFGHJKLMNPQRSTUV";
    long ei = (long)floor(e), ni = (long)floor(n);
    int e100 = (int)(ei / 100000);
    if (e100 < 1) e100 = 1;
    if (e100 > 8) e100 = 8;
    int r = (int)((ni / 100000) % 20);
    if (zone % 2 == 0) r = (r + 5) % 20;
    snprintf(zoneBand, 8, "%d%c", zone, band);
    square[0] = colSets[(zone - 1) % 3][e100 - 1];
    square[1] = rows[r];
    square[2] = 0;
    snprintf(eStr, 8, "%05ld", ei % 100000);
    snprintf(nStr, 8, "%05ld", ni % 100000);
    return true;
}

// ---- Maidenhead ------------------------------------------------------------------------------

void maidenhead(double lat, double lon, char out[9])
{
    double lo = fmod(lon + 180.0, 360.0), la = lat + 90.0;
    if (lo < 0) lo += 360.0;
    if (la < 0) la = 0;
    if (la >= 180.0) la = 179.999999;
    out[0] = 'A' + (int)(lo / 20.0);
    out[1] = 'A' + (int)(la / 10.0);
    double lr = fmod(lo, 20.0), ar = fmod(la, 10.0);
    out[2] = '0' + (int)(lr / 2.0);
    out[3] = '0' + (int)ar;
    lr = fmod(lr, 2.0);
    ar = fmod(ar, 1.0);
    out[4] = 'a' + (int)(lr * 12.0);
    out[5] = 'a' + (int)(ar * 24.0);
    lr = lr * 12.0 - (int)(lr * 12.0);
    ar = ar * 24.0 - (int)(ar * 24.0);
    out[6] = '0' + (int)(lr * 10.0);
    out[7] = '0' + (int)(ar * 10.0);
    out[8] = 0;
}

// ---- formats -----------------------------------------------------------------------------------

void formatCoord(CoordFormat f, double lat, double lon, bool compact, CoordText &o)
{
    memset(&o, 0, sizeof o);
    switch (f) {
    case CF_UTM: {
        int zone;
        char band;
        double e, n;
        if (!toUtm(lat, lon, zone, band, e, n)) {
            strcpy(o.label1, "UTM");
            strcpy(o.val1, "n/a (polar)");
            return;
        }
        snprintf(o.label1, sizeof o.label1, "UTM ZONE %d%c", zone, band);
        snprintf(o.val1, sizeof o.val1, "%.0fE", e);
        strcpy(o.label2, "NORTHING");
        snprintf(o.val2, sizeof o.val2, "%.0fN", n);
        return;
    }
    case CF_MGRS: {
        char zb[8], sq[4], es[8], ns[8];
        if (!toMgrs(lat, lon, zb, sq, es, ns)) {
            strcpy(o.label1, "MGRS");
            strcpy(o.val1, "n/a (polar)");
            return;
        }
        strcpy(o.label1, "MGRS");
        snprintf(o.val1, sizeof o.val1, "%s %s", zb, sq);
        strcpy(o.label2, "EASTING NORTHING");
        snprintf(o.val2, sizeof o.val2, "%s %s", es, ns);
        return;
    }
    case CF_MAIDEN: {
        char m[9];
        maidenhead(lat, lon, m);
        strcpy(o.label1, "MAIDENHEAD");
        strcpy(o.val1, m);
        return;
    }
    default:
        strcpy(o.label1, "LATITUDE");
        strcpy(o.label2, "LONGITUDE");
        fmtDeg(o.val1, sizeof o.val1, lat, 'N', 'S', f, compact);
        fmtDeg(o.val2, sizeof o.val2, lon, 'E', 'W', f, compact);
    }
}

// ---- dates -----------------------------------------------------------------------------------

static long daysFromCivil(long y, int m, int d)
{
    y -= m <= 2;
    long era = (y >= 0 ? y : y - 399) / 400;
    long yoe = y - era * 400;
    long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

static void civilFromDays(long z, int &y, int &m, int &d)
{
    z += 719468;
    long era = (z >= 0 ? z : z - 146096) / 146097;
    long doe = z - era * 146097;
    long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    long yy = yoe + era * 400;
    long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    long mp = (5 * doy + 2) / 153;
    d = (int)(doy - (153 * mp + 2) / 5 + 1);
    m = (int)(mp < 10 ? mp + 3 : mp - 9);
    y = (int)(yy + (m <= 2));
}

DateTime shiftMinutes(const DateTime &u, int minutes)
{
    long t = daysFromCivil(u.year, u.month, u.day) * 86400L + u.hour * 3600L + u.minute * 60L + u.second + minutes * 60L;
    long days = t >= 0 ? t / 86400 : -((-t + 86399) / 86400);
    long rem = t - days * 86400;
    DateTime r;
    civilFromDays(days, r.year, r.month, r.day);
    r.hour = (int)(rem / 3600);
    r.minute = (int)(rem / 60 % 60);
    r.second = (int)(rem % 60);
    return r;
}

int weekday(int y, int m, int d)
{
    long days = daysFromCivil(y, m, d); // 1970-01-01 was a Thursday
    int w = (int)((days + 4) % 7);
    return w < 0 ? w + 7 : w;
}

const char *weekdayName(int wd)
{
    static const char *n[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
    return n[wd % 7];
}

void formatTz(char *out, int n, int q)
{
    int a = abs(q), h = a / 4, m = (a % 4) * 15;
    if (m) snprintf(out, n, "UTC%c%d:%02d", q < 0 ? '-' : '+', h, m);
    else snprintf(out, n, "UTC%c%d", q < 0 ? '-' : '+', h);
}

// ---- sun ---------------------------------------------------------------------------------------
// "Almanac for Computers" sunrise equation, zenith 90.833 degrees. Good to a couple of minutes.

static double sunEvent(double lat, double lon, int doy, bool rising, int &state)
{
    const double D2R = M_PI / 180.0;
    double lngHour = lon / 15.0;
    double t = doy + ((rising ? 6.0 : 18.0) - lngHour) / 24.0;
    double M = 0.9856 * t - 3.289;
    double L = M + 1.916 * sin(M * D2R) + 0.020 * sin(2 * M * D2R) + 282.634;
    L = fmod(L + 720.0, 360.0);
    double RA = atan(0.91764 * tan(L * D2R)) / D2R;
    RA = fmod(RA + 360.0, 360.0);
    RA += floor(L / 90.0) * 90.0 - floor(RA / 90.0) * 90.0;
    RA /= 15.0;
    double sinDec = 0.39782 * sin(L * D2R), cosDec = cos(asin(sinDec));
    double cosH = (cos(90.833 * D2R) - sinDec * sin(lat * D2R)) / (cosDec * cos(lat * D2R));
    if (cosH > 1.0) { state = 2; return 0; }  // never rises
    if (cosH < -1.0) { state = 1; return 0; } // never sets
    double H = rising ? 360.0 - acos(cosH) / D2R : acos(cosH) / D2R;
    H /= 15.0;
    double T = H + RA - 0.06571 * t - 6.622;
    double UT = fmod(T - lngHour + 48.0, 24.0);
    return UT;
}

void sunTimes(double lat, double lon, int y, int m, int d, double &rise, double &set, int &state)
{
    int doy = (int)(daysFromCivil(y, m, d) - daysFromCivil(y, 1, 1)) + 1;
    state = 0;
    rise = sunEvent(lat, lon, doy, true, state);
    set = sunEvent(lat, lon, doy, false, state);
}
