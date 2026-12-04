// Host test for src/geo.cpp. Run through tools/test/run_tests.py, which also cross-checks
// UTM and sun times against independent Python implementations ("utm" and "sun" commands).
#include "geo.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(int argc, char **argv)
{
    if (argc == 4 && !strcmp(argv[1], "utm")) {
        int z; char b; double e, n;
        bool ok = toUtm(atof(argv[2]), atof(argv[3]), z, b, e, n);
        printf("%d %d %c %.4f %.4f\n", ok, z, b, e, n);
        return 0;
    }
    if (argc == 7 && !strcmp(argv[1], "sun")) {
        double r, s; int st;
        sunTimes(atof(argv[2]), atof(argv[3]), atoi(argv[4]), atoi(argv[5]), atoi(argv[6]), r, s, st);
        printf("%d %.4f %.4f\n", st, r, s);
        return 0;
    }

    int z; char b; double e, n;
    // exact: on the central meridian of zone 31 (3 E), UTM northing = 0.9996 * meridian arc; arc(45 N) = 4984944.378 m
    CHECK(toUtm(45.0, 3.0, z, b, e, n) && z == 31 && b == 'T' && fabs(e - 500000.0) < 0.001 && fabs(n - 4982950.40) < 0.05,
          "central meridian %d%c %.3f %.3f", z, b, e, n);
    CHECK(toUtm(0.0, 3.0, z, b, e, n) && fabs(e - 500000.0) < 0.001 && fabs(n) < 0.001 && b == 'N', "equator %c %.3f %.3f", b, e, n);
    CHECK(toUtm(-0.0001, 3.0, z, b, e, n) && b == 'M' && n > 9999000, "south of equator %c %.3f", b, n);
    // zone rules
    CHECK(toUtm(60.39, 5.32, z, b, e, n) && z == 32 && b == 'V', "bergen %d%c", z, b);          // Norway
    CHECK(toUtm(78.2, 15.6, z, b, e, n) && z == 33 && b == 'X', "svalbard %d%c", z, b);          // Svalbard
    CHECK(toUtm(48.85, 2.29, z, b, e, n) && z == 31 && b == 'U', "paris %d%c", z, b);
    CHECK(toUtm(40.7, -74.0, z, b, e, n) && z == 18 && b == 'T', "new york %d%c", z, b);
    CHECK(toUtm(-33.86, 151.2, z, b, e, n) && z == 56 && b == 'H', "sydney %d%c", z, b);
    CHECK(!toUtm(-85, 0, z, b, e, n) && !toUtm(85, 0, z, b, e, n), "polar");

    // MGRS: 100 km square letters follow the zone's column set and the odd/even row offset
    CoordText t;
    formatCoord(CF_MGRS, 48.858222, 2.2945, false, t);       // Eiffel Tower: 31U DQ 48252 11935
    CHECK(!strcmp(t.val1, "31U DQ"), "mgrs %s | %s", t.val1, t.val2);
    formatCoord(CF_MGRS, 0.0, 3.0, false, t);                 // 31N, e=500000 n=0: 5th column letter of set 1 is E, row A
    CHECK(!strcmp(t.val1, "31N EA") && !strcmp(t.val2, "00000 00000"), "mgrs eq %s | %s", t.val1, t.val2);

    // Maidenhead: central London is IO91wm
    char m[9];
    maidenhead(51.5074, -0.1278, m);
    CHECK(!strncmp(m, "IO91wm", 6), "maiden %s", m);
    maidenhead(0.0, 0.0, m);
    CHECK(!strncmp(m, "JJ00aa", 6), "maiden origin %s", m);

    // degree formats
    formatCoord(CF_DMS, 48.858370, 2.294481, false, t);
    CHECK(!strcmp(t.val1, "N 48^51'30.13\"") && !strcmp(t.val2, "E 2^17'40.13\""), "dms %s %s", t.val1, t.val2);
    formatCoord(CF_DDM, -48.858370, -122.5, true, t);
    CHECK(!strcmp(t.val1, "S48^51.5022'") && !strcmp(t.val2, "W122^30.0000'"), "ddm %s %s", t.val1, t.val2);
    formatCoord(CF_DD, 48.85837, 2.294481, true, t);
    CHECK(!strcmp(t.val1, "N48.858370") && !strcmp(t.val2, "E2.294481"), "dd %s %s", t.val1, t.val2);
    formatCoord(CF_DMS, 0.99999999, 0.0, true, t); // rounding carries into the degrees
    CHECK(!strcmp(t.val1, "N1^00'00.00\""), "carry %s", t.val1);

    // dates
    DateTime u = {2026, 12, 31, 23, 30, 0}, l = shiftMinutes(u, 90);
    CHECK(l.year == 2027 && l.month == 1 && l.day == 1 && l.hour == 1 && l.minute == 0, "roll %d-%d-%d %d:%d", l.year, l.month, l.day, l.hour, l.minute);
    l = shiftMinutes(u, -(24 * 60 * 365 + 30));
    CHECK(l.year == 2025 && l.month == 12 && l.day == 31 && l.hour == 23 && l.minute == 0, "back %d-%d-%d %d:%d", l.year, l.month, l.day, l.hour, l.minute);
    DateTime leap = {2028, 2, 28, 23, 0, 0};
    l = shiftMinutes(leap, 120);
    CHECK(l.month == 2 && l.day == 29 && l.hour == 1, "leap %d-%d-%d", l.year, l.month, l.day);
    CHECK(weekday(2026, 12, 4) == 5, "weekday %d", weekday(2026, 12, 4));  // a Friday
    CHECK(weekday(2000, 1, 1) == 6 && weekday(1970, 1, 1) == 4, "weekday ref");
    char tz[16];
    formatTz(tz, sizeof tz, 23);  CHECK(!strcmp(tz, "UTC+5:45"), "tz %s", tz);
    formatTz(tz, sizeof tz, -14); CHECK(!strcmp(tz, "UTC-3:30"), "tz %s", tz);
    formatTz(tz, sizeof tz, 4);   CHECK(!strcmp(tz, "UTC+1"), "tz %s", tz);
    formatTz(tz, sizeof tz, 0);   CHECK(!strcmp(tz, "UTC+0"), "tz %s", tz);

    // sun: equinox day lengths near 12 h at the equator; polar day and night at 78 N
    double r, s; int st;
    sunTimes(0.0, 0.0, 2026, 3, 20, r, s, st);
    CHECK(st == 0 && fabs((s - r) - 12.1) < 0.15, "equinox %.3f %.3f", r, s);
    sunTimes(78.22, 15.65, 2026, 12, 21, r, s, st); CHECK(st == 2, "svalbard winter %d", st);
    sunTimes(78.22, 15.65, 2026, 6, 21, r, s, st);  CHECK(st == 1, "svalbard summer %d", st);

    printf(fails ? "%d FAILED\n" : "unit checks passed\n", fails);
    return fails ? 1 : 0;
}
