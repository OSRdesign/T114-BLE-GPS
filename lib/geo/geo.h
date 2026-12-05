#pragma once
// Pure helpers (no Arduino dependency, unit tested on the PC): coordinate formats,
// local time and sunrise / sunset.
#include <stdint.h>

enum CoordFormat : uint8_t { CF_DD, CF_DDM, CF_DMS, CF_UTM, CF_MGRS, CF_MAIDEN, CF_COUNT };
extern const char *const kCoordName[CF_COUNT];

// A '^' in the text stands for the degree sign (the display font has none; the UI draws a ring).
struct CoordText {
    char label1[24], val1[28], label2[24], val2[28];
};
void formatCoord(CoordFormat f, double lat, double lon, bool compact, CoordText &out);

// UTM (WGS84). False outside 80S..84N.
bool toUtm(double lat, double lon, int &zone, char &band, double &easting, double &northing);
void maidenhead(double lat, double lon, char out[9]); // 8 characters, e.g. JN18eu55

struct DateTime {
    int year, month, day, hour, minute, second;
};
DateTime shiftMinutes(const DateTime &utc, int minutes); // UTC + offset, date rolls over
int weekday(int year, int month, int day);               // 0 = Sunday
const char *weekdayName(int wd);                         // "Sun" ...
void formatTz(char *out, int n, int quarterHours);       // "UTC+5:45"

// Sunrise and sunset in UTC hours (0..24). state: 0 normal, 1 sun never sets, 2 never rises.
void sunTimes(double lat, double lon, int year, int month, int day, double &riseUtcH, double &setUtcH, int &state);
