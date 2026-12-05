#include "nmeain.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace navlink {

bool parseNmeaCoord(const char *v, const char *hemi, bool lat, int32_t &out)
{
    size_t degDigits = lat ? 2 : 3;
    size_t len = strlen(v);
    if (len < degDigits + 3 || hemi[0] == 0 || hemi[1] != 0) return false;
    for (size_t i = 0; i < degDigits + 2; i++)
        if (v[i] < '0' || v[i] > '9') return false;
    if (v[degDigits + 2] != '.') return false;
    int dots = 0;
    for (size_t i = degDigits + 2; i < len; i++) {
        if (v[i] == '.') { if (++dots > 1) return false; }
        else if (v[i] < '0' || v[i] > '9') return false;
    }
    if (len - (degDigits + 3) > 8) return false;
    int deg = 0;
    for (size_t i = 0; i < degDigits; i++) deg = deg * 10 + (v[i] - '0');
    double min = atof(v + degDigits);
    if (min >= 60.0) return false;
    char h = hemi[0];
    bool neg;
    if (lat) {
        if (h != 'N' && h != 'S') return false;
        neg = h == 'S';
        if (deg > 90 || (deg == 90 && min > 0)) return false;
    } else {
        if (h != 'E' && h != 'W') return false;
        neg = h == 'W';
        if (deg > 180 || (deg == 180 && min > 0)) return false;
    }
    double d = deg + min / 60.0;
    long e7 = lround(d * 1e7);
    out = (int32_t)(neg ? -e7 : e7);
    return true;
}

static int hexv(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

NmeaIn::Kind NmeaIn::feed(uint8_t b)
{
    if (state_ == IDLE) {
        if (b == '$') { state_ = LINE; n_ = 0; }
        return K_NONE;
    }
    if (b == '\r' || b == '\n') {
        state_ = IDLE;
        if (n_ == 0) return K_NONE;
        buf_[n_] = 0;
        return parse();
    }
    if (b == '$') { n_ = 0; return K_NONE; } // a new sentence starts
    if (b < 0x20 || b > 0x7E || n_ >= sizeof buf_ - 1) { state_ = IDLE; return K_NONE; }
    buf_[n_++] = (char)b;
    return K_NONE;
}

NmeaIn::Kind NmeaIn::parse()
{
    // "TTSSS,fields*HH"
    if (n_ < 6 || buf_[n_ - 3] != '*') return K_NONE; // not ours to judge without a checksum
    int hi = hexv(buf_[n_ - 2]), lo = hexv(buf_[n_ - 1]);
    uint8_t sum = 0;
    for (size_t i = 0; i < n_ - 3; i++) sum ^= (uint8_t)buf_[i];
    bool isWpl = buf_[2] == 'W' && buf_[3] == 'P' && buf_[4] == 'L' && buf_[5] == ',';
    bool isRte = buf_[2] == 'R' && buf_[3] == 'T' && buf_[4] == 'E' && buf_[5] == ',';
    if (!isWpl && !isRte) return K_NONE;
    if (hi < 0 || lo < 0 || sum != (uint8_t)(hi * 16 + lo)) { rejected++; return K_NONE; }
    buf_[n_ - 3] = 0;
    char *f[24];
    int nf = 0;
    char *p = buf_ + 6;
    f[nf++] = p;
    for (; *p && nf < 24; p++)
        if (*p == ',') { *p = 0; f[nf++] = p + 1; }
    if (*p) { rejected++; return K_NONE; } // more fields than a sentence of 82 characters can hold
    // the RTE sequence stays open across other sentences; WPL never touches it
    return isWpl ? parseWpl(f, nf) : parseRte(f, nf);
}

NmeaIn::Kind NmeaIn::parseWpl(char *f[], int nf)
{
    if (nf != 5 || !f[4][0] || strlen(f[4]) > 24) { rejected++; return K_NONE; }
    int32_t la, lo;
    if (!parseNmeaCoord(f[0], f[1], true, la) || !parseNmeaCoord(f[2], f[3], false, lo)) { rejected++; return K_NONE; }
    lat = la;
    lon = lo;
    strcpy(name, f[4]);
    return K_WPL;
}

NmeaIn::Kind NmeaIn::parseRte(char *f[], int nf)
{
    // total, number, mode, route name, names...
    if (nf < 4) { rejected++; rteOpen_ = false; return K_NONE; }
    char *end;
    long total = strtol(f[0], &end, 10);
    if (*end || !f[0][0] || total < 1 || total > 99) { rejected++; rteOpen_ = false; return K_NONE; }
    long num = strtol(f[1], &end, 10);
    if (*end || !f[1][0] || num < 1 || num > total) { rejected++; rteOpen_ = false; return K_NONE; }
    if ((f[2][0] != 'c' && f[2][0] != 'w' && f[2][0] != 'C' && f[2][0] != 'W') || f[2][1]) { rejected++; rteOpen_ = false; return K_NONE; }
    if (strlen(f[3]) > 24) { rejected++; rteOpen_ = false; return K_NONE; }
    if (num == 1) {
        rteOpen_ = true;
        rteTotal_ = (uint16_t)total;
        rteNext_ = 1;
        nNames = 0;
        strcpy(routeName, f[3]);
    }
    if (!rteOpen_ || num != rteNext_ || total != rteTotal_ || strcmp(routeName, f[3]) != 0) {
        rejected++;
        rteOpen_ = false;
        return K_NONE;
    }
    for (int i = 4; i < nf; i++) {
        if (!f[i][0]) continue;
        if (strlen(f[i]) > 24 || nNames >= kMaxNames) { rejected++; rteOpen_ = false; return K_NONE; }
        strcpy(names[nNames++], f[i]);
    }
    rteNext_++;
    if (num < total) return K_NONE;
    rteOpen_ = false;
    return nNames >= 2 ? K_RTE : (rejected++, K_NONE);
}

} // namespace navlink
