#pragma once
// Waypoints and routes as plain NMEA 0183 sentences, from chart software on the USB serial port.
//
//   $GPWPL,4851.5040,N,00217.6700,E,Tour_Eiffel*hh                 a waypoint
//   $GPRTE,2,1,c,Route 1,A,B,C*hh  $GPRTE,2,2,c,Route 1,D*hh       a route, in one or more sentences
//
// Any two letter talker is accepted. The checksum is required. Bytes outside 0x20..0x7E, or a line over 100
// characters, drop the sentence. RTE: `c` (complete) and `w` (working, first point is the leg start) are both taken as a plain
// list of waypoint names in order; the route is built when the last sentence of the sequence has arrived and all its
// names are waypoints known to the device (from earlier WPL sentences or any other source).
#include <stddef.h>
#include <stdint.h>
#include "navlink.h"

namespace navlink {

class NmeaIn {
public:
    enum Kind : uint8_t { K_NONE, K_WPL, K_RTE };
    static constexpr size_t kMaxNames = kMaxPointsPerImport;

    // Feeds one byte; returns what, if anything, just completed.
    Kind feed(uint8_t b);
    void reset() { n_ = 0; state_ = IDLE; }

    // after K_WPL
    int32_t lat = 0, lon = 0; // degrees x 1e7
    char name[25] = "";
    // after K_RTE
    char routeName[25] = "";
    size_t nNames = 0;
    char names[kMaxNames][25];

    uint32_t rejected = 0; // sentences of ours (WPL / RTE) dropped as malformed
private:
    enum { IDLE, LINE } state_ = IDLE;
    char buf_[104];
    size_t n_ = 0;
    // RTE sequence being collected
    bool rteOpen_ = false;
    uint16_t rteTotal_ = 0, rteNext_ = 0;
    Kind parse();
    Kind parseWpl(char *f[], int nf);
    Kind parseRte(char *f[], int nf);
};

// "ddmm.mmmm" / "dddmm.mmmm" plus hemisphere letter to degrees x 1e7. False when malformed or out of range.
bool parseNmeaCoord(const char *v, const char *hemi, bool lat, int32_t &out);

} // namespace navlink
