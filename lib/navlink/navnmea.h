// NMEA 0183 sentences describing the current navigation target, so software that knows nothing about NavLink
// (OpenCPN, gpsd clients) shows it: RMB (steering data), XTE (cross-track error) and WPL (the target waypoint).
// Portable C++ (no Arduino): built into the firmware and into the PC tests.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "nav.h"

namespace navlink {

constexpr size_t kNmeaMax = 84; // 82 characters including CR LF, and the terminating zero

struct NavNmea {
    char line[3][kNmeaMax];
    size_t len[3] = {0, 0, 0};
    size_t count = 0;
};

// Builds the sentences for the current state (talker "GP"): WPL, RMB and, on a route leg, XTE.
// Returns the number of sentences: 0 when there is no target or it is paused. Each line ends with CR LF.
size_t buildNavNmea(const nav::State &st, NavNmea &out);

// UTF-8 name -> NMEA identifier: ASCII only, no space or reserved characters, at most maxLen characters.
size_t nmeaId(const char *utf8, char *out, size_t maxLen);

uint8_t nmeaChecksum(const char *body, size_t n); // XOR of the characters between '$' and '*'

} // namespace navlink
