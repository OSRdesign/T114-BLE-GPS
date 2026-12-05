// Location and Navigation Service pieces for guidance (Bluetooth SIG, service 0x1819):
//   Navigation characteristic (0x2A68) value, and the LN Control Point (0x2A6B) procedures we support.
// Portable C++ (no Arduino): built into the firmware and into the PC tests.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "nav.h"

namespace navlink {

struct UtcTime {
    bool valid = false;
    uint16_t year = 0;
    uint8_t month = 0, day = 0, hour = 0, minute = 0, second = 0;
};
UtcTime utcAdd(const UtcTime &t, uint32_t seconds);

constexpr size_t kLnsNavMax = 16; // flags 2, bearing 2, heading 2, remaining distance 3, ETA 7

// Navigation characteristic value for the current state. 0 when there is no target.
// Flags: bit 0 remaining distance, bit 2 ETA, bits 3-4 position status, bit 5 heading source (0 = movement),
// bit 6 indicator type (1 = to destination), bit 7 waypoint reached, bit 8 destination reached.
size_t encodeLnsNavigation(const nav::State &st, const UtcTime &now, uint8_t *out, size_t cap);

// Bits added to the LN Feature value: 7 remaining distance, 9 estimated time of arrival.
constexpr uint32_t kLnFeatureRemainingDistance = 1u << 7, kLnFeatureEta = 1u << 9;

// ---- LN Control Point ----
enum LnOp : uint8_t {
    LNOP_SET_CUMULATIVE = 0x01, LNOP_MASK_LOC_SPEED = 0x02, LNOP_NAV_CONTROL = 0x03, LNOP_REQ_NUM_ROUTES = 0x04,
    LNOP_REQ_NAME_OF_ROUTE = 0x05, LNOP_SELECT_ROUTE = 0x06, LNOP_SET_FIX_RATE = 0x07, LNOP_SET_ELEVATION = 0x08,
    LNOP_RESPONSE = 0x20
};
enum LnNavCmd : uint8_t { LNNAV_STOP = 0, LNNAV_START, LNNAV_PAUSE, LNNAV_CONTINUE, LNNAV_SKIP_WAYPOINT, LNNAV_NEAREST_WAYPOINT };
enum LnResponse : uint8_t { LNRSP_SUCCESS = 1, LNRSP_NOT_SUPPORTED = 2, LNRSP_INVALID_PARAMETER = 3, LNRSP_FAILED = 4 };

// What the procedures act on. Route numbers on the wire are 1 based; the host interface is 0 based.
struct LnsHost {
    virtual uint16_t routeCount() = 0;
    virtual bool routeName(uint16_t index, char *out, size_t cap) = 0;
    virtual bool selectRoute(uint16_t index) = 0; // starts following it
    virtual bool navStop() = 0;
    virtual bool navStart() = 0;                  // restart the route, or resume it
    virtual bool navPause() = 0;
    virtual bool navContinue() = 0;
    virtual bool navSkip() = 0;
    virtual bool navNearest() = 0;
    virtual ~LnsHost() {}
};

// Handles one write to the control point and builds the response indication: 0x20, request op code, response value,
// optional parameter. Never returns 0 (an unknown request is answered "not supported").
// maxResp bounds the indication (the ATT payload: 20 bytes at the default MTU).
size_t lnsControlPoint(const uint8_t *req, size_t len, LnsHost &host, uint8_t *resp, size_t maxResp);

} // namespace navlink
