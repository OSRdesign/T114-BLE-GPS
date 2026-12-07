#pragma once
// What the screen needs from the navigation side. Implemented by NavApp on the device and by a stub in the renderer.
#include "nav.h"

class NavSource {
public:
    virtual ~NavSource() {}
    virtual const nav::State &navState() const = 0;
    // The newest navigation event if it is younger than maxAgeMs (and not yet older than the UI wants to show).
    virtual bool recentEvent(nav::Event &e, uint32_t maxAgeMs) const = 0;
    virtual uint32_t eventSerial() const = 0; // increments with every event, so the UI can react once
    virtual bool pauseNav() = 0;
    virtual bool resumeNav() = 0;
    virtual void stopNav() = 0;
    virtual bool nextPoint() = 0;     // routes only
    virtual bool previousPoint() = 0;
    virtual bool reverseRoute() = 0;
    // Mark here: a waypoint at the current position, saved before it is reported. name receives "Mark n" on success.
    // MARK_SAVE_FAILED: the flash write failed, the mark was undone.
    enum MarkResult { MARK_OK, MARK_NO_FIX, MARK_FULL, MARK_SAVE_FAILED };
    virtual MarkResult markHere(char *name, size_t cap) = 0;
    // Track log
    virtual uint32_t trackCount() const = 0;
    virtual uint32_t trackCapacity() const = 0;
    virtual bool trackEnabled() const = 0;
    virtual void setTrackEnabled(bool on) = 0;
    virtual bool clearTrack() = 0;
    // Waypoints to pick from, in the order of navlink::pickOrder. Returns the number written.
    struct PickEntry {
        uint32_t id;
        char name[25];
        int32_t lat, lon; // degrees x 1e7
        bool mark;
    };
    static const uint16_t kPickMax = 128;
    virtual uint16_t pickList(PickEntry *out, uint16_t cap, bool haveFix, double lat, double lon) = 0;
    virtual bool lastMark(PickEntry &e) = 0;   // the newest mark, if any
    virtual bool gotoWaypoint(uint32_t id) = 0; // start navigating to it
    virtual bool takeNotice(char *text, size_t cap, bool &good) = 0; // news from the host (NMEA waypoints / routes received); once
    virtual bool deleteWaypoint(uint32_t id) = 0; // saved with the rest of the state; a running navigation to it goes on
};
