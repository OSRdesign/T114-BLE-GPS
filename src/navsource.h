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
    // Mark here: a waypoint at the current position. name receives "Mark n" on success.
    enum MarkResult { MARK_OK, MARK_NO_FIX, MARK_FULL };
    virtual MarkResult markHere(char *name, size_t cap) = 0;
    // Track log
    virtual uint32_t trackCount() const = 0;
    virtual uint32_t trackCapacity() const = 0;
    virtual bool trackEnabled() const = 0;
    virtual void setTrackEnabled(bool on) = 0;
    virtual bool clearTrack() = 0;
};
