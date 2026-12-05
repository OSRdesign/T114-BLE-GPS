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
};
