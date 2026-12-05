#pragma once
#include <Arduino.h>
#include "gnss.h"
#include "links.h"
#include "navsource.h"
#include "navlink.h"

// Glue between the GNSS, the navigation engine, the NavLink protocol server and the two transports (USB, BLE),
// plus persistence of waypoints, settings and the active target in the internal flash.
class NavApp : public NavSource {
public:
    void begin(Links &links);
    void update(Gnss &gnss, Links &links);

    const nav::State &navState() const override { return _engine.state(); }
    bool recentEvent(nav::Event &e, uint32_t maxAgeMs) const override;
    uint32_t eventSerial() const override { return _eventSerial; }
    bool pauseNav() override;
    bool resumeNav() override;
    void stopNav() override;

    bool arrivedRecently(uint32_t ms) const; // for the LED
    size_t waypointCount() const { return _store.count(); }

    // used by the emit callback
    void emit(uint8_t channel, const uint8_t *frame, size_t len);
    uint32_t freeBytes() const;

private:
    void load();
    void save();
    void pumpChannel(uint8_t ch, Links &links, uint32_t now);

    navlink::WaypointStore _store;
    nav::Engine _engine;
    navlink::Server *_server = nullptr;
    navlink::FrameParser _parser[navlink::Server::kChannels];
    Links *_links = nullptr;
    uint32_t _usbActiveUntil = 0;
    bool _bleWasReady = false;
    uint32_t _lastFixMs = 0;
    uint32_t _dirtyMs = 0;
    bool _pending = false;
    nav::Event _last;
    uint32_t _lastMs = 0, _eventSerial = 0;
    uint32_t _arrivedMs = 0;
};

extern NavApp g_nav;
