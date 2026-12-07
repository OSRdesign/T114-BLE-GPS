#pragma once
#include <Arduino.h>
#include "gnss.h"
#include "links.h"
#include "navsource.h"
#include "navlink.h"
#include "lnsnav.h"
#include "navnmea.h"
#include "nmeain.h"
#include "tracklog.h"
#include "trackflash.h"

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
    bool nextPoint() override;
    bool previousPoint() override;
    bool reverseRoute() override;
    MarkResult markHere(char *name, size_t cap) override;
    uint32_t trackCount() const override { return _trkOk ? _trk.count() : 0; }
    uint32_t trackCapacity() const override { return _trkOk ? _trk.capacity() : 0; }
    bool trackEnabled() const override;
    void setTrackEnabled(bool on) override;
    bool clearTrack() override;
    uint16_t pickList(PickEntry *out, uint16_t cap, bool haveFix, double lat, double lon) override;
    bool lastMark(PickEntry &e) override;
    bool gotoWaypoint(uint32_t id) override;
    bool deleteWaypoint(uint32_t id) override;
    bool takeNotice(char *text, size_t cap, bool &good) override;

    bool arrivedRecently(uint32_t ms) const; // for the LED
    size_t waypointCount() const { return _store.count(); }

    // used by the emit callback
    void emit(uint8_t channel, const uint8_t *frame, size_t len);
    uint32_t freeBytes() const;
    bool persist() { return saveNow(); }

private:
    void load();
    bool saveNow();   // streams the whole state into the other flash slot, then re-points the route index into it
    void pumpChannel(uint8_t ch, Links &links, uint32_t now);
    void pumpGuidance(Gnss &gnss, Links &links, uint32_t now); // NMEA RMB/XTE/WPL, LNS Navigation, LN Control Point
    friend struct LnsHostImpl;
    friend struct TrackAccessImpl;
    NrfTrackFlash _trkFlash;
    navlink::TrackLog _trk;
    navlink::TrackRecorder _rec;
    bool _trkOk = false;
    uint32_t _fixMs = 0; // when the last valid fix was seen
    double _fixLat = 0, _fixLon = 0;
    int _fixAlt = 0;
    uint32_t _fixUnix = 0; // UTC of that fix, 0 = unknown
    uint32_t _guideMs = 0;

    navlink::WaypointStore _store;
    // routes live in flash and are read in place; see RouteStore
    nav::Engine _engine;
    navlink::Server *_server = nullptr;
    navlink::FrameParser _parser[navlink::Server::kChannels];
    Links *_links = nullptr;
    uint32_t _usbActiveUntil = 0;
    navlink::NmeaIn _nmea; // WPL / RTE sentences on USB
    char _notice[26] = "";
    bool _noticeGood = false, _noticePending = false;
    void setNotice(const char *text, bool good);
    void nmeaDone(navlink::NmeaIn::Kind k);
    bool _bleWasReady = false;
    uint32_t _lastFixMs = 0;
    uint32_t _dirtyMs = 0;
    bool _pending = false;
    nav::Event _last;
    uint32_t _lastMs = 0, _eventSerial = 0;
    uint32_t _arrivedMs = 0;
};

extern NavApp g_nav;
