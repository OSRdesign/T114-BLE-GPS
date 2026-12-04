#pragma once
#include <Arduino.h>
#include "gnss.h"
#include "battery.h"
#include "links.h"
#include "trip.h"

class Ui {
public:
    void begin();
    void splash(const char *line2);
    void update(Gnss &gnss, Battery &bat, Links &links, Trip &trip);
    bool screenOn() const { return _bl; }
private:
    enum Mode : uint8_t { MODE_MAIN, MODE_SETTINGS, MODE_EDIT };

    void setBacklight(bool on);
    void applyRotation();
    void handleButton(Gnss &gnss, Battery &bat, Links &links, Trip &trip);
    void onShort();
    void onLong(Gnss &gnss, Battery &bat, Links &links, Trip &trip);
    void editNext();
    void powerOff(Gnss &gnss, Links &links);
    void draw(Gnss &gnss, Battery &bat, Links &links, Trip &trip);
    void statusBar(Gnss &gnss, Battery &bat, Links &links);
    void pagePosition(Gnss &gnss);
    void pageSpeed(Gnss &gnss);
    void pageGnss(Gnss &gnss);
    void pageTime(Gnss &gnss);
    void banner(Gnss &gnss, Battery &bat);
    void pageTrip(Trip &trip);
    void pageLinks(Gnss &gnss, Battery &bat, Links &links);
    void pageBle(Links &links);
    void pairingOverlay(Links &links);
    void pageSettingsEntry();
    void screenSettings();

    uint8_t _page = 0;
    uint8_t _unit = 0; // 0 km/h, 1 mph, 2 kn
    uint8_t _mode = MODE_MAIN;
    uint8_t _sel = 0;  // settings carousel screen
    bool _confirm = false;
    uint32_t _lowSince = 0;
    bool _bl = true;
    uint32_t _lastActivity = 0, _lastFrame = 0, _pressMs = 0;
    bool _down = false, _longDone = false;
};
