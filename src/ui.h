#pragma once
#include <Arduino.h>
#include "gnss.h"
#include "battery.h"
#include "links.h"
#include "trip.h"
#include "navsource.h"

class Ui {
public:
    void begin();
    void splash(const char *line2);
    void update(Gnss &gnss, Battery &bat, Links &links, Trip &trip, NavSource &nav);
    bool screenOn() const { return _bl; }
private:
    enum Mode : uint8_t { MODE_MAIN, MODE_SETTINGS, MODE_EDIT, MODE_NAV, MODE_POS, MODE_PICK, MODE_PICK_ACT, MODE_PICK_DEL };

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
    void pageNav();
    uint8_t navMenuCount() const;
    uint8_t navMenuId(uint8_t i) const;
    void screenNavMenu();
    void screenPosMenu(Gnss &gnss);
    void screenPick(Gnss &gnss);
    void openPicker(Gnss &gnss);
    void refillPicker(Gnss &gnss); // after a delete: same list without it, selection kept
    void screenPickAct();
    void screenPickDel();
    uint8_t posMenuCount() const;
    uint8_t posMenuId(uint8_t i) const;
    void showToast(const char *text, uint16_t color);
    void drawToast();
    void drawArrow(int cx, int cy, int r, float deg, uint16_t color, bool filled);
    void pairingOverlay(Links &links);
    void pageSettingsEntry();
    void screenSettings();

    uint8_t _page = 0;
    uint8_t _unit = 0; // 0 km/h, 1 mph, 2 kn
    uint8_t _mode = MODE_MAIN;
    uint8_t _sel = 0;  // settings carousel screen
    uint8_t _navSel = 0; // navigation menu entry
    uint8_t _posSel = 0; // position menu entry
    bool _hasMark = false;      // the position menu offers GO TO LAST MARK
    uint16_t _wpCount = 0;      // and GO TO WAYPOINT when there are some
    NavSource::PickEntry _lastMark;
    NavSource::PickEntry _pick[NavSource::kPickMax];
    uint16_t _pickN = 0, _pickSel = 0;
    uint8_t _actSel = 0; // action menu of a picked waypoint: go there, delete, back
    char _toast[28] = "";
    uint16_t _toastColor = 0;
    uint32_t _toastMs = 0;
    NavSource *_nav = nullptr;
    uint32_t _navSerial = 0;
    bool _confirm = false;
    uint32_t _lowSince = 0;
    bool _bl = true;
    uint32_t _lastActivity = 0, _lastFrame = 0, _pressMs = 0;
    bool _down = false, _longDone = false;
};
