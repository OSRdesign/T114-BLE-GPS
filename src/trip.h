#pragma once
#include <Arduino.h>
#include <TinyGPSPlus.h>
#include "config.h"

class Trip {
public:
    void reset() { *this = Trip(); }

    void update(TinyGPSPlus &g, bool fix)
    {
        uint32_t now = millis();
        if (_last && now - _last < 3000) _elapsedMs += now - _last;
        _last = now;
        if (!fix || !g.hdop.isValid() || g.hdop.hdop() > TRIP_MAX_HDOP) { _haveLast = false; return; }
        double lat = g.location.lat(), lon = g.location.lng();
        float kmh = (float)g.speed.kmph();
        if (kmh > _maxKmh && kmh < 400) _maxKmh = kmh;
        if (kmh >= TRIP_MIN_SPEED_KMH) {
            if (_haveLast) {
                double d = TinyGPSPlus::distanceBetween(_lat, _lon, lat, lon);
                if (d < 500) _meters += d;
            }
            if (_lastMove) _movingMs += now - _lastMove;
            _lastMove = now;
            _lat = lat; _lon = lon; _haveLast = true;
        } else {
            _lastMove = 0;
            _lat = lat; _lon = lon; _haveLast = true;
        }
    }

    double meters() const { return _meters; }
    float maxKmh() const { return _maxKmh; }
    uint32_t movingSec() const { return _movingMs / 1000; }
    uint32_t elapsedSec() const { return _elapsedMs / 1000; }
    float avgKmh() const { return _movingMs > 5000 ? (float)(_meters / (_movingMs / 1000.0) * 3.6) : 0; }

private:
    double _meters = 0, _lat = 0, _lon = 0;
    float _maxKmh = 0;
    uint32_t _movingMs = 0, _elapsedMs = 0, _last = 0, _lastMove = 0;
    bool _haveLast = false;
};
