#pragma once
#include <Arduino.h>

class Battery {
public:
    void begin();
    void update();                       // call often, samples every 5 s
    float volts() const { return _v; }
    uint8_t percent() const { return _pct; }
    bool usbPower() const;               // USB VBUS present
private:
    float read();
    float _v = 0;
    uint8_t _pct = 0;
    uint32_t _ms = 0;
};
