// Host stand-in for the Arduino core, just enough to build ui.cpp, gnss.cpp, Adafruit_GFX and TinyGPSPlus.
#pragma once
#define _USE_MATH_DEFINES
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include <limits.h>
#include "Print.h"

#define PROGMEM
#define pgm_read_byte(a) (*(const uint8_t *)(a))
#define pgm_read_word(a) (*(const uint16_t *)(a))
#define pgm_read_dword(a) (*(const uint32_t *)(a))
#define pgm_read_pointer(a) (*(void *const *)(a))
typedef bool boolean;
typedef uint8_t byte;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define sq(x) ((x) * (x))
#define PI M_PI
#define TWO_PI (2.0 * M_PI)
#define radians(d) ((d) * 0.017453292519943295)
#define degrees(r) ((r) * 57.29577951308232)
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295
#endif
#define PIN_LED1 35
#define LED_STATE_ON 0
#define PIN_BUTTON1 42

class __FlashStringHelper;
class String {
public:
    const char *c_str() const { return ""; }
    unsigned length() const { return 0; }
};

uint32_t millis();
void delay(uint32_t ms);
void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t, uint8_t);
int digitalRead(uint8_t);
void analogWrite(uint8_t, int);
inline void NVIC_SystemReset() {}

struct FakeUart {
    void setPins(uint8_t, uint8_t) {}
    void begin(uint32_t) {}
    void end() {}
    int available();
    int read();
    void print(const char *) {}
};
extern FakeUart Serial1;
