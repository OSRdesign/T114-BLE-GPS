#pragma once
#include <Arduino.h>
#include <TinyGPSPlus.h>

// Reads the L76K on Serial1, finds the right RX/TX orientation by itself, checks
// every NMEA line and hands the valid ones to a callback (raw, unchanged).
class Gnss {
public:
    typedef void (*LineHandler)(const char *line, size_t len);

    void begin();
    void poll(LineHandler onLine);
    void powerOff();                 // GPS supply off, UART released
    void applyRate();                // update rate from the settings (and the UART speed it needs)
    void coldStart();                // forget almanac and position, search from scratch

    bool linkAlive() const;          // a valid sentence in the last 3 s
    bool everSeen() const { return _everValid; }
    bool fix() const;                // position valid and fresh
    uint8_t fixMode() const { return _fixMode; }  // 1 none, 2 = 2D, 3 = 3D (from GSA)
    uint8_t satsInView() const { return _gp + _gl + _gb + _ga; }
    uint8_t satsGps() const { return _gp; }
    uint8_t satsGlonass() const { return _gl; }
    uint8_t satsBeidou() const { return _gb; }
    uint8_t satsGalileo() const { return _ga; }
    uint8_t rxPin() const { return _rx; }
    uint16_t sentencesPerSec() const { return _rate; }
    uint32_t badChecksums() const { return _bad; }
    uint32_t sentences() const { return _good; }

    TinyGPSPlus gps;

private:
    void openUart(bool swapped, uint32_t baud);
    void handleLine(const char *line, size_t len, LineHandler onLine);
    void parseSentenceInfo(const char *line, size_t len);
    void configureReceiver();

    char _buf[128];
    size_t _len = 0;
    bool _inLine = false;
    bool _swapped = false;
    uint32_t _baud = 9600;
    uint8_t _combo = 0; // search order: (A,9600) (B,9600) (A,115200) (B,115200)
    bool _uartOpen = false;
    bool _everValid = false;
    bool _configured = false;
    uint8_t _rx = 0, _tx = 0;
    uint32_t _stateMs = 0, _lastValidMs = 0, _rateMs = 0, _good = 0, _bad = 0, _rateBase = 0;
    uint16_t _rate = 0;
    uint8_t _fixMode = 1;
    uint8_t _gp = 0, _gl = 0, _gb = 0, _ga = 0;
    uint32_t _gpMs = 0, _glMs = 0, _gbMs = 0, _gaMs = 0;
};

uint8_t nmeaChecksum(const char *body, size_t n);
