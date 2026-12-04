#pragma once
#include <Arduino.h>
#include "gnss.h"

enum BleMode : uint8_t {
    BLE_NUS = 0, // Nordic UART service: raw NMEA lines
    BLE_LNS = 1  // standard Location and Navigation Service (0x1819), 1 Hz
};

// Outputs: USB CDC serial (NMEA, always) and BLE (NMEA over Nordic UART, or LNS).
class Links {
public:
    void begin();
    void service();                                   // drain host input
    void sendNmea(const char *line, size_t len);      // forward one valid NMEA line
    void updateLns(Gnss &gnss);                       // 1 Hz LNS notifications (LNS mode)
    void setBattery(uint8_t pct);
    void shutdown();                                  // stop advertising, drop the client

    BleMode bleMode() const { return _mode; }
    void toggleBleMode();                             // switch, remember, reboot

    bool usbOpen() const;
    bool bleConnected() const;
    bool bleStreaming() const;                        // client enabled notifications
    uint32_t usbBytes = 0, bleBytes = 0;

private:
    void startAdvertising();
    void beginLns();
    void loadMode();
    void saveMode();
    BleMode _mode = BLE_NUS;
    uint32_t _lnsMs = 0;
};
