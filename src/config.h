#pragma once
#include <Arduino.h>

#ifndef FW_VERSION
#define FW_VERSION "0.11.0"
#endif

// ---- Names -----------------------------------------------------------------
#define BLE_NAME "T114-GPS"

// ---- Board pins (Heltec T114 v1) ---------------------------------------------
#define PIN_TFT_POWER   3         // LOW = TFT supply on
#define PIN_TFT_BL      15        // LOW = backlight on
#define PIN_TFT_CS      11
#define PIN_TFT_DC      12
#define PIN_TFT_RST     2
#define PIN_GPS_VEXT    21        // HIGH = GPS (and peripherals) powered
#define PIN_GPS_WAKE    (32 + 2)  // HIGH = GPS forced awake
#define PIN_GPS_A       (32 + 5)  // GPS UART line, orientation is auto detected
#define PIN_GPS_B       (32 + 7)  // GPS UART line
#define PIN_BAT_ADC     4         // battery divider (AIN2)
#define PIN_BAT_ADC_EN  6         // HIGH = divider connected
#define BAT_MULTIPLIER  4.916f    // divider ratio (from the Meshtastic variant)

// ---- GPS --------------------------------------------------------------------
#define GPS_BAUD        9600      // Quectel L76K default
#define GPS_CONFIGURE   1         // send PCAS commands once at start (see gnss.cpp)
#define GPS_SYSTEMS     7         // PCAS04: 1 GPS, 2 BDS, 3 GPS+BDS, 4 GLN, 5 GPS+GLN, 7 GPS+BDS+GLN

// ---- Display ----------------------------------------------------------------
#define TFT_ROTATION    1         // default orientation (0..3); changed in Settings afterwards
#define LONG_PRESS_MS   800
#define UI_FRAME_MS     250

// ---- Trip computer ----------------------------------------------------------
#define TRIP_MIN_SPEED_KMH 3.0f   // below this the trip is considered stopped
#define TRIP_MAX_HDOP      5.0f

// ---- BLE Location and Navigation Service -------------------------------------
#define LNS_HEADING_MIN_KMH 3.0   // heading is only sent above this speed (it is noise when standing)

// ---- BLE pairing ----------------------------------------------------------------
#define BLE_PAIR_REQUEST_DELAY_MS 1000   // ask the client to pair this long after it connects
#define BLE_PAIR_GRACE_MS         60000  // an unpaired client is disconnected after this
#define BLE_PAIR_TOAST_MS         8000   // "paired" / "failed" message on the screen
