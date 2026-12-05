// Heltec Mesh Node T114 - standalone GPS handheld and NMEA beacon.
//   GPS (L76K) -> USB serial NMEA + BLE Nordic UART NMEA + on-screen pages.
// Button: short = next page, hold = page action (unit / trip reset / screen off).
#include <Arduino.h>
#include "config.h"
#include "gnss.h"
#include "battery.h"
#include "links.h"
#include "trip.h"
#include "navapp.h"
#include "ui.h"
#include "settings.h"

static Gnss gnss;
static Battery battery;
static Links links;
static Trip trip;
static Ui ui;

static void onNmea(const char *line, size_t len)
{
    links.sendNmea(line, len);
}

void setup()
{
    pinMode(PIN_LED1, OUTPUT);
    digitalWrite(PIN_LED1, !LED_STATE_ON);
    settingsLoad();
    battery.begin();
    ui.begin();
    ui.splash("starting GPS and Bluetooth");
    ui.splash("1/3 USB + Bluetooth...");
    links.begin();
    g_nav.begin(links);
    ui.splash("2/3 GPS...");
    gnss.begin();
    ui.splash("3/3 running");
    delay(500);
}

void loop()
{
    gnss.poll(onNmea);
    links.service();
    links.updateLns(gnss);
    g_nav.update(gnss, links);
    battery.update();
    trip.update(gnss.gps, gnss.fix());
    ui.update(gnss, battery, links, trip, g_nav);

    static uint32_t batMs = 0;
    if (millis() - batMs > 30000) {
        batMs = millis();
        links.setBattery(battery.percent());
    }

    // LED: fast blink for 3 s after arriving at a target, else a short blink every 2 s while there is a fix.
    bool blink = g_nav.arrivedRecently(3000) ? (millis() % 200) < 100 : (g_settings.fixLed && gnss.fix() && (millis() % 2000) < 40);
    digitalWrite(PIN_LED1, blink ? LED_STATE_ON : !LED_STATE_ON);

    delay(5);
}
