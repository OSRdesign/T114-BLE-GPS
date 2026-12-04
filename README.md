# T114 BLE GPS: handheld + NMEA / LNS beacon

Firmware for the Heltec Mesh Node T114 (nRF52840, L76K GPS, ST7789 135x240 TFT).

- **Handheld:** position (six coordinate formats), speed/heading compass, GNSS status, time and sun, trip computer, links/system, BLE mode, settings.
- **Beacon:** every valid NMEA sentence from the GPS (RMC, GGA, GSA, GSV, VTG; checksum verified) is
  sent unchanged over **USB serial** and **BLE Nordic UART** (device name `T114-GPS`).
- Output only: anything a host sends is discarded. No reset on DTR, no baud-rate dependence (USB CDC).

## Screens
Rendered from the real UI code (`tools/render`, no mock-up), with invented GPS data.

![Main pages, landscape](docs/renders/pages-landscape.png)
![Main pages, portrait](docs/renders/pages-portrait.png)

Coordinate formats, night mode and the flashing alert banners:

![Coordinate formats](docs/renders/coordinates.png)
![Night mode and alerts](docs/renders/alerts.png)

Settings carousel (hold to edit, press to change, hold to save):

![Settings, landscape](docs/renders/settings-landscape.png)
![Settings, portrait](docs/renders/settings-portrait.png)

Regenerate with `python tools/render/build.py` (needs `zig`, Pillow, and one `pio run` first).
Unit tests for the coordinate, time and sun code: `python tools/test/run_tests.py`.

## Button (the only user button)
Main carousel (8 pages: position, speed, GNSS, time and sun, trip, links, BLE mode, settings):

| Action | Result |
|---|---|
| short press | next page (wakes the screen) |
| hold, speed page | cycle km/h, mph, kn (also changes altitude, trip and speed alarm units) |
| hold, trip page | reset the trip |
| hold, BLE mode page | switch BLE mode (NMEA / LNS), reboots, remembered |
| hold, settings page | open the settings carousel |
| hold, other pages | screen off |

Settings carousel (one screen per setting): **short** = next screen, **hold** = edit it.
While editing: **short** = change the value (applied live), **hold** = save and go back.
The last screen, Back, leaves the settings on hold.

| Setting | Values |
|---|---|
| Orientation | 0, 90, 180, 270 degrees (portrait and landscape layouts) |
| Brightness | 25, 50, 75, 100 % (PWM on the backlight) |
| Night mode | red palette, keeps night vision |
| Screen off | 10 s, 30 s, 60 s, never (default 30 s; streaming continues with the screen off) |
| Fix LED | on / off (green LED blinks every 2 s while there is a fix) |
| Coordinates | DD, DDM, DMS, UTM, MGRS, Maidenhead (position page) |
| Time zone | UTC-12 to UTC+14 including the half and quarter hour zones; set by hand, no daylight saving switch |
| Speed alarm | off, 30, 50, 70, 90, 110, 130 km/h: a flashing banner while over the limit |
| GPS rate | 1, 5, 10 Hz (applied on save). Above 1 Hz the receiver is moved to 115200 baud and only GGA and RMC are sent every fix, GSA, GSV and VTG once a second. |
| GPS reset | cold start: forget almanac and position (short toggles NO / YES, hold confirms) |
| Low battery | warning banner at 15 %; "auto off" also powers the board off after a minute at about 2 % (not while USB powers it) |
| Power off | short toggles NO / YES, hold confirms. Everything is switched off (GPS, screen, BLE), the board goes into nRF52 System OFF (under 1 uA). Press **RST once** to boot it again (a double press enters the bootloader). The user button cannot wake it: it is also the bootloader's DFU button, so waking from it would enter OTA mode. |

The time page shows local time (UTC plus the time zone), the date, sunrise, sunset and the length of the day for the
current or last known position (NOAA-style equations, good to a few minutes).

Settings are stored in flash when an edit is saved.

## Build and flash
```
pio run                         # builds .pio/build/t114/firmware.uf2
```
Double-tap RST on the T114, then `powershell -File tools\flash.ps1` (or drag `firmware.uf2` onto the drive).

## Using the USB output
The board shows up as a USB serial port (`COMx` on Windows, `/dev/ttyACM*` on Linux; add your user to
`dialout`). Any NMEA 0183 program can read it; the baud rate is ignored.

## Notes
- GPS UART RX/TX orientation is auto detected at boot (pins P1.05 / P1.07), L76K at 9600 baud.
- The L76K is configured once with CASIC `PCAS` commands: GPS+GLONASS+BeiDou, 1 Hz, GGA/GSA/GSV/RMC/VTG.
- Pin map taken from the Meshtastic T114 variant. LoRa is not used yet.

## BLE modes
Switched on the last page (hold the button). Only the selected service is advertised and fed; the
connection is dropped on a switch and the mode is stored in flash. USB always carries NMEA.

**NMEA:** Nordic UART service `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`, notify on TX `6E400003-...`.

**LNS:** Location and Navigation Service `0x1819`, 1 Hz notifications, no pairing needed.
All integers little endian.

| Characteristic | UUID | Access | Content |
|---|---|---|---|
| LN Feature | 0x2A6A | read | uint32 bits 0,2,3,4,6,10,11,15,20 |
| Location and Speed | 0x2A67 | notify | flags uint16, then the fields whose flag is set, in this order: |
| | | | speed uint16 (0.01 m/s, bit0), location lat/lon sint32 (1e-7 deg, bit2), elevation sint24 (0.01 m, bit3), heading uint16 (0.01 deg, bit4, only above 3 km/h), UTC date time 7 bytes (year u16, month, day, h, m, s, bit6) |
| | | | flags bits 7-8: position status 0 none, 1 ok, 3 last known; bit 9: 3D fix |
| Position Quality | 0x2A69 | read, notify | flags uint16, satellites in solution u8 (bit0), in view u8 (bit1), HDOP u8 in 0.2 steps (bit5, when known); bits 7-8 position status |

No fix: Location and Speed still goes out (status 0, or 3 with the last known position) so a client
can show "searching". Also exposed: Battery Service (0x180F) and Device Information (0x180A).
Not in LNS: per-satellite data, VDOP, fix mode details. Use NMEA mode (or USB) for the sky plot.

**Addresses:** each BLE mode has its own address (LNS = NMEA address with the lowest bit flipped), so
clients that cache the GATT table per address (Windows, BlueZ, phones) see two separate devices and
never mix up the services. Both advertise as `T114-GPS`; tell them apart by the advertised service
(0x1819 = LNS, Nordic UART = NMEA).

## License
MIT, see `LICENSE`. Exception: `boards/heltec_t114.json` is adapted from the Meshtastic firmware
repository (GPL-3.0) and `variants/heltec_t114/` follows its T114 pin map (the file headers keep the
original Arduino / Adafruit LGPL notices). Check those terms before reusing those files elsewhere.
Not affiliated with Heltec or Meshtastic.
