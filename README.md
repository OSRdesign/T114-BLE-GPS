# T114 BLE GPS: handheld + NMEA / LNS beacon

GPS handheld firmware for the Heltec Mesh Node T114 (nRF52840, L76K GPS, ST7789 135x240 TFT). It works on its own
with one button, or with chart software and apps over USB and Bluetooth LE.

- **Handheld:** position (six coordinate formats), speed/heading compass, GNSS status, time and sun, trip computer.
- **Navigation:** waypoints and routes with arrow, distance, bearing and ETA; mark your position and go back to it.
- **Track log:** records while you move, exported as GPX.
- **Beacon:** every valid NMEA sentence from the GPS (RMC, GGA, GSA, GSV, VTG; checksum verified) is
  sent unchanged over **USB serial** and **BLE Nordic UART** (device name `T114-GPS`). Bluetooth clients can also use
  the standard **Location and Navigation Service**.
- **Chart software:** send waypoints and routes to the device as NMEA `WPL` / `RTE` over USB ("Send to GPS" in
  OpenCPN), or use the [NavLink protocol](docs/NAVLINK.md) over USB or Bluetooth.

## Install
No build tools needed:

1. Download the `.uf2` file from the [latest release](https://github.com/OSRdesign/T114-BLE-GPS/releases/latest).
2. Connect the T114 by USB and double-tap **RST**: a drive named `HT-n5262` appears.
3. Copy the `.uf2` file onto that drive. The board restarts with the new firmware.

This replaces the firmware already on the board. When updating from an earlier version of this firmware, settings,
waypoints, routes, the track log and Bluetooth pairing are kept. To build it yourself, see [Build and flash](#build-and-flash).

## Screens
Rendered from the real UI code (`tools/render`, no mock-up), with invented GPS data.

![Main pages, landscape](docs/renders/pages-landscape.png)
![Main pages, portrait](docs/renders/pages-portrait.png)

Coordinate formats, night mode and the flashing alert banners:

![Coordinate formats](docs/renders/coordinates.png)
![Night mode and alerts](docs/renders/alerts.png)

Pairing prompt (PIN shown while a client pairs), then the result:

![Pairing](docs/renders/pairing.png)

Settings carousel (hold to edit, press to change, hold to save):

![Settings, landscape](docs/renders/settings-landscape.png)
![Settings, portrait](docs/renders/settings-portrait.png)

Regenerate with `python tools/render/build.py` (needs `zig`, Pillow, and one `pio run` first).
Unit tests for the coordinate, time and sun code: `python tools/test/run_tests.py`.
Navigation engine, NavLink protocol, flash store and CLI (host build of the real firmware code plus a simulator): `python tools/test/run_nav_tests.py`; codec only: `python tools/test/navlink_test.py`. Release notes: `CHANGELOG.md`.

## Button (the only user button)
Main carousel (9 pages: position, navigate, speed, GNSS, time and sun, trip, links, Bluetooth, settings):

| Action | Result |
|---|---|
| short press | next page (wakes the screen) |
| hold, speed page | cycle km/h, mph, kn (also changes altitude, trip and speed alarm units) |
| hold, trip page | reset the trip |
| hold, settings page | open the settings carousel |
| hold, position page | menu: mark here, go to last mark (once one exists), go to waypoint (once there are any), track log on / off, screen off, back |
| hold, navigate page with a target | navigation menu: pause / resume, stop, back |
| hold, navigate page without a target | waypoint picker: press = next, hold = options for that waypoint (go there, delete, back) |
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
| BLE PIN | on (default): a client must pair with the PIN shown on the screen before it gets data; off: open, no pairing |
| Track log | on (default) / off: record the track while moving (see below) |
| Clear track | erase the logged track (short toggles NO / YES, hold confirms) |
| Forget paired | forget every paired device (short toggles NO / YES, hold confirms) |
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

## Bluetooth
Both services are always on and advertised together, so one connection can use either (or both):

- **Nordic UART** `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`: full NMEA text on notify TX `6E400003-...`.
- **Location and Navigation Service** `0x1819`: 1 Hz notifications, described below.

One client at a time. USB always carries NMEA.

**Pairing (BLE PIN setting, on by default).** When a client connects, the board asks it to pair. The
BLE stack generates a random six digit PIN for each pairing; the T114 wakes its screen and shows it,
and you type it on the phone or PC. After that the device is bonded (keys stored in flash) and
reconnects without a PIN. A client that has not paired gets no NMEA and no location notifications,
and is disconnected after a minute. A wrong PIN is refused and the link dropped. "Forget paired" in
the settings erases all bonds (also remove the board in the phone or PC Bluetooth settings).
With BLE PIN off nothing is asked and any client can connect.
Limit: the services stay readable by an unpaired client (the Adafruit UART service cannot require
encryption), they just never send position data before pairing.

**LNS details** (1 Hz notifications):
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
Not in LNS: per-satellite data, VDOP, fix mode details. Use the Nordic UART service (or USB) for the sky plot.

**Address:** the board uses its own base address with bit 1 flipped. Older versions (0.1.x) used other
addresses, one per mode; clients cache the GATT table per address, so a device that was paired or
cached with an older version simply shows up as a new one.

## Navigation (NavLink, since 0.4; routes since 0.5; LNS and NMEA guidance since 0.6)
A host (Deck Atlas, a phone app, or the CLI) sends waypoints and a "go to" over USB or Bluetooth; the NAVIGATE page
shows an arrow (direction of travel up while moving, north up when standing), distance, bearing and ETA, with
distance alerts and an arrival banner. Since 0.5 it also follows **routes** (GPX `rte`, or a `trk` simplified to fit): the
NAV page shows the point being walked to, the distance left, a cross-track bar and an off-route warning, and the hold menu
gets next point, previous point and reverse. Up to 128 waypoints and 16 routes of 1000 points are kept in a dedicated
flash region that survives firmware updates.

Since 0.6, while a target is active (and not paused) the device also emits NMEA `WPL`, `RMB` and `XTE` once a second on USB
and Nordic UART, and on a paired Bluetooth link the standard LNS **Navigation** characteristic (bearing, remaining distance,
ETA) plus a subset of the **LN Control Point** (start, stop, pause, continue, skip, nearest, list and select routes), so
OpenCPN-class software and LNS clients can show and steer it without knowing NavLink. See `docs/NAVLINK.md` section 7.

Since 0.10 the USB port also **accepts** NMEA `WPL` (a waypoint) and `RTE` (a route of waypoints it already knows, matched by
name) from chart software, with a short notice on the screen; see `docs/NAVLINK.md` section 6.5. Quick test from a terminal:
`$GPWPL,4851.5040,N,00217.6700,E,Test*71` (a checksum is required).

**Mark here and the track log (since 0.7).** Hold the button on the POSITION page: *MARK HERE* stores a waypoint named
`Mark 1`, `Mark 2`, ... at the current fix (the host sees it in the waypoint list and can go to it), and *TRACK* switches
the log. While moving with a fix the device records a point about every 10 m (sooner in turns) into a 128 KB flash ring
that keeps the last 8160 points, survives firmware updates and a power cut, and is exported with `trk-get` as GPX with
time and altitude. The TRIP page shows how many points are logged. Details: `docs/NAVLINK.md` section 6.3.1.

**Waypoint time, symbols and marks that keep their number (since 0.11, NavLink v1.1).** A mark now stores the UTC time of the
fix it was made from, and is saved to flash at once: the screen says *MARKED Mark n* only after the save worked (*SAVE FAILED*
otherwise, nothing is kept). Mark numbers are never handed out twice, even after deleting marks or a power cut. Hosts that know
NavLink v1.1 can send and read waypoint times and one of 16 registered symbols (camp, water, summit, ...; the device keeps them,
it draws no symbol), and ask for a store digest to check that their copy matches. Older hosts see no difference. The CLI can
export every waypoint and route to a JSON backup and put them back (the flash store is not part of a firmware file). Details:
`docs/NAVLINK.md` sections 5.4, 5.4a and 6.3.

**Going to a waypoint from the device (since 0.8).** No host needed: *LAST MARK* in the POSITION menu starts navigation to
the newest mark (the menu shows its name and distance), and *GO TO...* or a hold on the NAVIGATE page (when there is no
target) opens a picker over every waypoint: marks first, newest first, then the rest nearest first (by name without a fix).
Each entry shows the distance and direction from where you are. Press = next entry, hold = its options: *GO THERE*, *DELETE*
(asks NO / YES, the deletion is saved at once and a connected host is told) or *BACK*; the last entry of the list is Back.
Deleting a waypoint does not stop a navigation to it that is already running.

![Go to from the device](docs/renders/goto-landscape.png)

![Mark here and track log](docs/renders/mark-landscape.png)

![Route following, landscape](docs/renders/route-landscape.png)

![Navigation, landscape](docs/renders/navigation-landscape.png)

```
python tools/navlink/navlink_cli.py --usb COM13 put-gpx tools/navlink/examples/paris.gpx
python tools/navlink/navlink_cli.py --usb COM13 goto-id <id>      # or: goto 48.8584 2.2945 "Tour Eiffel"
python tools/navlink/navlink_cli.py --usb COM13 put-gpx hike.gpx --tracks   # routes and simplified tracks
python tools/navlink/navlink_cli.py --usb COM13 routes   # then: follow <id> [--reverse] [--start nearest], next, prev, reverse
python tools/navlink/navlink_cli.py --ble state                   # pair the board in the OS first
python tools/navlink/navlink_cli.py --usb COM13 trk-get walk.gpx --waypoints   # the track log (and marks) as GPX
python tools/navlink/navlink_cli.py --usb COM13 export backup.json   # every waypoint and route (0.11: import, sync-check)
```

Over Bluetooth NavLink always needs the paired (PIN) link. Design and protocol:

- [`docs/NAVLINK.md`](docs/NAVLINK.md): study of the options (LNS Navigation, NMEA WPL/RTE, GPX), the NavLink
  protocol (BLE service and USB, frames, records, route upload), the navigation engine, storage limits, GPX
  handling on the host, Deck Atlas and phone notes, tests and roadmap.
- [`docs/ESP32-PORT.md`](docs/ESP32-PORT.md): plan for an ESP32 version from the same source tree.
- `tools/navlink/navlink.py`: reference host codec; `python tools/test/navlink_test.py` checks it.

## License
MIT, see `LICENSE`. Exception: `boards/heltec_t114.json` is adapted from the Meshtastic firmware
repository (GPL-3.0) and `variants/heltec_t114/` follows its T114 pin map (the file headers keep the
original Arduino / Adafruit LGPL notices). Check those terms before reusing those files elsewhere.
Not affiliated with Heltec or Meshtastic.
