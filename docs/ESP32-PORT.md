# ESP32 version: porting plan

Status: plan. Goal: the same handheld (position, speed, GNSS, time and sun, trip, Bluetooth with PIN pairing,
NMEA over USB and BLE, LNS) plus NavLink (`docs/NAVLINK.md`), on an ESP32 board, from the same source tree.

## 1. What carries over unchanged

Portable C++ with no Arduino dependency, or only `Print`-style output: `geo` (coordinates, UTM, MGRS, Maidenhead,
sun times, time zones), the NMEA parser use (TinyGPSPlus runs on both), the trip computer, and everything planned
for NavLink: framing, protocol, store logic, navigation engine. The UI draws on an `Adafruit_GFX` canvas, which also runs
on the ESP32 (Adafruit_GFX and the ST77xx driver are available there; a board with another panel needs only its
driver and size).

What is specific to the nRF52 and has to be rewritten per platform is small and well bounded:

| Area | T114 today | ESP32 equivalent |
|---|---|---|
| BLE stack | Adafruit Bluefruit on the SoftDevice | NimBLE-Arduino (lean, supports passkey pairing and bonding) |
| Pairing PIN | stack generates it, display callback | the firmware generates a random 6 digit PIN (`esp_random`) and returns it from the NimBLE passkey callback; same screen overlay |
| Attribute security | NavLink attributes need an authenticated link | NimBLE characteristic flags for authenticated read / write |
| Flash storage | InternalFS (LittleFS, 28 KB) | LittleFS partition (megabytes) |
| Power off | System OFF, RST wakes | deep sleep, **button wake is possible** (cleaner than the T114, where the button is the bootloader's) |
| Backlight, LED, battery | analogWrite PWM, GPIO, ADC with divider | LEDC PWM, GPIO, ADC (calibrated) or a PMU chip (see boards) |
| GNSS setup | L76K CASIC `PCAS` commands | depends on the module: u-blox `UBX-CFG`, or the vendor commands of the module on the board |
| Flashing | UF2 bootloader, double-tap RST | `esptool` over USB (native USB on S3 and C3), optional UF2 |
| Classic Bluetooth | none | SPP possible on the **original** ESP32 only |

NimBLE-Arduino changed some API names between 1.4 and 2.x: check the version when writing that file.

## 2. Board candidates

The protocol does not care; the board decides the display, the GNSS chip and the power code. Specifications
change between hardware revisions: **check the current datasheet and schematic before ordering**.

| Board family | Why it fits | Watch out |
|---|---|---|
| LilyGO T-Beam (ESP32 and ESP32-S3 "Supreme") | GNSS, 18650 holder, LoRa, PMU | u-blox GNSS config differs from the L76K; a PMU chip controls the rails; few boards have a colour display |
| LilyGO T-Deck / T-Deck Plus (ESP32-S3) | colour 2.8" ST7789 320x240, keyboard, trackball; the Plus adds GNSS and a battery | the UI has to be laid out for 320x240; input is a keyboard and trackball, not one button |
| Heltec Wireless Tracker (ESP32-S3) | same maker and a similar form to the T114, TFT, GNSS, LoRa, battery | small panel; check the GNSS chip |
| Any ESP32-S3 dev board with a TFT, a GNSS module and a button | cheapest, fully known pinout | wiring and a case are on you |

Recommendation: **ESP32-S3** (native USB, BLE 5, enough RAM, lower BLE footprint than the original ESP32 running
Classic and BLE together). Pick the board once the user decides which display and input they want; see section 6.

## 3. Source layout

Move toward one tree, several environments:

```
lib/geo/            geo.cpp / geo.h                    (today in src/)
lib/navcore/        navigation engine, store logic
lib/navlink/        framing, protocol, record codecs
src/ui/             pages, banners, settings           (canvas based)
src/app/            main loop, trip, settings model
src/platform/nrf52/ links_ble.cpp (Bluefruit), storage_lfs.cpp, power.cpp, gnss_casic.cpp
src/platform/esp32/ links_ble.cpp (NimBLE),    storage_lfs.cpp, power.cpp, gnss_<module>.cpp
boards/ variants/   per board pin maps and board JSON
tools/              render, tests, navlink (unchanged, built on the PC)
platformio.ini      [env:t114]  [env:esp32s3_<board>]
```

The seams are five small interfaces, each implemented once per platform:

1. **Transport**: `begin()`, advertise both existing services plus NavLink, `send(bytes)`, `onReceive(bytes)`, pairing state
   (`pairingActive()`, `pin()`, `result()`), `forgetBonds()`. This is today's `Links` class split in two.
2. **Storage**: `readAll(path)`, `writeAtomic(path, bytes)`, `remove`, `freeBytes()`.
3. **Gnss**: `begin()`, `poll()`, `applyRate(hz)`, `coldStart()`, `powerOff()` (the part of `gnss.cpp` that talks to the module).
4. **Power / board**: backlight level, LED, battery voltage, deep sleep and wake.
5. **Input**: short and long press events (and later more keys), so the T-Deck keyboard can map to the same actions.

The host renderer (`tools/render`) keeps working because it already replaces the platform with stubs; it gains the new pages for free,
and a second set of stubs for a different panel size is the natural way to check a new layout before flashing.

## 4. Stages

| Stage | Result | Size |
|---|---|---|
| A. Refactor on the T114 | move code into `lib/` and `src/platform/nrf52`, no behaviour change, every test and render still identical | medium |
| B. NavLink on the T114 | version 0.4 to 0.7 of the roadmap in `NAVLINK.md`, so the protocol is proven on hardware that already works | large |
| C. ESP32 skeleton | `[env:esp32s3_*]` builds, display shows the pages from a fake GNSS (reusing the render stubs' data), buttons work | medium |
| D. Real GNSS and BLE | GNSS module config, NimBLE services, PIN pairing, NMEA and LNS identical to the T114 | medium |
| E. NavLink on ESP32 | the same library, a LittleFS store with the larger limits, longer routes, optional Classic SPP | small, because B already did the work |
| F. Extras only the ESP32 enables | deep sleep with button wake, bigger stores, WiFi GPX upload (maybe), a magnetometer for a compass heading | open |

Doing B before C is deliberate: the protocol and engine get debugged on a board that is known to work, and the port then only has to
move the platform layer.

## 5. Risks

- GNSS configuration differs per module; some do not accept the rate or constellation changes the L76K does. The settings must hide what a board cannot do (`features` style capability flags inside the app).
- Display resolution and input vary a lot between candidates; the UI needs a layout scale (it already has portrait and landscape layouts) and an input abstraction.
- Power: a PMU chip, a different battery divider and different sleep currents mean battery percentage and "power off" need per-board calibration and a real current measurement.
- Two BLE stacks to keep consistent (SoftDevice and NimBLE): the host-side conformance tests (frame vectors, a device simulator) are what keeps them aligned.
- Original ESP32 with BLE and Classic running together uses a lot of RAM; prefer S3, or BLE only.

## 6. Questions for the owner

1. Which board will it be (or which display and input do you want: one button like the T114, several keys, a keyboard)?
2. Is the ESP32 version meant to replace the T114 for the cyberdeck, or to sit next to it (then keeping a single code tree matters more)?
3. Is a built-in battery and a case part of it, or a bare board?
4. Anything the ESP32 should do that the T114 cannot (WiFi upload, bigger map-like views, SD card logging)?
