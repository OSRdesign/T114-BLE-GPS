# Changelog

Firmware releases since NavLink arrived (0.4). Details: `README.md`, `docs/NAVLINK.md` (section 5.7 lists which firmware has which
NavLink message). Older releases (0.1.1, 0.2.0) are in the git history.

## 0.11.0

- NavLink v1.1, only by addition (`ver` stays 1, HELLO `features` 0x35F on a T114): `WP_PUT2` / `WP_LIST2` carry a waypoint time
  (feature bit 8), `STORE_DIGEST` tells a host whether its copy is identical (feature bit 9); waypoint symbols 0 to 15 registered
  (stored and sent, not drawn).
- Mark here: the time of the GPS fix is stored; ids are never handed out twice (persistent mark sequence); the mark is saved at once
  and shown only after the save worked, "SAVE FAILED" otherwise.
- Flash image: optional sections after the routes (times, mark sequence); image version unchanged, so 0.10 still loads it.
- CLI: `export`, `import`, `sync-check`; `put-gpx` maps GPX `sym` and sends `time`.
- Faster table CRC-32 (same results). Host tests: real `FlashStore` power cut sweep, 0.10 and 0.11 images read by both parsers.

## 0.10.0

- NMEA `WPL` and `RTE` accepted on USB: waypoints (moved by name) and routes built from known waypoints, with a screen notice.

## 0.9.0

- Delete a waypoint from the picker (GO THERE / DELETE / BACK, confirmation, saved at once).

## 0.8.0

- Go to from the device: LAST MARK shortcut and a waypoint picker (marks first, then nearest first).

## 0.7.0

- Mark here (waypoints "Mark n" with bit 31 ids) and a track log in a 128 KB flash ring (last 8160 points), `TRK_*` messages, GPX export.

## 0.6.0

- LNS Navigation and LN Control Point subset on the paired link; NMEA `WPL`, `RMB`, `XTE` output while navigating.

## 0.5.0

- Routes: upload, list, follow, cross-track and off-route alerts, loop and reverse; dedicated two slot flash store (128 waypoints,
  16 routes of 1000 points); UTF-8 names on screen; route CLI.

## 0.4.0

- NavLink over USB and Bluetooth (paired link): waypoints, go to, NAV page, events, navigation engine, CLI with GPX import.
