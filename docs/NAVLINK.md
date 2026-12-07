# NavLink: sending waypoints and routes to the T114 (and its ESP32 sibling)

Status: **NavLink v1 is implemented and frozen as of firmware 0.10.0** (protocol version 1, section 5.7). Messages and features
arrived in 0.4 to 0.7 (version table in section 5.7); 0.8 to 0.10 added device side features only. **Firmware 0.11.0 adds NavLink
v1.1**, only by addition (`ver` stays 1, feature bits 8 and 9): waypoint time and a symbol table (`WP_PUT2`, `WP_LIST2`), mark ids
that are never handed out twice, and `STORE_DIGEST` (sections 5.3, 5.4, 5.4a, 6.2, 6.3). The reference codec
(`tools/navlink/navlink.py`) and its tests (`python tools/test/navlink_test.py`) exist; every request byte example below was
produced by that codec, and the response byte vectors (`docs/navlink-vectors.json`, section 5.6a) by the firmware's own code.
Sections 1 to 3 and 11 keep the design wording of the first version of this document. The v1.1 design notes are in
`docs/NAVLINK-v1.1-proposal.md`; where it and this document differ, this document describes what 0.11 does.

## 1. What we want

1. A host (Deck Atlas on the cyberdeck, or a phone app) that today only **reads** NMEA and LNS can also
   **send**: waypoints, routes (from GPX), "go to here", start / stop / skip.
2. The device then guides: bearing arrow, distance, cross-track error, ETA, and alerts
   (waypoint reached, off route, approaching).
3. The same protocol and the same navigation code run on the T114 (nRF52840) and on an ESP32 board.
4. Existing readers keep working untouched (USB NMEA, Nordic UART NMEA, LNS).

Non-goals for version 1: maps on the device, turn-by-turn voice, LoRa mesh sharing, editing
waypoints on the device (only "mark here" is planned), XML parsing on the device.

## 2. Study: what exists, what is missing

| Candidate | Direction | Verdict |
|---|---|---|
| **LNS Navigation** characteristic 0x2A68 | device to host | Standard way to say "bearing / distance / ETA to the next waypoint". Any LNS client gets it. Use it as an *output*. |
| **LNS LN Control Point** 0x2A6B | host to device | Defines Navigation Control (start, stop, pause, continue, skip waypoint, nearest waypoint), Request Number of Routes, Request Name of Route, Select Route. It can *select* a route that already lives on the device but has **no way to upload** points or waypoints. Useful as a thin standard control surface, not enough alone. |
| **NMEA 0183 WPL / RTE** (host to device), **RMB / XTE / BWC** (device to host) | both | Waypoint and route exchange as plain sentences (what OpenCPN-class software speaks). Names are short, sentences are limited to 82 characters, no acknowledgements, no storage management. Worth a compatibility layer later, wrong as the main protocol. |
| **GPX** | file | Right format for the user, wrong for a microcontroller (XML, hundreds of KB). The **host converts GPX to compact records**; the device never sees XML. |
| Custom GATT service + binary protocol | both | Needed for upload, list, delete, sync, and rich state. Chosen as the backbone ("NavLink"), with LNS Navigation as a compatible output on the side. |

Verify before implementing the LNS part: the exact flag bits of 0x2A68 and the opcode values of the LN Control
Point. They are written below from the Bluetooth LNS 1.0.1 specification as remembered; a search only
confirmed that Request Number of Routes is 0x04, Select Route 0x06 and Response Code 0x20 (Nordic SDK
names). NavLink itself does not depend on them.

Hardware facts that shape the design (measured on this project's firmware):

- T114 internal filesystem: **28 KB** (7 blocks of 4 KB at 0xED000), shared with settings and the
  Bluetooth bond keys. Realistic free space for route data: **8 to 12 KB**. About 590 KB of application flash is
  unused, so a larger private store is possible (section 6.3).
- RAM: 248 KB total, 17 KB used. The active route lives in RAM.
- BLE link as negotiated by Windows today: ATT MTU 247, data length 251, 2M PHY. A 5 KB route uploads in about a second.

## 3. Architecture

```
  GPX file / map app                         T114 or ESP32
  +---------------------+                +-----------------------------+
  | Deck Atlas / phone  |   NavLink      |  protocol layer (portable)  |
  |  GPX -> records     | <------------> |  store: waypoints, routes   |
  |  simplify, name     |  BLE or USB    |  nav engine (portable)      |
  +---------------------+                |  UI page + alerts           |
        ^   ^                            +-----------------------------+
        |   | NMEA text, LNS (read only, unchanged)
        +---+----------------------------------- GNSS, 1 Hz or more
```

Layers, bottom up:

1. **Transport** (platform code): BLE GATT custom service, USB CDC serial, optionally Classic SPP on a
   classic ESP32. All three carry the same byte stream.
2. **Framing and protocol** (portable): frames with CRC, request / response, chunked uploads.
3. **Store** (portable logic, platform file API): waypoints and routes, atomic commits.
4. **Navigation engine** (portable, pure functions plus a small state machine): given a fix and a target
   or route it produces bearing, distance, cross-track, leg progress, ETA, events.
5. **UI and outputs** (platform): NAV page, banners, LED; LNS Navigation notifications; optional NMEA
   RMB / XTE.

Layers 2 to 4 are plain C++ with no Arduino dependency, tested on the PC like `geo.cpp` already is.

## 4. Transports

### 4.1 BLE service

One extra 128-bit service next to Nordic UART (NMEA) and LNS, advertised with them.

| Item | UUID | Properties |
|---|---|---|
| NavLink service | `62d85b40-fb67-4348-9685-fee25e6a0001` | |
| RX (host to device) | `62d85b40-fb67-4348-9685-fee25e6a0002` | write, write without response |
| TX (device to host) | `62d85b40-fb67-4348-9685-fee25e6a0003` | notify |

A frame may be longer than one write or one notification (MTU 23 gives 20 bytes). The receiver treats
both characteristics as a **byte stream**, so fragmentation is invisible. Clients should request the
largest MTU their stack allows; the device never requests anything.

**Security.** NavLink changes what the device shows and guides to, so it is *not* protected by the
application level gate used for NMEA and LNS. The three attributes (and the TX CCCD) require an
**encrypted, authenticated (passkey) link**, enforced by the BLE stack. A client that has not paired
cannot read, write or subscribe. This holds **even with the "BLE PIN" setting off**: that setting only stops the
board from asking the host to pair on connect (NMEA and LNS then stream without a PIN), a host that wants NavLink
still has to pair first. USB is not affected. A custom service allows this; the library's stock UART service does not.

One client at a time on BLE (as today). A host that wants to share the board between programs should own
the connection and re-export it (section 8.3).

### 4.2 USB serial (CDC)

USB keeps streaming NMEA exactly as today. NavLink frames travel on the same port:

- The device **never interleaves** NMEA lines and frames byte-wise: each is written whole.
- A NMEA line starts with `$` (0x24) and ends with `\n`. A frame starts with `0xC0` and ends with `0x00`.
  The first byte tells which one follows (a frame body is COBS encoded, so it can contain `$` and `\n`
  bytes, which is why a frame has its own start byte).
- Device output of frames starts after the first valid frame **received**, and stops after 30 s without one.
  A plain NMEA reader (gpsd, a terminal) never sees binary data. Hosts send a `PING` every 10 s.
- Physical access is trusted: no pairing on USB.

`StreamParser` in the reference codec implements this and is tested against byte-by-byte delivery,
corrupted frames, runaway frames and 20 KB of random noise.

### 4.3 Classic SPP (ESP32 only)

The original ESP32 can expose the same stream as a Bluetooth Classic serial port (RFCOMM), which some
Linux and Android tools handle more easily than GATT. Not available on the nRF52840, ESP32-S3 or
ESP32-C3. Optional; the BLE service is the common denominator.

## 5. Wire protocol

All integers are little endian. Strings are a `u8` length followed by UTF-8 bytes (no terminator).
Coordinates are `int32` in degrees x 10^7, the unit of the BLE Location and Speed characteristic.
Altitude `int16` metres, `-32768` = unknown.

### 5.1 Frame

```
0xC0 | COBS( type:u8  seq:u8  payload...  crc16:u16 ) | 0x00
```

- COBS (consistent overhead byte stuffing) removes every `0x00` from the body, so `0x00` is an
  unambiguous end marker and a receiver can resynchronise after any corruption.
- CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final xor; check value of
  `123456789` is `0x29B1`) over `type`, `seq` and `payload`, stored low byte first.
- A frame with a bad CRC, bad COBS or too long is dropped silently (the sender retries on timeout).
- Max decoded body (type to CRC): negotiated in HELLO (`max_frame`, 240 on the T114: with the COBS byte and the
  start and end bytes that is 243, one MTU-247 notification of 244 bytes).

### 5.2 Requests, responses, events

- The host sends a request with a type from the table and a sequence number it chooses.
- The device answers with type `request | 0x80`, the same `seq`, and a payload that **starts with a
  status byte**, followed by a body when the status is 0.
- The device sends unsolicited frames (`NAV_STATE` 0x40, `EVENT` 0x41) with its own running `seq`.
- Timeout for a response: 2 s, then retry the same request. Requests are written to be **idempotent**
  (a repeated `WP_PUT` stores the same record, a repeated `RT_POINTS` chunk is acknowledged again).
- One request in flight at a time (simple, enough: section 2).

| Status | Name | Meaning |
|---|---|---|
| 0 | OK | |
| 1 | UNKNOWN_TYPE | type not supported (check HELLO features) |
| 2 | MALFORMED | length or field out of range |
| 3 | BAD_PARAM | value invalid (latitude outside +-90, empty name...) |
| 4 | NOT_FOUND | id unknown |
| 5 | EXISTS | not used by version 1 (puts overwrite) |
| 6 | FULL | storage or count limit reached |
| 7 | BUSY | an upload from another connection is in progress |
| 8 | NOT_PERMITTED | link not authenticated |
| 9 | BAD_STATE | for example `RT_POINTS` without `RT_BEGIN` |
| 10 | CRC_MISMATCH | route data CRC-32 does not match |
| 11 | INTERNAL | storage error |

### 5.3 Message types

| Type | Name | Request payload | Response body (after status) |
|---|---|---|---|
| 0x01 | HELLO | `ver:u8, client:str` | `ver:u8, max_frame:u16, features:u32, max_wp:u16, max_rt:u16, max_pts:u16, wp_count:u16, rt_count:u16, store_rev:u32, free_bytes:u32, device_id:u8[8], model:str, fw:str` |
| 0x02 | PING | any bytes | the same bytes |
| 0x03 | STREAM_SET | `mask:u8` | (none) |
| 0x10 | WP_PUT | `count:u8, waypoint[count]` | `stored:u8` |
| 0x11 | WP_DEL | `mode:u8, count:u8, id:u32[count]` (mode 0 listed, 1 all) | `deleted:u16` |
| 0x12 | WP_LIST | `start:u16, max:u8` | `total:u16, count:u8, waypoint[count]` |
| 0x13 | WP_PUT2 (v1.1, bit 8) | `count:u8, wp2[count]` | `stored:u8` |
| 0x14 | WP_LIST2 (v1.1, bit 8) | `start:u16, max:u8` | `total:u16, count:u8, wp2[count]` |
| 0x15 | STORE_DIGEST (v1.1, bit 9) | (none) for both, or `which:u8` (bit 0 waypoints, bit 1 routes) | `store_rev:u32, wp_count:u16, rt_count:u16, wp_digest:u32, rt_digest:u32` (section 5.4a) |
| 0x20 | RT_BEGIN | `id:u32, flags:u8, corridor:u16, npoints:u16, length_m:u32, name:str` | (none) |
| 0x21 | RT_POINTS | `start:u16, count:u8, point[count]` | `next_expected:u16` |
| 0x22 | RT_END | `crc32:u32` | `length_m:u32, store_rev:u32` |
| 0x23 | RT_ABORT | (none) | (none) |
| 0x24 | RT_DEL | `mode:u8, count:u8, id:u32[count]` | `deleted:u16` |
| 0x25 | RT_LIST | `start:u16, max:u8` | `total:u16, count:u8, entry[count]` |
| 0x26 | RT_GET | `id:u32, start:u16, max:u8` | `npoints:u16, start:u16, count:u8, point[count]` |
| 0x30 | NAV_GOTO | `0, id:u32` stored waypoint, or `1, lat:i32, lon:i32, name:str` temporary | (none) |
| 0x31 | NAV_ROUTE | `id:u32, reverse:u8, start_mode:u8, start_index:u16` | `leg:u16` |
| 0x32 | NAV_CTRL | `op:u8` (0 stop, 1 pause, 2 resume, 3 next, 4 previous, 5 restart, 6 reverse); 3 to 6 apply to routes only, `BAD_STATE` for a goto | (none) |
| 0x33 | NAV_STATE_GET | (none) | nav state record |
| 0x40 | NAV_STATE | device to host, nav state record | |
| 0x41 | EVENT | device to host, `code:u8, leg:u16, value:i32, name:str` | |
| 0x50 | CFG_SET | `count:u8, (key:u16, value:i32)[count]` | (none) |
| 0x51 | CFG_GET | `count:u8, key:u16[count]` (0 = all) | `count:u8, (key:u16, value:i32)[count]` |
| 0x60 | TRK_INFO | (none) | `count:u32, capacity:u32, flags:u8 (bit 0 logging on), first_time:u32, last_time:u32` (times are UTC seconds since 1970, 0 = unknown) |
| 0x61 | TRK_READ | `start:u32, max:u8` (0 = as many as fit) | `start:u32, n:u8, point[n]`: up to 15 points of `lat:i32, lon:i32 (1e-7 deg), time:u32, alt:i16 (-32768 unknown), flags:u8` (bit 0 starts a new segment, bit 7 damaged record); 0 points past the end |
| 0x62 | TRK_CLEAR | (none) | (none) |
| 0x63 | TRK_SET | `on:u8` | (none) |

Rules: HELLO is the first request; the response tells the host what is supported. A device ignores
trailing bytes it does not know (so later versions can append fields) and answers `UNKNOWN_TYPE` for
types it does not implement. `ver` is the major version: change it only for incompatible changes.

`features` bits: 0 waypoints, 1 routes, 2 navigation, 3 events, 4 track log, 5 compass
present, 6 config, 7 LNS Navigation output, 8 waypoint records with time (`WP_PUT2`, `WP_LIST2`, v1.1), 9 `STORE_DIGEST` (v1.1).

`STREAM_SET` mask: bit 0 `NAV_STATE` at 1 Hz while navigating, bit 1 events, bit 2 `NAV_STATE` also
while idle (heartbeat). Everything is off after a connection starts, so an idle client costs no airtime.

### 5.4 Records

**waypoint** (19 bytes plus the name text, at most 43):

| Field | Type | Note |
|---|---|---|
| id | u32 | chosen by the host; bit 31 set = created on the device ("mark here") |
| lat, lon | i32, i32 | degrees x 1e7 |
| alt | i16 | metres, -32768 unknown |
| radius | u16 | arrival radius in metres, 0 = device default |
| symbol | u8 | registered values below (v1.1); the device stores and sends it, draws no glyph |
| flags | u8 | bit 0 hidden (kept, not listed on the device) |
| name | str | at most 24 bytes UTF-8, control characters are rejected |

**wp2** (v1.1, `WP_PUT2` and `WP_LIST2`): `len:u8` followed by a body of `len` bytes. The body is the v1 waypoint record above,
unchanged, followed by `time:u32`: UTC seconds since 1970 of creation or last edit by its author, 0 = unknown. A reader takes the
fields it knows and skips to `len`, so later versions can append fields without a new message; a body too short for the fields
up to `time`, or a `len` past the end of the frame, is `MALFORMED`. At most 48 bytes (1 + 19 + 24 + 4), so a `WP_LIST2` response
holds 4 records at the longest names (7 with 8 character names) and a `WP_PUT2` request at least 4. `WP_PUT2` checks every record before
it stores any (as `WP_PUT`) and stores the host's time, 0 included. `WP_PUT` (v1) on an id that exists keeps the stored time; on a
new id the time is 0. `WP_LIST` (v1) is unchanged. Device marks take the time of the GPS fix they are made from (section 6.2);
NMEA `WPL` gives 0 to a new waypoint and keeps the time of one it moves.

**Symbols** (v1.1, no wire change: the u8 was already there): 0 to 15 are registered, 16 to 127 reserved for later registration,
128 to 255 private to a host. The device stores and sends every value and shows none of them (no glyphs in 0.11).

| Value | Name | Value | Name | Value | Name | Value | Name |
|---|---|---|---|---|---|---|---|
| 0 | generic | 4 | parking | 8 | summit | 12 | first aid |
| 1 | flag | 5 | water | 9 | viewpoint | 13 | harbour |
| 2 | home | 6 | food | 10 | danger | 14 | trailhead |
| 3 | camp | 7 | fuel | 11 | information | 15 | shelter |

**route point** (10 bytes plus the label text, at most 22):

| Field | Type | Note |
|---|---|---|
| lat, lon | i32, i32 | |
| flags | u8 | bit 0 announce: raise an event when this point is reached, bit 1 must reach: do not skip by abeam |
| label | str | at most 12 bytes ("Turn left"), may be empty |

**route header** (in `RT_BEGIN`, `RT_LIST`): `id:u32, flags:u8` (bit 0 loop), `corridor:u16` (metres, 0 = device
default), `npoints:u16`, `length_m:u32` (0 from the host = the device computes it), name `str` at most 24 bytes.
`RT_LIST` entries are exactly: `id:u32, flags:u8, corridor:u16, npoints:u16, length_m:u32, name:str`.

**Device mark ids** (bit 31 set): `0x80000000 | n` with `n` one more than the store's mark sequence. Since 0.11 the sequence
only grows: deleting a mark (`WP_DEL`, the picker, `WP_DEL` mode 1) never lowers it, it is saved with the store (section 6.3) and
a mark is saved before it is shown or listed, so a number is never handed out twice, across power cuts too. A `WP_PUT` or
`WP_PUT2` of any id with bit 31 raises the sequence to at least that number (a host that writes such ids moves the device's
numbering on; harmless, but visible). At `0x7FFFFFFF` "mark here" answers full instead of wrapping. Ids made from NMEA names
(section 6.5, bit 31 clear) are identities by name, not part of this rule. Limit: if the saved sequence is lost (a damaged image,
or a downgrade to 0.10 followed by a save) it restarts from the highest mark still stored.

**nav state record** (40 bytes, used by `NAV_STATE` and `NAV_STATE_GET`):

| Offset | Field | Type | Unit / note |
|---|---|---|---|
| 0 | flags | u8 | bit 0 active, 1 paused, 2 GPS fix ok, 3 arrived (destination reached), 4 off route |
| 1 | mode | u8 | 0 none, 1 goto, 2 route |
| 2 | route_id | u32 | 0 when not a route |
| 6 | leg | u16 | index of the target point (0 based) |
| 8 | legs | u16 | number of route points, 1 for goto |
| 10 | target_lat, target_lon | i32, i32 | degrees x 1e7 |
| 18 | bearing | u16 | degrees x 100, true north, from the current position to the target |
| 20 | heading | u16 | degrees x 100, `0xFFFF` unknown |
| 22 | distance | u32 | decimetres to the target |
| 26 | xte | i32 | cross-track error in centimetres, positive = right of the leg line, 0 for goto |
| 30 | remaining | u32 | metres to the end of the route (goto: = distance) |
| 34 | eta | u32 | seconds to the end, `0xFFFFFFFF` unknown |
| 38 | speed | u16 | smoothed ground speed, cm/s |

### 5.4a Store digest (v1.1)

`STORE_DIGEST` answers "is my copy of the device identical?" without trusting `store_rev` (which a power cut can repeat for other
content, section 6.3). Request: empty (both parts) or `which:u8`, bit 0 waypoints, bit 1 routes; a part not asked for answers
digest 0, the counts are always filled, other bits are `BAD_PARAM`. Each digest is the **sum mod 2^32 of the zlib CRC-32 of every
record**, so the order of the records does not matter and the device needs no buffer:

- waypoint record = the wp2 body (the v1 record and `time`, without the `len` byte);
- route record = `id:u32, flags:u8, corridor:u16, npoints:u16, name:str` (the `RT_LIST` entry without `length_m`, which the device
  computes) followed by every point exactly as `RT_GET` sends it (`lat:i32, lon:i32, flags:u8, label:str`).

Empty store: both digests 0. It is computed on request, not cached; a full store (156 KB of routes) takes an estimated few tens of
milliseconds on the nRF52840 (not measured yet). A host compares it with the same sums over its own copy (`navlink.digest_waypoints`,
`navlink.digest_routes` in the reference codec; `navlink_cli.py sync-check`), and on a mismatch reads `WP_LIST2` / `RT_GET` again.

**event codes:** 1 waypoint reached, 2 route complete, 3 off route (`value` = xte in cm), 4 back on
route, 5 distance alert (`value` = threshold in metres), 6 navigation started, 7 navigation stopped,
8 GPS lost, 9 GPS recovered, 10 store changed (`value` = new `store_rev`; the host refreshes its lists).
`leg` is the point concerned, `name` the target name (may be empty).

**config keys** (all `i32`): 1 default arrival radius m (25), 2 default corridor width m (50), 3 alert
distance 1 m (500), 4 alert distance 2 m (100), 5 alert distance 3 m (0 = off), 6 auto advance to the next
leg (1), 7 minimum speed for a valid heading in 0.1 km/h (30).

### 5.5 Route upload (the one multi-step transfer)

```
host                                    device
 RT_BEGIN id,name,npoints  ---------->  checks limits, opens a staging file
                           <---------   status OK
 RT_POINTS 0, n0 points    ---------->  appends, expects index n0 next
                           <---------   OK, next_expected = n0
 RT_POINTS n0, n1 points   ---------->
                           <---------   OK, next_expected = n0+n1
 ...
 RT_END crc32              ---------->  all points received? CRC-32 matches?
                           <---------   OK, length_m, store_rev   (committed atomically)
```

- Nothing is visible until `RT_END` succeeds; the staging file replaces any route with the same id by
  rename, so a lost link never leaves a half route. A new `RT_BEGIN`, `RT_ABORT` or a disconnect discards it.
- `RT_POINTS` must start at `next_expected`. A chunk the device already holds is acknowledged without
  change (a lost response is simply retried); a chunk starting beyond `next_expected` is `BAD_STATE` and the
  response still carries `next_expected`, so the host resumes from there.
- CRC-32 is zlib's, over the concatenated point records of all chunks in order, exactly as they were sent (the device counts only the part of an overlapping chunk it did not hold yet).
- The device computes `length_m` itself (host value ignored) and refuses a route with a leg over 200 km (`BAD_PARAM`). `RT_END` is answered only after the state is **saved to flash**; a failed save answers `INTERNAL` and the old data stays.
- `RT_DEL` is saved the same way. Deleting the route being followed stops navigation.
- With MTU 247 a chunk holds about 20 points. 500 points are 25 requests, about one second.

### 5.6 Examples (produced by the reference codec)

HELLO from a client named `deckatlas`, seq 1 (body before COBS: `01 01 | 01 09 'deckatlas' | crc`):

```
c0 10 01 01 01 09 64 65 63 6b 61 74 6c 61 73 5f 66 00
```

`WP_PUT` of one waypoint (id 7, 48.8584 N 2.2945 E, 35 m, radius 30 m, "Tour Eiffel"), seq 2. The 30 byte
record decodes as `07 00 00 00 | 40 33 1f 1d | e8 1c 5e 01 | 23 00 | 1e 00 | 00 | 00 | 0b "Tour Eiffel"`
(id, lat 488584000, lon 22945000, alt 35, radius 30, symbol 0, flags 0, name):

```
c0 05 10 02 01 07 01 01 0a 40 33 1f 1d e8 1c 5e 01 23 02 1e 01 01 0f 0b 54 6f 75 72 20 45 69 66 66 65 6c 24 0d 00
```

`NAV_GOTO` waypoint 7, seq 3:

```
c0 03 30 03 02 07 01 01 03 8e 37 00
```

Route "Paris walk" (id 0x1234, 3 points, 6100 m), seq 4, 5, 6:

```
RT_BEGIN   c0 05 20 04 34 12 01 01 01 01 02 03 03 d4 17 01 0e 0a 50 61 72 69 73 20 77 61 6c 6b ec cd 00
RT_POINTS  c0 03 21 05 01 0a 03 40 33 1f 1d e8 1c 5e 01 0f 05 53 74 61 72 74 30 89 1f 1d 80 b0 64 01 10 06
           4c 6f 75 76 72 65 50 60 1e 1d f8 90 66 01 0e 0a 4e 6f 74 72 65 2d 44 61 6d 65 6b 95 00
RT_END     c0 09 22 06 ae ed c8 63 a9 14 00
```

(`RT_POINTS` is one frame; it is wrapped here for reading.) Then `NAV_ROUTE` id 0x1234, forward, start at the
nearest leg, seq 7:

```
c0 05 31 07 34 12 01 01 02 01 01 03 55 bb 00
```

### 5.6a Response byte vectors

`docs/navlink-vectors.json` holds exact bytes, framed (`c0 ... 00`) and unframed (`body` = type, seq, payload, CRC; `payload` =
status byte + response body), for the responses HELLO (empty and populated), WP_PUT, WP_LIST, RT_BEGIN, RT_POINTS, RT_END, RT_LIST,
RT_GET, TRK_INFO, TRK_READ, NAV_GOTO, STREAM_SET, NAV_STATE_GET, the unsolicited NAV_STATE, and the errors NOT_FOUND, UNKNOWN_TYPE,
MALFORMED, BAD_PARAM and FULL, each next to the request that produced it and the fields the reference codec decodes from it.
Since 0.11 the file also has the v1.1 responses (after `err_full`): WP_PUT2, WP_LIST2 (all and one page), the v1 WP_LIST of the same
store, a v1 WP_PUT that keeps the time, STORE_DIGEST (both, waypoints only, routes only; the check recomputes both digests from the
listings in the file) and the errors MALFORMED (a wp2 too short for its time) and BAD_PARAM (an undefined `which` bit). The v1
entries are unchanged except in HELLO: `features` (0x5F to 0x35F) and, in `hello_populated`, `free_bytes` (7 bytes less: the image
now carries the mark sequence section, section 6.3).
A C++ client can replay them with no device: feed the `framed` bytes of a response to the parser and compare the decoded fields.

How they were made: `python tools/test/navlink_vectors.py --write` builds the host simulator (the real `lib/navlink` server and
`lib/navcore` engine, `NAVLINK_MAX_WP=128`, `NAVLINK_MAX_RT=16`, state limit 159744 bytes like the device), sends the requests in order
and records every response frame as the C++ encoder wrote it. Without `--write` the script regenerates and compares (needs `zig`);
`--check` only validates the committed file (CRC, COBS, layouts; no compiler), and `navlink_test.py` runs that check. The vectors were
**not captured from a physical device**; the simulator differs from a T114 in `device_id`, `model` (`sim`), `fw` (`test`), `free_bytes`,
the track log size (`capacity` 1020 against 8160) and the virtual clock. A real HELLO and WP_LIST from a 0.10.0 board agree with the layout
(`features` 0x5F, `max_frame` 240, 128 / 16 / 1000); the v1.1 vectors have not been compared with a board yet. Not covered: BUSY
(needs two channels), a response split over several notifications, EVENT frames.

### 5.7 Version table and freeze

**NavLink v1 is frozen as of firmware 0.10.0.** `ver` stays 1. What may change from here, and only by adding:

- new message types (unused ids; a device answers `UNKNOWN_TYPE` to an id it does not know, so a client must check `features`);
- new `features` bits (bits 10 to 31 are free; bits 8 and 9 are taken by v1.1; bits 5 and 7 are reserved, see the table);
- new event codes (11 and up), config keys (8 and up), status codes (12 and up), `STREAM_SET` mask bits;
- fields **appended** to the end of a response body, a request payload, or the nav state record. Receivers ignore trailing bytes
  they do not know (the rule in 5.3, which therefore holds for clients too: a client must not reject a HELLO or NAV_STATE longer than it expects).

Never: reuse or renumber a type, status, feature bit, event code or config key; change the layout or meaning of an existing field; insert
a field before the end; add a field inside a record that sits in an array without a length prefix (waypoint, route point, route entry,
track point, config pair): those need a new message type or a feature bit. An incompatible change is `ver` 2 and a new HELLO.

What 0.4 to 0.10 contain (checked against the code of each release: the `Server::handle` switch of 0.4 `0b1e367`, 0.5 `fa73755`, 0.6 `a1ce5c3`,
0.7 `938376d`, 0.8 `b06b09e` and the tags 0.9, 0.10; 0.4 and 0.5 have no git tag, the commit is named in brackets):

| First firmware | Messages and features |
|---|---|
| 0.4 (`0b1e367`) | HELLO, PING, STREAM_SET; WP_PUT, WP_DEL, WP_LIST; NAV_GOTO, NAV_CTRL (ops 0 to 2; 3 to 5 answered `BAD_STATE`), NAV_STATE_GET; NAV_STATE, EVENT (codes 1 to 10); CFG_SET, CFG_GET (keys 1 to 7). Feature bits 0 waypoints, 2 navigation, 3 events, 6 config. Route types answered `UNKNOWN_TYPE`. Flash image version 1 |
| 0.5 (`fa73755`) | RT_BEGIN, RT_POINTS, RT_END, RT_ABORT, RT_DEL, RT_LIST, RT_GET; NAV_ROUTE; NAV_CTRL ops 3 to 6 on routes (6 reverse is new in 0.5). Feature bit 1 routes. Dedicated flash store, image version 2 |
| 0.6 (`a1ce5c3`) | no NavLink message. LNS Navigation (0x2A68) and LN Control Point (0x2A6B), NMEA RMB / XTE / WPL output. Feature bit 7 is **not** set by any release (LNS Navigation is found through GATT, not HELLO) |
| 0.7 (`938376d`) | TRK_INFO, TRK_READ, TRK_CLEAR, TRK_SET; feature bit 4 track log. Device made waypoints (ids with bit 31) and event 10 for them: "mark here" |
| 0.8 | no NavLink message. Go to from the device (last mark, picker) |
| 0.9 | no NavLink message. Delete a waypoint from the picker (event 10, `store_rev` + 1) |
| 0.10 | no NavLink message. NMEA WPL / RTE accepted on USB (same store, same event 10) |
| 0.11 | **v1.1**: WP_PUT2, WP_LIST2 (feature bit 8, wp2 records with time), STORE_DIGEST (feature bit 9); registered symbols 0 to 15; mark ids never handed out twice (persistent sequence, a mark is saved before it shows); image sections 'T' and 'M' after the routes, image version still 2. HELLO `features` 0x35F on a T114 |

Feature bit 5 (compass) is reserved and never set (the T114 has no magnetometer). Feature bit 7 stays unadvertised in 0.11 as well.
`HELLO.fw` is the release string (`0.11.0`); gate on `features`, use the version only to explain a missing feature. The wire format of
every message above is identical in every release that has it. A v1.1 client talking to a 0.10 device sees bits 8 and 9 clear (and
`UNKNOWN_TYPE` for 0x13 to 0x15) and falls back to `WP_PUT`, `WP_LIST` and `store_rev`; a v1 client talking to 0.11 sees nothing new
except that mark ids stop repeating.

## 6. Device side

### 6.1 Navigation engine

Inputs: fix (lat, lon, speed, course, HDOP, time), target or route, config. All formulas on a spherical
earth (R = 6 371 008.8 m); the error against the ellipsoid is below 0.5 %, irrelevant for walking, riding
and driving. Legs longer than 200 km are rejected at upload.

- **Bearing and distance** to the target: initial great circle bearing, haversine distance.
- **Cross-track and along-track** on the leg A to B for position P: `xt = asin(sin(d_AP/R) * sin(b_AP - b_AB)) * R`,
  `at = acos(cos(d_AP/R) / cos(xt/R)) * R`, signed by whether P is before A. Sign convention: xte positive when
  P is right of the line A to B.
- **Heading:** course over ground while speed is at least `min heading speed` (default 3 km/h, same as the
  LNS rule), else the last valid heading marked stale after 10 s. The T114 has no compass, so standing still gives
  a bearing but no arrow direction. A board with a magnetometer sets feature bit 5 and reports compass heading.
- **Arrival:** the effective radius is `max(point radius or default, 5 m x HDOP)`. Reached when the distance is
  below it for 2 seconds (time based, so the result does not depend on the GPS rate).
- **Advance to the next leg** when either the target is reached, or the position is **abeam** (along-track
  at least the leg length) while the cross-track error is within the corridor, unless the point has the *must reach* flag.
  Debounced over 2 fixes. This keeps a route moving when the point is cut inside the radius' blind spot.
- **Start:** `start_mode` 0 first leg, 2 explicit leg, 1 nearest leg: the leg with the smallest
  `|xte|` whose along-track lies inside the leg; if none, the leg of the nearest point.
- **Reverse:** the same route walked backwards (the point order is read from the end); the leg to join is chosen from the next fix, as for `start_mode` 1. `NAV_CTRL` 6 does it while following.
- **Loop routes** end with a closing leg back to the first point: a route of n points has n + 1 legs, and arriving at the first point again completes the lap (`ROUTE_COMPLETE`). `NAV_CTRL` restart begins another lap.
- **Off route:** `|xte|` above the corridor for 5 s raises event 3 once and sets the flag; it clears and raises
  event 4 when `|xte|` falls below 80 % of the corridor for 5 s.
- **Distance alerts:** each configured threshold fires once per approach to a point (event 5) and re-arms when the
  distance exceeds 125 % of it again.
- **ETA:** remaining route length divided by the ground speed averaged over 30 s (exponential); unknown below 0.5 m/s.
- **GPS lost** (no fix for 10 s): navigation holds its state, shows the last known figures greyed, events 8 and 9.
- **Persistence:** target, route, leg, direction and pause are saved when they change. After a reboot navigation
  restores **paused** (always, whatever it was before); one press (or `NAV_CTRL resume`) continues.

### 6.2 UI

- A **NAV** page joins the carousel right after Position. No target: "no target, send one from the app". With a target:
  an arrow rotated by `bearing - heading` (outline only and a north-up bearing figure when the heading is stale), distance in
  large digits (m below 1 km, then km), ETA, next point name and `leg 3/9`, and for routes a cross-track bar
  (line offset left / right with the figure).
- Hold on the NAV page opens a small carousel in the style of the settings: skip point, previous point, pause or resume,
  reverse, stop. Short = next entry, hold = do it.
- Alerts reuse the existing banner and wake logic (as the pairing prompt does): "REACHED name" (green), "OFF ROUTE 85 m left"
  (red, flashing), "name in 100 m". The screen wakes on events; the green LED blinks fast for 3 s on arrival. No sound
  hardware on the T114: the host can beep or speak on `EVENT`.
- Settings additions: arrival radius, corridor width, alert distances (list of presets), auto advance.
- Position page, hold: a small menu (mark here, track log switch, screen off, back). **Mark here** stores a waypoint named
  `Mark n` at the last fix (at most 3 s old, otherwise "NO FIX"), id with bit 31 set (`0x80000000 | n` from the mark sequence,
  section 5.4: since 0.11 never handed out twice), altitude from the GPS and, since 0.11, the UTC time of that fix (when the GPS
  date and time are fresh and not before 2024, otherwise 0). Since 0.11 the mark is **saved to flash at once**, before the screen
  confirms it and before a host can list it; if the save fails the mark is undone (waypoint, revision, sequence) and the screen
  shows "SAVE FAILED". Event 10 (store changed) tells the host once it is saved. "WAYPOINTS FULL" when the store has no room. The
  save blocks the screen for as long as the flash write takes (one erase of about 85 ms per 4 KB page of the image).
- **Go to from the device (0.8):** the position menu gains *LAST MARK* (shown with the mark's name, distance and direction) and
  *GO TO...* (when waypoints exist); a hold on the NAV page with no target opens the same picker. The picker lists every
  non-hidden waypoint: marks first (newest first), then the others nearest first when there is a fix, by name otherwise, computed
  when it opens (`navlink::pickOrder`). Each entry shows distance and compass direction; press = next, hold = the options of that
  waypoint: **GO THERE** (same as `NAV_GOTO` by id, with the waypoint's own radius), **DELETE** (press toggles NO / YES, hold
  confirms; saved like any change, event 10 tells a host; a navigation already running to it goes on, as with `WP_DEL`), **BACK**.
  The last entry of the list is back. Hidden waypoints (flag bit 0) are not offered.
- Settings: **Track log** (on / off) and **Clear track**. The trip page shows the number of logged points.

### 6.3 Storage

Records are tiny (a waypoint 19 to 43 bytes, a route point 10 to 22), so the limits come from the store:

| | T114 (0.5) | ESP32 (plan) |
|---|---|---|
| Medium | its own 320 KB flash region `0x9D000..0xED000`, outside the 28 KB LittleFS of settings and Bluetooth bonds | LittleFS partition, 1 MB or more |
| Layout | two 160 KB slots, written alternately: the new copy goes to the other slot, its header (sequence, length, CRC-32) last | one file per route |
| Waypoints | 128 | 1000 |
| Routes | 16 | 50 |
| Points per route | 1000 (the route being followed is copied to RAM, 24 KB) | 5000 |
| Total | state size at most 156 KB, reported as `free_bytes` in HELLO | |

The application region ends at `0x9D000` (`ld/t114_app.ld`); a firmware update (UF2) only rewrites the pages it carries, so waypoints and routes survive it, as do the Bluetooth bonds. The state is one image (`N L` version 2: revision, waypoints, config, target, routes); routes are fixed 21 byte point records read **in place from flash**, and a save streams waypoints from RAM and routes straight from the old slot into the new one, so no large RAM buffer is needed. Version 1 images (firmware 0.4) still load.

**Sections (0.11).** The image version stays 2, so firmware 0.5 to 0.10 still load a 0.11 image: they stop reading after the last
route. 0.11 appends optional sections there, each `tag:u8, len:u16, body`: `'T'` waypoint times (`count:u8, time:u32[count]` in
waypoint order, written only when a time is not 0) and `'M'` the mark sequence (`u32`, written only when not 0). A reader skips a
tag it does not know; a section that does not fit or does not match (a `'T'` whose count is not the number of waypoints, an `'M'`
above `0x7FFFFFFF`) is ignored and never blocks the waypoints and routes before it; the sequence never loads below the highest
mark in the store. Migration needs no step: a 0.10 image loads with times 0 and the sequence at the highest mark; the first save
writes the sections into the other slot, and the 0.10 copy stays valid until then. **Rollback:** flashing 0.10.0 over 0.11 keeps
the store region; 0.10 loads the image and ignores the sections; if 0.10 then saves, the times and the sequence are dropped
(waypoints and routes stay). Capacity: the sections take at most 523 bytes (516 + 7), counted in `free_bytes` and in the route
size check; a store within 523 bytes of full may fail its first 0.11 save (the old copy stays valid; tested in `store_test.cpp`).

The device advertises the real limits in HELLO (`max_wp`, `max_rt`, `max_pts`, `free_bytes`) and the host adapts: it simplifies a track (Ramer-Douglas-Peucker, tolerance growing from 10 m) to fit.

### 6.3.1 Track log (0.7)

A second flash region, `0x7D000..0x9D000` (128 KB, 32 pages), directly below the NavLink store; the application ends at `0x7D000`
(the firmware is about 270 KB of the 356 KB left for it). It is a **ring of pages**: each page has a 16 byte header (magic, sequence)
and 255 records of 16 bytes (`lat, lon, time, alt, flags, check byte`). A record is written once into erased flash, so a power cut
leaves an empty slot, a whole record, or a torn one that fails its check (reported with the "damaged" flag and skipped by the
reference tool). When the newest page is full the oldest is erased and becomes the newest, so the log keeps the **last 8160 points**
and never stops. The ring is rebuilt from flash at boot; nothing else is stored. A firmware update does not touch it.

Records are written with `sd_flash_write` directly (`src/trackflash.cpp`), not through the Adafruit flash cache, which would
erase and rewrite the whole 4 KB page for every 16 byte record; the completion event is taken from the core with the linker
option `-Wl,--wrap=flash_nrf5x_event_cb`. Page erases use the core's own function (about 85 ms each, once per 255 points).
Clearing erases only the pages in use, up to about 3 s for a full log.

What is recorded (`lib/navlink/tracklog.*`, `TrackRecorder`): a valid fix with HDOP at most 5, the first one of a segment, then a
point every 10 m, or after 3 m when the direction changed by 25 degrees or more at over 1 m/s. Standing still logs nothing. After 60 s
without a usable fix, or after switching the log off and on, the next point starts a new segment (a `<trkseg>` in the GPX).
Capacity at one point per 10 m is about 80 km. Logging can be switched off (setting, position menu, `TRK_SET`).

Export: `navlink_cli.py trk-get walk.gpx [--waypoints]` reads every point (15 per request) and writes GPX 1.1 with the time
and altitude of each point; `--waypoints` adds the device's waypoints, marks included, as `<wpt>`.

### 6.4 Robustness and limits

- Parsers are bounded: frame length, string lengths, counts and every coordinate are validated before use
  (latitude +-90, longitude +-180, no NaN-like values, names without control characters).
- Free-space checks before `RT_BEGIN`; commits are atomic; a power cut leaves the old data.
- Rate: at most 1 `NAV_STATE` per second; events are queued (16) and dropped oldest first.
- Nothing from NavLink can change firmware, pairing or settings other than the config keys above.

### 6.5 NMEA input (0.10)

Chart software that only speaks NMEA 0183 can send waypoints and routes to the device on the USB serial port, the same port
as NavLink (the two are told apart by the frame marker 0xC0, so text and frames can be mixed; text inside a frame is not read).
BLE does not take NMEA input: it needs the authenticated NavLink link.

- `$..WPL,ddmm.mmmm,N,dddmm.mmmm,E,name*hh`: stores a waypoint. Any two letter talker. A name the device already has **moves** that
  waypoint (its id, symbol and flags stay); a new name makes a waypoint with id `crc32("nmea:" + name) & 0x7FFFFFFF`.
  Names are 1 to 24 characters. Waypoints are saved like those from NavLink (store-changed event, 2 s debounce). Time (0.11): a new
  waypoint has time 0, a moved one keeps its time.
- `$..RTE,total,number,c|w,route name,wp,wp,...*hh`: a route in 1 to 99 sentences. Both `c` (complete) and `w` (working, the first
  name is the leg start) are read as a plain ordered list. The route is built when the last sentence has arrived, from
  waypoints **already in the store, matched by exact name** (send the WPLs first, as chart programs do). Consecutive
  duplicate points are merged; a route needs at least two points, at most 64, and no leg over 200 km. Id
  `crc32("nmea:rte:" + name) & 0x7FFFFFFF`, so sending it again replaces it. Corridor and loop are not part of RTE (defaults).
- The checksum is required. Dropped silently: a bad checksum, coordinates out of range or malformed, an empty or over long name,
  a sentence out of sequence (a new `1` restarts the collection), a route naming an unknown waypoint, bytes outside
  0x20 to 0x7E, lines over 100 characters. NMEA has no acknowledgement, so the screen shows a short notice instead: "GOT name",
  "GOT ROUTE name", "ROUTE: UNKNOWN WP", "WAYPOINTS FULL", "ROUTES FULL", "ROUTE REFUSED".
- Sending a route does not start navigation; use the device menus or NavLink for that.

## 7. Standard outputs while navigating

So that a client that knows nothing about NavLink still sees the guidance.

**LNS Navigation (0x2A68), notify 1 Hz**, added to the LNS service when navigating:
flags (16 bit): bit 0 remaining distance present, bit 2 ETA present, bits 3 to 4 position status, bit 5 heading source
(0 movement, 1 compass), bit 6 indicator type (0 to waypoint, 1 to destination), bit 7 waypoint reached, bit 8 destination
reached; then bearing `u16` (0.01 deg), heading `u16` (0.01 deg), remaining distance `u24` (0.1 m), ETA 7 bytes (UTC date
time as in Location and Speed). The LN Feature value gains remaining distance (bit 7) and ETA (bit 9).

**LN Control Point (0x2A6B)**, a small subset: Navigation Control (start, stop, pause, continue, skip waypoint, nearest waypoint),
Request Number of Routes, Request Name of Route, Select Route, with Response Code replies; other opcodes answer "not
supported". It requires the same authenticated link as NavLink (it changes state).

**NMEA text (USB, Nordic UART):** while navigating the device also emits `RMB` (cross-track, steer direction, destination,
range, bearing), `XTE`, and `WPL` for the current target, so OpenCPN-class software and gpsd clients show it. Since 0.10
the device also **accepts** `WPL` and `RTE` on USB (section 6.5).

**Implemented in 0.6** (`lib/navlink/lnsnav.*`, `navnmea.*`). Details the sections above leave open:

- Navigation Control parameter values (Nordic SDK): 0 stop, 1 start (resume, or restart a route), 2 pause, 3 continue, 4 skip waypoint, 5 nearest waypoint (rejoin the route at the leg nearest to the next fix). Response code values: 1 success, 2 op code not supported, 3 invalid parameter, 4 operation failed.
- Response layouts are **not confirmed against the SIG spec**: Request Number of Routes answers `20 04 01 <u16 count>`; Request Name of Route (route numbers are 1 based) answers `20 05 01 <UTF-8 name>`, cut to fit the 20 byte indication. Select Route starts the route from its first point.
- The Navigation value and the NMEA sentences are only produced while a target is active and not paused (NMEA: also not while GPS is lost for the fix fields, which are then empty with status V). Position status is none / ok / last known.
- NMEA: talker `GP`, 1 Hz, sent on USB and Nordic UART with the other sentences. `WPL` and `RMB` always; `XTE` on a route leg after the first. Names are reduced to ASCII with accents removed, no space or reserved characters, shortened if a sentence would pass 82 characters. Cross-track is in nautical miles, clipped to 9.99; the steer letter is the direction to steer back to the line.
- Both characteristics need an authenticated link like NavLink; the control point replies by indication.

## 8. Host side

### 8.1 GPX to NavLink

| GPX | Becomes | Rules |
|---|---|---|
| `wpt` | waypoint | name cut to 24 bytes on a character boundary, `ele` to alt, `sym` mapped to a symbol or 0 (the 16 registered names and common Garmin / OsmAnd names, `gpx.symbol_for`), `time` to the wp2 time when the device has feature bit 8 |
| `rte` / `rtept` | route | `rtept` name to the point label (12 bytes); consecutive duplicate points removed |
| `trk` / `trkseg` / `trkpt` | route | joined, then **simplified** (Ramer-Douglas-Peucker, default 10 m) and, if still above the device limit, with a larger tolerance until it fits; the first and last point are always kept |
| time, extensions, links | ignored | |

Ids must be stable so a re-upload replaces instead of duplicating: `id = crc32("gpx:" + file_name + ":" + kind + ":" + index) & 0x7FFFFFFF`
(bit 31 stays free for device-created waypoints). The host reads HELLO first and refuses an upload that cannot fit
(and says so) instead of discovering it half way.

### 8.2 Reference client

`tools/navlink/navlink.py` has the framing, the stream parser and the request builders. Next to it (version 0.4 work):
a command line tool on top of `bleak` and `pyserial`:

```
navlink.py scan | state | goto 48.8584 2.2945 "Tour Eiffel" | put-gpx walk.gpx | nav 0x1234 --nearest | stop | ls
```

with BLE and USB as interchangeable transports, and a simulator that speaks the device side for host tests.

Since 0.11 the tool (`tools/navlink/navlink_cli.py`) also has `export FILE` (every waypoint and route, all fields and times, to JSON:
the host side backup; the flash store is not part of a UF2), `import FILE [--clear]` (puts them back with the same ids; times only
reach a device with bit 8) and `sync-check [FILE]` (compares `STORE_DIGEST` with the digest of the listing, and of an export file).
`put-gpx` maps `sym` and sends `time` with `WP_PUT2`; `ls` shows symbol and time.

### 8.3 Deck Atlas and phones

- **Deck (Linux, BlueZ).** Pairing needs a BlueZ agent that can take a passkey (`bluetoothctl` with `agent KeyboardOnly`;
  in the launcher a small `org.bluez.Agent1` implementation with an on-screen keypad, since the cyberdeck has a keyboard). After
  pairing, the bond is reused. Because only one BLE client can connect, a small daemon on the deck should **own** the connection
  and re-export it locally: a gpsd-compatible NMEA source for map software, plus a local socket with the NavLink API for Deck Atlas
  and the launcher. The same daemon can read USB when the board is plugged in.
- **Android / desktop Chrome.** Web Bluetooth can drive the whole protocol from a static web page (GPX in, upload, state view),
  the cheapest "mobile app". iOS Safari has no Web Bluetooth (Bluefy and similar browsers do); a native app via Core Bluetooth
  handles pairing prompts by itself. A Flutter or React Native app can reuse the same codec port.
- Ports of the codec (JavaScript, Dart, Kotlin) are mechanical: framing is 40 lines, the messages are fixed layouts. The Python test vectors
  in `tools/test/navlink_test.py` and the response vectors in `docs/navlink-vectors.json` (section 5.6a) are the conformance suite.

## 9. Tests

1. **Codec conformance:** the vectors in sections 5.6 and 5.6a (`python tools/test/navlink_vectors.py`), CRC check value, COBS known answers (all in `navlink_test.py`).
2. **Engine on the PC** (`tools/test`): synthetic tracks walked along a route with GPS noise: leg advance, cutting corners, U-turns,
   off-route and recovery, loop and reverse, start at the nearest leg, polar and antimeridian routes; bearing, distance and cross-track
   against an independent geodesic implementation, as the UTM and sun code are checked today.
3. **Protocol fuzzing:** random frames and valid frames with flipped bytes against the real parser (host build): no crash, no state
   change on a bad frame, bounded memory.
4. **Store:** power-cut simulation at every write of an upload and a commit: after each, the old data or the complete new data.
   Since 0.11 `store_test.cpp` runs the real `FlashStore` on a fake flash with the core's page cache and cuts the power at every
   erase and every programmed byte of a "mark here" save (about 8200 points per round, on a 0.10 image and on a 0.11 one): every
   reboot finds exactly the old or exactly the new state, and a mark reported as made always survives. The same test loads 0.10
   images (made by the 0.10.0 code, kept verbatim in `tools/test/v010`) in 0.11 and 0.11 images in the 0.10.0 parser.
5. **End to end:** simulator speaking the device side, then the real board over USB and BLE with the reference tool; MTU 23
   forced to prove fragmentation.

## 10. Roadmap

| Version | Content |
|---|---|
| 0.4 (implemented: waypoints, go to, NAV page, events, CLI with GPX waypoints; route types answer UNKNOWN_TYPE until 0.5) | Split portable code into `lib/` (geo, nav, protocol), NavLink service on BLE and USB, waypoints, go to, NAV page, events, reference CLI with GPX import |
| 0.5 (implemented) | Routes (upload, list, read, follow, controls), cross-track, off-route and distance alerts, a dedicated 320 KB flash store, UTF-8 names on screen. Deck Atlas integration is up to the host |
| 0.6 (implemented) | LNS Navigation and Control Point, NMEA RMB / XTE / WPL out (WPL / RTE in came with 0.10) |
| 0.7 (implemented) | "Mark here", track log in a 128 KB flash ring and export as GPX. The optional private flash store was dropped: the dedicated store of 0.5 already is that |
| 0.8 (implemented) | Go to from the device: last mark shortcut and a waypoint picker |
| 0.9 (implemented) | Delete a waypoint from the picker (options menu with confirmation) |
| 0.10 (implemented) | WPL and RTE sentences accepted on USB: waypoints and routes from chart software |
| 0.11 (implemented) | NavLink v1.1: waypoint time and symbol table, never reused mark ids, store digest; CLI export / import / sync-check |
| 1.0 | ESP32 port on the same protocol and engine (see `docs/ESP32-PORT.md`) |

## 11. Decisions to confirm

1. NavLink as a custom service with passkey-protected attributes (section 4.1), authenticated pairing always required over BLE (decided and implemented in 0.4).
2. Binary frames with COBS and CRC, not proprietary NMEA sentences (the NMEA compatibility layer comes later, section 7).
3. GPX handled entirely on the host; the device only has compact records and conservative limits it reports itself.
4. One request in flight, one BLE client; the deck runs a small daemon that owns the connection.
5. Which ESP32 board to target first (affects the display, GNSS chip and power code, not the protocol): see `docs/ESP32-PORT.md`.
