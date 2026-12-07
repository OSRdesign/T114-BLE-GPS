# NavLink v1.1 proposal

Status: **implemented in firmware 0.11.0** (NavLink v1.1): A (time, symbol table), B.2 (mark sequence) and B.3 Option 1
(`STORE_DIGEST`). Not taken: Option 2 (`CHANGES`), the `description` field (question 3), feature bit 7 (question 6, left alone).
`docs/NAVLINK.md` is the reference for what 0.11 does; it differs from this text in a few settled points: the digest request is empty
(both) or `which:u8`; the image sections are `tag:u8, len:u16, body` (so an unknown one can be skipped); a wp2 record is at most
48 bytes; a mark is saved before it is shown (B.1's 2 s window is gone for marks); a v1 `WP_PUT` keeps the stored time and a
`WP_PUT2` stores the host's time, 0 included. The text below is the proposal as written before the implementation.

Original status: **PROPOSAL, not implemented.** Nothing here is in any firmware (0.10.0 is the last release). It builds on the frozen v1 of
`docs/NAVLINK.md` (section 5.7): v1 clients and v1 firmware keep working, every addition is a new message type or feature bit, `ver` stays 1.
Origin: the Deck Atlas study (report 063, section A5 and 8.2) asked for waypoint time and symbols, never reused mark ids, and a way to
sync changes. Sizes are estimates from reading `lib/navlink/navlink.*` and `src/flashstore.cpp`, not measurements.

## A. Waypoint time and symbol table

### A.1 Why a new message

A v1 waypoint record is an array element without a length prefix (`WP_PUT`, `WP_LIST`, the flash image), so a field cannot be appended:
a v1 client would read the next record from the wrong offset. Hence new messages and a feature bit, as `docs/NAVLINK.md` 5.7 requires.

### A.2 Feature bit and messages

| Item | Value |
|---|---|
| Feature bit 8 `WP_EXT` | the device accepts and sends waypoint records version 2 |
| 0x13 `WP_PUT2` | request `count:u8, wp2[count]`; response `stored:u8` (same status codes as `WP_PUT`) |
| 0x14 `WP_LIST2` | request `start:u16, max:u8` (as `WP_LIST`); response `total:u16, count:u8, wp2[count]` |

**wp2** = `len:u8` + body of `len` bytes. The body is the v1 record unchanged (`id, lat, lon, alt, radius, symbol, flags, name`) followed by
`time:u32` (UTC seconds since 1970 of creation or last edit by the author, 0 = unknown). A reader takes the fields it knows and skips to
`len`, so later versions can append fields to wp2 without another message. Size: 1 + 19 + name text (at most 24) + 4 = at most 48 bytes (v1
record: at most 43). A response frame has room for 232 bytes of records after status, total and count: 4 records at the longest name
(v1: 5).

Rules:

- `WP_PUT` (v1) on an id that exists keeps the stored `time` (the v1 record has none). On a new id the time is 0.
- `WP_LIST` (v1) is unchanged and shows no time. A client that wants times checks bit 8 and uses `WP_LIST2`.
- Marks made on the device get `time` from the GPS fix they are made from (the fix is at most 3 s old; UTC is known when the fix is valid).
  Waypoints made by NMEA `WPL` get 0 (the sentence has no date).
- `UNKNOWN_TYPE` on 0x13 / 0x14 means a v1 device; feature bit 8 is the check.

### A.3 Symbol table (no wire change)

The v1 record already has `symbol:u8` ("0 generic, the rest is a host / UI convention"). The proposal only **registers** values, so hosts and
the device agree; it needs no feature bit because an unknown symbol is displayed as generic.

| Range | Meaning |
|---|---|
| 0 to 15 | registered (table below) |
| 16 to 127 | reserved for later registration |
| 128 to 255 | private to a host, never shown by the device |

Suggested 16 (open question 1; the names are GPX `sym` friendly): 0 generic, 1 flag, 2 home, 3 camp, 4 parking, 5 water, 6 food, 7 fuel,
8 summit, 9 viewpoint, 10 danger, 11 information, 12 first aid, 13 harbour, 14 trailhead, 15 shelter.
The hosts map GPX `sym` names to these (the reference CLI sends 0 today). The device UI can ignore the symbol at first (a glyph per symbol on
the picker is a separate UI decision).

### A.4 Cost

| | RAM | Flash image | Code |
|---|---|---|---|
| `time` per waypoint | +4 B x 128 = +512 B (`Waypoint` 44 to 48 B) | +4 B per waypoint, at most 512 B of the 156 KB state | about 1 KB (two handlers, wp2 reader and writer, time from the fix in "mark here") |

**Image compatibility.** The state image is version 2 and `parseState` accepts only versions 1 and 2, then ignores bytes after the last route
(the slot length and CRC cover everything; nothing checks that the reader is at the end). Do **not** bump the image version: firmware 0.10.0
would reject version 3 and start with an empty store after a downgrade. Put the times in a section **appended after the routes**
(`'T', count:u8, time:u32[count]` in waypoint order). Old firmware loads the image and ignores the section; if old firmware saves, the times
are dropped (acceptable, a downgrade). To be proven with a test that loads a new image with the 0.10.0 `parseState`.

## B. Never reused mark ids, a persistent revision, changes since

### B.1 What is true today (read from the code, run in the host simulator)

**`store_rev`** (HELLO, `RT_END`, event 10 `value`):

- One counter in `WaypointStore`, `u32`, shared by waypoints and routes. It increases by 1 for every waypoint **record** stored by `WP_PUT`
  (a request with 8 waypoints adds 8, which is why a device with 8 waypoints and 3 routes showed 152 in the P0 spike), by 1 for every id
  deleted by `WP_DEL` mode 0 and by 1 for `WP_DEL` mode 1 whatever the count, by 1 for each route committed (`RT_END`) and each `RT_DEL`
  request that deleted something, and for marks and NMEA `WPL` imports (they use the same store functions). Config, navigation and track
  log changes do not touch it.
- It **survives a reboot and a firmware update**: it is the `rev` field in the header of the state image (`saveState` writes it, `parseState`
  restores it after loading the waypoints). The simulator test with a reboot confirms it (rev 4 before, 4 after). It was not tested on a board.
- Saves follow changes after 2 s of quiet (route commits and deletes are saved before the answer). A power cut inside those 2 s loses the change
  **and** its counter steps together, so the same `store_rev` can later stand for different content: `store_rev` is "equal means unchanged since
  I looked" only while the device stays powered, not across a power loss. A missing or damaged image restarts it at 0.
- It is a "something changed" counter: no query returns what changed.

**Mark ids** (`markWaypoint`): `0x80000000 | n` where n is the highest mark number in the store plus 1. Deleting the newest mark (or all marks)
lets the next mark get the **same id** with other coordinates (confirmed in the simulator: delete Mark 2, mark again, the new waypoint is Mark 2
with the same id). Host ids are never generated by the device. Deletes leave no tombstone.

### B.2 Mark counter (no wire change)

A `mark_seq:u32` that only increases: `markWaypoint` uses `++mark_seq`, so a number is never used twice, deleted or not. Stored in an appended
image section (like A.4: `'M', mark_seq:u32`), initialised at load from the highest live mark number when the section is absent, so a first
upgrade starts where today's rule would. The name stays `Mark n`. Cost: 4 B RAM, 5 B flash, about 100 B code. A v1 client sees nothing new
except that ids stop repeating. Limit: if the section is lost (downgrade then save, damaged image) the counter falls back to the highest live
number and a reuse is possible again.

### B.3 Store digest (small) and changes since (larger)

**Option 1, `STORE_DIGEST` 0x15** (feature bit 9): request none; response `store_rev:u32, wp_count:u16, rt_count:u16, wp_digest:u32, rt_digest:u32`.
A digest is the sum (u32, wrapping) of `crc32` of each record's canonical bytes (waypoint: the v1 record bytes; route: header and points).
A sum does not depend on order and needs no sorting or buffer. It is computed on request: the waypoints are about 6 KB, the routes are read in
place from flash and the whole state image is at most 156 KB, so the worst case is hashing 156 KB (estimate: tens of milliseconds on the
nRF52840, not measured); request `which:u8` (bit 0 waypoints, bit 1 routes) lets a host skip the routes. It answers "is my copy
of the device identical" without trusting `store_rev`, also across power loss. A mismatch is followed by a full `WP_LIST2` (16 to 26 requests
for 128 waypoints, about 1 to 2 s on BLE).
Cost: about 300 B code, no RAM, no flash state.

**Option 2, `CHANGES` 0x16** (feature bit 10): request `since:u32, start:u16, max:u8`; response `store_rev:u32, complete:u8, total:u16, count:u8,
change[count]`, `change = kind:u8 (0 waypoint set, 1 waypoint deleted, 2 route set, 3 route deleted), id:u32, [wp2 for kind 0, route entry for kind 2]`.
Needs a revision on every record (`rev:u32`, +512 B RAM for 128 waypoints, +64 B for routes) and a **tombstone ring** of the last 32 deletes
(`id:u32, rev:u32, kind:u8`, 288 B RAM, saved in the image). `complete = 0` when `since` is older than the oldest tombstone: the host does a
full resync. Cost: about 2.5 KB code, about 1 KB RAM, about 1 KB of flash image, plus a persistent counter that never runs backwards across
power loss (see open question 4). It makes deletes visible and avoids full lists, at the price of state that must stay consistent through
`WP_DEL` all, NMEA imports and failed saves.

Recommendation: A (time, symbol table), B.2, and Option 1 first; Option 2 only if Atlas needs delete propagation (the study defers deletes to
its last phase).

## C. Compatibility summary

| Change | v1 client with v1.1 device | v1.1 client with v1 device |
|---|---|---|
| wp2 / `WP_PUT2` / `WP_LIST2` | unaffected (old messages unchanged); trailing `features` bits ignored | bit 8 clear: use `WP_PUT`, `WP_LIST`, no times |
| symbol table | unaffected (u8 already in v1) | unaffected |
| mark counter | ids stop repeating | ids may repeat: treat a known device-made id with other coordinates as a new waypoint |
| digest / changes | not used | bit 9 / 10 clear: compare `store_rev` and use `WP_LIST` |
| flash image | no change to the version; sections appended | 0.10.0 loads the new image, ignores the sections |

## D. Open questions for the owner

1. The 16 symbols: is the list in A.3 right, and should the device UI draw them (picker glyphs) or only carry them?
2. `time`: creation time only, or last edit? (the proposal says "creation or last edit by the author"; for a device mark both are the same).
   Should WP_PUT2 from a host overwrite the time the device holds?
3. Add a free text `description` to wp2 now (the study asked "if cheap": 0 to 40 bytes, 128 x 40 = 5 KB RAM, too much for v1.1 unless
   limited to 16 bytes, or kept on the host)?
4. Is the 2 s save delay acceptable for `store_rev`, or should a rev step be saved at once (costs flash wear: one 160 KB slot rewrite per change today)?
   The digest (Option 1) sidesteps this.
5. Option 1 only, or Option 2 as well, given that deletes between host and device are deferred in the Atlas plan?
6. Should a v1.1 firmware set feature bit 7 (LNS Navigation output exists since 0.6 but the bit has never been advertised) and describe bit 5
   as reserved, or leave both alone? Setting bit 7 is a behaviour change, not part of this proposal.
7. Release plan: one 0.11 with A and B.2, or each separately.
