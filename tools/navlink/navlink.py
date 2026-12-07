"""NavLink reference codec (see docs/NAVLINK.md). Host side, pure Python, no dependencies.

Framing:   0xC0 | COBS(type, seq, payload, crc16le) | 0x00
Integers:  little endian. Strings: u8 length + UTF-8.
Coordinates: int32, degrees * 1e7 (same unit as the BLE Location and Speed characteristic).
"""
import struct, zlib

PROTO_VERSION = 1
SOF = 0xC0
MAX_PAYLOAD = 236          # bytes between seq and crc in one frame (max_frame 240 minus type, seq, crc16)

# ---- message types (host -> device; the response is type | 0x80) ----
HELLO, PING, STREAM_SET = 0x01, 0x02, 0x03
WP_PUT, WP_DEL, WP_LIST = 0x10, 0x11, 0x12
WP_PUT2, WP_LIST2, STORE_DIGEST = 0x13, 0x14, 0x15        # v1.1 (feature bits 8 and 9)
RT_BEGIN, RT_POINTS, RT_END, RT_ABORT, RT_DEL, RT_LIST, RT_GET = 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26
NAV_GOTO, NAV_ROUTE, NAV_CTRL, NAV_STATE_GET = 0x30, 0x31, 0x32, 0x33
CFG_SET, CFG_GET = 0x50, 0x51
TRK_INFO, TRK_READ, TRK_CLEAR, TRK_SET = 0x60, 0x61, 0x62, 0x63
# device -> host, unsolicited (no response)
NAV_STATE, EVENT = 0x40, 0x41

S_OK, S_UNKNOWN_TYPE, S_MALFORMED, S_BAD_PARAM, S_NOT_FOUND, S_EXISTS, S_FULL, S_BUSY, S_NOT_PERMITTED, S_BAD_STATE, S_CRC_MISMATCH, S_INTERNAL = range(12)
# features bits (HELLO)
F_WAYPOINTS, F_ROUTES, F_NAV, F_EVENTS, F_TRACKLOG, F_COMPASS, F_CONFIG, F_LNS_NAV = (1 << i for i in range(8))
F_WP_EXT, F_STORE_DIGEST = 1 << 8, 1 << 9                  # v1.1: WP_PUT2 / WP_LIST2, STORE_DIGEST
FEATURE_NAMES = ["waypoints", "routes", "navigation", "events", "track log", "compass", "config", "LNS navigation",
                 "waypoint time (v1.1)", "store digest (v1.1)"]

# registered waypoint symbols (docs/NAVLINK.md 5.4): 16 to 127 reserved, 128 to 255 private to a host
SYMBOLS = ["generic", "flag", "home", "camp", "parking", "water", "food", "fuel", "summit", "viewpoint", "danger", "information",
           "first aid", "harbour", "trailhead", "shelter"]

STATUS = {0: "OK", 1: "UNKNOWN_TYPE", 2: "MALFORMED", 3: "BAD_PARAM", 4: "NOT_FOUND", 5: "EXISTS", 6: "FULL",
          7: "BUSY", 8: "NOT_PERMITTED", 9: "BAD_STATE", 10: "CRC_MISMATCH", 11: "INTERNAL"}


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor. Check("123456789") = 0x29B1."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out, block, code = bytearray(), bytearray(), 1
    for b in data:
        if b == 0:
            out.append(code); out += block; block.clear(); code = 1
        else:
            block.append(b); code += 1
            if code == 0xFF:
                out.append(code); out += block; block.clear(); code = 1
    out.append(code); out += block
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            raise ValueError("bad COBS block")
        out += data[i + 1:i + code]
        i += code
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def frame(mtype: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([mtype, seq & 0xFF]) + payload
    body += struct.pack("<H", crc16(body))
    return bytes([SOF]) + cobs_encode(body) + b"\x00"


def nmea_checksum_ok(line: bytes) -> bool:
    s = line.strip()
    if not s.startswith(b"$") or b"*" not in s:
        return False
    body, _, cs = s[1:].rpartition(b"*")
    x = 0
    for c in body:
        x ^= c
    try:
        return x == int(cs[:2], 16)
    except ValueError:
        return False


class StreamParser:
    """Splits a byte stream into NMEA lines and NavLink frames (the device never interleaves them
    byte-wise). feed() returns a list of ('nmea', bytes) | ('frame', type, seq, payload) | ('bad', why)."""

    MAX_NMEA = 120
    MAX_FRAME = 2048

    def __init__(self):
        self.mode, self.buf = None, bytearray()

    def feed(self, data: bytes):
        out = []
        for b in data:
            if self.mode is None:
                if b == 0x24:
                    self.mode, self.buf = "nmea", bytearray([b])
                elif b == SOF:
                    self.mode, self.buf = "frame", bytearray()
                continue  # anything else between atoms (CR, LF, noise) is ignored
            if self.mode == "nmea":
                self.buf.append(b)
                if b == 0x0A:
                    out.append(("nmea", bytes(self.buf)))
                    self.mode = None
                elif len(self.buf) > self.MAX_NMEA:
                    out.append(("bad", "nmea too long"))
                    self.mode = None
            else:
                if b == 0:
                    try:
                        body = cobs_decode(bytes(self.buf))
                        if len(body) < 4 or crc16(body[:-2]) != struct.unpack("<H", body[-2:])[0]:
                            raise ValueError("crc")
                        out.append(("frame", body[0], body[1], body[2:-2]))
                    except ValueError as e:
                        out.append(("bad", "frame: %s" % e))
                    self.mode = None
                else:
                    self.buf.append(b)
                    if len(self.buf) > self.MAX_FRAME:
                        out.append(("bad", "frame too long"))
                        self.mode = None
        return out


# ---- field helpers ----
def deg(v: float) -> int:
    return int(round(v * 1e7))


def string(s: str, limit: int) -> bytes:
    raw = s.encode("utf-8")
    while len(raw) > limit:  # cut on a character boundary
        s = s[:-1]
        raw = s.encode("utf-8")
    return bytes([len(raw)]) + raw


ALT_UNKNOWN = -32768


def waypoint(wid: int, lat: float, lon: float, name: str, alt=None, radius_m: int = 0, symbol: int = 0, hidden=False, flags=None) -> bytes:
    """v1 waypoint record. flags (raw u8) overrides hidden when given."""
    fl = (1 if hidden else 0) if flags is None else flags
    return (struct.pack("<Iii", wid, deg(lat), deg(lon)) + struct.pack("<hHBB", ALT_UNKNOWN if alt is None else int(alt), radius_m, symbol, fl)
            + string(name, 24))


def waypoint2_body(wid: int, lat: float, lon: float, name: str, alt=None, radius_m: int = 0, symbol: int = 0, hidden=False, flags=None,
                   time: int = 0) -> bytes:
    """v1.1 wp2 body: the v1 record followed by time:u32 (UTC seconds since 1970, 0 = unknown)."""
    return waypoint(wid, lat, lon, name, alt, radius_m, symbol, hidden, flags) + struct.pack("<I", time)


def waypoint2(wid: int, lat: float, lon: float, name: str, alt=None, radius_m: int = 0, symbol: int = 0, hidden=False, flags=None,
              time: int = 0) -> bytes:
    """v1.1 wp2 record: len:u8 + body (WP_PUT2, WP_LIST2)."""
    body = waypoint2_body(wid, lat, lon, name, alt, radius_m, symbol, hidden, flags, time)
    return bytes([len(body)]) + body


def waypoint2_from(d: dict) -> bytes:
    """wp2 body of a decoded waypoint (the bytes the device hashes for STORE_DIGEST)."""
    return waypoint2_body(d["id"], d["lat"], d["lon"], d["name"], d["alt"], d["radius"], d["symbol"], flags=d["flags"], time=d.get("time") or 0)


def route_point(lat: float, lon: float, label: str = "", flags: int = 0) -> bytes:
    return struct.pack("<iiB", deg(lat), deg(lon), flags) + string(label, 12)


# ---- request builders: each returns the payload for frame(type, seq, payload) ----
def hello(client: str = "navlink-ref") -> bytes:
    return bytes([PROTO_VERSION]) + string(client, 24)


def wp_put(waypoints) -> bytes:
    return bytes([len(waypoints)]) + b"".join(waypoints)


def wp_put2(records) -> bytes:  # records made by waypoint2()
    return bytes([len(records)]) + b"".join(records)


def store_digest(which=None) -> bytes:
    """which: None = both (empty request), else bit 0 waypoints, bit 1 routes."""
    return b"" if which is None else bytes([which])


def rt_begin(rid: int, name: str, npoints: int, length_m: int = 0, loop=False, corridor_m: int = 0) -> bytes:
    return struct.pack("<IBHHI", rid, 1 if loop else 0, corridor_m, npoints, length_m) + string(name, 24)


def rt_points(start_index: int, points) -> bytes:
    return struct.pack("<HB", start_index, len(points)) + b"".join(points)


def rt_end(all_point_bytes: bytes) -> bytes:
    """CRC-32 (zlib) over the concatenated point records of all RT_POINTS frames, in order."""
    return struct.pack("<I", zlib.crc32(all_point_bytes) & 0xFFFFFFFF)


def nav_goto(wp_id: int) -> bytes:
    return bytes([0]) + struct.pack("<I", wp_id)


def nav_goto_here(lat: float, lon: float, name: str = "") -> bytes:  # temporary target, not stored
    return bytes([1]) + struct.pack("<ii", deg(lat), deg(lon)) + string(name, 24)


def nav_route(rid: int, reverse=False, start_mode: int = 0, start_index: int = 0) -> bytes:
    """start_mode: 0 first leg, 1 nearest leg to the current position, 2 leg start_index."""
    return struct.pack("<IBBH", rid, 1 if reverse else 0, start_mode, start_index)


NAV_STOP, NAV_PAUSE, NAV_RESUME, NAV_NEXT, NAV_PREV, NAV_RESTART, NAV_REVERSE = range(7)


def nav_ctrl(op: int) -> bytes:
    return bytes([op])


def decode_nav_state(p: bytes) -> dict:
    (flags, mode, rid, leg, legs, lat, lon, bearing, heading, dist_dm, xte_cm, remain_m, eta_s, speed) = struct.unpack("<BBIHHiiHHIiIIH", p)
    return dict(active=bool(flags & 1), paused=bool(flags & 2), gps_ok=bool(flags & 4), arrived=bool(flags & 8), off_route=bool(flags & 16),
                heading_valid=heading != 0xFFFF, mode=("none", "goto", "route")[mode], route_id=rid, leg=leg, legs=legs,
                target=(lat / 1e7, lon / 1e7), bearing=bearing / 100.0, heading=None if heading == 0xFFFF else heading / 100.0,
                distance_m=dist_dm / 10.0, xte_m=xte_cm / 100.0, remaining_m=remain_m, eta_s=None if eta_s == 0xFFFFFFFF else eta_s,
                speed_ms=speed / 100.0)


def encode_nav_state(**k) -> bytes:  # for tests and simulators
    flags = (1 if k.get("active") else 0) | (2 if k.get("paused") else 0) | (4 if k.get("gps_ok") else 0) | (8 if k.get("arrived") else 0) | (16 if k.get("off_route") else 0)
    mode = {"none": 0, "goto": 1, "route": 2}[k.get("mode", "none")]
    lat, lon = k.get("target", (0, 0))
    heading = 0xFFFF if k.get("heading") is None else int(round(k["heading"] * 100))
    eta = 0xFFFFFFFF if k.get("eta_s") is None else k["eta_s"]
    return struct.pack("<BBIHHiiHHIiIIH", flags, mode, k.get("route_id", 0), k.get("leg", 0), k.get("legs", 0), deg(lat), deg(lon),
                       int(round(k.get("bearing", 0) * 100)), heading, int(round(k.get("distance_m", 0) * 10)), int(round(k.get("xte_m", 0) * 100)),
                       k.get("remaining_m", 0), eta, int(round(k.get("speed_ms", 0) * 100)))


# ---- response decoders (body = payload after the status byte) ----
class Reader:
    def __init__(self, b):
        self.b, self.i = b, 0

    def take(self, fmt):
        v = struct.unpack_from("<" + fmt, self.b, self.i)
        self.i += struct.calcsize("<" + fmt)
        return v[0] if len(v) == 1 else v

    def str(self):
        n = self.take("B")
        v = self.b[self.i:self.i + n].decode("utf-8")
        self.i += n
        return v

    def left(self):
        return len(self.b) - self.i


def decode_hello(b: bytes) -> dict:
    r = Reader(b)
    d = dict(ver=r.take("B"), max_frame=r.take("H"), features=r.take("I"), max_wp=r.take("H"), max_rt=r.take("H"), max_pts=r.take("H"),
             wp_count=r.take("H"), rt_count=r.take("H"), store_rev=r.take("I"), free_bytes=r.take("I"))
    d["device_id"] = b[r.i:r.i + 8].hex()
    r.i += 8
    d["model"], d["fw"] = r.str(), r.str()
    return d


def decode_waypoint(r: Reader) -> dict:
    wid, lat, lon, alt, radius, symbol, flags = r.take("IiihHBB")
    return dict(id=wid, lat=lat / 1e7, lon=lon / 1e7, alt=None if alt == ALT_UNKNOWN else alt, radius=radius, symbol=symbol, flags=flags, name=r.str())


def decode_wp_list(b: bytes):
    r = Reader(b)
    total, count = r.take("H"), r.take("B")
    return total, [decode_waypoint(r) for _ in range(count)]


def decode_waypoint2(r: Reader) -> dict:
    """wp2: len:u8 + body; the fields this codec knows are read, anything after them is skipped."""
    n = r.take("B")
    if n > r.left():
        raise ValueError("wp2 record passes the end")
    sub = Reader(r.b[r.i:r.i + n])
    r.i += n
    d = decode_waypoint(sub)
    d["time"] = sub.take("I")
    return d


def decode_wp_list2(b: bytes):
    r = Reader(b)
    total, count = r.take("H"), r.take("B")
    return total, [decode_waypoint2(r) for _ in range(count)]


def decode_store_digest(b: bytes) -> dict:
    rev, wpc, rtc, wpd, rtd = struct.unpack_from("<IHHII", b)
    return dict(store_rev=rev, wp_count=wpc, rt_count=rtc, wp_digest=wpd, rt_digest=rtd)


def digest_waypoints(waypoints) -> int:
    """STORE_DIGEST waypoint value from decoded waypoints (WP_LIST2): sum of crc32(wp2 body), mod 2^32."""
    return sum(zlib.crc32(waypoint2_from(w)) for w in waypoints) & 0xFFFFFFFF


def digest_routes(routes) -> int:
    """STORE_DIGEST route value. routes: list of (entry from RT_LIST, [points from RT_GET])."""
    total = 0
    for e, pts in routes:
        rec = struct.pack("<IBHH", e["id"], e["flags"], e["corridor"], e["npoints"]) + string(e["name"], 24)
        rec += b"".join(route_point(p["lat"], p["lon"], p["label"], p["flags"]) for p in pts)
        total += zlib.crc32(rec)
    return total & 0xFFFFFFFF


def decode_route_entry(r: Reader) -> dict:
    rid, flags, corridor, npoints, length = r.take("I"), r.take("B"), r.take("H"), r.take("H"), r.take("I")
    return dict(id=rid, loop=bool(flags & 1), flags=flags, corridor=corridor, npoints=npoints, length_m=length, name=r.str())


def decode_rt_list(b: bytes):
    r = Reader(b)
    total, count = r.take("H"), r.take("B")
    return total, [decode_route_entry(r) for _ in range(count)]


def decode_route_point(r: Reader) -> dict:
    lat, lon, flags = r.take("i"), r.take("i"), r.take("B")
    return dict(lat=lat / 1e7, lon=lon / 1e7, announce=bool(flags & 1), must_reach=bool(flags & 2), flags=flags, label=r.str())


def decode_rt_get(b: bytes):
    r = Reader(b)
    npoints, start, count = r.take("H"), r.take("H"), r.take("B")
    return npoints, start, [decode_route_point(r) for _ in range(count)]


def rt_del(ids=(), everything=False) -> bytes:
    return bytes([1 if everything else 0, len(ids)]) + b"".join(struct.pack("<I", i) for i in ids)


def rt_list(start=0, count=0) -> bytes:
    return struct.pack("<HB", start, count)


def rt_get(rid: int, start=0, count=0) -> bytes:
    return struct.pack("<IHB", rid, start, count)


def trk_read(start: int, count: int = 0) -> bytes:
    return struct.pack("<IB", start, count)


def decode_trk_info(b: bytes) -> dict:
    r = Reader(b)
    return dict(count=r.take("I"), capacity=r.take("I"), enabled=bool(r.take("B") & 1), first_time=r.take("I") or None, last_time=r.take("I") or None)


def decode_trk_read(b: bytes):
    """-> (start, [point, ...]); a point is dict(lat, lon, time (unix s or None), alt (m or None), segment_start, damaged)."""
    r = Reader(b)
    start, n = r.take("I"), r.take("B")
    pts = []
    for _ in range(n):
        lat, lon, t, alt, fl = r.take("i"), r.take("i"), r.take("I"), r.take("h"), r.take("B")
        pts.append(dict(lat=lat / 1e7, lon=lon / 1e7, time=t or None, alt=None if alt == -32768 else alt,
                        segment_start=bool(fl & 1), damaged=bool(fl & 0x80)))
    return start, pts


def decode_cfg(b: bytes) -> dict:
    r = Reader(b)
    return {r.take("H"): r.take("i") for _ in range(r.take("B"))}


EVENT_NAMES = {1: "waypoint reached", 2: "route complete", 3: "off route", 4: "back on route", 5: "distance alert", 6: "navigation started",
               7: "navigation stopped", 8: "GPS lost", 9: "GPS recovered", 10: "store changed"}


def decode_event(p: bytes) -> dict:
    r = Reader(p)
    code, leg, value = r.take("B"), r.take("H"), r.take("i")
    return dict(code=code, text=EVENT_NAMES.get(code, "?"), leg=leg, value=value, name=r.str())


CFG_KEYS = {"radius": 1, "corridor": 2, "alert1": 3, "alert2": 4, "alert3": 5, "advance": 6, "minheading": 7}


def cfg_set(pairs: dict) -> bytes:
    return bytes([len(pairs)]) + b"".join(struct.pack("<Hi", k, v) for k, v in pairs.items())


def cfg_get(keys=()) -> bytes:
    return bytes([len(keys)]) + b"".join(struct.pack("<H", k) for k in keys)


def wp_del(ids=(), everything=False) -> bytes:
    return bytes([1 if everything else 0, len(ids)]) + b"".join(struct.pack("<I", i) for i in ids)


def wp_list(start=0, count=0) -> bytes:
    return struct.pack("<HB", start, count)


wp_list2 = wp_list  # same request layout


def stream_set(mask: int) -> bytes:
    return bytes([mask])


class Timeout(Exception):
    pass


class NavLinkError(Exception):
    def __init__(self, status, request):
        super().__init__("%s (%d) for request 0x%02X" % (STATUS.get(status, "?"), status, request))
        self.status, self.request = status, request


class Client:
    """Request / response on top of any transport with write(bytes) and read(timeout) -> bytes (b"" on timeout).
    Unsolicited NAV_STATE and EVENT frames are collected in .states and .events; NMEA lines in .nmea."""

    def __init__(self, transport, timeout=2.0, retries=3):
        self.t, self.timeout, self.retries = transport, timeout, retries
        self.parser, self.seq = StreamParser(), 0
        self.states, self.events, self.nmea, self.other = [], [], [], []

    def _absorb(self, data):
        got = []
        for e in self.parser.feed(data):
            if e[0] == "nmea":
                self.nmea.append(e[1])
            elif e[0] == "frame":
                _, t, seq, payload = e
                if t == NAV_STATE:
                    self.states.append(decode_nav_state(payload))
                elif t == EVENT:
                    self.events.append(decode_event(payload))
                else:
                    got.append((t, seq, payload))
        return got

    def read_track(self, progress=None):
        """All points of the device's track log, oldest first (damaged records are dropped). -> (info, points)"""
        info = decode_trk_info(self.request(TRK_INFO)[1])
        pts, pos = [], 0
        while pos < info["count"]:
            start, chunk = decode_trk_read(self.request(TRK_READ, trk_read(pos, 0))[1])
            if start != pos or not chunk:
                break
            pts += chunk
            pos += len(chunk)
            if progress:
                progress(pos, info["count"])
        return info, [p for p in pts if not p["damaged"]]

    def features(self):
        """HELLO features of the device: from the last HELLO this client sent, or a HELLO now (which resets STREAM_SET)."""
        if getattr(self, "_features", None) is None:
            self._features = decode_hello(self.request(HELLO, hello("navlink-ref"))[1])["features"]
        return self._features

    def waypoints(self):
        """Every waypoint; with "time" when the device has feature bit 8 (WP_LIST2), otherwise from WP_LIST (time None)."""
        v2 = bool(self.features() & F_WP_EXT)
        out, start = [], 0
        while True:
            body = self.request(WP_LIST2 if v2 else WP_LIST, wp_list(start, 0))[1]
            total, page = (decode_wp_list2 if v2 else decode_wp_list)(body)
            if not page:
                break
            out += page
            start += len(page)
        if not v2:
            for w in out:
                w["time"] = None
        return out

    def routes(self):
        """Every route as (entry, points)."""
        entries, start = [], 0
        while True:
            total, page = decode_rt_list(self.request(RT_LIST, rt_list(start, 0))[1])
            if not page:
                break
            entries += page
            start += len(page)
        out = []
        for e in entries:
            pts = []
            while len(pts) < e["npoints"]:
                _, _, chunk = decode_rt_get(self.request(RT_GET, rt_get(e["id"], len(pts), 0))[1])
                if not chunk:
                    break
                pts += chunk
            out.append((e, pts))
        return out

    def put_waypoints(self, records, v2):
        """records: waypoint2() records when v2, else waypoint() records; sent in as few WP_PUT(2) frames as fit."""
        batch, size = [], 1
        for r in records + [None]:
            if r is None or (batch and size + len(r) > MAX_PAYLOAD):
                if batch:
                    self.request(WP_PUT2 if v2 else WP_PUT, wp_put(batch))
                batch, size = [], 1
            if r is not None:
                batch.append(r)
                size += len(r)

    def upload_route(self, rid, name, points, loop=False, corridor_m=0, max_chunk=None):
        """points: list of route_point() records. Returns (length_m, store_rev). Resumes from the device's next_expected."""
        import struct as st
        self.request(RT_BEGIN, rt_begin(rid, name, len(points), 0, loop, corridor_m))
        limit = MAX_PAYLOAD - 3          # start:u16, count:u8
        sent, wire = 0, b""
        while sent < len(points):
            chunk, size = [], 0
            while sent + len(chunk) < len(points) and len(chunk) < (max_chunk or 24) and size + len(points[sent + len(chunk)]) <= limit:
                size += len(points[sent + len(chunk)])
                chunk.append(points[sent + len(chunk)])
            status, body = self.request(RT_POINTS, rt_points(sent, chunk), check=False)
            nxt = st.unpack("<H", body[:2])[0] if len(body) >= 2 else None
            if status == S_OK and nxt == sent + len(chunk):
                wire += b"".join(chunk)
                sent = nxt
            elif status == S_BAD_STATE and nxt is not None and nxt < sent:
                raise NavLinkError(status, RT_POINTS)   # the device lost points: the caller restarts the upload
            else:
                raise NavLinkError(status, RT_POINTS)
        _, body = self.request(RT_END, rt_end(wire))
        return st.unpack("<II", body)

    def pump(self, seconds=0.0):
        """Read for a while and absorb whatever arrives (notifications)."""
        import time
        end = time.time() + seconds
        while True:
            self._absorb(self.t.read(max(0.0, min(0.05, end - time.time()))))
            if time.time() >= end:
                return

    def request(self, mtype, payload=b"", check=True):
        import time
        self.seq = (self.seq + 1) & 0xFF
        seq = self.seq
        for _ in range(self.retries):
            self.t.write(frame(mtype, seq, payload))
            end = time.time() + self.timeout
            while time.time() < end:
                for t, s, p in self._absorb(self.t.read(0.05)):
                    if t == (mtype | 0x80) and s == seq:
                        if mtype == HELLO and len(p) >= 8 and p[0] == S_OK:
                            self._features = struct.unpack_from("<I", p, 4)[0]   # remembered for features()
                        if check and p[0] != 0:
                            raise NavLinkError(p[0], mtype)
                        return p[0], p[1:]
                    self.other.append((t, s, p))
        raise Timeout("no response to 0x%02X" % mtype)

