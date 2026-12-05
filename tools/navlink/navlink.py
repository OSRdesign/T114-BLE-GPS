"""NavLink reference codec (see docs/NAVLINK.md). Host side, pure Python, no dependencies.

Framing:   0xC0 | COBS(type, seq, payload, crc16le) | 0x00
Integers:  little endian. Strings: u8 length + UTF-8.
Coordinates: int32, degrees * 1e7 (same unit as the BLE Location and Speed characteristic).
"""
import struct, zlib

PROTO_VERSION = 1
SOF = 0xC0

# ---- message types (host -> device; the response is type | 0x80) ----
HELLO, PING, STREAM_SET = 0x01, 0x02, 0x03
WP_PUT, WP_DEL, WP_LIST = 0x10, 0x11, 0x12
RT_BEGIN, RT_POINTS, RT_END, RT_ABORT, RT_DEL, RT_LIST, RT_GET = 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26
NAV_GOTO, NAV_ROUTE, NAV_CTRL, NAV_STATE_GET = 0x30, 0x31, 0x32, 0x33
CFG_SET, CFG_GET = 0x50, 0x51
# device -> host, unsolicited (no response)
NAV_STATE, EVENT = 0x40, 0x41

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


def waypoint(wid: int, lat: float, lon: float, name: str, alt=None, radius_m: int = 0, symbol: int = 0, hidden=False) -> bytes:
    return (struct.pack("<Iii", wid, deg(lat), deg(lon)) + struct.pack("<hHBB", ALT_UNKNOWN if alt is None else int(alt), radius_m, symbol, 1 if hidden else 0)
            + string(name, 24))


def route_point(lat: float, lon: float, label: str = "", flags: int = 0) -> bytes:
    return struct.pack("<iiB", deg(lat), deg(lon), flags) + string(label, 12)


# ---- request builders: each returns the payload for frame(type, seq, payload) ----
def hello(client: str = "navlink-ref") -> bytes:
    return bytes([PROTO_VERSION]) + string(client, 24)


def wp_put(waypoints) -> bytes:
    return bytes([len(waypoints)]) + b"".join(waypoints)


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


NAV_STOP, NAV_PAUSE, NAV_RESUME, NAV_NEXT, NAV_PREV, NAV_RESTART = range(6)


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
