"""Tests for the NavLink reference codec: python tools/test/navlink_test.py"""
import os, random, struct, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "navlink"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import navlink as n

# CRC and COBS known answers
assert n.crc16(b"123456789") == 0x29B1
for raw, enc in [("00", "0101"), ("0000", "010101"), ("11220033", "0311220233"), ("11223344", "0511223344"), ("11000000", "0211010101")]:
    assert n.cobs_encode(bytes.fromhex(raw)).hex() == enc, raw
    assert n.cobs_decode(bytes.fromhex(enc)).hex() == raw
assert n.cobs_encode(bytes(range(1, 255)))[0] == 0xFF          # a full 254 byte block
rng = random.Random(1)
for ln in [0, 1, 253, 254, 255, 256, 508, 1000]:
    for fill in ("rand", "nozero", "zero"):
        d = bytes(rng.randrange(256) if fill == "rand" else rng.randrange(1, 256) if fill == "nozero" else 0 for _ in range(ln))
        e = n.cobs_encode(d)
        assert 0 not in e and n.cobs_decode(e) == d, (ln, fill)

# frames: round trip, byte-by-byte feeding, interleaved with NMEA, corruption
def sentence(body: bytes) -> bytes:
    x = 0
    for c in body:
        x ^= c
    return b"$" + body + b"*%02X" % x + bytes([13, 10])


nmea = sentence(b"GNGGA,232601.000,4851.4260,N,00217.5080,E,1,10,1.1,36.0,M,,M,,")
good = [(n.HELLO, 1, n.hello("t")), (n.WP_PUT, 2, n.wp_put([n.waypoint(7, 48.8584, 2.2945, "Tour Eiffel", alt=35, radius_m=30)])),
        (n.NAV_GOTO, 3, n.nav_goto(7)), (n.PING, 255, b"")]
stream = nmea + b"".join(n.frame(*m) + nmea for m in good)
p = n.StreamParser()
events = []
for byte in stream:  # worst case fragmentation
    events += p.feed(bytes([byte]))
assert [e[0] for e in events].count("nmea") == 5 and not any(e[0] == "bad" for e in events), events
frames = [e for e in events if e[0] == "frame"]
assert [(f[1], f[2], f[3]) for f in frames] == good
bad = bytearray(n.frame(n.PING, 9, b"abc")); bad[3] ^= 0x10
ev = n.StreamParser().feed(bytes(bad) + n.frame(n.PING, 10))
assert ev[0][0] == "bad" and ev[1][0] == "frame" and ev[1][2] == 10   # a bad frame never blocks the next one
big = n.frame(n.RT_POINTS, 4, bytes(rng.randrange(256) for _ in range(900)))
assert n.StreamParser().feed(big)[0][0] == "frame"
assert n.StreamParser().feed(b"\xC0" + b"\x01" * 3000 + b"\x00")[0][0] == "bad"   # runaway frame is dropped
junk = bytes(rng.randrange(256) for _ in range(20000))
n.StreamParser().feed(junk)                                                           # must never raise
assert n.nmea_checksum_ok(nmea) and not n.nmea_checksum_ok(nmea.replace(b"36.0", b"36.1"))

# nav state record
st = dict(active=True, gps_ok=True, mode="route", route_id=5, leg=2, legs=9, target=(48.8584, 2.2945), bearing=123.45, heading=118.0,
          distance_m=412.3, xte_m=-7.5, remaining_m=3100, eta_s=1800, speed_ms=1.4)
raw = n.encode_nav_state(**st)
assert len(raw) == 40, len(raw)
d = n.decode_nav_state(raw)
assert d["mode"] == "route" and abs(d["bearing"] - 123.45) < 1e-9 and d["xte_m"] == -7.5 and d["eta_s"] == 1800 and d["heading_valid"]
assert n.decode_nav_state(n.encode_nav_state(mode="goto"))["heading"] is None

# strings are cut on a character boundary
assert n.string("é" * 20, 24) == bytes([24]) + "é".encode() * 12

# response vectors made from the firmware's own code (docs/navlink-vectors.json): CRC, COBS, layouts (no compiler needed)
import json
import navlink_vectors  # tools/test/navlink_vectors.py; `python tools/test/navlink_vectors.py` regenerates them from the C++ code and compares
with open(navlink_vectors.OUT, encoding="utf-8") as f:
    navlink_vectors.check_file(json.load(f))

print("navlink tests passed")
