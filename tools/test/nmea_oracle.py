"""Independent checks of the NMEA sentences (lib/navlink/navnmea.cpp) and the UTC arithmetic (lib/navlink/lnsnav.cpp).

The C++ side is driven through `nav_test nmea key=value ...` and `nav_test utc y m d h mi s seconds`; this file
re-derives the expected output with separate code (integer minutes, Python formatting, unicodedata, datetime).
"""
import datetime
import math
import random
import subprocess
import sys
import unicodedata

RESERVED = ",*^!~$\\"


def py_id(name, max_len):
    """UTF-8 name -> NMEA identifier."""
    out = ""
    for ch in name:
        if ord(ch) < 0x80:
            o = ch
        elif ch == "œ":
            o = "oe"
        elif ch == "Œ":
            o = "OE"
        elif ord(ch) < 0x250 and unicodedata.normalize("NFD", ch)[0].isascii():
            o = unicodedata.normalize("NFD", ch)[0]
        else:
            o = "_"
        for c in o:
            if len(out) >= max_len:
                return out
            if c == " " or ord(c) < 0x21 or ord(c) > 0x7E or c in RESERVED:
                c = "_"
            out += c
    return out


def py_coord(deg, lat):
    m4 = int(abs(deg) * 600000.0 + 0.5)  # minutes x 10000, integer so a carry into the degrees is exact
    d, rem = divmod(m4, 600000)
    hemi = ("S" if deg < 0 else "N") if lat else ("W" if deg < 0 else "E")
    fmt = "%02d%02d.%04d,%s" if lat else "%03d%02d.%04d,%s"
    return fmt % (d, rem // 10000, rem % 10000, hemi)


def py_sentence(body):
    cs = 0
    for c in body:
        cs ^= ord(c)
    return "$%s*%02X\r\n" % (body, cs)


def py_nmea(a):
    if a["paused"]:
        return ""
    ok = a["fix"] and a["gps"]
    on_leg = a["mode"] == 2 and a["leg"] > 0
    dest_src = a["label"] if a["mode"] == 2 and a["label"] else a["name"]
    if a["mode"] == 2 and not a["label"]:
        dest_src = "WP%d" % (a["leg"] + 1)
    lat, lon = py_coord(a["lat"], True), py_coord(a["lon"], False)
    xt_part, xt_nm = ",", 0.0
    if ok and on_leg:
        xt_nm = min(abs(a["xte"]) / 100.0 / 1852.0, 9.99)
        xt_part = "%.2f,%s" % (xt_nm, "L" if a["xte"] > 0 else "R")
    for max_id in range(12, 2, -1):
        dest = py_id(dest_src, max_id) or "TARGET"
        orig = py_id(a["prev"] if a["mode"] == 2 else "", max_id)
        rest = ",,"
        if ok:
            rng = min(a["dist"] / 10.0 / 1852.0, 9999.99)
            vmg = ""
            if a["hdg"] >= 0:
                vmg = "%.1f" % (a["spd"] * math.cos(math.radians(a["brg"] - a["hdg"])) * 1.943844)
            rest = "%.2f,%.1f,%s" % (rng, a["brg"], vmg)
        body = "GPRMB,%s,%s,%s,%s,%s,%s,%s,%s,%s" % ("A" if ok else "V", xt_part, orig, dest, lat, lon, rest,
                                                      "A" if a["arrived"] else "V", "A" if ok else "N")
        if len(body) + 6 > 82:
            continue
        out = py_sentence("GPWPL,%s,%s,%s" % (lat, lon, dest)) + py_sentence(body)
        if ok and on_leg:
            out += py_sentence("GPXTE,A,A,%.2f,%s,N,A" % (xt_nm, "L" if a["xte"] > 0 else "R"))
        return out
    return ""


def run(nav_test):
    rnd = random.Random(77)
    alphabet = ("abcXYZ019 -_.,*!^$~" + "àéèêëçôöüñœÉÇ" + "\U0001F3AD")
    for case in range(400):
        a = dict(
            lat=rnd.uniform(-89.9999, 89.9999), lon=rnd.uniform(-179.9999, 179.9999), brg=rnd.uniform(0, 359.99),
            hdg=rnd.choice([-1, rnd.uniform(0, 359.9)]), spd=rnd.uniform(0, 30),
            dist=rnd.choice([rnd.randrange(0, 5000), rnd.randrange(0, 10 ** 9)]),
            xte=rnd.choice([0, rnd.randrange(-10 ** 6, 10 ** 6), rnd.randrange(-300, 300)]),
            leg=rnd.randrange(0, 6), legs=6, mode=rnd.choice([1, 2]), arrived=rnd.random() < 0.2,
            gps=rnd.random() < 0.85, fix=rnd.random() < 0.9, paused=rnd.random() < 0.1)
        if case % 7 == 0:  # near a minute boundary: 59.99999 minutes must carry into the degrees
            a["lat"] = rnd.randrange(0, 89) + 59.99999 / 60.0 * rnd.choice([1, -1])
        raw = {k: "".join(rnd.choice(alphabet) for _ in range(rnd.randrange(0, 14 if k == "name" else 9))) for k in ("name", "label", "prev")}
        caps = {"name": 24, "label": 12, "prev": 12}
        bytes_ = {k: raw[k].encode("utf-8")[:caps[k]] for k in raw}  # the device keeps whole bytes, possibly cutting a character
        for k in raw:
            a[k] = bytes_[k].decode("utf-8", "replace")
        args = ["%s=%.9f" % (k, a[k]) if isinstance(a[k], float) else "%s=%d" % (k, int(a[k]))
                for k in ("lat", "lon", "brg", "hdg", "spd", "dist", "xte", "leg", "legs", "mode", "arrived", "gps", "fix", "paused")]
        args += ["%shex=%s" % (k, bytes_[k].hex()) for k in raw]
        got = subprocess.check_output([nav_test, "nmea"] + args).decode("ascii", "replace").replace("\r\r\n", "\r\n")  # Windows text mode turns LF into CR LF
        want = py_nmea(a)
        if got != want:
            print("NMEA mismatch", args, "\n got ", repr(got), "\n want", repr(want))
            sys.exit(1)
        for line in got.split("\r\n")[:-1]:
            assert len(line) + 2 <= 82 and all(32 <= ord(c) < 127 for c in line), line
    print("NMEA output matches the independent formatter (400 cases)")

    for _ in range(300):
        t = datetime.datetime(rnd.randrange(2000, 2100), rnd.randrange(1, 13), rnd.randrange(1, 28),
                              rnd.randrange(24), rnd.randrange(60), rnd.randrange(60))
        secs = rnd.choice([rnd.randrange(0, 100), rnd.randrange(0, 4 * 10 ** 6), rnd.randrange(0, 4 * 10 ** 9)])
        want = t + datetime.timedelta(seconds=secs)
        got = subprocess.check_output([nav_test, "utc", str(t.year), str(t.month), str(t.day), str(t.hour),
                                       str(t.minute), str(t.second), str(secs)], text=True).split()
        assert [int(x) for x in got] == [want.year, want.month, want.day, want.hour, want.minute, want.second], (t, secs, got, want)
    print("UTC arithmetic matches datetime (300 cases)")
