"""NavLink v1 and v1.1 response byte vectors for client developers (no device needed to USE them, a host build to MAKE them).

  python tools/test/navlink_vectors.py            regenerate and compare with docs/navlink-vectors.json, then check the file
  python tools/test/navlink_vectors.py --write    regenerate docs/navlink-vectors.json
  python tools/test/navlink_vectors.py --check    only check the committed file (CRC, COBS, layouts), no compiler needed

Generation: the real device-side server (lib/navlink/navlink.cpp, tools/test/navlink_sim.cpp, built with the firmware's
NAVLINK_MAX_WP=128 / NAVLINK_MAX_RT=16) is fed the requests below over pipes in a fixed order; every response frame is
recorded as the C++ encoder wrote it. Set NAVLINK_SIM to a built simulator to skip the build (zig is needed otherwise).
The reference codec (tools/navlink/navlink.py) then decodes every vector independently, which cross-checks both sides.
"""
import json, os, queue, struct, subprocess, sys, tempfile, threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools", "navlink"))
import navlink as n

OUT = os.path.join(ROOT, "docs", "navlink-vectors.json")
STORE_CAP = "159744"  # NAVLINK_SIM_CAP: 156 KB, the state limit of the device (free_bytes in HELLO follows from it)
TEST_ADVANCE, TEST_SET_FIX = 0x7E, 0x7F  # test-only simulator frames, not part of NavLink


def build_sim():
    exe = os.environ.get("NAVLINK_SIM")
    if exe:
        return exe
    out = os.path.join(tempfile.mkdtemp(prefix="navvec-"), "navlink_sim" + (".exe" if os.name == "nt" else ""))
    libs = [os.path.join(ROOT, "lib", "navcore", "nav.cpp")] + [os.path.join(ROOT, "lib", "navlink", f + ".cpp") for f in ("navlink", "nmeain", "navnmea", "lnsnav", "tracklog")]
    subprocess.check_call(["zig", "c++", "-std=c++17", "-O1", "-DNAVLINK_MAX_WP=128", "-DNAVLINK_MAX_RT=16", "-I", os.path.join(ROOT, "lib", "navcore"),
                           "-I", os.path.join(ROOT, "lib", "navlink"), os.path.join(HERE, "navlink_sim.cpp")] + libs + ["-o", out])
    return out


class Sim:
    def __init__(self, exe):
        env = dict(os.environ, NAVLINK_SIM_CAP=STORE_CAP)
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0, env=env)
        self.q = queue.Queue()
        threading.Thread(target=self._pump, daemon=True).start()
        self.parser = n.StreamParser()

    def _pump(self):
        while True:
            b = self.p.stdout.read(1)
            if not b:
                return
            self.q.put(b)

    def call(self, mtype, seq, payload=b""):
        """Send one request; return (response frame bytes or None, unsolicited frames). A PING behind it marks the end of the output."""
        sentinel = 0xEE
        self.p.stdin.write(n.frame(mtype, seq, payload) + n.frame(n.PING, sentinel))
        self.p.stdin.flush()
        resp, other = None, []
        buf = b""
        while True:
            buf += self.q.get(timeout=20)
            if buf[-1:] != b"\x00":
                continue
            for ev in self.parser.feed(buf):
                assert ev[0] == "frame", ev
                _, t, s, pl = ev
                if t == n.PING | 0x80 and s == sentinel:
                    return resp, other
                raw = n.frame(t, s, pl)
                if t == mtype | 0x80 and s == seq and resp is None:
                    resp = raw
                else:
                    other.append(raw)
            buf = b""

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=5)


def unframe(raw):
    """Frame bytes -> (type, seq, payload, decoded body incl. crc)."""
    assert raw[0] == 0xC0 and raw[-1] == 0
    body = n.cobs_decode(raw[1:-1])
    assert n.crc16(body[:-2]) == struct.unpack("<H", body[-2:])[0]
    return body[0], body[1], body[2:-2], body


def entry(name, what, request_raw, response_raw, decoded=None, note=None):
    rt, rs, rp, rb = unframe(request_raw)
    t, s, p, body = unframe(response_raw)
    e = {"name": name, "what": what,
         "request": {"type": rt, "seq": rs, "payload": rp.hex(), "body": rb.hex(), "framed": request_raw.hex()},
         "response": {"type": t, "seq": s, "status": p[0] if t & 0x80 else None, "payload": p.hex(), "body": body.hex(), "framed": response_raw.hex()}}
    if decoded is not None:
        e["decoded"] = decoded
    if note:
        e["note"] = note
    return e


def run():
    sim = Sim(build_sim())
    V = []
    seq = [0]

    def req(name, what, mtype, payload=b"", decode=None, note=None, record=True):
        seq[0] += 1
        raw_req = n.frame(mtype, seq[0], payload)
        resp, other = sim.call(mtype, seq[0], payload)
        assert resp is not None, name
        if record:
            _, _, p, _ = unframe(resp)
            V.append(entry(name, what, raw_req, resp, decode(p[1:]) if decode and p[0] == 0 else None, note))
        return resp, other

    # 1. empty device
    req("hello_empty", "HELLO on a device with no waypoints, routes or track", n.HELLO, n.hello("vectors"), lambda b: n.decode_hello(b),
        "device_id, model and fw are simulator values; a real device sends its FICR id, model T114 and fw such as 0.11.0. features 0x35f = waypoints, routes, nav, events, track log, config, "
        "bit 8 waypoint time (WP_PUT2 / WP_LIST2) and bit 9 STORE_DIGEST (0.10.0 sends 0x5f; bit 7 LNS output and bit 5 compass are not advertised)")

    # 2. waypoints: a host waypoint and a device mark, UTF-8 name
    wps = [n.waypoint(7, 48.8584, 2.2945, "Tour Eiffel", alt=35, radius_m=30), n.waypoint(0x80000001, 48.8606, 2.3376, "Café Mark", symbol=3)]
    req("wp_put_two", "WP_PUT of two waypoints (second has bit 31 set: made on the device, symbol 3, altitude unknown)", n.WP_PUT, n.wp_put(wps))
    req("wp_list", "WP_LIST start 0, max 0 (all that fit)", n.WP_LIST, n.wp_list(0, 0), lambda b: dict(zip(("total", "waypoints"), n.decode_wp_list(b))))

    # 3. a route
    pts = [(48.8584, 2.2945, "Start", 1), (48.8606, 2.3376, "Louvre", 1), (48.8530, 2.3499, "Notre-Dame", 0)]
    pb = [n.route_point(a, b, lab, fl) for a, b, lab, fl in pts]
    req("rt_begin", "RT_BEGIN id 0x1234, 3 points, name 'Paris walk'", n.RT_BEGIN, n.rt_begin(0x1234, "Paris walk", 3))
    req("rt_points", "RT_POINTS start 0, 3 points", n.RT_POINTS, n.rt_points(0, pb), lambda b: dict(next_expected=struct.unpack("<H", b)[0]))
    req("rt_end", "RT_END with the zlib CRC-32 of the point records", n.RT_END, n.rt_end(b"".join(pb)), lambda b: dict(zip(("length_m", "store_rev"), struct.unpack("<II", b))))
    req("rt_list", "RT_LIST start 0, max 0", n.RT_LIST, n.rt_list(0, 0), lambda b: dict(zip(("total", "routes"), n.decode_rt_list(b))))
    req("rt_get", "RT_GET id 0x1234, start 0, max 0", n.RT_GET, n.rt_get(0x1234, 0, 0), lambda b: dict(zip(("npoints", "start", "points"), n.decode_rt_get(b))))

    # 4. track log: three fixes about 70 m apart, moving east (the recorder keeps the first and every point after 10 m)
    def fix(lat, lon, speed=1.5, course=90.0, hdop=1.0):
        sim.call(TEST_SET_FIX, 0, struct.pack("<BiiHHB", 1, n.deg(lat), n.deg(lon), int(speed * 100), int(course * 100), int(hdop * 10)))

    for lon in (2.2940, 2.2950, 2.2960):
        fix(48.8584, lon)
        sim.call(TEST_ADVANCE, 0, struct.pack("<I", 1000))
    req("trk_info", "TRK_INFO after three logged points (times are the simulator's virtual UTC clock)", n.TRK_INFO, b"", lambda b: n.decode_trk_info(b))
    req("trk_read", "TRK_READ start 0, max 0 (up to 15 points; the first point starts a segment, flag bit 0)", n.TRK_READ, n.trk_read(0, 0), lambda b: dict(zip(("start", "points"), n.decode_trk_read(b))))

    # 5. navigation: go to waypoint 7 from a fix 500 m away, then the state as response and as unsolicited frame
    fix(48.8584, 2.2870, speed=1.4, course=80.0)
    req("nav_goto", "NAV_GOTO stored waypoint 7", n.NAV_GOTO, n.nav_goto(7))
    req("stream_set_nav", "STREAM_SET mask 1 (NAV_STATE once a second while navigating)", n.STREAM_SET, n.stream_set(1))
    sim.call(TEST_ADVANCE, 0, struct.pack("<I", 100))
    resp, other = req("nav_state_get", "NAV_STATE_GET", n.NAV_STATE_GET, b"", lambda b: n.decode_nav_state(b))
    _, other = sim.call(TEST_ADVANCE, 0, struct.pack("<I", 1000))
    unsolicited = [f for f in other if unframe(f)[0] == 0x40]
    assert unsolicited, "no NAV_STATE frame"
    t, s, p, body = unframe(unsolicited[0])
    V.append({"name": "nav_state_event", "what": "NAV_STATE sent by the device on its own (type 0x40, its running seq, no status byte), STREAM_SET mask 1",
              "response": {"type": t, "seq": s, "status": None, "payload": p.hex(), "body": body.hex(), "framed": unsolicited[0].hex()},
              "decoded": n.decode_nav_state(p),
              "note": "no request: the frame is a device to host event, the payload is the 40 byte nav state record of section 5.4"})

    # 6. errors
    req("err_not_found", "RT_GET of an unknown route id -> NOT_FOUND (4)", n.RT_GET, n.rt_get(0x7777, 0, 0))
    req("err_unknown_type", "type 0x04 is not defined -> UNKNOWN_TYPE (1)", 0x04, b"")
    req("err_malformed", "WP_PUT with count 0 -> MALFORMED (2)", n.WP_PUT, b"\x00")
    req("err_bad_param", "WP_PUT with latitude 91 degrees -> BAD_PARAM (3)", n.WP_PUT, n.wp_put([n.waypoint(9, 91.0, 2.0, "Bad")]))
    req("hello_populated", "HELLO after the steps above: 2 waypoints, 1 route, store_rev counts the changes", n.HELLO, n.hello("vectors"), lambda b: n.decode_hello(b))

    # 7. FULL: fill the 128 waypoint store, the next put is refused
    nextid = 1000
    while True:  # one waypoint per request until the store refuses
        resp, _ = sim.call(n.WP_PUT, 200, n.wp_put([n.waypoint(nextid, 10.0, 10.0, "w%d" % (nextid - 1000))]))
        if unframe(resp)[2][0] != 0:
            break
        nextid += 1
        assert nextid < 2000
    assert nextid == 1000 + 126, nextid  # 128 - the 2 waypoints from step 2
    seq[0] += 1
    one = n.wp_put([n.waypoint(5000, 10.0, 10.0, "extra")])
    resp, _ = sim.call(n.WP_PUT, seq[0], one)
    V.append(entry("err_full", "WP_PUT of a waypoint when the 128 waypoint store is full -> FULL (6); the store was filled with ids 1000.. first", n.frame(n.WP_PUT, seq[0], one), resp))

    # 8. v1.1 (firmware 0.11, feature bits 8 and 9): waypoint time, STORE_DIGEST. The store is emptied first (route 0x1234 stays).
    req("wp_del_all", "WP_DEL mode 1 (all)", n.WP_DEL, n.wp_del(everything=True), record=False)
    T0 = 1767225600  # 2026-01-01 00:00 UTC
    w2 = [n.waypoint2(7, 48.8584, 2.2945, "Tour Eiffel", alt=35, radius_m=30, symbol=1, time=T0),
          n.waypoint2(0x80000001, 48.8606, 2.3376, "Café Mark", symbol=15)]
    req("wp_put2_two", "WP_PUT2 of two wp2 records: id 7 with time 2026-01-01 00:00 UTC and symbol 1 (flag), a device style id with time 0 (unknown) and symbol 15 (shelter)",
        n.WP_PUT2, n.wp_put2(w2), lambda b: dict(stored=b[0]))
    req("wp_list2", "WP_LIST2 start 0, max 0: wp2 records (len, v1 record, time)", n.WP_LIST2, n.wp_list2(0, 0), lambda b: dict(zip(("total", "waypoints"), n.decode_wp_list2(b))))
    req("wp_list2_page", "WP_LIST2 start 1, max 1", n.WP_LIST2, n.wp_list2(1, 1), lambda b: dict(zip(("total", "waypoints"), n.decode_wp_list2(b))))
    req("wp_list_after_put2", "v1 WP_LIST of the same store: the v1 layout, no time", n.WP_LIST, n.wp_list(0, 0), lambda b: dict(zip(("total", "waypoints"), n.decode_wp_list(b))))
    req("wp_put_keeps_time", "v1 WP_PUT on id 7 (moved, renamed): a v1 record has no time, the stored time is kept", n.WP_PUT,
        n.wp_put([n.waypoint(7, 48.8583, 2.2944, "Eiffel", alt=35, radius_m=30, symbol=1)]))
    req("wp_list2_after_put", "WP_LIST2 after that v1 WP_PUT: id 7 still has its time", n.WP_LIST2, n.wp_list2(0, 0), lambda b: dict(zip(("total", "waypoints"), n.decode_wp_list2(b))))
    dec = lambda b: n.decode_store_digest(b)
    req("store_digest", "STORE_DIGEST with an empty request (waypoints and routes)", n.STORE_DIGEST, n.store_digest(), dec,
        "wp_digest = sum mod 2^32 of zlib crc32 of each wp2 body (time included); rt_digest = the same over each route header (id, flags, corridor, npoints, name) followed by its points as RT_GET sends them")
    req("store_digest_wp", "STORE_DIGEST which 1 (waypoints only; rt_digest 0)", n.STORE_DIGEST, n.store_digest(1), dec)
    req("store_digest_rt", "STORE_DIGEST which 2 (routes only; wp_digest 0)", n.STORE_DIGEST, n.store_digest(2), dec)
    short = bytearray(n.waypoint2(9, 1.0, 1.0, "Short", time=T0))
    short[0] -= 4
    req("err_wp_put2_short", "WP_PUT2 with a wp2 len that ends before the time -> MALFORMED (2)", n.WP_PUT2, bytes([1]) + bytes(short))
    req("err_digest_bad_param", "STORE_DIGEST which 4 (undefined bit) -> BAD_PARAM (3)", n.STORE_DIGEST, n.store_digest(4))
    sim.close()
    return V


def document(V):
    return {
        "about": "NavLink v1 and v1.1 byte vectors (docs/NAVLINK.md section 5.6a; v1.1 entries from wp_put2_two on). All integers little endian. framed = 0xC0 + COBS(body) + 0x00; "
                 "body = type, seq, payload, crc16 (low byte first); payload of a response = status byte + body. Responses are device output, requests are what produced them.",
        "produced_by": "tools/test/navlink_vectors.py: the real C++ server (lib/navlink, built with NAVLINK_MAX_WP=128, NAVLINK_MAX_RT=16, state limit 159744) driven by the requests in order through tools/test/navlink_sim.cpp; "
                       "decoded fields come from the independent Python reference codec. Not captured from a physical device. Entries depend on the ones before them (order matters).",
        "firmware": "0.11.0 (v1 frozen, v1.1 additions)",
        "simulator_values": "device_id a0a1a2a3a4a5a6a7, model sim, fw test; free_bytes follows from the 159744 byte limit; times use a virtual clock starting at 1700000000",
        "vectors": V,
    }


def check_file(doc):
    """Independent checks of a vector file: CRC, COBS, frame shape and layouts."""
    for v in doc["vectors"]:
        for side in ("request", "response"):
            if side not in v:
                continue
            f = v[side]
            raw = bytes.fromhex(f["framed"])
            t, s, p, body = unframe(raw)
            assert (t, s, p.hex(), body.hex()) == (f["type"], f["seq"], f["payload"], f["body"]), v["name"]
            assert len(body) <= 240 and 0 not in raw[1:-1], v["name"]
            if side == "response" and t & 0x80:
                assert f["status"] == p[0], v["name"]
                assert t & 0x7F == v["request"]["type"] and s == v["request"]["seq"], v["name"]
    by = {v["name"]: v for v in doc["vectors"]}
    b = lambda name: bytes.fromhex(by[name]["response"]["payload"])[1:]
    h = n.decode_hello(b("hello_empty"))
    assert h["ver"] == 1 and h["max_frame"] == 240 and h["max_wp"] == 128 and h["max_rt"] == 16 and h["max_pts"] == 1000 and h["wp_count"] == 0
    assert n.decode_hello(b("hello_populated"))["wp_count"] == 2
    total, wl = n.decode_wp_list(b("wp_list"))
    assert total == 2 and wl[0]["name"] == "Tour Eiffel" and wl[1]["id"] == 0x80000001 and wl[1]["name"] == "Café Mark"
    total, rl = n.decode_rt_list(b("rt_list"))
    assert total == 1 and rl[0]["id"] == 0x1234 and rl[0]["npoints"] == 3
    npts, start, rp = n.decode_rt_get(b("rt_get"))
    assert (npts, start, len(rp)) == (3, 0, 3) and rp[1]["label"] == "Louvre"
    start, tp = n.decode_trk_read(b("trk_read"))
    assert start == 0 and len(tp) == 3 and tp[0]["segment_start"] and not tp[1]["segment_start"]
    assert len(bytes.fromhex(by["nav_state_event"]["response"]["payload"])) == 40
    st = n.decode_nav_state(bytes.fromhex(by["nav_state_event"]["response"]["payload"]))
    assert st["active"] and st["mode"] == "goto" and st["gps_ok"]
    assert len(b("nav_state_get")) == 40
    for name, status in (("err_not_found", 4), ("err_unknown_type", 1), ("err_malformed", 2), ("err_bad_param", 3), ("err_full", 6),
                         ("err_wp_put2_short", 2), ("err_digest_bad_param", 3)):
        assert by[name]["response"]["status"] == status and by[name]["response"]["payload"] == "%02x" % status, name
    # v1.1
    assert h["features"] == 0x35F
    total, w2 = n.decode_wp_list2(b("wp_list2"))
    assert total == 2 and w2[0]["time"] == 1767225600 and w2[0]["symbol"] == 1 and w2[1]["time"] == 0 and w2[1]["symbol"] == 15
    assert n.decode_wp_list2(b("wp_list2_page"))[1][0]["id"] == 0x80000001
    total, w1 = n.decode_wp_list(b("wp_list_after_put2"))
    assert [{k: v for k, v in w.items() if k != "time"} for w in w2] == w1
    w2b = n.decode_wp_list2(b("wp_list2_after_put"))[1]
    assert w2b[0]["name"] == "Eiffel" and w2b[0]["time"] == 1767225600
    # the digests recomputed by the reference codec from the listings in this file
    d = n.decode_store_digest(b("store_digest"))
    _, rl = n.decode_rt_list(b("rt_list"))
    _, _, rp = n.decode_rt_get(b("rt_get"))
    assert d["wp_count"] == 2 and d["rt_count"] == 1
    assert d["wp_digest"] == n.digest_waypoints(w2b) and d["rt_digest"] == n.digest_routes([(rl[0], rp)])
    assert n.decode_store_digest(b("store_digest_wp"))["rt_digest"] == 0 and n.decode_store_digest(b("store_digest_wp"))["wp_digest"] == d["wp_digest"]
    assert n.decode_store_digest(b("store_digest_rt"))["wp_digest"] == 0 and n.decode_store_digest(b("store_digest_rt"))["rt_digest"] == d["rt_digest"]


def main():
    args = sys.argv[1:]
    if "--check" in args:
        with open(OUT, encoding="utf-8") as f:
            check_file(json.load(f))
        print("navlink vectors file ok")
        return
    doc = document(run())
    check_file(doc)
    text = json.dumps(doc, indent=1, ensure_ascii=False) + "\n"
    if "--write" in args:
        with open(OUT, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        print("wrote", OUT)
        return
    with open(OUT, encoding="utf-8") as f:
        old = f.read()
    assert old == text, "docs/navlink-vectors.json differs from the generated vectors (run with --write if the change is intended)"
    print("navlink vectors match the device-side code (%d vectors)" % len(doc["vectors"]))


if __name__ == "__main__":
    main()
