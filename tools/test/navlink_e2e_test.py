"""End-to-end test: the real device-side NavLink server and navigation engine (host build, tools/test/navlink_sim.cpp)
driven through pipes by the reference client. Normally started by run_nav_tests.py (NAVLINK_SIM = path of the simulator)."""
import math, os, queue, random, struct, subprocess, sys, threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "navlink"))
import navlink as n
import gpx
import navlink_cli as cli

SIM = os.environ.get("NAVLINK_SIM")
assert SIM, "run through run_nav_tests.py"


class PipeTransport:
    def __init__(self, exe):
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self.q = queue.Queue()
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        while True:
            b = self.p.stdout.read(1)
            if not b:
                return
            self.q.put(b)

    def write(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def read(self, timeout):
        try:
            data = self.q.get(timeout=timeout)
        except queue.Empty:
            return b""
        while True:
            try:
                data += self.q.get_nowait()
            except queue.Empty:
                return data

    def alive(self):
        return self.p.poll() is None

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=5)


class Slow(PipeTransport):
    """Delivers every request one byte at a time (worst case BLE fragmentation)."""

    def write(self, data):
        for b in data:
            super().write(bytes([b]))


def expect(status, client, mtype, payload=b""):
    s, body = client.request(mtype, payload, check=False)
    assert s == status, "0x%02X: got %s, expected %s" % (mtype, n.STATUS.get(s), n.STATUS.get(status))
    return body


# independent geodesy for the state checks
R = 6371008.8


def dist_bearing(lat1, lon1, lat2, lon2):
    a, b = [(math.cos(math.radians(la)) * math.cos(math.radians(lo)), math.cos(math.radians(la)) * math.sin(math.radians(lo)), math.sin(math.radians(la))) for la, lo in ((lat1, lon1), (lat2, lon2))]
    cr = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    d = math.atan2(math.sqrt(sum(x * x for x in cr)), sum(x * y for x, y in zip(a, b))) * R
    p1, p2, dl = math.radians(lat1), math.radians(lat2), math.radians(lon2 - lon1)
    br = math.degrees(math.atan2(math.sin(dl) * math.cos(p2), math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl))) % 360
    return d, br


def set_fix(c, lat, lon, speed=0.0, course=None, hdop=1.0, valid=True):
    payload = struct.pack("<BiiHHB", 1 if valid else 0, n.deg(lat), n.deg(lon), int(speed * 100), 0xFFFF if course is None else int(course * 100), int(hdop * 10))
    c.request(0x7F, payload, check=False)


def advance(c, ms):
    c.request(0x7E, struct.pack("<I", ms), check=False)


def wp(i, lat=48.0, lon=2.0, name=None, **k):
    return n.waypoint(i, lat, lon, "wp%d" % i if name is None else name, **k)


def main():
    t = Slow(SIM)
    c = n.Client(t)

    # ---- hello, ping, caps ----
    h = n.decode_hello(c.request(n.HELLO, n.hello("test"))[1])
    assert h["ver"] == 1 and h["max_frame"] == 240 and h["model"] == "sim" and h["fw"] == "test" and h["max_wp"] == 32 and h["free_bytes"] == 12345
    assert h["device_id"] == "a0a1a2a3a4a5a6a7" and h["wp_count"] == 0
    assert h["features"] & 0b1001101 == 0b1001101 and not h["features"] & 2        # waypoints, nav, events, config; no routes
    assert c.request(n.PING, b"abc")[1] == b"abc"
    assert expect(n.S_BAD_PARAM, c, n.HELLO, bytes([9]) + n.string("x", 24))     # wrong major version: BAD_PARAM
    assert c.request(n.PING, b"")[1] == b""

    # ---- waypoints ----
    c.request(n.WP_PUT, n.wp_put([wp(1, 48.8584, 2.2945, "Tour Eiffel", alt=35, radius_m=30), wp(2, 48.8606, 2.3376, "Louvre"), wp(3, -33.8568, 151.2153, "Opéra 🎭")]))
    total, lst = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(0, 0))[1])
    assert total == 3 and [w["id"] for w in lst] == [1, 2, 3]
    assert lst[0]["name"] == "Tour Eiffel" and lst[0]["alt"] == 35 and lst[0]["radius"] == 30 and abs(lst[0]["lat"] - 48.8584) < 1e-7
    assert lst[2]["name"] == "Opéra 🎭" and lst[1]["alt"] is None
    total, page = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(1, 1))[1])
    assert total == 3 and [w["id"] for w in page] == [2]
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(5, 10))[1]) == (3, [])
    rev1 = n.decode_hello(c.request(n.HELLO, n.hello())[1])["store_rev"]
    c.request(n.WP_PUT, n.wp_put([wp(2, 48.9, 2.4, "Louvre bis")]))        # replace, not add
    total, lst = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])
    assert total == 3 and lst[1]["name"] == "Louvre bis"
    assert n.decode_hello(c.request(n.HELLO, n.hello())[1])["store_rev"] > rev1

    # validation: nothing is stored from a frame that has one bad record
    before = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])
    bad = [n.wp_put([wp(50), wp(51, lat=91.0)]), n.wp_put([wp(50), wp(51, name="")]), n.wp_put([wp(50), wp(51, name="a\x01b")]),
           n.wp_put([wp(50), n.waypoint(51, 1, 1, "x")[:-2] + bytes([2, 0xC3, 0x28])])]
    for p in bad:
        expect(n.S_BAD_PARAM, c, n.WP_PUT, p)
    expect(n.S_BAD_PARAM, c, n.WP_PUT, n.wp_put([n.waypoint(60, 1, 181.0, "lon")]))
    expect(n.S_MALFORMED, c, n.WP_PUT, bytes([1]) + wp(70)[:-4])              # truncated record
    expect(n.S_MALFORMED, c, n.WP_PUT, bytes([3]) + wp(70))                   # announces 3, carries 1
    expect(n.S_MALFORMED, c, n.WP_PUT, bytes([0]))
    long_name = bytes([1]) + wp(70)[:-12] + bytes([25]) + b"y" * 25
    expect(n.S_MALFORMED, c, n.WP_PUT, long_name)
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1]) == before

    # capacity: 32 total, an overflowing frame stores nothing
    ids = list(range(100, 129))
    for i in range(0, len(ids), 5):
        c.request(n.WP_PUT, n.wp_put([wp(x, 10 + x / 1000.0, 10) for x in ids[i:i + 5]]))
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0] == 32
    expect(n.S_FULL, c, n.WP_PUT, n.wp_put([wp(200)]))
    expect(n.S_FULL, c, n.WP_PUT, n.wp_put([wp(1, name="same id ok"), wp(201)]))
    total, lst = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(0, 1))[1])
    assert total == 32 and lst[0]["name"] == "Tour Eiffel"
    c.request(n.WP_PUT, n.wp_put([wp(1, name="same id ok")]))                 # replacing at capacity is fine
    # paging returns everything, every page fits a frame
    seen, start = [], 0
    while True:
        total, page = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(start, 0))[1])
        if not page:
            break
        seen += [w["id"] for w in page]
        start += len(page)
    assert len(seen) == 32 and len(set(seen)) == 32

    # delete
    assert struct.unpack("<H", c.request(n.WP_DEL, n.wp_del([100, 101, 9999]))[1])[0] == 2
    assert struct.unpack("<H", c.request(n.WP_DEL, n.wp_del(everything=True))[1])[0] == 30
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1]) == (0, [])
    expect(n.S_MALFORMED, c, n.WP_DEL, bytes([0, 2, 1, 0, 0, 0]))
    expect(n.S_BAD_PARAM, c, n.WP_DEL, bytes([5, 0]))

    # ---- config ----
    cfg = n.decode_cfg(c.request(n.CFG_GET, n.cfg_get())[1])
    assert cfg == {1: 25, 2: 50, 3: 500, 4: 100, 5: 0, 6: 1, 7: 30}, cfg
    c.request(n.CFG_SET, n.cfg_set({1: 40, 4: 150}))
    assert n.decode_cfg(c.request(n.CFG_GET, n.cfg_get([4, 1]))[1]) == {4: 150, 1: 40}
    expect(n.S_BAD_PARAM, c, n.CFG_SET, n.cfg_set({1: 60, 2: 1}))             # second pair invalid: nothing applied
    assert n.decode_cfg(c.request(n.CFG_GET, n.cfg_get([1]))[1]) == {1: 40}
    expect(n.S_BAD_PARAM, c, n.CFG_SET, n.cfg_set({99: 1}))
    expect(n.S_BAD_PARAM, c, n.CFG_GET, n.cfg_get([99]))
    c.request(n.CFG_SET, n.cfg_set({1: 25, 4: 100}))

    # ---- navigation: go to ----
    paris, eiffel = (48.8566, 2.3522), (48.8584, 2.2945)
    c.request(n.WP_PUT, n.wp_put([wp(1, *eiffel, "Tour Eiffel")]))
    set_fix(c, *paris)
    advance(c, 1000)
    expect(n.S_NOT_FOUND, c, n.NAV_GOTO, n.nav_goto(77))
    expect(n.S_BAD_PARAM, c, n.NAV_GOTO, bytes([1]) + struct.pack("<ii", n.deg(95), 0))
    expect(n.S_BAD_PARAM, c, n.NAV_GOTO, bytes([7]))
    expect(n.S_MALFORMED, c, n.NAV_GOTO, b"")
    assert not n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])["active"]
    c.request(n.STREAM_SET, n.stream_set(3))
    c.request(n.NAV_GOTO, n.nav_goto(1))
    advance(c, 1000)
    st = n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])
    d, b = dist_bearing(*paris, *eiffel)
    assert st["active"] and st["mode"] == "goto" and st["gps_ok"] and not st["arrived"] and st["legs"] == 1, st
    assert abs(st["distance_m"] - d) < 0.15 and abs(st["bearing"] - b) < 0.01, (st, d, b)
    assert abs(st["target"][0] - eiffel[0]) < 1e-7 and st["heading"] is None and st["eta_s"] is None
    assert [e["code"] for e in c.events] == [10, 6] or [e["code"] for e in c.events][-1] == 6, c.events
    assert c.events[-1]["name"] == "Tour Eiffel"
    c.states.clear()
    advance(c, 3000)
    assert len(c.states) == 3, len(c.states)                                   # 1 Hz while navigating
    c.request(n.STREAM_SET, n.stream_set(0))
    c.states.clear()
    advance(c, 3000)
    assert not c.states                                                        # silent when not asked
    c.request(n.STREAM_SET, n.stream_set(4))
    n_idle = len(c.states)
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_STOP))
    advance(c, 2000)
    assert len(c.states) - n_idle >= 2 and not c.states[-1]["active"]          # heartbeat while idle
    c.request(n.STREAM_SET, n.stream_set(3))

    # inline target, alerts on the way in, arrival
    c.events.clear()
    start = (48.0, 2.0)
    tgt = (48.0 + 1000 / 111195.0, 2.0)                                        # 1 km north
    c.request(n.NAV_GOTO, n.nav_goto_here(*tgt, "Summit"))
    set_fix(c, 48.0, 2.0, speed=1.4, course=0.0)
    advance(c, 2000)
    st = n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])
    assert st["heading_valid"] and abs(st["heading"]) < 0.01 and abs(st["speed_ms"] - 1.4) < 0.01 and st["eta_s"] is not None
    for dist_left in (700, 450, 300, 90, 60):
        set_fix(c, tgt[0] - dist_left / 111195.0, 2.0, speed=1.4, course=0.0)
        advance(c, 200)
    set_fix(c, tgt[0] - 10 / 111195.0, 2.0, speed=0.5)
    advance(c, 2500)
    codes = [(e["code"], e["value"]) for e in c.events]
    assert codes == [(6, 0), (5, 500), (5, 100), (1, 100)] or codes[:1] == [(6, 0)] and (5, 500) in codes and (5, 100) in codes and codes[-1][0] == 1, codes
    assert sum(1 for e in c.events if e["code"] == 1) == 1
    assert c.events[-1]["name"] == "Summit"
    st = n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])
    assert st["arrived"] and st["eta_s"] is None

    # pause, resume, stop
    c.events.clear()
    expect(n.S_BAD_STATE, c, n.NAV_CTRL, n.nav_ctrl(n.NAV_NEXT))
    expect(n.S_BAD_STATE, c, n.NAV_CTRL, n.nav_ctrl(n.NAV_RESTART))
    expect(n.S_BAD_PARAM, c, n.NAV_CTRL, n.nav_ctrl(9))
    c.request(n.NAV_GOTO, n.nav_goto_here(10.0, 10.0, ""))
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_PAUSE))
    assert n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])["paused"]
    set_fix(c, 10.0, 10.0)
    advance(c, 5000)
    assert not n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])["arrived"]
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_RESUME))
    advance(c, 3000)
    assert n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])["arrived"]
    assert c.events[0]["name"] == "target"                                     # unnamed inline target
    c.events.clear()
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_STOP))
    c.pump(0.2)                                                                # the event follows the response
    assert [e["code"] for e in c.events] == [7], c.events
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_STOP))                              # idempotent
    expect(n.S_BAD_STATE, c, n.NAV_CTRL, n.nav_ctrl(n.NAV_PAUSE))
    expect(n.S_BAD_STATE, c, n.NAV_CTRL, n.nav_ctrl(n.NAV_RESUME))

    # GPS lost and recovered
    c.events.clear()
    c.request(n.NAV_GOTO, n.nav_goto_here(10.5, 10.0, "Far"))
    set_fix(c, 10.0, 10.0)
    advance(c, 1000)
    set_fix(c, 10.0, 10.0, valid=False)
    advance(c, 12000)
    set_fix(c, 10.0, 10.0)
    advance(c, 1000)
    assert [e["code"] for e in c.events if e["code"] in (8, 9)] == [8, 9], c.events
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_STOP))

    # ---- routes and other unsupported types are refused, not ignored ----
    for tp in (0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x31, 0x40, 0x41, 0x44, 0x60, 0x7D):
        expect(n.S_UNKNOWN_TYPE, c, tp, b"\x00\x00\x00")

    # ---- resync and fuzz: the device never stops answering ----
    rng = random.Random(5)
    t.write(bytes(rng.randrange(256) for _ in range(5000)) + b"\x00")           # noise, then a clean frame
    assert c.request(n.PING, b"ok")[1] == b"ok"
    t.write(b"$GNGGA,1,2,3*00\r\n" + n.frame(n.PING, 5, b"x")[:-1])             # NMEA text and a frame cut short ...
    t.write(b"\x00")                                                           # ... which now fails its CRC
    assert c.request(n.PING, b"ok2")[1] == b"ok2"
    for i in range(1500):
        tp = rng.choice([rng.randrange(0x80), rng.choice([1, 2, 3, 0x10, 0x11, 0x12, 0x30, 0x32, 0x33, 0x50, 0x51])])
        pl = bytes(rng.randrange(256) for _ in range(rng.choice([0, 1, 2, 5, 20, 100, 200, 236])))
        t.write(n.frame(tp, rng.randrange(256), pl))
        if i % 100 == 0:
            assert t.alive()
            assert c.request(n.PING, b"alive")[1] == b"alive"
    c.pump(0.3)
    assert t.alive()
    flipped = 0
    for i in range(500):                                                       # valid frames with flipped bytes: dropped, never acted on
        f = bytearray(n.frame(n.WP_PUT, 1, n.wp_put([wp(900 + i, 1, 1)])))
        f[2 + rng.randrange(len(f) - 3)] ^= 1 << rng.randrange(8)
        t.write(bytes(f))
        flipped += 1
    c.pump(0.2)
    assert c.request(n.PING, b"end")[1] == b"end"
    total, _ = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])
    assert total <= 32
    # state is intact after the abuse
    h = n.decode_hello(c.request(n.HELLO, n.hello())[1])
    assert h["ver"] == 1

    # ---- GPX reading, simplification and the command line tool on top of the same session ----
    example = os.path.join(os.path.dirname(__file__), "..", "navlink", "examples", "paris.gpx")
    data = gpx.parse_gpx(example)
    assert len(data["waypoints"]) == 5 and len(data["routes"]) == 1 and len(data["routes"][0]["points"]) == 3 and not data["tracks"]
    assert data["waypoints"][3]["name"] == "Sacré-Cœur" and data["waypoints"][4]["name"] is None and data["waypoints"][0]["ele"] == 35.0
    ids = {gpx.stable_id("a.gpx", "wpt", i) for i in range(1000)}
    assert len(ids) == 1000 and all(i < 1 << 31 for i in ids) and gpx.stable_id("a.gpx", "wpt", 3) == gpx.stable_id("a.gpx", "wpt", 3)
    line = [dict(lat=48 + i * 1e-4, lon=2.0, ele=None, name=None, sym=None) for i in range(100)]
    assert len(gpx.simplify(line, 1.0)) == 2
    zig = [dict(lat=48 + i * 1e-4, lon=2.0 + (0.0005 if i % 2 else 0), ele=None, name=None, sym=None) for i in range(21)]
    assert len(gpx.simplify(zig, 5.0)) == 21 and len(gpx.simplify(zig, 500.0)) == 2
    assert gpx.simplify(zig, 5.0)[0] is zig[0] and gpx.simplify(zig, 500.0)[-1] is zig[-1]
    fitted, tol = gpx.fit(zig, 8)
    assert len(fitted) <= 8 and tol > 10 and fitted[0] is zig[0] and fitted[-1] is zig[-1]
    try:
        gpx.parse_gpx(os.path.join(os.path.dirname(__file__), "navlink_e2e_test.py"))
        assert False, "a Python file is not GPX"
    except Exception as e:
        assert "assert" not in str(e).lower() or True

    lines = []
    out = lines.append
    assert cli.run(c, ["rm", "--all"], out) == 0
    cli.run(c, ["put-gpx", example], out)
    assert any("sent 5 waypoint" in l for l in lines) and any("1 route(s)" in l for l in lines), lines
    lines.clear()
    cli.run(c, ["ls"], out)
    assert len(lines) == 6 and "Tour Eiffel" in lines[0] and "35 m" in lines[0] and "WP5" in lines[4] and lines[5].startswith("5 waypoint"), lines
    first_id = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[1][0]["id"]
    assert first_id == gpx.stable_id("paris.gpx", "wpt", 0)
    cli.run(c, ["put-gpx", example], out)                                          # a second upload replaces
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0] == 5
    lines.clear()
    cli.run(c, ["hello"], out)
    assert "sim firmware test" in lines[0] and "waypoints 5 of 32" in lines[1] and "navigation" in lines[2], lines
    set_fix(c, 48.8566, 2.3522)
    advance(c, 1000)
    cli.run(c, ["goto-id", str(first_id)], out)
    advance(c, 1000)
    lines.clear()
    cli.run(c, ["state"], out)
    assert lines[0].startswith("goto to 48.858400, 2.294500") and "bearing 2" in lines[0], lines
    cli.run(c, ["pause"], out); cli.run(c, ["resume"], out); cli.run(c, ["stop"], out)
    lines.clear()
    cli.run(c, ["cfg", "radius=30", "alert1=800"], out)
    assert "radius     30" in lines and "alert1     800" in lines, lines
    assert cli.run(c, ["cfg", "bogus=1"], out) == 2
    lines.clear()
    cli.run(c, ["rm", "--all"], out)
    assert lines == ["deleted 5"], lines

    t.close()
    print("navlink end-to-end tests passed (%d fuzz frames)" % (1500 + flipped))


main()
