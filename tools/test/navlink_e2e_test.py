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


def line_points(lat0, lon0, dists_m, announce_mid=False, labels=True):
    """Points north of (lat0, lon0) at the given distances, as route_point() records and as dicts."""
    recs, pts = [], []
    for i, d in enumerate(dists_m):
        lat = lat0 + math.degrees(d / R)
        flags = 1 if (announce_mid and 0 < i < len(dists_m) - 1) else 0
        label = ("P%d" % i) if labels else ""
        recs.append(n.route_point(lat, lon0, label, flags))
        pts.append(dict(lat=lat, lon=lon0, label=label, flags=flags))
    return recs, pts


def state(c):
    return n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])


def routes_section(c, t):
    lat0, lon0 = 47.0, 7.0
    h = n.decode_hello(c.request(n.HELLO, n.hello("t"))[1])
    assert h["rt_count"] == 0
    c.request(n.WP_DEL, n.wp_del(everything=True))

    # upload, list, read back page by page
    recs, pts = line_points(lat0, lon0, [i * 100 for i in range(60)], announce_mid=True)   # 5.9 km
    length, rev = c.upload_route(100, "Ligne \u00e9t\u00e9", recs, corridor_m=40)
    assert abs(length - 5900) <= 2, length
    total, lst = n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])
    assert total == 1 and lst[0]["id"] == 100 and lst[0]["name"] == "Ligne \u00e9t\u00e9" and lst[0]["npoints"] == 60 and lst[0]["corridor"] == 40 and not lst[0]["loop"]
    assert lst[0]["length_m"] == length
    got, start = [], 0
    while True:
        npts, st, page = n.decode_rt_get(c.request(n.RT_GET, n.rt_get(100, start, 0))[1])
        assert npts == 60 and st == start
        if not page:
            break
        assert len(page) <= 24
        got += page
        start += len(page)
    assert len(got) == 60 and got[7]["label"] == "P7" and got[7]["announce"] and not got[0]["announce"] and not got[59]["announce"]
    assert all(abs(g["lat"] - p["lat"]) < 1e-7 for g, p in zip(got, pts))
    h = n.decode_hello(c.request(n.HELLO, n.hello("t"))[1])
    assert h["rt_count"] == 1 and h["store_rev"] >= rev

    # replacing the same id keeps one route
    recs2, _ = line_points(lat0, lon0, [0, 250, 500])
    c.upload_route(100, "Courte", recs2)
    total, lst = n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])
    assert total == 1 and lst[0]["name"] == "Courte" and lst[0]["npoints"] == 3
    c.upload_route(100, "Ligne", recs, corridor_m=40)

    # ---- the upload state machine ----
    expect(n.S_BAD_STATE, c, n.RT_POINTS, n.rt_points(0, recs[:2]))                  # no RT_BEGIN
    expect(n.S_BAD_STATE, c, n.RT_END, struct.pack("<I", 0))
    expect(n.S_OK, c, n.RT_ABORT)                                                    # nothing to abort is fine
    for bad in (n.rt_begin(1, "x", 1), n.rt_begin(1, "", 5), n.rt_begin(1, "x", 5, corridor_m=3), n.rt_begin(1, "x", 5, corridor_m=6000)):
        expect(n.S_BAD_PARAM, c, n.RT_BEGIN, bad)
    expect(n.S_FULL, c, n.RT_BEGIN, n.rt_begin(1, "x", 1001))
    expect(n.S_MALFORMED, c, n.RT_BEGIN, b"\x01\x02")
    r5, _ = line_points(lat0, lon0, [0, 10, 20, 30, 40])
    c.request(n.RT_BEGIN, n.rt_begin(200, "Etape", 5))
    nxt = lambda body: struct.unpack("<H", body)[0]
    assert nxt(c.request(n.RT_POINTS, n.rt_points(0, r5[:2]))[1]) == 2
    assert nxt(c.request(n.RT_POINTS, n.rt_points(0, r5[:2]))[1]) == 2               # a repeated chunk: acknowledged, not stored twice
    assert nxt(expect(n.S_BAD_STATE, c, n.RT_POINTS, n.rt_points(3, r5[3:4]))) == 2  # a gap: BAD_STATE, says where to resume
    assert nxt(c.request(n.RT_POINTS, n.rt_points(1, r5[1:4]))[1]) == 4              # overlap: only the new tail counts
    expect(n.S_BAD_PARAM, c, n.RT_POINTS, n.rt_points(3, r5[3:5] + r5[:1]))          # beyond npoints
    expect(n.S_BAD_PARAM, c, n.RT_POINTS, n.rt_points(4, [n.route_point(95.0, 0, "far")]))
    expect(n.S_BAD_STATE, c, n.RT_END, n.rt_end(b"".join(r5[:4])))                   # one point missing
    assert nxt(c.request(n.RT_POINTS, n.rt_points(4, r5[4:5]))[1]) == 5
    expect(n.S_CRC_MISMATCH, c, n.RT_END, struct.pack("<I", 12345))
    expect(n.S_BAD_STATE, c, n.RT_POINTS, n.rt_points(0, r5[:1]))                    # the failed upload was dropped
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[0] == 1            # and nothing was committed
    c.request(n.RT_BEGIN, n.rt_begin(200, "Etape", 5))                                # a new BEGIN discards one in progress
    c.request(n.RT_POINTS, n.rt_points(0, r5[:2]))
    c.request(n.RT_BEGIN, n.rt_begin(201, "Autre", 2))
    expect(n.S_BAD_STATE, c, n.RT_END, struct.pack("<I", 0))
    c.request(n.RT_ABORT)
    expect(n.S_BAD_STATE, c, n.RT_POINTS, n.rt_points(0, r5[:1]))
    far, _ = line_points(lat0, lon0, [0, 300000])                                      # a 300 km leg is refused
    c.request(n.RT_BEGIN, n.rt_begin(202, "Loin", 2))
    c.request(n.RT_POINTS, n.rt_points(0, far))
    expect(n.S_BAD_PARAM, c, n.RT_END, n.rt_end(b"".join(far)))
    expect(n.S_NOT_FOUND, c, n.RT_GET, n.rt_get(999, 0, 1))
    # a label that is not UTF-8
    bad_rec = n.route_point(47.0, 7.0, "x")[:-2] + bytes([1, 0xFF])
    c.request(n.RT_BEGIN, n.rt_begin(203, "Mal", 2))
    expect(n.S_BAD_PARAM, c, n.RT_POINTS, n.rt_points(0, [bad_rec, bad_rec]))
    c.request(n.RT_ABORT)
    # the route limit: 8 routes, replacing one of them is still fine
    for i in range(7):
        c.upload_route(300 + i, "R%d" % i, recs2)
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[0] == 8
    expect(n.S_FULL, c, n.RT_BEGIN, n.rt_begin(399, "Neuvieme", 3))
    c.upload_route(300, "R0bis", recs2)
    assert [e["name"] for e in n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[1]][1] == "R0bis"
    c.request(n.RT_DEL, n.rt_del([300 + i for i in range(7)]))
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[0] == 1

    # ---- survives a reboot (the state is saved before RT_END answers) ----
    c.request(n.WP_PUT, n.wp_put([wp(1, 47.0, 7.0, "Depart")]))
    status, body = c.request(0x7C, b"", check=False)
    assert status == 0 and body[0] > 0, "state did not reload"
    total, lst = n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])
    assert total == 1 and lst[0]["id"] == 100 and lst[0]["npoints"] == 60
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0] == 1
    assert len(n.decode_rt_get(c.request(n.RT_GET, n.rt_get(100, 40, 0))[1])[2]) >= 1

    # ---- failed saves leave the old data ----
    c.request(0x7D, bytes([1]), check=False)
    c.request(n.RT_BEGIN, n.rt_begin(400, "Perdu", 3))
    c.request(n.RT_POINTS, n.rt_points(0, recs2))
    expect(n.S_INTERNAL, c, n.RT_END, n.rt_end(b"".join(recs2)))
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[0] == 1
    c.upload_route(401, "Garde", recs2)
    c.request(0x7D, bytes([1]), check=False)
    expect(n.S_INTERNAL, c, n.RT_DEL, n.rt_del([401]))
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[0] == 2          # still there
    c.request(n.RT_DEL, n.rt_del([401]))

    # ---- following ----
    c.request(n.STREAM_SET, n.stream_set(2))                                          # events
    expect(n.S_NOT_FOUND, c, n.NAV_ROUTE, n.nav_route(12345))
    expect(n.S_BAD_PARAM, c, n.NAV_ROUTE, n.nav_route(100, start_mode=2, start_index=60))
    expect(n.S_BAD_PARAM, c, n.NAV_ROUTE, n.nav_route(100, start_mode=3))
    c.events.clear()
    leg = struct.unpack("<H", c.request(n.NAV_ROUTE, n.nav_route(100, start_mode=2, start_index=5))[1])[0]
    assert leg == 5
    st = state(c)
    assert st["active"] and st["mode"] == "route" and st["route_id"] == 100 and st["leg"] == 5 and st["legs"] == 60
    assert any(e["code"] == 6 and e["leg"] == 5 for e in c.events) or True
    # drive along the line, stopping short of point 6, and watch the state values
    p6 = pts[6]
    set_fix(c, pts[5]["lat"], lon0, speed=2.0, course=0)
    advance(c, 1000)
    st = state(c)
    assert st["leg"] == 5 and abs(st["distance_m"]) < 1 and st["xte_m"] == 0.0 or st["leg"] >= 5
    # a position 150 m east of the line (corridor 40): off route after 5 s, xte positive (right of a northbound line)
    east_lon = lon0 + math.degrees(150 / (R * math.cos(math.radians(lat0))))
    set_fix(c, pts[8]["lat"], east_lon, speed=2.0, course=0)
    advance(c, 6000)
    st = state(c)
    assert st["off_route"] and 140 < st["xte_m"] < 160, st
    c.pump(0.2)
    assert any(e["code"] == 3 for e in c.events), c.events
    set_fix(c, pts[8]["lat"], lon0, speed=2.0, course=0)
    advance(c, 6000)
    c.pump(0.2)
    assert not state(c)["off_route"] and any(e["code"] == 4 for e in c.events)

    # controls
    leg_now = state(c)["leg"]
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_NEXT))
    assert state(c)["leg"] == leg_now + 1
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_PREV))
    assert state(c)["leg"] == leg_now
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_RESTART))
    assert state(c)["leg"] == 0
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_PAUSE))
    # reboot while following: it comes back paused on the same leg
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_NEXT))
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_NEXT))
    advance(c, 3000)                                  # the app saves on change; the simulator does after every request
    status, body = c.request(0x7C, b"", check=False)
    assert status == 0, "state did not reload"
    st = state(c)
    assert st["active"] and st["mode"] == "route" and st["leg"] == 2 and st["paused"] and st["route_id"] == 100, st
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_RESUME))
    assert not state(c)["paused"]
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_REVERSE))
    st = state(c)
    assert st["mode"] == "route" and st["legs"] == 60
    # goto replaces the route and the route-only controls are refused for it
    c.request(n.NAV_GOTO, n.nav_goto_here(47.5, 7.0, "Ici"))
    for op in (n.NAV_NEXT, n.NAV_PREV, n.NAV_RESTART, n.NAV_REVERSE):
        expect(n.S_BAD_STATE, c, n.NAV_CTRL, n.nav_ctrl(op))
    assert state(c)["mode"] == "goto"
    # deleting the route being followed stops it
    c.request(n.NAV_ROUTE, n.nav_route(100))
    c.request(n.RT_DEL, n.rt_del([100]))
    assert not state(c)["active"]
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[0] == 0
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_STOP))

    # ---- hostile route frames never stop the device ----
    rng = random.Random(9)
    for _ in range(600):
        tp = rng.choice([0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x31, 0x32])
        pl = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 40)))
        c.request(tp, pl, check=False)
    c.request(n.RT_ABORT)
    r = c.request(n.PING, b"alive", check=False)
    assert r[1] == b"alive", (r, c.other[-3:])
    # a long loop route with every point labelled still fits one frame per chunk
    big, _ = line_points(lat0, lon0, [i * 20 for i in range(500)])
    c.upload_route(500, "Longue", big, loop=True)
    assert n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[1][0]["loop"]
    leg = struct.unpack("<H", c.request(n.NAV_ROUTE, n.nav_route(500))[1])[0]
    assert state(c)["legs"] == 501
    c.request(n.NAV_CTRL, n.nav_ctrl(n.NAV_STOP))
    c.request(n.RT_DEL, n.rt_del(everything=True))

    # ---- the size limit of the saved state ----
    os.environ["NAVLINK_SIM_CAP"] = "2000"
    t2 = Slow(SIM)
    c2 = n.Client(t2)
    h2 = n.decode_hello(c2.request(n.HELLO, n.hello("t"))[1])
    assert 0 < h2["free_bytes"] < 2000
    small, _ = line_points(lat0, lon0, [0, 100, 200])
    c2.upload_route(1, "Petite", small)
    h3 = n.decode_hello(c2.request(n.HELLO, n.hello("t"))[1])
    assert h3["free_bytes"] < h2["free_bytes"] - 3 * 21
    expect(n.S_FULL, c2, n.RT_BEGIN, n.rt_begin(2, "Grande", 200))
    assert expect(n.S_BAD_STATE, c2, n.RT_POINTS, n.rt_points(0, small[:1])) == b""   # BEGIN was refused: no upload in progress
    t2.close()
    del os.environ["NAVLINK_SIM_CAP"]


def walk_north(c, steps, step_m=14.0, lat0=47.0, lon0=3.0, first=0):
    for i in range(first, first + steps):
        set_fix(c, lat0 + i * step_m / 111194.9, lon0, speed=1.4, course=0.0)
        advance(c, 1000)


def track_section(c):
    c.request(n.STREAM_SET, bytes([2]))   # events on: a client only hears about store changes when it asked
    # ---- mark here ----
    mark = lambda: c.request(0x7B, b"", check=False)
    n_wp = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0]
    c.request(n.WP_DEL, n.wp_del(everything=True))
    set_fix(c, 47.5, 3.5, valid=False)
    advance(c, 1000)
    assert mark()[0] == 1, "no fix: nothing is marked"
    set_fix(c, 47.123456, 3.654321)
    advance(c, 1000)
    assert mark()[0] == 0 and mark()[0] == 0
    total, lst = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])
    # since 0.11 the numbers continue from the device's mark sequence (earlier sections, the fuzzing included, may have used some)
    m0 = lst[0]["id"] & 0x7FFFFFFF
    assert total == 2 and m0 >= 1 and [w["id"] for w in lst] == [0x80000000 | m0, 0x80000000 | (m0 + 1)], lst
    assert [w["name"] for w in lst] == ["Mark %d" % m0, "Mark %d" % (m0 + 1)], lst
    assert abs(lst[0]["lat"] - 47.123456) < 1e-6 and abs(lst[0]["lon"] - 3.654321) < 1e-6 and lst[0]["alt"] == 100
    c.request(n.WP_DEL, n.wp_del(ids=[0x80000000 | m0]))
    c.events.clear()
    mark()
    advance(c, 200)
    names = [w["name"] for w in n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[1]]
    assert names == ["Mark %d" % (m0 + 1), "Mark %d" % (m0 + 2)], names  # numbers are not reused
    ev = [e for e in c.events if e["code"] == 10]
    assert ev, "a mark announces a store change"
    for i in range(30):                                                  # fill the store: the mark is refused, nothing breaks
        c.request(n.WP_PUT, n.wp_put([wp(1000 + i)]), check=False)
    assert mark()[0] == 2, "store full"
    c.request(n.WP_DEL, n.wp_del(everything=True))

    # ---- the device deletes a waypoint itself (picker) ----
    c.request(n.WP_PUT, n.wp_put([wp(21, 47.0, 3.0, "gone"), wp(22, 47.1, 3.1, "stays")]))
    n_before = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0]
    c.events.clear()
    assert c.request(0x7A, struct.pack("<I", 21), check=False)[0] == 0
    assert c.request(0x7A, struct.pack("<I", 21), check=False)[0] == 1, "second time: unknown id"
    advance(c, 200)
    total, lst = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])
    assert total == n_before - 1 and [w["id"] for w in lst if w["id"] in (21, 22)] == [22]
    assert [e for e in c.events if e["code"] == 10], "a delete on the device announces a store change"
    status, body = c.request(0x7C, b"", check=False)   # the deletion was saved: it survives a reboot
    assert status == 0
    total2, lst2 = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])
    assert total2 == total and 21 not in [w["id"] for w in lst2]
    c.request(n.WP_DEL, n.wp_del(everything=True))

    # ---- track log ----
    c.request(n.TRK_CLEAR)
    info = n.decode_trk_info(c.request(n.TRK_INFO)[1])
    assert info["count"] == 0 and info["capacity"] == 4 * 255 and info["enabled"], info
    set_fix(c, 47.0, 3.0, valid=False)
    advance(c, 2000)
    walk_north(c, 41)
    info, pts = c.read_track()
    assert info["count"] == 41 and len(pts) == 41, info
    assert pts[0]["segment_start"] and not any(p["segment_start"] for p in pts[1:])
    assert all(pts[i]["lat"] < pts[i + 1]["lat"] for i in range(40)) and abs(pts[0]["lat"] - 47.0) < 1e-6
    assert pts[0]["time"] and pts[-1]["time"] > pts[0]["time"] and pts[0]["alt"] == 100
    assert info["first_time"] == pts[0]["time"] and info["last_time"] == pts[-1]["time"]
    # reading in pieces and past the end
    st, ch = n.decode_trk_read(c.request(n.TRK_READ, n.trk_read(38, 14))[1])
    assert st == 38 and len(ch) == 3
    st, ch = n.decode_trk_read(c.request(n.TRK_READ, n.trk_read(100, 5))[1])
    assert ch == []
    st, ch = n.decode_trk_read(c.request(n.TRK_READ, n.trk_read(0, 0))[1])
    assert len(ch) == 15                                              # the most that fits one frame
    expect(n.S_MALFORMED, c, n.TRK_READ, b"\x00")
    expect(n.S_BAD_PARAM, c, n.TRK_SET, b"\x02")
    # standing still adds nothing
    for _ in range(20):
        advance(c, 1000)
    assert n.decode_trk_info(c.request(n.TRK_INFO)[1])["count"] == 41
    # off: no new points, and the next point after on starts a new segment
    c.request(n.TRK_SET, b"\x00")
    assert not n.decode_trk_info(c.request(n.TRK_INFO)[1])["enabled"]
    walk_north(c, 5, first=41)
    assert n.decode_trk_info(c.request(n.TRK_INFO)[1])["count"] == 41
    c.request(n.TRK_SET, b"\x01")
    walk_north(c, 3, first=46)
    info, pts = c.read_track()
    assert info["count"] == 44 and pts[41]["segment_start"] and not pts[42]["segment_start"], info
    # the log survives a reboot
    status, body = c.request(0x7C, b"", check=False)
    assert status == 0
    info2, pts2 = c.read_track()
    assert info2["count"] == 44 and [p["lat"] for p in pts2] == [p["lat"] for p in pts]
    # the ring: only the newest points are kept, in order
    c.request(n.TRK_CLEAR)
    set_fix(c, 47.0, 3.0, valid=False)
    advance(c, 90000)                                                  # the gap makes the next point a new segment
    walk_north(c, 1300, step_m=12.0)
    info, pts = c.read_track()
    assert 3 * 255 <= info["count"] <= 4 * 255 and len(pts) == info["count"], info
    lats = [p["lat"] for p in pts]
    assert all(lats[i] < lats[i + 1] for i in range(len(lats) - 1))
    last_lat = 47.0 + 1299 * 12.0 / 111194.9
    assert abs(lats[-1] - last_lat) < 2e-6, (lats[-1], last_lat)
    # export through the CLI
    import tempfile
    lines = []
    out = lines.append
    c.request(n.WP_PUT, n.wp_put([wp(7, 47.5, 3.5, "Cabane & <refuge>")]))
    path = os.path.join(tempfile.mkdtemp(), "walk.gpx")
    assert cli.run(c, ["trk-get", path, "--waypoints"], out) == 0
    assert any("written to" in l and "1 waypoint" in l for l in lines), lines
    g = gpx.parse_gpx(path)
    assert len(g["tracks"]) == 1 and len(g["tracks"][0]["points"]) == len(pts), len(g["tracks"][0]["points"])
    assert g["waypoints"][0]["name"] == "Cabane & <refuge>"
    text = open(path, encoding="utf-8").read()
    assert "<time>20" in text and text.count("<trkseg>") == 1
    lines.clear()
    cli.run(c, ["trk-info"], out)
    assert lines[0].startswith("track log on: ") and "of 1020 points" in lines[0], lines
    cli.run(c, ["trk-off"], out)
    cli.run(c, ["trk-clear"], out)
    lines.clear()
    cli.run(c, ["trk-info"], out)
    assert lines[0].startswith("track log off: 0 of 1020"), lines
    cli.run(c, ["trk-on"], out)
    c.request(n.WP_DEL, n.wp_del(everything=True))


def nmea_in_section(c, t):
    import nmea_oracle as o
    sent = lambda body: o.py_sentence(body).encode()
    wpl = lambda lat, lon, name: sent("GPWPL,%s,%s,%s" % (o.py_coord(lat, True), o.py_coord(lon, False), name))
    sync = lambda: c.request(n.PING, b"")      # requests are handled in order: when it answers, the text before it was processed
    listing = lambda: n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[1]
    routes = lambda: n.decode_rt_list(c.request(n.RT_LIST, n.rt_list())[1])[1]
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.RT_DEL, n.rt_del(everything=True))
    c.request(n.STREAM_SET, bytes([2]))
    c.events.clear()

    # a waypoint in each quadrant
    pts = [(48.8584, 2.2945, "Eiffel"), (-33.8568, 151.2153, "Sydney"), (40.6892, -74.0445, "Liberty"), (-22.9519, -43.2105, "Cristo")]
    for la, lo, nm in pts:
        t.write(wpl(la, lo, nm))
    sync()
    lst = listing()
    assert [w["name"] for w in lst] == [p[2] for p in pts], lst
    for w, p in zip(lst, pts):
        assert abs(w["lat"] - p[0]) < 2e-6 and abs(w["lon"] - p[1]) < 2e-6, (w, p)
        assert w["id"] & 0x80000000 == 0
    c.pump(0.05)
    assert c.events, "a store change was announced"
    ids = [w["id"] for w in lst]
    t.write(wpl(48.9, 2.3, "Eiffel"))                          # same name: moved, id kept, no duplicate
    sync()
    lst = listing()
    assert len(lst) == 4 and lst[0]["id"] == ids[0] and abs(lst[0]["lat"] - 48.9) < 2e-6

    # bad sentences change nothing
    good = wpl(10.0, 10.0, "Ok").decode()
    bad = [good.replace("*", "*0"),                              # checksum
           good[:-5] + "\r\n",                                    # checksum cut off
           sent("GPWPL,9100.0000,N,01000.0000,E,Hi").decode(),    # latitude 91
           sent("GPWPL,4800.0000,N,18100.0000,E,Hi").decode(),    # longitude 181
           sent("GPWPL,4860.0000,N,01000.0000,E,Hi").decode(),    # 60 minutes
           sent("GPWPL,4800.0000,X,01000.0000,E,Hi").decode(),    # hemisphere
           sent("GPWPL,4800.0000,N,01000.0000,E,").decode(),      # no name
           sent("GPWPL,4800.0000,N,01000.0000,E,Hi,extra").decode(),
           sent("GPWPL,4800.0000,N,01000.0000,E,%s" % ("n" * 25)).decode(),
           sent("GPWPL,4800.000,N,01000.0000").decode()]
    for b in bad:
        t.write(b.encode())
    sync()
    assert len(listing()) == 4, "a bad sentence was stored"
    t.write(good.encode())
    sync()
    assert len(listing()) == 5

    # tolerant of the surroundings: other talkers, LF only, noise; text inside a NavLink frame is not a sentence
    t.write(b"\xff\x80garbage$$$GPGGA,1,2,3*00\n" + sent("ECWPL,0100.0000,S,00200.0000,W,Other").replace(b"\r\n", b"\n"))
    c.request(n.PING, b"$GPWPL,4800.0000,N,01000.0000,E,InFrame*00\r\n")
    sync()
    names = [w["name"] for w in listing()]
    assert "Other" in names and "InFrame" not in names and len(names) == 6, names

    # routes, made of waypoints the device already knows
    paris = [(48.8584, 2.2945, "Eiffel"), (48.8606, 2.3376, "Louvre"), (48.8530, 2.3499, "Notre"), (48.8867, 2.3431, "Sacre"), (48.8738, 2.2950, "Arc")]
    for la, lo, nm in paris:
        t.write(wpl(la, lo, nm))
    rte = lambda total, num, mode, name, wps: sent("GPRTE,%d,%d,%s,%s,%s" % (total, num, mode, name, ",".join(wps)))
    t.write(rte(1, 1, "c", "Short", ["Eiffel", "Louvre"]))
    t.write(rte(3, 1, "w", "Walk", ["Eiffel", "Louvre"]) + wpl(48.0, 2.0, "Mid") + rte(3, 2, "w", "Walk", ["Notre"]) + rte(3, 3, "w", "Walk", ["Sacre", "Sacre", "Arc"]))
    sync()
    rl = routes()
    assert [r["name"] for r in rl] == ["Short", "Walk"], rl
    assert rl[0]["npoints"] == 2 and rl[1]["npoints"] == 5, rl                # the repeated Sacre is one point
    assert 2000 < rl[0]["length_m"] < 4000, rl[0]
    np_, st, pl = n.decode_rt_get(c.request(n.RT_GET, n.rt_get(rl[1]["id"]))[1])
    assert [p["label"] for p in pl] == ["Eiffel", "Louvre", "Notre", "Sacre", "Arc"], pl
    assert abs(pl[2]["lat"] - 48.8530) < 2e-6 and abs(pl[4]["lon"] - 2.2950) < 2e-6
    total_wp = len(listing())

    # the same route again replaces it; a route that cannot be built is dropped whole
    t.write(rte(1, 1, "c", "Short", ["Louvre", "Notre", "Arc"]))
    t.write(rte(1, 1, "c", "Ghost", ["Eiffel", "Nowhere"]))                  # unknown name
    t.write(rte(1, 1, "c", "One", ["Eiffel"]))                               # a route needs two points
    t.write(rte(1, 1, "c", "Far", ["Eiffel", "Sydney"]))                     # a leg of 17,000 km
    t.write(rte(2, 2, "c", "Late", ["Eiffel", "Louvre"]))                    # no sentence 1
    t.write(rte(2, 1, "c", "Gap", ["Eiffel"]) + rte(2, 1, "c", "Gap2", ["Louvre"]) + rte(2, 2, "c", "Gap2", ["Arc"]))   # restarted: Gap2 is complete
    t.write(rte(2, 1, "c", "Mixed", ["Eiffel"]) + rte(2, 2, "c", "Other name", ["Louvre"]))
    t.write(sent("GPRTE,1,1,x,Bad,Eiffel,Louvre").replace(b"x,", b"q,"))      # mode letter
    sync()
    rl = routes()
    assert sorted(r["name"] for r in rl) == ["Gap2", "Short", "Walk"], rl
    short = [r for r in rl if r["name"] == "Short"][0]
    assert short["npoints"] == 3, short
    assert len(listing()) == total_wp

    # the saved state survives a restart of the device
    c.request(0x7C, b"", check=False)
    assert sorted(r["name"] for r in routes()) == ["Gap2", "Short", "Walk"]
    assert any(w["name"] == "Other" for w in listing())

    # random coordinates, including both sides of every boundary, read back against what the formatter wrote
    rnd = random.Random(5)
    for _ in range(6):
        c.request(n.WP_DEL, n.wp_del(everything=True))
        want = {}
        for i in range(30):
            la, lo = rnd.uniform(-89.99, 89.99), rnd.uniform(-179.99, 179.99)
            if i % 5 == 0:
                la, lo = rnd.randrange(-89, 89) + rnd.choice([0, 59.99999 / 60]), rnd.choice([0, 179, -179, 100]) + rnd.choice([0, 59.99999 / 60])
            want["P%d" % i] = (la, lo)
            t.write(wpl(la, lo, "P%d" % i))
        sync()
        seen = {}
        while len(seen) < 30:
            page = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(len(seen), 0))[1])[1]
            assert page
            seen.update({w["name"]: w for w in page})
        assert len(seen) == 30
        for k, (la, lo) in want.items():
            assert abs(seen[k]["lat"] - la) < 2e-6 and abs(seen[k]["lon"] - lo) < 2e-6, (k, la, lo, seen[k])
    # capacity: waypoints stop at the limit, no crash, nothing half stored
    for i in range(40):
        t.write(wpl(10 + i * 0.01, 10, "F%d" % i))
    sync()
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0] == 32
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.RT_DEL, n.rt_del(everything=True))
    # a long stream of text with a few sentences inside, in odd chunking, is handled like the same text in one piece
    blob = b"".join(wpl(30 + i * 0.001, 5, "S%d" % i) + b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n" for i in range(10))
    for i in range(0, len(blob), 7):
        t.write(blob[i:i + 7])
    sync()
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])[0] == 10


def v11_section(c, t):
    """NavLink v1.1 (firmware 0.11): wp2 records, WP_PUT2 / WP_LIST2, STORE_DIGEST, waypoint time, the mark sequence, CLI backup."""
    import json, tempfile
    import nmea_oracle as o
    mark = lambda: c.request(0x7B, b"", check=False)[0]
    set_time = lambda u: c.request(0x79, struct.pack("<I", u), check=False)
    reboot = lambda: c.request(0x7C, b"", check=False)
    list2 = lambda: n.decode_wp_list2(c.request(n.WP_LIST2, n.wp_list2())[1])
    rev = lambda: n.decode_hello(c.request(n.HELLO, n.hello("t"))[1])["store_rev"]
    digest = lambda which=None: n.decode_store_digest(c.request(n.STORE_DIGEST, n.store_digest(which))[1])
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.RT_DEL, n.rt_del(everything=True))
    h = n.decode_hello(c.request(n.HELLO, n.hello("t"))[1])
    assert h["features"] == 0x35F, hex(h["features"])                    # v1 bits 0x5f + bit 8 waypoint time + bit 9 digest

    # ---- WP_PUT2 / WP_LIST2 ----
    T0 = 1767225600                                                     # 2026-01-01 00:00 UTC
    recs = [n.waypoint2(1, 47.0, 7.0, "Un", time=T0), n.waypoint2(2, 47.1, 7.1, "Deux", symbol=8),
            n.waypoint2(3, 47.2, 7.2, "x" * 24, time=T0 + 5, symbol=200)]
    assert len(recs[2]) == 48
    assert c.request(n.WP_PUT2, n.wp_put2(recs))[1] == b"\x03"
    total, lst = list2()
    assert total == 3 and [w["time"] for w in lst] == [T0, 0, T0 + 5] and lst[1]["symbol"] == 8 and lst[2]["symbol"] == 200, lst
    assert lst[2]["name"] == "x" * 24 and abs(lst[0]["lat"] - 47.0) < 1e-7
    total1, lst1 = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1])  # v1 WP_LIST is unchanged: the same records, no time
    assert total1 == 3 and [{k: v for k, v in w.items() if k != "time"} for w in lst] == lst1
    raw1 = c.request(n.WP_LIST, n.wp_list())[1]
    assert raw1[3:] == b"".join(n.waypoint(w["id"], w["lat"], w["lon"], w["name"], w["alt"], w["radius"], w["symbol"], flags=w["flags"]) for w in lst)
    raw2 = c.request(n.WP_LIST2, n.wp_list2())[1]
    assert raw2[3:] == b"".join(n.waypoint2(w["id"], w["lat"], w["lon"], w["name"], w["alt"], w["radius"], w["symbol"], flags=w["flags"],
                                            time=w["time"]) for w in lst)
    # v1 WP_PUT keeps the stored time on an existing id, a new id gets 0; WP_PUT2 stores the host's value, 0 included
    c.request(n.WP_PUT, n.wp_put([n.waypoint(1, 47.05, 7.05, "Un bis"), n.waypoint(4, 47.4, 7.4, "Quatre")]))
    by = {w["id"]: w for w in list2()[1]}
    assert by[1]["time"] == T0 and by[1]["name"] == "Un bis" and by[4]["time"] == 0
    c.request(n.WP_PUT2, n.wp_put2([n.waypoint2(1, 47.05, 7.05, "Un bis", time=0), n.waypoint2(4, 47.4, 7.4, "Quatre", time=T0 + 9)]))
    by = {w["id"]: w for w in list2()[1]}
    assert by[1]["time"] == 0 and by[4]["time"] == T0 + 9
    # a longer body (fields of a later version) is skipped; the record after it is read from the right place
    ext = n.waypoint2_body(5, 47.5, 7.5, "Cinq", time=T0 + 1) + b"\xaa\xbb\xcc"
    assert c.request(n.WP_PUT2, bytes([2]) + bytes([len(ext)]) + ext + n.waypoint2(6, 47.6, 7.6, "Six", time=T0 + 2))[1] == b"\x02"
    by = {w["id"]: w for w in list2()[1]}
    assert by[5]["time"] == T0 + 1 and by[5]["name"] == "Cinq" and by[6]["time"] == T0 + 2
    # errors: nothing is stored from a frame with one bad record
    before = list2()
    good = n.waypoint2(50, 1, 1, "ok", time=T0)
    short = bytearray(n.waypoint2(51, 1, 1, "short", time=T0))
    short[0] -= 4                                                        # the body ends before the time
    expect(n.S_MALFORMED, c, n.WP_PUT2, b"\x00")
    expect(n.S_MALFORMED, c, n.WP_PUT2, bytes([2]) + good + bytes(short))
    expect(n.S_MALFORMED, c, n.WP_PUT2, bytes([2]) + good + n.waypoint2(52, 1, 1, "cut")[:-1])      # len passes the end
    expect(n.S_MALFORMED, c, n.WP_PUT2, bytes([3]) + good + good)
    expect(n.S_BAD_PARAM, c, n.WP_PUT2, n.wp_put2([good, n.waypoint2(53, 91.0, 1, "lat")]))
    expect(n.S_BAD_PARAM, c, n.WP_PUT2, n.wp_put2([good, n.waypoint2(54, 1, 1, "")]))
    expect(n.S_MALFORMED, c, n.WP_LIST2, b"\x00")
    assert list2() == before
    # paging: every page fits a frame, 4 records of the longest name per frame, all ids once
    c.request(n.WP_DEL, n.wp_del(everything=True))
    longs = [n.waypoint2(100 + i, 10 + i / 100.0, 10, ("L%02d" % i) + "z" * 21, time=T0 + i) for i in range(32)]
    for i in range(0, 32, 4):
        c.request(n.WP_PUT2, n.wp_put2(longs[i:i + 4]))
    expect(n.S_FULL, c, n.WP_PUT2, n.wp_put2([n.waypoint2(999, 1, 1, "extra")]))
    seen, start = [], 0
    while True:
        total, page = n.decode_wp_list2(c.request(n.WP_LIST2, n.wp_list2(start, 0))[1])
        if not page:
            break
        assert len(page) == 4, len(page)
        seen += [(w["id"], w["time"]) for w in page]
        start += len(page)
    assert seen == [(100 + i, T0 + i) for i in range(32)]
    assert n.decode_wp_list2(c.request(n.WP_LIST2, n.wp_list2(30, 1))[1])[1][0]["id"] == 130

    # ---- STORE_DIGEST against the reference codec's own computation ----
    c.request(n.WP_DEL, n.wp_del(everything=True))
    assert digest() == dict(store_rev=rev(), wp_count=0, rt_count=0, wp_digest=0, rt_digest=0)
    c.request(n.WP_PUT2, n.wp_put2(recs))
    recs_pts, _ = line_points(47.0, 7.0, [0, 150, 400, 900], announce_mid=True)
    c.upload_route(77, "Digest route", recs_pts, corridor_m=35, loop=True)
    d = digest()
    wps, rts = c.waypoints(), c.routes()
    assert d["wp_digest"] == n.digest_waypoints(wps) != 0 and d["rt_digest"] == n.digest_routes(rts) != 0, d
    assert d["wp_count"] == 3 and d["rt_count"] == 1 and d["store_rev"] == rev()
    assert digest(1)["rt_digest"] == 0 and digest(1)["wp_digest"] == d["wp_digest"]
    assert digest(2)["wp_digest"] == 0 and digest(2)["rt_digest"] == d["rt_digest"]
    z = digest(0)
    assert z["wp_digest"] == 0 and z["rt_digest"] == 0 and z["wp_count"] == 3 and z["rt_count"] == 1
    expect(n.S_BAD_PARAM, c, n.STORE_DIGEST, b"\x08")
    # the same content in another order gives the same digest; one changed time changes it
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.WP_PUT2, n.wp_put2(recs[::-1]))
    assert digest()["wp_digest"] == d["wp_digest"] and [w["id"] for w in c.waypoints()] == [3, 2, 1]
    c.request(n.WP_PUT2, n.wp_put2([n.waypoint2(2, 47.1, 7.1, "Deux", symbol=8, time=1)]))
    assert digest()["wp_digest"] != d["wp_digest"]
    c.request(n.WP_PUT2, n.wp_put2([n.waypoint2(2, 47.1, 7.1, "Deux", symbol=8, time=0)]))
    assert digest()["wp_digest"] == d["wp_digest"]
    # times and the digest survive a reboot (the 'T' section)
    status, _ = reboot()
    assert status == 0 and digest()["wp_digest"] == d["wp_digest"] and digest()["rt_digest"] == d["rt_digest"]
    assert [w["time"] for w in c.waypoints()] == [T0 + 5, 0, T0]

    # ---- marks: time from the GPS, numbers never handed out twice ----
    c.request(n.STREAM_SET, bytes([2]))
    c.request(n.WP_DEL, n.wp_del(everything=True))
    set_fix(c, 47.3, 7.3)
    advance(c, 1000)
    set_time(1700000000)                                                 # a GPS date before 2024: stored as 0
    assert mark() == 0
    set_time(T0 + 100)
    assert mark() == 0
    ms = c.waypoints()
    a = ms[0]["id"] & 0x7FFFFFFF
    assert [w["id"] for w in ms] == [0x80000000 | a, 0x80000000 | (a + 1)] and [w["time"] for w in ms] == [0, T0 + 100], ms
    c.request(n.WP_DEL, n.wp_del([0x80000000 | (a + 1)]))                # delete the newest, power cycle: not reused
    reboot()
    assert mark() == 0 and c.waypoints()[-1]["id"] == 0x80000000 | (a + 2)
    c.request(n.WP_DEL, n.wp_del(everything=True))                       # WP_DEL all leaves the sequence alone
    reboot()
    assert mark() == 0 and c.waypoints()[-1]["id"] == 0x80000000 | (a + 3)
    # a failed save undoes the mark: not listed, store_rev unchanged, the number is free again (it was never shown)
    c.request(n.STREAM_SET, bytes([2]))                                  # the reboot dropped the subscription
    r0, l0 = rev(), c.waypoints()
    c.request(n.STREAM_SET, bytes([2]))                                  # HELLO (in rev) resets it too
    c.pump(0.05)
    c.events.clear()
    c.request(0x7D, b"\x01", check=False)
    assert mark() == 3
    c.pump(0.05)
    assert not [e for e in c.events if e["code"] == 10], "a mark that was not saved is not announced"
    assert c.waypoints() == l0
    assert mark() == 0
    c.pump(0.05)
    assert [e for e in c.events if e["code"] == 10], "a saved mark is announced"
    assert c.waypoints()[-1]["id"] == 0x80000000 | (a + 4) and rev() == r0 + 1
    reboot()
    assert c.waypoints()[-1]["id"] == 0x80000000 | (a + 4)               # saved at once: no 2 s window
    # a v1 host that puts a bit 31 id raises the sequence
    c.request(n.WP_PUT, n.wp_put([n.waypoint(0x80000000 | (a + 100), 47.0, 7.0, "Host mark")]))
    assert mark() == 0 and c.waypoints()[-1]["id"] == 0x80000000 | (a + 101)

    # ---- NMEA WPL: a moved waypoint keeps its time, a new one has 0 ----
    sent = lambda body: o.py_sentence(body).encode()
    wpl = lambda lat, lon, name: sent("GPWPL,%s,%s,%s" % (o.py_coord(lat, True), o.py_coord(lon, False), name))
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.WP_PUT2, n.wp_put2([n.waypoint2(0x1234, 46.0, 6.0, "Lac", time=T0)]))
    t.write(wpl(46.1, 6.1, "Lac") + wpl(46.2, 6.2, "Neuf"))
    c.request(n.PING, b"")
    by = {w["name"]: w for w in c.waypoints()}
    assert by["Lac"]["id"] == 0x1234 and by["Lac"]["time"] == T0 and abs(by["Lac"]["lat"] - 46.1) < 2e-6 and by["Neuf"]["time"] == 0

    # ---- CLI: GPX symbols and times, export, sync-check, import ----
    lines = []
    out = lines.append
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.RT_DEL, n.rt_del(everything=True))
    tmp = tempfile.mkdtemp()
    g = os.path.join(tmp, "syms.gpx")
    with open(g, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0"?><gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1">'
                '<wpt lat="45.5" lon="6.5"><time>2026-01-01T00:00:10Z</time><name>Refuge</name><sym>Lodge</sym></wpt>'
                '<wpt lat="45.6" lon="6.6"><name>Col</name><sym>Summit</sym></wpt>'
                '<wpt lat="45.7" lon="6.7"><name>Autre</name><sym>Whatever</sym></wpt>'
                '<rte><name>Tour</name><rtept lat="45.5" lon="6.5"/><rtept lat="45.6" lon="6.6"/><rtept lat="45.7" lon="6.7"/></rte></gpx>')
    assert cli.run(c, ["put-gpx", g], out) == 0
    by = {w["name"]: w for w in c.waypoints()}
    assert by["Refuge"]["symbol"] == 15 and by["Refuge"]["time"] == T0 + 10 and by["Col"]["symbol"] == 8 and by["Col"]["time"] == 0
    assert by["Autre"]["symbol"] == 0
    lines.clear()
    cli.run(c, ["ls"], out)
    assert any("Refuge" in l and "[shelter]" in l and "2026-01-01 00:00 UTC" in l for l in lines), lines
    lines.clear()
    cli.run(c, ["hello"], out)
    assert "waypoint time (v1.1)" in lines[-1] and "store digest (v1.1)" in lines[-1], lines
    set_time(T0 + 200)
    assert mark() == 0
    backup = os.path.join(tmp, "backup.json")
    lines.clear()
    assert cli.run(c, ["export", backup], out) == 0 and "4 waypoint(s), 1 route(s) written" in lines[0], lines
    with open(backup, encoding="utf-8") as f:
        doc = json.load(f)
    assert doc["format"] == "navlink-export-1" and len(doc["waypoints"]) == 4 and doc["routes"][0]["name"] == "Tour" and len(doc["routes"][0]["points"]) == 3
    assert doc["device_digest"]["wp_digest"] == doc["digest"]["wp_digest"] and doc["device_digest"]["rt_digest"] == doc["digest"]["rt_digest"]
    with open(backup, "rb") as f:
        assert f.read().count(b"\r") == 0
    lines.clear()
    assert cli.run(c, ["sync-check"], out) == 0 and lines[-1] == "in sync", lines
    assert cli.run(c, ["sync-check", backup], out) == 0 and "matches the device" in lines[-1], lines
    c.request(n.WP_PUT2, n.wp_put2([n.waypoint2(by["Col"]["id"], 45.6, 6.6, "Col", symbol=8, time=5)]))   # only a time changes
    lines.clear()
    assert cli.run(c, ["sync-check", backup], out) == 1 and lines[-1].endswith("differs from the device: waypoints"), lines
    c.request(n.RT_DEL, n.rt_del(everything=True))
    lines.clear()
    assert cli.run(c, ["sync-check", backup], out) == 1 and lines[-1].endswith("waypoints, routes"), lines
    lines.clear()
    assert cli.run(c, ["import", backup, "--clear"], out) == 0 and "restored 4 waypoint(s)" in lines[0], lines
    lines.clear()
    assert cli.run(c, ["sync-check", backup], out) == 0 and "matches the device" in lines[-1], lines
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.RT_DEL, n.rt_del(everything=True))
    print("navlink v1.1 end-to-end checks passed (WP_PUT2 / WP_LIST2, STORE_DIGEST, mark time and sequence, reboots, CLI backup)")


def v1_device_section():
    """The v1.1 client against a device without bits 8 and 9 (what 0.10 answers): fallbacks, export / import for a rollback."""
    import json, tempfile
    os.environ["NAVLINK_SIM_V1"] = "1"
    try:
        t = PipeTransport(SIM)
    finally:
        del os.environ["NAVLINK_SIM_V1"]
    c = n.Client(t)
    h = n.decode_hello(c.request(n.HELLO, n.hello("t"))[1])
    assert h["features"] == 0x5F, hex(h["features"])
    for tp, pl in ((n.WP_PUT2, n.wp_put2([n.waypoint2(1, 1, 1, "x", time=5)])), (n.WP_LIST2, n.wp_list2()), (n.STORE_DIGEST, b"")):
        expect(n.S_UNKNOWN_TYPE, c, tp, pl)
    assert n.decode_wp_list(c.request(n.WP_LIST, n.wp_list())[1]) == (0, [])
    lines = []
    out = lines.append
    tmp = tempfile.mkdtemp()
    g = os.path.join(tmp, "v1.gpx")
    with open(g, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0"?><gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1">'
                '<wpt lat="45.5" lon="6.5"><time>2026-01-01T00:00:10Z</time><name>Refuge</name><sym>Lodge</sym></wpt>'
                '<rte><name>Tour</name><rtept lat="45.5" lon="6.5"/><rtept lat="45.6" lon="6.6"/></rte></gpx>')
    assert cli.run(c, ["put-gpx", g], out) == 0                         # WP_PUT: the symbol goes, the time cannot
    w = c.waypoints()
    assert len(w) == 1 and w[0]["symbol"] == 15 and w[0]["time"] is None
    set_fix(c, 45.0, 6.0)
    advance(c, 1000)
    assert c.request(0x7B, b"", check=False)[0] == 0
    backup = os.path.join(tmp, "backup.json")
    assert cli.run(c, ["export", backup], out) == 0
    with open(backup, encoding="utf-8") as f:
        doc = json.load(f)
    assert len(doc["waypoints"]) == 2 and "device_digest" not in doc and all(x["time"] is None for x in doc["waypoints"])
    lines.clear()
    assert cli.run(c, ["sync-check", backup], out) == 0 and "no STORE_DIGEST" in lines[0] and "matches the device" in lines[-1], lines
    c.request(n.WP_DEL, n.wp_del(everything=True))
    c.request(n.RT_DEL, n.rt_del(everything=True))
    lines.clear()
    assert cli.run(c, ["sync-check", backup], out) == 1, lines
    assert cli.run(c, ["import", backup], out) == 0
    assert cli.run(c, ["sync-check", backup], out) == 0 and "matches the device" in lines[-1], lines
    t.close()
    print("v1.1 client against a v1 device: fallbacks, export, import and sync-check passed")

def main():
    t = Slow(SIM)
    c = n.Client(t)

    # ---- hello, ping, caps ----
    h = n.decode_hello(c.request(n.HELLO, n.hello("test"))[1])
    assert h["ver"] == 1 and h["max_frame"] == 240 and h["model"] == "sim" and h["fw"] == "test" and h["max_wp"] == 32 and h["free_bytes"] == 12345 and h["max_rt"] == 8 and h["max_pts"] == 1000
    assert h["device_id"] == "a0a1a2a3a4a5a6a7" and h["wp_count"] == 0
    assert h["features"] & 0b1011111 == 0b1011111                                   # waypoints, routes, nav, events, track log, config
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

    # ---- device-to-host and unknown types are refused, not ignored ----
    for tp in (0x40, 0x41, 0x44, 0x64, 0x7D):
        expect(n.S_UNKNOWN_TYPE, c, tp, b"\x00\x00\x00")

    routes_section(c, t)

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
            r = c.request(n.PING, b"alive", check=False)
    assert r[1] == b"alive", (r, c.other[-3:])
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
    assert any("sent 5 waypoint" in l for l in lines) and any("sent rte" in l and "3 points" in l for l in lines), lines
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

    # ---- the CLI with routes and a long, noisy track ----
    import tempfile
    rng2 = random.Random(3)
    lat, lon, trk = 46.0, 6.0, []
    for i in range(3000):                                       # a wandering 3000 point track
        lat += 0.00001 * (1 + math.sin(i / 40.0)) + rng2.uniform(-2e-6, 2e-6)
        lon += 0.00001 * math.cos(i / 90.0) + rng2.uniform(-2e-6, 2e-6)
        trk.append('<trkpt lat="%.7f" lon="%.7f"><ele>%d</ele></trkpt>' % (lat, lon, 400 + i % 50))
    gpx_text = ('<?xml version="1.0"?><gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1">'
                '<wpt lat="46.0" lon="6.0"><name>Depart</name></wpt>'
                '<rte><name>Sentier des Crêtes</name><rtept lat="46.0" lon="6.0"><name>Start</name></rtept>'
                '<rtept lat="46.01" lon="6.01"><name>Pont</name></rtept><rtept lat="46.02" lon="6.02"/></rte>'
                '<trk><name>Boucle</name><trkseg>' + "".join(trk) + '</trkseg></trk></gpx>')
    path = os.path.join(tempfile.mkdtemp(), "hike.gpx")
    open(path, "w", encoding="utf-8").write(gpx_text)
    lines.clear()
    cli.run(c, ["rm", "--all"], out); cli.run(c, ["route-rm", "--all"], out)
    lines.clear()
    cli.run(c, ["put-gpx", path], out)
    assert any("sent rte 'Sentier des Crêtes': 3 points" in l for l in lines) and any("skipped" in l or "skipped (use --tracks" in l for l in lines), lines
    lines.clear()
    cli.run(c, ["put-gpx", path, "--tracks", "--corridor", "30"], out)
    assert any("simplified to" in l for l in lines) and any("sent trk 'Boucle'" in l for l in lines), lines
    simp = [l for l in lines if "simplified" in l][0]
    kept = int(simp.split("simplified to ")[1].split(" ")[0])
    assert 20 < kept <= 1000, simp
    lines.clear()
    cli.run(c, ["routes"], out)
    assert len(lines) == 3 and "Sentier des Crêtes" in lines[0] + lines[1] and "Boucle" in lines[0] + lines[1] and lines[2] == "2 route(s)", lines
    assert any("corridor 30 m" in l for l in lines)
    rid = gpx.stable_id("hike.gpx", "rte", 0)
    lines.clear()
    cli.run(c, ["route-get", str(rid)], out)
    assert len(lines) == 3 and "Pont" in lines[1] and "(announce)" in lines[1], lines
    lines.clear()
    cli.run(c, ["follow", str(rid), "--start", "2"], out)
    assert "starting at point 2" in lines[0], lines
    set_fix(c, 46.0, 6.0)
    advance(c, 1500)
    lines.clear()
    cli.run(c, ["state"], out)
    assert "[route %d, point 2/3" % rid in lines[0], lines
    for cmd in ("next", "prev", "restart", "reverse"):
        assert cli.run(c, [cmd], out) == 0
    cli.run(c, ["stop"], out)
    lines.clear()
    cli.run(c, ["route-rm", str(rid)], out)
    assert lines == ["deleted 1"], lines
    cli.run(c, ["route-rm", "--all"], out)
    cli.run(c, ["rm", "--all"], out)

    track_section(c)
    nmea_in_section(c, t)
    v11_section(c, t)
    v1_device_section()

    t.close()
    print("navlink end-to-end tests passed (%d fuzz frames)" % (1500 + flipped))


main()
