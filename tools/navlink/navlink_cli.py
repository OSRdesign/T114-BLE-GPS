#!/usr/bin/env python3
"""NavLink command line tool: talk to a T114 over USB or Bluetooth.

  navlink_cli.py --usb COM13 hello
  navlink_cli.py --ble state                      (scans for the NavLink service; pair the board in the OS first)
  navlink_cli.py --usb COM13 goto 48.8584 2.2945 "Tour Eiffel"
  navlink_cli.py --usb COM13 put-gpx examples/paris.gpx
  navlink_cli.py --usb COM13 ls | goto-id 1234 | rm 1234 | rm --all | pause | resume | stop | cfg radius=30 | watch
  navlink_cli.py --usb COM13 put-gpx hike.gpx --tracks      (routes; tracks are simplified to fit the device)
  navlink_cli.py --usb COM13 routes | route-get ID | route-rm ID | follow ID [--reverse] [--start nearest|first|N]
  navlink_cli.py --usb COM13 next | prev | restart | reverse
  navlink_cli.py --usb COM13 trk-info | trk-get walk.gpx [--waypoints] | trk-clear | trk-on | trk-off
  navlink_cli.py --usb COM13 export backup.json | import backup.json [--clear] | sync-check [backup.json]

Needs pyserial for USB and bleak for Bluetooth (pip install pyserial bleak).
"""
import argparse, json, os, queue, struct, sys, threading, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gpx
import navlink as n

SERVICE_UUID = "62d85b40-fb67-4348-9685-fee25e6a0001"
RX_UUID = "62d85b40-fb67-4348-9685-fee25e6a0002"
TX_UUID = "62d85b40-fb67-4348-9685-fee25e6a0003"


class SerialTransport:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 115200, timeout=0)
        time.sleep(0.2)

    def write(self, data):
        self.s.write(data)
        self.s.flush()

    def read(self, timeout):
        end = time.time() + timeout
        while True:
            data = self.s.read(4096)
            if data or time.time() >= end:
                return data
            time.sleep(0.005)

    def close(self):
        self.s.close()


class BleTransport:
    """bleak runs in its own thread; write() / read() are synchronous like the serial one."""

    def __init__(self, address=None, scan_s=8.0):
        import asyncio
        self.q = queue.Queue()
        self.loop = asyncio.new_event_loop()
        self.ready = threading.Event()
        self.error = None
        self.address, self.scan_s = address, scan_s
        threading.Thread(target=self._run, daemon=True).start()
        self.ready.wait(60)
        if self.error:
            raise self.error

    def _run(self):
        import asyncio
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._main())

    async def _main(self):
        import asyncio
        from bleak import BleakClient, BleakScanner
        self.stop = asyncio.Event()
        self.client = None
        last = None
        for attempt in range(4):       # a board that has just dropped a link needs a moment before it is found again
            try:
                target = self.address
                if not target:
                    found = await BleakScanner.discover(timeout=self.scan_s, return_adv=True)
                    for dev, adv in found.values():
                        if SERVICE_UUID in [u.lower() for u in adv.service_uuids]:
                            target = dev
                            break
                    if not target:
                        raise RuntimeError("no device advertising the NavLink service found (is it on, and not connected to another host?)")
                self.client = BleakClient(target, timeout=20)
                await self.client.connect()
                await self.client.start_notify(TX_UUID, lambda _, data: self.q.put(bytes(data)))
                last = None
                break
            except Exception as e:
                last = e
                try:
                    if self.client is not None:
                        await self.client.disconnect()
                except Exception:
                    pass
                await asyncio.sleep(2.0)
        if last is not None:
            self.error = last
            self.ready.set()
            return
        self.ready.set()
        await self.stop.wait()
        try:
            await self.client.disconnect()
        except Exception:
            pass

    def write(self, data):
        import asyncio
        chunk = max(20, getattr(self.client, "mtu_size", 23) - 3)

        async def go():
            for i in range(0, len(data), chunk):
                await self.client.write_gatt_char(RX_UUID, data[i:i + chunk], response=False)

        asyncio.run_coroutine_threadsafe(go(), self.loop).result(10)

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

    def close(self):
        if getattr(self, "stop", None) is not None:
            self.loop.call_soon_threadsafe(self.stop.set)
        time.sleep(1.0)


def scan(seconds=6.0, out=print):
    import asyncio
    from bleak import BleakScanner

    async def go():
        found = await BleakScanner.discover(timeout=seconds, return_adv=True)
        n_found = 0
        for dev, adv in found.values():
            has = SERVICE_UUID in [u.lower() for u in adv.service_uuids]
            if has or (dev.name or adv.local_name or "").startswith("T114"):
                out("%s  %-12s  rssi %s  %s" % (dev.address, dev.name or adv.local_name, adv.rssi, "NavLink" if has else ""))
                n_found += 1
        if not n_found:
            out("nothing found")

    asyncio.run(go())


# ---------------------------------------------------------------------------

def fmt_wp(w):
    alt = "" if w["alt"] is None else "  %d m" % w["alt"]
    rad = "" if not w["radius"] else "  r=%d m" % w["radius"]
    sym = "" if not w["symbol"] else "  [%s]" % (n.SYMBOLS[w["symbol"]] if w["symbol"] < len(n.SYMBOLS) else "symbol %d" % w["symbol"])
    when = "" if not w.get("time") else "  " + time.strftime("%Y-%m-%d %H:%M UTC", time.gmtime(w["time"]))
    return "%10d  %10.6f %11.6f  %s%s%s%s%s" % (w["id"], w["lat"], w["lon"], w["name"], alt, rad, sym, when)


def all_waypoints(c):
    return c.waypoints()   # WP_LIST2 (with time) when the device has it, else WP_LIST


EXPORT_FORMAT = "navlink-export-1"


def export_store(c, path, out=print):
    """Writes every waypoint and route (all fields, times when the device has them) to a JSON file: the host side backup."""
    h = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
    wps = c.waypoints()
    rts = c.routes()
    doc = dict(format=EXPORT_FORMAT, exported=int(time.time()),
               device=dict(model=h["model"], fw=h["fw"], device_id=h["device_id"], features=h["features"], store_rev=h["store_rev"],
                           wp_count=h["wp_count"], rt_count=h["rt_count"]),
               waypoints=[{k: w[k] for k in ("id", "lat", "lon", "alt", "radius", "symbol", "flags", "name", "time")} for w in wps],
               routes=[dict(id=e["id"], name=e["name"], flags=e["flags"], corridor=e["corridor"], length_m=e["length_m"],
                            points=[{k: p[k] for k in ("lat", "lon", "flags", "label")} for p in pts]) for e, pts in rts],
               digest=dict(wp_digest=n.digest_waypoints(wps), rt_digest=n.digest_routes([(e, pts) for e, pts in rts])))
    if h["features"] & n.F_STORE_DIGEST:
        doc["device_digest"] = n.decode_store_digest(c.request(n.STORE_DIGEST, n.store_digest())[1])
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(doc, f, indent=1, ensure_ascii=False)
        f.write("\n")
    out("%d waypoint(s), %d route(s) written to %s (store revision %d)" % (len(wps), len(rts), path, h["store_rev"]))
    if len(wps) != h["wp_count"] or len(rts) != h["rt_count"]:
        out("warning: HELLO reported %d waypoint(s) and %d route(s); the store changed during the export" % (h["wp_count"], h["rt_count"]))
        return 1
    return 0


def load_export(path):
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    if doc.get("format") != EXPORT_FORMAT:
        raise ValueError("%s is not a NavLink export" % path)
    return doc


def _route_pairs(doc):
    return [(dict(id=r["id"], flags=r["flags"], corridor=r["corridor"], npoints=len(r["points"]), name=r["name"]), r["points"]) for r in doc["routes"]]


def import_store(c, path, out=print, clear=False):
    """Puts the waypoints and routes of an export back (same ids, so they replace). Times only reach a device with bit 8."""
    doc = load_export(path)
    h = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
    v2 = bool(h["features"] & n.F_WP_EXT)
    if clear:
        c.request(n.WP_DEL, n.wp_del(everything=True))
        c.request(n.RT_DEL, n.rt_del(everything=True))
    have = {w["id"] for w in c.waypoints()}
    new = sum(1 for w in doc["waypoints"] if w["id"] not in have)
    if len(have) + new > h["max_wp"]:
        out("the device has room for %d waypoint(s), the file needs %d more than it holds" % (h["max_wp"], len(have) + new - h["max_wp"]))
        return 1
    mk = n.waypoint2 if v2 else n.waypoint
    recs = []
    for w in doc["waypoints"]:
        k = dict(alt=w["alt"], radius_m=w["radius"], symbol=w["symbol"], flags=w["flags"])
        if v2:
            k["time"] = w.get("time") or 0
        recs.append(mk(w["id"], w["lat"], w["lon"], w["name"], **k))
    c.put_waypoints(recs, v2)
    for r in doc["routes"]:
        pts = [n.route_point(p["lat"], p["lon"], p["label"], p["flags"]) for p in r["points"]]
        c.upload_route(r["id"], r["name"], pts, loop=bool(r["flags"] & 1), corridor_m=r["corridor"])
    out("restored %d waypoint(s)%s and %d route(s) from %s" % (len(recs), "" if v2 or not any(w.get("time") for w in doc["waypoints"]) else
                                                              " (this firmware keeps no times)", len(doc["routes"]), path))
    return 0


def sync_check(c, path=None, out=print):
    """Is the host's copy the same as the device? Compares the device's STORE_DIGEST with the digest of what it lists (and of a file)."""
    h = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
    wps, rts = c.waypoints(), c.routes()
    listed = (n.digest_waypoints(wps), n.digest_routes(rts))
    ok = True
    if h["features"] & n.F_STORE_DIGEST:
        d = n.decode_store_digest(c.request(n.STORE_DIGEST, n.store_digest())[1])
        dev = (d["wp_digest"], d["rt_digest"])
        out("device digest: waypoints %08x, routes %08x (store revision %d, %d waypoint(s), %d route(s))" % (dev + (d["store_rev"], d["wp_count"], d["rt_count"])))
        if dev != listed:
            out("the listing does not match the device digest (the store changed while reading?)")
            ok = False
    else:
        out("this firmware has no STORE_DIGEST (feature bit 9): comparing the listing only")
        dev = listed
    if path:
        doc = load_export(path)
        filed = (n.digest_waypoints(doc["waypoints"]), n.digest_routes(_route_pairs(doc)))
        same = [name for name, a, b in (("waypoints", filed[0], dev[0]), ("routes", filed[1], dev[1])) if a == b]
        if len(same) == 2:
            out("%s matches the device" % path)
        else:
            out("%s differs from the device: %s" % (path, ", ".join(x for x in ("waypoints", "routes") if x not in same)))
            ok = False
    elif ok:
        out("in sync")
    return 0 if ok else 1


def fmt_state(s):
    if not s["active"]:
        return "no target"
    flags = [f for f, on in (("paused", s["paused"]), ("no GPS", not s["gps_ok"]), ("ARRIVED", s["arrived"])) if on]
    hd = "-" if s["heading"] is None else "%.0f" % s["heading"]
    eta = "-" if s["eta_s"] is None else "%d s" % s["eta_s"]
    where = "" if s["mode"] != "route" else " [route %d, point %d/%d, xte %.1f m, %d m left]" % (s["route_id"], s["leg"] + 1, s["legs"], s["xte_m"], s["remaining_m"])
    flags += ["OFF ROUTE"] if s["off_route"] else []
    return "%s to %.6f, %.6f  distance %.1f m  bearing %.1f  heading %s  speed %.1f m/s  eta %s %s%s" % (
        s["mode"], s["target"][0], s["target"][1], s["distance_m"], s["bearing"], hd, s["speed_ms"], eta, " ".join(flags), where)


def route_records(pts, labelled):
    recs = []
    for i, p in enumerate(pts):
        label = (p.get("name") or "") if labelled else ""
        recs.append(n.route_point(p["lat"], p["lon"], label, 1 if (label and 0 < i < len(pts) - 1) else 0))
    return recs


def put_gpx(c, path, out=print, tracks=False, corridor=0, tolerance=10.0):
    data = gpx.parse_gpx(path)
    hello = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
    base = os.path.basename(path)
    v2 = bool(hello["features"] & n.F_WP_EXT)   # WP_PUT2 carries the GPX <time>
    recs = []
    for i, p in enumerate(data["waypoints"]):
        name = p["name"] or "WP%d" % (i + 1)
        k = dict(alt=None if p["ele"] is None else round(p["ele"]), symbol=gpx.symbol_for(p["sym"]))
        if v2:
            recs.append(n.waypoint2(gpx.stable_id(base, "wpt", i), p["lat"], p["lon"], name, time=p["time"] or 0, **k))
        else:
            recs.append(n.waypoint(gpx.stable_id(base, "wpt", i), p["lat"], p["lon"], name, **k))
    room = max(0, hello["max_wp"] - hello["wp_count"])
    if len(recs) > room:
        out("warning: the device holds %d waypoints (%d used), only the first %d of the file will be sent" % (hello["max_wp"], hello["wp_count"], room))
        recs = recs[:room]
    batches, cur, size = [], [], 1          # a frame carries the count byte and as many records as fit
    for r in recs:
        if cur and size + len(r) > n.MAX_PAYLOAD:
            batches.append(cur)
            cur, size = [], 1
        cur.append(r)
        size += len(r)
    if cur:
        batches.append(cur)
    sent = 0
    for batch in batches:
        c.request(n.WP_PUT2 if v2 else n.WP_PUT, n.wp_put(batch))
        sent += len(batch)
    out("sent %d waypoint(s) from %s" % (sent, base))

    if not hello["features"] & 2:
        if data["routes"] or data["tracks"]:
            out("note: this firmware has no route support; routes and tracks in the file were not sent")
        return sent
    routes_sent = 0
    items = [("rte", i, r["name"], r["points"], True) for i, r in enumerate(data["routes"])]
    if tracks:
        items += [("trk", i, t["name"], t["points"], False) for i, t in enumerate(data["tracks"])]
    elif data["tracks"]:
        out("note: %d track(s) in the file were skipped (use --tracks to send them as routes)" % len(data["tracks"]))
    for kind, i, name, pts, labelled in items:
        if len(pts) < 2:
            out("skipped %s '%s': needs at least 2 points" % (kind, name))
            continue
        fitted, tol = gpx.fit(pts, hello["max_pts"], tolerance) if not labelled else (pts, 0)
        if labelled and len(pts) > hello["max_pts"]:
            fitted, tol = gpx.fit(pts, hello["max_pts"], tolerance)
        if len(fitted) < len(pts):
            out("%s '%s': %d points simplified to %d (tolerance %.0f m)" % (kind, name, len(pts), len(fitted), tol))
        try:
            length, rev = c.upload_route(gpx.stable_id(base, kind, i), name or "route", route_records(fitted, labelled), corridor_m=corridor)
        except n.NavLinkError as e:
            out("%s '%s' refused: %s" % (kind, name, e))
            continue
        routes_sent += 1
        out("sent %s '%s': %d points, %.1f km" % (kind, name, len(fitted), length / 1000.0))
    return sent + routes_sent


def run(c, argv, out=print):
    """Execute one command on an open Client. Returns 0 on success."""
    ap = argparse.ArgumentParser(prog="navlink", add_help=False)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("hello")
    sub.add_parser("ping")
    sub.add_parser("state")
    sub.add_parser("ls")
    g = sub.add_parser("goto")
    g.add_argument("lat", type=float)
    g.add_argument("lon", type=float)
    g.add_argument("name", nargs="?", default="")
    gi = sub.add_parser("goto-id")
    gi.add_argument("id", type=lambda v: int(v, 0))
    pu = sub.add_parser("put")
    pu.add_argument("lat", type=float)
    pu.add_argument("lon", type=float)
    pu.add_argument("name")
    pu.add_argument("--id", type=lambda v: int(v, 0))
    pu.add_argument("--alt", type=int)
    pu.add_argument("--radius", type=int, default=0)
    pg = sub.add_parser("put-gpx")
    pg.add_argument("file")
    pg.add_argument("--tracks", action="store_true", help="also send <trk> tracks (simplified) as routes")
    pg.add_argument("--corridor", type=int, default=0, help="corridor width in metres, 0 = device default")
    pg.add_argument("--tolerance", type=float, default=10.0, help="simplification tolerance in metres")
    sub.add_parser("routes")
    rg = sub.add_parser("route-get")
    rg.add_argument("id", type=lambda v: int(v, 0))
    rr = sub.add_parser("route-rm")
    rr.add_argument("ids", nargs="*", type=lambda v: int(v, 0))
    rr.add_argument("--all", action="store_true")
    fo = sub.add_parser("follow")
    fo.add_argument("id", type=lambda v: int(v, 0))
    fo.add_argument("--reverse", action="store_true")
    fo.add_argument("--start", default="first", help="first, nearest, or a point number (1 based)")
    for name in ("next", "prev", "restart", "reverse"):
        sub.add_parser(name)
    rm = sub.add_parser("rm")
    rm.add_argument("ids", nargs="*", type=lambda v: int(v, 0))
    rm.add_argument("--all", action="store_true")
    for name in ("stop", "pause", "resume"):
        sub.add_parser(name)
    sub.add_parser("trk-info")
    tg = sub.add_parser("trk-get")
    tg.add_argument("file", help="GPX file to write")
    tg.add_argument("--waypoints", action="store_true", help="also write the device's waypoints (marks included)")
    sub.add_parser("trk-clear")
    sub.add_parser("trk-on")
    sub.add_parser("trk-off")
    cf = sub.add_parser("cfg")
    cf.add_argument("pairs", nargs="*", help="key=value with key in " + ", ".join(n.CFG_KEYS))
    ex = sub.add_parser("export")
    ex.add_argument("file", help="JSON file to write (every waypoint and route: the host backup)")
    im = sub.add_parser("import")
    im.add_argument("file", help="JSON file written by export")
    im.add_argument("--clear", action="store_true", help="delete every waypoint and route first (exact restore)")
    sc = sub.add_parser("sync-check")
    sc.add_argument("file", nargs="?", help="also compare with an export file")
    w = sub.add_parser("watch")
    w.add_argument("--seconds", type=float, default=0)
    a = ap.parse_args(argv)

    if a.cmd == "hello":
        h = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
        out("%s firmware %s, protocol %d, frame %d bytes, device %s" % (h["model"], h["fw"], h["ver"], h["max_frame"], h["device_id"]))
        out("waypoints %d of %d, routes %d of %d (up to %d points), store revision %d, free about %d bytes" % (
            h["wp_count"], h["max_wp"], h["rt_count"], h["max_rt"], h["max_pts"], h["store_rev"], h["free_bytes"]))
        feats = [name for bit, name in enumerate(n.FEATURE_NAMES) if h["features"] >> bit & 1]
        out("features: " + ", ".join(feats))
    elif a.cmd == "ping":
        t0 = time.time()
        c.request(n.PING, b"ping")
        out("%.0f ms" % ((time.time() - t0) * 1000))
    elif a.cmd == "state":
        out(fmt_state(n.decode_nav_state(c.request(n.NAV_STATE_GET)[1])))
    elif a.cmd == "ls":
        wps = all_waypoints(c)
        for wp in wps:
            out(fmt_wp(wp))
        out("%d waypoint(s)" % len(wps))
    elif a.cmd == "goto":
        c.request(n.NAV_GOTO, n.nav_goto_here(a.lat, a.lon, a.name))
        out("navigating to %.6f, %.6f" % (a.lat, a.lon))
    elif a.cmd == "goto-id":
        c.request(n.NAV_GOTO, n.nav_goto(a.id))
        out("navigating to waypoint %d" % a.id)
    elif a.cmd == "put":
        wid = a.id if a.id is not None else gpx.stable_id("cli", "put", int(time.time()))
        c.request(n.WP_PUT, n.wp_put([n.waypoint(wid, a.lat, a.lon, a.name, alt=a.alt, radius_m=a.radius)]))
        out("stored waypoint %d" % wid)
    elif a.cmd == "put-gpx":
        put_gpx(c, a.file, out, a.tracks, a.corridor, a.tolerance)
    elif a.cmd == "routes":
        total, page, start = 0, [], 0
        while True:
            total, chunk = n.decode_rt_list(c.request(n.RT_LIST, n.rt_list(start, 0))[1])
            if not chunk:
                break
            page += chunk
            start += len(chunk)
        for r in page:
            out("%10d  %-24s %4d points  %7.2f km%s%s" % (r["id"], r["name"], r["npoints"], r["length_m"] / 1000.0, "  loop" if r["loop"] else "",
                                                          "  corridor %d m" % r["corridor"] if r["corridor"] else ""))
        out("%d route(s)" % len(page))
    elif a.cmd == "route-get":
        start = 0
        while True:
            npts, st, pts = n.decode_rt_get(c.request(n.RT_GET, n.rt_get(a.id, start, 0))[1])
            if not pts:
                break
            for i, p in enumerate(pts):
                out("%4d  %10.6f %11.6f  %s%s" % (start + i + 1, p["lat"], p["lon"], p["label"], "  (announce)" if p["announce"] else ""))
            start += len(pts)
    elif a.cmd == "route-rm":
        if not a.all and not a.ids:
            out("give ids or --all")
            return 2
        deleted = struct.unpack("<H", c.request(n.RT_DEL, n.rt_del(a.ids, everything=a.all))[1])[0]
        out("deleted %d" % deleted)
    elif a.cmd == "follow":
        mode, idx = {"first": (0, 0), "nearest": (1, 0)}.get(a.start, (2, 0))
        if mode == 2:
            idx = int(a.start) - 1
        leg = struct.unpack("<H", c.request(n.NAV_ROUTE, n.nav_route(a.id, a.reverse, mode, idx))[1])[0]
        out("following route %d%s, starting at point %d" % (a.id, " (reversed)" if a.reverse else "", leg + 1))
    elif a.cmd in ("next", "prev", "restart", "reverse"):
        c.request(n.NAV_CTRL, n.nav_ctrl({"next": n.NAV_NEXT, "prev": n.NAV_PREV, "restart": n.NAV_RESTART, "reverse": n.NAV_REVERSE}[a.cmd]))
        out("ok")
    elif a.cmd == "rm":
        if not a.all and not a.ids:
            out("give ids or --all")
            return 2
        deleted = struct.unpack("<H", c.request(n.WP_DEL, n.wp_del(a.ids, everything=a.all))[1])[0]
        out("deleted %d" % deleted)
    elif a.cmd in ("stop", "pause", "resume"):
        c.request(n.NAV_CTRL, n.nav_ctrl({"stop": n.NAV_STOP, "pause": n.NAV_PAUSE, "resume": n.NAV_RESUME}[a.cmd]))
        out("ok")
    elif a.cmd == "trk-info":
        i = n.decode_trk_info(c.request(n.TRK_INFO)[1])
        fmt = lambda t: time.strftime("%Y-%m-%d %H:%M:%S UTC", time.gmtime(t)) if t else "unknown"
        out("track log %s: %d of %d points, first %s, last %s" % ("on" if i["enabled"] else "off", i["count"], i["capacity"], fmt(i["first_time"]), fmt(i["last_time"])))
    elif a.cmd == "trk-get":
        info, pts = c.read_track()
        wps = all_waypoints(c) if a.waypoints else []
        gpx.write_gpx(a.file, pts, wps)
        out("%d point(s), %d segment(s)%s written to %s" % (len(pts), sum(1 for p in pts if p["segment_start"]) or (1 if pts else 0),
                                                           (", %d waypoint(s)" % len(wps)) if a.waypoints else "", a.file))
    elif a.cmd == "trk-clear":
        c.request(n.TRK_CLEAR)
        out("track log cleared")
    elif a.cmd in ("trk-on", "trk-off"):
        c.request(n.TRK_SET, bytes([1 if a.cmd == "trk-on" else 0]))
        out("track log %s" % ("on" if a.cmd == "trk-on" else "off"))
    elif a.cmd == "cfg":
        if a.pairs:
            kv = {}
            for p in a.pairs:
                k, _, v = p.partition("=")
                if k not in n.CFG_KEYS:
                    out("unknown key %s" % k)
                    return 2
                kv[n.CFG_KEYS[k]] = int(v)
            c.request(n.CFG_SET, n.cfg_set(kv))
        names = {v: k for k, v in n.CFG_KEYS.items()}
        for k, v in sorted(n.decode_cfg(c.request(n.CFG_GET, n.cfg_get())[1]).items()):
            out("%-10s %d" % (names[k], v))
    elif a.cmd == "export":
        return export_store(c, a.file, out)
    elif a.cmd == "import":
        return import_store(c, a.file, out, a.clear)
    elif a.cmd == "sync-check":
        return sync_check(c, a.file, out)
    elif a.cmd == "watch":
        c.request(n.STREAM_SET, n.stream_set(3))
        end = time.time() + a.seconds if a.seconds else None
        try:
            while end is None or time.time() < end:
                c.pump(0.5)
                while c.events:
                    e = c.events.pop(0)
                    out("EVENT  %s  %s  %s" % (e["text"], e["name"], "" if not e["value"] else "(%d)" % e["value"]))
                while c.states:
                    out("STATE  " + fmt_state(c.states.pop(0)))
        except KeyboardInterrupt:
            pass
        c.request(n.STREAM_SET, n.stream_set(0))
    return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, add_help=True)
    ap.add_argument("--usb", metavar="PORT")
    ap.add_argument("--ble", action="store_true")
    ap.add_argument("--address", metavar="ADDR", help="BLE address (default: scan for the NavLink service)")
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("command", nargs=argparse.REMAINDER)
    opts = ap.parse_args(argv)
    if opts.command[:1] == ["scan"]:
        scan()
        return 0
    if not opts.command or (opts.usb is None and not opts.ble):
        ap.print_help()
        return 2
    t = SerialTransport(opts.usb) if opts.usb else BleTransport(opts.address)
    try:
        c = n.Client(t, timeout=opts.timeout)
        c.request(n.HELLO, n.hello("navlink-cli"))
        return run(c, opts.command)
    except (n.NavLinkError, n.Timeout) as e:
        print("error:", e)
        return 1
    finally:
        t.close()


if __name__ == "__main__":
    sys.exit(main())
