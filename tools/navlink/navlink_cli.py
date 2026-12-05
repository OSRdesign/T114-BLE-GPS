#!/usr/bin/env python3
"""NavLink command line tool: talk to a T114 over USB or Bluetooth.

  navlink_cli.py --usb COM13 hello
  navlink_cli.py --ble state                      (scans for the NavLink service; pair the board in the OS first)
  navlink_cli.py --usb COM13 goto 48.8584 2.2945 "Tour Eiffel"
  navlink_cli.py --usb COM13 put-gpx examples/paris.gpx
  navlink_cli.py --usb COM13 ls | goto-id 1234 | rm 1234 | rm --all | pause | resume | stop | cfg radius=30 | watch

Needs pyserial for USB and bleak for Bluetooth (pip install pyserial bleak).
"""
import argparse, os, queue, struct, sys, threading, time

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
        except Exception as e:  # reported to the caller thread
            self.error = e
            self.ready.set()
            return
        self.ready.set()
        self.stop = asyncio.Event()
        await self.stop.wait()
        await self.client.disconnect()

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
        self.loop.call_soon_threadsafe(self.stop.set)
        time.sleep(0.5)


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
    return "%10d  %10.6f %11.6f  %s%s%s" % (w["id"], w["lat"], w["lon"], w["name"], alt, rad)


def all_waypoints(c):
    out, start = [], 0
    while True:
        total, page = n.decode_wp_list(c.request(n.WP_LIST, n.wp_list(start, 0))[1])
        if not page:
            return out
        out += page
        start += len(page)


def fmt_state(s):
    if not s["active"]:
        return "no target"
    flags = [f for f, on in (("paused", s["paused"]), ("no GPS", not s["gps_ok"]), ("ARRIVED", s["arrived"])) if on]
    hd = "-" if s["heading"] is None else "%.0f" % s["heading"]
    eta = "-" if s["eta_s"] is None else "%d s" % s["eta_s"]
    return "%s to %.6f, %.6f  distance %.1f m  bearing %.1f  heading %s  speed %.1f m/s  eta %s %s" % (
        s["mode"], s["target"][0], s["target"][1], s["distance_m"], s["bearing"], hd, s["speed_ms"], eta, " ".join(flags))


def put_gpx(c, path, out=print):
    data = gpx.parse_gpx(path)
    hello = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
    base = os.path.basename(path)
    recs = []
    for i, p in enumerate(data["waypoints"]):
        name = p["name"] or "WP%d" % (i + 1)
        recs.append(n.waypoint(gpx.stable_id(base, "wpt", i), p["lat"], p["lon"], name, alt=None if p["ele"] is None else round(p["ele"]), symbol=0))
    if len(recs) > hello["max_wp"] - hello["wp_count"]:
        out("warning: the device holds %d waypoints (%d used), only the first %d of the file will be sent" % (hello["max_wp"], hello["wp_count"], max(0, hello["max_wp"] - hello["wp_count"])))
        recs = recs[:max(0, hello["max_wp"] - hello["wp_count"])]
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
        c.request(n.WP_PUT, n.wp_put(batch))
        sent += len(batch)
    out("sent %d waypoint(s) from %s" % (sent, base))
    if data["routes"] or data["tracks"]:
        out("note: %d route(s) and %d track(s) in the file were not sent (route upload comes with firmware 0.5)" % (len(data["routes"]), len(data["tracks"])))
    return sent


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
    rm = sub.add_parser("rm")
    rm.add_argument("ids", nargs="*", type=lambda v: int(v, 0))
    rm.add_argument("--all", action="store_true")
    for name in ("stop", "pause", "resume"):
        sub.add_parser(name)
    cf = sub.add_parser("cfg")
    cf.add_argument("pairs", nargs="*", help="key=value with key in " + ", ".join(n.CFG_KEYS))
    w = sub.add_parser("watch")
    w.add_argument("--seconds", type=float, default=0)
    a = ap.parse_args(argv)

    if a.cmd == "hello":
        h = n.decode_hello(c.request(n.HELLO, n.hello("navlink-cli"))[1])
        out("%s firmware %s, protocol %d, frame %d bytes, device %s" % (h["model"], h["fw"], h["ver"], h["max_frame"], h["device_id"]))
        out("waypoints %d of %d, routes %d of %d (up to %d points), store revision %d, free about %d bytes" % (
            h["wp_count"], h["max_wp"], h["rt_count"], h["max_rt"], h["max_pts"], h["store_rev"], h["free_bytes"]))
        feats = [name for bit, name in enumerate(["waypoints", "routes", "navigation", "events", "track log", "compass", "config", "LNS navigation"]) if h["features"] >> bit & 1]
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
        put_gpx(c, a.file, out)
    elif a.cmd == "rm":
        if not a.all and not a.ids:
            out("give ids or --all")
            return 2
        deleted = struct.unpack("<H", c.request(n.WP_DEL, n.wp_del(a.ids, everything=a.all))[1])[0]
        out("deleted %d" % deleted)
    elif a.cmd in ("stop", "pause", "resume"):
        c.request(n.NAV_CTRL, n.nav_ctrl({"stop": n.NAV_STOP, "pause": n.NAV_PAUSE, "resume": n.NAV_RESUME}[a.cmd]))
        out("ok")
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
