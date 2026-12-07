"""GPX reading for NavLink (host side). Pure standard library."""
import math, re, xml.etree.ElementTree as ET, zlib


def _local(tag):
    return tag.rsplit("}", 1)[-1]


def _child(el, name):
    for c in el:
        if _local(c.tag) == name:
            return c
    return None


def _text(el, name):
    c = _child(el, name)
    return c.text.strip() if c is not None and c.text else None


def _point(el):
    lat, lon = float(el.attrib["lat"]), float(el.attrib["lon"])
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("coordinate out of range: %s, %s" % (lat, lon))
    ele = _text(el, "ele")
    return dict(lat=lat, lon=lon, ele=float(ele) if ele is not None else None, name=_text(el, "name"), sym=_text(el, "sym"),
                time=parse_time(_text(el, "time")))


def parse_time(text):
    """GPX <time> (ISO 8601, UTC or with an offset) -> UTC seconds since 1970, or None."""
    import datetime
    if not text:
        return None
    t = text.strip().replace("Z", "+00:00")
    try:
        d = datetime.datetime.fromisoformat(t)
    except ValueError:
        return None
    if d.tzinfo is None:
        d = d.replace(tzinfo=datetime.timezone.utc)
    v = int(d.timestamp())
    return v if 0 < v < 2 ** 32 else None


# GPX <sym> -> NavLink symbol (docs/NAVLINK.md 5.4). The 16 registered names, plus common Garmin / OsmAnd style names.
_SYM_ALIASES = {
    "generic": 0, "waypoint": 0,
    "flag": 1, "flag, blue": 1, "flag, red": 1, "flag, green": 1, "pin": 1,
    "home": 2, "residence": 2, "house": 2,
    "camp": 3, "campground": 3, "camping": 3, "tent": 3,
    "parking": 4, "parking area": 4,
    "water": 5, "drinking water": 5, "water source": 5,
    "food": 6, "restaurant": 6, "fast food": 6, "picnic area": 6,
    "fuel": 7, "gas station": 7, "fuel station": 7,
    "summit": 8, "peak": 8, "mountain": 8,
    "viewpoint": 9, "scenic area": 9, "lookout": 9,
    "danger": 10, "danger area": 10, "skull and crossbones": 10, "hazard": 10,
    "information": 11, "info": 11, "information point": 11,
    "first aid": 12, "medical facility": 12, "hospital": 12,
    "harbour": 13, "harbor": 13, "marina": 13, "anchor": 13,
    "trailhead": 14, "trail head": 14,
    "shelter": 15, "lodge": 15, "hut": 15, "lodging": 15,
}


def symbol_for(sym):
    """Symbol number for a GPX <sym> name (case and surrounding spaces ignored); 0 when unknown or missing."""
    return _SYM_ALIASES.get((sym or "").strip().lower(), 0)


def sym_name(symbol):
    """GPX <sym> text for a NavLink symbol: the registered name, None for 0 (generic) and unregistered values."""
    names = ["", "Flag", "Home", "Camp", "Parking", "Water", "Food", "Fuel", "Summit", "Viewpoint", "Danger", "Information",
             "First Aid", "Harbour", "Trailhead", "Shelter"]
    return names[symbol] or None if 0 <= symbol < len(names) else None


def parse_gpx(path):
    """-> dict(waypoints=[...], routes=[{name, points}], tracks=[{name, points}]). Points carry lat, lon, ele, name, sym and
    time (UTC seconds or None); extensions and links are ignored."""
    root = ET.parse(path).getroot()
    out = dict(waypoints=[], routes=[], tracks=[])
    for el in root:
        t = _local(el.tag)
        if t == "wpt":
            out["waypoints"].append(_point(el))
        elif t == "rte":
            out["routes"].append(dict(name=_text(el, "name") or "route", points=[_point(p) for p in el if _local(p.tag) == "rtept"]))
        elif t == "trk":
            pts = [_point(p) for seg in el if _local(seg.tag) == "trkseg" for p in seg if _local(p.tag) == "trkpt"]
            out["tracks"].append(dict(name=_text(el, "name") or "track", points=pts))
    return out


def stable_id(file_name, kind, index):
    """Same input, same id: a second upload replaces instead of duplicating. Bit 31 stays free for device-made waypoints."""
    return zlib.crc32(("gpx:%s:%s:%d" % (file_name, kind, index)).encode()) & 0x7FFFFFFF


def _xy(p, lat0):
    return (math.radians(p["lon"]) * math.cos(math.radians(lat0)) * 6371008.8, math.radians(p["lat"]) * 6371008.8)


def simplify(points, tol_m):
    """Ramer-Douglas-Peucker in a local plane; first and last points are always kept."""
    if len(points) < 3:
        return list(points)
    lat0 = points[0]["lat"]
    xy = [_xy(p, lat0) for p in points]
    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    stack = [(0, len(points) - 1)]
    while stack:
        a, b = stack.pop()
        ax, ay = xy[a]
        bx, by = xy[b]
        dx, dy = bx - ax, by - ay
        L = math.hypot(dx, dy)
        far, fi = -1.0, -1
        for i in range(a + 1, b):
            px, py = xy[i]
            d = math.hypot(px - ax, py - ay) if L == 0 else abs(dx * (ay - py) - (ax - px) * dy) / L
            if d > far:
                far, fi = d, i
        if far > tol_m:
            keep[fi] = True
            stack += [(a, fi), (fi, b)]
    return [p for p, k in zip(points, keep) if k]


def fit(points, max_points, tol_m=10.0):
    """Simplify with a growing tolerance until the line fits the device limit."""
    pts = simplify(points, tol_m)
    while len(pts) > max_points:
        tol_m *= 1.5
        pts = simplify(points, tol_m)
    return pts, tol_m


def write_gpx(path, track_points, waypoints=(), name="T114 track"):
    """Writes a GPX 1.1 file: the waypoints as <wpt>, the points as one <trk> with a <trkseg> per segment start."""
    import datetime
    from xml.sax.saxutils import escape

    def stamp(t):
        return datetime.datetime.fromtimestamp(t, datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    out = ['<?xml version="1.0" encoding="UTF-8"?>',
           '<gpx version="1.1" creator="T114 NavLink" xmlns="http://www.topografix.com/GPX/1/1">']
    for w in waypoints:
        out.append('  <wpt lat="%.7f" lon="%.7f">' % (w["lat"], w["lon"]))
        if w.get("alt") is not None:
            out.append("    <ele>%d</ele>" % w["alt"])
        if w.get("time"):
            out.append("    <time>%s</time>" % stamp(w["time"]))
        out.append("    <name>%s</name>" % escape(w["name"]))
        if sym_name(w.get("symbol", 0)):
            out.append("    <sym>%s</sym>" % sym_name(w["symbol"]))
        out.append("  </wpt>")
    if track_points:
        out.append("  <trk>")
        out.append("    <name>%s</name>" % escape(name))
        open_seg = False
        for p in track_points:
            if p["segment_start"] or not open_seg:
                if open_seg:
                    out.append("    </trkseg>")
                out.append("    <trkseg>")
                open_seg = True
            out.append('      <trkpt lat="%.7f" lon="%.7f">' % (p["lat"], p["lon"]))
            if p.get("alt") is not None:
                out.append("        <ele>%d</ele>" % p["alt"])
            if p.get("time"):
                out.append("        <time>%s</time>" % stamp(p["time"]))
            out.append("      </trkpt>")
        out.append("    </trkseg>")
        out.append("  </trk>")
    out.append("</gpx>")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(out) + "\n")
