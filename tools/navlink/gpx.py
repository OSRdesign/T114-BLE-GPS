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
    return dict(lat=lat, lon=lon, ele=float(ele) if ele is not None else None, name=_text(el, "name"), sym=_text(el, "sym"))


def parse_gpx(path):
    """-> dict(waypoints=[...], routes=[{name, points}], tracks=[{name, points}]). Time, extensions and links are ignored."""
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
