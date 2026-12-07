"""Builds the host renderer with zig c++, runs it and writes the PNG renders to docs/renders.

Needs: zig (any recent), Python with Pillow, and the PlatformIO libraries already fetched
(run `pio run` once so .pio/libdeps exists).
Usage: python tools/render/build.py
"""
import glob
import os
import struct
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
HERE = os.path.dirname(os.path.abspath(__file__))
LIBS = os.path.join(ROOT, ".pio", "libdeps", "t114")
OUT = os.path.join(ROOT, "docs", "renders")
SCALE = 2

gfx = os.path.join(LIBS, "Adafruit GFX Library", "src")
tgp = os.path.join(LIBS, "TinyGPSPlus", "src")
for p in (gfx, tgp):
    if not os.path.isdir(p):
        sys.exit("missing library folder %s (run `pio run` first)" % p)

work = tempfile.mkdtemp(prefix="t114render-")
exe = os.path.join(work, "render.exe" if os.name == "nt" else "render")
cmd = ["zig", "c++", "-std=c++17", "-O1", "-w", "-DARDUINO=100", '-DFW_VERSION="0.11.0"',
       "-I", os.path.join(HERE, "shim"), "-I", os.path.join(ROOT, "src"), "-I", os.path.join(ROOT, "lib", "geo"), "-I", os.path.join(ROOT, "lib", "navcore"), "-I", gfx, "-I", tgp,
       os.path.join(HERE, "render.cpp"), os.path.join(ROOT, "src", "ui.cpp"), os.path.join(ROOT, "src", "gnss.cpp"), os.path.join(ROOT, "lib", "geo", "geo.cpp"), os.path.join(ROOT, "lib", "navcore", "nav.cpp"),
       os.path.join(gfx, "Adafruit_GFX.cpp"), os.path.join(tgp, "TinyGPS++.cpp"), "-o", exe]
print(" ".join(cmd[:3]), "...")
subprocess.check_call(cmd)

raw = os.path.join(work, "raw")
os.makedirs(raw)
subprocess.check_call([exe, raw])


def load(name):
    with open(os.path.join(raw, name + ".bin"), "rb") as f:
        w, h = struct.unpack("<ii", f.read(8))
        data = struct.unpack("<%dH" % (w * h), f.read(w * h * 2))
    img = Image.new("RGB", (w, h))
    px = img.load()
    for i, v in enumerate(data):
        r, g, b = (v >> 11) & 31, (v >> 5) & 63, v & 31
        px[i % w, i // w] = ((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2))
    return img.resize((w * SCALE, h * SCALE), Image.NEAREST)


def montage(items, cols, path, title=None):
    """items: list of (raw name, caption)."""
    pad, cap, bg = 14, 22, (24, 26, 32)
    imgs = [(load(n), c) for n, c in items]
    cw = max(i.width for i, _ in imgs)
    ch = max(i.height for i, _ in imgs)
    rows = (len(imgs) + cols - 1) // cols
    top = 34 if title else pad
    sheet = Image.new("RGB", (cols * (cw + pad) + pad, top + rows * (ch + cap + pad)), bg)
    d = ImageDraw.Draw(sheet)
    if title:
        d.text((pad, 10), title, fill=(235, 235, 235))
    for k, (img, caption) in enumerate(imgs):
        x = pad + (k % cols) * (cw + pad) + (cw - img.width) // 2
        y = top + (k // cols) * (ch + cap + pad)
        d.rectangle([x - 2, y - 2, x + img.width + 1, y + img.height + 1], outline=(70, 74, 84))
        sheet.paste(img, (x, y))
        d.text((x, y + img.height + 6), caption, fill=(160, 165, 175))
    sheet.save(path, optimize=True)
    print("wrote", os.path.relpath(path, ROOT))


os.makedirs(OUT, exist_ok=True)
names = ["Position", "Navigate (no target)", "Speed and compass", "GNSS status", "Time and sun", "Trip computer", "Links and system", "Bluetooth", "Settings"]
raws_l = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(raw, "land_0?_*.bin")) if "lns" not in p)
raws_p = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(raw, "port_0?_*.bin")))
montage(list(zip(raws_l, names)), 5, os.path.join(OUT, "pages-landscape.png"), "Main pages, landscape (240 x 135)")
montage(list(zip(raws_p, names)), 5, os.path.join(OUT, "pages-portrait.png"), "Main pages, portrait (135 x 240)")

coords = ["Decimal degrees (DD)", "Degrees, decimal minutes (DDM)", "Degrees, minutes, seconds (DMS)", "UTM", "MGRS", "Maidenhead"]
montage([("coord_%d" % i, c) for i, c in enumerate(coords)], 3, os.path.join(OUT, "coordinates.png"), "Position page, coordinate formats")
montage([("alert_night", "Night mode"), ("alert_speed", "Speed alarm (flashing banner)"), ("alert_lowbat", "Low battery (flashing banner)")],
        3, os.path.join(OUT, "alerts.png"), "Night mode and alerts")

setn = ["Orientation", "Brightness", "Night mode", "Screen off", "Fix LED", "Coordinates", "Time zone", "Speed alarm", "GPS rate",
        "GPS reset", "Low battery", "BLE PIN", "Track log", "Clear track", "Forget paired", "Power off", "Back"]
sets_l = [("set_land_%d" % i, n) for i, n in enumerate(setn)]
sets_l += [("set_land_0_edit", "Orientation (editing)"), ("set_land_9_edit", "GPS reset (confirm)"), ("set_land_13_edit", "Clear track (confirm)"), ("set_land_14_edit", "Forget paired (confirm)"), ("set_land_15_edit", "Power off (confirm)")]
montage(sets_l, 4, os.path.join(OUT, "settings-landscape.png"), "Settings carousel, landscape: press = next, hold = edit")
sets_p = [("set_port_0_edit", "Orientation (editing)"), ("set_port_5", "Coordinates"), ("set_port_6", "Time zone"),
          ("set_port_7", "Speed alarm"), ("set_port_9_edit", "GPS reset (confirm)")]
montage(sets_p, 5, os.path.join(OUT, "settings-portrait.png"), "Settings carousel, portrait")
montage([("pair_land_pin", "Pairing request: PIN shown"), ("pair_land_ok", "Paired"), ("pair_land_fail", "Wrong PIN"), ("pair_port_pin", "Portrait")],
        4, os.path.join(OUT, "pairing.png"), "Bluetooth pairing")
navl = [("nav_land_moving", "Moving: arrow up = direction of travel"), ("nav_land_northup", "Standing still: north up, outline"),
        ("nav_land_alert", "Distance alert banner"), ("nav_land_paused", "Paused"), ("nav_land_menu", "Hold: navigation menu"),
        ("nav_land_menu_stop", "Menu: stop"), ("nav_land_arrived", "Arrived")]
montage(navl, 4, os.path.join(OUT, "navigation-landscape.png"), "NAV page, landscape (target sent from the app)")
navp = [("nav_port_moving", "Moving"), ("nav_port_northup", "Standing still"), ("nav_port_alert", "Distance alert"), ("nav_port_paused", "Paused"),
        ("nav_port_menu", "Menu"), ("nav_port_arrived", "Arrived")]
montage(navp, 6, os.path.join(OUT, "navigation-portrait.png"), "NAV page, portrait")
rtl = [("route_land_track", "Route: 22 m right of the line"), ("route_land_off_lit", "Off route: flashing banner"), ("route_land_menu", "Hold: route menu"),
       ("route_land_menu_next", "Menu: next point"), ("route_land_done", "Route complete")]
montage(rtl, 3, os.path.join(OUT, "route-landscape.png"), "Route following, landscape")
rtp = [("route_port_track", "On the route"), ("route_port_off_lit", "Off route"), ("route_port_menu", "Menu"), ("route_port_done", "Complete")]
montage(rtp, 4, os.path.join(OUT, "route-portrait.png"), "Route following, portrait")
mkl = [("mark_land_menu", "Hold on POSITION: menu"), ("mark_land_menu_track", "Menu: track log switch"), ("mark_land_toast", "Marked"), ("mark_land_nofix", "No fix: nothing marked"),
       ("land_05_trip", "TRIP page shows the log size")]
montage(mkl, 5, os.path.join(OUT, "mark-landscape.png"), "Mark here and track log, landscape")
pkl = [("pick_land_last", "Position menu: last mark and its distance"), ("pick_land_mark", "Picker: newest mark first"), ("pick_land_wp", "Then the other waypoints (nearest first with a fix)"),
       ("pick_land_back", "Last entry: back"), ("pick_land_navpage", "NAVIGATE without a target: hold to pick"),
       ("pick_land_act", "Hold on a waypoint: options"), ("pick_land_act_del", "Delete"), ("pick_land_confirm", "Confirm: NO first"),
       ("pick_land_confirm_yes", "Press: YES, hold deletes"), ("pick_land_deleted", "Deleted: the list is one shorter")]
montage(pkl, 5, os.path.join(OUT, "goto-landscape.png"), "Go to from the device, landscape")
pkp = [("pick_port_last", "Last mark"), ("pick_port_mark", "Picker"), ("pick_port_act", "Options"), ("pick_port_confirm_yes", "Confirm delete"),
       ("pick_port_deleted", "Deleted"), ("pick_port_navpage", "NAVIGATE page")]
montage(pkp, 6, os.path.join(OUT, "goto-portrait.png"), "Go to from the device, portrait")
mkp = [("mark_port_menu", "Menu"), ("mark_port_menu_track", "Track log switch"), ("mark_port_toast", "Marked"), ("mark_port_nofix", "No fix")]
montage(mkp, 4, os.path.join(OUT, "mark-portrait.png"), "Mark here and track log, portrait")
