"""Navigation and NavLink tests (needs zig): python tools/test/run_nav_tests.py

1. nav_test.cpp: engine scenarios, persistence, framing, fuzzing of the real C++ code; track_test, pick_test;
   store_test.cpp: NavLink v1.1 records, mark sequence, digest, image sections, 0.10 <-> 0.11 images, power cuts in FlashStore;
2. geodesy cross-check against an independent implementation (n-vector formulas);
3. navlink_e2e_test.py: the real device-side protocol code (host build) driven over pipes by the reference client.
"""
import math, os, random, subprocess, sys, tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
T = os.path.join(ROOT, "tools", "test")
ext = ".exe" if os.name == "nt" else ""
out = tempfile.mkdtemp(prefix="navtest-")
inc = ["-I", os.path.join(ROOT, "lib", "navcore"), "-I", os.path.join(ROOT, "lib", "navlink")]
libs = [os.path.join(ROOT, "lib", "navcore", "nav.cpp")] + [os.path.join(ROOT, "lib", "navlink", f) for f in ("navlink.cpp", "nmeain.cpp", "navnmea.cpp", "lnsnav.cpp", "tracklog.cpp")]


def build(name):
    exe = os.path.join(out, name + ext)
    subprocess.check_call(["zig", "c++", "-std=c++17", "-O1", "-Wall", "-Wno-unused-function"] + inc + [os.path.join(T, name + ".cpp")] + libs + ["-o", exe])
    return exe


nav_test = build("nav_test")
sim = build("navlink_sim")
rc = subprocess.call([nav_test])
if rc:
    sys.exit(rc)
track_test = build("track_test")
rc = subprocess.call([track_test])
if rc:
    sys.exit(rc)
pick_test = build("pick_test")
rc = subprocess.call([pick_test])
if rc:
    sys.exit(rc)

# v1.1 store checks: the real FlashStore over a fake flash (tools/test/shim) and the 0.10.0 parser (tools/test/v010, verbatim
# from the tag; compared with `git show` when git and the tag are available) next to the current code, firmware limits
v010 = os.path.join(T, "v010")
try:
    for f in ("navlink.cpp", "navlink.h"):
        tagged = subprocess.check_output(["git", "-C", ROOT, "show", "v0.10.0:lib/navlink/" + f], stderr=subprocess.DEVNULL)
        with open(os.path.join(v010, f), "rb") as fh:
            assert fh.read() == tagged, "tools/test/v010/%s differs from v0.10.0" % f
    print("tools/test/v010 matches git tag v0.10.0", flush=True)
except (OSError, subprocess.CalledProcessError):
    print("note: git or tag v0.10.0 not available, tools/test/v010 not compared")
store_exe = os.path.join(out, "store_test" + ext)
subprocess.check_call(["zig", "c++", "-std=c++17", "-O1", "-Wall", "-Wno-unused-function", "-DNAVLINK_MAX_WP=128", "-DNAVLINK_MAX_RT=16",
                       "-I", os.path.join(T, "shim"), "-I", os.path.join(ROOT, "src"), "-I", T] + inc +
                      [os.path.join(T, "store_test.cpp"), os.path.join(ROOT, "src", "flashstore.cpp"), os.path.join(v010, "wrap.cpp")] + libs + ["-o", store_exe])
rc = subprocess.call([store_exe])
if rc:
    sys.exit(rc)


# ---- independent geodesy: unit vectors (sphere, same radius) ----
R = 6371008.8


def vec(lat, lon):
    la, lo = math.radians(lat), math.radians(lon)
    return (math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la))


def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def norm(a): return math.sqrt(dot(a, a))


def oracle_dist_bearing(p1, p2):
    a, b = vec(*p1), vec(*p2)
    d = math.atan2(norm(cross(a, b)), dot(a, b)) * R
    east = cross((0, 0, 1), a)                      # local east and north tangent vectors at A
    east = tuple(x / norm(east) for x in east)
    north_t = cross(a, east)
    ang = math.atan2(dot(b, east), dot(b, north_t))
    return d, math.degrees(ang) % 360


def oracle_track(a, b, p):
    va, vb, vp = vec(*a), vec(*b), vec(*p)
    n = cross(va, vb)
    n = tuple(x / norm(n) for x in n)
    xt = (math.asin(max(-1, min(1, dot(vp, n)))) ) * R        # positive when P is on the side n points to (left of A->B)
    at = math.atan2(dot(cross(va, vp), n), dot(va, vp)) * R
    return -xt, at                                        # n points left of the travel direction; convention here: right is positive


rng = random.Random(3)
worst_d = worst_b = worst_x = worst_a = 0.0
for _ in range(500):
    p1 = (rng.uniform(-85, 85), rng.uniform(-180, 180))
    p2 = (max(-89, min(89, p1[0] + rng.uniform(-3, 3))), p1[1] + rng.uniform(-3, 3))
    d, b = subprocess.check_output([nav_test, "dist", *map(str, p1), *map(str, p2)], text=True).split()
    od, ob = oracle_dist_bearing(p1, p2)
    worst_d = max(worst_d, abs(float(d) - od))
    worst_b = max(worst_b, abs((float(b) - ob + 180) % 360 - 180))
for _ in range(500):
    a = (rng.uniform(-80, 80), rng.uniform(-180, 180))
    b = (a[0] + rng.uniform(-2, 2), a[1] + rng.uniform(-2, 2))
    p = (a[0] + rng.uniform(-2, 2), a[1] + rng.uniform(-2, 2))
    xt, at = map(float, subprocess.check_output([nav_test, "xt", *map(str, a), *map(str, b), *map(str, p)], text=True).split())
    oxt, oat = oracle_track(a, b, p)
    worst_x = max(worst_x, abs(xt - oxt))
    worst_a = max(worst_a, abs(at - oat))
print("distance vs n-vector: worst difference %.6f m over 500 pairs" % worst_d)
print("bearing vs n-vector: worst difference %.6f deg" % worst_b)
print("cross-track vs n-vector: worst difference %.4f m, along-track %.4f m over 500 cases" % (worst_x, worst_a))
assert worst_d < 0.01 and worst_b < 1e-6 and worst_x < 0.01 and worst_a < 0.01, "geodesy cross-check failed"

# NMEA sentences and UTC arithmetic against independent implementations
sys.path.insert(0, T)
import nmea_oracle
nmea_oracle.run(nav_test)

env = dict(os.environ, NAVLINK_SIM=sim)
sys.exit(subprocess.call([sys.executable, os.path.join(T, "navlink_e2e_test.py")], env=env))
