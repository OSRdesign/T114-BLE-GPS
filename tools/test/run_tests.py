"""Builds and runs the host tests (needs zig): python tools/test/run_tests.py

1. unit checks in geo_test.cpp (exact analytic values, formats, dates);
2. UTM cross-check against an independent implementation (Karney's Kruger series, 4th order);
3. sunrise / sunset cross-check against an independent implementation (NOAA solar position equations).
"""
import math, os, random, subprocess, sys, tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
exe = os.path.join(tempfile.mkdtemp(prefix="t114test-"), "geo_test.exe" if os.name == "nt" else "geo_test")
subprocess.check_call(["zig", "c++", "-std=c++17", "-O1", "-w", "-I", os.path.join(ROOT, "lib", "geo"),
                       os.path.join(ROOT, "tools", "test", "geo_test.cpp"), os.path.join(ROOT, "lib", "geo", "geo.cpp"), "-o", exe])
rc = subprocess.call([exe])


def run(*args):
    return subprocess.check_output([exe] + [str(a) for a in args], text=True).split()


# ---- independent UTM (Karney / Kruger) ----
def kruger(lat, lon, zone):
    a, f, k0 = 6378137.0, 1 / 298.257223563, 0.9996
    n = f / (2 - f)
    A = a / (1 + n) * (1 + n**2 / 4 + n**4 / 64)
    al = [n / 2 - 2 * n**2 / 3 + 5 * n**3 / 16 + 41 * n**4 / 180,
          13 * n**2 / 48 - 3 * n**3 / 5 + 557 * n**4 / 1440,
          61 * n**3 / 240 - 103 * n**4 / 140,
          49561 * n**4 / 161280]
    phi, lam = math.radians(lat), math.radians(lon - ((zone - 1) * 6 - 180 + 3))
    c = 2 * math.sqrt(n) / (1 + n)
    t = math.sinh(math.atanh(math.sin(phi)) - c * math.atanh(c * math.sin(phi)))
    xi0 = math.atan2(t, math.cos(lam))
    eta0 = math.atanh(math.sin(lam) / math.sqrt(1 + t * t))
    xi = xi0 + sum(al[j] * math.sin(2 * (j + 1) * xi0) * math.cosh(2 * (j + 1) * eta0) for j in range(4))
    eta = eta0 + sum(al[j] * math.cos(2 * (j + 1) * xi0) * math.sinh(2 * (j + 1) * eta0) for j in range(4))
    return 500000 + k0 * A * eta, k0 * A * xi + (10000000 if lat < 0 else 0)


random.seed(7)
worst = 0.0
for _ in range(400):
    lat, lon = random.uniform(-79.9, 83.9), random.uniform(-179.9, 179.9)
    ok, zone, band, e, n = run("utm", lat, lon)
    ke, kn = kruger(lat, lon, int(zone))
    worst = max(worst, abs(float(e) - ke), abs(float(n) - kn))
print("UTM vs Kruger: worst difference %.4f m over 400 points" % worst)
if worst > 0.05:
    print("FAIL: UTM differs from the independent implementation")
    rc = 1


# ---- independent sun (NOAA equations) ----
def noaa_sun(lat, lon, y, m, d):
    import datetime
    doy = datetime.date(y, m, d).timetuple().tm_yday
    g = 2 * math.pi / 365 * (doy - 1 + 0.5)
    eqt = 229.18 * (0.000075 + 0.001868 * math.cos(g) - 0.032077 * math.sin(g) - 0.014615 * math.cos(2 * g) - 0.040849 * math.sin(2 * g))
    decl = (0.006918 - 0.399912 * math.cos(g) + 0.070257 * math.sin(g) - 0.006758 * math.cos(2 * g) + 0.000907 * math.sin(2 * g)
            - 0.002697 * math.cos(3 * g) + 0.00148 * math.sin(3 * g))
    la = math.radians(lat)
    ha = math.acos(math.cos(math.radians(90.833)) / (math.cos(la) * math.cos(decl)) - math.tan(la) * math.tan(decl))
    rise = (720 - 4 * (lon + math.degrees(ha)) - eqt) / 60
    sset = (720 - 4 * (lon - math.degrees(ha)) - eqt) / 60
    return rise % 24, sset % 24


worst = 0.0
for _ in range(300):
    lat, lon = random.uniform(-55, 62), random.uniform(-179, 179)
    y, m, d = 2026, random.randint(1, 12), random.randint(1, 28)
    st, r, s = run("sun", lat, lon, y, m, d)
    if int(st) != 0:
        continue
    nr, ns = noaa_sun(lat, lon, y, m, d)
    for a, b in ((float(r), nr), (float(s), ns)):
        diff = abs((a - b + 12) % 24 - 12) * 60
        worst = max(worst, diff)
print("sun times vs NOAA: worst difference %.1f minutes over 300 points" % worst)
if worst > 4.0:
    print("FAIL: sun times differ from the independent implementation")
    rc = 1
sys.exit(rc)
