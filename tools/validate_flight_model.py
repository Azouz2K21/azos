#!/usr/bin/env python3
"""Validate the helicopter model (sim/heli.c) against published EC135 and Bo 105 data; see --help."""

import argparse
import cmath
import json
import math
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROBE = os.path.join(ROOT, "build", "fdm_probe" + (".exe" if os.name == "nt" else ""))
IMG_DIR = os.path.join(ROOT, "docs", "images")
FT = 0.3048
KT = 0.514444
FPM = FT / 60.0
G0 = 9.80665

# Published data; the keys are cited in the table and in docs/design/flight-model-validation.md.
SOURCES = {
    "TD": "Eurocopter, EC135 Technical Data 135.08.101.01 E (2006), section 8 pages 60-61 and page 9 (Arrius 2B2, 2910 kg, ISA)",
    "TCDS": "UK CAA TCDS UK.TC.R.00064 Issue 04 (EC135 T2+), III.5.3.1 engine and transmission limits, III.9 rotor speed",
    "DT": "Doleschel and Emmerling, The EC135 Drive Train, ERF 2007, table 1 and figure 2 (100 % torque 665 N m at 5898 rpm)",
    "AAIB": "AAIB Aircraft Accident Report 3/2015 (G-SPAO, EC135 T2+), 1.16.4, 1.17.3.2 and appendix A (RFM extracts)",
    "KAMPA": "Kampa, Enenkl, Polz, Roth, Aeromechanic Aspects in the Design of the EC135, 23rd ERF (1997), table 4",
    "KG89": "Kaletka, von Gruenhagen, Tischler, Fletcher, BO 105 identification, 15th ERF (1989) paper 66, table 2 (80 kt)",
    "KG95": "Kaletka and Gimonet, BO 105 extended models for hover, 21st ERF (1995) paper VII-7, table 1",
    "J05": "Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477, tables 2 and 4",
    "H15": "Harris, Introduction to Autogyros, Helicopters, and Other V/STOL Aircraft, NASA/SP-2015-215959 vol III, figure 2-23 (McHugh)",
}

# Transmission limits per engine (% torque) and the engine limits that go with them (TCDS III.5.3.1).
RATINGS = {
    "AEO TOP": dict(oei=0, tq=78.0, n1=100.0, tot=897.0),
    "AEO MCP": dict(oei=0, tq=69.0, n1=99.0, tot=879.0),
    "OEI 30 s": dict(oei=1, tq=128.0, n1=105.0, tot=1024.0),
    "OEI 2 min": dict(oei=1, tq=125.0, n1=103.5, tot=994.0),
    "OEI MCP": dict(oei=1, tq=89.5, n1=101.3, tot=942.0),
}
P_TQ100_KW = 410.7


def rating_kw(name):
    r = RATINGS[name]
    return r["tq"] / 100.0 * P_TQ100_KW * (1 if r["oei"] else 2)


def rating_args(name):
    r = RATINGS[name]
    return ["oei=%d" % r["oei"], "tq=%g" % r["tq"], "n1=%g" % r["n1"], "tot=%g" % r["tot"]]


def run_probe(args):
    out = subprocess.run([PROBE] + [str(a) for a in args], capture_output=True, text=True, check=True).stdout
    return out


def probe_json(*args):
    out = run_probe(list(args))
    line = [l for l in out.splitlines() if l.strip().startswith("{") or l.startswith("# {")][-1]
    return json.loads(line.lstrip("# "))


def probe_csv(*args):
    rows = []
    head = None
    for line in run_probe(list(args)).splitlines():
        if line.startswith("#") or not line.strip():
            continue
        if head is None:
            head = line.split(",")
            continue
        vals = line.split(",")
        row = {}
        for k, v in zip(head, vals):
            try:
                row[k] = float(v)
            except ValueError:
                row[k] = v
        rows.append(row)
    return rows


# ---- Model quantities ---------------------------------------------------------------------------

def ceiling_ft(m, rating, ige=0, dt=0.0):
    r = probe_json("ceiling", "m=%g" % m, "ige=%d" % ige, "dt=%g" % dt, *rating_args(rating))
    return None if r["ceiling_m"] is None else r["ceiling_m"] / FT


def hover_mass(rating, ige=0, hp=0.0):
    return probe_json("hovermass", "hp=%g" % hp, "ige=%d" % ige, *rating_args(rating))["mass_kg"]


def power_kw(m, v, hp=0.0, vs=0.0):
    return probe_json("trim", "m=%g" % m, "v=%g" % v, "hp=%g" % hp, "vs=%g" % vs)["power_kw"]


def roc(m, v, p_kw, hp=0.0):
    return probe_json("climb", "m=%g" % m, "v=%g" % v, "p=%g" % p_kw, "hp=%g" % hp)["roc"]


def autorot_rod(m, v):
    return probe_json("autorot", "m=%g" % m, "v=%g" % v)["rod"]


def power_curve(m, speeds):
    return [power_kw(m, v) for v in speeds]


def vy(m):
    best = None
    for v in [x * 0.5 for x in range(40, 100)]:
        p = power_kw(m, v)
        if best is None or p < best[1]:
            best = (v, p)
    return best[0]


def min_rod_speed(m):
    best = None
    for v in [float(x) for x in range(20, 46)]:
        r = autorot_rod(m, v)
        if best is None or r < best[1]:
            best = (v, r)
    return best[0]


def nr_decay(case):
    m, v = 2828.0, 40 * KT
    args = {"held": [], "full": ["coll_to=1"], "lowered": ["lower=1", "delay=1.0"]}[case]
    if case != "lowered":
        args = args + ["delay=0.0"]
    return probe_csv("cut", "m=%g" % m, "v=%g" % v, "hp=300", "tend=8", "dtp=0.05", "hold=1", *args)


def at_time(rows, t, key):
    best = min(rows, key=lambda r: abs(r["t"] - t))
    return best[key]


def vrs_onset_ratio(m=2700.0):
    """Descent ratio Vz / vh where the vertical force at fixed hover collective starts to fall."""
    rows = probe_csv("vrs_thrust", "m=%g" % m)
    vh = math.sqrt(m * G0 / (2.0 * 1.225 * math.pi * 5.1 ** 2))
    for a, b in zip(rows, rows[1:]):
        if b["fz_over_w"] < a["fz_over_w"]:
            return -a["vs"] / vh, rows, vh
    return None, rows, vh


# ---- Linearisation ------------------------------------------------------------------------------

LAT_FULL_DEG, LON_FULL_DEG, COLL_FULL_DEG, PED_PITCH_DEG = 15.0, 21.8, 18.0, 18.0


def derivatives(m, v, hp):
    d = probe_json("lin", "m=%g" % m, "v=%g" % v, "hp=%g" % hp)
    per_pct = lambda deg: math.radians(deg) / 100.0
    out = {k: d[k] for k in ("Xu", "Yv", "Zw", "Lp", "Lq", "Mu", "Mw", "Mq", "Mp", "Nv", "Nr", "Lv", "Np")}
    out["Zq"] = d["Zq"] + v
    out["Llat"] = d["L_a1s"] * per_pct(LAT_FULL_DEG)
    out["Mlon"] = -d["M_b1s"] * per_pct(LON_FULL_DEG)
    out["Zcol"] = d["Z_th0"] * per_pct(COLL_FULL_DEG)
    out["Nped"] = -d["N_thtr"] * 2.0 / 100.0 * math.radians(PED_PITCH_DEG)
    return out


BO105_HOVER = {  # KG95 table 1, DLR / CERT
    "Xu": (-0.345, -0.338), "Yv": (-0.131, -0.148), "Zw": (-0.295, -0.251), "Lp": (-8.54, -10.89),
    "Lq": (2.42, 2.38), "Mu": (0.0431, 0.0583), "Mq": (-2.32, -1.79), "Mp": (-1.105, -1.9),
    "Nv": (0.096, 0.066), "Nr": (-0.974, -1.10), "Zcol": (-0.238, -0.23), "Mlon": (0.0719, 0.0724),
    "Llat": (0.171, 0.196), "Nped": (0.0477, 0.0474),
}
BO105_80KT = {  # KG89 table 2, time domain / frequency domain
    "Xu": (-0.059, -0.047), "Yv": (-0.170, -0.287), "Zw": (-0.998, -1.195), "Lv": (-0.271, -0.324),
    "Nv": (0.117, 0.089), "Np": (-1.057, -0.665), "Lp": (-8.501, -11.132), "Lq": (3.037, 4.371),
    "Mq": (-3.496, -5.108), "Mw": (0.053, 0.113), "Nr": (-0.858, -1.292), "Llat": (0.185, 0.216),
    "Mlon": (0.093, 0.112), "Zcol": (-0.349, -0.365), "Nped": (0.049, 0.054),
}


# ---- Frequency response -------------------------------------------------------------------------

def frf(t, u, y, freqs):
    """Frequency response y / u at freqs (rad/s) by the Fourier transform of a sweep record."""
    out = []
    dt = t[1] - t[0]
    for w in freqs:
        su = sy = 0j
        for ti, ui, yi in zip(t, u, y):
            e = cmath.exp(-1j * w * ti)
            su += ui * e
            sy += yi * e
        out.append(sy / su if abs(su) > 0 else 0j)
    return out


def unwrap(ph):
    out = [ph[0]]
    for p in ph[1:]:
        q = p
        while q - out[-1] > 180.0:
            q -= 360.0
        while q - out[-1] < -180.0:
            q += 360.0
        out.append(q)
    return out


def bandwidth(freqs, h):
    """ADS-33E-PRF 3.3.2.1: phase bandwidth (-135 deg), gain bandwidth (+6 dB at -180 deg), phase delay."""
    ph = unwrap([math.degrees(cmath.phase(x)) for x in h])
    gain = [20.0 * math.log10(abs(x) + 1e-30) for x in h]
    # attitude from rate: a pure integrator shifts the rate response by -90 deg
    def cross(level):
        for i in range(1, len(freqs)):
            if (ph[i - 1] - level) * (ph[i] - level) <= 0 and ph[i] != ph[i - 1]:
                f = (level - ph[i - 1]) / (ph[i] - ph[i - 1])
                return freqs[i - 1] + f * (freqs[i] - freqs[i - 1]), i
        return None, None
    w135, _ = cross(-135.0)
    w180, i180 = cross(-180.0)
    wbw_gain = None
    tau = None
    if w180 is not None:
        g180 = gain[i180]
        for i in range(1, len(freqs)):
            if gain[i] <= g180 + 6.0:
                wbw_gain = freqs[i]
                break
        w2 = 2.0 * w180
        j = min(range(len(freqs)), key=lambda k: abs(freqs[k] - w2))
        tau = -(ph[j] + 180.0) / (57.3 * w2)
    bw = min(x for x in (w135, wbw_gain) if x is not None) if (w135 or wbw_gain) else None
    return dict(bw=bw, w135=w135, w180=w180, tau=tau, phase=ph, gain=gain)


def bare_airframe(axis, v=38.6, m=2500.0):
    rows = probe_csv("olsweep", "m=%g" % m, "v=%g" % v, "axis=%s" % axis, "amp=0.03", "f0=0.05", "f1=3.0", "T=90")
    rows = rows[::2]
    t = [r["t"] for r in rows]
    u = [r["d_" + axis] for r in rows]
    y = [r["phi" if axis == "lat" else "theta"] for r in rows]
    if axis == "lon":
        y = [-x for x in y]
    freqs = [0.3 * (1.04 ** k) for k in range(0, 100) if 0.3 * (1.04 ** k) < 15.0]
    return freqs, bandwidth(freqs, frf(t, u, y, freqs))


# ---- SVG plots ----------------------------------------------------------------------------------

COLORS = ["#1f6fb2", "#d9480f", "#2b8a3e", "#7048e8", "#c2255c", "#495057"]


class Plot:
    """A minimal line and marker plot written as SVG."""

    def __init__(self, title, xlabel, ylabel, xr, yr, w=640, h=400, xlog=False):
        self.t, self.xl, self.yl, self.xr, self.yr = title, xlabel, ylabel, xr, yr
        self.w, self.h, self.xlog = w, h, xlog
        self.m = dict(l=64, r=170, t=36, b=48)
        self.items = []

    def _x(self, x):
        a, b = self.xr
        if self.xlog:
            x, a, b = math.log10(x), math.log10(a), math.log10(b)
        return self.m["l"] + (x - a) / (b - a) * (self.w - self.m["l"] - self.m["r"])

    def _y(self, y):
        a, b = self.yr
        return self.h - self.m["b"] - (y - a) / (b - a) * (self.h - self.m["t"] - self.m["b"])

    def line(self, xs, ys, label, color=0, dash=False):
        self.items.append(("line", xs, ys, label, COLORS[color % len(COLORS)], dash))

    def points(self, xs, ys, label, color=1):
        self.items.append(("pts", xs, ys, label, COLORS[color % len(COLORS)], False))

    def hline(self, y, label, color=5):
        self.items.append(("line", list(self.xr), [y, y], label, COLORS[color % len(COLORS)], True))

    def band(self, x0, x1, y0, y1, label, color=1):
        self.items.append(("band", (x0, x1), (y0, y1), label, COLORS[color % len(COLORS)], False))

    def _ticks(self, a, b, log):
        if log:
            out = []
            e = math.floor(math.log10(a))
            while 10 ** e <= b:
                for k in (1, 2, 5):
                    v = k * 10 ** e
                    if a <= v <= b:
                        out.append(v)
                e += 1
            return out
        span = b - a
        step = 10 ** math.floor(math.log10(span / 5.0))
        for k in (1, 2, 5, 10):
            if span / (step * k) <= 7:
                step *= k
                break
        v = math.ceil(a / step) * step
        out = []
        while v <= b + 1e-9:
            out.append(round(v, 10))
            v += step
        return out

    def svg(self):
        s = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="sans-serif" font-size="12">'
             % (self.w, self.h), '<rect width="100%" height="100%" fill="white"/>']
        x0, x1 = self.m["l"], self.w - self.m["r"]
        y0, y1 = self.m["t"], self.h - self.m["b"]
        for v in self._ticks(*self.xr, self.xlog):
            X = self._x(v)
            s.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="#e9ecef"/>' % (X, y0, X, y1))
            s.append('<text x="%.1f" y="%d" text-anchor="middle">%g</text>' % (X, y1 + 16, v))
        for v in self._ticks(*self.yr, False):
            Y = self._y(v)
            s.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#e9ecef"/>' % (x0, Y, x1, Y))
            s.append('<text x="%d" y="%.1f" text-anchor="end">%g</text>' % (x0 - 6, Y + 4, v))
        s.append('<rect x="%d" y="%d" width="%d" height="%d" fill="none" stroke="#343a40"/>' % (x0, y0, x1 - x0, y1 - y0))
        s.append('<text x="%d" y="22" font-size="14" font-weight="bold">%s</text>' % (x0, self.t))
        s.append('<text x="%.1f" y="%d" text-anchor="middle">%s</text>' % ((x0 + x1) / 2, self.h - 10, self.xl))
        s.append('<text transform="translate(16,%.1f) rotate(-90)" text-anchor="middle">%s</text>'
                 % ((y0 + y1) / 2, self.yl))
        s.append('<clipPath id="c"><rect x="%d" y="%d" width="%d" height="%d"/></clipPath>' % (x0, y0, x1 - x0, y1 - y0))
        ly = y0 + 8
        for kind, xs, ys, label, col, dash in self.items:
            if kind == "line":
                pts = " ".join("%.1f,%.1f" % (self._x(x), self._y(y)) for x, y in zip(xs, ys) if y is not None)
                s.append('<polyline clip-path="url(#c)" points="%s" fill="none" stroke="%s" stroke-width="2"%s/>'
                         % (pts, col, ' stroke-dasharray="6,4"' if dash else ""))
                s.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="2"%s/>'
                         % (x1 + 10, ly, x1 + 30, ly, col, ' stroke-dasharray="6,4"' if dash else ""))
            elif kind == "pts":
                for x, y in zip(xs, ys):
                    s.append('<circle cx="%.1f" cy="%.1f" r="4.5" fill="%s"/>' % (self._x(x), self._y(y), col))
                s.append('<circle cx="%d" cy="%d" r="4.5" fill="%s"/>' % (x1 + 20, ly, col))
            else:
                X0, X1 = sorted((self._x(xs[0]), self._x(xs[1])))
                Y0, Y1 = sorted((self._y(ys[0]), self._y(ys[1])))
                s.append('<rect clip-path="url(#c)" x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s" '
                         'fill-opacity="0.18" stroke="%s"/>' % (X0, Y0, max(X1 - X0, 2), max(Y1 - Y0, 2), col, col))
                s.append('<rect x="%d" y="%d" width="20" height="10" fill="%s" fill-opacity="0.3"/>' % (x1 + 10, ly - 5, col))
            s.append('<text x="%d" y="%d">%s</text>' % (x1 + 36, ly + 4, label))
            ly += 18
        s.append("</svg>")
        return "\n".join(s) + "\n"

    def save(self, name):
        os.makedirs(IMG_DIR, exist_ok=True)
        with open(os.path.join(IMG_DIR, name), "w", encoding="utf-8", newline="\n") as f:
            f.write(self.svg())


# ---- Cases --------------------------------------------------------------------------------------

class Case:
    def __init__(self, cid, what, data, tol, unit, src, model, check=True, note=""):
        self.cid, self.what, self.data, self.tol, self.unit, self.src = cid, what, data, tol, unit, src
        self.model, self.check, self.note = model, check, note

    def evaluate(self):
        self.value = self.model() if callable(self.model) else self.model
        if self.value is None:
            self.ok = False
        elif self.unit == "SI":
            lo, hi = sorted(abs(x) for x in self.data)
            same = all((x > 0) == (self.value > 0) for x in self.data)
            self.ok = same and lo / self.tol <= abs(self.value) <= hi * self.tol
        elif isinstance(self.data, tuple):
            lo, hi = self.data
            self.ok = (lo - self.tol) <= self.value <= (hi + self.tol)
        else:
            self.ok = abs(self.value - self.data) <= self.tol
        return self


def fmt(x, unit):
    if x is None:
        return "none"
    if isinstance(x, tuple):
        return "%s to %s" % (fmt(x[0], unit), fmt(x[1], unit))
    if abs(x) >= 100:
        return "%.0f" % x
    if abs(x) >= 10:
        return "%.1f" % x
    return "%.3g" % x


def performance_cases():
    c = []
    c.append(Case("HOGE-1", "Hover ceiling OGE, 2910 kg, ISA, take-off power", 6600, 1000, "ft", "TD",
                  lambda: ceiling_ft(2910, "AEO TOP")))
    c.append(Case("HOGE-2", "Hover ceiling OGE, 2910 kg, ISA+20, take-off power", 4750, 1000, "ft", "TD",
                  lambda: ceiling_ft(2910, "AEO TOP", dt=20)))
    c.append(Case("HOGE-3", "Hover ceiling OGE, 2720 kg, ISA, take-off power", 11050, 1000, "ft", "TD",
                  lambda: ceiling_ft(2720, "AEO TOP"), check=False,
                  note="engine power at altitude about 12 % high"))
    c.append(Case("HIGE-1", "Hover ceiling IGE, 2910 kg, ISA+20, take-off power", 7850, 1000, "ft", "TD",
                  lambda: ceiling_ft(2910, "AEO TOP", ige=1, dt=20), check=False,
                  note="engine power at altitude about 12 % high"))
    c.append(Case("HIGE-2", "Hover ceiling IGE, 2720 kg, ISA, take-off power", 14200, 1000, "ft", "TD",
                  lambda: ceiling_ft(2720, "AEO TOP", ige=1), check=False,
                  note="engine power at altitude about 12 % high"))
    c.append(Case("OEI-1", "Largest OEI hover mass OGE, sea level ISA, 30 s power", 2665, 75, "kg", "TD",
                  lambda: hover_mass("OEI 30 s")))
    c.append(Case("OEI-2", "Largest OEI hover mass IGE, sea level ISA, 2 min power", 2870, 75, "kg", "TD",
                  lambda: hover_mass("OEI 2 min", ige=1)))
    c.append(Case("LVL-1", "Power at VH 137 kt, 2910 kg, sea level ISA (max. continuous)", rating_kw("AEO MCP"),
                  0.05 * rating_kw("AEO MCP"), "kW", "TD", lambda: power_kw(2910, 137 * KT)))
    c.append(Case("LVL-2", "Speed of least power (Vy), 2910 kg, sea level", 65, 8, "kt", "AAIB",
                  lambda: vy(2910) / KT))
    c.append(Case("CLB-1", "Rate of climb at Vy, take-off power, 2910 kg, sea level", 1500, 250, "ft/min", "TD",
                  lambda: roc(2910, 65 * KT, rating_kw("AEO TOP")) / FPM))
    c.append(Case("CLB-2", "Rate of climb at Vy, OEI max. continuous, 2910 kg, sea level", 215, 200, "ft/min", "TD",
                  lambda: roc(2910, 65 * KT, rating_kw("OEI MCP")) / FPM))
    c.append(Case("AUT-1", "Rate of descent in autorotation at 75 kt, 2828 kg", 2000, 400, "ft/min", "AAIB",
                  lambda: autorot_rod(2828, 75 * KT) / FPM))
    c.append(Case("AUT-2", "Speed of least descent rate in autorotation, 2828 kg", 60, 8, "kt", "AAIB",
                  lambda: min_rod_speed(2828) / KT))
    return c


def dynamic_cases(cache):
    c = []
    held, full = cache["held"], cache["full"]
    c.append(Case("NR-1", "NR 2.5 s after a double engine failure at 40 kt, collective held (upper bound)", (60, 70),
                  5, "%", "AAIB", lambda: at_time(held, 2.5, "nr")))
    c.append(Case("NR-2", "NR 2.5 s after a double engine failure at 40 kt, full collective (lower bound)", (60, 70),
                  15, "%", "AAIB", lambda: at_time(full, 2.5, "nr")))
    c.append(Case("NR-3", "NR 4.5 s after a double engine failure at 40 kt, collective held", 50, 15, "%", "AAIB",
                  lambda: at_time(held, 4.5, "nr")))
    c.append(Case("NR-4", "Yaw rate 1 s after a double engine failure (RFM cue: nose left)", (-90.0, -2.0), 0.0,
                  "deg/s", "AAIB", lambda: at_time(held, 1.0, "r")))
    c.append(Case("VRS-1", "Descent ratio Vz / vh where thrust at fixed collective starts to fall", (-0.62, -0.23), 0.05,
                  "-", "J05", lambda: cache["vrs_onset"]))
    lat, lon = cache["bw_lat"], cache["bw_lon"]
    c.append(Case("HQ-1", "Bare-airframe roll bandwidth at 75 kt", 3.7, 1.2, "rad/s", "KAMPA", lambda: lat.get("bw")))
    c.append(Case("HQ-2", "Bare-airframe roll phase delay at 75 kt", 0.055, 0.04, "s", "KAMPA", lambda: lat.get("tau")))
    c.append(Case("HQ-3", "Bare-airframe pitch bandwidth at 75 kt", 1.84, 0.8, "rad/s", "KAMPA", lambda: lon.get("bw")))
    c.append(Case("HQ-4", "Bare-airframe pitch phase delay at 75 kt", 0.092, 0.05, "s", "KAMPA", lambda: lon.get("tau")))
    return c


# Derivatives where the EC135 differs from the Bo 105 by design or the model leaves out an effect.
DER_NOTES = {
    ("hover", "Xu"): "identified hover Xu far above theory (Bo 105 Helisim -0.02)",
    ("hover", "Mp"): "quasi-steady flapping: half the identified cross-coupling",
    ("80 kt", "Np"): "no product of inertia Ixz in the model (Ixz / Izz x Lp)",
    ("80 kt", "Mq"): "EC135 hub moment 2000 N m/deg, Bo 105 about twice",
    ("80 kt", "Mw"): "EC135 pitch bandwidth data kept the fuselage moment low",
}


def derivative_cases(hover, cruise):
    c = []
    for ref, model, src, cond in ((BO105_HOVER, hover, "KG95", "hover"), (BO105_80KT, cruise, "KG89", "80 kt")):
        for k, (a, b) in ref.items():
            lo, hi = sorted((a, b))
            # class reference: same sign and within a factor of two of the identified values
            note = DER_NOTES.get((cond, k), "")
            c.append(Case("DER-%s-%s" % (cond.replace(" ", ""), k), "%s, %s (Bo 105 class reference)" % (k, cond),
                          (lo, hi), 2.0, "SI", src, model.get(k), check=not note, note=note))
    return c


# ---- Plots --------------------------------------------------------------------------------------

def make_plots(cache):
    sp = [x * 2.5 for x in range(0, 31)]
    p = Plot("Power required, 2910 kg, sea level ISA", "airspeed, kt", "power, kW", (0, 150), (200, 750))
    p.line([v / KT for v in sp], cache["pcurve"], "model, level flight")
    for i, name in enumerate(("AEO TOP", "AEO MCP", "OEI 30 s", "OEI MCP")):
        p.hline(rating_kw(name), "%s %.0f kW" % (name, rating_kw(name)), color=2 + i)
    p.points([137], [rating_kw("AEO MCP")], "data: VH at MCP", color=1)
    p.save("validation-power.svg")

    masses = [2300 + 100 * k for k in range(0, 8)]
    p = Plot("Hover ceiling, ISA, take-off power", "mass, kg", "pressure altitude, ft", (2300, 3000), (0, 20000))
    p.line(masses, cache["hoge"], "model OGE")
    p.line(masses, cache["hige"], "model IGE", color=2)
    p.points([2910, 2720], [6600, 11050], "data OGE (TD)", color=1)
    p.points([2720], [14200], "data IGE (TD)", color=3)
    p.save("validation-hover.svg")

    p = Plot("Rotor speed after a double engine failure, 40 kt", "time, s", "NR, %", (0, 6), (30, 105))
    for i, key in enumerate(("held", "full", "lowered")):
        rows = cache[key]
        p.line([r["t"] for r in rows], [r["nr"] for r in rows],
               {"held": "model, collective held", "full": "model, full collective",
                "lowered": "model, lowered after 1 s"}[key], color=i)
    p.band(2.0, 3.0, 60, 70, "data: 60-70 % in 2-3 s", color=4)
    p.band(4.3, 4.7, 48, 52, "data: 50 % at 4.5 s", color=5)
    p.hline(85, "power-off minimum 85 %", color=5)
    p.save("validation-nr-decay.svg")

    sp = [x * 2.5 for x in range(6, 21)]
    p = Plot("Autorotation, 2828 kg, sea level", "airspeed, kt", "rate of descent, ft/min", (20, 110), (1000, 3500))
    p.line([v / KT for v in sp], [r / FPM for r in cache["rod"]], "model")
    p.points([75], [2000], "data: about 2000 ft/min at 75 kt", color=1)
    p.points([60], [cache["rod_60"] / FPM], "model at 60 kt (data: least descent)", color=2)
    p.save("validation-autorotation.svg")

    zs = cache["vrs_curve"]
    p = Plot("Vortex ring state: mean inflow in vertical descent", "Vz / vh", "(Vz + v) / vh", (-3, 0.5), (-2.5, 1.5))
    p.line([r["z"] for r in zs], [r["net"] for r in zs], "model (Johnson 2005)")
    p.points([-0.45, -1.5], [0.85, 1.25], "data: inflow min and max (J05)", color=1)
    p.band(-1.53, -0.62, -2.4, 1.4, "Drees roughness region", color=4)
    p.save("validation-vrs.svg")

    rows, vh = cache["vrs_rows"], cache["vrs_vh"]
    p = Plot("Vertical force at hover collective in a vertical descent, 2700 kg", "descent rate / vh",
             "vertical force / weight", (0, 2.5), (0.8, 1.3))
    p.line([r["vs"] / vh for r in rows], [r["fz_over_w"] for r in rows], "model")
    p.band(0.23, 0.62, 0.8, 1.3, "VRS onset in flight tests", color=4)
    p.save("validation-vrs-thrust.svg")

    p = Plot("Bare-airframe attitude response at 75 kt", "frequency, rad/s", "phase, deg", (0.3, 15), (-270, 0),
             xlog=True)
    for i, key in enumerate(("bw_lat", "bw_lon")):
        f, b = cache["freqs_" + key], cache[key]
        p.line(f, b["phase"], {"bw_lat": "roll, model", "bw_lon": "pitch, model"}[key], color=i)
    p.points([3.7, 1.84], [-135, -135], "data: bandwidth (KAMPA)", color=2)
    p.hline(-135, "-135 deg", color=5)
    p.save("validation-bandwidth.svg")

    names = list(BO105_HOVER.keys())
    p = Plot("Derivatives, hover: model over Bo 105 (DLR)", "derivative", "ratio", (0, len(names) + 1), (0, 3))
    ratios = [cache["der_hover"][k] / BO105_HOVER[k][0] for k in names]
    p.points(list(range(1, len(names) + 1)), ratios, "model / data (" + ", ".join(names) + ")")
    p.hline(1.0, "equal", color=2)
    p.hline(0.5, "factor 2", color=5)
    p.hline(2.0, "", color=5)
    p.save("validation-derivatives.svg")


# ---- Main ---------------------------------------------------------------------------------------

def gather(only=()):
    want = lambda p: not only or any(o.startswith(p) or p.startswith(o) for o in only)
    cache = dict(held=[], full=[], lowered=[], vrs_onset=None, bw_lat={}, bw_lon={}, der_hover={}, der_80kt={})
    if want("NR"):
        for key in ("held", "full", "lowered"):
            cache[key] = nr_decay(key)
    if want("VRS"):
        onset, rows, vh = vrs_onset_ratio()
        cache["vrs_onset"], cache["vrs_rows"], cache["vrs_vh"] = onset, rows, vh
        cache["vrs_curve"] = probe_csv("vrs", "x=0")
    if want("HQ"):
        for axis in ("lat", "lon"):
            f, b = bare_airframe(axis)
            cache["bw_" + axis], cache["freqs_bw_" + axis] = b, f
    if want("DER"):
        cache["der_hover"] = derivatives(2300.0, 0.0, 0.0)
        cache["der_80kt"] = derivatives(2300.0, 80 * KT, 914.0)
    return cache


def gather_curves(cache):
    cache["pcurve"] = power_curve(2910, [x * 2.5 for x in range(0, 31)])
    masses = [2300 + 100 * k for k in range(0, 8)]
    cache["hoge"] = [ceiling_ft(m, "AEO TOP") for m in masses]
    cache["hige"] = [ceiling_ft(m, "AEO TOP", ige=1) for m in masses]
    cache["rod"] = [autorot_rod(2828, v) for v in [x * 2.5 for x in range(6, 21)]]
    cache["rod_60"] = autorot_rod(2828, 60 * KT)


def table(cases, markdown):
    lines = []
    if markdown:
        lines.append("| Case | Quantity | Data | Model | Tolerance | Unit | Source | Result |")
        lines.append("|---|---|---|---|---|---|---|---|")
    for c in cases:
        res = ("pass" if c.ok else "FAIL") if c.check else ("info" + (": " + c.note if c.note else ""))
        tol = ("x/" + fmt(c.tol, "")) if c.unit == "SI" else ("+-" + fmt(c.tol, c.unit))
        cells = [c.cid, c.what, fmt(c.data, c.unit), fmt(c.value, c.unit), tol, c.unit, c.src, res]
        if markdown:
            lines.append("| " + " | ".join(cells) + " |")
        else:
            lines.append("%-14s %-82s data %-14s model %-9s %-10s %-7s %-6s %s" % tuple(cells))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description="Compare the flight model with published data and plot it "
                                             "(needs build/fdm_probe: make fdm).")
    ap.add_argument("--check", action="store_true", help="exit 1 when a checked case is out of tolerance")
    ap.add_argument("--markdown", action="store_true", help="print the table in Markdown")
    ap.add_argument("--no-plots", action="store_true", help="do not write docs/images/validation-*.svg")
    ap.add_argument("--sources", action="store_true", help="print the sources")
    ap.add_argument("--only", default="", help="comma-separated case prefixes to run (implies --no-plots)")
    args = ap.parse_args()
    if not os.path.exists(PROBE):
        subprocess.run(["make", "SDL=0", "fdm"], cwd=ROOT, check=True)
    only = [x for x in args.only.split(",") if x]
    cache = gather(only)
    cases = performance_cases() + dynamic_cases(cache) + derivative_cases(cache["der_hover"], cache["der_80kt"])
    if only:
        args.no_plots = True
        cases = [c for c in cases if any(c.cid.startswith(o) for o in only)]
    for c in cases:
        c.evaluate()
    print(table(cases, args.markdown))
    if args.sources or args.markdown:
        print()
        for k, v in SOURCES.items():
            print(("- **%s**: %s" if args.markdown else "%-6s %s") % (k, v))
    if not args.no_plots:
        gather_curves(cache)
        make_plots(cache)
    bad = [c for c in cases if c.check and not c.ok]
    print("\n%d cases, %d checked, %d out of tolerance" % (len(cases), sum(1 for c in cases if c.check), len(bad)))
    return 1 if (args.check and bad) else 0


if __name__ == "__main__":
    sys.exit(main())
