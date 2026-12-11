#!/usr/bin/env python3
"""Entry sweep of the automatic autorotation: height x speed x mass x wind, flown closed loop.

Each case starts trimmed, fails both engines (eng) or the tail rotor drive (tr) and lets the
flight computers fly to the ground (build/fdm_probe landing). Pass criteria are the touchdown
bounds of the scenario suite and the power-off rotor speed limits of the type certificate
(docs/design/autorotation-envelope.md).

    python tools/autorot_sweep.py                  # default grid, table on stdout
    python tools/autorot_sweep.py --fail tr        # tail rotor drive failures
    python tools/autorot_sweep.py --csv out.csv --markdown
    python tools/autorot_sweep.py --check          # exit 1 if a case of the safe envelope fails
    python tools/autorot_sweep.py --load out.csv --markdown   # tables of an earlier run
"""
import argparse
import concurrent.futures
import csv
import io
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROBE = os.environ.get("AZOS_PROBE") or os.path.join(ROOT, "build", "fdm_probe.exe" if os.name == "nt" else "fdm_probe")

TD_SINK_MAX = 2.8   # m/s, the skids bottom near 2.9 (tail-rotor-failure.md 8)
TD_GS_MAX = 14.0    # m/s, run-on limit 15 m/s
TD_ATT_MAX = 8.0    # deg, bank or pitch at touchdown
GND_ATT_MAX = 13.0  # deg, nose dip in the run-on
NR_OFF_MAX = 106.0  # %, power-off maximum, UK CAA TCDS UK.TC.R.00064 III.9
NR_OFF_MIN = 85.0   # %, power-off minimum above 1900 kg, the same
NR_ENTRY_MIN = 75.0  # %, least recoverable rotor speed (AAIB 3/2015)

FUEL_HEAVY = 560.0  # kg: 2700 kg
FUEL_LIGHT = 160.0  # kg: 2300 kg

WINDS = {
    "calm": None,
    "head8": "env wind {hdg} 8 0",
    "tail5": "env wind {back} 5 0",
    "cross8": "env wind {side} 8 0",
}


def grids(name):
    """Heights (m) and speeds (m/s) of a grid."""
    if name == "quick":
        return [30, 100, 200, 400], [0, 25, 40, 55]
    if name == "speed":
        return [400], [20, 30, 40, 45, 50, 55, 60, 65]
    return [5, 10, 20, 30, 50, 80, 100, 150, 200, 300, 400, 500], [0, 10, 20, 25, 30, 40, 50, 55, 65]


def run_case(fail, h, v, fuel, wind, hdg=90.0):
    args = [PROBE, "landing", "start air height=%g speed=%g hdg=%g" % (h, v, hdg), "%g" % fuel, fail]
    if WINDS[wind] is not None:
        args.append("pre:" + WINDS[wind].format(hdg=hdg, back=(hdg + 180.0) % 360.0, side=(hdg + 90.0) % 360.0))
    out = subprocess.run(args, capture_output=True, text=True, cwd=ROOT, timeout=600).stdout
    rows = list(csv.DictReader(io.StringIO(out)))
    r = rows[-1] if rows else {"crash": "probe failed"}
    r.update({"fail": fail, "height": h, "speed": v, "fuel": fuel, "wind": wind})
    return r


def verdict(r):
    """'pass', or the first criterion missed."""
    if r.get("crash", "-") not in ("-", ""):
        return r["crash"] + (" after touchdown" if r.get("crash_after_td") == "1" else "")
    if r.get("touched") != "1":
        return "no touchdown"
    if float(r["td_sink"]) >= TD_SINK_MAX:
        return "sink %.1f" % float(r["td_sink"])
    if float(r["td_gs"]) >= TD_GS_MAX:
        return "ground speed %.1f" % float(r["td_gs"])
    if float(r["td_att"]) >= TD_ATT_MAX:
        return "attitude %.0f" % float(r["td_att"])
    if float(r["gnd_att"]) >= GND_ATT_MAX:
        return "run-on attitude %.0f" % float(r["gnd_att"])
    if int(r.get("trips", "0")) != 0:
        return "lane monitor trip"
    return "pass"


def nr_verdict(r):
    """Rotor speed in the power-off limits from the entry to the cushion."""
    try:
        lo, hi = float(r["nr_min_glide"]), float(r["nr_max_glide"])
    except (KeyError, ValueError):
        return "-"
    bad = []
    if hi > NR_OFF_MAX:
        bad.append("NR %.1f > %.0f" % (hi, NR_OFF_MAX))
    if lo < NR_OFF_MIN:
        bad.append("NR %.1f < %.0f" % (lo, NR_OFF_MIN))
    return "; ".join(bad) if bad else "ok"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fail", default="eng", choices=["eng", "tr"])
    ap.add_argument("--grid", default="full", choices=["full", "quick", "speed"])
    ap.add_argument("--heights", help="comma-separated heights, m")
    ap.add_argument("--speeds", help="comma-separated speeds, m/s")
    ap.add_argument("--mass", default="heavy", help="heavy, light or both")
    ap.add_argument("--wind", default="calm", help="comma-separated: " + ", ".join(WINDS))
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--csv", help="write every case to this file")
    ap.add_argument("--markdown", action="store_true", help="tables as markdown")
    ap.add_argument("--check", action="store_true", help="exit 1 if a case of the safe envelope fails")
    ap.add_argument("--load", help="read the cases of an earlier --csv instead of flying them")
    a = ap.parse_args()
    if a.load:
        with open(a.load, newline="") as f:
            res = list(csv.DictReader(f))
        for r in res:
            for k in ("height", "speed", "fuel"):
                r[k] = float(r[k])
        a.fail = res[0]["fail"]
        hs = sorted({r["height"] for r in res})
        vs = sorted({r["speed"] for r in res})
        fuels = sorted({r["fuel"] for r in res}, reverse=True)
        winds = [w for w in WINDS if any(r["wind"] == w for r in res)]
    else:
        if not os.path.exists(PROBE):
            sys.exit("build the probe first: make fdm")
        hs, vs = grids(a.grid)
        if a.heights:
            hs = [float(x) for x in a.heights.split(",")]
        if a.speeds:
            vs = [float(x) for x in a.speeds.split(",")]
        fuels = {"heavy": [FUEL_HEAVY], "light": [FUEL_LIGHT], "both": [FUEL_HEAVY, FUEL_LIGHT]}[a.mass]
        winds = a.wind.split(",")
        cases = [(a.fail, h, v, f, w) for f in fuels for w in winds for h in hs for v in vs]
        with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:
            res = list(ex.map(lambda c: run_case(*c), cases))
    for r in res:
        r["verdict"] = verdict(r)
        r["nr"] = nr_verdict(r)
    if a.csv:
        keys = list(res[0].keys())
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
            w.writeheader()
            w.writerows(res)
    failed = 0
    for f in fuels:
        for wd in winds:
            sub = [r for r in res if r["fuel"] == f and r["wind"] == wd]
            mass = sub[0].get("mass", "?")
            print("\n%s, %s kg, wind %s: touchdown sink m/s / ground speed m/s, or why it failed; in brackets (~) "
                  "outside the safe envelope" % (a.fail, mass, wd))
            head = ["height \\ speed"] + ["%g m/s" % v for v in vs]
            lines = [head]
            for h in hs:
                row = ["%g m" % h]
                for v in vs:
                    r = next(x for x in sub if x["height"] == h and x["speed"] == v)
                    if r["verdict"] == "pass":
                        cell = "%.1f / %.0f" % (float(r["td_sink"]), float(r["td_gs"]))
                    else:
                        cell = "**%s**" % r["verdict"] if a.markdown else "X " + r["verdict"]
                    if r["nr"] not in ("ok", "-"):
                        cell += " (%s)" % r["nr"]
                    if not in_safe_envelope(r):
                        cell = "(" + cell + ")" if a.markdown else cell + " ~"
                    row.append(cell)
                lines.append(row)
            if a.markdown:
                print("| " + " | ".join(lines[0]) + " |")
                print("|" + "---|" * len(lines[0]))
                for ln in lines[1:]:
                    print("| " + " | ".join(ln) + " |")
            else:
                for ln in lines:
                    print("  ".join("%-22s" % c for c in ln))
    if a.check:
        for r in res:  # outside the envelope a case may fail: the avoid area
            if in_safe_envelope(r) and (r["verdict"] != "pass" or r["nr"] not in ("ok", "-")):
                print("FAIL %s %gm %gm/s fuel %g %s: %s, %s" % (r["fail"], r["height"], r["speed"], r["fuel"], r["wind"],
                                                             r["verdict"], r["nr"]))
                failed += 1
        print("\n%d cases, %d in the safe envelope failed" % (len(res), failed))
    return 1 if failed else 0


# Speed bands (m/s, from, below) at the failure and the least height (m) above ground in each, by
# wind; below the height, and outside every band, is the avoid area of the height-velocity
# diagram (docs/design/autorotation-envelope.md).
ENVELOPE = {
    "eng": {
        "calm": [(30.0, 99.0, 150.0), (20.0, 30.0, 300.0), (0.0, 20.0, 500.0)],
        "head8": [(30.0, 99.0, 150.0), (20.0, 30.0, 300.0), (0.0, 20.0, 500.0)],
        "cross8": [(30.0, 99.0, 150.0), (20.0, 30.0, 300.0), (0.0, 20.0, 500.0)],
        "tail5": [(30.0, 99.0, 300.0), (20.0, 30.0, 400.0)],
    },
    # tail rotor drive: from 40 m/s on the aircraft flies on, on the fin (tail-rotor-failure.md)
    "tr": {
        "calm": [(30.0, 40.0, 100.0), (20.0, 30.0, 300.0), (0.0, 20.0, 500.0)],
        "head8": [(30.0, 40.0, 100.0), (20.0, 30.0, 200.0)],
        "cross8": [(30.0, 40.0, 100.0)],
        "tail5": [(0.0, 20.0, 300.0)],
    },
}


def in_safe_envelope(r):
    """True for an entry outside the avoid area: in a speed band of its wind, high enough."""
    v, h = float(r["speed"]), float(r["height"])
    for v_lo, v_hi, h_min in ENVELOPE.get(r["fail"], {}).get(r["wind"], []):
        if v_lo - 0.5 <= v < v_hi - 0.5:
            return h >= h_min - 0.5
    return False


if __name__ == "__main__":
    sys.exit(main())
