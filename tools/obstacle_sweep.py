#!/usr/bin/env python3
"""Fly the close-obstacle vision mission with the block moved, and report the clearances.

The scenario case "vision missions: an obstacle appearing close ahead on the descent, believed"
moves its block AZOS_CLOSE_D m along the route and AZOS_CLOSE_N m across it. This tool runs it
over a grid of such moves, one process per run, and prints for each the closest approach to the
block, whether the FMS stopped in its proximity hover, and whether the case passed; then the
least, 10th percentile and median clearance over the grid. A small move changes what the vision
unit renders, the box the lanes keep and so the path planned round it: the grid shows how near
the aircraft can come over boxes as they really come out, which one run cannot.

The default grid (along -8..8 m by 2, across -3, 0, 3 m: 27 runs) is the one of
docs/design/sensed-obstacles.md section 9. The exit status is 1 when any run fails, else 0.

Usage:
    python tools/obstacle_sweep.py [--exe PATH] [-j N] [--along LIST] [--across LIST] [--out DIR]

    --exe PATH     scenario binary (default build/scenario_tests, .exe on Windows)
    -j N           processes at a time (default: number of CPUs - 1)
    --along LIST   moves along the route, m, comma-separated (default -8,-6,...,8)
    --across LIST  moves across it, m (default -3,0,3)
    --out DIR      keep each run's output there as d<along>_n<across>.txt

Python 3.9 standard library only; works under Git Bash and cmd on Windows and on Linux.
"""
import argparse
import concurrent.futures
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CASE = "vision missions: an obstacle appearing close ahead on the descent, believed"
PASS_LINE = "1 cases, 0 failed"


def floats(text):
    return [float(v) for v in text.split(",") if v.strip()]


def run(exe, along, across, out):
    env = dict(os.environ)
    env["AZOS_CLOSE_D"] = "%g" % along
    env["AZOS_CLOSE_N"] = "%g" % across
    p = subprocess.run([exe, "--case", CASE], cwd=ROOT, env=env, stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, universal_newlines=True, check=False)
    text = p.stdout
    if out:
        with open(os.path.join(out, "d%+g_n%+g.txt" % (along, across)), "w") as f:
            f.write(text)
    m = re.search(r"closest ([-0-9.]+) m", text)
    return {
        "along": along,
        "across": across,
        "closest": float(m.group(1)) if m else float("nan"),
        "prox": "FMS proximity hover: yes" in text,
        "ok": p.returncode == 0 and PASS_LINE in text,
    }


def main():
    exe = os.path.join(ROOT, "build", "scenario_tests" + (".exe" if os.name == "nt" else ""))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--exe", default=exe)
    ap.add_argument("-j", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--along", type=floats, default=[-8, -6, -4, -2, 0, 2, 4, 6, 8])
    ap.add_argument("--across", type=floats, default=[-3, 0, 3])
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    a.exe = os.path.abspath(a.exe)
    if not os.path.isfile(a.exe):
        print("no scenario binary at %s" % a.exe)
        return 1
    if a.out:
        os.makedirs(a.out, exist_ok=True)
    grid = [(d, n) for d in a.along for n in a.across]
    with concurrent.futures.ThreadPoolExecutor(a.j) as ex:
        res = list(ex.map(lambda g: run(a.exe, g[0], g[1], a.out), grid))
    print("along  across  closest  prox  result")
    for r in res:
        print("%+5g  %+6g  %7.1f  %-4s  %s" % (r["along"], r["across"], r["closest"], "yes" if r["prox"] else "no",
                                             "pass" if r["ok"] else "FAIL"))
    cl = sorted(r["closest"] for r in res)
    print("runs %d, failed %d, proximity hovers %d; closest: least %.1f m, p10 %.1f m, median %.1f m" % (
        len(res), sum(1 for r in res if not r["ok"]), sum(1 for r in res if r["prox"]), cl[0], cl[len(cl) // 10],
        cl[len(cl) // 2]))
    return 0 if all(r["ok"] for r in res) else 1


if __name__ == "__main__":
    sys.exit(main())
