#!/usr/bin/env python3
"""Run the closed-loop scenario tests in parallel, one case per process.

The scenario binary (tests/scenarios, built as scenario_tests) lists its cases with --list and
runs one with --case NAME. This driver takes the cases from a queue, longest first, and runs up
to N of them at a time as separate processes, so the long flights start at once and the short
cases fill the other workers around them. It prints one line per case as it finishes, then the
full output of every failed case, and the totals. The exit status is 1 when any case fails (or
the binary cannot list its cases), else 0.

The order comes from the run times of the last run (scenario_times.txt next to the binary,
written after every run) or, before the first run, from the checked-in estimates in
tests/scenarios/case_times.txt. A case found in neither goes first, since it may be long.
`--save-estimates` rewrites the checked-in file from this run.

Usage:
    python tools/run_scenarios.py [--exe PATH] [-j N] [--timeout S] [--save-estimates] [TEXT ...]

    --exe PATH        scenario binary (default build/scenario_tests, .exe on Windows)
    -j N              processes at a time (default: number of CPUs - 1)
    --timeout S       stop a case that runs longer than S seconds and fail it (default 1800)
    --save-estimates  write this run's times to tests/scenarios/case_times.txt
    TEXT              run only the cases whose name contains one of these texts

The environment (AZOS_NOISE, AZOS_LONG_S) is passed to every case unchanged. Python 3.9
standard library only; works under Git Bash and cmd on Windows and on Linux.
"""
import argparse
import concurrent.futures
import os
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ESTIMATES = os.path.join(ROOT, "tests", "scenarios", "case_times.txt")
TIMES_NAME = "scenario_times.txt"
DEFAULT_TIMEOUT_S = 1800.0
PASS_LINE = "1 cases, 0 failed"


def default_exe():
    name = "scenario_tests" + (".exe" if os.name == "nt" else "")
    return os.path.join("build", name)


def read_times(path):
    """Read 'seconds<TAB>case name' lines; a missing or bad file gives no times."""
    times = {}
    try:
        with open(path, encoding="utf-8") as f:
            for line in f:
                sec, sep, name = line.rstrip("\n").partition("\t")
                if sep and name:
                    try:
                        times[name] = float(sec)
                    except ValueError:
                        pass
    except OSError:
        pass
    return times


def write_times(path, times):
    try:
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            for name, sec in sorted(times.items(), key=lambda kv: (-kv[1], kv[0])):
                f.write("%.1f\t%s\n" % (sec, name))
    except OSError as e:
        print("could not write %s: %s" % (path, e))


def list_cases(exe):
    try:
        p = subprocess.run([exe, "--list"], cwd=ROOT, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as e:
        print("cannot list the cases of %s: %s" % (exe, e))
        return None
    out = p.stdout.decode("utf-8", "replace")
    if p.returncode != 0:
        print("%s --list failed (exit %d):\n%s" % (exe, p.returncode, out))
        return None
    return [line.strip("\r") for line in out.split("\n") if line.strip()]


RUNNING = set()          # processes of the cases running now, stopped if the driver is stopped
RUNNING_LOCK = threading.Lock()
STOPPING = threading.Event()


def run_case(exe, name, timeout_s):
    """Run one case in its own process: (passed, seconds, output)."""
    t0 = time.monotonic()
    if STOPPING.is_set():
        return False, 0.0, "(not run: the run was stopped)\n"
    try:
        p = subprocess.Popen([exe, "--case", name], cwd=ROOT, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT)
    except OSError as e:
        return False, time.monotonic() - t0, "cannot run %s: %s\n" % (exe, e)
    with RUNNING_LOCK:
        RUNNING.add(p)
    try:
        try:
            raw, _ = p.communicate(timeout=timeout_s)
            note = "" if p.returncode == 0 else "\n(exit status %d)\n" % p.returncode
        except subprocess.TimeoutExpired:
            p.kill()
            raw, _ = p.communicate()
            note = "\n(stopped after %.0f s: --timeout)\n" % timeout_s
    finally:
        with RUNNING_LOCK:
            RUNNING.discard(p)
    out = raw.decode("utf-8", "replace") + note
    passed = (p.returncode == 0) and (PASS_LINE in out)
    return passed, time.monotonic() - t0, out


def stop_all():
    STOPPING.set()
    with RUNNING_LOCK:
        for p in RUNNING:
            try:
                p.kill()
            except OSError:
                pass


def main():
    ap = argparse.ArgumentParser(description="Run the scenario tests in parallel.")
    ap.add_argument("--exe", default=default_exe())
    ap.add_argument("-j", "--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    ap.add_argument("--save-estimates", action="store_true")
    ap.add_argument("text", nargs="*")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(errors="replace")
    except AttributeError:
        pass

    exe = os.path.abspath(args.exe)
    cases = list_cases(exe)
    if cases is None:
        return 1
    if args.text:
        cases = [c for c in cases if any(t in c for t in args.text)]
    if not cases:
        print("no scenario case to run")
        return 1

    times_path = os.path.join(os.path.dirname(exe), TIMES_NAME)
    known = read_times(ESTIMATES)
    known.update(read_times(times_path))
    # unknown cases first (they may be long), then the longest first
    order = sorted(cases, key=lambda c: (c in known, -known.get(c, 0.0)))
    jobs = max(1, min(args.jobs, len(order)))
    print("%d scenario cases, %d at a time (%s)" % (len(order), jobs, os.path.relpath(exe, ROOT)))
    sys.stdout.flush()

    results = {}
    lock = threading.Lock()
    t0 = time.monotonic()

    def one(name):
        passed, sec, out = run_case(exe, name, args.timeout)
        with lock:
            results[name] = (passed, sec, out)
            print("  %s %-72s %6.1f s  [%d/%d]" % ("ok  " if passed else "FAIL", name, sec,
                                                    len(results), len(order)))
            sys.stdout.flush()

    pool = concurrent.futures.ThreadPoolExecutor(max_workers=jobs)
    futures = [pool.submit(one, c) for c in order]
    try:
        # wait in short steps so that Ctrl-C is seen at once (also on Windows)
        while concurrent.futures.wait(futures, timeout=0.5)[1]:
            pass
        for f in futures:
            f.result()
    except KeyboardInterrupt:
        stop_all()
        pool.shutdown(wait=True)
        print("\nstopped")
        return 1
    pool.shutdown(wait=True)
    wall = time.monotonic() - t0

    failed = [c for c in cases if not results[c][0]]
    for c in failed:
        print("\n==== FAIL %s ====\n%s" % (c, results[c][2].rstrip()))
    times = read_times(times_path)
    times.update({c: results[c][1] for c in cases})
    write_times(times_path, times)
    if args.save_estimates:
        write_times(ESTIMATES, {c: results[c][1] for c in cases})
    busy = sum(results[c][1] for c in cases)
    print("\n%d cases, %d failed; %.0f s wall clock, %.0f s of case run time on %d processes"
          % (len(cases), len(failed), wall, busy, jobs))
    if failed:
        print("failed: " + "; ".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
