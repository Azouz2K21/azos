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

A core for the longest case. With more processes than processor cores, two cases share the two
hardware threads of a core and each runs at little more than half its speed. That is the best
use of the processor for the suite as a whole, but one case much longer than the others then
runs on alone long after they have finished (the 250 km flight: 573 s of a 586 s run of which the
other 180 cases took 345 s). So when the longest case is expected to outlast the others (its
time is more than their total divided among the other processes), it is given a core to itself:
its process may run only on the hardware threads of one core, and the other cases only on the
other cores, until it ends. Nothing else changes: the same cases, the same binary, one process
each. `--no-reserve` switches it off; it is off by itself when the processor's cores are not
known, when the processes are no more than the cores, or when no case stands out.

Usage:
    python tools/run_scenarios.py [--exe PATH] [-j N] [--timeout S] [--save-estimates]
                                  [--no-reserve] [TEXT ...]

    --exe PATH        scenario binary (default build/scenario_tests, .exe on Windows)
    -j N              processes at a time (default: number of CPUs - 1)
    --timeout S       stop a case that runs longer than S seconds and fail it (default 1800)
    --save-estimates  write this run's times to tests/scenarios/case_times.txt
    --no-reserve      never bind the longest case to a core of its own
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


def parse_cpu_list(text):
    """The CPU numbers of a Linux list such as '0-1' or '0,8' or '0-3,8-11'."""
    cpus = []
    for part in text.strip().split(","):
        lo, sep, hi = part.partition("-")
        cpus.extend(range(int(lo), int(hi if sep else lo) + 1))
    return cpus


def cores_linux():
    allowed = sorted(os.sched_getaffinity(0))
    cores = {}
    for c in allowed:
        with open("/sys/devices/system/cpu/cpu%d/topology/thread_siblings_list" % c) as f:
            cores.setdefault(min(parse_cpu_list(f.read())), []).append(c)
    return [cores[k] for k in sorted(cores)]


def cores_windows():
    import ctypes
    from ctypes import wintypes

    class Info(ctypes.Structure):  # SYSTEM_LOGICAL_PROCESSOR_INFORMATION
        _fields_ = [("mask", ctypes.c_size_t), ("relationship", ctypes.c_int),
                    ("detail", ctypes.c_ulonglong * 2)]

    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.GetCurrentProcess.restype = wintypes.HANDLE
    k32.GetProcessAffinityMask.argtypes = [wintypes.HANDLE, ctypes.POINTER(ctypes.c_size_t),
                                           ctypes.POINTER(ctypes.c_size_t)]
    k32.GetLogicalProcessorInformation.argtypes = [ctypes.c_void_p, ctypes.POINTER(wintypes.DWORD)]
    mine, system = ctypes.c_size_t(), ctypes.c_size_t()
    if not k32.GetProcessAffinityMask(k32.GetCurrentProcess(), ctypes.byref(mine), ctypes.byref(system)):
        return None
    size = wintypes.DWORD(0)
    k32.GetLogicalProcessorInformation(None, ctypes.byref(size))
    n = size.value // ctypes.sizeof(Info)
    if n == 0:
        return None
    buf = (Info * n)()
    if not k32.GetLogicalProcessorInformation(buf, ctypes.byref(size)):
        return None
    cores = []
    for info in buf:
        if info.relationship == 0:  # RelationProcessorCore: the mask of one core's logical CPUs
            cpus = [c for c in range(ctypes.sizeof(ctypes.c_size_t) * 8)
                    if (info.mask >> c) & 1 and (mine.value >> c) & 1]
            if cpus:
                cores.append(cpus)
    return sorted(cores)


def cpu_cores():
    """The logical CPUs this process may run on, grouped by processor core ([[0, 1], [2, 3], ...]);
    None when the host does not say."""
    try:
        return cores_windows() if os.name == "nt" else cores_linux()
    except (OSError, ValueError, AttributeError, ImportError):
        return None


def bind(p, cpus):
    """Let a case's process run only on these logical CPUs; False when the host refuses."""
    try:
        if os.name == "nt":
            import ctypes
            from ctypes import wintypes
            k32 = ctypes.WinDLL("kernel32", use_last_error=True)
            k32.SetProcessAffinityMask.argtypes = [wintypes.HANDLE, ctypes.c_size_t]
            return bool(k32.SetProcessAffinityMask(int(p._handle), sum(1 << c for c in cpus)))
        os.sched_setaffinity(p.pid, cpus)
        return True
    except (OSError, ValueError, AttributeError, ImportError):
        return False


def pick_reserved(order, known, jobs, cores):
    """The case that gets a core to itself and the split of the CPUs, (name, its CPUs, the others'
    CPUs), or None: the longest case, when it is expected to outlast the others sharing the other
    processes (see the top of this file)."""
    if not cores or len(cores) < 2 or jobs <= len(cores) or len(order) < 2:
        return None
    longest = max(order, key=lambda c: known.get(c, 0.0))
    alone = known.get(longest, 0.0)
    others = sum(known.get(c, 0.0) for c in order) - alone
    if alone <= others / (jobs - 1):
        return None
    return longest, cores[-1], [c for core in cores[:-1] for c in core]


RUNNING = {}             # process: case name, of the cases running now (stopped with the driver)
RUNNING_LOCK = threading.Lock()
STOPPING = threading.Event()
RESERVED = {}            # while the longest case has a core: "name", "own" and "rest" (CPU lists)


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
        RUNNING[p] = name
        if RESERVED:
            bind(p, RESERVED["own"] if name == RESERVED["name"] else RESERVED["rest"])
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
            del RUNNING[p]
            if RESERVED and name == RESERVED["name"]:
                # the core is free again: the cases still running may use every CPU
                every = RESERVED["own"] + RESERVED["rest"]
                RESERVED.clear()
                for other in RUNNING:
                    bind(other, every)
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
    ap.add_argument("--no-reserve", action="store_true")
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
    reserved = None if args.no_reserve else pick_reserved(order, known, jobs, cpu_cores())
    if reserved is not None:
        name, own, rest = reserved
        RESERVED.update(name=name, own=own, rest=rest)
        order.remove(name)
        order.insert(0, name)  # it starts first, whatever cases are not in the estimates
        print("  a core to itself (CPU %s; the other cases on the other %d CPUs until it ends): %s"
              % (", ".join(str(c) for c in own), len(rest), name))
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
