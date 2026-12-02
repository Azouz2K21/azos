"""AZOS app starter: what the AZOS Start-menu entry runs (pythonw, no console window).

If an AZOS simulator is already running on this computer it asks it to bring up the launcher
window (never a second simulator). Otherwise it brings the simulator up to date (make sitl,
when make is found; the existing build otherwise), starts it hidden with its output in
logs/azos_sitl-<date>-<time>.log, and the simulator opens the launcher once it listens (on the
first free port from 8080).

    pythonw tools/app/azos_app.pyw [--ports 8080-8099] [--nvm DIR] [--logs DIR] [--exe FILE]
                                   [--no-build] [--sim-args "ARGS"] [--page launcher]

A running simulator is found by its instance file (sitl_instance.json next to the NVM folder:
its process ID and port), else by asking each port of the range for /api/app; a simulator too old
for the app host is recognised by its ground station page and the launcher is opened in a browser
window. Interface: docs/icd/ground-station-protocol.md, section "AZOS app". Python 3.9 or later,
standard library only.
"""
import argparse
import concurrent.futures
import datetime
import glob
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
IS_WIN = sys.platform == "win32"

APP_AUMID = "Azouz2K21.AZOS"          # params/sim_app.ini APP_AUMID; install.ps1 gives the shortcut the same
INSTANCE_FILE = "sitl_instance.json"  # params/sim_app.ini APP_INSTANCE_FILE
APP_URL = "/api/app"                  # params/sim_server.ini SRV_APP_URL
PORTS_DEFAULT = (8080, 8099)          # SRV_DEFAULT_PORT and SRV_PORT_SEARCH ports
PROBE_TIMEOUT_S = 0.6
START_TIMEOUT_S = 25.0                # the simulator answers within this after its start
BUILD_TIMEOUT_S = 600.0
LOGS_KEPT = 10
GS_TITLE = "<title>AZOS Ground Station</title>"
PROFILE_DIR = os.path.join("AZOS", "browser")  # params/sim_app.ini APP_PROFILE_DIR, under %LOCALAPPDATA%
EDGE_PATHS = (
    ("ProgramFiles(x86)", r"Microsoft\Edge\Application\msedge.exe"),
    ("ProgramFiles", r"Microsoft\Edge\Application\msedge.exe"),
    ("LOCALAPPDATA", r"Microsoft\Edge\Application\msedge.exe"),
    ("ProgramFiles", r"Google\Chrome\Application\chrome.exe"),
    ("ProgramFiles(x86)", r"Google\Chrome\Application\chrome.exe"),
    ("LOCALAPPDATA", r"Google\Chrome\Application\chrome.exe"),
)
CREATE_NO_WINDOW = 0x08000000
CREATE_NEW_PROCESS_GROUP = 0x00000200
CREATE_BREAKAWAY_FROM_JOB = 0x01000000
ASFW_ANY = -1
STILL_ACTIVE = 259
PROCESS_QUERY_LIMITED_INFORMATION = 0x1000


# ---- small helpers (unit tested: tests/tools/test_data_tools.py) ---------------------------------

def parse_ports(text):
    """'8080-8099' or '8143' -> (first, last)."""
    a, _, b = text.partition("-")
    first = int(a)
    last = int(b) if b else first
    if not (1 <= first <= last <= 65535):
        raise ValueError("ports: want FIRST-LAST within 1-65535")
    return first, last


def instance_path(nvm_dir):
    """The simulator's instance file: next to its NVM folder (sim/app_host.c)."""
    return os.path.join(os.path.dirname(os.path.abspath(nvm_dir.rstrip("/\\"))), INSTANCE_FILE)


def read_instance(path):
    """{'pid': int, 'port': int, ...} from the instance file, or None."""
    try:
        with open(path, "r", encoding="utf-8") as f:
            j = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(j, dict) or j.get("app") != "azos_sitl":
        return None
    if not isinstance(j.get("pid"), int) or not isinstance(j.get("port"), int):
        return None
    return j


def log_name(now=None):
    now = now or datetime.datetime.now()
    return now.strftime("azos_sitl-%Y%m%d-%H%M%S.log")


def prune_logs(logs_dir, keep=LOGS_KEPT):
    """Delete all but the newest `keep` simulator logs; returns the names deleted."""
    files = sorted(glob.glob(os.path.join(logs_dir, "azos_sitl-*.log")))
    gone = files[:-keep] if keep > 0 else files
    for f in gone:
        try:
            os.remove(f)
        except OSError:
            pass
    return [os.path.basename(f) for f in gone]


def sim_command(exe, nvm, page, extra):
    """The simulator's command line."""
    return [exe, "--app", "--ui", page, "--nvm", nvm] + list(extra)


def find_browser(env=None):
    env = os.environ if env is None else env
    own = env.get("AZOS_BROWSER")
    if own and os.path.isfile(own):
        return own
    for var, rel in EDGE_PATHS:
        base = env.get(var)
        exe = os.path.join(base, *rel.split("\\")) if base else ""
        if exe and os.path.isfile(exe):
            return exe
    return None


# ---- talking to a simulator ---------------------------------------------------------------------

def http(port, path, body=None, timeout=PROBE_TIMEOUT_S):
    """(status, text) of a request to the simulator on this computer, or (None, '')."""
    req = urllib.request.Request("http://127.0.0.1:%d%s" % (port, path), data=body.encode() if body is not None else None,
                                 method="POST" if body is not None else "GET")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read(65536).decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        return e.code, ""
    except (OSError, ValueError):
        return None, ""


def app_info(port, timeout=PROBE_TIMEOUT_S):
    """The simulator's instance object from /api/app, or None."""
    code, text = http(port, APP_URL, timeout=timeout)
    if code != 200:
        return None
    try:
        j = json.loads(text)
    except ValueError:
        return None
    return j if isinstance(j, dict) and j.get("app") == "azos_sitl" else None


def pid_alive(pid):
    if not IS_WIN:
        try:
            os.kill(pid, 0)
            return True
        except OSError:
            return False
    import ctypes
    k32 = ctypes.windll.kernel32
    h = k32.OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, False, pid)
    if not h:
        return False
    code = ctypes.c_ulong(0)
    ok = k32.GetExitCodeProcess(h, ctypes.byref(code))
    k32.CloseHandle(h)
    return bool(ok) and code.value == STILL_ACTIVE


def find_running(nvm, ports):
    """(port, has_app_host) of a running AZOS simulator, or None."""
    inst = read_instance(instance_path(nvm))
    if inst and pid_alive(inst["pid"]):
        info = app_info(inst["port"])
        if info and info.get("pid") == inst["pid"]:
            return inst["port"], True
    first, last = ports
    rng = list(range(first, last + 1))
    with concurrent.futures.ThreadPoolExecutor(max_workers=min(32, len(rng))) as ex:
        infos = list(ex.map(app_info, rng))
        for port, info in zip(rng, infos):
            if info:
                return port, True
        pages = list(ex.map(lambda p: http(p, "/"), rng))
    for port, (code, text) in zip(rng, pages):
        if code == 200 and GS_TITLE in text:
            return port, False  # a simulator without the app host
    return None


def allow_foreground():
    """Let the simulator (and the browser it starts) bring its window to the front: Windows gives
    the foreground to the program the user clicked, which is this one."""
    if IS_WIN:
        import ctypes
        ctypes.windll.user32.AllowSetForegroundWindow(ASFW_ANY)


def open_in_browser_window(url):
    """A browser app window on the AZOS browser profile (for a simulator without the app host)."""
    exe = find_browser()
    if not exe:
        import webbrowser
        webbrowser.open(url)
        return
    profile = os.environ.get("AZOS_BROWSER_PROFILE") or os.path.join(os.environ.get("LOCALAPPDATA", HERE), PROFILE_DIR)
    subprocess.Popen([exe, "--app=" + url, "--user-data-dir=" + profile, "--no-first-run", "--no-default-browser-check"],
                     close_fds=True)


def message(text, title="AZOS"):
    """A message box (there is no console to print to)."""
    if IS_WIN:
        import ctypes
        ctypes.windll.user32.MessageBoxW(None, text, title, 0x40)  # MB_ICONINFORMATION
    else:
        print(text, file=sys.stderr)


# ---- starting the simulator ----------------------------------------------------------------------

def build(logs_dir):
    """make sitl in the repository (quiet, logged); True when it worked or make is not there."""
    make = shutil.which("make") or shutil.which("mingw32-make")
    if not make:
        return True, "make not found: using the existing build"
    with open(os.path.join(logs_dir, "build.log"), "w", encoding="utf-8") as log:
        try:
            r = subprocess.run([make, "sitl"], cwd=REPO, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                               timeout=BUILD_TIMEOUT_S, creationflags=CREATE_NO_WINDOW if IS_WIN else 0)
        except (OSError, subprocess.TimeoutExpired) as e:
            return False, "make sitl failed (%s)" % e
    return r.returncode == 0, "make sitl exit %d (logs/build.log)" % r.returncode


def start(exe, nvm, page, extra, logs_dir):
    """Start the simulator hidden; returns (Popen, log path)."""
    os.makedirs(logs_dir, exist_ok=True)
    prune_logs(logs_dir, LOGS_KEPT - 1)
    log_path = os.path.join(logs_dir, log_name())
    log = open(log_path, "w", encoding="utf-8")
    cmd = sim_command(exe, nvm, page, extra)
    kw = dict(cwd=REPO, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, close_fds=True)
    if IS_WIN:
        base = CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP
        try:  # outlive this starter even when it runs in a job
            p = subprocess.Popen(cmd, creationflags=base | CREATE_BREAKAWAY_FROM_JOB, **kw)
        except OSError:
            p = subprocess.Popen(cmd, creationflags=base, **kw)
    else:
        p = subprocess.Popen(cmd, start_new_session=True, **kw)
    log.close()
    return p, log_path


def wait_ready(proc, nvm, timeout=START_TIMEOUT_S):
    """The simulator's port once its instance file names a live process that answers, or None."""
    end = time.monotonic() + timeout
    path = instance_path(nvm)
    while time.monotonic() < end:
        if proc.poll() is not None:
            return None
        inst = read_instance(path)
        if inst and inst.get("pid") == proc.pid and app_info(inst["port"]):
            return inst["port"]
        time.sleep(0.2)
    return None


def tail(path, n=12):
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            return "".join(f.readlines()[-n:])
    except OSError:
        return ""


def main(argv=None):
    ap = argparse.ArgumentParser(description="Start AZOS, or bring up its launcher when it runs.")
    ap.add_argument("--ports", default="%d-%d" % PORTS_DEFAULT, help="ports to look for a running simulator on")
    ap.add_argument("--nvm", default=os.path.join(REPO, "build", "nvm"), help="the simulator's NVM folder")
    ap.add_argument("--logs", default=os.path.join(REPO, "logs"), help="folder of the simulator's logs")
    ap.add_argument("--exe", default=os.path.join(REPO, "build", "azos_sitl.exe" if IS_WIN else "azos_sitl"))
    ap.add_argument("--no-build", action="store_true", help="do not run make sitl first")
    ap.add_argument("--sim-args", default="", help="more simulator options (tests)")
    ap.add_argument("--page", default="launcher", help="page to open (launcher, telemetry, ...)")
    a = ap.parse_args(argv)
    ports = parse_ports(a.ports)

    found = find_running(a.nvm, ports)
    if found:
        port, host = found
        allow_foreground()
        if host:
            code, _ = http(port, APP_URL, body="open %s" % a.page, timeout=5.0)
            if code == 200:
                return 0
        code, _ = http(port, "/launcher.html")
        open_in_browser_window("http://localhost:%d/%s" % (port, "launcher.html" if code == 200 else ""))
        return 0

    os.makedirs(a.logs, exist_ok=True)
    note = ""
    if not a.no_build:
        ok, note = build(a.logs)
    if not os.path.isfile(a.exe):
        message("AZOS is not built yet (%s).\n\nBuild it once in %s with:\n    make\n\n%s" % (a.exe, REPO, note))
        return 1
    allow_foreground()
    proc, log_path = start(a.exe, a.nvm, a.page, a.sim_args.split(), a.logs)
    if wait_ready(proc, a.nvm) is None:
        if proc.poll() is not None:
            message("The AZOS simulator stopped at its start (exit %s).\n\nLog %s:\n\n%s" % (proc.returncode, log_path, tail(log_path)))
            return 1
        message("The AZOS simulator is slow to start; see %s." % log_path)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
