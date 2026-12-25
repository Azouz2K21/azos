"""Fly the Pi's program against real AZOS copies on this PC. Usage: python test_flights.py"""
import json, os, subprocess, sys, threading, time, urllib.request
from azos_link import Link
HERE = os.path.dirname(os.path.abspath(__file__))
AZOS = os.environ.get("AZOS") or os.path.dirname(os.path.dirname(HERE))
os.makedirs(os.path.join(HERE, "state"), exist_ok=True)
CASES = {  # name: (what to press, when, text that must appear)
    "delivery": ([], "Mission complete"),
    "engine_early": ([("engine", lambda s: s["job"] == "fly" and s["alt"] > 40)], "Landed safely"),
    "engine_mid": ([("engine", lambda s: s["job"] == "fly" and s["togo"] and s["togo"] < 800)], "Landed safely"),
    "engine_home": ([("engine", lambda s: not s["box"] and s["alt"] > 60)], "Landed safely"),
    "gusty_home": ([("gusty", lambda s: s["job"] == "fly" and s["alt"] > 50),
                    ("home", lambda s: s["togo"] and s["togo"] < 900 and s["dest"] == "Customer")], "Mission complete"),
    # new buttons: tapped spots, weather, landing here and going on, repeat, other failures
    "tap_ne": ([("goto/1400,1700", lambda s: s["job"] == "reset")], "Mission complete"),
    "tap_sw": ([("goto/-400,-600", lambda s: s["job"] == "reset"), ("quick", lambda s: s["alt"] > 50)], "Mission complete"),
    "tap_near_air": ([("goto/300,250", lambda s: s["job"] == "fly" and s["alt"] > 80)], "Mission complete"),
    "low_slow": ([("low", lambda s: s["job"] == "reset"), ("slow", lambda s: s["job"] == "reset")], "Mission complete"),
    "high_quick": ([("high", lambda s: s["job"] == "reset"), ("quick", lambda s: s["job"] == "reset")], "Mission complete"),
    "storm": ([("storm", lambda s: s["job"] == "fly" and s["alt"] > 50)], "Mission complete"),
    "land_go": ([("hover", lambda s: s["job"] == "fly" and s["alt"] > 80), ("land", lambda s: s["job"] == "manual" and s["mph"] < 4),
                 ("customer", lambda s: s["job"] == "done")], "Mission complete"),
    "repeat": ([("goto/500,700", lambda s: s["job"] == "reset"), ("repeat", lambda s: s["job"] == "fly"),
                ("repeat", lambda s: s["done"] == 1 and s["box"])], "Mission complete"),
    "eng2_fix": ([("engine2", lambda s: s["job"] == "fly" and s["alt"] > 60), ("fix", lambda s: s["job"] == "done"),
                  ("start", lambda s: s["job"] == "done")], "Mission complete"),
}
for k in ("hyd", "gen", "lane", "gps", "leak", "tail"):
    CASES["break_" + k] = ([(k, lambda s: s["job"] == "fly" and s["alt"] > 50)], "Mission complete")

def run(i, name, presses, want, results):
    port, web = 8200 + i, 8300 + i
    nvm = os.path.join(HERE, "state", "test_" + name)
    sim = subprocess.Popen([os.path.join(AZOS, "build", "azos_sitl" + (".exe" if os.name == "nt" else "")), "--port", str(port), "--no-pad", "--no-camera",
        "--no-vision", "--root", os.path.join(AZOS, "groundstation"), "--nvm", nvm], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    time.sleep(2)
    pi = subprocess.Popen([sys.executable, "pi_copilot.py", "--port", str(port), "--web", str(web)],
        cwd=HERE, stdout=open(nvm + ".log", "w"), stderr=subprocess.STDOUT)
    def call(path, data=None):
        r = urllib.request.Request("http://127.0.0.1:%d%s" % (web, path), data, {"X-Panel": "1"})
        return urllib.request.urlopen(r, timeout=5).read()
    log, ok, todo = [], False, list(presses)
    try:
        time.sleep(3)
        fast = Link(port=port); fast.send("sim speed 4")
        threading.Thread(target=lambda: drain(fast), daemon=True).start()
        call("/press/start", b"")
        end = time.time() + (500 if name == "repeat" else 200)
        while time.time() < end:
            time.sleep(0.3)
            s = json.loads(call("/state"))
            for l in s.get("log", []):
                if l not in log: log.append(l)
            if todo and todo[0][1](s): call("/press/" + todo.pop(0)[0], b"")
            text = "\n".join(log)
            if "CRASHED" in text or want in text: ok = want in text; break
    except Exception as e:
        log.append("TEST ERROR %r" % e)
    finally:
        pi.kill(); sim.kill()
    results[name] = (ok, log)

def drain(link):
    try:
        while True: link.recv(("none",))
    except Exception: pass

if __name__ == "__main__":
    res, ts = {}, []
    for i, (n, (p, w)) in enumerate(CASES.items()):
        if len(sys.argv) > 1 and n not in sys.argv[1:]: continue
        ts.append(threading.Thread(target=run, args=(i, n, p, w, res))); ts[-1].start()
    for t in ts: t.join()
    for n, (ok, log) in res.items():
        print("PASS" if ok else "FAIL", n); print("   " + "\n   ".join(log))
    sys.exit(not all(ok for ok, _ in res.values()))
