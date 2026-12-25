"""Fly with a pretend joystick against a real AZOS copy: push, let go, press to go home."""
import argparse, os, subprocess, sys, threading, time
import pi_copilot as P
from azos_link import Link
HERE = os.path.dirname(os.path.abspath(__file__))
AZOS = os.environ.get("AZOS") or os.path.dirname(os.path.dirname(HERE))
os.makedirs(os.path.join(HERE, "state"), exist_ok=True)
class Fake:
    x = y = 0.0; presses = 0; lines = ["", ""]; sound = ""
    def show(self, a, b): self.lines = [a[:16], b[:16]]
class NoLights:
    def run(self, p): pass
sim = subprocess.Popen([os.path.join(AZOS, "build", "azos_sitl" + (".exe" if os.name == "nt" else "")), "--port", "8130", "--no-pad", "--no-camera", "--no-vision",
    "--root", os.path.join(AZOS, "groundstation"), "--nvm", os.path.join(HERE, "state", "test_joy")], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
try:
    time.sleep(2); pan = Fake()
    threading.Thread(target=P.fly, args=(argparse.Namespace(host="127.0.0.1", port=8130, auto=True), NoLights(), pan), daemon=True).start()
    fast = Link(port=8130); fast.send("sim speed 3")
    threading.Thread(target=lambda: [fast.recv(("none",))], daemon=True).start()
    time.sleep(1); p = P.Web.pilot; seen = set()
    def until(f, limit):
        t = time.time()
        while time.time() - t < limit:
            seen.add(tuple(pan.lines))
            if f(): return True
            time.sleep(0.1)
        return False
    g = lambda n: round(p.get(n), 1)
    def report(what): print("%-22s job=%s height=%s speed=%s heading=%s modes=%s lcd=%s" % (what, p.job, g("sim.agl"), g("sim.gs"), g("sim.psi"), p.modes, pan.lines), flush=True)
    until(lambda: p.get("sim.agl") > 70, 40); report("before the stick")
    pan.x = 0.6; until(lambda: False, 3); report("stick right 9 s"); took = p.job == "manual"
    pan.x = 0; pan.y = -0.7; until(lambda: False, 2); report("stick back 6 s"); pan.y = 0
    h = p.get("sim.agl"); stopped = until(lambda: p.get("sim.gs") < 1.5, 20); until(lambda: False, 3); report("let go")
    held = abs(p.get("sim.agl") - h) < 30 and p.get("sim.gs") < 3
    pan.y = 0.5; until(lambda: False, 3); report("forward from hover"); moved = p.get("sim.gs") > 3; pan.y = 0
    until(lambda: False, 2); pan.presses += 1; home = until(lambda: p.job == "done", 110); report("pressed: go home")
    print("PASS" if took and stopped and held and moved and home else "FAIL", took, stopped, held, moved, home)
    print("LCD showed:", sorted(seen))
finally:
    sim.kill()
