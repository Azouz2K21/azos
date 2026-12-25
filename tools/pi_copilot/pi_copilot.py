#!/usr/bin/env python3
"""Pi Copilot: a Raspberry Pi flies a delivery in the AZOS helicopter simulator.

AZOS runs on the PC and shows the flight. This program runs on the Pi: it reads
the live flight data, decides what to do, and sends the commands back.
    start -> fly to the customer -> land -> drop the box -> fly home
If an engine fails in the air, the Pi picks the nearest safe pad and diverts.

Phone page: http://<the pi>:8080     Only the Python standard library is needed.
"""
import argparse
import json
import math
import os
import queue
import random
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cockpit
import pi_screen
from azos_link import Link

HERE = os.path.dirname(os.path.abspath(__file__))

# Pads: metres north and east of the take-off spot. Change these to make your own map!
PADS = {"Home": (0, 0), "Customer": (900, 1100), "Safe field": (900, -100)}
CRUISE_ALT = 100       # metres, after an engine failure
FINAL_DIRECT = 650      # straight-in landing leg, metres
FINAL_TURN = 1200       # the same when there is a turn before it
SLOW_SPEED = 25        # after an engine failure
DROP_TIME = 6          # seconds on the customer's pad

START = "start ground_run hdg=40"
STICK = 0.8                    # how strongly the joystick acts, 0 to 1
CENTRE = "in 0 0 0.5 0"        # stick centred, collective in its hold detent


HEIGHTS = {"low": 60, "mid": 100, "high": 150}         # metres
SPEEDS = {"slow": 20, "cruise": 30, "quick": 38}       # metres per second
WEATHER = {"calm": "Calm", "breezy": "Breezy", "gusty": "Gusty", "storm": "Storm", "fog": "Fog",
           "night": "Night", "cold": "Icy cold", "hot_high": "Hot and high"}
FAULTS = {"engine": ("eng 1 flameout", "engine 1"), "engine2": ("eng 2 flameout", "engine 2"),
          "hyd": ("hyd 1 fail", "a hydraulic pump"), "gen": ("elec gen 1 fail", "a generator"),
          "lane": ("lane B halt", "one of the three flight computers"), "gps": ("gnss B bias", "a GPS"),
          "leak": ("fuel main leak", "the fuel tank (it leaks)"), "tail": ("act tail slow", "the tail control (slow)")}
CLOCK = {"half": ("sim speed 0.5", "Half speed"), "normal": ("sim speed 1", "Normal speed"),
         "fast": ("sim speed 2", "Double speed"), "faster": ("sim speed 4", "4 times speed"),
         "pause": ("sim pause", "Paused"), "resume": ("sim resume", "Running again")}
MAP = (-500, 1500, -700, 1800)      # what the map shows: south, north, west, east (metres from Home)


def screen_loop():
    """Show gauges on the screen plugged into the Pi. Does nothing on a PC."""
    pi_screen.run(lambda: Web.pilot)


def angle(a):
    """Size of an angle in degrees, 0 to 180."""
    return abs(math.degrees((a + math.pi) % (2 * math.pi) - math.pi))


class Copilot:
    """The brain. think() is called with every status message (4 a second)."""

    def __init__(self, send):
        self.send = send
        self.log = []
        self.sig = {}                # signal name -> place in the frame
        self.v = []
        self.home = None
        self.deliveries = 0
        self.pads = dict(PADS)
        self.target = "Customer"     # where the box goes: Customer, or the spot tapped on the map
        self.height, self.speed = "mid", "cruise"
        self.repeat = False
        self.sound = True            # the buzzer
        self.crashed = False
        self.weather = "calm"
        self.clear("Ready. Press Start delivery.")

    def clear(self, note):
        self.job = "idle"            # idle, reset, load, engage, fly, drop, refill, landing, manual, done
        self.dest = None
        self.stick_used = False
        self.hands = 0.0             # when the controls in the AZOS window last moved
        self.dropped = 0
        self.modes = []
        self.has_box = True
        self.emergency = False
        self.since = 0.0
        self.pressed = 0.0
        self.warn = []
        self.cas = []
        self.let_go = None           # when the joystick was released
        self.level = ""
        self.say(note)

    def say(self, text):
        print("[pi]", text, flush=True)
        self.log = (self.log + [time.strftime("%H:%M:%S ") + text])[-8:]

    def get(self, name):
        i = self.sig.get(name)
        v = self.v[i] if i is not None and i < len(self.v) else None
        return v if isinstance(v, (int, float)) else 0.0

    def go(self, job):
        self.job, self.since = job, time.monotonic()

    def waited(self):
        return time.monotonic() - self.since

    # ---- buttons ----
    def flying(self):
        return self.job in ("load", "engage", "fly", "manual", "landing") and self.get("sim.wow") < 0.5

    def send_to(self, pad, why):
        """A person picked a pad: go there from the air, or take off again after a landing."""
        if self.job == "done" and self.home and self.emergency:
            self.say("An engine is out. Press Start delivery for a fresh start")
        elif self.job == "done" and self.home and self.distance(pad) < 60:
            self.say("Already at: " + pad)
        elif self.flying() or self.job == "done" and self.home:
            self.say(why)
            self.fly_to(pad)
        else:
            self.say("Not flying")

    def button(self, name, n=0.0, e=0.0):
        if name == "start":
            self.send("fault clear")
            self.send("env preset calm")
            self.send(START)
            self.home, self.weather, self.crashed = None, "calm", False
            self.clear("New flight: starting the helicopter")
            self.go("reset")
        elif name in FAULTS:
            if self.flying():
                self.say("You broke %s!" % FAULTS[name][1])
                self.send("fault " + FAULTS[name][0])
            else:
                self.say("Wait until it is in the air")
        elif name == "surprise":
            self.button(random.choice(list(FAULTS)))
        elif name == "fix":
            self.send("fault clear")
            self.send("btn fcc_reset")
            if self.emergency:                               # a stopped engine stays stopped until a new start
                self.say("Repaired, but the engine needs a new start: land, then press Start delivery")
            else:
                self.say("Everything repaired")
        elif name in WEATHER:
            self.weather = name
            self.say("Weather: " + WEATHER[name])
            self.send("env preset " + name)
        elif name in CLOCK:
            self.send(CLOCK[name][0])
            self.say(CLOCK[name][1])
        elif name in HEIGHTS or name in SPEEDS:
            if name in HEIGHTS:
                self.height = name
                self.say("Flying height: %d m" % HEIGHTS[name])
            else:
                self.speed = name
                self.say("Flying speed: %d mph" % (SPEEDS[name] * 2.237))
            if self.job in ("load", "engage", "fly") and self.flying() and not self.emergency:
                self.fly_to(self.dest)                       # plan the rest again with it
        elif name == "repeat":
            self.repeat = not self.repeat
            self.say("Keep delivering: " + ("on" if self.repeat else "off"))
        elif name == "sound":
            self.sound = not self.sound
            self.say("Buzzer " + ("on" if self.sound else "off"))
        elif name == "home":
            self.send_to("Home", "Going back home")
        elif name == "safe":
            self.send_to("Safe field", "Going to the safe field")
        elif name in ("customer", "goto"):
            if name == "goto":
                self.pads["Map spot"] = (round(n), round(e))
            self.target = "Map spot" if name == "goto" else "Customer"
            if self.job in ("idle", "reset", "drop", "refill"):
                self.say("The next box will go to: " + self.target)
            elif self.job in ("load", "engage") and self.has_box:
                self.say("Going to: " + self.target)
                self.fly_to(self.target)
            else:
                self.send_to(self.target, "Going to: " + self.target)
        elif name == "hover":
            if self.flying():
                self.say("Stopping here. Pick a place to go on.")
                self.go("manual")
                self.stick_used, self.let_go = True, None
            else:
                self.say("Not flying")
        elif name == "land":
            if self.flying():
                self.say("Landing right here")
                self.go("landing")
                self.pressed = 0.0
            else:
                self.say("Not flying")

    # ---- the joystick on the Arduino panel ----
    def stick(self, x, y):
        """Called with every frame. Moving the stick takes over; letting go stops and hovers."""
        moved = x != 0 or y != 0
        if moved and self.job in ("load", "engage", "fly", "landing") and self.get("sim.agl") > 15:
            self.say("Joystick moved: you are flying. Press the stick in to give it back.")
            self.go("manual")
            self.let_go = None
        if self.job != "manual":
            return
        if moved:
            self.let_go = None
            self.stick_used = True
            self.send("in %.3f %.3f 0.5 0" % (y * STICK, x * STICK))
        elif self.stick_used:
            self.send(CENTRE)
            now = time.monotonic()
            if self.let_go is None:
                self.let_go = now
            elif now - self.let_go > 1 and "HOVER" not in self.modes:
                self.let_go = now + 2                       # ask again only if it did not take
                self.send("btn hover")

    # ---- decisions ----
    def where(self, pad):
        return self.home[0] + self.pads[pad][0], self.home[1] + self.pads[pad][1]

    def distance(self, pad):
        n, e = self.where(pad)
        return math.hypot(n - self.get("sim.pos_n"), e - self.get("sim.pos_e"))

    def plan(self, pad):
        """Best way in to a pad: (metres to fly, plus a price for turning; the points).

        AZOS refuses to land from a crooked approach and goes around, so every
        approach must be straight. Try 24 landing directions and keep the shortest
        one that needs no sharp turn just before the pad, flying past and curving
        back in when the pad is too close.
        """
        n, e = self.where(pad)
        pn, pe = self.get("sim.pos_n"), self.get("sim.pos_e")
        flying = self.get("sim.gs") > 5
        nose = math.atan2(self.get("sim.ve"), self.get("sim.vn"))
        direct = math.atan2(e - pe, n - pn)
        best = None
        for k in range(25):
            way = direct if k == 24 else math.radians(15 * k)       # direction of landing
            final = FINAL_DIRECT if k == 24 else FINAL_TURN
            an, ae = n - final * math.cos(way), e - final * math.sin(way)
            c, d = math.cos(way), math.sin(way)
            ways_in = [[(an, ae)]]
            if k < 24:                      # or swing out to one side first, then curve in
                for side in (-1, 1):
                    def spot(back, out):
                        return an - back * c - side * out * d, ae - back * d + side * out * c
                    ways_in += [[spot(350, 500), (an, ae)],
                                [spot(-300, 1000), spot(350, 500), (an, ae)]]
            for points in ways_in:
                cost, at, head, ok = final, (pn, pe), nose if flying else None, True
                for q in points + [(n, e)]:
                    leg = math.hypot(q[0] - at[0], q[1] - at[1])
                    way_q = math.atan2(q[1] - at[1], q[0] - at[0])
                    turn = angle(way_q - head) if head is not None else 0
                    # any turn is fine at the start, none may be sharp, the last is gentle
                    ok = ok and leg > 150 and (at == (pn, pe) or turn < (65 if q == (n, e) else 110))
                    if at == (pn, pe) and turn > 30 and leg < 500:
                        ok = False                          # no room to finish the first turn
                    cost += (leg if q != (n, e) else 0) + 5 * turn
                    at, head = q, way_q
                if ok and (best is None or cost < best[0]):
                    if final == FINAL_TURN:                          # lined up before descending
                        points = points + [(n - FINAL_DIRECT * c, e - FINAL_DIRECT * d)]
                    best = (cost, points)
        return best

    def fly_to(self, pad):
        """Send AZOS the route: the points of the plan, then the landing pad."""
        n, e = self.where(pad)
        plan = self.plan(pad)
        if not plan:
            return self.say("No safe way in to %s from here. Fly on a little and try again." % pad)
        self.dest = pad
        speed = SLOW_SPEED if self.emergency else SPEEDS[self.speed]
        height = CRUISE_ALT if self.emergency else HEIGHTS[self.height]
        route = ["%.0f,%.0f,%d,%d" % (an, ae, height, speed) for an, ae in plan[1]]
        self.send("route load " + " ".join(route + ["%.0f,%.0f,gnd,20,land" % (n, e)]))
        self.go("load")

    def engine_failed(self, status):
        return any(c["text"].startswith("ENG") and "FAIL" in c["text"]
                   for c in status.get("cas", []))

    def think(self, s):
        m = s["mission"]
        cas = [c for c in s.get("cas", []) if c["level"] in ("WARNING", "CAUTION")]
        self.warn = [c["text"] for c in cas][:4]
        self.cas = [(c["level"], c["text"]) for c in cas]
        self.modes = s["modes"]["ap"]
        self.level = cas[0]["level"] if cas else ""
        on_ground = self.get("sim.wow") > 0.5

        if s.get("crashed") and self.job not in ("idle", "reset"):
            self.say("CRASHED: " + (s.get("crash_reason") or "unknown reason"))
            self.crashed = True
            self.go("idle")
            return

        if self.job in ("load", "engage", "fly", "landing") and not on_ground and not self.emergency:
            if self.engine_failed(s):
                self.emergency = True
                pad = min(PADS, key=lambda p: (self.plan(p) or (1e9,))[0])
                self.say("ENGINE FAILURE! Best pad: %s, %.0f m away. Diverting."
                         % (pad, self.distance(pad)))
                self.fly_to(pad)
                return

        if self.job == "reset":
            if s["phase"] == "GROUND_RUN" and self.get("sim.nr") > 98 and self.waited() > 4:
                self.home = (self.get("sim.pos_n"), self.get("sim.pos_e"))
                self.say("Rotor at full speed. Taking the box to: " + self.target)
                self.fly_to(self.target)

        elif self.job == "load":
            if self.waited() > 1.5 and m["route"] == "OK" and m["fms"]["plan"] == "READY":
                self.go("engage")
                self.pressed = 0.0
            elif self.waited() > 20:
                self.say("Route refused: " + m.get("reason", ""))
                self.send("btn hover")
                self.go("idle")

        elif self.job == "engage":
            if m["engaged"]:
                self.say("AZOS accepted the route to " + self.dest)
                self.go("fly")
            elif time.monotonic() - self.pressed > 3:       # a button, so do not hammer it
                self.pressed = time.monotonic()
                self.send("btn fms")

        elif self.job == "fly":
            if on_ground and m["phase"] == "LANDED" and self.waited() > 5:
                self.landed()
            elif not m["engaged"] and self.get("sim.agl") > 3 and self.waited() > 3:
                if self.modes or time.monotonic() - self.hands < 5 or self.dropped >= 3:
                    # someone moved the controls in the AZOS window: the human always wins
                    self.say("You took the controls. Press Fly home to give them back.")
                    self.go("manual")
                else:                                       # nobody did: pick the route up again
                    self.dropped += 1
                    self.say("AZOS dropped the route. Planning it again.")
                    self.fly_to(self.dest)

        elif self.job == "drop" and self.waited() > DROP_TIME:
            self.has_box = False
            self.deliveries += 1
            self.say("Box delivered! Flying home.")
            self.fly_to("Home")

        elif self.job == "refill" and self.waited() > DROP_TIME:
            self.has_box = True
            self.say("New box on board. Going to: " + self.target)
            self.fly_to(self.target)

        elif self.job == "landing":
            if on_ground and self.waited() > 3:
                self.dest = None
                self.say("Landed")
                self.go("done")
            elif time.monotonic() - self.pressed > 3 and not any("LAND" in a for a in self.modes):
                self.pressed = time.monotonic()
                self.send("btn auto_land")

    def landed(self):
        if self.emergency:
            self.say("Landed safely on one engine at: " + self.dest)
            self.go("done")
        elif self.dest == self.target and self.has_box:
            self.say("Landed at: %s. Dropping the box..." % self.dest)
            self.go("drop")
        elif self.dest != "Home":
            self.say("Landed at: " + self.dest)
            self.go("done")
        elif self.repeat and not self.has_box:
            self.say("Home again. Loading the next box...")
            self.go("refill")
        else:
            self.say("Home again. Mission complete!")
            self.go("done")

    def view(self):
        out = {"job": self.job, "dest": self.dest, "box": self.has_box, "log": self.log,
               "done": self.deliveries, "warn": self.warn, "level": self.level,
               "emergency": self.emergency, "alt": round(self.get("sim.agl")),
               "mph": round(self.get("sim.gs") * 2.237), "pads": self.pads, "pos": None, "togo": None,
               "height": self.height, "speed": self.speed, "repeat": self.repeat, "sound": self.sound, "crashed": self.crashed, "weather": self.weather,
               "map": MAP, "target": self.target}
        if self.home:
            out["pos"] = [round(self.get("sim.pos_n") - self.home[0]),
                          round(self.get("sim.pos_e") - self.home[1])]
            out["hdg"] = round(self.get("sim.psi"))
            if self.dest and self.job in ("load", "engage", "fly"):
                out["togo"] = round(self.distance(self.dest))
        return out

    def gauges(self):
        """Numbers for the round gauges on the Pi's screen."""
        g = self.get
        return {"mph": g("sim.gs") * 2.237, "alt": g("sim.agl"), "climb": -g("sim.vd"), "roll": g("sim.phi"),
                "pitch": g("sim.theta"), "hdg": g("sim.psi"), "rotor": g("sim.nr"),
                "tq1": g("sim.eng1_tq"), "tq2": g("sim.eng2_tq"), "temp1": g("sim.eng1_tot"),
                "temp2": g("sim.eng2_tot"), "fuel": g("sim.fuel_total"), "batt": g("fcs.elec_batt_soc"),
                "hyd1": g("sim.hyd1"), "hyd2": g("sim.hyd2"),
                "wind": math.hypot(g("sim.wind_n"), g("sim.wind_e")) * 2.237}


# ---- optional lights on the Pi's pins: green = flying, yellow = box, red = trouble ----
class Lights:
    PINS = {"green": 17, "yellow": 27, "red": 22}

    def __init__(self):
        self.leds, self.act = {}, None
        try:
            from gpiozero import LED
            self.leds = {k: LED(p) for k, p in self.PINS.items()}
            for led in self.leds.values():       # quick lamp test
                led.on()
                time.sleep(0.3)
                led.off()
            print("[pi] Pin lights ready", flush=True)
        except Exception as e:
            print("[pi] No pin lights here (%s)" % e, flush=True)

    def run(self, pilot):
        while True:
            time.sleep(0.1)
            if not self.leds:
                return
            blink = int(time.monotonic() * 5) % 2 == 0
            want = {"green": pilot.job in ("load", "engage", "fly"),
                    "yellow": pilot.has_box and (pilot.job != "drop" or blink),
                    "red": pilot.level == "WARNING" and blink or pilot.level == "CAUTION"
                    or pilot.emergency and blink}
            for k, led in self.leds.items():
                (led.on if want[k] else led.off)()


# ---- the phone page ----
BUTTONS = {"start", "home", "safe", "customer", "goto", "hover", "land", "repeat", "sound", "surprise", "fix",
           *FAULTS, *WEATHER, *CLOCK, *HEIGHTS, *SPEEDS}
NOTHING = json.dumps({"offline": True}).encode()


class Web(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = 60
    pilot = None
    presses = queue.Queue(maxsize=20)

    def log_message(self, *a):
        pass

    def reply(self, code, body=b"", kind="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            with open(os.path.join(HERE, "panel.html"), "rb") as f:
                self.reply(200, f.read(), "text/html; charset=utf-8")
        elif self.path == "/state":
            p = Web.pilot
            self.reply(200, json.dumps(p.view()).encode() if p else NOTHING)
        else:
            self.reply(404)

    def do_POST(self):
        name, _, spot = (self.path[7:] if self.path.startswith("/press/") else "").partition("/")
        # the custom header stops other web pages from pressing buttons
        if name not in BUTTONS or self.headers.get("X-Panel") != "1":
            self.close_connection = True
            return self.reply(400)
        press = (name,)
        if name == "goto":                                   # /press/goto/north,east
            try:
                n, e = (float(v) for v in spot.split(","))
            except ValueError:
                return self.reply(400)
            if not (MAP[0] <= n <= MAP[1] and MAP[2] <= e <= MAP[3]):
                return self.reply(400)
            press = (name, n, e)
        try:
            Web.presses.put_nowait(press)
        except queue.Full:
            pass
        self.reply(204)


class WebServer(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        """Phones drop connections all the time (screen lock, Wi-Fi): not worth a message."""
        if not isinstance(sys.exc_info()[1], OSError):
            super().handle_error(request, client_address)


def fly(args, lights, panel):
    link = Link(args.host, args.port)
    pilot = Copilot(link.send)
    Web.pilot = pilot
    presses, alarm = panel.presses, cockpit.Alarm()
    threading.Thread(target=lights.run, args=(pilot,), daemon=True).start()
    pilot.say("Connected to AZOS")
    if args.auto:
        pilot.button("start")
    while True:
        msg = link.recv(("schema", "frame", "status"))
        if msg["type"] == "schema":
            pilot.sig = {s["name"]: i for i, s in enumerate(msg["signals"])}
        elif msg["type"] == "frame":
            pilot.v = msg["v"]
            if max(abs(pilot.get("fcs.pilot_" + a)) for a in ("lon", "lat", "ped")) > 0.1:
                pilot.hands = time.monotonic()
            pilot.stick(panel.x, panel.y)
            if pilot.job in ("reset", "load", "engage", "drop", "refill", "landing"):
                link.send(CENTRE)
        else:
            pilot.think(msg)
            panel.show(*cockpit.lcd(pilot, time.monotonic()))
            panel.sound = alarm.next(pilot) or panel.sound
            if panel.presses != presses:
                presses = panel.presses
                pilot.button("home")
        while not Web.presses.empty():
            pilot.button(*Web.presses.get())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8100)
    ap.add_argument("--web", type=int, default=8080, help="port of the phone page")
    ap.add_argument("--auto", action="store_true", help="start a delivery at once")
    args = ap.parse_args()
    web = WebServer(("", args.web), Web)
    threading.Thread(target=web.serve_forever, daemon=True).start()
    print("[pi] Phone page on port", args.web, flush=True)
    threading.Thread(target=screen_loop, daemon=True).start()
    lights = Lights()
    panel = cockpit.Panel()
    while True:
        try:
            fly(args, lights, panel)
        except (OSError, ConnectionError) as e:
            Web.pilot = None
            print("[pi] No AZOS (%s). Trying again..." % e, flush=True)
            time.sleep(2)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[pi] Stopped")
