#!/usr/bin/env python3
"""Mock of the azos_sitl ground-station interface, for testing groundstation/ without the simulator.

Serves the groundstation/ directory over HTTP and a hand-written WebSocket endpoint at /ws that
speaks docs/icd/ground-station-protocol.md:

  * `schema` on connect and after `sim reset`,
  * `frame` at 30 Hz (a helicopter circling and climbing in the cruise condition; a simple
    kinematic model flown by the `in` commands in the ground and hover conditions),
  * `status` at 4 Hz, an occasional `event`, and `maint_reply` for `maint ...` commands.

Every command received is printed. Pilot `in` commands arrive at 50 Hz, so they are summarised
once per second unless --print-in is given. Malformed commands are printed with "BAD" and answered
with a WARN event, which makes it easy to check the strings the page sends.

This is test equipment, not a model of the aircraft. Standard library only (Python 3.9+):

    python tools/mock_gs_server.py [--port 8080] [--host 127.0.0.1] [--crash-after SECONDS]
"""

import argparse
import base64
import functools
import hashlib
import json
import math
import os
import random
import struct
import sys
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
FRAME_HZ = 30.0
STATUS_HZ = 4.0

PHASES = ["POWER_UP", "PBIT", "GROUND_OFF", "MAINTENANCE", "ENGINE_START", "GROUND_IDLE",
          "GROUND_RUN", "TAKEOFF", "HOVER", "FORWARD_FLIGHT", "LANDING", "AUTOROTATION",
          "SHUTDOWN", "PBIT_FAIL"]
LAWS = ["NORMAL", "DEGRADED", "DIRECT"]
ENG_STATES = ["OFF", "CRANK", "LIGHTOFF", "ACCEL", "IDLE", "FLY", "OEI", "RELIGHT", "SHUTDOWN", "MOTOR",
              "ABORT", "FAILED"]
HEALTH = ["OK", "DEGRADED", "FAILED"]

SENSORS = {"imu", "ahrs", "air", "radalt", "gnss", "incept", "lvdt", "nr"}
SENSOR_MODES = {"none", "freeze", "bias", "noise", "hardover", "invalid", "drift"}
ACTS = ["fwd", "left", "right", "tail"]
AP_BUTTONS = {"ap_alt": "ALT", "ap_hdg": "HDG", "ap_spd": "SPD", "ap_nav": "NAV",
              "hover": "HOVER", "auto_to": "AUTO T/O", "auto_land": "AUTO LAND"}

GRAVITY = 9.81


class BadCommand(Exception):
    pass


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def lag(x, target, dt, tau):
    return x + (target - x) * min(1.0, dt / tau) if tau > 0 else target


def wrap360(a):
    return a % 360.0


def wrap180(a):
    a = a % 360.0
    return a - 360.0 if a > 180.0 else a


def build_schema():
    sig = []

    def add(group, names, unit="", enum=None):
        for n in names.split():
            d = {"name": n, "unit": unit, "group": group}
            if enum:
                d["enum"] = enum
            sig.append(d)

    g = "Aircraft (truth)"
    add(g, "sim.pos_n sim.pos_e sim.alt", "m")
    add(g, "sim.vn sim.ve sim.vd sim.u sim.v sim.w sim.tas sim.gs", "m/s")
    add(g, "sim.phi sim.theta sim.psi", "deg")
    add(g, "sim.p sim.q sim.r", "deg/s")
    add(g, "sim.nz", "g")
    add(g, "sim.wow")
    add(g, "sim.wind_n sim.wind_e", "m/s")
    g = "Rotor and engines (truth)"
    add(g, "sim.nr", "%")
    add(g, "sim.thrust_kn", "kN")
    add(g, "sim.power_kw", "kW")
    add(g, "sim.tr_thrust_kn", "kN")
    for e in (1, 2):
        add(g, "sim.eng%d_n1" % e, "%")
        add(g, "sim.eng%d_tot" % e, "degC")
        add(g, "sim.eng%d_tq" % e, "%")
        add(g, "sim.eng%d_running" % e)
        add(g, "sim.eng%d_starter" % e)
    g = "Actuators (truth)"
    add(g, "sim.act_fwd sim.act_left sim.act_right sim.act_tail")
    add(g, "sim.coll_deg sim.lon_deg sim.lat_deg sim.tr_deg", "deg")
    add(g, "sim.hyd1 sim.hyd2", "bar")
    g = "FCS"
    add(g, "fcs.phase", enum=PHASES)
    add(g, "fcs.law", enum=LAWS)
    add(g, "fcs.phi fcs.theta fcs.psi", "deg")
    add(g, "fcs.p fcs.q fcs.r", "deg/s")
    add(g, "fcs.ias fcs.gs", "m/s")
    add(g, "fcs.alt fcs.agl", "m")
    add(g, "fcs.hdot fcs.vx fcs.vy", "m/s")
    add(g, "fcs.nr", "%")
    add(g, "fcs.pilot_lon fcs.pilot_lat fcs.pilot_coll fcs.pilot_ped")
    add(g, "fcs.cmd_theta fcs.cmd_phi fcs.cmd_psi", "deg")
    add(g, "fcs.cmd_hdot fcs.cmd_vx fcs.cmd_vy", "m/s")
    add(g, "fcs.cmd_alt", "m")
    add(g, "fcs.out_coll fcs.out_lon fcs.out_lat fcs.out_ped")
    add(g, "fcs.servo_fwd fcs.servo_left fcs.servo_right fcs.servo_tail")
    add(g, "fcs.eng1_state", enum=ENG_STATES)
    add(g, "fcs.eng1_wf", "kg/h")
    add(g, "fcs.eng2_state", enum=ENG_STATES)
    add(g, "fcs.eng2_wf", "kg/h")
    add(g, "fcs.cas_warn fcs.cas_caut fcs.cas_adv")
    for lane in "ABC":
        g = "Lane " + lane
        p = "lane%s." % lane
        add(g, p + "engaged")
        add(g, p + "health", enum=HEALTH)
        add(g, " ".join(p + s for s in ("servo_fwd", "servo_left", "servo_right", "servo_tail")))
        add(g, p + "miscompare")
        add(g, p + "cpu", "%")
        add(g, p + "claw_us", "us")
        add(g, p + "overruns")
    return sig


class Engine:
    def __init__(self, idx, running):
        self.idx = idx
        self.switch = "FLY" if running else "OFF"
        self.state = "FLY" if running else "OFF"
        self.n1 = 92.0 if running else 0.0
        self.tot = 650.0 if running else 15.0
        self.tq = 0.0
        self.t_state = 0.0
        self.fault = "none"


class Lane:
    IMPL = {"A": "float, parallel PID", "B": "fixed-point Q15, series PID",
            "C": "float, state-space LQR"}
    CPU = {"A": 11.2, "B": 14.6, "C": 9.4}
    CLAW = {"A": 140.0, "B": 185.0, "C": 112.0}
    BIAS = {"A": 0.0, "B": 0.004, "C": -0.003}

    def __init__(self, lid, booting):
        self.id = lid
        self.power = True
        self.state = "BOOT" if booting else "OPERATE"
        self.t_state = 0.0
        self.engaged = not booting
        self.health = "OK"
        self.pbit = "RUNNING" if booting else "PASS"
        self.fault = "none"
        self.t_fault = 0.0
        self.overruns = 0
        self.miscompares = 0
        self.faults = 0
        self.max_exec = 0
        self.servo = [0.0, 0.0, 0.0, 0.0]
        self.miscompare = 0.0
        self.cpu = 0.0
        self.claw = 0.0
        self.log = []


class MockSim:
    def __init__(self, crash_after=None):
        self.lock = threading.RLock()
        self.schema = build_schema()
        self.names = [s["name"] for s in self.schema]
        self.outbox = []
        self.wind = (0.0, 0.0, 0.0)
        self.paused = False
        self.speed = 1.0
        self.pilot = [0.0, 0.0, 0.5, 0.0]
        self.maint_switch = False
        self.crash_after = crash_after
        self.reset("cruise", announce=False)

    # ------------------------------------------------------------------ helpers

    def queue(self, msg):
        self.outbox.append(json.dumps(msg, separators=(",", ":")))

    def drain(self):
        out, self.outbox = self.outbox, []
        return out

    def event(self, level, text):
        self.queue({"type": "event", "t": round(self.t, 2), "level": level, "text": text})

    def maint_reply(self, lane, lines):
        self.queue({"type": "maint_reply", "lane": lane, "lines": lines})

    def schema_msg(self):
        return json.dumps({"type": "schema", "rate_hz": FRAME_HZ, "signals": self.schema},
                          separators=(",", ":"))

    def log(self, lane, text):
        self.lanes[lane].log.append("%04d  t=%8.2f  %s" % (len(self.lanes[lane].log) + 1, self.t, text))

    # ------------------------------------------------------------------ reset

    def reset(self, cond, announce=True):
        self.t = 0.0
        self.cond = cond
        self.crashed = False
        self.crash_reason = ""
        self.mode = "auto" if cond == "cruise" else "manual"
        flying = cond != "ground"
        self.n = self.e = 0.0
        self.alt = 0.0
        self.psi = 0.0
        self.vx = self.vy = self.hdot = 0.0
        self.phi = self.theta = 0.0
        self.p = self.q = self.r = 0.0
        self.wow = not flying
        self.engines = [Engine(1, flying), Engine(2, flying)]
        self.nr = 100.0 if flying else 0.0
        self.lanes = {k: Lane(k, booting=not flying) for k in "ABC"}
        self.law_sw = "AUTO"
        self.ap = []
        self.armed = []
        self.arm_t = 0.0
        self.sel = {"hdg": 0.0, "alt": 30.0, "spd": 15.0, "wp_n": 500.0, "wp_e": 0.0}
        self.injected = {}
        self.hyd_fail = [False, False]
        self.act_fault = {a: "none" for a in ACTS}
        self.act_pos = [0.0, 0.0, 0.0, 0.0]
        self.ibit = "IDLE"
        self.cas_prev = set()   # alerts listed last frame
        self.cas_unack = set()  # warnings and cautions not yet acknowledged
        self.ibit_progress = 0.0
        self.ibit_lane = None
        self.rig = None
        self.ap_disc_t = -100.0
        self.next_event = 12.0
        self.out = (0.5, 0.0, 0.0, 0.0)
        if cond == "hover":
            self.alt = 10.0
            self.ap = ["HOVER", "ALT"]
            self.sel["alt"] = 10.0
        elif cond == "cruise":
            self.ap = ["ALT", "HDG", "SPD"]
            self.auto_pose(0.0)
        if announce:
            self.outbox.append(self.schema_msg())
            self.event("INFO", "Simulator reset: %s" % cond)

    # ------------------------------------------------------------------ dynamics

    def auto_pose(self, t):
        """Cruise condition: circle of 150 m radius around the helipad, climbing and descending."""
        radius = 150.0
        w = 2.0 * math.pi / 60.0
        b = w * t
        self.n = radius * math.cos(b)
        self.e = radius * math.sin(b)
        self.psi = wrap360(math.degrees(b) + 90.0)
        speed = radius * w
        self.vx, self.vy = speed, 0.0
        wa = 2.0 * math.pi / 240.0
        self.alt = 85.0 - 65.0 * math.cos(wa * t)
        self.hdot = 65.0 * wa * math.sin(wa * t)
        self.r = math.degrees(w)
        self.phi = math.degrees(math.atan(speed * w / GRAVITY)) + 0.8 * math.sin(0.7 * t)
        self.theta = -3.0 + 0.8 * self.hdot + 0.6 * math.sin(0.45 * t)
        self.wow = False

    def manual_step(self, dt):
        lon, lat, coll, ped = self.pilot
        power_ok = self.nr > 90.0
        if "HOVER" in self.ap and abs(lon) < 0.05 and abs(lat) < 0.05:
            vx_c = vy_c = 0.0
        else:
            vx_c, vy_c = 25.0 * lon, 10.0 * lat
        hdot_c = (coll - 0.5) * 2.0 * 4.0
        if "ALT" in self.ap and abs(coll - 0.5) < 0.05 and not self.wow:
            hdot_c = clamp(0.4 * (self.sel["alt"] - self.alt), -2.5, 2.5)
        r_c = 30.0 * ped
        if "HDG" in self.ap and abs(ped) < 0.05 and not self.wow:
            r_c = clamp(1.0 * wrap180(self.sel["hdg"] - self.psi), -10.0, 10.0)
        if not power_ok and not self.wow:
            hdot_c = min(hdot_c, -5.0)
        if self.wow:
            vx_c = vy_c = r_c = 0.0
            if hdot_c > 0.3 and power_ok:
                self.wow = False
                self.event("INFO", "Lift-off")
            else:
                hdot_c = 0.0
        self.vx = lag(self.vx, vx_c, dt, 2.5)
        self.vy = lag(self.vy, vy_c, dt, 1.5)
        self.hdot = lag(self.hdot, hdot_c, dt, 1.2)
        self.r = lag(self.r, r_c, dt, 0.5)
        if self.wow:
            self.vx = self.vy = self.hdot = self.r = 0.0
        self.psi = wrap360(self.psi + self.r * dt)
        c, s = math.cos(math.radians(self.psi)), math.sin(math.radians(self.psi))
        self.n += (self.vx * c - self.vy * s) * dt
        self.e += (self.vx * s + self.vy * c) * dt
        self.alt += self.hdot * dt
        if not self.wow and self.alt <= 0.0:
            if self.hdot < -3.5:
                self.crash("Hard landing at %.1f m/s" % -self.hdot)
            else:
                self.event("INFO", "Touchdown at %.1f m/s" % -self.hdot)
            self.alt = 0.0
            self.wow = True
            self.vx = self.vy = self.hdot = self.r = 0.0
        if self.wow:
            th_t, ph_t = 0.0, 0.0
        else:
            th_t = clamp(-1.0 * (vx_c - self.vx) - 0.12 * self.vx, -20.0, 15.0)
            ph_t = clamp(2.0 * (vy_c - self.vy) + math.degrees(math.atan(self.vx * math.radians(self.r) / GRAVITY)), -30.0, 30.0)
        self.theta = lag(self.theta, th_t, dt, 0.4)
        self.phi = lag(self.phi, ph_t, dt, 0.3)

    def crash(self, reason):
        if self.crashed:
            return
        self.crashed = True
        self.crash_reason = reason
        self.event("ALERT", "CRASH: " + reason)

    def step_engine(self, en, dt):
        en.t_state += dt

        def go(state):
            en.state = state
            en.t_state = 0.0
            self.event("WARN" if state in ("FAILED", "ABORT", "SHUTDOWN") else "INFO",
                       "Engine %d %s" % (en.idx, state))

        if en.fault == "flameout" and en.state not in ("OFF", "FAILED"):
            go("FAILED")
            self.event("ALERT", "Engine %d flameout" % en.idx)
        if en.state == "FAILED":
            if en.fault == "none" and en.switch == "OFF":
                go("OFF")
        elif en.switch == "OFF":
            if en.state in ("ACCEL", "IDLE", "FLY", "OEI", "ABORT"):
                go("SHUTDOWN")
            if en.state == "SHUTDOWN" and en.n1 < 8.0:
                go("OFF")
        else:
            if en.state in ("OFF", "SHUTDOWN"):
                go("ACCEL")
            elif en.state == "ACCEL":
                if en.fault == "hotstart" and en.tot > 900.0:
                    go("ABORT")
                elif en.t_state > 9.0:
                    go("IDLE")
            elif en.state == "IDLE" and en.switch == "FLY":
                go("FLY")
            elif en.state in ("FLY", "OEI") and en.switch == "IDLE":
                go("IDLE")
        target = {"ACCEL": min(62.0, en.t_state * 7.5), "IDLE": 62.0, "FLY": 92.0, "OEI": 99.0}.get(en.state, 0.0)
        en.n1 = lag(en.n1, target, dt, 1.5 if target > en.n1 else 3.0)
        if en.n1 < 5.0:
            tot_t = 15.0
        else:
            tot_t = 150.0 + 5.5 * en.n1
            if en.state == "ACCEL":
                tot_t += 220.0 * math.exp(-((en.t_state - 4.0) ** 2) / 4.0)
                if en.fault == "hotstart":
                    tot_t += 500.0
        en.tot = lag(en.tot, tot_t, dt, 1.2)

    def step_lanes(self, dt):
        for k, ln in self.lanes.items():
            ln.t_state += dt

            def go(state, ln=ln):
                ln.state = state
                ln.t_state = 0.0

            if not ln.power:
                if ln.state != "OFF":
                    go("OFF")
                    ln.engaged = False
                    self.event("WARN", "Lane %s powered off" % k)
                continue
            if ln.state == "OFF":
                go("BOOT")
                ln.pbit = "RUNNING"
            elif ln.state == "BOOT" and ln.t_state > 1.0:
                go("PBIT")
            elif ln.state == "PBIT" and ln.t_state > 2.0:
                go("OPERATE")
                ln.pbit = "PASS"
                ln.health = "OK"
                ln.engaged = ln.fault == "none"
                self.event("INFO", "Lane %s PBIT pass, %s" % (k, "engaged" if ln.engaged else "not engaged"))
            if ln.fault == "halt" and ln.state not in ("OFF", "HALTED"):
                go("HALTED")
                ln.engaged = False
                ln.health = "FAILED"
                ln.faults += 1
                self.log(k, "PROCESSOR HALT (watchdog)")
                self.event("ALERT", "Lane %s halted: watchdog timeout" % k)
            elif ln.fault in ("hardover", "babble") and ln.state == "OPERATE" and ln.engaged:
                ln.t_fault += dt
                if ln.t_fault > (0.2 if ln.fault == "hardover" else 0.6):
                    ln.engaged = False
                    ln.health = "FAILED"
                    go("FAILED")
                    ln.miscompares += 1
                    ln.faults += 1
                    self.log(k, "OUTPUT MISCOMPARE (%s)" % ln.fault)
                    self.event("ALERT", "Lane %s disengaged: output miscompare" % k)
            sensor = [v for key, v in self.injected.items() if key[1] == k and key[0] in SENSORS]
            if ln.state == "OPERATE" and ln.health == "OK" and sensor:
                ln.health = "DEGRADED"
                self.log(k, "SENSOR MONITOR: " + sensor[0])
            elif ln.state == "OPERATE" and ln.health == "DEGRADED" and not sensor and ln.fault == "none":
                ln.health = "OK"
            ln.cpu = Lane.CPU[k] + random.uniform(-0.6, 0.6) if ln.state == "OPERATE" else (3.0 if ln.state in ("BOOT", "PBIT") else 0.0)
            ln.claw = Lane.CLAW[k] + random.uniform(-6.0, 9.0) if ln.state == "OPERATE" else 0.0
            ln.max_exec = max(ln.max_exec, int(ln.claw))

    def engaged_count(self):
        return sum(1 for ln in self.lanes.values() if ln.engaged)

    def law(self):
        n = self.engaged_count()
        if self.law_sw == "DIRECT" or n == 0:
            return "DIRECT"
        return "DEGRADED" if n == 1 else "NORMAL"

    def maint_active(self):
        return (self.maint_switch and self.wow and
                not any(e.state in ("FLY", "OEI") for e in self.engines))

    def phase(self):
        if any(ln.state == "BOOT" for ln in self.lanes.values()) and self.wow and self.t < 5:
            return "POWER_UP"
        if any(ln.state == "PBIT" for ln in self.lanes.values()) and self.wow and self.t < 5:
            return "PBIT"
        if self.maint_active():
            return "MAINTENANCE"
        states = [e.state for e in self.engines]
        if self.wow:
            if "ACCEL" in states:
                return "ENGINE_START"
            if any(s in ("FLY", "OEI") for s in states):
                return "TAKEOFF" if self.hdot > 0.2 else "GROUND_RUN"
            if "IDLE" in states:
                return "GROUND_IDLE"
            if "SHUTDOWN" in states:
                return "SHUTDOWN"
            return "GROUND_OFF"
        if self.nr < 92.0 and not any(s in ("FLY", "OEI") for s in states):
            return "AUTOROTATION"
        if self.alt < 8.0 and self.hdot > 0.3:
            return "TAKEOFF"
        if self.alt < 15.0 and self.hdot < -0.3:
            return "LANDING"
        return "HOVER" if math.hypot(self.vx, self.vy) < 5.0 else "FORWARD_FLIGHT"

    def step(self, dt_wall):
        if self.paused or self.crashed:
            return
        dt_total = dt_wall * self.speed
        nsub = max(1, int(math.ceil(dt_total / 0.04)))
        dt = dt_total / nsub
        for _ in range(nsub):
            self._step(dt)

    def _step(self, dt):
        self.t += dt
        phi0, th0 = self.phi, self.theta
        if self.mode == "auto":
            self.auto_pose(self.t)
        else:
            self.manual_step(dt)
        self.p = (self.phi - phi0) / dt
        self.q = (self.theta - th0) / dt
        for en in self.engines:
            self.step_engine(en, dt)
        for en, other in ((self.engines[0], self.engines[1]), (self.engines[1], self.engines[0])):
            if en.state == "FLY" and other.state in ("FAILED", "OFF") and not self.wow:
                en.state = "OEI"
                self.event("WARN", "Engine %d OEI" % en.idx)
            elif en.state == "OEI" and other.state in ("FLY", "OEI"):
                en.state = "FLY"
        fly = sum(1 for e in self.engines if e.state in ("FLY", "OEI"))
        idle = any(e.state == "IDLE" for e in self.engines)
        if fly:
            nr_t = 100.0 + 0.25 * math.sin(1.7 * self.t)
        elif idle:
            nr_t = 68.0
        elif not self.wow:
            nr_t = 85.0
        else:
            nr_t = 0.0
        self.nr = lag(self.nr, nr_t, dt, 3.0 if nr_t > self.nr else 6.0)
        if self.nr < 80.0 and not self.wow and self.mode == "auto":
            self.mode = "manual"
        load = 0.0
        if fly and not self.wow:
            load = 52.0 + 4.0 * self.hdot + 0.02 * (self.vx ** 2) + 3.0 * random.uniform(-1, 1) * self.wind[2]
        elif fly:
            load = 18.0 + 30.0 * max(0.0, self.pilot[2] - 0.2)
        for e in self.engines:
            if e.state in ("FLY", "OEI"):
                e.tq = clamp(load * (2.0 if fly == 1 else 1.0), 0.0, 130.0)
            elif e.state == "IDLE":
                e.tq = 6.0
            else:
                e.tq = lag(e.tq, 0.0, dt, 1.0)
        self.step_lanes(dt)
        if self.armed and self.t - self.arm_t > 3.0:
            for m in self.armed:
                self.ap.append(m)
                self.event("INFO", "AP %s captured" % m)
            self.armed = []
        if self.ibit == "RUNNING":
            if not self.maint_active():
                self.ibit = "ABORTED"
                self.maint_reply(self.ibit_lane, ["IBIT ABORTED: maintenance mode lost"])
            else:
                self.ibit_progress = min(100.0, self.ibit_progress + dt * 100.0 / 8.0)
                if self.ibit_progress >= 100.0:
                    self.ibit = "PASS"
                    self.maint_reply(self.ibit_lane, ["IBIT COMPLETE: PASS", "  42 tests run, 0 failed",
                                                      "  actuator loop gain   OK", "  LVDT excitation      OK",
                                                      "  cross-channel link   OK"])
        if self.crash_after is not None and self.t >= self.crash_after:
            self.crash("Mock crash after %.0f s (--crash-after)" % self.crash_after)
        if self.t > self.next_event:
            self.next_event = self.t + random.uniform(12.0, 25.0)
            self.event(*random.choice([
                ("INFO", "GNSS: 11 satellites, HDOP 0.8"), ("INFO", "Lane C frame jitter 41 us"),
                ("INFO", "Cross-channel data link check OK"), ("INFO", "Air data: pitot heat ON"),
                ("WARN", "Lane B minor-frame budget at 92 %"), ("INFO", "Radar altimeter self-test OK"),
            ]))

    # ------------------------------------------------------------------ outputs

    def controls(self):
        lon, lat, coll, ped = self.pilot
        if self.mode == "auto":
            lon_o = clamp(-self.theta / 15.0 + 0.05 * math.sin(0.9 * self.t), -1.0, 1.0)
            lat_o = clamp(self.phi / 30.0, -1.0, 1.0)
            coll_o = clamp(0.55 + self.hdot / 12.0, 0.0, 1.0)
            ped_o = clamp(0.1 + self.r / 40.0, -1.0, 1.0)
        else:
            lon_o = clamp(0.7 * lon - self.theta / 40.0, -1.0, 1.0)
            lat_o = clamp(0.7 * lat, -1.0, 1.0)
            coll_o = clamp(0.8 * coll + 0.1, 0.0, 1.0)
            ped_o = clamp(0.8 * ped, -1.0, 1.0)
        return coll_o, lon_o, lat_o, ped_o

    def servos(self):
        coll_o, lon_o, lat_o, ped_o = self.controls()
        c = coll_o * 1.2 - 0.6
        wob = 0.04 * math.sin(1.3 * self.t)
        base = [clamp(c + 0.5 * lon_o + wob, -1, 1),
                clamp(c - 0.25 * lon_o - 0.43 * lat_o, -1, 1),
                clamp(c - 0.25 * lon_o + 0.43 * lat_o, -1, 1),
                clamp(ped_o, -1, 1)]
        outs = {}
        for k, ln in self.lanes.items():
            if ln.state != "OPERATE":
                ln.servo = [0.0] * 4
                continue
            if ln.fault == "hardover":
                ln.servo = [1.0] * 4
            elif ln.fault == "babble":
                ln.servo = [random.uniform(-1, 1) for _ in range(4)]
            else:
                ln.servo = [clamp(b + Lane.BIAS[k] + random.gauss(0.0, 0.0015), -1, 1) for b in base]
            if ln.engaged:
                outs[k] = ln.servo
        voted = []
        for ch in range(4):
            vals = sorted(o[ch] for o in outs.values())
            if len(vals) == 3:
                voted.append(vals[1])
            elif len(vals) == 2:
                voted.append(0.5 * (vals[0] + vals[1]))
            elif len(vals) == 1:
                voted.append(vals[0])
            else:
                voted.append(base[ch])
        for ln in self.lanes.values():
            ln.miscompare = max(abs(a - b) for a, b in zip(ln.servo, voted)) if ln.state == "OPERATE" else 0.0
        return voted

    def cas(self):
        w, c, a = [], [], []
        for e in self.engines:
            if e.state == "FAILED":
                w.append("ENG %d FAIL" % e.idx)
            elif e.state == "ABORT":
                c.append("ENG %d START ABORT" % e.idx)
            elif e.state == "OFF" and not self.wow:
                w.append("ENG %d OUT" % e.idx)
            elif e.state == "IDLE" and not self.wow:
                c.append("ENG %d IDLE" % e.idx)
            elif e.state == "OEI":
                c.append("ENG %d OEI" % e.idx)
        if not self.wow and self.nr < 92.0:
            w.append("ROTOR LOW NR")
        if self.nr > 106.0:
            w.append("ROTOR HIGH NR")
        if self.engaged_count() == 0:
            w.append("FCC FAIL")
        for k, ln in self.lanes.items():
            if not ln.power:
                a.append("FCC LANE %s OFF" % k)
            elif ln.state in ("FAILED", "HALTED"):
                c.append("FCC LANE %s FAIL" % k)
            elif ln.health == "DEGRADED":
                a.append("FCC LANE %s DEGRADED" % k)
        law = self.law()
        if law == "DIRECT" and self.engaged_count() > 0:
            c.append("DIRECT LAW")
        elif law == "DEGRADED":
            c.append("FCS DEGRADED")
        if all(self.hyd_fail):
            w.append("HYD 1+2 FAIL")
        else:
            for i, f in enumerate(self.hyd_fail):
                if f:
                    c.append("HYD %d PRESS" % (i + 1))
        for act, f in self.act_fault.items():
            if f == "jam":
                w.append("SERVO %s JAM" % act.upper())
            elif f == "slow":
                c.append("SERVO %s SLOW" % act.upper())
        if self.t - self.ap_disc_t < 6.0:
            c.append("AP DISC")
        if self.maint_active():
            a.append("MAINT MODE")
        if self.injected:
            a.append("FAULT INJECTION ACTIVE")
        return ([{"level": "WARNING", "text": t} for t in w] +
                [{"level": "CAUTION", "text": t} for t in c] +
                [{"level": "ADVISORY", "text": t} for t in a])

    def alerting(self):
        """CAS list with the "new" flag, and the master lamps and aural alert (as P2 does)."""
        cas = self.cas()
        now = {(c["level"], c["text"]) for c in cas}
        for k in now - self.cas_prev:
            if k[0] in ("WARNING", "CAUTION"):
                self.cas_unack.add(k)
        self.cas_unack &= now
        self.cas_prev = now
        for c in cas:
            c["new"] = (c["level"], c["text"]) in self.cas_unack
        warn = [c["text"] for c in cas if c["new"] and c["level"] == "WARNING"]
        annunc = {"master_warning": bool(warn),
                  "master_caution": any(c["new"] and c["level"] == "CAUTION" for c in cas),
                  "aural": warn[0] if warn else None}
        return cas, annunc

    def modes(self):
        gs = math.hypot(self.vx, self.vy)
        if self.law() == "DIRECT":
            return {"pitch": "DIRECT", "roll": "DIRECT", "yaw": "DIRECT", "heave": "DIRECT",
                    "ap": list(self.ap), "armed": list(self.armed)}
        pitch = roll = "ATT" if gs > 15.0 else "TRC"
        yaw = "HDG HOLD" if "HDG" in self.ap else ("TURN CRD" if gs > 15.0 else "RATE")
        heave = "ALT HOLD" if "ALT" in self.ap else "VS"
        if "SPD" in self.ap:
            pitch = "SPD"
        if "NAV" in self.ap:
            roll = "NAV"
        hover = None
        if "HOVER" in self.ap:
            pitch = roll = "POS HOLD"
            hover = "HOLD" if gs < 1.0 else "DECEL"
        if "AUTO T/O" in self.ap:
            heave = "AUTO T/O"
        if "AUTO LAND" in self.ap:
            heave = "AUTO LAND"
        return {"pitch": pitch, "roll": roll, "yaw": yaw, "heave": heave,
                "ap": list(self.ap), "armed": list(self.armed), "hover": hover}

    def frame_json(self):
        d = {}
        psi_r = math.radians(self.psi)
        c, s = math.cos(psi_r), math.sin(psi_r)
        vn = self.vx * c - self.vy * s
        ve = self.vx * s + self.vy * c
        wfrom, wspd, turb = self.wind
        wn = -wspd * math.cos(math.radians(wfrom))
        we = -wspd * math.sin(math.radians(wfrom))
        jit = turb * 0.8
        phi = self.phi + random.gauss(0.0, jit) if not self.wow else self.phi
        theta = self.theta + random.gauss(0.0, jit * 0.6) if not self.wow else self.theta
        an, ae = vn - wn, ve - we
        tas = math.hypot(an, ae)
        d.update({
            "sim.pos_n": self.n, "sim.pos_e": self.e, "sim.alt": self.alt,
            "sim.vn": vn, "sim.ve": ve, "sim.vd": -self.hdot,
            "sim.u": an * c + ae * s, "sim.v": -an * s + ae * c, "sim.w": -self.hdot * math.cos(math.radians(theta)),
            "sim.tas": tas, "sim.gs": math.hypot(vn, ve),
            "sim.phi": phi, "sim.theta": theta, "sim.psi": self.psi,
            "sim.p": self.p, "sim.q": self.q, "sim.r": self.r,
            "sim.nz": 1.0 / max(0.2, math.cos(math.radians(phi))) if not self.wow else 1.0,
            "sim.wow": 1.0 if self.wow else 0.0, "sim.wind_n": wn, "sim.wind_e": we,
        })
        fly = any(e.state in ("FLY", "OEI") for e in self.engines)
        lift = 1.0 if (not self.wow) else clamp((self.pilot[2] - 0.2) * 1.2, 0.0, 0.9) if fly else 0.0
        d["sim.nr"] = self.nr
        d["sim.thrust_kn"] = 2900.0 * GRAVITY / 1000.0 * lift * d["sim.nz"] * (self.nr / 100.0) ** 2
        d["sim.power_kw"] = sum(e.tq for e in self.engines) * 5.2 * (self.nr / 100.0)
        d["sim.tr_thrust_kn"] = (1.4 + 0.04 * self.r) * (self.nr / 100.0) ** 2
        for e in self.engines:
            d["sim.eng%d_n1" % e.idx] = e.n1
            d["sim.eng%d_tot" % e.idx] = e.tot
            d["sim.eng%d_tq" % e.idx] = e.tq
            d["sim.eng%d_running" % e.idx] = 1.0 if e.state in ("IDLE", "FLY", "OEI") or (e.state == "ACCEL" and e.n1 > 40) else 0.0
            d["sim.eng%d_starter" % e.idx] = 1.0 if e.state in ("CRANK", "LIGHTOFF", "MOTOR") else 0.0
            d["fcs.eng%d_state" % e.idx] = ENG_STATES.index(e.state)
            d["fcs.eng%d_wf" % e.idx] = (e.n1 * 1.6 + e.tq * 0.9) if e.n1 > 5 else 0.0
        voted = self.servos()
        for i, a in enumerate(ACTS):
            f = self.act_fault[a]
            target = voted[i]
            if self.rig and self.rig[0] == a and self.maint_active():
                target = self.rig[1]
            if f == "jam":
                pass
            elif f == "slow":
                self.act_pos[i] = lag(self.act_pos[i], target, 1.0 / FRAME_HZ, 1.0)
            else:
                self.act_pos[i] = target
            d["sim.act_" + a] = self.act_pos[i]
        coll_o, lon_o, lat_o, ped_o = self.controls()
        d["sim.coll_deg"] = 2.0 + 12.0 * coll_o
        d["sim.lon_deg"] = 8.0 * lon_o
        d["sim.lat_deg"] = 6.0 * lat_o
        d["sim.tr_deg"] = 4.0 + 12.0 * ped_o
        for i in (0, 1):
            d["sim.hyd%d" % (i + 1)] = 0.0 if self.hyd_fail[i] else (206.0 + random.uniform(-1.5, 1.5)) * clamp(self.nr / 60.0, 0.0, 1.0)

        fA = self.injected.get(("ahrs", "A"))
        bias = 0.0
        if fA and fA.split()[2] == "bias" and len(fA.split()) > 3:
            bias = float(fA.split()[3])
        law = self.law()
        cmd_alt = self.sel["alt"] if "ALT" in self.ap else self.alt
        nz = 0.0 if self.wow else 1.0  # sensor noise only in flight, so ground readings sit at zero
        noise = lambda sd: random.gauss(0.0, sd) * nz
        d.update({
            "fcs.phase": PHASES.index(self.phase()), "fcs.law": LAWS.index(law),
            "fcs.phi": phi + bias + noise(0.05), "fcs.theta": theta + noise(0.05),
            "fcs.psi": wrap360(self.psi + noise(0.1)),
            "fcs.p": self.p, "fcs.q": self.q, "fcs.r": self.r,
            "fcs.ias": max(0.0, tas + noise(0.1)), "fcs.gs": math.hypot(vn, ve),
            "fcs.alt": self.alt + noise(0.05), "fcs.agl": max(0.0, self.alt + noise(0.03)),
            "fcs.hdot": self.hdot, "fcs.vx": self.vx, "fcs.vy": self.vy,
            "fcs.nr": max(0.0, self.nr + noise(0.05)),
            "fcs.pilot_lon": self.pilot[0], "fcs.pilot_lat": self.pilot[1],
            "fcs.pilot_coll": self.pilot[2], "fcs.pilot_ped": self.pilot[3],
            "fcs.cmd_theta": self.theta + 0.6 * math.sin(0.31 * self.t),
            "fcs.cmd_phi": self.phi + 0.8 * math.sin(0.23 * self.t),
            "fcs.cmd_psi": self.sel["hdg"] if "HDG" in self.ap else self.psi,
            "fcs.cmd_hdot": self.hdot + 0.2 * math.sin(0.5 * self.t),
            "fcs.cmd_vx": self.vx, "fcs.cmd_vy": self.vy, "fcs.cmd_alt": cmd_alt,
            "fcs.out_coll": coll_o, "fcs.out_lon": lon_o, "fcs.out_lat": lat_o, "fcs.out_ped": ped_o,
            "fcs.servo_fwd": voted[0], "fcs.servo_left": voted[1],
            "fcs.servo_right": voted[2], "fcs.servo_tail": voted[3],
        })
        cas = self.cas()
        d["fcs.cas_warn"] = sum(1 for x in cas if x["level"] == "WARNING")
        d["fcs.cas_caut"] = sum(1 for x in cas if x["level"] == "CAUTION")
        d["fcs.cas_adv"] = sum(1 for x in cas if x["level"] == "ADVISORY")
        for k, ln in self.lanes.items():
            p = "lane%s." % k
            d[p + "engaged"] = 1.0 if ln.engaged else 0.0
            d[p + "health"] = HEALTH.index(ln.health)
            for i, a in enumerate(ACTS):
                d[p + "servo_" + a] = ln.servo[i]
            d[p + "miscompare"] = ln.miscompare
            d[p + "cpu"] = ln.cpu
            d[p + "claw_us"] = ln.claw
            d[p + "overruns"] = ln.overruns
        v = [round(float(d.get(n, 0.0)), 4) for n in self.names]
        return json.dumps({"type": "frame", "t": round(self.t, 3), "v": v}, separators=(",", ":"))

    def status_json(self):
        lanes = []
        for k in "ABC":
            ln = self.lanes[k]
            lanes.append({"id": k, "engaged": ln.engaged, "state": ln.state, "health": ln.health,
                          "pbit": ln.pbit, "impl": Lane.IMPL[k], "cpu_pct": round(ln.cpu, 1),
                          "max_exec_us": ln.max_exec, "overruns": ln.overruns,
                          "miscompares": ln.miscompares, "faults": ln.faults})
        rig = "" if not self.rig else "%s %+.2f" % self.rig
        cas, annunc = self.alerting()
        msg = {
            "type": "status", "t": round(self.t, 2), "paused": self.paused, "speed": self.speed,
            "crashed": self.crashed, "crash_reason": self.crash_reason,
            "phase": self.phase(), "law": self.law(), "modes": self.modes(),
            "sel": dict(self.sel), "lanes": lanes,
            "engines": [{"id": e.idx, "switch": e.switch, "state": e.state} for e in self.engines],
            "cas": cas,
            "annunc": annunc,
            "maint": {"active": self.maint_active(), "ibit": self.ibit,
                      "ibit_progress": round(self.ibit_progress), "rig": rig},
            "injected": list(self.injected.values()),
        }
        return json.dumps(msg, separators=(",", ":"))

    # ------------------------------------------------------------------ commands

    def command(self, line):
        """Apply one client command. Raises BadCommand if it does not follow the ICD."""
        tok = line.split(" ")
        if any(t == "" for t in tok):
            raise BadCommand("fields must be separated by single spaces")
        c = tok[0]
        try:
            if c == "in":
                if len(tok) != 5:
                    raise BadCommand("in needs 4 values")
                lon, lat, coll, ped = (float(x) for x in tok[1:])
                if not (-1 <= lon <= 1 and -1 <= lat <= 1 and 0 <= coll <= 1 and -1 <= ped <= 1):
                    raise BadCommand("inceptor out of range")
                self.pilot = [lon, lat, coll, ped]
            elif c == "btn" and len(tok) == 2:
                self.button(tok[1])
            elif c == "sw":
                self.switch(tok[1:])
            elif c == "sel":
                self.select(tok[1:])
            elif c == "fault":
                self.fault(tok[1:])
            elif c == "env" and len(tok) == 5 and tok[1] == "wind":
                f, s, t = float(tok[2]), float(tok[3]), float(tok[4])
                if not (0 <= t <= 1) or s < 0:
                    raise BadCommand("bad wind")
                self.wind = (f, s, t)
                self.event("INFO", "Wind from %.0f deg at %.1f m/s, turbulence %.2f" % (f, s, t))
            elif c == "sim" and len(tok) >= 2:
                self.sim_cmd(tok[1:])
            elif c == "maint" and len(tok) >= 3:
                self.maint_cmd(tok[1], tok[2:])
            else:
                raise BadCommand("unknown command")
        except (ValueError, IndexError) as exc:
            raise BadCommand(str(exc))

    def button(self, name):
        if name in AP_BUTTONS:
            m = AP_BUTTONS[name]
            if m in self.ap:
                self.ap.remove(m)
                self.event("INFO", "AP %s off" % m)
            elif m in self.armed:
                self.armed.remove(m)
            elif m == "NAV":
                self.armed.append(m)
                self.arm_t = self.t
                self.event("INFO", "AP NAV armed")
            else:
                if m == "HOVER":
                    self.ap = [x for x in self.ap if x not in ("SPD", "NAV")]
                if m in ("SPD", "NAV"):
                    self.ap = [x for x in self.ap if x != "HOVER"]
                self.ap.append(m)
                self.event("INFO", "AP %s engaged" % m)
        elif name == "ap_off":
            if self.ap or self.armed:
                self.ap, self.armed = [], []
                self.ap_disc_t = self.t
                self.event("WARN", "Autopilot disengaged")
            if self.mode == "auto":
                self.mode = "manual"
        elif name in ("mw_ack", "mc_ack"):
            lvl = "WARNING" if name == "mw_ack" else "CAUTION"
            self.cas_unack = {k for k in self.cas_unack if k[0] != lvl}
        elif name == "fcc_reset":
            n = 0
            for ln in self.lanes.values():
                if ln.power and ln.fault == "none" and ln.state in ("FAILED", "HALTED"):
                    ln.state, ln.t_state, ln.health, ln.t_fault = "BOOT", 0.0, "OK", 0.0
                    n += 1
            self.event("INFO", "FCC reset: %d lane(s) restarting" % n)
        elif name == "ibit":
            if self.maint_active():
                self.start_ibit("A")
            else:
                self.event("WARN", "IBIT rejected: maintenance mode not active")
        else:
            raise BadCommand("unknown button")

    def switch(self, a):
        if len(a) == 2 and a[0] in ("eng1", "eng2") and a[1] in ("OFF", "IDLE", "FLY"):
            self.engines[int(a[0][3]) - 1].switch = a[1]
        elif len(a) == 2 and a[0] == "maint" and a[1] in ("ON", "OFF"):
            self.maint_switch = a[1] == "ON"
            self.event("INFO", "Maintenance switch %s" % a[1])
        elif len(a) == 2 and a[0] == "law" and a[1] in ("AUTO", "DIRECT"):
            self.law_sw = a[1]
            self.event("WARN" if a[1] == "DIRECT" else "INFO", "Law switch %s" % a[1])
        elif len(a) == 3 and a[0] == "lane" and a[1] in self.lanes and a[2] in ("ON", "OFF"):
            self.lanes[a[1]].power = a[2] == "ON"
        else:
            raise BadCommand("bad switch")

    def select(self, a):
        if len(a) == 2 and a[0] in ("hdg", "alt", "spd"):
            v = float(a[1])
            self.sel[a[0]] = wrap360(v) if a[0] == "hdg" else v
        elif len(a) == 3 and a[0] == "wp":
            self.sel["wp_n"], self.sel["wp_e"] = float(a[1]), float(a[2])
        else:
            raise BadCommand("bad sel")

    def fault(self, a):
        if a == ["clear"]:
            for ln in self.lanes.values():
                ln.fault, ln.t_fault = "none", 0.0
            for e in self.engines:
                e.fault = "none"
            self.hyd_fail = [False, False]
            self.act_fault = {x: "none" for x in ACTS}
            self.injected = {}
            self.event("INFO", "All injected faults cleared")
            return
        if len(a) < 3:
            raise BadCommand("bad fault")
        kind, target, mode = a[0], a[1], a[2]
        if kind == "lane" and target in self.lanes and mode in ("none", "halt", "hardover", "babble") and len(a) == 3:
            self.lanes[target].fault = mode
            self.lanes[target].t_fault = 0.0
        elif kind == "eng" and target in ("1", "2") and mode in ("none", "flameout", "hotstart") and len(a) == 3:
            self.engines[int(target) - 1].fault = mode
        elif kind == "hyd" and target in ("1", "2") and mode in ("none", "fail") and len(a) == 3:
            self.hyd_fail[int(target) - 1] = mode == "fail"
        elif kind == "act" and target in ACTS and mode in ("none", "jam", "slow") and len(a) == 3:
            self.act_fault[target] = mode
        elif kind in SENSORS and target in self.lanes and mode in SENSOR_MODES and len(a) in (3, 4):
            if len(a) == 4:
                float(a[3])
        else:
            raise BadCommand("bad fault")
        key = (kind, target)
        if mode == "none":
            self.injected.pop(key, None)
            self.event("INFO", "Fault removed: %s %s" % key)
        else:
            self.injected[key] = " ".join(a)
            self.event("WARN", "Fault injected: " + " ".join(a))

    def sim_cmd(self, a):
        if a[0] == "reset" and len(a) == 2 and a[1] in ("ground", "hover", "cruise"):
            self.reset(a[1])
        elif a == ["pause"]:
            self.paused = True
        elif a == ["resume"]:
            self.paused = False
        elif a[0] == "speed" and len(a) == 2:
            v = float(a[1])
            if not 0.25 <= v <= 4.0:
                raise BadCommand("speed out of range")
            self.speed = v
        else:
            raise BadCommand("bad sim command")

    def start_ibit(self, lane):
        self.ibit, self.ibit_progress, self.ibit_lane = "RUNNING", 0.0, lane

    def maint_cmd(self, lane, args):
        if lane not in self.lanes:
            raise BadCommand("bad lane")
        ln = self.lanes[lane]
        cmd = args[0]
        active = self.maint_active()
        reject = ["REJECTED: maintenance mode not active",
                  "  (needs maintenance switch ON, on ground, engines not in FLY)"]
        if cmd == "status" and len(args) == 1:
            lines = ["LANE %s STATUS" % lane, "  STATE       %s" % ln.state, "  HEALTH      %s" % ln.health,
                     "  PBIT        %s" % ln.pbit, "  IMPL        %s" % Lane.IMPL[lane],
                     "  CPU         %.1f %%" % ln.cpu, "  MAX EXEC    %d us" % ln.max_exec,
                     "  OVERRUNS    %d" % ln.overruns, "  MAINT MODE  %s" % ("ACTIVE" if active else "INACTIVE")]
        elif cmd == "faultlog" and len(args) == 1:
            lines = ["FAULT LOG (%d entries)" % len(ln.log)] + (ln.log or ["  (empty)"])
        elif cmd == "clearlog" and len(args) == 1:
            if active:
                ln.log = []
                lines = ["FAULT LOG CLEARED"]
            else:
                lines = reject
        elif cmd == "ibit" and len(args) == 1:
            if active:
                self.start_ibit(lane)
                lines = ["IBIT STARTED ON LANE %s (about 8 s)" % lane]
            else:
                lines = reject
        elif cmd == "rig" and args[1:] == ["off"]:
            self.rig = None
            lines = ["RIG OFF"]
        elif cmd == "rig" and len(args) == 3 and args[1] in ACTS:
            pos = float(args[2])
            if not -1.0 <= pos <= 1.0:
                raise BadCommand("rig position out of range")
            if active:
                self.rig = (args[1], pos)
                lines = ["RIG %s %+.3f" % (args[1], pos)]
            else:
                lines = reject
        elif cmd == "params" and len(args) == 1:
            lines = ["PARAMS LANE %s (%s)" % (lane, Lane.IMPL[lane]), "  KP_PITCH   0.850", "  KI_PITCH   0.120",
                     "  KP_ROLL    0.900", "  KP_YAW     1.400", "  KP_HEAVE   0.600", "  VOTE_TOL   0.050",
                     "  VOTE_PERS  3 frames", "  MINOR_FRAME 5000 us"]
        else:
            lines = ["UNKNOWN MAINT COMMAND: " + " ".join(args)]
        self.maint_reply(lane, lines)


# ---------------------------------------------------------------------------------------- WebSocket


class WsClient:
    def __init__(self, sock, addr):
        self.sock = sock
        self.addr = "%s:%d" % addr[:2]
        self.wlock = threading.Lock()
        self.alive = True

    def send_frame(self, opcode, payload):
        n = len(payload)
        hdr = bytearray([0x80 | opcode])
        if n < 126:
            hdr.append(n)
        elif n < 65536:
            hdr.append(126)
            hdr += struct.pack("!H", n)
        else:
            hdr.append(127)
            hdr += struct.pack("!Q", n)
        with self.wlock:
            if not self.alive:
                return False
            try:
                self.sock.sendall(bytes(hdr) + payload)
                return True
            except OSError:
                self.alive = False
                return False

    def send_text(self, text):
        return self.send_frame(0x1, text.encode("utf-8"))


class Hub:
    def __init__(self, sim, print_in):
        self.sim = sim
        self.clients = set()
        self.lock = threading.Lock()
        self.print_in = print_in
        self.in_count = 0
        self.in_last_print = 0.0

    def attach(self, client):
        with self.sim.lock:
            schema = self.sim.schema_msg()
            status = self.sim.status_json()
        client.send_text(schema)
        client.send_text(status)
        with self.lock:
            self.clients.add(client)
        log("connect    %s (%d client%s)" % (client.addr, len(self.clients), "" if len(self.clients) == 1 else "s"))

    def detach(self, client):
        with self.lock:
            self.clients.discard(client)
            n = len(self.clients)
        client.alive = False
        log("disconnect %s (%d left)" % (client.addr, n))

    def broadcast(self, texts):
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            for t in texts:
                if not c.send_text(t):
                    break

    def on_command(self, client, line):
        is_in = line.startswith("in ")
        try:
            with self.sim.lock:
                self.sim.command(line)
            bad = None
        except BadCommand as exc:
            bad = str(exc)
            with self.sim.lock:
                self.sim.event("WARN", "Bad command '%s': %s" % (line, bad))
        if bad:
            log("BAD %-28s %s   <- %s" % (client.addr, line, bad))
        elif is_in and not self.print_in:
            self.in_count += 1
            now = time.monotonic()
            if now - self.in_last_print >= 1.0:
                log("CMD %-28s %s   (%d 'in' in the last %.1f s)" % (client.addr, line, self.in_count, now - self.in_last_print if self.in_last_print else 0.0))
                self.in_last_print = now
                self.in_count = 0
        else:
            log("CMD %-28s %s" % (client.addr, line))


def log(text):
    sys.stdout.write("%s  %s\n" % (time.strftime("%H:%M:%S"), text))
    sys.stdout.flush()


def unmask(payload, mask):
    n = len(payload)
    if not n:
        return payload
    m = (mask * (n // 4 + 1))[:n]
    return (int.from_bytes(payload, "big") ^ int.from_bytes(m, "big")).to_bytes(n, "big")


class Handler(SimpleHTTPRequestHandler):
    extensions_map = dict(SimpleHTTPRequestHandler.extensions_map)
    extensions_map.update({
        ".js": "text/javascript", ".mjs": "text/javascript", ".css": "text/css",
        ".html": "text/html", ".json": "application/json", ".svg": "image/svg+xml",
        ".png": "image/png", ".ico": "image/x-icon", ".txt": "text/plain", ".md": "text/plain",
        ".LICENSE": "text/plain", "": "text/plain",
    })
    hub = None
    verbose = False

    def log_message(self, fmt, *args):
        if self.verbose:
            log("HTTP %s %s" % (self.address_string(), fmt % args))

    def end_headers(self):
        if not getattr(self, "_ws", False):
            self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path.split("?")[0] == "/ws":
            if "websocket" in self.headers.get("Upgrade", "").lower():
                self.handle_ws()
            else:
                self.send_error(400, "WebSocket upgrade expected")
            return
        super().do_GET()

    def read_exact(self, n):
        data = b""
        while len(data) < n:
            chunk = self.rfile.read(n - len(data))
            if not chunk:
                return None
            data += chunk
        return data

    def handle_ws(self):
        key = self.headers.get("Sec-WebSocket-Key")
        if not key:
            self.send_error(400, "Missing Sec-WebSocket-Key")
            return
        accept = base64.b64encode(hashlib.sha1((key.strip() + WS_GUID).encode("ascii")).digest()).decode("ascii")
        self._ws = True
        self.protocol_version = "HTTP/1.1"  # RFC 6455 handshake response
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.wfile.flush()
        self.close_connection = True
        client = WsClient(self.connection, self.client_address)
        self.hub.attach(client)
        warned_unmasked = False
        parts, op_start = [], None
        try:
            while client.alive:
                hdr = self.read_exact(2)
                if hdr is None:
                    break
                b1, b2 = hdr[0], hdr[1]
                fin, opcode = b1 & 0x80, b1 & 0x0F
                masked, n = b2 & 0x80, b2 & 0x7F
                if n == 126:
                    ext = self.read_exact(2)
                    if ext is None:
                        break
                    n = struct.unpack("!H", ext)[0]
                elif n == 127:
                    ext = self.read_exact(8)
                    if ext is None:
                        break
                    n = struct.unpack("!Q", ext)[0]
                if n > (1 << 20):
                    log("frame too large from %s, closing" % client.addr)
                    break
                mask = self.read_exact(4) if masked else b""
                payload = self.read_exact(n) if n else b""
                if mask is None or payload is None:
                    break
                if masked:
                    payload = unmask(payload, mask)
                elif not warned_unmasked:
                    warned_unmasked = True
                    log("warning: unmasked client frame from %s (RFC 6455 requires masking)" % client.addr)
                if opcode == 0x8:  # close
                    client.send_frame(0x8, payload[:2])
                    break
                if opcode == 0x9:  # ping
                    client.send_frame(0xA, payload)
                    continue
                if opcode == 0xA:  # pong
                    continue
                if opcode in (0x1, 0x2):
                    parts, op_start = [payload], opcode
                elif opcode == 0x0 and op_start is not None:
                    parts.append(payload)
                else:
                    continue
                if fin:
                    data = b"".join(parts)
                    is_text = op_start == 0x1
                    parts, op_start = [], None
                    if is_text:
                        text = data.decode("utf-8", "replace")
                        if "\n" in text.strip():
                            log("BAD %-28s more than one command in one frame: %r" % (client.addr, text))
                        for line in text.split("\n"):
                            line = line.rstrip("\r")
                            if line:
                                self.hub.on_command(client, line)
        except OSError:
            pass
        finally:
            self.hub.detach(client)


def sim_loop(sim, hub):
    period = 1.0 / FRAME_HZ
    status_period = 1.0 / STATUS_HZ
    t_next = time.perf_counter()
    last = t_next
    last_status = 0.0
    while True:
        now = time.perf_counter()
        dt = min(0.25, now - last)
        last = now
        with sim.lock:
            sim.step(dt)
            frame = sim.frame_json()
            msgs = sim.drain()
            status = None
            if now - last_status >= status_period:
                last_status = now
                status = sim.status_json()
        out = msgs + [frame] + ([status] if status else [])
        hub.broadcast(out)
        t_next += period
        delay = t_next - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        elif delay < -1.0:
            t_next = time.perf_counter()


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="Mock azos_sitl ground-station server (HTTP + WebSocket).")
    ap.add_argument("--port", type=int, default=8080, help="HTTP/WebSocket port (default 8080)")
    ap.add_argument("--host", default="127.0.0.1", help="bind address (default 127.0.0.1)")
    ap.add_argument("--root", default=os.path.join(here, "..", "groundstation"), help="directory to serve")
    ap.add_argument("--print-in", action="store_true", help="print every 'in' command (50 Hz)")
    ap.add_argument("--crash-after", type=float, default=None, metavar="S",
                    help="report a crash after S simulated seconds (to test the CRASHED banner)")
    ap.add_argument("--seed", type=int, default=1, help="random seed")
    ap.add_argument("--verbose", action="store_true", help="log HTTP requests")
    args = ap.parse_args()

    random.seed(args.seed)
    root = os.path.abspath(args.root)
    if not os.path.isfile(os.path.join(root, "index.html")):
        sys.exit("no index.html in %s" % root)
    sim = MockSim(crash_after=args.crash_after)
    hub = Hub(sim, args.print_in)
    Handler.hub = hub
    Handler.verbose = args.verbose
    server = ThreadingHTTPServer((args.host, args.port), functools.partial(Handler, directory=root))
    server.daemon_threads = True
    threading.Thread(target=sim_loop, args=(sim, hub), daemon=True).start()
    log("mock azos_sitl: serving %s on http://%s:%d/  (WebSocket /ws)" % (root, args.host, args.port))
    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        log("stopping")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
