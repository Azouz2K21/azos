"""The Arduino cockpit panel: joystick in, two LCD lines out.

It can be on the Pi's own USB port, or on the PC (panel_link.py passes it on through the tunnel).

Unplugging it is always safe: the stick then counts as let go.
"""
import glob
import os
import socket
import subprocess
import threading
import time

FLIP_X, FLIP_Y, SWAP = False, False, False      # change these if a direction feels wrong
OFF_HOLD = 3.0                                  # seconds to hold the off button
OFF = ["sudo", "-n", "/usr/bin/systemctl", "poweroff"]
DEAD = 0.15                                     # play around the middle


class Panel:
    def __init__(self, pattern=("/dev/ttyACM*", "/dev/ttyUSB*"), link=("127.0.0.1", 8101)):
        self.x = self.y = 0.0        # right and forward, -1 to 1
        self.presses = 0
        self.sound = ""              # next buzzer sound: w(arning), c(aution), g(ood), t(ick)
        self.lines = ["", ""]
        self.connected = False
        self.pattern, self.link = pattern, link
        threading.Thread(target=self._run, daemon=True).start()

    def show(self, first, second):
        self.lines = [first[:16], second[:16]]

    def _run(self):
        while True:
            ports = [p for g in self.pattern for p in sorted(glob.glob(g))]
            for p in ports[:1]:
                try:
                    self._talk(p)
                except (OSError, ValueError) as e:
                    print("[pi] Panel: %s" % e, flush=True)
            if not ports and self.link:
                self._remote()
            self.x = self.y = 0.0
            self.connected = False
            time.sleep(2)

    def _remote(self):
        """The Nano on the PC. Quiet while there is none: it is tried again every 2 s."""
        try:
            with socket.create_connection(self.link, timeout=3) as s:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._loop(s, lambda: s.recv(512), s.sendall, "through the PC")
        except (OSError, ValueError) as e:
            if self.connected:
                print("[pi] Panel: %s" % e, flush=True)

    def _talk(self, port):
        import termios
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            a = termios.tcgetattr(fd)
            a[0] = a[1] = a[3] = 0                                  # plain bytes, no translation
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = termios.B115200
            termios.tcsetattr(fd, termios.TCSANOW, a)
            self._loop(fd, lambda: os.read(fd, 512), lambda b: os.write(fd, b), "on the USB port")
        finally:
            os.close(fd)

    def _loop(self, fd, read, write, where):
        import select
        off_from, off_ready, note, note_until, ticked = None, False, None, 0.0, None
        self.sound = ""
        buf, middle, first, down, sent, heard = b"", None, [], True, 0.0, time.monotonic()
        while True:
            if select.select([fd], [], [], 0.2)[0]:
                got = read()
                if not got:
                    raise OSError("unplugged")
                buf = (buf + got)[-1024:]
            *full, buf = buf.split(b"\n")
            for raw in full:
                w = raw.split()
                if len(w) not in (4, 5) or w[0] != b"J" or not all(v.isdigit() for v in w[1:]):
                    continue
                heard = time.monotonic()
                if w[-1] != b"1" or len(w) == 4:
                    off_from, off_ready = None, True                 # must be seen let go first
                elif off_ready:
                    off_from = off_from or heard
                    left = OFF_HOLD - (heard - off_from)
                    note, note_until = ("Hold to turn off", "%d..." % (left + 1)), heard + 0.3
                    if int(left) != ticked:
                        ticked, self.sound = int(left), "t"
                    if left <= 0:
                        off_ready = False
                        note, note_until = self._power_off(), heard + 10
                ax, ay, press = int(w[1]), int(w[2]), w[3] == b"1"
                if middle is None:                                   # learn the middle position
                    first.append((ax, ay))
                    if len(first) >= 15:
                        middle = [sorted(v[i] for v in first)[7] for i in (0, 1)]
                        if not all(300 < m < 724 for m in middle):   # held or not wired
                            middle, first = None, []
                            continue
                        self.connected = True
                        print("[pi] Panel ready " + where, flush=True)
                    continue
                self._stick((ax - middle[0]) / 512, (ay - middle[1]) / 512)
                if press and not down:
                    self.presses += 1
                down = press
            now = time.monotonic()
            if now - heard > 1:
                self.x = self.y = 0.0
            if now - heard > 6:
                raise OSError("no data from the Arduino")
            if self.sound and now - heard < 1:
                write(b"3" + self.sound.encode() + b"\n")
                self.sound = ""
            if now - sent > 0.4 and now - heard < 1:
                sent = now
                write(("1%s\n2%s\n" % tuple(note if note and now < note_until else self.lines)).encode("ascii", "replace"))

    def _power_off(self):
        try:
            ok = subprocess.run(OFF, stdin=subprocess.DEVNULL, timeout=10).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            ok = False
        print("[pi] Off button: " + ("turning off" if ok else "not allowed yet"), flush=True)
        return ("Turning off", "Wait 15 seconds") if ok else ("Cannot turn off", "Run setup on PC")

    def _stick(self, x, y):
        if SWAP:
            x, y = y, x
        x, y = (-x if FLIP_X else x), (y if FLIP_Y else -y)          # the module reads down as more
        self.x, self.y = (0.0 if abs(v) < DEAD else
                          max(-1.0, min(1.0, (abs(v) - DEAD) / (1 - DEAD) * (1 if v > 0 else -1)))
                          for v in (x, y))


class Alarm:
    """Picks the buzzer sound: once for each new alert, once for each box delivered or crash."""
    def __init__(self):
        self.known, self.done, self.crashed = set(), 0, False

    def next(self, pilot):
        cas = set(pilot.cas) if pilot.job not in ("idle", "reset") else set()
        new, self.known = cas - self.known, cas
        good, self.done = pilot.deliveries > self.done, pilot.deliveries
        crash, self.crashed = pilot.crashed and not self.crashed, pilot.crashed
        if not pilot.sound:
            return ""
        if crash or any(level == "WARNING" for level, _ in new):
            return "w"
        return "c" if new else "g" if good else ""


def lcd(pilot, t):
    """What the two lines say: crew alerts (CAS) in turn, else the flight."""
    cas = pilot.cas if pilot.job not in ("idle", "reset") else []
    if cas:
        i = int(t / 2) % len(cas)
        level, text = cas[i]
        return "%s %d/%d" % (level, i + 1, len(cas)), text
    where = {"idle": "Crashed" if pilot.crashed else "Press Start", "reset": "Rotor starting", "drop": "Dropping box", "done": "Finished",
             "refill": "Loading a box", "landing": "Landing here",
             "manual": "YOU ARE FLYING"}.get(pilot.job, "To " + str(pilot.dest))
    if pilot.job in ("load", "engage", "fly", "manual", "landing") and int(t / 3) % 2:
        where = "%dm  %dmph" % (pilot.get("sim.agl"), pilot.get("sim.gs") * 2.237)
    return "CAS: NO ALERTS", where
