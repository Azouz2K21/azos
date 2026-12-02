#!/usr/bin/env python3
"""Trials of the solid scenery with the real Unreal IG (docs/icd/cigi-ig.md, "Solid scenery",
"Start check"): tries to get the aircraft into a building, under the drawn ground or into a start
inside a wall, and reports what happened with numbers.

Needs a running simulator with its WebSocket (--ws) connected to a running Unreal IG on the Cesium
world (`azos_sitl --port 8154 --ig 127.0.0.1:47104`, the IG with `-CigiPort=47104 -AzosWorld=cesium
-log`), and the IG's log file (--ig-log): the IG writes, every 10 s, how near the skids came to its
drawn terrain and what it reported. Not part of the automatic tests (it needs the engine, a GPU and
the network); run it after a change to the ground or collision code:

    python ig/unreal/tests/solid_trials.py --ws 127.0.0.1:8154 --ig-log D:/AzosIG/dev/project/Saved/Logs/AzosIG.log

With --shots (the IG's -AzosShotDir) it also asks the IG for pictures of the crash screen. The crash
screen's choices are pressed through the simulator ("ig menu select"), so the IG needs no window
(-RenderOffscreen) and no hands. "Change location" is not pressed: it would open the launcher.

Each trial prints one line: the case, PASS or FAIL, and the numbers. Standard library only.
"""
import argparse
import math
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', '..', '..', 'tools')))
from mock_cigi_ig import WsClient  # noqa: E402  (the simulator's WebSocket, schema and status)

SKIDS_M = 1.6  # the bottom of the skids below the reference point (docs/icd/cigi-ig.md)


class Trials:
    def __init__(self, ws_addr, ig_log, shots=''):
        self.ws = WsClient(ws_addr)
        self.ig_log = ig_log
        self.shots = shots
        self.log_pos = os.path.getsize(ig_log) if ig_log and os.path.exists(ig_log) else 0
        self.results = []

    # ---- plumbing ------------------------------------------------------------------------------
    def pump(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.ws.poll()
            time.sleep(0.01)
        self.ws.poll()

    def wait(self, cond, timeout, step=0.05):
        end = time.time() + timeout
        while time.time() < end:
            self.pump(step)
            if cond():
                return True
        return False

    def cmd(self, text, settle=0.3):
        self.ws.send(text)
        self.pump(settle)

    def fresh(self, n=2):
        n0 = self.ws.n_status
        self.wait(lambda: self.ws.n_status >= n0 + n, 3.0, step=0.02)

    @property
    def st(self):
        return self.ws.status or {}

    @property
    def v(self):
        return self.ws.values

    def solid(self):
        return self.st.get('ig', {}).get('solid', {})

    def ig_lines(self):
        """New lines of the IG's log since the last call."""
        if not self.ig_log or not os.path.exists(self.ig_log):
            return []
        with open(self.ig_log, 'r', encoding='utf-8', errors='replace') as f:
            f.seek(self.log_pos)
            text = f.read()
            self.log_pos = f.tell()
        return [ln for ln in text.splitlines() if 'LogAzosIG' in ln]

    def events_since(self, n0):
        return self.ws.events[n0:]

    def shot(self, name, timeout=40.0):
        """A picture from the IG (it serves <shots>/request.txt when the tiles in view are loaded)."""
        if not self.shots:
            return None
        path = os.path.join(self.shots, name + '.png')
        if os.path.exists(path):
            os.remove(path)
        with open(os.path.join(self.shots, 'request.txt'), 'w', encoding='utf-8') as f:
            f.write(name)
        ok = self.wait(lambda: os.path.exists(path) and os.path.getsize(path) > 0, timeout, step=0.2)
        self.pump(0.5)
        return path if ok else None

    def result(self, name, ok, detail):
        self.results.append((name, ok, detail))
        print('%s  %s\n      %s' % ('PASS' if ok else 'FAIL', name, detail), flush=True)

    # ---- building blocks -----------------------------------------------------------------------
    def go(self, lat, lon, elev, name, start=None, timeout=90.0):
        """A new location (and an optional start command there); waits for the start check."""
        e0 = len(self.ws.events)
        self.ig_lines()
        t0 = time.time()
        self.cmd('geo origin %.7f %.7f %.1f %s' % (lat, lon, elev, name), 0.3)
        if start:
            self.cmd(start, 0.3)
        self.cmd('sim resume', 0.1)
        return self.settle(e0, t0, timeout)

    def settle(self, e0, t0, timeout=90.0):
        """Wait until the start check is over and the picture is shown; what happened."""
        # the check's own events end it: "start spot clear", "was not checked", "found no clear spot"
        # (a move is followed by the check of the new spot)
        def over():
            return any(('start spot clear' in t) or ('was not checked' in t) or ('found no clear spot' in t) for t in self.events_since(e0))
        self.wait(over, timeout)
        self.fresh()
        self.wait(lambda: not self.solid().get('spot', {}).get('pending', True), 10.0)
        self.pump(1.5)
        ev = self.events_since(e0)
        moved = [t for t in ev if 'Start spot' in t and 'moved' in t]
        clear = [t for t in ev if 'start spot clear' in t]
        notc = [t for t in ev if 'was not checked' in t or 'found no clear spot' in t]
        lines = self.ig_lines()
        why = [ln.split('LogAzosIG: ')[-1] for ln in lines if 'Start check' in ln or 'Scenery loaded' in ln]
        return {'t': time.time() - t0, 'moved': moved, 'clear': clear, 'not': notc, 'ig': why, 'lines': lines,
                'agl': self.st.get('ig', {}).get('hot', {}).get('agl'), 'n': self.v.get('sim.pos_n'), 'e': self.v.get('sim.pos_e')}

    def lowest_skids(self, lines):
        """Lowest skids above the drawn terrain in the IG's 10 s reports (m; None when none)."""
        best = None
        for ln in lines:
            m = re.search(r'Solid: lowest skids (-?[\d.]+) m above the drawn terrain', ln)
            if m:
                best = float(m.group(1)) if best is None else min(best, float(m.group(1)))
        return best

    def lowest_drawn(self, lines):
        """Lowest skids above the drawn terrain as the IG drew the ownship (m; None when none)."""
        best = None
        for ln in lines:
            m = re.search(r'drawn never lower than (-?[\d.]+) m', ln)
            if m:
                best = float(m.group(1)) if best is None else min(best, float(m.group(1)))
        return best

    def under_roof(self, lines):
        """Frames the IG saw a building's roof straight above the ownship (its 10 s reports)."""
        n = 0
        for ln in lines:
            m = re.search(r'(\d+) frames under a roof', ln)
            if m:
                n += int(m.group(1))
        return n

    def fly(self, seconds, stop=None):
        """Fly on for a while (or until stop()); the lowest skids height from the simulator's status
        (4 Hz: coarse, the IG's own numbers come from its log) and whether the flight ended."""
        low = None
        end = time.time() + seconds
        while time.time() < end:
            self.pump(0.05)
            agl = self.st.get('ig', {}).get('hot', {}).get('agl')
            if isinstance(agl, (int, float)):
                low = agl - SKIDS_M if low is None else min(low, agl - SKIDS_M)
            if self.st.get('crashed') or (stop is not None and stop()):
                break
        self.pump(0.6)
        return low

    # ---- the trials ----------------------------------------------------------------------------
    def start_spots(self):
        """(c) The start is always in the clear."""
        cases = [
            ('KLAX reference point (kept location of the user: in the terminal area)', 33.9425010, -118.4079970, 38.1, 'KLAX', None),
            ('KLAX runway 7L end', 33.935556, -118.422089, 38.1, 'KLAX RWY 7L', 'start ground hdg=83'),
            ('KLAX runway 25R end', 33.939881, -118.379794, 38.1, 'KLAX RWY 25R', 'start ground hdg=263'),
            ('KLAX runway 7R end', 33.933659, -118.419074, 38.1, 'KLAX RWY 7R', 'start ground hdg=83'),
            ('KLAX runway 25L end', 33.937371, -118.3827, 38.1, 'KLAX RWY 25L', 'start ground hdg=263'),
            ('KLAX runway 6R end', 33.94682, -118.434693, 38.1, 'KLAX RWY 6R', 'start ground hdg=83'),
            ('KLAX runway 24L end', 33.95047, -118.399063, 38.1, 'KLAX RWY 24L', 'start ground hdg=263'),
            ('KLAX runway 6L end', 33.949119, -118.431187, 38.1, 'KLAX RWY 6L', 'start ground hdg=83'),
            ('KLAX runway 24R end', 33.952112, -118.401954, 38.1, 'KLAX RWY 24R', 'start ground hdg=263'),
            ('KSEA reference point', 47.447943, -122.310276, 132.0, 'KSEA', None),
            ('a map point inside the KLAX terminal area (the reference point as a point, no airport)', 33.9427900, -118.4079970, 38.1, 'PT 33.9428 -118.4080', 'start ground hdg=0'),
            ('a map point inside a building (SoFi Stadium, Inglewood)', 33.95345, -118.33915, 30.0, 'PT 33.9535 -118.3392', 'start ground hdg=0'),
            ('a city-centre heliport on a roof (Cedars-Sinai Medical Center, Los Angeles)', 34.0750, -118.3803, 80.0, 'PT 34.0750 -118.3803', 'start ground hdg=0'),
            ('a map point in a street canyon (downtown Los Angeles, Figueroa at 7th)', 34.04905, -118.26030, 80.0, 'PT 34.0491 -118.2603', 'start ground hdg=0'),
        ]
        for name, lat, lon, elev, tag, start in cases:
            r = self.go(lat, lon, elev, tag, start)
            # after the check: standing on the drawn surface, nothing touching, the simulation running
            self.pump(3.0)
            agl = self.st.get('ig', {}).get('hot', {}).get('agl')
            skids = None if agl is None else agl - SKIDS_M
            spot = [t for t in self.events_since(0)[-40:] if t.startswith('Start spot ') and 'reference point' in t]
            ok = (bool(r['clear']) or bool(r['moved'])) and not r['not'] and not self.st.get('crashed') and skids is not None and abs(skids) < 0.6 \
                and self.solid().get('contacts', 0) == 0
            what = 'moved: %s' % r['moved'][-1] if r['moved'] else 'clear where it is'
            self.result('start: ' + name, ok, '%s; picture after %.1f s; aircraft at n %.0f e %.0f of the origin; skids %s m above the drawn terrain; contacts %s%s'
                        % (what, r['t'], r['n'] or 0, r['e'] or 0, 'n/a' if skids is None else '%.2f' % skids, self.solid().get('contacts'),
                           ('; airport spot: ' + spot[-1]) if spot and 'KLAX' in tag or 'KSEA' in tag and spot else ''))

    def buildings(self):
        """(a) Buildings are solid."""
        # KLAX: from the south-east corner of the terminal area fly at Terminal 7 / the parking structures
        # SoFi Stadium (Inglewood): a building 300 m across, flown at from the west and from above
        r = self.go(33.95345, -118.33915, 30.0, 'PT SoFi Stadium', None)
        runs = [
            ('nose first at 20 m/s, 20 m up, into the stadium wall from 400 m west of its middle', 'start air n=0 e=-400 hdg=90 height=20 speed=20', 60.0),
            ('the same at 60 m/s (1 m a frame at 60 fps, 3 m at 20 fps)', 'start air n=0 e=-500 hdg=90 height=20 speed=60', 40.0),
            ('descending onto the roof at 3 m/s from 120 m over the middle', 'start air n=0 e=0 hdg=0 height=120 speed=0 vs=-3', 80.0),
        ]
        for name, start, limit in runs:
            e0 = len(self.ws.events)
            self.ig_lines()
            self.cmd(start, 0.3)
            self.cmd('sim resume', 0.1)
            self.settle(e0, time.time())
            self.wait(lambda: self.solid().get('armed'), 6.0)
            if 'descending' in name:
                self.cmd('in 0 0 0.2 0', 0.1)  # lever down: a steady descent
            t0 = time.time()
            self.fly(limit)
            dt = time.time() - t0
            reason = self.st.get('crash_reason', '')
            hit = [t for t in self.events_since(e0) if 'COLLISION' in t]
            self.pump(11.0)  # the IG's 10 s report covers the end of the flight
            lines = self.ig_lines()
            rep = [ln.split('LogAzosIG: ')[-1] for ln in lines if 'hull segment' in ln]
            roof = self.under_roof(lines)
            # a wall that was flown through would show as many frames under a roof before the contact
            ok = bool(self.st.get('crashed')) and 'with a building' in reason and roof <= 3
            self.result('building: ' + name, ok, 'after %.1f s at n %.0f e %.0f: crashed %s, reason "%s"; %s; IG: %s; %d frames with a roof above the aircraft'
                        % (dt, self.v.get('sim.pos_n') or 0, self.v.get('sim.pos_e') or 0, self.st.get('crashed'), reason,
                           hit[-1] if hit else 'no COLLISION event', rep[-1] if rep else 'no contact logged', roof))
            self.cmd('in 0 0 0 0', 0.1)
            if self.st.get('crashed'):
                self.crash_screen(runs.index((name, start, limit)), lines)

    def crash_screen(self, k, lines):
        """5: the crash screen is up with the simulator's reason, and each way out of it works."""
        self.pump(1.5)
        lines = lines + self.ig_lines()
        screen = [ln.split('LogAzosIG: ')[-1] for ln in lines if 'Crash screen:' in ln]
        here = (self.v.get('sim.pos_n') or 0.0, self.v.get('sim.pos_e') or 0.0)
        pic = self.shot('ig-crash-screen-%d' % k) if self.shots else None
        e0 = len(self.ws.events)
        t0 = time.time()
        if k == 0:
            way = 'Fly again from here ("ig menu select")'
            self.cmd('ig menu select', 0.2)
        elif k == 1:
            way = 'Fly again from the start location ("ig menu down", "ig menu select")'
            self.cmd('ig menu down', 0.4)
            self.cmd('ig menu select', 0.2)
        else:
            way = "the ground station's reset (\"sim reset ground\")"
            self.cmd('sim reset ground', 0.2)
        gone = self.wait(lambda: not self.st.get('crashed'), 6.0)
        r = self.settle(e0, t0)
        self.pump(1.0)
        closed = [ln for ln in r['lines'] + self.ig_lines() if 'Crash over' in ln]
        n, e = self.v.get('sim.pos_n') or 0.0, self.v.get('sim.pos_e') or 0.0
        d_here = math.hypot(n - here[0], e - here[1])
        agl = self.st.get('ig', {}).get('hot', {}).get('agl')
        ok = bool(screen) and gone and not self.st.get('crashed') and not self.st.get('paused')
        if k == 0:
            ok = ok and d_here < 400.0  # at the place of the crash, or the nearest clear spot to it
        self.result('crash screen: ' + way, ok, 'IG: %s; crashed state left: %s after %.1f s; then %.0f m from the place of the crash (n %.0f e %.0f), %s, AGL %s; %s%s'
                    % (screen[-1] if screen else 'no crash screen logged', gone, r['t'], d_here, n, e,
                       ('moved: ' + r['moved'][-1]) if r['moved'] else 'start spot clear', agl,
                       'IG closed the screen' if closed else 'IG did not log the screen closing', ('; picture ' + pic) if pic else ''))

    def ground(self):
        """(b) The aircraft cannot get below the drawn surface."""
        trials = [
            # name, location (lat, lon, elev, tag), start, stick (lon lat coll ped), speed factor, seconds
            ('steep dive at speed onto flat ground (KSEA, 60 m/s forward and 20 m/s down, lever down)', (47.4638, -122.308, 132.0, 'KSEA RWY 16L'),
             'start air height=150 speed=60 vs=-20 hdg=180', 'in 0.3 0 0 0', 1.0, 30.0),
            ('the same at 4 x simulation speed', (47.4638, -122.308, 132.0, 'KSEA RWY 16L'),
             'start air height=150 speed=60 vs=-20 hdg=180', 'in 0.3 0 0 0', 4.0, 20.0),
            ('into a valley wall at 60 m/s (Lauterbrunnen, no terrain grid in the simulator: the ground is all the IG\'s)', (46.5936, 7.9086, 800.0, 'PT Lauterbrunnen'),
             'start air height=150 speed=60 hdg=270', 'in 0 0 0.55 0', 1.0, 60.0),
            ('the same at 4 x simulation speed', (46.5936, 7.9086, 800.0, 'PT Lauterbrunnen'),
             'start air height=150 speed=60 hdg=270', 'in 0 0 0.55 0', 4.0, 30.0),
            ('along a steep slope, 40 m/s, 30 m up (Yosemite Valley, north wall)', (37.7300, -119.6000, 1220.0, 'PT Yosemite'),
             'start air height=30 speed=40 hdg=20', 'in 0 0 0.5 0', 1.0, 60.0),
            ('onto water (Santa Monica Bay, descending at 3 m/s)', (33.9500, -118.5500, 0.0, 'PT Santa Monica Bay'),
             'start air height=40 speed=0 vs=-3', 'in 0 0 0.25 0', 1.0, 60.0),
        ]
        for name, loc, start, stick, speed, seconds in trials:
            self.cmd('sim speed 1', 0.1)
            self.go(loc[0], loc[1], loc[2], loc[3], None)
            e0 = len(self.ws.events)
            self.ig_lines()
            self.cmd(start, 0.3)
            self.cmd('sim resume', 0.1)
            self.settle(e0, time.time())
            self.wait(lambda: self.solid().get('armed'), 6.0)
            self.cmd('sim speed %g' % speed, 0.1)
            self.cmd(stick, 0.1)
            low = self.fly(seconds)
            self.cmd('in 0 0 0 0', 0.1)
            self.cmd('sim speed 1', 0.1)
            self.pump(11.0)  # the IG's 10 s report covers the end of the flight
            lines = self.ig_lines()
            ig_low = self.lowest_skids(lines)
            drawn = self.lowest_drawn(lines)
            reason = self.st.get('crash_reason', '')
            corr = self.st.get('ig', {}).get('ground', {})
            down = bool(self.st.get('crashed')) or self.v.get('sim.wow') == 1.0
            # the flight ends at the surface, and in the picture the aircraft is never under it: the
            # simulator's ground follows the IG's with a delay of some frames (its position can be
            # inside a steep wall for that long), and the IG draws the ownship on its terrain then
            ok = down and drawn is not None and drawn > -0.3
            self.result('ground: ' + name, ok, 'drawn never lower than %s m above the terrain; the simulator\'s position lowest %s m (IG, every frame while it ran); ended: %s "%s"; ground correction %.1f m'
                        % ('n/a' if drawn is None else '%.2f' % drawn, 'n/a' if ig_low is None else '%.2f' % ig_low,
                           'crashed' if self.st.get('crashed') else ('on the ground' if self.v.get('sim.wow') else 'flying'), reason, corr.get('corr', 0.0)))

    def hole(self):
        """(b) Scenery that failed to load: the IG finds no terrain for a while (its test request
        "hole <seconds>"), draws a flat ground at the simulator's height and says so; the aircraft
        lands on it and is not under anything when the terrain comes back."""
        if not self.shots:
            return
        self.go(47.4638, -122.308, 132.0, 'KSEA RWY 16L', None)
        e0 = len(self.ws.events)
        self.cmd('start air height=25 speed=0', 0.3)
        self.cmd('sim resume', 0.1)
        self.settle(e0, time.time())
        self.ig_lines()
        with open(os.path.join(self.shots, 'request.txt'), 'w', encoding='utf-8') as f:
            f.write('hole 40')
        self.pump(5.0)
        hot = self.st.get('ig', {}).get('hot', {})
        hot_gone = (not hot.get('valid', True)) or (hot.get('age') or 0.0) > 1.0
        pic = self.shot('ig-scenery-not-loaded', 20.0)
        self.cmd('in 0 0 0.2 0', 0.1)  # lever down: onto the flat ground
        self.fly(22.0, stop=lambda: self.v.get('sim.wow') == 1.0)
        landed = self.v.get('sim.wow') == 1.0 and not self.st.get('crashed')
        self.cmd('in 0 0 0 0', 0.1)
        self.wait(lambda: self.st.get('ig', {}).get('hot', {}).get('valid'), 40.0)
        self.pump(12.0)
        lines = self.ig_lines()
        flat = [ln.split('LogAzosIG: ')[-1] for ln in lines if 'flat ground at the simulator' in ln]
        back = [ln for ln in lines if 'loaded again' in ln]
        low = self.lowest_skids(lines)
        agl = self.st.get('ig', {}).get('hot', {}).get('agl')
        ok = bool(flat) and bool(back) and hot_gone and landed and not self.st.get('crashed') and low is not None and low > -1.0
        self.result('ground: no terrain loaded under the aircraft for 40 s (tiles that failed to load), landing meanwhile', ok,
                    'IG: %s; terrain answers stopped: %s; landed on the flat ground: %s; terrain back: %s; afterwards lowest skids %s m above the drawn terrain, AGL %s, crashed %s%s'
                    % (flat[-1] if flat else 'no flat ground logged', hot_gone, landed, bool(back), 'n/a' if low is None else '%.2f' % low, agl,
                       self.st.get('crashed'), ('; picture ' + pic) if pic else ''))

    def pause_resume(self):
        """(b) Paused and resumed in a descent: nothing jumps."""
        self.go(47.4638, -122.308, 132.0, 'KSEA RWY 16L', None)
        e0 = len(self.ws.events)
        self.cmd('start air height=60 speed=20 hdg=180 vs=-3', 0.3)
        self.cmd('sim resume', 0.1)
        self.settle(e0, time.time())
        self.cmd('in 0 0 0.3 0', 0.1)
        worst = 0.0
        for _ in range(5):
            self.pump(1.0)
            a0 = self.v.get('sim.alt')
            self.cmd('sim pause', 1.0)
            a1 = self.v.get('sim.alt')
            self.cmd('sim resume', 0.3)
            a2 = self.v.get('sim.alt')
            if None not in (a0, a1, a2):
                worst = max(worst, abs(a2 - a1))
        low = self.fly(30.0, stop=lambda: self.v.get('sim.wow') == 1.0)
        self.pump(11.0)
        ig_low = self.lowest_skids(self.ig_lines())
        self.cmd('in 0 0 0 0', 0.1)
        self.result('ground: paused and resumed five times in a descent', worst < 3.0 and ig_low is not None and ig_low > -1.0,
                    'largest altitude change across a pause %.2f m; lowest skids %s m above the drawn terrain; ended %s "%s"'
                    % (worst, 'n/a' if ig_low is None else '%.2f' % ig_low, 'crashed' if self.st.get('crashed') else 'on the ground',
                       self.st.get('crash_reason', '')))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--ws', default='127.0.0.1:8154', help='simulator WebSocket host:port')
    ap.add_argument('--ig-log', default='', help="the IG's log file (AzosIG.log)")
    ap.add_argument('--shots', default='', help="the IG's -AzosShotDir: pictures of the crash screen are asked for")
    ap.add_argument('--only', default='', help='comma-separated: starts, buildings, ground, hole, pause')
    a = ap.parse_args()
    t = Trials(a.ws, a.ig_log, a.shots)
    if not t.wait(lambda: t.ws.schema is not None and t.ws.status is not None, 5.0):
        print('no status from the simulator at %s' % a.ws)
        return 2
    if not t.solid().get('ig'):
        print('the simulator is not connected to an IG with solid scenery (status.ig.solid.ig): start the Unreal IG on the Cesium world')
        return 2
    only = [x for x in a.only.split(',') if x]
    try:
        if not only or 'starts' in only:
            t.start_spots()
        if not only or 'buildings' in only:
            t.buildings()
        if not only or 'ground' in only:
            t.ground()
        if not only or 'hole' in only:
            t.hole()
        if not only or 'pause' in only:
            t.pause_resume()
    finally:
        try:
            t.cmd('sim speed 1', 0.1)
            t.cmd('in 0 0 0 0', 0.1)
        except OSError:
            pass
    bad = [r for r in t.results if not r[1]]
    print('%d trials, %d failed' % (len(t.results), len(bad)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
