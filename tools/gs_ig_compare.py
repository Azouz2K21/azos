#!/usr/bin/env python3
"""Compare what the ground station receives with what goes out to the IG (docs/design/gs-ig-sync.md)."""
import argparse
import base64
import json
import math
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import mock_cigi_ig as mock  # noqa: E402  (the decoder, the mock IG and the WebSocket client)

EXE = os.path.join(REPO, 'build', 'azos_sitl.exe' if sys.platform == 'win32' else 'azos_sitl')
COMP_SIM_STATE = (13, 2)      # System class, Simulation state (docs/icd/cigi-ig.md)
COMP_WEB = (13, 3)            # System class, Web server
STATE_MENU_OPEN, STATE_MENU_AVAIL = 1, 4
REQ_QUIT = 6
TICK_S = 1e-5                 # CIGI timestamp tick (10 us)
FRAME_S = 1.0 / 30.0          # ground station frame period (ST_FRAME_HZ)


def rest_height():
    """HELI_REST_HEIGHT from the parameter database (the zero of sim.agl), m."""
    path = os.path.join(REPO, 'params', 'sim_heli.ini')
    sec = None
    with open(path, encoding='utf-8') as f:
        for line in f:
            s = line.strip()
            if s.startswith('['):
                sec = s.strip('[]')
            elif sec == 'HELI_REST_HEIGHT' and s.startswith('value'):
                return float(s.split('=', 1)[1])
    raise SystemExit('HELI_REST_HEIGHT not found in %s' % path)


class RecIG(mock.MockIG):
    """The mock IG, recording every host message with the address it came from."""

    def __init__(self, port):
        super().__init__(port)
        self.rec = []            # (receive time, host addr, ig_ctrl timestamp, entity, own rate, sim state comp)
        self.hosts = {}          # addr -> messages

    def handle(self, data, addr):
        n0 = len(self.frames)
        super().handle(data, addr)
        self.hosts[addr] = self.hosts.get(addr, 0) + 1
        if len(self.frames) > n0:
            now, _hf, ts, ent, rate = self.frames[-1]
            self.rec.append((now, addr, ts, ent, rate, self.components.get(COMP_SIM_STATE)))
            del self.rec[:-20000]


class Sim:
    """One simulator of this tool: its process, log and WebSocket."""

    def __init__(self, exe, port, work, name):
        self.port = port
        self.dir = os.path.join(work, name)
        os.makedirs(os.path.join(self.dir, 'nvm'), exist_ok=True)
        self.log = open(os.path.join(self.dir, 'sim.log'), 'w', encoding='utf-8')
        cmd = [exe, '--port', str(port), '--nvm', os.path.join(self.dir, 'nvm'), '--no-pad', '--no-camera',
               '--no-vision', '--tile-usage', os.path.join(self.dir, 'tiles.json')]
        self.proc = subprocess.Popen(cmd, cwd=REPO, stdout=self.log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        self.ws = None
        self.frames = []         # (receive time, sim time, values)
        end = time.time() + 20.0
        while time.time() < end and self.ws is None:
            if self.proc.poll() is not None:
                raise RuntimeError('simulator on port %d stopped (log %s)' % (port, self.log.name))
            try:
                self.ws = mock.WsClient('127.0.0.1:%d' % port)
            except OSError:
                time.sleep(0.2)
        if self.ws is None:
            raise RuntimeError('simulator on port %d does not answer' % port)

    def poll(self):
        n = len(self.ws.values)
        t_before = self.ws.values.get('_t')
        self.ws.poll()
        v = self.ws.values
        if v and (n == 0 or v.get('_t') != t_before or not self.frames):
            self.frames.append((time.time(), v.get('_t'), dict(v)))
            del self.frames[:-20000]

    def send(self, text):
        self.ws.send(text)

    def status(self):
        return self.ws.status or {}

    def stop(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.log.close()


class Run:
    def __init__(self, a):
        self.a = a
        self.results = []
        self.work = tempfile.mkdtemp(prefix='gs_ig_compare_')
        self.ig = RecIG(a.ig_port)
        self.ig.terrain_offset = a.ridge
        self.sims = []
        self.rest = rest_height()

    # ---- plumbing

    def sim(self, port, name):
        s = Sim(self.a.exe, port, self.work, name)
        self.sims.append(s)
        return s

    def pump(self, seconds):
        end = time.time() + seconds
        while True:
            left = end - time.time()
            self.ig.poll(timeout=max(0.0, min(0.005, left)))
            for s in self.sims:
                s.poll()
            if left <= 0:
                break

    def wait(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.05)
            if cond():
                return True
        return False

    def ok(self, check, name, passed, detail=''):
        self.results.append({'check': check, 'name': name, 'passed': bool(passed), 'detail': detail})
        print('  %s %s%s' % ('ok  ' if passed else 'FAIL', name, ('  [' + detail + ']') if detail else ''), flush=True)

    def origin(self, s):
        o = s.status().get('ig', {}).get('origin') or {}
        return o.get('lat'), o.get('lon'), o.get('elev')

    def connect(self, s):
        s.send('ig connect 127.0.0.1:%d' % self.a.ig_port)
        return self.wait(lambda: s.status().get('ig', {}).get('connected'), 5.0)

    def close(self):
        for s in self.sims:
            s.stop()
        self.ig.sock.close()
        shutil.rmtree(self.work, ignore_errors=True)

    # ---- the comparison of a recording

    def compare(self, s, t0):
        """Each CIGI ownship message after t0 against the ground station's frames at the same sim time."""
        lat0, lon0, elev0 = self.origin(s)
        fr = [f for f in s.frames if f[0] >= t0 - 1.0 and f[1] is not None]
        msgs = [r for r in self.ig.rec if r[0] >= t0 and r[3] is not None and r[1][1] == self.ig.host[1]]
        # IG clock minus GS clock from frames that arrived together; on one clock, compared at their own sim time
        diffs = []
        j = 0
        for (ta, _addr, ts, _e, _r, _st) in msgs:
            while j + 1 < len(fr) and fr[j + 1][0] <= ta:
                j += 1
            if fr and abs(fr[j][0] - ta) < 0.004:
                diffs.append(ts * TICK_S - fr[j][1])
        diffs.sort()
        off = diffs[len(diffs) // 2] if diffs else 0.0
        shift = 0.0 if abs(off) < FRAME_S else off
        worst = {'pos': 0.0, 'alt': 0.0, 'att': 0.0, 'yaw': 0.0, 'gam': 0.0, 'agl': 0.0, 'gnd': 0.0}
        n = 0
        j = 0
        for (_ta, _addr, ts, ent, _rate, _st) in msgs:
            t = ts * TICK_S - shift
            while j + 1 < len(fr) and fr[j + 1][1] <= t:
                j += 1
            if j + 1 >= len(fr) or fr[j][1] > t:
                continue
            (_wa, sta, va), (_wb, stb, vb) = fr[j], fr[j + 1]
            if stb - sta > 0.1:
                continue
            k = (t - sta) / (stb - sta) if stb > sta else 0.0
            g = lambda key: va[key] + (vb[key] - va[key]) * k  # noqa: E731
            gn, ge, galt = g('sim.pos_n'), g('sim.pos_e'), g('sim.alt')
            psi = va['sim.psi'] + mock.wrap180(vb['sim.psi'] - va['sim.psi']) * k
            n_ig, e_ig = mock.to_local((lat0, lon0), ent['lat'], ent['lon'])
            worst['pos'] = max(worst['pos'], math.hypot(n_ig - gn, e_ig - ge))
            worst['alt'] = max(worst['alt'], abs(ent['alt'] - (elev0 + galt)))
            worst['att'] = max(worst['att'], abs(ent['pitch'] - g('sim.theta')), abs(mock.wrap180(ent['roll'] - g('sim.phi'))))
            gam = mock.convergence((lat0, lon0), gn, ge)
            worst['gam'] = max(worst['gam'], abs(gam))
            worst['yaw'] = max(worst['yaw'], abs(mock.wrap180(ent['yaw'] - (psi + gam))))
            ig_ground = mock.terrain_msl(ent['lat'], ent['lon']) + self.ig.terrain_offset
            worst['agl'] = max(worst['agl'], abs(ent['alt'] - ig_ground - (g('sim.agl') + self.rest)))
            if 'sim.ground' in va:
                worst['gnd'] = max(worst['gnd'], abs(elev0 + g('sim.ground') - ig_ground))
            n += 1
        return n, worst, off

    # ---- the checks

    def check_flight(self, s):
        c = 'flight'
        print('flight: cruise 450 km from the geo origin, two turns, the IG terrain %.0f m above the simulator\'s' % self.a.ridge)
        if not self.connect(s):
            self.ok(c, 'the link comes up', False)
            return
        s.send('start air n=-250000 e=380000 height=300 speed=50 hdg=60')
        self.pump(1.0)
        for b in ('btn ap_alt', 'btn ap_hdg', 'btn ap_spd'):
            s.send(b)
        self.pump(6.0)          # the ground follows the IG's (snap at the first answer, then 60 m/s in the air)
        t0 = time.time()
        s.send('sel hdg 150')
        self.pump(12.0)
        s.send('sel hdg 20')
        self.pump(12.0)
        n, w, off = self.compare(s, t0)
        self.ok(c, 'ownship messages compared', n > 1000, '%d messages' % n)
        self.ok(c, 'position: IG entity = geo.js(sim north, east)', w['pos'] < 0.2, 'worst %.2f m' % w['pos'])
        self.ok(c, 'altitude: IG entity = origin elevation + sim.alt (MSL)', w['alt'] < 0.5, 'worst %.2f m' % w['alt'])
        self.ok(c, 'pitch and roll: IG entity = sim attitude', w['att'] < 0.5, 'worst %.3f deg' % w['att'])
        self.ok(c, 'heading: IG yaw = sim.psi + grid convergence (true heading)', w['yaw'] < 0.5,
                'worst %.3f deg; the convergence reaches %.2f deg here: a map drawn with sim.psi is that far off' %
                (w['yaw'], w['gam']))
        self.ok(c, 'time: the IG\'s timestamp = the ground station\'s sim time', abs(off) < FRAME_S,
                'IG minus GS %.3f s (frames sent together differ by less than a frame period, %.3f s)' % (off, FRAME_S))
        self.ok(c, 'height above the ground: the IG\'s = the simulator\'s (sim.agl)', w['agl'] < 3.0, 'worst %.2f m' % w['agl'])
        has_ground = any('sim.ground' in f[2] for f in s.frames[-5:])
        self.ok(c, 'the ground station is given the simulator\'s ground (sim.ground) to draw the same height',
                has_ground and w['gnd'] < 3.0, ('worst %.2f m from the IG\'s terrain' % w['gnd']) if has_ground else 'no sim.ground signal')
        web = self.ig.components.get(COMP_WEB, {}).get('data', [0] * 6)
        self.ok(c, 'the IG is told which simulator it shows (web server component: port, PID)',
                web[0] == s.port and web[1] == s.proc.pid, 'port %d, PID %d (simulator %d, PID %d)' % (web[0], web[1], s.port, s.proc.pid))

    def check_silence(self, s):
        c = 'silence'
        print('silence: the IG stops answering for 3 s in flight')
        lat0, lon0, elev0 = self.origin(s)

        def ground_err():
            v = s.ws.values
            e = self.ig.last.get('entity')
            if not v or not e:
                return float('nan')
            ground = v['sim.alt'] - v['sim.agl'] - self.rest   # m above the origin
            return elev0 + ground - (mock.terrain_msl(e['lat'], e['lon']) + self.ig.terrain_offset)

        self.pump(2.0)
        before = abs(ground_err())
        self.ig.answer = False
        worst = 0.0
        end = time.time() + 3.0
        while time.time() < end:
            self.pump(0.1)
            worst = max(worst, abs(ground_err()))
        self.ig.answer = True
        self.wait(lambda: s.status().get('ig', {}).get('connected'), 3.0)
        self.ok(c, 'the simulator\'s ground stays the IG\'s while the IG is silent', worst < 5.0,
                'before %.1f m, worst %.1f m from the IG\'s terrain (the ridge is %.0f m)' % (before, worst, self.a.ridge))

    def check_quit(self, s):
        c = 'quit'
        print('quit: menu open (simulation paused), then the IG quits from its menu')
        ig = self.ig
        ig.solid = True
        ig.state_flags = STATE_MENU_AVAIL
        self.pump(0.5)
        ig.state_flags = STATE_MENU_AVAIL | STATE_MENU_OPEN
        paused = self.wait(lambda: s.status().get('paused'), 3.0)
        self.ok(c, 'the IG\'s menu pauses the simulation', paused)
        by = s.status().get('pause', {}).get('by')
        self.ok(c, 'the status says who paused it', by == 'ig_menu', 'pause.by = %r' % by)
        e0 = len(s.ws.events)
        ig.ask(REQ_QUIT)
        self.pump(0.3)
        ig.answer = False           # the IG goes
        resumed = self.wait(lambda: not s.status().get('paused'), 4.0)
        ev = [t for t in s.ws.events[e0:] if 'IG link' in t]
        self.ok(c, 'the simulation does not stay paused after the IG quits', resumed, '; '.join(ev[:2]))
        ig.answer = True
        ig.state_flags = STATE_MENU_AVAIL
        self.wait(lambda: s.status().get('ig', {}).get('connected'), 3.0)
        self.pump(0.5)
        ig.solid = False

    def check_lost(self, s):
        c = 'lost'
        print('lost: the IG\'s menu is open and the IG falls silent')
        ig = self.ig
        ig.solid = True
        ig.state_flags = STATE_MENU_AVAIL
        if s.status().get('paused'):
            s.send('sim resume')
        self.pump(0.5)
        ig.state_flags = STATE_MENU_AVAIL | STATE_MENU_OPEN
        self.ok(c, 'the IG\'s menu pauses the simulation', self.wait(lambda: s.status().get('paused'), 3.0))
        ig.answer = False
        resumed = self.wait(lambda: not s.status().get('paused'), 12.0)
        self.ok(c, 'the menu\'s pause is given back when the IG is gone', resumed,
                'paused %s after %.0f s of silence' % (s.status().get('paused'), 12.0))
        ig.answer = True
        ig.state_flags = STATE_MENU_AVAIL
        self.wait(lambda: s.status().get('ig', {}).get('connected'), 3.0)
        ig.solid = False
        if s.status().get('paused'):
            s.send('sim resume')
        self.pump(0.5)

    def check_browser(self, s):
        c = 'browser'
        print('browser: the ground station page in headless Edge or Chrome (3D height, map heading, banners)')
        import export_heli_glb as cdp
        exe = cdp.find_chrome(self.a.browser or None)
        dbg = cdp.free_port()
        profile = os.path.abspath(os.path.join(self.work, 'browser'))
        url = 'http://127.0.0.1:%d/' % s.port
        proc = subprocess.Popen([exe, '--headless=new', '--remote-debugging-port=%d' % dbg, '--user-data-dir=' + profile,
                                 '--no-first-run', '--no-default-browser-check', '--disable-extensions',
                                 '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--window-size=1600,1000', url],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        b_sim = None
        try:
            page = None
            end = time.time() + 30.0
            while page is None and time.time() < end:
                self.pump(0.25)
                try:
                    with urllib.request.urlopen('http://127.0.0.1:%d/json/list' % dbg, timeout=2) as r:
                        page = next((t for t in json.load(r) if t.get('type') == 'page' and t.get('url', '').startswith(url)), None)
                except OSError:
                    pass
            if page is None:
                self.ok(c, 'the browser opens the ground station', False, exe)
                return
            ws = cdp.WebSocket(page['webSocketDebuggerUrl'], timeout=30.0)
            ev = ws.evaluate

            def until(js, timeout):
                end = time.time() + timeout
                while time.time() < end:
                    self.pump(0.2)
                    if ev(js):
                        return True
                return False

            up = until("!!(window.gs && gs.scene && gs.scene.ok && gs.store.get('sim.ground') != null)", 30.0)
            self.ok(c, 'the 3D view runs with sim.ground', up)
            if not up:
                return
            s.send('sim pause')       # still values: the drawn pose settles on the last frame
            self.wait(lambda: s.status().get('paused'), 3.0)
            self.pump(0.5)
            t_sim = s.ws.values.get('_t')
            caught = until("Math.abs(gs.store.simT - %r) < 0.002" % t_sim, 20.0)   # a busy computer: the page catches up
            self.pump(0.5)
            # read right after a drawn frame (the view's own callback runs first in it)
            r = ws.call('Runtime.evaluate', awaitPromise=True, returnByValue=True, expression=(
                "new Promise((ok) => requestAnimationFrame(() => requestAnimationFrame(() => {"
                " const sc = gs.scene, hp = sc.heli.position;"
                " ok({ drawn: hp.y - sc._ground(hp.x, hp.z), old: hp.y + sc.groundRef - sc._ground(hp.x, hp.z),"
                " agl: gs.store.get('sim.agl'), gs: sc._ground(hp.x, hp.z),"
                " world: sc.world && sc.world.mode, psi: gs.panels.mission._aircraft().psi }); })))"))
            v = r['result']['value']
            want = v['agl'] + self.rest
            self.ok(c, 'the page shows the simulator\'s last frame (paused)', caught, 'sim time %.3f s' % t_sim)
            self.ok(c, '3D view: drawn height above the drawn ground = the simulator\'s (the IG\'s)',
                    abs(v['drawn'] - want) < 0.05,
                    'drawn %.2f m, simulator %.2f m (%s world, its ground %.1f m); the old rule, ground learned only on the skids, drew %.2f m' %
                    (v['drawn'], want, v['world'], v['gs'], v['old']))
            e = self.ig.last.get('entity') or {}
            d = mock.wrap180(v['psi'] - e.get('yaw', float('nan')))
            self.ok(c, 'mission map: the aircraft symbol points where the IG\'s aircraft does (true heading)', abs(d) < 0.1,
                    'map %.2f deg, IG %.2f deg' % (v['psi'], e.get('yaw', float('nan'))))
            vis = "(() => { const b = document.getElementById('%s'); return b && !b.hidden ? b.textContent.replace(/\\s+/g, ' ').trim() : ''; })()"
            t = ev(vis % 'pause-banner')
            self.ok(c, 'PAUSED banner, and who paused', 'PAUSED' in t and 'ground station' in t, t)
            s.send('sim resume')
            self.ig.solid = True
            self.ig.state_flags = STATE_MENU_AVAIL
            self.pump(0.5)
            self.ig.state_flags = STATE_MENU_AVAIL | STATE_MENU_OPEN
            self.wait(lambda: s.status().get('paused'), 3.0)
            ok = until("document.getElementById('pause-why').textContent.includes(\"IG's menu\")", 3.0)
            self.ok(c, 'PAUSED banner names the IG\'s menu', ok, ev(vis % 'pause-banner'))
            ev("document.getElementById('pause-resume').click()")
            self.ok(c, 'its RESUME button resumes', self.wait(lambda: not s.status().get('paused'), 3.0))
            self.ig.state_flags = STATE_MENU_AVAIL
            self.pump(0.5)
            self.ig.solid = False
            # another simulator takes the IG: this page says so and takes it back
            b_sim = Sim(self.a.exe, self.a.port + 2, self.work, 'c')
            self.sims.append(b_sim)
            self.wait(lambda: b_sim.ws.status is not None, 5.0)
            b_sim.send('ig connect 127.0.0.1:%d' % self.a.ig_port)
            ok = until("!document.getElementById('owner-banner').hidden", 5.0)
            t = ev(vis % 'owner-banner')
            self.ok(c, 'IG taken: the page says which simulator the IG shows', ok and str(b_sim.port) in t, t)
            ev("document.getElementById('owner-take').click()")
            ok = self.wait(lambda: s.status().get('ig', {}).get('owner') and not b_sim.status().get('ig', {}).get('enabled'), 5.0)
            self.ok(c, 'TAKE IT BACK: this simulator feeds the IG again', ok)
            if self.a.shots:
                os.makedirs(self.a.shots, exist_ok=True)
                img = ws.call('Page.captureScreenshot', format='png')
                with open(os.path.join(self.a.shots, 'gs_after.png'), 'wb') as f:
                    f.write(base64.b64decode(img['data']))
        finally:
            proc.terminate()
            try:
                proc.wait(5.0)
            except subprocess.TimeoutExpired:
                proc.kill()
            if b_sim is not None:
                b_sim.stop()
                self.sims.remove(b_sim)

    def check_real_ig(self, s):
        c = 'real_ig'
        print('real_ig: the packaged IG keeps one host while another sends to it')
        if not self.a.ig_exe:
            self.ok(c, 'the packaged IG is given (--ig-exe)', False)
            return
        exe = os.path.join(os.path.dirname(self.a.ig_exe), 'AzosIG', 'Binaries', 'Win64', 'AzosIG.exe')
        exe = exe if os.path.isfile(exe) else self.a.ig_exe
        port = self.a.real_ig_port
        user = os.path.join(self.work, 'iguser')
        proc = subprocess.Popen([exe, 'AzosIG', '-CigiPort=%d' % port, '-RenderOffscreen', '-NoAudio', '-windowed',
                                 '-ResX=640', '-ResY=360', '-unattended', '-userdir=' + user],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        intruder = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.send('ig connect 127.0.0.1:%d' % port)
            up = self.wait(lambda: s.status().get('ig', {}).get('connected'), 180.0)
            self.ok(c, 'the simulator connects to the packaged IG', up)
            if not up:
                return
            self.pump(3.0)
            # a host that ignores the owner port (an older simulator, another computer): IG Control at 60 Hz
            end = time.time() + 5.0
            frame = 0
            while time.time() < end:
                intruder.sendto(struct.pack('>BBBbBBHIIII', 1, 24, 3, 0, 1, 0x30, 0x8000, frame, 0, 0, 0),
                                ('127.0.0.1', port))
                frame += 1
                self.pump(1.0 / 60.0)
            st = s.status().get('ig', {})
            self.ok(c, 'the IG keeps the simulator it shows (the other host ignored)', st.get('connected'),
                    'connected %s, %s frames from the other host' % (st.get('connected'), frame))
            log = os.path.join(user, 'Saved', 'Logs', 'AzosIG.log')
            lines = []
            if os.path.isfile(log):
                with open(log, encoding='utf-8', errors='replace') as f:
                    lines = [ln.strip() for ln in f if 'CIGI: host' in ln and 'ignored' in ln]
            self.ok(c, 'the IG names the ignored host', bool(lines), lines[0].split('LogAzosIG: ')[-1] if lines else 'not in the log')
        finally:
            s.send('ig off')
            intruder.close()
            proc.terminate()
            try:
                proc.wait(15.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    def check_two(self, a_sim):
        c = 'two'
        print('two: a second simulator is pointed at the same IG')
        b_sim = self.sim(self.a.port + 1, 'b')
        if not self.wait(lambda: b_sim.ws.status is not None, 5.0):
            self.ok(c, 'second simulator streams', False)
            return
        b_sim.send('start air height=120 speed=0 hdg=0')
        self.pump(0.5)
        a_addr = self.ig.host
        b_sim.send('ig connect 127.0.0.1:%d' % self.a.ig_port)
        self.pump(2.0)
        t1 = time.time()
        self.pump(2.0)
        recent = [r for r in self.ig.rec if r[0] >= t1]
        hosts = sorted({r[1][1] for r in recent})
        jumps = 0
        for p, q in zip(recent, recent[1:]):
            if p[3] and q[3] and p[1] != q[1]:
                n1, e1 = mock.to_local((p[3]['lat'], p[3]['lon']), q[3]['lat'], q[3]['lon'])
                if math.hypot(n1, e1) > 100.0:
                    jumps += 1
        self.ok(c, 'the IG is fed by one simulator only', len(hosts) == 1,
                'host ports in the last 2 s: %s; %d jumps of more than 100 m between messages' % (hosts, jumps))
        sa = a_sim.status().get('ig', {})
        taken = sa.get('taken_by') or {}
        self.ok(c, 'the simulator that lost the IG closed its link and names the one that has it',
                not sa.get('enabled') and taken.get('port') == b_sim.port,
                'first: link %s, taken_by %s' % ('open' if sa.get('enabled') else 'closed', taken or None))
        b_ok = b_sim.status().get('ig', {}).get('connected')
        self.ok(c, 'the simulator pointed at it last has it', b_ok and (not recent or recent[-1][1] != a_addr))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--exe', default=EXE, help='the simulator to test')
    ap.add_argument('--port', type=int, default=8150, help='HTTP port of the first simulator (the second takes the next)')
    ap.add_argument('--ig-port', type=int, default=47150, help='UDP port of the mock IG')
    ap.add_argument('--ridge', type=float, default=60.0, help='the IG terrain above the mock\'s synthetic one, m')
    ap.add_argument('--only', default='flight,silence,quit,lost,two', help='checks to run, in this order')
    ap.add_argument('--json', default='', help='write the results to this file')
    ap.add_argument('--browser', default='', help='Edge or Chrome for the browser check (default: found)')
    ap.add_argument('--shots', default='', help='folder for a screenshot of the browser check')
    ap.add_argument('--ig-exe', default='', help='packaged IG for the real_ig check (<package>\\Windows\\AzosIG.exe)')
    ap.add_argument('--real-ig-port', type=int, default=47160, help='CIGI port of the packaged IG in the real_ig check')
    a = ap.parse_args()
    a.exe = os.path.abspath(a.exe)
    r = Run(a)
    try:
        s = r.sim(a.port, 'a')
        if not r.wait(lambda: s.ws.schema is not None and s.ws.status is not None, 10.0):
            print('the simulator does not stream')
            return 1
        print('simulator %s on port %d (PID %d), mock IG on UDP %d' % (a.exe, a.port, s.proc.pid, a.ig_port))
        for name in a.only.split(','):
            getattr(r, 'check_' + name.strip())(s)
    finally:
        r.close()
    failed = [x for x in r.results if not x['passed']]
    print('%d comparisons, %d failed' % (len(r.results), len(failed)))
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump({'exe': a.exe, 'results': r.results}, f, indent=1)
    return 1 if failed or not r.results else 0


if __name__ == '__main__':
    sys.exit(main())
