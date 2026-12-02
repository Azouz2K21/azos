#!/usr/bin/env python3
"""Mock CIGI 3.3 image generator for the simulator's IG link (docs/icd/cigi-ig.md).

It decodes every host message with its own decoder (written from the CIGI 3.3 ICD, independent
of sim/cigi.c), answers each with a Start of Frame and answers HAT/HOT requests from a synthetic
terrain. Two modes:

  serve   python tools/mock_cigi_ig.py --port 47101
          Stand-in IG: prints what arrives once a second. Start the simulator with
          --ig 127.0.0.1:47101 (or send "ig connect 127.0.0.1:47101").

  check   python tools/mock_cigi_ig.py --check --ws 127.0.0.1:8100 --port 47101
          Closed loop against a running simulator: connects the link through the simulator's
          WebSocket, compares positions, attitudes, rates and moving parts with the simulator's
          own signals, the view and light commands, the HOT round trip and the failure reports.
          Exit status 0 when every check passes.

Standard library only (Python 3.9). Test equipment, not airborne software.
"""
import argparse
import base64
import json
import math
import os
import re
import select
import socket
import struct
import sys
import time

# ---- CIGI 3.3 decoding ------------------------------------------------------------------------

MAGIC = 0x8000
# id: (name, size, struct body after the 2-byte header)
LAYOUT = {
    1: ('ig_ctrl', 24, 'BbBBHIIII'),
    2: ('entity', 48, 'HBBBBHHfffddd'),
    4: ('component', 32, 'HHBB6I'),
    6: ('artpart', 32, 'HBBH6f'),
    8: ('rate', 32, 'HBBH6f'),
    9: ('celestial', 16, 'BBB3xIf'),
    10: ('atmos', 32, 'BB6fI'),
    12: ('weather', 56, 'HBBBB12f'),
    16: ('view_ctrl', 32, 'HBBH6f'),
    21: ('view_def', 32, 'HBBBB6f'),
    24: ('hot_req', 32, 'HBBHddd'),
    101: ('sof', 24, 'BbBBHIIII'),
    102: ('hot_resp', 16, 'HB3xd'),
    103: ('hot_xresp', 40, 'HB3xddIffI'),
}


def bit(v, n, width=1):
    return (v >> n) & ((1 << width) - 1)


def _fields(name, f):
    """Named fields of one packet from the unpacked tuple f."""
    if name in ('ig_ctrl', 'sof'):
        major, db, flags, _r, magic, a, ts, b, _r2 = f
        d = {'major': major, 'database': db, 'mode': bit(flags, 0, 2), 'ts_valid': bit(flags, 2), 'minor': bit(flags, 4, 4),
             'magic': magic, 'timestamp': ts}
        if name == 'ig_ctrl':
            d.update(host_frame=a, last_ig_frame=b, extrapolation=bit(flags, 3))
        else:
            d.update(ig_frame=a, last_host_frame=b, erm=bit(flags, 3), status=_r)
        return d
    if name == 'entity':
        eid, f1, f2, alpha, _r, etype, parent, roll, pitch, yaw, lat, lon, alt = f
        return {'id': eid, 'state': bit(f1, 0, 2), 'attach': bit(f1, 2), 'collision': bit(f1, 3), 'clamp': bit(f1, 5, 2),
                'extrapolation': bit(f2, 4), 'alpha': alpha, 'type': etype, 'parent': parent,
                'roll': roll, 'pitch': pitch, 'yaw': yaw, 'lat': lat, 'lon': lon, 'alt': alt}
    if name == 'component':
        cid, inst, cls, state = f[:4]
        return {'id': cid, 'instance': inst, 'class': cls & 0x3F, 'state': state, 'data': list(f[4:])}
    if name == 'artpart':
        eid, part, flags, _r, x, y, z, roll, pitch, yaw = f
        en = {k: bit(flags, i) for i, k in enumerate(('part', 'x', 'y', 'z', 'roll', 'pitch', 'yaw'))}
        return {'entity': eid, 'part': part, 'en': en, 'x': x, 'y': y, 'z': z, 'roll': roll, 'pitch': pitch, 'yaw': yaw}
    if name == 'rate':
        eid, part, flags, _r, x, y, z, roll, pitch, yaw = f
        return {'entity': eid, 'part': part, 'apply_to_part': bit(flags, 0), 'local': bit(flags, 1),
                'x': x, 'y': y, 'z': z, 'roll': roll, 'pitch': pitch, 'yaw': yaw}
    if name == 'celestial':
        hour, minute, flags, date, stars = f
        return {'hour': hour, 'minute': minute, 'flags': flags, 'date': date, 'stars': stars}
    if name == 'atmos':
        flags, hum, temp, vis, wh, wv, wdir, press, _r = f
        return {'enable': bit(flags, 0), 'humidity': hum, 'temp': temp, 'vis': vis, 'wind': wh, 'wind_v': wv,
                'wind_dir': wdir, 'pressure': press}
    if name == 'weather':
        rid, layer, hum, f1, f2 = f[:5]
        v = f[5:]
        return {'region': rid, 'layer': layer, 'humidity': hum, 'enable': bit(f1, 0), 'cloud_type': bit(f1, 4, 4),
                'scope': bit(f2, 0, 2), 'severity': bit(f2, 2, 3), 'temp': v[0], 'vis': v[1], 'coverage': v[3],
                'base': v[4], 'thickness': v[5], 'transition': v[6], 'wind': v[7], 'wind_dir': v[9], 'pressure': v[10]}
    if name == 'view_ctrl':
        vid, grp, flags, eid, x, y, z, roll, pitch, yaw = f
        return {'view': vid, 'group': grp, 'flags': flags, 'entity': eid, 'x': x, 'y': y, 'z': z, 'roll': roll,
                'pitch': pitch, 'yaw': yaw}
    if name == 'view_def':
        vid, grp, f1, f2, _r, near, far, left, right, top, bottom = f
        return {'view': vid, 'group': grp, 'enables': f1 & 0x3F, 'type': bit(f2, 5, 3), 'near': near, 'far': far,
                'left': left, 'right': right, 'top': top, 'bottom': bottom}
    if name == 'hot_req':
        hid, flags, period, eid, lat, lon, alt = f
        return {'id': hid, 'type': bit(flags, 0, 2), 'coord': bit(flags, 2), 'period': period, 'entity': eid,
                'lat': lat, 'lon': lon, 'alt': alt}
    if name == 'hot_resp':
        hid, flags, h = f
        return {'id': hid, 'valid': bit(flags, 0), 'type': bit(flags, 1), 'lsn': bit(flags, 4, 4), 'height': h}
    if name == 'hot_xresp':
        hid, flags, hat, hot, mat, naz, nel, _r = f
        return {'id': hid, 'valid': bit(flags, 0), 'lsn': bit(flags, 4, 4), 'hat': hat, 'hot': hot}
    return {}


class CigiError(ValueError):
    pass


def decode(msg, first_ids=(1,)):
    """[(name, fields)] of one message; raises CigiError on anything malformed."""
    if len(msg) < 8:
        raise CigiError('message shorter than a packet header')
    if msg[0] not in first_ids:
        raise CigiError('first packet is %d' % msg[0])
    if msg[2] != 3:
        raise CigiError('CIGI major version %d' % msg[2])
    magic_be = struct.unpack_from('>H', msg, 6)[0]
    if magic_be == MAGIC:
        order = '>'
    elif magic_be == 0x0080:
        order = '<'
    else:
        raise CigiError('magic number %04X' % magic_be)
    out = []
    pos = 0
    while pos < len(msg):
        if len(msg) - pos < 2:
            raise CigiError('stray byte at %d' % pos)
        pid, size = msg[pos], msg[pos + 1]
        if size < 2:
            raise CigiError('packet size %d at %d' % (size, pos))
        if pos + size > len(msg):
            raise CigiError('packet %d at %d runs past the end' % (pid, pos))
        if pid in LAYOUT:
            name, want, fmt = LAYOUT[pid]
            if size != want:
                raise CigiError('packet %d has size %d, ICD says %d' % (pid, size, want))
            out.append((name, _fields(name, struct.unpack_from(order + 'BB' + fmt, msg, pos)[2:])))
        else:
            out.append(('unknown%d' % pid, {}))
        pos += size
    return out


def sof_packet(ig_frame, last_host_frame, timestamp, order='>'):
    flags = 1 | (1 << 2) | (3 << 4)  # operate, timestamp valid, minor version 3
    return struct.pack(order + 'BBBbBBHIIII', 101, 24, 3, 0, 0, flags, MAGIC, ig_frame & 0xFFFFFFFF, timestamp & 0xFFFFFFFF,
                       last_host_frame & 0xFFFFFFFF, 0)


def hot_resp_packet(hot_id, valid, height, lsn):
    flags = (1 if valid else 0) | (1 << 1) | ((lsn & 0xF) << 4)  # response type HOT
    return struct.pack('>BBHB3xd', 102, 16, hot_id, flags, height)


# ---- geodesy (a port of groundstation/js/geo.js) ---------------------------------------------

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
WGS84_E2 = WGS84_F * (2 - WGS84_F)


def gaussian_radius(lat):
    s = math.sin(math.radians(lat))
    w = 1 - WGS84_E2 * s * s
    m = WGS84_A * (1 - WGS84_E2) / w ** 1.5
    n = WGS84_A / math.sqrt(w)
    return math.sqrt(m * n)


def to_geo(o, n, e):
    """o = (lat, lon); north and east (m) to (lat, lon) deg."""
    R = gaussian_radius(o[0])
    d = math.hypot(n, e)
    if d < 1e-6:
        return o[0], o[1]
    brg = math.atan2(e, n)
    ang = d / R
    p1 = math.radians(o[0])
    p2 = math.asin(math.sin(p1) * math.cos(ang) + math.cos(p1) * math.sin(ang) * math.cos(brg))
    l2 = math.radians(o[1]) + math.atan2(math.sin(brg) * math.sin(ang) * math.cos(p1), math.cos(ang) - math.sin(p1) * math.sin(p2))
    return math.degrees(p2), ((math.degrees(l2) + 540) % 360) - 180


def to_local(o, lat, lon):
    R = gaussian_radius(o[0])
    p1, p2 = math.radians(o[0]), math.radians(lat)
    dl = math.radians(lon - o[1])
    c = math.sin(p1) * math.sin(p2) + math.cos(p1) * math.cos(p2) * math.cos(dl)
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-12:
        return 0.0, 0.0
    brg = math.atan2(math.sin(dl) * math.cos(p2), math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl))
    return ang * R * math.cos(brg), ang * R * math.sin(brg)


def bearing(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(((lon2 - lon1 + 540) % 360) - 180)
    return math.degrees(math.atan2(math.sin(dl) * math.cos(p2), math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)))


def convergence(o, n, e):
    """True bearing of grid north at (n, e), deg: true heading = grid heading + this."""
    a = to_geo(o, n, e)
    b = to_geo(o, n + 100.0, e)
    return bearing(a[0], a[1], b[0], b[1])


def terrain_msl(lat, lon):
    """Synthetic terrain the mock IG answers with, m above mean sea level."""
    return 20.0 + 10.0 * math.sin(math.radians(lat) * 2000.0) + 5.0 * math.cos(math.radians(lon) * 3000.0)


def wrap180(a):
    return ((a + 180.0) % 360.0) - 180.0


# ---- the mock IG ------------------------------------------------------------------------------

class MockIG:
    def __init__(self, port, bind='127.0.0.1'):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind, port))
        self.sock.setblocking(False)
        self.host = None          # address the host sends from (answers go there)
        self.ig_frame = 0
        self.answer = True        # answer with Start of Frame (False simulates a dead IG)
        self.last = {}            # name -> fields of the latest packet of each kind
        self.parts = {}           # part id -> latest Articulated Part Control
        self.part_rates = {}      # part id -> latest Rate Control on a part
        self.components = {}      # (class, id) -> latest Component Control
        self.frames = []          # (receive time, host frame, timestamp, entity, ownship rate)
        self.n_msgs = 0
        self.errors = []
        self.hot_answered = 0

    def poll(self, timeout=0.0):
        r, _, _ = select.select([self.sock], [], [], timeout)
        while r:
            try:
                data, addr = self.sock.recvfrom(4096)
            except (BlockingIOError, ConnectionResetError):
                break
            self.handle(data, addr)
            r, _, _ = select.select([self.sock], [], [], 0)

    def handle(self, data, addr):
        now = time.time()
        self.host = addr
        self.n_msgs += 1
        try:
            pk = decode(data, first_ids=(1,))
        except CigiError as e:
            self.errors.append(str(e))
            return
        igc = None
        entity = None
        own_rate = None
        hots = []
        for name, f in pk:
            self.last[name] = f
            if name == 'ig_ctrl':
                igc = f
            elif name == 'entity':
                entity = f
            elif name == 'artpart':
                self.parts[f['part']] = f
            elif name == 'rate':
                if f['apply_to_part']:
                    self.part_rates[f['part']] = f
                else:
                    own_rate = f
            elif name == 'component':
                self.components[(f['class'], f['id'])] = f
            elif name == 'hot_req':
                hots.append(f)
        if igc is None:
            self.errors.append('message without IG Control')
            return
        self.frames.append((now, igc['host_frame'], igc['timestamp'], entity, own_rate))
        if len(self.frames) > 2000:
            del self.frames[:1000]
        if not self.answer:
            return
        out = sof_packet(self.ig_frame, igc['host_frame'], int(now * 1e5))
        for h in hots:
            if h['coord'] == 0 and h['type'] in (0, 1):
                t = terrain_msl(h['lat'], h['lon'])
                height = t if h['type'] == 1 else h['alt'] - t
                out += hot_resp_packet(h['id'], True, height, igc['host_frame'])
                self.hot_answered += 1
        self.ig_frame += 1
        self.sock.sendto(out, addr)

    def send_raw(self, data):
        if self.host is not None:
            self.sock.sendto(data, self.host)


# ---- a minimal WebSocket client for the simulator ---------------------------------------------

class WsClient:
    def __init__(self, hostport):
        host, port = hostport.rsplit(':', 1)
        self.port = int(port)  # the simulator's web server
        self.s = socket.create_connection((host, int(port)), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        req = ('GET /ws HTTP/1.1\r\nHost: %s\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
               'Sec-WebSocket-Key: %s\r\nSec-WebSocket-Version: 13\r\n\r\n' % (hostport, key))
        self.s.sendall(req.encode())
        resp = b''
        while b'\r\n\r\n' not in resp:
            chunk = self.s.recv(4096)
            if not chunk:
                raise ConnectionError('simulator closed the WebSocket handshake')
            resp += chunk
        head, self.buf = resp.split(b'\r\n\r\n', 1)
        if b' 101 ' not in head.split(b'\r\n')[0]:
            raise ConnectionError('WebSocket upgrade refused: %r' % head[:80])
        self.s.setblocking(False)
        self.schema = None
        self.values = {}
        self.status = None
        self.events = []

    def send(self, text):
        data = text.encode()
        mask = os.urandom(4)
        n = len(data)
        head = bytes([0x81])
        if n < 126:
            head += bytes([0x80 | n])
        elif n < 65536:
            head += bytes([0x80 | 126]) + struct.pack('>H', n)
        else:
            head += bytes([0x80 | 127]) + struct.pack('>Q', n)
        body = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
        self.s.setblocking(True)
        self.s.sendall(head + mask + body)
        self.s.setblocking(False)

    def poll(self):
        while True:
            try:
                chunk = self.s.recv(65536)
            except (BlockingIOError, socket.timeout):
                break
            if not chunk:
                raise ConnectionError('simulator closed the WebSocket')
            self.buf += chunk
        while len(self.buf) >= 2:
            b0, b1 = self.buf[0], self.buf[1]
            n = b1 & 0x7F
            p = 2
            if n == 126:
                if len(self.buf) < 4:
                    return
                n = struct.unpack_from('>H', self.buf, 2)[0]
                p = 4
            elif n == 127:
                if len(self.buf) < 10:
                    return
                n = struct.unpack_from('>Q', self.buf, 2)[0]
                p = 10
            if len(self.buf) < p + n:
                return
            payload = self.buf[p:p + n]
            self.buf = self.buf[p + n:]
            if (b0 & 0x0F) == 1:
                self._message(payload.decode('utf-8', 'replace'))

    def _message(self, text):
        try:
            m = json.loads(text)
        except ValueError:
            return
        t = m.get('type')
        if t == 'schema':
            self.schema = [s['name'] for s in m['signals']]
        elif t == 'frame' and self.schema:
            self.values = dict(zip(self.schema, m['v']))
            self.values['_t'] = m['t']
        elif t == 'status':
            self.status = m
        elif t == 'event':
            self.events.append(m.get('text', ''))


# ---- closed-loop check ------------------------------------------------------------------------

STROKE = 0.045          # main servo stroke, m (ICD: servo x = stroke x actuator command)
TAIL_STROKE = 0.030
FWD_ARM, AFT_ARM, SIDE_ARM = 0.25, 0.125, 0.2165
CYCLIC_DEG, COLL_DEG, PEDAL_M = 12.0, 20.0, 0.08
OMEGA0 = 41.5
TR_GEAR = 9.07  # = IG_TR_GEAR_RATIO (params/sim_ig.ini), kept equal by tools/check_rules.py
PART = {'hub': 1, 'blade1': 2, 'swash': 6, 'servo_fwd': 7, 'tr_hub': 11, 'tr_blades': 12, 'cyclic': 13,
        'collective': 14, 'pedals': 15, 'skids': 16, 'search': 17}


class Check:
    def __init__(self, ig, ws, verbose):
        self.ig, self.ws, self.verbose = ig, ws, verbose
        self.results = []

    def pump(self, seconds):
        end = time.time() + seconds
        while True:
            left = end - time.time()
            self.ig.poll(timeout=max(0.0, min(0.01, left)))
            self.ws.poll()
            if left <= 0:
                break

    def wait(self, cond, timeout, step=0.05):
        end = time.time() + timeout
        while time.time() < end:
            self.pump(step)
            if cond():
                return True
        return False

    def ok(self, name, passed, detail=''):
        self.results.append((name, bool(passed), detail))
        print('  %s %s%s' % ('ok  ' if passed else 'FAIL', name, ('  [' + detail + ']') if detail else ''))

    def event_seen(self, pattern, since):
        rx = re.compile(pattern)
        for t in self.ws.events[since:]:
            m = rx.search(t)
            if m:
                return m
        return None

    def cmd(self, text, settle=0.3):
        self.ws.send(text)
        self.pump(settle)

    def run(self, origin, port):
        ig, ws = self.ig, self.ws
        if not self.wait(lambda: ws.schema is not None and ws.values and ws.status is not None, 5.0):
            self.ok('simulator WebSocket streams schema, frames and status', False)
            return
        self.cmd('ig off')
        self.cmd('sim reset ground', 1.0)
        self.cmd('sim pause', 0.5)
        alt_before = ws.values.get('sim.alt')
        self.cmd('sim resume')
        e0 = len(ws.events)
        self.cmd('ig origin %.6f %.6f %.2f' % origin)
        self.cmd('ig connect 127.0.0.1:%d' % port, 0.1)
        got = self.wait(lambda: ig.n_msgs > 10 and ws.status and ws.status.get('ig', {}).get('connected'), 3.0)
        self.ok('link comes up on "ig connect" and the simulator sees the IG answering', got,
                'event: %s' % (self.event_seen(r'IG link: IG answering.*', e0).group(0) if self.event_seen(r'IG answering', e0) else 'none'))

        # frame rate and timestamps
        n0, t0 = ig.n_msgs, time.time()
        self.pump(3.0)
        rate = (ig.n_msgs - n0) / (time.time() - t0)
        self.ok('host frames at 60 Hz', 57.0 <= rate <= 63.0, '%.1f Hz' % rate)
        fr = ig.frames[-120:]
        seq = all(b[1] == a[1] + 1 for a, b in zip(fr, fr[1:]))
        dts = [(b[2] - a[2]) * 1e-5 for a, b in zip(fr, fr[1:])]
        self.ok('host frame numbers consecutive, timestamps advance with simulation time', seq and min(dts) > 0,
                'dt %.4f..%.4f s' % (min(dts), max(dts)))
        self.ok('no malformed host messages', not ig.errors, '; '.join(ig.errors[:3]))
        st = ws.status.get('ig', {})
        self.ok('simulator reports the IG frame rate and latency', 55.0 <= st.get('fps', 0) <= 65.0 and st.get('latency_ms', 1e9) < 50.0,
                'fps %.1f, latency %.1f ms' % (st.get('fps', 0), st.get('latency_ms', -1)))

        # ground contact does not change with the IG's terrain
        self.cmd('sim pause', 0.5)
        alt_after = ws.values.get('sim.alt')
        tm = terrain_msl(ig.last['entity']['lat'], ig.last['entity']['lon'])
        self.ok('HOT does not move the aircraft (ground contact unchanged)', alt_before is not None and abs(alt_after - alt_before) < 1e-3,
                'sim.alt %.3f before, %.3f with IG terrain at %.1f m MSL' % (alt_before or 0, alt_after or 0, tm))

        # paused hover: positions, attitudes, parts against the simulator's signals
        self.cmd('sim reset hover', 0.5)
        self.cmd('in 0.25 -0.5 0.6 0.1', 0.2)
        self.cmd('sim resume', 1.5)
        self.cmd('sim pause', 0.8)
        v = ws.values
        e = ig.last['entity']
        lat, lon = to_geo(origin[:2], v['sim.pos_n'], v['sim.pos_e'])
        n_ig, e_ig = to_local(origin[:2], e['lat'], e['lon'])
        dpos = math.hypot(n_ig - v['sim.pos_n'], e_ig - v['sim.pos_e'])
        self.ok('entity latitude/longitude = geo.js(sim north, east)', dpos < 0.05,
                'n %.2f e %.2f: %.4f m apart; lat err %.2e lon err %.2e deg' % (v['sim.pos_n'], v['sim.pos_e'], dpos,
                                                                              e['lat'] - lat, e['lon'] - lon))
        dalt = e['alt'] - (origin[2] + v['sim.alt'])
        self.ok('entity altitude = origin elevation + sim altitude (MSL)', abs(dalt) < 0.01, 'alt %.3f, err %.4f m' % (e['alt'], dalt))
        gam = convergence(origin[:2], v['sim.pos_n'], v['sim.pos_e'])
        dyaw = wrap180(e['yaw'] - (v['sim.psi'] + gam))
        self.ok('entity yaw = sim heading + grid convergence', abs(dyaw) < 0.01,
                'yaw %.4f, psi %.4f, convergence %.5f, err %.5f deg' % (e['yaw'], v['sim.psi'], gam, dyaw))
        datt = max(abs(e['pitch'] - v['sim.theta']), abs(e['roll'] - v['sim.phi']))
        self.ok('entity pitch and roll = sim attitude', datt < 0.005, 'err %.5f deg' % datt)
        r = ig.frames[-1][4]
        self.ok('rates are zero while paused', r is not None and max(abs(r[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')) == 0.0
                and ig.part_rates.get(PART['hub'], {}).get('yaw', 1) == 0.0)

        hub = ig.parts[PART['hub']]['yaw']
        worst = 0.0
        for k in range(4):
            p = ig.parts[PART['blade1'] + k]
            psi = math.radians(hub + 90.0 * k)
            want = v['sim.coll_deg'] - v['sim.lon_deg'] * math.sin(psi) - v['sim.lat_deg'] * math.cos(psi)
            worst = max(worst, abs(p['roll'] - want))
        self.ok('blade feathering = coll - lon sin(psi) - lat cos(psi)', worst < 0.01, 'worst %.5f deg' % worst)
        act = [v['sim.act_fwd'], v['sim.act_left'], v['sim.act_right'], v['sim.act_tail']]
        derr = max(abs(ig.parts[PART['servo_fwd'] + i]['x'] - (TAIL_STROKE if i == 3 else STROKE) * act[i]) for i in range(4))
        self.ok('servo extensions = stroke x actuator command', derr < 1e-5, 'worst %.2e m' % derr)
        zf, zl, zr = (STROKE * a for a in act[:3])
        sx = (zf - 0.5 * (zl + zr)) / (FWD_ARM + AFT_ARM)
        sy = (zr - zl) / (2 * SIDE_ARM)
        sw = ig.parts[PART['swash']]
        rise = 0.5 * (zl + zr) + sx * AFT_ARM
        zerr = abs(-sw['z'] - rise)
        aerr = max(abs(sw['pitch'] - math.degrees(math.atan(sx))), abs(sw['roll'] + math.degrees(math.atan(sy))))
        self.ok('swashplate = plane through the servo points', zerr < 1e-6 and aerr < 1e-3,
                'rise %.4f m (err %.1e), pitch %.3f, roll %.3f deg (err %.1e)' % (-sw['z'], zerr, sw['pitch'], sw['roll'], aerr))
        c, l, pd = ig.parts[PART['cyclic']], ig.parts[PART['collective']], ig.parts[PART['pedals']]
        cerr = max(abs(c['pitch'] - 0.25 * CYCLIC_DEG), abs(c['roll'] + 0.5 * CYCLIC_DEG), abs(l['pitch'] - 0.6 * COLL_DEG),
                   abs(pd['x'] - 0.1 * PEDAL_M))
        self.ok('cockpit controls follow "in 0.25 -0.5 0.6 0.1"', cerr < 1e-4,
                'cyclic %.2f/%.2f deg, collective %.2f deg, pedals %.4f m' % (c['pitch'], c['roll'], l['pitch'], pd['x']))
        self.ok('tail rotor blade pitch = sim tail pitch', abs(ig.parts[PART['tr_blades']]['roll'] - v['sim.tr_deg']) < 1e-3,
                '%.3f deg' % ig.parts[PART['tr_blades']]['roll'])

        # far from the origin, where the grid convergence matters (start while paused: exact values)
        self.cmd('start air n=30000 e=-45000 hdg=270 height=300 speed=40', 0.6)
        v = ws.values
        e = ig.last['entity']
        n_ig, e_ig = to_local(origin[:2], e['lat'], e['lon'])
        lat, lon = to_geo(origin[:2], v['sim.pos_n'], v['sim.pos_e'])
        dpos = math.hypot(n_ig - v['sim.pos_n'], e_ig - v['sim.pos_e'])
        gam = convergence(origin[:2], v['sim.pos_n'], v['sim.pos_e'])
        dyaw = wrap180(e['yaw'] - (v['sim.psi'] + gam))
        self.ok('54 km from the origin: position and heading with grid convergence', dpos < 0.05 and abs(dyaw) < 0.01
                and abs(e['alt'] - (origin[2] + v['sim.alt'])) < 0.01,
                'n %.1f e %.1f: %.4f m apart (lat err %.1e deg); psi %.3f + convergence %.4f, yaw err %.5f deg' %
                (v['sim.pos_n'], v['sim.pos_e'], dpos, e['lat'] - lat, v['sim.psi'], gam, dyaw))
        self.cmd('sim reset hover', 0.6)

        # HOT under the aircraft (paused, so the request position is the entity position)
        self.pump(0.6)
        e = ig.last['entity']
        st = ws.status['ig']['hot']
        want = terrain_msl(e['lat'], e['lon'])
        self.ok('HOT under the aircraft: simulator status = mock terrain', st['valid'] and abs(st['msl'] - want) < 0.006,
                'status %.2f m MSL, terrain %.3f; local %.2f, agl %.2f' % (st['msl'], want, st['local'], st['agl']))
        self.ok('HOT local and AGL', abs(st['local'] - (want - origin[2])) < 0.006 and abs(st['agl'] - (e['alt'] - want)) < 0.011,
                'local %.2f (want %.2f), agl %.2f (want %.2f)' % (st['local'], want - origin[2], st['agl'], e['alt'] - want))
        e0 = len(ws.events)
        self.cmd('hot 500 -250', 0.1)
        self.wait(lambda: self.event_seen(r'IG terrain at n 500 e -250', e0), 2.0)
        m = self.event_seen(r'IG terrain at n 500 e -250: (-?[\d.]+) m above the origin \((-?[\d.]+) m MSL\)', e0)
        plat, plon = to_geo(origin[:2], 500.0, -250.0)
        want = terrain_msl(plat, plon)
        self.ok('"hot 500 -250" answered from the IG terrain at that point', m is not None and abs(float(m.group(2)) - want) < 0.051,
                (m.group(0) if m else 'no event') + '; terrain %.2f' % want)
        e0 = len(ws.events)
        self.cmd('hot', 0.3)
        m = self.event_seen(r'IG terrain under the aircraft: (-?[\d.]+) m MSL', e0)
        self.ok('"hot" reports the terrain under the aircraft', m is not None and abs(float(m.group(1)) - terrain_msl(e['lat'], e['lon'])) < 0.051,
                m.group(0) if m else 'no event')

        # rates while running
        self.cmd('sim resume', 1.0)
        v = ws.values
        hr = ig.part_rates.get(PART['hub'], {}).get('yaw', 0.0)
        want = v['sim.nr'] / 100.0 * OMEGA0 * 180.0 / math.pi
        self.ok('rotor hub yaw rate = Nr x 41.5 rad/s', abs(hr - want) < 0.01 * want, '%.1f deg/s, sim Nr %.2f %%' % (hr, v['sim.nr']))
        tr = ig.part_rates.get(PART['tr_hub'], {}).get('yaw', 0.0)
        self.ok('fenestron yaw rate = hub rate x %g' % TR_GEAR, abs(tr - hr * TR_GEAR) < 0.01 * tr + 1e-6, '%.0f deg/s' % tr)

        # extrapolation: position change over 1 s = mean rate x timestamp difference
        self.cmd('sim reset cruise', 0.5)
        self.cmd('in 0 0 0.5 0', 0.1)
        self.pump(1.5)
        fr = [f for f in ig.frames[-80:] if f[3] is not None and f[4] is not None]
        a, b = fr[-61], fr[-1]
        dt = (b[2] - a[2]) * 1e-5
        dn, de = to_local((a[3]['lat'], a[3]['lon']), b[3]['lat'], b[3]['lon'])
        span = fr[-61:]
        vn = sum(f[4]['x'] for f in span[1:]) / 60.0
        ve = sum(f[4]['y'] for f in span[1:]) / 60.0
        vd = sum(f[4]['z'] for f in span[1:]) / 60.0
        dh = b[3]['alt'] - a[3]['alt']
        err = math.sqrt((dn - vn * dt) ** 2 + (de - ve * dt) ** 2 + (dh + vd * dt) ** 2)
        self.ok('entity motion over 60 frames = Rate Control velocity x timestamp difference', err < 0.02 * math.hypot(dn, de) + 0.05,
                'moved %.2f m in %.3f s, mismatch %.3f m' % (math.hypot(dn, de), dt, err))

        # view and light commands
        def comp(cls, cid):
            return ig.components.get((cls, cid), {})
        for name, mode in (('cockpit', 0), ('tower', 3), ('orbit', 2), ('chase', 1)):
            self.cmd('ig view ' + name, 0.1)
            got = self.wait(lambda: comp(1, 1).get('state') == mode, 1.0)
            self.ok('"ig view %s" -> View Mode component %d' % (name, mode), got)
        self.cmd('ig light search on', 0.1)
        got = self.wait(lambda: comp(0, 4).get('state') == 1, 1.0)
        self.cmd('ig light search auto', 0.3)
        self.ok('"ig light search on" -> searchlight component on', got)
        org = comp(13, 1)
        if org:
            olat = struct.unpack('>d', struct.pack('>II', org['data'][0], org['data'][1]))[0]
            olon = struct.unpack('>d', struct.pack('>II', org['data'][2], org['data'][3]))[0]
            oel = struct.unpack('>f', struct.pack('>I', org['data'][4]))[0]
        else:
            olat = olon = oel = float('nan')
        self.ok('System Origin component carries the geodetic origin', abs(olat - origin[0]) < 1e-9 and abs(olon - origin[1]) < 1e-9
                and abs(oel - origin[2]) < 1e-3, '%.6f %.6f %.2f' % (olat, olon, oel))
        got = self.wait(lambda: comp(13, 3).get('state') == 1, 1.5)
        web = comp(13, 3)
        self.ok('System web server component carries the simulator HTTP port', got and web['data'][0] == ws.port,
                'port %s' % (web['data'][0] if web else 'none'))
        before = comp(1, 2).get('data', [None])[0]
        self.cmd('ig glance', 0.1)
        got = self.wait(lambda: before is not None and comp(1, 2).get('data', [before])[0] == before + 1, 0.5)
        vc = ig.last.get('view_ctrl', {})
        self.ok('"ig glance" -> Glance component count + 1 at once; View Control has the resting look', got
                and abs(vc.get('pitch', 0.0) + 12.0) < 1e-4, 'count %s -> %s, pitch %s'
                % (before, comp(1, 2).get('data', [None])[0], vc.get('pitch')))
        wx = ig.last.get('weather')
        self.ok('weather and celestial packets arrive', wx is not None and 'celestial' in ig.last and 'atmos' in ig.last,
                'celestial %02d:%02d UTC date %s' % (ig.last['celestial']['hour'], ig.last['celestial']['minute'],
                                                     ig.last['celestial']['date']) if 'celestial' in ig.last else '')

        # failure reports
        e0 = len(ws.events)
        ig.send_raw(b'\x65\x18\x03')
        ig.send_raw(struct.pack('>BBBbBBHIIII', 1, 24, 3, 0, 0, 0, MAGIC, 0, 0, 0, 0))
        ig.send_raw(sof_packet(1, 0, 0) + hot_resp_packet(99, True, 1.0, 0))
        ig.send_raw(sof_packet(1, 0, 0)[:-1] + b'')
        ig.send_raw(sof_packet(1, 0, 0) + b'\x66\x10\x00')
        self.pump(0.5)
        for pat, what in ((r'malformed message from the IG \(message ends inside a packet', 'short message'),
                          (r'does not start with Start of Frame', 'IG Control from the IG'),
                          (r'HOT response for unknown request 99', 'unknown HOT id'),
                          (r'malformed packet in a message from the IG', 'truncated packet')):
            m = self.event_seen(pat, e0)
            self.ok('reported: %s' % what, m is not None, m.string if m else '')
        e0 = len(ws.events)
        ig.answer = False
        t_quiet = time.time()
        got = self.wait(lambda: self.event_seen(r'no Start of Frame from the IG', e0) and not ws.status['ig']['connected'], 3.0)
        self.ok('IG silent for 1 s -> reported and shown disconnected', got, 'after %.2f s' % (time.time() - t_quiet))
        ig.answer = True
        got = self.wait(lambda: ws.status['ig']['connected'], 2.0)
        self.ok('IG answers again -> connected', got)
        self.cmd('ig off', 0.3)
        n0 = ig.n_msgs
        self.pump(0.5)
        self.ok('"ig off" stops the frames', ig.n_msgs == n0, '%d frames after off' % (ig.n_msgs - n0))
        self.cmd('in 0 0 0 0')
        self.cmd('sim resume')


def serve(ig):
    t_print = time.time() + 1.0
    n0 = 0
    while True:
        ig.poll(timeout=0.05)
        if time.time() >= t_print:
            e = ig.last.get('entity')
            st = ('%5.1f Hz  lat %.6f lon %.6f alt %.1f  hdg %.1f  pitch %.1f roll %.1f' %
                  (ig.n_msgs - n0, e['lat'], e['lon'], e['alt'], e['yaw'], e['pitch'], e['roll'])) if e else 'waiting for the host'
            vm = ig.components.get((1, 1), {}).get('state')
            print('%s  view %s  HOT answers %d  errors %d' % (st, vm, ig.hot_answered, len(ig.errors)), flush=True)
            n0 = ig.n_msgs
            t_print += 1.0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', type=int, default=47101, help='UDP port the mock IG listens on')
    ap.add_argument('--bind', default='127.0.0.1')
    ap.add_argument('--check', action='store_true', help='closed-loop check against a running simulator')
    ap.add_argument('--ws', default='127.0.0.1:8100', help='simulator WebSocket host:port (check mode)')
    ap.add_argument('--origin', default='52.3105,4.7683,-3', help='lat,lon,elev used in check mode (default EHAM)')
    ap.add_argument('-v', '--verbose', action='store_true')
    a = ap.parse_args()
    ig = MockIG(a.port, a.bind)
    if not a.check:
        print('mock IG on UDP %s:%d (CIGI 3.3); start the simulator with --ig %s:%d' % (a.bind, a.port, a.bind, a.port))
        try:
            serve(ig)
        except KeyboardInterrupt:
            return 0
    origin = tuple(float(x) for x in a.origin.split(','))
    ws = WsClient(a.ws)
    print('closed-loop check: simulator %s, mock IG on UDP %d, origin %s' % (a.ws, a.port, a.origin))
    c = Check(ig, ws, a.verbose)
    try:
        c.run(origin, a.port)
    finally:
        try:
            ws.send('ig off')
            ws.send('sim resume')
        except OSError:
            pass
    failed = [r for r in c.results if not r[1]]
    print('%d checks, %d failed' % (len(c.results), len(failed)))
    return 1 if failed or not c.results else 0


if __name__ == '__main__':
    sys.exit(main())
