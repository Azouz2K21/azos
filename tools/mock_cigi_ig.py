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
          own signals, the view and light commands, the HOT round trip and the failure reports;
          then, as an IG with solid scenery (docs/icd/cigi-ig.md), the hull's collision detection
          segments, the start check (clear, and a spot moved), contacts with a building and the
          terrain, the crash reason, the crash screen's requests and the skids under the terrain.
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
    22: ('coll_seg_def', 40, 'HBBH6fII'),
    24: ('hot_req', 32, 'HBBHddd'),
    101: ('sof', 24, 'BbBBHIIII'),
    102: ('hot_resp', 16, 'HB3xd'),
    103: ('hot_xresp', 40, 'HB3xddIffI'),
    113: ('coll_seg_notif', 16, 'HBBHIf'),
    116: ('event', 16, 'H3I'),
}

# AZOS identifiers of docs/icd/cigi-ig.md
MAT_TERRAIN, MAT_BUILDING = 1, 2          # Material Mask bits and Material Codes
STATE_SOLID = 32                          # IG state flags, bit 5: contacts reported, start spots checked
STATE_NO_SCENERY = 64                     # bit 6: the scenery has not loaded where the aircraft is
STATE_DEST_DRAWN = 16                     # bit 4: the destination marker is drawn
STATE_OBST_SHIFT = 16                     # bits 16-23: obstacles drawn
OBST_ENTITY_BASE = 1000                   # obstacle slot k is entity 1000 + k (docs/icd/cigi-ig.md, Obstacles)
OBST_SLOTS = 32
DEST_ENTITY = 1100
COMP_OBST_SHAPE = 20                      # Entity class; Instance ID = the obstacle's entity
COMP_SYS_OBST = 9                         # System class: the obstacle set
OBST_SHAPES = ['block', 'cyl', 'wall', 'roof']
EVENT_STATE, EVENT_SPOT = 1, 2
SPOT_CHECKING, SPOT_CLEAR, SPOT_MOVE, SPOT_NONE, SPOT_NOT_CHECKED = range(5)
REQ_FLY_HERE, REQ_FLY_START = 7, 8
# pilot aids: the menu's requests, the System pilot aids component and its flags, the engine switches
REQ_ENG_UP, REQ_ENG_DOWN, REQ_AP_HOVER = 9, 10, 11
COMP_AIDS = 8
AIDS_REQUESTS, AIDS_FCS = 1, 2
AP_BITS = ['ALT', 'HDG', 'SPD', 'NAV', 'HOVER', 'AUTO T/O', 'AUTO LAND', 'FMS']  # the flight computers' AP_* bits
ENG_SW = ['OFF', 'IDLE', 'FLY']
FLAG_GROUND, FLAG_CHECK, FLAG_MOVED, FLAG_SIM_GROUND = 1, 2, 4, 8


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
    if name == 'coll_seg_def':
        eid, seg, flags, _r, x1, y1, z1, x2, y2, z2, mask, _r2 = f
        return {'entity': eid, 'segment': seg, 'enable': bit(flags, 0), 'a': (x1, y1, z1), 'b': (x2, y2, z2), 'mask': mask}
    if name == 'coll_seg_notif':
        eid, seg, flags, contacted, material, dist = f
        return {'entity': eid, 'segment': seg, 'entity_hit': bit(flags, 0), 'contacted': contacted, 'material': material,
                'distance': dist}
    if name == 'event':
        return {'id': f[0], 'data': list(f[1:])}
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


def event_packet(event_id, w1, w2, w3):
    return struct.pack('>BBHIII', 116, 16, event_id, w1 & 0xFFFFFFFF, w2 & 0xFFFFFFFF, w3 & 0xFFFFFFFF)


def float_word(v):
    return struct.unpack('>I', struct.pack('>f', v))[0]


def word_float(w):
    return struct.unpack('>f', struct.pack('>I', w & 0xFFFFFFFF))[0]


def coll_seg_notif_packet(segment, material, distance):
    """Collision Detection Segment Notification: ownship, non-entity (the scenery)."""
    return struct.pack('>BBHBBHIf', 113, 16, 0, segment, 0, 0, material, distance)


def text_of(words):
    """24 characters of a text component: 4 a word, the first in the high byte, to the first zero."""
    raw = struct.pack('>6I', *words)
    return raw.split(b'\0', 1)[0].decode('ascii', 'replace')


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
        self.hot_times = []       # receive times of the ownship's terrain requests
        self.terrain_offset = 0.0  # added to the synthetic terrain, m (a ridge that is not in the simulator)
        # an IG with solid scenery (docs/icd/cigi-ig.md "Solid scenery"): off, the mock answers as before
        self.solid = False
        self.segments = {}        # Segment ID -> latest Collision Detection Segment Definition of the ownship
        self.collision_asked = False  # Collision Detection Enable of the ownship's Entity Control
        self.contact = None       # (segment, material): reported in every message while set
        self.crash_text = {}      # part -> (state, text) of the Crash text components
        self.sim_state = None     # latest Simulation state component
        self.spot_plan = [('clear',)]  # answers to the start checks in turn (the last one stays):
        #                           ('clear',), ('move', north_m, east_m, why), ('none', why), ('silent',)
        self.spot_serial = None   # check being answered
        self.spot_answer = None   # the answer chosen for it
        self.spot_seen = 0        # checks asked by the simulator
        self.request = (0, 0)     # (serial, code) of the IG state event
        self.state_flags = 0      # more IG state flags (STATE_NO_SCENERY)
        self.obst = {}            # entity ID: its last Entity Control (obstacles, destination marker)
        self.obst_shape = {}      # entity ID: its last Obstacle shape component
        self.obst_set = None      # the last Obstacle set component
        self.contact_t = None     # when the first report of the present contact went out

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
            if name == 'entity' and f['id'] != 0:
                if OBST_ENTITY_BASE <= f['id'] < OBST_ENTITY_BASE + OBST_SLOTS or f['id'] == DEST_ENTITY:
                    if f['state'] == 2:   # Destroyed
                        self.obst.pop(f['id'], None)
                        self.obst_shape.pop(f['id'], None)
                    else:
                        self.obst[f['id']] = f
                continue  # (other entities are not the mock's business)
            self.last[name] = f
            if name == 'ig_ctrl':
                igc = f
            elif name == 'entity':
                entity = f
                self.collision_asked = bool(f['collision'])
            elif name == 'coll_seg_def':
                if f['entity'] == 0:
                    self.segments[f['segment']] = f
            elif name == 'artpart':
                self.parts[f['part']] = f
            elif name == 'rate':
                if f['apply_to_part']:
                    self.part_rates[f['part']] = f
                else:
                    own_rate = f
            elif name == 'component' and f['class'] == 0 and f['id'] == COMP_OBST_SHAPE:
                self.obst_shape[f['instance']] = f
            elif name == 'component':
                self.components[(f['class'], f['id'])] = f
                if (f['class'], f['id']) == (13, COMP_SYS_OBST):
                    self.obst_set = f
                if (f['class'], f['id']) == (13, 2):
                    self.sim_state = f
                elif (f['class'], f['id']) == (13, 7):
                    self.crash_text[f['instance']] = (f['state'], text_of(f['data']))
            elif name == 'hot_req':
                hots.append(f)
                if f['id'] == 0:
                    self.hot_times.append(now)
                    del self.hot_times[:-400]
        if igc is None:
            self.errors.append('message without IG Control')
            return
        self.frames.append((now, igc['host_frame'], igc['timestamp'], entity, own_rate))
        if len(self.frames) > 2000:
            del self.frames[:1000]
        if not self.answer:
            return
        out = sof_packet(self.ig_frame, igc['host_frame'], int(now * 1e5))
        if self.solid:
            out += self._solid_packets()
        for h in hots:
            if h['coord'] == 0 and h['type'] in (0, 1):
                t = terrain_msl(h['lat'], h['lon']) + self.terrain_offset
                height = t if h['type'] == 1 else h['alt'] - t
                out += hot_resp_packet(h['id'], True, height, igc['host_frame'])
                self.hot_answered += 1
        self.ig_frame += 1
        self.sock.sendto(out, addr)

    def send_raw(self, data):
        if self.host is not None:
            self.sock.sendto(data, self.host)

    def ask(self, code):
        """A request of the IG to the simulator (crash screen, menu): a new serial."""
        self.request = ((self.request[0] + 1) & 0xFFFF, code)

    def crash_reason(self):
        """(state, text) of the crash text put together from its parts."""
        parts = [self.crash_text[k] for k in sorted(self.crash_text)]
        text = ''
        for _state, t in parts:
            text += t
            if len(t) < 24:
                break
        return (parts[0][0] if parts else 0), text

    def obstacles_drawn(self):
        """{obstacle number: (shape, lat, lon, alt, yaw, half length, half width, height)} of the slots the
        set component counts (a slot beyond the count is no longer used, destroyed or not)."""
        n = self.obst_set['data'][1] if self.obst_set else 0
        out = {}
        for k in range(min(n, OBST_SLOTS)):
            e, c = self.obst.get(OBST_ENTITY_BASE + k), self.obst_shape.get(OBST_ENTITY_BASE + k)
            if e and c:
                out[c['data'][4] & 0xFFFF] = (OBST_SHAPES[c['state']] if c['state'] < 4 else '?', e['lat'], e['lon'], e['alt'],
                                              e['yaw'], word_float(c['data'][0]), word_float(c['data'][1]),
                                              word_float(c['data'][2]))
        return out

    def _solid_packets(self):
        """What an IG with solid scenery adds to its message: its state, the start check answer and
        a contact of the hull."""
        view = self.components.get((1, 1), {}).get('state', 1)  # the host's view, shown
        drawn = self.obstacles_drawn()
        out = event_packet(EVENT_STATE, STATE_SOLID | self.state_flags | (view << 8) | (min(len(drawn), 255) << STATE_OBST_SHIFT) |
                           (STATE_DEST_DRAWN if DEST_ENTITY in self.obst else 0), float_word(0.0),
                           self.request[0] | (self.request[1] << 16))
        st = self.sim_state
        if st is not None:
            serial = st['data'][1]
            if serial != self.spot_serial:
                self.spot_serial = serial
                if st['data'][2] & FLAG_CHECK:
                    plan = self.spot_plan[min(self.spot_seen, len(self.spot_plan) - 1)]
                    self.spot_seen += 1
                    self.spot_answer = plan
                else:
                    self.spot_answer = None
            a = self.spot_answer
            if a is not None and a[0] != 'silent':
                if a[0] == 'clear':
                    w1, n, e = SPOT_CLEAR << 16, 0.0, 0.0
                elif a[0] == 'move':
                    w1, n, e = (SPOT_MOVE << 16) | (a[3] << 24), a[1], a[2]
                else:
                    w1, n, e = (SPOT_NONE << 16) | (a[1] << 24), 0.0, 0.0
                out += event_packet(EVENT_SPOT, (serial & 0xFFFF) | w1, float_word(n), float_word(e))
        if self.contact is not None:
            out += coll_seg_notif_packet(self.contact[0], self.contact[1], 1.0)
            if self.contact_t is None:
                self.contact_t = time.time()
        else:
            self.contact_t = None
        return out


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
        self.n_status = 0  # status messages so far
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
            self.n_status += 1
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

        self.solid_checks(origin)
        self.aids_checks()
        self.obstacle_checks()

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


def _solid_checks(self, origin):
    """As an IG with solid scenery: hull segments, start check, contacts, crash screen, terrain."""
    ig, ws = self.ig, self.ws

    def solid():
        return (ws.status or {}).get('ig', {}).get('solid', {})

    def fresh(n=2):
        """Wait for status messages newer than now (4 Hz): what was read before a command is old."""
        n0 = ws.n_status
        return self.wait(lambda: ws.n_status >= n0 + n, 2.0, step=0.02)

    def wait_spot_done(timeout=4.0):
        fresh()
        return self.wait(lambda: not solid().get('spot', {}).get('pending', True), timeout)

    def wait_armed(timeout=5.0):
        fresh()
        return self.wait(lambda: solid().get('armed') and not ws.status.get('crashed'), timeout)

    # terrain requests at 30 Hz, led by the velocity (the answers are the ground where the aircraft is)
    self.cmd('sim reset cruise', 1.5)
    t1 = time.time()
    n30 = len([t for t in ig.hot_times if t > t1 - 1.0])
    self.ok('terrain under the ownship asked at 30 Hz', 27 <= n30 <= 33, '%d requests in the last second' % n30)
    v = ws.values
    h = ig.last.get('hot_req')
    if h is not None and h['id'] == 0:
        n_ig, e_ig = to_local(origin[:2], h['lat'], h['lon'])
        ahead = (n_ig - v['sim.pos_n']) * math.cos(math.radians(v['sim.psi'])) + (e_ig - v['sim.pos_e']) * math.sin(math.radians(v['sim.psi']))
    else:
        ahead = float('nan')
    self.ok('the terrain request leads the aircraft (about 40 m/s x 20..60 ms, less the telemetry delay)', -2.0 < ahead < 6.0,
            '%.2f m ahead of the last telemetry position' % ahead)

    # the hull as collision detection segments, asked for with the ownship's Collision Detection Enable
    self.wait(lambda: len(ig.segments) >= 33, 2.0)
    seg0 = ig.segments.get(0, {})
    rotor = [s for s in ig.segments.values() if s['mask'] & MAT_TERRAIN]
    ok = (len(ig.segments) == 33 and ig.collision_asked and all(s['enable'] and s['mask'] & MAT_BUILDING for s in ig.segments.values())
          and len(rotor) == 16 and abs(seg0.get('a', (0,))[0] + 5.1) < 1e-5 and abs(seg0.get('b', (0,))[0] - 5.1) < 1e-5
          and abs(seg0.get('a', (0, 0, 0))[2] + 1.5) < 1e-5)
    self.ok('hull: 33 collision detection segments (16 of the main rotor, against terrain and buildings), Collision Detection Enable',
            ok, '%d segments, %d against the terrain, segment 0 %s .. %s' % (len(ig.segments), len(rotor), seg0.get('a'), seg0.get('b')))
    reach = max(max(math.sqrt(sum(c * c for c in s['a'])), math.sqrt(sum(c * c for c in s['b']))) for s in ig.segments.values()) if ig.segments else 0
    self.ok('hull segments within the helicopter (7.5 m of the reference point)', 5.0 < reach < 7.5, 'farthest end %.2f m' % reach)

    # from here the mock is an IG with solid scenery on the simulator's own origin (its terrain is the ground)
    geo0 = (ws.status or {}).get('geo', {})
    lat0, lon0 = 46.5, 7.25  # no airport's reference point: the start is at the origin
    self.cmd('geo origin %.6f %.6f %.1f MOCK' % (lat0, lon0, 20.0), 0.5)
    self.cmd('sim resume', 0.2)
    ig.solid = True
    ig.spot_plan = [('clear',)]
    ig.spot_seen = 0
    self.pump(0.5)
    self.ok('the simulator sees an IG with solid scenery', solid().get('ig') is True and solid().get('collide') is True
            and solid().get('segments') == 33, json.dumps(solid()))

    # start check: after a start the simulation waits for the IG, then goes on
    e0 = len(ws.events)
    self.cmd('sim reset ground', 0.05)
    got_pending = self.wait(lambda: solid().get('spot', {}).get('pending') or self.event_seen(r'start spot clear', e0), 2.0)
    done = wait_spot_done()
    st = ig.sim_state or {'data': [0] * 6}
    self.ok('start check: asked after a start (Simulation state: serial, flags), answered clear, the simulation resumed',
            got_pending and done and self.event_seen(r'IG link: start spot clear', e0) is not None and not ws.status.get('paused')
            and st['data'][1] >= 1 and (st['data'][2] & FLAG_SIM_GROUND), 'serial %d, flags %d, result %s, paused %s'
            % (st['data'][1], st['data'][2], solid().get('spot', {}).get('result'), ws.status.get('paused')))
    self.pump(1.0)
    v = ws.values
    e = ig.last['entity']
    want = terrain_msl(e['lat'], e['lon'])
    gnd = word_float((ig.sim_state or st)['data'][3])
    self.ok("the simulator's ground (Simulation state, Data 4) is the IG's terrain under the aircraft", abs(gnd - want) < 0.3,
            'ground %.2f m MSL, mock terrain %.2f' % (gnd, want))

    # a blocked spot: the IG names a clear one, the simulator starts there and has it checked again
    ig.spot_plan = [('move', 30.0, 40.0, 1), ('clear',)]
    ig.spot_seen = 0
    e0 = len(ws.events)
    self.cmd('start ground_run hdg=75', 0.05)
    self.wait(lambda: self.event_seen(r'Start spot .* moved', e0), 3.0)
    wait_spot_done()
    self.pump(0.6)
    v = ws.values
    m = self.event_seen(r'Start spot in or under a building: aircraft moved 50 m', e0)
    self.ok('start check: a spot in a building is moved 30 m north, 40 m east to the clear spot, same heading, rotor turning',
            m is not None and abs(v['sim.pos_n'] - 30.0) < 0.5 and abs(v['sim.pos_e'] - 40.0) < 0.5 and abs(wrap180(v['sim.psi'] - 75.0)) < 0.5
            and v['sim.nr'] > 90.0 and ig.spot_seen == 2 and abs(solid().get('spot', {}).get('moved', 0) - 50.0) < 0.5,
            'n %.1f e %.1f psi %.1f Nr %.0f %%, %d checks, moved %s m' % (v['sim.pos_n'], v['sim.pos_e'], v['sim.psi'], v['sim.nr'],
                                                                           ig.spot_seen, solid().get('spot', {}).get('moved')))
    st = ig.sim_state or {'data': [0] * 6}
    self.ok('Simulation state: the moved flag and the distance for the IG\'s note', bool(st['data'][2] & FLAG_MOVED)
            and abs(word_float(st['data'][4]) - 50.0) < 0.5, 'flags %d, %.1f m' % (st['data'][2], word_float(st['data'][4])))

    # a contact with a building: nothing while the hull has not been clear for 2 s, then a collision
    ig.spot_plan = [('clear',)]
    self.cmd('sim reset hover', 0.05)
    wait_spot_done()
    ig.contact = (0, MAT_BUILDING)
    self.pump(1.0)
    early = bool(ws.status.get('crashed'))
    ig.contact = None
    armed = wait_armed()
    e0 = len(ws.events)
    ig.contact = (0, MAT_BUILDING)
    # the telemetry frames (30 Hz) show the collision before the status (4 Hz) does
    self.wait(lambda: ws.values.get('obs.collision') == 1.0, 2.0, step=0.002)
    t_crash = time.time() - (ig.contact_t or time.time())
    crashed = self.wait(lambda: ws.status.get('crashed'), 2.0, step=0.01)
    ig.contact = None
    self.pump(0.5)
    kind, text = ig.crash_reason()
    self.ok('contact with a building: ignored at the start, then COLLISION as an obstacle hit', (not early) and armed and crashed
            and ws.status.get('crash_reason') == 'Collision: main rotor with a building'
            and (ws.status.get('obstacles') or {}).get('collided') is True
            and self.event_seen(r'COLLISION: main rotor hit a building', e0) is not None,
            'crash_reason "%s"; %.0f ms from the first report sent to the collision in the telemetry (30 Hz frames)'
            % (ws.status.get('crash_reason'), t_crash * 1000.0))
    self.ok('crash reason to the IG (Crash text components, State 1 = something was hit)', kind == 1
            and text == 'Collision: main rotor with a building' and (ig.sim_state or {}).get('state') == 2, '%d "%s"' % (kind, text))

    # the crash screen's choices come back as requests
    v0 = dict(ws.values)
    ig.ask(REQ_FLY_HERE)
    back = self.wait(lambda: not ws.status.get('crashed'), 3.0)
    wait_spot_done()
    self.pump(0.6)
    v = ws.values
    self.ok('crash screen "Fly again from here": on the ground at the place of the crash, rotor turning, not crashed',
            back and abs(v['sim.pos_n'] - v0['sim.pos_n']) < 1.0 and abs(v['sim.pos_e'] - v0['sim.pos_e']) < 1.0 and v['sim.nr'] > 90.0,
            'n %.1f e %.1f (crash at %.1f %.1f), Nr %.0f %%' % (v['sim.pos_n'], v['sim.pos_e'], v0['sim.pos_n'], v0['sim.pos_e'], v['sim.nr']))
    ig.ask(REQ_FLY_START)
    self.pump(0.3)
    wait_spot_done()
    self.pump(0.6)
    v = ws.values
    self.ok('crash screen "Fly again from the start location": on the ground at the origin',
            math.hypot(v['sim.pos_n'], v['sim.pos_e']) < 1.0 and v['sim.nr'] > 90.0, 'n %.1f e %.1f' % (v['sim.pos_n'], v['sim.pos_e']))

    # the rotor on the terrain: only when it lasts; a skid on the terrain is the simulator's own business
    self.cmd('sim reset hover', 0.05)
    wait_spot_done()
    wait_armed()
    skid = next((k for k, sg in ig.segments.items() if abs(sg['a'][1] + 1.1) < 1e-3 and abs(sg['a'][2] - 1.6) < 1e-3), 0)
    ig.contact = (skid, MAT_TERRAIN)
    self.pump(0.8)
    skid_ok = not ws.status.get('crashed')
    ig.contact = (0, MAT_TERRAIN)
    self.pump(0.15)
    brief_ok = not ws.status.get('crashed')
    ig.contact = None
    self.pump(0.5)
    ig.contact = (0, MAT_TERRAIN)
    lasting = self.wait(lambda: ws.status.get('crashed'), 2.0, step=0.01)
    ig.contact = None
    self.ok('terrain contacts: a skid never, the rotor for 0.15 s not, the rotor for 0.3 s ends the flight', skid_ok and brief_ok
            and lasting and ws.status.get('crash_reason') == 'Collision: main rotor with the terrain',
            'skid %s, brief %s, crash_reason "%s"' % (skid_ok, brief_ok, ws.status.get('crash_reason')))

    # the last line of defence: the drawn terrain above the skids in the air
    self.cmd('sim reset hover', 0.05)
    self.wait(lambda: not ws.status.get('crashed'), 2.0)  # the status after the reset, not the one before it
    wait_spot_done()
    armed = wait_armed()
    self.pump(0.5)
    still = armed and not ws.status.get('crashed')
    e0 = len(ws.events)
    ig.terrain_offset = 200.0  # a ridge the simulator's own terrain does not have, above the aircraft at once
    under = self.wait(lambda: ws.status.get('crashed'), 2.0, step=0.01)
    ig.terrain_offset = 0.0
    self.ok('skids under the terrain the IG draws, in the air: the flight ends (not before)', still and under
            and 'under the terrain' in (ws.status.get('crash_reason') or '') and self.event_seen(r'under the terrain the IG draws', e0) is not None,
            'crash_reason "%s"' % ws.status.get('crash_reason'))

    # "ig collide off": contacts and the terrain check do nothing; "ig spot off": no start check
    self.cmd('ig collide off', 0.1)
    self.cmd('ig spot off', 0.1)
    self.cmd('sim reset hover', 1.0)
    no_check = not solid().get('spot', {}).get('pending') and not ws.status.get('paused')
    self.pump(2.5)
    ig.contact = (0, MAT_BUILDING)
    self.pump(0.8)
    ig.contact = None
    self.pump(0.3)  # (the last report has reached the simulator before the next command)
    self.ok('"ig collide off" and "ig spot off": no crash on a contact, no start check', no_check and not ws.status.get('crashed')
            and not ig.collision_asked, 'crashed %s, collision asked %s' % (ws.status.get('crashed'), ig.collision_asked))
    self.cmd('ig collide on', 0.1)
    self.cmd('ig spot on', 0.1)
    ig.solid = False
    self.pump(0.3)
    if geo0.get('lat') is not None:
        self.cmd('geo origin %.7f %.7f %.1f %s' % (geo0['lat'], geo0['lon'], geo0.get('elev', 0.0), geo0.get('name', '')), 0.5)
    self.cmd('ig origin %.6f %.6f %.2f' % origin)
    self.cmd('sim reset hover', 0.6)
    self.cmd('sim resume', 0.2)


Check.solid_checks = _solid_checks


def _aids_checks(self):
    """Pilot aids: the engine switches and autopilot modes reach the IG; the menu's requests work."""
    ig, ws = self.ig, self.ws

    def switches():
        return [e.get('switch') for e in (ws.status or {}).get('engines', [])]

    def ig_switches():
        return [ENG_SW[d - 1] if 1 <= d <= len(ENG_SW) else None
                for d in (ig.components.get((0, 5 + k), {}).get('data', [0] * 6)[3] for k in range(2))]

    def aids():
        return ig.components.get((13, COMP_AIDS), {})

    def ig_modes():
        a = aids()
        return [n for i, n in enumerate(AP_BITS) if a.get('data', [0])[0] & (1 << i)] if a else None

    # the IG state event carries the requests (sent by an IG with solid scenery; no contacts or start
    # checks meanwhile)
    self.cmd('ig collide off', 0.05)
    self.cmd('ig spot off', 0.05)
    ig.solid = True
    self.cmd('sim reset ground', 0.3)
    self.cmd('sim resume', 0.05)
    self.cmd('sw eng1 OFF', 0.05)
    self.cmd('sw eng2 OFF', 0.05)
    self.wait(lambda: (aids().get('data', [0, 0])[1] & AIDS_FCS) != 0 and ig_switches() == ['OFF', 'OFF'], 3.0)
    a = aids()
    self.ok("pilot aids component: the simulator takes the requests, the modes are the flight computers'",
            a.get('state') == 1 and (a.get('data', [0, 0])[1] & (AIDS_REQUESTS | AIDS_FCS)) == AIDS_REQUESTS | AIDS_FCS,
            'flags %s' % (a.get('data', [None, None])[1]))
    self.ok('engine switches to the IG (engine components, Data 4 = position + 1)', ig_switches() == switches() == ['OFF', 'OFF'],
            'IG %s, simulator %s' % (ig_switches(), switches()))
    ig.ask(REQ_ENG_UP)
    up1 = self.wait(lambda: switches() == ['IDLE', 'IDLE'] and ig_switches() == ['IDLE', 'IDLE'], 2.0)
    ig.ask(REQ_ENG_UP)
    up2 = self.wait(lambda: switches() == ['FLY', 'FLY'] and ig_switches() == ['FLY', 'FLY'], 2.0)
    ig.ask(REQ_ENG_DOWN)
    down = self.wait(lambda: switches() == ['IDLE', 'IDLE'], 2.0)
    self.ok('menu "Engines": up OFF > IDLE > FLY, down on the ground', up1 and up2 and down, 'now %s' % switches())
    self.cmd('sim reset hover', 0.3)
    self.cmd('sim resume', 1.5)
    sw0 = switches()
    e0 = len(ws.events)
    ig.ask(REQ_ENG_DOWN)
    self.pump(0.8)
    self.ok('menu "Engines": no step down in flight', switches() == sw0 and sw0 == ['FLY', 'FLY']
            and self.event_seen(r'step down on the ground only', e0) is not None, 'switches %s' % switches())
    modes0 = list((ws.status or {}).get('modes', {}).get('ap', []))
    same0 = ig_modes() == modes0
    ig.ask(REQ_AP_HOVER)
    flipped = self.wait(lambda: (('HOVER' in ((ws.status or {}).get('modes', {}).get('ap', []))) != ('HOVER' in modes0))
                        and ig_modes() == (ws.status or {}).get('modes', {}).get('ap', []), 3.0)
    self.ok('menu "Autopilot": HOVER toggled, the engaged modes reach the IG', same0 and flipped,
            'before %s (IG %s), after %s (IG %s)' % (modes0, same0, (ws.status or {}).get('modes', {}).get('ap'), ig_modes()))
    no_scenery = lambda: (ws.status or {}).get('ig', {}).get('no_scenery')
    was = no_scenery()
    ig.state_flags = STATE_NO_SCENERY
    on = self.wait(lambda: no_scenery() is True, 2.0)
    ig.state_flags = 0
    off = self.wait(lambda: no_scenery() is False, 2.0)
    self.ok('IG state bit 6: the scenery not loaded reaches the status (ig.no_scenery) and goes again',
            was is False and on and off, 'before %s, set %s, cleared %s' % (was, on, off))
    self.cmd('ig collide on', 0.05)
    self.cmd('ig spot on', 0.05)
    ig.solid = False
    self.cmd('sim reset hover', 0.3)
    self.cmd('sim resume', 0.3)


Check.aids_checks = _aids_checks


def _obstacle_checks(self):
    """Obstacles and the destination marker reach the IG and stay in step with the simulator's set."""
    ig, ws = self.ig, self.ws

    def sim_obst():
        return {o['id']: o for o in (ws.status or {}).get('obstacles', {}).get('list', [])}

    def expect(o):
        """Where the IG should have an obstacle: north and east of the IG's origin (which can differ
        from the simulator's geo origin: 'ig origin'), as sim/ig_geo.c puts them (a sphere of the
        Gaussian radius at the origin, distances and bearings kept)."""
        org = (ws.status or {}).get('ig', {}).get('origin', {})
        p1, l1 = math.radians(org.get('lat', 0.0)), math.radians(org.get('lon', 0.0))
        a, e2 = 6378137.0, 6.69437999014e-3
        w = 1.0 - e2 * math.sin(p1) ** 2
        r = math.sqrt(a * (1.0 - e2) / w ** 1.5 * a / math.sqrt(w))
        d = math.hypot(o['n'], o['e'])
        if d < 1e-3:
            return math.degrees(p1), math.degrees(l1)
        brg, ang = math.atan2(o['e'], o['n']), d / r
        p2 = math.asin(math.sin(p1) * math.cos(ang) + math.cos(p1) * math.sin(ang) * math.cos(brg))
        l2 = l1 + math.atan2(math.sin(brg) * math.sin(ang) * math.cos(p1), math.cos(ang) - math.sin(p1) * math.sin(p2))
        return math.degrees(p2), (math.degrees(l2) + 540.0) % 360.0 - 180.0

    def same():
        drawn, sim = ig.obstacles_drawn(), sim_obst()
        if sorted(drawn) != sorted(sim):
            return False
        for i, o in sim.items():
            d, (la, lo) = drawn[i], expect(o)
            if abs(d[1] - la) > 2e-6 or abs(d[2] - lo) > 2e-6:
                return False
        return True

    # the IG reports what it draws in its state (sent by an IG with solid scenery; no contacts or
    # start checks meanwhile)
    self.cmd('ig collide off', 0.05)
    self.cmd('ig spot off', 0.05)
    ig.solid = True

    self.cmd('obs clear', 0.3)
    ok0 = self.wait(lambda: ig.obst_set is not None and ig.obst_set['data'][1] == 0 and not ig.obstacles_drawn(), 2.0)
    self.ok('obstacles: an empty set, nothing drawn', ok0, 'set %s' % (ig.obst_set and ig.obst_set['data'][:2]))
    self.cmd('obs add block n=150 e=40 len=30 wid=12 hdg=20 height=35', 0.1)
    self.cmd('obs add cyl n=-120 e=-60 r=9 height=50', 0.1)
    added = self.wait(lambda: len(ig.obstacles_drawn()) == 2 and same(), 2.0)
    d = ig.obstacles_drawn()
    shapes = sorted((v[0], round(v[5], 2), round(v[6], 2), round(v[7], 1)) for v in d.values())
    self.ok('obstacles: added ones reach the IG (an entity and a shape each, where the simulator has them)',
            added and shapes == [('block', 15.0, 6.0, 35.0), ('cyl', 9.0, 9.0, 50.0)], 'IG %s' % shapes)
    first = min(sim_obst()) if sim_obst() else 0
    before = d.get(first)
    self.cmd('obs move %d dn=25 len=50' % first, 0.1)
    moved = self.wait(lambda: same() and ig.obstacles_drawn().get(first) is not None and
                      abs(ig.obstacles_drawn()[first][5] - 25.0) < 0.01 and ig.obstacles_drawn()[first][1] > before[1], 2.0)
    self.ok('obstacles: moved and resized in step', moved, 'before %s, after %s' % (before and before[:2], ig.obstacles_drawn().get(first)))
    self.cmd('obs del %d' % first, 0.1)
    gone = self.wait(lambda: same() and len(ig.obstacles_drawn()) == 1 and first not in ig.obstacles_drawn(), 2.0)
    self.ok('obstacles: a deleted one is gone from the IG', gone, 'IG %s' % sorted(ig.obstacles_drawn()))
    self.cmd('obs load demo_course', 0.5)
    n_sim = len(sim_obst())
    loaded = self.wait(lambda: n_sim > 2 and same(), 3.0)
    self.ok('obstacles: a loaded file (demo_course.obs) reaches the IG whole', loaded,
            'simulator %d, IG %d' % (n_sim, len(ig.obstacles_drawn())))
    drawn_seen = self.wait(lambda: ((ws.status or {}).get('ig', {}).get('drawn', {}) or {}).get('obstacles') == n_sim, 2.0)
    self.ok('obstacles: what the IG draws reaches the status (ig.drawn.obstacles)', drawn_seen,
            'status %s' % (ws.status or {}).get('ig', {}).get('drawn'))
    # a late IG: it forgets everything; the simulator sends the whole set again within a second
    ig.obst.clear()
    ig.obst_shape.clear()
    t0 = time.time()
    self.cmd('ig connect %s:%d' % ig.sock.getsockname(), 0.05)
    late = self.wait(lambda: same() and len(ig.obstacles_drawn()) == n_sim, 3.0)
    self.ok('obstacles: an IG that connects late has the whole set within a second', late and time.time() - t0 < 1.5,
            '%d of %d after %.2f s' % (len(ig.obstacles_drawn()), n_sim, time.time() - t0))
    # the destination marker: the last waypoint of the uploaded route when it is a landing
    self.cmd('route load 300,0,60,15 900,-400,60,15,land', 0.5)
    dest = self.wait(lambda: DEST_ENTITY in ig.obst and ig.obst_set is not None and (ig.obst_set['data'][4] & 1) != 0, 3.0)
    d = ig.obst.get(DEST_ENTITY)
    sd = (ws.status or {}).get('obstacles', {}).get('dest')
    self.ok("destination: a marker entity on the IG's terrain (clamped) where the route lands", dest and d['clamp'] == 1 and sd is not None
            and self.wait(lambda: ((ws.status or {}).get('ig', {}).get('drawn', {}) or {}).get('dest') is True, 2.0),
            'entity %s, simulator %s' % (d and (round(d['lat'], 6), round(d['lon'], 6), d['clamp']), sd))
    self.cmd('route load 300,0,60,15 900,-400,60,15,hover', 0.5)
    nodest = self.wait(lambda: DEST_ENTITY not in ig.obst and (ig.obst_set['data'][4] & 1) == 0, 3.0)
    self.ok('destination: gone when the route no longer lands', nodest, 'entity %s' % ig.obst.get(DEST_ENTITY))
    self.cmd('route clear', 0.1)
    self.cmd('obs clear', 0.1)
    cleared = self.wait(lambda: not ig.obstacles_drawn() and not any(OBST_ENTITY_BASE <= i < OBST_ENTITY_BASE + OBST_SLOTS for i in ig.obst), 3.0)
    self.ok('obstacles: cleared: every entity destroyed', cleared, 'left %s' % sorted(ig.obst))
    self.cmd('ig collide on', 0.05)
    self.cmd('ig spot on', 0.05)
    ig.solid = False
    self.cmd('sim reset hover', 0.3)
    self.cmd('sim resume', 0.3)


Check.obstacle_checks = _obstacle_checks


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
