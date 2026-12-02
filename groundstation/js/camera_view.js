// Forward camera: the live picture of the aircraft's left camera, as the simulator's software
// renderer draws it (sim/camera.h), with its frame counter, frame rate and exposure. The picture
// comes as binary WebSocket messages to the clients that sent `cam watch on`
// (docs/icd/ground-station-protocol.md, "Camera"); the camera's state comes in status.camera.
//
// CameraView is the picture with its read-outs and switches. CameraWindow puts it in a floating
// window over the ground station (the CAMERA button of the top bar); camera.html shows it alone.

import { h, setText, setClass, isNum, fmt } from './util.js';

export const CAMVIEW = Object.freeze({
  HEAD: 32, // bytes before the grey levels
  MAGIC: 'AZCM',
  VERSION: 1,
  F_VALID: 1,
  F_ON: 2,
  FPS_WINDOW_MS: 2000, // pictures received in this time give the frame rate shown
  STALE_MS: 1500, // no picture for this long: the read-out says so
  FAULTS: ['none', 'fail', 'freeze', 'blind', 'shift'],
  KEY: 'azos.camwin', // localStorage: the floating window's place and size
  SIZES: [1, 1.5, 2], // picture scales of the floating window
});

const FAULT_TEXT = { fail: 'FAILED', freeze: 'FROZEN', blind: 'BLINDED', shift: 'OUT OF ALIGNMENT' };

/** Parse a picture message; null when it is not one. */
export function parseFrame(buf) {
  if (!(buf instanceof ArrayBuffer) || buf.byteLength < CAMVIEW.HEAD) return null;
  const d = new DataView(buf);
  for (let i = 0; i < 4; i++) if (d.getUint8(i) !== CAMVIEW.MAGIC.charCodeAt(i)) return null;
  if (d.getUint8(4) !== CAMVIEW.VERSION) return null;
  const w = d.getUint16(16, true);
  const hgt = d.getUint16(18, true);
  if (w < 1 || hgt < 1 || buf.byteLength < CAMVIEW.HEAD + w * hgt) return null;
  const flags = d.getUint8(6);
  return {
    eye: d.getUint8(5),
    valid: (flags & CAMVIEW.F_VALID) !== 0,
    on: (flags & CAMVIEW.F_ON) !== 0,
    fault: CAMVIEW.FAULTS[d.getUint8(7)] || 'none',
    seq: d.getUint32(8, true),
    t: d.getUint32(12, true) / 1000,
    w,
    h: hgt,
    expMs: d.getUint32(20, true) / 1000,
    gain: d.getUint16(24, true) / 100,
    mean: d.getUint8(26),
    px: new Uint8Array(buf, CAMVIEW.HEAD, w * hgt),
  };
}

export class CameraView {
  /** host: element to fill; net: Net (commands, 'binary' and 'state' events); store: Store. */
  constructor(host, net, store) {
    this.net = net;
    this.store = store;
    this.watching = false;
    this.frame = null;
    this.times = []; // arrival times of the last pictures, ms
    this.lastAt = 0;
    this.cam = null; // status.camera
    this.image = null;
    const u = (this.ui = {});
    u.canvas = h('canvas', { class: 'camv-pic', width: 480, height: 270 });
    u.over = h('canvas', { class: 'camv-over', width: 960, height: 540 });
    u.state = h('span', { class: 'camv-state' }, '---');
    u.seq = h('span', { class: 'fv' }, '---');
    u.fps = h('span', { class: 'fv' }, '---');
    u.exp = h('span', { class: 'fv' }, '---');
    u.mean = h('span', { class: 'fv' }, '---');
    u.cost = h('span', { class: 'fv' }, '---');
    u.note = h('div', { class: 'camv-note' }, '');
    u.on = h('button', { class: 'btn sm', onclick: () => this.net.send('cam on'), title: 'Switch the forward cameras on' }, 'ON');
    u.off = h('button', { class: 'btn sm', onclick: () => this.net.send('cam off'), title: 'Switch the forward cameras off' }, 'OFF');
    const sel = (eye) => {
      const s = h('select', { title: `Inject a failure of the ${eye} camera` }, CAMVIEW.FAULTS.map((f) => h('option', { value: f }, f.toUpperCase())));
      s.addEventListener('change', () => {
        this.net.send(`cam fault ${eye} ${s.value}`);
        s.blur();
      });
      return s;
    };
    u.fl = sel('left');
    u.fr = sel('right');
    u.spec = h('div', { class: 'hint camv-spec' }, '');
    host.append(
      h('div', { class: 'camv' },
        h('div', { class: 'camv-stage' }, u.canvas, u.over, u.note),
        h('div', { class: 'camv-bar' },
          u.state,
          h('span', { class: 'fk' }, 'FRAME'), u.seq,
          h('span', { class: 'fk', title: 'Pictures received by this window per second, and the cameras\' rate in simulation time' }, 'RATE'), u.fps),
        h('div', { class: 'camv-bar' },
          h('span', { class: 'fk', title: 'Exposure time and analogue gain of the frame' }, 'EXP'), u.exp,
          h('span', { class: 'fk', title: 'Mean grey level of the picture, 0 to 255' }, 'MEAN'), u.mean,
          h('span', { class: 'fk', title: 'Processor time the simulator spends drawing one stereo frame, and the longest piece of it in one simulation step' }, 'DRAW'), u.cost),
        h('div', { class: 'camv-bar' },
          h('span', { class: 'fk' }, 'CAMERAS'), h('span', { class: 'seg' }, u.on, u.off),
          h('span', { class: 'fk' }, 'FAIL LEFT'), u.fl,
          h('span', { class: 'fk' }, 'RIGHT'), u.fr),
        u.spec));
    this.ctx = u.canvas.getContext('2d');
    net.on('binary', (buf) => this._binary(buf));
    net.on('state', (s) => {
      if (s === 'open' && this.watching) this.net.send('cam watch on');
    });
    store.on('status', (s) => this._status(s));
    if (store.status) this._status(store.status);
    this._timer = setInterval(() => this._readout(), 500);
  }

  /** Ask the simulator for the picture (on) or stop it (off). */
  watch(on) {
    if (this.watching === on) return;
    this.watching = on;
    if (this.net.open) this.net.send(on ? 'cam watch on' : 'cam watch off');
    if (!on) this.times.length = 0;
    this._readout();
  }

  _binary(buf) {
    const f = parseFrame(buf);
    if (!f || f.eye !== 0) return;
    this.frame = f;
    const now = performance.now();
    this.lastAt = now;
    this.times.push(now);
    while (this.times.length && now - this.times[0] > CAMVIEW.FPS_WINDOW_MS) this.times.shift();
    this._draw(f);
    this._readout();
  }

  _draw(f) {
    const c = this.ui.canvas;
    if (c.width !== f.w || c.height !== f.h) {
      c.width = f.w;
      c.height = f.h;
      this.image = null;
    }
    if (!this.image) this.image = this.ctx.createImageData(f.w, f.h);
    const out = this.image.data;
    const px = f.px;
    for (let i = 0, j = 0; i < px.length; i++, j += 4) {
      const v = px[i];
      out[j] = v;
      out[j + 1] = v;
      out[j + 2] = v;
      out[j + 3] = 255;
    }
    this.ctx.putImageData(this.image, 0, 0);
  }

  _status(s) {
    this.cam = (s && s.camera) || null;
    const c = this.cam;
    const u = this.ui;
    if (c && Array.isArray(c.fault)) {
      if (document.activeElement !== u.fl) u.fl.value = c.fault[0] || 'none';
      if (document.activeElement !== u.fr) u.fr.value = c.fault[1] || 'none';
    }
    setClass(u.on, 'btn sm' + (c && c.on ? ' on' : ''));
    setClass(u.off, 'btn sm' + (c && c.on === false ? ' on-amber' : ''));
    if (c && isNum(c.w)) {
      const fov = isNum(c.f_px) && c.f_px > 0 ? (2 * Math.atan(c.w / 2 / c.f_px) * 180) / Math.PI : NaN;
      setText(u.spec, `Stereo pair, left picture shown: ${c.w} × ${c.h} px, ${fmt(fov, 0)}° wide, baseline ${fmt(c.baseline_m, 1)} m, ` +
        `${fmt(c.hz, 0)} frames/s, delivered ${fmt(c.latency_ms, 0)} ms after the exposure. Drawn by the simulator from its own world ` +
        '(terrain grid, obstacles, weather): no map imagery.');
    }
    this._readout();
  }

  _readout() {
    const u = this.ui;
    const c = this.cam;
    const f = this.frame;
    const now = performance.now();
    const paused = !!(this.store.status && this.store.status.paused);
    const span = this.times.length > 1 ? (this.times[this.times.length - 1] - this.times[0]) / 1000 : 0;
    const fps = span > 0 && now - this.lastAt < CAMVIEW.STALE_MS ? (this.times.length - 1) / span : 0;
    let state = 'LIVE';
    let cls = 'c-green';
    let note = '';
    if (!c) {
      state = 'NO CAMERA';
      cls = 'c-amber';
      note = 'This simulator reports no camera.';
    } else if (!c.on) {
      state = 'OFF';
      cls = 'c-amber';
      note = 'The cameras are off: press ON.';
    } else if (c.fault && c.fault[0] !== 'none') {
      state = `LEFT ${FAULT_TEXT[c.fault[0]] || c.fault[0].toUpperCase()}`;
      cls = 'c-red';
      note = c.fault[0] === 'fail' ? 'The left camera delivers no picture (injected failure).' : '';
    } else if (c.fault && c.fault[1] !== 'none') {
      state = `RIGHT ${FAULT_TEXT[c.fault[1]] || c.fault[1].toUpperCase()}`;
      cls = 'c-amber';
    } else if (paused) {
      state = 'PAUSED';
      cls = 'c-amber';
    } else if (!this.watching) {
      state = 'NOT WATCHING';
      cls = '';
    } else if (!f || now - this.lastAt > CAMVIEW.STALE_MS) {
      state = 'NO PICTURE';
      cls = 'c-amber';
      note = this.store.status && this.store.status.crashed ? 'The simulation has stopped (crash): reset to go on.' : 'Waiting for the first picture.';
    }
    setText(u.state, state);
    setClass(u.state, 'camv-state ' + cls);
    setText(u.note, note);
    u.note.hidden = !note;
    setText(u.seq, f ? `${f.seq}  t ${fmt(f.t, 1)} s` : '---');
    setText(u.fps, `${fmt(fps, 1)} fps${c && isNum(c.hz) ? `  (${fmt(c.hz, 0)} Hz)` : ''}`);
    setText(u.exp, f ? `${f.expMs < 1 ? fmt(f.expMs * 1000, 0) + ' µs' : fmt(f.expMs, 1) + ' ms'}  ×${fmt(f.gain, 1)}` : '---');
    setText(u.mean, f ? String(f.mean) : '---');
    setText(u.cost, c && isNum(c.frame_ms) ? `${fmt(c.frame_ms, 1)} ms  (${fmt(c.slice_ms, 2)} ms/step)` : '---');
  }
}

/** The camera in a floating window over the ground station: drag its title, ↗ opens camera.html. */
export class CameraWindow {
  constructor(net, store) {
    this.net = net;
    this.store = store;
    this.view = null;
    this.el = null;
    this.shown = false;
    this.cfg = { x: 12, y: 44, s: 0 };
    try {
      Object.assign(this.cfg, JSON.parse(localStorage.getItem(CAMVIEW.KEY) || '{}'));
    } catch {
      /* default place */
    }
  }

  _build() {
    const body = h('div', { class: 'camwin-body' });
    const title = h('div', { class: 'camwin-title' },
      h('span', null, 'FORWARD CAMERA'),
      h('span', { class: 'camwin-tools' },
        h('button', { class: 'btn sm', onclick: () => this._size(), title: 'Picture size' }, 'SIZE'),
        h('button', { class: 'btn sm', onclick: () => this._popOut(), title: 'Open the camera in a window of its own' }, '↗'),
        h('button', { class: 'btn sm', onclick: () => this.show(false), title: 'Close' }, '✕')));
    this.el = h('div', { class: 'camwin', hidden: true }, title, body);
    document.body.append(this.el);
    this.view = new CameraView(body, this.net, this.store);
    let drag = null;
    title.addEventListener('pointerdown', (e) => {
      if (e.target.closest('button')) return;
      drag = { x: e.clientX - this.cfg.x, y: e.clientY - this.cfg.y };
      title.setPointerCapture(e.pointerId);
    });
    title.addEventListener('pointermove', (e) => {
      if (!drag) return;
      this.cfg.x = e.clientX - drag.x;
      this.cfg.y = e.clientY - drag.y;
      this._place();
    });
    title.addEventListener('pointerup', () => {
      if (drag) this._save();
      drag = null;
    });
    window.addEventListener('resize', () => this._place());
  }

  _place() {
    const s = CAMVIEW.SIZES[this.cfg.s] || 1;
    this.el.style.width = `${Math.round(480 * s) + 2}px`;
    const maxX = Math.max(0, window.innerWidth - this.el.offsetWidth);
    const maxY = Math.max(0, window.innerHeight - 40);
    this.cfg.x = Math.min(Math.max(0, this.cfg.x), maxX);
    this.cfg.y = Math.min(Math.max(0, this.cfg.y), maxY);
    this.el.style.left = `${this.cfg.x}px`;
    this.el.style.top = `${this.cfg.y}px`;
  }

  _save() {
    try {
      localStorage.setItem(CAMVIEW.KEY, JSON.stringify(this.cfg));
    } catch {
      /* not kept */
    }
  }

  _size() {
    this.cfg.s = (this.cfg.s + 1) % CAMVIEW.SIZES.length;
    this._place();
    this._save();
  }

  _popOut() {
    window.open(`camera.html${location.search}`, 'azos-camera', 'width=1000,height=700');
    this.show(false);
  }

  show(on) {
    if (on && !this.el) this._build();
    if (!this.el) return;
    this.shown = on;
    this.el.hidden = !on;
    if (on) this._place();
    this.view.watch(on);
  }

  toggle() {
    this.show(!this.shown);
    return this.shown;
  }
}
