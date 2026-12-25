// Pilot inceptors: keyboard and gamepad, sent as `in <lon> <lat> <coll> <ped>` at 50 Hz.
//
// Keyboard: W/S stick fwd/back, A/D stick left/right, Q/E pedals, R/F raise/lower collective,
//   C collective to 0.5 (hold detent), Shift = fine stick (35 %), Space = AP OFF,
//   M = press MASTER WARNING and MASTER CAUTION (acknowledge).
//   Stick and pedals ramp in while a key is held and ramp back to centre when released.
//   The collective lever stays where it is put.
// Gamepad (standard mapping: a PS5 DualSense or PS4 controller in Chrome or Edge, USB or
//   Bluetooth; Xbox names in brackets): left stick = cyclic, right stick X = pedals, right stick
//   Y = collective RATE (push up to raise, up to 50 %/s; centred = lever stays), L2 / R2 [LT / RT]
//   = left / right pedal (added to the right stick), L1 [LB] held = fine stick (35 %),
//   cross [A] = HOVER, circle [B] = AP OFF, square [X] = acknowledge MASTER WARNING and MASTER
//   CAUTION, triangle [Y] = collective to 0.5, R1 [RB] = next camera (this page's and the image
//   generator's: "ig view next"), OPTIONS [Menu] = the image generator's menu, which pauses (when
//   one is connected: "ig menu"), else pause/resume,
//   D-pad up = each engine switch one step up (OFF, IDLE, FLY), D-pad down held 1 s on the
//   ground = each engine switch one step down, D-pad left = glance at the panel and back
//   (cockpit view), D-pad right = the next autopilot mode ("ap next": ALT, HDG, SPD hold what the
//   aircraft has now, then HOVER, AUTO LAND, off; on the ground AUTO T/O), Create [View] held 2 s =
//   the guarded BACKUP FCS switch, R3 [RS] (right stick click) = the image generator's vision
//   camera picture on or off (when one is connected: "ig camera"). 12 % dead zone on the sticks, 5 % on the triggers. Buttons act only while the page has focus; a button held when the pad first
//   appears does nothing.
// Native controller: when the simulator reads the controller itself (status.pad: enabled and
//   connected; SDL3 build), this page leaves the gamepad alone and sends `in` only while the
//   keyboard flies (flight keys held, then until stick and pedals are back at centre), so the
//   controller keeps flying when another window (an image generator) has the focus.

import { clamp, CanvasBox, COL, MONO, isTyping, isNum } from './util.js';

const SEND_HZ = 50;
const RAMP_IN = 2.0; // full deflection per second while a key is held
const RAMP_OUT = 4.0; // return-to-centre rate after release
const FINE = 0.35; // stick deflection with Shift held
const COLL_RATE_KBD = 0.25; // lever travel per second (R/F)
const COLL_RATE_PAD = 0.5; // lever travel per second at full right-stick deflection
const DEAD = 0.12;
const TRIG_DEAD = 0.05;
const TAKEOVER = 0.25; // stick movement from where it rested that gives the controller control
const ENG_DOWN_HOLD_MS = 1000; // D-pad down must be held this long to step the engines down
const AP_NEXT_DELAY_MS = 500; // D-pad right: the mode follows the lever going to its detent by this long
const DETENT = 0.5; // the hold detent of the collective lever
const DETENT_TOL = 0.01;
const RBRK_HOLD_MS = 1000; // K, or L3, held this long moves the rotor brake lever (the hold is its release button)
const BACKUP_HOLD_MS = 2000; // B, or Create [View], held this long closes the guarded BACKUP FCS switch (the hold is the guard)
const ENG_SW = ['OFF', 'IDLE', 'FLY'];
// Standard-mapping button indices, named after the PlayStation buttons.
const PAD = { CROSS: 0, CIRCLE: 1, SQUARE: 2, TRIANGLE: 3, L1: 4, R1: 5, L2: 6, R2: 7, OPTIONS: 9, L3: 10, R3: 11, UP: 12, DOWN: 13, LEFT: 14, RIGHT: 15, CREATE: 8 };
const FLIGHT_KEYS = new Set(['KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE', 'KeyR', 'KeyF']);

const deadzone = (x) => {
  const a = Math.abs(x);
  return a < DEAD ? 0 : Math.sign(x) * Math.min(1, (a - DEAD) / (1 - DEAD));
};

function ramp(cur, tgt, dt) {
  const returning = Math.abs(tgt) < Math.abs(cur) || Math.sign(tgt) * Math.sign(cur) < 0;
  const r = (returning ? RAMP_OUT : RAMP_IN) * dt;
  return cur < tgt ? Math.min(tgt, cur + r) : Math.max(tgt, cur - r);
}

const f4 = (x) => (Math.abs(x) < 5e-5 ? '0.0000' : x.toFixed(4));

/** Short name of a controller from its Gamepad API id (vendor 054c is Sony, 045e Microsoft). */
export function padKind(id) {
  const s = String(id || '').toLowerCase();
  if (s.includes('dualsense') || /054c.*(0ce6|0df2)/.test(s)) return 'PS5';
  if (s.includes('dualshock') || /054c.*(05c4|09cc)/.test(s)) return 'PS4';
  if (s.includes('xbox') || s.includes('xinput') || s.includes('045e')) return 'XBOX';
  return '';
}

export class Input {
  /** opts.fly false: a page that only shows (no 3D view: the mission and scenario windows of
      the AZOS app): it sends no pilot input, reads no keys or gamepad, and leaves the flying to
      the other pages, the controller and the Unreal IG. */
  constructor(net, store, canvas, opts = {}) {
    this.net = net;
    this.fly = opts.fly !== false;
    this.store = store;
    this.lon = 0;
    this.lat = 0;
    this.coll = 0; // lever fully down at start (engines off on the ground)
    this.ped = 0;
    this.source = 'keyboard';
    this.padName = '';
    this.padKey = ''; // index and id of the pad in use: a new pad starts with no button edges
    this.downSince = null; // when D-pad down was pressed (engine switches down after a hold)
    this.backupSince = null; // when B or Create [View] was pressed (BACKUP FCS after a hold)
    this.backupDone = false;
    this.backupKey = false; // B is down
    this.rbrkKey = false; // K is down
    this.rbrkSince = null; // when K or L3 went down
    this.rbrkDone = false; // that hold has acted
    this.downDone = false;
    this.onCamera = null; // set by main.js: cycle the 3D view camera
    this.onGlance = null; // set by main.js: glance at the panel in the cockpit view, and back
    this.keys = new Set();
    this.prevBtn = [];
    this.focused = document.hasFocus();
    this.last = performance.now();
    this.changed = true;
    this.box = canvas ? new CanvasBox(canvas) : null;

    window.addEventListener('keydown', (e) => this._key(e, true), true);
    window.addEventListener('keyup', (e) => this._key(e, false), true);
    window.addEventListener('blur', () => this.keys.clear());
    // On (re)connect take the lever position the FCS already has, so opening the page on a
    // flying simulator does not slam the collective down.
    this.syncPending = false;
    this.sentCentred = ''; // the last message, when it had the stick and pedals centred
    this.statusSeen = false; // the first status says whether the simulator reads the controller
    this.kbdDriving = false; // native controller: the keyboard flies until stick and pedals are centred
    this.kbdPulse = false; // native controller: send once (C: lever to the detent)
    net.on('state', (s) => {
      if (s === 'open') {
        this.syncPending = true;
        this.sentCentred = '';
        this.statusSeen = false;
      }
    });
    store.on('status', () => {
      this.statusSeen = true;
    });
    store.on('frame', () => {
      this.changed = true;
      if (this.syncPending) {
        this.syncPending = false;
        const pc = store.get('fcs.pilot_coll');
        if (isNum(pc)) this.coll = clamp(pc, 0, 1);
      }
    });
    this.padRef = null;
    setInterval(() => this.tick(), 1000 / SEND_HZ);
  }

  /** Called when this page resets the simulation, so the lever matches the new condition. */
  onReset(cond) {
    this.coll = cond === 'ground' ? 0 : 0.5;
    this.sentCentred = '';
    this.changed = true;
  }

  centreCollective() {
    this.coll = 0.5;
    this.sentCentred = '';
    this.kbdPulse = true;
    this.changed = true;
  }

  /** The simulator reads the controller natively (status.pad), so this page must not. */
  get nativeOwns() {
    const p = this.store.status && this.store.status.pad;
    return !!(p && p.enabled && p.connected);
  }

  get sourceText() {
    if (this.nativeOwns && !this.kbdDriving) {
      const k = this.store.status.pad.kind;
      return k ? `NATIVE ${k}` : 'NATIVE PAD';
    }
    if (!this.fly) return 'VIEW ONLY';
    if (!this.focused) return 'NO FOCUS';
    if (this.source !== 'gamepad') return 'KEYBOARD';
    const k = padKind(this.padName);
    return k ? `${k} PAD` : 'GAMEPAD';
  }

  /** Move each engine control switch one step up (+1) or down (-1) from the reported switch. */
  _engineStep(dir) {
    const st = this.store.status;
    const engs = st && Array.isArray(st.engines) ? st.engines : [];
    for (const n of [1, 2]) {
      const e = engs.find((q) => Number(q.id) === n);
      const i = e ? ENG_SW.indexOf(String(e.switch)) : -1;
      if (i < 0) continue;
      const j = clamp(i + dir, 0, ENG_SW.length - 1);
      if (j !== i) this.net.send(`sw eng${n} ${ENG_SW[j]}`);
    }
  }

  /**
   * The next autopilot mode ("ap next"; D-pad right). The modes it engages need the lever in its
   * hold detent: the lever goes there first, as the simulator's own controller does, and the
   * command follows once the flight computers' lever filter has settled.
   */
  apNext() {
    const there = Math.abs(this.coll - DETENT) <= DETENT_TOL;
    if (!there) {
      this.coll = DETENT;
      this.changed = true;
    }
    setTimeout(() => this.net.send('ap next'), there ? 0 : AP_NEXT_DELAY_MS);
  }

  /** The PS5 / standard-mapping buttons that send commands. */
  _padButtons(pressed, edge, now) {
    if (edge(PAD.CROSS)) this.net.send('btn hover');
    if (edge(PAD.SQUARE)) {
      this.net.send('btn mw_ack');
      this.net.send('btn mc_ack');
    }
    const ig = (this.store.status && this.store.status.ig) || {};
    if (edge(PAD.R1)) {
      if (this.onCamera) this.onCamera();
      if (ig.connected) this.net.send('ig view next');
    }
    if (edge(PAD.LEFT) && this.onGlance) this.onGlance();
    if (edge(PAD.R3) && ig.connected) this.net.send('ig camera'); // the IG's vision camera inset
    if (edge(PAD.RIGHT)) this.apNext();
    if (edge(PAD.OPTIONS)) {
      const paused = this.store.status && this.store.status.paused;
      if (ig.connected && ig.menu && ig.menu.avail) this.net.send('ig menu');
      else this.net.send(paused ? 'sim resume' : 'sim pause');
    }
    if (edge(PAD.UP)) this._engineStep(+1);
    if (pressed(PAD.DOWN)) {
      if (this.downSince === null) this.downSince = now;
      if (!this.downDone && now - this.downSince >= ENG_DOWN_HOLD_MS) {
        // On the ground only: in flight it would put both engines to IDLE (ENGINES tab can).
        if (this.store.get('sim.wow') >= 0.5) this._engineStep(-1);
        this.downDone = true;
      }
    } else {
      this.downSince = null;
      this.downDone = false;
    }
  }

  _key(e, down) {
    if (!this.fly) return;
    if (isTyping(e.target) || e.ctrlKey || e.altKey || e.metaKey) return;
    const k = e.code;
    if (FLIGHT_KEYS.has(k)) {
      if (down) {
        this.keys.add(k);
        this.source = 'keyboard';
        this.padRef = null; // re-snapshot the pad's resting axes
      } else {
        this.keys.delete(k);
      }
      e.preventDefault();
      return;
    }
    if (k === 'ShiftLeft' || k === 'ShiftRight') {
      if (down) this.keys.add('Shift');
      else this.keys.delete('Shift');
      return;
    }
    if (k === 'Space') {
      e.preventDefault(); // no page scroll, no accidental button press
      if (down && !e.repeat) this.net.send('btn ap_off');
      return;
    }
    if (k === 'KeyM' && down && !e.repeat) {
      // MASTER WARNING and MASTER CAUTION lamps: acknowledge
      this.net.send('btn mw_ack');
      this.net.send('btn mc_ack');
      e.preventDefault();
      return;
    }
    if (k === 'KeyC' && down) {
      this.source = 'keyboard';
      this.centreCollective();
      e.preventDefault();
    }
    if (k === 'KeyK') {
      this.rbrkKey = down; // held RBRK_HOLD_MS: the rotor brake lever (tick)
      e.preventDefault();
    }
    if (k === 'KeyB') {
      this.backupKey = down; // held BACKUP_HOLD_MS: the guarded BACKUP FCS switch (tick)
      e.preventDefault();
    }
  }

  /** The rotor brake lever from the keyboard (K) or the controller (L3), held RBRK_HOLD_MS: on, or off. */
  _rbrkHold(held, now) {
    if (!held) {
      this.rbrkSince = null;
      this.rbrkDone = false;
      return;
    }
    if (this.rbrkSince === null) this.rbrkSince = now;
    if (!this.rbrkDone && now - this.rbrkSince >= RBRK_HOLD_MS) {
      this.net.send(`sw rbrk ${this.store.get('sim.rbrk_lever') >= 0.5 ? 'OFF' : 'ON'}`);
      this.rbrkDone = true;
    }
  }

  /** The guarded BACKUP FCS switch from the keyboard (B) or the controller (Create [View]): the hold
   *  is the guard. One way only: the switch is opened on the FCS tab. */
  _backupHold(held, now) {
    if (!held) {
      this.backupSince = null;
      this.backupDone = false;
      return;
    }
    if (this.backupSince === null) this.backupSince = now;
    if (!this.backupDone && now - this.backupSince >= BACKUP_HOLD_MS) {
      this.net.send('bcu sw on');
      this.backupDone = true;
    }
  }

  _pad() {
    if (!navigator.getGamepads) return null;
    let pads;
    try {
      pads = navigator.getGamepads();
    } catch {
      return null;
    }
    if (!pads) return null;
    let any = null;
    for (const p of pads) {
      if (!p || !p.connected || !p.axes || p.axes.length < 2) continue;
      if (p.mapping === 'standard') return p; // prefer standard-mapped pads
      if (!any) any = p;
    }
    return any;
  }

  tick() {
    if (!this.fly) return;
    const now = performance.now();
    const dt = clamp((now - this.last) / 1000, 0, 0.1);
    this.last = now;

    const focused = document.hasFocus();
    const native = this.nativeOwns;
    if (!focused && this.focused) {
      // Focus lost: release keys, centre stick and pedals, send that once, then stop sending
      // (not when the simulator reads the controller: it keeps flying without the focus).
      this.keys.clear();
      if (!native || this.kbdDriving) {
        this.lon = this.lat = this.ped = 0;
        this._send();
      }
      this.kbdDriving = false;
      this.changed = true;
    }
    this.focused = focused;

    const pad = native ? null : this._pad();
    let padBackup = false;
    let padRbrk = false;
    if (pad) {
      this.padName = pad.id;
      const ax = pad.axes;
      const lx = deadzone(ax[0] || 0);
      const ly = deadzone(ax[1] || 0);
      const rx = deadzone(ax[2] || 0);
      const ry = deadzone(ax[3] || 0);
      const std = pad.mapping === 'standard';
      const pressed = (i) => !!(pad.buttons[i] && pad.buttons[i].pressed);
      const key = `${pad.index}:${pad.id}`;
      if (key !== this.padKey) {
        // A pad that has just appeared (browsers show one only after a button press): the
        // buttons already held are not new presses.
        this.padKey = key;
        this.prevBtn = pad.buttons.map((b) => !!(b && b.pressed));
        this.downSince = null;
        this.downDone = true;
        this.backupDone = true;
      }
      const edge = (i) => focused && pressed(i) && !this.prevBtn[i];
      const trig = (i) => {
        const v = std && pad.buttons[i] ? Number(pad.buttons[i].value) || 0 : 0;
        return clamp((v - TRIG_DEAD) / (1 - TRIG_DEAD), 0, 1);
      };
      // Take over on stick movement away from where the axes rested when the keyboard took
      // control, or on a new button press (a resting offset alone never takes over).
      if (!this.padRef || this.padRef.length !== ax.length) this.padRef = Array.from(ax);
      const moved = ax.some((v, i) => Math.abs(v - this.padRef[i]) > TAKEOVER);
      const newBtn = pad.buttons.some((b, i) => b && b.pressed && !this.prevBtn[i]);
      if (moved || newBtn) this.source = 'gamepad';
      if (this.source === 'gamepad') {
        const g = std && pressed(PAD.L1) ? FINE : 1;
        this.lon = -ly * g; // stick forward (up) = +lon
        this.lat = lx * g;
        this.ped = clamp(rx + trig(PAD.R2) - trig(PAD.L2), -1, 1) * g;
        this.coll = clamp(this.coll - ry * COLL_RATE_PAD * dt, 0, 1);
        if (edge(PAD.TRIANGLE)) this.coll = 0.5;
        if (edge(PAD.CIRCLE)) this.net.send('btn ap_off');
        if (std && focused) this._padButtons(pressed, edge, now);
        padBackup = std && focused && pressed(PAD.CREATE);
        padRbrk = std && focused && pressed(PAD.L3);
      }
      this.prevBtn = pad.buttons.map((b) => !!(b && b.pressed));
    } else {
      this.padName = '';
      this.padKey = '';
      if (this.source === 'gamepad') this.source = 'keyboard';
    }

    if (this.source === 'keyboard') {
      const K = this.keys;
      const g = K.has('Shift') ? FINE : 1;
      const axis = (pos, neg) => ((K.has(pos) ? 1 : 0) - (K.has(neg) ? 1 : 0)) * g;
      this.lon = ramp(this.lon, axis('KeyW', 'KeyS'), dt);
      this.lat = ramp(this.lat, axis('KeyD', 'KeyA'), dt);
      this.ped = ramp(this.ped, axis('KeyE', 'KeyQ'), dt);
      if (K.has('KeyR')) this.coll = Math.min(1, this.coll + COLL_RATE_KBD * dt);
      if (K.has('KeyF')) this.coll = Math.max(0, this.coll - COLL_RATE_KBD * dt);
    }

    if (native) {
      const held = [...this.keys].some((k) => FLIGHT_KEYS.has(k));
      if (focused && (held || this.kbdPulse)) this.kbdDriving = true;
      else if (this.kbdDriving && !held && this.lon === 0 && this.lat === 0 && this.ped === 0) this.kbdDriving = false;
      if (!this.kbdDriving) this._follow();
    } else {
      this.kbdDriving = false;
    }
    this.kbdPulse = false;
    if (!focused) this.backupKey = false;
    this._backupHold(this.backupKey || padBackup, now);
    if (!focused) this.rbrkKey = false;
    this._rbrkHold(this.rbrkKey || padRbrk, now);
    // wait for the lever sync and the first status after connecting
    if (focused && !this.syncPending && this.statusSeen && (!native || this.kbdDriving)) this._send();
    this.changed = true;
  }

  /** Native controller flying: follow the cockpit, so the keyboard starts from where it is. */
  _follow() {
    const S = this.store;
    const v = (name, lo, hi, d) => {
      const x = S.get(name);
      return isNum(x) ? clamp(x, lo, hi) : d;
    };
    this.lon = v('fcs.pilot_lon', -1, 1, 0);
    this.lat = v('fcs.pilot_lat', -1, 1, 0);
    this.ped = v('fcs.pilot_ped', -1, 1, 0);
    this.coll = v('fcs.pilot_coll', 0, 1, this.coll);
  }

  /** The last writer wins in the simulator, so centred controls are sent once and not on every
   *  tick: otherwise a page nobody is flying cancels the stick of another client. */
  _send() {
    if (!this.net.open) return;
    const msg = `in ${f4(this.lon)} ${f4(this.lat)} ${f4(this.coll)} ${f4(this.ped)}`;
    const centred = this.lon === 0 && this.lat === 0 && this.ped === 0;
    if (centred && msg === this.sentCentred) return;
    this.sentCentred = centred ? msg : '';
    this.net.send(msg);
  }

  /** Small cyclic / pedal / collective indicator. Filled = sent, hollow = what the FCS received. */
  drawIndicator() {
    const b = this.box;
    if (!b || !b.begin()) return;
    if (!this.changed && !b.changed) return;
    this.changed = false;
    b.changed = false;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    const S = this.store;
    ctx.clearRect(0, 0, W, H);
    ctx.font = `10px ${MONO}`;
    ctx.textBaseline = 'top';
    ctx.textAlign = 'left';

    const fl = S.get('fcs.pilot_lon');
    const fa = S.get('fcs.pilot_lat');
    const fc = S.get('fcs.pilot_coll');
    const fp = S.get('fcs.pilot_ped');

    // cyclic box
    const s = H - 26;
    const x0 = 8;
    const y0 = 18;
    ctx.fillStyle = COL.dim;
    ctx.fillText('CYCLIC', x0, 4);
    ctx.strokeStyle = '#2a3b49';
    ctx.lineWidth = 1;
    ctx.strokeRect(x0 + 0.5, y0 + 0.5, s, s);
    ctx.beginPath();
    ctx.moveTo(x0 + s / 2 + 0.5, y0);
    ctx.lineTo(x0 + s / 2 + 0.5, y0 + s);
    ctx.moveTo(x0, y0 + s / 2 + 0.5);
    ctx.lineTo(x0 + s, y0 + s / 2 + 0.5);
    ctx.stroke();
    const px = (v) => x0 + s / 2 + clamp(v, -1, 1) * (s / 2 - 4);
    const py = (v) => y0 + s / 2 - clamp(v, -1, 1) * (s / 2 - 4);
    if (isNum(fl) && isNum(fa)) {
      ctx.strokeStyle = COL.cyan;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(px(fa), py(fl), 6, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.fillStyle = COL.green;
    ctx.beginPath();
    ctx.arc(px(this.lat), py(this.lon), 4, 0, Math.PI * 2);
    ctx.fill();

    // pedals
    const bx = x0 + s + 14;
    const bw = W - bx - 52;
    ctx.fillStyle = COL.dim;
    ctx.fillText('PEDALS', bx, 4);
    const pyb = y0 + 4;
    ctx.strokeStyle = '#2a3b49';
    ctx.strokeRect(bx + 0.5, pyb + 0.5, bw, 12);
    ctx.beginPath();
    ctx.moveTo(bx + bw / 2 + 0.5, pyb);
    ctx.lineTo(bx + bw / 2 + 0.5, pyb + 12);
    ctx.stroke();
    const pedX = (v) => bx + bw / 2 + clamp(v, -1, 1) * (bw / 2);
    ctx.fillStyle = COL.green;
    const pv = pedX(this.ped);
    ctx.fillRect(Math.min(pv, bx + bw / 2), pyb + 3, Math.abs(pv - (bx + bw / 2)), 7);
    if (isNum(fp)) {
      ctx.strokeStyle = COL.cyan;
      ctx.beginPath();
      ctx.moveTo(pedX(fp), pyb - 2);
      ctx.lineTo(pedX(fp), pyb + 14);
      ctx.stroke();
    }

    // numbers
    ctx.fillStyle = COL.white;
    ctx.font = `11px ${MONO}`;
    const ty = pyb + 22;
    ctx.fillText(`LON ${this.lon >= 0 ? '+' : ''}${this.lon.toFixed(2)}`, bx, ty);
    ctx.fillText(`LAT ${this.lat >= 0 ? '+' : ''}${this.lat.toFixed(2)}`, bx, ty + 14);
    ctx.fillText(`PED ${this.ped >= 0 ? '+' : ''}${this.ped.toFixed(2)}`, bx, ty + 28);
    ctx.fillText(`COL  ${this.coll.toFixed(2)}`, bx, ty + 42);
    const nat = this.nativeOwns && !this.kbdDriving;
    ctx.fillStyle = nat || (this.focused && this.source === 'gamepad') ? COL.cyan : (this.focused ? COL.green : COL.amber);
    ctx.font = `10px ${MONO}`;
    ctx.fillText(`SRC ${this.sourceText}`, bx, ty + 58);

    // collective lever
    const cx = W - 40;
    const ch = s;
    ctx.fillStyle = COL.dim;
    ctx.fillText('COLL', cx - 4, 4);
    ctx.strokeStyle = '#2a3b49';
    ctx.strokeRect(cx + 0.5, y0 + 0.5, 14, ch);
    const cy = (v) => y0 + ch - clamp(v, 0, 1) * ch;
    ctx.fillStyle = 'rgba(62,228,94,0.35)';
    ctx.fillRect(cx + 2, cy(this.coll), 11, y0 + ch - cy(this.coll));
    ctx.fillStyle = COL.green;
    ctx.fillRect(cx - 3, cy(this.coll) - 2, 21, 4);
    ctx.strokeStyle = COL.amber; // 0.5 hold detent
    ctx.beginPath();
    ctx.moveTo(cx - 6, cy(0.5) + 0.5);
    ctx.lineTo(cx + 20, cy(0.5) + 0.5);
    ctx.stroke();
    if (isNum(fc)) {
      ctx.strokeStyle = COL.cyan;
      ctx.lineWidth = 1.5;
      ctx.strokeRect(cx - 4, cy(fc) - 3, 23, 6);
    }
  }
}
