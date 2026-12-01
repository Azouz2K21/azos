// CONTROLLER tab: the game controller the simulator reads natively (SDL3, works without browser
// focus) or the ground station reads through the Gamepad API, its live inputs, and the feedback
// the simulator computes for it: rumble of the two motors and its effects, DualSense trigger
// effects, lightbar, player and mute LEDs, and the tactile cues of the flight computers.
// Settings are kept by the simulator (`pad set <key> <value>`, docs/icd/ground-station-protocol.md).
//
// Browser fallback: when the simulator has no native controller (built without SDL3, `pad off`
// or --no-pad) and this page flies with a gamepad, the page plays the simulator's rumble levels
// on the gamepad's vibrationActuator ("dual-rumble"). Triggers and LEDs need the native path.

import { h, clamp, isNum, setText, storageGet, storageSet } from './util.js';

const FX = [
  ['seat', 'SEAT', 'Vertical and lateral jolts (high-passed acceleration)'],
  ['rotor', 'ROTOR', 'Main rotor 1/rev and 4/rev, with speed and load'],
  ['drive', 'DRIVE', 'Drive train and tail drive (HUMS vibration)'],
  ['etl', 'ETL', 'Translational lift shudder, 8 to 15 m/s'],
  ['vrs', 'VRS', 'Vortex ring buffet in a steep slow descent'],
  ['stall', 'STALL', 'Retreating blade stall buffet'],
  ['turb', 'TURB', 'Turbulence and gusts'],
  ['engine', 'ENGINE', 'Engine start whine, light-off and rotor run-up'],
  ['ground', 'GROUND', 'Touchdown, hard landing, sliding on the skids'],
  ['failures', 'FAILURES', 'Flame-out, tail rotor drive, hydraulics, servo jam'],
  ['soft_stop', 'SOFT STOP', 'Collective pushed into the power-limit soft stop'],
  ['detent', 'DETENT', 'Collective through the hover / trim detent'],
  ['shaker', 'SHAKER', 'Envelope limit: bank, pitch, speed, low rotor speed, vortex ring'],
];
const OUTS = [
  ['triggers', 'TRIGGERS', 'DualSense adaptive triggers'],
  ['lightbar', 'LIGHTBAR', 'Red flashing: MASTER WARNING; amber: MASTER CAUTION'],
  ['player_leds', 'PLAYER LEDS', 'Lanes A, B and C engaged'],
  ['mute_led', 'MUTE LED', 'Autopilot disengaged with the rotor turning'],
];
const SHAKE_SRC = [[1, 'BANK'], [2, 'PITCH'], [4, 'SPEED'], [8, 'NR LOW'], [16, 'VRS']];
const STOP_SRC = ['', 'TORQUE', 'TOT', 'N1'];
// Buttons shown, W3C standard-mapping indices (the simulator uses the same numbers).
const BTNS = [[0, '✕'], [1, '○'], [2, '□'], [3, '△'], [4, 'L1'], [5, 'R1'], [9, 'OPT'], [12, '▲'], [13, '▼']];
const RUMBLE_MS = 150; // each browser rumble command; renewed every RUMBLE_EVERY_MS
const RUMBLE_EVERY_MS = 50;
const STALE_MS = 500; // pad messages older than this stop the browser rumble

const CSS = `
.pad-grid { display: grid; gap: 6px; grid-template-columns: minmax(0, 1.05fr) minmax(0, 0.95fr) minmax(0, 1.25fr) minmax(0, 1.1fr); align-items: start; }
.pad-list { display: grid; gap: 3px; margin: 4px 0; }
.pad-dev { display: flex; align-items: center; gap: 6px; font: 11px var(--mono); }
.pad-dev .nm { flex: 1; min-width: 0; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.pad-sticks { display: flex; gap: 10px; align-items: flex-end; }
.pad-stick { position: relative; width: 64px; height: 64px; border: 1px solid var(--line2); border-radius: 50%; }
.pad-stick::before, .pad-stick::after { content: ''; position: absolute; background: var(--line); }
.pad-stick::before { left: 50%; top: 4px; bottom: 4px; width: 1px; }
.pad-stick::after { top: 50%; left: 4px; right: 4px; height: 1px; }
.pad-stick i { position: absolute; width: 10px; height: 10px; margin: -5px 0 0 -5px; border-radius: 50%; background: var(--cyan); left: 50%; top: 50%; z-index: 1; }
.pad-cap { color: var(--dim); font-size: 10px; text-align: center; margin-top: 2px; }
.pad-vbar { position: relative; width: 12px; height: 64px; border: 1px solid var(--line2); }
.pad-vbar i { position: absolute; left: 0; right: 0; bottom: 0; background: var(--cyan); }
.pad-btns { display: flex; flex-wrap: wrap; gap: 3px; margin-top: 6px; }
.pad-btns span { font: 10px var(--mono); padding: 1px 5px; border: 1px solid var(--line2); border-radius: 3px; color: var(--dim); }
.pad-btns span.on { color: #000; background: var(--cyan); border-color: var(--cyan); }
.pad-bars { display: grid; grid-template-columns: auto auto minmax(0, 1fr) 34px; gap: 2px 6px; align-items: center; font-size: 10px; }
.pad-bars .nm { color: var(--dim); letter-spacing: .04em; white-space: nowrap; }
.pad-bars .v { font: 10px var(--mono); color: var(--text); text-align: right; }
.pad-bar { height: 7px; background: var(--panel2); border: 1px solid var(--line); position: relative; }
.pad-bar i { position: absolute; left: 0; top: 0; bottom: 0; background: var(--green); }
.pad-bar.big { height: 11px; }
.pad-bar.big i { background: var(--amber); }
.pad-bars input { margin: 0; }
.pad-lever { position: relative; width: 22px; height: 120px; border: 1px solid var(--line2); background: var(--panel2); flex: none; }
.pad-lever .lv { position: absolute; left: -4px; right: -4px; height: 4px; margin-top: -2px; background: var(--green); }
.pad-lever .st { position: absolute; left: -7px; right: -7px; height: 2px; margin-top: -1px; background: var(--red); }
.pad-lever .st::after { content: ''; position: absolute; left: 0; right: 0; top: 2px; height: 120px; background: rgba(255, 64, 64, .14); }
.pad-lever .dt { position: absolute; left: -7px; right: -7px; height: 2px; margin-top: -1px; background: var(--amber); }
.pad-leds { display: flex; gap: 8px; align-items: center; }
.pad-swatch { width: 34px; height: 14px; border: 1px solid var(--line2); border-radius: 3px; }
.pad-dot { width: 9px; height: 9px; border-radius: 50%; border: 1px solid var(--line2); background: transparent; display: inline-block; }
.pad-dot.on { background: var(--white); border-color: var(--white); }
.pad-dot.mute.on { background: #ff5a3c; border-color: #ff5a3c; }
.pad-chk { display: inline-flex; align-items: center; gap: 4px; font-size: 10px; color: var(--dim); margin-right: 8px; }
`;

function card(title, ...kids) {
  return h('div', { class: 'card' }, h('h3', null, title), ...kids);
}

function btn(label, onclick, cls = '', title) {
  return h('button', { class: 'btn ' + cls, onclick, title }, label);
}

function field(kv, label, cls = '') {
  const v = h('span', { class: 'fv ' + cls }, '---');
  kv.append(h('span', { class: 'fk' }, label), v);
  return v;
}

function bar(big = false) {
  const i = h('i');
  const el = h('div', { class: 'pad-bar' + (big ? ' big' : '') }, i);
  el.set = (v) => {
    const w = `${(clamp(Number(v) || 0, 0, 1) * 100).toFixed(1)}%`;
    if (i.style.width !== w) i.style.width = w;
  };
  return el;
}

function stick(label) {
  const dot = h('i');
  const box = h('div', { class: 'pad-stick' }, dot);
  const el = h('div', null, box, h('div', { class: 'pad-cap' }, label));
  el.set = (x, y) => {
    dot.style.left = `${50 + clamp(x, -1, 1) * 42}%`;
    dot.style.top = `${50 + clamp(y, -1, 1) * 42}%`;
  };
  return el;
}

function vbar(label) {
  const i = h('i');
  const el = h('div', null, h('div', { class: 'pad-vbar' }, i), h('div', { class: 'pad-cap' }, label));
  el.set = (v) => {
    i.style.height = `${(clamp(v, 0, 1) * 100).toFixed(1)}%`;
  };
  return el;
}

function checkbox(label, title, onchange) {
  const c = h('input', { type: 'checkbox', title });
  c.addEventListener('change', () => onchange(c.checked));
  const el = h('label', { class: 'pad-chk', title }, c, label);
  el.input = c;
  el.set = (on) => {
    if (document.activeElement !== c) c.checked = !!on;
  };
  return el;
}

const num3 = (v) => (isNum(v) ? Number(v).toFixed(2) : '---');

export class ControllerPanel {
  constructor(pane, store, net, input) {
    this.store = store;
    this.net = net;
    this.input = input;
    this.visible = false;
    this.msg = null;
    this.msgAt = 0;
    this.cam = null;
    this.glance = null;
    this.rumbling = null; // actuator the page last rumbled
    this.browserRumble = storageGet('azos.gs.padRumble', '1') !== '0';
    if (!document.getElementById('pad-css')) document.head.append(h('style', { id: 'pad-css' }, CSS));
    this._build(pane);
    store.on('pad', (m) => this._onMsg(m));
    this.timer = setInterval(() => this._browserRumbleTick(), RUMBLE_EVERY_MS);
  }

  send(cmd) {
    return this.net.send(cmd);
  }

  set(key, value) {
    this.send(`pad set ${key} ${value}`);
  }

  // ------------------------------------------------------------------ layout

  _build(p) {
    const grid = h('div', { class: 'pad-grid' });
    p.append(grid);
    const u = (this.ui = {});

    // Controller: who reads it, which one, tests
    const kv = h('div', { class: 'kv two' });
    u.src = field(kv, 'READ BY', 'big');
    u.dev = field(kv, 'CONTROLLER');
    u.type = field(kv, 'TYPE');
    u.state = field(kv, 'CONTROL');
    u.list = h('div', { class: 'pad-list' });
    u.native = h('div', { class: 'seg' },
      (u.nOn = btn('NATIVE', () => this.send('pad on'), '', 'The simulator reads the controller (no window focus needed)')),
      (u.nOff = btn('BROWSER', () => this.send('pad off'), '', 'This page reads the controller (needs focus)')));
    u.hint = h('p', { class: 'hint' });
    u.rumbleChk = checkbox('rumble through the browser when the simulator cannot', 'Gamepad API dual-rumble fallback', (on) => {
      this.browserRumble = on;
      storageSet('azos.gs.padRumble', on ? '1' : '0');
    });
    u.rumbleChk.set(this.browserRumble);
    grid.append(card('Controller', kv, u.list,
      h('div', { class: 'row' }, u.native,
        btn('TEST', () => this.send('pad test'), 'warn', 'Rumble pattern, trigger resistance and alert colours for 1.5 s'),
        btn('LIST', () => this.send('pad list'), '', 'List the controllers in the events log')),
      u.rumbleChk, u.hint));

    // Live inputs
    u.ls = stick('LEFT');
    u.rs = stick('RIGHT');
    u.l2 = vbar('L2');
    u.r2 = vbar('R2');
    u.btns = {};
    const bw = h('div', { class: 'pad-btns' });
    for (const [i, label] of BTNS) {
      u.btns[i] = h('span', null, label);
      bw.append(u.btns[i]);
    }
    const ikv = h('div', { class: 'kv' });
    u.in = { lon: field(ikv, 'LON'), lat: field(ikv, 'LAT'), coll: field(ikv, 'COLL'), ped: field(ikv, 'PED') };
    grid.append(card('Inputs', h('div', { class: 'pad-sticks' }, u.ls, u.rs, u.l2, u.r2), bw,
      h('div', { style: 'margin-top:6px' }, ikv),
      h('p', { class: 'hint' }, 'Axes and buttons of the controller in use; LON / LAT / COLL / PED: what it sends to the cockpit.')));

    // Feedback: rumble motors and the effects with their switches
    const fb = h('div', { class: 'pad-bars' });
    u.lo = bar(true);
    u.hi = bar(true);
    u.loV = h('span', { class: 'v' });
    u.hiV = h('span', { class: 'v' });
    fb.append(h('span'), h('span', { class: 'nm', title: 'Heavy, low-frequency motor (left)' }, 'LOW MOTOR'), u.lo, u.loV);
    fb.append(h('span'), h('span', { class: 'nm', title: 'Light, high-frequency motor (right)' }, 'HIGH MOTOR'), u.hi, u.hiV);
    u.fx = {};
    for (const [key, label, title] of FX) {
      const c = h('input', { type: 'checkbox', title: `${title} (pad set fx.${key})` });
      c.addEventListener('change', () => this.set(`fx.${key}`, c.checked ? 1 : 0));
      const b = bar();
      const v = h('span', { class: 'v' });
      fb.append(c, h('span', { class: 'nm', title }, label), b, v);
      u.fx[key] = { c, b, v };
    }
    u.intensity = h('input', { type: 'range', min: 0, max: 1, step: 0.05, style: 'width:120px' });
    u.intensity.addEventListener('change', () => this.set('intensity', Number(u.intensity.value).toFixed(2)));
    u.intV = h('span', { class: 'hint' });
    u.pattern = h('span', { class: 'fv' }, '—');
    grid.append(card('Feedback', h('div', { class: 'row' }, h('label', null, 'INTENSITY'), u.intensity, u.intV), fb,
      h('div', { class: 'row' }, h('label', null, 'PATTERN'), u.pattern)));

    // Cues, triggers and lights
    u.lever = {
      lv: h('div', { class: 'lv' }),
      st: h('div', { class: 'st', title: 'Soft stop at the power limit' }),
      dt: h('div', { class: 'dt', title: 'Detent: hover power or trim' }),
    };
    const lever = h('div', { class: 'pad-lever', title: 'Collective lever' }, u.lever.st, u.lever.dt, u.lever.lv);
    const ckv = h('div', { class: 'kv two' });
    u.cue = {
      stop: field(ckv, 'SOFT STOP'),
      det: field(ckv, 'DETENT'),
      shk: field(ckv, 'SHAKER'),
      trig: field(ckv, 'TRIGGERS L / R'),
      trr: field(ckv, 'TRIG RUMBLE'),
    };
    u.swatch = h('span', { class: 'pad-swatch', title: 'Lightbar' });
    u.player = [0, 1, 2, 3, 4].map(() => h('span', { class: 'pad-dot' }));
    u.mute = h('span', { class: 'pad-dot mute', title: 'Mute LED' });
    const leds = h('div', { class: 'pad-leds' }, u.swatch, h('span', { title: 'Player LEDs: lanes A, B, C' }, ...u.player),
      u.mute, h('span', { class: 'hint' }, 'MUTE'));
    u.outs = {};
    const outRow = h('div', { class: 'row tight' });
    for (const [key, label, title] of OUTS) {
      u.outs[key] = checkbox(label, `${title} (pad set out.${key})`, (on) => this.set(`out.${key}`, on ? 1 : 0));
      outRow.append(u.outs[key]);
    }
    u.coll = h('div', { class: 'seg' },
      (u.cStick = btn('STICK', () => this.set('coll', 'stick'), 'sm', 'Collective rate on the right stick; triggers are the pedals')),
      (u.cR2 = btn('R2', () => this.set('coll', 'r2'), 'sm', 'Collective lever on R2 (adaptive trigger); right stick X is the pedals')));
    u.feel = h('select', { title: 'Pedal trigger resistance (0 off)' });
    for (let i = 0; i <= 8; i++) u.feel.append(h('option', { value: i }, String(i)));
    u.feel.addEventListener('change', () => this.set('pedal_feel', u.feel.value));
    grid.append(card('Cues, triggers and lights',
      h('div', { class: 'row', style: 'align-items:flex-start;flex-wrap:nowrap' }, lever, h('div', { style: 'min-width:0;flex:1' }, ckv)),
      h('div', { class: 'row' }, leds),
      outRow,
      h('div', { class: 'row' }, h('label', null, 'LEVER'), u.coll, h('label', null, 'PEDAL FEEL'), u.feel)));
  }

  // ------------------------------------------------------------------ updates

  _onMsg(m) {
    this.msg = m;
    this.msgAt = performance.now();
    // R1 on the native controller: next camera, as R1 does in the browser
    if (isNum(m.cam)) {
      if (this.cam !== null && m.cam !== this.cam && this.input.onCamera) this.input.onCamera();
      this.cam = m.cam;
    }
    // D-pad left on the native controller: glance at the panel, as in the browser
    if (isNum(m.glance)) {
      if (this.glance !== null && m.glance !== this.glance && this.input.onGlance) this.input.onGlance();
      this.glance = m.glance;
    }
    if (this.visible) this._draw(m);
  }

  _draw(m) {
    const u = this.ui;
    const native = !!(m.enabled && m.connected);
    setText(u.src, native ? 'SIMULATOR (NATIVE)' : (this.input.source === 'gamepad' ? 'BROWSER' : 'NONE'));
    u.src.className = 'fv big ' + (native ? 'c-green' : 'c-amber');
    setText(u.dev, m.connected ? m.name : (this.input.padName || '—'));
    setText(u.type, m.connected ? `${m.kind || '?'}${m.conn ? ' · ' + m.conn : ''}` : (m.backend === 'sdl' ? 'none found' : '—'));
    let state;
    if (native) state = m.active ? 'controller flies' : 'move a stick to take control';
    else state = this.input.source === 'gamepad' ? 'browser gamepad flies (focus needed)' : 'keyboard';
    setText(u.state, state);
    u.nOn.classList.toggle('on', !!m.enabled);
    u.nOff.classList.toggle('on', !m.enabled);
    u.nOn.disabled = m.backend !== 'sdl';

    // controller list
    const list = Array.isArray(m.list) ? m.list : [];
    const key = JSON.stringify(list);
    if (key !== this.listKey) {
      this.listKey = key;
      u.list.textContent = '';
      list.forEach((d, i) => {
        u.list.append(h('div', { class: 'pad-dev' },
          h('span', { class: 'nm', title: d.name }, `${i}: ${d.name}`),
          h('span', { class: 'hint' }, d.kind || ''),
          d.open ? h('span', { class: 'badge green' }, 'IN USE') : btn('SELECT', () => this.send(`pad select ${i}`), 'sm')));
      });
    }
    let hint = '';
    if (m.backend !== 'sdl') {
      hint = 'Simulator built without SDL3 (sh tools/get_sdl3.sh, then make): this page reads the controller while it has the focus, and rumbles it through the browser. Triggers and LEDs need the native controller.';
    } else if (!m.enabled) {
      hint = m.error ? `Native controller off: ${m.error}.` : 'Native controller off: this page reads the controller.';
    } else if (!m.connected) {
      hint = 'No controller found: connect one by USB or Bluetooth.';
    } else if (m.conn === 'bluetooth' && m.caps && !m.caps.ds5 && m.kind === 'PS5') {
      hint = 'Bluetooth: adaptive triggers and LEDs need the enhanced reports SDL turns on once the controller is opened.';
    } else {
      hint = 'The simulator reads the controller in the background: an image generator can have the focus.';
    }
    setText(u.hint, hint);

    // inputs: the native controller, or the page's gamepad when the page reads it
    let ax = (m.raw && m.raw.ax) || [];
    let b = (m.raw && m.raw.btn) || 0;
    let inn = m.in || {};
    const gp = !native && this.input.source === 'gamepad' ? this.input._pad() : null;
    if (gp) {
      const bv = (i) => (gp.buttons[i] ? Number(gp.buttons[i].value) || 0 : 0);
      ax = [gp.axes[0], gp.axes[1], gp.axes[2], gp.axes[3], bv(6), bv(7)];
      b = gp.buttons.reduce((acc, x, i) => (x && x.pressed && i < 32 ? acc | (1 << i) : acc), 0);
      inn = { lon: this.input.lon, lat: this.input.lat, coll: this.input.coll, ped: this.input.ped };
    }
    u.ls.set(ax[0] || 0, ax[1] || 0);
    u.rs.set(ax[2] || 0, ax[3] || 0);
    u.l2.set(ax[4] || 0);
    u.r2.set(ax[5] || 0);
    for (const [i] of BTNS) u.btns[i].classList.toggle('on', ((b >>> i) & 1) === 1);
    setText(u.in.lon, num3(inn.lon));
    setText(u.in.lat, num3(inn.lat));
    setText(u.in.coll, num3(inn.coll));
    setText(u.in.ped, num3(inn.ped));

    // feedback
    const r = m.rumble || {};
    u.lo.set(r.lo);
    u.hi.set(r.hi);
    setText(u.loV, num3(r.lo));
    setText(u.hiV, num3(r.hi));
    const s = m.settings || {};
    for (const [k] of FX) {
      const f = u.fx[k];
      const lv = m.fx ? m.fx[k] : 0;
      f.b.set(lv);
      setText(f.v, num3(lv));
      if (document.activeElement !== f.c) f.c.checked = !!(s.fx && s.fx[k]);
    }
    if (isNum(s.intensity) && document.activeElement !== u.intensity) u.intensity.value = s.intensity;
    setText(u.intV, isNum(s.intensity) ? `${Math.round(s.intensity * 100)} %` : '');
    setText(u.pattern, m.pattern || '—');

    // cues, triggers, lights
    const c = m.cue || {};
    const y = (v) => `${((1 - clamp(v, 0, 1)) * 100).toFixed(1)}%`;
    u.lever.lv.style.top = y(isNum(inn.coll) && (native || gp) ? inn.coll : this.store.get('fcs.pilot_coll') || 0);
    u.lever.st.style.display = c.valid && c.stop < 1 ? '' : 'none';
    u.lever.st.style.top = y(c.stop);
    u.lever.dt.style.display = c.valid && c.detent >= 0 ? '' : 'none';
    u.lever.dt.style.top = y(c.detent);
    setText(u.cue.stop, c.valid && c.stop < 1
      ? `${num3(c.stop)} ${STOP_SRC[c.stop_src] || ''}${c.oei ? ' OEI' : ''}${c.push > 0 ? ` · PUSH ${num3(c.push)}` : ''}`
      : (c.valid ? 'none' : '—'));
    setText(u.cue.det, c.valid && c.detent >= 0 ? num3(c.detent) : '—');
    const src = SHAKE_SRC.filter(([bit]) => (c.src & bit) !== 0).map(([, n]) => n).join(' ');
    setText(u.cue.shk, c.valid && c.shaker > 0 ? `${num3(c.shaker)} ${src}` : '0');
    u.cue.shk.className = 'fv ' + (c.shaker > 0 ? 'c-amber' : '');
    const t = Array.isArray(m.trig) ? m.trig : [];
    setText(u.cue.trig, `${t[0] || '—'} / ${t[1] || '—'}`);
    const tr = Array.isArray(m.trig_rumble) ? m.trig_rumble : [0, 0];
    setText(u.cue.trr, `${num3(tr[0])} / ${num3(tr[1])}`);
    const led = m.led || {};
    const rgb = Array.isArray(led.rgb) ? led.rgb : [0, 0, 0];
    u.swatch.style.background = `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`;
    u.player.forEach((d, i) => d.classList.toggle('on', ((led.player >>> i) & 1) === 1));
    u.mute.classList.toggle('on', !!led.mute);
    for (const [k] of OUTS) u.outs[k].set(s.out && s.out[k]);
    u.cStick.classList.toggle('on', s.coll === 'stick');
    u.cR2.classList.toggle('on', s.coll === 'r2');
    if (isNum(s.pedal_feel) && document.activeElement !== u.feel) u.feel.value = String(s.pedal_feel);
  }

  tick() {
    // drawing follows the messages (30 Hz); nothing to do per animation frame
  }

  // ------------------------------------------------------------------ browser rumble fallback

  /** The page's gamepad when the page flies with it and the simulator has no native controller. */
  _fallbackPad() {
    const st = this.store.status && this.store.status.pad;
    const nativeOwns = !!(st && st.enabled && st.connected);
    if (nativeOwns || !this.browserRumble || this.input.source !== 'gamepad' || !this.input.focused) return null;
    const gp = this.input._pad();
    return gp && gp.vibrationActuator ? gp : null;
  }

  _browserRumbleTick() {
    const gp = this._fallbackPad();
    const act = gp ? gp.vibrationActuator : null;
    const m = this.msg;
    const fresh = m && performance.now() - this.msgAt < STALE_MS && !(this.store.status && this.store.status.paused);
    const lo = act && fresh && m.rumble ? clamp(Number(m.rumble.lo) || 0, 0, 1) : 0;
    const hi = act && fresh && m.rumble ? clamp(Number(m.rumble.hi) || 0, 0, 1) : 0;
    if (this.rumbling && (this.rumbling !== act || (lo === 0 && hi === 0))) {
      try {
        if (this.rumbling.reset) this.rumbling.reset().catch(() => {});
      } catch {
        /* the pad has gone */
      }
      this.rumbling = null;
    }
    if (!act || (lo === 0 && hi === 0)) return;
    try {
      const p = act.playEffect('dual-rumble', { startDelay: 0, duration: RUMBLE_MS, strongMagnitude: lo, weakMagnitude: hi });
      if (p && p.catch) p.catch(() => {});
      this.rumbling = act;
    } catch {
      /* not supported */
    }
  }
}
