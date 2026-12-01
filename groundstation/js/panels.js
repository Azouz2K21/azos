// Tabbed control panels along the bottom: scenarios, engines, autopilot, FCS lanes, actuators
// (actuators.js), fault injection, weather/simulation, maintenance, built-in tests (bit.js), AZOS
// operating system (os.js), avionics buses (buses.js), game controller (controller.js), signal
// monitor, values table, events log and help.
// Every command string follows docs/icd/ground-station-protocol.md.

import { h, fmt, fmtAuto, fmtTime, isNum, clamp, KT_PER_MPS, storageGet, storageSet, setText, setClass } from './util.js';
import { SignalMonitor, ValuesTable, VotingChart } from './charts.js';
import { ActuatorsPanel } from './actuators.js';
import { BitView } from './bit.js';
import { BusPanel } from './buses.js';
import { ControllerPanel } from './controller.js';
import { DrivetrainDisplay } from './drivetrain.js';
import { igCard } from './ig.js';
import { MissionPanel } from './mission.js';
import { OsView } from './os.js';
import { worldCard } from './world/world_panel.js';

const TABS = [
  ['scn', 'SCENARIOS'], ['eng', 'ENGINES'], ['ap', 'AUTOPILOT'], ['mis', 'MISSION'], ['fcs', 'FCS'], ['act', 'ACTUATORS'],
  ['fault', 'FAULTS'], ['env', 'WEATHER / SIM'], ['maint', 'MAINT'], ['bit', 'BIT'], ['os', 'OS'], ['bus', 'BUS'], ['pad', 'CONTROLLER'],
  ['sig', 'SIGNALS'], ['val', 'VALUES'], ['ev', 'EVENTS'], ['help', 'HELP'],
];

const SCN_CAT_HINT = {
  Normal: 'Start anywhere: on the pad, in a hover, in cruise or on an approach.',
  Emergencies: 'Engine, tail rotor and hydraulic failures at set times.',
  Systems: 'Flight computer and sensor failures: watch the voting on the FCS tab.',
  Weather: 'Wind, gusts, microburst, hot and high, fog and night.',
  Training: 'Failures at random times: find them and deal with them.',
};

const WX_PRESETS = [
  ['calm', 'CALM'], ['breezy', 'BREEZY'], ['gusty', 'GUSTY'], ['storm', 'STORM'],
  ['hot_high', 'HOT & HIGH'], ['fog', 'FOG'], ['night', 'NIGHT'], ['cold', 'COLD'],
];

// Drive-train, engine oil and fuel failures: system -> unit -> modes ("fault <system> <unit> <mode>").
const DT_FAULTS = {
  fuel: { 1: ['starve', 'pump', 'xfer', 'filter', 'none'], 2: ['starve', 'pump', 'xfer', 'filter', 'none'], main: ['leak', 'none'] },
  oil: { 1: ['leak', 'hot', 'none'], 2: ['leak', 'hot', 'none'], mgb: ['loss', 'none'] },
  chip: { eng1: ['on', 'none'], eng2: ['on', 'none'], mgb: ['on', 'none'], tgb: ['on', 'none'] },
  freewheel: { 1: ['slip', 'none'], 2: ['slip', 'none'] },
  vib: { mr: ['on', 'none'], tr: ['on', 'none'] },
};

// [label, commands, what happens]
const QUICK_FAILS = [
  ['ENG 1 OUT', ['fault eng 1 flameout'], 'Engine 1 flames out and will not relight'],
  ['ENG 2 OUT', ['fault eng 2 flameout'], 'Engine 2 flames out and will not relight'],
  ['BOTH ENGINES', ['fault eng 1 flameout', 'fault eng 2 flameout'], 'Dual engine failure: autorotation'],
  ['ENG 1 BLOW-OUT', ['fault eng 1 blowout'], 'Engine 1 goes out for 0.2 s; the FADEC relights it'],
  ['HYD 1', ['fault hyd 1 fail'], 'Hydraulic system 1 fails: servos at reduced rate'],
  ['HYD 2', ['fault hyd 2 fail'], 'Hydraulic system 2 fails: servos at reduced rate'],
  ['TAIL ROTOR DRIVE', ['fault tr drive'], 'Tail rotor drive fails: no anti-torque. Lower the collective.'],
  ['LANE B HARDOVER', ['fault lane B hardover'], 'Flight computer lane B drives its servos hard over'],
  ['ENG 1 STARVE', ['fault fuel 1 starve'], 'Engine 1 feed line blocked: FUEL 1 PRESS, flame-out 3 s later'],
  ['BOOST PUMP 2', ['fault fuel 2 pump'], 'Supply-tank boost pump 2 fails: suction feed only (flame-out at altitude)'],
  ['FUEL LEAK', ['fault fuel main leak 600'], 'Main tank leaks 600 kg/h: FUEL LEAK within a minute'],
  ['MGB OIL LOSS', ['fault oil mgb loss'], 'Main gearbox oil pressure lost: land as soon as possible'],
  ['MGB CHIP', ['fault chip mgb on'], 'Metal on the main gearbox chip detector'],
  ['FREEWHEEL 1', ['fault freewheel 1 slip'], 'Engine 1 freewheel slips: N2 overspeed, the FADEC shuts it down'],
  ['RANDOM', ['fault random'], 'One failure picked at random'],
];

/** Set an input from the simulator unless the user is typing in it. */
function syncInput(el, v, dp) {
  if (!isNum(v) || document.activeElement === el) return;
  const s = String(+Number(v).toFixed(dp));
  if (el.value !== s) el.value = s;
}

// Autopilot buttons: [btn name, label, accepted spellings in status.modes.ap / armed]
const AP_BTNS = [
  ['ap_alt', 'ALT', ['ALT', 'ALTHOLD', 'ALTHLD']],
  ['ap_hdg', 'HDG', ['HDG', 'HDGHOLD', 'HDGSEL']],
  ['ap_spd', 'SPD', ['SPD', 'SPEED', 'IAS', 'SPDHOLD']],
  ['ap_nav', 'NAV', ['NAV', 'WP', 'WPT']],
  ['hover', 'HOVER', ['HOVER', 'HOV', 'HOVERHOLD']],
  ['auto_to', 'AUTO T/O', ['AUTOTO', 'TO', 'TAKEOFF', 'AUTOTAKEOFF', 'ATO']],
  ['auto_land', 'AUTO LAND', ['AUTOLAND', 'LAND', 'ALAND', 'LDG']],
];
const normMode = (s) => String(s).toUpperCase().replace(/[^A-Z0-9]/g, '');

const SENSORS = ['imu', 'ahrs', 'air', 'radalt', 'gnss', 'incept', 'lvdt', 'nr'];
const SENSOR_HINT = {
  imu: 'deg/s', ahrs: 'deg', air: 'm/s', radalt: 'm', gnss: 'm', incept: '-1..1', lvdt: '-1..1', nr: '%',
};
const SENSOR_MODES = ['none', 'freeze', 'bias', 'noise', 'hardover', 'invalid', 'drift'];
const VALUE_MODES = new Set(['bias', 'noise', 'hardover', 'drift']);
const LANES = ['A', 'B', 'C'];
// raw flight-sensor faults (sim/sensors.c): kind -> modes
const RAW_FAULTS = {
  pitot: ['blocked', 'blocked_sealed', 'heater', 'water', 'none'],
  static: ['blocked', 'none'],
  tat: ['heater', 'open', 'stuck', 'none'],
  mag: ['bias', 'stuck', 'invalid', 'none'],
  imu_hw: ['status', 'overtemp', 'selftest', 'none'],
};
// sensor-noise groups of the "noise <group> <scale>" command
const NOISE_GROUPS = ['all', 'imu', 'ahrs', 'air', 'radalt', 'gnss', 'incept', 'lvdt', 'nr', 'eng', 'hyd', 'btn', 'vib', 'mag', 'tat'];

// Engine control state machine (P1), drawn as a diagram with the active state lit.
const ENG_NODES = {
  OFF: [30, 14], CRANK: [90, 14], LIGHTOFF: [150, 14], ACCEL: [210, 14], IDLE: [270, 14], FLY: [330, 14], OEI: [390, 14],
  ABORT: [90, 74], MOTOR: [180, 74], SHUTDOWN: [270, 74], RELIGHT: [330, 74], FAILED: [390, 74],
};
const ENG_EDGES = [
  ['OFF', 'CRANK'], ['CRANK', 'LIGHTOFF'], ['LIGHTOFF', 'ACCEL'], ['ACCEL', 'IDLE'], ['IDLE', 'FLY'], ['FLY', 'OEI'],
  ['CRANK', 'ABORT'], ['LIGHTOFF', 'MOTOR'], ['ACCEL', 'MOTOR'], ['MOTOR', 'ABORT'], ['IDLE', 'SHUTDOWN'],
  ['FLY', 'RELIGHT'], ['RELIGHT', 'FAILED'], ['OEI', 'FAILED'],
];
const ENG_STATE_CLASS = {
  FLY: 'c-green', IDLE: 'c-white', CRANK: 'c-cyan', LIGHTOFF: 'c-cyan', ACCEL: 'c-cyan', OEI: 'c-amber',
  RELIGHT: 'c-amber', SHUTDOWN: 'c-amber', MOTOR: 'c-amber', FAILED: 'c-red', ABORT: 'c-red',
};
const ENG_STATE_VAR = { 'c-green': '--green', 'c-white': '--white', 'c-cyan': '--cyan', 'c-amber': '--amber', 'c-red': '--red' };
let engDiagramCount = 0;

function engineDiagram() {
  const NS = 'http://www.w3.org/2000/svg';
  const mk = (tag, attrs) => {
    const el = document.createElementNS(NS, tag);
    for (const [k, v] of Object.entries(attrs)) el.setAttribute(k, String(v));
    return el;
  };
  engDiagramCount += 1;
  const arrowId = `eng-arrow-${engDiagramCount}`;
  const svg = mk('svg', { viewBox: '0 0 420 88', class: 'eng-diagram', role: 'img', 'aria-label': 'Engine control states' });
  const defs = mk('defs', {});
  const marker = mk('marker', { id: arrowId, viewBox: '0 0 6 6', refX: 5, refY: 3, markerWidth: 6, markerHeight: 6, orient: 'auto' });
  marker.append(mk('path', { d: 'M0,0 L6,3 L0,6 z', class: 'eng-arrow' }));
  defs.append(marker);
  svg.append(defs);
  const W = 27;
  const H = 10;
  for (const [a, b] of ENG_EDGES) {
    const [x1, y1] = ENG_NODES[a];
    const [x2, y2] = ENG_NODES[b];
    const sx = y1 === y2 ? Math.sign(x2 - x1) * W : 0;
    const sy = y1 === y2 ? 0 : Math.sign(y2 - y1) * H;
    svg.append(mk('line', { x1: x1 + sx, y1: y1 + sy, x2: x2 - sx, y2: y2 - sy, class: 'eng-edge', 'marker-end': `url(#${arrowId})` }));
  }
  const nodes = {};
  for (const [name, [x, y]] of Object.entries(ENG_NODES)) {
    const g = mk('g', { class: 'eng-node' });
    g.append(mk('rect', { x: x - W, y: y - H, width: 2 * W, height: 2 * H, rx: 3 }));
    const t = mk('text', { x, y: y + 3.6, 'text-anchor': 'middle' });
    t.textContent = name;
    g.append(t);
    svg.append(g);
    nodes[name] = g;
  }
  let shown = '';
  return {
    el: svg,
    set(state) {
      if (state === shown) return;
      shown = state;
      for (const [name, g] of Object.entries(nodes)) {
        const on = name === state;
        g.classList.toggle('on', on);
        g.style.setProperty('--eng-col', on ? `var(${ENG_STATE_VAR[ENG_STATE_CLASS[name]] || '--white'})` : 'transparent');
      }
    },
  };
}

function card(title, ...kids) {
  return h('div', { class: 'card' }, h('h3', null, title), ...kids);
}

function seg(options, onPick, cls = '') {
  const wrap = h('div', { class: 'seg ' + cls });
  const btns = {};
  for (const o of options) {
    const [val, label] = Array.isArray(o) ? o : [o, o];
    btns[val] = h('button', { class: 'btn', onclick: () => onPick(val) }, label);
    wrap.append(btns[val]);
  }
  wrap.set = (val) => {
    for (const k in btns) btns[k].classList.toggle('on', k === String(val));
  };
  wrap.btns = btns;
  return wrap;
}

function select(options, value) {
  const s = h('select');
  for (const o of options) {
    const [v, l] = Array.isArray(o) ? o : [o, o];
    s.append(h('option', { value: v }, l));
  }
  if (value !== undefined) s.value = value;
  return s;
}

function btn(label, onclick, cls = '', title) {
  return h('button', { class: 'btn ' + cls, onclick, title }, label);
}

function field(kvEl, label, cls = '') {
  const v = h('span', { class: 'fv ' + cls }, '---');
  kvEl.append(h('span', { class: 'fk' }, label), v);
  return v;
}

export class Panels {
  constructor(tabBar, body, store, net, input) {
    this.store = store;
    this.net = net;
    this.input = input;
    this.tabs = {};
    this.panes = {};
    this.active = null;
    this.ui = {};

    for (const [id, label] of TABS) {
      const tb = h('button', { class: 'tab', onclick: () => this.show(id) }, label);
      tabBar.append(tb);
      this.tabs[id] = tb;
      const pane = h('div', { class: 'pane pane-' + id });
      body.append(pane);
      this.panes[id] = pane;
    }

    this._scenarios(this.panes.scn);
    this._engines(this.panes.eng);
    this._autopilot(this.panes.ap);
    this.mission = new MissionPanel(this.panes.mis, store, net, input);
    this._fcs(this.panes.fcs);
    this.acts = new ActuatorsPanel(this.panes.act, store, (c) => this.send(c));
    this._faults(this.panes.fault);
    this._env(this.panes.env);
    this._maint(this.panes.maint);
    this.bitView = new BitView(this.panes.bit, store);
    this.os = new OsView(this.panes.os, store);
    this.bus = new BusPanel(this.panes.bus, store, net);
    this.pad = new ControllerPanel(this.panes.pad, store, net, input);
    this.monitor = new SignalMonitor(this.panes.sig, store);
    this.values = new ValuesTable(this.panes.val, store);
    this._events(this.panes.ev);
    this._help(this.panes.help);

    store.on('status', (s) => this._status(s));
    store.on('scenarios', (m) => this._scnList(m));
    if (store.scenarios) this._scnList(store.scenarios);

    // un-focus buttons after a click so the keyboard keeps flying the aircraft
    body.addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (b) b.blur();
    });

    const want = new URLSearchParams(location.search).get('tab') || storageGet('azos.gs.tab', 'sig');
    this.show(this.tabs[want] ? want : 'sig');
  }

  send(cmd) {
    return this.net.send(cmd);
  }

  resetSim(cond) {
    this.send(`sim reset ${cond}`);
    this.input.onReset(cond);
  }

  /** Start a scenario; the collective lever goes where the start needs it. */
  runScenario(id) {
    const sc = (this.scnById || {})[id];
    this.send(`scn run ${id}`);
    this.input.onReset(sc && sc.start !== 'air' ? 'ground' : 'hover');
  }

  // ------------------------------------------------------------------ scenarios

  _scenarios(p) {
    const grid = h('div', { class: 'cards fill', style: 'grid-template-columns: minmax(0, 2.3fr) minmax(0, 1fr) minmax(0, 1.25fr)' });
    p.append(grid);
    this.ui.scnList = h('div', { class: 'scn-list' }, h('div', { class: 'hint' }, 'Waiting for the simulator…'));
    grid.append(card('Scenarios', this.ui.scnList));

    const kv = h('div', { class: 'kv two' });
    this.ui.scn = {
      name: field(kv, 'RUNNING', 'big'),
      t: field(kv, 'SINCE RELEASE'),
      pend: field(kv, 'TIMED EVENTS'),
      next: field(kv, 'NEXT IN'),
    };
    this.ui.scnDesc = h('p', { class: 'hint' });
    this.ui.scnId = '';
    grid.append(card('Now', kv, this.ui.scnDesc,
      h('div', { class: 'row' },
        btn('RESTART', () => { if (this.ui.scnId) this.runScenario(this.ui.scnId); }, 'warn', 'Run the same scenario again'),
        btn('STOP', () => this.send('scn stop'), 'danger', 'Cancel the scenario\'s timed events; the flight goes on'))));

    // start anywhere
    this.startKind = 'air';
    const num = (v, min, max, step) => h('input', { type: 'number', value: v, min, max, step, style: 'width:74px' });
    const sN = num(0, -50000, 50000, 100);
    const sE = num(0, -50000, 50000, 100);
    const sH = num(150, 3, 3000, 10);
    const sHdg = num(0, 0, 359, 5);
    const sSpd = num(30, 0, 75, 5);
    const sVs = num(0, -8, 8, 0.5);
    const airRows = [];
    const preview = h('div', { class: 'code' });
    const build = () => {
      const k = this.startKind;
      const v = (el, dp) => +(Number(el.value) || 0).toFixed(dp);
      let c = `start ${k} n=${v(sN, 0)} e=${v(sE, 0)} hdg=${v(sHdg, 0)}`;
      if (k === 'air') c += ` height=${v(sH, 0)} speed=${v(sSpd, 1)} vs=${v(sVs, 1)}`;
      return c;
    };
    const upd = () => {
      for (const r of airRows) r.style.display = this.startKind === 'air' ? '' : 'none';
      setText(preview, build());
    };
    const kind = seg([['air', 'IN THE AIR'], ['ground_run', 'GROUND, ROTOR TURNING'], ['ground', 'GROUND, ENGINES OFF']],
      (v) => { this.startKind = v; kind.set(v); upd(); });
    kind.set('air');
    const row = (label, el, unit) => h('div', { class: 'row' }, h('label', null, label), el, h('span', { class: 'hint' }, unit));
    const rH = row('HEIGHT', sH, 'm above ground');
    const rSpd = row('SPEED', sSpd, 'm/s airspeed (≤ 10: ground speed)');
    const rVs = row('CLIMB', sVs, 'm/s (descent < 0)');
    airRows.push(rH, rSpd, rVs);
    for (const el of [sN, sE, sH, sHdg, sSpd, sVs]) el.addEventListener('input', upd);
    const go = btn('START HERE', () => {
      this.send(build());
      this.input.onReset(this.startKind === 'air' ? 'hover' : 'ground');
    }, 'warn');
    grid.append(card('Start anywhere', h('div', { class: 'row' }, kind),
      row('NORTH', sN, 'm from the pad'), row('EAST', sE, 'm from the pad'), row('HEADING', sHdg, 'deg'),
      rH, rSpd, rVs, preview, h('div', { class: 'row' }, go),
      h('p', { class: 'hint' }, 'The aircraft starts trimmed in the present weather, engines in FLY (except "engines off"), and is handed to the flight control system once the lanes are engaged. Below 15 m/s over the ground the FCS flies its hover law, which slows to a hover over the ground: in a strong headwind start faster.')));
    upd();
  }

  _scnList(m) {
    const list = Array.isArray(m && m.list) ? m.list : [];
    this.scnById = {};
    const wrap = this.ui.scnList;
    wrap.textContent = '';
    if (!list.length) {
      wrap.append(h('div', { class: 'hint' }, 'No scenarios: the simulator found no scenarios/*.scn files.'));
      return;
    }
    let cat = null;
    let grp = null;
    for (const sc of list) {
      this.scnById[sc.id] = sc;
      if (sc.category !== cat) {
        cat = sc.category;
        grp = h('div', { class: 'scn-items' });
        wrap.append(h('div', { class: 'scn-cat' }, h('b', null, cat), h('span', { class: 'hint' }, SCN_CAT_HINT[cat] || '')), grp);
      }
      const item = h('div', { class: 'scn-item', title: sc.desc },
        h('div', { class: 'scn-head' }, h('span', { class: 'scn-name' }, sc.name), btn('RUN', () => this.runScenario(sc.id), 'sm warn')),
        h('div', { class: 'scn-desc' }, sc.desc));
      item.dataset.id = sc.id;
      grp.append(item);
    }
    this.scnRunning = null;
  }

  show(id) {
    this.active = id;
    for (const k in this.tabs) {
      this.tabs[k].classList.toggle('active', k === id);
      this.panes[k].classList.toggle('active', k === id);
    }
    if (id === 'ev') this.tabs.ev.classList.remove('alert');
    this.monitor.visible = id === 'sig';
    this.values.visible = id === 'val';
    this.voting.visible = id === 'fcs';
    this.bus.setVisible(id === 'bus');
    this.dtDisp.visible = id === 'eng';
    this.mission.visible = id === 'mis';
    if (id === 'mis') this.mission.needDraw = true;
    if (id === 'os') this.os.show();
    else this.os.visible = false;
    if (id === 'bit') this.bitView.show();
    else this.bitView.visible = false;
    this.pad.visible = id === 'pad';
    this.acts.visible = id === 'act';
    if (id === 'sig') this.monitor.needDraw = true;
    if (id === 'val') this.values.last = 0;
    storageSet('azos.gs.tab', id);
  }

  tick(now) {
    this.monitor.draw(now);
    this.values.tick(now);
    this.voting.draw(now);
    this.bus.tick(now);
    this.dtDisp.draw(now);
    this.acts.tick(now);
    this.mission.tick(now);
  }

  // ------------------------------------------------------------------ engines

  _engines(p) {
    const grid = h('div', { class: 'cards', style: 'grid-template-columns: repeat(2, minmax(0, 1fr)) minmax(0, 2.2fr) minmax(0, 0.9fr)' });
    p.append(grid);
    this.ui.eng = [1, 2].map((n) => {
      const sw = seg(['OFF', 'IDLE', 'FLY'], (v) => this.send(`sw eng${n} ${v}`), 'big');
      const kv = h('div', { class: 'kv' });
      const f = {
        state: field(kv, 'STATE', 'big'),
        sw: field(kv, 'SWITCH'),
        n1: field(kv, 'N1 %'),
        tot: field(kv, 'TOT °C'),
        tq: field(kv, 'TQ %'),
        wf: field(kv, 'FUEL FLOW'),
        run: field(kv, 'RUNNING'),
        abort: field(kv, 'LAST ABORT'),
        rel: field(kv, 'RELIGHTS'),
      };
      const diag = engineDiagram();
      grid.append(card(`Engine ${n} control switch`, h('div', { class: 'row' }, sw), kv, diag.el));
      return { sw, f, diag };
    });
    const kv = h('div', { class: 'kv two' });
    this.ui.rotor = {
      nr: field(kv, 'NR (TRUTH) %', 'big'),
      fnr: field(kv, 'NR (FCS) %'),
      pw: field(kv, 'POWER kW'),
      th: field(kv, 'THRUST kN'),
      tr: field(kv, 'TAIL ROTOR kN'),
      hyd: field(kv, 'HYD 1 / 2 bar'),
    };
    // drive train, engine oil and fuel, as the flight computer reads them
    const dtCanvas = h('canvas', { class: 'dt-canvas' });
    this.dtDisp = new DrivetrainDisplay(dtCanvas, this.store);
    const load = h('input', { type: 'number', value: 560, min: 0, max: 560, step: 10, style: 'width:64px' });
    const setLoad = () => {
      const v = Number(load.value);
      if (load.value !== '' && isNum(v)) this.send(`env fuel ${clamp(v, 0, 560).toFixed(0)}`);
    };
    load.addEventListener('keydown', (e) => {
      if (e.key === 'Enter') setLoad();
    });
    grid.append(card('Drive train and fuel (FCS)', dtCanvas,
      h('div', { class: 'row' }, h('label', null, 'FUEL ON BOARD'), load, h('span', { class: 'hint' }, 'kg'),
        btn('SET', setLoad, 'sm', 'Put this much fuel on board now; also used at the next start (env fuel)'),
        h('span', { class: 'hint' }, 'Full: 560 kg (main 500, supply tanks 2 × 30). Red marks: FCS limits.'))));
    grid.append(card('Rotor', kv,
      h('ol', { class: 'hint', style: 'margin:8px 0 0;padding-left:18px;line-height:1.5' },
        h('li', null, 'Engine 1 switch to ', h('b', null, 'IDLE'), '; the FADEC runs CRANK, LIGHTOFF, ACCEL, then IDLE.'),
        h('li', null, 'Engine 2 the same.'),
        h('li', null, 'Both switches to ', h('b', null, 'FLY'), '.'),
        h('li', null, 'Wait for NR in the green arc (97–103 %).'),
        h('li', null, 'Raise the collective above 0.5 (R) to lift off.'),
        h('li', null, 'Shut down: collective down, switches IDLE, then OFF.')),
      h('p', { class: 'hint', style: 'line-height:1.35' }, 'A hot, hung or unlit start aborts and dry-motors the engine for 10 s (MOTOR), then waits in ABORT for the switch to OFF. A flame-out in flight starts an automatic RELIGHT; without a relight in 10 s the engine is FAILED.')));
  }

  // ------------------------------------------------------------------ autopilot

  _autopilot(p) {
    const grid = h('div', { class: 'cards', style: 'grid-template-columns: minmax(0, 1.1fr) minmax(0, 1.3fr) minmax(0, 0.9fr)' });
    p.append(grid);
    const apGrid = h('div', { class: 'ap-grid' });
    this.ui.ap = {};
    for (const [name, label, keys] of AP_BTNS) {
      const b = btn(label, () => this.send(`btn ${name}`));
      apGrid.append(b);
      this.ui.ap[name] = { b, keys: new Set(keys) };
    }
    apGrid.append(btn('AP OFF', () => this.send('btn ap_off'), 'danger', 'Disengage all autopilot modes (Space)'));
    grid.append(card('Autopilot modes', apGrid,
      h('div', { class: 'hint', style: 'margin-top:6px' }, 'Green = engaged, white outline = armed (from status.modes). Space = AP OFF.')));

    // references
    const refs = h('div');
    this.ui.sel = {};
    const refRow = (key, label, unit, attrs, step, toCmd, extra) => {
      const inp = h('input', Object.assign({ type: 'number' }, attrs));
      const now = h('span', { class: 'fv', style: 'min-width:64px' }, '---');
      const set = () => {
        const v = Number(inp.value);
        if (inp.value === '' || !isNum(v)) return;
        this.send(toCmd(v));
      };
      inp.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') set();
      });
      const nudge = (d) => {
        const base = Number(inp.value);
        let v = (isNum(base) && inp.value !== '' ? base : this.ui.sel[key].cur || 0) + d;
        if (key === 'hdg') v = ((v % 360) + 360) % 360;
        inp.value = String(+v.toFixed(1));
        set();
      };
      refs.append(h('div', { class: 'row tight' },
        h('label', null, label), btn('−', () => nudge(-step), 'sm'), inp, btn('+', () => nudge(step), 'sm'),
        h('span', { class: 'hint', style: 'min-width:30px' }, unit), btn('SET', set, 'sm'),
        h('span', { class: 'fk' }, 'NOW'), now, extra || null));
      this.ui.sel[key] = { inp, now, cur: NaN };
    };
    this.ui.spdKt = h('span', { class: 'hint' });
    refRow('hdg', 'HDG', 'deg', { min: 0, max: 359, step: 1, value: 0 }, 10, (v) => `sel hdg ${fmt(((v % 360) + 360) % 360, 1)}`);
    refRow('alt', 'ALT', 'm', { min: 0, max: 3000, step: 1, value: 30 }, 10, (v) => `sel alt ${fmt(v, 1)}`);
    refRow('spd', 'SPD', 'm/s', { min: 0, max: 80, step: 0.5, value: 20 }, 2, (v) => `sel spd ${fmt(v, 1)}`, this.ui.spdKt);
    this.ui.sel.spd.inp.addEventListener('input', () => this._spdHint());
    this._spdHint();
    const wpN = h('input', { type: 'number', step: 10, value: 500 });
    const wpE = h('input', { type: 'number', step: 10, value: 0 });
    const wpNow = h('span', { class: 'fv' }, '---');
    const setWp = () => {
      if (wpN.value === '' || wpE.value === '') return;
      this.send(`sel wp ${fmt(Number(wpN.value), 1)} ${fmt(Number(wpE.value), 1)}`);
    };
    for (const i of [wpN, wpE]) i.addEventListener('keydown', (e) => e.key === 'Enter' && setWp());
    refs.append(h('div', { class: 'row tight' }, h('label', null, 'WP N/E'), wpN, wpE, h('span', { class: 'hint' }, 'm'),
      btn('SET', setWp, 'sm'), h('span', { class: 'fk' }, 'NOW'), wpNow));
    this.ui.wpNow = wpNow;
    grid.append(card('References (sel)', refs));

    const kv = h('div', { class: 'kv two' });
    this.ui.modes = {
      pitch: field(kv, 'PITCH'), roll: field(kv, 'ROLL'), yaw: field(kv, 'YAW'), heave: field(kv, 'HEAVE'),
      ap: field(kv, 'ENGAGED', 'c-green'), armed: field(kv, 'ARMED'),
      cmd: field(kv, 'CMD ALT / HDOT'), cmdv: field(kv, 'CMD VX / VY'),
    };
    grid.append(card('Mode status', kv));
  }

  _spdHint() {
    const v = Number(this.ui.sel.spd.inp.value);
    setText(this.ui.spdKt, isNum(v) ? `= ${fmt(v * KT_PER_MPS, 0)} kt` : '');
  }

  // ------------------------------------------------------------------ FCS

  _fcs(p) {
    const grid = h('div', { class: 'cards fill', style: 'grid-template-columns: repeat(3, minmax(0, 1fr)) minmax(0, 1.55fr)' });
    p.append(grid);
    this.ui.lanes = {};
    for (const L of LANES) {
      const badge = h('span', { class: 'badge' }, '---');
      const kv = h('div', { class: 'kv' });
      const f = {
        state: field(kv, 'STATE'), health: field(kv, 'HEALTH'),
        pbit: field(kv, 'PBIT'), cpu: field(kv, 'CPU %'),
        exec: field(kv, 'MAX EXEC µs'), over: field(kv, 'OVERRUNS'),
        mis: field(kv, 'MISCOMPARES'), faults: field(kv, 'FAULTS'),
        live: field(kv, 'MISCOMP NOW'), claw: field(kv, 'CLAW µs'),
      };
      const impl = h('div', { class: 'fv', style: 'white-space:normal;font-size:12px;color:var(--cyan);margin:4px 0' }, '---');
      const pw = seg(['ON', 'OFF'], (v) => this.send(`sw lane ${L} ${v}`));
      const el = h('div', { class: 'card lane-card' },
        h('h3', null, `Lane ${L}`, badge), impl, kv,
        h('div', { class: 'row', style: 'margin-top:6px' }, h('label', null, 'POWER'), pw));
      grid.append(el);
      this.ui.lanes[L] = { el, badge, f, impl, pw };
    }
    const right = h('div', { style: 'display:flex;flex-direction:column;gap:6px;min-height:0' });
    this.ui.law = seg(['AUTO', 'DIRECT'], (v) => {
      this.lawSw = v;
      this.ui.law.set(v);
      this.send(`sw law ${v}`);
    });
    this.lawSw = 'AUTO';
    this.ui.law.set('AUTO');
    this.ui.lawNow = h('span', { class: 'fv big' }, '---');
    this.ui.phaseNow = h('span', { class: 'fv' }, '---');
    right.append(card('Flight control computer',
      h('div', { class: 'row' }, h('label', null, 'LAW'), this.ui.lawNow, h('span', { class: 'fk' }, 'PHASE'), this.ui.phaseNow),
      h('div', { class: 'row' }, h('label', null, 'DIRECT LAW'), this.ui.law,
        btn('FCC RESET', () => this.send('btn fcc_reset'), 'warn', 'Reset failed lanes (btn fcc_reset)'),
        btn('IBIT', () => this.send('btn ibit'), '', 'Initiated BIT button (btn ibit)'))));
    const vcard = h('div', { class: 'card', style: 'flex:1;display:flex;flex-direction:column;min-height:0' },
      h('h3', null, 'Lane voting: lane commands vs voted (10 s)'));
    right.append(vcard);
    this.voting = new VotingChart(vcard, this.store);
    grid.append(right);
  }

  // ------------------------------------------------------------------ faults

  _faults(p) {
    const grid = h('div', { class: 'cards', style: 'grid-template-columns: minmax(0, 1.7fr) minmax(0, 1.25fr) repeat(5, minmax(0, 1fr)) minmax(0, 1.1fr)' });
    p.append(grid);

    // one-click failures, now or later
    let when = '0';
    const whenSeg = seg([['0', 'NOW'], ['10', 'IN 10 s'], ['30', 'IN 30 s'], ['rnd', 'RANDOM 10–90 s']], (v) => {
      when = v;
      whenSeg.set(v);
    });
    whenSeg.set('0');
    const fire = (cmds) => {
      const t = when === 'rnd' ? 10 + Math.random() * 80 : Number(when);
      for (const c of cmds) this.send(t > 0 ? `at ${t.toFixed(1)} ${c}` : c);
    };
    const quick = h('div', { class: 'quick-grid' });
    for (const [label, cmds, tip] of QUICK_FAILS) quick.append(btn(label, () => fire(cmds), 'warn', tip));
    this.ui.timed = h('span', { class: 'fv' }, '---');
    grid.append(card('Quick failures',
      h('div', { class: 'row' }, h('label', null, 'WHEN'), whenSeg), quick,
      h('div', { class: 'row' }, h('span', { class: 'fk' }, 'WAITING'), this.ui.timed,
        btn('CANCEL', () => this.send('at clear'), 'sm danger', 'Cancel every timed command')),
      h('div', { class: 'hint' }, 'A timed failure stays hidden until it happens. Engine failures in flight trigger an automatic relight first (a flame-out cannot relight).')));
    const injectCard = (title, rows, build) => {
      const preview = h('div', { class: 'code' });
      const upd = () => setText(preview, build());
      const go = btn('INJECT', () => this.send(build()), 'warn');
      const body = h('div');
      for (const [label, ctl] of rows) {
        body.append(h('div', { class: 'row' }, h('label', null, label), ctl));
        ctl.addEventListener('change', upd);
        ctl.addEventListener('input', upd);
      }
      grid.append(card(title, body, preview, h('div', { class: 'row' }, go)));
      upd();
      return upd;
    };

    // sensor fault
    const sSensor = select(SENSORS, 'ahrs');
    const sLane = select(LANES, 'B');
    const sMode = select(SENSOR_MODES, 'bias');
    const sVal = h('input', { type: 'number', step: 'any', value: 10 });
    const valHint = h('span', { class: 'hint' });
    const valWrap = h('span', { class: 'row tight', style: 'margin:0' }, sVal, valHint);
    const sensorCmd = () => {
      const needs = VALUE_MODES.has(sMode.value);
      sVal.disabled = !needs;
      setText(valHint, needs ? SENSOR_HINT[sSensor.value] || '' : '(not used)');
      const v = Number(sVal.value);
      const tail = needs && sVal.value !== '' && isNum(v) ? ` ${+v.toFixed(4)}` : '';
      return `fault ${sSensor.value} ${sLane.value} ${sMode.value}${tail}`;
    };
    const updSensor = injectCard('Sensor fault', [['SENSOR', sSensor], ['LANE', sLane], ['MODE', sMode], ['VALUE', valWrap]], sensorCmd);
    sVal.addEventListener('input', updSensor);

    const lpL = select(LANES, 'B');
    const lpM = select(['none', 'halt', 'hardover', 'babble'], 'halt');
    injectCard('Lane processor', [['LANE', lpL], ['FAULT', lpM]], () => `fault lane ${lpL.value} ${lpM.value}`);
    const enN = select(['1', '2'], '1');
    const enM = select(['none', 'flameout', 'blowout', 'hotstart', 'hungstart'], 'flameout');
    injectCard('Engine', [['ENGINE', enN], ['FAULT', enM]], () => `fault eng ${enN.value} ${enM.value}`);
    const hyN = select(['1', '2'], '1');
    const hyM = select(['none', 'fail'], 'fail');
    injectCard('Hydraulic', [['SYSTEM', hyN], ['FAULT', hyM]], () => `fault hyd ${hyN.value} ${hyM.value}`);
    const rwK = select(Object.keys(RAW_FAULTS), 'pitot');
    const rwL = select(LANES, 'B');
    const rwM = select(RAW_FAULTS.pitot, 'blocked');
    rwK.addEventListener('change', () => {
      rwM.replaceChildren(...RAW_FAULTS[rwK.value].map((m) => h('option', { value: m }, m)));
      rwM.value = RAW_FAULTS[rwK.value][0];
    });
    injectCard('Raw flight sensor', [['SENSOR', rwK], ['LANE', rwL], ['FAULT', rwM]], () => `fault ${rwK.value} ${rwL.value} ${rwM.value}`);
    const acA = select(['fwd', 'left', 'right', 'tail'], 'fwd');
    const acM = select(['none', 'jam', 'slow'], 'slow');
    injectCard('Actuator', [['ACTUATOR', acA], ['FAULT', acM]], () => `fault act ${acA.value} ${acM.value}`);

    // drive train, engine oil and fuel: the units and modes depend on the system
    const dtSys = select(Object.keys(DT_FAULTS), 'fuel');
    const dtUnit = h('select');
    const dtMode = h('select');
    const dtVal = h('input', { type: 'number', value: 150, min: 0, max: 2000, step: 50, style: 'width:64px' });
    const fill = (sel, opts) => {
      const keep = sel.value;
      sel.textContent = '';
      for (const o of opts) sel.append(h('option', { value: o }, o));
      if (opts.includes(keep)) sel.value = keep;
    };
    const dtSync = () => {
      const units = DT_FAULTS[dtSys.value];
      fill(dtUnit, Object.keys(units));
      fill(dtMode, units[dtUnit.value]);
      dtVal.disabled = dtMode.value !== 'leak';
    };
    dtSync();
    dtSys.addEventListener('change', dtSync);
    dtUnit.addEventListener('change', dtSync);
    dtMode.addEventListener('change', dtSync);
    // (the card's own change listeners run after dtSync, so the preview follows the new options)
    injectCard('Drive train, oil, fuel', [['SYSTEM', dtSys], ['UNIT', dtUnit], ['FAULT', dtMode], ['kg/h', dtVal]], () => {
      const v = Number(dtVal.value);
      const tail = dtMode.value === 'leak' && dtVal.value !== '' && isNum(v) ? ` ${clamp(v, 0, 2000).toFixed(0)}` : '';
      return `fault ${dtSys.value} ${dtUnit.value} ${dtMode.value}${tail}`;
    });

    this.ui.inj = h('ul', { class: 'inj-list' });
    grid.append(card('Active injections',
      this.ui.inj,
      h('div', { class: 'row' }, btn('CLEAR ALL', () => this.send('fault clear'), 'danger')),
      h('div', { class: 'hint' }, '× sends the matching "none" command.')));
    this.injSig = null;
  }

  // ------------------------------------------------------------------ environment / sim

  _env(p) {
    const grid = h('div', { class: 'cards', style: 'grid-template-columns: minmax(0, 1.3fr) minmax(0, 1fr) minmax(0, 1.1fr) minmax(0, 1fr) minmax(0, 1fr) minmax(0, 0.9fr) minmax(0, 1.5fr)' });
    p.append(grid);
    const num = (v, min, max, step, w = 64) => h('input', { type: 'number', value: v, min, max, step, style: `width:${w}px` });
    const range = (v, min, max, step) => h('input', { type: 'range', value: v, min, max, step, style: 'width:110px' });
    const row = (label, ...kids) => h('div', { class: 'row' }, h('label', null, label), ...kids);
    const unit = (t) => h('span', { class: 'hint' }, t);
    const W = (this.wx = {});

    // presets and wind
    const presets = h('div', { class: 'quick-grid four' });
    for (const [id, label] of WX_PRESETS) presets.append(btn(label, () => this.send(`env preset ${id}`), 'sm'));
    W.from = num(270, 0, 359, 5);
    W.spd = num(5, 0, 40, 0.5);
    W.turb = range(0.2, 0, 1, 0.05);
    W.turbV = h('span', { class: 'fv' }, '0.20');
    W.turb.addEventListener('input', () => setText(W.turbV, Number(W.turb.value).toFixed(2)));
    W.shear = num(0, 0, 0.5, 0.02, 56);
    W.gust = num(0, 0, 25, 1, 56);
    W.gper = num(8, 1, 120, 1, 56);
    const applyWind = () => {
      const f = ((Number(W.from.value) % 360) + 360) % 360;
      this.send(`env wind ${fmt(f, 0)} ${fmt(clamp(Number(W.spd.value) || 0, 0, 40), 1)} ${Number(W.turb.value).toFixed(2)}`);
      this.send(`env shear ${Number(W.shear.value) || 0}`);
      this.send(`env gust ${Number(W.gust.value) || 0} ${Number(W.gper.value) || 8}`);
    };
    this.ui.windNow = h('span', { class: 'fv' }, '---');
    grid.append(card('Weather presets and wind', presets,
      row('FROM', W.from, unit('deg'), h('label', null, 'SPEED'), W.spd, unit('m/s')),
      row('TURB', W.turb, W.turbV),
      row('SHEAR', W.shear, unit('exponent: 0.14 open ground, 0.25 towns')),
      row('GUSTS', W.gust, unit('m/s, every'), W.gper, unit('s')),
      h('div', { class: 'row' }, btn('APPLY WIND', applyWind, 'on'), btn('RESET ALL', () => this.send('env reset'), 'sm danger', 'ISA sea level, calm, clear, noon')),
      h('div', { class: 'row' }, h('span', { class: 'fk' }, 'AT THE AIRCRAFT'), this.ui.windNow)));

    // air: temperature, elevation, density altitude
    W.oat = num(15, -50, 55, 1);
    W.elev = num(0, -400, 5000, 50, 72);
    const kvA = h('div', { class: 'kv two' });
    this.ui.atm = { da: field(kvA, 'DENSITY ALT', 'big'), sig: field(kvA, 'DENSITY RATIO'), oat: field(kvA, 'OAT AT AIRCRAFT') };
    grid.append(card('Air',
      row('TEMP', W.oat, unit('°C at the field')),
      row('FIELD', W.elev, unit('m above sea level')),
      h('div', { class: 'row' }, btn('APPLY', () => {
        this.send(`env temp ${Number(W.oat.value) || 0}`);
        this.send(`env elev ${Number(W.elev.value) || 0}`);
      }, 'on')),
      kvA,
      h('p', { class: 'hint' }, 'Hot or high air is thin: the rotor needs more power and the engines give less (TOT limit 850 °C).')));

    // sky: visibility, cloud, rain, time
    W.vis = num(20000, 50, 50000, 100, 76);
    W.base = num(1500, 30, 6000, 50, 64);
    W.cover = range(0.25, 0, 1, 0.05);
    W.rain = range(0, 0, 1, 0.05);
    W.hour = num(12, 0, 23.75, 0.25, 60);
    const applySky = () => {
      this.send(`env vis ${Number(W.vis.value) || 20000}`);
      this.send(`env cloud ${Number(W.base.value) || 1500} ${Number(W.cover.value).toFixed(2)}`);
      this.send(`env rain ${Number(W.rain.value).toFixed(2)}`);
      this.send(`env time ${Number(W.hour.value) || 12}`);
    };
    grid.append(card('Sky',
      row('VIS', W.vis, unit('m')),
      row('CLOUD', W.base, unit('m base'), W.cover),
      row('RAIN', W.rain),
      row('TIME', W.hour, unit('h (22 = night)')),
      h('div', { class: 'row' }, btn('APPLY', applySky, 'on'))));

    // microburst
    W.mbDist = num(800, 0, 20000, 100, 70);
    W.mbR = num(400, 100, 2000, 50, 64);
    W.mbW = num(8, 1, 25, 1, 56);
    this.ui.mbNow = h('span', { class: 'fv' }, '---');
    grid.append(card('Microburst',
      row('AHEAD', W.mbDist, unit('m')),
      row('CORE', W.mbR, unit('m radius')),
      row('DOWN', W.mbW, unit('m/s downdraft')),
      h('div', { class: 'row' },
        btn('PLACE', () => this.send(`env microburst ahead ${Number(W.mbDist.value) || 0} ${Number(W.mbR.value) || 400} ${Number(W.mbW.value) || 6}`), 'warn'),
        btn('REMOVE', () => this.send('env microburst off'), 'sm')),
      h('div', { class: 'row' }, h('span', { class: 'fk' }, 'NOW'), this.ui.mbNow),
      h('p', { class: 'hint' }, 'A downburst from a storm cell: headwind, then a strong downdraft, then tailwind.')));

    // sensor noise (sim/sensors.c): level, per-group scale, seed
    this.ui.noiseLvl = seg([['off', 'OFF'], ['nominal', 'NOMINAL'], ['high', 'HIGH']], (v) => this.send(`noise ${v}`));
    const nzG = select(NOISE_GROUPS, 'all');
    const nzS = num(1, 0, 10, 0.1, 56);
    const nzSeed = num(1, 0, 4294967295, 1, 96);
    const kvN = h('div', { class: 'kv two' });
    this.ui.noise = {
      seed: field(kvN, 'SEED'), scale: field(kvN, 'SCALED'), bay: field(kvN, 'BAY °C A/B/C'),
      imu: field(kvN, 'IMU °C A/B/C'), vib: field(kvN, '4/REV VIB'), ice: field(kvN, 'PITOT ICE A/B/C'),
    };
    grid.append(card('Sensor noise',
      h('div', { class: 'row' }, h('label', null, 'LEVEL'), this.ui.noiseLvl),
      h('div', { class: 'row' }, h('label', null, 'SCALE'), nzG, nzS,
        btn('SET', () => this.send(`noise ${nzG.value} ${fmt(clamp(Number(nzS.value) || 0, 0, 10), 2)}`), 'sm')),
      h('div', { class: 'row' }, h('label', null, 'SEED'), nzSeed,
        btn('SET', () => this.send(`noise seed ${Math.max(0, Math.floor(Number(nzSeed.value) || 0))}`), 'sm')),
      kvN,
      h('p', { class: 'hint' }, 'Datasheet error models on every signal into the flight computers (docs/design/noise-models.md). OFF gives ideal sensors. Level and scale apply at once; a new seed from the next reset.')));

    this.ui.pause = seg([['pause', 'PAUSE'], ['resume', 'RESUME']], (v) => this.send(`sim ${v}`));
    this.ui.speed = seg(['0.25', '0.5', '1', '2', '4'], (v) => this.send(`sim speed ${v}`));
    grid.append(card('Simulation',
      h('div', { class: 'row' }, h('label', null, 'RESET'),
        btn('GROUND', () => this.resetSim('ground'), 'warn', 'sim reset ground (collective goes to 0)'),
        btn('HOVER', () => this.resetSim('hover'), 'warn', 'sim reset hover (collective goes to 0.5)'),
        btn('CRUISE', () => this.resetSim('cruise'), 'warn', 'sim reset cruise (collective goes to 0.5)')),
      h('div', { class: 'row' }, h('label', null, 'TIME'), this.ui.pause),
      h('div', { class: 'row' }, h('label', null, 'SPEED'), this.ui.speed, h('span', { class: 'hint' }, '×'))));

    const kv = h('div', { class: 'kv two' });
    this.ui.simInfo = {
      t: field(kv, 'SIM TIME'), run: field(kv, 'STATE'), spd: field(kv, 'SPEED'),
      crash: field(kv, 'CRASHED'), conn: field(kv, 'LINK'),
    };
    grid.append(card('Status', kv));
    // real world: world shown, Google key, origin at an airport (world/world_panel.js)
    grid.append(worldCard({ store: this.store, send: (c) => this.send(c), onReset: () => this.input.onReset('ground') }));
    grid.append(igCard(this.store, (c) => this.send(c)));
  }

  // ------------------------------------------------------------------ maintenance

  _maint(p) {
    const grid = h('div', { class: 'cards fill', style: 'grid-template-columns: minmax(0, 1fr) minmax(0, 1fr) minmax(0, 2fr)' });
    p.append(grid);
    this.maintLane = 'A';
    this.ui.maintSw = seg(['ON', 'OFF'], (v) => {
      this.maintSw = v;
      this.ui.maintSw.set(v);
      this.send(`sw maint ${v}`);
    });
    this.maintSw = null;
    this.ui.maintActive = h('span', { class: 'badge' }, '---');
    this.ui.mLane = seg(LANES, (v) => {
      this.maintLane = v;
      this.ui.mLane.set(v);
    });
    this.ui.mLane.set('A');
    const mc = (c) => () => this._maintSend(c);
    this.ui.ibitBar = h('div');
    this.ui.ibitTxt = h('span', { class: 'fv' }, '---');
    grid.append(card('Maintenance',
      h('div', { class: 'row' }, h('label', null, 'SWITCH'), this.ui.maintSw, this.ui.maintActive),
      h('div', { class: 'row' }, h('label', null, 'LANE'), this.ui.mLane),
      h('div', { class: 'row' }, btn('STATUS', mc('status')), btn('FAULT LOG', mc('faultlog')),
        btn('CLEAR LOG', mc('clearlog'), 'warn'), btn('IBIT', mc('ibit')), btn('PARAMS', mc('params'))),
      h('div', { class: 'row' }, h('label', null, 'IBIT'), this.ui.ibitTxt, h('div', { class: 'progress' }, this.ui.ibitBar)),
      h('div', { class: 'hint' }, 'Commands go to the selected lane\'s maintenance port: maint <lane> <command>.')));

    const act = select(['fwd', 'left', 'right', 'tail'], 'fwd');
    const pos = h('input', { type: 'range', min: -1, max: 1, step: 0.01, value: 0, style: 'width:100%' });
    const posV = h('span', { class: 'fv big' }, '+0.00');
    let lastRig = 0;
    let rigTimer = 0;
    const sendRig = () => {
      lastRig = performance.now();
      this._maintSend(`rig ${act.value} ${Number(pos.value).toFixed(2)}`);
    };
    pos.addEventListener('input', () => {
      const v = Number(pos.value);
      setText(posV, (v >= 0 ? '+' : '') + v.toFixed(2));
      clearTimeout(rigTimer);
      if (performance.now() - lastRig > 100) sendRig(); // at most 10 commands per second while dragging
      else rigTimer = setTimeout(sendRig, 100);
    });
    act.addEventListener('change', sendRig);
    this.ui.rigNow = h('span', { class: 'fv' }, '---');
    grid.append(card('Actuator rigging',
      h('div', { class: 'row' }, h('label', null, 'ACTUATOR'), act, posV),
      h('div', { class: 'row' }, pos),
      h('div', { class: 'row' }, btn('CENTRE', () => {
        pos.value = 0;
        setText(posV, '+0.00');
        sendRig();
      }), btn('RIG OFF', () => this._maintSend('rig off'), 'danger')),
      h('div', { class: 'row' }, h('span', { class: 'fk' }, 'RIG NOW'), this.ui.rigNow),
      h('div', { class: 'hint' }, 'Sends maint <lane> rig <act> <pos> while dragging. Needs maintenance mode.')));

    this.ui.console = h('div', { class: 'console', style: 'flex:1;min-height:0' });
    const cin = h('input', { type: 'text', placeholder: 'maint command for the selected lane, e.g. status', style: 'flex:1', spellcheck: 'false' });
    cin.addEventListener('keydown', (e) => {
      if (e.key === 'Enter' && cin.value.trim()) {
        this._maintSend(cin.value.trim().replace(/\s+/g, ' '));
        cin.value = '';
      }
    });
    grid.append(h('div', { class: 'card', style: 'display:flex;flex-direction:column;min-height:0' },
      h('h3', null, 'Maintenance console'),
      this.ui.console,
      h('div', { class: 'row', style: 'margin-bottom:0' }, cin, btn('CLEAR', () => {
        this.ui.console.textContent = '';
      }, 'sm'))));
    this.store.on('maint', (m) => this._maintReply(m));
  }

  _maintSend(c) {
    const cmd = `maint ${this.maintLane} ${c}`;
    const ok = this.send(cmd);
    this._console(`> ${cmd}${ok ? '' : '   (not sent: offline)'}`, 'tx');
  }

  _maintReply(m) {
    const lines = Array.isArray(m.lines) ? m.lines : [];
    this._console(`[lane ${m.lane || '?'}]`, 'hdr');
    for (const l of lines) this._console('  ' + String(l));
  }

  _console(text, cls) {
    const c = this.ui.console;
    const atBottom = c.scrollTop + c.clientHeight >= c.scrollHeight - 4;
    c.append(h('div', { class: cls || '' }, text));
    while (c.childElementCount > 500) c.firstElementChild.remove();
    if (atBottom) c.scrollTop = c.scrollHeight;
  }

  // ------------------------------------------------------------------ events

  _events(p) {
    const levels = ['INFO', 'WARN', 'ALERT', 'TX', 'SYS'];
    const show = storageGet('azos.gs.evfilter', { INFO: true, WARN: true, ALERT: true, TX: false, SYS: true });
    this.evList = h('div', { class: 'ev-list' });
    const tools = h('div', { class: 'ev-tools' });
    for (const l of levels) {
      const cb = h('input', { type: 'checkbox' });
      cb.checked = show[l] !== false;
      this.evList.classList.toggle('hide-' + l, !cb.checked);
      cb.addEventListener('change', () => {
        show[l] = cb.checked;
        this.evList.classList.toggle('hide-' + l, !cb.checked);
        storageSet('azos.gs.evfilter', show);
      });
      tools.append(h('label', null, cb, ' ', l === 'TX' ? 'SENT COMMANDS' : l === 'SYS' ? 'LINK' : l));
    }
    this.evCount = h('span', { class: 'hint' });
    tools.append(btn('CLEAR', () => {
      this.evList.textContent = '';
      this.evN = 0;
      setText(this.evCount, '');
    }, 'sm'), this.evCount);
    p.style.display = '';
    p.append(h('div', { style: 'display:flex;flex-direction:column;height:100%' }, tools, h('div', { style: 'flex:1;min-height:0;display:flex' }, this.evList)));
    this.evList.style.flex = '1';
    this.evN = 0;

    this.store.on('event', (e) => {
      const lvl = String(e.level || 'INFO').toUpperCase();
      this._ev(e.t, lvl, String(e.text || ''));
      if (lvl === 'ALERT' && this.active !== 'ev') this.tabs.ev.classList.add('alert');
    });
    this.net.on('tx', ({ cmd, ok }) => this._ev(this.store.simT, 'TX', cmd + (ok ? '' : '   (not sent: offline)')));
    this.net.on('state', (s) => {
      if (s === 'open') this._ev(this.store.simT, 'SYS', `Connected to ${this.net.url}`);
      else if (s === 'closed' && this.wasOpen) this._ev(this.store.simT, 'SYS', 'Connection lost; retrying every 2 s');
      this.wasOpen = s === 'open';
    });
    this.store.on('schema', (S) => this._ev(NaN, 'SYS', `Schema: ${S.signals.length} signals at ${S.rate} Hz`));
  }

  _ev(t, lvl, text) {
    this.evList.prepend(h('div', { class: `ev ev-${lvl}` },
      h('span', { class: 'ev-t' }, fmtTime(t)), h('span', { class: 'ev-l' }, lvl), h('span', { class: 'ev-x' }, text)));
    if (this.evList.childElementCount > 600) this.evList.lastElementChild.remove();
    this.evN++;
    setText(this.evCount, `${this.evList.childElementCount} entries`);
  }

  // ------------------------------------------------------------------ help

  _help(p) {
    const keys = [
      ['W / S', 'Cyclic forward / back (pitch)'],
      ['A / D', 'Cyclic left / right (roll)'],
      ['Q / E', 'Left / right pedal (yaw)'],
      ['Shift + key', 'Fine stick: 35 % deflection'],
      ['R / F', 'Raise / lower collective (lever stays where it is put)'],
      ['C', 'Collective to 0.5 (hold detent)'],
      ['Space', 'Autopilot off (btn ap_off)'],
      ['M', 'Press MASTER WARNING and MASTER CAUTION: acknowledge the alerts (btn mw_ack, mc_ack)'],
      ['V', 'Cycle camera: chase, cockpit, orbit, tower'],
      ['Mouse', 'Drag in the 3D view to orbit (in the cockpit: look around, double-click = ahead), wheel to zoom'],
    ];
    const pad = [
      ['Left stick', 'Cyclic (up = forward)'],
      ['Right stick ←→', 'Pedals'],
      ['Right stick ↑↓', 'Collective RATE: push up to raise, pull down to lower (up to 50 %/s); centred = lever stays'],
      ['L2 / R2  (LT / RT)', 'Left / right pedal, added to the right stick'],
      ['L1 held  (LB)', 'Fine stick: 35 % deflection'],
      ['✕  (A)', 'HOVER: slow down and hold the spot'],
      ['○  (B)', 'Autopilot off'],
      ['□  (X)', 'Acknowledge MASTER WARNING and MASTER CAUTION'],
      ['△  (Y)', 'Collective to 0.5 (hold height)'],
      ['R1  (RB)', 'Cycle camera'],
      ['D-pad ↑', 'Engine switches one step up: OFF → IDLE → FLY'],
      ['D-pad ↓ held 1 s', 'On the ground: engine switches one step down: FLY → IDLE → OFF (in flight use the ENGINES tab)'],
      ['OPTIONS  (Menu)', 'Pause / resume the simulation'],
      ['Dead zone', '12 % on the sticks, 5 % on the triggers'],
    ];
    const table = (rows) => h('table', null, ...rows.map(([a, b]) => h('tr', null, h('td', null, a), h('td', null, b))));
    p.append(h('div', { class: 'help four' },
      card('Keyboard', table(keys),
        h('p', { class: 'hint' }, 'Stick and pedals ramp in while a key is held and spring back to centre when released. Inputs are sent at 50 Hz while this page has focus.')),
      card('PS5 controller or other gamepad (Xbox names in brackets)', table(pad),
        h('p', { class: 'hint' }, 'Connect the controller by USB or Bluetooth and use Chrome or Edge, which give a PS5 DualSense the standard layout. Click this page, then press any button once: browsers show a controller to a page only after a button press. The active source switches to whichever was moved last; INPUT in the top bar shows PS5 PAD. In the inceptor box (bottom left of the 3D view) the filled marks are what this page sends and the hollow cyan marks are what the FCS received.')),
      card('Scenarios, failures and weather',
        h('ul', null,
          h('li', null, h('b', null, 'SCENARIOS'), ': RUN puts the aircraft in a situation (on the pad, hovering, in cruise, on an approach) with its weather, and fires its failures at set times. RESTART runs it again; STOP cancels what has not happened yet.'),
          h('li', null, h('b', null, 'Start anywhere'), ': any position, height, heading, speed and climb, trimmed in the present weather.'),
          h('li', null, h('b', null, 'FAULTS'), ' tab, Quick failures: one click for an engine, both engines, hydraulics, the tail rotor drive or a random failure, now, in 10 or 30 s or at a random time.'),
          h('li', null, h('b', null, 'WEATHER'), ': presets, wind with shear and gusts, temperature and field elevation (density altitude), visibility, cloud, rain, time of day, and a microburst ahead of the aircraft.'),
          h('li', null, 'Scenario files are plain text in ', h('code', null, 'scenarios/'), ': copy one to make your own.'))),
      card('How to fly',
        h('ol', null,
          h('li', null, 'Start both engines: ENGINES tab, switch to ', h('b', null, 'IDLE'), ', wait for state IDLE, then ', h('b', null, 'FLY'), '.'),
          h('li', null, 'Wait for NR 100 % (green arc on the NR gauge).'),
          h('li', null, 'Raise the collective above 0.5 (hold ', h('kbd', null, 'R'), ') to lift off; ', h('kbd', null, 'C'), ' returns it to 0.5 to hold height.'),
          h('li', null, 'Centre stick = hover hold.'),
          h('li', null, 'HOVER (AUTOPILOT tab) at any speed slows the aircraft at 1.5 m/s² holding heading and altitude (FMA: HOVER DECEL), then holds the spot (HOVER HOLD).'),
          h('li', null, 'Fly forward with ', h('kbd', null, 'W'), '; release to hold speed. Turn with ', h('kbd', null, 'A'), '/', h('kbd', null, 'D'), ' and the pedals.'),
          h('li', null, 'Lower the collective below 0.5 (', h('kbd', null, 'F'), ') to descend and land.'),
          h('li', null, 'Autopilot modes and references are on the AUTOPILOT tab; ', h('kbd', null, 'Space'), ' disconnects.')),
        h('p', { class: 'hint' }, 'Signals tab: click a signal to chart it, click a chart to make it the target, hover for values, CSV exports the buffered history (at least 120 s).'))));
  }

  // ------------------------------------------------------------------ status updates (4 Hz)

  _status(s) {
    const S = this.store;
    const g = (n) => S.get(n);

    // engines
    const engs = Array.isArray(s.engines) ? s.engines : [];
    this.ui.eng.forEach((u, k) => {
      const n = k + 1;
      const e = engs.find((q) => Number(q.id) === n) || {};
      u.sw.set(e.switch);
      const state = S.label(`fcs.eng${n}_state`) || e.state || '---';
      setText(u.f.state, state);
      setClass(u.f.state, 'fv big ' + (ENG_STATE_CLASS[state] || 'c-dim'));
      u.diag.set(state);
      const ab = S.label(`fcs.eng${n}_abort`) || e.abort || '---';
      setText(u.f.abort, ab);
      setClass(u.f.abort, 'fv ' + (ab === 'NONE' || ab === '---' ? 'c-dim' : 'c-amber'));
      const rel = g(`fcs.eng${n}_relights`);
      setText(u.f.rel, isNum(rel) ? String(rel) : (isNum(e.relights) ? String(e.relights) : '---'));
      setText(u.f.sw, e.switch || '---');
      setText(u.f.n1, fmt(g(`sim.eng${n}_n1`), 1));
      setText(u.f.tot, fmt(g(`sim.eng${n}_tot`), 0));
      setText(u.f.tq, fmt(g(`sim.eng${n}_tq`), 1));
      const wf = g(`fcs.eng${n}_wf`);
      setText(u.f.wf, isNum(wf) ? `${fmtAuto(wf)} ${S.unit(`fcs.eng${n}_wf`)}` : '---');
      const run = g(`sim.eng${n}_running`);
      setText(u.f.run, isNum(run) ? (run >= 0.5 ? 'YES' : 'NO') : '---');
    });
    const R = this.ui.rotor;
    setText(R.nr, fmt(g('sim.nr'), 1));
    setText(R.fnr, fmt(g('fcs.nr'), 1));
    setText(R.pw, fmt(g('sim.power_kw'), 0));
    setText(R.th, fmt(g('sim.thrust_kn'), 2));
    setText(R.tr, fmt(g('sim.tr_thrust_kn'), 2));
    setText(R.hyd, `${fmt(g('sim.hyd1'), 0)} / ${fmt(g('sim.hyd2'), 0)}`);

    // autopilot
    const m = s.modes || {};
    const ap = new Set((Array.isArray(m.ap) ? m.ap : []).map(normMode));
    const armed = new Set((Array.isArray(m.armed) ? m.armed : []).map(normMode));
    for (const name in this.ui.ap) {
      const { b, keys } = this.ui.ap[name];
      let on = false;
      let ar = false;
      for (const k of keys) {
        if (ap.has(k)) on = true;
        if (armed.has(k)) ar = true;
      }
      b.classList.toggle('on', on);
      b.classList.toggle('armed', !on && ar);
    }
    const sel = s.sel || {};
    for (const key of ['hdg', 'alt', 'spd']) {
      const u = this.ui.sel[key];
      u.cur = Number(sel[key]);
      const txt = isNum(u.cur) ? (key === 'spd' ? `${fmt(u.cur, 1)} (${fmt(u.cur * KT_PER_MPS, 0)} kt)` : fmt(u.cur, key === 'hdg' ? 0 : 1)) : '---';
      setText(u.now, txt);
    }
    setText(this.ui.wpNow, isNum(Number(sel.wp_n)) && sel.wp_n !== undefined ? `N ${fmt(Number(sel.wp_n), 0)}  E ${fmt(Number(sel.wp_e), 0)}` : '---');
    const M = this.ui.modes;
    for (const k of ['pitch', 'roll', 'yaw', 'heave']) setText(M[k], m[k] ? String(m[k]) : '---');
    setText(M.ap, Array.isArray(m.ap) && m.ap.length ? m.ap.join(' ') : 'none');
    setText(M.armed, Array.isArray(m.armed) && m.armed.length ? m.armed.join(' ') : 'none');
    setText(M.cmd, `${fmt(g('fcs.cmd_alt'), 1)} m / ${fmt(g('fcs.cmd_hdot'), 1)} m/s`);
    setText(M.cmdv, `${fmt(g('fcs.cmd_vx'), 1)} / ${fmt(g('fcs.cmd_vy'), 1)} m/s`);

    // lanes
    const lanes = Array.isArray(s.lanes) ? s.lanes : [];
    for (const L of LANES) {
      const u = this.ui.lanes[L];
      const ln = lanes.find((q) => String(q.id) === L);
      if (!ln) {
        setText(u.badge, 'NO DATA');
        setClass(u.badge, 'badge');
        continue;
      }
      const engaged = !!ln.engaged;
      setText(u.badge, engaged ? 'ENGAGED' : 'DISENGAGED');
      setClass(u.badge, 'badge ' + (engaged ? 'green' : ln.state === 'OFF' ? '' : 'amber'));
      setClass(u.el, 'card lane-card' + (ln.health === 'FAILED' || ln.state === 'FAILED' || ln.state === 'HALTED' ? ' failed' : engaged ? '' : ' disengaged'));
      setText(u.impl, ln.impl || '---');
      const f = u.f;
      setText(f.state, String(ln.state || '---'));
      setClass(f.state, 'fv ' + ({ OPERATE: 'c-green', BOOT: 'c-cyan', PBIT: 'c-cyan', OFF: 'c-dim', FAILED: 'c-red', HALTED: 'c-red' }[ln.state] || ''));
      setText(f.health, String(ln.health || '---'));
      setClass(f.health, 'fv ' + ({ OK: 'c-green', DEGRADED: 'c-amber', FAILED: 'c-red' }[ln.health] || ''));
      setText(f.pbit, String(ln.pbit || '---'));
      setClass(f.pbit, 'fv ' + ({ PASS: 'c-green', FAIL: 'c-red' }[ln.pbit] || ''));
      setText(f.cpu, fmt(Number(ln.cpu_pct), 1));
      setText(f.exec, isNum(Number(ln.max_exec_us)) ? String(Math.round(ln.max_exec_us)) : '---');
      setText(f.over, String(ln.overruns ?? '---'));
      setClass(f.over, 'fv' + (Number(ln.overruns) > 0 ? ' c-amber' : ''));
      setText(f.mis, String(ln.miscompares ?? '---'));
      setClass(f.mis, 'fv' + (Number(ln.miscompares) > 0 ? ' c-amber' : ''));
      setText(f.faults, String(ln.faults ?? '---'));
      setClass(f.faults, 'fv' + (Number(ln.faults) > 0 ? ' c-amber' : ''));
      setText(f.live, fmtAuto(g(`lane${L}.miscompare`)));
      setText(f.claw, fmt(g(`lane${L}.claw_us`), 0));
      u.pw.set(ln.state === 'OFF' ? 'OFF' : 'ON');
    }
    const law = s.law || S.label('fcs.law') || '---';
    setText(this.ui.lawNow, law);
    setClass(this.ui.lawNow, 'fv big ' + ({ NORMAL: 'c-green', DEGRADED: 'c-amber', DIRECT: 'c-red' }[law] || ''));
    setText(this.ui.phaseNow, s.phase || S.label('fcs.phase') || '---');

    // injections
    const inj = Array.isArray(s.injected) ? s.injected.map(String) : [];
    const sig = inj.join('\n');
    if (sig !== this.injSig) {
      this.injSig = sig;
      const ul = this.ui.inj;
      ul.textContent = '';
      for (const t of inj) {
        const tok = t.trim().split(/\s+/);
        const off = tok[0] === 'tr' ? 'fault tr none' : `fault ${tok[0]} ${tok[1]} none`;
        const rm = tok.length >= 2 ? btn('×', () => this.send(off), 'sm danger', off) : null;
        ul.append(h('li', null, h('span', null, t), rm));
      }
      if (!inj.length) ul.append(h('li', { class: 'empty' }, 'none'));
      const fc = this.tabs.fault;
      setText(fc, inj.length ? `FAULTS (${inj.length})` : 'FAULTS');
    }

    // weather / sim
    const wn = g('sim.wind_n');
    const we = g('sim.wind_e');
    const wd = g('sim.wind_d');
    if (isNum(wn) && isNum(we)) {
      const sp = Math.hypot(wn, we);
      const fromDeg = (Math.atan2(-we, -wn) * 180) / Math.PI;
      const vert = isNum(wd) && Math.abs(wd) >= 0.5 ? `, ${wd > 0 ? 'down' : 'up'} ${fmt(Math.abs(wd), 1)}` : '';
      setText(this.ui.windNow, (sp < 0.05 ? 'calm' : `from ${fmt(((fromDeg % 360) + 360) % 360, 0)}° at ${fmt(sp, 1)} m/s`) + vert);
    }
    const env = s.env;
    if (env) {
      const A = this.ui.atm;
      setText(A.da, `${fmt(Number(env.dens_alt), 0)} m`);
      setClass(A.da, 'fv big ' + (Number(env.dens_alt) > 2500 ? 'c-amber' : ''));
      setText(A.sig, fmt(Number(env.sigma), 3));
      setText(A.oat, `${fmt(g('sim.oat'), 1)} °C`);
      const mb = env.microburst;
      setText(this.ui.mbNow, mb ? `N ${fmt(mb.n, 0)} E ${fmt(mb.e, 0)}, ${fmt(mb.radius, 0)} m, ${fmt(mb.speed, 0)} m/s` : 'none');
      setClass(this.ui.mbNow, 'fv ' + (mb ? 'c-amber' : 'c-dim'));
      const sig = JSON.stringify(env);
      if (sig !== this.envSig) {
        this.envSig = sig;
        const W = this.wx;
        syncInput(W.from, env.wind_from, 0);
        syncInput(W.spd, env.wind_speed, 1);
        if (document.activeElement !== W.turb) {
          W.turb.value = env.turb;
          setText(W.turbV, Number(env.turb).toFixed(2));
        }
        syncInput(W.shear, env.shear, 2);
        syncInput(W.gust, env.gust_amp, 1);
        syncInput(W.gper, env.gust_period, 0);
        syncInput(W.oat, env.oat, 1);
        syncInput(W.elev, env.elev, 0);
        syncInput(W.vis, env.vis, 0);
        syncInput(W.base, env.cloud_base, 0);
        if (document.activeElement !== W.cover) W.cover.value = env.cloud_cover;
        if (document.activeElement !== W.rain) W.rain.value = env.rain;
        syncInput(W.hour, env.hour, 2);
      }
    }

    // scenario
    const sc = s.scenario || {};
    const U = this.ui.scn;
    if (U) {
      this.ui.scnId = sc.active ? sc.id : '';
      setText(U.name, sc.active ? sc.name : 'none');
      setClass(U.name, 'fv big ' + (sc.active ? 'c-cyan' : 'c-dim'));
      setText(U.t, sc.active && isNum(sc.t) ? fmtTime(sc.t) : (sc.active ? 'waiting for the lanes' : '---'));
      setText(U.pend, sc.active || sc.pending ? String(sc.pending ?? 0) : '---');
      setText(U.next, isNum(sc.next) ? `${fmt(sc.next, 0)} s` : '---');
      const d = sc.active && this.scnById && this.scnById[sc.id];
      setText(this.ui.scnDesc, d ? d.desc : 'Pick a scenario, or set your own start condition.');
      if (this.scnRunning !== (sc.active ? sc.id : '')) {
        this.scnRunning = sc.active ? sc.id : '';
        for (const el of this.ui.scnList.querySelectorAll('.scn-item')) el.classList.toggle('on', el.dataset.id === this.scnRunning);
      }
      setText(this.tabs.scn, sc.active ? 'SCENARIOS ●' : 'SCENARIOS');
    }
    setText(this.ui.timed, isNum(Number(sc.pending)) && sc.pending > 0 ? `${sc.pending} timed` : 'none');
    this.ui.pause.set(s.paused ? 'pause' : 'resume');
    const spd = Number(s.speed);
    this.ui.speed.set(isNum(spd) ? String(spd) : '');
    const nz = s.noise;
    if (nz && this.ui.noise) {
      const N = this.ui.noise;
      const three = (a, d) => (Array.isArray(a) ? a.map((x) => fmt(Number(x), d)).join(' / ') : '---');
      this.ui.noiseLvl.set(nz.level);
      setText(N.seed, String(nz.seed));
      const sc = Object.entries(nz.scale || {}).filter(([, v]) => Number(v) !== 1).map(([k, v]) => `${k} ${fmt(Number(v), 2)}`);
      setText(N.scale, sc.length ? sc.join(', ') : 'none');
      setText(N.bay, three(nz.bay_c, 1));
      setText(N.imu, three(nz.imu_c, 1));
      setText(N.vib, `${fmt(Number(nz.vib_g), 3)} g`);
      setText(N.ice, three(nz.ice, 2));
      setClass(N.ice, 'fv ' + ((nz.ice || []).some((x) => Number(x) > 0.05) ? 'c-amber' : ''));
    }
    const I = this.ui.simInfo;
    setText(I.t, fmtTime(Number(s.t)));
    setText(I.run, s.paused ? 'PAUSED' : 'RUNNING');
    setClass(I.run, 'fv ' + (s.paused ? 'c-amber' : 'c-green'));
    setText(I.spd, isNum(spd) ? `${spd}×` : '---');
    setText(I.crash, s.crashed ? `YES: ${s.crash_reason || ''}` : 'no');
    setClass(I.crash, 'fv ' + (s.crashed ? 'c-red' : 'c-green'));
    setText(I.conn, this.net.url);

    // maintenance
    const mt = s.maint || {};
    if (this.maintSw === null) {
      this.maintSw = mt.active ? 'ON' : 'OFF';
      this.ui.maintSw.set(this.maintSw);
    }
    setText(this.ui.maintActive, mt.active ? 'MAINT ACTIVE' : 'NOT ACTIVE');
    setClass(this.ui.maintActive, 'badge ' + (mt.active ? 'cyan' : ''));
    const prog = clamp(Number(mt.ibit_progress) || 0, 0, 100);
    this.ui.ibitBar.style.width = prog + '%';
    setText(this.ui.ibitTxt, `${mt.ibit || '---'} ${fmt(prog, 0)}%`);
    setClass(this.ui.ibitTxt, 'fv ' + ({ PASS: 'c-green', FAIL: 'c-red', RUNNING: 'c-cyan' }[mt.ibit] || ''));
    setText(this.ui.rigNow, mt.rig ? String(mt.rig) : 'off');
  }
}
