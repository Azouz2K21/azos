// BIT tab: every built-in test of a lane in one place: the flight software's power-up, initiated
// and continuous BIT (its monitors grouped by system), the AZOS kernel CBIT, the actuator MCE BIT,
// and the sensor and bus monitors. Each test shows its status, its last run, its failure count
// and the related fault-log entries. Data: "bit", "os" and "bus_cbit" of the status message, the
// bit_config and os_config messages (docs/icd/ground-station-protocol.md, BIT view).

import { h, setText, setClass, storageGet, storageSet } from './util.js';
import { MCE_BITS } from './actuators.js';
import { faultInfo } from './fault_catalogue.js';

const LANES = ['A', 'B', 'C'];
// AZOS CBIT tests (azos_cbit_name) when os_config has not come yet; their fault codes follow
// AZOS_FLT_CBIT_RAM in the same order (kernel/include/azos/azos_faults.h).
const KERNEL_TESTS = ['RAM', 'CODE', 'CONFIG', 'CPU', 'TIMER', 'WDG', 'STACK', 'TRAP'];
const KERNEL_CBIT_FAULT = 0x0040;
// fcs_sensor_group_t and fcs_input_t (apps/fcs/include/fcs_types.h): FLT_SENSOR and FLT_INPUT
// details are group (or input) x 16 + lane.
const SENSOR_GROUPS = ['IMU', 'AHRS', 'AIR', 'RADALT', 'GNSS', 'INCEPT', 'NR', 'ENG1', 'ENG2', 'LVDT', 'MAG'];
const INPUTS = ['HYD 1', 'HYD 2', 'BUS', 'SEL HDG', 'SEL ALT', 'SEL SPD', 'SEL WPN', 'SEL WPE', 'WOW', 'MAINT SW',
  'DIRECT SW', 'ENG SW 1', 'ENG SW 2', 'BUTTONS', 'RBRK SW'];
const DETAIL_STRIDE = 16; // FCS_ACT_DETAIL_STRIDE and the sensor and input details

const span = (a, b) => Array.from({ length: b - a + 1 }, (_, i) => a + i);
// FCS fault codes (fcs_fault_t) by the test that reports them
const PBIT_CODES = span(1, 9);
const IBIT_CODES = [90, 126];
const MCE_CODES = new Set([...span(100, 114), 124]);
const SENSOR_CODES = [20, 21, ...span(200, 221)];
const CBIT_GROUPS = [
  ['Lanes and CCDL', span(30, 33)],
  ['Operating system', span(40, 43)],
  ['Actuators', [50, 120, 121, 122, 123, 125]],
  ['Hydraulics and power', [55, 56]],
  ['Engines', [...span(60, 65), ...span(150, 162)]],
  ['Drive train and fuel', span(170, 183)],
  ['Rotor speed', [70, 71]],
  ['Control law', [80, 81]],
  ['Tactile cues', span(91, 93)],
  ['Flight management', span(130, 145)],
];
const LANE_DETAIL = new Set([8, 30, 31, 32, 33, 91, 92, 93, ...span(201, 213)]);
const ACT_DETAIL = new Set([50, 120, 121, 122, 123, 125]);
const ENG_DETAIL = new Set([...span(60, 65), ...span(150, 159)]);
const BUS_LEVEL = ['PASS', 'WARN', 'FAIL'];
const MCE_FAILING = 0x10ff; // HAL_MCE_BIT_FAILING (hal/include/hal.h)

const CSS = `
.bit-top { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 6px; margin-bottom: 6px; }
.bit-lane { cursor: pointer; }
.bit-lane.sel { border-color: var(--cyan); }
.bit-grid { display: grid; grid-template-columns: minmax(0, 1fr) minmax(0, 1fr); gap: 6px; align-items: start; }
.bit-col { display: flex; flex-direction: column; gap: 6px; min-width: 0; }
.bit-t { border-collapse: collapse; width: 100%; font: 11px/15px var(--mono); }
.bit-t th { color: var(--dim); font: 700 9px/14px var(--sans); letter-spacing: .05em; text-align: right; padding: 1px 5px;
  border-bottom: 1px solid var(--line); white-space: nowrap; }
.bit-t th.l, .bit-t td.l { text-align: left; }
.bit-t td { text-align: right; padding: 1px 5px; white-space: nowrap; color: var(--white); border-bottom: 1px solid #101a22; }
.bit-t td.log { white-space: normal; text-align: left; font-size: 10px; line-height: 13px; min-width: 120px; }
.bit-t tr.sub td:first-child { padding-left: 14px; }
.bit-t .good { color: var(--green); }
.bit-t .bad { color: var(--red); }
.bit-t .warn { color: var(--amber); }
.bit-t .info { color: var(--cyan); }
.bit-t .dim { color: var(--dim); }
.bit-e { display: inline-block; margin-right: 8px; }
.bit-sum { font: 11px/16px var(--mono); color: var(--text); }
`;

function td(text, cls, title) {
  return h('td', cls || title ? { class: cls || '', title } : null, text);
}

function th(text, cls, title) {
  return h('th', { class: cls, title }, text);
}

function hex(v, n = 4) {
  return '0x' + (v >>> 0).toString(16).toUpperCase().padStart(n, '0');
}

/** "3.2 s ago" from an age in seconds; '---' when there is none. */
function ago(s) {
  if (s === null || s === undefined || !Number.isFinite(s)) return '---';
  if (s < 0.05) return 'now';
  return `${s < 100 ? s.toFixed(1) : s.toFixed(0)} s ago`;
}

function verdictClass(v) {
  return { PASS: 'good', FAIL: 'bad', FAILED: 'bad', WARN: 'warn', RUNNING: 'info', TEST: 'info' }[v] || 'dim';
}

function bitNames(word) {
  return MCE_BITS.filter(([b]) => word & b).map(([, n]) => n);
}

function head(...cols) {
  return h('thead', null, h('tr', null, ...cols));
}

export class BitView {
  constructor(pane, store) {
    this.store = store;
    this.visible = false;
    this.lane = Math.max(0, LANES.indexOf(storageGet('azos.gs.bitlane', 'A')));

    if (!document.getElementById('bit-css')) document.head.append(h('style', { id: 'bit-css' }, CSS));

    const top = h('div', { class: 'bit-top' });
    this.ui = { lanes: [] };
    LANES.forEach((L, i) => {
      const kv = h('div', { class: 'kv' });
      const f = {};
      for (const [k, label] of [['pbit', 'PBIT'], ['ibit', 'IBIT'], ['kernel', 'KERNEL CBIT'], ['fsw', 'FSW CBIT'],
        ['mce', 'MCE CH ' + L], ['bus', 'BUS CBIT']]) {
        f[k] = h('span', { class: 'fv' }, '---');
        kv.append(h('span', { class: 'fk' }, label), f[k]);
      }
      const badge = h('span', { class: 'badge' }, '---');
      const el = h('div', { class: 'card bit-lane', onclick: () => this.pick(i), title: `Show the tests of lane ${L}` },
        h('h3', null, `Lane ${L}`, badge), kv);
      top.append(el);
      this.ui.lanes.push({ el, f, badge });
    });

    const grid = h('div', { class: 'bit-grid' });
    const left = h('div', { class: 'bit-col' });
    const right = h('div', { class: 'bit-col' });
    grid.append(left, right);
    const LOG = th('FAULT LOG', 'l', 'Related fault-log entries: name, detail, count; ACTIVE now; NVM = written to the lane\'s fault log');
    const STD = () => [th('STATUS', 'l'), th('LAST RUN'), th('RUNS'), th('FAILS'), LOG.cloneNode(true)];

    this.ui.fswHint = h('div', { class: 'bit-sum' });
    this.ui.fsw = h('tbody');
    left.append(h('div', { class: 'card' }, h('h3', null, 'Flight software BIT'), this.ui.fswHint,
      h('table', { class: 'bit-t' }, head(th('TEST', 'l'), ...STD()), this.ui.fsw)));

    this.ui.kernel = h('tbody');
    left.append(h('div', { class: 'card' }, h('h3', null, 'AZOS kernel CBIT'),
      h('table', { class: 'bit-t' }, head(th('TEST', 'l'), ...STD()), this.ui.kernel)));

    this.ui.sensors = h('tbody');
    left.append(h('div', { class: 'card' }, h('h3', null, 'Sensor monitors (FCS CBIT)'),
      h('table', { class: 'bit-t' }, head(th('MONITOR', 'l'), ...STD()), this.ui.sensors)));

    this.ui.mce = h('tbody');
    right.append(h('div', { class: 'card' }, h('h3', null, 'Actuator MCE BIT'),
      h('div', { class: 'hint' }, 'Each actuator has one MCE channel per lane. FAULT LOG: what the selected lane\'s flight software recorded for the channel.'),
      h('table', { class: 'bit-t' }, head(th('CHANNEL', 'l'), th('STATE', 'l'), th('BITS ON', 'l'), th('LAST RUN', null, 'Last status word'),
        th('FAILS', null, 'BIT bits that came on'), LOG.cloneNode(true)), this.ui.mce)));

    this.ui.bus = h('tbody');
    right.append(h('div', { class: 'card' }, h('h3', null, 'Bus monitors (driver CBIT)'),
      h('table', { class: 'bit-t' }, head(th('TEST', 'l'), ...STD()), this.ui.bus)));

    this.ui.none = h('div', { class: 'card hint', style: 'display:none' },
      'This simulator does not send the BIT view (status.bit). Update the simulator.');
    pane.append(this.ui.none, top, grid);

    store.on('bit_config', () => {
      if (this.visible) this.render();
    });
    store.on('status', () => {
      if (this.visible) this.render();
    });
    this.pick(this.lane);
  }

  pick(i) {
    this.lane = i;
    storageSet('azos.gs.bitlane', LANES[i]);
    this.ui.lanes.forEach((u, k) => u.el.classList.toggle('sel', k === i));
    this.render();
  }

  show() {
    this.visible = true;
    this.render();
  }

  // ------------------------------------------------------------------ names

  // The fault catalogue generated from faults/fcs.ini (every code, with its maintenance message)
  // first; the names the lane sent in bit_config for a code the catalogue does not know.
  faultName(code) {
    const f = faultInfo('fcs', code);
    if (f) return f.maint || f.name;
    const c = this.store.bitConfig;
    if (c && !this.names) this.names = new Map(c.fcs_faults || []);
    return (this.names && this.names.get(code)) || `FAULT ${code}`;
  }

  detailText(code, d, B) {
    const lane = (x) => LANES[x] || String(x);
    if (code === 20 || code === 200) return `${SENSOR_GROUPS[Math.floor(d / DETAIL_STRIDE)] || 'group ' + Math.floor(d / DETAIL_STRIDE)} ${lane(d % DETAIL_STRIDE)}`;
    if (code === 21) return `${INPUTS[Math.floor(d / DETAIL_STRIDE)] || 'input ' + Math.floor(d / DETAIL_STRIDE)} ${lane(d % DETAIL_STRIDE)}`;
    if (MCE_CODES.has(code)) {
      const m = B && B.mce && B.mce[Math.floor(d / DETAIL_STRIDE)];
      return `${m ? m.act : 'act ' + Math.floor(d / DETAIL_STRIDE)} ${lane(d % DETAIL_STRIDE)}`;
    }
    if (LANE_DETAIL.has(code)) return `lane ${lane(d)}`;
    if (ACT_DETAIL.has(code)) return (B && B.mce && B.mce[d] ? B.mce[d].act : `act ${d}`);
    if (ENG_DETAIL.has(code)) return `eng ${d + 1}`;
    if (code === 55) return `system ${d + 1}`;
    // CCDL message checks: channel * 16 + sending lane; FMS disagreement: bit per lane
    if (code >= 300 && code <= 304) return `${['sensors', 'commands', 'vision'][Math.floor(d / DETAIL_STRIDE)] || 'channel ?'} from ${lane(d % DETAIL_STRIDE)}`;
    if (code === 305) return `lanes ${LANES.filter((_, i) => d & (1 << i)).join(' ')}`;
    if (code >= 40 && code <= 43) return `process ${d}`;
    return d ? `detail ${d}` : '';
  }

  /** Fault-log cell for FCS faults: [{code, detail, active, logged, n, t, occ, last_frame, last_s}].
   *  The count is the flight software's own (occ: fcs_fault_entry_t occurrences) with the lane
   *  uptime of the last detection (last_s) while the fault is in its table, else the activations
   *  the simulator saw (n). */
  fcsLog(list, B) {
    const cell = h('td', { class: 'log' });
    if (!list.length) {
      cell.append(h('span', { class: 'dim' }, '---'));
      return cell;
    }
    const sorted = list.slice().sort((a, b) => (b.active - a.active) || ((b.t ?? -1) - (a.t ?? -1)));
    for (const f of sorted.slice(0, 4)) {
      const det = this.detailText(f.code, f.detail, B);
      const fcs = f.occ !== null && f.occ !== undefined;
      const text = `${this.faultName(f.code)}${det ? ' ' + det : ''} ×${fcs ? f.occ : f.n}` +
        `${fcs ? ' T+' + Math.floor(f.last_s) + 's' : ''}${f.active ? ' ACTIVE' : ''}${f.logged ? ' · NVM' : ''}`;
      const title = `code ${f.code}, detail ${f.detail}; ` +
        (fcs ? `flight software: ${f.occ} occurrence(s), the last at frame ${f.last_frame} (T+${f.last_s.toFixed(1)} s of the lane's uptime); ` : '') +
        `simulator: ${f.n} activation(s), the last at ${f.t === null ? '---' : f.t.toFixed(1) + ' s'}` +
        (f.logged ? '; written to the lane\'s NVM fault log' : '');
      cell.append(h('span', { class: 'bit-e ' + (f.active ? 'bad' : 'warn'), title }, text));
    }
    if (sorted.length > 4) cell.append(h('span', { class: 'dim' }, `+${sorted.length - 4} more`));
    return cell;
  }

  /** Status, last run, runs, fails and fault-log cells of a group of FCS monitors. */
  monitorCells(codes, L, B) {
    const set = new Set(codes);
    const list = (L.faults || []).filter((f) => set.has(f.code));
    const active = list.filter((f) => f.active).length;
    const fails = list.reduce((s, f) => s + f.n, 0);
    const ran = L.run && L.cbit && L.cbit.runs > 0;
    const v = !ran ? '---' : active ? 'FAIL' : 'PASS';
    return [td(active > 1 ? `FAIL ×${active}` : v, 'l ' + verdictClass(v)), td(ran ? ago(B.t - L.cbit.t) : '---'),
      td(ran ? String(L.cbit.runs) : '---'), td(String(fails), fails ? 'warn' : ''), this.fcsLog(list, B)];
  }

  // ------------------------------------------------------------------ render

  render() {
    if (!this.visible) return;
    const s = this.store.status;
    const B = s && s.bit;
    this.ui.none.style.display = s && !B ? '' : 'none';
    if (!B || !Array.isArray(B.lanes)) return;
    const osl = Array.isArray(s.os) ? s.os : [];
    const bus = Array.isArray(s.bus_cbit) ? s.bus_cbit : [];
    this.renderLanes(B, osl, bus);
    const L = B.lanes[this.lane];
    if (!L) return;
    this.renderFsw(B, L);
    this.renderKernel(osl[this.lane], L);
    this.renderSensors(B, L);
    this.renderMce(B, L);
    this.renderBus(B, L, bus[this.lane]);
  }

  renderLanes(B, osl, bus) {
    B.lanes.forEach((L, i) => {
      const u = this.ui.lanes[i];
      if (!u) return;
      const os = osl[i];
      const kfail = os && Array.isArray(os.cbit) ? os.cbit.filter((r) => r.v === 'FAIL').length : null;
      const active = (L.faults || []).filter((f) => f.active).length;
      const tests = bus[i] && Array.isArray(bus[i].tests) ? bus[i].tests : [];
      const worst = tests.reduce((m, t) => Math.max(m, t.level || 0), 0);
      const own = (B.mce || []).map((m) => m.ch && m.ch[i]).filter(Boolean);
      const mfail = own.filter((c) => c.state === 'FAILED').length;
      const put = (k, text, cls) => {
        setText(u.f[k], text);
        setClass(u.f[k], 'fv ' + (cls || ''));
      };
      const pcls = { PASS: 'c-green', FAIL: 'c-red', RUNNING: 'c-cyan' };
      put('pbit', L.pbit.v === 'RUNNING' ? `RUNNING ${L.pbit.step}` : L.pbit.v, pcls[L.pbit.v]);
      put('ibit', L.ibit.v === 'RUNNING' ? `RUNNING ${L.ibit.progress}%` : L.ibit.v, pcls[L.ibit.v]);
      put('kernel', kfail === null ? '---' : kfail ? `${kfail} FAIL` : 'PASS', kfail === null ? '' : kfail ? 'c-red' : 'c-green');
      put('fsw', !L.run ? '---' : active ? `${active} ACTIVE` : 'PASS', !L.run ? '' : active ? 'c-amber' : 'c-green');
      const states = {};
      for (const c of own) states[c.state] = (states[c.state] || 0) + 1;
      put('mce', own.length ? Object.entries(states).map(([k, n]) => `${n} ${k}`).join(', ') : '---', mfail ? 'c-red' : '');
      put('bus', tests.length ? BUS_LEVEL[worst] || String(worst) : '---', ['c-green', 'c-amber', 'c-red'][worst]);
      const bad = L.pbit.v === 'FAIL' || L.ibit.v === 'FAIL' || kfail > 0 || mfail > 0 || worst >= 2;
      const warn = active > 0 || worst === 1;
      setText(u.badge, !L.run ? 'NOT RUNNING' : bad ? 'FAIL' : warn ? 'CHECK' : 'OK');
      setClass(u.badge, 'badge ' + (!L.run ? '' : bad ? 'red' : warn ? 'amber' : 'green'));
    });
  }

  renderFsw(B, L) {
    const faults = L.faults || [];
    const of = (codes) => {
      const set = new Set(codes);
      return faults.filter((f) => set.has(f.code));
    };
    setText(this.ui.fswHint, L.run ? `Lane ${LANES[this.lane]}, boot ${L.boots}. Counts since the simulator started.` :
      `Lane ${LANES[this.lane]} is not running.`);
    const runRow = (label, r, extra, codes, title) => {
      const v = r.v === 'RUNNING' ? `RUNNING ${extra}` : r.v === 'FAIL' && r.fault ? `FAIL ${this.faultName(r.fault)}` : r.v;
      return h('tr', { title },
        td(label, 'l'), td(v, 'l ' + verdictClass(r.v)), td(r.t === null ? '---' : ago(B.t - r.t)),
        td(String(r.runs)), td(String(r.fails), r.fails ? 'bad' : ''), this.fcsLog(of(codes), B));
    };
    const rows = [
      runRow('PBIT (power-up)', L.pbit, L.pbit.step, PBIT_CODES,
        'CPU, RAM, ROM, configuration, NVM, watchdog and I/O wrap tests, then CCDL links and sensor data (fcs_bit.c)'),
      runRow('IBIT (initiated)', L.ibit, `${L.ibit.step} ${L.ibit.progress}%`, IBIT_CODES,
        'Hydraulic pressure, servo stroke, MCE channels, engage relays and memory; start it on the MAINT tab'),
    ];
    const all = faults.filter((f) => !PBIT_CODES.includes(f.code) && !IBIT_CODES.includes(f.code));
    const active = all.filter((f) => f.active).length;
    const ran = L.run && L.cbit.runs > 0;
    const v = !ran ? '---' : active ? 'FAIL' : 'PASS';
    rows.push(h('tr', { title: 'The CBIT process of partition P2 (every monitor below, the sensor monitors and the MCE channels)' },
      td('CBIT (all monitors)', 'l'), td(active ? `${active} ACTIVE` : v, 'l ' + verdictClass(v)),
      td(ran ? ago(B.t - L.cbit.t) : '---'), td(ran ? String(L.cbit.runs) : '---'),
      td(String(all.reduce((n, f) => n + f.n, 0)), all.length ? 'warn' : ''),
      td(all.length ? `${all.length} fault(s) seen, by monitor below` : '---', 'log dim')));
    for (const [name, codes] of CBIT_GROUPS) {
      rows.push(h('tr', { class: 'sub' }, td(name, 'l'), ...this.monitorCells(codes, L, B)));
    }
    this.ui.fsw.replaceChildren(...rows);
  }

  renderKernel(os, L) {
    const C = this.store.osConfig;
    const names = C && Array.isArray(C.cbit) && C.cbit.length ? C.cbit : KERNEL_TESTS;
    const fl = os && os.flog;
    this.ui.kernel.replaceChildren(...names.map((name, k) => {
      const r = os && Array.isArray(os.cbit) ? os.cbit[k] : null;
      if (!r) return h('tr', null, td(name, 'l'), td(os ? os.state || '---' : '---', 'l dim'), td('---'), td('---'), td('---'), td('---', 'log dim'));
      const code = KERNEL_CBIT_FAULT + k;
      const cell = h('td', { class: 'log' });
      const act = fl && Array.isArray(fl.active_list) ? fl.active_list.find((x) => x.code === code) : null;
      // every record of the test's fault in the RAM and NVM logs (status.bit), not only the newest
      const kr = L && Array.isArray(L.kernel) ? L.kernel.find((x) => x.code === code) : null;
      if (act) cell.append(h('span', { class: 'bit-e bad', title: `first ${(act.first_us / 1e6).toFixed(1)} s, last ${(act.last_us / 1e6).toFixed(1)} s` },
        `${hex(code)} ${act.name} ×${act.n} ACTIVE`));
      if (kr) {
        const where = [kr.ram ? `${kr.ram} in the log` : '', kr.nvm ? `${kr.nvm} in NVM` : ''].filter(Boolean).join(', ');
        cell.append(h('span', { class: 'bit-e warn', title: 'NVM records survive a lane reset; their time is from the boot that wrote them' },
          `${hex(code)} ${where}; newest at ${(kr.t_us / 1e6).toFixed(1)} s, detail ${kr.detail}`));
      }
      if (!cell.childNodes.length) cell.append(h('span', { class: 'dim' }, '---'));
      return h('tr', null, td(name, 'l'), td(r.v, 'l ' + verdictClass(r.v)), td(r.runs ? ago((os.time_us - r.last_us) / 1e6) : '---'),
        td(String(r.runs)), td(String(r.fails), r.fails ? 'bad' : ''), cell);
    }));
  }

  renderSensors(B, L) {
    this.ui.sensors.replaceChildren(...SENSOR_CODES.map((code) =>
      h('tr', null, td(this.faultName(code), 'l'), ...this.monitorCells([code], L, B))));
  }

  renderMce(B, L) {
    const rows = [];
    const faults = (L.faults || []).filter((f) => MCE_CODES.has(f.code));
    (B.mce || []).forEach((m, a) => {
      (m.ch || []).forEach((c, k) => {
        const on = bitNames(c.bits);
        const v = c.state;
        const cls = v === 'FAILED' ? 'bad' : v === 'OFF' ? 'dim' : v === 'TEST' ? 'info' : (c.bits & MCE_FAILING) ? 'bad' : c.bits ? 'warn' : 'good';
        const mine = faults.filter((f) => f.detail === a * DETAIL_STRIDE + k);
        rows.push(h('tr', null, td(`${m.act.toUpperCase()} ${LANES[k]}`, 'l'), td(v, 'l ' + cls),
          td(on.length ? on.join(', ') : 'none', 'l ' + (on.length ? cls : 'dim')),
          td(c.t_run === null ? '---' : ago(B.t - c.t_run)), td(String(c.fails), c.fails ? 'warn' : ''), this.fcsLog(mine, B)));
      });
    });
    this.ui.mce.replaceChildren(...rows);
  }

  renderBus(B, L, cb) {
    const tests = cb && Array.isArray(cb.tests) ? cb.tests : [];
    const names = (this.store.bitConfig && this.store.bitConfig.bus_tests) || [];
    const recs = L.bus || [];
    const rows = (tests.length ? tests : names.map((name, id) => ({ id, name }))).map((t) => {
      const v = t.runs ? BUS_LEVEL[t.level] || String(t.level) : '---';
      const mine = recs.filter((r) => r.test === t.id);
      const cell = h('td', { class: 'log' });
      for (const r of mine.slice(0, 3)) {
        cell.append(h('span', { class: 'bit-e ' + (t.level >= 2 ? 'bad' : 'warn'), title: `detail ${hex(r.detail, 8)}` },
          `${r.code} ${r.name} at ${(r.t_us / 1e6).toFixed(1)} s`));
      }
      if (mine.length > 3) cell.append(h('span', { class: 'dim' }, `+${mine.length - 3} more`));
      if (!mine.length) cell.append(h('span', { class: 'dim' }, t.fails ? 'older than the latest records' : '---'));
      const age = t.runs ? ((B.hw_us - Math.round(t.last_s * 1e6)) >>> 0) / 1e6 : null;
      return h('tr', { title: t.period_ms ? `period ${t.period_ms} ms` : '' }, td(t.name, 'l'), td(v, 'l ' + verdictClass(v)),
        td(ago(age)), td(t.runs === undefined ? '---' : String(t.runs)), td(t.fails === undefined ? '---' : String(t.fails), t.fails ? 'warn' : ''), cell);
    });
    this.ui.bus.replaceChildren(...rows);
  }
}
