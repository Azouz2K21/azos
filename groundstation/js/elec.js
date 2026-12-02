// ELEC tab: synoptic of the electrical power system (two generators, battery, external power,
// DC BUS 1 and 2 tied through the battery bus, essential bus behind its diodes, shed buses), the
// consumers of each bus with their power state (the feed table of docs/design/electrical-power.md),
// the cockpit switches, the failures that can be injected and what the flight computers know: the
// supply of each lane and the electrical alerts.
// Signals: elec.* (the simulator's truth), fcs.elec_* (what the lanes read from the electrical
// power monitor on CAN-B), lane<X>.supply_v, lane<X>.pwr (sim/sitl_main.c, elec_signals).
// Commands: "elec sw ...", "elec reset", "elec soc ...", "fault elec ..." (ground-station-protocol.md).

import { CanvasBox, h, fmt, isNum, setText, setClass, MONO, COL } from './util.js';

const LANES = ['A', 'B', 'C'];
// fcs_elec_mon_t (apps/fcs/include/fcs_elec.h): bit m of fcs.elec_det
const DETECTIONS = ['ELEC DATA', 'GEN 1 OFF', 'GEN 2 OFF', 'DC BUS 1 OFF', 'DC BUS 2 OFF', 'ESS BUS OFF', 'BATT ONLY',
  'BATT LOW', 'BATT OFF', 'BATT DISCH', 'TIE 1 OPEN', 'TIE 2 OPEN'];
// Consumers of each bus, in the order drawn (keys of elec.c_<key>; sim/elec.c elec_consumers).
const CONSUMERS = {
  bus1: [['lane_a', 'FCC A'], ['eng', 'ENG DISP'], ['main1', 'LOADS'], ['shed1', 'SHED 1']],
  batt: [['stby', 'STANDBY']],
  bus2: [['lane_b', 'FCC B'], ['nd', 'ND'], ['main2', 'LOADS'], ['shed2', 'SHED 2']],
  ess: [['lane_c', 'FCC C'], ['bcu', 'BACKUP'], ['pfd', 'PFD'], ['cas', 'CAS'], ['ess', 'LOADS']],
};
const V_LOW = 22; // V: below the normal range (HLT_BUS_LOW_V)
const V_OFF = 16; // V: bus off (ELC_BUS_OFF_V)

const CSS = `
.elec-wrap { display: grid; grid-template-columns: minmax(0, 2.2fr) minmax(0, 1.25fr) minmax(0, 1fr); gap: 6px; align-items: start; }
.elec-canvas { width: 100%; height: 296px; display: block; background: #000; border: 1px solid var(--line); border-radius: 3px; }
.elec-wrap .card { margin-bottom: 6px; }
.elec-side .row { flex-wrap: wrap; }
.elec-tbl { width: 100%; border-collapse: collapse; font: 11px var(--mono); }
.elec-tbl th { color: var(--dim); font: 600 9px var(--sans); letter-spacing: .06em; text-align: left; padding: 1px 4px; border-bottom: 1px solid var(--line); }
.elec-tbl td { padding: 1px 4px; color: var(--white); white-space: nowrap; }
.elec-det { color: var(--amber); font: 11px var(--mono); min-height: 14px; }
`;

function busColour(v) {
  if (!isNum(v)) return COL.dim;
  if (v < V_OFF) return COL.red;
  if (v < V_LOW) return COL.amber;
  return COL.green;
}

export class ElecPanel {
  constructor(pane, store, send) {
    this.s = store;
    this.send = send;
    this.visible = false;
    this.last = 0;
    if (!document.getElementById('elec-css')) {
      document.head.append(h('style', { id: 'elec-css' }, CSS));
    }
    const canvas = h('canvas', { class: 'elec-canvas' });
    this.box = new CanvasBox(canvas);
    this.ui = { lanes: [] };
    const b = (label, cmd, cls = 'sm', tip) => h('button', { class: 'btn ' + cls, title: tip || cmd, onclick: () => this.send(cmd) }, label);
    const row = (label, ...kids) => h('div', { class: 'row tight' }, h('label', null, label), ...kids);
    const intrBus = h('select', null, ...[['1', 'DC BUS 1'], ['2', 'DC BUS 2'], ['ess', 'ESS BUS'], ['batt', 'BATT BUS']]
      .map(([v, t]) => h('option', { value: v }, t)));
    const intrMs = h('input', { type: 'number', min: 1, max: 60000, step: 10, value: 100, style: 'width:70px' });
    const soc = h('input', { type: 'number', min: 0, max: 100, step: 1, value: 15, style: 'width:56px' });
    const laneRows = LANES.map((l) => {
      const u = { v: h('td'), pwr: h('td'), eng: h('td'), n: h('td') };
      this.ui.lanes.push(u);
      return h('tr', null, h('td', null, 'LANE ' + l), u.v, u.pwr, u.eng, u.n);
    });
    this.ui.fcs = h('div', { class: 'kv' });
    this.ui.det = h('div', { class: 'elec-det' });
    this.ui.end = h('span', { class: 'fv' }, '---');
    const fcc = h('div', { class: 'card' }, h('h3', null, 'Flight computers'),
      h('table', { class: 'elec-tbl' },
        h('tr', null, h('th', null, ''), h('th', null, 'SUPPLY'), h('th', null, 'POWER'), h('th', null, 'ENGAGED'), h('th', null, 'INTERRUPTS')),
        ...laneRows),
      h('div', { class: 'row tight' }, h('span', { class: 'fk' }, 'BATTERY ENDURANCE'), this.ui.end),
      this.ui.det,
      h('div', { class: 'hint' }, 'SUPPLY is the voltage each lane measures at the input of its own power supply. A lane rides through 150 ms without it, then shuts down in order and rejoins by itself when the supply is back.'));
    const side = h('div', { class: 'elec-side' },
      h('div', { class: 'card' }, h('h3', null, 'Switches'),
        row('BAT MSTR', b('ON', 'elec sw bat on'), b('OFF', 'elec sw bat off')),
        row('GEN 1', b('ON', 'elec sw gen1 on', 'sm', 'ON also resets a tripped generator'), b('OFF', 'elec sw gen1 off'),
          h('label', null, 'GEN 2'), b('ON', 'elec sw gen2 on'), b('OFF', 'elec sw gen2 off')),
        row('BUS TIE 1', b('NORM', 'elec sw tie1 norm'), b('OFF', 'elec sw tie1 off'),
          h('label', null, '2'), b('NORM', 'elec sw tie2 norm'), b('OFF', 'elec sw tie2 off')),
        row('SHED BUS', b('NORM', 'elec sw shed norm'), b('EMERG', 'elec sw shed emer', 'sm warn', 'Guarded: gives the shed buses the battery'),
          h('label', null, 'EPU'), b('ON', 'elec sw epu on', 'sm', 'External power: on the ground only'), b('OFF', 'elec sw epu off')),
        row('PROTECTION', b('RESET', 'elec reset', 'sm', 'Reset the tripped contactors'))),
      h('div', { class: 'card' }, h('h3', null, 'Failures'),
        row('GENERATOR', b('GEN 1', 'fault elec gen 1 fail', 'sm warn'), b('GEN 2', 'fault elec gen 2 fail', 'sm warn'),
          b('BATT ONLY', 'fault elec battonly', 'sm warn', 'Both generators fail: the battery alone')),
        row('BUS SHORT', b('BUS 1', 'fault elec bus 1 short', 'sm warn'), b('BUS 2', 'fault elec bus 2 short', 'sm warn'),
          b('ESS', 'fault elec bus ess short', 'sm warn'), b('BATT', 'fault elec bus batt short', 'sm warn')),
        row('OTHER', b('BATTERY', 'fault elec batt fail', 'sm warn'), b('TIE 1 OPEN', 'fault elec tie 1 open', 'sm warn'),
          b('TIE 2 OPEN', 'fault elec tie 2 open', 'sm warn')),
        row('INTERRUPT', intrBus, intrMs, h('span', { class: 'hint' }, 'ms'),
          h('button', { class: 'btn sm warn', onclick: () => this.send(`fault elec interrupt ${intrBus.value} ${Math.round(Number(intrMs.value) || 100)}`) }, 'CUT')),
        row('BATTERY', soc, h('span', { class: 'hint' }, '%'),
          h('button', { class: 'btn sm', onclick: () => this.send(`elec soc ${Number(soc.value) || 0}`) }, 'SET CHARGE'),
          b('REMOVE ALL', 'fault elec none', 'sm danger', 'Remove every electrical failure and reset the protection'))));
    pane.append(h('div', { class: 'elec-wrap' }, canvas, side, fcc));
    store.on('frame', () => {
      this.dirty = true;
    });
  }

  g(name) {
    return this.s.get(name);
  }

  tick(now) {
    if (!this.visible) return;
    if (now - this.last < 100) return;
    this.last = now;
    this._side();
    this._draw();
  }

  _side() {
    LANES.forEach((l, i) => {
      const u = this.ui.lanes[i];
      const on = this.g(`lane${l}.powered`);
      const v = this.g(`lane${l}.supply_v`);
      const pwr = on === 0 ? 'OFF' : this.s.label(`lane${l}.pwr`) || '---';
      const away = this.g(`lane${l}.away`);
      setText(u.v, isNum(v) ? fmt(v, 1) + ' V' : '---');
      setText(u.pwr, away === 1 && on !== 0 ? pwr + ' (AWAY)' : pwr);
      setClass(u.pwr, pwr === 'OK' ? 'c-green' : pwr === 'INTERRUPT' ? 'c-amber' : 'c-red');
      const eng = this.g(`lane${l}.engaged`);
      setText(u.eng, eng === 1 ? 'YES' : 'NO');
      setClass(u.eng, eng === 1 ? 'c-green' : 'c-amber');
      const n = this.g(`lane${l}.pwr_interrupts`);
      setText(u.n, isNum(n) ? String(n) : '---');
    });
    const end = this.g('fcs.elec_endurance');
    setText(this.ui.end, isNum(end) ? fmt(end, 0) + ' min' : '---');
    setClass(this.ui.end, 'fv ' + (isNum(end) ? (end < 5 ? 'c-red' : 'c-amber') : ''));
    const det = this.g('fcs.elec_det');
    const ok = this.g('fcs.elec_ok');
    const names = isNum(det) ? DETECTIONS.filter((_, m) => (Math.round(det) >> m) & 1) : [];
    setText(this.ui.det, ok === 0 ? 'FCS: NO ELECTRICAL DATA' : names.length ? 'FCS: ' + names.join(', ') : '');
  }

  // ---- synoptic ---------------------------------------------------------------------------

  _line(ctx, x1, y1, x2, y2, col, w = 3) {
    ctx.strokeStyle = col;
    ctx.lineWidth = w;
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
  }

  _text(ctx, t, x, y, col = COL.white, size = 11, align = 'center', bold = false) {
    ctx.font = `${bold ? 'bold ' : ''}${size}px ${MONO}`;
    ctx.textAlign = align;
    ctx.fillStyle = col;
    ctx.fillText(t, x, y);
  }

  /** A contactor on a vertical or horizontal conductor: closed (bar), open (gap) or tripped (red). */
  _contactor(ctx, x, y, name, state, vertical, live, diode = false) {
    const col = state === 'TRIPPED' ? COL.red : state === 'CLOSED' ? (live ? COL.green : COL.dim) : COL.amber;
    const s = 7;
    ctx.fillStyle = '#000';
    ctx.fillRect(x - s - 1, y - s - 1, 2 * s + 2, 2 * s + 2);
    ctx.strokeStyle = col;
    ctx.lineWidth = 1.5;
    ctx.strokeRect(x - s, y - s, 2 * s, 2 * s);
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    if (state === 'CLOSED') {
      if (vertical) { ctx.moveTo(x, y - s); ctx.lineTo(x, y + s); } else { ctx.moveTo(x - s, y); ctx.lineTo(x + s, y); }
    } else if (vertical) {
      ctx.moveTo(x - s + 2, y); ctx.lineTo(x + s - 2, y);
    } else {
      ctx.moveTo(x, y - s + 2); ctx.lineTo(x, y + s - 2);
    }
    ctx.stroke();
    this._text(ctx, name + (diode ? ' ▷|' : ''), vertical ? x + s + 4 : x, vertical ? y : y - s - 7, state === 'TRIPPED' ? COL.red : COL.dim, 9,
      vertical ? 'left' : 'center');
  }

  /** A bus bar with its name, voltage and load written from (lx, ly); true when the bus is live. */
  _bus(ctx, x1, x2, y, name, key, lx, ly, align) {
    const v = this.g(`elec.${key}_v`);
    const fault = this.s.label(`elec.${key}_fault`);
    const load = this.g(`elec.${key}_load`);
    const col = busColour(v);
    const volts = isNum(v) ? fmt(v, 1) + ' V' : '--- V';
    const amps = isNum(load) ? fmt(load, 0) + ' A' : '';
    this._line(ctx, x1, y, x2, y, col, 6);
    // name, voltage and load side by side; widths measured so that they never overlap
    ctx.font = `bold 11px ${MONO}`;
    const wn = ctx.measureText(name).width;
    ctx.font = `bold 12px ${MONO}`;
    const wv = ctx.measureText(volts).width;
    ctx.font = `10px ${MONO}`;
    const wa = ctx.measureText(amps).width;
    const total = wn + 8 + wv + 8 + wa;
    const x0 = align === 'right' ? lx - total : align === 'center' ? lx - total / 2 : lx;
    this._text(ctx, name, x0, ly, COL.white, 11, 'left', true);
    this._text(ctx, volts, x0 + wn + 8, ly, col, 12, 'left', true);
    this._text(ctx, amps, x0 + wn + 8 + wv + 8, ly, COL.dim, 10, 'left');
    if (fault && fault !== 'NONE') {
      this._text(ctx, fault === 'SHORT' ? 'SHORT TO GROUND' : 'SUPPLY CUT', x1 + 4, y + 12, COL.red, 10, 'left', true);
    }
    return isNum(v) && v >= V_OFF;
  }

  _consumers(ctx, x1, x2, y, key) {
    const list = CONSUMERS[key];
    const w = (x2 - x1) / list.length;
    list.forEach(([c, name], i) => {
      const on = this.g(`elec.c_${c}`);
      const bx = x1 + i * w + 2;
      ctx.fillStyle = on === 1 ? '#0d2a16' : '#1b1010';
      ctx.fillRect(bx, y, w - 4, 16);
      ctx.strokeStyle = on === 1 ? COL.green : COL.red;
      ctx.lineWidth = 1;
      ctx.strokeRect(bx + 0.5, y + 0.5, w - 5, 15);
      this._text(ctx, name, bx + (w - 4) / 2, y + 8.5, on === 1 ? COL.white : COL.red, 9);
    });
  }

  _source(ctx, x, y, name, state, amps, extra) {
    const col = state === 'ON LINE' || state === 'ON' ? COL.green : state === 'OFF' ? COL.dim : COL.red;
    ctx.strokeStyle = col;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(x, y, 15, 0, 2 * Math.PI);
    ctx.stroke();
    this._text(ctx, name, x, y, col, 10, 'center', true);
    this._text(ctx, state || '---', x, y - 24, col, 10);
    this._text(ctx, isNum(amps) ? fmt(amps, 0) + ' A' : '--- A', x + 22, y, COL.white, 11, 'left');
    if (extra) this._text(ctx, extra, x + 22, y + 13, COL.dim, 10, 'left');
  }

  _draw() {
    const b = this.box;
    if (!b.begin()) return;
    b.changed = false;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    ctx.textBaseline = 'middle';
    const k = (n) => this.s.label(`elec.k_${n}`) || 'OPEN';
    const m = 12;
    const seg = (W - 2 * m) / 3;
    const yBus = 118;
    const yEss = 222;
    const x1a = m;
    const x1b = m + seg - 34;
    const xba = m + seg + 34;
    const xbb = m + 2 * seg - 34;
    const x2a = m + 2 * seg + 34;
    const x2b = W - m;
    // main buses and ties
    const xg1 = x1a + 40;
    const xg2 = x2a + 40;
    const xbat = xba + 34;
    const xepu = xbb - 70;
    const live1 = this._bus(ctx, x1a, x1b, yBus, 'DC BUS 1', 'bus1', x1b - 4, yBus - 12, 'right');
    const liveB = this._bus(ctx, xba, xbb, yBus, 'BATT BUS', 'batt', (xbat + xepu) / 2, yBus - 12, 'center');
    const live2 = this._bus(ctx, x2a, x2b, yBus, 'DC BUS 2', 'bus2', x2b - 4, yBus - 12, 'right');
    this._line(ctx, x1b, yBus, xba, yBus, COL.dim, 2);
    this._contactor(ctx, (x1b + xba) / 2, yBus, 'BTC1', k('btc1'), false, live1 && liveB);
    this._line(ctx, xbb, yBus, x2a, yBus, COL.dim, 2);
    this._contactor(ctx, (xbb + x2a) / 2, yBus, 'BTC2', k('btc2'), false, live2 && liveB);
    const t1 = this.g('elec.tie1_a');
    const t2 = this.g('elec.tie2_a');
    this._text(ctx, isNum(t1) ? fmt(Math.abs(t1), 0) + ' A' : '', (x1b + xba) / 2, yBus + 17, COL.dim, 9);
    this._text(ctx, isNum(t2) ? fmt(Math.abs(t2), 0) + ' A' : '', (xbb + x2a) / 2, yBus + 17, COL.dim, 9);
    // sources
    const ySrc = 36;
    this._line(ctx, xg1, ySrc + 15, xg1, yBus, COL.dim, 2);
    this._contactor(ctx, xg1, 78, 'GC1', k('gc1'), true, live1);
    this._source(ctx, xg1, ySrc, 'G1', this.s.label('elec.gen1'), this.g('elec.gen1_a'));
    this._line(ctx, xg2, ySrc + 15, xg2, yBus, COL.dim, 2);
    this._contactor(ctx, xg2, 78, 'GC2', k('gc2'), true, live2);
    this._source(ctx, xg2, ySrc, 'G2', this.s.label('elec.gen2'), this.g('elec.gen2_a'));
    const ba = this.g('elec.batt_a');
    const soc = this.g('elec.batt_soc');
    const end = this.g('elec.endurance');
    this._line(ctx, xbat, ySrc + 15, xbat, yBus, COL.dim, 2);
    this._contactor(ctx, xbat, 78, 'BC', k('bc'), true, liveB);
    this._source(ctx, xbat, ySrc, 'BAT', this.g('elec.batt_fail') === 1 ? 'FAILED' : isNum(ba) && ba > 1 ? 'DISCH' : 'ON',
      isNum(ba) ? -ba : NaN, isNum(soc) ? fmt(soc, 0) + ' %' + (isNum(end) ? '  ' + fmt(end, 0) + ' min' : '') : '');
    this._line(ctx, xepu, ySrc + 15, xepu, yBus, COL.dim, 2);
    this._contactor(ctx, xepu, 78, 'EPU', k('epu'), true, liveB);
    this._source(ctx, xepu, ySrc, 'EPU', k('epu') === 'CLOSED' ? 'ON' : 'OFF', this.g('elec.epu_a'));
    // consumers of the main buses
    this._consumers(ctx, x1a, x1b, yBus + 32, 'bus1');
    this._consumers(ctx, xba + 60, xbb - 60, yBus + 32, 'batt');
    this._consumers(ctx, x2a, x2b, yBus + 32, 'bus2');
    this._contactor(ctx, x1b - (x1b - x1a) / 8, yBus + 16, '', k('sbc1'), true, live1);
    this._contactor(ctx, x2b - (x2b - x2a) / 8, yBus + 16, '', k('sbc2'), true, live2);
    // essential bus and its three diode feeders
    const xe1 = xba - 10;
    const xe2 = xbb + 10;
    const liveE = this._bus(ctx, xe1, xe2, yEss, 'ESS BUS', 'ess', xe1 - 8, yEss, 'right');
    const feed = (xFrom, xTo, name, key, live) => {
      this._line(ctx, xFrom, yBus + 3, xFrom, yBus + 26, COL.dim, 2);
      this._line(ctx, xFrom, yBus + 52, xFrom, yEss - 40, COL.dim, 2);
      this._line(ctx, xFrom, yEss - 40, xTo, yEss - 40, COL.dim, 2);
      this._line(ctx, xTo, yEss - 40, xTo, yEss - 3, COL.dim, 2);
      this._contactor(ctx, xTo, yEss - 24, name, k(key), true, live && liveE, true);
    };
    feed(x1b - 16, xe1 + 24, 'EF1', 'ef1', live1);
    feed((xba + xbb) / 2, (xba + xbb) / 2, 'EBC', 'ebc', liveB);
    feed(x2a + 16, xe2 - 24, 'EF2', 'ef2', live2);
    this._consumers(ctx, xe1, xe2, yEss + 26, 'ess');
    this._text(ctx, 'green: powered   amber: below 22 V or open   red: off, failed or tripped', m, H - 9, COL.dim, 9, 'left');
    if (this.s.stale) {
      ctx.fillStyle = 'rgba(0,0,0,0.55)';
      ctx.fillRect(0, 0, W, H);
      this._text(ctx, 'NO DATA', W / 2, H / 2, COL.red, 18, 'center', true);
    }
  }
}
