// ACTUATORS tab: the four flight-control actuators and their twelve Motor Control Electronics
// (MCE) channels. For each actuator: command and ram position, load, force fight and the lanes'
// equalisation, hydraulic load pressures or motor speed; for each channel: the MCE state (truth)
// and the state the flight software sees, current, coil and electronics temperatures and the
// findings. Failures are injected with the commands of docs/icd/ground-station-protocol.md
// ("fault mce <act> <lane> <failure>", "fault act <act> <failure>").
// Signals: act.<act>.* and act.<act>.<lane>.* (sim/sitl_main.c, act_signals).

import { h, fmt, isNum, setText, setClass } from './util.js';

const ACTS = [
  ['fwd', 'FWD', 'EHSA'], ['left', 'LEFT', 'EHSA'], ['right', 'RIGHT', 'EHSA'], ['tail', 'TAIL', 'EMA'],
];
const KIND_TEXT = { EHSA: 'electro-hydraulic, tandem ram, DDV', EMA: 'electromechanical, 3 winding sets' };
const LANES = ['A', 'B', 'C'];
const RATED_A = { EHSA: 2, EMA: 12 }; // channel rated current, A (sim/actuator_params.h)

// HAL_MCE_BIT_* (hal/include/hal.h)
export const MCE_BITS = [
  [0x1, 'CMD TIMEOUT'], [0x2, 'CMD INVALID'], [0x4, 'LVDT'], [0x8, 'COIL OPEN'], [0x10, 'COIL SHORT'],
  [0x20, 'POWER STAGE'], [0x40, 'I SENSOR'], [0x80, 'OVERTEMP'], [0x100, 'TEMP HIGH'], [0x200, 'UNDERVOLT'],
  [0x400, 'RAM JAM'], [0x800, 'SEC SLIDE'], [0x1000, 'SELF-TEST'],
];
// FCS_ACTF_* and FCS_ACTU_* (apps/fcs/include/fcs_act.h)
const FCS_FLAGS = [[0x1, 'LOST'], [0x2, 'HALT'], [0x4, 'BUS LOSS'], [0x8, 'INVALID'], [0x10, 'FORCE FIGHT'], [0x20, 'CMD OFF']];
const UNIT_FLAGS = [[0x1, 'RAM JAMMED'], [0x2, 'SLIDE JAMMED'], [0x4, 'BYPASS 1'], [0x8, 'BYPASS 2'], [0x10, 'NO CHANNEL'], [0x20, 'NO HYD POWER']];

const CH_FAULTS = [
  ['coil_open', 'OPEN', 'Coil (winding set) open circuit'],
  ['coil_short', 'SHORT', 'Short across the coil terminals'],
  ['stuck_on', 'STUCK ON', 'Power stage stuck on at full supply'],
  ['halt', 'HALT', 'MCE processor halts'],
  ['bus', 'BUS', 'MCE loses its actuator bus'],
  ['lvdt', 'LVDT', 'Ram LVDT secondary winding open'],
  ['isense', 'I SENSE', 'Bias on the control current sensor'],
  ['overtemp', 'HOT', 'Power-stage cooling lost (20 K/s)'],
  ['none', 'CLEAR', 'Remove this channel\'s failures (a failed channel stays failed until FCC RESET)'],
];
const ACT_FAULTS = {
  EHSA: [['jam', 'RAM JAM'], ['spool', 'SLIDE JAM'], ['bypass1', 'BYP 1'], ['bypass2', 'BYP 2'], ['slow', 'SLOW'], ['none', 'CLEAR']],
  EMA: [['jam', 'RAM JAM'], ['slow', 'SLOW'], ['none', 'CLEAR']],
};

const MCE_CLASS = { ENGAGED: 'c-green', STANDBY: 'c-cyan', TEST: 'c-cyan', FAILED: 'c-red', HALTED: 'c-red', OFF: 'c-dim' };
const FCS_CLASS = { ENGAGED: 'c-green', STANDBY: 'c-cyan', TEST: 'c-cyan', FAILED: 'c-red', LOST: 'c-amber', 'NO DATA': 'c-dim' };

const CSS = `
.act-grid { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 6px; align-items: start; }
.act-sub { color: var(--dim); font: 10px var(--sans); letter-spacing: .04em; text-transform: none; }
.act-bar { position: relative; height: 14px; background: #050a0e; border: 1px solid var(--line); border-radius: 2px; margin: 2px 0 4px; }
.act-bar .mid { position: absolute; left: 50%; top: 0; bottom: 0; width: 1px; background: var(--line2); }
.act-bar .pos { position: absolute; top: 3px; bottom: 3px; background: var(--green); opacity: .8; }
.act-bar .cmd { position: absolute; top: -2px; bottom: -2px; width: 2px; margin-left: -1px; background: var(--white); }
.act-tbl { width: 100%; border-collapse: collapse; font: 11px var(--mono); margin: 4px 0; table-layout: fixed; }
.act-tbl th { color: var(--dim); font: 600 9px var(--sans); letter-spacing: .06em; text-align: left; padding: 1px 3px; border-bottom: 1px solid var(--line); }
.act-tbl td { padding: 1px 3px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; color: var(--white); }
.act-tbl td.num, .act-tbl th.num { text-align: right; }
.act-tbl col.c-ch { width: 14px; } .act-tbl col.c-st { width: 19%; } .act-tbl col.c-i { width: 21%; }
.act-tbl col.c-t { width: 8%; }
.act-ibar { display: inline-block; vertical-align: middle; width: 22px; height: 6px; margin-left: 3px; background: #050a0e; position: relative; border: 1px solid var(--line); }
.act-ibar i { position: absolute; top: 0; bottom: 0; background: var(--cyan); }
.act-find { color: var(--amber); }
.act-faults { display: flex; flex-wrap: wrap; gap: 3px; align-items: center; margin-top: 3px; }
.act-faults > label { color: var(--dim); font-size: 10px; min-width: 46px; }
.act-faults .btn.sm { padding: 2px 5px; }
`;

function card(title, sub, badge, ...kids) {
  return h('div', { class: 'card' }, h('h3', null, title, h('span', { class: 'act-sub' }, sub), badge), ...kids);
}

function names(word, table) {
  const out = [];
  if (!isNum(word)) return out;
  const w = Math.round(word);
  for (const [bit, name] of table) if (w & bit) out.push(name);
  return out;
}

export class ActuatorsPanel {
  constructor(pane, store, send) {
    this.store = store;
    this.send = send;
    this.visible = false;
    this.last = 0;
    if (!document.getElementById('act-css')) document.head.append(h('style', { id: 'act-css' }, CSS));
    const grid = h('div', { class: 'act-grid' });
    pane.append(grid);
    this.ui = ACTS.map(([id, label, kind]) => this._card(grid, id, label, kind));
  }

  _card(grid, id, label, kind) {
    const u = { id, kind, lane: 'A' };
    u.badge = h('span', { class: 'badge' }, '---');
    u.pos = h('div', { class: 'pos' });
    u.cmd = h('div', { class: 'cmd' });
    const bar = h('div', { class: 'act-bar', title: 'Ram position (bar) and voted command (white), full stroke -1..+1' },
      h('div', { class: 'mid' }), u.pos, u.cmd);
    const kv = h('div', { class: 'kv' });
    const f = (k, cls) => {
      const v = h('span', { class: 'fv ' + (cls || '') }, '---');
      kv.append(h('span', { class: 'fk' }, k), v);
      return v;
    };
    u.f = {
      cmd: f('CMD'), xpos: f('POS'),
      load: f('LOAD kN'), rate: f('RATE /s'),
      ff: f('FORCE FIGHT'), eq: f('EQUALISE'),
      p: f(kind === 'EMA' ? 'MOTOR rad/s' : 'Δp 1/2 bar'), find: f('ACTUATOR'),
    };
    const tbl = h('table', { class: 'act-tbl' },
      h('colgroup', null, h('col', { class: 'c-ch' }), h('col', { class: 'c-st' }), h('col', { class: 'c-st' }),
        h('col', { class: 'c-i' }), h('col', { class: 'c-t' }), h('col', { class: 'c-t' }), h('col')),
      h('tr', null, [['', ''], ['MCE', 'MCE channel state (simulation truth)'], ['FCS VIEW', 'Channel state as seen by this lane\'s flight software'],
        ['CURRENT A', 'Coil current, A (bar: fraction of rated)'], ['COIL', 'Coil temperature, °C'],
        ['ELEC', 'MCE electronics temperature, °C'], ['FINDINGS', 'MCE monitor findings and FCS channel flags']]
        .map(([t, tip]) => h('th', { title: tip, class: t === 'COIL' || t === 'ELEC' || t === 'CURRENT A' ? 'num' : '' }, t))));
    u.ch = LANES.map((L) => {
      const c = {
        st: h('td'), fcs: h('td'), cur: h('td', { class: 'num' }), tc: h('td', { class: 'num' }),
        te: h('td', { class: 'num' }), find: h('td', { class: 'act-find' }), ibar: h('i'),
      };
      c.curTxt = h('span');
      c.cur.append(c.curTxt, h('span', { class: 'act-ibar' }, c.ibar));
      tbl.append(h('tr', null, h('td', { class: 'c-dim' }, L), c.st, c.fcs, c.cur, c.tc, c.te, c.find));
      return c;
    });
    // failure injection
    const laneSeg = h('div', { class: 'seg' });
    const laneBtns = {};
    for (const L of LANES) {
      laneBtns[L] = h('button', { class: 'btn sm' + (L === 'A' ? ' on' : ''), onclick: () => {
        u.lane = L;
        for (const k in laneBtns) laneBtns[k].classList.toggle('on', k === L);
      } }, L);
      laneSeg.append(laneBtns[L]);
    }
    const chRow = h('div', { class: 'act-faults' }, h('label', null, 'CHANNEL'), laneSeg,
      CH_FAULTS.map(([cmd, text, tip]) => h('button', {
        class: 'btn sm ' + (cmd === 'none' ? '' : 'danger'), title: `${tip} (fault mce ${id} <lane> ${cmd})`,
        onclick: () => this.send(`fault mce ${id} ${u.lane} ${cmd}`),
      }, text)));
    const actRow = h('div', { class: 'act-faults' }, h('label', null, 'ACTUATOR'),
      ACT_FAULTS[kind].map(([cmd, text]) => h('button', {
        class: 'btn sm ' + (cmd === 'none' ? '' : 'danger'), title: `fault act ${id} ${cmd}`,
        onclick: () => this.send(`fault act ${id} ${cmd}`),
      }, text)));
    grid.append(card(label, KIND_TEXT[kind], u.badge, bar, kv, tbl, chRow, actRow));
    return u;
  }

  tick(now) {
    if (!this.visible || now - this.last < 100) return;
    this.last = now;
    const S = this.store;
    for (const u of this.ui) {
      const p = `act.${u.id}.`;
      const g = (n) => S.get(p + n);
      const pos = g('pos');
      const cmd = g('cmd');
      if (isNum(pos)) {
        const x = Math.max(-1, Math.min(1, pos));
        u.pos.style.left = (50 + Math.min(0, x) * 50) + '%';
        u.pos.style.width = (Math.abs(x) * 50) + '%';
      }
      u.cmd.style.display = isNum(cmd) ? '' : 'none';
      if (isNum(cmd)) u.cmd.style.left = (50 + Math.max(-1, Math.min(1, cmd)) * 50) + '%';
      setText(u.f.cmd, fmt(cmd, 3));
      setText(u.f.xpos, fmt(pos, 3));
      setText(u.f.load, fmt(g('load_kn'), 2));
      setText(u.f.rate, fmt(g('rate'), 2));
      const ff = g('ff');
      const fcsFf = g('fcs_ff');
      setText(u.f.ff, isNum(ff) ? `${fmt(ff, 1)} %` + (isNum(fcsFf) ? ` (FCS ${fmt(fcsFf, 0)})` : '') : '---');
      setClass(u.f.ff, 'fv ' + (!isNum(ff) ? 'c-dim' : ff < 5 ? 'c-green' : ff < 25 ? 'c-amber' : 'c-red'));
      setText(u.f.eq, fmt(g('eq'), 4));
      setText(u.f.p, u.kind === 'EMA' ? fmt(g('inner'), 0) : `${fmt(g('dp1'), 0)} / ${fmt(g('dp2'), 0)}`);
      const uf = names(g('flags'), UNIT_FLAGS);
      const byp = g('bypass');
      if (u.kind === 'EHSA' && isNum(byp) && byp > 0 && !uf.length) uf.push(byp >= 3 ? 'BYPASSED' : `BYP ${byp} OPEN`);
      setText(u.f.find, uf.length ? uf.join(', ') : 'none');
      setClass(u.f.find, 'fv ' + (uf.length ? 'c-amber' : 'c-dim'));

      let engaged = 0;
      let degraded = uf.some((n) => n === 'SLIDE JAMMED' || n === 'BYPASS 1' || n === 'BYPASS 2');
      const failed = uf.some((n) => n === 'RAM JAMMED' || n === 'NO CHANNEL');
      const rated = RATED_A[u.kind];
      LANES.forEach((L, k) => {
        const c = u.ch[k];
        const q = `${p}${L}.`;
        const st = S.label(q + 'state') || '---';
        const fv = S.label(q + 'fcs') || '---';
        if (st === 'ENGAGED') engaged++;
        setText(c.st, st);
        setClass(c.st, MCE_CLASS[st] || 'c-dim');
        setText(c.fcs, fv);
        setClass(c.fcs, FCS_CLASS[fv] || 'c-dim');
        const cur = S.get(q + 'cur');
        setText(c.curTxt, isNum(cur) ? (cur >= 0 ? '+' : '') + cur.toFixed(rated > 5 ? 2 : 3) : '---');
        if (isNum(cur)) {
          const x = Math.max(-1, Math.min(1, cur / rated));
          c.ibar.style.left = (50 + Math.min(0, x) * 50) + '%';
          c.ibar.style.width = (Math.abs(x) * 50) + '%';
        }
        setText(c.tc, fmt(S.get(q + 'tcoil'), 0));
        setText(c.te, fmt(S.get(q + 'telec'), 0));
        const fnd = names(S.get(q + 'bits'), MCE_BITS).concat(names(S.get(q + 'fflags'), FCS_FLAGS));
        setText(c.find, fnd.length ? fnd.join(' ') : '');
        c.find.title = fnd.join(', ');
        if (fv === 'FAILED' || fv === 'LOST' || st === 'FAILED' || st === 'HALTED' ||
            names(S.get(q + 'fflags'), FCS_FLAGS).some((n) => n !== 'CMD OFF')) degraded = true;
      });
      const txt = failed ? 'FAIL' : degraded ? 'DEGRADED' : engaged === 3 ? '3 CH ENGAGED' : `${engaged} CH ENGAGED`;
      setText(u.badge, txt);
      setClass(u.badge, 'badge ' + (failed ? 'red' : degraded ? 'amber' : engaged === 3 ? 'green' : ''));
    }
  }
}
