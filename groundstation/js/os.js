// OS tab: the AZOS operating system of each lane. Health of the three lanes, the schedule of the
// selected lane (every process with its rate, release times, budget and measured times, and a
// timeline of one major frame), partition processor time, the CBIT results table and the fault
// log. Static tables come from the os_config message (sent on connect and when a lane boots),
// live figures from "os" in the status message (docs/icd/ground-station-protocol.md, OS view).

import { h, setText, setClass, storageGet, storageSet } from './util.js';
import { faultInfo, faultName } from './fault_catalogue.js';
import { FUNC_CRC_NONE, funcName } from './func_names.js';

const LANES = ['A', 'B', 'C'];
const PART_COL = ['#3ad7f5', '#ffb526', '#3ee45e', '#ff63e6', '#b48cff', '#ff8a3d', '#9be05a', '#f1f5f7'];
const SEV_RANK = { INFO: 0, ADVISORY: 1, CAUTION: 2, WARNING: 3, FATAL: 4 };
const BYTES_TESTS = new Set(['RAM', 'CODE', 'CONFIG']);

const CSS = `
.os-top { display: grid; grid-template-columns: auto repeat(3, minmax(0, 1fr)); gap: 6px; margin-bottom: 6px; align-items: stretch; }
.os-pick { display: flex; flex-direction: column; justify-content: center; gap: 4px; }
.os-lane { cursor: pointer; }
.os-lane.sel { border-color: var(--cyan); }
.os-lane .fv { white-space: normal; overflow-wrap: anywhere; }
.os-grid { display: grid; grid-template-columns: minmax(0, 1.6fr) minmax(0, 1fr); gap: 6px; align-items: start; }
.os-col { display: flex; flex-direction: column; gap: 6px; min-width: 0; }
.os-scroll { overflow-x: auto; }
.os-t { border-collapse: collapse; width: 100%; font: 11px/15px var(--mono); }
.os-t th { color: var(--dim); font: 700 9px/14px var(--sans); letter-spacing: .05em; text-align: right; padding: 1px 5px;
  border-bottom: 1px solid var(--line); white-space: nowrap; }
.os-t td { text-align: right; padding: 1px 5px; white-space: nowrap; color: var(--white); border-bottom: 1px solid #101a22; }
.os-t .l { text-align: left; }
.os-t tr.off td { color: var(--dim); }
.os-t td.bad, .os-bad { color: var(--red); }
.os-t td.warn, .os-warn { color: var(--amber); }
.os-t td.good, .os-good { color: var(--green); }
.os-t td.dim, .os-dim { color: var(--dim); }
.os-t td.wrap { white-space: normal; }
.os-sev-INFO { color: var(--dim) !important; }
.os-sev-ADVISORY { color: var(--cyan) !important; }
.os-sev-CAUTION { color: var(--amber) !important; }
.os-sev-WARNING { color: var(--red) !important; }
.os-sev-FATAL { color: var(--red) !important; font-weight: 700; }
.os-sw { display: inline-block; width: 9px; height: 9px; border-radius: 2px; margin-right: 5px; vertical-align: -1px; }
.os-tl svg { width: 100%; height: auto; display: block; }
.os-sum { font: 11px/16px var(--mono); color: var(--text); margin-bottom: 4px; }
.os-sum b { color: var(--white); font-weight: 400; }
`;

function popcount(x) {
  let n = 0;
  for (let v = x >>> 0; v; v &= v - 1) n++;
  return n;
}

function bits(mask, count) {
  const out = [];
  for (let i = 0; i < count; i++) if (mask & (1 << i)) out.push(i);
  return out;
}

/** "0-4" style list of set bits. */
function ranges(list) {
  const out = [];
  for (let i = 0; i < list.length; i++) {
    let j = i;
    while (j + 1 < list.length && list[j + 1] === list[j] + 1) j++;
    out.push(j > i ? `${list[i]}-${list[j]}` : `${list[i]}`);
    i = j;
  }
  return out.join(',');
}

function esc(s) {
  return String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
}

function ms(us, dp = 2) {
  return (us / 1000).toFixed(dp);
}

function hex(v, n = 4) {
  return '0x' + (v >>> 0).toString(16).toUpperCase().padStart(n, '0');
}

/** Tooltips of the lane summary fields. */
const LANE_FIELD_HINT = {
  frames: 'Frame deadlines missed (a tick whose work ended more than the frame deadline after the backplane ' +
    'released it, in real time) and frame overruns (ticks that came while the previous tick was running)',
};

function td(text, cls) {
  return h('td', cls ? { class: cls } : null, text);
}

/** Function cell of a fault record: the name a RAM record carries; for an NVM record (only the
 *  CRC of the name kept) the name the generated table gives for its file and CRC
 *  (func_names.js, tools/gen_func_names.py), the CRC in the tooltip; else the CRC. */
function funcCell(r) {
  if (r.func) return td(r.func, 'l');
  if (r.func_crc === FUNC_CRC_NONE) return td('---', 'l dim');
  const name = funcName(r.file, r.func_crc);
  if (name) return h('td', { class: 'l', title: `from the CRC ${hex(r.func_crc)} of the record (NVM)` }, name);
  return h('td', { class: 'l dim', title: 'function not in the table of tools/gen_func_names.py' }, 'crc ' + hex(r.func_crc));
}

function th(text, cls, title) {
  return h('th', { class: cls, title }, text);
}

// FCS fault records in the AZOS fault log: code 0x2000 + the code of faults/fcs.ini, the start of
// the application range (FCS_FAULT_KCODE, apps/fcs/include/fcs_fault_log.h).
const FCS_KCODE_FIRST = 0x2000;
const FCS_KCODE_LAST = 0x7FFF;

/** The FCS catalogue entry of an AZOS fault code, or null. */
function fcsEntry(code) {
  return code >= FCS_KCODE_FIRST && code <= FCS_KCODE_LAST ? faultInfo('fcs', code - FCS_KCODE_FIRST) : null;
}

/** Name cell of a record or active fault: the FCS maintenance message, else the catalogue name. */
function faultCell(r) {
  const f = fcsEntry(r.code);
  if (!f) return td(r.name || '(unknown)', 'l');
  return h('td', { class: 'l', title: `${f.name}: ${f.text}${f.detail ? '. Detail: ' + f.detail : ''}` }, f.maint || f.name);
}

// Detail of FLT_FAULT_CLEARED: occurrences * FLR_OCC_SCALE + code * FLR_DETAIL_SCALE + detail
// (params/fcs_health.ini).
const FLR_DETAIL_SCALE = 256;
const FLR_OCC_SCALE = 8388608;

/** Detail cell: for FLT_FAULT_CLEARED the fault that cleared, its detail and its occurrences. */
function detailCell(r) {
  const f = fcsEntry(r.code);
  if (f && f.name === 'FLT_FAULT_CLEARED') {
    const occ = Math.floor(r.detail / FLR_OCC_SCALE);
    const code = Math.floor((r.detail % FLR_OCC_SCALE) / FLR_DETAIL_SCALE);
    const det = r.detail % FLR_DETAIL_SCALE;
    return h('td', { title: `cleared: code ${code}, detail ${det}, ${occ} occurrence(s) since P2 started` },
      `${faultName('fcs', code)} /${det} x${occ}`);
  }
  return td(String(r.detail));
}

/** Rate of a process: releases per major frame, Hz, and whether the releases are evenly spaced. */
export function processRate(p, C) {
  const minors = bits(p.minor_mask, C.minors_per_major);
  const period = Math.max(1, p.major_period || 1);
  const perMajor = minors.length / period;
  const hz = (perMajor * 1e6) / C.major_us;
  let even = true;
  if (minors.length > 1) {
    const gaps = minors.map((m, i) => (i + 1 < minors.length ? minors[i + 1] : minors[0] + C.minors_per_major) - m);
    even = gaps.every((g) => g === gaps[0]);
  }
  const label = period > 1 ? `x${minors.length}/${period}` : `x${minors.length}`;
  return { minors, perMajor, hz, even, label, period };
}

/** Release times of a process within the major frame, us. */
export function releaseTimes(p, C) {
  return bits(p.minor_mask, C.minors_per_major).map((m) => (m * C.ticks_per_minor + p.tick) * C.tick_us);
}

export class OsView {
  constructor(pane, store) {
    this.store = store;
    this.visible = false;
    this.cfg = store.osConfig || null;
    this.lane = Math.max(0, LANES.indexOf(storageGet('azos.gs.oslane', 'A')));
    this.built = null; // key of the tables the static parts were built for

    if (!document.getElementById('os-css')) document.head.append(h('style', { id: 'os-css' }, CSS));

    const top = h('div', { class: 'os-top' });
    const pick = h('div', { class: 'card os-pick' }, h('h3', null, 'AZOS'));
    this.ui = { lanes: [] };
    this.ui.ver = h('div', { class: 'os-sum' }, '---');
    pick.append(this.ui.ver, h('div', { class: 'hint' }, 'Click a lane for its schedule, CBIT and fault log.'));
    top.append(pick);
    LANES.forEach((L, i) => {
      const kv = h('div', { class: 'kv' });
      const f = {};
      for (const [k, label] of [['state', 'STATE'], ['sched', 'SCHEDULE'], ['load', 'LOAD %'], ['major', 'MAJOR'],
        ['frames', 'FRAMES'], ['cbit', 'CBIT'], ['faults', 'FAULTS'], ['nvm', 'NVM LOG'], ['worst', 'WORST']]) {
        f[k] = h('span', { class: 'fv' }, '---');
        kv.append(h('span', { class: 'fk', title: LANE_FIELD_HINT[k] }, label), f[k]);
      }
      const badge = h('span', { class: 'badge' }, '---');
      const el = h('div', { class: 'card os-lane', onclick: () => this.pick(i), title: `Show lane ${L}` },
        h('h3', null, `Lane ${L}`, badge), kv);
      top.append(el);
      this.ui.lanes.push({ el, f, badge });
    });

    const grid = h('div', { class: 'os-grid' });
    const left = h('div', { class: 'os-col' });
    const right = h('div', { class: 'os-col' });
    grid.append(left, right);

    this.ui.schedTitle = h('h3', null, 'Schedule');
    this.ui.schedHint = h('div', { class: 'hint', style: 'margin-bottom:3px' });
    this.ui.schedBody = h('tbody');
    const schedTable = h('table', { class: 'os-t' },
      h('thead', null, h('tr', null,
        th('PROCESS', 'l'), th('PARTITION', 'l'), th('RATE', null, 'Releases per major frame'), th('Hz'),
        th('MINORS', 'l', 'Minor frames in which it is released'), th('TICK'),
        th('RELEASE AT ms', 'l', 'Release times within the major frame'), th('BUDGET µs'), th('LAST µs'),
        th('MAX µs'), th('AVG µs'), th('MIN µs'), th('OVERRUNS'), th('MISSED', null, 'Major frames with a missed release'),
        th('STACK B', null, 'Last / largest stack use of a release, bytes'))),
      this.ui.schedBody);
    left.append(h('div', { class: 'card' }, this.ui.schedTitle, this.ui.schedHint, h('div', { class: 'os-scroll' }, schedTable)));

    this.ui.tl = h('div', { class: 'os-tl' });
    this.ui.tlTitle = h('h3', null, 'Major frame');
    left.append(h('div', { class: 'card' }, this.ui.tlTitle, this.ui.tl,
      h('div', { class: 'hint' }, 'Columns are ticks (625 µs), 10 per minor frame, 4 minor frames per 25 ms major frame. ' +
        'Shading: partition time windows. Each mark is one release at its tick: outline = budget, fill = last execution time ' +
        '(red after an overrun). Grey rows are not in the active schedule.')));

    this.ui.flogSum = h('div', { class: 'os-sum' }, '---');
    this.ui.flogBody = h('tbody');
    this.ui.nvmBody = h('tbody');
    this.ui.activeBody = h('tbody');
    left.append(h('div', { class: 'card' }, h('h3', null, 'Fault log (newest first)'), this.ui.flogSum,
      h('div', { class: 'os-scroll' }, h('table', { class: 'os-t' },
        h('thead', null, h('tr', null, th('TIME s', 'l'), th('SEV', 'l'), th('CODE', 'l'), th('NAME', 'l'),
          th('SOURCE', 'l', 'Lane / partition / process'), th('FILE', 'l'), th('LINE'), th('FUNCTION', 'l'), th('DETAIL'))),
        this.ui.flogBody)),
      h('div', { class: 'os-sum', style: 'margin-top:6px' }, 'Non-volatile copy (kept across lane resets; function as CRC-16 of its name):'),
      h('div', { class: 'os-scroll' }, h('table', { class: 'os-t' },
        h('thead', null, h('tr', null, th('TIME s', 'l'), th('SEV', 'l'), th('CODE', 'l'), th('NAME', 'l'),
          th('SOURCE', 'l'), th('FILE', 'l'), th('LINE'), th('FUNCTION', 'l'), th('DETAIL'))),
        this.ui.nvmBody))));

    this.ui.partBody = h('tbody');
    this.ui.ident = h('div', { class: 'os-sum' }, '---');
    right.append(h('div', { class: 'card' }, h('h3', null, 'Partitions'), this.ui.ident,
      h('table', { class: 'os-t' },
        h('thead', null, h('tr', null, th('PARTITION', 'l'), th('DAL', 'l'), th('WINDOW TICKS', 'l'), th('MODE', 'l'),
          th('CPU %', null, 'Share of the last major frame'), th('MAX %'), th('RESTARTS'))),
        this.ui.partBody)));

    this.ui.cbitBody = h('tbody');
    right.append(h('div', { class: 'card' }, h('h3', null, 'Continuous BIT (slack time)'),
      h('div', { class: 'os-scroll' }, h('table', { class: 'os-t' },
        h('thead', null, h('tr', null, th('TEST', 'l'), th('PERIOD ms', null, 'Shortest interval between two steps'),
          th('VERDICT', 'l'), th('LAST RUN', null, 'Time since the last step'), th('RUNS'), th('FAILS'), th('CYCLES', null, 'Full-coverage cycles'),
          th('CYCLE ms', null, 'Time of the last full-coverage cycle'), th('COVERAGE', null, 'Bytes, checks or items of one cycle'),
          th('LAST DETAIL'))),
        this.ui.cbitBody))));

    this.ui.activeHint = h('div', { class: 'os-sum' });
    right.append(h('div', { class: 'card' }, h('h3', null, 'Active faults'), this.ui.activeHint,
      h('table', { class: 'os-t' },
        h('thead', null, h('tr', null, th('CODE', 'l'), th('NAME', 'l'), th('SOURCE', 'l'), th('SEV', 'l'), th('COUNT'),
          th('FIRST s'), th('LAST s'))),
        this.ui.activeBody)));

    pane.append(top, grid);

    store.on('os_config', (m) => {
      this.cfg = m;
      this.built = null;
      if (this.visible) this.render();
    });
    store.on('status', () => {
      if (this.visible) this.render();
    });
    this.pick(this.lane);
  }

  pick(i) {
    this.lane = i;
    storageSet('azos.gs.oslane', LANES[i]);
    this.ui.lanes.forEach((u, k) => u.el.classList.toggle('sel', k === i));
    this.built = null;
    this.render();
  }

  show() {
    this.visible = true;
    this.render();
  }

  // ------------------------------------------------------------------ helpers

  laneCfg() {
    const C = this.cfg;
    return C && Array.isArray(C.lanes) ? C.lanes[this.lane] : null;
  }

  source(src, lc) {
    const lane = (src >> 12) & 0xf;
    const part = (src >> 8) & 0xf;
    const proc = src & 0xff;
    const pn = part === 0xf ? 'module' : (lc && lc.partitions[part] ? lc.partitions[part].name : `P${part}`);
    const qn = proc === 0xff ? '' : (lc && lc.processes[proc] ? lc.processes[proc].name : `#${proc}`);
    return `${LANES[lane] || lane}/${pn}${qn ? '/' + qn : ''}`;
  }

  /** Window mask of each partition in the active schedule. */
  windows(lc, live) {
    const s = live && live.sched ? lc.schedules[live.sched.cur] : null;
    return lc.partitions.map((p, k) => (s && Array.isArray(s.windows) ? s.windows[k] : p.window));
  }

  // ------------------------------------------------------------------ rendering

  render() {
    const st = this.store.status;
    const os = st && Array.isArray(st.os) ? st.os : [];
    this.renderLanes(os);
    const C = this.cfg;
    const lc = this.laneCfg();
    const live = os[this.lane];
    if (!C || !lc || !lc.valid) {
      setText(this.ui.schedTitle, `Schedule: lane ${LANES[this.lane]}`);
      setText(this.ui.schedHint, C ? `Lane ${LANES[this.lane]} is not running AZOS (off or booting).` : 'Waiting for the simulator…');
      this.ui.schedBody.replaceChildren();
      this.ui.tl.replaceChildren();
      this.ui.partBody.replaceChildren();
      this.ui.cbitBody.replaceChildren();
      this.ui.flogBody.replaceChildren();
      this.ui.nvmBody.replaceChildren();
      this.ui.activeBody.replaceChildren();
      setText(this.ui.flogSum, '---');
      setText(this.ui.ident, '---');
      setText(this.ui.activeHint, '');
      return;
    }
    setText(this.ui.ver, `kernel ${lc.version}  ·  ${C.tick_us} µs tick  ·  ${C.ticks_per_minor}×${C.minors_per_major} ticks  ·  ${ms(C.major_us, 0)} ms major`);
    setText(this.ui.ident, `${lc.ident || '(no part number)'}  ·  config CRC ${lc.config_crc}  ·  image CRC ${lc.image_crc}  ·  module ${lc.module_id}`);
    this.renderSchedule(C, lc, live);
    this.renderTimeline(C, lc, live);
    this.renderPartitions(lc, live);
    this.renderCbit(C, lc, live);
    this.renderFaults(lc, live);
  }

  renderLanes(os) {
    LANES.forEach((L, i) => {
      const u = this.ui.lanes[i];
      const o = os[i];
      const lc = this.cfg && this.cfg.lanes ? this.cfg.lanes[i] : null;
      if (!o || !o.parts) {
        const s = o ? o.state : '---';
        for (const k in u.f) setText(u.f[k], '---');
        setText(u.f.state, s);
        setText(u.badge, s);
        setClass(u.badge, 'badge');
        return;
      }
      const fails = (o.cbit || []).filter((c) => c.v === 'FAIL').length;
      const pass = (o.cbit || []).filter((c) => c.v === 'PASS').length;
      const fl = o.flog || {};
      const sname = lc && lc.schedules && lc.schedules[o.sched.cur] ? lc.schedules[o.sched.cur].name : o.sched.cur;
      const nname = lc && lc.schedules && lc.schedules[o.sched.next] ? lc.schedules[o.sched.next].name : o.sched.next;
      setText(u.f.state, o.state);
      setText(u.f.sched, o.sched.next !== o.sched.cur ? `${sname} → ${nname}` : String(sname));
      setText(u.f.load, `${(o.load / 10).toFixed(1)} / ${(o.load_max / 10).toFixed(1)}`);
      setText(u.f.major, String(o.major));
      // frame timing (HLR-AZOS-070, os-timing.md): deadlines missed in real time, ticks that came
      // while the previous tick's work was still running
      setText(u.f.frames, `${o.deadline_misses ?? '---'} missed  ${o.frame_overruns ?? '---'} overrun`);
      setClass(u.f.frames, 'fv' + (o.deadline_misses > 0 || o.frame_overruns > 0 ? ' os-bad' : ' os-good'));
      setText(u.f.cbit, `${pass} pass  ${fails} fail`);
      setClass(u.f.cbit, 'fv' + (fails ? ' os-bad' : ' os-good'));
      setText(u.f.faults, `${fl.active} active  ${fl.records} logged`);
      setText(u.f.nvm, fl.nvm_depth ? `${fl.nvm_held}/${fl.nvm_depth}  pend ${fl.nvm_pending}` : 'none');
      setText(u.f.worst, fl.active ? fl.worst : '---');
      setClass(u.f.worst, 'fv' + (fl.active ? ' os-sev-' + fl.worst : ''));
      const bad = o.state !== 'RUNNING' || fails > 0 || (fl.active && SEV_RANK[fl.worst] >= 3);
      const warn = !bad && fl.active > 0;
      setText(u.badge, bad ? (o.state !== 'RUNNING' ? o.state : 'FAULT') : warn ? 'ACTIVE FAULT' : 'OK');
      setClass(u.badge, 'badge ' + (bad ? 'red' : warn ? 'amber' : 'green'));
    });
  }

  renderSchedule(C, lc, live) {
    const sched = live && live.sched ? lc.schedules[live.sched.cur] : lc.schedules[0];
    const inSched = (k) => !sched || ((sched.processes >>> 0) & (1 << k)) !== 0;
    setText(this.ui.schedTitle, `Schedule: lane ${LANES[this.lane]}, ${sched ? sched.name : 'default'}` +
      (live && live.sched && live.sched.next !== live.sched.cur ? ` → ${lc.schedules[live.sched.next].name} at the next major frame` : ''));
    const slack = lc.slack.map((s) => `${s.name} (${lc.partitions[s.part].name})`).join(', ');
    setText(this.ui.schedHint, `${lc.processes.length} processes, ${lc.schedules.length} schedule(s): ` +
      `${lc.schedules.map((s) => s.name).join(', ')}.  Slack: ${slack || 'none'}, then CBIT.  ` +
      `Rate xN = N releases per ${ms(C.major_us, 0)} ms major frame.`);
    const rows = [];
    const order = lc.processes.map((p, k) => k).sort((a, b) =>
      lc.processes[a].part - lc.processes[b].part || lc.processes[a].tick - lc.processes[b].tick || a - b);
    for (const k of order) {
      const p = lc.processes[k];
      const s = live && live.procs ? live.procs[k] : null;
      const r = processRate(p, C);
      const rel = releaseTimes(p, C).map((t) => ms(t)).join(', ') +
        (r.period > 1 ? `  (every ${r.period} majors, phase ${p.major_phase})` : '');
      const on = inSched(k) && (!s || s.on);
      const part = lc.partitions[p.part];
      rows.push(h('tr', { class: on ? '' : 'off', title: on ? '' : 'Not released by the active schedule' },
        td(p.name + (p.critical ? ' *' : ''), 'l'),
        h('td', { class: 'l' }, h('span', { class: 'os-sw', style: `background:${PART_COL[p.part % PART_COL.length]}` }), part ? part.name : p.part),
        td(r.label + (r.even ? '' : ' uneven'), r.even ? '' : 'warn'),
        td(r.hz.toFixed(r.hz >= 10 ? 0 : 1)),
        td(r.minors.join(','), 'l'),
        td(String(p.tick)),
        td(rel, 'l'),
        td(String(p.budget_us)),
        td(s ? String(s.last) : '---', s && s.last > p.budget_us ? 'bad' : ''),
        td(s ? String(s.max) : '---', s && s.max > p.budget_us ? 'bad' : s && s.max > 0.8 * p.budget_us ? 'warn' : ''),
        td(s ? String(s.avg) : '---'),
        td(s ? String(s.min) : '---'),
        td(s ? String(s.over) : '---', s && s.over ? 'bad' : ''),
        td(s ? String(s.missed) : '---', s && s.missed ? 'warn' : ''),
        td(s ? `${s.stack} / ${s.stack_max}` : '---', s && p.stack_bytes && s.stack_max > p.stack_bytes ? 'bad' : '')));
    }
    this.ui.schedBody.replaceChildren(...rows);
  }

  renderTimeline(C, lc, live) {
    const ticks = C.ticks_per_minor * C.minors_per_major;
    const W = 24;
    const RH = 14;
    const X0 = 86;
    const Y0 = 30;
    const order = lc.processes.map((p, k) => k).sort((a, b) =>
      lc.processes[a].part - lc.processes[b].part || lc.processes[a].tick - lc.processes[b].tick || a - b);
    const width = X0 + ticks * W + 4;
    const height = Y0 + order.length * RH + 18;
    const win = this.windows(lc, live);
    const sched = live && live.sched ? lc.schedules[live.sched.cur] : null;
    const owner = (t) => win.findIndex((m) => (m >>> 0) & (1 << (t % C.ticks_per_minor)));
    let s = `<svg viewBox="0 0 ${width} ${height}" xmlns="http://www.w3.org/2000/svg" font-family="Consolas, monospace" font-size="9">`;
    for (let t = 0; t < ticks; t++) {
      const o = owner(t);
      const x = X0 + t * W;
      if (o >= 0) s += `<rect x="${x}" y="${Y0 - 8}" width="${W}" height="${order.length * RH + 8}" fill="${PART_COL[o % PART_COL.length]}" fill-opacity="0.10"/>` +
        `<rect x="${x}" y="${Y0 - 8}" width="${W}" height="5" fill="${PART_COL[o % PART_COL.length]}" fill-opacity="0.8"/>`;
      s += `<text x="${x + W / 2}" y="${Y0 - 11}" text-anchor="middle" fill="#6f8494">${t % C.ticks_per_minor}</text>`;
    }
    for (let m = 0; m <= C.minors_per_major; m++) {
      const x = X0 + m * C.ticks_per_minor * W;
      s += `<line x1="${x}" y1="2" x2="${x}" y2="${Y0 + order.length * RH + 2}" stroke="#6f8494" stroke-width="${m % C.minors_per_major ? 1 : 1.5}"/>`;
      if (m < C.minors_per_major) {
        s += `<text x="${x + 3}" y="9" fill="#cad7e0">minor ${m}  ${ms(m * C.ticks_per_minor * C.tick_us)} ms</text>`;
      }
    }
    s += `<text x="${X0 + ticks * W}" y="${height - 4}" text-anchor="end" fill="#6f8494">${ms(C.major_us)} ms</text>`;
    s += `<text x="2" y="${height - 4}" fill="#6f8494">tick in minor ↑ / partition window bar</text>`;
    order.forEach((k, row) => {
      const p = lc.processes[k];
      const st = live && live.procs ? live.procs[k] : null;
      const y = Y0 + row * RH;
      const on = (!sched || ((sched.processes >>> 0) & (1 << k)) !== 0) && (!st || st.on);
      const col = PART_COL[p.part % PART_COL.length];
      s += `<text x="${X0 - 4}" y="${y + 10}" text-anchor="end" fill="${on ? '#f1f5f7' : '#45555f'}">${esc(p.name)}</text>`;
      s += `<line x1="${X0}" y1="${y + RH}" x2="${X0 + ticks * W}" y2="${y + RH}" stroke="#1b2833" stroke-width="0.5"/>`;
      const per = Math.max(1, p.major_period || 1);
      for (const m of bits(p.minor_mask, C.minors_per_major)) {
        const x = X0 + (m * C.ticks_per_minor + p.tick) * W + 2;
        const bw = Math.max(3, Math.min(W - 4, (p.budget_us / C.tick_us) * (W - 4)));
        const fw = st ? Math.min(W - 4, (st.last / C.tick_us) * (W - 4)) : 0;
        const fill = st && st.over ? '#ff4040' : col;
        const tip = `${p.name}: minor ${m}, tick ${p.tick}, at ${ms((m * C.ticks_per_minor + p.tick) * C.tick_us)} ms; budget ${p.budget_us} µs` +
          (st ? `, last ${st.last} µs, max ${st.max} µs` : '') + (per > 1 ? `; every ${per} majors` : '');
        s += `<g opacity="${on ? 1 : 0.25}"><title>${esc(tip)}</title>` +
          `<rect x="${x}" y="${y + 2}" width="${bw}" height="${RH - 4}" fill="none" stroke="${col}" stroke-width="1"${per > 1 ? ' stroke-dasharray="2 1"' : ''}/>` +
          (fw > 0 ? `<rect x="${x}" y="${y + 2}" width="${Math.max(1, fw)}" height="${RH - 4}" fill="${fill}"/>` : '') + '</g>';
      }
    });
    s += '</svg>';
    setText(this.ui.tlTitle, `Major frame: lane ${LANES[this.lane]}${sched ? ', ' + sched.name : ''}`);
    if (this.ui.tl._svg !== s) {
      this.ui.tl._svg = s;
      this.ui.tl.innerHTML = s;
    }
  }

  renderPartitions(lc, live) {
    const win = this.windows(lc, live);
    this.ui.partBody.replaceChildren(...lc.partitions.map((p, k) => {
      const s = live && live.parts ? live.parts[k] : null;
      return h('tr', null,
        h('td', { class: 'l' }, h('span', { class: 'os-sw', style: `background:${PART_COL[k % PART_COL.length]}` }), p.name),
        td(p.dal, 'l'),
        td(ranges(bits(win[k], 16)), 'l'),
        td(s ? s.mode : '---', 'l ' + (s && s.mode !== 'NORMAL' ? 'warn' : '')),
        td(s ? (s.cpu / 10).toFixed(1) : '---'),
        td(s ? (s.cpu_max / 10).toFixed(1) : '---'),
        td(s ? String(s.restarts) : '---', s && s.restarts ? 'warn' : ''));
    }));
  }

  renderCbit(C, lc, live) {
    const names = C.cbit || [];
    const now = live ? live.time_us : 0;
    this.ui.cbitBody.replaceChildren(...names.map((name, k) => {
      const r = live && live.cbit ? live.cbit[k] : null;
      if (!r) return h('tr', null, td(name, 'l'), td('---'));
      const selected = (lc.cbit_mask & (1 << k)) !== 0;
      const ago = r.runs ? `${((now - r.last_us) / 1000).toFixed(1)} ms` : '---';
      const cov = BYTES_TESTS.has(name) ? `${(r.coverage / 1024).toFixed(1)} KiB` : `${r.coverage}`;
      const det = r.fails ? (BYTES_TESTS.has(name) ? hex(r.detail, 8) : String(r.detail)) : '---';
      const vcls = r.v === 'FAIL' ? 'l bad' : r.v === 'PASS' ? 'l good' : 'l dim';
      return h('tr', { class: selected ? '' : 'off' },
        td(name, 'l'), td(ms(r.period * C.tick_us, r.period * C.tick_us >= 10000 ? 0 : 3)), td(r.v, vcls), td(ago),
        td(String(r.runs)), td(String(r.fails), r.fails ? 'bad' : ''), td(String(r.cycles)),
        td(r.cycles ? ms(r.cycle_us, 1) : '---'), td(cov), td(det, r.fails ? 'bad' : ''));
    }));
  }

  renderFaults(lc, live) {
    const fl = live && live.flog;
    if (!fl) {
      setText(this.ui.flogSum, '---');
      this.ui.flogBody.replaceChildren();
      this.ui.nvmBody.replaceChildren();
      this.ui.activeBody.replaceChildren();
      return;
    }
    setText(this.ui.flogSum, `${fl.records} logged, ${fl.held} held, ${fl.overflows} overwritten, ${fl.repeats} repeats while active  ·  ` +
      (fl.nvm_depth ? `NVM ${fl.nvm_held}/${fl.nvm_depth} (${fl.nvm_records} written, ${fl.nvm_pending} pending, ${fl.nvm_errors} errors, ${fl.nvm_lost} lost)` : 'no NVM'));
    const row = (r) => h('tr', null,
      td((r.t_us / 1e6).toFixed(3), 'l'), td(r.sev, 'l os-sev-' + r.sev), td(hex(r.code), 'l'), faultCell(r),
      td(this.source(r.src, lc), 'l'), td(r.file, 'l'), td(String(r.line)), funcCell(r), detailCell(r));
    const rows = fl.latest.map(row);
    if (!rows.length) rows.push(h('tr', null, h('td', { class: 'l dim', colspan: 9 }, 'No faults logged since the lane started.')));
    this.ui.flogBody.replaceChildren(...rows);
    const nv = (fl.nvm_latest || []).map(row);
    if (!nv.length) nv.push(h('tr', null, h('td', { class: 'l dim', colspan: 9 }, fl.nvm_depth ? 'Empty.' : 'No NVM given to the fault log.')));
    this.ui.nvmBody.replaceChildren(...nv);
    const act = fl.active_list || [];
    setText(this.ui.activeHint, act.length ? `${act.length} active, worst ${fl.worst}. Cleared by the HEALTH partition (fault authority) or maintenance.` : 'No active faults.');
    this.ui.activeBody.replaceChildren(...act.map((a) => h('tr', null,
      td(hex(a.code), 'l'), faultCell(a), td(this.source(a.src, lc), 'l'), td(a.sev, 'l os-sev-' + a.sev),
      td(String(a.n)), td((a.first_us / 1e6).toFixed(2)), td((a.last_us / 1e6).toFixed(2)))));
  }
}
