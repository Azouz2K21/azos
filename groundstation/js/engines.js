// Engine and rotor display (canvas) and the crew alerting (CAS) list.

import { CanvasBox, clamp, isNum, D2R, fmt, MONO, COL, h, setText, displayOff } from './util.js';
import { AuralPlayer } from './aural.js';
import { adviceCard, updateValues, pickAdvice, adviceFor, currentAdvice, ackHint, alertKey } from './advice.js';

// Display limits (ground-station presentation only; not defined by the ICD).
const NR_GREEN = [97, 103];
const NR_AMBER = [103, 107];
const NR_RED = 107;
const BARS = [
  { key: 'n1', label: 'N1', unit: '%', max: 110, amber: 102, red: 105, dp: 1 },
  { key: 'tot', label: 'TOT', unit: '°C', max: 1000, amber: 850, red: 900, dp: 0 },
  { key: 'tq', label: 'TQ', unit: '%', max: 125, amber: 100, red: 110, dp: 0 },
];
const STATE_COL = {
  FLY: COL.green, IDLE: COL.white, CRANK: COL.cyan, LIGHTOFF: COL.cyan, ACCEL: COL.cyan,
  OEI: COL.amber, RELIGHT: COL.amber, SHUTDOWN: COL.amber, MOTOR: COL.amber,
  OFF: COL.dim, FAILED: COL.red, ABORT: COL.red,
};
// The engine control state (FADEC, fcs_eng_state_t) in the words a pilot uses. The start phases
// are one word; OEI is FLY at the one-engine limits.
const STATE_WORD = {
  OFF: 'OFF', CRANK: 'STARTING', LIGHTOFF: 'STARTING', ACCEL: 'STARTING', IDLE: 'IDLE', FLY: 'FLY', OEI: 'FLY (OEI)',
  RELIGHT: 'RELIGHT', SHUTDOWN: 'STOPPING', MOTOR: 'ABORTED', ABORT: 'ABORTED', FAILED: 'FAILED',
};

/** An engine's state in words: OFF, STARTING, IDLE, FLY (and FLY (OEI), RELIGHT, STOPPING, ABORTED, FAILED). */
export function engineWord(state) {
  return STATE_WORD[state] || String(state || '---');
}

/** { sw, state, word, col } of engine n (1 or 2): its switch, FADEC state, the state in words and its colour. */
export function engineSummary(store, n) {
  const st = store.status;
  const se = st && Array.isArray(st.engines) ? st.engines.find((q) => Number(q.id) === n) : null;
  const state = store.label(`fcs.eng${n}_state`) || (se && se.state) || '---';
  return { sw: (se && se.switch) || '---', state, word: engineWord(state), col: STATE_COL[state] || COL.white };
}

export class EngineDisplay {
  constructor(canvas, store) {
    this.box = new CanvasBox(canvas);
    this.s = store;
    this.dirty = true;
    this.last = 0;
    const mark = () => {
      this.dirty = true;
    };
    store.on('frame', mark);
    store.on('status', mark);
  }

  draw(now) {
    const b = this.box;
    if (!b.begin()) return;
    if (!this.dirty && !b.changed && now - this.last < 500) return;
    this.dirty = false;
    b.changed = false;
    this.last = now;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    const S = this.s;
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    if (displayOff(ctx, W, H, S, 'eng', 'ENGINE DISPLAY')) return; // DC BUS 1 is off

    let nr = S.get('fcs.nr');
    if (!isNum(nr)) nr = S.get('sim.nr');
    const n2 = [1, 2].map((e) => {
      const v = S.get(`fcs.eng${e}_n2`);
      return isNum(v) ? v : S.get(`sim.eng${e}_n2`);
    });
    const R = Math.max(30, Math.min(H * 0.36, W * 0.17));
    const dcx = 12 + R + 8;
    const dcy = 20 + R + 4;
    this._nr(ctx, dcx, dcy, R, nr, n2);
    // rotor/power summary under the dial
    ctx.font = `11px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    ctx.fillStyle = COL.dim;
    const pw = S.get('sim.power_kw');
    const th = S.get('sim.thrust_kn');
    const ty = Math.min(H - 20, dcy + R + 24);
    ctx.fillText(`PWR ${isNum(pw) ? fmt(pw, 0) : '---'} kW`, dcx, ty);
    ctx.fillText(`THR ${isNum(th) ? fmt(th, 1) : '---'} kN`, dcx, ty + 14);
    ctx.fillStyle = COL.cyan;
    ctx.fillText(`N2 ${n2.map((v) => (isNum(v) ? fmt(v, 0) : '--')).join(' / ')} %`, dcx, ty - 14);

    const x0 = dcx + R + 22;
    const colW = (W - x0 - 6) / 2;
    for (const e of [1, 2]) this._engine(ctx, x0 + (e - 1) * colW, colW, H, e);

    if (S.stale) {
      ctx.fillStyle = 'rgba(0,0,0,0.55)';
      ctx.fillRect(0, 0, W, H);
      ctx.fillStyle = COL.red;
      ctx.font = `bold 20px ${MONO}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('NO DATA', W / 2, H / 2);
    }
  }

  _nr(ctx, cx, cy, R, nr, n2 = []) {
    const ang = (v) => (135 + (clamp(v, 0, 120) / 120) * 270) * D2R;
    ctx.save();
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#7d8c97';
    ctx.beginPath();
    ctx.arc(cx, cy, R, ang(0), ang(120));
    ctx.stroke();
    const arc = (a, b, col, w) => {
      ctx.strokeStyle = col;
      ctx.lineWidth = w;
      ctx.beginPath();
      ctx.arc(cx, cy, R - w / 2 - 1, ang(a), ang(b));
      ctx.stroke();
    };
    arc(NR_GREEN[0], NR_GREEN[1], COL.green, 8);
    arc(NR_AMBER[0], NR_AMBER[1], COL.amber, 8);
    ctx.strokeStyle = COL.red; // overspeed radial
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(cx + Math.cos(ang(NR_RED)) * (R - 12), cy + Math.sin(ang(NR_RED)) * (R - 12));
    ctx.lineTo(cx + Math.cos(ang(NR_RED)) * (R + 5), cy + Math.sin(ang(NR_RED)) * (R + 5));
    ctx.stroke();
    // ticks
    ctx.strokeStyle = '#c9d3da';
    ctx.fillStyle = '#c9d3da';
    ctx.lineWidth = 1.5;
    ctx.font = `10px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.beginPath();
    for (let v = 0; v <= 120; v += 10) {
      const a = ang(v);
      const big = v % 20 === 0;
      ctx.moveTo(cx + Math.cos(a) * R, cy + Math.sin(a) * R);
      ctx.lineTo(cx + Math.cos(a) * (R - (big ? 9 : 5)), cy + Math.sin(a) * (R - (big ? 9 : 5)));
      if (big && R > 45) ctx.fillText(String(v), cx + Math.cos(a) * (R - 20), cy + Math.sin(a) * (R - 20));
    }
    ctx.stroke();
    // power-turbine needles (N2), numbered: they lie under the rotor needle while the freewheels
    // drive, and split from it at flight idle in a descent or when a freewheel slips
    n2.forEach((v, k) => {
      if (!isNum(v)) return;
      const a = ang(v);
      const tip = R - 10;
      ctx.strokeStyle = COL.cyan;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(a) * R * 0.25, cy + Math.sin(a) * R * 0.25);
      ctx.lineTo(cx + Math.cos(a) * tip, cy + Math.sin(a) * tip);
      ctx.stroke();
      ctx.fillStyle = COL.cyan;
      ctx.font = `bold 9px ${MONO}`;
      ctx.fillText(String(k + 1), cx + Math.cos(a) * (R * 0.25 - 7), cy + Math.sin(a) * (R * 0.25 - 7));
    });
    // needle
    if (isNum(nr)) {
      const a = ang(nr);
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(a) * (R - 6), cy + Math.sin(a) * (R - 6));
      ctx.stroke();
    }
    ctx.fillStyle = '#9aa7b1';
    ctx.beginPath();
    ctx.arc(cx, cy, 4, 0, Math.PI * 2);
    ctx.fill();
    // digital readout
    const inGreen = isNum(nr) && nr >= NR_GREEN[0] && nr <= NR_GREEN[1];
    const col = !isNum(nr) ? COL.red : nr > NR_RED || (nr < 90 && nr > 5) ? COL.red : inGreen ? COL.green : nr < 5 ? COL.white : COL.amber;
    ctx.fillStyle = '#000';
    ctx.fillRect(cx - 34, cy + R * 0.32, 68, 22);
    ctx.strokeStyle = col;
    ctx.lineWidth = 1;
    ctx.strokeRect(cx - 33.5, cy + R * 0.32 + 0.5, 67, 21);
    ctx.fillStyle = col;
    ctx.font = `bold 15px ${MONO}`;
    ctx.fillText(isNum(nr) ? fmt(nr, 1) : '---', cx, cy + R * 0.32 + 12);
    ctx.fillStyle = COL.white;
    ctx.font = `bold 11px ${MONO}`;
    ctx.fillText('NR %', cx, cy - R * 0.38);
    ctx.restore();
  }

  _engine(ctx, x, w, H, e) {
    const S = this.s;
    const { sw, state, word, col: stateCol } = engineSummary(S, e);
    const k = clamp(H / 300, 1, 1.5); // header scale: larger type on a large display
    const vals = {
      n1: S.get(`sim.eng${e}_n1`),
      tot: S.get(`sim.eng${e}_tot`),
      tq: S.get(`sim.eng${e}_tq`),
    };
    const run = S.get(`sim.eng${e}_running`);

    ctx.save();
    ctx.strokeStyle = '#18242d';
    ctx.lineWidth = 1;
    ctx.strokeRect(x + 0.5, 4.5, w - 6, H - 9);
    // header: the engine, its switch, and its state in words (OFF, STARTING, IDLE, FLY), large
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.font = `bold ${Math.round(13 * k)}px ${MONO}`;
    ctx.fillStyle = COL.white;
    ctx.fillText(`ENG ${e}`, x + 7, 6 + 14 * k);
    ctx.textAlign = 'right';
    ctx.font = `${Math.round(10 * k)}px ${MONO}`;
    ctx.fillStyle = run >= 0.5 ? COL.green : COL.dim;
    ctx.fillText(isNum(run) ? (run >= 0.5 ? 'RUNNING' : 'STOPPED') : '', x + w - 12, 6 + 14 * k);
    ctx.textAlign = 'left';
    ctx.font = `${Math.round(11 * k)}px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.fillText('SWITCH', x + 7, 8 + 28 * k);
    ctx.fillStyle = sw === 'OFF' || sw === '---' ? COL.dim : COL.white;
    ctx.font = `bold ${Math.round(11 * k)}px ${MONO}`;
    ctx.fillText(sw, x + 7 + 46 * k, 8 + 28 * k);
    const by = 12 + 32 * k;
    const bhgt = Math.round(19 * k);
    ctx.strokeStyle = stateCol;
    ctx.lineWidth = 1.5;
    ctx.strokeRect(x + 6.5, by + 0.5, w - 19, bhgt);
    ctx.fillStyle = stateCol;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    let fpx = Math.round(14 * k);
    ctx.font = `bold ${fpx}px ${MONO}`;
    while (fpx > 9 && ctx.measureText(word).width > w - 25) {
      fpx -= 1;
      ctx.font = `bold ${fpx}px ${MONO}`;
    }
    ctx.fillText(word, x + 6 + (w - 19) / 2, by + bhgt / 2 + 1);
    if (word !== state && state !== '---') {
      // the FADEC's own state under the word while they differ (CRANK, LIGHTOFF, ACCEL, OEI, MOTOR ...)
      ctx.font = `${Math.round(9 * k)}px ${MONO}`;
      ctx.fillStyle = COL.dim;
      ctx.textBaseline = 'alphabetic';
      ctx.fillText(state, x + 6 + (w - 19) / 2, by + bhgt + 10 * k);
    }
    ctx.textBaseline = 'alphabetic';

    const top = Math.round(by + bhgt + 26 * k);
    const bot = H - 24;
    const bh = Math.max(20, bot - top);
    const slot = (w - 10) / 3;
    BARS.forEach((d, i) => {
      const v = vals[d.key];
      const bx = x + 4 + slot * i + slot / 2 - 9;
      const yOf = (q) => bot - (clamp(q, 0, d.max) / d.max) * bh;
      ctx.fillStyle = '#0b1218';
      ctx.fillRect(bx, top, 18, bh);
      // amber band and red line on the scale
      ctx.fillStyle = 'rgba(255,181,38,0.35)';
      ctx.fillRect(bx + 18, yOf(d.red), 3, yOf(d.amber) - yOf(d.red));
      ctx.fillStyle = 'rgba(62,228,94,0.35)';
      ctx.fillRect(bx + 18, yOf(d.amber), 3, bot - yOf(d.amber));
      const col = !isNum(v) ? COL.dim : v >= d.red ? COL.red : v >= d.amber ? COL.amber : COL.green;
      if (isNum(v)) {
        ctx.fillStyle = col;
        ctx.fillRect(bx + 2, yOf(v), 14, bot - yOf(v));
      }
      ctx.strokeStyle = COL.red;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(bx - 3, yOf(d.red));
      ctx.lineTo(bx + 22, yOf(d.red));
      ctx.stroke();
      ctx.strokeStyle = '#33444f';
      ctx.lineWidth = 1;
      ctx.strokeRect(bx + 0.5, top + 0.5, 17, bh - 1);
      ctx.textAlign = 'center';
      ctx.font = `bold 12px ${MONO}`;
      ctx.fillStyle = isNum(v) ? col : COL.dim;
      ctx.fillText(isNum(v) ? fmt(v, d.dp) : '---', bx + 9, top - 6);
      ctx.font = `10px ${MONO}`;
      ctx.fillStyle = COL.dim;
      ctx.fillText(d.label, bx + 9, bot + 13);
    });
    ctx.restore();
  }
}

/**
 * Crew alerting list and glareshield lamps. The flight software (P2) decides which alerts are
 * unacknowledged, lights MASTER WARNING / MASTER CAUTION and chooses the aural alert; this panel
 * only shows them. Pressing a lamp (or M) sends the cockpit acknowledge button to the lanes.
 */
/**
 * The crew alerting messages of a status message, as the CAS list and the CAS display show them:
 * [{ level: 'WARNING' | 'CAUTION' | 'ADVISORY', text, fresh }]. FUEL LOW shows the endurance the
 * flight computer computes (status.fuel), in whole minutes.
 */
export function casItems(status) {
  const cas = status && Array.isArray(status.cas) ? status.cas : [];
  const list = cas.map((c) => ({ level: String(c.level || 'ADVISORY').toUpperCase(), text: String(c.text || ''), fresh: c.new === true }));
  const fuel = (status && status.fuel) || {};
  for (const c of list) {
    if (c.text === 'FUEL LOW' && isNum(fuel.endurance_min)) c.text = `FUEL LOW ${Math.floor(fuel.endurance_min)} MIN`;
  }
  return list;
}

export class CasList {
  /** opts.aural false: no aural alerts from this page (the telemetry window: the cockpit or the
      ground station sounds them); opts.readOnly: the lamps do not acknowledge; opts.advice
      'panel': the advice of the selected or newest alert inside the panel (a wide one), 'flyout'
      (default): in a card beside the panel, shown while an alert is selected or unacknowledged. */
  constructor(root, store, net, opts = {}) {
    this.net = net;
    this.store = store;
    this.sig = '';
    this.selected = ''; // the alert clicked in the list, '' none
    this.advSig = '';
    this.closedKey = ''; // the alert to read now whose card was closed by a click
    this.curKey = '';
    this.adv = h('div', { class: `cas-advice ${opts.advice === 'panel' ? 'in-panel' : 'flyout'}`, hidden: true });
    this.advMode = opts.advice === 'panel' ? 'panel' : 'flyout';
    this.adviceBtn = h('button', { class: 'aural-btn', title: 'Advice card of a new alert on/off in every window (ui advice on|off). Click an alert to read its advice at any time.',
      onclick: () => this.net.send(`ui advice ${this.adviceOn ? 'off' : 'on'}`) }, 'ADVICE ON');
    this.adviceOn = true;
    this.cnt = h('span', { class: 'cas-cnt' });
    this.audioBtn = h('button', { class: 'aural-btn', title: 'Aural alerts on/off', onclick: () => this.aural.toggle() });
    this.mw = h('button', { class: 'lamp w', title: 'MASTER WARNING: press to acknowledge the warnings (M)', onclick: () => this.ack('mw_ack') }, 'MASTER WARNING');
    this.mc = h('button', { class: 'lamp c', title: 'MASTER CAUTION: press to acknowledge the cautions (M)', onclick: () => this.ack('mc_ack') }, 'MASTER CAUTION');
    this.list = h('div', { class: 'cas-list' }, h('div', { class: 'cas-empty' }, 'NO STATUS'));
    this.list.addEventListener('click', (e) => {
      const item = e.target.closest('.cas-item');
      if (!item) return;
      this.selected = this.selected === item.dataset.key ? '' : item.dataset.key; // a second click closes it
      this.sig = '';
      if (this.store.status) this.onStatus(this.store.status);
    });
    this.adv.addEventListener('click', () => {
      // a click closes the card: a selected alert is deselected; the alert to read now stays closed
      // until another one is to be read
      if (this.selected) this.selected = '';
      else this.closedKey = this.curKey;
      this.sig = '';
      if (this.store.status) this.onStatus(this.store.status);
    });
    root.classList.add('cas-root');
    root.append(
      h('div', { class: 'cas-head' }, h('span', { class: 'cas-title' }, 'CAS'), this.cnt, this.adviceBtn, this.audioBtn),
      h('div', { class: 'lamps' }, this.mw, this.mc),
      this.list,
      this.adv);
    setInterval(() => {
      if (this.card && this.advData) updateValues(this.card, this.advData, this.store);
    }, 250);
    // the aural alerts, when the simulator gives them to the ground station (aural.js); none from
    // a page that only shows (the telemetry window)
    this.aural = opts.aural === false
      ? { toggle() {} }
      : new AuralPlayer(store, (on) => setText(this.audioBtn, on ? 'AURAL ON' : 'AURAL OFF'));
    if (opts.aural === false) this.audioBtn.hidden = true;
    this.readOnly = opts.readOnly === true; // shows the lamps; pressing them acknowledges nothing
    store.on('status', (s) => this.onStatus(s));
  }

  onStatus(s) {
    this.update(casItems(s));
    const a = s.annunc || {};
    this.mw.classList.toggle('on', !!a.master_warning);
    this.mc.classList.toggle('on', !!a.master_caution);
    this.updateAdvice(s);
  }

  /** Why and what to do, for the selected alert, else the one to read now (advice.js). */
  updateAdvice(s) {
    const ui = s.app && s.app.ui;
    this.adviceOn = !(ui && ui.advice === false);
    // the switch of the card that opens by itself: not on a simulator without the setting, nor
    // where the advice is always in the panel
    this.adviceBtn.hidden = !ui || this.advMode === 'panel';
    setText(this.adviceBtn, this.adviceOn ? 'ADVICE ON' : 'ADVICE OFF');
    if (this.selected && !(Array.isArray(s.cas) ? s.cas : []).some((c) => c.text === this.selected)) this.selected = '';
    // in the panel: the selected alert, else the one to read now, else the first warning or caution;
    // beside the panel: the selected alert, else (with the advice setting on) the one to read now,
    // unless its card was closed by a click
    const cur = currentAdvice(s);
    if (this.closedKey && (!cur || cur.text !== this.closedKey)) this.closedKey = '';
    let adv = null;
    if (this.selected) adv = adviceFor(s, this.selected);
    else if (this.advMode === 'panel') adv = pickAdvice(s, '');
    else if (cur && this.adviceOn && cur.text !== this.closedKey) adv = cur;
    this.curKey = cur ? cur.text : '';
    const sig = adv ? JSON.stringify([adv.text, adv.level, adv.why, adv.do, adv.unack, ackHint(s), this.selected]) : '';
    if (sig === this.advSig) return;
    this.advSig = sig;
    this.advData = adv;
    this.adv.hidden = !adv;
    if (!adv) {
      this.card = null;
      this.adv.replaceChildren();
      return;
    }
    const note = this.selected ? 'selected' : adv.unack ? 'new' : '';
    this.card = adviceCard(adv, { ack: adv.unack && !this.readOnly ? ackHint(s) : '', source: true, note });
    this.adv.replaceChildren(this.card);
    updateValues(this.card, adv, this.store);
  }

  ack(which) {
    if (this.readOnly) return;
    this.net.send(`btn ${which}`);
  }

  update(list) {
    const sig = JSON.stringify(list) + this.selected;
    if (sig === this.sig) return;
    this.sig = sig;
    const n = { WARNING: 0, CAUTION: 0, ADVISORY: 0 };
    this.list.textContent = '';
    for (const c of list) {
      if (n[c.level] !== undefined) n[c.level]++;
      const key = alertKey(c.text);
      const item = h('div', { class: `cas-item lvl-${c.level}${c.fresh ? ' flash' : ''}${key === this.selected ? ' sel' : ''}`,
        title: 'Click: why this alert is on and what to do' }, c.text);
      item.dataset.key = key;
      this.list.append(item);
    }
    if (!list.length) this.list.append(h('div', { class: 'cas-empty' }, 'NO ALERTS'));
    setText(this.cnt, `W${n.WARNING} C${n.CAUTION} A${n.ADVISORY}`);
  }
}
