// Engine and rotor display (canvas) and the crew alerting (CAS) list.

import { CanvasBox, clamp, isNum, D2R, fmt, MONO, COL, h, setText, storageGet, storageSet } from './util.js';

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
    const st = S.status;
    const se = st && Array.isArray(st.engines) ? st.engines.find((q) => Number(q.id) === e) : null;
    const state = S.label(`fcs.eng${e}_state`) || (se && se.state) || '---';
    const sw = (se && se.switch) || '---';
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
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.font = `bold 13px ${MONO}`;
    ctx.fillStyle = COL.white;
    ctx.fillText(`ENG ${e}`, x + 7, 20);
    ctx.textAlign = 'right';
    ctx.fillStyle = STATE_COL[state] || COL.white;
    ctx.fillText(state, x + w - 12, 20);
    ctx.font = `10px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.textAlign = 'left';
    ctx.fillText(`SW ${sw}`, x + 7, 34);
    ctx.textAlign = 'right';
    ctx.fillStyle = run >= 0.5 ? COL.green : COL.dim;
    ctx.fillText(isNum(run) ? (run >= 0.5 ? 'RUNNING' : 'STOPPED') : '', x + w - 12, 34);

    const top = 58;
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
export class CasList {
  constructor(root, store, net) {
    this.net = net;
    this.store = store;
    this.sig = '';
    this.cnt = h('span', { class: 'cas-cnt' });
    this.audioBtn = h('button', { class: 'aural-btn', title: 'Aural alerts on/off', onclick: () => this.aural.toggle() });
    this.mw = h('button', { class: 'lamp w', title: 'MASTER WARNING: press to acknowledge the warnings (M)', onclick: () => this.ack('mw_ack') }, 'MASTER WARNING');
    this.mc = h('button', { class: 'lamp c', title: 'MASTER CAUTION: press to acknowledge the cautions (M)', onclick: () => this.ack('mc_ack') }, 'MASTER CAUTION');
    this.list = h('div', { class: 'cas-list' }, h('div', { class: 'cas-empty' }, 'NO STATUS'));
    root.append(
      h('div', { class: 'cas-head' }, h('span', { class: 'cas-title' }, 'CAS'), this.cnt, this.audioBtn),
      h('div', { class: 'lamps' }, this.mw, this.mc),
      this.list);
    this.aural = new Aural((on) => setText(this.audioBtn, on ? 'AURAL ON' : 'AURAL OFF'));
    store.on('status', (s) => {
      this.update(Array.isArray(s.cas) ? s.cas : []);
      const a = s.annunc || {};
      this.mw.classList.toggle('on', !!a.master_warning);
      this.mc.classList.toggle('on', !!a.master_caution);
      this.aural.set(typeof a.aural === 'string' ? a.aural : null, !!a.master_caution);
    });
  }

  ack(which) {
    this.net.send(`btn ${which}`);
  }

  update(cas) {
    const list = cas.map((c) => ({ level: String(c.level || 'ADVISORY').toUpperCase(), text: String(c.text || ''), fresh: c.new === true }));
    // FUEL LOW shows the endurance the flight computer computes (status.fuel), in whole minutes
    const fuel = (this.store && this.store.status && this.store.status.fuel) || {};
    for (const c of list) {
      if (c.text === 'FUEL LOW' && isNum(fuel.endurance_min)) c.text = `FUEL LOW ${Math.floor(fuel.endurance_min)} MIN`;
    }
    const sig = JSON.stringify(list);
    if (sig === this.sig) return;
    this.sig = sig;
    const n = { WARNING: 0, CAUTION: 0, ADVISORY: 0 };
    this.list.textContent = '';
    for (const c of list) {
      if (n[c.level] !== undefined) n[c.level]++;
      this.list.append(h('div', { class: `cas-item lvl-${c.level}${c.fresh ? ' flash' : ''}` }, c.text));
    }
    if (!list.length) this.list.append(h('div', { class: 'cas-empty' }, 'NO ALERTS'));
    setText(this.cnt, `W${n.WARNING} C${n.CAUTION} A${n.ADVISORY}`);
  }
}

/** Aural alert generator: a repeated warning tone with the message spoken, a chime for a new caution. */
class Aural {
  constructor(onState) {
    this.onState = onState;
    this.enabled = storageGet('azos.gs.aural', true) !== false;
    this.ctx = null;
    this.warning = null;
    this.timer = null;
    this.cautionWas = false;
    const unlock = () => {
      if (!this.ctx && (window.AudioContext || window.webkitAudioContext)) {
        try {
          this.ctx = new (window.AudioContext || window.webkitAudioContext)();
        } catch {
          this.ctx = null;
        }
      }
    };
    window.addEventListener('pointerdown', unlock, { capture: true });
    window.addEventListener('keydown', unlock, { capture: true });
    this.onState(this.enabled);
  }

  toggle() {
    this.enabled = !this.enabled;
    storageSet('azos.gs.aural', this.enabled);
    if (!this.enabled && window.speechSynthesis) window.speechSynthesis.cancel();
    this.onState(this.enabled);
  }

  set(warning, caution) {
    if (caution && !this.cautionWas) this.chime();
    this.cautionWas = caution;
    if (warning === this.warning) return;
    this.warning = warning;
    clearInterval(this.timer);
    this.timer = null;
    if (warning) {
      this.sound();
      this.timer = setInterval(() => this.sound(), 3000);
    } else if (window.speechSynthesis) {
      window.speechSynthesis.cancel();
    }
  }

  tone(freqs, dur) {
    if (!this.enabled || !this.ctx) return;
    const t0 = this.ctx.currentTime;
    freqs.forEach((f, i) => {
      const o = this.ctx.createOscillator();
      const g = this.ctx.createGain();
      o.type = 'square';
      o.frequency.value = f;
      g.gain.setValueAtTime(0.0001, t0 + i * dur);
      g.gain.exponentialRampToValueAtTime(0.08, t0 + i * dur + 0.01);
      g.gain.exponentialRampToValueAtTime(0.0001, t0 + (i + 1) * dur - 0.01);
      o.connect(g).connect(this.ctx.destination);
      o.start(t0 + i * dur);
      o.stop(t0 + (i + 1) * dur);
    });
  }

  chime() {
    this.tone([660, 880], 0.18);
  }

  sound() {
    if (!this.enabled || !this.warning) return;
    this.tone([1000, 800, 1000, 800], 0.12);
    if (window.speechSynthesis && window.SpeechSynthesisUtterance) {
      const words = this.warning.replace(/\bENG\b/g, 'engine').replace(/\bFCS\b/g, 'F C S').replace(/\bOEI\b/g, 'one engine inoperative').toLowerCase();
      const u = new SpeechSynthesisUtterance(words);
      u.rate = 1.05;
      setTimeout(() => {
        if (this.enabled && this.warning) window.speechSynthesis.speak(u);
      }, 520);
    }
  }
}
