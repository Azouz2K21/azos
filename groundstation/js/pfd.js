// Primary flight display (canvas) and the flight-mode annunciator row (HTML).
// Attitude spans the whole display behind translucent tapes: speed (kt, m/s label) on the left,
// altitude (m) with radar height and VSI (m/s) on the right, heading tape along the bottom.

import { CanvasBox, clamp, isNum, D2R, KT_PER_MPS, wrap360, wrap180, fmt, MONO, COL, h, setText, setClass, displayOff } from './util.js';
import { DISPLAYS } from './visual_config.js';

const SKY_TOP = '#0b3f8c';
const SKY_HOR = '#3c7fcf';
const GND_HOR = '#8a5a2b';
const GND_BOT = '#3f260f';
const TAPE_BG = 'rgba(6,10,16,0.62)';
const YELLOW = '#ffd21f';

function hdgLabel(d) {
  const a = Math.round(wrap360(d)) % 360;
  if (a === 0) return 'N';
  if (a === 90) return 'E';
  if (a === 180) return 'S';
  if (a === 270) return 'W';
  return String(a).padStart(3, '0');
}

export class PFD {
  constructor(canvas, store) {
    this.box = new CanvasBox(canvas);
    this.s = store;
    this.dirty = true;
    this.lastDraw = 0;
    this.showModes = false; // draw the flight-mode annunciator on the display (cockpit displays)
    const mark = () => {
      this.dirty = true;
    };
    store.on('frame', mark);
    store.on('status', mark);
    store.on('schema', mark);
  }

  draw(now) {
    const b = this.box;
    if (!b.begin()) return;
    if (!this.dirty && !b.changed && now - this.lastDraw < 500) return;
    this.dirty = false;
    b.changed = false;
    this.lastDraw = now;

    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    const S = this.s;
    const g = (n) => S.get(n);
    if (displayOff(ctx, W, H, S, 'pfd', 'PFD')) return; // the essential bus is off
    const phi = g('fcs.phi');
    const th = g('fcs.theta');
    const psi = g('fcs.psi');
    const ias = g('fcs.ias');
    const alt = g('fcs.alt');
    const agl = g('fcs.agl'); // height above ground (radar, flight plan or held); null when unknown
    const ra = g('fcs.ra'); // radar height; null above the radar's range
    const hdot = g('fcs.hdot');
    const st = S.status;
    const sel = (st && st.sel) || {};
    const k = clamp(Math.min(W / 820, H / 380), 0.62, 1.25); // symbol scale

    const hdgH = Math.round(clamp(H * 0.12, 30, 44));
    const attH = H - hdgH;
    const cx = W / 2;
    const cy = attH / 2 + 6;
    const ppd = attH / 34; // px per degree of pitch
    const attOk = isNum(phi) && isNum(th);
    const P = attOk ? phi : 0;
    const T = attOk ? th : 0;

    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    this._attitude(ctx, W, attH, cx, cy, P, T, ppd, k);

    // flight director (magenta) from FCS commanded attitude
    const cphi = g('fcs.cmd_phi');
    const cth = g('fcs.cmd_theta');
    if (attOk && isNum(cphi) && isNum(cth)) {
      const dx = clamp((cphi - P) * 3 * k, -90 * k, 90 * k);
      const dy = clamp(-(cth - T) * ppd, -attH * 0.3, attH * 0.3);
      ctx.strokeStyle = COL.magenta;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(cx + dx, cy - 62 * k);
      ctx.lineTo(cx + dx, cy + 62 * k);
      ctx.moveTo(cx - 62 * k, cy + dy);
      ctx.lineTo(cx + 62 * k, cy + dy);
      ctx.stroke();
    }
    this._aircraftSymbol(ctx, cx, cy, k);
    this._bankScale(ctx, cx, cy, Math.min(attH * 0.4, W * 0.3), P, k);
    this._slip(ctx, cx, attH - 46 * k, k, g('fcs.ay'), g('fcs.beta'));
    if (!attOk) this._flag(ctx, cx, cy - 40, 'ATT');

    // tapes
    const tapeY = 26;
    const tapeH = attH - tapeY - 30;
    const spdW = Math.round(clamp(W * 0.1, 62, 88));
    const altW = Math.round(clamp(W * 0.11, 70, 96));
    const vsiW = Math.round(clamp(W * 0.055, 34, 48));
    const sx = 10;
    const ax = W - 10 - vsiW - 6 - altW;
    const vx = W - 10 - vsiW;
    const iasKt = isNum(ias) ? ias * KT_PER_MPS : NaN;
    this._tape(ctx, {
      x: sx, y: tapeY, w: spdW, h: tapeH, value: iasKt, ppu: tapeH / 80, minor: 5, major: 10, min: 0,
      side: 'L', bug: isNum(sel.spd) ? sel.spd * KT_PER_MPS : NaN, fmt: (v) => String(Math.round(v)), dp: 0,
    });
    this._label(ctx, sx, tapeY - 6, spdW, 'IAS KT', isNum(sel.spd) ? fmt(sel.spd * KT_PER_MPS, 0) : '');
    ctx.font = `12px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.fillStyle = COL.white;
    ctx.fillText(isNum(ias) ? `${fmt(ias, 1)} m/s` : '--- m/s', sx + spdW / 2, tapeY + tapeH + 16);

    this._tape(ctx, {
      x: ax, y: tapeY, w: altW, h: tapeH, value: alt, ppu: tapeH / 120, minor: 5, major: 20,
      side: 'R', bug: sel.alt, ground: isNum(alt) && isNum(agl) ? alt - agl : NaN,
      fmt: (v) => String(Math.round(v)), dp: 1,
    });
    this._label(ctx, ax, tapeY - 6, altW, 'ALT M', isNum(sel.alt) ? fmt(sel.alt, 0) : '');
    // radar height box: dashes above the radar's range
    const raTxt = isNum(ra) ? `RA ${fmt(ra, ra < 100 ? 1 : 0)}` : 'RA ---';
    ctx.font = `bold 13px ${MONO}`;
    const raW = altW;
    ctx.fillStyle = '#000';
    ctx.fillRect(ax, tapeY + tapeH + 4, raW, 20);
    ctx.strokeStyle = isNum(ra) && ra < 15 ? COL.amber : COL.green;
    ctx.lineWidth = 1;
    ctx.strokeRect(ax + 0.5, tapeY + tapeH + 4.5, raW - 1, 19);
    ctx.fillStyle = isNum(ra) && ra < 15 ? COL.amber : COL.green;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(raTxt, ax + raW / 2, tapeY + tapeH + 14);

    this._vsi(ctx, vx, tapeY, vsiW, tapeH, hdot);
    this._heading(ctx, W, H, hdgH, psi, sel.hdg);
    if (this.showModes) this._modes(ctx, sx + spdW + 6, ax - 6, H, st);

    if (S.stale) {
      ctx.fillStyle = 'rgba(0,0,0,0.55)';
      ctx.fillRect(0, 0, W, H);
      ctx.fillStyle = COL.red;
      ctx.font = `bold 22px ${MONO}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(S.signals.length ? 'NO DATA' : 'NO SCHEMA', cx, cy);
    }
  }

  /**
   * Flight-mode annunciator between the tape labels: the engaged autopilot modes in green, armed
   * modes in a white box, AP OFF in white when none is engaged, and the control law when it is not
   * NORMAL (DEGRADED amber, DIRECT red).
   */
  _modes(ctx, x0, x1, H, st) {
    const F = DISPLAYS.FMA;
    const hgt = Math.round(clamp(H * F.H_FRAC, F.MIN_PX, F.MAX_PX));
    const y = 2;
    const m = (st && st.modes) || {};
    const ap = Array.isArray(m.ap) ? m.ap.map(String) : [];
    const armed = Array.isArray(m.armed) ? m.armed.map(String) : [];
    const hover = typeof m.hover === 'string' ? m.hover : '';
    const law = (st && st.law) || '';
    const parts = [['AP', COL.dim, false]];
    for (const a of ap) parts.push([a === 'HOVER' && hover ? `HOVER ${hover}` : a, COL.green, false]);
    for (const a of armed) parts.push([a, COL.white, true]);
    if (!st) parts.push(['---', COL.dim, false]);
    else if (!ap.length && !armed.length) parts.push(['OFF', COL.white, false]);
    if (law === 'DEGRADED' || law === 'DIRECT') parts.push([`LAW ${law}`, law === 'DIRECT' ? COL.red : COL.amber, true]);
    let px = Math.round(hgt * 0.62);
    const gap = () => px * 0.7;
    const width = () => {
      ctx.font = `bold ${px}px ${MONO}`;
      return parts.reduce((s, p) => s + ctx.measureText(p[0]).width + (p[2] ? 8 : 0), 0) + gap() * (parts.length - 1);
    };
    while (px > 8 && width() > x1 - x0 - 10) px -= 1;
    const w = width();
    ctx.fillStyle = 'rgba(0,0,0,0.72)';
    ctx.fillRect(x0, y, x1 - x0, hgt);
    ctx.strokeStyle = '#33444f';
    ctx.lineWidth = 1;
    ctx.strokeRect(x0 + 0.5, y + 0.5, x1 - x0 - 1, hgt - 1);
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    let x = (x0 + x1) / 2 - w / 2;
    for (const [text, col, box] of parts) {
      const tw = ctx.measureText(text).width;
      if (box) {
        ctx.strokeStyle = col;
        ctx.strokeRect(Math.round(x) + 0.5, y + 2.5, tw + 7, hgt - 5);
        x += 4;
      }
      ctx.fillStyle = col;
      ctx.fillText(text, x, y + hgt / 2 + 1);
      x += tw + (box ? 4 : 0) + gap();
    }
  }

  _flag(ctx, x, y, text) {
    ctx.font = `bold 16px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#000';
    ctx.fillRect(x - 24, y - 11, 48, 22);
    ctx.strokeStyle = COL.red;
    ctx.strokeRect(x - 24, y - 11, 48, 22);
    ctx.fillStyle = COL.red;
    ctx.fillText(text, x, y + 1);
  }

  _label(ctx, x, y, w, left, right) {
    ctx.font = `10px ${MONO}`;
    ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left';
    ctx.fillStyle = 'rgba(0,0,0,0.6)';
    ctx.fillRect(x, y - 11, w, 15);
    ctx.fillStyle = COL.white;
    ctx.fillText(left, x + 3, y);
    if (right) {
      ctx.textAlign = 'right';
      ctx.fillStyle = COL.cyan;
      ctx.font = `bold 11px ${MONO}`;
      ctx.fillText(right, x + w - 3, y);
    }
  }

  _attitude(ctx, W, attH, cx, cy, phi, th, ppd, k) {
    ctx.save();
    ctx.beginPath();
    ctx.rect(0, 0, W, attH);
    ctx.clip();
    ctx.translate(cx, cy);
    ctx.rotate(-phi * D2R);
    const hy = th * ppd; // horizon moves down when the nose is up
    const R = Math.hypot(W, attH) * 1.2;
    let gr = ctx.createLinearGradient(0, hy - attH, 0, hy);
    gr.addColorStop(0, SKY_TOP);
    gr.addColorStop(1, SKY_HOR);
    ctx.fillStyle = gr;
    ctx.fillRect(-R, hy - 2 * R, 2 * R, 2 * R);
    gr = ctx.createLinearGradient(0, hy, 0, hy + attH);
    gr.addColorStop(0, GND_HOR);
    gr.addColorStop(1, GND_BOT);
    ctx.fillStyle = gr;
    ctx.fillRect(-R, hy, 2 * R, 2 * R);
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-R, hy);
    ctx.lineTo(R, hy);
    ctx.stroke();

    // pitch ladder, clipped to a central window
    ctx.save();
    ctx.beginPath();
    ctx.rect(-170 * k, -attH * 0.36, 340 * k, attH * 0.68);
    ctx.clip();
    ctx.font = `bold ${Math.round(12 * k)}px ${MONO}`;
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    const p0 = Math.ceil((th - 22) / 2.5) * 2.5;
    for (let p = p0; p <= th + 22; p += 2.5) {
      if (Math.abs(p) < 0.01 || Math.abs(p) > 90) continue;
      const y = hy - p * ppd;
      const major = Math.abs(p % 10) < 0.01;
      const mid = !major && Math.abs(p % 5) < 0.01;
      const half = (major ? 58 : mid ? 30 : 13) * k;
      ctx.moveTo(-half, y);
      ctx.lineTo(half, y);
      if (major) {
        ctx.textAlign = 'right';
        ctx.fillText(String(Math.abs(p)), -half - 6, y);
        ctx.textAlign = 'left';
        ctx.fillText(String(Math.abs(p)), half + 6, y);
      }
    }
    ctx.stroke();
    ctx.restore();
    ctx.restore();
  }

  _aircraftSymbol(ctx, cx, cy, k) {
    ctx.save();
    ctx.translate(cx, cy);
    ctx.scale(k, k);
    ctx.fillStyle = YELLOW;
    ctx.strokeStyle = '#000';
    ctx.lineWidth = 1.5;
    for (const s of [-1, 1]) {
      ctx.beginPath();
      ctx.moveTo(s * 42, -3);
      ctx.lineTo(s * 112, -3);
      ctx.lineTo(s * 112, 3);
      ctx.lineTo(s * 48, 3);
      ctx.lineTo(s * 48, 15);
      ctx.lineTo(s * 42, 15);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.fillRect(-4, -4, 8, 8);
    ctx.strokeRect(-4, -4, 8, 8);
    ctx.restore();
  }

  // Slip ball: the lateral specific force as an inclinometer shows it (the ball goes to the side
  // the pedal must be pressed on: positive ay, a side force to the right, moves it left), over
  // +/-8 deg of apparent tilt; the index lines are one ball apart. Next to it the sideslip the
  // flight computers estimate (positive: relative wind from the right), blank when not valid.
  _slip(ctx, cx, y, k, ay, beta) {
    const half = 46 * k; // half length of the tube
    const r = 6 * k; // ball radius
    const G = 9.80665;
    const FULL = 8; // deg of apparent tilt at the end of the tube
    ctx.save();
    ctx.lineWidth = 1.5;
    ctx.fillStyle = 'rgba(0,0,0,0.55)';
    ctx.strokeStyle = '#fff';
    ctx.beginPath();
    ctx.rect(cx - half - r - 2, y - r - 2, 2 * (half + r + 2), 2 * (r + 2));
    ctx.fill();
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(cx - r - 1.5, y - r - 2);
    ctx.lineTo(cx - r - 1.5, y + r + 2);
    ctx.moveTo(cx + r + 1.5, y - r - 2);
    ctx.lineTo(cx + r + 1.5, y + r + 2);
    ctx.stroke();
    if (isNum(ay)) {
      const tilt = Math.atan2(-ay, G) / D2R;
      const off = Math.abs(tilt) > FULL / 2;
      ctx.fillStyle = off ? COL.amber : '#fff';
      ctx.beginPath();
      ctx.arc(cx + clamp(tilt / FULL, -1, 1) * half, y, r, 0, 2 * Math.PI);
      ctx.fill();
    } else {
      ctx.strokeStyle = COL.red; // no lateral acceleration: a red cross in the tube
      ctx.beginPath();
      ctx.moveTo(cx - half, y - r);
      ctx.lineTo(cx + half, y + r);
      ctx.moveTo(cx - half, y + r);
      ctx.lineTo(cx + half, y - r);
      ctx.stroke();
    }
    ctx.font = `11px ${MONO}`;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = isNum(beta) && Math.abs(beta) > 5 ? COL.amber : COL.white;
    ctx.fillText(isNum(beta) ? `β ${beta >= 0 ? '+' : '−'}${fmt(Math.abs(beta), 1)}°` : 'β ---',
      cx + half + r + 8, y);
    ctx.restore();
  }

  _bankScale(ctx, cx, cy, R, phi, k) {
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = '#fff';
    ctx.fillStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, R, (-90 - 60) * D2R, (-90 + 60) * D2R);
    for (const a of [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60]) {
      const len = (Math.abs(a) % 30 === 0 ? 14 : 8) * k;
      const r = a * D2R;
      ctx.moveTo(R * Math.sin(r), -R * Math.cos(r));
      ctx.lineTo((R + len) * Math.sin(r), -(R + len) * Math.cos(r));
    }
    ctx.stroke();
    ctx.beginPath(); // fixed zero index
    ctx.moveTo(0, -R);
    ctx.lineTo(-7 * k, -R - 12 * k);
    ctx.lineTo(7 * k, -R - 12 * k);
    ctx.closePath();
    ctx.fill();
    ctx.rotate(-clamp(phi, -180, 180) * D2R); // roll pointer moves with the horizon
    ctx.fillStyle = Math.abs(phi) > 35 ? COL.amber : YELLOW;
    ctx.beginPath();
    ctx.moveTo(0, -R + 2);
    ctx.lineTo(-8 * k, -R + 15 * k);
    ctx.lineTo(8 * k, -R + 15 * k);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  _tape(ctx, o) {
    const { x, y, w, h: hh, ppu, minor, major } = o;
    const value = o.value;
    const v = isNum(value) ? value : 0;
    const yc = y + hh / 2;
    ctx.save();
    ctx.fillStyle = TAPE_BG;
    ctx.fillRect(x, y, w, hh);
    ctx.beginPath();
    ctx.rect(x, y, w, hh);
    ctx.clip();

    // ground band (below terrain level, from radar height)
    if (isNum(o.ground)) {
      const yg = yc - (o.ground - v) * ppu;
      if (yg < y + hh) {
        const top = Math.max(yg, y);
        ctx.fillStyle = 'rgba(150,90,35,0.85)';
        ctx.fillRect(x, top, 7, y + hh - top);
        ctx.strokeStyle = COL.amber;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(x, yg);
        ctx.lineTo(x + w, yg);
        ctx.stroke();
      }
    }

    if (isNum(value)) {
      ctx.strokeStyle = '#fff';
      ctx.fillStyle = '#fff';
      ctx.lineWidth = 1.5;
      ctx.font = `bold 13px ${MONO}`;
      ctx.textBaseline = 'middle';
      const range = hh / 2 / ppu + major;
      const vStart = Math.floor((v - range) / minor) * minor;
      ctx.beginPath();
      for (let t = vStart; t <= v + range; t += minor) {
        if (o.min !== undefined && t < o.min) continue;
        const yy = yc - (t - v) * ppu;
        const isMaj = Math.abs(Math.round(t / major) * major - t) < 1e-6;
        const len = isMaj ? 12 : 7;
        if (o.side === 'L') {
          ctx.moveTo(x + w - len, yy);
          ctx.lineTo(x + w, yy);
          if (isMaj) {
            ctx.textAlign = 'right';
            ctx.fillText(o.fmt(t), x + w - 16, yy);
          }
        } else {
          ctx.moveTo(x, yy);
          ctx.lineTo(x + len, yy);
          if (isMaj) {
            ctx.textAlign = 'left';
            ctx.fillText(o.fmt(t), x + 16, yy);
          }
        }
      }
      ctx.stroke();
    }

    // selected-value bug (cyan); pinned to the tape end when out of range
    if (isNum(o.bug) && isNum(value)) {
      const yb = clamp(yc - (o.bug - v) * ppu, y + 7, y + hh - 7);
      const xb = o.side === 'L' ? x + w : x;
      const d = o.side === 'L' ? -1 : 1;
      ctx.fillStyle = COL.cyan;
      ctx.beginPath();
      ctx.moveTo(xb, yb - 8);
      ctx.lineTo(xb + d * 9, yb - 8);
      ctx.lineTo(xb + d * 9, yb - 3);
      ctx.lineTo(xb + d * 4, yb);
      ctx.lineTo(xb + d * 9, yb + 3);
      ctx.lineTo(xb + d * 9, yb + 8);
      ctx.lineTo(xb, yb + 8);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();

    // readout box pointing at the attitude display
    const bh = 26;
    const bw = w - 4;
    const bx = o.side === 'L' ? x : x + 4;
    ctx.save();
    ctx.fillStyle = '#000';
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    if (o.side === 'L') {
      ctx.moveTo(bx, yc - bh / 2);
      ctx.lineTo(bx + bw, yc - bh / 2);
      ctx.lineTo(bx + bw, yc - 6);
      ctx.lineTo(bx + bw + 7, yc);
      ctx.lineTo(bx + bw, yc + 6);
      ctx.lineTo(bx + bw, yc + bh / 2);
      ctx.lineTo(bx, yc + bh / 2);
    } else {
      ctx.moveTo(bx + bw, yc - bh / 2);
      ctx.lineTo(bx, yc - bh / 2);
      ctx.lineTo(bx, yc - 6);
      ctx.lineTo(bx - 7, yc);
      ctx.lineTo(bx, yc + 6);
      ctx.lineTo(bx, yc + bh / 2);
      ctx.lineTo(bx + bw, yc + bh / 2);
    }
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.font = `bold 17px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = isNum(value) ? '#fff' : COL.red;
    ctx.fillText(isNum(value) ? fmt(value, o.dp) : '---', bx + bw / 2, yc + 1);
    ctx.restore();
  }

  _vsi(ctx, x, y, w, hh, vs) {
    ctx.save();
    ctx.fillStyle = TAPE_BG;
    ctx.fillRect(x, y, w, hh);
    const yc = y + hh / 2;
    const half = hh / 2 - 12;
    const map = (v) => {
      const a = Math.min(Math.abs(v), 6);
      const f = a <= 2 ? (a / 2) * 0.55 : 0.55 + ((a - 2) / 4) * 0.45;
      return yc - Math.sign(v) * f * half;
    };
    ctx.strokeStyle = '#cfd8de';
    ctx.fillStyle = '#cfd8de';
    ctx.lineWidth = 1;
    ctx.font = `10px ${MONO}`;
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.beginPath();
    for (const v of [-6, -4, -2, -1, -0.5, 0, 0.5, 1, 2, 4, 6]) {
      const yy = Math.round(map(v)) + 0.5;
      const big = Number.isInteger(v);
      ctx.moveTo(x + 2, yy);
      ctx.lineTo(x + (big ? 10 : 6), yy);
      if (big && v !== 0) ctx.fillText(String(Math.abs(v)), x + 12, yy);
    }
    ctx.stroke();
    ctx.fillStyle = COL.dim;
    ctx.textAlign = 'center';
    ctx.fillText('VS', x + w / 2, y - 6);
    if (isNum(vs)) {
      const yy = map(vs);
      ctx.strokeStyle = COL.white;
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(x + w - 2, yc);
      ctx.lineTo(x + 3, yy);
      ctx.stroke();
      ctx.font = `bold 12px ${MONO}`;
      ctx.fillStyle = COL.white;
      ctx.textAlign = 'center';
      ctx.fillText((vs >= 0 ? '+' : '') + vs.toFixed(1), x + w / 2, y + hh + 14);
    } else {
      ctx.fillStyle = COL.red;
      ctx.font = `bold 12px ${MONO}`;
      ctx.textAlign = 'center';
      ctx.fillText('---', x + w / 2, y + hh + 14);
    }
    ctx.restore();
  }

  _heading(ctx, W, H, hdgH, psi, selHdg) {
    const y = H - hdgH;
    const S = this.s;
    ctx.save();
    ctx.fillStyle = '#04070b';
    ctx.fillRect(0, y, W, hdgH);
    ctx.strokeStyle = '#26353f';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, y + 0.5);
    ctx.lineTo(W, y + 0.5);
    ctx.stroke();

    const tw = Math.min(W * 0.52, 520);
    const tx = (W - tw) / 2;
    const cx = W / 2;
    const ppd = tw / 90;

    // side information
    const gs = S.get('fcs.gs');
    const tas = S.get('sim.tas');
    const wn = S.get('sim.wind_n');
    const we = S.get('sim.wind_e');
    ctx.font = `12px ${MONO}`;
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'left';
    ctx.fillStyle = COL.white;
    const midY = y + hdgH / 2;
    ctx.fillText(`GS ${isNum(gs) ? fmt(gs * KT_PER_MPS, 0) : '---'} KT`, 10, midY - 7);
    ctx.fillText(`TAS ${isNum(tas) ? fmt(tas * KT_PER_MPS, 0) : '---'} KT`, 10, midY + 8);
    ctx.textAlign = 'right';
    let wind = 'WIND ---';
    if (isNum(wn) && isNum(we)) {
      const sp = Math.hypot(wn, we);
      wind = sp < 0.3 ? 'WIND CALM' : `WIND ${hdgLabel(Math.atan2(-we, -wn) / D2R).padStart(3, ' ')}/${fmt(sp, 0)} M/S`;
    }
    ctx.fillText(wind, W - 10, midY - 7);
    ctx.fillStyle = COL.cyan;
    ctx.fillText(`HDG SEL ${isNum(selHdg) ? String(Math.round(wrap360(selHdg)) % 360).padStart(3, '0') : '---'}`, W - 10, midY + 8);

    if (!isNum(psi)) {
      this._flag(ctx, cx, midY, 'HDG');
      ctx.restore();
      return;
    }
    // tape
    ctx.save();
    ctx.beginPath();
    ctx.rect(tx, y, tw, hdgH);
    ctx.clip();
    ctx.strokeStyle = '#fff';
    ctx.fillStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.font = `bold 12px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    ctx.beginPath();
    const d0 = Math.floor((psi - 50) / 5) * 5;
    for (let d = d0; d <= psi + 50; d += 5) {
      const xx = cx + (d - psi) * ppd;
      const major = Math.abs(d % 10) < 1e-6;
      ctx.moveTo(xx, y + 1);
      ctx.lineTo(xx, y + (major ? 10 : 6));
      if (major) {
        const lab = hdgLabel(d);
        ctx.fillStyle = lab.length === 1 ? COL.amber : '#fff';
        ctx.fillText(lab, xx, y + hdgH - 6);
      }
    }
    ctx.stroke();
    // track diamond (green) from forward/right ground speed in the heading frame
    const fvx = S.get('fcs.vx');
    const fvy = S.get('fcs.vy');
    if (isNum(fvx) && isNum(fvy) && Math.hypot(fvx, fvy) > 2) {
      const xt = cx + clamp(Math.atan2(fvy, fvx) / D2R, -45, 45) * ppd;
      ctx.fillStyle = COL.green;
      ctx.beginPath();
      ctx.moveTo(xt, y + 3);
      ctx.lineTo(xt + 5, y + 9);
      ctx.lineTo(xt, y + 15);
      ctx.lineTo(xt - 5, y + 9);
      ctx.closePath();
      ctx.fill();
    }
    // heading bug
    if (isNum(selHdg)) {
      const xb = clamp(cx + wrap180(selHdg - psi) * ppd, tx + 6, tx + tw - 6);
      ctx.fillStyle = COL.cyan;
      ctx.beginPath();
      ctx.moveTo(xb - 8, y + 1);
      ctx.lineTo(xb - 3, y + 1);
      ctx.lineTo(xb, y + 6);
      ctx.lineTo(xb + 3, y + 1);
      ctx.lineTo(xb + 8, y + 1);
      ctx.lineTo(xb + 8, y + 10);
      ctx.lineTo(xb - 8, y + 10);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();
    ctx.strokeStyle = '#26353f';
    ctx.strokeRect(tx + 0.5, y + 0.5, tw - 1, hdgH - 1);

    // readout box above the tape centre
    ctx.fillStyle = '#000';
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(cx - 28, y - 22);
    ctx.lineTo(cx + 28, y - 22);
    ctx.lineTo(cx + 28, y - 4);
    ctx.lineTo(cx + 5, y - 4);
    ctx.lineTo(cx, y + 2);
    ctx.lineTo(cx - 5, y - 4);
    ctx.lineTo(cx - 28, y - 4);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = '#fff';
    ctx.font = `bold 15px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(Math.round(wrap360(psi)) % 360).padStart(3, '0'), cx, y - 12);
    ctx.restore();
  }
}

/** Flight-mode annunciator: axis modes, AP engaged (green) / armed (white box), law and phase. */
export class FMA {
  constructor(root, store) {
    this.s = store;
    this.cells = {};
    const defs = [['pitch', 'PITCH'], ['roll', 'ROLL'], ['yaw', 'YAW'], ['heave', 'HEAVE'],
      ['ap', 'AUTOPILOT'], ['law', 'CONTROL LAW'], ['phase', 'FLIGHT PHASE']];
    for (const [key, label] of defs) {
      const v = h('div', { class: 'v none' }, '---');
      root.append(h('div', { class: 'fma-cell fma-' + key }, h('div', { class: 'k' }, label), v));
      this.cells[key] = v;
    }
    this.apSig = '';
    store.on('status', (s) => this.update(s));
    store.on('frame', () => {
      if (!this.s.status) this.update(null);
    });
  }

  update(s) {
    const S = this.s;
    const m = (s && s.modes) || {};
    for (const k of ['pitch', 'roll', 'yaw', 'heave']) {
      const t = m[k] ? String(m[k]) : '---';
      setText(this.cells[k], t);
      setClass(this.cells[k], 'v' + (m[k] ? '' : ' none'));
    }
    const ap = Array.isArray(m.ap) ? m.ap.map(String) : [];
    const armed = Array.isArray(m.armed) ? m.armed.map(String) : [];
    const hover = typeof m.hover === 'string' ? m.hover : '';
    const sig = ap.join('|') + '#' + armed.join('|') + '#' + hover;
    if (sig !== this.apSig) {
      this.apSig = sig;
      const c = this.cells.ap;
      c.textContent = '';
      // HOVER shows its phase: HOVER DECEL while slowing down, HOVER HOLD over the spot
      for (const a of ap) c.append(h('span', { class: 'eng' }, a === 'HOVER' && hover ? `HOVER ${hover}` : a));
      for (const a of armed) c.append(h('span', { class: 'armed' }, a));
      if (!ap.length && !armed.length) c.append(h('span', { class: 'c-dim' }, 'OFF'));
      setClass(c, 'v');
    }
    const law = (s && s.law) || S.label('fcs.law') || '---';
    setText(this.cells.law, law);
    setClass(this.cells.law, 'v law-' + law);
    const phase = (s && s.phase) || S.label('fcs.phase') || '---';
    setText(this.cells.phase, phase);
  }
}
