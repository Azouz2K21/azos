// The live cockpit displays, one drawing code for every place they are shown: the screens in the 3D
// cockpit (cockpit.js) and the display-only page for external renderers (display.html).
//
//   pfd  primary flight display (pfd.js)
//   nd   navigation display: heading-up compass rose, track, waypoint bearing, speeds, wind
//   eng  engine and rotor page (engines.js)
//   cas  crew alerting: master warning / caution and the warning, caution and advisory messages
//
// FixedDisplay draws one of them on its own canvas of a fixed pixel size (DISPLAYS.PX), whatever
// the page layout, so a texture or a full-window page shows exactly the same picture.

import { PFD } from './pfd.js';
import { EngineDisplay, casItems } from './engines.js';
import { CanvasBox, isNum, D2R, KT_PER_MPS, wrap360, MONO, COL, displayOff } from './util.js';
import { DISPLAYS } from './visual_config.js';

export const DISPLAY_KINDS = Object.keys(DISPLAYS.PX);

/** Navigation display: heading-up compass rose, ground track, waypoint bearing, speeds and wind. */
export class NavDisplay {
  constructor(canvas, store) {
    this.box = new CanvasBox(canvas);
    this.s = store;
    this.dirty = true;
    this.lastDraw = 0;
    const mark = () => {
      this.dirty = true;
    };
    store.on('frame', mark);
    store.on('status', mark);
  }

  draw(now) {
    const b = this.box;
    if (!b.begin()) return;
    if (!this.dirty && !b.changed && now - this.lastDraw < DISPLAYS.REDRAW_MS) return;
    this.dirty = false;
    b.changed = false;
    this.lastDraw = now;
    const N = DISPLAYS.ND;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    const S = this.s;
    const g = (n) => S.get(n);
    const font = (px, bold = false) => `${bold ? 'bold ' : ''}${px}px ${MONO}`;
    const F = N.FONT_PX;
    if (displayOff(ctx, W, H, S, 'nd', 'ND')) return; // DC BUS 2 is off
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    const psi = isNum(g('fcs.psi')) ? g('fcs.psi') : g('sim.psi');
    const cx = W / 2;
    const cy = H * N.CY_FRAC;
    const R = H * N.R_FRAC;
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = COL.white;
    ctx.fillStyle = COL.white;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, R, 0, Math.PI * 2);
    ctx.stroke();
    if (isNum(psi)) {
      ctx.font = font(F, true);
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (let d = 0; d < 360; d += 5) {
        const a = (d - psi) * D2R;
        const s = Math.sin(a);
        const c = -Math.cos(a);
        const len = d % 10 === 0 ? N.TICK_PX[0] : N.TICK_PX[1];
        ctx.beginPath();
        ctx.moveTo(s * R, c * R);
        ctx.lineTo(s * (R - len), c * (R - len));
        ctx.stroke();
        if (d % 30 === 0) {
          const t = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[d] || String(d / 10);
          ctx.fillText(t, s * (R - N.LABEL_IN_PX), c * (R - N.LABEL_IN_PX));
        }
      }
      // ground track
      const vn = g('sim.vn');
      const ve = g('sim.ve');
      if (isNum(vn) && isNum(ve) && Math.hypot(vn, ve) > N.MIN_TRACK_SPEED) {
        const a = (Math.atan2(ve, vn) / D2R - psi) * D2R;
        ctx.strokeStyle = COL.green;
        ctx.setLineDash([8, 6]);
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.sin(a) * R, -Math.cos(a) * R);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      // waypoint bearing
      const st = S.status;
      const sel = st && st.sel;
      const pn = g('sim.pos_n');
      const pe = g('sim.pos_e');
      if (sel && isNum(sel.wp_n) && isNum(sel.wp_e) && isNum(pn) && isNum(pe) && (sel.wp_n !== 0 || sel.wp_e !== 0)) {
        const brg = Math.atan2(sel.wp_e - pe, sel.wp_n - pn) / D2R;
        const a = (brg - psi) * D2R;
        ctx.strokeStyle = COL.magenta;
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(Math.sin(a) * (R - 2 * N.LABEL_IN_PX), -Math.cos(a) * (R - 2 * N.LABEL_IN_PX));
        ctx.lineTo(Math.sin(a) * (R + 6), -Math.cos(a) * (R + 6));
        ctx.stroke();
        const dist = Math.hypot(sel.wp_n - pn, sel.wp_e - pe);
        ctx.setTransform(b.dpr, 0, 0, b.dpr, 0, 0);
        ctx.fillStyle = COL.magenta;
        ctx.font = font(F);
        ctx.textAlign = 'right';
        ctx.fillText(`WPT ${String(Math.round(wrap360(brg))).padStart(3, '0')}  ${(dist / 1000).toFixed(1)} KM`, W - 12, F + 8);
        ctx.setTransform(b.dpr, 0, 0, b.dpr, cx * b.dpr, cy * b.dpr);
      }
    }
    // aircraft symbol
    ctx.strokeStyle = COL.amber;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(0, -18);
    ctx.lineTo(0, 16);
    ctx.moveTo(-14, -2);
    ctx.lineTo(14, -2);
    ctx.moveTo(-6, 12);
    ctx.lineTo(6, 12);
    ctx.stroke();
    ctx.restore();
    // heading box
    const bw = F * 3.8;
    const bh = F * 1.6;
    ctx.fillStyle = '#000';
    ctx.strokeStyle = COL.white;
    ctx.lineWidth = 2;
    ctx.fillRect(cx - bw / 2, cy - R - bh - 6, bw, bh);
    ctx.strokeRect(cx - bw / 2, cy - R - bh - 6, bw, bh);
    ctx.fillStyle = COL.white;
    ctx.font = font(F + 2, true);
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(isNum(psi) ? String(Math.round(wrap360(psi)) % 360).padStart(3, '0') : '---', cx, cy - R - 6 - bh / 2);
    // speeds and wind
    ctx.textAlign = 'left';
    ctx.font = font(F);
    const gs = g('sim.gs');
    const tas = g('sim.tas');
    ctx.fillStyle = COL.green;
    ctx.fillText(`GS ${isNum(gs) ? Math.round(gs * KT_PER_MPS) : '---'}`, 12, F + 8);
    ctx.fillText(`TAS ${isNum(tas) ? Math.round(tas * KT_PER_MPS) : '---'}`, 12, 2 * F + 14);
    const wn = g('sim.wind_n');
    const we = g('sim.wind_e');
    if (isNum(wn) && isNum(we) && isNum(psi)) {
      const sp = Math.hypot(wn, we);
      const from = wrap360(Math.atan2(-we, -wn) / D2R);
      ctx.fillStyle = COL.cyan;
      ctx.fillText(`${String(Math.round(from)).padStart(3, '0')}/${Math.round(sp * KT_PER_MPS)}`, 12, H - 2 * F);
      ctx.save();
      ctx.translate(40, H - 4.5 * F);
      ctx.rotate((from + 180 - psi) * D2R); // the arrow points where the wind blows to
      ctx.strokeStyle = COL.cyan;
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(0, F);
      ctx.lineTo(0, -F);
      ctx.lineTo(-7, -F / 2);
      ctx.moveTo(0, -F);
      ctx.lineTo(7, -F / 2);
      ctx.stroke();
      ctx.restore();
    }
    ctx.fillStyle = COL.dim;
    ctx.textAlign = 'right';
    ctx.fillText('ND', W - 12, H - F);
  }
}

/** Crew alerting display: master warning / caution boxes and the message list, warnings first. */
export class CasDisplay {
  constructor(canvas, store) {
    this.box = new CanvasBox(canvas);
    this.s = store;
    this.dirty = true;
    this.lastDraw = 0;
    const mark = () => {
      this.dirty = true;
    };
    store.on('status', mark);
    store.on('schema', mark);
  }

  draw(now) {
    const b = this.box;
    if (!b.begin()) return;
    const D = DISPLAYS.CAS;
    const st = this.s.status;
    const items = st ? casItems(st) : [];
    const fresh = items.some((c) => c.fresh);
    const half = D.FLASH_MS / 2;
    // new messages flash: redraw on each half period while there are any
    const phase = Math.floor(now / half);
    if (!this.dirty && !b.changed && now - this.lastDraw < DISPLAYS.REDRAW_MS && !(fresh && phase !== this.phase)) return;
    this.dirty = false;
    b.changed = false;
    this.lastDraw = now;
    this.phase = phase;
    const on = phase % 2 === 0;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    const M = D.MARGIN_PX;
    const F = Math.round(H * D.FONT_FRAC);
    const L = H * D.LINE_FRAC;
    if (displayOff(ctx, W, H, this.s, 'cas', 'CAS DISPLAY')) return; // the essential bus is off
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    // header: title, counts, master warning and caution
    const a = (st && st.annunc) || {};
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'left';
    ctx.font = `bold ${F}px ${MONO}`;
    ctx.fillStyle = COL.white;
    const hy = M + L / 2;
    ctx.fillText('CAS', M, hy);
    const n = { WARNING: 0, CAUTION: 0, ADVISORY: 0 };
    for (const c of items) if (n[c.level] !== undefined) n[c.level]++;
    ctx.font = `${Math.round(F * 0.8)}px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.fillText(`W${n.WARNING} C${n.CAUTION} A${n.ADVISORY}`, M + F * 2.6, hy);
    const [lw, lh] = D.LAMP_PX;
    const lamp = (x, text, lit, col) => {
      ctx.fillStyle = lit ? col : '#000';
      ctx.fillRect(x, hy - lh / 2, lw, lh);
      ctx.strokeStyle = col;
      ctx.lineWidth = 2;
      ctx.strokeRect(x, hy - lh / 2, lw, lh);
      ctx.fillStyle = lit ? '#000' : col;
      ctx.textAlign = 'center';
      ctx.font = `bold ${Math.round(lh * 0.5)}px ${MONO}`;
      ctx.fillText(text, x + lw / 2, hy);
    };
    lamp(W - M - lw, 'MASTER CAUT', !!a.master_caution, COL.amber);
    lamp(W - M - 2 * lw - M / 2, 'MASTER WARN', !!a.master_warning, COL.red);
    ctx.strokeStyle = COL.grid;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(M, M + L + 2);
    ctx.lineTo(W - M, M + L + 2);
    ctx.stroke();
    // messages
    ctx.textAlign = 'left';
    ctx.font = `bold ${F}px ${MONO}`;
    const top = M + L + L * 0.7;
    const rows = Math.max(1, Math.floor((H - top - M / 2) / L));
    const colOf = { WARNING: COL.red, CAUTION: COL.amber, ADVISORY: COL.cyan };
    if (!st || !items.length) {
      ctx.fillStyle = COL.dim;
      ctx.fillText(st ? 'NO ALERTS' : 'NO STATUS', M, top);
      return;
    }
    const shown = items.length > rows ? items.slice(0, rows - 1) : items;
    shown.forEach((c, i) => {
      const y = top + i * L;
      const col = colOf[c.level] || COL.white;
      if (c.fresh && on) {
        ctx.fillStyle = col;
        ctx.fillRect(M - 4, y - L / 2 + 2, W - 2 * M + 8, L - 4);
        ctx.fillStyle = '#000';
      } else {
        ctx.fillStyle = col;
      }
      ctx.fillText(c.text, M, y);
    });
    if (shown.length < items.length) {
      ctx.fillStyle = COL.white;
      ctx.fillText(`+${items.length - shown.length} MORE`, M, top + shown.length * L);
    }
  }
}

/** A display of one kind on a canvas (the main page's own canvases use their classes directly). */
export function createDisplay(kind, canvas, store) {
  switch (kind) {
    case 'pfd':
      return new PFD(canvas, store);
    case 'nd':
      return new NavDisplay(canvas, store);
    case 'eng':
      return new EngineDisplay(canvas, store);
    case 'cas':
      return new CasDisplay(canvas, store);
    default:
      throw new Error(`unknown display '${kind}' (one of ${DISPLAY_KINDS.join(', ')})`);
  }
}

/**
 * One display drawn on its own canvas of w x h pixels (default DISPLAYS.PX), not attached to the
 * page, so its size never follows a layout. draw(now) returns true when the picture changed.
 */
export class FixedDisplay {
  constructor(kind, store, w, h) {
    const [dw, dh] = DISPLAYS.PX[kind] || [];
    this.kind = kind;
    this.w = w || dw;
    this.h = h || dh;
    this.canvas = document.createElement('canvas');
    this.canvas.width = this.w;
    this.canvas.height = this.h;
    this.disp = createDisplay(kind, this.canvas, store);
    this.disp.box.maxDpr = 1;
  }

  draw(now) {
    const d = this.disp;
    const b = d.box;
    // a detached canvas gets no layout size: keep it at the fixed one
    if (b.w !== this.w || b.h !== this.h || b.pending) b.pending = [this.w, this.h];
    const stamp = () => (d.lastDraw !== undefined ? d.lastDraw : d.last);
    const before = stamp();
    d.draw(now);
    return stamp() !== before;
  }
}
