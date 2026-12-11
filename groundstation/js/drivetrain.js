// Drive train, engine oil and fuel synoptic (ENGINES tab): what the flight computer reads from its
// monitoring sensors (fcs.* signals of the source lane): fuel tanks and pumps, fuel flow, pressure
// and endurance, power-turbine speeds, engine oil, main and tail gearbox oil and torque, chip
// detectors and drive-train vibration.

import { CanvasBox, clamp, isNum, fmt, MONO, COL } from './util.js';

// Display limits (ground-station presentation only). They mirror the flight software limits of
// apps/fcs/include/fcs_drivetrain_params.h, so a red value is one the FCS also alerts on.
const LIM = {
  n2: { max: 125, amber: 104, red: 110, dp: 1 },
  ff: { max: 250, dp: 0 },
  fuelP: { max: 2, low: 0.5, dp: 2 },
  oilP: { max: 6, low: 1.2, dp: 1 },
  oilT: { max: 150, amber: 105, red: 115, dp: 0 },
  mgbP: { max: 6, low: 1.5, dp: 1 },
  mgbT: { max: 150, amber: 100, red: 110, dp: 0 },
  tgbT: { max: 150, amber: 100, red: 110, dp: 0 },
  tq: { max: 125, amber: 100, red: 110, dp: 0 },
  vib1r: { max: 1, amber: 0.35, red: 0.5, dp: 2 },
  vibNr: { max: 2, amber: 0.7, red: 1.0, dp: 2 },
  vibTr: { max: 1.5, amber: 0.5, red: 0.75, dp: 2 },
};
const MAIN_KG = 500; // main tank capacity, kg (sim/drivetrain_params.h)
const SUPPLY_KG = 30; // supply tank capacity, kg
const LOW_KG = 20; // supply-tank low-level switch, kg
const XFER_MAIN_MIN_KG = 15; // below this the transfer pumps uncover: no pump output is not a failure
// Engine states (fcs.engN_state) in which the engine runs. The FCS alerts on low engine oil and
// engine-inlet fuel pressure only then (LLR-FCS-DRV-009, FLT_FUEL_PRESS "while running"): a
// stopped engine has neither pressure, which is normal, so its OIL P and FUEL P are drawn
// neutral, without the red low zone.
const ENGINE_RUNNING = new Set(['IDLE', 'FLY', 'OEI']);

/** Colour of a value against its limits: red beyond a red line or below a low limit. */
function zoneCol(v, d) {
  if (!isNum(v)) return COL.dim;
  if (d.low !== undefined && v < d.low) return COL.red;
  if (d.red !== undefined && v >= d.red) return COL.red;
  if (d.amber !== undefined && v >= d.amber) return COL.amber;
  return COL.green;
}

export class DrivetrainDisplay {
  constructor(canvas, store) {
    this.box = new CanvasBox(canvas);
    this.s = store;
    this.dirty = true;
    this.last = 0;
    this.visible = false;
    store.on('frame', () => {
      this.dirty = true;
    });
  }

  g(name) {
    return this.s.get(name);
  }

  /** A discrete from the FCS: true, false or null (no data). */
  d(name) {
    const v = this.s.get(name);
    return isNum(v) ? v >= 0.5 : null;
  }

  /** Engine k is known to be stopped (its state is not one of ENGINE_RUNNING). */
  stopped(k) {
    const state = this.s.label(`fcs.eng${k}_state`);
    return state !== null && !ENGINE_RUNNING.has(state);
  }

  draw(now) {
    const b = this.box;
    if (!this.visible || !b.begin()) return;
    if (!this.dirty && !b.changed && now - this.last < 500) return;
    if (now - this.last < 100 && !b.changed) return; // 10 Hz is plenty for a synoptic
    this.dirty = false;
    b.changed = false;
    this.last = now;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    ctx.textBaseline = 'middle';
    const wFuel = Math.floor(W * 0.37);
    const wEng = Math.floor(W * 0.3);
    this._fuel(ctx, 0, 0, wFuel, H);
    this._engines(ctx, wFuel + 6, 0, wEng - 6, H);
    this._transmission(ctx, wFuel + wEng + 6, 0, W - wFuel - wEng - 6, H);
    if (this.s.stale) {
      ctx.fillStyle = 'rgba(0,0,0,0.55)';
      ctx.fillRect(0, 0, W, H);
      ctx.fillStyle = COL.red;
      ctx.font = `bold 18px ${MONO}`;
      ctx.textAlign = 'center';
      ctx.fillText('NO DATA', W / 2, H / 2);
    }
  }

  _title(ctx, x, y, t) {
    ctx.font = `bold 11px ${MONO}`;
    ctx.textAlign = 'left';
    ctx.fillStyle = COL.white;
    ctx.fillText(t, x, y);
  }

  /** Annunciator light: on (amber or red), off (dark), or no data. */
  _light(ctx, x, y, w, label, on, onCol = COL.amber) {
    const hgt = 16;
    ctx.fillStyle = on === null ? '#0b1218' : on ? onCol : '#101a21';
    ctx.fillRect(x, y - hgt / 2, w, hgt);
    ctx.strokeStyle = on ? onCol : '#2b3a45';
    ctx.lineWidth = 1;
    ctx.strokeRect(x + 0.5, y - hgt / 2 + 0.5, w - 1, hgt - 1);
    ctx.font = `bold 10px ${MONO}`;
    ctx.textAlign = 'center';
    ctx.fillStyle = on ? '#000' : COL.dim;
    ctx.fillText(label, x + w / 2, y + 0.5);
  }

  /** Horizontal gauge: label, bar with its limit marks, value. neutral: no zone colours (the
      limits do not apply now). */
  _bar(ctx, x, y, w, label, v, d, unit, neutral = false) {
    const lw = 46;
    const vw = 62;
    const bx = x + lw;
    const bw = Math.max(20, w - lw - vw);
    const bh = 8;
    const col = neutral ? COL.dim : zoneCol(v, d);
    ctx.font = `10px ${MONO}`;
    ctx.textAlign = 'left';
    ctx.fillStyle = COL.dim;
    ctx.fillText(label, x, y);
    ctx.fillStyle = '#0b1218';
    ctx.fillRect(bx, y - bh / 2, bw, bh);
    const xOf = (q) => bx + (clamp(q, 0, d.max) / d.max) * bw;
    if (isNum(v)) {
      ctx.fillStyle = col;
      ctx.fillRect(bx, y - bh / 2 + 1, Math.max(1, xOf(v) - bx), bh - 2);
    }
    const mark = (q, c) => {
      ctx.strokeStyle = c;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(xOf(q), y - bh / 2 - 3);
      ctx.lineTo(xOf(q), y + bh / 2 + 3);
      ctx.stroke();
    };
    if (d.low !== undefined) mark(d.low, neutral ? COL.dim : COL.red);
    if (d.amber !== undefined) mark(d.amber, neutral ? COL.dim : COL.amber);
    if (d.red !== undefined) mark(d.red, neutral ? COL.dim : COL.red);
    ctx.textAlign = 'right';
    ctx.font = `bold 11px ${MONO}`;
    ctx.fillStyle = neutral && isNum(v) ? COL.white : col === COL.dim ? COL.dim : col === COL.green ? COL.white : col;
    ctx.fillText(isNum(v) ? fmt(v, d.dp) : '---', x + w - 26, y);
    ctx.font = `9px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.textAlign = 'left';
    ctx.fillText(unit, x + w - 23, y);
  }

  /** A tank: outline, fuel level, low-level mark. */
  _tank(ctx, x, y, w, hgt, kg, cap, label, lowKg) {
    ctx.strokeStyle = '#5d6f7c';
    ctx.lineWidth = 1;
    ctx.strokeRect(x + 0.5, y + 0.5, w, hgt);
    if (isNum(kg)) {
      const f = clamp(kg / cap, 0, 1);
      ctx.fillStyle = lowKg !== undefined && kg < lowKg ? 'rgba(255,181,38,0.75)' : 'rgba(58,215,245,0.55)';
      ctx.fillRect(x + 1, y + 1 + hgt * (1 - f), w - 1, hgt * f - 1);
    }
    if (lowKg !== undefined) {
      const ly = y + hgt * (1 - lowKg / cap);
      ctx.strokeStyle = COL.amber;
      ctx.setLineDash([3, 2]);
      ctx.beginPath();
      ctx.moveTo(x, ly);
      ctx.lineTo(x + w, ly);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.textAlign = 'center';
    ctx.font = `9px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.fillText(label, x + w / 2, y - 7);
    ctx.font = `bold 11px ${MONO}`;
    ctx.fillStyle = COL.white;
    ctx.fillText(isNum(kg) ? fmt(kg, 0) : '---', x + w / 2, y + hgt / 2);
  }

  _fuel(ctx, x, y, w, H) {
    const qty = this.g('fcs.fuel_qty');
    const burn = this.g('fcs.fuel_burn');
    const end = this.g('fcs.fuel_endurance');
    const low = this.d('fcs.fuel_low');
    this._title(ctx, x + 4, y + 10, 'FUEL');
    ctx.font = `bold 13px ${MONO}`;
    ctx.textAlign = 'left';
    ctx.fillStyle = low ? COL.amber : COL.white;
    ctx.fillText(`${isNum(qty) ? fmt(qty, 0) : '---'} kg`, x + 44, y + 10);
    ctx.font = `10px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.fillText(`BURN ${isNum(burn) ? fmt(burn, 0) : '---'} kg/h`, x + 4, y + 27);
    ctx.textAlign = 'right';
    ctx.font = `bold 12px ${MONO}`;
    ctx.fillStyle = !isNum(end) ? COL.dim : end < 20 ? COL.amber : COL.green;
    ctx.fillText(`ENDUR ${isNum(end) ? fmt(end, 0) + ' MIN' : '---'}`, x + w - 4, y + 27);

    // main tank, transfer pumps, supply tanks, boost pumps, engines
    const cx = x + w / 2;
    const mw = Math.min(150, w * 0.5);
    const mt = y + 46;
    const mh = 40;
    this._tank(ctx, cx - mw / 2, mt, mw, mh, this.g('fcs.fuel_main'), MAIN_KG, 'MAIN');
    const sw = Math.min(56, w * 0.2);
    const st = mt + mh + 34;
    const sh = 36;
    const sx = [cx - mw / 2 - sw / 2 + 6, cx + mw / 2 - sw / 2 - 6];
    for (const k of [1, 2]) {
      const tx = sx[k - 1];
      const tcx = tx + sw / 2;
      // transfer line and pump
      ctx.strokeStyle = '#3c4f5c';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(tcx, mt + mh);
      ctx.lineTo(tcx, st);
      ctx.stroke();
      const xfer = this.d(`fcs.fuel${k}_xfer`);
      const mainKg = this.g('fcs.fuel_main');
      // an empty main tank uncovers the pumps: not a failure
      const xferFault = xfer === false && isNum(mainKg) && mainKg > XFER_MAIN_MIN_KG;
      this._light(ctx, tcx - 19, mt + mh + 11, 38, 'XFER', xfer === null ? null : xferFault, COL.amber);
      this._tank(ctx, tx, st, sw, sh, this.g(`fcs.fuel_supply${k}`), SUPPLY_KG, `SUPPLY ${k}`, LOW_KG);
      const lowSw = this.d(`fcs.fuel${k}_low`);
      this._light(ctx, tx + sw + 4, st + 8, 30, 'LOW', lowSw, COL.amber);
      // boost pump and feed
      const boost = this.d(`fcs.fuel${k}_boost`);
      const fy = st + sh + 14;
      this._light(ctx, tcx - 22, fy, 44, 'BOOST', boost === null ? null : !boost, COL.amber);
      const byp = this.d(`fcs.fuel${k}_bypass`);
      this._light(ctx, tx + sw + 4, fy, 30, 'FILT', byp, COL.amber);
      const ff = this.g(`fcs.eng${k}_ff`);
      const fp = this.g(`fcs.eng${k}_fuel_press`);
      ctx.textAlign = 'center';
      ctx.font = `10px ${MONO}`;
      ctx.fillStyle = COL.dim;
      ctx.fillText(`ENG ${k}`, tcx, fy + 17);
      ctx.font = `bold 11px ${MONO}`;
      ctx.fillStyle = COL.white;
      ctx.fillText(`${isNum(ff) ? fmt(ff, 0) : '---'} kg/h`, tcx, fy + 30);
      ctx.fillStyle = !this.stopped(k) && zoneCol(fp, LIM.fuelP) === COL.red ? COL.red : COL.white;
      ctx.fillText(`${isNum(fp) ? fmt(fp, 2) : '---'} bar`, tcx, fy + 43);
    }
    if (low) {
      ctx.font = `bold 11px ${MONO}`;
      ctx.textAlign = 'center';
      ctx.fillStyle = COL.amber;
      ctx.fillText('FUEL LOW', cx, H - 8);
    }
  }

  _engines(ctx, x, y, w) {
    this._title(ctx, x, y + 10, 'ENGINES');
    let nr = this.g('fcs.nr');
    if (!isNum(nr)) nr = this.g('sim.nr');
    ctx.font = `10px ${MONO}`;
    ctx.textAlign = 'right';
    ctx.fillStyle = COL.dim;
    ctx.fillText(`NR ${isNum(nr) ? fmt(nr, 1) : '---'} %`, x + w - 4, y + 10);
    let yy = y + 30;
    for (const k of [1, 2]) {
      const n2 = this.g(`fcs.eng${k}_n2`);
      ctx.font = `bold 10px ${MONO}`;
      ctx.textAlign = 'left';
      ctx.fillStyle = COL.cyan;
      ctx.fillText(`ENG ${k}`, x, yy);
      // freewheel: N2 locked to NR, or split
      const split = isNum(n2) && isNum(nr) ? n2 - nr : NaN;
      ctx.font = `9px ${MONO}`;
      ctx.fillStyle = !isNum(split) ? COL.dim : split > 5 ? COL.red : split < -3 ? COL.amber : COL.dim;
      ctx.fillText(!isNum(split) ? '' : split > 5 ? 'N2 > NR: FREEWHEEL' : split < -3 ? 'N2 < NR (SPLIT)' : 'N2 = NR', x + 44, yy);
      this._light(ctx, x + w - 44, yy, 44, 'CHIP', this.d(`fcs.chip_eng${k}`), COL.amber);
      yy += 18;
      this._bar(ctx, x, yy, w, 'N2', n2, LIM.n2, '%');
      yy += 16;
      const stopped = this.stopped(k);
      this._bar(ctx, x, yy, w, 'OIL P', this.g(`fcs.eng${k}_oil_press`), LIM.oilP, 'bar', stopped);
      yy += 16;
      this._bar(ctx, x, yy, w, 'OIL T', this.g(`fcs.eng${k}_oil_temp`), LIM.oilT, '°C');
      yy += 16;
      this._bar(ctx, x, yy, w, 'FUEL P', this.g(`fcs.eng${k}_fuel_press`), LIM.fuelP, 'bar', stopped);
      yy += 26;
    }
  }

  _transmission(ctx, x, y, w) {
    this._title(ctx, x, y + 10, 'TRANSMISSION');
    let yy = y + 30;
    this._light(ctx, x, yy, 60, 'MGB CHIP', this.d('fcs.chip_mgb'), COL.amber);
    this._light(ctx, x + 66, yy, 60, 'TGB CHIP', this.d('fcs.chip_tgb'), COL.amber);
    yy += 22;
    this._bar(ctx, x, yy, w, 'MGB P', this.g('fcs.mgb_oil_press'), LIM.mgbP, 'bar');
    yy += 16;
    this._bar(ctx, x, yy, w, 'MGB T', this.g('fcs.mgb_oil_temp'), LIM.mgbT, '°C');
    yy += 16;
    this._bar(ctx, x, yy, w, 'TGB T', this.g('fcs.tgb_oil_temp'), LIM.tgbT, '°C');
    yy += 16;
    this._bar(ctx, x, yy, w, 'MGB TQ', this.g('fcs.mgb_tq'), LIM.tq, '%');
    yy += 28;
    this._title(ctx, x, yy, 'VIBRATION (HUMS)');
    yy += 18;
    this._bar(ctx, x, yy, w, 'MR 1/R', this.g('fcs.vib_1r'), LIM.vib1r, 'ips');
    yy += 16;
    this._bar(ctx, x, yy, w, 'MR N/R', this.g('fcs.vib_nr'), LIM.vibNr, 'ips');
    yy += 16;
    this._bar(ctx, x, yy, w, 'TR SHFT', this.g('fcs.vib_tr'), LIM.vibTr, 'ips');
    // rotor brake: the lever as the FCS votes it; the disc from the simulator
    yy += 26;
    this._light(ctx, x, yy, 76, 'ROTOR BRK', this.d('fcs.rotor_brake'), COL.amber);
    const disc = this.g('sim.rbrk_disc_temp');
    const bad = this.d('sim.rbrk_failed') ? 'FAILED' : this.d('sim.rbrk_damaged') ? 'DAMAGED' : '';
    ctx.font = `9px ${MONO}`;
    ctx.textAlign = 'left';
    ctx.fillStyle = bad ? COL.red : COL.dim;
    ctx.fillText(`DISC ${isNum(disc) ? fmt(disc, 0) : '---'} °C ${bad}`, x + 82, yy);
  }
}
