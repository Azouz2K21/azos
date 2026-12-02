// Small shared helpers for the AZOS ground station.

export const KT_PER_MPS = 1.943844;
export const D2R = Math.PI / 180;
export const R2D = 180 / Math.PI;
export const isNum = Number.isFinite;
export const clamp = (x, a, b) => (x < a ? a : x > b ? b : x);
export const $ = (sel, root = document) => root.querySelector(sel);

export const MONO = 'Consolas, "Cascadia Mono", "DejaVu Sans Mono", Menlo, monospace';
export const COL = {
  green: '#3ee45e',
  cyan: '#3ad7f5',
  amber: '#ffb526',
  red: '#ff4040',
  white: '#f1f5f7',
  magenta: '#ff63e6',
  dim: '#6f8494',
  grid: '#16232d',
};

/** Create an element: h('div', {class: 'x', onclick: fn}, child, 'text', [more]). */
export function h(tag, props, ...kids) {
  const e = document.createElement(tag);
  if (props) {
    for (const k of Object.keys(props)) {
      const v = props[k];
      if (v === undefined || v === null || v === false) continue;
      if (k === 'class') e.className = v;
      else if (k === 'text') e.textContent = v;
      else if (k === 'style') e.style.cssText = v;
      else if (k.startsWith('on') && typeof v === 'function') e.addEventListener(k.slice(2), v);
      else e.setAttribute(k, v === true ? '' : String(v));
    }
  }
  for (const c of kids.flat(Infinity)) {
    if (c === undefined || c === null || c === false) continue;
    e.append(c instanceof Node ? c : String(c));
  }
  return e;
}

/** Set text only when it changed (avoids needless DOM writes). */
export function setText(el, t) {
  if (el._t !== t) {
    el._t = t;
    el.textContent = t;
  }
}

/** Set className only when it changed. */
export function setClass(el, c) {
  if (el._c !== c) {
    el._c = c;
    el.className = c;
  }
}

export function fmt(v, dp = 1) {
  if (!isNum(v)) return '---';
  const s = v.toFixed(dp);
  return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;
}

/** Format with precision chosen from magnitude. */
export function fmtAuto(v) {
  if (!isNum(v)) return '---';
  if (Number.isInteger(v)) return String(v);
  const a = Math.abs(v);
  return fmt(v, a >= 1000 ? 0 : a >= 100 ? 1 : a >= 10 ? 2 : 3);
}

export function fmtTime(t) {
  if (!isNum(t)) return '--:--.-';
  const neg = t < 0;
  const tenths = Math.round(Math.abs(t) * 10);
  const m = Math.floor(tenths / 600);
  const s = (tenths - m * 600) / 10;
  return (neg ? '-' : '') + String(m).padStart(2, '0') + ':' + s.toFixed(1).padStart(4, '0');
}

export function wrap360(a) {
  a %= 360;
  return a < 0 ? a + 360 : a;
}

export function wrap180(a) {
  a = wrap360(a);
  return a > 180 ? a - 360 : a;
}

export function storageGet(key, dflt) {
  try {
    const s = localStorage.getItem(key);
    return s == null ? dflt : JSON.parse(s);
  } catch {
    return dflt;
  }
}

export function storageSet(key, value) {
  try {
    localStorage.setItem(key, JSON.stringify(value));
  } catch {
    /* storage unavailable: ignore */
  }
}

/** True when keyboard focus is in a text-entry control (letters must not fly the aircraft). */
export function isTyping(target) {
  if (!target || !target.tagName) return false;
  const t = target.tagName;
  if (t === 'TEXTAREA' || t === 'SELECT' || target.isContentEditable) return true;
  if (t === 'INPUT') {
    const ty = (target.type || 'text').toLowerCase();
    return !['range', 'checkbox', 'radio', 'button', 'submit'].includes(ty);
  }
  return false;
}

/** Report a runtime error once per message in the on-page error toast. */
const reported = new Set();
export function reportError(where, err) {
  const msg = `${where}: ${(err && err.message) || err}`;
  if (reported.has(msg)) return;
  reported.add(msg);
  console.error(where, err);
  if (window.__gsError) window.__gsError(msg);
}

/**
 * Canvas with device-pixel-ratio aware sizing. Size comes from a ResizeObserver so drawing
 * code never forces a layout read.
 */
/**
 * A display without electrical power (signal elec.c_<key> is 0, sim/elec.c): black, with its name.
 * Returns true when it drew that, false when the display is powered or the simulator sends no
 * such signal.
 */
export function displayOff(ctx, w, hgt, store, key, name) {
  if (store.get('elec.c_' + key) !== 0) return false;
  ctx.fillStyle = '#000';
  ctx.fillRect(0, 0, w, hgt);
  ctx.fillStyle = '#39424a';
  ctx.font = `bold ${Math.max(10, Math.round(Math.min(w, hgt) / 16))}px ${MONO}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(name + ': NO POWER', w / 2, hgt / 2);
  return true;
}

export class CanvasBox {
  constructor(canvas, maxDpr = 2) {
    this.c = canvas;
    this.ctx = canvas.getContext('2d');
    this.w = 0;
    this.h = 0;
    this.dpr = 1;
    this.maxDpr = maxDpr;
    this.pending = null;
    this.changed = true;
    if (typeof ResizeObserver !== 'undefined') {
      new ResizeObserver((entries) => {
        const r = entries[entries.length - 1].contentRect;
        this.pending = [r.width, r.height];
      }).observe(canvas);
    } else {
      this.pending = [canvas.clientWidth, canvas.clientHeight];
    }
  }

  /** Apply any pending resize and set the transform. Returns false when there is nothing to draw on. */
  begin() {
    if (this.pending) {
      const [w, hgt] = this.pending;
      this.pending = null;
      this.dpr = Math.min(this.maxDpr, window.devicePixelRatio || 1);
      this.w = Math.floor(w);
      this.h = Math.floor(hgt);
      this.c.width = Math.max(1, Math.round(this.w * this.dpr));
      this.c.height = Math.max(1, Math.round(this.h * this.dpr));
      this.changed = true;
    }
    if (this.w < 2 || this.h < 2) return false;
    this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
    return true;
  }
}
