// Strip charts over the store's ring buffer: signal monitor (4 stacked charts), values table,
// and the lane-voting chart used on the FCS panel.

import { CanvasBox, h, isNum, fmtAuto, fmtTime, MONO, COL, setText, storageGet, storageSet } from './util.js';

const PALETTE = ['#3ee45e', '#3ad7f5', '#ffb526', '#ff6b9a', '#b48cff', '#f1f5f7', '#ff8a3d', '#9be05a'];
const WINDOWS = [10, 30, 60, 120];
const PAD_L = 48;
const PAD_R = 6;

function niceStep(span, n) {
  const raw = span / n;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const f = raw / p;
  return (f < 1.5 ? 1 : f < 3 ? 2 : f < 7 ? 5 : 10) * p;
}

function tickLabel(v, step) {
  const dp = Math.max(0, Math.min(6, -Math.floor(Math.log10(step) + 1e-9)));
  const s = v.toFixed(dp);
  return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;
}

export class StripChart {
  constructor(store, canvas, opts = {}) {
    this.store = store;
    this.box = new CanvasBox(canvas);
    this.series = []; // {name, color, width}
    this.auto = true;
    this.lo = -1;
    this.hi = 1;
    this.timeLabels = opts.timeLabels !== false;
    this.minSpan = opts.minSpan || 0;
    this.geom = null;
  }

  add(name) {
    if (this.series.some((s) => s.name === name)) return false;
    const used = new Set(this.series.map((s) => s.color));
    const color = PALETTE.find((c) => !used.has(c)) || PALETTE[this.series.length % PALETTE.length];
    this.series.push({ name, color });
    return true;
  }

  remove(name) {
    this.series = this.series.filter((s) => s.name !== name);
  }

  draw(tEnd, win, hoverT) {
    const b = this.box;
    if (!b.begin()) return;
    b.changed = false;
    const ctx = b.ctx;
    const W = b.w;
    const H = b.h;
    const S = this.store;
    const padT = 4;
    const padB = this.timeLabels ? 15 : 4;
    const pw = W - PAD_L - PAD_R;
    const ph = H - padT - padB;
    ctx.fillStyle = '#03060a';
    ctx.fillRect(0, 0, W, H);
    if (pw < 10 || ph < 10) return;
    const t1 = isNum(tEnd) ? tEnd : 0;
    const t0 = t1 - win;
    this.geom = { x0: PAD_L, pw, t0, t1 };

    const idx = this.series.map((s) => S.idx.get(s.name));
    const k0 = S.count ? Math.max(0, S.lowerBound(t0) - 1) : 0;
    const k1 = S.count ? Math.min(S.count, S.upperBound(t1) + 1) : 0;
    const o = S.oldest();
    const cap = S.cap;

    // y range
    if (this.auto) {
      let mn = Infinity;
      let mx = -Infinity;
      for (const i of idx) {
        if (i === undefined) continue;
        const d = S.data[i];
        for (let k = k0; k < k1; k++) {
          const v = d[(o + k) % cap];
          if (v < mn) mn = v;
          if (v > mx) mx = v;
        }
      }
      if (mn <= mx) {
        let span = mx - mn;
        const mid = (mx + mn) / 2;
        if (span === 0) span = Math.max(this.minSpan, Math.abs(mid) * 0.1, 1); // constant signal
        span = Math.max(span, this.minSpan, Math.abs(mid) * 1e-4, 1e-6);
        this.lo = mid - span * 0.56;
        this.hi = mid + span * 0.56;
      }
    }
    const lo = this.lo;
    const hi = this.hi;
    const yOf = (v) => padT + ((hi - v) / (hi - lo)) * ph;

    // enum labels when every series is the same enum
    const sig0 = idx[0] !== undefined ? S.signals[idx[0]] : null;
    const enumLabels = sig0 && sig0.enum && idx.every((i) => i !== undefined && S.signals[i].enum === sig0.enum) ? sig0.enum : null;

    // grid
    ctx.strokeStyle = COL.grid;
    ctx.lineWidth = 1;
    ctx.font = `10px ${MONO}`;
    ctx.fillStyle = COL.dim;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.beginPath();
    if (enumLabels && hi - lo <= 16) {
      for (let v = Math.ceil(lo); v <= hi; v++) {
        const y = Math.round(yOf(v)) + 0.5;
        ctx.moveTo(PAD_L, y);
        ctx.lineTo(PAD_L + pw, y);
        const lab = enumLabels[v] !== undefined ? enumLabels[v] : String(v);
        ctx.fillText(lab.length > 7 ? lab.slice(0, 7) : lab, PAD_L - 4, y);
      }
    } else {
      const step = niceStep(hi - lo, Math.max(2, Math.floor(ph / 26)));
      for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) {
        const y = Math.round(yOf(v)) + 0.5;
        ctx.moveTo(PAD_L, y);
        ctx.lineTo(PAD_L + pw, y);
        ctx.fillText(tickLabel(v, step), PAD_L - 4, y);
      }
    }
    const tstep = win <= 10 ? 2 : win <= 30 ? 5 : win <= 60 ? 10 : 20;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    for (let s = 0; s <= win + 1e-6; s += tstep) {
      const x = Math.round(PAD_L + pw - (s / win) * pw) + 0.5;
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + ph);
      if (this.timeLabels) ctx.fillText(s === 0 ? 'now' : `-${s}s`, Math.min(x, W - 14), H - 3);
    }
    ctx.stroke();
    ctx.strokeStyle = '#22323e';
    ctx.strokeRect(PAD_L + 0.5, padT + 0.5, pw - 1, ph - 1);

    // series
    ctx.save();
    ctx.beginPath();
    ctx.rect(PAD_L, padT, pw, ph);
    ctx.clip();
    const sx = pw / win;
    const tb = S.tbuf;
    this.series.forEach((s, j) => {
      const i = idx[j];
      if (i === undefined) return;
      const d = S.data[i];
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width || 1.3;
      ctx.beginPath();
      const n = k1 - k0;
      if (n <= pw * 2) {
        let pen = false;
        for (let k = k0; k < k1; k++) {
          const p = (o + k) % cap;
          const v = d[p];
          if (v !== v) {
            pen = false;
            continue;
          }
          const x = PAD_L + (tb[p] - t0) * sx;
          const y = yOf(v);
          if (pen) ctx.lineTo(x, y);
          else {
            ctx.moveTo(x, y);
            pen = true;
          }
        }
      } else {
        // min/max per pixel column
        let col = null;
        let mn = 0;
        let mx = 0;
        let first = 0;
        let last = 0;
        let pen = false;
        const flush = () => {
          if (col === null) return;
          const x = col + 0.5;
          if (pen) ctx.lineTo(x, yOf(first));
          else {
            ctx.moveTo(x, yOf(first));
            pen = true;
          }
          ctx.lineTo(x, yOf(mx));
          ctx.lineTo(x, yOf(mn));
          ctx.lineTo(x, yOf(last));
        };
        for (let k = k0; k < k1; k++) {
          const p = (o + k) % cap;
          const v = d[p];
          if (v !== v) {
            flush();
            col = null;
            pen = false;
            continue;
          }
          const c = Math.floor(PAD_L + (tb[p] - t0) * sx);
          if (c !== col) {
            flush();
            col = c;
            mn = mx = first = last = v;
          } else {
            if (v < mn) mn = v;
            if (v > mx) mx = v;
            last = v;
          }
        }
        flush();
      }
      ctx.stroke();
    });
    ctx.restore();

    if (hoverT !== null && hoverT !== undefined && hoverT >= t0 && hoverT <= t1) {
      const x = Math.round(PAD_L + (hoverT - t0) * sx) + 0.5;
      ctx.strokeStyle = 'rgba(255,255,255,0.55)';
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + ph);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    if (!S.count || !this.series.length) {
      ctx.fillStyle = COL.dim;
      ctx.font = `11px ${MONO}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      if (!S.count && this.series.length) ctx.fillText('no data', PAD_L + pw / 2, padT + ph / 2);
    }
  }
}

// ------------------------------------------------------------------------------------------------

const DEFAULT_CHARTS = [
  ['sim.alt', 'fcs.cmd_alt'],
  ['sim.theta', 'fcs.cmd_theta', 'sim.phi', 'fcs.cmd_phi'],
  ['sim.nr', 'sim.eng1_tq', 'sim.eng2_tq'],
  ['fcs.pilot_lon', 'fcs.pilot_lat', 'fcs.pilot_coll', 'fcs.pilot_ped'],
];

/** Signal monitor: searchable grouped signal list, up to 4 stacked strip charts, CSV export. */
export class SignalMonitor {
  constructor(pane, store) {
    this.store = store;
    this.visible = false;
    this.win = WINDOWS.includes(storageGet('azos.gs.win', 30)) ? storageGet('azos.gs.win', 30) : 30;
    this.frozen = false;
    this.freezeT = NaN;
    this.hoverT = null;
    this.active = 0;
    this.lastSeq = -1;
    this.lastLegend = 0;
    this.lastList = 0;
    this.needDraw = true;
    this.rows = [];

    // left: search + list
    this.search = h('input', { type: 'search', placeholder: 'Filter signals (name or group)…', spellcheck: 'false' });
    this.search.addEventListener('input', () => this._filter());
    this.hint = h('div', { class: 'hint' });
    this.list = h('div', { class: 'sig-list' });
    const left = h('div', { class: 'sig-left' }, this.search, this.hint, this.list);

    // toolbar
    this.winBtns = {};
    const winSeg = h('div', { class: 'seg' });
    for (const w of WINDOWS) {
      const bt = h('button', { class: 'btn sm', onclick: () => this.setWindow(w) }, `${w} s`);
      this.winBtns[w] = bt;
      winSeg.append(bt);
    }
    this.freezeBtn = h('button', { class: 'btn sm', onclick: () => this.toggleFreeze(), title: 'Freeze the display (data keeps recording)' }, 'FREEZE');
    this.hoverLbl = h('span', { class: 'mono dim' });
    const toolbar = h('div', { class: 'sig-toolbar' },
      h('span', { class: 'lbl' }, 'WINDOW'), winSeg, this.freezeBtn,
      h('button', { class: 'btn sm', onclick: () => this.exportCsv(), title: 'Download the buffered history of every charted signal' }, 'CSV EXPORT'),
      h('button', { class: 'btn sm', onclick: () => this.clearAll() }, 'CLEAR CHARTS'),
      h('button', { class: 'btn sm', onclick: () => this.resetDefault() }, 'DEFAULTS'),
      this.hoverLbl);

    // charts
    const chartsEl = h('div', { class: 'charts' });
    const saved = storageGet('azos.gs.charts', null);
    const config = Array.isArray(saved) && saved.length === 4 ? saved : DEFAULT_CHARTS;
    this.charts = [0, 1, 2, 3].map((n) => {
      const canvas = h('canvas');
      const legend = h('div', { class: 'legend' });
      const autoBtn = h('button', { class: 'btn sm on', title: 'Autoscale the y axis (off = hold current scale)' }, 'AUTO');
      const el = h('div', { class: 'chart' }, canvas, legend,
        h('div', { class: 'ctl' }, h('span', { class: 'num' }, `#${n + 1}`), autoBtn,
          h('button', { class: 'btn sm', title: 'Remove all signals from this chart', onclick: (e) => { e.stopPropagation(); this.clearChart(n); } }, 'CLR')));
      const chart = new StripChart(store, canvas, { timeLabels: n === 3 });
      for (const name of config[n] || []) chart.add(String(name));
      autoBtn.addEventListener('click', (e) => {
        e.stopPropagation();
        chart.auto = !chart.auto;
        autoBtn.classList.toggle('on', chart.auto);
        this.needDraw = true;
      });
      el.addEventListener('mousedown', () => this.setActive(n));
      canvas.addEventListener('mousemove', (e) => this._hover(chart, e));
      canvas.addEventListener('mouseleave', () => {
        this.hoverT = null;
        this.needDraw = true;
        this.lastLegend = 0;
      });
      chartsEl.append(el);
      return { el, legend, chart, chips: [] };
    });
    const right = h('div', { class: 'sig-right' }, toolbar, chartsEl);
    pane.append(h('div', { class: 'sig-pane' }, left, right));

    this.setWindow(this.win);
    this.setActive(0);
    this.charts.forEach((c, n) => this._legend(n));
    store.on('schema', () => this._buildList());
    store.on('timejump', () => {
      this.needDraw = true;
    });
  }

  setWindow(w) {
    this.win = w;
    for (const k in this.winBtns) this.winBtns[k].classList.toggle('on', Number(k) === w);
    storageSet('azos.gs.win', w);
    this.needDraw = true;
  }

  setActive(n) {
    this.active = n;
    this.charts.forEach((c, i) => c.el.classList.toggle('active', i === n));
    setText(this.hint, `Click a signal to add it to chart #${n + 1} (click a chart to select it).`);
  }

  toggleFreeze() {
    this.frozen = !this.frozen;
    this.freezeT = this.store.simT;
    this.freezeBtn.classList.toggle('on-amber', this.frozen);
    this.freezeBtn.textContent = this.frozen ? 'FROZEN' : 'FREEZE';
    this.needDraw = true;
  }

  add(name) {
    const c = this.charts[this.active];
    if (c.chart.series.length >= 8) return;
    if (c.chart.add(name)) this._changed(this.active);
  }

  removeFrom(n, name) {
    this.charts[n].chart.remove(name);
    this._changed(n);
  }

  clearChart(n) {
    this.charts[n].chart.series = [];
    this._changed(n);
  }

  clearAll() {
    for (let n = 0; n < 4; n++) this.charts[n].chart.series = [];
    this.charts.forEach((c, n) => this._legend(n));
    this._save();
    this._markRows();
    this.needDraw = true;
  }

  resetDefault() {
    this.charts.forEach((c, n) => {
      c.chart.series = [];
      for (const name of DEFAULT_CHARTS[n]) c.chart.add(name);
      this._legend(n);
    });
    this._save();
    this._markRows();
    this.needDraw = true;
  }

  _changed(n) {
    this._legend(n);
    this._save();
    this._markRows();
    this.needDraw = true;
  }

  _save() {
    storageSet('azos.gs.charts', this.charts.map((c) => c.chart.series.map((s) => s.name)));
  }

  _hover(chart, e) {
    const g = chart.geom;
    if (!g) return;
    const r = e.currentTarget.getBoundingClientRect();
    const x = e.clientX - r.left;
    const t = g.t0 + ((x - g.x0) / g.pw) * (g.t1 - g.t0);
    this.hoverT = t >= g.t0 && t <= g.t1 ? t : null;
    this.needDraw = true;
    this.lastLegend = 0;
  }

  _legend(n) {
    const c = this.charts[n];
    const S = this.store;
    c.legend.textContent = '';
    c.chips = c.chart.series.map((s) => {
      const val = h('span', { class: 'cv' }, '---');
      const i = S.idx.get(s.name);
      const unit = i !== undefined ? S.signals[i].unit : '';
      const chip = h('span', { class: 'chip' + (i === undefined && S.signals.length ? ' na' : ''), title: s.name },
        h('i', { style: `background:${s.color}` }), s.name, val, unit ? h('span', { class: 'cu' }, unit) : null,
        h('b', { title: 'Remove', onclick: (e) => { e.stopPropagation(); this.removeFrom(n, s.name); } }, '×'));
      c.legend.append(chip);
      return { name: s.name, val };
    });
    c.el.querySelector('.empty-hint')?.remove();
    if (!c.chart.series.length) c.el.append(h('div', { class: 'empty-hint' }, `chart #${n + 1}: empty`));
  }

  _buildList() {
    const S = this.store;
    this.list.textContent = '';
    this.rows = [];
    this.groupEls = [];
    for (const g of S.groups) {
      const rowsEl = h('div', { class: 'sg-rows' });
      const head = h('div', { class: 'sg-head' }, g);
      const grp = h('div', { class: 'sig-group' }, head, rowsEl);
      head.addEventListener('click', () => grp.classList.toggle('collapsed'));
      for (const s of S.signals) {
        if (s.group !== g) continue;
        const sw = h('span', { class: 'sw' });
        const vl = h('span', { class: 'vl' }, '---');
        const row = h('div', { class: 'sig-row', title: `${s.name}${s.unit ? ' [' + s.unit + ']' : ''}${s.enum ? ' enum: ' + s.enum.join(', ') : ''}` },
          sw, h('span', { class: 'nm' }, s.name), vl, h('span', { class: 'un' }, s.unit));
        row.addEventListener('click', () => this.add(s.name));
        rowsEl.append(row);
        this.rows.push({ s, row, sw, vl, grp });
      }
      this.groupEls.push(grp);
      this.list.append(grp);
    }
    this._filter();
    this._markRows();
    this.charts.forEach((c, n) => this._legend(n));
    this.needDraw = true;
  }

  _filter() {
    const q = this.search.value.trim().toLowerCase();
    const visibleGroups = new Set();
    for (const r of this.rows) {
      const show = !q || r.s.name.toLowerCase().includes(q) || r.s.group.toLowerCase().includes(q);
      r.row.classList.toggle('hidden', !show);
      if (show) visibleGroups.add(r.grp);
    }
    for (const g of this.groupEls || []) {
      g.classList.toggle('hidden', !visibleGroups.has(g));
      if (q) g.classList.remove('collapsed');
    }
  }

  _markRows() {
    const colorOf = new Map();
    for (const c of this.charts) for (const s of c.chart.series) if (!colorOf.has(s.name)) colorOf.set(s.name, s.color);
    for (const r of this.rows) r.sw.style.background = colorOf.get(r.s.name) || 'transparent';
  }

  draw(now) {
    if (!this.visible) return;
    const S = this.store;
    const tEnd = this.frozen ? this.freezeT : S.simT;
    const fresh = S.frameSeq !== this.lastSeq;
    const resized = this.charts.some((c) => c.chart.box.pending);
    if ((fresh && !this.frozen) || this.needDraw || resized) {
      this.lastSeq = S.frameSeq;
      this.needDraw = false;
      for (const c of this.charts) c.chart.draw(tEnd, this.win, this.hoverT);
    }
    if (now - this.lastLegend > 100) {
      this.lastLegend = now;
      const ht = this.hoverT;
      for (const c of this.charts) {
        for (const chip of c.chips) {
          const i = S.idx.get(chip.name);
          if (i === undefined) {
            setText(chip.val, 'n/a');
            continue;
          }
          const v = ht !== null ? S.valueAt(i, ht) : this.frozen ? S.valueAt(i, this.freezeT) : S.latest[i];
          setText(chip.val, S.text(i, v));
        }
      }
      setText(this.hoverLbl, ht !== null ? `cursor t = ${fmtTime(ht)} (${(ht - tEnd).toFixed(2)} s)` : '');
    }
    if (now - this.lastList > 250) {
      this.lastList = now;
      for (const r of this.rows) {
        if (r.row.classList.contains('hidden') || r.grp.classList.contains('collapsed')) continue;
        setText(r.vl, S.text(r.s.i, S.latest[r.s.i]));
      }
    }
  }

  exportCsv() {
    const S = this.store;
    const names = [...new Set(this.charts.flatMap((c) => c.chart.series.map((s) => s.name)))].filter((n) => S.idx.has(n));
    if (!names.length || !S.count) {
      setText(this.hoverLbl, !names.length ? 'CSV: no charted signals' : 'CSV: no data yet');
      return;
    }
    const idx = names.map((n) => S.idx.get(n));
    const head = ['t [s]'].concat(names.map((n) => {
      const u = S.signals[S.idx.get(n)].unit;
      return u ? `${n} [${u}]` : n;
    }));
    const lines = [head.join(',')];
    const o = S.oldest();
    for (let k = 0; k < S.count; k++) {
      const p = (o + k) % S.cap;
      let row = S.tbuf[p].toFixed(3);
      for (const i of idx) {
        const v = S.data[i][p];
        row += ',' + (v === v ? String(+v.toPrecision(7)) : '');
      }
      lines.push(row);
    }
    const blob = new Blob([lines.join('\n') + '\n'], { type: 'text/csv' });
    const url = URL.createObjectURL(blob);
    const a = h('a', { href: url, download: `azos_signals_t${Math.round(S.simT)}.csv` });
    document.body.append(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
    setText(this.hoverLbl, `CSV: ${S.count} rows × ${names.length} signals`);
  }
}

// ------------------------------------------------------------------------------------------------

/** Compact, filterable table of every current value. */
export class ValuesTable {
  constructor(pane, store) {
    this.store = store;
    this.visible = false;
    this.last = 0;
    this.rows = [];
    this.filter = h('input', { type: 'search', placeholder: 'Filter…', spellcheck: 'false', style: 'width:260px' });
    this.filter.addEventListener('input', () => this._apply());
    this.count = h('span', { class: 'hint' });
    this.body = h('div', { class: 'vt' });
    pane.append(h('div', { class: 'vt-tools' }, this.filter, this.count), this.body);
    store.on('schema', () => this._build());
  }

  _build() {
    const S = this.store;
    this.body.textContent = '';
    this.rows = [];
    this.groups = [];
    for (const g of S.groups) {
      const ge = h('div', { class: 'vg' }, h('div', { class: 'vg-h' }, g));
      for (const s of S.signals) {
        if (s.group !== g) continue;
        const v = h('span', { class: 'v' }, '---');
        const r = h('div', { class: 'vr' }, h('span', { class: 'n', title: s.name }, s.name), v, h('span', { class: 'u' }, s.unit));
        ge.append(r);
        this.rows.push({ s, r, v, ge });
      }
      this.groups.push(ge);
      this.body.append(ge);
    }
    this._apply();
  }

  _apply() {
    const q = this.filter.value.trim().toLowerCase();
    const vis = new Set();
    let n = 0;
    for (const x of this.rows) {
      const show = !q || x.s.name.toLowerCase().includes(q) || x.s.group.toLowerCase().includes(q);
      x.r.classList.toggle('hidden', !show);
      if (show) {
        vis.add(x.ge);
        n++;
      }
    }
    for (const g of this.groups || []) g.classList.toggle('hidden', !vis.has(g));
    setText(this.count, `${n} / ${this.rows.length} signals`);
    this.last = 0;
  }

  tick(now) {
    if (!this.visible || now - this.last < 200) return;
    this.last = now;
    const S = this.store;
    for (const x of this.rows) {
      if (x.r.classList.contains('hidden')) continue;
      setText(x.v, S.text(x.s.i, S.latest[x.s.i]));
    }
  }
}

// ------------------------------------------------------------------------------------------------

const VOTE_COLORS = { voted: '#f1f5f7', A: COL.green, B: COL.cyan, C: COL.amber };

/** Lane servo commands against the voted command, so voting and miscompares are visible. */
export class VotingChart {
  constructor(root, store) {
    this.store = store;
    this.visible = false;
    this.lastSeq = -1;
    this.lastLeg = 0;
    this.chanSel = h('select', null, ...['fwd', 'left', 'right', 'tail'].map((c) => h('option', { value: c }, c)));
    this.chanSel.addEventListener('change', () => this.setChannel(this.chanSel.value));
    this.vals = {};
    const leg = h('div', { class: 'vote-legend' });
    for (const k of ['voted', 'A', 'B', 'C']) {
      this.vals[k] = h('span', { class: 'mono' }, '---');
      leg.append(h('span', null, h('i', { style: `background:${VOTE_COLORS[k]}` }), k === 'voted' ? 'VOTED ' : `LANE ${k} `, this.vals[k]));
    }
    const canvas = h('canvas');
    root.append(h('div', { class: 'row' }, h('label', null, 'SERVO'), this.chanSel, leg), h('div', { class: 'vote-wrap' }, canvas));
    this.chart = new StripChart(store, canvas, { timeLabels: true, minSpan: 0.02 });
    this.setChannel('fwd');
  }

  setChannel(ch) {
    this.ch = ch;
    this.chart.series = [
      { name: `fcs.servo_${ch}`, color: 'rgba(241,245,247,0.55)', width: 5 },
      { name: `laneA.servo_${ch}`, color: VOTE_COLORS.A, width: 1.3 },
      { name: `laneB.servo_${ch}`, color: VOTE_COLORS.B, width: 1.3 },
      { name: `laneC.servo_${ch}`, color: VOTE_COLORS.C, width: 1.3 },
    ];
    this.lastSeq = -1;
  }

  draw(now) {
    if (!this.visible) return;
    const S = this.store;
    if (S.frameSeq !== this.lastSeq || this.chart.box.pending) {
      this.lastSeq = S.frameSeq;
      this.chart.draw(S.simT, 10, null);
    }
    if (now - this.lastLeg > 200) {
      this.lastLeg = now;
      const fv = (n) => fmtAuto(S.get(n));
      setText(this.vals.voted, fv(`fcs.servo_${this.ch}`));
      for (const L of ['A', 'B', 'C']) setText(this.vals[L], fv(`lane${L}.servo_${this.ch}`));
    }
  }
}
