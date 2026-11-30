// Telemetry store: schema, latest values, ring-buffer history of every signal, status and events.

import { isNum, fmtAuto, reportError } from './util.js';

export class Emitter {
  constructor() {
    this._h = Object.create(null);
  }

  on(ev, fn) {
    (this._h[ev] || (this._h[ev] = [])).push(fn);
    return fn;
  }

  emit(ev, arg) {
    const list = this._h[ev];
    if (!list) return;
    for (let i = 0; i < list.length; i++) {
      try {
        list[i](arg);
      } catch (err) {
        reportError(`${ev} handler`, err);
      }
    }
  }
}

const MIN_HISTORY_S = 130; // keep at least this much history (120 s window + margin)
const MIN_CAPACITY = 8192; // samples; 273 s at 30 Hz

export class Store extends Emitter {
  constructor() {
    super();
    this.signals = []; // [{name, unit, group, enum, i}]
    this.idx = new Map(); // name -> index
    this.groups = []; // group names in schema order
    this.rate = 30;
    this.cap = MIN_CAPACITY;
    this.tbuf = new Float64Array(this.cap);
    this.data = [];
    this.head = 0;
    this.count = 0;
    this.latest = new Float64Array(0);
    this.simT = NaN;
    this.frameSeq = 0;
    this.lastFrameWall = 0;
    this.schemaSeq = 0;
    this.status = null;
    this.statusWall = 0;
    this.events = [];
  }

  // ----- incoming messages -----

  setSchema(msg) {
    const raw = Array.isArray(msg.signals) ? msg.signals : [];
    this.signals = raw.map((s, i) => ({
      name: String(s.name),
      unit: s.unit ? String(s.unit) : '',
      group: s.group ? String(s.group) : 'Other',
      enum: Array.isArray(s.enum) ? s.enum.map(String) : null,
      i,
    }));
    this.idx = new Map(this.signals.map((s) => [s.name, s.i]));
    this.groups = [...new Set(this.signals.map((s) => s.group))];
    this.rate = Number(msg.rate_hz) > 0 ? Number(msg.rate_hz) : 30;
    this.cap = Math.max(MIN_CAPACITY, Math.ceil(this.rate * MIN_HISTORY_S));
    this.tbuf = new Float64Array(this.cap);
    this.data = this.signals.map(() => new Float32Array(this.cap));
    this.latest = new Float64Array(this.signals.length).fill(NaN);
    this.clear();
    this.schemaSeq++;
    this.emit('schema', this);
  }

  clear() {
    this.head = 0;
    this.count = 0;
    this.simT = NaN;
    this.latest.fill(NaN);
  }

  pushFrame(msg) {
    const v = msg.v;
    const t = Number(msg.t);
    const n = this.signals.length;
    if (!n || !Array.isArray(v) || !isNum(t)) return;

    // Time went backwards (reset without a new schema): drop history.
    if (isNum(this.simT) && t < this.simT - 0.5) {
      this.clear();
      this.emit('timejump', t);
    }
    const m = Math.min(v.length, n);
    const L = this.latest;
    for (let i = 0; i < m; i++) {
      const x = v[i];
      L[i] = typeof x === 'number' ? x : x == null ? NaN : Number(x);
    }
    for (let i = m; i < n; i++) L[i] = NaN;

    // Same time stamp (simulation paused): update current values but do not grow history.
    if (!(isNum(this.simT) && t <= this.simT)) {
      const hd = this.head;
      this.tbuf[hd] = t;
      for (let i = 0; i < n; i++) this.data[i][hd] = L[i];
      this.head = (hd + 1) % this.cap;
      if (this.count < this.cap) this.count++;
      this.simT = t;
    }
    this.frameSeq++;
    this.lastFrameWall = performance.now();
    this.emit('frame', this);
  }

  setStatus(msg) {
    this.status = msg;
    this.statusWall = performance.now();
    this.emit('status', msg);
  }

  addEvent(msg) {
    this.events.push(msg);
    if (this.events.length > 1000) this.events.splice(0, this.events.length - 1000);
    this.emit('event', msg);
  }

  // ----- lookups -----

  has(name) {
    return this.idx.has(name);
  }

  get(name) {
    const i = this.idx.get(name);
    return i === undefined ? NaN : this.latest[i];
  }

  unit(name) {
    const i = this.idx.get(name);
    return i === undefined ? '' : this.signals[i].unit;
  }

  /** Enum label for the current value of an enum signal, or null. Labels always come from the schema. */
  label(name) {
    const i = this.idx.get(name);
    return i === undefined ? null : this.labelOf(i, this.latest[i]);
  }

  labelOf(i, x) {
    const s = this.signals[i];
    if (!s || !s.enum || !isNum(x)) return null;
    const k = Math.round(x);
    return k >= 0 && k < s.enum.length ? s.enum[k] : String(k);
  }

  /** Display text for value x of signal i (enum label or number). */
  text(i, x) {
    const l = this.labelOf(i, x);
    return l !== null ? l : fmtAuto(x);
  }

  get stale() {
    return !this.signals.length || performance.now() - this.lastFrameWall > 1500;
  }

  // ----- history access (logical index k: 0 = oldest sample) -----

  oldest() {
    return (this.head - this.count + this.cap) % this.cap;
  }

  /** First logical index with time >= t. */
  lowerBound(t) {
    const o = this.oldest();
    const cap = this.cap;
    let lo = 0;
    let hi = this.count;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.tbuf[(o + mid) % cap] < t) lo = mid + 1;
      else hi = mid;
    }
    return lo;
  }

  /** First logical index with time > t. */
  upperBound(t) {
    const o = this.oldest();
    const cap = this.cap;
    let lo = 0;
    let hi = this.count;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.tbuf[(o + mid) % cap] <= t) lo = mid + 1;
      else hi = mid;
    }
    return lo;
  }

  /** Value of signal i at the sample nearest to time t. */
  valueAt(i, t) {
    if (!this.count || i === undefined) return NaN;
    const o = this.oldest();
    const cap = this.cap;
    let k = this.lowerBound(t);
    if (k >= this.count) k = this.count - 1;
    if (k > 0) {
      const ta = this.tbuf[(o + k - 1) % cap];
      const tb = this.tbuf[(o + k) % cap];
      if (Math.abs(t - ta) < Math.abs(tb - t)) k--;
    }
    return this.data[i][(o + k) % cap];
  }
}
