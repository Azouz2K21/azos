// Elevation from AWS Terrain Tiles (terrarium PNG, open data): download in a worker, a cache of
// decoded tiles, bilinear sampling, and the ground height under any point for the camera, the
// shadow and the origin picker. One shared instance (sharedElevation) serves every module.
//
// Failures are reported, never hidden: a tile that cannot be fetched falls back to the next
// coarser zoom, a warning goes to the console (rate-limited) and, when tiles keep failing, a
// status message to the 3D view and the WORLD card.

import * as C from './world_config.js';
import { lonToX, latToY, tileKey, tileUrl } from './tilemath.js';
import { decodeTerrarium } from './terrarium.js';
import { report } from './world_settings.js';

/** Bilinear height (m above MSL) of a decoded tile at global X, Y (edge-clamped). */
export function sampleTile(t, X, Y) {
  const n = 2 ** t.z;
  const W = t.w;
  const H = t.h;
  let px = (X * n - t.x) * W - 0.5;
  let py = (Y * n - t.y) * H - 0.5;
  px = px < 0 ? 0 : px > W - 1 ? W - 1 : px;
  py = py < 0 ? 0 : py > H - 1 ? H - 1 : py;
  const x0 = Math.min(Math.floor(px), W - 2);
  const y0 = Math.min(Math.floor(py), H - 2);
  const fx = px - x0;
  const fy = py - y0;
  const d = t.data;
  const i = y0 * W + x0;
  return (1 - fy) * ((1 - fx) * d[i] + fx * d[i + 1]) + fy * ((1 - fx) * d[i + W] + fx * d[i + W + 1]);
}

export class Elevation {
  constructor() {
    this.cache = new Map(); // key -> { z, x, y, w, h, data } (most recently used last)
    this.failed = new Map(); // key -> time after which it may be retried, ms
    this.pending = new Map(); // key -> Promise<tile | null>
    this.queue = []; // [{ z, x, y, key, resolve }]
    this.active = 0;
    this.jobs = new Map();
    this.jobId = 0;
    this.fails = 0; // in a row
    this.failCount = 0; // since the last warning
    this.lastWarn = 0;
    this.worker = null;
    try {
      this.worker = new Worker(new URL('./elevation_worker.js', import.meta.url), { type: 'module' });
      this.worker.onmessage = (ev) => this._done(ev.data);
      this.worker.onerror = (ev) => {
        console.warn('world: elevation worker failed, decoding on the main thread:', ev.message || ev);
        this.worker = null;
        for (const [id, job] of this.jobs) this._fetchMain(id, job.url);
      };
    } catch (err) {
      console.warn('world: no elevation worker, decoding on the main thread:', (err && err.message) || err);
      this.worker = null;
    }
  }

  /** Decoded tile (z, x, y) when cached, else null. */
  cached(z, x, y) {
    const k = tileKey(z, x, y);
    const t = this.cache.get(k);
    if (t) {
      this.cache.delete(k);
      this.cache.set(k, t);
    }
    return t || null;
  }

  /** Tile (z, x, y): resolves to the decoded tile, or null when it cannot be had. */
  tile(z, x, y) {
    const key = tileKey(z, x, y);
    const t = this.cached(z, x, y);
    if (t) return Promise.resolve(t);
    if (this.pending.has(key)) return this.pending.get(key);
    const until = this.failed.get(key);
    if (until && performance.now() < until) return Promise.resolve(null);
    const p = new Promise((resolve) => {
      this.queue.push({ z, x, y, key, resolve });
      this._pump();
    });
    this.pending.set(key, p);
    return p;
  }

  /** Tile (z, x, y), or the nearest coarser tile that can be had (null when none). */
  async tileOrCoarser(z, x, y) {
    for (let zz = z; zz >= C.ELEVATION_MIN_ZOOM; zz--) {
      const s = z - zz;
      const t = await this.tile(zz, x >> s, y >> s);
      if (t) return t;
    }
    return null;
  }

  /** Height above MSL at (lat, lon) from the finest cached tile, or NaN when none is cached. */
  heightCached(lat, lon) {
    const X = lonToX(lon);
    const Y = latToY(lat);
    for (let z = C.ELEVATION_MAX_ZOOM; z >= C.ELEVATION_MIN_ZOOM; z--) {
      const n = 2 ** z;
      const t = this.cache.get(tileKey(z, Math.floor(X * n), Math.floor(Y * n)));
      if (t) return sampleTile(t, X, Y);
    }
    return NaN;
  }

  /** Height above MSL at (lat, lon) at zoom z (or coarser when that fails); NaN when none. */
  async height(lat, lon, z) {
    const X = lonToX(lon);
    const Y = latToY(lat);
    const n = 2 ** z;
    const t = await this.tileOrCoarser(z, Math.floor(X * n), Math.floor(Y * n));
    return t ? sampleTile(t, X, Y) : NaN;
  }

  /** Make sure the tile under (lat, lon) at zoom z is loaded or loading. */
  want(lat, lon, z) {
    const n = 2 ** z;
    const x = Math.floor(lonToX(lon) * n);
    const y = Math.floor(latToY(lat) * n);
    const k = tileKey(z, x, y);
    if (!this.cache.has(k) && !this.pending.has(k)) this.tile(z, x, y);
  }

  _pump() {
    while (this.active < C.MAX_ELEVATION_REQUESTS && this.queue.length) {
      const q = this.queue.pop(); // newest first: the most recent need is the most relevant
      const id = ++this.jobId;
      const url = tileUrl(C.ELEVATION_URL, q.z, q.x, q.y);
      this.jobs.set(id, { ...q, url });
      this.active++;
      if (this.worker) this.worker.postMessage({ id, url });
      else this._fetchMain(id, url);
    }
  }

  async _fetchMain(id, url) {
    try {
      const r = await fetch(url, { mode: 'cors', credentials: 'omit', referrerPolicy: 'no-referrer' });
      if (!r.ok) {
        this._done({ id, ok: false, status: r.status, error: `HTTP ${r.status}` });
        return;
      }
      const t = await decodeTerrarium(await r.blob());
      this._done({ id, ok: true, status: r.status, ...t });
    } catch (err) {
      this._done({ id, ok: false, status: 0, error: String((err && err.message) || err) });
    }
  }

  _done(m) {
    const job = this.jobs.get(m.id);
    if (!job) return;
    this.jobs.delete(m.id);
    this.active--;
    this.pending.delete(job.key);
    if (m.ok) {
      const t = { z: job.z, x: job.x, y: job.y, w: m.w, h: m.h, data: m.data };
      this.cache.set(job.key, t);
      while (this.cache.size > C.ELEVATION_CACHE_TILES) this.cache.delete(this.cache.keys().next().value);
      if (this.fails >= C.FAILS_BEFORE_OFFLINE) report('elevation', null);
      this.fails = 0;
      job.resolve(t);
    } else {
      this.failed.set(job.key, performance.now() + C.RETRY_AFTER_MS);
      this.fails++;
      this.failCount++;
      const now = performance.now();
      if (now - this.lastWarn > C.WARN_INTERVAL_MS) {
        console.warn(`world: ${this.failCount} elevation tile(s) failed (last ${job.key}: ${m.error}); using coarser elevation`);
        this.lastWarn = now;
        this.failCount = 0;
      }
      if (this.fails >= C.FAILS_BEFORE_OFFLINE) {
        report('elevation', 'error', `Elevation tiles unreachable (${m.error}): ground shown flat where missing`);
      }
      job.resolve(null);
    }
    this._pump();
  }

  dispose() {
    if (this.worker) this.worker.terminate();
    this.worker = null;
    this.cache.clear();
  }
}

let shared = null;

/** The elevation source shared by the worlds and the origin picker. */
export function sharedElevation() {
  if (!shared) shared = new Elevation();
  return shared;
}
