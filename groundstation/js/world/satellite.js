// Satellite terrain: Esri World Imagery draped on AWS Terrain Tiles elevation, streamed as a
// quadtree of Web Mercator tiles around the camera.
//
//   * Level of detail by screen-space error: a tile is split while one imagery texel covers more
//     than SSE_THRESHOLD_PX on screen, down to the imagery's finest zoom; a tile is replaced by
//     its four children only when all four are ready, so there are never holes.
//   * Each tile is a TILE_SEGMENTS x TILE_SEGMENTS grid with skirts hanging from its edges to
//     hide cracks between neighbours of different detail.
//   * Vertices sit in the simulator's flat frame: (north, east) from geo.toLocal, height above the
//     origin's elevation, the same rule as the simulator's terrain grid (tools/build_terrain.py),
//     so the aircraft lands on the ground it is shown on. The curvature of distant ground and the
//     haze come from atmosphere.js.
//   * Downloads run in the background (imagery decoded by createImageBitmap, elevation in a
//     worker); meshes are built within a time budget per frame; least recently used tiles are
//     freed beyond MESH_CACHE_TILES.
//   * Root tiles at ROOT_ZOOM cover VIEW_RANGE_M around the camera: terrain to the horizon.

import * as THREE from '../../vendor/three.module.min.js';
import * as geo from '../geo.js';
import * as C from './world_config.js';
import { lonToX, latToY, xToLon, yToLat, tileKey, tileUrl } from './tilemath.js';
import { sampleTile } from './elevation.js';
import { seaFloor } from './terrarium.js';
import { report } from './world_settings.js';

const S = C.TILE_SEGMENTS;
const NV = (S + 1) * (S + 1); // grid vertices
const NE = 4 * (S + 1); // skirt vertices
const EQUATOR_M = 2 * Math.PI * 6378137; // Web Mercator world width at the equator, m

/** Triangle indices of a tile: the grid, then the four skirts. */
const INDEX = (() => {
  const idx = [];
  const v = (i, j) => j * (S + 1) + i;
  for (let j = 0; j < S; j++) {
    for (let i = 0; i < S; i++) {
      const a = v(i, j);
      const b = v(i + 1, j);
      const c = v(i, j + 1);
      const d = v(i + 1, j + 1);
      idx.push(a, c, b, b, c, d);
    }
  }
  const edges = edgeLists();
  for (let k = 0; k < 4; k++) {
    for (let m = 0; m < S; m++) {
      const e0 = edges[k][m];
      const e1 = edges[k][m + 1];
      const s0 = NV + k * (S + 1) + m;
      const s1 = s0 + 1;
      idx.push(e0, s0, e1, e1, s0, s1);
    }
  }
  return new Uint16Array(idx);
})();

/** Grid vertex indices along the north, east, south and west edges. */
function edgeLists() {
  const v = (i, j) => j * (S + 1) + i;
  const n = [];
  const e = [];
  const s = [];
  const w = [];
  for (let m = 0; m <= S; m++) {
    n.push(v(m, 0));
    e.push(v(S, m));
    s.push(v(S - m, S));
    w.push(v(0, S - m));
  }
  return [n, e, s, w];
}
const EDGES = edgeLists();

/** True on a software WebGL renderer (no GPU). */
function softwareRenderer(renderer) {
  try {
    const gl = renderer.getContext();
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const name = ext ? gl.getParameter(ext.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER);
    return C.SOFTWARE_RENDERER.test(String(name));
  } catch {
    return false;
  }
}

/** FNV-1a 32-bit hash of bytes. */
function fnv1a(bytes) {
  let h = 0x811c9dc5;
  for (let i = 0; i < bytes.length; i++) {
    h ^= bytes[i];
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h >>> 0;
}

class Tile {
  constructor(z, x, y, parent) {
    this.z = z;
    this.x = x;
    this.y = y;
    this.key = tileKey(z, x, y);
    this.parent = parent;
    this.children = null;
    this.state = 'new'; // new | loading | built | ready | failed
    this.retryAt = 0;
    this.mesh = null;
    this.texture = null; // owned
    this.leaf = false; // no finer imagery here
    this.used = 0;
    this.drawn = 0;
    this.wantedAt = 0;
    this.priority = 0;
    this.bbox = new THREE.Box3();
    this.width = 0;
    this.hmin = parent ? parent.hmin : 0;
    this.hmax = parent ? parent.hmax : 0;
  }
}

export class SatelliteTerrain {
  constructor({ scene, renderer, atmosphere, elevation }) {
    this.scene = scene;
    this.renderer = renderer;
    this.atmo = atmosphere;
    this.elev = elevation;
    this.group = new THREE.Group();
    this.group.name = 'satellite-terrain';
    scene.add(this.group);
    this.roots = new Map();
    this.tiles = new Map(); // every tile object by key
    this.frame = 0;
    this.loading = 0;
    this.buildQueue = [];
    this.wanted = [];
    this.frustum = new THREE.Frustum();
    this.m4 = new THREE.Matrix4();
    this.box = new THREE.Box3();
    this.ready = 0;
    this.imgFails = 0; // in a row
    this.imgFailCount = 0;
    this.lastWarn = 0;
    this.anisotropy = Math.min(softwareRenderer(renderer) ? C.ANISOTROPY_SOFTWARE : C.ANISOTROPY,
      renderer.capabilities.getMaxAnisotropy());
    this.originKey = '';
    this.disposed = false;
  }

  /** Tiles drawn in the last frame and downloads in progress (status line). */
  stats() {
    let drawn = 0;
    for (const t of this.tiles.values()) if (t.drawn === this.frame && t.mesh) drawn++;
    return { drawn, ready: this.ready, loading: this.loading, queued: this.buildQueue.length };
  }

  // ---------------------------------------------------------------- tile geometry helpers

  /** Scene position (three.js x, z) of global X, Y in the current origin frame. */
  _scenePos(X, Y) {
    const p = geo.toLocal(yToLat(Y), xToLon(X));
    return { x: p.e, z: -p.n };
  }

  /** Estimate a tile's box from its corners and edge midpoints (before it has heights). */
  _estimateBox(t) {
    const n = 2 ** t.z;
    let x0 = Infinity;
    let x1 = -Infinity;
    let z0 = Infinity;
    let z1 = -Infinity;
    for (const fy of [0, 0.5, 1]) {
      for (const fx of [0, 0.5, 1]) {
        const p = this._scenePos((t.x + fx) / n, (t.y + fy) / n);
        x0 = Math.min(x0, p.x);
        x1 = Math.max(x1, p.x);
        z0 = Math.min(z0, p.z);
        z1 = Math.max(z1, p.z);
      }
    }
    t.bbox.min.set(x0, t.hmin, z0);
    t.bbox.max.set(x1, t.hmax, z1);
    const latC = yToLat((t.y + 0.5) / n);
    t.width = (EQUATOR_M * Math.cos((latC * Math.PI) / 180)) / n;
  }

  _getTile(z, x, y, parent) {
    const n = 2 ** z;
    const xx = ((x % n) + n) % n;
    const key = tileKey(z, xx, y);
    let t = this.tiles.get(key);
    if (!t) {
      t = new Tile(z, xx, y, parent);
      this._estimateBox(t);
      this.tiles.set(key, t);
    }
    return t;
  }

  _children(t) {
    if (!t.children) {
      const z = t.z + 1;
      t.children = [
        this._getTile(z, 2 * t.x, 2 * t.y, t), this._getTile(z, 2 * t.x + 1, 2 * t.y, t),
        this._getTile(z, 2 * t.x, 2 * t.y + 1, t), this._getTile(z, 2 * t.x + 1, 2 * t.y + 1, t),
      ];
    }
    return t.children;
  }

  // ---------------------------------------------------------------- per frame

  update(camera) {
    if (this.disposed) return;
    const o = geo.getOrigin();
    const ok = `${o.lat},${o.lon},${o.elev}`;
    if (ok !== this.originKey) {
      this._clear();
      this.originKey = ok;
    }
    this.frame++;
    const cam = camera.position;
    camera.updateMatrixWorld();
    this.frustum.setFromProjectionMatrix(this.m4.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse));
    const hPx = this.renderer.domElement.clientHeight || 600;
    this.K = hPx / (2 * Math.tan((camera.fov * Math.PI) / 360));
    this.cam = cam;
    this.wanted.length = 0;

    // root tiles around the camera
    const g = geo.toGeo(-cam.z, cam.x);
    const lat = Math.max(-C.MAX_TILE_LAT, Math.min(C.MAX_TILE_LAT, g.lat));
    const n = 2 ** C.ROOT_ZOOM;
    const rootW = (EQUATOR_M * Math.cos((lat * Math.PI) / 180)) / n;
    const r = Math.ceil(C.VIEW_RANGE_M / rootW);
    const cx = Math.floor(lonToX(g.lon) * n);
    const cy = Math.floor(latToY(lat) * n);
    for (let ty = Math.max(0, cy - r); ty <= Math.min(n - 1, cy + r); ty++) {
      for (let tx = cx - r; tx <= cx + r; tx++) {
        const t = this._getTile(C.ROOT_ZOOM, tx, ty, null);
        if (t.bbox.distanceToPoint(cam) > C.VIEW_RANGE_M) continue;
        this.roots.set(t.key, t);
        t.used = this.frame;
        if (t.state === 'ready') this._select(t);
        else this._want(t, Infinity);
      }
    }

    // show what was selected
    for (const t of this.tiles.values()) {
      if (t.mesh) t.mesh.visible = t.drawn === this.frame;
    }

    this._startLoads();
    this._buildSome();
    this._evict();
  }

  _drop(d) {
    return (d * d) / (2 * C.EARTH_RADIUS_M);
  }

  _select(t) {
    t.used = this.frame;
    const d = t.bbox.distanceToPoint(this.cam);
    // the tile's box lowered by the curvature at its far side, for the view test
    this.box.copy(t.bbox);
    this.box.min.y -= this._drop(d + 1.5 * t.width);
    const inView = this.frustum.intersectsBox(this.box);
    if (!inView && d > C.PREFETCH_RADIUS_M) return; // out of sight: neither drawn nor refined
    const sse = ((t.width / C.TILE_PX) * this.K) / Math.max(d, 1);
    if (sse > C.SSE_THRESHOLD_PX && t.z < C.IMAGERY_MAX_ZOOM && !t.leaf) {
      const kids = this._children(t);
      let ready = 0;
      for (const k of kids) {
        k.used = this.frame;
        if (k.state === 'ready') ready++;
        else this._want(k, sse * (inView ? 1 : 0.25));
      }
      if (ready === 4) {
        for (const k of kids) this._select(k);
        return;
      }
    }
    if (inView) t.drawn = this.frame;
  }

  _want(t, priority) {
    if (t.state === 'loading' || t.state === 'built' || t.state === 'ready') return;
    if (t.state === 'failed' && performance.now() < t.retryAt) return;
    if (t.wantedAt === this.frame) {
      t.priority = Math.max(t.priority, priority);
      return;
    }
    t.wantedAt = this.frame;
    t.priority = priority;
    this.wanted.push(t);
  }

  _startLoads() {
    if (!this.wanted.length || this.loading >= C.MAX_IMAGERY_REQUESTS) return;
    this.wanted.sort((a, b) => b.priority - a.priority || a.z - b.z);
    for (const t of this.wanted) {
      if (this.loading >= C.MAX_IMAGERY_REQUESTS) break;
      this._load(t);
    }
  }

  async _load(t) {
    t.state = 'loading';
    this.loading++;
    const originKey = this.originKey;
    try {
      const ez = Math.max(C.ELEVATION_MIN_ZOOM, Math.min(C.ELEVATION_MAX_ZOOM, t.z - C.ELEVATION_ZOOM_OFFSET));
      const s = t.z - ez;
      const [img, elev] = await Promise.all([this._imagery(t), this.elev.tileOrCoarser(ez, t.x >> s, t.y >> s)]);
      if (this.disposed || originKey !== this.originKey || this.tiles.get(t.key) !== t) {
        if (img && img.texture) img.texture.dispose();
        return;
      }
      if (!elev) report('elevation', 'warn', `No elevation for tile ${t.key}: drawn flat`);
      this.buildQueue.push({ t, img, elev });
      t.state = 'built';
    } catch (err) {
      t.state = 'failed';
      t.retryAt = performance.now() + C.RETRY_AFTER_MS;
      this._imageryFailed(t, (err && err.message) || String(err));
    } finally {
      this.loading--;
    }
  }

  /** Imagery of a tile: { texture } of its own, or { missing: true } where Esri has none. */
  async _imagery(t) {
    const url = tileUrl(C.IMAGERY_URL, t.z, t.x, t.y);
    const r = await fetch(url, { mode: 'cors', credentials: 'omit', referrerPolicy: 'no-referrer' });
    if (!r.ok) throw new Error(`HTTP ${r.status} for imagery ${t.key}`);
    const blob = await r.blob();
    if (blob.size === C.IMAGERY_PLACEHOLDER_BYTES && fnv1a(new Uint8Array(await blob.arrayBuffer())) === C.IMAGERY_PLACEHOLDER_FNV) {
      return { missing: true };
    }
    const bmp = await createImageBitmap(blob);
    const tex = new THREE.Texture(bmp);
    tex.flipY = false;
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = this.anisotropy;
    tex.wrapS = tex.wrapT = THREE.ClampToEdgeWrapping;
    tex.needsUpdate = true;
    if (this.imgFails >= C.FAILS_BEFORE_OFFLINE) report('imagery', null);
    this.imgFails = 0;
    return { texture: tex };
  }

  _imageryFailed(t, why) {
    this.imgFails++;
    this.imgFailCount++;
    const now = performance.now();
    if (now - this.lastWarn > C.WARN_INTERVAL_MS) {
      console.warn(`world: ${this.imgFailCount} imagery tile(s) failed (last: ${why}); retrying in ${C.RETRY_AFTER_MS / 1000} s`);
      this.lastWarn = now;
      this.imgFailCount = 0;
    }
    if (this.imgFails >= C.FAILS_BEFORE_OFFLINE) {
      report('imagery', 'error', `Satellite imagery unreachable (${why}): check the internet connection`);
    }
  }

  _buildSome() {
    const t0 = performance.now();
    let n = 0;
    while (this.buildQueue.length && n < C.MAX_BUILDS_PER_FRAME && performance.now() - t0 < C.BUILD_BUDGET_MS) {
      const job = this.buildQueue.shift();
      if (this.tiles.get(job.t.key) !== job.t) {
        if (job.img && job.img.texture) job.img.texture.dispose();
        continue;
      }
      this._build(job.t, job.img, job.elev);
      n++;
    }
  }

  /** Imagery to drape on a tile: its own, or the nearest ancestor's (a part of it). */
  _texRef(t, img) {
    if (img && img.texture) {
      t.texture = img.texture;
      return { texture: img.texture, u0: 0, v0: 0, s: 1 };
    }
    t.leaf = true; // nothing finer here
    for (let a = t.parent; a; a = a.parent) {
      if (a.texture) {
        const dz = t.z - a.z;
        const s = 1 / 2 ** dz;
        return { texture: a.texture, u0: (t.x - a.x * 2 ** dz) * s, v0: (t.y - a.y * 2 ** dz) * s, s };
      }
    }
    return { texture: null, u0: 0, v0: 0, s: 1 };
  }

  _build(t, img, elev) {
    const o = geo.getOrigin();
    const floor = seaFloor(o.elev);
    const n = 2 ** t.z;
    const ref = this._texRef(t, img);
    const pos = new Float32Array((NV + NE) * 3);
    const uv = new Float32Array((NV + NE) * 2);
    const c = this._scenePos((t.x + 0.5) / n, (t.y + 0.5) / n);
    let hmin = Infinity;
    let hmax = -Infinity;
    let x0 = Infinity;
    let x1 = -Infinity;
    let z0 = Infinity;
    let z1 = -Infinity;
    for (let j = 0; j <= S; j++) {
      const Y = (t.y + j / S) / n;
      const lat = yToLat(Y);
      for (let i = 0; i <= S; i++) {
        const X = (t.x + i / S) / n;
        const raw = elev ? sampleTile(elev, X, Y) : 0;
        const h = Math.max(raw, floor) - o.elev;
        const p = geo.toLocal(lat, xToLon(X));
        const k = j * (S + 1) + i;
        pos[3 * k] = p.e - c.x;
        pos[3 * k + 1] = h;
        pos[3 * k + 2] = -p.n - c.z;
        uv[2 * k] = ref.u0 + (ref.s * i) / S;
        uv[2 * k + 1] = ref.v0 + (ref.s * j) / S;
        if (h < hmin) hmin = h;
        if (h > hmax) hmax = h;
        if (p.e < x0) x0 = p.e;
        if (p.e > x1) x1 = p.e;
        if (-p.n < z0) z0 = -p.n;
        if (-p.n > z1) z1 = -p.n;
      }
    }
    // skirts
    const skirt = Math.min(C.SKIRT_MAX_M, C.SKIRT_MIN_M + C.SKIRT_FRACTION * t.width);
    for (let k = 0; k < 4; k++) {
      for (let m = 0; m <= S; m++) {
        const src = EDGES[k][m];
        const dst = NV + k * (S + 1) + m;
        pos[3 * dst] = pos[3 * src];
        pos[3 * dst + 1] = pos[3 * src + 1] - skirt;
        pos[3 * dst + 2] = pos[3 * src + 2];
        uv[2 * dst] = uv[2 * src];
        uv[2 * dst + 1] = uv[2 * src + 1];
      }
    }
    const geom = new THREE.BufferGeometry();
    geom.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    geom.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    geom.setIndex(new THREE.BufferAttribute(INDEX.slice(), 1));
    const mat = new THREE.MeshBasicMaterial({ map: ref.texture, side: THREE.DoubleSide });
    if (!ref.texture) mat.color.set(C.NO_IMAGERY_COLOR);
    this.atmo.patch(mat, false);
    const mesh = new THREE.Mesh(geom, mat);
    mesh.position.set(c.x, 0, c.z);
    mesh.frustumCulled = false; // the curvature moves vertices: culled in _select instead
    mesh.matrixAutoUpdate = false;
    mesh.updateMatrix();
    mesh.visible = false;
    mesh.name = 'tile ' + t.key;
    this.group.add(mesh);
    t.mesh = mesh;
    t.hmin = hmin;
    t.hmax = hmax;
    t.bbox.min.set(x0, hmin, z0);
    t.bbox.max.set(x1, hmax, z1);
    t.state = 'ready';
    this.ready++;
  }

  // ---------------------------------------------------------------- memory

  _freeTile(t) {
    if (t.mesh) {
      t.mesh.removeFromParent();
      t.mesh.geometry.dispose();
      t.mesh.material.dispose();
      t.mesh = null;
      this.ready--;
    }
    if (t.texture) {
      t.texture.dispose();
      if (t.texture.image && t.texture.image.close) t.texture.image.close();
      t.texture = null;
    }
    t.state = 'new';
    this.tiles.delete(t.key);
  }

  /** Free least recently used groups of four leaf siblings (and far roots) beyond the budget. */
  _evict() {
    if (this.ready <= C.MESH_CACHE_TILES) return;
    const parents = [];
    for (const t of this.tiles.values()) {
      if (!t.children || t.used === this.frame) continue;
      if (t.children.every((k) => !k.children && k.used < this.frame && k.state !== 'loading' && k.state !== 'built')) {
        parents.push(t);
      }
    }
    parents.sort((a, b) => Math.max(...a.children.map((k) => k.used)) - Math.max(...b.children.map((k) => k.used)));
    for (const p of parents) {
      if (this.ready <= C.MESH_CACHE_TILES) break;
      for (const k of p.children) this._freeTile(k);
      p.children = null;
    }
    // roots out of range, without children
    for (const [key, t] of this.roots) {
      if (this.ready <= C.MESH_CACHE_TILES) break;
      if (!t.children && t.used < this.frame - C.ROOT_KEEP_FRAMES && t.state !== 'loading' && t.state !== 'built') {
        this._freeTile(t);
        this.roots.delete(key);
      }
    }
  }

  _clear() {
    for (const t of [...this.tiles.values()]) this._freeTile(t);
    this.tiles.clear();
    this.roots.clear();
    this.buildQueue.length = 0;
    this.ready = 0;
  }

  dispose() {
    this.disposed = true;
    for (const job of this.buildQueue) if (job.img && job.img.texture) job.img.texture.dispose();
    this._clear();
    this.group.removeFromParent();
  }
}
