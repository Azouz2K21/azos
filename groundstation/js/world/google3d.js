// Google Photorealistic 3D Tiles (Map Tiles API, the user's own key) with NASA-AMMOS
// 3DTilesRendererJS, placed on the simulator's frame:
//
//   * The tiles are in Earth-centred Earth-fixed coordinates; the group transform maps the
//     origin's local east, up and -north axes (geo.enuAxes) onto three.js x, y and z, with the
//     origin at its ellipsoidal height: elevation above mean sea level + the EGM96 geoid height.
//   * Once the tiles round the origin are loaded, rays cast down there measure the ground; when it
//     is within GOOGLE_ALIGN_MAX_M of the expected height the tiles are moved onto it (the geoid
//     model and the elevation data each carry a few metres of error).
//   * The globe's curvature about the origin is removed in the shader (atmosphere.js), so near the
//     aircraft the tiles sit on the simulator's flat ground, and distant tiles curve away from
//     the camera as on the real Earth.
//   * Photogrammetry carries its own lighting: tiles are drawn unlit, with daylight and haze.
//   * Failures (no key, bad key, API not enabled, quota, no network, timeout) are reported with a
//     clear message; the key is never logged or shown.

import * as THREE from '../../vendor/three.module.min.js';
import { TilesRenderer, GoogleCloudAuthPlugin, GLTFExtensionsPlugin, DRACOLoader } from '../../vendor/3d-tiles-renderer.min.js';
import * as geo from '../geo.js';
import { geoidHeight } from './egm96.js';
import * as C from './world_config.js';
import { scrubKey, report } from './world_settings.js';

export class Google3D {
  constructor({ scene, renderer, camera, atmosphere, key, onReady, onFail }) {
    this.scene = scene;
    this.renderer = renderer;
    this.atmo = atmosphere;
    this.key = key;
    this.onReady = onReady || (() => {});
    this.onFail = onFail || (() => {});
    this.failed = false;
    this.rootLoaded = false;
    this.shown = false;
    this.yOffset = 0;
    this.alignTries = 0;
    this.aligned = false;
    this.tileFails = 0;
    this.lastWarn = 0;
    this.attrib = '';
    this.attribAge = 0;
    this.originKey = '';

    const tiles = (this.tiles = new TilesRenderer());
    tiles.registerPlugin(new GoogleCloudAuthPlugin({ apiToken: key, autoRefreshToken: true }));
    this.draco = new DRACOLoader().setDecoderPath(C.DRACO_PATH);
    this.draco.setDecoderConfig({ type: 'wasm' });
    tiles.registerPlugin(new GLTFExtensionsPlugin({ dracoLoader: this.draco }));
    tiles.errorTarget = C.GOOGLE_ERROR_TARGET;
    tiles.setCamera(camera);
    tiles.setResolutionFromRenderer(camera, renderer);
    tiles.addEventListener('load-model', (e) => this._patch(e.scene));
    tiles.addEventListener('load-error', (e) => this._loadError(e));
    tiles.addEventListener('load-root-tileset', () => {
      this.rootLoaded = true;
      clearTimeout(this.timer);
      report('google', 'info', 'Google 3D tiles: loading');
    });
    tiles.addEventListener('tiles-load-end', () => this._loadEnd());
    scene.add(tiles.group);
    this._place();
    this.timer = setTimeout(() => {
      if (!this.rootLoaded && !this.failed) this._fail(`Google 3D tiles did not answer within ${C.GOOGLE_TIMEOUT_MS / 1000} s`);
    }, C.GOOGLE_TIMEOUT_MS);
  }

  /** Put the tiles' Earth-fixed frame on the simulator's frame about the current origin. */
  _place() {
    const o = geo.getOrigin();
    this.originKey = `${o.lat},${o.lon},${o.elev}`;
    const h = o.elev + geoidHeight(o.lat, o.lon);
    const P = geo.geodeticToEcef(o.lat, o.lon, h);
    const { east: E, north: N, up: U } = geo.enuAxes(o.lat, o.lon);
    const dot = (a) => a.x * P.x + a.y * P.y + a.z * P.z;
    const m = new THREE.Matrix4().set(
      E.x, E.y, E.z, -dot(E),
      U.x, U.y, U.z, -dot(U),
      -N.x, -N.y, -N.z, dot(N),
      0, 0, 0, 1);
    const g = this.tiles.group;
    m.decompose(g.position, g.quaternion, g.scale);
    g.position.y += this.yOffset;
    g.updateMatrixWorld(true);
  }

  /** Draw tile meshes unlit, with daylight, haze and the curvature correction. */
  _patch(root) {
    root.traverse((o) => {
      if (!o.isMesh) return;
      const old = o.material;
      const mat = new THREE.MeshBasicMaterial({ map: old.map || null, side: old.side });
      this.atmo.patch(mat, true);
      o.material = mat;
      old.map = null;
      old.dispose();
    });
  }

  _loadError(e) {
    if (this.failed) return;
    if (!e.tile) {
      this._diagnose();
      return;
    }
    this.tileFails++;
    const now = performance.now();
    if (now - this.lastWarn > C.WARN_INTERVAL_MS) {
      console.warn(`world: ${this.tileFails} Google 3D tile(s) failed to load; coarser tiles stay in place`);
      this.lastWarn = now;
      this.tileFails = 0;
    }
  }

  /** The root tileset failed: ask Google why (an error answer is not billed) and say so. */
  async _diagnose() {
    let msg = 'Google 3D tiles could not be loaded';
    try {
      const r = await fetch(`${C.GOOGLE_ROOT_URL}?key=${encodeURIComponent(this.key)}`, { cache: 'no-store' });
      if (r.ok) {
        msg = 'Google 3D tiles: the root tileset could not be read';
      } else {
        let detail = '';
        try {
          const j = await r.json();
          detail = (j && j.error && (j.error.message || j.error.status)) || '';
        } catch {
          /* no JSON body: the status says enough */
        }
        detail = String(detail).slice(0, C.GOOGLE_DETAIL_CHARS);
        if (r.status === 400 && /key not valid|API_KEY_INVALID/i.test(detail)) {
          msg = 'Google 3D: the Map Tiles API key is not valid. Check it on WEATHER / SIM > World or in local_config.json.';
        } else if (r.status === 403) {
          msg = `Google 3D: the key was refused (HTTP 403${detail ? ': ' + detail : ''}). Enable the Map Tiles API for the key's Google Cloud project and check the key's restrictions.`;
        } else if (r.status === 429) {
          msg = 'Google 3D: the quota of this key is used up (HTTP 429). Try again later.';
        } else {
          msg = `Google 3D: HTTP ${r.status}${detail ? ': ' + detail : ''}`;
        }
      }
    } catch (err) {
      msg = `Google 3D: tile.googleapis.com cannot be reached (${(err && err.message) || err})`;
    }
    this._fail(msg);
  }

  _fail(msg) {
    if (this.failed) return;
    this.failed = true;
    clearTimeout(this.timer);
    const safe = scrubKey(msg, this.key);
    console.warn('world: ' + safe);
    report('google', 'error', safe);
    this.onFail(safe);
  }

  /** After a burst of loads: first time, the tiles are shown; near the origin, align heights. */
  _loadEnd() {
    if (this.failed) return;
    if (!this.shown && this.tiles.visibleTiles && this.tiles.visibleTiles.size > 0) {
      this.shown = true;
      report('google', null);
      this.onReady();
    }
    if (!this.aligned && this.alignTries < C.GOOGLE_ALIGN_TRIES && this.cam &&
        Math.hypot(this.cam.x, this.cam.z) < C.GOOGLE_ALIGN_NEAR_M) {
      this.alignTries++;
      this._align();
    }
  }

  _align() {
    const R = C.GOOGLE_ALIGN_RADIUS_M;
    const rc = new THREE.Raycaster();
    rc.firstHitOnly = true;
    const down = new THREE.Vector3(0, -1, 0);
    const ys = [];
    for (const [x, z] of [[0, 0], [R, 0], [-R, 0], [0, R], [0, -R]]) {
      rc.set(new THREE.Vector3(x, C.GOOGLE_ALIGN_RAY_TOP_M, z), down);
      const hit = rc.intersectObject(this.tiles.group, true)[0];
      if (hit) ys.push(hit.point.y);
    }
    if (ys.length < C.GOOGLE_ALIGN_MIN_HITS) return;
    const ground = Math.min(...ys); // the lowest: ground rather than a roof or a tree
    if (Math.abs(ground) <= C.GOOGLE_ALIGN_MAX_M) {
      this.yOffset -= ground;
      this.aligned = true;
      this._place();
      console.info(`world: Google 3D tiles moved ${(-ground).toFixed(1)} m onto the ground measured at the origin`);
    } else {
      this.aligned = true;
      report('google', 'info', `Google 3D: ground at the origin ${ground.toFixed(0)} m from the expected height; geoid model kept`);
    }
  }

  /** Google's required attribution while its tiles are visible ("" otherwise). */
  attribution() {
    return this.attrib;
  }

  update(camera) {
    if (this.failed) return;
    const o = geo.getOrigin();
    if (`${o.lat},${o.lon},${o.elev}` !== this.originKey) {
      this.yOffset = 0;
      this.aligned = false;
      this.alignTries = 0;
      this._place();
    }
    this.cam = camera.position;
    camera.updateMatrixWorld();
    this.tiles.setCamera(camera);
    this.tiles.setResolutionFromRenderer(camera, this.renderer);
    this.tiles.update();
    if (--this.attribAge <= 0) {
      this.attribAge = C.ATTRIBUTION_EVERY_FRAMES;
      const parts = this.tiles.getAttributions().filter((a) => a.type === 'string' && a.value).map((a) => a.value);
      this.attrib = this.tiles.visibleTiles.size > 0 ? [C.GOOGLE_ATTRIBUTION_PREFIX, ...parts].join(' · ') : '';
    }
  }

  dispose() {
    clearTimeout(this.timer);
    this.failed = true;
    this.tiles.dispose();
    this.tiles.group.removeFromParent();
    this.draco.dispose();
  }
}
