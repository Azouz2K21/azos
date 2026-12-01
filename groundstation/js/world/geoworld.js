// The world under the aircraft, chosen on the WORLD card (world_settings.js):
//
//   SATELLITE   Esri World Imagery on AWS Terrain Tiles elevation (satellite.js). No key needed.
//   GOOGLE 3D   Google Photorealistic 3D Tiles with the user's Map Tiles API key (google3d.js);
//               satellite terrain is shown until the 3D tiles arrive, and stays when they fail.
//               Every Google request is counted and capped (tile_budget.js): at a cap GOOGLE 3D
//               stops and SATELLITE is selected.
//   PROCEDURAL  the generic fields-and-helipad scenery (procedural.js).
//
// Same interface as ProceduralWorld, so scene3d.js creates it the same way:
//   constructor({ scene, renderer, camera, store }), heightAt(north, east), update(camera, dt),
//   dispose(). It follows the geo-reference (geo.js): when the origin moves, the world reloads.
// The data attributions the providers require are shown on the 3D view while their data is.

import * as THREE from '../../vendor/three.module.min.js';
import * as geo from '../geo.js';
import { ProceduralWorld } from './procedural.js';
import { SatelliteTerrain } from './satellite.js';
import { Google3D } from './google3d.js';
import { Atmosphere } from './atmosphere.js';
import { sharedElevation } from './elevation.js';
import { seaFloor } from './terrarium.js';
import * as settings from './world_settings.js';
import * as budget from './tile_budget.js';
import * as C from './world_config.js';

const OVERLAY_CSS = `
.geo-overlay { position: absolute; right: 6px; bottom: 6px; max-width: min(70%, 640px); display: flex;
  flex-direction: column; align-items: flex-end; gap: 3px; pointer-events: none; z-index: 2; }
.geo-overlay .geo-msg { font: 11px/1.35 var(--mono, monospace); padding: 3px 7px; border-radius: 3px;
  background: rgba(0, 0, 0, .62); color: #cad7e0; border: 1px solid rgba(255, 255, 255, .1); white-space: normal; }
.geo-overlay .geo-msg.warn { color: #ffb526; border-color: rgba(255, 181, 38, .45); }
.geo-overlay .geo-msg.error { color: #ff6b6b; border-color: rgba(255, 64, 64, .55); }
.geo-overlay .geo-attrib { font: 10px/1.3 var(--sans, sans-serif); color: rgba(255, 255, 255, .86);
  background: rgba(0, 0, 0, .42); padding: 1px 6px; border-radius: 2px; text-align: right; }
.geo-overlay .geo-attrib b { font-weight: 700; letter-spacing: .02em; }
`;

function makeOverlay(host) {
  if (!document.getElementById('geo-overlay-css')) {
    const st = document.createElement('style');
    st.id = 'geo-overlay-css';
    st.textContent = OVERLAY_CSS;
    document.head.append(st);
  }
  const el = document.createElement('div');
  el.className = 'geo-overlay';
  const msgs = document.createElement('div');
  msgs.style.cssText = 'display:flex;flex-direction:column;align-items:flex-end;gap:3px';
  const tiles = document.createElement('div'); // Google tile requests and caps, by the attribution
  tiles.className = 'geo-attrib geo-tiles';
  tiles.style.display = 'none';
  const attrib = document.createElement('div');
  attrib.className = 'geo-attrib';
  el.append(msgs, tiles, attrib);
  if (host) host.append(el);
  return { el, msgs, tiles, attrib };
}

export class GeoWorld {
  constructor({ scene, renderer, camera, store }) {
    this.scene = scene;
    this.renderer = renderer;
    this.camera = camera;
    this.store = store;
    this.group = new THREE.Group();
    this.group.name = 'geo-world';
    scene.add(this.group);
    this.atmo = new Atmosphere();
    this.elev = sharedElevation();
    this.mode = null;
    this.keyTag = null;
    this.applyToken = 0;
    this.proc = null;
    this.sat = null;
    this.google = null;
    this.googleReady = false;
    this.simTerrain = null;
    this.heightCalls = 0;
    this.overlayAge = 0;
    this.disposed = false;
    this.ui = makeOverlay(renderer.domElement.parentElement);
    this.attribHtml = '';
    this.tilesText = '';
    this.msgKey = '';
    budget.install(); // before any Google request

    store.on('status', (s) => this._simStatus(s));
    this.offMode = settings.onMode(() => this._apply());
    this.offStatus = settings.onStatus(() => (this.overlayAge = 0));
    this.offOrigin = geo.onOrigin(() => {
      this._simHint();
      if (this.mode === null) this._apply(); // the origin is now known: load the world there
    });
    settings.loadLocalConfig();
    this._apply();
  }

  /** Name of the world shown: 'satellite', 'google' or 'procedural'. */
  get modeName() {
    return this.mode;
  }

  _simStatus(s) {
    if (this.disposed || !s) return;
    if (s.env) this.atmo.setVisibility(s.env.vis);
    if (s.geo && typeof s.geo.terrain === 'boolean' && s.geo.terrain !== this.simTerrain) {
      this.simTerrain = s.geo.terrain;
      this._simHint();
    }
  }

  /** Real ground shown but the simulator flies on flat ground: say how to give it the terrain. */
  _simHint() {
    if (this.mode !== 'procedural' && this.mode !== null && this.simTerrain === false) {
      const o = geo.getOrigin();
      settings.report('sim', 'info', `Simulator ground is flat here (no terrain grid). For real terrain under the skids run: ` +
        `python tools/build_terrain.py --lat ${o.lat.toFixed(6)} --lon ${o.lon.toFixed(6)}, then set the origin again`);
    } else {
      settings.report('sim', null);
    }
  }

  async _apply() {
    if (this.disposed) return;
    const mode = settings.getMode();
    const k = settings.keyInfo();
    const keyTag = k.source + k.masked;
    if (mode === this.mode && (mode !== 'google' || keyTag === this.keyTag)) return;
    // the real worlds wait until the origin is known (the simulator's status, or the one this
    // browser saw last): no tiles are fetched for a place the aircraft is not at
    if (mode !== 'procedural' && !geo.originKnown()) return;
    this.mode = mode;
    this.keyTag = keyTag;
    const token = ++this.applyToken;
    this._stopGoogle();
    settings.report('google', null);
    this._simHint();
    if (mode === 'procedural') {
      this._stopSat();
      if (!this.proc) this.proc = new ProceduralWorld({ scene: this.group, renderer: this.renderer });
      return;
    }
    this._stopProc();
    this._startSat();
    if (mode !== 'google') return;
    const key = await settings.getGoogleKey();
    if (token !== this.applyToken || this.disposed) return;
    if (!key) {
      const msg = 'Google 3D needs a Map Tiles API key: enter it on WEATHER / SIM > World, or put it in ' +
        'groundstation/local_config.json. Showing satellite imagery.';
      console.warn('world: ' + msg);
      settings.report('google', 'error', msg);
      return;
    }
    // a request cap reached: refused, with the message, and SATELLITE is selected
    const allowed = await budget.allowGoogle();
    if (!allowed || token !== this.applyToken || this.disposed) return;
    settings.report('google', 'info', 'Google 3D tiles: connecting');
    this.google = new Google3D({
      scene: this.group, renderer: this.renderer, camera: this.camera, atmosphere: this.atmo, key,
      onReady: () => {
        if (token !== this.applyToken) return;
        this.googleReady = true;
        this._stopSat();
      },
      onFail: () => {
        if (token !== this.applyToken) return;
        this._stopGoogle();
        this._startSat();
      },
    });
  }

  _startSat() {
    if (!this.sat) this.sat = new SatelliteTerrain({ scene: this.group, renderer: this.renderer, atmosphere: this.atmo, elevation: this.elev });
  }

  _stopSat() {
    if (this.sat) this.sat.dispose();
    this.sat = null;
    settings.report('imagery', null);
  }

  _stopProc() {
    if (this.proc) this.proc.dispose();
    this.proc = null;
  }

  _stopGoogle() {
    if (this.google) this.google.dispose();
    this.google = null;
    this.googleReady = false;
  }

  /** Ground height above the origin's elevation at (north, east), m (from the elevation data in
      the real worlds: the same data as the simulator's terrain grid). */
  heightAt(n, e) {
    if (this.mode === 'procedural' || this.mode === null) return 0;
    const g = geo.toGeo(n, e);
    if (++this.heightCalls % C.HEIGHT_WANT_EVERY === 0) this.elev.want(g.lat, g.lon, C.HEIGHT_ZOOM);
    const h = this.elev.heightCached(g.lat, g.lon);
    if (!Number.isFinite(h)) return 0;
    const o = geo.getOrigin();
    return Math.max(h, seaFloor(o.elev)) - o.elev;
  }

  update(camera, dt) {
    if (this.disposed) return;
    const far = this.mode === 'procedural' ? C.CAMERA_FAR_PROCEDURAL_M : C.CAMERA_FAR_M;
    if (camera.far !== far) {
      camera.far = far;
      camera.updateProjectionMatrix();
    }
    this.atmo.update(this.scene, camera);
    if (this.proc) this.proc.update(camera, dt);
    if (this.sat) this.sat.update(camera);
    if (this.google) this.google.update(camera);
    if (--this.overlayAge <= 0) {
      this.overlayAge = C.ATTRIBUTION_EVERY_FRAMES;
      this._overlay();
    }
  }

  _overlay() {
    const parts = [];
    const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
    if (this.google) {
      const a = this.google.attribution();
      if (a) parts.push(a.replace(C.GOOGLE_ATTRIBUTION_PREFIX, '\u0000'));
    }
    if (this.sat) parts.push(C.IMAGERY_ATTRIBUTION, C.ELEVATION_ATTRIBUTION);
    else if (this.google) parts.push(C.ELEVATION_ATTRIBUTION); // ground height under the aircraft
    const html = parts.map((p) => esc(p).replace('\u0000', `<b>${C.GOOGLE_ATTRIBUTION_PREFIX}</b>`)).join(' &middot; ');
    if (html !== this.attribHtml) {
      this.attribHtml = html;
      this.ui.attrib.innerHTML = html;
      this.ui.attrib.style.display = html ? '' : 'none';
    }
    const tiles = this.mode === 'google' ? budget.summary() : '';
    if (tiles !== this.tilesText) {
      this.tilesText = tiles;
      this.ui.tiles.textContent = tiles;
      this.ui.tiles.style.display = tiles ? '' : 'none';
    }
    const list = settings.getStatus().filter((m) => this.mode !== 'procedural' || m.source === 'settings' || m.source === 'budget');
    const key = list.map((m) => m.level + m.text).join('|');
    if (key !== this.msgKey) {
      this.msgKey = key;
      this.ui.msgs.replaceChildren(...list.slice(0, C.OVERLAY_MESSAGES).map((m) => {
        const d = document.createElement('div');
        d.className = 'geo-msg ' + m.level;
        d.textContent = m.text;
        return d;
      }));
    }
  }

  dispose() {
    this.disposed = true;
    this.applyToken++;
    this._stopGoogle();
    this._stopSat();
    this._stopProc();
    this.offMode();
    this.offStatus();
    this.offOrigin();
    this.group.removeFromParent();
    this.ui.el.remove();
  }
}
