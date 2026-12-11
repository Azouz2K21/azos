// 3D view: the world (world/procedural.js, or a real-imagery world), the detailed aircraft model
// (heli_model.js, cockpit.js) posed and articulated from simulator truth, the sky and weather
// (sky_weather.js), rotor downwash (downwash.js), sound (audio.js) and four cameras.
//
// Axes: simulator NED (north, east, down) and body FRD; three.js is right-handed with y up.
//   three.x = east, three.y = up (sim.alt), three.z = -north (south).
//   The model is built nose toward -z, right toward +x, up toward +y, so at psi = 0 it faces north;
//   its origin is the centre of gravity, the point sim.alt refers to (heli_height() in sim/heli.c).
//   Attitude (Z-Y-X yaw, pitch, roll in NED) maps to three.js Euler order 'YXZ':
//     yaw about +y by -psi, pitch about +x by +theta (nose up), roll about +z by -phi (right wing down).
//
// Cameras (V or the camera button cycles them):
//   CHASE    behind the aircraft along its heading, smoothed, wheel = distance;
//   COCKPIT  pilot's eye in the right seat, live instrument displays, controls moving with the
//            pilot's inputs; drag = look around, wheel = zoom, double-click = look ahead;
//   ORBIT    around the aircraft, drag = rotate (dragging in CHASE / TOWER switches to it), wheel = distance;
//   TOWER    a fixed observer near the helipad that zooms to keep the aircraft framed; when the
//            aircraft is far away the observer moves ahead of it for a fly-by.
//   No outside camera goes below the ground (world.heightAt).
// Graphics quality LOW / MEDIUM / HIGH (quality.js) is chosen in the view's toolbar.

import * as THREE from '../vendor/three.module.min.js';
import { clamp, isNum, D2R, fmt, wrap360, KT_PER_MPS, reportError } from './util.js';
import { rng } from './world/procedural.js';
import { GeoWorld } from './world/geoworld.js';
import { HeliModel, bodyV } from './heli_model.js';
import { Cockpit } from './cockpit.js';
import { SkyWeather } from './sky_weather.js';
import { Downwash } from './downwash.js';
import { Obstacles3D } from './obstacles3d.js';
import { getAudio, HeliSound } from './audio.js';
import { quality, loadQualityName, saveQualityName, QUALITY_NAMES } from './quality.js';
import { AIRCRAFT, CAMERA, LIGHT, LIGHTS, SHADOW, SCENE, SKIDS, POST } from './visual_config.js';

const CAM_MODES = ['CHASE', 'COCKPIT', 'ORBIT', 'TOWER'];
const CHASE = 0;
const COCKPIT = 1;
const ORBIT = 2;
const TOWER = 3;
const UP = new THREE.Vector3(0, 1, 0);
const X_AXIS = new THREE.Vector3(1, 0, 0);

// Post-processing: replaces non-finite samples (NaN, Inf) with black before the bloom. A single
// one (the satellite ground gives a few at distant tile edges with MSAA) is invisible in the
// picture but the bloom blur spreads it over most of the screen.
const FINITE_SHADER = {
  uniforms: { tDiffuse: { value: null } },
  vertexShader: [
    'varying vec2 vUv;',
    'void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
  ].join('\n'),
  fragmentShader: [
    'uniform sampler2D tDiffuse;',
    'varying vec2 vUv;',
    'void main() {',
    '  vec4 c = texture2D(tDiffuse, vUv);',
    // exponent bits all ones = NaN or Inf (isnan() is optimised away by some shader compilers)
    '  bvec4 bad = equal(floatBitsToUint(c) & 0x7f800000u, uvec4(0x7f800000u));',
    '  gl_FragColor = any(bad) ? vec4(0.0, 0.0, 0.0, 1.0) : c;',
    '}',
  ].join('\n'),
};

function lerpAngle(a, b, f) {
  const d = ((((b - a) % 360) + 540) % 360) - 180;
  return a + d * f;
}

function contactTexture() {
  const N = SHADOW.TEX_PX;
  const c = document.createElement('canvas');
  c.width = c.height = N;
  const g = c.getContext('2d');
  const grd = g.createRadialGradient(N / 2, N / 2, 0, N / 2, N / 2, N / 2);
  grd.addColorStop(0, 'rgba(255,255,255,1)');
  grd.addColorStop(0.5, 'rgba(255,255,255,0.6)');
  grd.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grd;
  g.fillRect(0, 0, N, N);
  return new THREE.CanvasTexture(c);
}

export class Scene3D {
  constructor(root, store) {
    this.root = root;
    this.store = store;
    this.ok = false;
    this.mode = CHASE;
    this.snaps = [];
    this.I = {};
    this.sig = {};
    this.camInit = false;
    this.orbit = { az: CAMERA.ORBIT.AZ, el: CAMERA.ORBIT.EL, dist: CAMERA.ORBIT.DIST };
    this.chaseDist = CAMERA.CHASE.BACK;
    this.head = { yaw: 0, pitch: 0, tyaw: 0, tpitch: 0, fov: CAMERA.FOV.COCKPIT };
    // glance at the panel (cockpit): on = wanted, k = 0 (resting look) .. 1 (panel framing), the
    // view where the last frame was drawn (yaw, pitch, fov), and the P key press (time, turned on)
    this.glance = { on: false, k: 0, view: null, keyAt: null, keyOn: false };
    this.tower = null;
    this.towerZoom = 1;
    this.groundRef = 0; // m, simulator ground above the drawn ground (see update())
    this.flyRng = rng(SCENE.FLYBY_SEED);
    this.trailN = 0;
    this.trailLast = 0;
    this.hudLast = 0;
    this.scanLast = -1e9;
    this.fps = 0;
    this.fpsFrames = 0;
    this.fpsT = performance.now();
    this.frameDt = 1 / 60;
    this.note = '';
    this.noteUntil = 0;
    this.size = { w: 1, h: 1 };
    this.hud = root.querySelector('#hud3d');
    this.camBtn = root.querySelector('#cam-btn');
    this.msg = root.querySelector('#gl-msg');
    this._v = [0, 1, 2, 3].map(() => new THREE.Vector3());
    this._q = new THREE.Quaternion();
    this._q2 = new THREE.Quaternion();

    this.qName = loadQualityName();
    this.q = quality(this.qName);
    this.audio = getAudio();
    this.sound = new HeliSound(this.audio);
    this._wireTools();

    store.on('schema', () => {
      this._cacheIdx();
      this.snaps.length = 0;
      this._resetTrail();
    });
    store.on('timejump', () => {
      this.snaps.length = 0;
      this._resetTrail();
    });
    store.on('frame', () => this._onFrame());
    store.on('status', (s) => {
      if (this.ok && s) this.sky.setWeather(s.env);
    });

    const host = root.querySelector('#gl-host');
    try {
      // logarithmic depth: real-world terrain is drawn out to 160 km with a near plane of 0.05 m
      this.renderer = new THREE.WebGLRenderer({
        antialias: this.q.antialias, powerPreference: 'high-performance', logarithmicDepthBuffer: true,
      });
    } catch (err) {
      this._fail('3D view unavailable: WebGL could not be started.\n' + ((err && err.message) || err) +
        '\n\nTelemetry, PFD and all panels keep working.');
      return;
    }
    this.ctxAntialias = this.q.antialias;
    const r = this.renderer;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = LIGHT.EXPOSURE;
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.shadowMap.enabled = true;
    r.shadowMap.type = THREE.PCFSoftShadowMap;
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, this.q.maxPixelRatio));
    host.appendChild(r.domElement);
    r.domElement.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      this._fail('3D view: WebGL context lost (the graphics driver reset). Reload the page to restore it.');
    });

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(CAMERA.FOV.CHASE, 1, CAMERA.NEAR, CAMERA.FAR);
    this.camera.position.set(0, 8, 30);
    try {
      this.sky = new SkyWeather(this.scene, r, this.q);
      this.world = new GeoWorld({ scene: this.scene, renderer: r, camera: this.camera, store }); // satellite, Google 3D or procedural
      this._buildHeli();
      this.obstacles = new Obstacles3D(this.scene, store); // the simulated world's obstacles
      this._buildTrail();
      this.downwash = new Downwash(this.scene, this.q.particles);
    } catch (err) {
      reportError('3D view', err);
      this._fail('3D view could not be built: ' + ((err && err.message) || err) + '\n\nTelemetry, PFD and all panels keep working.');
      return;
    }
    this._setupPointer(r.domElement);

    const ro = new ResizeObserver((ents) => {
      const cr = ents[ents.length - 1].contentRect;
      this._resize(Math.max(1, Math.floor(cr.width)), Math.max(1, Math.floor(cr.height)));
    });
    ro.observe(host);
    this.ok = true;
    this._applyMode();
    if (this.q.post) this._initPost();
  }

  _fail(text) {
    this.ok = false;
    if (this.msg) {
      this.msg.textContent = text;
      this.msg.hidden = false;
    }
  }

  _resize(w, h) {
    this.size = { w, h };
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    if (this.composer) {
      this.composer.setPixelRatio(this.renderer.getPixelRatio());
      this.composer.setSize(w, h);
    }
  }

  _cacheIdx() {
    const S = this.store;
    const n = (k) => S.idx.get(k);
    this.I = {
      n: n('sim.pos_n'), e: n('sim.pos_e'), alt: n('sim.alt'),
      phi: n('sim.phi'), theta: n('sim.theta'), psi: n('sim.psi'), gnd: n('sim.ground'),
    };
  }

  _onFrame() {
    const L = this.store.latest;
    const I = this.I;
    const g = (i) => (i === undefined ? NaN : L[i]);
    const s = {
      w: performance.now(),
      n: g(I.n), e: g(I.e), alt: g(I.alt),
      phi: g(I.phi), theta: g(I.theta), psi: g(I.psi), gnd: g(I.gnd),
    };
    if (!isNum(s.n) || !isNum(s.e) || !isNum(s.alt)) return;
    if (!isNum(s.phi)) s.phi = 0;
    if (!isNum(s.theta)) s.theta = 0;
    if (!isNum(s.psi)) s.psi = 0;
    const last = this.snaps[this.snaps.length - 1];
    if (last && Math.hypot(s.n - last.n, s.e - last.e, s.alt - last.alt) > SCENE.TELEPORT_M) {
      this.snaps.length = 0; // teleport (reset): do not interpolate across it
      this._resetTrail();
      this.camInit = false;
      this.tower = null;
    }
    this.snaps.push(s);
    if (this.snaps.length > SCENE.SNAPS) this.snaps.shift();
  }

  _pose(now) {
    const S = this.snaps;
    if (!S.length) return null;
    const rt = now - SCENE.INTERP_DELAY_MS;
    if (rt <= S[0].w) return S[0];
    for (let i = S.length - 1; i > 0; i--) {
      const a = S[i - 1];
      const b = S[i];
      if (rt >= a.w) {
        if (rt >= b.w || b.w === a.w) return b;
        const f = (rt - a.w) / (b.w - a.w);
        return {
          n: a.n + (b.n - a.n) * f,
          e: a.e + (b.e - a.e) * f,
          alt: a.alt + (b.alt - a.alt) * f,
          phi: lerpAngle(a.phi, b.phi, f),
          theta: lerpAngle(a.theta, b.theta, f),
          psi: lerpAngle(a.psi, b.psi, f),
          gnd: a.gnd + (b.gnd - a.gnd) * f,
        };
      }
    }
    return S[S.length - 1];
  }

  // ---------------------------------------------------------------- toolbar: sound, quality

  _wireTools() {
    const root = this.root;
    const sel = root.querySelector('#gfx-q');
    if (sel) {
      for (const n of QUALITY_NAMES) {
        const o = document.createElement('option');
        o.value = n;
        o.textContent = 'GFX ' + n;
        sel.append(o);
      }
      sel.value = this.qName;
      sel.addEventListener('change', () => {
        this.setQuality(sel.value);
        sel.blur();
      });
    }
    const btn = root.querySelector('#snd-btn');
    const vol = root.querySelector('#snd-vol');
    const A = this.audio;
    A.onChange((a) => {
      if (btn) {
        btn.textContent = !a.available ? 'NO AUDIO' : !a.ctx ? 'SND: CLICK' : a.muted ? 'SND OFF' : 'SND ON';
        btn.disabled = !a.available;
        btn.classList.toggle('on', a.running && !a.muted);
      }
      if (vol) {
        vol.value = String(a.volume);
        vol.disabled = !a.available;
      }
    });
    if (btn) {
      let hadCtx = false;
      btn.addEventListener('pointerdown', () => {
        hadCtx = !!A.ctx; // the page-wide gesture handler may start the audio on this very press
      }, { capture: true });
      btn.addEventListener('click', () => {
        if (hadCtx || !A.ctx) {
          A.start();
          A.setMuted(!A.muted);
        }
        btn.blur();
      });
    }
    if (vol) {
      vol.addEventListener('input', () => {
        A.start();
        A.setVolume(Number(vol.value));
        if (A.muted && A.volume > 0) A.setMuted(false);
      });
      vol.addEventListener('change', () => vol.blur());
    }
  }

  /** Change the graphics preset (antialiasing and paint quality need a page reload). */
  setQuality(name) {
    if (!QUALITY_NAMES.includes(name)) return;
    this.qName = name;
    this.q = quality(name);
    saveQualityName(name);
    const sel = this.root.querySelector('#gfx-q');
    if (sel) sel.value = name;
    if (!this.ok) return;
    const r = this.renderer;
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, this.q.maxPixelRatio));
    this._resize(this.size.w, this.size.h);
    this.sky.setQuality(this.q);
    this.downwash.setMax(this.q.particles);
    if (this.q.post) this._initPost();
    else this._dropPost();
    if (this.q.antialias !== this.ctxAntialias || this.q.physicalPaint !== this.model.opt.physicalPaint) {
      this._note(`GFX ${name}: reload the page for the antialiasing / paint change`);
    }
  }

  _note(text) {
    this.note = text;
    this.noteUntil = performance.now() + SCENE.NOTE_MS;
  }

  async _initPost() {
    if (this.composer || this.postLoading || this.postFailed) return;
    this.postLoading = true;
    try {
      const base = '../vendor/three-addons/postprocessing/';
      const [EC, RP, SP, OP, BL] = await Promise.all(['EffectComposer.js', 'RenderPass.js', 'ShaderPass.js', 'OutputPass.js', 'UnrealBloomPass.js']
        .map((f) => import(base + f)));
      if (!this.q.post || this.composer) return;
      const r = this.renderer;
      const { w, h } = this.size;
      const buf = r.getDrawingBufferSize(new THREE.Vector2());
      const rt = new THREE.WebGLRenderTarget(buf.x, buf.y, { type: THREE.HalfFloatType, samples: POST.MSAA });
      const comp = new EC.EffectComposer(r, rt);
      comp.setPixelRatio(r.getPixelRatio());
      comp.setSize(w, h);
      comp.addPass(new RP.RenderPass(this.scene, this.camera));
      // (no screen-space ambient occlusion: three.js GTAO reads a perspective depth buffer, and this
      // renderer has a logarithmic one, which darkens the whole frame)
      const B = POST.BLOOM;
      if (this.q.bloom) comp.addPass(new SP.ShaderPass(FINITE_SHADER));
      if (this.q.bloom) comp.addPass(new BL.UnrealBloomPass(new THREE.Vector2(w, h), B.STRENGTH, B.RADIUS, B.THRESHOLD / this.renderer.toneMappingExposure));
      comp.addPass(new OP.OutputPass());
      this.composer = comp;
    } catch (err) {
      this.postFailed = true;
      reportError('3D post-processing', `not available, drawing without bloom (${(err && err.message) || err})`);
    } finally {
      this.postLoading = false;
    }
  }

  _dropPost() {
    if (!this.composer) return;
    for (const p of this.composer.passes) if (p.dispose) p.dispose();
    this.composer.dispose();
    this.composer = null;
  }

  // ---------------------------------------------------------------- aircraft

  _buildHeli() {
    const r = this.renderer;
    this.model = new HeliModel({
      physicalPaint: this.q.physicalPaint,
      anisotropy: Math.min(this.q.anisotropy, r.capabilities.getMaxAnisotropy()),
    });
    this.heli = this.model.root;
    this.heli.rotation.order = 'YXZ';
    this.scene.add(this.heli);
    this.cockpit = new Cockpit(this.model, this.store);

    // landing light under the nose, on at night
    const L = LIGHTS.LANDING;
    this.lamp = new THREE.SpotLight(L.COLOR, 0, L.RANGE, L.ANGLE_RAD, L.PENUMBRA, 2);
    this.lamp.position.copy(bodyV(...L.POS));
    this.lamp.target.position.copy(bodyV(...L.TARGET));
    this.heli.add(this.lamp, this.lamp.target);

    // soft contact shadow under the aircraft (the only shadow on LOW quality)
    this.contactTex = contactTexture();
    this.contact = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({
      color: 0x000000, alphaMap: this.contactTex, transparent: true, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: -10, polygonOffsetUnits: -20,
    }));
    this.contact.rotation.order = 'YXZ';
    this.contact.rotation.x = -Math.PI / 2;
    this.contact.renderOrder = 1;
    this.scene.add(this.contact);

    // height line to the ground
    const lg = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 1, 0)]);
    this.dropLine = new THREE.Line(lg, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: SCENE.DROP_LINE_OPACITY }));
    this.dropLine.frustumCulled = false;
    this.scene.add(this.dropLine);
  }

  _buildTrail() {
    const g = new THREE.BufferGeometry();
    this.trailPos = new Float32Array(SCENE.TRAIL_MAX * 3);
    this.trailAttr = new THREE.BufferAttribute(this.trailPos, 3);
    this.trailAttr.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('position', this.trailAttr);
    g.setDrawRange(0, 0);
    this.trail = new THREE.Line(g, new THREE.LineBasicMaterial({ color: SCENE.TRAIL_COLOR, transparent: true, opacity: 0.9 }));
    this.trail.frustumCulled = false;
    this.scene.add(this.trail);
  }

  _resetTrail() {
    this.trailN = 0;
    if (this.trail) this.trail.geometry.setDrawRange(0, 0);
  }

  _pushTrail(now, x, y, z) {
    if (now - this.trailLast < SCENE.TRAIL_DT_MS) return;
    const P = this.trailPos;
    let n = this.trailN;
    if (n > 0) {
      const j = (n - 1) * 3;
      if (Math.hypot(P[j] - x, P[j + 1] - y, P[j + 2] - z) < SCENE.TRAIL_MIN_STEP) return;
    }
    this.trailLast = now;
    if (n === SCENE.TRAIL_MAX) {
      P.copyWithin(0, 3);
      n--;
    }
    P[n * 3] = x;
    P[n * 3 + 1] = y + SCENE.TRAIL_Y;
    P[n * 3 + 2] = z;
    this.trailN = n + 1;
    this.trailAttr.needsUpdate = true;
    this.trail.geometry.setDrawRange(0, this.trailN);
  }

  /** Ground height under a three.js point (x east, z south). */
  _ground(x, z) {
    const h = this.world.heightAt(-z, x);
    return isNum(h) ? h : 0;
  }

  // ---------------------------------------------------------------- camera

  _setupPointer(el) {
    let drag = null;
    el.addEventListener('pointerdown', (e) => {
      drag = { x: e.clientX, y: e.clientY, moved: 0 };
      el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.x;
      const dy = e.clientY - drag.y;
      drag.x = e.clientX;
      drag.y = e.clientY;
      drag.moved += Math.abs(dx) + Math.abs(dy);
      if (this.mode === COCKPIT) {
        const C = CAMERA.COCKPIT;
        this._glanceToHead(); // looking around from the panel view starts from it
        const k = C.DRAG * (this.head.fov / CAMERA.FOV.COCKPIT);
        // the head angles are from the resting look; the ranges from the nose
        this.head.tyaw = clamp(this.head.tyaw - dx * k, -C.YAW_RANGE - C.BASE_YAW, C.YAW_RANGE - C.BASE_YAW);
        this.head.tpitch = clamp(this.head.tpitch - dy * k, C.PITCH_RANGE[0] - C.BASE_PITCH, C.PITCH_RANGE[1] - C.BASE_PITCH);
        return;
      }
      if (this.mode !== ORBIT && drag.moved > CAMERA.DRAG_SWITCH_PX) this._orbitFromCamera();
      if (this.mode === ORBIT) {
        const O = CAMERA.ORBIT;
        this.orbit.az -= dx * O.DRAG_AZ;
        this.orbit.el = clamp(this.orbit.el + dy * O.DRAG_EL, O.EL_RANGE[0], O.EL_RANGE[1]);
      }
    });
    const end = () => {
      drag = null;
    };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('dblclick', () => {
      if (this.mode === COCKPIT) {
        this.head.tyaw = 0;
        this.head.tpitch = 0;
        this.head.fov = CAMERA.FOV.COCKPIT;
        this.glance.on = false;
      }
    });
    el.addEventListener('wheel', (e) => {
      e.preventDefault();
      const f = Math.exp(e.deltaY * CAMERA.WHEEL_ZOOM);
      if (this.mode === CHASE) this.chaseDist = clamp(this.chaseDist * f, ...CAMERA.CHASE.ZOOM);
      else if (this.mode === COCKPIT) {
        this._glanceToHead();
        this.head.fov = clamp(this.head.fov * f, ...CAMERA.COCKPIT.FOV_RANGE);
      }
      else if (this.mode === ORBIT) this.orbit.dist = clamp(this.orbit.dist * f, ...CAMERA.ORBIT.DIST_RANGE);
      else this.towerZoom = clamp(this.towerZoom * f, ...CAMERA.TOWER.ZOOM_RANGE);
    }, { passive: false });
  }

  /** Switch to the orbit camera from where the camera is now (no jump). */
  _orbitFromCamera() {
    if (this.ok) {
      const t = this._target(this._v[3]);
      const rel = this.camera.position.clone().sub(t);
      const d = rel.length();
      if (d > 0.1) {
        this.orbit.dist = clamp(d, ...CAMERA.ORBIT.DIST_RANGE);
        this.orbit.el = clamp(Math.asin(rel.y / d), ...CAMERA.ORBIT.EL_RANGE);
        this.orbit.az = Math.atan2(rel.x, rel.z);
      }
    }
    this.setMode(ORBIT);
  }

  cycleCamera() {
    this.setMode((this.mode + 1) % CAM_MODES.length);
  }

  setMode(m) {
    this.mode = clamp(m | 0, 0, CAM_MODES.length - 1);
    this.camInit = false;
    if (this.mode !== COCKPIT) Object.assign(this.glance, { on: false, k: 0, view: null, keyAt: null });
    this._applyMode();
  }

  /** Cockpit view: glance at the panel (all five displays) or back to the resting look. */
  toggleGlance() {
    if (this.mode === COCKPIT) this.glance.on = !this.glance.on;
    return this.glance.on;
  }

  /** The glance key (P) pressed or released: a tap toggles the glance; a press held longer than
      GLANCE.HOLD_S that started it ends it on release. */
  glanceKey(down) {
    const G = this.glance;
    if (down) {
      if (this.mode !== COCKPIT) return;
      G.keyAt = performance.now();
      G.keyOn = this.toggleGlance();
    } else if (G.keyAt !== null) {
      if (G.keyOn && performance.now() - G.keyAt >= CAMERA.COCKPIT.GLANCE.HOLD_S * 1000) G.on = false;
      G.keyAt = null;
    }
  }

  /** Mouse look or zoom during a glance: the head takes the view where it is and the glance ends. */
  _glanceToHead() {
    const G = this.glance;
    if (G.k <= 0 || !G.view) {
      G.on = false;
      return;
    }
    const C = CAMERA.COCKPIT;
    const H = this.head;
    H.yaw = H.tyaw = clamp(G.view.yaw - C.BASE_YAW, -C.YAW_RANGE - C.BASE_YAW, C.YAW_RANGE - C.BASE_YAW);
    H.pitch = H.tpitch = clamp(G.view.pitch - C.BASE_PITCH, C.PITCH_RANGE[0] - C.BASE_PITCH, C.PITCH_RANGE[1] - C.BASE_PITCH);
    H.fov = clamp(G.view.fov, ...C.FOV_RANGE);
    Object.assign(G, { on: false, k: 0 });
  }

  get glancing() {
    return this.mode === COCKPIT && this.glance.k > 0;
  }

  get modeName() {
    return CAM_MODES[this.mode];
  }

  _applyMode() {
    if (this.camBtn) this.camBtn.textContent = 'CAM: ' + CAM_MODES[this.mode];
    const inside = this.mode === COCKPIT;
    this.root.classList.toggle('cam-cockpit', inside); // the overlays leave the panel free (style.css)
    if (!this.ok) return;
    this.model.setInside(inside);
    const F = CAMERA.FOV;
    this.camera.fov = [F.CHASE, this.head.fov, F.ORBIT, F.TOWER][this.mode];
    this.camera.near = inside ? CAMERA.NEAR_INSIDE : CAMERA.NEAR;
    const vd = this.world && isNum(this.world.viewDistance) ? this.world.viewDistance : 0;
    this.camera.far = Math.max(CAMERA.FAR, vd);
    this.camera.updateProjectionMatrix();
  }

  _target(out) {
    const hp = this.heli.position;
    return out.set(hp.x, hp.y + CAMERA.TARGET_Y, hp.z);
  }

  _updateCamera(dt, psi) {
    const cam = this.camera;
    const target = this._target(this._v[0]);
    const C = CAMERA;
    let fov = cam.fov;
    if (this.mode === CHASE) {
      // the offset from the aircraft swings behind it (no lag along the flight path)
      const off = this._v[1].set(0, (C.CHASE.UP * this.chaseDist) / C.CHASE.BACK, this.chaseDist).applyAxisAngle(UP, -psi * D2R);
      if (!this.camInit || !this.chaseOff) {
        this.chaseOff = off.clone();
        this.camInit = true;
      } else {
        this.chaseOff.lerp(off, 1 - Math.exp(-dt * C.CHASE.SWING_RATE));
      }
      cam.position.copy(target).add(this.chaseOff);
      cam.position.y = Math.max(cam.position.y, this._ground(cam.position.x, cam.position.z) + C.CHASE.MIN_AGL);
      cam.lookAt(target);
      fov = C.FOV.CHASE;
    } else if (this.mode === COCKPIT) {
      const H = this.head;
      const CK = C.COCKPIT;
      const k = 1 - Math.exp(-dt * CK.HEAD_RATE);
      H.yaw += (H.tyaw - H.yaw) * k;
      H.pitch += (H.tpitch - H.pitch) * k;
      // glance at the panel: eases (smoothstep over GLANCE.TIME_S) from the head look to the panel framing
      const G = this.glance;
      G.k = clamp(G.k + (G.on ? dt : -dt) / CK.GLANCE.TIME_S, 0, 1);
      const s = G.k * G.k * (3 - 2 * G.k);
      const yaw = CK.BASE_YAW + H.yaw + (CK.GLANCE.YAW - CK.BASE_YAW - H.yaw) * s;
      const pitch = CK.BASE_PITCH + H.pitch + (CK.GLANCE.PITCH - CK.BASE_PITCH - H.pitch) * s;
      G.view = { yaw, pitch, fov: H.fov + (CK.GLANCE.FOV - H.fov) * s };
      this.heli.updateMatrixWorld();
      cam.position.copy(this.cockpit.eyeLocal(this._v[1]));
      this.heli.localToWorld(cam.position);
      this._q.setFromAxisAngle(UP, yaw * D2R);
      this._q2.setFromAxisAngle(X_AXIS, pitch * D2R);
      cam.quaternion.copy(this.heli.quaternion).multiply(this._q).multiply(this._q2);
      fov = G.view.fov;
      this.camInit = true;
    } else if (this.mode === ORBIT) {
      const o = this.orbit;
      cam.position.set(
        target.x + o.dist * Math.cos(o.el) * Math.sin(o.az),
        target.y + o.dist * Math.sin(o.el),
        target.z + o.dist * Math.cos(o.el) * Math.cos(o.az));
      cam.position.y = Math.max(cam.position.y, this._ground(cam.position.x, cam.position.z) + C.ORBIT.MIN_AGL);
      cam.lookAt(target);
      fov = C.FOV.ORBIT;
      this.camInit = true;
    } else {
      const T = C.TOWER;
      if (!this.tower || this.tower.distanceTo(target) > T.MAX_DIST) this._placeTower(target);
      cam.position.copy(this.tower);
      if (this.towerHome) {
        // step round the balcony to the side facing the aircraft
        const d = this._v[1].subVectors(target, this.tower).setY(0);
        if (d.lengthSq() > 1e-6) cam.position.addScaledVector(d.normalize(), T.BALCONY_R);
      }
      cam.lookAt(target);
      const d = Math.max(1, this.tower.distanceTo(target));
      fov = clamp((2 * Math.atan(T.FRAME / 2 / d) / D2R) * this.towerZoom, ...T.FOV_RANGE);
      this.camInit = true;
    }
    if (Math.abs(cam.fov - fov) > 1e-3) {
      cam.fov = fov;
      cam.updateProjectionMatrix();
    }
  }

  /** Tower observer: the fixed spot near the helipad, or ahead of a distant aircraft for a fly-by. */
  _placeTower(target) {
    const T = CAMERA.TOWER;
    const home = new THREE.Vector3(T.E, 0, -T.N);
    home.y = this._ground(home.x, home.z) + T.H;
    this.towerHome = home.distanceTo(target) < T.MAX_DIST * T.HOME_FRAC;
    if (this.towerHome) {
      this.tower = home;
      return;
    }
    const S = this.store;
    const vn = S.get('sim.vn');
    const ve = S.get('sim.ve');
    let dir;
    if (isNum(vn) && isNum(ve) && Math.hypot(vn, ve) > T.MIN_SPEED) dir = new THREE.Vector3(ve, 0, -vn).normalize();
    else dir = new THREE.Vector3(0, 0, -1).applyQuaternion(this.heli.quaternion).setY(0).normalize();
    const side = new THREE.Vector3(-dir.z, 0, dir.x).multiplyScalar(this.flyRng() < 0.5 ? -1 : 1);
    const p = target.clone().addScaledVector(dir, T.AHEAD).addScaledVector(side, T.SIDE);
    const g = this._ground(p.x, p.z);
    p.y = clamp(target.y, g + T.H, g + T.FLYBY_MAX_H);
    this.tower = p;
  }

  // ---------------------------------------------------------------- per frame

  update(dt, now) {
    const p = this._pose(now);
    this.fpsFrames++;
    if (now - this.fpsT >= SCENE.FPS_MS) {
      this.fps = (this.fpsFrames * 1000) / (now - this.fpsT);
      this.fpsFrames = 0;
      this.fpsT = now;
    }
    if (now - this.hudLast > SCENE.HUD_MS) {
      this.hudLast = now;
      this._hud(p);
    }
    if (!this.ok) return;
    if (dt > 0) this.frameDt += (dt - this.frameDt) * SCENE.FRAME_DT_SMOOTH;
    const S = this.store;
    const num = (k, d = 0) => {
      const v = S.get(k);
      return isNum(v) ? v : d;
    };

    // pose: the model origin is the CG, sim.alt is the CG height
    let psi = 0;
    let gnd = 0; // ground height under the aircraft (real-world terrain), m
    if (p) {
      psi = p.psi;
      // ground under the aircraft (world.heightAt: real terrain in the satellite and Google worlds)
      gnd = this._ground(p.e, -p.n);
      const skidAbove = p.alt + AIRCRAFT.SKID_Y - gnd;
      const G = SCENE.GROUND_FIT;
      if (isNum(p.gnd)) {
        this.groundRef = p.gnd - gnd; // the simulator's (the IG's) ground on the drawn one: same height above it
      } else if (num('sim.wow') >= 0.5 && skidAbove > G.RANGE[0] && skidAbove < G.RANGE[1]) {
        const want = skidAbove - clamp(skidAbove, -SKIDS.MAX_COMPRESSION, 0);
        this.groundRef += (want - this.groundRef) * Math.min(1, dt * G.RATE);
      }
      const y = p.alt - this.groundRef;
      this.heli.position.set(p.e, y, -p.n);
      this.heli.rotation.set(p.theta * D2R, -p.psi * D2R, -p.phi * D2R, 'YXZ');
      this._pushTrail(now, p.e, y, -p.n);
    }
    this.heli.updateMatrixWorld();
    if (this.obstacles) this.obstacles.update(this.groundRef);
    const hp = this.heli.position;
    const groundY = this._ground(hp.x, hp.z);

    // truth signals, smoothed between 30 Hz frames
    const k = 1 - Math.exp(-dt * SCENE.SIGNAL_RATE);
    const sm = (name, v) => {
      const o = this.sig[name];
      const n = isNum(o) ? o + (v - o) * k : v;
      this.sig[name] = n;
      return n;
    };
    let nr = S.get('sim.nr');
    if (!isNum(nr)) nr = S.get('fcs.nr');
    if (!isNum(nr)) nr = 0;
    const n1 = [num('sim.eng1_n1'), num('sim.eng2_n1')];
    const lit = [num('sim.eng1_running') > 0.5, num('sim.eng2_running') > 0.5];
    const day = this.sky.day;
    const L = LIGHTS.LANDING;
    const lampOn = day < L.NIGHT_BELOW;
    this.lamp.intensity = lampOn ? L.INTENSITY * (1 - day / L.NIGHT_BELOW) : 0;
    const camDist = this.camera.position.distanceTo(hp);
    this.model.update(dt, {
      nr,
      coll: sm('coll', num('sim.coll_deg')),
      lon: sm('lon', num('sim.lon_deg')),
      lat: sm('lat', num('sim.lat_deg')),
      tr: sm('tr', num('sim.tr_deg', AIRCRAFT.TR_PITCH0_DEG)),
      act: [sm('a0', num('sim.act_fwd')), sm('a1', num('sim.act_left')), sm('a2', num('sim.act_right')), sm('a3', num('sim.act_tail'))],
      flapF: sm('ff', num('sim.flap_fwd_deg')),
      flapR: sm('fr', num('sim.flap_right_deg')),
      coning: sm('cone', num('sim.coning_deg')),
      exposure: this.frameDt,
      groundAt: (x, z) => this._ground(x, z),
      night: 1 - day,
      lightsOn: nr > SCENE.LIGHTS_NR || n1[0] > SCENE.LIGHTS_N1 || n1[1] > SCENE.LIGHTS_N1,
      landingLight: lampOn,
      camDist,
    });
    const inside = this.mode === COCKPIT;
    this.cockpit.update(dt, now, inside);

    // contact shadow and height line
    const skidH = Math.max(0, hp.y + AIRCRAFT.SKID_Y - groundY);
    const CS = SHADOW.CONTACT;
    const B = SHADOW.BLOB;
    this.contact.position.set(hp.x, groundY + CS.LIFT, hp.z);
    this.contact.rotation.y = -psi * D2R;
    if (this.q.shadows) {
      this.contact.scale.set(CS.SIZE[0], CS.SIZE[1], 1);
      this.contact.material.opacity = CS.OPACITY * clamp(1 - skidH / CS.FADE_H, 0, 1);
    } else {
      const g = 1 + skidH * B.GROW_PER_M;
      this.contact.scale.set(B.SIZE[0] * g, B.SIZE[1] * g, 1);
      this.contact.material.opacity = clamp(B.OPACITY - skidH * B.FADE_PER_M, B.MIN, B.OPACITY);
    }
    this.contact.visible = this.contact.material.opacity > 0.01;
    this.dropLine.position.set(hp.x, groundY, hp.z);
    this.dropLine.scale.set(1, Math.max(0.01, skidH), 1);
    this.dropLine.visible = skidH > SCENE.DROP_LINE_MIN && !inside;

    // camera, world, sky and weather, downwash
    this._updateCamera(dt, psi);
    const wn = num('sim.wind_n');
    const we = num('sim.wind_e');
    const wind = { x: we, z: -wn };
    if (this.world) this.world.update(this.camera, dt);
    this.sky.update(Math.min(dt, 0.1), this.camera, hp, wind, now);
    const hub = this.model.bodyToWorld(0, AIRCRAFT.HUB_Y, 0, this._v[1]);
    const rain = this.sky.rainLevel;
    const surf = this.world.surfaceAt ? this.world.surfaceAt(-hp.z, hp.x) : null;
    this.downwash.update(Math.min(dt, 0.1), {
      hub, groundY, thrustKn: num('sim.thrust_kn'), inflow: num('sim.inflow'), nr,
      kind: surf === 'water' || rain > SCENE.WET_RAIN ? 'SPRAY' : surf === 'grass' ? 'GRASS' : 'DUST', wind,
    }, this.renderer.domElement.height, this.camera.fov);

    // sound
    const st = S.status;
    this.sound.update(dt, {
      nr, thrustKn: num('sim.thrust_kn'), trThrustKn: num('sim.tr_thrust_kn'), n1, lit,
      starter: [S.get('sim.eng1_starter'), S.get('sim.eng2_starter')],
      tas: num('sim.tas'), descent: num('sim.vd'), nz: num('sim.nz', 1), rain,
      range: this.camera.position.distanceTo(hub), inside, view: this.modeName, paused: !!(st && st.paused),
    });

    // world meshes receive the aircraft's shadow
    if (now - this.scanLast > SHADOW.RECEIVER_SCAN_MS) {
      this.scanLast = now;
      this._scanReceivers();
    }

    if (this.composer) this.composer.render(dt);
    else this.renderer.render(this.scene, this.camera);
  }

  _scanReceivers() {
    for (const c of this.scene.children) {
      if (c === this.heli) continue;
      c.traverse((o) => {
        if (!o.isMesh || o.receiveShadow) return;
        const m = o.material;
        if (!m || Array.isArray(m) || m.transparent || m.isShaderMaterial || m.isMeshBasicMaterial) return;
        o.receiveShadow = true;
      });
    }
  }

  _hud(p) {
    if (!this.hud) return;
    const S = this.store;
    const perf = `FPS ${Math.round(this.fps)}  GFX ${this.qName}${this.composer ? '+POST' : ''}`;
    const note = performance.now() < this.noteUntil ? `\n${this.note}` : '';
    if (!p) {
      this.hud.textContent = `CAM ${this.modeName}   ${perf}\nNO POSITION DATA${note}`;
      return;
    }
    const gs = S.get('sim.gs');
    const vd = S.get('sim.vd');
    // truth: the simulator's skid height above its ground (without sim.agl: above the drawn ground)
    let agl = S.get('sim.agl');
    if (!isNum(agl)) agl = p.alt + AIRCRAFT.SKID_Y - this._ground(p.e, -p.n);
    const sgn = (v, dp) => (isNum(v) ? (v >= 0 ? '+' : '') + v.toFixed(dp) : '---');
    this.hud.textContent =
      `CAM ${this.modeName}   TRUTH   ${perf}\n` +
      `N ${sgn(p.n, 1).padStart(8)} m   E ${sgn(p.e, 1).padStart(8)} m\n` +
      `ALT ${fmt(p.alt, 1).padStart(6)} m   AGL ${fmt(agl, 1).padStart(6)} m\n` +
      `HDG ${String(Math.round(wrap360(p.psi)) % 360).padStart(3, '0')}   GS ${fmt(gs * KT_PER_MPS, 0).padStart(3)} kt   VS ${sgn(isNum(vd) ? -vd : NaN, 1)} m/s` +
      note;
  }

  /** Mechanics state for tests and the console: swashplate, blades, fenestron, skids. */
  mechanics() {
    if (!this.ok) return null;
    const m = this.model;
    const r3 = (v) => Math.round(v * 1000) / 1000;
    const tilt = new THREE.Vector3(0, 1, 0).applyQuaternion(m.swS.quaternion);
    return {
      swashY: r3(m.swS.position.y),
      swashTiltFwdDeg: r3(Math.atan2(-tilt.z, tilt.y) / D2R), // plate normal leaning forward (-z)
      swashTiltRightDeg: r3(Math.atan2(tilt.x, tilt.y) / D2R),
      blades: (m.bladeState || []).map((b) => ({ psiDeg: r3(((b.psi / D2R) % 360 + 360) % 360), thetaDeg: r3(b.theta / D2R), betaDeg: r3(b.beta / D2R) })),
      tppFwdDeg: r3(-m.tpp.rotation.x / D2R),
      tppRightDeg: r3(-m.tpp.rotation.z / D2R),
      fanPitchDeg: r3(m.fanBlades[0].rotation.y / D2R),
      servoRodY: m.servos.map((s) => r3(s.rod.position.y)),
      pitchLinkLen: m.blades.map((b) => r3(b.link.scale.y)),
      tailRodX: r3(m.trRod.position.x - m.trRodX),
      skidComp: m.skids.map((s) => s.comp.map(r3)),
      blur: r3(m.blur),
      cockpit: this.cockpit ? {
        cyclicFwdDeg: r3(-this.cockpit.cyclics[1].rotation.x / D2R),
        cyclicRightDeg: r3(-this.cockpit.cyclics[1].rotation.z / D2R),
        collectiveDeg: r3(this.cockpit.collectives[1].rotation.x / D2R),
        rightPedalFwdDeg: r3(-this.cockpit.pedals[3].rotation.x / D2R),
      } : null,
    };
  }
}
