// 3D view: procedural terrain, helipad, buildings, trees and a primitive helicopter posed from truth,
// with the simulator's weather: sky and light by time of day and cloud, fog from the visibility, a
// cloud layer at the cloud base, rain, and the rain shaft of a microburst.
//
// Axes: simulator NED (north, east, down) and body FRD; three.js is right-handed with y up.
//   three.x = east, three.y = up (sim.alt), three.z = -north (south).
//   The model is built nose toward -z, right toward +x, up toward +y, so at psi = 0 it faces north.
//   Attitude (Z-Y-X yaw, pitch, roll in NED) maps to three.js Euler order 'YXZ':
//     yaw about +y by -psi, pitch about +x by +theta (nose up), roll about +z by -phi (right wing down).

import * as THREE from '../vendor/three.module.min.js';
import { clamp, isNum, D2R, fmt, wrap360, KT_PER_MPS } from './util.js';

const CAM_MODES = ['CHASE', 'COCKPIT', 'ORBIT'];
const TRAIL_MAX = 600; // points
const TRAIL_DT_MS = 100; // spacing of trail points (60 s of trail)
const INTERP_DELAY_MS = 50; // render this far behind the newest frame to interpolate 30 Hz data
const WORLD = 7000; // ground size, m
const ROTOR_VIS_HZ = 2.2; // visual main-rotor speed at 100 % NR (real speed would alias)
const RAIN_MAX = 4000; // rain streaks around the camera at full rain
const RAIN_BOX = 90; // m, side of the rain volume around the camera

function rng(seed) {
  let s = seed >>> 0 || 1;
  return () => (s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 4294967296;
}

function lerpAngle(a, b, f) {
  let d = ((b - a) % 360 + 540) % 360 - 180;
  return a + d * f;
}

function groundCanvas() {
  const N = 512;
  const c = document.createElement('canvas');
  c.width = c.height = N;
  const g = c.getContext('2d');
  g.fillStyle = '#58733f';
  g.fillRect(0, 0, N, N);
  const r = rng(7);
  for (let i = 0; i < 5000; i++) {
    const x = r() * N;
    const y = r() * N;
    const s = 1 + r() * 4;
    g.globalAlpha = 0.18 + r() * 0.2;
    g.fillStyle = `hsl(${78 + r() * 34},${22 + r() * 18}%,${24 + r() * 22}%)`;
    g.fillRect(x, y, s, s);
  }
  g.globalAlpha = 1;
  // grid line on the tile edge: one line every 50 m
  g.strokeStyle = 'rgba(235,245,220,0.22)';
  g.lineWidth = 3;
  g.strokeRect(0, 0, N, N);
  return c;
}

export class Scene3D {
  constructor(root, store) {
    this.root = root;
    this.store = store;
    this.ok = false;
    this.mode = 0;
    this.snaps = [];
    this.I = {};
    this.rotorAng = 0;
    this.tailAng = 0;
    this.groundRef = 0;
    this.orbit = { az: 2.4, el: 0.32, dist: 32 };
    this.camInit = false;
    this.trailN = 0;
    this.trailLast = 0;
    this.hudLast = 0;
    this.hud = root.querySelector('#hud3d');
    this.camBtn = root.querySelector('#cam-btn');
    this.msg = root.querySelector('#gl-msg');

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
    store.on('status', (s) => this.setWeather(s && s.env));

    const host = root.querySelector('#gl-host');
    try {
      this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    } catch (err) {
      this._fail('3D view unavailable: WebGL could not be started.\n' + ((err && err.message) || err) +
        '\n\nTelemetry, PFD and all panels keep working.');
      return;
    }
    const r = this.renderer;
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
    host.appendChild(r.domElement);
    r.domElement.addEventListener('webglcontextlost', (e) => {
      e.preventDefault();
      this._fail('3D view: WebGL context lost.');
    });

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(55, 1, 0.3, 6000);
    this.camera.position.set(0, 8, 30);
    this._buildWorld();
    this._buildHeli();
    this._buildTrail();
    this._buildWeather();
    this._setupOrbit(r.domElement);

    const ro = new ResizeObserver((ents) => {
      const cr = ents[ents.length - 1].contentRect;
      const w = Math.max(1, Math.floor(cr.width));
      const hh = Math.max(1, Math.floor(cr.height));
      r.setSize(w, hh, false);
      this.camera.aspect = w / hh;
      this.camera.updateProjectionMatrix();
    });
    ro.observe(host);
    this.ok = true;
    this._applyMode();
  }

  _fail(text) {
    this.ok = false;
    this.msg.textContent = text;
    this.msg.hidden = false;
  }

  _cacheIdx() {
    const S = this.store;
    const n = (k) => S.idx.get(k);
    this.I = {
      n: n('sim.pos_n'), e: n('sim.pos_e'), alt: n('sim.alt'),
      phi: n('sim.phi'), theta: n('sim.theta'), psi: n('sim.psi'),
    };
  }

  _onFrame() {
    const L = this.store.latest;
    const I = this.I;
    const g = (i) => (i === undefined ? NaN : L[i]);
    const s = {
      w: performance.now(),
      n: g(I.n), e: g(I.e), alt: g(I.alt),
      phi: g(I.phi), theta: g(I.theta), psi: g(I.psi),
    };
    if (!isNum(s.n) || !isNum(s.e) || !isNum(s.alt)) return;
    if (!isNum(s.phi)) s.phi = 0;
    if (!isNum(s.theta)) s.theta = 0;
    if (!isNum(s.psi)) s.psi = 0;
    const last = this.snaps[this.snaps.length - 1];
    if (last && Math.hypot(s.n - last.n, s.e - last.e, s.alt - last.alt) > 200) {
      this.snaps.length = 0; // teleport (reset): do not interpolate across it
      this._resetTrail();
      this.camInit = false;
    }
    this.snaps.push(s);
    if (this.snaps.length > 8) this.snaps.shift();
  }

  _pose(now) {
    const S = this.snaps;
    if (!S.length) return null;
    const rt = now - INTERP_DELAY_MS;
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
        };
      }
    }
    return S[S.length - 1];
  }

  // ---------------------------------------------------------------- world

  _buildWorld() {
    const scene = this.scene;
    const sky = new THREE.Color('#8aaed0');
    scene.background = sky.clone();
    scene.fog = new THREE.Fog(sky.clone(), 450, 3300);
    this.hemi = new THREE.HemisphereLight(0xe4f0ff, 0x3a4628, 1.7);
    scene.add(this.hemi);
    const sun = new THREE.DirectionalLight(0xfff2dc, 2.3);
    sun.position.set(-300, 520, 180);
    scene.add(sun);
    this.sun = sun;

    const tex = new THREE.CanvasTexture(groundCanvas());
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(WORLD / 50, WORLD / 50);
    tex.anisotropy = Math.min(8, this.renderer.capabilities.getMaxAnisotropy());
    tex.colorSpace = THREE.SRGBColorSpace;
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(WORLD, WORLD), new THREE.MeshLambertMaterial({ map: tex }));
    ground.rotation.x = -Math.PI / 2;
    scene.add(ground);

    const decalMats = new Map();
    const decal = (w, d, color, east, north, layer, rotDeg = 0, geo = null) => {
      const key = color + ':' + layer;
      let mat = decalMats.get(key);
      if (!mat) {
        mat = new THREE.MeshLambertMaterial({
          color, polygonOffset: true, polygonOffsetFactor: -layer, polygonOffsetUnits: -layer * 2,
        });
        decalMats.set(key, mat);
      }
      const m = new THREE.Mesh(geo || new THREE.PlaneGeometry(w, d), mat);
      m.rotation.set(-Math.PI / 2, rotDeg * D2R, 0, 'YXZ');
      m.position.set(east, 0.02 * layer, -north);
      scene.add(m);
      return m;
    };

    // fields
    const r = rng(42);
    const fieldCols = [0x6e7f3e, 0x8a8a4a, 0x4e6a34, 0x7d6b45, 0x5f7b3b, 0x93905a];
    for (let i = 0; i < 26; i++) {
      const ang = r() * Math.PI * 2;
      const dist = 320 + r() * 1900;
      decal(120 + r() * 300, 120 + r() * 300, fieldCols[i % fieldCols.length],
        Math.sin(ang) * dist, Math.cos(ang) * dist, 1, r() * 90);
    }
    // roads: north-south at east = 120 m, east-west at north = -60 m
    decal(9, WORLD, 0x3b3e41, 120, 0, 2);
    decal(WORLD, 9, 0x3b3e41, 0, -60, 2);
    decal(0.3, WORLD, 0xd8d8c8, 120, 0, 3);
    decal(WORLD, 0.3, 0xd8d8c8, 0, -60, 3);

    // helipad at the origin
    decal(34, 34, 0x9a9c97, 0, 0, 4);
    decal(0, 0, 0x3a3e43, 0, 0, 5, 0, new THREE.CircleGeometry(12, 48));
    decal(0, 0, 0xffd21f, 0, 0, 6, 0, new THREE.RingGeometry(10.4, 11.2, 48));
    decal(1.3, 7.5, 0xf4f4f4, -2.3, 0, 7);
    decal(1.3, 7.5, 0xf4f4f4, 2.3, 0, 7);
    decal(3.4, 1.3, 0xf4f4f4, 0, 0, 7);
    const lightMat = new THREE.MeshBasicMaterial({ color: 0x40ff60 });
    const lightGeo = new THREE.SphereGeometry(0.18, 8, 6);
    for (let i = 0; i < 12; i++) {
      const a = (i / 12) * Math.PI * 2;
      const m = new THREE.Mesh(lightGeo, lightMat);
      m.position.set(Math.sin(a) * 13.5, 0.15, Math.cos(a) * 13.5);
      scene.add(m);
    }
    // taxi strip from pad to the road
    decal(6, 50, 0x55585a, 0, -33, 3);

    // buildings
    const box = new THREE.BoxGeometry(1, 1, 1);
    box.translate(0, 0.5, 0);
    const bcols = [0xb9b3a6, 0x9fa4a8, 0xc8bca4, 0x8c8f93, 0xa99f8c, 0xd2cfc6, 0x7f8790];
    const bmats = bcols.map((c) => new THREE.MeshLambertMaterial({ color: c }));
    const addBox = (east, north, w, d, hgt, mat, rot = 0) => {
      const m = new THREE.Mesh(box, mat);
      m.scale.set(w, hgt, d);
      m.position.set(east, 0, -north);
      m.rotation.y = rot;
      scene.add(m);
      return m;
    };
    const towns = [[380, 260, 16], [-540, -330, 14], [190, -780, 12], [-260, 620, 10], [900, -150, 9]];
    for (const [tn, te, cnt] of towns) {
      for (let i = 0; i < cnt; i++) {
        const n = tn + (i % 4) * 30 + (r() - 0.5) * 8;
        const e = te + Math.floor(i / 4) * 32 + (r() - 0.5) * 8;
        addBox(e, n, 10 + r() * 14, 10 + r() * 14, 6 + r() * 30 * (r() < 0.2 ? 2 : 1), bmats[Math.floor(r() * bmats.length)]);
      }
    }
    // hangar and tower next to the pad
    addBox(-58, 12, 28, 22, 10, bmats[3]);
    const roof = new THREE.Mesh(new THREE.CylinderGeometry(11, 11, 28, 16, 1, false, 0, Math.PI),
      new THREE.MeshLambertMaterial({ color: 0x6f767c }));
    roof.rotation.set(0, 0, Math.PI / 2); // axis east-west, curved half on top
    roof.scale.set(0.35, 1, 1); // local x becomes height after the rotation
    roof.position.set(-58, 10, -12);
    scene.add(roof);
    const tower = new THREE.Mesh(new THREE.CylinderGeometry(2.6, 3.2, 16, 12), bmats[5]);
    tower.position.set(-42, 8, 34);
    scene.add(tower);
    const cab = new THREE.Mesh(new THREE.CylinderGeometry(4, 3.4, 3.2, 8),
      new THREE.MeshPhongMaterial({ color: 0x26435c, shininess: 80 }));
    cab.position.set(-42, 17.6, 34);
    scene.add(cab);
    // fuel tanks
    const tankMat = new THREE.MeshLambertMaterial({ color: 0xdedede });
    for (let i = 0; i < 3; i++) {
      const t = new THREE.Mesh(new THREE.CylinderGeometry(3, 3, 6, 16), tankMat);
      t.position.set(-80 - i * 8, 3, 40);
      scene.add(t);
    }
    // radio masts (height references)
    const mastMat = new THREE.MeshLambertMaterial({ color: 0xc0392b });
    const tipMat = new THREE.MeshBasicMaterial({ color: 0xff2020 });
    for (const [n, e, hgt] of [[-220, 310, 70], [520, -420, 90], [80, 700, 60]]) {
      const m = new THREE.Mesh(new THREE.CylinderGeometry(0.4, 0.8, hgt, 6), mastMat);
      m.position.set(e, hgt / 2, -n);
      scene.add(m);
      const tip = new THREE.Mesh(new THREE.SphereGeometry(1.2, 8, 6), tipMat);
      tip.position.set(e, hgt + 0.8, -n);
      scene.add(tip);
    }

    // trees (instanced)
    const N = 520;
    const trunkG = new THREE.CylinderGeometry(0.2, 0.32, 2.6, 5);
    trunkG.translate(0, 1.3, 0);
    const crownG = new THREE.ConeGeometry(1.9, 5.6, 7);
    crownG.translate(0, 4.8, 0);
    const trunks = new THREE.InstancedMesh(trunkG, new THREE.MeshLambertMaterial({ color: 0x5b4330 }), N);
    const crowns = new THREE.InstancedMesh(crownG, new THREE.MeshLambertMaterial({ color: 0xffffff }), N);
    const centres = [];
    for (let i = 0; i < 16; i++) {
      const a = r() * Math.PI * 2;
      const d = 90 + r() * 1300;
      centres.push([Math.cos(a) * d, Math.sin(a) * d]);
    }
    const mtx = new THREE.Matrix4();
    const q = new THREE.Quaternion();
    const pos = new THREE.Vector3();
    const scl = new THREE.Vector3();
    const col = new THREE.Color();
    let placed = 0;
    for (let tries = 0; placed < N && tries < N * 6; tries++) {
      const [cn, ce] = centres[tries % centres.length];
      const n = cn + (r() + r() + r() - 1.5) * 90;
      const e = ce + (r() + r() + r() - 1.5) * 90;
      if (Math.hypot(n, e) < 45 || Math.abs(e - 120) < 9 || Math.abs(n + 60) < 9) continue;
      if (e < -30 && e > -110 && n > -10 && n < 60) continue; // hangar area
      const s = 0.7 + r() * 0.9;
      pos.set(e, 0, -n);
      scl.set(s, s * (0.85 + r() * 0.4), s);
      q.setFromAxisAngle(new THREE.Vector3(0, 1, 0), r() * 6.28);
      mtx.compose(pos, q, scl);
      trunks.setMatrixAt(placed, mtx);
      crowns.setMatrixAt(placed, mtx);
      col.setHSL(0.25 + r() * 0.08, 0.42 + r() * 0.15, 0.2 + r() * 0.1);
      crowns.setColorAt(placed, col);
      placed++;
    }
    trunks.count = crowns.count = placed;
    trunks.instanceMatrix.needsUpdate = true;
    crowns.instanceMatrix.needsUpdate = true;
    if (crowns.instanceColor) crowns.instanceColor.needsUpdate = true;
    scene.add(trunks, crowns);

    // distant hills
    const hillMat = new THREE.MeshLambertMaterial({ color: 0x55703f, flatShading: true });
    for (let i = 0; i < 14; i++) {
      const a = (i / 14) * Math.PI * 2 + r() * 0.3;
      const d = 2300 + r() * 700;
      const rad = 260 + r() * 380;
      const hill = new THREE.Mesh(new THREE.ConeGeometry(rad, 70 + r() * 170, 9, 1), hillMat);
      hill.position.set(Math.sin(a) * d, 0, Math.cos(a) * d);
      scene.add(hill);
    }
  }

  // ---------------------------------------------------------------- helicopter

  _buildHeli() {
    const heli = new THREE.Group(); // pose; origin at the skid bottoms
    const body = new THREE.Group(); // hidden in cockpit view
    heli.add(body);
    const paint = new THREE.MeshPhongMaterial({ color: 0xe8ecef, shininess: 50 });
    const accent = new THREE.MeshPhongMaterial({ color: 0xff7a1a, shininess: 30 });
    const dark = new THREE.MeshPhongMaterial({ color: 0x2b3036, shininess: 20 });
    const glass = new THREE.MeshPhongMaterial({ color: 0x14304a, specular: 0x9fc4e6, shininess: 100 });
    const add = (parent, geo, mat, x, y, z, rx = 0, ry = 0, rz = 0) => {
      const m = new THREE.Mesh(geo, mat);
      m.position.set(x, y, z);
      m.rotation.set(rx, ry, rz);
      parent.add(m);
      return m;
    };

    // fuselage (capsule along z), canopy, engine deck
    const fus = add(body, new THREE.CapsuleGeometry(0.95, 2.6, 6, 16), paint, 0, 1.45, 0, Math.PI / 2);
    fus.scale.set(0.95, 1, 1.12);
    const canopy = add(body, new THREE.SphereGeometry(0.88, 18, 12), glass, 0, 1.62, -1.55);
    canopy.scale.set(1.0, 0.82, 1.05);
    add(body, new THREE.BoxGeometry(1.15, 0.55, 2.1), paint, 0, 2.45, 0.35);
    add(body, new THREE.BoxGeometry(1.9, 0.12, 2.6), accent, 0, 1.2, 0.2); // belly stripe
    // tail boom, fin, stabiliser
    add(body, new THREE.CylinderGeometry(0.32, 0.15, 6.0, 12), paint, 0, 1.78, 4.9, -Math.PI / 2);
    add(body, new THREE.BoxGeometry(0.12, 1.7, 1.05), accent, 0, 2.35, 7.65, 0.35); // swept back
    add(body, new THREE.BoxGeometry(2.5, 0.07, 0.55), paint, 0, 1.78, 6.6);
    // nav lights on stabiliser tips (red left, green right)
    add(body, new THREE.SphereGeometry(0.09, 8, 6), new THREE.MeshBasicMaterial({ color: 0xff2020 }), -1.27, 1.8, 6.6);
    add(body, new THREE.SphereGeometry(0.09, 8, 6), new THREE.MeshBasicMaterial({ color: 0x20ff40 }), 1.27, 1.8, 6.6);
    // skids and cross tubes
    for (const s of [-1, 1]) {
      add(body, new THREE.CylinderGeometry(0.065, 0.065, 3.9, 8), dark, s * 1.05, 0.07, -0.15, Math.PI / 2);
      add(body, new THREE.CylinderGeometry(0.065, 0.065, 0.55, 8), dark, s * 1.05, 0.2, -2.25, -0.9);
      for (const z of [-1.0, 0.9]) {
        add(body, new THREE.CylinderGeometry(0.05, 0.05, 1.15, 8), dark, s * 0.86, 0.55, z, 0, 0, s * 0.42);
      }
    }
    // mast
    add(heli, new THREE.CylinderGeometry(0.11, 0.13, 0.55, 10), dark, 0, 2.95, 0);

    // main rotor: tilt group (cyclic) -> spin group (blades + disc)
    const rotorTilt = new THREE.Group();
    rotorTilt.position.set(0, 3.2, 0);
    heli.add(rotorTilt);
    const rotorSpin = new THREE.Group();
    rotorTilt.add(rotorSpin);
    add(rotorSpin, new THREE.CylinderGeometry(0.28, 0.28, 0.22, 12), dark, 0, 0, 0);
    const bladeGeo = new THREE.BoxGeometry(0.34, 0.05, 5.3);
    bladeGeo.translate(0, 0, 2.85);
    const bladeMat = new THREE.MeshPhongMaterial({ color: 0x24282c, shininess: 10 });
    for (let i = 0; i < 4; i++) add(rotorSpin, bladeGeo, bladeMat, 0, 0, 0, 0, (i * Math.PI) / 2);
    const discMat = new THREE.MeshBasicMaterial({
      color: 0x1a1d20, transparent: true, opacity: 0.15, side: THREE.DoubleSide, depthWrite: false,
    });
    const disc = add(rotorTilt, new THREE.CircleGeometry(5.5, 48), discMat, 0, 0.02, 0, -Math.PI / 2);
    disc.renderOrder = 2;

    // tail rotor on the left of the fin, spinning about x
    const tail = new THREE.Group();
    tail.position.set(-0.2, 2.55, 7.85);
    heli.add(tail);
    const tailSpin = new THREE.Group();
    tail.add(tailSpin);
    const tbGeo = new THREE.BoxGeometry(0.04, 1.55, 0.14);
    add(tailSpin, tbGeo, bladeMat, 0, 0, 0);
    add(tailSpin, tbGeo, bladeMat, 0, 0, 0, Math.PI / 2);
    const tdisc = add(tail, new THREE.CircleGeometry(0.78, 24), discMat, -0.02, 0, 0, 0, Math.PI / 2);
    tdisc.renderOrder = 2;

    this.heli = heli;
    this.body = body;
    this.rotorTilt = rotorTilt;
    this.rotorSpin = rotorSpin;
    this.tailSpin = tailSpin;
    this.discMat = discMat;
    this.scene.add(heli);

    // blob shadow and height line
    const shadow = new THREE.Mesh(new THREE.CircleGeometry(1, 32), new THREE.MeshBasicMaterial({
      color: 0x000000, transparent: true, opacity: 0.4, depthWrite: false,
      polygonOffset: true, polygonOffsetFactor: -10, polygonOffsetUnits: -20,
    }));
    shadow.rotation.order = 'YXZ';
    shadow.rotation.x = -Math.PI / 2;
    this.shadow = shadow;
    this.scene.add(shadow);
    const lg = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 1, 0)]);
    this.dropLine = new THREE.Line(lg, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.35 }));
    this.dropLine.frustumCulled = false;
    this.scene.add(this.dropLine);
  }

  _buildTrail() {
    const g = new THREE.BufferGeometry();
    this.trailPos = new Float32Array(TRAIL_MAX * 3);
    this.trailAttr = new THREE.BufferAttribute(this.trailPos, 3);
    this.trailAttr.setUsage(THREE.DynamicDrawUsage);
    g.setAttribute('position', this.trailAttr);
    g.setDrawRange(0, 0);
    this.trail = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0x38d8ff, transparent: true, opacity: 0.9 }));
    this.trail.frustumCulled = false;
    this.scene.add(this.trail);
  }

  _resetTrail() {
    this.trailN = 0;
    if (this.trail) this.trail.geometry.setDrawRange(0, 0);
  }

  _pushTrail(now, x, y, z) {
    if (now - this.trailLast < TRAIL_DT_MS) return;
    const P = this.trailPos;
    let n = this.trailN;
    if (n > 0) {
      const j = (n - 1) * 3;
      if (Math.hypot(P[j] - x, P[j + 1] - y, P[j + 2] - z) < 0.15) return;
    }
    this.trailLast = now;
    if (n === TRAIL_MAX) {
      P.copyWithin(0, 3);
      n--;
    }
    P[n * 3] = x;
    P[n * 3 + 1] = y + 0.9;
    P[n * 3 + 2] = z;
    this.trailN = n + 1;
    this.trailAttr.needsUpdate = true;
    this.trail.geometry.setDrawRange(0, this.trailN);
  }

  // ---------------------------------------------------------------- camera

  _setupOrbit(el) {
    let drag = null;
    el.addEventListener('pointerdown', (e) => {
      drag = { x: e.clientX, y: e.clientY };
      el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.x;
      const dy = e.clientY - drag.y;
      if (this.mode !== 2 && Math.hypot(dx, dy) > 4) this.setMode(2);
      if (this.mode === 2) {
        this.orbit.az -= dx * 0.006;
        this.orbit.el = clamp(this.orbit.el + dy * 0.005, 0.03, 1.5);
      }
      drag = { x: e.clientX, y: e.clientY };
    });
    const end = () => {
      drag = null;
    };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
    el.addEventListener('wheel', (e) => {
      e.preventDefault();
      if (this.mode !== 2) this.setMode(2);
      this.orbit.dist = clamp(this.orbit.dist * Math.exp(e.deltaY * 0.0012), 6, 600);
    }, { passive: false });
  }

  cycleCamera() {
    this.setMode((this.mode + 1) % CAM_MODES.length);
  }

  setMode(m) {
    this.mode = m;
    this.camInit = false;
    this._applyMode();
  }

  get modeName() {
    return CAM_MODES[this.mode];
  }

  _applyMode() {
    if (this.camBtn) this.camBtn.textContent = 'CAM: ' + CAM_MODES[this.mode];
    if (!this.ok) return;
    this.body.visible = this.mode !== 1;
    this.camera.fov = this.mode === 1 ? 72 : this.mode === 0 ? 55 : 50;
    this.camera.near = this.mode === 1 ? 0.1 : 0.3;
    this.camera.updateProjectionMatrix();
  }

  _updateCamera(dt, hp, psi) {
    const cam = this.camera;
    const target = new THREE.Vector3(hp.x, hp.y + 1.6, hp.z);
    if (this.mode === 0) {
      const yaw = -psi * D2R;
      const off = new THREE.Vector3(0, 5.5, 19).applyAxisAngle(new THREE.Vector3(0, 1, 0), yaw);
      const want = target.clone().add(off);
      if (!this.camInit || cam.position.distanceTo(want) > 250) {
        cam.position.copy(want);
        this.lookAt = target.clone();
        this.camInit = true;
      } else {
        cam.position.lerp(want, 1 - Math.exp(-dt * 3.0));
        this.lookAt.lerp(target, 1 - Math.exp(-dt * 12));
      }
      cam.position.y = Math.max(cam.position.y, 0.8);
      cam.lookAt(this.lookAt);
    } else if (this.mode === 1) {
      const q = this.heli.quaternion;
      const eye = new THREE.Vector3(0, 1.8, -2.75).applyQuaternion(q).add(this.heli.position);
      cam.position.copy(eye);
      cam.quaternion.copy(q).multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -7 * D2R));
    } else {
      const o = this.orbit;
      cam.position.set(
        target.x + o.dist * Math.cos(o.el) * Math.sin(o.az),
        target.y + o.dist * Math.sin(o.el),
        target.z + o.dist * Math.cos(o.el) * Math.cos(o.az));
      cam.position.y = Math.max(cam.position.y, 0.5);
      cam.lookAt(target);
      this.camInit = true;
    }
  }

  // ---------------------------------------------------------------- weather

  _cloudTexture(cover) {
    const N = 512;
    const c = this.cloudCanvas || (this.cloudCanvas = document.createElement('canvas'));
    c.width = c.height = N;
    const g = c.getContext('2d');
    g.clearRect(0, 0, N, N);
    const r = rng(11);
    const n = Math.round(40 + 520 * cover);
    for (let i = 0; i < n; i++) {
      const x = r() * N;
      const y = r() * N;
      const rad = 14 + r() * (40 + 50 * cover);
      const a = 0.25 + 0.35 * r();
      for (const dx of [-N, 0, N]) {
        for (const dy of [-N, 0, N]) {
          if (x + dx + rad < 0 || x + dx - rad > N || y + dy + rad < 0 || y + dy - rad > N) continue;
          const grd = g.createRadialGradient(x + dx, y + dy, 0, x + dx, y + dy, rad);
          grd.addColorStop(0, `rgba(255,255,255,${a})`);
          grd.addColorStop(1, 'rgba(255,255,255,0)');
          g.fillStyle = grd;
          g.fillRect(x + dx - rad, y + dy - rad, 2 * rad, 2 * rad);
        }
      }
    }
    return c;
  }

  _buildWeather() {
    const scene = this.scene;
    // cloud layer at the cloud base, tiled soft blobs
    this.cloudTex = new THREE.CanvasTexture(this._cloudTexture(0.25));
    this.cloudTex.wrapS = this.cloudTex.wrapT = THREE.RepeatWrapping;
    this.cloudTex.repeat.set(7, 7);
    this.cloudTex.colorSpace = THREE.SRGBColorSpace;
    this.cloudCover = 0.25;
    this.cloudMat = new THREE.MeshBasicMaterial({
      map: this.cloudTex, transparent: true, depthWrite: false, side: THREE.DoubleSide, opacity: 0.9,
    });
    this.clouds = new THREE.Mesh(new THREE.PlaneGeometry(16000, 16000), this.cloudMat);
    this.clouds.rotation.x = -Math.PI / 2;
    this.clouds.position.y = 1500;
    this.clouds.renderOrder = 2;
    scene.add(this.clouds);

    // rain: short streaks in a box that follows the camera
    const pos = new Float32Array(RAIN_MAX * 6);
    this.rainGeo = new THREE.BufferGeometry();
    this.rainGeo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    this.rainGeo.setDrawRange(0, 0);
    this.rainP = new Float32Array(RAIN_MAX * 3);
    const r = rng(3);
    for (let i = 0; i < RAIN_MAX * 3; i++) this.rainP[i] = (r() - 0.5) * RAIN_BOX;
    this.rain = new THREE.LineSegments(this.rainGeo,
      new THREE.LineBasicMaterial({ color: 0xb4c2d0, transparent: true, opacity: 0.5, depthWrite: false }));
    this.rain.frustumCulled = false;
    scene.add(this.rain);
    this.rainLevel = 0;

    // microburst: a dark rain shaft from the cloud to the ground
    this.mbShaft = new THREE.Mesh(new THREE.CylinderGeometry(1, 1.35, 1, 48, 1, true),
      new THREE.MeshBasicMaterial({ color: 0x59636e, transparent: true, opacity: 0.32, depthWrite: false, side: THREE.DoubleSide }));
    this.mbShaft.visible = false;
    scene.add(this.mbShaft);
    this.mbRing = new THREE.Mesh(new THREE.RingGeometry(0.98, 1.0, 64),
      new THREE.MeshBasicMaterial({ color: 0xffb526, transparent: true, opacity: 0.55, depthWrite: false }));
    this.mbRing.rotation.x = -Math.PI / 2;
    this.mbRing.position.y = 0.4;
    this.mbRing.visible = false;
    scene.add(this.mbRing);

    // landing light, on at night
    this.lamp = new THREE.SpotLight(0xfff1d8, 0, 0, 0.42, 0.55, 2);
    this.lamp.position.set(0, -0.6, -2.4);
    this.lamp.target.position.set(0, -10, -16);
    this.heli.add(this.lamp);
    this.heli.add(this.lamp.target);

    this.wind = { n: 0, e: 0 };
    this.setWeather({ hour: 12, cloud_cover: 0.25, cloud_base: 1500, vis: 20000, rain: 0, microburst: null });
  }

  /** Apply the simulator's weather (status.env, 4 Hz). */
  setWeather(env) {
    if (!this.ok || !env) return;
    const hour = isNum(env.hour) ? env.hour : 12;
    const cover = clamp(isNum(env.cloud_cover) ? env.cloud_cover : 0.25, 0, 1);
    const rain = clamp(isNum(env.rain) ? env.rain : 0, 0, 1);
    const vis = isNum(env.vis) ? env.vis : 20000;
    const base = isNum(env.cloud_base) ? env.cloud_base : 1500;
    const key = [hour, cover, rain, vis, base].map((v) => v.toFixed(2)).join('|');
    if (key !== this.wxKey) {
      this.wxKey = key;
      // sun: up at 06:00, highest at noon, down at 18:00
      const elev = Math.sin(((hour - 6) / 12) * Math.PI);
      const day = clamp(elev * 1.8 + 0.2, 0, 1);
      const dusk = elev > -0.3 ? clamp(1 - Math.abs(elev) * 3.5, 0, 1) : 0;
      const sky = new THREE.Color('#060a12').lerp(new THREE.Color('#8aaed0'), day)
        .lerp(new THREE.Color('#d48c5a'), dusk * 0.5);
      const overcast = new THREE.Color('#7b838c').multiplyScalar(0.12 + 0.88 * day);
      sky.lerp(overcast, clamp(cover * 0.7 + rain * 0.3, 0, 0.92));
      const murk = clamp(1 - vis / 5000, 0, 1);
      const fogCol = sky.clone().lerp(new THREE.Color('#9aa3ab').multiplyScalar(0.12 + 0.88 * day), murk * 0.6);
      this.scene.background.copy(murk > 0.5 ? fogCol : sky);
      this.scene.fog.color.copy(fogCol);
      const far = clamp(vis * 1.15, 120, 3300);
      this.scene.fog.far = far;
      this.scene.fog.near = clamp(far * 0.12, 8, 450);
      this.hemi.intensity = 0.12 + 1.58 * day * (1 - 0.35 * cover);
      this.sun.intensity = 2.3 * day * (1 - 0.75 * cover) * (1 - 0.4 * rain);
      this.sun.color.set('#fff2dc').lerp(new THREE.Color('#ffb06a'), dusk * 0.7);
      const az = ((hour - 12) / 24) * Math.PI * 2;
      this.sun.position.set(-Math.sin(az) * 500, 80 + Math.max(elev, 0.05) * 520, Math.cos(az) * 300);
      // clouds
      if (Math.abs(cover - this.cloudCover) > 0.04) {
        this.cloudCover = cover;
        this._cloudTexture(cover);
        this.cloudTex.needsUpdate = true;
      }
      this.clouds.visible = cover > 0.03;
      this.clouds.position.y = clamp(base, 30, 5500);
      this.cloudMat.color.set('#ffffff').multiplyScalar(0.1 + 0.9 * day).lerp(new THREE.Color('#5d646c'), rain * 0.6);
      this.cloudMat.opacity = 0.55 + 0.45 * cover;
      this.lamp.intensity = day < 0.35 ? 9000 * (1 - day / 0.35) : 0;
      this.rainLevel = rain;
    }
    const mb = env.microburst;
    this.mbShaft.visible = !!mb;
    this.mbRing.visible = !!mb;
    if (mb) {
      const top = clamp(base, 150, 2500);
      this.mbShaft.scale.set(mb.radius * 0.6, top, mb.radius * 0.6);
      this.mbShaft.position.set(mb.e, top / 2, -mb.n);
      this.mbRing.scale.set(mb.radius * 1.4, mb.radius * 1.4, 1);
      this.mbRing.position.set(mb.e, 0.4, -mb.n);
    }
  }

  _rainStep(dt) {
    const n = Math.round(RAIN_MAX * this.rainLevel);
    this.rain.visible = n > 0;
    if (!n) return;
    const P = this.rainP;
    const pos = this.rainGeo.attributes.position.array;
    const c = this.camera.position;
    const half = RAIN_BOX / 2;
    const S = this.store;
    const wn = S.get('sim.wind_n');
    const we = S.get('sim.wind_e');
    const vx = isNum(we) ? we : 0; // three.x = east
    const vz = isNum(wn) ? -wn : 0; // three.z = -north
    const fall = 9;
    const wrapC = (v, ctr) => ctr + ((((v - ctr) % RAIN_BOX) + RAIN_BOX * 1.5) % RAIN_BOX) - half;
    for (let i = 0; i < n; i++) {
      const k = i * 3;
      let x = P[k] + vx * dt;
      let y = P[k + 1] - fall * dt;
      let z = P[k + 2] + vz * dt;
      x = wrapC(x, c.x);
      y = wrapC(y, c.y);
      z = wrapC(z, c.z);
      P[k] = x;
      P[k + 1] = y;
      P[k + 2] = z;
      const j = i * 6;
      pos[j] = x;
      pos[j + 1] = y;
      pos[j + 2] = z;
      pos[j + 3] = x - vx * 0.06;
      pos[j + 4] = y + fall * 0.08;
      pos[j + 5] = z - vz * 0.06;
    }
    this.rainGeo.setDrawRange(0, n * 2);
    this.rainGeo.attributes.position.needsUpdate = true;
  }

  // ---------------------------------------------------------------- per frame

  update(dt, now) {
    const p = this._pose(now);
    const S = this.store;
    if (now - this.hudLast > 100) {
      this.hudLast = now;
      this._hud(p);
    }
    if (!this.ok) return;

    let x = 0;
    let y = 0;
    let z = 0;
    let psi = 0;
    if (p) {
      const wow = S.get('sim.wow');
      // sim.alt's reference point is not defined by the ICD: learn it while on the ground so the
      // skids sit on the ground whatever the simulator uses (skids, CG, ...).
      if (wow >= 0.5 && p.alt > -1 && p.alt < 3) this.groundRef += (p.alt - this.groundRef) * Math.min(1, dt * 3);
      x = p.e;
      y = p.alt - this.groundRef;
      z = -p.n;
      psi = p.psi;
      this.heli.position.set(x, y, z);
      this.heli.rotation.set(p.theta * D2R, -p.psi * D2R, -p.phi * D2R, 'YXZ');
      this._pushTrail(now, x, y, z);
    }

    // rotor: speed from NR, disc tilt from cyclic blade pitch (assumed + = forward / right)
    let nr = S.get('sim.nr');
    if (!isNum(nr)) nr = S.get('fcs.nr');
    if (!isNum(nr)) nr = 0;
    const spin = clamp(nr, 0, 130) / 100;
    this.rotorAng = (this.rotorAng + dt * spin * ROTOR_VIS_HZ * Math.PI * 2) % (Math.PI * 2);
    this.tailAng = (this.tailAng + dt * spin * ROTOR_VIS_HZ * 4.7 * Math.PI * 2) % (Math.PI * 2);
    this.rotorSpin.rotation.y = -this.rotorAng; // counter-clockwise seen from above
    this.tailSpin.rotation.x = this.tailAng;
    this.discMat.opacity = 0.05 + 0.17 * clamp(spin, 0, 1);
    const lon = S.get('sim.lon_deg');
    const lat = S.get('sim.lat_deg');
    this.rotorTilt.rotation.set(
      -clamp(isNum(lon) ? lon * 0.6 : 0, -8, 8) * D2R, 0,
      -clamp(isNum(lat) ? lat * 0.6 : 0, -8, 8) * D2R);

    // shadow and drop line
    const hgt = Math.max(0, y);
    this.shadow.position.set(x, 0.05, z);
    this.shadow.rotation.y = -psi * D2R;
    const sc = 1 + hgt * 0.01;
    this.shadow.scale.set(1.6 * sc, 4.2 * sc, 1);
    this.shadow.material.opacity = clamp(0.42 - hgt * 0.003, 0.08, 0.42);
    this.dropLine.position.set(x, 0, z);
    this.dropLine.scale.set(1, Math.max(0.01, hgt), 1);
    this.dropLine.visible = hgt > 1.5;

    this._updateCamera(dt, this.heli.position, psi);
    this._rainStep(Math.min(dt, 0.1));
    this.renderer.render(this.scene, this.camera);
  }

  _hud(p) {
    if (!this.hud) return;
    const S = this.store;
    if (!p) {
      this.hud.textContent = `CAM ${this.modeName}\nNO POSITION DATA`;
      return;
    }
    const gs = S.get('sim.gs');
    const vd = S.get('sim.vd');
    const agl = S.get('fcs.agl');
    const sgn = (v, dp) => (isNum(v) ? (v >= 0 ? '+' : '') + v.toFixed(dp) : '---');
    this.hud.textContent =
      `CAM ${this.modeName}   TRUTH\n` +
      `N ${sgn(p.n, 1).padStart(8)} m   E ${sgn(p.e, 1).padStart(8)} m\n` +
      `ALT ${fmt(p.alt, 1).padStart(6)} m   AGL ${fmt(agl, 1).padStart(6)} m\n` +
      `HDG ${String(Math.round(wrap360(p.psi)) % 360).padStart(3, '0')}   GS ${fmt(gs * KT_PER_MPS, 0).padStart(3)} kt   VS ${sgn(isNum(vd) ? -vd : NaN, 1)} m/s`;
  }
}
