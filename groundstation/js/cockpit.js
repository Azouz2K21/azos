// Cockpit interior of the 3D model, an H135-class layout without branding:
//   * instrument panel (shaped to the cabin, with depth) with three display bezels (soft keys,
//     knobs), a standby instrument and the master warning / caution lamps, under a glareshield;
//   * centre stack with the crew alerting display and the engine control switches;
//   * centre console with the radio control panel, the FMS control and display unit and the
//     audio panel; overhead console with switch rows and circuit breakers;
//   * two crew seats with five-point harnesses;
//   * the pilot's controls (cyclic, collective, pedals) moving with the inputs the flight control
//     system received (fcs.pilot_lon / lat / coll / ped).
// The live displays (displays.js, the same code as display.html) are drawn into canvas textures on
// the screen meshes SCREEN_PFD, SCREEN_ND, SCREEN_ENG, SCREEN_CAS and SCREEN_STBY (the standby
// shows the PFD page). Each screen is its own node and material with uv (0,0) at the top-left of
// the picture and (1,1) at the bottom-right, so another renderer can put a live texture on it
// (docs/design/heli-model.md). The windscreen frame and posts are the airframe (heli_model.js).
// Dimensions, colours and layout: visual_config.js (COCKPIT, DISPLAYS).

import * as THREE from '../vendor/three.module.min.js';
import { FixedDisplay } from './displays.js';
import { bodyV as V, seeded, cabinInnerHalfWidth, cabinInnerTop } from './heli_model.js';
import { clamp, isNum, D2R } from './util.js';
import { AIRCRAFT, CABIN, COCKPIT as C } from './visual_config.js';

const K = C.COLORS;
const SEAT_Z = [-AIRCRAFT.EYE[2], AIRCRAFT.EYE[2]]; // left (copilot) and right (pilot) seat centre lines
const SEAT_NAMES = ['left', 'right'];
const FLOOR_Y = CABIN.FLOOR.Y + CABIN.FLOOR.SIZE[1] / 2; // top of the cabin floor, m
const X_AXIS = new THREE.Vector3(1, 0, 0);
const UP = new THREE.Vector3(0, 1, 0);
const HALF_PI = Math.PI / 2;
// screen -> display page drawn on it
const SCREEN_PAGE = { ND: 'nd', ENG: 'eng', PFD: 'pfd', CAS: 'cas', STBY: 'pfd' };

// ------------------------------------------------------------------ geometry helpers

function canvas(w, h) {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  return c;
}

function canvasTexture(c, flipY = true) {
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = C.TEX_ANISOTROPY;
  t.flipY = flipY;
  return t;
}

/** Transform a geometry in place: position, Euler rotation (rad), scale. */
function xf(g, pos = [0, 0, 0], rot = [0, 0, 0], scale = [1, 1, 1]) {
  g.applyMatrix4(new THREE.Matrix4().compose(
    new THREE.Vector3(...pos), new THREE.Quaternion().setFromEuler(new THREE.Euler(...rot)), new THREE.Vector3(...scale)));
  return g;
}

/**
 * One indexed geometry (position, normal, uv) from several, for one mesh per material; vertices
 * with the same position, normal and uv are shared (extruded parts come unindexed).
 */
function merge(geos) {
  const pos = [];
  const nor = [];
  const uv = [];
  const index = [];
  const seen = new Map();
  const q = (v, k) => Math.round(v * k);
  for (const g of geos) {
    if (!g.attributes.normal) g.computeVertexNormals();
    const P = g.attributes.position;
    const N = g.attributes.normal;
    const U = g.attributes.uv;
    const idx = g.index ? g.index.array : null;
    const n = idx ? idx.length : P.count;
    for (let i = 0; i < n; i++) {
      const v = idx ? idx[i] : i;
      const p = [P.getX(v), P.getY(v), P.getZ(v)];
      const nn = [N.getX(v), N.getY(v), N.getZ(v)];
      const t = U ? [U.getX(v), U.getY(v)] : [0, 0];
      const key = `${q(p[0], 1e5)},${q(p[1], 1e5)},${q(p[2], 1e5)},${q(nn[0], 1e3)},${q(nn[1], 1e3)},${q(nn[2], 1e3)},${q(t[0], 1e4)},${q(t[1], 1e4)}`;
      let k = seen.get(key);
      if (k === undefined) {
        k = seen.size;
        seen.set(key, k);
        pos.push(...p);
        nor.push(...nn);
        uv.push(...t);
      }
      index.push(k);
    }
  }
  const m = new THREE.BufferGeometry();
  m.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  m.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  m.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  m.setIndex(index);
  return m;
}

/** Rounded rectangle w x h centred on the origin, corner radius r. */
function rrect(w, h, r) {
  const s = new THREE.Shape();
  const x = -w / 2;
  const y = -h / 2;
  const q = Math.min(r, w / 2, h / 2);
  s.moveTo(x + q, y);
  s.lineTo(x + w - q, y);
  s.quadraticCurveTo(x + w, y, x + w, y + q);
  s.lineTo(x + w, y + h - q);
  s.quadraticCurveTo(x + w, y + h, x + w - q, y + h);
  s.lineTo(x + q, y + h);
  s.quadraticCurveTo(x, y + h, x, y + h - q);
  s.lineTo(x, y + q);
  s.quadraticCurveTo(x, y, x + q, y);
  return s;
}

function poly(pts) {
  return new THREE.Shape(pts.map(([x, y]) => new THREE.Vector2(x, y)));
}

/** Extruded shape: back face at z = 0, front face at z = depth, edges rounded by bevel inside the outline. */
function slab(shape, depth, bevel) {
  const b = Math.min(bevel, depth / 3);
  const g = new THREE.ExtrudeGeometry(shape, {
    depth: depth - 2 * b, bevelEnabled: b > 0, bevelThickness: b, bevelSize: b, bevelOffset: -b,
    bevelSegments: C.BEVEL_SEGMENTS, curveSegments: C.CURVE_SEGMENTS,
  });
  g.translate(0, 0, b);
  return g;
}

/**
 * Fit the uv of a part (extruded shapes give metres) into 0..1 with one scale for both axes, so
 * one tile of the grain textures spans the part's largest side. Renderers that clamp texture
 * coordinates (the Unreal IG's reader ignores glTF sampler wrapping) then show the same grain.
 */
function uvFit(g) {
  const uv = g.attributes.uv;
  let u0 = Infinity;
  let v0 = Infinity;
  let u1 = -Infinity;
  let v1 = -Infinity;
  for (let i = 0; i < uv.count; i++) {
    u0 = Math.min(u0, uv.getX(i));
    u1 = Math.max(u1, uv.getX(i));
    v0 = Math.min(v0, uv.getY(i));
    v1 = Math.max(v1, uv.getY(i));
  }
  const k = 1 / (Math.max(u1 - u0, v1 - v0) || 1);
  for (let i = 0; i < uv.count; i++) uv.setXY(i, (uv.getX(i) - u0) * k, (uv.getY(i) - v0) * k);
  return g;
}

/** Cylinder of radius r (top radius rTop) standing on z = 0 along +z (out of a face). */
function stud(r, h, rTop = r, seg = C.STUD_SEGMENTS) {
  const g = new THREE.CylinderGeometry(rTop, r, h, seg);
  g.translate(0, h / 2, 0);
  g.rotateX(HALF_PI);
  return g;
}

/** Plane w x h whose uv (0,0) is its top-left corner (glTF image convention). */
function screenPlane(w, h) {
  const g = new THREE.PlaneGeometry(w, h);
  const uv = g.attributes.uv;
  for (let i = 0; i < uv.count; i++) uv.setY(i, 1 - uv.getY(i));
  return g;
}

/** Matrix of a printed face: origin at its centre, x = model right, y toward the face's top edge, z out. */
function faceMatrix(center, yDir) {
  const ex = X_AXIS.clone();
  const ey = yDir.clone().normalize();
  const ez = new THREE.Vector3().crossVectors(ex, ey).normalize();
  return new THREE.Matrix4().makeBasis(ex, ey, ez).setPosition(center);
}

/** A flat strap of width w along a smooth curve; its width lies along x, or level when flat. */
function ribbon(pts, w, flat = false) {
  const curve = new THREE.CatmullRomCurve3(pts);
  const N = C.HARNESS.SAMPLES;
  const pos = [];
  const nor = [];
  const uv = [];
  const idx = [];
  const across = new THREE.Vector3();
  const n = new THREE.Vector3();
  for (let i = 0; i <= N; i++) {
    const t = i / N;
    const p = curve.getPointAt(t);
    const T = curve.getTangentAt(t);
    if (flat) across.crossVectors(UP, T);
    else across.copy(X_AXIS);
    across.addScaledVector(T, -across.dot(T)).normalize();
    n.crossVectors(across, T).normalize();
    for (const sg of [-1, 1]) {
      pos.push(p.x + (across.x * sg * w) / 2, p.y + (across.y * sg * w) / 2, p.z + (across.z * sg * w) / 2);
      nor.push(n.x, n.y, n.z);
      uv.push((sg + 1) / 2, t);
    }
    if (i < N) idx.push(2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 1, 2 * i + 3, 2 * i + 2);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('normal', new THREE.Float32BufferAttribute(nor, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  return g;
}

/** Tileable grain: a colour map (brightness variation) and a normal map from seeded value noise. */
function grainTextures() {
  const G = C.GRAIN;
  const N = G.PX;
  const rnd = seeded(G.SEED);
  const h = new Float32Array(N * N);
  const smooth = (t) => t * t * (3 - 2 * t);
  let amp = 1;
  for (let o = 0; o < G.OCTAVES; o++) {
    const cells = G.CELLS << o;
    const lat = new Float32Array(cells * cells);
    for (let i = 0; i < lat.length; i++) lat[i] = rnd();
    for (let y = 0; y < N; y++) {
      const fy = (y / N) * cells;
      const iy = Math.floor(fy);
      const ty = smooth(fy - iy);
      const y0 = iy % cells;
      const y1 = (iy + 1) % cells;
      for (let x = 0; x < N; x++) {
        const fx = (x / N) * cells;
        const ix = Math.floor(fx);
        const tx = smooth(fx - ix);
        const x0 = ix % cells;
        const x1 = (ix + 1) % cells;
        const a = lat[y0 * cells + x0] + (lat[y0 * cells + x1] - lat[y0 * cells + x0]) * tx;
        const b = lat[y1 * cells + x0] + (lat[y1 * cells + x1] - lat[y1 * cells + x0]) * tx;
        h[y * N + x] += amp * (a + (b - a) * ty);
      }
    }
    amp /= 2;
  }
  let lo = Infinity;
  let hi = -Infinity;
  for (const v of h) {
    lo = Math.min(lo, v);
    hi = Math.max(hi, v);
  }
  for (let i = 0; i < h.length; i++) h[i] = (h[i] - lo) / (hi - lo || 1);
  const col = canvas(N, N);
  const nrm = canvas(N, N);
  const ci = col.getContext('2d').createImageData(N, N);
  const ni = nrm.getContext('2d').createImageData(N, N);
  const at = (x, y) => h[((y + N) % N) * N + ((x + N) % N)];
  for (let y = 0; y < N; y++) {
    for (let x = 0; x < N; x++) {
      const i = (y * N + x) * 4;
      const v = Math.round(255 * (G.SHADE[0] + (G.SHADE[1] - G.SHADE[0]) * at(x, y)));
      ci.data[i] = ci.data[i + 1] = ci.data[i + 2] = v;
      ci.data[i + 3] = 255;
      const dx = (at(x + 1, y) - at(x - 1, y)) * G.SLOPE;
      const dy = (at(x, y + 1) - at(x, y - 1)) * G.SLOPE;
      const l = Math.hypot(dx, dy, 1);
      ni.data[i] = Math.round(255 * (0.5 - dx / l / 2));
      ni.data[i + 1] = Math.round(255 * (0.5 + dy / l / 2));
      ni.data[i + 2] = Math.round(255 * (0.5 + 1 / l / 2));
      ni.data[i + 3] = 255;
    }
  }
  col.getContext('2d').putImageData(ci, 0, 0);
  nrm.getContext('2d').putImageData(ni, 0, 0);
  const tc = canvasTexture(col);
  const tn = new THREE.CanvasTexture(nrm);
  for (const t of [tc, tn]) {
    t.wrapS = THREE.RepeatWrapping;
    t.wrapT = THREE.RepeatWrapping;
    t.anisotropy = C.TEX_ANISOTROPY;
  }
  return { color: tc, normal: tn };
}

/** Face x (0..1) of the centre of item i of n spread over the console's key and knob span. */
function spanFx(i, n) {
  const [a, b] = C.CONSOLE.SPAN_FX;
  return a + ((b - a) * (i + 0.5)) / n;
}

/** Printed text, centred on (x, y), at most maxW wide. */
function label(g, text, x, y, px, color = K.label, maxW = undefined, bold = true) {
  g.fillStyle = color;
  g.font = `${bold ? 'bold ' : ''}${px}px ${C.FONT}`;
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText(text, x, y, maxW);
}

function rectStroke(g, x, y, w, h, color = K.faceLine, lw = 2) {
  g.strokeStyle = color;
  g.lineWidth = lw;
  g.strokeRect(x, y, w, h);
}

// ------------------------------------------------------------------ the cockpit

export class Cockpit {
  constructor(heli, store) {
    this.heli = heli;
    this.store = store;
    this.group = new THREE.Group();
    this.group.name = 'cockpit';
    heli.root.add(this.group);
    this.lastDraw = 0;
    this.textures = [];
    this.mats = this._materials();
    // live displays, each on its own canvas of fixed size
    this.displays = {};
    this.screenTex = {};
    for (const page of new Set(Object.values(SCREEN_PAGE))) {
      this.displays[page] = new FixedDisplay(page, store);
      this.screenTex[page] = canvasTexture(this.displays[page].canvas, false); // uv (0,0) = top-left
      this.textures.push(this.screenTex[page]);
    }
    this._buildPanel();
    this._buildGlareshield();
    this._buildConsole();
    this._buildOverhead();
    this._buildSeats();
    this._buildControls();
    this.group.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = false;
        o.receiveShadow = true;
      }
    });
  }

  /** Eye position in the model frame (right seat). */
  eyeLocal(out = new THREE.Vector3()) {
    return out.copy(V(AIRCRAFT.EYE[0], AIRCRAFT.EYE[1], AIRCRAFT.EYE[2]));
  }

  _materials() {
    const { color: grain, normal } = grainTextures();
    this.textures.push(grain, normal);
    const R = C.ROUGHNESS;
    const ns = new THREE.Vector2(C.GRAIN.NORMAL_SCALE, C.GRAIN.NORMAL_SCALE);
    const std = (name, color, roughness, o = {}) => {
      const m = new THREE.MeshStandardMaterial({ color, roughness, metalness: 0, ...o });
      m.name = name;
      return m;
    };
    const grained = (name, color, roughness) => std(name, color, roughness, { map: grain, normalMap: normal, normalScale: ns });
    return {
      panel: grained('ck_panel', K.panel, R.panel),
      glare: grained('ck_glareshield', K.glare, R.glare),
      console: grained('ck_console', K.console, R.panel),
      overhead: grained('ck_overhead', K.overhead, R.panel),
      seat: grained('ck_seat_cushion', K.seat, R.seat),
      bezel: std('ck_bezel', K.bezel, R.bezel),
      key: std('ck_key', K.key, R.key),
      knob: std('ck_knob', K.knob, R.knob, { metalness: 0.3 }),
      switchBase: std('ck_switch_base', K.switchBase, R.knob, { metalness: 0.5 }),
      switchBat: std('ck_switch_bat', K.switchBat, R.knob, { metalness: 0.9 }),
      guard: std('ck_switch_guard', K.guard, R.key),
      cb: std('ck_cb', K.cb, R.key),
      cbCollar: std('ck_cb_collar', K.cbCollar, R.key),
      shell: std('ck_seat_shell', K.seatShell, R.shell),
      rail: std('ck_seat_rail', K.rail, R.knob, { metalness: 0.8 }),
      harness: std('ck_harness', K.harness, R.harness, { side: THREE.DoubleSide }),
      buckle: std('ck_buckle', K.buckle, R.knob, { metalness: 0.9 }),
      metal: std('ck_control_metal', K.metal, R.knob, { metalness: 0.6 }),
      grip: std('ck_control_grip', K.grip, R.key),
      boot: std('ck_control_boot', K.boot, R.seat),
      button: std('ck_control_button', K.button, R.key),
      hat: std('ck_control_hat', K.hat, R.knob, { metalness: 0.4 }),
      pedal: std('ck_pedal', K.pedal, R.key, { metalness: 0.5 }),
    };
  }

  /** Add a mesh of the merged geometries (when there are any) to parent. */
  _mesh(parent, name, geos, mat) {
    if (!geos.length) return null;
    const m = new THREE.Mesh(merge(geos), mat);
    m.name = name;
    parent.add(m);
    return m;
  }

  /** A printed face of size w x h (m): a plane with a canvas texture drawn by draw(g, W, H). */
  _face(name, w, h, px, draw) {
    const c = canvas(px[0], px[1]);
    draw(c.getContext('2d'), px[0], px[1]);
    const t = canvasTexture(c);
    this.textures.push(t);
    const m = new THREE.MeshStandardMaterial({ map: t, roughness: C.ROUGHNESS.face, metalness: 0 });
    m.name = name;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(w, h), m);
    mesh.name = name;
    return mesh;
  }

  // ---------------------------------------------------------------- instrument panel

  _buildPanel() {
    const P = C.PANEL;
    const M = this.mats;
    const t = P.TILT_DEG * D2R;
    const panel = new THREE.Group();
    panel.name = 'ck_panel';
    panel.position.copy(V(P.X, P.Y));
    panel.rotation.x = -t;
    this.group.add(panel);
    this.panel = panel;

    // body: the face follows the lining down the sides, the centre stack runs down to the console
    const half = (y) => {
      const X = P.X + y * Math.sin(t);
      const Y = P.Y + y * Math.cos(t);
      const back = cabinInnerHalfWidth(X + P.DEPTH * Math.cos(t), Y - P.DEPTH * Math.sin(t));
      return Math.min(cabinInnerHalfWidth(X, Y), back) - C.LINING_CLEAR;
    };
    const side = [];
    for (let i = 0; i <= P.SIDE_STEPS; i++) {
      const y = P.TOP + ((P.WING_BOTTOM - P.TOP) * i) / P.SIDE_STEPS;
      side.push([half(y), y]);
    }
    const outline = [
      ...side,
      [P.STACK_HALF_W, P.WING_BOTTOM], [P.STACK_HALF_W, P.STACK_BOTTOM], [-P.STACK_HALF_W, P.STACK_BOTTOM], [-P.STACK_HALF_W, P.WING_BOTTOM],
      ...side.slice().reverse().map(([x, y]) => [-x, y]),
    ];
    this._mesh(panel, 'ck_panel_body', [uvFit(xf(slab(poly(outline), P.DEPTH, P.BEVEL), [0, 0, -P.DEPTH]))], M.panel);

    // display bezels with soft keys and knobs, and the screens
    const Z = C.BEZELS;
    const bezels = [];
    const keys = [];
    const knobs = [];
    for (const [name, S] of Object.entries(C.SCREENS)) {
      const B = Z[S.bezel];
      const bw = S.w + 2 * B.SIDE;
      const bh = S.h + B.TOP + B.BOTTOM;
      bezels.push(xf(slab(rrect(bw, bh, Z.R), Z.DEPTH, Z.BEVEL), [S.x, S.y + (B.TOP - B.BOTTOM) / 2, 0]));
      const ky = S.y - S.h / 2 - Z.KEY_DROP;
      for (let i = 0; i < B.KEYS; i++) {
        const x = S.x + (i / (B.KEYS - 1) - 0.5) * Z.KEY_SPAN * S.w;
        keys.push(xf(new THREE.BoxGeometry(...Z.KEY), [x, ky, Z.DEPTH + Z.KEY[2] / 2]));
      }
      const kxs = [S.x + S.w / 2 + B.SIDE - Z.KNOB_IN, S.x - S.w / 2 - B.SIDE + Z.KNOB_IN].slice(0, B.KNOBS);
      for (const kx of kxs) knobs.push(xf(stud(Z.KNOB_R, Z.KNOB_H), [kx, S.y - S.h / 2 - B.BOTTOM + Z.KNOB_IN, Z.DEPTH]));
      const page = SCREEN_PAGE[name];
      const mat = new THREE.MeshBasicMaterial({ map: this.screenTex[page], toneMapped: false });
      mat.name = `SCREEN_${name}`;
      const scr = new THREE.Mesh(screenPlane(S.w, S.h), mat);
      scr.name = `SCREEN_${name}`;
      scr.position.set(S.x, S.y, Z.DEPTH + Z.SCREEN_GAP);
      panel.add(scr);
    }
    for (const x of C.WING_KNOBS.X) knobs.push(xf(stud(C.WING_KNOBS.R, C.WING_KNOBS.H), [x, C.WING_KNOBS.Y, 0]));

    // master warning / caution lamps above the pilot's PFD
    const L = C.LAMPS;
    bezels.push(xf(slab(rrect(L.HOUSING[0], L.HOUSING[1], Z.R / 2), L.HOUSING[2], Z.BEVEL), [L.X, L.Y, 0]));
    const lamp = (name, lines, x, color) => {
      const c = canvas(...L.PX);
      const g = c.getContext('2d');
      g.fillStyle = K.lampFace;
      g.fillRect(0, 0, L.PX[0], L.PX[1]);
      lines.forEach((s, i) => label(g, s, L.PX[0] / 2, (L.PX[1] * (i + 0.5)) / lines.length, L.PX[1] * 0.36, K.lampText, L.PX[0] * 0.92));
      const t = canvasTexture(c);
      this.textures.push(t);
      const mat = new THREE.MeshBasicMaterial({ map: t, color, toneMapped: false });
      mat.name = name;
      const m = new THREE.Mesh(new THREE.PlaneGeometry(...L.LENS), mat);
      m.name = name;
      m.position.set(x, L.Y, L.HOUSING[2] + Z.SCREEN_GAP);
      panel.add(m);
      return m;
    };
    const dx = (L.LENS[0] + L.GAP) / 2;
    this.mwLamp = lamp('ck_lamp_master_warning', ['MASTER', 'WARNING'], L.X - dx, K.mwOff);
    this.mcLamp = lamp('ck_lamp_master_caution', ['MASTER', 'CAUTION'], L.X + dx, K.mcOff);

    // engine control strip on the centre stack: printed legends, rotary switches, guarded toggles
    const E = C.ENG_STRIP;
    const [ew, eh] = E.SIZE;
    const face = this._face('ck_eng_control', ew, eh, E.PX, (g, W, H) => {
      g.fillStyle = K.face;
      g.fillRect(0, 0, W, H);
      rectStroke(g, 2, 2, W - 4, H - 4);
      const px = (x) => (x / ew + 0.5) * W;
      const fs = H * 0.15;
      for (const [k, x] of E.ROTARY_X.entries()) {
        const cx = px(x);
        const r = (E.ROTARY_R / ew) * W * 1.9;
        label(g, 'OFF', cx - r * 0.8, H * 0.32, fs, K.labelDim);
        label(g, 'IDLE', cx, H * 0.16, fs, K.labelDim);
        label(g, 'FLT', cx + r * 0.8, H * 0.32, fs, K.labelDim);
        label(g, `ENG ${k + 1}`, cx, H * 0.86, fs * 1.15);
      }
      label(g, 'FADEC', W / 2, H * 0.16, fs, K.labelDim);
      label(g, '1    2', W / 2, H * 0.86, fs, K.labelDim);
    });
    face.position.set(0, E.Y, Z.SCREEN_GAP);
    panel.add(face);
    const switchBases = [];
    const bats = [];
    const guards = [];
    // the rotary engine control switches: knob and pointer turn together about the face normal, one
    // node each (ck_eng_switch_1, _2) at the switch's centre; rotation z = E.SW_DEG of the position
    // (OFF left, IDLE up, FLY right), from status.engines[i].switch
    this.engSwitches = [];
    for (const [k, x] of E.ROTARY_X.entries()) {
      const sw = new THREE.Group();
      sw.name = `ck_eng_switch_${k + 1}`;
      sw.position.set(x, E.Y, 0);
      this._mesh(sw, `ck_eng_switch_${k + 1}_knob`, [stud(E.ROTARY_R, E.ROTARY_H)], M.knob);
      this._mesh(sw, `ck_eng_switch_${k + 1}_pointer`,
        [xf(new THREE.BoxGeometry(...E.POINTER), [0, E.POINTER_OFFSET, E.ROTARY_H + E.POINTER[2] / 2])], M.switchBat);
      sw.rotation.z = E.SW_DEG[E.SW_IDLE] * D2R;
      panel.add(sw);
      this.engSwitches.push(sw);
    }
    const SW = C.OVERHEAD.SWITCH;
    for (const x of E.TOGGLE_X) {
      switchBases.push(xf(stud(SW.BASE_R, SW.BASE_H), [x, E.Y, 0]));
      bats.push(xf(stud(SW.BAT_R, SW.BAT_LENGTH, SW.BAT_R * 0.7), [x, E.Y, SW.BASE_H], [-SW.BAT_TILT_RAD, 0, 0]));
      guards.push(xf(new THREE.BoxGeometry(...E.GUARD), [x, E.Y + E.GUARD[1] / 4, E.GUARD[2] / 2]));
    }
    this._mesh(panel, 'ck_bezels', bezels, M.bezel);
    this._mesh(panel, 'ck_softkeys', keys, M.key);
    this._mesh(panel, 'ck_panel_knobs', knobs, M.knob);
    this._mesh(panel, 'ck_panel_switches', switchBases, M.switchBase);
    this._mesh(panel, 'ck_panel_switch_bats', bats, M.switchBat);
    this._mesh(panel, 'ck_panel_switch_guards', guards, M.guard);
  }

  // ---------------------------------------------------------------- glareshield and compass

  _buildGlareshield() {
    const P = C.PANEL;
    const G = C.GLARESHIELD;
    const t = P.TILT_DEG * D2R;
    const y0 = P.Y + P.TOP * Math.cos(t); // underside, on the panel's top edge
    const xAft = P.X + P.TOP * Math.sin(t) - G.OVERHANG;
    const halfAt = (X) => cabinInnerHalfWidth(X, y0 + G.THICK) - C.LINING_CLEAR;
    const wA = halfAt(xAft + G.BROW_CURVE);
    const browX = (u) => xAft + G.BROW_CURVE * (u / wA) ** 2;
    // plan view (u = right, v = forward): brow, right side, front edge, left side
    const brow = [];
    for (let i = 0; i <= G.STEPS; i++) {
      const u = -wA + (2 * wA * i) / G.STEPS;
      brow.push([u, browX(u)]);
    }
    const sideR = [];
    for (let i = 1; i <= G.STEPS; i++) {
      const X = browX(wA) + ((G.FRONT_X - browX(wA)) * i) / G.STEPS;
      sideR.push([halfAt(X), X]);
    }
    const outline = [...brow, ...sideR, ...sideR.slice().reverse().map(([u, X]) => [-u, X])];
    // shape plane (u, v), extruded up: model (u, y0 + w, -v)
    const toModel = new THREE.Matrix4().set(1, 0, 0, 0, 0, 0, 1, y0, 0, -1, 0, 0, 0, 0, 0, 1);
    const top = uvFit(slab(poly(outline), G.THICK, G.BEVEL)).applyMatrix4(toModel);
    const roll = uvFit(new THREE.TubeGeometry(
      new THREE.CatmullRomCurve3(brow.map(([u, X]) => new THREE.Vector3(u, y0 + G.THICK / 2, -X))), G.STEPS * 2, G.BROW_R, 10, false), 1);
    this._mesh(this.group, 'ck_glareshield', [top, roll], this.mats.glare);

    // whiskey compass hanging from the roof centre line
    const CP = C.COMPASS;
    const roof = cabinInnerTop(CP.X);
    const cy = roof - CP.DROP;
    const box = xf(new THREE.BoxGeometry(...CP.SIZE), [0, cy, -CP.X]);
    const rod = xf(new THREE.CylinderGeometry(CP.ROD_R, CP.ROD_R, CP.DROP, 8), [0, cy + CP.DROP / 2, -CP.X]);
    this._mesh(this.group, 'ck_compass', [box, rod], this.mats.knob);
  }

  // ---------------------------------------------------------------- centre console

  _buildConsole() {
    const O = C.CONSOLE;
    const M = this.mats;
    const [F0, F1] = O.FACE;
    const prof = [[F0[0], F0[1]], [F1[0], F1[1]], [F1[0], FLOOR_Y], [O.FRONT_X, FLOOR_Y], [O.FRONT_X, F0[1]]];
    // shape plane (X, Y) extruded sideways: model (z - HALF_W, Y, -X)
    const toModel = new THREE.Matrix4().set(0, 0, 1, -O.HALF_W, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 0, 1);
    const body = uvFit(slab(poly(prof), 2 * O.HALF_W, O.BEVEL)).applyMatrix4(toModel);
    this._mesh(this.group, 'ck_console', [body], M.console);

    // printed face on the sloping top, and the knobs and keys on it
    const p0 = V(F0[0], F0[1]);
    const p1 = V(F1[0], F1[1]);
    const len = p0.distanceTo(p1);
    const w = O.FACE_W;
    const yDir = p0.clone().sub(p1);
    const zOut = new THREE.Vector3().crossVectors(X_AXIS, yDir).normalize();
    const center = p0.clone().add(p1).multiplyScalar(0.5).addScaledVector(zOut, C.BEZELS.SCREEN_GAP);
    const fm = faceMatrix(center, yDir);
    const at = (fx, fy) => [(fx - 0.5) * w, (0.5 - fy) * len];
    const secY = (sec, f) => sec.FY[0] + (sec.FY[1] - sec.FY[0]) * f; // fraction of a section -> face fy
    const R = O.RADIO;
    const D = O.CDU;
    const A = O.AUDIO;
    const face = this._face('ck_console_face', w, len, O.PX, (g, W, H) => this._drawConsole(g, W, H));
    face.applyMatrix4(fm);
    this.group.add(face);

    const knobs = [];
    const keys = [];
    const KN = O.KNOB;
    for (const fx of R.KNOBS_FX) {
      const [x, y] = at(fx, secY(R, R.KNOB_FY));
      knobs.push(xf(stud(KN.R_OUTER, KN.H_OUTER), [x, y, 0]), xf(stud(KN.R, KN.H), [x, y, KN.H_OUTER]));
    }
    // CDU: line select keys either side of the screen, key grid below
    const sy0 = secY(D, D.SCREEN_FY);
    const sy1 = secY(D, D.SCREEN_FY + D.SCREEN[1]);
    for (let r = 0; r < D.LSK_ROWS; r++) {
      const fy = sy0 + ((sy1 - sy0) * (r + 0.5)) / D.LSK_ROWS;
      for (const fx of [0.5 - D.SCREEN[0] / 2 - D.LSK_FX, 0.5 + D.SCREEN[0] / 2 + D.LSK_FX]) {
        const [x, y] = at(fx, fy);
        keys.push(xf(new THREE.BoxGeometry(...D.LSK), [x, y, D.LSK[2] / 2]));
      }
    }
    for (let r = 0; r < D.KEY_ROWS; r++) {
      for (let c = 0; c < D.KEY_COLS; c++) {
        const fx = spanFx(c, D.KEY_COLS);
        const fy = secY(D, D.GRID_FY[0] + ((D.GRID_FY[1] - D.GRID_FY[0]) * (r + 0.5)) / D.KEY_ROWS);
        const [x, y] = at(fx, fy);
        keys.push(xf(new THREE.BoxGeometry(...D.KEY), [x, y, D.KEY[2] / 2]));
      }
    }
    for (let i = 0; i < A.KNOBS; i++) {
      const [x, y] = at(spanFx(i, A.KNOBS), secY(A, A.KNOB_FY));
      knobs.push(xf(stud(KN.R, KN.H), [x, y, 0]));
    }
    for (let i = 0; i < A.KEYS; i++) {
      const [x, y] = at(spanFx(i, A.KEYS), secY(A, A.KEY_FY));
      keys.push(xf(new THREE.BoxGeometry(...D.KEY), [x, y, D.KEY[2] / 2]));
    }
    const kn = this._mesh(this.group, 'ck_console_knobs', knobs, M.knob);
    const ky = this._mesh(this.group, 'ck_console_keys', keys, M.key);
    for (const m of [kn, ky]) m.geometry.applyMatrix4(fm);
  }

  /** Console face: radio control panel, CDU (screen, key wells, legends), audio panel. */
  _drawConsole(g, W, H) {
    const O = C.CONSOLE;
    const R = O.RADIO;
    const D = O.CDU;
    const A = O.AUDIO;
    const fy = (sec, f) => (sec.FY[0] + (sec.FY[1] - sec.FY[0]) * f) * H;
    const secH = (sec) => (sec.FY[1] - sec.FY[0]) * H;
    g.fillStyle = K.face;
    g.fillRect(0, 0, W, H);
    for (const sec of [R, D, A]) rectStroke(g, 3, fy(sec, 0) + 3, W - 6, secH(sec) - 6);
    // radio: active and standby frequency windows, knobs below
    const fs = H * 0.022;
    R.WINDOWS_FX.forEach((fx, i) => {
      const x = fx * W;
      const y = fy(R, 0.18);
      const ww = R.WINDOW[0] * W;
      const wh = R.WINDOW[1] * secH(R);
      g.fillStyle = K.lcd;
      g.fillRect(x, y, ww, wh);
      g.fillStyle = K.lcdText;
      g.font = `bold ${Math.round(wh * 0.62)}px Consolas, monospace`;
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      g.fillText(['122.800', '135.225'][i], x + ww / 2, y + wh / 2);
      label(g, ['ACTIVE', 'STANDBY'][i], x + ww / 2, y - fs * 0.9, fs * 0.8, K.labelDim);
    });
    R.KNOBS_FX.forEach((fx, i) => label(g, ['COM', 'NAV'][i], fx * W, fy(R, R.KNOB_FY) - secH(R) * 0.19, fs, K.labelDim));
    label(g, 'XFR', W / 2, fy(R, R.KNOB_FY), fs);
    // CDU: screen with the flight plan, key wells under the keys
    const sx = (0.5 - D.SCREEN[0] / 2) * W;
    const sy = fy(D, D.SCREEN_FY);
    const sw = D.SCREEN[0] * W;
    const sh = D.SCREEN[1] * secH(D);
    g.fillStyle = K.lcd;
    g.fillRect(sx, sy, sw, sh);
    const lh = sh / (D.LINES.length + 0.5);
    g.font = `bold ${Math.round(lh * 0.62)}px Consolas, monospace`;
    g.textAlign = 'left';
    g.textBaseline = 'middle';
    D.LINES.forEach((s, i) => {
      g.fillStyle = i === 0 ? K.cduWhite : i % 2 ? K.cduText : K.cduCyan;
      g.fillText(s, sx + sw * 0.04, sy + lh * (i + 0.75), sw * 0.92);
    });
    g.fillStyle = K.keyWell;
    const kw = (D.KEY[0] / O.FACE_W) * W * 1.25;
    const kh = (D.KEY[1] / O.FACE_W) * W * 1.35;
    for (let r = 0; r < D.KEY_ROWS; r++) {
      for (let c = 0; c < D.KEY_COLS; c++) {
        const x = spanFx(c, D.KEY_COLS) * W;
        const y = fy(D, D.GRID_FY[0] + ((D.GRID_FY[1] - D.GRID_FY[0]) * (r + 0.5)) / D.KEY_ROWS);
        g.fillRect(x - kw / 2, y - kh / 2, kw, kh);
      }
    }
    label(g, 'FMS', W * 0.08, fy(D, 0.5), fs, K.labelDim);
    // audio: receiver volume knobs, transmitter keys
    const rx = ['COM1', 'COM2', 'NAV1', 'NAV2', 'ADF'];
    const tx = ['MIC 1', 'MIC 2', 'ICS', 'PA'];
    for (let i = 0; i < A.KNOBS; i++) label(g, rx[i % rx.length], spanFx(i, A.KNOBS) * W, fy(A, A.KNOB_FY) - secH(A) * 0.24, fs * 0.85, K.labelDim);
    for (let i = 0; i < A.KEYS; i++) label(g, tx[i % tx.length], spanFx(i, A.KEYS) * W, fy(A, A.KEY_FY) - secH(A) * 0.15, fs * 0.85, K.labelDim);
    label(g, 'AUDIO', W * 0.5, fy(A, 0.1), fs, K.labelDim);
  }

  // ---------------------------------------------------------------- overhead console

  _buildOverhead() {
    const O = C.OVERHEAD;
    const M = this.mats;
    const [B0, B1] = O.BOTTOM;
    const roof = (X) => cabinInnerTop(X) - C.LINING_CLEAR / 4;
    const prof = [[B0[0], B0[1]], [B1[0], B1[1]]];
    const xTop = B0[0] + O.FRONT_RAKE;
    for (let i = 0; i <= O.ROOF_STEPS; i++) {
      const X = B1[0] + ((xTop - B1[0]) * i) / O.ROOF_STEPS;
      prof.push([X, roof(X)]);
    }
    const toModel = new THREE.Matrix4().set(0, 0, 1, -O.HALF_W, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 0, 1);
    this._mesh(this.group, 'ck_overhead', [uvFit(slab(poly(prof), 2 * O.HALF_W, O.BEVEL)).applyMatrix4(toModel)], M.overhead);

    // printed face on the bottom (aft end at the top of the picture), switches and breakers on it
    const p0 = V(B0[0], B0[1]);
    const p1 = V(B1[0], B1[1]);
    const len = p0.distanceTo(p1);
    const w = 2 * (O.HALF_W - O.BEVEL);
    const yDir = p1.clone().sub(p0);
    const zOut = new THREE.Vector3().crossVectors(X_AXIS, yDir).normalize();
    const center = p0.clone().add(p1).multiplyScalar(0.5).addScaledVector(zOut, C.BEZELS.SCREEN_GAP);
    const fm = faceMatrix(center, yDir);
    const at = (fx, fy) => [(fx - 0.5) * w, (0.5 - fy) * len];
    const face = this._face('ck_overhead_face', w, len, O.PX, (g, W, H) => this._drawOverhead(g, W, H));
    face.applyMatrix4(fm);
    this.group.add(face);
    const SW = O.SWITCH;
    const bases = [];
    const bats = [];
    for (const row of O.SWITCH_ROWS) {
      for (const fx of O.SWITCH_FX) {
        const [x, y] = at(fx, row.FY);
        bases.push(xf(stud(SW.BASE_R, SW.BASE_H), [x, y, 0]));
        bats.push(xf(stud(SW.BAT_R, SW.BAT_LENGTH, SW.BAT_R * 0.7), [x, y, SW.BASE_H], [SW.BAT_TILT_RAD, 0, 0]));
      }
    }
    const cbs = [];
    const collars = [];
    const CB = O.CB;
    for (const fy of O.CB_ROWS) {
      for (let i = 0; i < O.CB_PER_ROW; i++) {
        const fx = O.CB_FX[0] + ((O.CB_FX[1] - O.CB_FX[0]) * i) / (O.CB_PER_ROW - 1);
        const [x, y] = at(fx, fy);
        collars.push(xf(stud(CB.COLLAR_R, CB.COLLAR_H), [x, y, 0]));
        cbs.push(xf(stud(CB.R, CB.H), [x, y, CB.COLLAR_H]));
      }
    }
    for (const [name, geos, mat] of [['ck_overhead_switches', bases, M.switchBase], ['ck_overhead_switch_bats', bats, M.switchBat],
      ['ck_overhead_cb', cbs, M.cb], ['ck_overhead_cb_collars', collars, M.cbCollar]]) {
      this._mesh(this.group, name, geos, mat).geometry.applyMatrix4(fm);
    }
  }

  /** Overhead face: switch legends and row titles, circuit-breaker group legends. */
  _drawOverhead(g, W, H) {
    const O = C.OVERHEAD;
    g.fillStyle = K.face;
    g.fillRect(0, 0, W, H);
    const fs = W * 0.042;
    const rowGap = (O.SWITCH_ROWS[1].FY - O.SWITCH_ROWS[0].FY) * H;
    for (const row of O.SWITCH_ROWS) {
      const y = row.FY * H;
      rectStroke(g, 6, y - rowGap * 0.48, W - 12, rowGap * 0.96);
      label(g, row.TITLE, W / 2, y - rowGap * 0.34, fs * 0.9, K.labelDim);
      O.SWITCH_FX.forEach((fx, i) => label(g, row.LABELS[i], fx * W, y + rowGap * 0.3, fs, K.label, W * 0.17));
    }
    const cbGap = (O.CB_ROWS[1] - O.CB_ROWS[0]) * H;
    rectStroke(g, 6, O.CB_ROWS[0] * H - cbGap * 0.6, W - 12, (O.CB_ROWS[O.CB_ROWS.length - 1] - O.CB_ROWS[0]) * H + cbGap * 1.1);
    O.CB_ROWS.forEach((fy, r) => {
      g.textAlign = 'left';
      g.fillStyle = K.labelDim;
      g.font = `bold ${Math.round(fs * 0.8)}px ${C.FONT}`;
      g.textBaseline = 'middle';
      g.fillText(O.CB_LABELS[r % O.CB_LABELS.length], O.CB_FX[0] * W - fs * 0.6, fy * H - cbGap * 0.42);
      for (let i = 0; i < O.CB_PER_ROW; i++) {
        const fx = O.CB_FX[0] + ((O.CB_FX[1] - O.CB_FX[0]) * i) / (O.CB_PER_ROW - 1);
        label(g, String(r * O.CB_PER_ROW + i + 1), fx * W, fy * H + cbGap * 0.36, fs * 0.6, K.labelDim, undefined, false);
      }
    });
    label(g, 'CIRCUIT BREAKERS', W / 2, O.CB_ROWS[0] * H - cbGap * 0.85, fs * 0.9, K.labelDim);
  }

  // ---------------------------------------------------------------- seats with harnesses

  _buildSeats() {
    const S = C.SEAT;
    const H = C.HARNESS;
    const M = this.mats;
    const { PAN, BACK, BOLSTER: BO, HEAD: HD, SHELL: SH } = S;
    const panM = new THREE.Matrix4().makeRotationX(PAN.TILT_RAD);
    const backM = new THREE.Matrix4().makeRotationX(BACK.RECLINE_RAD);
    const g = (geo, m) => uvFit(geo).applyMatrix4(m);
    const flat = [-HALF_PI, 0, 0]; // a shape lying flat: shape y forward, extrusion up
    const panPt = (x, y, z) => new THREE.Vector3(x, y, z).applyMatrix4(panM);
    const backPt = (x, y, z) => new THREE.Vector3(x, y, z).applyMatrix4(backM);
    const bottom = FLOOR_Y - S.SRP.Y; // floor in the seat frame
    SEAT_Z.forEach((z, k) => {
      const seat = new THREE.Group();
      seat.name = `ck_seat_${SEAT_NAMES[k]}`;
      seat.position.copy(V(S.SRP.X, S.SRP.Y, z));
      this.group.add(seat);
      const cushions = [
        g(xf(slab(rrect(PAN.W, PAN.D, PAN.R), PAN.T, PAN.R / 2), [0, -PAN.T, -PAN.D / 2], flat), panM),
        g(xf(slab(rrect(BACK.W, BACK.H, BACK.R), BACK.T, BACK.R / 2), [0, BACK.H / 2, 0]), backM),
        g(xf(slab(rrect(HD.W, HD.H, HD.R), HD.T, HD.R / 2), [0, BACK.H + HD.GAP + HD.H / 2, (BACK.T - HD.T) / 2]), backM),
      ];
      for (const sx of [-1, 1]) {
        const bx = sx * (PAN.W / 2 - BO.W / 2);
        cushions.push(g(xf(slab(rrect(BO.W, BO.PAN_D, BO.W / 2), BO.T, BO.W / 4), [bx, 0, -PAN.D / 2], flat), panM));
        cushions.push(g(xf(slab(rrect(BO.W, BO.BACK_H, BO.W / 2), BO.T, BO.W / 4), [bx, BO.BACK_H / 2 + BACK.H - BO.BACK_H, -BO.T]), backM));
      }
      this._mesh(seat, `ck_seat_${SEAT_NAMES[k]}_cushions`, cushions, M.seat);
      const shellH = -PAN.T - SH.T - bottom;
      this._mesh(seat, `ck_seat_${SEAT_NAMES[k]}_shell`, [
        xf(slab(rrect(BACK.W + 2 * SH.MARGIN, BACK.H + 2 * SH.MARGIN, BACK.R), SH.T, SH.T / 3), [0, BACK.H / 2, BACK.T]).applyMatrix4(backM),
        xf(new THREE.BoxGeometry(PAN.W + 2 * SH.MARGIN, SH.T, PAN.D), [0, -PAN.T - SH.T / 2, -PAN.D / 2]).applyMatrix4(panM),
        xf(new THREE.BoxGeometry(PAN.W * S.BASE.W_FRAC, shellH, PAN.D * S.BASE.D_FRAC), [0, bottom + shellH / 2, -PAN.D / 2]),
      ], M.shell);
      const posts = [];
      for (const sx of [-1, 1]) {
        posts.push(xf(new THREE.CylinderGeometry(HD.POST_R, HD.POST_R, HD.GAP + BACK.R, 8), [sx * HD.POST_X, BACK.H + HD.GAP / 2, BACK.T / 2]).applyMatrix4(backM));
        posts.push(xf(new THREE.BoxGeometry(...S.RAILS.SIZE), [sx * S.RAILS.X, bottom + S.RAILS.SIZE[1] / 2, -PAN.D / 2]));
      }
      this._mesh(seat, `ck_seat_${SEAT_NAMES[k]}_frame`, posts, M.rail);

      // five-point harness lying on the empty seat, buckled on the pan
      const lift = H.LIFT;
      const buckle = panPt(0, lift + H.BUCKLE_T / 2, H.BUCKLE_Z);
      const straps = [];
      for (const sx of [-1, 1]) {
        const x = sx * H.SHOULDER_X;
        straps.push(ribbon([
          backPt(x, BACK.H - BACK.H / 4, BACK.T + SH.T + lift), backPt(x, BACK.H + lift, BACK.T / 2), backPt(x, BACK.H - BACK.R, -lift),
          backPt(x * 0.9, BACK.H / 2, -BO.T / 3 - lift), backPt(x * 0.6, PAN.R, -lift - BO.T / 3),
          panPt(sx * H.BUCKLE_R, lift, H.BUCKLE_Z + H.BUCKLE_R * 2), buckle,
        ], H.W));
        straps.push(ribbon([
          panPt(sx * H.LAP_X, lift, -PAN.R), panPt(sx * H.LAP_X * 0.6, lift, H.BUCKLE_Z * 0.5), panPt(sx * H.BUCKLE_R, lift, H.BUCKLE_Z),
        ], H.W, true));
      }
      straps.push(ribbon([panPt(0, -PAN.T / 2, -PAN.D - lift), panPt(0, lift, -PAN.D + PAN.R), panPt(0, lift, H.BUCKLE_Z - H.BUCKLE_R * 1.5), buckle], H.W));
      this._mesh(seat, `ck_seat_${SEAT_NAMES[k]}_harness`, straps, M.harness);
      const bk = new THREE.CylinderGeometry(H.BUCKLE_R, H.BUCKLE_R, H.BUCKLE_T, 20);
      bk.applyMatrix4(panM).translate(buckle.x, buckle.y, buckle.z);
      this._mesh(seat, `ck_seat_${SEAT_NAMES[k]}_buckle`, [bk], M.buckle);
    });
  }

  // ---------------------------------------------------------------- controls (joints: docs/design/heli-model.md)

  _buildControls() {
    const G = this.group;
    const M = this.mats;
    const CY = C.CYCLIC;
    const CO = C.COLLECTIVE;
    const PD = C.PEDALS;
    this.cyclics = [];
    this.collectives = [];
    this.pedals = [];
    const add = (parent, geo, mat, pos = [0, 0, 0], rot = [0, 0, 0]) => {
      const m = new THREE.Mesh(geo, mat);
      m.position.set(...pos);
      m.rotation.set(...rot);
      parent.add(m);
      return m;
    };
    SEAT_Z.forEach((z, k) => {
      const seat = SEAT_NAMES[k];
      // cyclic: pivot at the floor, stick up to a grip with its switches
      const piv = new THREE.Group();
      piv.name = `ck_cyclic_${seat}`;
      piv.position.copy(V(CY.X, CY.Y, z));
      G.add(piv);
      add(piv, new THREE.SphereGeometry(CY.BOOT_R, 12, 8, 0, Math.PI * 2, 0, HALF_PI), M.boot);
      add(piv, new THREE.CylinderGeometry(CY.R[0], CY.R[1], CY.LENGTH, 10), M.metal, [0, CY.LENGTH / 2, 0], [CY.RAKE_RAD, 0, 0]);
      add(piv, new THREE.CapsuleGeometry(CY.GRIP.R, CY.GRIP.LENGTH, 4, 10), M.grip, CY.GRIP.POS, [CY.GRIP.RAKE_RAD, 0, 0]);
      add(piv, new THREE.CylinderGeometry(CY.BUTTON.R, CY.BUTTON.R, CY.BUTTON.H, 10), M.button, CY.BUTTON.POS);
      add(piv, new THREE.CylinderGeometry(CY.HAT.R, CY.HAT.R, CY.HAT.H, 8), M.hat, CY.HAT.POS, [0, 0, HALF_PI]);
      add(piv, new THREE.BoxGeometry(...CY.TRIGGER.SIZE), M.hat, CY.TRIGGER.POS.map((v, i) => (i === 2 ? v - CY.GRIP.R : v)));
      this.cyclics.push(piv);
      // collective: pivot behind, lever forward at the left of the seat, switch box on its head
      const cp = new THREE.Group();
      cp.name = `ck_collective_${seat}`;
      cp.position.copy(V(CO.X, CO.Y, z + CO.INBOARD));
      G.add(cp);
      add(cp, new THREE.CylinderGeometry(CO.R, CO.R, CO.LENGTH, 10), M.metal, [0, 0, -CO.LENGTH / 2], [HALF_PI, 0, 0]);
      const [hw, hh, hd] = CO.HEAD;
      const hz = -(CO.LENGTH + hd / 2 - hd / 6);
      add(cp, new THREE.BoxGeometry(hw, hh, hd), M.grip, [0, 0, hz]);
      for (const [sx, sz] of CO.SWITCHES) {
        add(cp, new THREE.CylinderGeometry(CO.SWITCH.R, CO.SWITCH.R, CO.SWITCH.H, 8), M.hat, [sx, hh / 2 + CO.SWITCH.H / 2, hz - hd / 2 + sz]);
      }
      const gl = CO.GRIP.AT[1] - CO.GRIP.AT[0];
      add(cp, new THREE.CylinderGeometry(CO.GRIP.R, CO.GRIP.R, gl, 14), M.grip, [0, 0, -(CO.GRIP.AT[0] + gl / 2)], [HALF_PI, 0, 0]);
      this.collectives.push(cp);
      // pedals: each swings about a lateral hinge below its pad
      for (const [pname, s] of [['l', -1], ['r', 1]]) {
        const p = new THREE.Group();
        p.name = `ck_pedal_${seat}_${pname}`;
        p.position.copy(V(PD.X, PD.Y - PD.PIVOT_DROP, z + s * PD.SPREAD));
        add(p, new THREE.BoxGeometry(...PD.SIZE), M.pedal, [0, PD.PIVOT_DROP, 0], [PD.RAKE_RAD, 0, 0]);
        add(p, new THREE.CylinderGeometry(PD.ARM_R, PD.ARM_R, PD.PIVOT_DROP, 8), M.metal, [0, PD.PIVOT_DROP / 2, 0]);
        p.userData.side = s;
        G.add(p);
        this.pedals.push(p);
      }
    });
  }

  // ---------------------------------------------------------------- per frame

  /** inside: camera in the cockpit (draw the displays often). */
  update(dt, now, inside) {
    const S = this.store;
    const g = (n, d) => {
      const v = S.get(n);
      return isNum(v) ? v : d;
    };
    const lon = clamp(g('fcs.pilot_lon', 0), -1, 1);
    const lat = clamp(g('fcs.pilot_lat', 0), -1, 1);
    const coll = clamp(g('fcs.pilot_coll', 0), 0, 1);
    const ped = clamp(g('fcs.pilot_ped', 0), -1, 1);
    const cyc = C.CYCLIC.MAX_DEG * D2R;
    for (const c of this.cyclics) c.rotation.set(-lon * cyc, 0, -lat * cyc);
    for (const c of this.collectives) c.rotation.x = (C.COLLECTIVE.BASE_DEG + coll * C.COLLECTIVE.RANGE_DEG) * D2R;
    const swing = Math.atan2(C.PEDALS.TRAVEL, C.PEDALS.PIVOT_DROP);
    for (const p of this.pedals) {
      // the right pedal of each pair goes forward (-z) with right pedal input
      p.rotation.x = -p.userData.side * ped * swing;
    }
    const a = S.status && S.status.annunc;
    const [period, onTime] = C.LAMP_BLINK_MS;
    const blink = now % period < onTime;
    this.mwLamp.material.color.set(a && a.master_warning && blink ? K.mwOn : K.mwOff);
    this.mcLamp.material.color.set(a && a.master_caution ? K.mcOn : K.mcOff);
    // the engine control switches where the simulator has them, turned at E.SW_RATE_DPS
    const E = C.ENG_STRIP;
    const engines = (S.status && S.status.engines) || [];
    this.engSwitches.forEach((sw, i) => {
      const pos = E.SW_NAMES.indexOf(engines[i] && engines[i].switch);
      if (pos < 0) return;
      const target = E.SW_DEG[pos] * D2R;
      const step = E.SW_RATE_DPS * D2R * Math.max(0, dt);
      const d = target - sw.rotation.z;
      sw.rotation.z = Math.abs(d) <= step ? target : sw.rotation.z + Math.sign(d) * step;
    });

    if (now - this.lastDraw >= (inside ? C.DRAW_INSIDE_MS : C.DRAW_OUTSIDE_MS)) {
      this.lastDraw = now;
      this.drawScreens(now);
    }
  }

  /** Redraw the live displays that changed and upload their textures. */
  drawScreens(now) {
    for (const [page, d] of Object.entries(this.displays)) {
      if (d.draw(now)) this.screenTex[page].needsUpdate = true;
    }
  }

  dispose() {
    for (const t of this.textures) t.dispose();
    this.group.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
      if (o.material) o.material.dispose();
    });
  }
}
