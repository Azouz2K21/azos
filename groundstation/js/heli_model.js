// Detailed procedural model of the simulated aircraft: a light twin-engine helicopter of the
// H135 / EC135 class (2.7 t), built to the geometry of sim/heli.c, with its rotor head
// articulated from simulator truth. All dimensions, colours and limits are in visual_config.js.
// The same code builds the glTF model for other renderers (tools/export_heli_glb.py); node
// names, pivots and axes are listed in docs/design/heli-model.md and must stay stable.
//
// Model frame (three.js): x = right, y = up, z = aft (the nose points to -z), metres, origin at
// the CG. A body point (X forward, Y up, Z right) is V(X, Y, Z) = (Z, Y, -X).
//
// Mechanics, all from truth signals (scene3d.js passes them in update()):
//   * three main servo actuators (forward, left, right): their piston rods extend with
//     sim.act_fwd/left/right; the stationary swashplate is the plane through the rod ends, so it
//     rises with collective and tilts with cyclic; the rotating swashplate turns with the rotor;
//   * the hub turns; each blade hangs from it by a flap hinge, a lead-lag hinge and the pitch
//     (feathering) bearing; a rigid pitch horn on each blade leads it by 90 deg and a pitch link
//     joins the rotating swashplate to the horn tip (so the plate tilts the way the disc tilts);
//   * blade feathering theta(psi) = coll - lat cos(psi) - lon sin(psi) (sim.coll/lat/lon_deg),
//     psi = blade azimuth from the tail, positive anticlockwise seen from above (the sim's
//     rotor turns anticlockwise);
//   * blade flapping beta(psi) = coning + flap_fwd cos(psi) - flap_right sin(psi)
//     (sim.coning_deg, sim.flap_fwd_deg, sim.flap_right_deg): coning and tip-path-plane tilt;
//   * fenestron blade pitch from sim.tr_deg, its pitch-change servo rod from sim.act_tail, fan
//     speed TR_RATIO x rotor speed;
//   * skids compress where their contact points are below the ground.
//   At high rotor speed the blades are drawn as a motion-blurred disc: for each pixel of the
//   disc the shader adds the coverage of every blade swept during one display frame, which is
//   what a camera exposure (or the eye) sees.

import * as THREE from '../vendor/three.module.min.js';
import { clamp, isNum, D2R } from './util.js';
import {
  AIRCRAFT as A, AIRFRAME as AF, LIVERY as LV, DOORS, TAIL, SKIDS as SK, ENGINES as EN, ROTOR_HEAD as RH,
  BLADE as BL, BLUR, FENESTRON as FE, LIGHTS as LT, CABIN as CB, MATERIALS as MT,
} from './visual_config.js';

const V = (X, Y, Z = 0) => new THREE.Vector3(Z, Y, -X);
const Va = (p) => V(p[0], p[1], p[2] || 0);
const TAU = Math.PI * 2;
const UP = new THREE.Vector3(0, 1, 0);
const FWD_Z = new THREE.Vector3(0, 0, 1);
const SIDES = [['left', -1], ['right', 1]];

// ------------------------------------------------------------------ small helpers

function spow(v, e) {
  return Math.sign(v) * Math.pow(Math.abs(v), e);
}

/** Monotone cubic interpolation through (xs, ys), xs ascending. */
function pchip(xs, ys) {
  const n = xs.length;
  const d = new Array(n);
  const h = [];
  const s = [];
  for (let i = 0; i < n - 1; i++) {
    h.push(xs[i + 1] - xs[i]);
    s.push((ys[i + 1] - ys[i]) / h[i]);
  }
  d[0] = s[0];
  d[n - 1] = s[n - 2];
  for (let i = 1; i < n - 1; i++) {
    if (s[i - 1] * s[i] <= 0) d[i] = 0;
    else {
      const w1 = 2 * h[i] + h[i - 1];
      const w2 = h[i] + 2 * h[i - 1];
      d[i] = (w1 + w2) / (w1 / s[i - 1] + w2 / s[i]);
    }
  }
  return (x) => {
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    let i = 0;
    while (x > xs[i + 1]) i++;
    const t = (x - xs[i]) / h[i];
    const t2 = t * t;
    const t3 = t2 * t;
    return (2 * t3 - 3 * t2 + 1) * ys[i] + (t3 - 2 * t2 + t) * h[i] * d[i] +
      (-2 * t3 + 3 * t2) * ys[i + 1] + (t3 - t2) * h[i] * d[i + 1];
  };
}

/** Section profile from keyframes [X, yTop, yWide, yBot, halfWidth, nTop, nBot]. */
function profile(keys) {
  const k = keys.slice().sort((a, b) => a[0] - b[0]);
  const xs = k.map((r) => r[0]);
  const f = [1, 2, 3, 4, 5, 6].map((j) => pchip(xs, k.map((r) => r[j])));
  const fn = (X) => ({ X, yT: f[0](X), yW: f[1](X), yB: f[2](X), hw: f[3](X), nT: f[4](X), nB: f[5](X) });
  fn.xFront = xs[xs.length - 1];
  fn.xBack = xs[0];
  return fn;
}

/** Point of a section at angle a (0 bottom, pi/2 right, pi top, 3pi/2 left): [lateral, y]. */
function secPt(s, a) {
  const sn = Math.sin(a);
  const c = -Math.cos(a);
  const top = c >= 0;
  const lat = s.hw * spow(sn, 2 / (top ? s.nT : s.nB));
  const y = top ? s.yW + (s.yT - s.yW) * spow(c, 2 / s.nT) : s.yW + (s.yW - s.yB) * spow(c, 2 / s.nB);
  return [lat, y];
}

/**
 * Surface grid over stations Xs (front first) and section angles `angles` (ascending), with
 * uv = (along the full loft X0..X1, angle / 2pi). Returns an indexed BufferGeometry, outward normals.
 */
function surfaceGrid(prof, Xs, angles, X0, X1) {
  const pos = [];
  const uv = [];
  for (const X of Xs) {
    const s = prof(X);
    for (const a of angles) {
      const [lat, y] = secPt(s, a);
      pos.push(lat, y, -X);
      uv.push((X0 - X) / (X0 - X1), a / TAU);
    }
  }
  const W = angles.length;
  const idx = [];
  for (let i = 0; i < Xs.length - 1; i++) {
    for (let j = 0; j < W - 1; j++) {
      const a = i * W + j;
      const b = a + W;
      idx.push(a, a + 1, b, a + 1, b + 1, b);
    }
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}

/** Closed loft along body X: rings of M+1 vertices (seam at the bottom, normals welded). */
function loft(prof, Xs, M) {
  const angles = [];
  for (let j = 0; j <= M; j++) angles.push((j / M) * TAU);
  const g = surfaceGrid(prof, Xs, angles, Xs[0], Xs[Xs.length - 1]);
  const N = g.attributes.normal;
  const W = M + 1;
  for (let i = 0; i < Xs.length; i++) {
    const a = i * W;
    const b = a + M;
    const nx = N.getX(a) + N.getX(b);
    const ny = N.getY(a) + N.getY(b);
    const nz = N.getZ(a) + N.getZ(b);
    const l = Math.hypot(nx, ny, nz) || 1;
    N.setXYZ(a, nx / l, ny / l, nz / l);
    N.setXYZ(b, nx / l, ny / l, nz / l);
  }
  return g;
}

/** Copy of a geometry with every vertex moved along its normal by d (m). */
function offsetGeo(g, d) {
  const o = g.clone();
  const P = o.attributes.position;
  const N = o.attributes.normal;
  for (let i = 0; i < P.count; i++) {
    P.setXYZ(i, P.getX(i) + N.getX(i) * d, P.getY(i) + N.getY(i) * d, P.getZ(i) + N.getZ(i) * d);
  }
  return o;
}

/** The same surface seen from the other side: winding reversed, normals negated (in place). */
function flipFaces(g) {
  const idx = g.index.array;
  for (let i = 0; i < idx.length; i += 3) {
    const t = idx[i + 1];
    idx[i + 1] = idx[i + 2];
    idx[i + 2] = t;
  }
  g.index.needsUpdate = true;
  const N = g.attributes.normal;
  for (let i = 0; i < N.count; i++) N.setXYZ(i, -N.getX(i), -N.getY(i), -N.getZ(i));
  return g;
}

/** Stations from x0 down to x1, denser near x0 when bias > 1. */
function stations(x0, x1, n, bias = 1) {
  const out = [];
  for (let i = 0; i <= n; i++) out.push(x0 - (x0 - x1) * Math.pow(i / n, bias));
  return out;
}

function tube(points, r, seg = 48, radial = 10) {
  return new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points), seg, r, radial, false);
}

/** Cylinder of radius r from a to b (local coordinates of its parent). */
function rod(a, b, r, mat, radial = 8) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 1, radial), mat);
  m.position.copy(a).add(b).multiplyScalar(0.5);
  m.quaternion.setFromUnitVectors(UP, b.clone().sub(a).normalize());
  m.scale.y = a.distanceTo(b);
  return m;
}

/** NACA 4-digit thickness law (20 % section, scaled by the caller). */
function nacaT(x) {
  return 0.2969 * Math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4;
}

/** Small seeded random generator (mulberry32), uniform in [0, 1). */
function seeded(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function canvas(w, h) {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  return c;
}

function glowTexture() {
  const N = 128;
  const c = canvas(N, N);
  const g = c.getContext('2d');
  const grd = g.createRadialGradient(N / 2, N / 2, 0, N / 2, N / 2, N / 2);
  grd.addColorStop(0, 'rgba(255,255,255,1)');
  grd.addColorStop(0.12, 'rgba(255,255,255,0.85)');
  grd.addColorStop(0.35, 'rgba(255,255,255,0.22)');
  grd.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grd;
  g.fillRect(0, 0, N, N);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

// ------------------------------------------------------------------ shapes

const CABIN_P = profile(AF.CABIN);
const COWL_P = profile(AF.COWL);
const BOOM_Y = pchip(AF.BOOM.map((b) => b[0]), AF.BOOM.map((b) => b[1]));
const BOOM_R = pchip(AF.BOOM.map((b) => b[0]), AF.BOOM.map((b) => b[2]));
const BOOM_P = (X) => {
  const yc = BOOM_Y(X);
  const r = BOOM_R(X);
  return { X, yT: yc + AF.BOOM_HEIGHT_RATIO * r, yW: yc, yB: yc - AF.BOOM_HEIGHT_RATIO * r, hw: r, nT: 2, nB: 2 };
};

/** Angle a on the right side of section s where the surface is at height Y (clamped). */
function angleAt(s, Y) {
  if (Y >= s.yT) return Math.PI;
  if (Y <= s.yB) return 0;
  let lo = 0;
  let hi = Math.PI;
  for (let i = 0; i < 24; i++) {
    const m = (lo + hi) / 2;
    if (secPt(s, m)[1] < Y) lo = m;
    else hi = m;
  }
  return (lo + hi) / 2;
}

/** Point on the cabin skin at body (X, Y) on side s (+1 right, -1 left), model frame. */
function skinPoint(X, Y, s) {
  const p = CABIN_P(X);
  const [lat] = secPt(p, angleAt(p, Y));
  return new THREE.Vector3(s * lat, Y, -X);
}

/** Half width of the cabin lining (the inside of the cabin) at body (X, Y), m. */
function cabinInnerHalfWidth(X, Y) {
  const p = CABIN_P(X);
  return secPt(p, angleAt(p, Y))[0] - AF.LINING_INSET;
}

/** Height of the lining's top centre line at body X, m. */
function cabinInnerTop(X) {
  return CABIN_P(X).yT - AF.LINING_INSET;
}

/**
 * A window or door outline as the cabin textures cut it: the rounded polygon through the midpoints
 * of its sides (paintCabin), sampled in the loft's (X, section angle) space. dA narrows the outline
 * at the top centre line (the windscreen centre post). Returns [{ X, a }], closed.
 */
function outlineSamples(pts, dA) {
  const P = pts.map(([X, Y]) => ({ X, a: Y >= LV.TOP ? Math.PI - dA : angleAt(CABIN_P(X), Y) }));
  const n = P.length;
  const mid = (i) => {
    const p = P[(i + n) % n];
    const q = P[(i + 1 + n) % n];
    return { X: (p.X + q.X) / 2, a: (p.a + q.a) / 2 };
  };
  const out = [];
  const N = AF.EDGE_STEPS;
  for (let i = 0; i < n; i++) {
    const q0 = mid(i - 1);
    const c = P[i];
    const q1 = mid(i);
    for (let k = 0; k < N; k++) {
      const t = k / N;
      const u = 1 - t;
      out.push({ X: u * u * q0.X + 2 * u * t * c.X + t * t * q1.X, a: u * u * q0.a + 2 * u * t * c.a + t * t * q1.a });
    }
  }
  out.push(out[0]);
  return out;
}

/** Point of the cabin surface at (X, section angle a) on side s, moved d (m) along its outward normal. */
function cabinSurfacePoint(X, a, s, d) {
  const e = 1e-3;
  const sec = CABIN_P(X);
  const [lat, y] = secPt(sec, a);
  const pa = secPt(sec, a + e);
  const pb = secPt(sec, a - e);
  const qa = secPt(CABIN_P(X + e), a);
  const qb = secPt(CABIN_P(X - e), a);
  const tA = new THREE.Vector3(pa[0] - pb[0], pa[1] - pb[1], 0);
  const tX = new THREE.Vector3(qa[0] - qb[0], qa[1] - qb[1], -2 * e);
  const n = new THREE.Vector3().crossVectors(tA, tX).normalize();
  if (n.x * lat + n.y * (y - sec.yW) < 0) n.negate();
  return new THREE.Vector3(s * (lat + n.x * d), y + n.y * d, -X + n.z * d);
}

/**
 * The edge of an opening in the skin: a strip along the outline from the skin offset d0 to d1 (m,
 * along the normal; negative = inside), so a window or door shows the depth between the skin and
 * the lining, and a trim moulding on the lining along it (AF.EDGE_TRIM), which also covers the
 * texel-wide seam where the lining's alpha-masked opening meets the strip. trim = +1 puts the
 * moulding outside the outline (an opening), -1 inside it (the edge of a door panel). Several
 * outlines (both sides) are merged into one geometry.
 */
function edgeStrips(list) {
  const pos = [];
  const uv = [];
  const idx = [];
  const [tIn, tW] = AF.EDGE_TRIM;
  const quads = (base, n) => {
    for (let k = 0; k < n - 1; k++) {
      const a = base + 2 * k;
      idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
    }
  };
  for (const { pts, dA, s, d0, d1, trim = 1 } of list) {
    const samples = outlineSamples(pts, dA);
    const n = samples.length;
    const u = (k) => k / (n - 1);
    let base = pos.length / 3;
    samples.forEach(({ X, a }, k) => {
      for (const d of [d0, d1]) {
        const p = cabinSurfacePoint(X, a, s, d);
        pos.push(p.x, p.y, p.z);
      }
      uv.push(u(k), 0, u(k), 1);
    });
    quads(base, n);
    // trim: in the lining's tangent plane, across the outline
    const dt = d1 - AF.EDGE_TRIM_LIFT;
    const ring = samples.map(({ X, a }) => cabinSurfacePoint(X, a, s, dt));
    const inward = samples.map(({ X, a }) => cabinSurfacePoint(X, a, s, dt - 1).sub(cabinSurfacePoint(X, a, s, dt)));
    const centre = ring.slice(0, n - 1).reduce((c, p) => c.add(p), new THREE.Vector3()).multiplyScalar(1 / (n - 1));
    base = pos.length / 3;
    ring.forEach((p, k) => {
      const t = ring[Math.min(n - 1, k + 1)].clone().sub(ring[Math.max(0, k - 1)]);
      const o = new THREE.Vector3().crossVectors(t, inward[k]).normalize();
      if (o.dot(p.clone().sub(centre)) * trim < 0) o.negate(); // away from the opening (trim > 0)
      const q0 = p.clone().addScaledVector(o, -tIn);
      const q1 = p.clone().addScaledVector(o, tW);
      pos.push(q0.x, q0.y, q0.z, q1.x, q1.y, q1.z);
      uv.push(u(k), 0, u(k), 1);
    });
    quads(base, n);
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}

// ------------------------------------------------------------------ livery, window and door masks

/**
 * Paint the cabin livery (colour) and two alpha masks (windows, doors: opaque where they are) in
 * the loft's uv space: canvas x along the cabin from the nose, canvas y = section angle from the
 * belly (textures uploaded with flipY = false). Shapes are side-view outlines on the right side,
 * mirrored to the left; Y = LV.TOP means the top centre line.
 */
function paintCabin(prof, Xs) {
  const X0 = Xs[0];
  const X1 = Xs[Xs.length - 1];
  const TW = LV.TEX_W;
  const TH = LV.TEX_H;
  const col = canvas(TW, TH);
  const win = canvas(TW, TH);
  const door = canvas(TW, TH);
  const g = col.getContext('2d');
  const wg = win.getContext('2d');
  const dg = door.getContext('2d');
  const ux = (X) => ((X0 - X) / (X0 - X1)) * TW;
  const uvOf = (X, Y, side, dA = 0) => {
    const a = Y >= LV.TOP ? Math.PI - dA : angleAt(prof(X), Y);
    const v = side > 0 ? a / TAU : 1 - a / TAU;
    return [ux(X), v * TH];
  };
  const path = (ctx, pts, side, dA = 0) => {
    const P = pts.map(([X, Y]) => uvOf(X, Y, side, dA)); // rounded polygon through the midpoints
    const n = P.length;
    const mid = (i) => [(P[i][0] + P[(i + 1) % n][0]) / 2, (P[i][1] + P[(i + 1) % n][1]) / 2];
    ctx.beginPath();
    const s0 = mid(n - 1);
    ctx.moveTo(s0[0], s0[1]);
    for (let i = 0; i < n; i++) {
      const q = mid(i);
      ctx.quadraticCurveTo(P[i][0], P[i][1], q[0], q[1]);
    }
    ctx.closePath();
  };
  const line = (ctx, pts, side) => {
    ctx.beginPath();
    pts.forEach(([X, Y], i) => {
      const [x, y] = uvOf(X, Y, side);
      if (i) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
    });
    ctx.stroke();
  };

  g.fillStyle = LV.WHITE;
  g.fillRect(0, 0, TW, TH);
  const rnd = seeded(LV.NOISE_SEED); // same texture every time (reproducible glTF export)
  for (let i = 0; i < LV.NOISE_SPECKS; i++) {
    const k = 120 + rnd() * 40;
    g.fillStyle = `rgba(${k},${k},${k + 5},0.025)`;
    g.fillRect(rnd() * TW, rnd() * TH, 2 + rnd() * 30, 2 + rnd() * 6);
  }
  // livery: graphite lower body with a sweeping edge, accent and pin stripes above it
  const lower = [];
  const accent = [];
  for (let X = X0 + LV.OUTLINE_STEP; X >= X1 - LV.OUTLINE_STEP; X -= LV.OUTLINE_STEP) {
    const t = (X0 - X) / (X0 - X1);
    const y = LV.LOWER_EDGE[0] + LV.LOWER_EDGE[1] * t * t + LV.LOWER_EDGE[2] * Math.sin(t * Math.PI);
    lower.push([X, y]);
    accent.push([X, y + LV.ACCENT_OFFSET[0] + LV.ACCENT_OFFSET[1] * t]);
  }
  for (const [, side] of SIDES) {
    g.fillStyle = LV.GRAPHITE;
    path(g, [...lower, [X1 - LV.OUTLINE_STEP, -LV.TOP], [X0 + LV.OUTLINE_STEP, -LV.TOP]], side);
    g.fill();
    g.strokeStyle = LV.ACCENT;
    g.lineWidth = LV.ACCENT_WIDTH;
    line(g, accent, side);
    g.strokeStyle = LV.PINSTRIPE;
    g.lineWidth = LV.PINSTRIPE_WIDTH;
    line(g, accent.map(([X, Y]) => [X, Y + LV.PINSTRIPE_OFFSET]), side);
  }
  g.fillStyle = LV.GRAPHITE;
  g.fillRect(0, 0, TW, LV.BELLY_BAND * TH);
  g.fillRect(0, (1 - LV.BELLY_BAND) * TH, TW, LV.BELLY_BAND * TH);
  g.fillStyle = LV.RADOME;
  g.fillRect(0, 0, ux(LV.RADOME_X), TH);

  // windows: dark seal in the paint, opaque in the window mask
  const framed = new Set([LV.WINDSCREEN, LV.ROOF_WINDOW]);
  const wins = [LV.WINDSCREEN, LV.CHIN, LV.FRONT_DOOR_WINDOW, LV.REAR_DOOR_WINDOW, LV.ROOF_WINDOW];
  wg.fillStyle = '#fff';
  dg.fillStyle = '#fff';
  for (const [, side] of SIDES) {
    for (const w of wins) {
      const dA = framed.has(w) ? LV.CENTRE_POST_RAD : 0;
      g.fillStyle = LV.FRAME;
      path(g, w, side, dA / 2);
      g.fill();
      g.lineWidth = LV.FRAME_WIDTH;
      g.strokeStyle = LV.FRAME;
      g.stroke();
      path(wg, w, side, dA);
      wg.fill();
    }
    for (const d of [DOORS.FRONT, DOORS.SLIDE]) {
      path(dg, d.OUTLINE, side);
      dg.fill();
    }
  }
  // panel lines (door outlines too) and door handles
  g.strokeStyle = LV.PANEL_LINE;
  g.lineWidth = LV.PANEL_LINE_WIDTH;
  for (const [, side] of SIDES) {
    for (const pl of LV.PANEL_LINES) line(g, pl, side);
    for (const d of [DOORS.FRONT, DOORS.SLIDE]) {
      path(g, d.OUTLINE, side);
      g.stroke();
    }
    g.fillStyle = LV.HANDLE;
    for (const [X, Y] of LV.HANDLES) {
      const [hx, hy] = uvOf(X, Y, side);
      g.fillRect(hx - LV.HANDLE_PX[0] / 2, hy - LV.HANDLE_PX[1] / 2, LV.HANDLE_PX[0], LV.HANDLE_PX[1]);
    }
  }
  // name on the rear cabin (canvas y runs up on the right side, down on the left side)
  for (const [, side] of SIDES) {
    const [x, y] = uvOf(LV.LOGO.X, LV.LOGO.Y, side);
    g.save();
    g.translate(x, y);
    if (side > 0) g.scale(-1, -1);
    g.fillStyle = LV.GRAPHITE;
    g.font = LV.LOGO.FONT;
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText(LV.LOGO.TEXT, 0, 0);
    g.restore();
  }
  return { col, win, door };
}

/**
 * RGBA canvas w x h: the base picture (or white) kept only where the mask drawn by keep(ctx) is
 * opaque. Used to bake the window and door cut-outs into texture alpha (exports to glTF as-is).
 */
/**
 * The triangles of an indexed geometry whose uv footprint touches a pixel of mask (a canvas, uv
 * (0,0) = its top-left) with alpha > 0, with only the vertices they use. A glass sheet made from the
 * whole cabin loft keeps its windows (the rest is cut by the alpha mask anyway), so the exported
 * model carries no invisible glass.
 */
const MASK_SAT = new WeakMap(); // mask canvas -> summed-area table of its opaque pixels (read once)

function facesOnMask(g, mask) {
  const W = mask.width;
  const H = mask.height;
  let sat = MASK_SAT.get(mask);
  if (!sat) {
    const a = mask.getContext('2d').getImageData(0, 0, W, H).data;
    sat = new Uint32Array((W + 1) * (H + 1));
    for (let y = 0; y < H; y++) {
      let row = 0;
      for (let x = 0; x < W; x++) {
        row += a[(y * W + x) * 4 + 3] > 0 ? 1 : 0;
        sat[(y + 1) * (W + 1) + x + 1] = sat[y * (W + 1) + x + 1] + row;
      }
    }
    MASK_SAT.set(mask, sat);
  }
  const any = (x0, y0, x1, y1) => {
    const X0 = Math.max(0, x0);
    const Y0 = Math.max(0, y0);
    const X1 = Math.min(W, x1);
    const Y1 = Math.min(H, y1);
    if (X1 <= X0 || Y1 <= Y0) return false;
    const S = (x, y) => sat[y * (W + 1) + x];
    return S(X1, Y1) - S(X0, Y1) - S(X1, Y0) + S(X0, Y0) > 0;
  };
  const idx = g.index.array;
  const uv = g.attributes.uv;
  const keep = [];
  for (let i = 0; i < idx.length; i += 3) {
    let u0 = Infinity;
    let v0 = Infinity;
    let u1 = -Infinity;
    let v1 = -Infinity;
    for (let k = 0; k < 3; k++) {
      const u = uv.getX(idx[i + k]);
      const v = uv.getY(idx[i + k]);
      u0 = Math.min(u0, u);
      u1 = Math.max(u1, u);
      v0 = Math.min(v0, v);
      v1 = Math.max(v1, v);
    }
    if (any(Math.floor(u0 * W) - 1, Math.floor(v0 * H) - 1, Math.ceil(u1 * W) + 1, Math.ceil(v1 * H) + 1)) keep.push(idx[i], idx[i + 1], idx[i + 2]);
  }
  // compact the vertices
  const map = new Map();
  const out = new THREE.BufferGeometry();
  const index = keep.map((v) => {
    if (!map.has(v)) map.set(v, map.size);
    return map.get(v);
  });
  for (const [name, attr] of Object.entries(g.attributes)) {
    const n = attr.itemSize;
    const arr = new Float32Array(map.size * n);
    for (const [from, to] of map) for (let c = 0; c < n; c++) arr[to * n + c] = attr.array[from * n + c];
    out.setAttribute(name, new THREE.BufferAttribute(arr, n));
  }
  out.setIndex(index);
  return out;
}

function maskedCanvas(base, w, h, keep) {
  const m = canvas(w, h);
  keep(m.getContext('2d'), w, h);
  const c = canvas(w, h);
  const g = c.getContext('2d');
  if (base) g.drawImage(base, 0, 0, w, h);
  else {
    g.fillStyle = '#fff';
    g.fillRect(0, 0, w, h);
  }
  g.globalCompositeOperation = 'destination-in';
  g.drawImage(m, 0, 0);
  return c;
}

/** Boom texture: white top, graphite bottom, accent line (v = section angle from the belly). */
function paintBand() {
  const N = LV.BAND_TEX;
  const c = canvas(N, N);
  const g = c.getContext('2d');
  g.fillStyle = LV.WHITE;
  g.fillRect(0, 0, N, N);
  g.fillStyle = LV.GRAPHITE;
  g.fillRect(0, 0, N, LV.BOOM_LOWER * N);
  g.fillRect(0, (1 - LV.BOOM_LOWER) * N, N, LV.BOOM_LOWER * N);
  g.fillStyle = LV.ACCENT;
  g.fillRect(0, LV.BOOM_LOWER * N, N, LV.BOOM_ACCENT_PX);
  g.fillRect(0, (1 - LV.BOOM_LOWER) * N - LV.BOOM_ACCENT_PX, N, LV.BOOM_ACCENT_PX);
  return c;
}

// ------------------------------------------------------------------ blades

/** Main rotor blade in the pitch frame: span along +z from the flap hinge, LE toward +x. */
function bladeGeometry() {
  const R = A.ROTOR_RADIUS;
  const c0 = A.CHORD;
  const NA = BL.FOIL_POINTS;
  const rs = [];
  for (let r = BL.ROOT_R; r < BL.TIP_START_R; r += BL.INNER_STEP) rs.push(r);
  for (let r = BL.TIP_START_R; r < R; r += BL.TIP_STEP) rs.push(r);
  rs.push(R);
  const ring = []; // around the section: upper TE -> LE, lower LE -> TE; x = 0 LE .. 1 TE
  const pt = (i, sgn) => {
    const x = 0.5 - 0.5 * Math.cos((i / NA) * Math.PI);
    return [x, BL.CAMBER * Math.sin(Math.PI * x) + sgn * BL.THICKNESS * nacaT(x)];
  };
  for (let i = NA; i >= 0; i--) ring.push(pt(i, 1));
  for (let i = 1; i <= NA; i++) ring.push(pt(i, -1));
  const K = ring.length;
  const pos = [];
  const colr = [];
  for (const r of rs) {
    let c = c0;
    let le = 0.25 * c0; // pitch axis at the quarter chord
    if (r < BL.ROOT_TAPER_R) c = c0 * (BL.ROOT_CHORD_FRAC + (1 - BL.ROOT_CHORD_FRAC) * (r - BL.ROOT_R) / (BL.ROOT_TAPER_R - BL.ROOT_R));
    const s = clamp((r - BL.TIP_START_R) / (R - BL.TIP_START_R), 0, 1);
    if (s > 0) {
      c = c0 * (1 - BL.TIP_CHORD_LOSS * s * s);
      le = 0.25 * c0 - BL.TIP_SWEEP * s * s;
    }
    const tw = BL.TWIST_DEG * D2R * (r / R - BL.TWIST_REF);
    const ct = Math.cos(tw);
    const st = Math.sin(tw);
    for (let k = 0; k < K; k++) {
      const [fx, fy] = ring[k];
      const x = le - fx * c;
      const y = fy * c - BL.TIP_DROOP * s;
      pos.push(x * ct - y * st, x * st + y * ct, r - A.HINGE);
      colr.push(...(fx < BL.EROSION_FRAC ? BL.EROSION_RGB : BL.BODY_RGB));
    }
  }
  const idx = [];
  for (let i = 0; i < rs.length - 1; i++) {
    for (let k = 0; k < K - 1; k++) {
      const a = i * K + k;
      const b = a + K;
      idx.push(a, b, a + 1, a + 1, b, b + 1);
    }
  }
  const last = (rs.length - 1) * K; // tip cap, facing outboard
  for (let k = 1; k < K - 2; k++) idx.push(last, last + k + 1, last + k);
  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
  g.setAttribute('color', new THREE.Float32BufferAttribute(colr, 3));
  g.setIndex(idx);
  g.computeVertexNormals();
  return g;
}

/** Control cuff over the flexbeam: an elliptic tube, in the pitch frame. */
function cuffGeometry() {
  const C = RH.CUFF;
  const pts = [];
  const N = 14;
  for (let i = 0; i <= N; i++) {
    const t = i / N;
    const r = C.R0 + t * (C.R1 - C.R0);
    const w = C.HALF_WIDTH - C.TAPER * t + C.BULGE * Math.sin(t * Math.PI);
    pts.push(new THREE.Vector2(w, r - A.HINGE));
  }
  const g = new THREE.LatheGeometry(pts, 16);
  g.rotateX(Math.PI / 2); // lathe axis (y) along the span (z)
  g.scale(C.CHORD_SCALE, C.THICK_SCALE, 1);
  return g;
}

// ------------------------------------------------------------------ the model

export class HeliModel {
  /** @param {object} opt { physicalPaint: bool, anisotropy: number } */
  constructor(opt = {}) {
    this.opt = opt;
    this.root = new THREE.Group(); // posed by the scene at the CG
    this.root.name = 'heli';
    this.rotorAz = 0;
    this.fanAz = 0;
    this.t = 0;
    this.blur = 0;
    this.mats = {};
    this.textures = [];
    this._v = new THREE.Vector3();
    this._v2 = new THREE.Vector3();
    this._buildMaterials();
    this.fuselage = this._group('fuselage');
    this._buildFuselage();
    this._buildDoors();
    this._buildTail();
    this._buildSkids();
    this._buildEngines();
    this._buildRotorHead();
    this._buildFenestron();
    this._buildLights();
    this._buildCabinFurniture();
    this.root.traverse((o) => {
      if (o.isMesh && o.userData.noShadow !== true) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
  }

  _group(name, parent = this.root) {
    const g = new THREE.Group();
    g.name = name;
    parent.add(g);
    return g;
  }

  /** Add a mesh (named when a name is given) to parent (default: the static fuselage group). */
  _add(mesh, parent = this.fuselage, name = '') {
    if (name) mesh.name = name;
    parent.add(mesh);
    return mesh;
  }

  // ---------------------------------------------------------------- materials

  _buildMaterials() {
    const M = this.mats;
    const aniso = this.opt.anisotropy || 4;
    this.cabinXs = stations(CABIN_P.xFront, CABIN_P.xBack, AF.CABIN_RINGS, AF.STATION_BIAS);
    const { col, win, door } = paintCabin(CABIN_P, this.cabinXs);
    const TW = LV.TEX_W;
    const TH = LV.TEX_H;
    const tex = (c, srgb = true) => {
      const t = new THREE.CanvasTexture(c);
      if (srgb) t.colorSpace = THREE.SRGBColorSpace;
      t.anisotropy = aniso;
      t.flipY = false;
      this.textures.push(t);
      return t;
    };
    const op = (g, src, w, h, mode = 'source-over') => {
      g.globalCompositeOperation = mode;
      g.drawImage(src, 0, 0, w, h);
    };
    const keepSkin = (g, w, h) => {
      g.fillStyle = '#fff';
      g.fillRect(0, 0, w, h);
      op(g, win, w, h, 'destination-out');
      op(g, door, w, h, 'destination-out');
    };
    const keepDoor = (g, w, h) => {
      op(g, door, w, h);
      op(g, win, w, h, 'destination-out');
    };
    const keepGlass = (g, w, h) => {
      op(g, win, w, h);
      op(g, door, w, h, 'destination-out');
    };
    const keepDoorGlass = (g, w, h) => {
      op(g, win, w, h);
      op(g, door, w, h, 'destination-in');
    };
    const skinTex = tex(maskedCanvas(col, TW, TH, keepSkin));
    const doorTex = tex(maskedCanvas(col, TW, TH, keepDoor));
    const hw = TW / 2;
    const hh = TH / 2;
    const liningTex = tex(maskedCanvas(null, hw, hh, keepSkin));
    const doorLiningTex = tex(maskedCanvas(null, hw, hh, keepDoor));
    this.glassMask = maskedCanvas(null, hw, hh, keepGlass);
    this.doorGlassMask = maskedCanvas(null, hw, hh, keepDoorGlass);
    const glassTex = tex(this.glassMask);
    const doorGlassTex = tex(this.doorGlassMask);
    const boomTex = tex(paintBand());

    const Paint = this.opt.physicalPaint ? THREE.MeshPhysicalMaterial : THREE.MeshStandardMaterial;
    const coat = this.opt.physicalPaint ? { clearcoat: MT.CLEARCOAT, clearcoatRoughness: MT.CLEARCOAT_ROUGHNESS } : {};
    const paint = (o) => new Paint({ roughness: MT.PAINT_ROUGHNESS, metalness: 0, ...coat, ...o });
    const std = (color, roughness, metalness = 0, o = {}) => new THREE.MeshStandardMaterial({ color, roughness, metalness, ...o });
    // glass: the reflection is added at full strength over a lightly tinted see-through pane
    const glass = (map) => new THREE.MeshStandardMaterial({
      color: MT.GLASS.color, map, roughness: MT.GLASS.roughness, metalness: 0, transparent: true,
      opacity: MT.GLASS.opacity, alphaTest: 0.05, depthWrite: false, envMapIntensity: MT.GLASS.envMapIntensity,
      blending: THREE.CustomBlending, blendSrc: THREE.OneFactor, blendDst: THREE.OneMinusSrcAlphaFactor,
      blendSrcAlpha: THREE.ZeroFactor, blendDstAlpha: THREE.OneFactor,
    });
    M.cabin = paint({ map: skinTex, alphaTest: 0.5 });
    M.door = paint({ map: doorTex, alphaTest: 0.5 });
    M.lining = std(MT.LINING, 0.85, 0, { map: liningTex, alphaTest: 0.5 });
    M.doorLining = std(MT.LINING, 0.85, 0, { map: doorLiningTex, alphaTest: 0.5 });
    M.glass = glass(glassTex);
    M.doorGlass = glass(doorGlassTex);
    M.boom = paint({ map: boomTex });
    M.paint = paint({ color: LV.WHITE });
    M.graphite = paint({ color: LV.GRAPHITE });
    M.metal = std(MT.METAL, 0.32, 0.9);
    M.darkMetal = std(MT.DARK_METAL, 0.5, 0.7);
    M.hot = std(MT.HOT_METAL, 0.42, 0.85, { side: THREE.DoubleSide });
    M.black = std(MT.BLACK, 0.9);
    M.blade = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.5, metalness: 0.15 });
    M.skid = std(MT.SKID, 0.35, 0.85);
    M.hydraulic = std(MT.HYDRAULIC, 0.18, 1.0);
    M.fan = std(MT.FAN, 0.55, 0.4);
    M.interior = std(MT.INTERIOR, 0.85);
    M.seat = std(MT.SEAT, 0.95);
    M.grille = std(MT.GRILLE, 0.9);
    M.seal = std(MT.SEAL, 0.9, 0, { side: THREE.DoubleSide });
  }

  // ---------------------------------------------------------------- fuselage

  _buildFuselage() {
    const M = this.mats;
    const geo = loft(CABIN_P, this.cabinXs, AF.CABIN_SEGMENTS);
    this._add(new THREE.Mesh(geo, M.cabin), this.fuselage, 'cabin_skin');
    this._add(new THREE.Mesh(flipFaces(offsetGeo(geo, -AF.LINING_INSET)), M.lining), this.fuselage, 'cabin_lining').userData.noShadow = true;
    const glass = this._add(new THREE.Mesh(facesOnMask(offsetGeo(geo, AF.GLASS_OFFSET), this.glassMask), M.glass), this.fuselage, 'cabin_glass');
    glass.userData.noShadow = true;
    glass.renderOrder = 3;
    // inner face of the glass (seen from the cabin), GLASS_THICKNESS inside the outer one
    const innerGeo = facesOnMask(flipFaces(offsetGeo(geo, AF.GLASS_OFFSET - AF.GLASS_THICKNESS)), this.glassMask);
    const inner = this._add(new THREE.Mesh(innerGeo, M.glass), this.fuselage, 'cabin_glass_inner');
    inner.userData.noShadow = true;
    inner.renderOrder = 3;
    // window edges (glass to lining) and the edges of the door openings (skin to lining)
    const edges = [];
    for (const [, s] of SIDES) {
      for (const w of [LV.WINDSCREEN, LV.CHIN, LV.ROOF_WINDOW]) {
        const dA = w === LV.CHIN ? 0 : LV.CENTRE_POST_RAD;
        edges.push({ pts: w, dA, s, d0: AF.GLASS_OFFSET, d1: -AF.LINING_INSET });
      }
      for (const d of [DOORS.FRONT, DOORS.SLIDE]) edges.push({ pts: d.OUTLINE, dA: 0, s, d0: 0, d1: -AF.LINING_INSET });
    }
    this._add(new THREE.Mesh(edgeStrips(edges), M.seal), this.fuselage, 'cabin_edges').userData.noShadow = true;

    // engine and transmission cowling with panel seams
    this._add(new THREE.Mesh(loft(COWL_P, stations(COWL_P.xFront, COWL_P.xBack, AF.COWL_RINGS), AF.COWL_SEGMENTS), M.paint), this.fuselage, 'cowling');
    const segs = AF.COWL_SEGMENTS;
    AF.COWL_SEAMS_X.forEach((X, k) => {
      const s = COWL_P(X);
      const pts = [];
      for (let j = segs / 6; j <= (segs * 5) / 6; j++) {
        const [lat, y] = secPt(s, (j / segs) * TAU);
        pts.push(new THREE.Vector3(lat, y + AF.COWL_SEAM_RADIUS / 3, -X));
      }
      this._add(new THREE.Mesh(tube(pts, AF.COWL_SEAM_RADIUS, 40, 4), M.black), this.fuselage, `cowling_seam${k}`).userData.noShadow = true;
    });

    // tail boom
    const bx = AF.BOOM.map((b) => b[0]);
    this._add(new THREE.Mesh(loft(BOOM_P, stations(Math.max(...bx), Math.min(...bx), AF.BOOM_RINGS), AF.BOOM_SEGMENTS), M.boom), this.fuselage, 'tail_boom');

    // antennas and pitot tubes
    AF.ANTENNAS.forEach(([X, Y, rake], k) => {
      const ant = this._add(new THREE.Mesh(new THREE.BoxGeometry(...AF.ANTENNA_SIZE), M.black), this.fuselage, `antenna${k}`);
      ant.position.copy(V(X, Y));
      ant.rotation.x = rake;
    });
    const P = AF.PITOTS;
    for (const [name, s] of SIDES) {
      const p = this._add(new THREE.Mesh(new THREE.CylinderGeometry(P.R[0], P.R[1], P.LENGTH, 6), M.metal), this.fuselage, `pitot_${name}`);
      p.rotation.x = Math.PI / 2;
      p.position.copy(V(P.X, P.Y, s * P.Z));
    }
  }

  // ---------------------------------------------------------------- doors (pivot at the hinge)

  /**
   * Each door is a node with its origin on the hinge line (crew doors) or at the forward upper
   * rail roller (sliding doors). Local axes: X out of the cabin, Z aft, Y = Z x X (up on the right
   * side, down on the left), so a positive rotation about Y opens a crew door on either side and
   * a sliding door opens along +Z. The panel, its lining and its window are children.
   */
  _buildDoors() {
    const M = this.mats;
    const X0 = this.cabinXs[0];
    const X1 = this.cabinXs[this.cabinXs.length - 1];
    this.doors = {};
    const make = (key, d, sideName, s) => {
      const xs = d.OUTLINE.map((p) => p[0]);
      const ys = d.OUTLINE.map((p) => p[1]);
      const xa = Math.max(...xs) + DOORS.MARGIN;
      const xb = Math.min(...xs) - DOORS.MARGIN;
      const Xs = [xa, ...this.cabinXs.filter((X) => X < xa && X > xb), xb];
      let aLo = Math.PI;
      let aHi = 0;
      for (const X of Xs) {
        const p = CABIN_P(X);
        aLo = Math.min(aLo, angleAt(p, Math.min(...ys) - DOORS.MARGIN));
        aHi = Math.max(aHi, angleAt(p, Math.max(...ys) + DOORS.MARGIN));
      }
      const step = TAU / AF.CABIN_SEGMENTS;
      const ang = [aLo];
      for (let a = Math.ceil(aLo / step) * step; a < aHi; a += step) if (a > aLo) ang.push(a);
      ang.push(aHi);
      const angles = s > 0 ? ang : ang.map((a) => TAU - a).reverse();
      const geo = surfaceGrid(CABIN_P, Xs, angles, X0, X1);

      // pivot frame
      let origin;
      let yAxis;
      if (d.HINGE_X !== undefined) {
        const bot = skinPoint(d.HINGE_X, d.HINGE_Y[0], s);
        const top = skinPoint(d.HINGE_X, d.HINGE_Y[1], s);
        origin = bot.clone().add(top).multiplyScalar(0.5);
        yAxis = top.clone().sub(bot).normalize().multiplyScalar(s);
      } else {
        origin = skinPoint(d.PIVOT[0], d.PIVOT[1], s);
        yAxis = new THREE.Vector3(0, s, 0);
      }
      const out = new THREE.Vector3(s, 0, 0);
      const xAxis = out.sub(yAxis.clone().multiplyScalar(out.dot(yAxis))).normalize();
      const zAxis = new THREE.Vector3().crossVectors(xAxis, yAxis).normalize();
      const node = this._group(`door_${key}_${sideName}`);
      node.position.copy(origin);
      node.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(xAxis, yAxis, zAxis));
      node.updateMatrix();
      const inv = node.matrix.clone().invert();
      const part = (g, mat, name, order = 0) => {
        g.applyMatrix4(inv);
        const m = this._add(new THREE.Mesh(g, mat), node, `door_${key}_${sideName}_${name}`);
        m.renderOrder = order;
        return m;
      };
      part(offsetGeo(geo, DOORS.GAP), M.door, 'panel');
      part(flipFaces(offsetGeo(geo, DOORS.GAP - AF.LINING_INSET)), M.doorLining, 'lining').userData.noShadow = true;
      const gl = part(facesOnMask(offsetGeo(geo, DOORS.GAP + AF.GLASS_OFFSET), this.doorGlassMask), M.doorGlass, 'glass', 3);
      gl.userData.noShadow = true;
      const gi = part(facesOnMask(flipFaces(offsetGeo(geo, DOORS.GAP + AF.GLASS_OFFSET - AF.GLASS_THICKNESS)), this.doorGlassMask), M.doorGlass, 'glass_inner', 3);
      gi.userData.noShadow = true;
      const win = key === 'front' ? LV.FRONT_DOOR_WINDOW : LV.REAR_DOOR_WINDOW;
      part(edgeStrips([
        { pts: win, dA: 0, s, d0: DOORS.GAP + AF.GLASS_OFFSET, d1: DOORS.GAP - AF.LINING_INSET },
        { pts: d.OUTLINE, dA: 0, s, d0: DOORS.GAP, d1: DOORS.GAP - AF.LINING_INSET, trim: -1 },
      ]), M.seal, 'edges').userData.noShadow = true;
      this.doors[`${key}_${sideName}`] = node;
    };
    for (const [sideName, s] of SIDES) {
      make('front', DOORS.FRONT, sideName, s);
      make('slide', DOORS.SLIDE, sideName, s);
    }
  }

  // ---------------------------------------------------------------- tail: fin, fenestron shroud, stabiliser

  _buildTail() {
    const M = this.mats;
    // shapes are drawn in (aft distance, height) and extruded sideways
    const toModel = new THREE.Matrix4().set(0, 0, -1, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1);
    const extrude = (shape, depth, bevel, mat, name, curveSegments = 32) => {
      const g = new THREE.ExtrudeGeometry(shape, {
        depth, bevelEnabled: bevel > 0, bevelThickness: bevel, bevelSize: bevel, bevelSegments: 3, curveSegments,
      });
      g.translate(0, 0, -depth / 2);
      g.applyMatrix4(toModel);
      g.computeVertexNormals();
      return this._add(new THREE.Mesh(g, mat), this.fuselage, name);
    };
    const poly = (pts) => {
      const s = new THREE.Shape();
      s.moveTo(pts[0][0], pts[0][1]);
      for (let i = 1; i < pts.length; i++) s.lineTo(pts[i][0], pts[i][1]);
      s.closePath();
      return s;
    };
    const fanC = [-A.TR_X, A.TR_Y];
    const fin = poly(TAIL.FIN);
    const hole = new THREE.Path();
    hole.absarc(fanC[0], fanC[1], TAIL.FIN_HOLE_R, 0, TAU, true);
    fin.holes.push(hole);
    extrude(fin, TAIL.FIN_THICKNESS, TAIL.FIN_BEVEL, M.paint, 'fin');
    const ring = new THREE.Shape();
    ring.absarc(fanC[0], fanC[1], TAIL.SHROUD_OUTER_R, 0, TAU, false);
    const duct = new THREE.Path();
    duct.absarc(fanC[0], fanC[1], A.TR_RADIUS, 0, TAU, true);
    ring.holes.push(duct);
    extrude(ring, TAIL.SHROUD_DEPTH, TAIL.SHROUD_BEVEL, M.paint, 'fin_shroud', 48);
    const liner = this._add(new THREE.Mesh(
      flipFaces(new THREE.CylinderGeometry(A.TR_RADIUS, A.TR_RADIUS, TAIL.LINER_DEPTH, 40, 1, true)),
      new THREE.MeshStandardMaterial({ color: TAIL.LINER_COLOR, roughness: 0.7 })), this.fuselage, 'fin_duct');
    liner.rotation.z = Math.PI / 2;
    liner.position.copy(V(A.TR_X, A.TR_Y));
    extrude(poly(TAIL.FIN_BAND), TAIL.FIN_BAND_THICKNESS, 0, M.graphite, 'fin_band');

    // horizontal stabiliser (inverted camber) with endplates
    const S = TAIL.STAB;
    const foil = new THREE.Shape();
    const at = (i, sgn) => {
      const x = 0.5 - 0.5 * Math.cos((i / 20) * Math.PI);
      return [-S.X - 0.25 * S.CHORD + x * S.CHORD, S.Y + S.CAMBER * Math.sin(Math.PI * x) + sgn * S.THICK * nacaT(x) * S.CHORD];
    };
    foil.moveTo(...at(0, 1));
    for (let i = 1; i <= 20; i++) foil.lineTo(...at(i, 1));
    for (let i = 19; i >= 1; i--) foil.lineTo(...at(i, -1));
    foil.closePath();
    extrude(foil, S.SPAN, 0, M.paint, 'stabiliser', 4);
    for (const [name, s] of SIDES) {
      const ep = extrude(poly(TAIL.ENDPLATE.map(([d, h]) => [-S.X + d, h])), TAIL.ENDPLATE_THICKNESS, 0.01, M.graphite, `stabiliser_endplate_${name}`);
      ep.position.x = s * TAIL.ENDPLATE_Z;
    }
    const B = TAIL.BUMPER;
    const bump = this._add(new THREE.Mesh(new THREE.CylinderGeometry(B.R, B.R, B.LENGTH, 8), M.skid), this.fuselage, 'tail_bumper');
    bump.position.copy(V(B.X, B.Y));
    bump.rotation.x = Math.PI / 2 - B.RAKE_RAD;
  }

  // ---------------------------------------------------------------- skids (compress on the ground)

  _buildSkids() {
    const M = this.mats;
    const r = SK.TUBE_R;
    const yc = A.SKID_Y + r; // tube centre line
    this.skids = [];
    for (const [name, s] of SIDES) {
      const grp = this._group(`skid_${name}`);
      grp.position.x = s * A.SKID_HALF_TRACK;
      grp.add(Object.assign(new THREE.Mesh(tube(SK.PATH.map(([X, dy]) => V(X, yc + dy)), r, 64, 10), M.skid), { name: `skid_${name}_tube` }));
      const end = SK.PATH[SK.PATH.length - 1];
      const cap = new THREE.Mesh(new THREE.SphereGeometry(r, 10, 8), M.skid);
      cap.position.copy(V(end[0], yc + end[1]));
      grp.add(cap);
      const step = new THREE.Mesh(new THREE.BoxGeometry(...SK.STEP.SIZE), M.darkMetal);
      step.name = `skid_${name}_step`;
      step.position.copy(V(SK.STEP.X, yc + r, -s * SK.STEP.INBOARD));
      grp.add(step);
      for (const X of [A.SKID_FRONT_X, A.SKID_REAR_X]) {
        const shoe = new THREE.Mesh(new THREE.BoxGeometry(...SK.SHOE_SIZE), M.darkMetal);
        shoe.position.copy(V(X, A.SKID_Y + SK.SHOE_SIZE[1] / 2));
        grp.add(shoe);
      }
      // cross-tube halves: pivot at the belly attachment, scaled in y to follow the skid
      const [ay, az] = SK.CROSS_ATTACH;
      const halves = SK.CROSS_X.map((X, k) => {
        const h = this._group(`skid_crosstube_${k ? 'rear' : 'front'}_${name}`);
        h.position.copy(V(X, ay, s * az));
        const pts = [new THREE.Vector3(0, 0, 0), ...SK.CROSS_BEND.map(([l, v]) => new THREE.Vector3(s * l, v, 0)),
          new THREE.Vector3(s * (A.SKID_HALF_TRACK - az), yc - ay, 0)];
        h.add(new THREE.Mesh(tube(pts, SK.CROSS_R, 32, 8), M.skid));
        const fair = new THREE.Mesh(new THREE.SphereGeometry(SK.FAIRING_R, 12, 8), M.graphite);
        fair.scale.set(...SK.FAIRING_SCALE);
        h.add(fair);
        return h;
      });
      this.skids.push({ side: s, grp, halves, comp: [0, 0] });
    }
  }

  // ---------------------------------------------------------------- engines: intakes and exhausts

  _buildEngines() {
    const M = this.mats;
    const I = EN.INTAKE;
    const E = EN.EXHAUST;
    this.exhausts = [];
    for (const [name, s] of SIDES) {
      const eng = this._group(`engine_${name}`, this.fuselage);
      const [lat, y] = secPt(COWL_P(I.X), Math.PI / 2 + I.ANGLE_RAD);
      const grille = this._add(new THREE.Mesh(new THREE.CircleGeometry(1, 32), M.grille), eng, `engine_${name}_intake`);
      grille.scale.set(I.SIZE[0], I.SIZE[1], 1);
      grille.position.copy(V(I.X, y, s * lat));
      grille.lookAt(grille.position.clone().add(new THREE.Vector3(s, I.NORMAL_UP, 0)));
      grille.userData.noShadow = true;
      const lip = this._add(new THREE.Mesh(new THREE.TorusGeometry(1, I.LIP_TUBE, 6, 32), M.graphite), eng);
      lip.scale.set(I.SIZE[0], I.SIZE[1], I.SIZE[0]);
      lip.position.copy(grille.position);
      lip.quaternion.copy(grille.quaternion);
      const half = (I.BARS - 1) / 2;
      for (let k = -half; k <= half; k++) {
        const len = 2 * I.SIZE[0] * Math.sqrt(Math.max(0, 1 - ((k * I.BAR_GAP) / I.SIZE[1]) ** 2)); // chord of the ellipse
        const bar = this._add(new THREE.Mesh(new THREE.BoxGeometry(len, I.BAR[0], I.BAR[1]), M.darkMetal), eng);
        bar.position.copy(grille.position);
        bar.quaternion.copy(grille.quaternion);
        bar.translateY(k * I.BAR_GAP);
      }
      const base = V(E.X, E.Y, s * E.Z);
      const dir = new THREE.Vector3(s * E.DIR[0], E.DIR[1], E.DIR[2]).normalize();
      const pipe = this._add(new THREE.Mesh(new THREE.CylinderGeometry(E.R[0], E.R[1], E.LENGTH, 20, 1, true), M.hot), eng, `engine_${name}_exhaust`);
      pipe.position.copy(base).addScaledVector(dir, E.LENGTH * E.PIPE_AT);
      pipe.quaternion.setFromUnitVectors(UP, dir);
      const inner = this._add(new THREE.Mesh(new THREE.CircleGeometry(E.R[0] * E.INNER_FRAC, 20), M.black), eng);
      inner.position.copy(base).addScaledVector(dir, E.LENGTH * E.INNER_AT);
      inner.quaternion.setFromUnitVectors(FWD_Z, dir);
      const lipE = this._add(new THREE.Mesh(new THREE.TorusGeometry(E.R[0], E.LIP_TUBE, 6, 24), M.hot), eng);
      lipE.position.copy(base).addScaledVector(dir, E.LENGTH * E.LIP_AT);
      lipE.quaternion.setFromUnitVectors(FWD_Z, dir);
      this.exhausts.push({ pos: lipE.position.clone(), dir });
    }
    const O = EN.OIL_COOLER;
    this._add(new THREE.Mesh(new THREE.BoxGeometry(...O.SIZE), M.black), this.fuselage, 'oil_cooler').position.copy(V(O.X, O.Y));
  }

  // ---------------------------------------------------------------- main rotor head and blades

  _buildRotorHead() {
    const M = this.mats;
    const head = this._group('mr_head'); // fixed to the fuselage at the hub, on the mast axis
    head.position.y = A.HUB_Y;
    this.head = head;
    const mast = this._add(new THREE.Mesh(new THREE.CylinderGeometry(RH.MAST.R[0], RH.MAST.R[1], RH.MAST.LENGTH, 16), M.metal), head, 'mr_mast');
    mast.position.y = -RH.MAST.LENGTH / 2 + 0.02;
    const F = RH.MAST_FAIRING;
    this._add(new THREE.Mesh(new THREE.CylinderGeometry(F.R[0], F.R[1], F.H, 24), M.paint), head, 'mr_mast_fairing').position.y = F.Y - A.HUB_Y;

    // servo actuators: bodies fixed to the gearbox, piston rods (origin at the upper eye) slide up and down
    this.swY = RH.SWASH_Y - A.HUB_Y;
    const SB = RH.SERVO_BODY;
    const rodGeo = new THREE.CylinderGeometry(RH.SERVO_ROD_R, RH.SERVO_ROD_R, RH.SERVO_ROD_LENGTH, 10);
    rodGeo.translate(0, -RH.SERVO_ROD_LENGTH / 2, 0);
    // forward, left, right (model axes)
    this.servoDirs = [['fwd', new THREE.Vector3(0, 0, -1)], ['left', new THREE.Vector3(-1, 0, 0)], ['right', new THREE.Vector3(1, 0, 0)]];
    this.servos = this.servoDirs.map(([name, d]) => {
      const body = this._add(new THREE.Mesh(new THREE.CylinderGeometry(SB.R, SB.R, SB.LENGTH, 14), M.darkMetal), head, `mr_servo_${name}_body`);
      body.position.copy(d).multiplyScalar(RH.SERVO_RADIUS).setY(this.swY - SB.BELOW);
      const r = this._add(new THREE.Mesh(rodGeo, M.hydraulic), head, `mr_servo_${name}_rod`);
      r.position.copy(d).multiplyScalar(RH.SERVO_RADIUS).setY(this.swY);
      r.add(new THREE.Mesh(new THREE.SphereGeometry(RH.SERVO_ROD_R * 1.6, 10, 8), M.darkMetal));
      return { d, rod: r };
    });

    // stationary swashplate (rises and tilts) and rotating swashplate (turns on top of it)
    const swS = this._group('mr_swash_stationary', head);
    swS.position.y = this.swY;
    const ringS = new THREE.Mesh(new THREE.TorusGeometry(RH.PLATE_S.R, RH.PLATE_S.TUBE, 10, 40), M.darkMetal);
    ringS.rotation.x = Math.PI / 2;
    swS.add(ringS);
    for (const [, d] of this.servoDirs) {
      const lug = new THREE.Mesh(new THREE.BoxGeometry(...RH.LUG_S), M.darkMetal);
      lug.position.copy(d).multiplyScalar(RH.SERVO_RADIUS);
      swS.add(lug);
    }
    const swR = this._group('mr_swash_rotating', swS);
    swR.position.y = RH.PLATE_R.ABOVE;
    const ringR = new THREE.Mesh(new THREE.TorusGeometry(RH.PLATE_R.R, RH.PLATE_R.TUBE, 10, 40), M.metal);
    ringR.rotation.x = Math.PI / 2;
    swR.add(ringR);
    this.swS = swS;
    this.swR = swR;

    // rotating hub
    const hub = this._group('mr_hub', head);
    this.hub = hub;
    const H = RH.HUB;
    hub.add(new THREE.Mesh(new THREE.CylinderGeometry(H.R[0], H.R[1], H.H, 24), M.darkMetal));
    const cap = new THREE.Mesh(new THREE.SphereGeometry(H.CAP_R, 24, 12, 0, TAU, 0, Math.PI / 2), M.paint);
    cap.scale.set(1, H.CAP_FLAT, 1);
    cap.position.y = H.H / 2;
    hub.add(cap);

    const bladeGeo = bladeGeometry();
    const cuffGeo = cuffGeometry();
    const linkGeo = new THREE.CylinderGeometry(RH.LINK_R, RH.LINK_R, 1, 8);
    linkGeo.translate(0, 0.5, 0); // origin at the lower rod end
    const ballY = RH.LUG_R[1] / 2;
    // horn tip (pitch frame, zero angles): above its link's lower ball, placed so the link is
    // LINK_LENGTH long at mid servo stroke, which is mid collective, with hover coning (the link then
    // keeps nearly the same length over the collective range; flapping still changes it a little)
    const midPitch = (A.COLL_MAX_DEG / 2) * D2R;
    const tipY = this.swY + RH.PLATE_R.ABOVE + ballY + RH.LINK_LENGTH - RH.LINK_RADIUS * Math.sin(midPitch) +
      A.HINGE * Math.sin(RH.HORN_CONING_DEG * D2R);
    const tip = new THREE.Vector3(RH.LINK_RADIUS * Math.sin(RH.LINK_LEAD_RAD), tipY, RH.LINK_RADIUS * Math.cos(RH.LINK_LEAD_RAD) - A.HINGE);
    const hornRoot = new THREE.Vector3(RH.HORN_ROOT[0], RH.HORN_ROOT[1], RH.HORN_ROOT[2] - A.HINGE);
    this.bladeMats = [];
    this.blades = [];
    for (let i = 0; i < A.BLADES; i++) {
      const az0 = (i * TAU) / A.BLADES;
      const az = this._group(`mr_blade${i}_azimuth`, hub);
      az.rotation.y = az0;
      const flap = this._group(`mr_blade${i}_flap`, az);
      flap.position.z = A.HINGE;
      const lag = this._group(`mr_blade${i}_lag`, flap);
      const pitch = this._group(`mr_blade${i}_pitch`, lag);
      const bm = M.blade.clone();
      this.bladeMats.push(bm);
      const blade = this._add(new THREE.Mesh(bladeGeo, bm), pitch, `mr_blade${i}`);
      this._add(new THREE.Mesh(cuffGeo, M.darkMetal), pitch, `mr_blade${i}_cuff`);
      this._add(rod(hornRoot, tip, RH.HORN_ARM_R, M.darkMetal), pitch, `mr_blade${i}_horn`);
      const tipNode = this._group(`mr_blade${i}_horn_tip`, pitch);
      tipNode.position.copy(tip);
      tipNode.add(new THREE.Mesh(new THREE.SphereGeometry(RH.BALL_R, 8, 6), M.darkMetal));
      const beam = this._add(new THREE.Mesh(new THREE.BoxGeometry(RH.FLEXBEAM[0], RH.FLEXBEAM[1], A.HINGE), M.darkMetal), az, `mr_blade${i}_flexbeam`);
      beam.position.z = A.HINGE / 2;
      // pitch link: on the rotating swashplate, aimed at the horn tip
      const la = az0 + RH.LINK_LEAD_RAD;
      const lug = new THREE.Mesh(new THREE.BoxGeometry(...RH.LUG_R), M.metal);
      lug.position.set(Math.sin(la) * RH.LINK_RADIUS, 0, Math.cos(la) * RH.LINK_RADIUS);
      lug.rotation.y = la;
      swR.add(lug);
      const link = this._add(new THREE.Mesh(linkGeo, M.hydraulic), swR, `mr_pitchlink${i}`);
      link.position.set(Math.sin(la) * RH.LINK_RADIUS, ballY, Math.cos(la) * RH.LINK_RADIUS);
      link.scale.y = RH.LINK_LENGTH;
      link.add(new THREE.Mesh(new THREE.SphereGeometry(RH.BALL_R, 8, 6), M.darkMetal));
      this.blades.push({ az, flap, lag, pitch, blade, tipNode, link, beam });
    }

    // motion-blur disc in the tip-path plane; coning by scale.y (geometry is a unit-slope cone)
    const discGeo = new THREE.RingGeometry(BLUR.DISC_INNER_R, A.ROTOR_RADIUS, BLUR.DISC_SEGMENTS[0], BLUR.DISC_SEGMENTS[1]);
    discGeo.rotateX(-Math.PI / 2);
    const P = discGeo.attributes.position;
    for (let i = 0; i < P.count; i++) P.setY(i, Math.hypot(P.getX(i), P.getZ(i)));
    const N = discGeo.attributes.normal;
    for (let i = 0; i < N.count; i++) N.setXYZ(i, 0, 1, 0); // lit as a plane
    this.discUniforms = { uBlades: { value: new Float32Array(A.BLADES) }, uSweep: { value: 0.5 }, uFade: { value: 0 } };
    const discMat = new THREE.MeshStandardMaterial({
      color: MT.DISC, roughness: 0.6, metalness: 0.1, transparent: true, depthWrite: false, side: THREE.DoubleSide,
    });
    const U = this.discUniforms;
    const f = (x) => x.toFixed(4);
    discMat.onBeforeCompile = (sh) => {
      Object.assign(sh.uniforms, U);
      sh.vertexShader = sh.vertexShader
        .replace('#include <common>', '#include <common>\nvarying vec3 vDiscPos;')
        .replace('#include <begin_vertex>', '#include <begin_vertex>\nvDiscPos = position;');
      sh.fragmentShader = sh.fragmentShader
        .replace('#include <common>', `#include <common>
varying vec3 vDiscPos;
uniform float uBlades[${A.BLADES}];
uniform float uSweep;
uniform float uFade;
// fraction of the time a point of the disc is covered by a blade during the exposure
float bladeCov(float r, float phi) {
  float chord = r < ${f(BLUR.CUFF_END_R)} ? ${f(BLUR.CUFF_CHORD)}
    : (r < ${f(BL.ROOT_TAPER_R)} ? mix(${f(BLUR.CUFF_CHORD)}, ${f(A.CHORD)}, (r - ${f(BLUR.CUFF_END_R)}) / ${f(BL.ROOT_TAPER_R - BLUR.CUFF_END_R)}) : ${f(A.CHORD)});
  float s = clamp((r - ${f(BL.TIP_START_R)}) / ${f(A.ROTOR_RADIUS - BL.TIP_START_R)}, 0.0, 1.0);
  chord *= 1.0 - ${f(BL.TIP_CHORD_LOSS)} * s * s;
  float w = chord / r;
  float span = max(uSweep, w);
  float cov = 0.0;
  for (int i = 0; i < ${A.BLADES}; i++) {
    float d = mod(uBlades[i] - phi + 0.5 * w, 6.2831853);
    float e = 0.5 * w;
    cov += smoothstep(-e, e, d) * (1.0 - smoothstep(span - e, span + e, d)) * (w / span);
  }
  return clamp(cov, 0.0, 1.0);
}`)
        .replace('#include <alphatest_fragment>', `
{
  float r = length(vDiscPos.xz);
  float cov = bladeCov(r, atan(vDiscPos.x, vDiscPos.z));
  diffuseColor.a *= uFade * cov * (1.0 - smoothstep(${f(A.ROTOR_RADIUS - BLUR.TIP_FADE)}, ${f(A.ROTOR_RADIUS)}, r));
}
#include <alphatest_fragment>`);
    };
    const disc = new THREE.Mesh(discGeo, discMat);
    disc.name = 'mr_blur_disc';
    disc.userData.noShadow = true;
    disc.userData.exportSkip = true;
    disc.renderOrder = 2;
    const tpp = this._group('mr_tip_path_plane', head);
    tpp.add(disc);
    tpp.userData.exportSkip = true;
    this.tpp = tpp;
    this.disc = disc;
    this._aimLinks(); // rest pose
  }

  // ---------------------------------------------------------------- fenestron fan

  _buildFenestron() {
    const M = this.mats;
    const fan = this._group('tr_fan'); // fixed, at the fan centre; the fan axis is model x
    fan.position.copy(V(A.TR_X, A.TR_Y, FE.LATERAL));
    const hubS = new THREE.Mesh(new THREE.CylinderGeometry(FE.HUB.R[0], FE.HUB.R[1], FE.HUB.LENGTH, 24), M.darkMetal);
    hubS.rotation.z = Math.PI / 2;
    this._add(hubS, fan, 'tr_gearbox');
    const spinner = new THREE.Mesh(new THREE.SphereGeometry(FE.HUB.SPINNER_R, 16, 8, 0, TAU, 0, Math.PI / 2), M.darkMetal);
    spinner.rotation.z = -Math.PI / 2;
    spinner.position.x = FE.HUB.LENGTH / 2;
    fan.add(spinner);
    const ST = FE.STATOR;
    for (let k = 0; k < FE.STATORS; k++) {
      const a = (k / FE.STATORS) * TAU + ST.PHASE_RAD;
      const vane = new THREE.Mesh(new THREE.BoxGeometry(...ST.SIZE), M.fan);
      vane.position.set(ST.X, Math.cos(a) * ST.R, Math.sin(a) * ST.R);
      vane.rotation.x = -a;
      vane.rotateY(ST.LEAN_RAD);
      fan.add(vane);
    }
    // pitch-change servo on the fan axis (left of the fan): its rod (origin at the rod end) slides along x
    const SV = FE.SERVO;
    const body = this._add(new THREE.Mesh(new THREE.CylinderGeometry(SV.BODY_R, SV.BODY_R, SV.BODY_LENGTH, 14), M.darkMetal), fan, 'tr_servo_body');
    body.rotation.z = Math.PI / 2;
    body.position.x = -SV.OFFSET;
    const rodGeo = new THREE.CylinderGeometry(SV.ROD_R, SV.ROD_R, SV.ROD_LENGTH, 10);
    rodGeo.rotateZ(Math.PI / 2);
    rodGeo.translate(-SV.ROD_LENGTH / 2, 0, 0);
    this.trRodX = -SV.OFFSET + SV.BODY_LENGTH / 2 + SV.ROD_LENGTH / 2;
    this.trRod = this._add(new THREE.Mesh(rodGeo, M.hydraulic), fan, 'tr_servo_rod');
    this.trRod.position.x = this.trRodX;

    const spin = this._group('tr_hub', fan); // turns about x
    this.fanSpin = spin;
    this.fanBlades = [];
    const B = FE.BLADE;
    const bg = new THREE.BoxGeometry(B.THICK, B.LENGTH, B.CHORD);
    bg.translate(0, B.R0 + B.LENGTH / 2, 0);
    for (let k = 0; k < A.TR_BLADES; k++) {
      const g = this._group(`tr_blade${k}_azimuth`, spin);
      g.rotation.x = (k / A.TR_BLADES) * TAU + FE.SPACING_MOD[k % FE.SPACING_MOD.length] * FE.SPACING_GAIN;
      this.fanBlades.push(this._add(new THREE.Mesh(bg, M.fan), g, `tr_blade${k}`));
    }
    this.fanDiscMat = new THREE.MeshStandardMaterial({ color: MT.DISC, roughness: 0.6, transparent: true, opacity: 0, depthWrite: false, side: THREE.DoubleSide });
    const disc = this._add(new THREE.Mesh(new THREE.RingGeometry(FE.DISC_INNER_R, A.TR_RADIUS - 0.01, 40), this.fanDiscMat), fan, 'tr_blur_disc');
    disc.rotation.y = Math.PI / 2;
    disc.userData.noShadow = true;
    disc.userData.exportSkip = true;
    this.fanDisc = disc;
  }

  // ---------------------------------------------------------------- lights

  _buildLights() {
    const tex = glowTexture();
    this.textures.push(tex);
    this.lights = LT.LIST.map(([p, color, size, kind, name]) => {
      const node = this._group(name);
      node.position.copy(Va(p));
      const bulb = this._add(new THREE.Mesh(new THREE.SphereGeometry(LT.BULB_R, 8, 6), new THREE.MeshBasicMaterial({ color })), node, `${name}_bulb`);
      bulb.userData.noShadow = true;
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({
        map: tex, color, blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, toneMapped: false,
      }));
      sp.renderOrder = 5;
      sp.userData.exportSkip = true;
      node.add(sp);
      return { node, bulb, sp, base: size, kind, color: new THREE.Color(color) };
    });
    const L = LT.LANDING;
    const node = this._group('light_landing');
    node.position.copy(Va(L.POS));
    node.lookAt(Va(L.TARGET)); // root is at the origin while building: local = world
    const lens = this._add(new THREE.Mesh(new THREE.CircleGeometry(L.LENS_R, 16), new THREE.MeshBasicMaterial({ color: 0xffffff })), node, 'light_landing_lens');
    lens.userData.noShadow = true;
    this.lens = lens;
    const B = LT.BEACON_LIGHT;
    this.beaconLight = new THREE.PointLight(LT.LIST[3][1], 0, B.RANGE, 2);
    this.beaconLight.position.copy(Va(B.POS));
    this.beaconLight.userData.exportSkip = true;
    this.root.add(this.beaconLight);
  }

  // ---------------------------------------------------------------- seats, pilot, rear cabin

  _buildCabinFurniture() {
    const M = this.mats;
    const cabin = this._group('cabin_interior');
    const F = CB.FLOOR;
    const floor = this._add(new THREE.Mesh(new THREE.BoxGeometry(...F.SIZE), M.interior), cabin, 'cabin_floor');
    floor.position.copy(V(F.X, F.Y));
    floor.userData.noShadow = true;
    const B = CB.BENCH;
    CB.BENCHES_X.forEach((X, k) => {
      this._add(new THREE.Mesh(new THREE.BoxGeometry(...B.SIZE), M.seat), cabin, `cabin_bench${k}`).position.copy(V(X, B.Y));
      const bk = this._add(new THREE.Mesh(new THREE.BoxGeometry(...B.BACK), M.seat), cabin, `cabin_bench${k}_back`);
      bk.position.copy(V(X + B.BACK_DX, B.BACK_Y));
      bk.rotation.x = -B.RAKE_RAD;
    });
    // pilot in the right seat (hidden in the cockpit view)
    const pilot = this._group('pilot');
    const suit = new THREE.MeshStandardMaterial({ color: CB.PILOT_SUIT, roughness: 0.9 });
    const helmet = new THREE.MeshStandardMaterial({ color: CB.PILOT_HELMET, roughness: 0.35 });
    const visor = new THREE.MeshStandardMaterial({ color: CB.PILOT_VISOR, roughness: 0.1, metalness: 0.6 });
    const part = (geo, mat, pos, rx = 0) => {
      const m = new THREE.Mesh(geo, mat);
      m.position.set(...pos);
      m.rotation.x = rx;
      pilot.add(m);
      return m;
    };
    // parts: [radius, length, position (model axes, m), pitch rad]; limbs mirrored either side
    const P = CB.PILOT;
    const capsule = ([r, len, pos, rx], mirror = 1) =>
      part(new THREE.CapsuleGeometry(r, len, 4, 8), suit, [pos[0] * mirror, pos[1], pos[2]], rx);
    capsule(P.TORSO);
    part(new THREE.SphereGeometry(P.HEAD_R, 16, 12), helmet, P.HEAD_POS);
    part(new THREE.SphereGeometry(P.HEAD_R * 1.015, 16, 8, -0.9, 1.8, 1.2, 0.7), visor, P.HEAD_POS).rotation.y = -Math.PI / 2;
    for (const [, s] of SIDES) for (const limb of P.LIMBS) capsule(limb, s);
    pilot.position.copy(V(A.EYE[0] - P.EYE_BACK, A.EYE[1], A.EYE[2]));
    this.pilot = pilot;
  }

  // ---------------------------------------------------------------- per frame

  /** The pilot figure is hidden while the camera is in his seat. */
  setInside(inside) {
    this.pilot.visible = !inside;
  }

  /**
   * Animate from simulator truth.
   * s: { nr %, coll, lon, lat, tr (blade pitch deg), act[4] (-1..1), flapF, flapR, coning (deg),
   *      exposure (s), groundAt(x, z) -> world ground height, night 0..1, lightsOn, landingLight, camDist (m) }
   */
  update(dt, s) {
    this.t += dt;
    const num = (v, d = 0) => (isNum(v) ? v : d);
    const nr = clamp(num(s.nr), 0, 130) / 100;
    const omega = nr * A.OMEGA0;
    this.rotorAz = (this.rotorAz + omega * dt) % TAU;
    this.fanAz = (this.fanAz + omega * A.TR_RATIO * dt) % TAU;
    const coll = num(s.coll);
    const lon = num(s.lon);
    const lat = num(s.lat);
    const flapF = num(s.flapF) * D2R;
    const flapR = num(s.flapR) * D2R;
    const cone = (num(s.coning) + RH.DROOP_DEG * clamp(1 - nr / RH.DROOP_NR, 0, 1)) * D2R;
    const act = s.act || [];

    // --- servos and swashplate: the plate is the plane through the three rod ends
    const ys = [0, 1, 2].map((i) => this.swY + RH.SERVO_STROKE * clamp(num(act[i]), -1, 1));
    const [yF, yL, yR] = ys;
    const yc = 0.5 * (yL + yR);
    const sF = (yF - yc) / RH.SERVO_RADIUS; // rise per metre forward (-z)
    const sR = (yR - yL) / (2 * RH.SERVO_RADIUS); // rise per metre right (+x)
    this.servos.forEach((sv, i) => {
      sv.rod.position.y = ys[i];
    });
    this.swS.position.y = yc;
    this.swS.quaternion.setFromUnitVectors(UP, this._v.set(-sR, 1, sF).normalize());
    this.swR.rotation.y = this.rotorAz;

    // --- hub and blades: flapping and feathering (lead-lag stays at zero: no signal)
    this.hub.rotation.y = this.rotorAz;
    this.bladeState = [];
    for (let i = 0; i < A.BLADES; i++) {
      const b = this.blades[i];
      const psi = this.rotorAz + (i * TAU) / A.BLADES;
      const beta = cone + flapF * Math.cos(psi) - flapR * Math.sin(psi);
      const theta = (coll - lat * Math.cos(psi) - lon * Math.sin(psi)) * D2R;
      b.flap.rotation.x = -beta;
      b.pitch.rotation.z = theta;
      b.beam.rotation.x = -beta / 2;
      this.bladeState.push({ psi, beta, theta });
    }
    this._aimLinks();

    // --- blur: the blades fade into the swept disc as the rotor speeds up
    const exposure = clamp(num(s.exposure, 1 / 60), BLUR.EXPOSURE_MIN_S, BLUR.EXPOSURE_MAX_S);
    const sweep = omega * exposure;
    const blur = clamp((sweep - BLUR.SWEEP_START_RAD) / BLUR.SWEEP_RANGE_RAD, 0, 1);
    this.blur = blur;
    for (const m of this.bladeMats) {
      const tr = blur > 0.001;
      if (m.transparent !== tr) {
        m.transparent = tr;
        m.needsUpdate = true;
      }
      m.opacity = 1 - blur; // fully transparent blades still cast their (strobing) shadow
      m.depthWrite = blur < 0.5;
    }
    const U = this.discUniforms;
    for (let i = 0; i < A.BLADES; i++) U.uBlades.value[i] = this.bladeState[i].psi;
    U.uSweep.value = Math.max(sweep, 1e-3);
    U.uFade.value = blur;
    this.disc.visible = blur > 0.001;
    this.tpp.rotation.set(-flapF, 0, -flapR);
    const tc = Math.tan(cone);
    this.disc.scale.y = Math.abs(tc) < 1e-4 ? 1e-4 : tc;

    // --- fenestron: blade pitch from sim.tr_deg, servo rod from the tail actuator; blurred when fast
    const tr = num(s.tr, A.TR_PITCH0_DEG) * D2R;
    this.fanSpin.rotation.x = -this.fanAz;
    for (const fb of this.fanBlades) fb.rotation.y = tr;
    this.trRod.position.x = this.trRodX + FE.SERVO.STROKE * clamp(num(act[3]), -1, 1);
    const fblur = clamp((omega * A.TR_RATIO * exposure - BLUR.FAN_SWEEP_START_RAD) / BLUR.FAN_SWEEP_RANGE_RAD, 0, 1);
    for (const fb of this.fanBlades) fb.visible = fblur < 0.97;
    this.fanDiscMat.opacity = BLUR.FAN_DISC_OPACITY * fblur;
    this.fanDisc.visible = fblur > 0.01;

    // --- skids: compress where the contact points are below the ground
    if (s.groundAt) this._skids(dt, s.groundAt);

    // --- lights: nav steady, beacons rotating pulse, strobes double flash
    const night = clamp(num(s.night), 0, 1);
    const on = s.lightsOn !== false;
    const camD = num(s.camDist, LT.GLOW_REF_DIST);
    for (const L of this.lights) {
      let k = on ? 1 : 0;
      if (L.kind === 'beacon' || L.kind === 'beacon2') {
        const ph = (this.t * LT.BEACON_HZ + (L.kind === 'beacon2' ? 0.5 : 0)) % 1;
        k *= Math.pow(Math.max(0, Math.cos(ph * TAU)), LT.BEACON_SHARPNESS);
      } else if (L.kind === 'strobe') {
        const ph = this.t % LT.STROBE_PERIOD_S;
        k *= LT.STROBE_FLASHES.some(([a, b]) => ph >= a && ph < b) ? 1 : 0;
      }
      const size = L.base * (LT.GLOW_DAY + (1 - LT.GLOW_DAY) * night) * clamp(camD / LT.GLOW_REF_DIST, ...LT.GLOW_SCALE_RANGE);
      L.sp.visible = k > 0.01;
      L.sp.scale.setScalar(size * (0.5 + 0.5 * k));
      L.sp.material.opacity = k * (LT.GLOW_OPACITY_DAY + (1 - LT.GLOW_OPACITY_DAY) * night);
      L.bulb.material.color.copy(L.color).multiplyScalar(0.25 + 0.75 * k);
    }
    const bk = this.lights[3];
    this.beaconLight.intensity = on && bk.sp.visible ? LT.BEACON_LIGHT.INTENSITY * bk.sp.material.opacity * night : 0;
    this.lens.material.color.setScalar(s.landingLight ? 1 : LT.LENS_OFF);
  }

  /** Pitch links: from their lower ball on the rotating plate to the horn tips (length = scale.y). */
  _aimLinks() {
    this.head.updateMatrixWorld(true);
    const tip = this._v2;
    for (const b of this.blades) {
      b.tipNode.getWorldPosition(tip);
      this.swR.worldToLocal(tip);
      const d = tip.sub(b.link.position);
      const len = d.length();
      b.link.quaternion.setFromUnitVectors(UP, d.multiplyScalar(1 / Math.max(len, 1e-6)));
      b.link.scale.y = len;
    }
  }

  _skids(dt, groundAt) {
    this.root.updateMatrixWorld(true);
    const X0 = A.SKID_FRONT_X;
    const X1 = A.SKID_REAR_X;
    const ctL = SK.CROSS_ATTACH[0] - (A.SKID_Y + SK.TUBE_R); // vertical extent of a cross-tube half
    for (const sk of this.skids) {
      [X0, X1].forEach((X, k) => {
        const p = this.root.localToWorld(V(X, A.SKID_Y, sk.side * A.SKID_HALF_TRACK)); // uncompressed contact
        const want = clamp(groundAt(p.x, p.z) - p.y, 0, SK.MAX_COMPRESSION);
        sk.comp[k] += (want - sk.comp[k]) * Math.min(1, dt * SK.COMPRESSION_RATE);
      });
      const [cf, cr] = sk.comp;
      const cAt = (X) => cr + ((cf - cr) * (X - X1)) / (X0 - X1);
      sk.grp.position.y = cAt(0);
      sk.grp.rotation.x = Math.atan2(cf - cr, X0 - X1);
      sk.halves.forEach((h, k) => {
        h.scale.y = 1 - cAt(SK.CROSS_X[k]) / ctL;
      });
    }
  }

  /**
   * Prepare for a glTF export: hide what only makes sense in this renderer (blur discs, light
   * glows, the dynamic beacon light). Returns a function that restores the previous state.
   */
  hideForExport() {
    const hidden = [];
    this.root.traverse((o) => {
      if (o.userData.exportSkip && o.visible) {
        o.visible = false;
        hidden.push(o);
      }
    });
    return () => hidden.forEach((o) => {
      o.visible = true;
    });
  }

  /** World position of a body point (X, Y, Z). */
  bodyToWorld(X, Y, Z, out = new THREE.Vector3()) {
    out.copy(V(X, Y, Z));
    return this.root.localToWorld(out);
  }

  dispose() {
    this.root.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
    });
    for (const t of this.textures) t.dispose();
  }
}

export { V as bodyV, seeded, cabinInnerHalfWidth, cabinInnerTop };
