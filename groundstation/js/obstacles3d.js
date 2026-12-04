// Obstacles in the 3D view: the blocks, cylinders, walls and channels of the simulated world
// (status.obstacles, docs/icd/ground-station-protocol.md) drawn as solid concrete with dark edges
// and a label with their height above the ground, in every camera, the cockpit included. The
// planner's danger margin can be shown round them as a translucent shell (MISSION tab). The
// obstacle the planner says the aircraft is too close to (status.mission.fms.prox) glows red.
//
// Frame: three.js x = east, y = up, z = -north, like the aircraft (scene3d.js); heights are above
// the simulator origin's elevation, so the group is lowered by the same ground fit (groundRef) as
// the aircraft.

import * as THREE from '../vendor/three.module.min.js';
import { D2R, isNum, storageGet, storageSet } from './util.js';

// ---- 3D obstacle constants (one block) --------------------------------------------------------------
export const OBS3D = Object.freeze({
  COLOR: 0xb9b5ad, // concrete, light grey
  ROOF_COLOR: 0xa39f97,
  ROUGHNESS: 0.92,
  TEX_PX: 128, // concrete texture size, px
  TEX_M: 8, // the texture repeats every TEX_M metres
  TEX_GRAIN: 46, // brightness spread of the grain
  TEX_SPOTS: 220, // darker stains
  EDGE_COLOR: 0x1b1d20,
  EDGE_DEG: 20, // edges between faces more than this apart are drawn
  CYL_SIDES: 40,
  LABEL_PX: [256, 64], // label canvas
  LABEL_FONT: '700 34px Consolas, "Cascadia Mono", monospace',
  LABEL_SCALE: [0.11, 0.0275], // on the screen (no size attenuation): readable at any distance
  LABEL_LIFT_M: 2, // above the top
  MARGIN_COLOR: 0xff4a3a,
  MARGIN_OPACITY: 0.13,
  MARGIN_M: 25, // when neither the planner nor the simulator reports one
  PROX_EMISSIVE: 0x8a1208, // glow of the obstacle the aircraft is too close to
  STORE_KEY: 'azos.gs.obstacles3d',
});

let marginOn = !!(storageGet(OBS3D.STORE_KEY, {}) || {}).margin;
const listeners = new Set();

/** Danger margin shown round the obstacles (MISSION tab switch). */
export function marginShown() {
  return marginOn;
}

export function showMargin(on) {
  marginOn = !!on;
  storageSet(OBS3D.STORE_KEY, { margin: marginOn });
  for (const f of listeners) f(marginOn);
}

/** A grainy concrete texture drawn once. */
function concreteTexture() {
  const n = OBS3D.TEX_PX;
  const c = document.createElement('canvas');
  c.width = c.height = n;
  const g = c.getContext('2d');
  const img = g.createImageData(n, n);
  let seed = 12345;
  const rnd = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < n * n; i++) {
    const v = 200 + (rnd() - 0.5) * OBS3D.TEX_GRAIN;
    img.data[i * 4] = v;
    img.data[i * 4 + 1] = v;
    img.data[i * 4 + 2] = v - 4;
    img.data[i * 4 + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  for (let i = 0; i < OBS3D.TEX_SPOTS; i++) {
    g.fillStyle = `rgba(60, 58, 54, ${0.04 + rnd() * 0.08})`;
    g.beginPath();
    g.arc(rnd() * n, rnd() * n, 1 + rnd() * 6, 0, 2 * Math.PI);
    g.fill();
  }
  // formwork joints
  g.strokeStyle = 'rgba(40, 40, 40, 0.35)';
  g.lineWidth = 2;
  g.strokeRect(1, 1, n - 2, n - 2);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 4;
  return t;
}

function labelSprite(text) {
  const [w, hh] = OBS3D.LABEL_PX;
  const c = document.createElement('canvas');
  c.width = w;
  c.height = hh;
  const g = c.getContext('2d');
  g.fillStyle = 'rgba(8, 12, 16, 0.78)';
  g.fillRect(0, 0, w, hh);
  g.strokeStyle = 'rgba(255, 181, 38, 0.9)';
  g.lineWidth = 3;
  g.strokeRect(1.5, 1.5, w - 3, hh - 3);
  g.font = OBS3D.LABEL_FONT;
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillStyle = '#ffd27a';
  g.fillText(text, w / 2, hh / 2 + 1);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  const m = new THREE.SpriteMaterial({ map: t, depthTest: false, depthWrite: false, sizeAttenuation: false, transparent: true });
  const s = new THREE.Sprite(m);
  s.scale.set(OBS3D.LABEL_SCALE[0], OBS3D.LABEL_SCALE[1], 1);
  s.center.set(0.5, 0);
  s.renderOrder = 10;
  return s;
}

/** Height text of an obstacle: its top above the ground under it. */
function heightText(o) {
  const hAgl = o.top - (isNum(o.gnd) ? o.gnd : 0);
  const base = o.bot - (isNum(o.gnd) ? o.gnd : 0);
  return base > 0.5 ? `${Math.round(base)}–${Math.round(hAgl)} m` : `${Math.round(hAgl)} m`;
}

export class Obstacles3D {
  constructor(scene, store) {
    this.group = new THREE.Group();
    this.group.name = 'obstacles';
    scene.add(this.group);
    this.tex = concreteTexture();
    this.edgeMat = new THREE.LineBasicMaterial({ color: OBS3D.EDGE_COLOR });
    this.marginMat = new THREE.MeshBasicMaterial({
      color: OBS3D.MARGIN_COLOR, transparent: true, opacity: OBS3D.MARGIN_OPACITY, depthWrite: false, side: THREE.DoubleSide,
    });
    this.key = '';
    this.margin = OBS3D.MARGIN_M;
    this.meshes = new Map(); // obstacle number -> its solid
    this.prox = 0;
    this.store = store;
    store.on('status', (s) => this.set(s));
    listeners.add(() => {
      this.key = '';
      this.set(this.store.status);
    });
  }

  /** Rebuild when the set, the margin or its switch changed. */
  set(s) {
    const ob = s && s.obstacles;
    const list = ob && Array.isArray(ob.list) ? ob.list : [];
    const mf = s && s.mission && s.mission.fms;
    const cfg = (mf && mf.plan_cfg) || null;
    const ids = ob && Array.isArray(ob.up_ids) ? ob.up_ids : [];
    const prox = mf && mf.prox > 0 && mf.prox <= ids.length ? ids[mf.prox - 1] : 0;
    const margin = cfg && isNum(cfg.margin_m) ? cfg.margin_m : ob && isNum(ob.margin) ? ob.margin : OBS3D.MARGIN_M;
    const vclear = cfg && isNum(cfg.vclear_m) ? cfg.vclear_m : margin;
    const key = JSON.stringify([list, margin, vclear, marginOn]);
    if (key !== this.key) {
      this.key = key;
      this.margin = margin;
      this._clear();
      for (const o of list) this._add(o, margin, vclear);
      this.prox = -1;
    }
    if (prox !== this.prox) {
      this.prox = prox;
      for (const [id, m] of this.meshes) m.material.emissive.setHex(id === prox ? OBS3D.PROX_EMISSIVE : 0x000000);
    }
  }

  _clear() {
    this.meshes.clear();
    for (const c of [...this.group.children]) {
      this.group.remove(c);
      c.traverse((x) => {
        if (x.geometry) x.geometry.dispose();
        if (x.material && x.material !== this.edgeMat && x.material !== this.marginMat) {
          if (x.material.map && x.material.map !== this.tex) x.material.map.dispose();
          x.material.dispose();
        }
      });
    }
  }

  _add(o, margin, vclear) {
    const hgt = o.top - o.bot;
    if (!(hgt > 0)) return;
    const cyl = o.shape === 'cyl';
    const geom = cyl
      ? new THREE.CylinderGeometry(o.hl, o.hl, hgt, OBS3D.CYL_SIDES)
      : new THREE.BoxGeometry(2 * o.hw, hgt, 2 * o.hl);
    const t = this.tex.clone();
    t.needsUpdate = true;
    t.repeat.set(Math.max(1, (cyl ? 2 * Math.PI * o.hl : 2 * o.hl) / OBS3D.TEX_M), Math.max(1, hgt / OBS3D.TEX_M));
    const mat = new THREE.MeshStandardMaterial({
      map: t, color: o.shape === 'roof' ? OBS3D.ROOF_COLOR : OBS3D.COLOR, roughness: OBS3D.ROUGHNESS, metalness: 0,
    });
    const mesh = new THREE.Mesh(geom, mat);
    mesh.receiveShadow = true;
    this.meshes.set(o.id, mesh);
    const node = new THREE.Group();
    node.position.set(o.e, (o.bot + o.top) / 2, -o.n);
    node.rotation.y = -(o.hdg || 0) * D2R;
    node.add(mesh);
    node.add(new THREE.LineSegments(new THREE.EdgesGeometry(geom, OBS3D.EDGE_DEG), this.edgeMat));
    if (marginOn && margin > 0) {
      const mg = cyl
        ? new THREE.CylinderGeometry(o.hl + margin, o.hl + margin, hgt + vclear, OBS3D.CYL_SIDES, 1, true)
        : new THREE.BoxGeometry(2 * (o.hw + margin), hgt + vclear, 2 * (o.hl + margin));
      const shell = new THREE.Mesh(mg, this.marginMat);
      shell.position.y = vclear / 2;
      shell.renderOrder = 2;
      node.add(shell);
    }
    if (o.shape !== 'roof') {
      const lab = labelSprite(`#${o.id}  ${heightText(o)}`);
      lab.position.set(0, hgt / 2 + OBS3D.LABEL_LIFT_M, 0);
      node.add(lab);
    }
    this.group.add(node);
  }

  /** Lower the obstacles with the aircraft's ground fit (scene3d.js groundRef). */
  update(groundRef) {
    this.group.position.y = -groundRef;
  }
}
