// Procedural scenery: fields, roads, the helipad at the origin, buildings, trees and hills on a
// flat ground at height 0. A world module builds the ground and everything fixed to it; the sky,
// lights, weather and the aircraft belong to the scene (scene3d.js).
//
// World module interface (also implemented by the real-imagery world):
//   constructor({ scene, renderer, camera, store })
//   heightAt(north_m, east_m) -> ground height above the origin, m (camera and shadows)
//   update(camera, dt)        -> called every rendered frame (streaming worlds load tiles here)
//   dispose()                 -> remove everything it added to the scene
//
// Axes as in scene3d.js: three.x = east, three.y = up, three.z = -north.

import * as THREE from '../../vendor/three.module.min.js';
import { D2R } from '../util.js';

const WORLD = 7000; // ground size, m

export function rng(seed) {
  let s = seed >>> 0 || 1;
  return () => (s = (Math.imul(s, 1664525) + 1013904223) >>> 0) / 4294967296;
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

export class ProceduralWorld {
  constructor({ scene, renderer }) {
    this.group = new THREE.Group();
    this.group.name = 'procedural-world';
    scene.add(this.group);
    this._build(this.group, renderer);
  }

  heightAt() {
    return 0;
  }

  update() {}

  dispose() {
    this.group.removeFromParent();
    this.group.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
    });
  }

  _build(scene, renderer) {
    const tex = new THREE.CanvasTexture(groundCanvas());
    tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
    tex.repeat.set(WORLD / 50, WORLD / 50);
    tex.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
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
}
