// Rotor downwash particles: dust (or spray over water and wet ground) blown outward along the
// ground from under the rotor when the hub is within a few rotor radii of the ground. The
// strength follows rotor thrust and induced velocity (sim.thrust_kn, sim.inflow); the cloud drifts
// with the wind. Soft round sprites, faded in and out over their life, fogged like the scene.
// Constants: visual_config.js (DOWNWASH).

import * as THREE from '../vendor/three.module.min.js';
import { clamp } from './util.js';
import { DOWNWASH as DW, AIRCRAFT } from './visual_config.js';

const VERTEX = /* glsl */ `
#include <common>
#include <fog_pars_vertex>
#include <logdepthbuf_pars_vertex>
attribute float aAlpha;
attribute float aSize;
uniform float uScale;
varying float vAlpha;
void main() {
  vAlpha = aAlpha;
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPosition;
  gl_PointSize = aSize * uScale / max(0.1, -mvPosition.z);
  #include <logdepthbuf_vertex>
  #include <fog_vertex>
}`;

const FRAGMENT = /* glsl */ `
#include <common>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
uniform vec3 uColor;
uniform float uOpacity;
uniform sampler2D uMap;
varying float vAlpha;
void main() {
  #include <logdepthbuf_fragment>
  float a = texture2D(uMap, gl_PointCoord).r * vAlpha * uOpacity;
  if (a < 0.004) discard;
  gl_FragColor = vec4(uColor, a);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <fog_fragment>
}`;

function puffTexture() {
  const N = DW.TEX_PX;
  const c = document.createElement('canvas');
  c.width = c.height = N;
  const g = c.getContext('2d');
  const grd = g.createRadialGradient(N / 2, N / 2, 0, N / 2, N / 2, N / 2);
  grd.addColorStop(0, 'rgba(255,255,255,1)');
  grd.addColorStop(0.45, 'rgba(255,255,255,0.55)');
  grd.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grd;
  g.fillRect(0, 0, N, N);
  for (let i = 0; i < 60; i++) { // a little texture inside the puff
    g.fillStyle = `rgba(0,0,0,${0.05 + Math.random() * 0.08})`;
    const r = N * (0.03 + Math.random() * 0.08);
    const a = Math.random() * Math.PI * 2;
    const d = Math.random() * N * 0.3;
    g.beginPath();
    g.arc(N / 2 + Math.cos(a) * d, N / 2 + Math.sin(a) * d, r, 0, Math.PI * 2);
    g.fill();
  }
  return new THREE.CanvasTexture(c);
}

export class Downwash {
  constructor(scene, max) {
    this.scene = scene;
    this.max = 0;
    this.carry = 0;
    this.next = 0;
    this.tex = puffTexture();
    this.mat = new THREE.ShaderMaterial({
      uniforms: THREE.UniformsUtils.merge([THREE.UniformsLib.fog, {
        uColor: { value: new THREE.Color(DW.DUST.color) }, uOpacity: { value: DW.DUST.opacity },
        uScale: { value: 500 }, uMap: { value: null },
      }]),
      vertexShader: VERTEX, fragmentShader: FRAGMENT,
      transparent: true, depthWrite: false, fog: true,
    });
    this.mat.uniforms.uMap.value = this.tex;
    this.setMax(max);
  }

  setMax(n) {
    if (n === this.max) return;
    if (this.points) {
      this.points.removeFromParent();
      this.points.geometry.dispose();
    }
    this.max = n;
    this.pos = new Float32Array(n * 3);
    this.vel = new Float32Array(n * 3);
    this.age = new Float32Array(n).fill(1e9);
    this.life = new Float32Array(n).fill(1);
    this.str = new Float32Array(n);
    this.alpha = new Float32Array(n);
    this.size = new Float32Array(n);
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(this.pos, 3).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('aAlpha', new THREE.BufferAttribute(this.alpha, 1).setUsage(THREE.DynamicDrawUsage));
    g.setAttribute('aSize', new THREE.BufferAttribute(this.size, 1).setUsage(THREE.DynamicDrawUsage));
    this.points = new THREE.Points(g, this.mat);
    this.points.frustumCulled = false;
    this.points.renderOrder = 4;
    this.scene.add(this.points);
    this.next = 0;
    this.live = 0;
  }

  /**
   * s: { hub: Vector3 (world), groundY (m), thrustKn, inflow (m/s), nr (%), kind: 'DUST'|'GRASS'|'SPRAY',
   *      wind: {x, z} m/s }; viewHeightPx: drawing buffer height; fov in deg.
   */
  update(dt, s, viewHeightPx, fov) {
    if (!this.max) return;
    const R = AIRCRAFT.ROTOR_RADIUS;
    const hAgl = s.hub.y - s.groundY;
    const thrust = clamp((s.thrustKn - DW.MIN_THRUST_KN) / (DW.REF_THRUST_KN - DW.MIN_THRUST_KN), 0, 1.3);
    const near = clamp(1 - hAgl / (DW.MAX_HEIGHT_R * R), 0, 1);
    const flow = clamp(s.inflow / DW.REF_INFLOW, 0.3, 1.5);
    const effect = thrust * near * near * clamp(s.nr / 100, 0, 1);
    const look = DW[s.kind] || DW.DUST;
    this.mat.uniforms.uColor.value.set(look.color);
    this.mat.uniforms.uOpacity.value = look.opacity;
    this.mat.uniforms.uScale.value = viewHeightPx / (2 * Math.tan((fov * Math.PI) / 360));

    // spawn
    this.carry += DW.RATE * effect * dt * (this.max / DW.REF_PARTICLES);
    let k = Math.floor(this.carry);
    this.carry -= k;
    k = Math.min(k, this.max);
    while (k-- > 0) {
      const i = this.next;
      this.next = (this.next + 1) % this.max;
      const a = Math.random() * Math.PI * 2;
      const r = R * (DW.RING[0] + Math.random() * (DW.RING[1] - DW.RING[0]));
      const ca = Math.cos(a);
      const sa = Math.sin(a);
      this.pos[i * 3] = s.hub.x + ca * r;
      this.pos[i * 3 + 1] = s.groundY + Math.random() * DW.SPAWN_H;
      this.pos[i * 3 + 2] = s.hub.z + sa * r;
      const sp = (DW.SPEED[0] + Math.random() * (DW.SPEED[1] - DW.SPEED[0])) * flow * (0.5 + 0.5 * near);
      this.vel[i * 3] = ca * sp + s.wind.x;
      this.vel[i * 3 + 1] = DW.RISE[0] + Math.random() * (DW.RISE[1] - DW.RISE[0]);
      this.vel[i * 3 + 2] = sa * sp + s.wind.z;
      this.age[i] = 0;
      this.life[i] = DW.LIFE[0] + Math.random() * (DW.LIFE[1] - DW.LIFE[0]);
      this.str[i] = clamp(effect, 0.15, 1);
    }

    // move and fade
    const drag = Math.exp(-DW.DRAG * dt);
    let live = 0;
    for (let i = 0; i < this.max; i++) {
      const t = (this.age[i] += dt) / this.life[i];
      if (t >= 1) {
        this.alpha[i] = 0;
        this.size[i] = 0;
        continue;
      }
      live++;
      const j = i * 3;
      this.vel[j] = s.wind.x + (this.vel[j] - s.wind.x) * drag;
      this.vel[j + 1] *= drag;
      this.vel[j + 2] = s.wind.z + (this.vel[j + 2] - s.wind.z) * drag;
      this.pos[j] += this.vel[j] * dt;
      this.pos[j + 1] = Math.max(s.groundY, this.pos[j + 1] + this.vel[j + 1] * dt);
      this.pos[j + 2] += this.vel[j + 2] * dt;
      this.alpha[i] = this.str[i] * Math.min(1, t * DW.FADE_IN) * (1 - t) * (1 - t);
      this.size[i] = DW.SIZE[0] + (DW.SIZE[1] - DW.SIZE[0]) * Math.sqrt(t);
    }
    this.live = live;
    this.points.visible = live > 0;
    const g = this.points.geometry;
    g.attributes.position.needsUpdate = true;
    g.attributes.aAlpha.needsUpdate = true;
    g.attributes.aSize.needsUpdate = true;
  }

  dispose() {
    this.points.removeFromParent();
    this.points.geometry.dispose();
    this.mat.dispose();
    this.tex.dispose();
  }
}
