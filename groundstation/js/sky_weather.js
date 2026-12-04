// Sky, sun and moon, image-based light, fog, cloud layer, rain and the microburst rain shaft of
// the 3D view, driven by the simulator's weather (status.env: hour, cloud_cover, cloud_base, vis,
// rain, microburst). Constants: visual_config.js (SKY, LIGHT, WEATHER, SHADOW).
//
//   * physically based clear sky: the Preetham model (three.js Sky addon); the sun follows the
//     solar path for the local time; turbidity and Rayleigh scattering rise as the visibility drops;
//   * an overcast / night dome blended over it (cloud cover, rain, darkness), with stars at night;
//   * fog colour = the sky radiance near the horizon (JS port of the same Preetham equations),
//     so distant terrain fades into the sky behind it;
//   * the aircraft's reflections and ambient light come from a small cube map of this sky
//     (prefiltered with PMREM), rebuilt when the weather changes;
//   * a directional sun (moon at night) with a tight shadow map that follows the aircraft;
//   * a procedural cloud layer at the cloud base (fbm noise in the shader, drifting with the wind).

import * as THREE from '../vendor/three.module.min.js';
import { Sky } from '../vendor/three-addons/objects/Sky.js';
import { clamp, isNum, D2R } from './util.js';
import { SKY, LIGHT, WEATHER, SHADOW } from './visual_config.js';

const lerp = (a, b, t) => a + (b - a) * t;
const lerp2 = (r, t) => lerp(r[0], r[1], t);
const smooth = (a, b, x) => {
  const t = clamp((x - a) / (b - a), 0, 1);
  return t * t * (3 - 2 * t);
};

// ------------------------------------------------------------------ Preetham sky radiance (JS)
// Same equations and constants as Sky.js (three.js r170), for a unit sun vector (vSunfade = 1).
const TOTAL_RAYLEIGH = [5.804542996261093e-6, 1.3562911419845635e-5, 3.0265902468824876e-5];
const MIE_CONST = [1.8399918514433978e14, 2.7798023919660528e14, 4.0790479543861094e14];
const SKY_BIAS = [0, 0.0003, 0.00075];

/** Linear sky radiance (as Sky.js writes it before tone mapping) in direction dir. */
function skyRadiance(dir, sun, u, out) {
  const sunE = 1000 * Math.max(0, 1 - Math.exp(-((1.6110731556870734 - Math.acos(clamp(sun.y, -1, 1))) / 1.5)));
  const c = 0.2 * u.turbidity * 10e-18;
  const zen = Math.acos(Math.max(0, dir.y));
  const inv = 1 / (Math.cos(zen) + 0.15 * Math.pow(93.885 - (zen * 180) / Math.PI, -1.253));
  const sR = 8.4e3 * inv;
  const sM = 1.25e3 * inv;
  const cosT = dir.dot(sun);
  const rPhase = 0.05968310365946075 * (1 + Math.pow(cosT * 0.5 + 0.5, 2));
  const g = u.mieDirectionalG;
  const mPhase = 0.07957747154594767 * ((1 - g * g) / Math.pow(1 - 2 * g * cosT + g * g, 1.5));
  const k = clamp(Math.pow(1 - sun.y, 5), 0, 1);
  const v = [0, 1, 2].map((i) => {
    const bR = TOTAL_RAYLEIGH[i] * u.rayleigh;
    const bM = 0.434 * c * MIE_CONST[i] * u.mieCoefficient;
    const fex = Math.exp(-(bR * sR + bM * sM));
    const ratio = (bR * rPhase + bM * mPhase) / (bR + bM);
    let lin = Math.pow(sunE * ratio * (1 - fex), 1.5);
    lin *= lerp(1, Math.pow(sunE * ratio * fex, 0.5), k);
    const tex = (lin + 0.1 * fex) * 0.04 + SKY_BIAS[i];
    return Math.pow(tex, 1 / 2.4);
  });
  return out.setRGB(v[0], v[1], v[2], THREE.LinearSRGBColorSpace);
}

/** Sun direction in three.js axes (x east, y up, z south) for the local solar time `hour`. */
export function sunDirection(hour, out = new THREE.Vector3()) {
  const lat = SKY.LATITUDE * D2R;
  const dec = SKY.DECLINATION * D2R;
  const H = (hour - 12) * 15 * D2R;
  const el = Math.asin(clamp(Math.sin(lat) * Math.sin(dec) + Math.cos(lat) * Math.cos(dec) * Math.cos(H), -1, 1));
  const az = Math.atan2(-Math.sin(H), Math.tan(dec) * Math.cos(lat) - Math.sin(lat) * Math.cos(H)); // from north, east +
  return out.set(Math.cos(el) * Math.sin(az), Math.sin(el), -Math.cos(el) * Math.cos(az));
}

// ------------------------------------------------------------------ shaders

/** Objects drawn at the far plane around the camera (dome, stars). */
const FAR_VERTEX = /* glsl */ `
varying vec3 vDir;
void main() {
  vDir = normalize(position);
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  gl_Position.z = gl_Position.w;
}`;

const DOME_FRAGMENT = /* glsl */ `
uniform vec3 uZenith;
uniform vec3 uHorizon;
uniform float uAlpha;
varying vec3 vDir;
void main() {
  gl_FragColor = vec4(mix(uHorizon, uZenith, smoothstep(0.0, 0.6, vDir.y)), uAlpha);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

const STAR_VERTEX = /* glsl */ `
attribute float aMag;
uniform float uSize;
varying float vMag;
void main() {
  vMag = aMag;
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  gl_Position.z = gl_Position.w;
  gl_PointSize = uSize * (0.6 + aMag);
}`;

const STAR_FRAGMENT = /* glsl */ `
uniform float uAlpha;
varying float vMag;
void main() {
  float d = length(gl_PointCoord - 0.5) * 2.0;
  gl_FragColor = vec4(vec3(0.9, 0.93, 1.0) * (0.5 + vMag), uAlpha * (1.0 - smoothstep(0.3, 1.0, d)));
}`;

const CLOUD_VERTEX = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_vertex>
varying vec3 vWorld;
varying float vDist;
void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorld = wp.xyz;
  vec4 mv = viewMatrix * wp;
  vDist = length(mv.xyz);
  gl_Position = projectionMatrix * mv;
  #include <logdepthbuf_vertex>
}`;

const CLOUD_FRAGMENT = /* glsl */ `
#include <common>
#include <logdepthbuf_pars_fragment>
uniform vec2 uOffset;
uniform float uScale;
uniform float uCover;
uniform float uSoft;
uniform float uFar;
uniform float uBelow;
uniform vec3 uLit;
uniform vec3 uShade;
uniform vec3 uFogColor;
uniform float uFogNear;
uniform float uFogFar;
varying vec3 vWorld;
varying float vDist;
float hash12(vec2 p) {
  vec3 p3 = fract(vec3(p.xyx) * 0.1031);
  p3 += dot(p3, p3.yzx + 33.33);
  return fract((p3.x + p3.y) * p3.z);
}
float vnoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash12(i), hash12(i + vec2(1.0, 0.0)), u.x), mix(hash12(i + vec2(0.0, 1.0)), hash12(i + vec2(1.0, 1.0)), u.x), u.y);
}
float fbm(vec2 p) {
  float a = 0.5;
  float s = 0.0;
  for (int i = 0; i < 6; i++) {
    s += a * vnoise(p);
    p = mat2(1.6, 1.2, -1.2, 1.6) * p + vec2(13.7, 7.1);
    a *= 0.5;
  }
  return s;
}
void main() {
  #include <logdepthbuf_fragment>
  vec2 p = (vWorld.xz - uOffset) * uScale;
  float n = fbm(p);
  float t = mix(0.78, 0.22, uCover);
  float dens = smoothstep(t - uSoft, t + uSoft, n);
  float thick = smoothstep(t, t + 0.3, n);
  vec3 col = uBelow > 0.5 ? mix(uLit, uShade, thick) : mix(uShade, uLit, 0.55 + 0.45 * thick);
  float fogF = smoothstep(uFogNear, uFogFar * 2.0, vDist);
  col = mix(col, uFogColor, fogF);
  float a = dens * (1.0 - smoothstep(0.55 * uFar, 0.95 * uFar, vDist));
  if (a < 0.003) discard;
  gl_FragColor = vec4(col, a);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}`;

// ------------------------------------------------------------------ the sky and weather

export class SkyWeather {
  constructor(scene, renderer, q) {
    this.scene = scene;
    this.renderer = renderer;
    this.q = q;
    this.day = 1;
    this.rainLevel = 0;
    this.cover = 0;
    this.envDirty = true;
    this.envLast = -1e9;
    this.sunDir = new THREE.Vector3(0, 1, 0);
    this.lightDir = new THREE.Vector3(0, 1, 0);
    this.cloudOffset = new THREE.Vector2();
    this.wxKey = '';

    // clear sky
    this.sky = new Sky();
    this.sky.scale.setScalar(SKY.BOX);
    this.sky.renderOrder = -3;
    this.sky.frustumCulled = false;
    const U = this.sky.material.uniforms;
    U.mieCoefficient.value = SKY.MIE;
    U.mieDirectionalG.value = SKY.MIE_G;
    this.skyU = U;
    scene.add(this.sky);

    // overcast / night dome
    this.domeMat = new THREE.ShaderMaterial({
      uniforms: { uZenith: { value: new THREE.Color() }, uHorizon: { value: new THREE.Color() }, uAlpha: { value: 0 } },
      vertexShader: FAR_VERTEX, fragmentShader: DOME_FRAGMENT,
      side: THREE.BackSide, transparent: true, depthWrite: false,
    });
    const domeGeo = new THREE.SphereGeometry(1, 32, 16);
    this.dome = new THREE.Mesh(domeGeo, this.domeMat);
    this.dome.scale.setScalar(SKY.DOME_R);
    this.dome.renderOrder = -2;
    this.dome.frustumCulled = false;
    scene.add(this.dome);

    // stars
    const n = SKY.STARS;
    const sp = new Float32Array(n * 3);
    const mag = new Float32Array(n);
    for (let i = 0; i < n; i++) {
      const y = Math.random() * 0.98 + 0.02; // upper hemisphere only
      const a = Math.random() * Math.PI * 2;
      const r = Math.sqrt(1 - y * y);
      sp.set([r * Math.cos(a) * SKY.DOME_R, y * SKY.DOME_R, r * Math.sin(a) * SKY.DOME_R], i * 3);
      mag[i] = Math.pow(Math.random(), 3);
    }
    const sg = new THREE.BufferGeometry();
    sg.setAttribute('position', new THREE.BufferAttribute(sp, 3));
    sg.setAttribute('aMag', new THREE.BufferAttribute(mag, 1));
    this.starMat = new THREE.ShaderMaterial({
      uniforms: { uAlpha: { value: 0 }, uSize: { value: SKY.STAR_SIZE } },
      vertexShader: STAR_VERTEX, fragmentShader: STAR_FRAGMENT,
      transparent: true, depthWrite: false, blending: THREE.AdditiveBlending,
    });
    this.stars = new THREE.Points(sg, this.starMat);
    this.stars.renderOrder = -1;
    this.stars.frustumCulled = false;
    scene.add(this.stars);

    // lights: sun (moon at night) with a shadow map following the aircraft; sky/ground ambient
    this.hemi = new THREE.HemisphereLight(LIGHT.HEMI_SKY, LIGHT.HEMI_GROUND, LIGHT.HEMI);
    scene.add(this.hemi);
    const sun = new THREE.DirectionalLight(LIGHT.SUN_COLOR, LIGHT.SUN);
    sun.shadow.bias = SHADOW.BIAS;
    sun.shadow.normalBias = SHADOW.NORMAL_BIAS;
    sun.shadow.camera.near = 1;
    sun.shadow.camera.far = SHADOW.DISTANCE * 2;
    scene.add(sun);
    scene.add(sun.target);
    this.sun = sun;
    scene.fog = new THREE.Fog(new THREE.Color(), WEATHER.FOG_NEAR_RANGE[1], WEATHER.FOG_FAR_RANGE[1]);
    scene.background = null;

    // image-based light: a small cube map of the sky and a ground disc, prefiltered with PMREM
    this.envScene = new THREE.Scene();
    const envSky = new Sky();
    envSky.material.dispose();
    envSky.material = this.sky.material; // same uniforms as the visible sky
    envSky.scale.setScalar(SKY.BOX);
    this.envScene.add(envSky);
    const envDome = new THREE.Mesh(domeGeo, this.domeMat);
    envDome.scale.setScalar(SKY.DOME_R);
    this.envScene.add(envDome);
    this.envGroundMat = new THREE.MeshBasicMaterial({ color: LIGHT.ENV_GROUND });
    const g = new THREE.Mesh(new THREE.CircleGeometry(SKY.ENV_GROUND_R, 32), this.envGroundMat);
    g.rotation.x = -Math.PI / 2;
    g.position.y = LIGHT.ENV_GROUND_Y;
    this.envScene.add(g);
    this.pmrem = new THREE.PMREMGenerator(renderer);
    this._makeCubeCamera(q.envSize);

    this._buildClouds();
    this._buildRain();
    this._buildMicroburst();
    this.setQuality(q);
    this.setWeather({ hour: 12, cloud_cover: 0.25, cloud_base: 1500, vis: 20000, rain: 0, microburst: null });
  }

  _makeCubeCamera(size) {
    if (this.cubeRT) this.cubeRT.dispose();
    this.cubeRT = new THREE.WebGLCubeRenderTarget(size, { type: THREE.HalfFloatType });
    this.cubeCam = new THREE.CubeCamera(SKY.ENV_NEAR, SKY.ENV_FAR, this.cubeRT);
    this.envSize = size;
    this.envDirty = true;
  }

  setQuality(q) {
    this.q = q;
    const sun = this.sun;
    sun.castShadow = !!q.shadows;
    if (q.shadows && sun.shadow.mapSize.x !== q.shadowSize) {
      sun.shadow.mapSize.set(q.shadowSize, q.shadowSize);
      if (sun.shadow.map) {
        sun.shadow.map.dispose();
        sun.shadow.map = null;
      }
    }
    const half = q.shadowSize > 2048 ? SHADOW.HALF_SIZE_HIGH : SHADOW.HALF_SIZE;
    const c = sun.shadow.camera;
    c.left = -half;
    c.right = half;
    c.top = half;
    c.bottom = -half;
    c.updateProjectionMatrix();
    if (q.envSize !== this.envSize) this._makeCubeCamera(q.envSize);
  }

  // ---------------------------------------------------------------- clouds, rain, microburst

  _buildClouds() {
    this.cloudMat = new THREE.ShaderMaterial({
      uniforms: {
        uOffset: { value: this.cloudOffset }, uScale: { value: WEATHER.CLOUD_SCALE }, uCover: { value: 0.25 },
        uSoft: { value: WEATHER.CLOUD_SOFT }, uFar: { value: 6000 }, uBelow: { value: 1 },
        uLit: { value: new THREE.Color() }, uShade: { value: new THREE.Color() },
        uFogColor: { value: new THREE.Color() }, uFogNear: { value: 100 }, uFogFar: { value: 5000 },
      },
      vertexShader: CLOUD_VERTEX, fragmentShader: CLOUD_FRAGMENT,
      transparent: true, depthWrite: false, side: THREE.DoubleSide,
    });
    this.clouds = new THREE.Mesh(new THREE.PlaneGeometry(WEATHER.CLOUD_PLANE, WEATHER.CLOUD_PLANE), this.cloudMat);
    this.clouds.rotation.x = -Math.PI / 2;
    this.clouds.renderOrder = 1;
    this.clouds.frustumCulled = false;
    this.scene.add(this.clouds);
  }

  _buildRain() {
    const N = WEATHER.RAIN_MAX;
    this.rainGeo = new THREE.BufferGeometry();
    this.rainGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(N * 6), 3));
    this.rainGeo.setDrawRange(0, 0);
    this.rainP = new Float32Array(N * 3);
    for (let i = 0; i < N * 3; i++) this.rainP[i] = (Math.random() - 0.5) * WEATHER.RAIN_BOX;
    this.rain = new THREE.LineSegments(this.rainGeo, new THREE.LineBasicMaterial({
      color: WEATHER.RAIN_COLOR, transparent: true, opacity: WEATHER.RAIN_OPACITY, depthWrite: false,
    }));
    this.rain.frustumCulled = false;
    this.rain.renderOrder = 4;
    this.scene.add(this.rain);
  }

  _buildMicroburst() {
    this.mbShaft = new THREE.Mesh(new THREE.CylinderGeometry(1, 1.35, 1, 48, 1, true), new THREE.MeshBasicMaterial({
      color: WEATHER.MB_COLOR, transparent: true, opacity: WEATHER.MB_OPACITY, depthWrite: false, side: THREE.DoubleSide,
    }));
    this.mbShaft.visible = false;
    this.scene.add(this.mbShaft);
    this.mbRing = new THREE.Mesh(new THREE.RingGeometry(0.98, 1.0, 64), new THREE.MeshBasicMaterial({
      color: WEATHER.MB_RING, transparent: true, opacity: 0.55, depthWrite: false,
    }));
    this.mbRing.rotation.x = -Math.PI / 2;
    this.mbRing.visible = false;
    this.scene.add(this.mbRing);
  }

  // ---------------------------------------------------------------- weather

  /** Apply the simulator's weather (status.env, 4 Hz). Returns true when the look changed. */
  setWeather(env) {
    if (!env) return false;
    const num = (v, d) => (isNum(v) ? v : d);
    const hour = num(env.hour, 12);
    const cover = clamp(num(env.cloud_cover, 0.25), 0, 1);
    const rain = clamp(num(env.rain, 0), 0, 1);
    const vis = num(env.vis, 20000);
    const base = num(env.cloud_base, 1500);
    const mb = env.microburst;
    this.mbShaft.visible = !!mb;
    this.mbRing.visible = !!mb;
    if (mb && isNum(mb.radius) && isNum(mb.n) && isNum(mb.e)) {
      const top = clamp(base, ...WEATHER.MB_TOP_RANGE);
      this.mbShaft.scale.set(mb.radius * 0.6, top, mb.radius * 0.6);
      this.mbShaft.position.set(mb.e, top / 2, -mb.n);
      this.mbRing.scale.set(mb.radius * 1.4, mb.radius * 1.4, 1);
      this.mbRing.position.set(mb.e, 0.4, -mb.n);
    }
    const key = [hour, cover, rain, vis, base].map((v) => v.toFixed(2)).join('|');
    if (key === this.wxKey) return false;
    this.wxKey = key;

    const sun = sunDirection(hour, this.sunDir);
    const sinEl = sun.y;
    const day = smooth(SKY.DAY_SIN_EL[0], SKY.DAY_SIN_EL[1], sinEl);
    const night = 1 - day;
    const dusk = sinEl > SKY.DAY_SIN_EL[0] ? clamp(1 - Math.abs(sinEl) / SKY.DUSK_SIN_EL, 0, 1) : 0;
    const haze = clamp(1 - vis / SKY.HAZE_VIS, 0, 1);
    this.day = day;
    this.cover = cover;
    this.rainLevel = rain;
    this.base = base;

    // clear sky
    const U = this.skyU;
    U.turbidity.value = lerp2(SKY.TURBIDITY, haze);
    U.rayleigh.value = lerp2(SKY.RAYLEIGH, haze);
    U.sunPosition.value.copy(sun);

    // overcast / night dome
    const overcast = clamp(cover * SKY.OVERCAST_COVER + rain * SKY.OVERCAST_RAIN, 0, SKY.OVERCAST_MAX);
    const level = SKY.NIGHT_LEVEL + (1 - SKY.NIGHT_LEVEL) * day; // brightness of grey things
    const nightC = new THREE.Color(SKY.NIGHT_SKY);
    const D = this.domeMat.uniforms;
    D.uZenith.value.set(SKY.OVERCAST_ZENITH).multiplyScalar(SKY.OVERCAST_GAIN * level).lerp(nightC, night);
    D.uHorizon.value.set(SKY.OVERCAST_HORIZON).multiplyScalar(SKY.OVERCAST_GAIN * level).lerp(nightC, night);
    const alpha = Math.max(overcast, night * SKY.NIGHT_ALPHA);
    D.uAlpha.value = alpha;
    this.starMat.uniforms.uAlpha.value = smooth(0.5, 1, night) * (1 - overcast);
    this.stars.visible = this.starMat.uniforms.uAlpha.value > 0.01;

    // fog: horizon sky radiance (averaged over azimuth) under the dome, greyed by murk
    const fog = new THREE.Color(0, 0, 0);
    const c = new THREE.Color();
    const d = new THREE.Vector3();
    const el = SKY.FOG_SAMPLE_EL_DEG * D2R;
    const skyParams = { turbidity: U.turbidity.value, rayleigh: U.rayleigh.value, mieCoefficient: SKY.MIE, mieDirectionalG: SKY.MIE_G };
    for (let i = 0; i < SKY.FOG_SAMPLES; i++) {
      const a = (i / SKY.FOG_SAMPLES) * Math.PI * 2;
      d.set(Math.cos(el) * Math.sin(a), Math.sin(el), Math.cos(el) * Math.cos(a));
      fog.add(skyRadiance(d, sun, skyParams, c));
    }
    fog.multiplyScalar(1 / SKY.FOG_SAMPLES);
    this.horizon = fog.clone();
    fog.lerp(D.uHorizon.value, alpha);
    const murk = clamp(1 - vis / WEATHER.MURK_VIS, 0, 1);
    fog.lerp(new THREE.Color(WEATHER.MURK_COLOR).multiplyScalar(SKY.OVERCAST_GAIN * level), murk * 0.6);
    const F = this.scene.fog;
    F.color.copy(fog);
    F.far = clamp(vis * WEATHER.FOG_FAR_VIS, ...WEATHER.FOG_FAR_RANGE);
    F.near = clamp(F.far * WEATHER.FOG_NEAR_FRAC, ...WEATHER.FOG_NEAR_RANGE);

    // lights
    const sunUp = smooth(SKY.SUN_LIGHT_SIN_EL[0], SKY.SUN_LIGHT_SIN_EL[1], sinEl);
    const dim = (1 - LIGHT.CLOUD_DIM * cover) * (1 - LIGHT.RAIN_DIM * rain);
    if (sinEl > 0) {
      this.lightDir.copy(sun);
      this.sun.intensity = LIGHT.SUN * sunUp * dim;
      this.sun.color.set(LIGHT.SUN_COLOR).lerp(new THREE.Color(LIGHT.SUN_LOW_COLOR), dusk * 0.7);
    } else {
      this.lightDir.set(...LIGHT.MOON_DIR).normalize();
      this.sun.intensity = LIGHT.MOON * night * (1 - LIGHT.CLOUD_DIM * cover);
      this.sun.color.set(LIGHT.MOON_COLOR);
    }
    this.hemi.intensity = LIGHT.HEMI_NIGHT + (LIGHT.HEMI - LIGHT.HEMI_NIGHT) * day * (1 - LIGHT.HEMI_COVER_DIM * cover);
    this.hemi.color.set(LIGHT.HEMI_SKY).lerp(new THREE.Color(SKY.OVERCAST_HORIZON), overcast);
    this.scene.environmentIntensity = LIGHT.ENV;
    this.envGroundMat.color.set(LIGHT.ENV_GROUND).multiplyScalar(level * dim);

    // clouds
    this.clouds.visible = cover > WEATHER.CLOUD_MIN_COVER;
    this.clouds.position.y = clamp(base, ...WEATHER.CLOUD_BASE_RANGE);
    const CU = this.cloudMat.uniforms;
    CU.uCover.value = cover;
    const lit = Math.max(sunUp * dim, SKY.NIGHT_LEVEL);
    CU.uLit.value.set(WEATHER.CLOUD_LIT).lerp(new THREE.Color(LIGHT.SUN_LOW_COLOR), dusk * 0.4)
      .multiplyScalar(WEATHER.CLOUD_GAIN * lit);
    CU.uShade.value.set(WEATHER.CLOUD_SHADOW).multiplyScalar(WEATHER.CLOUD_GAIN * level).lerp(new THREE.Color(WEATHER.MB_COLOR), rain * 0.5);
    this.envDirty = true;
    return true;
  }

  // ---------------------------------------------------------------- per frame

  /**
   * camera: the view camera; focus: the aircraft position (shadow centre); wind: {x, z} m/s in
   * three.js axes.
   */
  update(dt, camera, focus, wind, now) {
    const cp = camera.position;
    this.dome.position.copy(cp);
    this.stars.position.copy(cp);

    // shadow camera around the aircraft, light from the sun (or moon) direction
    this.sun.position.copy(focus).addScaledVector(this.lightDir, SHADOW.DISTANCE);
    this.sun.target.position.copy(focus);
    this.sun.target.updateMatrixWorld();

    // clouds follow the camera; the noise is in world space and drifts with the wind
    const snap = WEATHER.CLOUD_SNAP;
    this.clouds.position.x = Math.round(cp.x / snap) * snap;
    this.clouds.position.z = Math.round(cp.z / snap) * snap;
    this.cloudOffset.x = (this.cloudOffset.x + wind.x * WEATHER.CLOUD_DRIFT * dt) % WEATHER.CLOUD_WRAP;
    this.cloudOffset.y = (this.cloudOffset.y + wind.z * WEATHER.CLOUD_DRIFT * dt) % WEATHER.CLOUD_WRAP;
    const CU = this.cloudMat.uniforms;
    CU.uFar.value = camera.far;
    CU.uBelow.value = cp.y < this.clouds.position.y ? 1 : 0;
    CU.uFogColor.value.copy(this.scene.fog.color);
    CU.uFogNear.value = this.scene.fog.near;
    CU.uFogFar.value = this.scene.fog.far;

    this._rainStep(dt, cp, wind);

    // image-based light after a weather change (at most once per ENV_MIN_MS)
    if (this.envDirty && now - this.envLast > SKY.ENV_MIN_MS) {
      this.envDirty = false;
      this.envLast = now;
      this._updateEnv();
    }
  }

  _updateEnv() {
    const r = this.renderer;
    this.cubeCam.update(r, this.envScene);
    const rt = this.pmrem.fromCubemap(this.cubeRT.texture);
    if (this.envRT) this.envRT.dispose();
    this.envRT = rt;
    this.scene.environment = rt.texture;
  }

  _rainStep(dt, c, wind) {
    const n = Math.round(WEATHER.RAIN_MAX * this.rainLevel * (this.q.rainScale || 1));
    this.rain.visible = n > 0;
    if (!n) return;
    const P = this.rainP;
    const pos = this.rainGeo.attributes.position.array;
    const B = WEATHER.RAIN_BOX;
    const half = B / 2;
    const fall = WEATHER.RAIN_FALL;
    const st = WEATHER.RAIN_STREAK;
    const wrapC = (v, ctr) => ctr + ((((v - ctr) % B) + B * 1.5) % B) - half;
    for (let i = 0; i < n; i++) {
      const k = i * 3;
      const x = wrapC(P[k] + wind.x * dt, c.x);
      const y = wrapC(P[k + 1] - fall * dt, c.y);
      const z = wrapC(P[k + 2] + wind.z * dt, c.z);
      P[k] = x;
      P[k + 1] = y;
      P[k + 2] = z;
      const j = i * 6;
      pos[j] = x;
      pos[j + 1] = y;
      pos[j + 2] = z;
      pos[j + 3] = x - wind.x * st;
      pos[j + 4] = y + fall * st;
      pos[j + 5] = z - wind.z * st;
    }
    this.rainGeo.setDrawRange(0, n * 2);
    this.rainGeo.attributes.position.needsUpdate = true;
  }

  dispose() {
    for (const o of [this.sky, this.dome, this.stars, this.clouds, this.rain, this.mbShaft, this.mbRing, this.hemi, this.sun, this.sun.target]) {
      o.removeFromParent();
      if (o.geometry) o.geometry.dispose();
    }
    if (this.envRT) this.envRT.dispose();
    this.cubeRT.dispose();
    this.pmrem.dispose();
  }
}
