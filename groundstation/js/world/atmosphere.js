// Shared look of the real-world ground: daylight on the (unlit) photographs, haze toward the sky
// colour with distance (Koschmieder, from the simulator's visibility), and the Earth's curvature
// about the camera so distant ground drops below the horizon while the ground near the aircraft
// stays on the simulator's flat frame.
//
// patch(material, flattenGlobe) adds this to a three.js material:
//   * flattenGlobe false (satellite terrain, already flat about the origin): the ground drops by
//     d^2 / 2R, d = horizontal distance from the camera.
//   * flattenGlobe true (Google 3D tiles, on the real ellipsoid): the globe's own drop about the
//     origin is removed first, so near the aircraft the tiles sit on the simulator's flat frame.

import * as THREE from '../../vendor/three.module.min.js';
import * as C from './world_config.js';

const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);

export class Atmosphere {
  constructor() {
    this.uniforms = {
      uHazeColor: { value: new THREE.Color(0x8aaed0) },
      uSigma: { value: C.KOSCHMIEDER / C.DEFAULT_VISIBILITY_M },
      uDay: { value: 1 },
      uCam: { value: new THREE.Vector3() },
      uInv2R: { value: 1 / (2 * C.EARTH_RADIUS_M) },
    };
    this.vis = C.DEFAULT_VISIBILITY_M;
    this.lights = null;
    this.lightsAge = 0;
  }

  /** Add daylight, haze and curvature to a material (fog off: the haze replaces it). */
  patch(material, flattenGlobe = false) {
    const U = this.uniforms;
    const flat = flattenGlobe ? '1.0' : '0.0';
    material.fog = false;
    // The haze distance is a centroid varying and is clamped: with MSAA, a pixel only partly
    // covered by a triangle is shaded at its centre, outside the triangle, and an ordinary varying
    // is extrapolated there. On the far ground at the horizon (grazing triangles, the curvature
    // drop) the extrapolated distance came out large and negative, exp(-sigma d) overflowed and the
    // haze mix gave Inf/NaN, which the MSAA resolve spread over the whole pixel (the NaN samples
    // at distant tile edges). Centroid sampling stays inside the triangle; the clamps keep any
    // remaining error finite.
    material.onBeforeCompile = (shader) => {
      Object.assign(shader.uniforms, U);
      shader.vertexShader = shader.vertexShader
        .replace('#include <common>', '#include <common>\nuniform vec3 uCam;\nuniform float uInv2R;\ncentroid varying float vHazeDist;')
        .replace('#include <begin_vertex>', `#include <begin_vertex>
{
  vec3 wpos = (modelMatrix * vec4(transformed, 1.0)).xyz;
  vec2 dc = wpos.xz - uCam.xz;
  float dy = (${flat} * dot(wpos.xz, wpos.xz) - dot(dc, dc)) * uInv2R;
  transformed += vec3(0.0, dy, 0.0) * mat3(modelMatrix);
}`)
        .replace('#include <project_vertex>', '#include <project_vertex>\nvHazeDist = length(mvPosition.xyz);');
      shader.fragmentShader = shader.fragmentShader
        .replace('#include <common>', '#include <common>\nuniform vec3 uHazeColor;\nuniform float uSigma;\nuniform float uDay;\ncentroid varying float vHazeDist;')
        .replace('#include <opaque_fragment>', `#include <opaque_fragment>
gl_FragColor.rgb = mix(gl_FragColor.rgb * uDay, uHazeColor, clamp(1.0 - exp(-uSigma * max(vHazeDist, 0.0)), 0.0, 1.0));`);
    };
    material.customProgramCacheKey = () => 'azos-atmosphere-' + flat;
    material.needsUpdate = true;
    return material;
  }

  /** Visibility from the simulator (status.env.vis), m. */
  setVisibility(vis) {
    if (Number.isFinite(vis) && vis > 0) this.vis = vis;
  }

  /** Per frame: camera, sky colour, daylight from the scene's lights, haze from the visibility. */
  update(scene, camera) {
    const U = this.uniforms;
    U.uCam.value.copy(camera.position);
    if (scene.fog && scene.fog.color) U.uHazeColor.value.copy(scene.fog.color);
    else if (scene.background && scene.background.isColor) U.uHazeColor.value.copy(scene.background);
    const v = this.vis;
    const clear = clamp((v - C.HAZE_CLEAR_FROM_M) / (C.HAZE_CLEAR_FULL_M - C.HAZE_CLEAR_FROM_M), 0, 1);
    U.uSigma.value = C.KOSCHMIEDER / (v * (1 + clear * (C.HAZE_CLEAR_GAIN - 1)));
    // daylight: the scene's hemisphere and sun lights (looked up again now and then)
    if (!this.lights || --this.lightsAge <= 0) {
      this.lights = {
        hemi: scene.children.find((o) => o.isHemisphereLight) || null,
        sun: scene.children.find((o) => o.isDirectionalLight) || null,
      };
      this.lightsAge = 120;
    }
    const { hemi, sun } = this.lights;
    if (hemi || sun) {
      let up = 0;
      if (sun) {
        const p = sun.position;
        const len = Math.hypot(p.x, p.y, p.z);
        up = len > 0 ? Math.max(0, p.y / len) : 0;
      }
      const day = ((hemi ? hemi.intensity : 0) + (sun ? sun.intensity * up : 0)) / C.DAYLIGHT_REFERENCE;
      U.uDay.value = clamp(day, C.DAYLIGHT_MIN, C.DAYLIGHT_MAX);
    }
  }
}
