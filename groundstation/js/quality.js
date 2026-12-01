// Graphics quality of the 3D view: LOW / MEDIUM / HIGH (presets in visual_config.js), chosen in
// the view's toolbar and kept in localStorage.
//
//   LOW     no shadow map (soft contact shadow only), no MSAA, pixel ratio 1, fewer particles.
//   MEDIUM  the default: shadow map that follows the aircraft, MSAA, clear-coat paint.
//           Aimed at 30+ fps on a laptop integrated GPU.
//   HIGH    bigger shadow map, post-processing (ground-truth ambient occlusion, bloom on the
//           lights), pixel ratio up to 2, more particles.
//
// Antialiasing and the logarithmic depth buffer are WebGL context options: they take effect when
// the page is reloaded. Everything else applies at once.

import { storageGet, storageSet } from './util.js';
import { QUALITY_PRESETS, QUALITY_DEFAULT } from './visual_config.js';

const KEY = 'azos.gs.gfx';
const KEY_LOGDEPTH = 'azos.gs.logdepth';

export const QUALITY_NAMES = Object.keys(QUALITY_PRESETS);

export function quality(name) {
  return { name, ...(QUALITY_PRESETS[name] || QUALITY_PRESETS[QUALITY_DEFAULT]) };
}

/** The stored preset name (URL ?gfx=low|medium|high overrides it for this page load). */
export function loadQualityName() {
  const url = new URLSearchParams(location.search).get('gfx');
  if (url && QUALITY_PRESETS[url.toUpperCase()]) return url.toUpperCase();
  const s = storageGet(KEY, QUALITY_DEFAULT);
  return QUALITY_PRESETS[s] ? s : QUALITY_DEFAULT;
}

export function saveQualityName(name) {
  if (QUALITY_PRESETS[name]) storageSet(KEY, name);
}

/** Logarithmic depth buffer, for very large scenes (real terrain, far camera): ?logdepth=1 or stored. */
export function wantLogDepth() {
  const url = new URLSearchParams(location.search).get('logdepth');
  if (url !== null) return url === '1' || url === 'true';
  return storageGet(KEY_LOGDEPTH, false) === true;
}
