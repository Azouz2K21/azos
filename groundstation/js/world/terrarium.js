// Terrarium elevation tiles (AWS Terrain Tiles): decoding and the sea-level rule. Used by the
// elevation worker and, when workers are not available, on the main thread.

import { TERRARIUM_OFFSET_M, SEA_ORIGIN_MIN_M, SEA_DEPRESSION_DEPTH_M } from './world_config.js';

/** Decode a terrarium PNG to heights above mean sea level: { w, h, data: Float32Array(w * h) },
    row 0 north. Throws when the image cannot be decoded. */
export async function decodeTerrarium(blob) {
  const bmp = await createImageBitmap(blob, { premultiplyAlpha: 'none', colorSpaceConversion: 'none' });
  const w = bmp.width;
  const h = bmp.height;
  const canvas = new OffscreenCanvas(w, h);
  const g = canvas.getContext('2d', { willReadFrequently: true });
  g.drawImage(bmp, 0, 0);
  bmp.close();
  const px = g.getImageData(0, 0, w, h).data;
  const data = new Float32Array(w * h);
  for (let i = 0, j = 0; i < data.length; i++, j += 4) {
    data[i] = px[j] * 256 + px[j + 1] + px[j + 2] / 256 - TERRARIUM_OFFSET_M;
  }
  return { w, h, data };
}

/**
 * Lowest ground kept, m above mean sea level, for an origin at originElev m. The data holds
 * sea-bed depths: below sea level is water whose surface is at 0 m, unless the origin itself is
 * below sea level (the Dead Sea, a polder). tools/build_terrain.py uses the same rule, so the
 * picture and the simulator's ground agree.
 */
export function seaFloor(originElev) {
  return originElev >= SEA_ORIGIN_MIN_M ? 0 : originElev - SEA_DEPRESSION_DEPTH_M;
}
