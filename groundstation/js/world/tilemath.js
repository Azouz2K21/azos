// Web Mercator tile arithmetic (the XYZ scheme of Esri World Imagery and AWS Terrain Tiles).
// Global tile coordinates X and Y run 0..1 from the west edge (180 W) and the north edge
// (85.05 N); tile (z, x, y) covers X in [x, x + 1] / 2^z and Y in [y, y + 1] / 2^z.

const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;

/** Longitude (deg) to global X, 0..1. */
export function lonToX(lon) {
  return (lon + 180) / 360;
}

/** Latitude (deg) to global Y, 0..1 from the north. */
export function latToY(lat) {
  const s = Math.sin(lat * D2R);
  return 0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI);
}

/** Global X to longitude, deg. */
export function xToLon(x) {
  return x * 360 - 180;
}

/** Global Y to latitude, deg. */
export function yToLat(y) {
  return Math.atan(Math.sinh(Math.PI * (1 - 2 * y))) * R2D;
}

/** Tile key "z/x/y". */
export function tileKey(z, x, y) {
  return z + '/' + x + '/' + y;
}

/** Fill a URL template with {z}, {x} and {y}. */
export function tileUrl(template, z, x, y) {
  return template.replace('{z}', z).replace('{x}', x).replace('{y}', y);
}
