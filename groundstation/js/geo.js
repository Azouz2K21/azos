// Geo-reference: where the simulator's flat world sits on the Earth.
//
// The simulator flies a flat Earth in metres: north and east from an origin, altitude up. This
// module maps those coordinates to latitude and longitude and back, for real imagery, real
// airports and missions. Conventions (shared by every module that uses them):
//
//   * Origin: { lat, lon (deg, WGS84), elev (m above mean sea level) }. Usually the departure
//     airport or the helipad. The simulator's status gives it; until then the page uses the last
//     origin it saw (kept in this browser), or none: originSource() says which, and nothing is
//     shown or loaded at a place that is not known.
//   * Horizontal: simulator (north, east) is the azimuthal-equidistant projection about the
//     origin on a sphere of the Gaussian radius of curvature there. Distance and bearing from
//     the origin are kept, so a route of a few hundred km stays within a few hundred metres.
//   * Vertical: simulator altitude is height above the origin's elevation (sim.alt = 0 on the
//     pad). Height above mean sea level = origin.elev + sim.alt. The simulator's "env elev" is
//     the origin's elevation. Terrain heights given to the simulator are also relative to it.
//   * Heights from Google Photorealistic 3D Tiles are above the WGS84 ellipsoid; add the geoid
//     separation at the origin (about -40..+60 m) to compare them with mean sea level.

export const WGS84_A = 6378137.0;
export const WGS84_F = 1 / 298.257223563;
export const WGS84_E2 = WGS84_F * (2 - WGS84_F);
export const R_MEAN = 6371008.8;

const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;

/** The simulation library's own pad (open country in the Netherlands, 0 m): the origin for the
    arithmetic until one is known. It is never shown; the simulator starts at the last origin set
    or at KSEA. */
export const DEFAULT_ORIGIN = Object.freeze({ lat: 52.0, lon: 5.0, elev: 0, name: 'AZOS pad' });

/** localStorage key of the last origin this browser saw. */
const SAVE_KEY = 'azos.geo.origin';

/** A valid origin object, or null. */
function validOrigin(o) {
  if (!o || !Number.isFinite(o.lat) || !Number.isFinite(o.lon) || Math.abs(o.lat) > 90 || Math.abs(o.lon) > 180) return null;
  return { lat: o.lat, lon: o.lon, elev: Number.isFinite(o.elev) ? o.elev : 0, name: typeof o.name === 'string' ? o.name : '' };
}

function loadSaved() {
  try {
    return validOrigin(JSON.parse(localStorage.getItem(SAVE_KEY) || 'null'));
  } catch {
    return null;
  }
}

function save(o) {
  try {
    localStorage.setItem(SAVE_KEY, JSON.stringify(o));
  } catch {
    // no storage (private window, blocked): the next page load waits for the simulator
  }
}

const saved = loadSaved();
let origin = saved || { ...DEFAULT_ORIGIN };
let source = saved ? 'saved' : ''; // '' not known yet, 'saved' this browser's last one, 'set' current
let gaussR = gaussianRadius(origin.lat);
const listeners = new Set();

/** Gaussian (mean) radius of curvature of the WGS84 ellipsoid at a latitude, m. */
export function gaussianRadius(latDeg) {
  const s = Math.sin(latDeg * D2R);
  const w = 1 - WGS84_E2 * s * s;
  const m = (WGS84_A * (1 - WGS84_E2)) / Math.pow(w, 1.5); // meridian
  const n = WGS84_A / Math.sqrt(w); // prime vertical
  return Math.sqrt(m * n);
}

export function getOrigin() {
  return { ...origin };
}

/** Where the origin comes from: '' not known yet (the simulator has not said), 'saved' the last
    one this browser saw (until the simulator says), 'set' from the simulator or the user. */
export function originSource() {
  return source;
}

/** Whether the origin is a real place (saved or set): the real worlds load only then. */
export function originKnown() {
  return source !== '';
}

/** Move the origin; listeners are told (the world reloads, routes are recomputed). */
export function setOrigin(o) {
  if (!Number.isFinite(o.lat) || !Number.isFinite(o.lon)) throw new Error('origin needs lat and lon');
  origin = { lat: o.lat, lon: o.lon, elev: Number.isFinite(o.elev) ? o.elev : 0, name: o.name || '' };
  gaussR = gaussianRadius(origin.lat);
  source = 'set';
  save(origin);
  for (const f of listeners) f(getOrigin());
}

/** The simulator reports the origin in use (the same place): it is now current. */
export function confirmOrigin() {
  if (source === 'set') return;
  source = 'set';
  save(origin);
  for (const f of listeners) f(getOrigin());
}

export function onOrigin(f) {
  listeners.add(f);
  return () => listeners.delete(f);
}

/** Latitude and longitude (deg) to simulator north and east (m) about the origin. */
export function toLocal(lat, lon, o = origin, R = o === origin ? gaussR : gaussianRadius(o.lat)) {
  const p1 = o.lat * D2R;
  const p2 = lat * D2R;
  const dl = (lon - o.lon) * D2R;
  const c = Math.sin(p1) * Math.sin(p2) + Math.cos(p1) * Math.cos(p2) * Math.cos(dl);
  const ang = Math.acos(Math.max(-1, Math.min(1, c)));
  if (ang < 1e-12) return { n: 0, e: 0 };
  const brg = Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl));
  const d = ang * R;
  return { n: d * Math.cos(brg), e: d * Math.sin(brg) };
}

/** Simulator north and east (m) about the origin to latitude and longitude (deg). */
export function toGeo(n, e, o = origin, R = o === origin ? gaussR : gaussianRadius(o.lat)) {
  const d = Math.hypot(n, e);
  if (d < 1e-6) return { lat: o.lat, lon: o.lon };
  const brg = Math.atan2(e, n);
  const ang = d / R;
  const p1 = o.lat * D2R;
  const p2 = Math.asin(Math.sin(p1) * Math.cos(ang) + Math.cos(p1) * Math.sin(ang) * Math.cos(brg));
  const l2 = o.lon * D2R + Math.atan2(Math.sin(brg) * Math.sin(ang) * Math.cos(p1), Math.cos(ang) - Math.sin(p1) * Math.sin(p2));
  return { lat: p2 * R2D, lon: ((((l2 * R2D) + 540) % 360) - 180) };
}

const CONVERGENCE_STEP_M = 100; // params/sim_ig.ini IG_GEO_CONVERGENCE_STEP_M

/** True bearing of the simulator's north at (n, e), deg (-180..180): true heading = sim.psi + this (sim/ig_geo.c). */
export function gridConvergence(n, e, o = origin) {
  const a = toGeo(n, e, o);
  const b = toGeo(n + CONVERGENCE_STEP_M, e, o);
  const p1 = a.lat * D2R;
  const p2 = b.lat * D2R;
  const dl = ((((b.lon - a.lon) + 540) % 360) - 180) * D2R;
  return Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl)) * R2D;
}

/** Great-circle distance (m) and initial bearing (deg, 0..360) from point 1 to point 2. */
export function distanceBearing(lat1, lon1, lat2, lon2) {
  const p1 = lat1 * D2R;
  const p2 = lat2 * D2R;
  const dl = (lon2 - lon1) * D2R;
  const h = Math.sin((p2 - p1) / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
  const dist = 2 * R_MEAN * Math.asin(Math.min(1, Math.sqrt(h)));
  const brg = Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl));
  return { dist, brg: ((brg * R2D) + 360) % 360 };
}

/** WGS84 geodetic (deg, deg, m above the ellipsoid) to Earth-centred Earth-fixed (m). */
export function geodeticToEcef(lat, lon, h) {
  const p = lat * D2R;
  const l = lon * D2R;
  const s = Math.sin(p);
  const n = WGS84_A / Math.sqrt(1 - WGS84_E2 * s * s);
  return {
    x: (n + h) * Math.cos(p) * Math.cos(l),
    y: (n + h) * Math.cos(p) * Math.sin(l),
    z: (n * (1 - WGS84_E2) + h) * s,
  };
}

/** Earth-centred Earth-fixed (m) to WGS84 geodetic (deg, deg, m above the ellipsoid). */
export function ecefToGeodetic(x, y, z) {
  const lon = Math.atan2(y, x);
  const p = Math.hypot(x, y);
  let lat = Math.atan2(z, p * (1 - WGS84_E2));
  let h = 0;
  for (let i = 0; i < 6; i++) {
    const s = Math.sin(lat);
    const n = WGS84_A / Math.sqrt(1 - WGS84_E2 * s * s);
    h = p / Math.cos(lat) - n;
    lat = Math.atan2(z, p * (1 - (WGS84_E2 * n) / (n + h)));
  }
  return { lat: lat * R2D, lon: lon * R2D, h };
}

/**
 * Unit vectors of the local east, north and up axes at a point, in ECEF. Use them to place the
 * simulator's frame (three.x = east, three.y = up, three.z = -north) on a globe.
 */
export function enuAxes(lat, lon) {
  const p = lat * D2R;
  const l = lon * D2R;
  const sp = Math.sin(p);
  const cp = Math.cos(p);
  const sl = Math.sin(l);
  const cl = Math.cos(l);
  return {
    east: { x: -sl, y: cl, z: 0 },
    north: { x: -sp * cl, y: -sp * sl, z: cp },
    up: { x: cp * cl, y: cp * sl, z: sp },
  };
}
