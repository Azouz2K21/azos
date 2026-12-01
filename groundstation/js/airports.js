// Airports of the world from OurAirports (public domain), for the origin picker and missions.
//
// The data (groundstation/data/airports.json.gz, built by tools/build_airports.py) holds the
// large, medium and small airports and the heliports that have coordinates, with their runways.
// Load it once, then search, get and nearest are synchronous:
//
//   import * as airports from './airports.js';
//   await airports.load();
//   airports.search('heathrow', 10);   // ICAO, IATA, name or city; best match first
//   airports.get('EGLL');              // by ident (ICAO code for most), or null
//   airports.nearest(51.5, -0.1, 5);   // closest first, with dist_m and brg_deg
//
// An airport:
//   { ident, iata, name, type, lat, lon, elev_m, country, municipality, runways: [runway] }
//   type: 'large_airport' | 'medium_airport' | 'small_airport' | 'heliport'
//   elev_m: field elevation above mean sea level (m), or null when unknown
// A runway (longest first; helipads are runways of heliports, e.g. le_ident 'H1'):
//   { le_ident, he_ident, le_lat, le_lon, he_lat, he_lon, heading_deg, length_m, width_m, surface }
//   le_* is the low end, he_* the high end; le/he coordinates are the thresholds, or null when
//   OurAirports does not have them (small fields); heading_deg is the true heading from the low
//   end to the high end (from the designator when nothing better is known), or null.

const D2R = Math.PI / 180;
const R_MEAN = 6371008.8;
const DATA_URL = new URL('../data/airports.json.gz', import.meta.url);

let list = null; // airport objects
let byIdent = null; // ident -> airport; also IATA -> airport (large first) for get()
let keys = null; // normalised search text per airport
let loading = null;

/** Upper case without accents, for matching ('Zürich' -> 'ZURICH'). */
function norm(s) {
  return String(s || '').normalize('NFD').replace(/[̀-ͯ]/g, '').toUpperCase();
}

async function gunzipJson(resp) {
  const buf = new Uint8Array(await resp.arrayBuffer());
  // a server may already have decoded it (Content-Encoding: gzip)
  if (buf[0] !== 0x1f || buf[1] !== 0x8b) return JSON.parse(new TextDecoder().decode(buf));
  if (typeof DecompressionStream !== 'function') {
    throw new Error('this browser cannot read gzip data (DecompressionStream); use a current Chrome, Edge, Firefox or Safari');
  }
  const stream = new Blob([buf]).stream().pipeThrough(new DecompressionStream('gzip'));
  return JSON.parse(await new Response(stream).text());
}

function unpack(doc) {
  const A = doc.airport;
  const R = doc.runway;
  const ai = (k) => A.indexOf(k);
  const iRwy = ai('runways');
  const iType = ai('type');
  const out = new Array(doc.rows.length);
  for (let j = 0; j < doc.rows.length; j++) {
    const row = doc.rows[j];
    const a = {};
    for (let k = 0; k < A.length; k++) a[A[k]] = row[k];
    a.type = doc.types[row[iType]] || 'small_airport';
    a.runways = (row[iRwy] || []).map((rw) => {
      const r = {};
      for (let k = 0; k < R.length; k++) r[R[k]] = rw[k];
      return r;
    });
    out[j] = a;
  }
  return out;
}

/** Load the database (once; later calls return the same promise). Resolves to the count. */
export function load() {
  if (!loading) {
    loading = (async () => {
      const resp = await fetch(DATA_URL);
      if (!resp.ok) throw new Error(`airports: ${DATA_URL.pathname} not found (HTTP ${resp.status}); run tools/build_airports.py`);
      const doc = await gunzipJson(resp);
      if (doc.format !== 'azos-airports-1') throw new Error('airports: unknown data format ' + doc.format);
      list = unpack(doc);
      byIdent = new Map();
      keys = new Array(list.length);
      for (let i = 0; i < list.length; i++) {
        const a = list[i];
        byIdent.set(a.ident.toUpperCase(), a);
        keys[i] = ' ' + norm([a.ident, a.iata, a.name, a.municipality].filter(Boolean).join(' ')).replace(/[^A-Z0-9]+/g, ' ') + ' ';
      }
      for (const a of list) {
        // list is sorted large first, so the first airport with an IATA code keeps it
        if (a.iata && !byIdent.has(a.iata.toUpperCase())) byIdent.set(a.iata.toUpperCase(), a);
      }
      return list.length;
    })();
    loading.catch(() => {
      loading = null; // allow a retry
    });
  }
  return loading;
}

/** True once load() has finished. */
export function isLoaded() {
  return list !== null;
}

/** Number of airports (0 before load). */
export function count() {
  return list ? list.length : 0;
}

/** Airport by ident (ICAO or local code) or IATA code, case-insensitive; null if unknown. */
export function get(ident) {
  if (!byIdent || !ident) return null;
  return byIdent.get(String(ident).trim().toUpperCase()) || null;
}

const TYPE_RANK = { large_airport: 0, medium_airport: 1, heliport: 2, small_airport: 3 };

/**
 * Airports matching a query: ICAO or IATA code, or words of the name or city ('heathrow',
 * 'paris charles', 'KSEA', 'SEA'). Exact codes first, then code prefixes, then name and city
 * matches, larger airports first. Empty before load().
 */
export function search(query, limit = 20) {
  if (!list) return [];
  const q = norm(query).replace(/[^A-Z0-9]+/g, ' ').trim();
  if (!q) return [];
  const words = q.split(' ');
  const scored = [];
  for (let i = 0; i < list.length; i++) {
    const a = list[i];
    const id = a.ident.toUpperCase();
    const iata = a.iata ? a.iata.toUpperCase() : '';
    let s;
    if (words.length === 1 && id === q) s = 0;
    else if (words.length === 1 && iata === q) s = 1;
    else if (words.length === 1 && q.length >= 2 && id.startsWith(q)) s = 3;
    else {
      const k = keys[i];
      let all = true;
      let prefix = true;
      for (const w of words) {
        const p = k.indexOf(' ' + w);
        if (p < 0) {
          if (k.indexOf(w) < 0) {
            all = false;
            break;
          }
          prefix = false;
        }
      }
      if (!all) continue;
      s = prefix ? 4 : 6;
    }
    scored.push([s * 10 + TYPE_RANK[a.type], i]);
  }
  scored.sort((x, y) => x[0] - y[0] || (list[x[1]].name < list[y[1]].name ? -1 : 1));
  return scored.slice(0, Math.max(0, limit)).map((x) => list[x[1]]);
}

function distBrg(lat1, lon1, lat2, lon2) {
  const p1 = lat1 * D2R;
  const p2 = lat2 * D2R;
  const dl = (lon2 - lon1) * D2R;
  const h = Math.sin((p2 - p1) / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
  const dist = 2 * R_MEAN * Math.asin(Math.min(1, Math.sqrt(h)));
  const brg = Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl));
  return { dist, brg: ((brg / D2R) + 360) % 360 };
}

/**
 * The n airports closest to a point, closest first. Each result is the airport's fields plus
 * dist_m (great-circle distance, m) and brg_deg (initial true bearing from the point, deg).
 * filter(airport) -> bool optionally restricts the candidates (e.g. no heliports).
 */
export function nearest(lat, lon, n = 5, filter = null) {
  if (!list || !Number.isFinite(lat) || !Number.isFinite(lon)) return [];
  n = Math.max(0, Math.floor(n));
  const cl = Math.cos(lat * D2R);
  // cheap planar distance to pick candidates, exact distance for the result
  const best = [];
  let worst = Infinity;
  for (const a of list) {
    if (filter && !filter(a)) continue;
    let dl = Math.abs(a.lon - lon);
    if (dl > 180) dl = 360 - dl;
    const dx = dl * cl;
    const dy = a.lat - lat;
    const d2 = dx * dx + dy * dy;
    if (best.length >= n * 4 + 8 && d2 >= worst) continue;
    best.push([d2, a]);
    if (best.length > n * 8 + 16) {
      best.sort((x, y) => x[0] - y[0]);
      best.length = n * 4 + 8;
      worst = best[best.length - 1][0];
    }
  }
  return best
    .map(([, a]) => {
      const { dist, brg } = distBrg(lat, lon, a.lat, a.lon);
      return { ...a, dist_m: dist, brg_deg: brg };
    })
    .sort((x, y) => x.dist_m - y.dist_m)
    .slice(0, n);
}

/**
 * Places at an airport where an origin can be put: the airport reference point, then each
 * runway threshold (both ends, heading along the runway from that end) or helipad.
 * Each: { label, lat, lon, heading_deg (or null) }.
 */
export function spots(a) {
  if (!a) return [];
  const out = [{ label: 'Airport reference point', lat: a.lat, lon: a.lon, heading_deg: null }];
  for (const r of a.runways || []) {
    const hdg = Number.isFinite(r.heading_deg) ? r.heading_deg : null;
    const pad = a.type === 'heliport' || /^H\d*$/i.test(r.le_ident || '');
    if (Number.isFinite(r.le_lat) && Number.isFinite(r.le_lon)) {
      out.push({
        label: pad ? `Helipad ${r.le_ident || ''}`.trim() : `Runway ${r.le_ident} threshold`,
        lat: r.le_lat, lon: r.le_lon, heading_deg: hdg,
      });
    }
    if (!pad && Number.isFinite(r.he_lat) && Number.isFinite(r.he_lon)) {
      out.push({
        label: `Runway ${r.he_ident} threshold`, lat: r.he_lat, lon: r.he_lon,
        heading_deg: hdg === null ? null : (hdg + 180) % 360,
      });
    }
  }
  return out;
}

/** Short human-readable kind: 'large airport', 'heliport', ... */
export function typeLabel(a) {
  return a ? a.type.replace('_', ' ') : '';
}
