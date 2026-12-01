// Airport database for missions (stub with a few real airports).
//
// API (kept by the full database that replaces this stub):
//   await load()                -> number of airports available
//   search(query, limit = 10)   -> records whose ICAO ident, IATA code, name or town match, best first
//   get(ident)                  -> the record with this ICAO ident (or IATA code), or null
//   nearest(lat, lon, n = 5)    -> the n records closest to a point, closest first
//
// Record: { ident, iata, name, type, lat, lon (deg, WGS84), elev_m (m above mean sea level),
//           municipality, country (ISO 3166-1 alpha-2),
//           runways: [{ le_ident, he_ident, le_lat, le_lon, he_lat, he_lon (deg),
//                       heading_deg (true course from the le end to the he end), length_m, width_m,
//                       surface }] }
//
// Data: OurAirports (https://ourairports.com/data/, public domain), airports.csv and runways.csv,
// open runways with both end positions; elevations converted from feet, headings computed from
// the runway end positions. For simulation only, not for navigation.

const RECORDS = Object.freeze([
  {"ident": "KSEA", "iata": "SEA", "name": "Seattle\u2013Tacoma International Airport", "type": "large_airport", "lat": 47.447943, "lon": -122.310276, "elev_m": 132.0, "municipality": "Seattle", "country": "US", runways: [
    {"le_ident": "16C", "he_ident": "34C", "le_lat": 47.463799, "le_lon": -122.310997, "he_lat": 47.438, "he_lon": -122.310997, "heading_deg": 180.0, "length_m": 2873, "width_m": 46, "surface": "PEM"},
    {"le_ident": "16L", "he_ident": "34R", "le_lat": 47.463799, "le_lon": -122.307999, "he_lat": 47.431198, "he_lon": -122.307999, "heading_deg": 180.0, "length_m": 3627, "width_m": 46, "surface": "PEM"},
    {"le_ident": "16R", "he_ident": "34L", "le_lat": 47.463799, "le_lon": -122.318001, "he_lat": 47.440498, "he_lon": -122.318001, "heading_deg": 180.0, "length_m": 2591, "width_m": 46, "surface": "PEM"},
  ]},
  {"ident": "KBFI", "iata": "BFI", "name": "King County International Airport - Boeing Field", "type": "medium_airport", "lat": 47.527042, "lon": -122.29995, "elev_m": 6.4, "municipality": "Seattle", "country": "US", runways: [
    {"le_ident": "14L", "he_ident": "32R", "le_lat": 47.538025, "le_lon": -122.30748, "he_lat": 47.5292, "he_lon": -122.30002, "heading_deg": 150.3, "length_m": 1131, "width_m": 30, "surface": "ASP"},
    {"le_ident": "14R", "he_ident": "32L", "le_lat": 47.540549, "le_lon": -122.311372, "he_lat": 47.516745, "he_lon": -122.291252, "heading_deg": 150.3, "length_m": 3050, "width_m": 61, "surface": "ASP"},
  ]},
  {"ident": "KPAE", "iata": "PAE", "name": "Seattle Paine Field International Airport", "type": "medium_airport", "lat": 47.9063, "lon": -122.281998, "elev_m": 184.7, "municipality": "Everett", "country": "US", runways: [
    {"le_ident": "16L", "he_ident": "34R", "le_lat": 47.906429, "le_lon": -122.271708, "he_lat": 47.898197, "he_lon": -122.271619, "heading_deg": 179.6, "length_m": 916, "width_m": 23, "surface": "ASP"},
    {"le_ident": "16R", "he_ident": "34L", "le_lat": 47.921343, "le_lon": -122.285874, "he_lat": 47.896643, "he_lon": -122.285324, "heading_deg": 179.1, "length_m": 2746, "width_m": 46, "surface": "ASP"},
  ]},
  {"ident": "KRNT", "iata": "RNT", "name": "Renton Municipal Airport", "type": "small_airport", "lat": 47.493099, "lon": -122.216003, "elev_m": 9.8, "municipality": "Renton", "country": "US", runways: [
    {"le_ident": "16", "he_ident": "34", "le_lat": 47.500482, "le_lon": -122.216878, "he_lat": 47.485796, "he_lon": -122.214651, "heading_deg": 174.1, "length_m": 1640, "width_m": 61, "surface": "ASPH-CONC-G"},
  ]},
  {"ident": "KPDX", "iata": "PDX", "name": "Portland International Airport", "type": "large_airport", "lat": 45.588699, "lon": -122.598, "elev_m": 9.4, "municipality": "Portland", "country": "US", runways: [
    {"le_ident": "10L", "he_ident": "28R", "le_lat": 45.596537, "le_lon": -122.600062, "he_lat": 45.583428, "he_lon": -122.566444, "heading_deg": 119.1, "length_m": 2995, "width_m": 46, "surface": "ASP"},
    {"le_ident": "10R", "he_ident": "28L", "le_lat": 45.595155, "le_lon": -122.62151, "he_lat": 45.580515, "he_lon": -122.583901, "heading_deg": 119.1, "length_m": 3353, "width_m": 46, "surface": "ASP"},
    {"le_ident": "3", "he_ident": "21", "le_lat": 45.582405, "le_lon": -122.616856, "he_lat": 45.594064, "he_lon": -122.600255, "heading_deg": 44.9, "length_m": 1829, "width_m": 46, "surface": "ASP"},
  ]},
  {"ident": "KTTD", "iata": "TTD", "name": "Portland Troutdale Airport", "type": "medium_airport", "lat": 45.5494, "lon": -122.401001, "elev_m": 11.9, "municipality": "Portland", "country": "US", runways: [
    {"le_ident": "07", "he_ident": "25", "le_lat": 45.549198, "le_lon": -122.412003, "he_lat": 45.54954, "he_lon": -122.390718, "heading_deg": 88.7, "length_m": 1646, "width_m": 46, "surface": "ASP"},
  ]},
  {"ident": "EGLL", "iata": "LHR", "name": "London Heathrow Airport", "type": "large_airport", "lat": 51.470748, "lon": -0.459909, "elev_m": 25.3, "municipality": "London", "country": "GB", runways: [
    {"le_ident": "09L", "he_ident": "27R", "le_lat": 51.47749, "le_lon": -0.489439, "he_lat": 51.477681, "he_lon": -0.433227, "heading_deg": 89.7, "length_m": 3901, "width_m": 50, "surface": "ASP"},
    {"le_ident": "09R", "he_ident": "27L", "le_lat": 51.46478, "le_lon": -0.486808, "he_lat": 51.464957, "he_lon": -0.434048, "heading_deg": 89.7, "length_m": 3658, "width_m": 50, "surface": "ASP"},
  ]},
  {"ident": "EGKK", "iata": "LGW", "name": "London Gatwick Airport", "type": "large_airport", "lat": 51.148744, "lon": -0.185739, "elev_m": 61.6, "municipality": "London", "country": "GB", runways: [
    {"le_ident": "08L", "he_ident": "26R", "le_lat": 51.146893, "le_lon": -0.212599, "he_lat": 51.151825, "he_lon": -0.176795, "heading_deg": 77.6, "length_m": 2561, "width_m": 45, "surface": "ASP"},
    {"le_ident": "08R", "he_ident": "26L", "le_lat": 51.145103, "le_lon": -0.212345, "he_lat": 51.151493, "he_lon": -0.165992, "heading_deg": 77.6, "length_m": 3317, "width_m": 45, "surface": "ASP"},
  ]},
  {"ident": "LFPG", "iata": "CDG", "name": "Charles de Gaulle International Airport", "type": "large_airport", "lat": 49.00896, "lon": 2.554117, "elev_m": 119.5, "municipality": "Paris (Roissy-en-France, Val-d'Oise)", "country": "FR", runways: [
    {"le_ident": "08H", "he_ident": "26H", "le_lat": 49.015769, "le_lon": 2.558572, "he_lat": 49.016089, "he_lon": 2.564603, "heading_deg": 85.4, "length_m": 440, "width_m": 30, "surface": "GRASS"},
    {"le_ident": "08L", "he_ident": "26R", "le_lat": 48.995701, "le_lon": 2.55274, "he_lat": 48.998798, "he_lon": 2.61018, "heading_deg": 85.3, "length_m": 4215, "width_m": 45, "surface": "ASP"},
    {"le_ident": "08R", "he_ident": "26L", "le_lat": 48.992901, "le_lon": 2.56566, "he_lat": 48.9949, "he_lon": 2.60243, "heading_deg": 85.2, "length_m": 2700, "width_m": 60, "surface": "CON"},
    {"le_ident": "09L", "he_ident": "27R", "le_lat": 49.0247, "le_lon": 2.52489, "he_lat": 49.026699, "he_lon": 2.56169, "heading_deg": 85.3, "length_m": 2700, "width_m": 60, "surface": "ASP"},
    {"le_ident": "09R", "he_ident": "27L", "le_lat": 49.020599, "le_lon": 2.51306, "he_lat": 49.023701, "he_lon": 2.57029, "heading_deg": 85.3, "length_m": 4200, "width_m": 45, "surface": "ASP"},
  ]},
  {"ident": "EHAM", "iata": "AMS", "name": "Amsterdam Airport Schiphol", "type": "large_airport", "lat": 52.308601, "lon": 4.76389, "elev_m": -3.4, "municipality": "Amsterdam", "country": "NL", runways: [
    {"le_ident": "04", "he_ident": "22", "le_lat": 52.3004, "le_lon": 4.78348, "he_lat": 52.313999, "he_lon": 4.80302, "heading_deg": 41.3, "length_m": 2020, "width_m": 45, "surface": "ASP"},
    {"le_ident": "06", "he_ident": "24", "le_lat": 52.287899, "le_lon": 4.73402, "he_lat": 52.3046, "he_lon": 4.77752, "heading_deg": 57.9, "length_m": 3439, "width_m": 45, "surface": "ASP"},
    {"le_ident": "09", "he_ident": "27", "le_lat": 52.316601, "le_lon": 4.74635, "he_lat": 52.318401, "he_lon": 4.79689, "heading_deg": 86.6, "length_m": 3453, "width_m": 45, "surface": "ASP"},
    {"le_ident": "18C", "he_ident": "36C", "le_lat": 52.331402, "le_lon": 4.74003, "he_lat": 52.3018, "he_lon": 4.7375, "heading_deg": 183.0, "length_m": 3300, "width_m": 45, "surface": "ASP"},
    {"le_ident": "18L", "he_ident": "36R", "le_lat": 52.321301, "le_lon": 4.77996, "he_lat": 52.290798, "he_lon": 4.77735, "heading_deg": 183.0, "length_m": 3400, "width_m": 45, "surface": "ASP"},
    {"le_ident": "18R", "he_ident": "36L", "le_lat": 52.362701, "le_lon": 4.71193, "he_lat": 52.328602, "he_lon": 4.70884, "heading_deg": 183.2, "length_m": 3800, "width_m": 60, "surface": "ASP"},
  ]},
  {"ident": "EDDF", "iata": "FRA", "name": "Frankfurt Main Airport", "type": "large_airport", "lat": 50.026706, "lon": 8.55835, "elev_m": 110.9, "municipality": "Frankfurt am Main", "country": "DE", runways: [
    {"le_ident": "07C", "he_ident": "25C", "le_lat": 50.0326, "le_lon": 8.53463, "he_lat": 50.045101, "he_lon": 8.58698, "heading_deg": 69.6, "length_m": 4000, "width_m": 60, "surface": "ASP"},
    {"le_ident": "07L", "he_ident": "25R", "le_lat": 50.037102, "le_lon": 8.49708, "he_lat": 50.045799, "he_lon": 8.53372, "heading_deg": 69.7, "length_m": 2800, "width_m": 45, "surface": "CON"},
    {"le_ident": "07R", "he_ident": "25L", "le_lat": 50.0275, "le_lon": 8.53417, "he_lat": 50.0401, "he_lon": 8.58653, "heading_deg": 69.4, "length_m": 4000, "width_m": 45, "surface": "CON"},
    {"le_ident": "18", "he_ident": "36", "le_lat": 50.034154, "le_lon": 8.525944, "he_lat": 49.998493, "he_lon": 8.526297, "heading_deg": 179.6, "length_m": 4000, "width_m": 45, "surface": "CON"},
  ]},
]);

const R_EARTH = 6371008.8; // mean Earth radius, m
const D2R = Math.PI / 180;

/** Copy of a record, so that callers cannot change the database. */
function copy(r) {
  return { ...r, runways: r.runways.map((w) => ({ ...w })) };
}

function dist(lat1, lon1, lat2, lon2) {
  const p1 = lat1 * D2R;
  const p2 = lat2 * D2R;
  const h = Math.sin((p2 - p1) / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(((lon2 - lon1) * D2R) / 2) ** 2;
  return 2 * R_EARTH * Math.asin(Math.min(1, Math.sqrt(h)));
}

/** Make the database ready (the full database fetches its data here). */
export async function load() {
  return RECORDS.length;
}

/** Airports matching a query, best first: exact ident or IATA, then prefixes, then any match. */
export function search(query, limit = 10) {
  const q = String(query || '').trim().toUpperCase();
  if (!q) return [];
  const scored = [];
  for (const r of RECORDS) {
    const name = r.name.toUpperCase();
    const town = String(r.municipality || '').toUpperCase();
    let s = 0;
    if (r.ident === q || r.iata === q) s = 4;
    else if (r.ident.startsWith(q) || (r.iata && r.iata.startsWith(q))) s = 3;
    else if (name.startsWith(q) || town.startsWith(q)) s = 2;
    else if (name.includes(q) || town.includes(q)) s = 1;
    if (s > 0) scored.push([s, r]);
  }
  scored.sort((a, b) => b[0] - a[0] || a[1].ident.localeCompare(b[1].ident));
  return scored.slice(0, Math.max(0, limit)).map(([, r]) => copy(r));
}

/** The airport with this ICAO ident (or IATA code), or null. */
export function get(ident) {
  const q = String(ident || '').trim().toUpperCase();
  const r = RECORDS.find((x) => x.ident === q) || RECORDS.find((x) => x.iata && x.iata === q);
  return r ? copy(r) : null;
}

/** The n airports closest to a point, closest first. */
export function nearest(lat, lon, n = 5) {
  if (!Number.isFinite(lat) || !Number.isFinite(lon)) return [];
  return RECORDS.map((r) => [dist(lat, lon, r.lat, r.lon), r])
    .sort((a, b) => a[0] - b[0])
    .slice(0, Math.max(0, n))
    .map(([, r]) => copy(r));
}

export default { load, search, get, nearest };
