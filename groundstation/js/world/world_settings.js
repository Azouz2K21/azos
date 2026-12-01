// Real-world settings and status: the selected world (SATELLITE, GOOGLE 3D, PROCEDURAL), the
// Google Map Tiles API key, and the status messages of the world modules (shown on the 3D view
// and on the WORLD card).
//
// The key: a key typed in the ground station is kept in this browser's localStorage and wins;
// otherwise the gitignored groundstation/local_config.json {"googleMapTilesKey": "..."} is read
// once at start-up. A missing file, invalid JSON, an empty string or the placeholder mean "no
// key". The key is never logged or shown: only its last KEY_SHOWN_CHARS characters.
//
// The same file holds the caps of Google tile requests (tile_budget.js): the simulator's shared
// counter reads them itself; localCaps() is for counting in this browser when it is unavailable.

import { storageGet, storageSet } from '../util.js';
import * as C from './world_config.js';

const modeListeners = new Set();
const statusListeners = new Set();
const status = new Map(); // source -> { level: 'info' | 'warn' | 'error', text }

let fileKey = null;
let fileNote = 'not read yet';
let filePromise = null;
let fileCaps = { monthly: C.GOOGLE_TILES_MONTHLY_CAP_DEFAULT, daily: null, note: '' };

function validKey(k) {
  if (typeof k !== 'string') return null;
  const t = k.trim();
  return t && t !== C.KEY_PLACEHOLDER ? t : null;
}

/** The selected world mode. */
export function getMode() {
  const m = storageGet(C.LS_WORLD, C.DEFAULT_WORLD);
  return C.WORLD_MODES.includes(m) ? m : C.DEFAULT_WORLD;
}

/** Select a world mode (stored in this browser); listeners are told. */
export function setMode(m) {
  if (!C.WORLD_MODES.includes(m)) {
    report('settings', 'warn', `Unknown world "${m}" ignored`);
    return;
  }
  storageSet(C.LS_WORLD, m);
  for (const f of modeListeners) f(m);
}

export function onMode(f) {
  modeListeners.add(f);
  return () => modeListeners.delete(f);
}

/** Read groundstation/local_config.json once (no cache). Resolves when done; never throws. */
export function loadLocalConfig() {
  if (filePromise) return filePromise;
  filePromise = (async () => {
    let r;
    try {
      r = await fetch(C.LOCAL_CONFIG_URL, { cache: 'no-store' });
    } catch (err) {
      fileNote = 'local_config.json could not be read';
      console.warn(`world: ${C.LOCAL_CONFIG_URL} could not be read (${(err && err.message) || err}); no key from it`);
      return;
    }
    if (!r.ok) {
      fileNote = r.status === 404 ? 'no local_config.json' : `local_config.json: HTTP ${r.status}`;
      if (r.status !== 404) console.warn(`world: ${C.LOCAL_CONFIG_URL}: HTTP ${r.status}; no key from it`);
      return;
    }
    let doc;
    try {
      doc = await r.json();
    } catch {
      fileNote = 'local_config.json is not valid JSON';
      console.warn(`world: ${C.LOCAL_CONFIG_URL} is not valid JSON; ignored`);
      report('key', 'warn', 'local_config.json is not valid JSON: ignored');
      return;
    }
    fileKey = doc && typeof doc === 'object' ? validKey(doc[C.LOCAL_CONFIG_KEY_FIELD]) : null;
    fileNote = fileKey ? 'local_config.json' : 'no key in local_config.json';
    fileCaps = parseCaps(doc);
  })();
  filePromise.then(() => {
    for (const f of modeListeners) f(getMode());
  });
  return filePromise;
}

/** A cap field: absent -> dflt; a whole number >= 0 -> it; anything else -> dflt and a note. */
function capField(doc, field, dflt, notes) {
  if (!doc || typeof doc !== 'object' || !(field in doc)) return dflt;
  const v = doc[field];
  if (Number.isInteger(v) && v >= 0) return v;
  notes.push(`${field} must be a whole number >= 0`);
  return dflt;
}

function parseCaps(doc) {
  const notes = [];
  const monthly = capField(doc, C.LOCAL_CONFIG_MONTHLY_CAP_FIELD, C.GOOGLE_TILES_MONTHLY_CAP_DEFAULT, notes);
  const daily = capField(doc, C.LOCAL_CONFIG_DAILY_CAP_FIELD, null, notes);
  return { monthly, daily, note: notes.join('; ') };
}

/** Caps of Google tile requests in local_config.json: { monthly, daily (null: none), note }. */
export function localCaps() {
  return { ...fileCaps };
}

/** The key typed in this browser, or null. */
function browserKey() {
  return validKey(storageGet(C.LS_GOOGLE_KEY, null));
}

/** The Google Map Tiles API key to use (browser first, then the file), or null. */
export async function getGoogleKey() {
  await loadLocalConfig();
  return browserKey() || fileKey;
}

/** Where the key comes from, masked: { has, source, masked, note }. Never the key itself. */
export function keyInfo() {
  const b = browserKey();
  const k = b || fileKey;
  const masked = k ? '…' + k.slice(-C.KEY_SHOWN_CHARS) : '';
  return { has: !!k, source: b ? 'this browser' : fileKey ? 'local_config.json' : '', masked, note: fileNote };
}

/** Store a key typed in the ground station (this browser only); an empty value removes it. */
export function setBrowserKey(k) {
  const v = validKey(k);
  storageSet(C.LS_GOOGLE_KEY, v);
  for (const f of modeListeners) f(getMode());
}

/** Replace every occurrence of a key in a message with its masked form. */
export function scrubKey(text, key) {
  const s = String(text || '');
  if (!key) return s;
  return s.split(key).join('…' + key.slice(-C.KEY_SHOWN_CHARS)).split(encodeURIComponent(key)).join('…');
}

// ------------------------------------------------------------------------- status messages

/** Set (or clear, with level null) the status message of one source. */
export function report(source, level, text) {
  const old = status.get(source);
  if (!level) {
    if (!old) return;
    status.delete(source);
  } else {
    if (old && old.level === level && old.text === text) return;
    status.set(source, { level, text });
  }
  for (const f of statusListeners) f(getStatus());
}

/** Current messages, most severe first: [{ source, level, text }]. */
export function getStatus() {
  const rank = { error: 0, warn: 1, info: 2 };
  return [...status.entries()].map(([source, s]) => ({ source, ...s })).sort((a, b) => rank[a.level] - rank[b.level]);
}

export function onStatus(f) {
  statusListeners.add(f);
  return () => statusListeners.delete(f);
}
