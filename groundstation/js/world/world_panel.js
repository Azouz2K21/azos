// WORLD card (WEATHER / SIM tab): the world shown (SATELLITE, GOOGLE 3D, PROCEDURAL), the Google
// Map Tiles API key, the Google tile requests counted against their caps (tile_budget.js), and
// the origin: pick an airport (ICAO, IATA, name or city), then its
// reference point, a runway threshold or a helipad. SET ORIGIN sends "geo origin <lat> <lon>
// <elev> <name>" (the simulator resets on the ground there and loads a terrain grid made for that
// spot) and, with ALIGN, "start ground hdg=<runway heading>".
//
// It also keeps the ground station's geo-reference on the simulator's: status.geo moves it.

import { h, setText } from '../util.js';
import * as geo from '../geo.js';
import * as airports from '../airports.js';
import * as settings from './world_settings.js';
import * as budget from './tile_budget.js';
import { sharedElevation } from './elevation.js';
import { seaFloor } from './terrarium.js';
import * as C from './world_config.js';

const PANEL_CSS = `
.geo-card { position: relative; }
.geo-card .geo-results { position: absolute; left: 6px; right: 6px; z-index: 20; display: none; max-height: 210px;
  overflow: auto; background: var(--panel2, #0e161e); border: 1px solid var(--line2, #2a3b49); border-radius: 3px; }
.geo-card .geo-results.open { display: block; }
.geo-card .geo-res { padding: 3px 6px; cursor: pointer; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
.geo-card .geo-res:hover, .geo-card .geo-res.sel { background: rgba(58, 215, 245, .14); }
.geo-card .geo-res b { color: var(--white, #f1f5f7); font-family: var(--mono, monospace); margin-right: 6px; }
.geo-card .geo-now { font-family: var(--mono, monospace); color: var(--white, #f1f5f7); font-size: 11px; }
.geo-card .geo-st { font-size: 11px; margin: 2px 0; }
.geo-card .geo-st.warn { color: var(--amber, #ffb526); }
.geo-card .geo-st.error { color: var(--red, #ff4040); }
.geo-card .geo-tiles.error { color: var(--red, #ff4040); }
`;

const sameOrigin = (a, b) => Math.abs(a.lat - b.lat) < C.ORIGIN_EPS_DEG && Math.abs(a.lon - b.lon) < C.ORIGIN_EPS_DEG &&
  Math.abs((a.elev || 0) - (b.elev || 0)) < C.ORIGIN_EPS_M && (a.name || '') === (b.name || '');

/** Elevation above MSL for an origin at (lat, lon): the elevation data (sea rule as in
    tools/build_terrain.py), else the airport's published elevation, else 0. */
async function originElevation(lat, lon, fallback) {
  const raw = await sharedElevation().height(lat, lon, C.ORIGIN_ELEVATION_ZOOM);
  if (Number.isFinite(raw)) return Math.max(raw, seaFloor(raw));
  settings.report('origin', 'warn', 'No elevation data for the origin: the airport\'s published elevation is used');
  return Number.isFinite(fallback) ? fallback : 0;
}

/** Short spot name for the origin label: "RWY 16L", "H1" or "" (reference point). */
function spotTag(label) {
  const m = /^Runway (\S+)/.exec(label);
  if (m) return 'RWY ' + m[1];
  const p = /^Helipad\s*(\S*)/.exec(label);
  if (p) return p[1] || 'HELIPAD';
  return '';
}

/**
 * Build the card. send(cmd) sends a simulator command (returns false when not connected);
 * onReset() is told when the simulator resets on the ground (the collective goes down).
 */
export function worldCard({ store, send, onReset }) {
  if (!document.getElementById('geo-panel-css')) {
    const st = document.createElement('style');
    st.id = 'geo-panel-css';
    st.textContent = PANEL_CSS;
    document.head.append(st);
  }
  const row = (label, ...kids) => h('div', { class: 'row' }, label ? h('label', null, label) : null, ...kids);

  // world mode
  const modeSeg = h('div', { class: 'seg' });
  const modeBtns = {};
  for (const m of C.WORLD_MODES) {
    modeBtns[m] = h('button', { class: 'btn sm', onclick: () => settings.setMode(m) }, C.WORLD_LABELS[m]);
    modeSeg.append(modeBtns[m]);
  }

  // Google key
  const keyIn = h('input', {
    type: 'password', placeholder: 'Google Map Tiles API key', autocomplete: 'off', spellcheck: 'false',
    style: 'width:150px', 'aria-label': 'Google Map Tiles API key',
  });
  const keyHint = h('span', { class: 'hint' }, '');
  const saveKey = () => {
    if (!keyIn.value.trim()) return;
    settings.setBrowserKey(keyIn.value);
    keyIn.value = '';
  };
  keyIn.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') saveKey();
  });

  // origin picker
  const q = h('input', { type: 'search', placeholder: 'ICAO, IATA, name or city', style: 'width:180px', 'aria-label': 'Find an airport' });
  const results = h('div', { class: 'geo-results', role: 'listbox' });
  const spotSel = h('select', { style: 'max-width:190px', disabled: true, 'aria-label': 'Spot' });
  const align = h('input', { type: 'checkbox', checked: true, title: 'Point the aircraft along the runway' });
  const setBtn = h('button', { class: 'btn on', disabled: true }, 'SET ORIGIN');
  const picked = h('span', { class: 'hint' }, '');
  const nowEl = h('div', { class: 'geo-now' }, '');
  const tilesEl = h('div', { class: 'geo-now geo-tiles' }, '');
  const tilesNote = h('div', { class: 'geo-st' }, '');
  const stEl = h('div', null);
  let found = [];
  let sel = -1;
  let airport = null;
  let spots = [];
  let timer = 0;
  let simGeo = null;

  const showResults = () => {
    results.replaceChildren(...found.map((a, i) => {
      const r = h('div', { class: 'geo-res' + (i === sel ? ' sel' : ''), role: 'option', onmousedown: (e) => { e.preventDefault(); pick(a); } },
        h('b', null, a.ident + (a.iata ? ' ' + a.iata : '')), `${a.name}${a.municipality ? ', ' + a.municipality : ''} (${airports.typeLabel(a)})`);
      return r;
    }));
    results.classList.toggle('open', found.length > 0 && document.activeElement === q);
  };

  const doSearch = async () => {
    const text = q.value.trim();
    if (!text) {
      found = [];
      showResults();
      return;
    }
    try {
      await airports.load();
    } catch (err) {
      settings.report('origin', 'error', `Airport list could not be loaded: ${(err && err.message) || err}`);
      return;
    }
    settings.report('origin', null);
    if (q.value.trim() !== text) return;
    found = airports.search(text, C.SEARCH_RESULTS);
    sel = found.length ? 0 : -1;
    showResults();
    if (!found.length) setText(picked, 'no airport matches');
  };

  q.addEventListener('input', () => {
    clearTimeout(timer);
    timer = setTimeout(doSearch, C.SEARCH_DEBOUNCE_MS);
  });
  q.addEventListener('focus', () => {
    airports.load().catch(() => {});
    showResults();
  });
  q.addEventListener('blur', () => results.classList.remove('open'));
  q.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      if (!found.length) return;
      sel = (sel + (e.key === 'ArrowDown' ? 1 : found.length - 1)) % found.length;
      showResults();
      e.preventDefault();
    } else if (e.key === 'Enter' && sel >= 0 && found[sel]) {
      pick(found[sel]);
    } else if (e.key === 'Escape') {
      results.classList.remove('open');
    }
  });

  function pick(a) {
    airport = a;
    spots = airports.spots(a);
    q.value = `${a.ident} ${a.name}`;
    found = [];
    results.classList.remove('open');
    spotSel.replaceChildren(...spots.map((s, i) => h('option', { value: String(i) },
      s.label + (Number.isFinite(s.heading_deg) ? ` (${String(Math.round(s.heading_deg) % 360).padStart(3, '0')}°)` : ''))));
    // a runway threshold by default for airports, a helipad for heliports
    const first = spots.findIndex((s) => /^(Runway|Helipad)/.test(s.label));
    spotSel.value = String(first >= 0 ? first : 0);
    spotSel.disabled = false;
    setBtn.disabled = false;
    setText(picked, `${a.municipality || ''}${a.country ? ' ' + a.country : ''}, ${airports.typeLabel(a)}` +
      (Number.isFinite(a.elev_m) ? `, ${Math.round(a.elev_m)} m` : ''));
  }

  async function setOrigin() {
    if (!airport) return;
    const s = spots[Number(spotSel.value)] || spots[0];
    setBtn.disabled = true;
    try {
      const elev = await originElevation(s.lat, s.lon, airport.elev_m);
      const tag = spotTag(s.label);
      const name = (airport.ident + (tag ? ' ' + tag : '')).replace(/[^\w .-]/g, '');
      const o = { lat: s.lat, lon: s.lon, elev: Math.round(elev * 10) / 10, name };
      const ok = send(`geo origin ${o.lat.toFixed(7)} ${o.lon.toFixed(7)} ${o.elev.toFixed(1)} ${name}`);
      geo.setOrigin(o);
      if (ok) {
        if (onReset) onReset();
        if (align.checked && Number.isFinite(s.heading_deg)) send(`start ground hdg=${s.heading_deg.toFixed(1)}`);
        settings.report('origin', null);
      } else {
        settings.report('origin', 'warn', 'Not connected to the simulator: the origin is set in the ground station only');
      }
    } finally {
      setBtn.disabled = false;
    }
  }
  setBtn.addEventListener('click', setOrigin);

  // the simulator's origin wins: follow status.geo
  store.on('status', (st) => {
    const g = st && st.geo;
    if (!g || !Number.isFinite(g.lat) || !Number.isFinite(g.lon)) return;
    simGeo = g;
    const o = { lat: g.lat, lon: g.lon, elev: Number.isFinite(g.elev) ? g.elev : 0, name: g.name || '' };
    if (!sameOrigin(o, geo.getOrigin())) geo.setOrigin(o);
    else geo.confirmOrigin();
    renderNow();
  });
  geo.onOrigin(() => renderNow());

  function renderNow() {
    const o = geo.getOrigin();
    const src = geo.originSource();
    if (!src) {
      setText(nowEl, '---  waiting for the simulator');
      return;
    }
    const terr = simGeo && sameOrigin(simGeo, o) ? (simGeo.terrain ? ', sim terrain' : ', sim flat') : '';
    const was = src === 'saved' ? ', last seen here: waiting for the simulator' : '';
    setText(nowEl, `${o.name || 'origin'}  ${o.lat.toFixed(5)} ${o.lon.toFixed(5)}  ${Math.round(o.elev)} m${terr}${was}`);
  }

  function renderSettings() {
    const mode = settings.getMode();
    for (const m in modeBtns) modeBtns[m].classList.toggle('on', m === mode);
    const k = settings.keyInfo();
    setText(keyHint, k.has ? `key ${k.masked} (${k.source})` : `no key (${k.note})`);
  }

  function renderTiles() {
    const s = budget.state();
    const of = (n, cap) => (cap === null ? `${n}, no limit` : `${n} / ${cap}`);
    setText(tilesEl, `month ${of(s.month, s.monthlyCap)} · today ${of(s.day, s.dailyCap)} (UTC)`);
    tilesEl.title = `Google Map Tiles requests in ${s.utcMonth} and on ${s.utcDay} (UTC), against the caps in local_config.json`;
    tilesEl.classList.toggle('error', !!s.reached);
    let note = '';
    let level = 'info';
    if (s.source === 'starting') note = 'reading the counter';
    else if (s.source === 'local') {
      note = `Counted in this browser only: the simulator's counter is unavailable (${s.why})`;
      level = 'warn';
    } else note = 'one counter with the Unreal IG (simulator)';
    if (s.reached) {
      note = budget.message() || note;
      level = 'error';
    } else if (s.capNote) {
      note += `; ${s.capNote}`;
      level = 'warn';
    }
    setText(tilesNote, note);
    tilesNote.className = 'geo-st ' + level;
  }

  function renderStatus(list) {
    // the budget's message is on the TILES row
    stEl.replaceChildren(...list.filter((m) => m.source !== 'budget').map((m) => h('div', { class: 'geo-st ' + m.level }, m.text)));
  }

  settings.onMode(renderSettings);
  settings.onStatus(renderStatus);
  budget.onChange(renderTiles);
  budget.ready().then(renderTiles);
  renderTiles();
  renderSettings();
  renderNow();
  renderStatus(settings.getStatus());

  return h('div', { class: 'card geo-card' }, h('h3', null, 'World'),
    row('WORLD', modeSeg),
    row('KEY', keyIn, h('button', { class: 'btn sm', onclick: saveKey }, 'SAVE'),
      h('button', { class: 'btn sm', onclick: () => settings.setBrowserKey(''), title: 'Forget the key typed in this browser' }, 'CLEAR')),
    row('', keyHint),
    row('TILES', tilesEl),
    row('', tilesNote),
    row('AIRPORT', q),
    results,
    row('SPOT', spotSel),
    row('', h('label', { style: 'min-width:0' }, align, ' ALIGN WITH RUNWAY'), setBtn),
    row('', picked),
    row('NOW', nowEl),
    stEl);
}
