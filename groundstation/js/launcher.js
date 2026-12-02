// AZOS launcher (launcher.html): the window the Start-menu entry opens. It shows what runs (the
// simulator and its port, the game controller, the Unreal IG, the location) and starts the rest:
// the Unreal IG on the chosen monitor, the telemetry window, the ground station pages, a new start
// location; it keeps the app settings and quits AZOS. HOW TO FLY is the first flight in five steps
// (js/guide.js), open until it is closed once; after a crash a card says what happened and offers
// to fly again (status.crash). Every action is a simulator command
// (docs/icd/ground-station-protocol.md, "AZOS app"): ui open, ig start, ig stop, app set, app quit,
// geo origin, start.
//
// Served by an older simulator without the app host (no status.app) the window buttons open
// ordinary browser windows and FLY IN UNREAL is unavailable.

import { Store } from './store.js';
import { Net } from './net.js';
import { h, setText, setClass, isNum, storageGet, storageSet } from './util.js';
import * as airports from './airports.js';
import { sharedElevation } from './world/elevation.js';
import { seaFloor } from './world/terrarium.js';
import * as WC from './world/world_config.js';
import { followApp, inApp, APP_CLOSE_MS } from './app_window.js';
import { howToFly } from './guide.js';
import { crashInfo } from './advice.js';

const L = Object.freeze({
  QUIT_ARM_MS: 4000, // QUIT AZOS: a second click within this time quits
  GOOGLE_ARM_MS: 6000, // GOOGLE 3D: a second click within this time chooses the billed scenery
  TILES_POLL_MS: 30000, // Google tile count refresh while the settings are shown
  QUIT_CLOSE_MS: 4000, // after app quit the window closes even if the quit message was missed
  TILE_URL: 'https://tile.openstreetmap.org/{z}/{x}/{y}.png',
  ATTRIB_HTML: '© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a> contributors',
  TILE_PX: 256,
  TILE_CACHE: 200,
  ZOOM_MIN: 3,
  ZOOM_MAX: 17,
  ZOOM_START: 12,
  DRAG_PX: 4,
  MON_MAP_PAD: 8, // px round the monitor schematic
  STORE_KEY: 'azos.launcher',
  HOW_KEY: 'azos.launcher.how', // false once HOW TO FLY was closed by hand
  // pages for a simulator without the app host (opened as ordinary windows)
  FALLBACK_URLS: { telemetry: 'telemetry.html', groundstation: './', mission: './?tab=mis&view=off', scenarios: './?tab=scn&view=off' },
});
const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;

const store = new Store();
const net = new Net(store);
followApp(store);

const $ = (id) => document.getElementById(id);
const st = { sim: $('st-sim'), pad: $('st-pad'), ig: $('st-ig'), geo: $('st-geo'), msg: $('st-msg') };
let status = null;
const app = () => (status && status.app) || null;
const send = (cmd) => net.send(cmd);

/** Set an element's content from [text, class] pieces. */
function show(el, parts) {
  el.replaceChildren(...parts.map((p) => (Array.isArray(p) ? h('span', { class: p[1] }, p[0]) : document.createTextNode(p))));
}

const monName = (n) => `monitor ${n}`;
const WORLD_LABEL = { cesium: 'free Cesium world', google: 'Google 3D world (billed)', flat: 'flat world' };

// ------------------------------------------------------------------------------------ buttons

function big(label, sub, onclick, cls = '') {
  const s = h('small', null, sub);
  const b = h('button', { class: 'big ' + cls, onclick }, h('span', null, label), s);
  b.sub = s;
  b.label = b.firstChild;
  return b;
}

function openPage(page) {
  if (app()) send(`ui open ${page}`);
  else window.open(L.FALLBACK_URLS[page], '_blank');
}

const B = {
  fly: big('FLY IN UNREAL', 'Unreal on the chosen monitor', () => send('ig start'), 'primary'),
  how: big('HOW TO FLY', 'The first flight in five steps', () => {
    togglePanel('how');
    storageSet(L.HOW_KEY, !panels.how.hidden); // stays as it was left
  }),
  tel: big('TELEMETRY', 'Flight data, map, lanes', () => openPage('telemetry')),
  gs: big('GROUND STATION', 'Everything, with the 3D view', () => openPage('groundstation')),
  mis: big('MISSION & OBSTACLES', 'Plan a route, place obstacles', () => openPage('mission')),
  scn: big('SCENARIOS', 'Failures, weather, training', () => openPage('scenarios')),
  loc: big('CHANGE LOCATION', 'An airport or a point on the map', () => togglePanel('loc')),
  set: big('SETTINGS', 'Monitors, sound, scenery', () => togglePanel('set')),
  quit: big('QUIT AZOS', 'Stop Unreal and the simulator', () => quit(), 'danger'),
};
$('l-buttons').append(...Object.values(B));

const panels = { how: $('p-how'), loc: $('p-loc'), set: $('p-set') };
function togglePanel(id) {
  for (const k in panels) {
    const open = k === id ? panels[k].hidden : false;
    panels[k].hidden = !open;
    B[k].classList.toggle('open', open);
  }
  if (panels[id] && !panels[id].hidden) requestAnimationFrame(() => panels[id].scrollIntoView({ behavior: 'smooth', block: 'start' }));
  if (id === 'set' && !panels.set.hidden) refreshTiles();
  if (id === 'loc' && !panels.loc.hidden) {
    airports.load().catch(() => {});
    miniMap.centreOn(status && status.geo);
    requestAnimationFrame(() => miniMap.draw());
  }
}

let quitArmed = 0;
function quit() {
  const now = performance.now();
  if (now - quitArmed > L.QUIT_ARM_MS) {
    quitArmed = now;
    B.quit.classList.add('armed');
    setText(B.quit.label, 'CLICK AGAIN TO QUIT');
    setTimeout(() => {
      if (performance.now() - quitArmed >= L.QUIT_ARM_MS) disarmQuit();
    }, L.QUIT_ARM_MS + 50);
    return;
  }
  disarmQuit();
  if (!app()) {
    setText(st.msg, 'This simulator has no app host: stop it in its console window (Ctrl+C).');
    return;
  }
  send('app quit');
  if (inApp()) setTimeout(() => window.close(), L.QUIT_CLOSE_MS + APP_CLOSE_MS);
}
function disarmQuit() {
  quitArmed = 0;
  B.quit.classList.remove('armed');
  setText(B.quit.label, 'QUIT AZOS');
}

// ------------------------------------------------------------------------------------ status

net.on('state', (s) => {
  setClass($('l-dot'), 'dot' + (s === 'open' ? ' ok' : s === 'closed' ? ' bad' : ''));
  setText($('l-conn'), s === 'open' ? `CONNECTED ${location.host}` : s === 'closed' ? 'NO SIMULATOR - RETRYING' : 'CONNECTING');
  if (s === 'closed') {
    show(st.sim, [['not running', 'bad'], ' (start AZOS from the Start menu)']);
  }
});

store.on('status', (s) => {
  status = s;
  const a = app();
  // simulator
  const run = s.paused ? ['paused', 'warn'] : ['running', 'ok'];
  if (a) {
    show(st.sim, [run, ` · port ${a.port} · ${a.by_app ? 'started by AZOS' : 'started by hand'}`]);
  } else {
    show(st.sim, [run, ` · ${location.host} · `, ['no app host (an older simulator)', 'warn']]);
  }
  // controller
  const p = s.pad || {};
  if (!p.enabled) show(st.pad, [['not read by the simulator', 'dim'], ' (--no-pad: the ground station reads it)']);
  else if (p.connected) show(st.pad, [['connected', 'ok'], ` · ${[p.kind, p.name].filter(Boolean).join(' ') || 'game controller'}`]);
  else show(st.pad, [['none', 'warn'], ' · plug in a game controller (or fly with the keyboard in the ground station)']);
  // Unreal
  const ig = s.ig || {};
  const pr = (a && a.ig_proc) || {};
  const fps = isNum(Number(ig.fps)) && Number(ig.fps) > 0 ? ` · ${Math.round(ig.fps)} fps` : '';
  if (pr.running) {
    const where = `${monName(pr.monitor)}, ${WORLD_LABEL[pr.world] || pr.world}${pr.editor ? ', editor' : ''}`;
    if (ig.connected) show(st.ig, [['flying', 'ok'], `${fps} · ${where}`]);
    else show(st.ig, [['starting', 'warn'], ` on ${where}…`]);
  } else if (ig.connected) {
    show(st.ig, [['connected', 'ok'], `${fps} · started by hand (${ig.addr || ''})`]);
  } else if (ig.enabled) {
    show(st.ig, [['waiting', 'warn'], ` for an IG at ${ig.addr || '?'}`]);
  } else {
    show(st.ig, [['not running', 'dim']]);
  }
  stopIg.hidden = !pr.running;
  st.ig.append(stopIg);
  // location
  const g = s.geo;
  if (g && isNum(g.lat) && isNum(g.lon)) {
    show(st.geo, [String(g.name || 'origin'), ['  ' + `${g.lat.toFixed(4)}, ${g.lon.toFixed(4)}` + (isNum(g.elev) ? `, ${Math.round(g.elev)} m` : ''), 'dim']]);
  }
  setText(st.msg, (a && a.msg) || '');
  // buttons
  B.fly.disabled = !a;
  const set = (a && a.settings) || {};
  if (!a) {
    setText(B.fly.sub, 'needs a newer simulator (or run ig\\unreal\\run_ig.bat)');
  } else if (pr.running || ig.connected) {
    B.fly.classList.add('on');
    setText(B.fly.label, 'UNREAL RUNNING');
    setText(B.fly.sub, pr.running ? `on ${monName(pr.monitor)}` : 'an IG started by hand is connected');
  } else {
    B.fly.classList.remove('on');
    setText(B.fly.label, 'FLY IN UNREAL');
    setText(B.fly.sub, `on ${monName(a.unreal_monitor)}, ${WORLD_LABEL[set.scenery] || 'free Cesium world'}`);
  }
  if (a) setText(B.tel.sub, `Flight data, map, lanes · ${monName(a.windows_monitor)}`);
  setText(B.quit.sub, a && !a.by_app ? 'Stop Unreal; the simulator (started by hand) keeps running' : 'Stop Unreal and the simulator');
  renderSettings();
  renderCrash(s);
});

// ------------------------------------------------------------------------------------ crash

const crashEl = $('p-crash');
let crashSig = '';
/** After a crash: what happened and the ways to fly again (the commands are the simulator's). */
function renderCrash(s) {
  const c = crashInfo(s);
  const sig = JSON.stringify(c);
  if (sig === crashSig) return;
  crashSig = sig;
  crashEl.hidden = !c;
  if (!c) {
    crashEl.replaceChildren();
    return;
  }
  const choice = (label, hint, onclick, cls) => h('button', { class: 'btn ' + cls, onclick }, label, h('small', null, hint));
  crashEl.replaceChildren(
    h('div', { class: 't' }, c.title),
    h('div', { class: 'r' }, c.text),
    h('div', { class: 'l-line' },
      ...c.again.map((a) => choice(String(a.label), String(a.hint || ''), () => send(String(a.cmd)), 'go')),
      choice('CHANGE LOCATION', 'another airport or a point on the map', () => {
        if (panels.loc.hidden) togglePanel('loc');
      }, '')));
}

// ------------------------------------------------------------------------------------ how to fly

function buildHow() {
  panels.how.append(
    h('h2', null, 'HOW TO FLY'),
    h('div', { class: 'hint lead' }, 'Your first flight, with the controller. FLY IN UNREAL opens the flying view (the scenery loads first). ' +
      'You start on the ground: on a helipad, else at the end of the longest runway, facing along it.'),
    howToFly());
  if (storageGet(L.HOW_KEY, true) !== false) {
    panels.how.hidden = false; // open until it is closed once
    B.how.classList.add('open');
  }
}

const stopIg = h('button', { class: 'btn warn', style: 'margin-left:10px;padding:2px 8px', hidden: true, onclick: () => send('ig stop'), title: 'Stop the Unreal IG AZOS started' }, 'STOP UNREAL');

// ------------------------------------------------------------------------------------ settings

const S = {};
function buildSettings() {
  const p = panels.set;
  S.map = h('div', { class: 'mon-map' });
  S.ue = h('select', { onchange: () => send(`app set unreal_monitor ${S.ue.value}`) });
  S.tm = h('select', { onchange: () => send(`app set telemetry_monitor ${S.tm.value}`) });
  S.sndOn = h('button', { class: 'btn', onclick: () => send('app set sound on') }, 'ON');
  S.sndOff = h('button', { class: 'btn', onclick: () => send('app set sound off') }, 'OFF');
  S.cesium = h('button', { class: 'btn', onclick: () => send('app set scenery cesium'), title: 'Cesium World Terrain and imagery: free' }, 'FREE CESIUM');
  S.google = h('button', { class: 'btn', onclick: () => chooseGoogle(), title: 'Google Photorealistic 3D Tiles: billed per request beyond the free tier' }, 'GOOGLE 3D');
  S.tiles = h('div', { class: 'hint' }, '');
  S.googleMsg = h('div', { class: 'hint' }, '');
  p.append(
    h('h2', null, 'SETTINGS'),
    h('h3', null, 'MONITORS'),
    S.map,
    h('div', { class: 'l-line' }, h('label', null, 'UNREAL ON'), S.ue, h('label', null, 'TELEMETRY ON'), S.tm),
    h('div', { class: 'hint' }, 'The telemetry, ground station, mission and scenario windows open on the telemetry monitor. ' +
      'A new monitor choice for Unreal applies the next time it starts.'),
    h('h3', null, 'UNREAL'),
    h('div', { class: 'l-line' }, h('label', null, 'SOUND'), h('span', { class: 'seg' }, S.sndOn, S.sndOff)),
    h('div', { class: 'l-line' }, h('label', null, 'SCENERY'), h('span', { class: 'seg' }, S.cesium, S.google)),
    S.googleMsg,
    S.tiles);
}

let googleArmed = 0;
function chooseGoogle() {
  const set = (app() && app().settings) || {};
  if (set.scenery === 'google') return;
  const now = performance.now();
  if (now - googleArmed > L.GOOGLE_ARM_MS) {
    googleArmed = now;
    setText(S.googleMsg, 'Google 3D tiles are billed per request beyond the free tier and need your key in local_config.json. Click GOOGLE 3D again to use them.');
    setClass(S.googleMsg, 'hint warn');
    return;
  }
  googleArmed = 0;
  setText(S.googleMsg, '');
  send('app set scenery google');
}

async function refreshTiles() {
  if (panels.set.hidden) return;
  try {
    const r = await fetch('/api/google-tiles', { cache: 'no-store' });
    const j = await r.json();
    if (!r.ok || j.error) throw new Error(j.error || `HTTP ${r.status}`);
    const cap = j.monthlyCap === 0 ? 'Google 3D off (cap 0)' : `of ${j.monthlyCap}`;
    const day = j.dailyCap ? `, today ${j.day} of ${j.dailyCap}` : '';
    setText(S.tiles, `Google 3D tile requests this month (${j.utcMonth} UTC): ${j.month} ${cap}${day}. At the cap the IG and the ground station stop asking.`);
    setClass(S.tiles, 'hint' + (j.monthlyCap && j.month >= j.monthlyCap ? ' bad' : ''));
  } catch (err) {
    setText(S.tiles, `Google 3D tile count not available (${(err && err.message) || err}).`);
    setClass(S.tiles, 'hint');
  }
}
setInterval(refreshTiles, L.TILES_POLL_MS);

let monSig = '';
function renderSettings() {
  const a = app();
  if (!a || !S.map) return;
  const set = a.settings || {};
  const mons = Array.isArray(a.monitors) ? a.monitors : [];
  const sig = JSON.stringify([mons, a.unreal_monitor, a.windows_monitor, set]);
  S.sndOn.classList.toggle('on', set.sound !== false);
  S.sndOff.classList.toggle('on', set.sound === false);
  S.cesium.classList.toggle('on', set.scenery !== 'google');
  S.google.classList.toggle('on', set.scenery === 'google');
  if (sig === monSig) return;
  monSig = sig;
  const opts = (sel, auto, val) => {
    sel.replaceChildren(h('option', { value: '0' }, auto),
      ...mons.map((m) => h('option', { value: String(m.n) }, `${m.n}: ${m.w} x ${m.h}${m.primary ? ' (main)' : ''}`)));
    sel.value = String(val || 0);
  };
  opts(S.ue, 'AUTO (the main monitor)', set.unreal_monitor);
  opts(S.tm, 'AUTO (another monitor)', set.telemetry_monitor);
  // schematic: the monitors as Windows arranges them
  S.map.textContent = '';
  if (!mons.length) {
    S.map.append(h('div', { class: 'hint', style: 'padding:8px' }, 'No monitor list from the simulator.'));
    return;
  }
  const x0 = Math.min(...mons.map((m) => m.x));
  const y0 = Math.min(...mons.map((m) => m.y));
  const x1 = Math.max(...mons.map((m) => m.x + m.w));
  const y1 = Math.max(...mons.map((m) => m.y + m.h));
  const W = S.map.clientWidth || 760;
  const H = S.map.clientHeight || 170;
  const k = Math.min((W - 2 * L.MON_MAP_PAD) / (x1 - x0), (H - 2 * L.MON_MAP_PAD) / (y1 - y0));
  const ox = (W - k * (x1 - x0)) / 2;
  const oy = (H - k * (y1 - y0)) / 2;
  for (const m of mons) {
    const tags = [];
    if (m.n === a.unreal_monitor) tags.push(h('span', { class: 'tag ue' }, 'UNREAL'));
    if (m.n === a.windows_monitor) tags.push(h('span', { class: 'tag tm' }, 'TELEMETRY'));
    S.map.append(h('div', {
      class: 'mon' + (m.primary ? ' primary' : ''),
      style: `left:${ox + k * (m.x - x0) + 1}px;top:${oy + k * (m.y - y0) + 1}px;width:${k * m.w - 2}px;height:${k * m.h - 2}px`,
      title: `Monitor ${m.n}: ${m.w} x ${m.h} at ${m.x}, ${m.y}${m.primary ? ' (main)' : ''}`,
    }, String(m.n), h('small', null, `${m.w}x${m.h}`), ...tags));
  }
}

// ------------------------------------------------------------------------------------ location

/** Elevation above MSL at a point: the elevation tiles (sea rule as the ground station), else the
    airport's published elevation, else 0. */
async function elevationAt(lat, lon, fallback) {
  try {
    const raw = await sharedElevation().height(lat, lon, WC.ORIGIN_ELEVATION_ZOOM);
    if (Number.isFinite(raw)) return { elev: Math.max(raw, seaFloor(raw)), known: true };
  } catch {
    /* no elevation data: fall back */
  }
  return { elev: Number.isFinite(fallback) ? fallback : 0, known: false };
}

const LOC = {};
function buildLocation() {
  const p = panels.loc;
  LOC.q = h('input', { type: 'search', placeholder: 'airport: ICAO, IATA, name or city', spellcheck: 'false', 'aria-label': 'Find an airport' });
  LOC.res = h('div', { class: 'loc-results', role: 'listbox' });
  LOC.spot = h('select', { disabled: true, 'aria-label': 'Where at the airport' });
  LOC.goAp = h('button', { class: 'btn go', disabled: true, onclick: () => startAtAirport() }, 'START AT');
  LOC.apMsg = h('div', { class: 'hint' }, 'Find an airport, choose a runway end or helipad, START AT puts the aircraft there on the ground.');
  LOC.rotor = h('input', { type: 'checkbox', checked: storageGet(L.STORE_KEY, {}).rotor !== false, onchange: () => storageSet(L.STORE_KEY, { rotor: LOC.rotor.checked }) });
  LOC.hdg = h('input', { type: 'number', min: 0, max: 359, step: 1, value: 0, title: 'Heading on the ground at the map point, deg true' });
  LOC.goPt = h('button', { class: 'btn go', disabled: true, onclick: () => startAtPoint() }, 'START AT MAP POINT');
  LOC.ptMsg = h('div', { class: 'hint' }, 'Click the map to choose a point; drag to pan, wheel to zoom.');
  const canvas = h('canvas');
  const zoom = h('div', { class: 'zoom' },
    h('button', { class: 'btn', onclick: () => miniMap.zoom(1) }, '+'),
    h('button', { class: 'btn', onclick: () => miniMap.zoom(-1) }, '−'));
  const attrib = h('div', { class: 'attrib' });
  attrib.innerHTML = L.ATTRIB_HTML;
  p.append(
    h('h2', null, 'CHANGE LOCATION'),
    h('div', { class: 'l-line' }, h('div', { class: 'loc-search' }, LOC.q, LOC.res)),
    h('div', { class: 'l-line' }, h('label', null, 'WHERE'), LOC.spot, LOC.goAp),
    LOC.apMsg,
    h('h3', null, 'OR A POINT ON THE MAP'),
    h('div', { class: 'loc-map' }, canvas, zoom, attrib),
    h('div', { class: 'l-line' }, h('label', null, 'HEADING'), LOC.hdg, h('span', { class: 'hint' }, 'deg'), LOC.goPt),
    LOC.ptMsg,
    h('div', { class: 'l-line' }, h('label', null, 'ROTOR'), h('label', { style: 'min-width:0;color:var(--text)' }, LOC.rotor, ' turning at the start (off: engines off)')));
  miniMap = new MiniMap(canvas, (lat, lon) => {
    LOC.pt = { lat, lon };
    LOC.goPt.disabled = false;
    setText(LOC.ptMsg, `Map point ${lat.toFixed(5)}, ${lon.toFixed(5)}`);
  });
  wireSearch();
}

let found = [];
let sel = -1;
let airport = null;
let spots = [];
function wireSearch() {
  let timer = 0;
  const showResults = () => {
    LOC.res.replaceChildren(...found.map((a, i) => h('div', {
      class: 'loc-res' + (i === sel ? ' sel' : ''), role: 'option',
      onmousedown: (e) => { e.preventDefault(); pick(a); },
    }, h('b', null, a.ident + (a.iata ? ' ' + a.iata : '')), `${a.name}${a.municipality ? ', ' + a.municipality : ''} (${airports.typeLabel(a)})`)));
    LOC.res.classList.toggle('open', found.length > 0 && document.activeElement === LOC.q);
  };
  const search = async () => {
    const text = LOC.q.value.trim();
    if (!text) {
      found = [];
      showResults();
      return;
    }
    try {
      await airports.load();
    } catch (err) {
      setText(LOC.apMsg, `The airport list could not be loaded: ${(err && err.message) || err}`);
      return;
    }
    if (LOC.q.value.trim() !== text) return;
    found = airports.search(text, WC.SEARCH_RESULTS);
    sel = found.length ? 0 : -1;
    if (!found.length) setText(LOC.apMsg, 'No airport matches.');
    showResults();
  };
  LOC.q.addEventListener('input', () => {
    clearTimeout(timer);
    timer = setTimeout(search, WC.SEARCH_DEBOUNCE_MS);
  });
  LOC.q.addEventListener('focus', showResults);
  LOC.q.addEventListener('blur', () => LOC.res.classList.remove('open'));
  LOC.q.addEventListener('keydown', (e) => {
    if ((e.key === 'ArrowDown' || e.key === 'ArrowUp') && found.length) {
      sel = (sel + (e.key === 'ArrowDown' ? 1 : found.length - 1)) % found.length;
      showResults();
      e.preventDefault();
    } else if (e.key === 'Enter' && sel >= 0 && found[sel]) {
      pick(found[sel]);
    } else if (e.key === 'Escape') {
      LOC.res.classList.remove('open');
    }
  });
}

function pick(a) {
  airport = a;
  spots = airports.spots(a);
  LOC.q.value = `${a.ident} ${a.name}`;
  found = [];
  LOC.res.classList.remove('open');
  LOC.spot.replaceChildren(...spots.map((s, i) => h('option', { value: String(i) },
    s.label + (Number.isFinite(s.heading_deg) ? ` (${String(Math.round(s.heading_deg) % 360).padStart(3, '0')}°)` : ''))));
  const first = spots.findIndex((s) => /^(Runway|Helipad)/.test(s.label));
  LOC.spot.value = String(first >= 0 ? first : 0);
  LOC.spot.disabled = false;
  LOC.goAp.disabled = false;
  setText(LOC.apMsg, `${a.municipality || ''}${a.country ? ' ' + a.country : ''}, ${airports.typeLabel(a)}` +
    (Number.isFinite(a.elev_m) ? `, ${Math.round(a.elev_m)} m` : ''));
  miniMap.centreOn(a);
}

/** Short spot name: "RWY 16L", "H1" or "" (reference point). */
function spotTag(label) {
  const m = /^Runway (\S+)/.exec(label);
  if (m) return 'RWY ' + m[1];
  const p = /^Helipad\s*(\S*)/.exec(label);
  if (p) return p[1] || 'HELIPAD';
  return '';
}

/** Move the simulator there: geo origin (the simulator resets on the ground and loads a terrain
    grid for the place), then the start with the heading. */
async function startAt(lat, lon, name, hdg, fallbackElev, msgEl) {
  setText(msgEl, `Finding the ground elevation at ${name}…`);
  const { elev, known } = await elevationAt(lat, lon, fallbackElev);
  const clean = name.replace(/[^\w .-]/g, '').trim() || 'START';
  const ok = send(`geo origin ${lat.toFixed(7)} ${lon.toFixed(7)} ${elev.toFixed(1)} ${clean}`);
  if (!ok) {
    setText(msgEl, 'Not connected to the simulator.');
    return;
  }
  const how = LOC.rotor.checked ? 'ground_run' : 'ground';
  send(`start ${how}${Number.isFinite(hdg) ? ` hdg=${hdg.toFixed(1)}` : ''}`);
  setText(msgEl, `Starting at ${clean}, ${Math.round(elev)} m${known ? '' : ' (no elevation data: published or 0 m)'}` +
    `${Number.isFinite(hdg) ? `, heading ${Math.round(hdg)}°` : ''}. The Unreal IG and the windows follow.`);
}

function startAtAirport() {
  if (!airport) return;
  const s = spots[Number(LOC.spot.value)] || spots[0];
  const tag = spotTag(s.label);
  void startAt(s.lat, s.lon, airport.ident + (tag ? ' ' + tag : ''), s.heading_deg, airport.elev_m, LOC.apMsg);
}

function startAtPoint() {
  if (!LOC.pt) return;
  const hdg = Number(LOC.hdg.value);
  void startAt(LOC.pt.lat, LOC.pt.lon, `PT ${LOC.pt.lat.toFixed(4)} ${LOC.pt.lon.toFixed(4)}`,
    Number.isFinite(hdg) ? ((hdg % 360) + 360) % 360 : 0, undefined, LOC.ptMsg);
}

// ------------------------------------------------------------------------------------ mini map

function worldPx(lat, lon, z) {
  const s = L.TILE_PX * 2 ** z;
  const sl = Math.sin(Math.max(-85.05, Math.min(85.05, lat)) * D2R);
  return [((lon + 180) / 360) * s, (0.5 - Math.log((1 + sl) / (1 - sl)) / (4 * Math.PI)) * s];
}

function fromWorldPx(x, y, z) {
  const s = L.TILE_PX * 2 ** z;
  const n = Math.PI - (2 * Math.PI * y) / s;
  return [R2D * Math.atan(Math.sinh(n)), (x / s) * 360 - 180];
}

/** A small slippy map (OpenStreetMap tiles): drag pans, the wheel zooms, a click picks a point. */
class MiniMap {
  constructor(canvas, onPick) {
    this.c = canvas;
    this.onPick = onPick;
    this.view = { lat: 47.45, lon: -122.31, z: L.ZOOM_START };
    this.tiles = new Map();
    this.pt = null;
    let down = null;
    canvas.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      canvas.setPointerCapture(e.pointerId);
      down = { x: e.offsetX, y: e.offsetY, lat: this.view.lat, lon: this.view.lon, drag: false };
    });
    canvas.addEventListener('pointermove', (e) => {
      if (!down) return;
      const dx = e.offsetX - down.x;
      const dy = e.offsetY - down.y;
      if (!down.drag && Math.hypot(dx, dy) < L.DRAG_PX) return;
      down.drag = true;
      const [cx, cy] = worldPx(down.lat, down.lon, this.view.z);
      [this.view.lat, this.view.lon] = fromWorldPx(cx - dx, cy - dy, this.view.z);
      this.draw();
    });
    canvas.addEventListener('pointerup', (e) => {
      if (!down) return;
      const drag = down.drag;
      down = null;
      if (drag) return;
      const [lat, lon] = this.fromScreen(e.offsetX, e.offsetY);
      this.pt = { lat, lon };
      this.onPick(lat, lon);
      this.draw();
    });
    canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      this.zoom(e.deltaY < 0 ? 1 : -1);
    }, { passive: false });
    new ResizeObserver(() => this.draw()).observe(canvas);
  }

  centreOn(p) {
    if (!p || !isNum(p.lat) || !isNum(p.lon)) return;
    this.view.lat = p.lat;
    this.view.lon = p.lon;
    this.draw();
  }

  zoom(dz) {
    this.view.z = Math.max(L.ZOOM_MIN, Math.min(L.ZOOM_MAX, this.view.z + dz));
    this.draw();
  }

  fromScreen(sx, sy) {
    const [cx, cy] = worldPx(this.view.lat, this.view.lon, this.view.z);
    return fromWorldPx(cx + sx - this.w / 2, cy + sy - this.h / 2, this.view.z);
  }

  toScreen(lat, lon) {
    const [cx, cy] = worldPx(this.view.lat, this.view.lon, this.view.z);
    const [x, y] = worldPx(lat, lon, this.view.z);
    return [x - cx + this.w / 2, y - cy + this.h / 2];
  }

  tile(z, x, y) {
    const key = `${z}/${x}/${y}`;
    let t = this.tiles.get(key);
    if (t) return t;
    const img = new Image();
    t = { img, ok: false };
    img.onload = () => {
      t.ok = true;
      this.draw();
    };
    img.src = L.TILE_URL.replace('{z}', z).replace('{x}', x).replace('{y}', y);
    this.tiles.set(key, t);
    while (this.tiles.size > L.TILE_CACHE) this.tiles.delete(this.tiles.keys().next().value);
    return t;
  }

  draw() {
    const c = this.c;
    const dpr = window.devicePixelRatio || 1;
    this.w = c.clientWidth;
    this.h = c.clientHeight;
    if (this.w < 10 || this.h < 10) return;
    if (c.width !== Math.round(this.w * dpr) || c.height !== Math.round(this.h * dpr)) {
      c.width = Math.round(this.w * dpr);
      c.height = Math.round(this.h * dpr);
    }
    const ctx = c.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#0b1218';
    ctx.fillRect(0, 0, this.w, this.h);
    const z = this.view.z;
    const n = 2 ** z;
    const [cx, cy] = worldPx(this.view.lat, this.view.lon, z);
    const x0 = Math.floor((cx - this.w / 2) / L.TILE_PX);
    const x1 = Math.floor((cx + this.w / 2) / L.TILE_PX);
    const y0 = Math.max(0, Math.floor((cy - this.h / 2) / L.TILE_PX));
    const y1 = Math.min(n - 1, Math.floor((cy + this.h / 2) / L.TILE_PX));
    for (let ty = y0; ty <= y1; ty++) {
      for (let tx = x0; tx <= x1; tx++) {
        const t = this.tile(z, ((tx % n) + n) % n, ty);
        if (t.ok) ctx.drawImage(t.img, Math.round(tx * L.TILE_PX - cx + this.w / 2), Math.round(ty * L.TILE_PX - cy + this.h / 2));
      }
    }
    const g = status && status.geo;
    if (g && isNum(g.lat) && isNum(g.lon)) {
      const [x, y] = this.toScreen(g.lat, g.lon);
      ctx.strokeStyle = '#3ad7f5';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(x, y, 7, 0, Math.PI * 2);
      ctx.stroke();
    }
    if (this.pt) {
      const [x, y] = this.toScreen(this.pt.lat, this.pt.lon);
      ctx.strokeStyle = '#000';
      ctx.lineWidth = 5;
      ctx.beginPath();
      ctx.moveTo(x - 9, y);
      ctx.lineTo(x + 9, y);
      ctx.moveTo(x, y - 9);
      ctx.lineTo(x, y + 9);
      ctx.stroke();
      ctx.strokeStyle = '#3ee45e';
      ctx.lineWidth = 2.5;
      ctx.stroke();
    }
  }
}

let miniMap = null;
buildSettings();
buildLocation();
buildHow();
net.connect();

window.azosLauncher = { store, net, panels, miniMap }; // for tests and debugging
