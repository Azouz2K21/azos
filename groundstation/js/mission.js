// MISSION tab: plan a flight between two real airports, or two points picked on the map, upload
// the route to the flight computers, engage the flight-management system (FMS) and follow the
// mission; put obstacles in the way (obstacle_editor.js) for the FMS's planner to fly round.
//
// Steps: choose a departure and a destination (an airport, or a point with the DEP and DEST map
// tools), START AT the departure (an airport moves the simulator's origin there; both put the
// aircraft on the ground with the rotor turning), click the map to add waypoints, set the cruise
// altitude and speed, UPLOAD, ENGAGE. To an airport the final approach fix is put on the runway's
// centreline FAF_DIST_M before the landing point; a map point is landed on directly, on the
// ground under it. Commands follow docs/icd/ground-station-protocol.md (route ..., btn fms, env
// elev, geo origin, start, obs ...). The route is uploaded as WGS-84 positions (route addgeo), so
// its length is limited by the fuel, not by a local frame.
//
// Terrain check (before UPLOAD, docs/design/mission-planning.md): the simulator plans the route
// being entered from its own terrain grids (`route plan`): the minimum safe altitude of every
// en-route leg (the highest terrain within 8 km either side plus 300 m, 600 m over mountains), the
// climb-out and the descent against the terrain, and the performance from its helicopter model.
// A leg below its minimum is shown with the terrain and the altitude needed, with two one-click
// fixes: RAISE CRUISE (the whole route at the highest minimum) and STEP CLIMBS (waypoints added
// along the route, each leg at its own minimum). UPLOAD sends the minima with the route (`route
// terrain on`), and the flight computers refuse a route with a leg below its minimum. Where the
// grids do not hold the route's corridor, BUILD TERRAIN makes them (`terrain build`: the
// simulator runs tools/build_terrain.py in the background; free AWS Terrain Tiles, kept in the
// terrain folder, no network afterwards). TERRAIN CHECK OFF uploads without minima (low flights
// between obstacles).
// ENGAGE: why the FMS did not engage, or dropped out (status.mission.why, from the flight
// computers), with the remedy for the input in use; with the game controller read by the
// simulator, "route engage" puts its lever in the detent first, so one click is enough.

import { h, setText, setClass, isNum, storageGet, storageSet, CanvasBox, fmt } from './util.js';
import * as geo from './geo.js';
import * as airports from './airports.js';
import { ObstacleEditor } from './obstacle_editor.js';

// ---- Mission constants (one block) ----------------------------------------------------------------
const MIS = Object.freeze({
  TILE_URL: 'https://tile.openstreetmap.org/{z}/{x}/{y}.png', // OpenStreetMap standard tiles
  ATTRIB_HTML: '© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a> contributors',
  TILE_PX: 256, // tile size, px
  ZOOM_MIN: 3,
  ZOOM_MAX: 17,
  ZOOM_START: 11,
  TILE_CACHE: 300, // tiles kept in memory
  FAF_DIST_M: 3000, // final approach fix before the landing point on the runway centreline, m
  TD_FROM_THR_M: 150, // landing point beyond the runway threshold, m
  ROUTE_MAX: 16, // waypoints in a route (HAL_ROUTE_MAX)
  USER_MAX: 14, // waypoints the user can add (the fix and the landing point take two)
  LEG_MIN_M: 50, // shortest leg accepted by the FMS (FMS_LEG_MIN), m
  POS_MAX_M: 4000000, // farthest waypoint from the departure, and longest leg, the FMS accepts (FMS_POS_MAX), m
  FINAL_MIN_M: 500, // shortest leg to the landing point after a waypoint (FMS_FINAL_MIN), m
  LAT_MAX: 89, // positions are used within this latitude (GEO_LAT_MAX), deg
  ALT_MIN: 60, // cruise height above the departure, m
  ALT_MAX: 5000, // (the flight computers take altitudes up to 6000 m above mean sea level, FMS_ALT_MAX)
  ALT_DEFAULT: 300,
  SPD_MIN: 10, // cruise ground speed, m/s (FMS range 5..75)
  SPD_MAX: 75,
  SPD_DEFAULT: 50,
  FINAL_SPD: 30, // leg speed to the landing point (the FMS slows down on the approach), m/s
  EXTRA_S: 120, // take-off, climb-out, approach slow-down and landing hover in the time estimate, s
  DETENT: 0.5, // collective lever detent: the FMS drops out with the lever away from it
  ENGAGE_DELAY_MS: 250, // lever in the detent first, then the FMS button
  PICK_PX: 12, // click radius on a waypoint, px
  DRAG_PX: 4, // movement that turns a click into a drag, px
  TRAIL_MAX: 3000, // aircraft track points kept
  RECENTRE_M: 20000, // a new geo origin farther than this from the map centre brings the map there, m
  TRAIL_STEP_M: 20, // spacing of the track points, m
  REDRAW_MS: 200, // map refresh with the aircraft moving, ms
  STORE_KEY: 'azos.gs.mission',
  TERRAIN_DELAY_MS: 400, // the simulator is asked for a plan this long after the plan stops changing
  TERRAIN_PLACE_M: 50000, // the nearest airport is named when it is this close, m
  TERRAIN_ROUND_M: 10, // RAISE CRUISE and STEP CLIMBS round up to this, m
  STEP_LEG_M: 40000, // STEP CLIMBS: a leg longer than this is split (the corridor is 16 km wide), m
  STEP_FIT: 0.8, // STEP CLIMBS: a climb takes at most this part of its leg at the planned gradient
});

/** Why the FMS is not engaged (status.mission.why) and what to do, by input in use. */
const WHY_REMEDY = {
  coll: { pad: (k) => `Press ${k.tri} (collective to the hold detent), then ENGAGE`, kbd: () => 'Press C (collective to the hold detent), then ENGAGE' },
  cyclic: { pad: () => 'Let go of the left stick (cyclic centred), then ENGAGE', kbd: () => 'Let go of W A S D (cyclic centred), then ENGAGE' },
  pedals: { pad: () => 'Let go of the pedals (right stick X, L2 / R2), then ENGAGE', kbd: () => 'Let go of Q / E (pedals centred), then ENGAGE' },
  law: { pad: () => 'The FMS needs the NORMAL control law', kbd: () => 'The FMS needs the NORMAL control law' },
  nav: { pad: () => 'Wait for a valid velocity and attitude', kbd: () => 'Wait for a valid velocity and attitude' },
  route: { pad: () => 'UPLOAD a route (START AT the departure first)', kbd: () => 'UPLOAD a route (START AT the departure first)' },
};

const TYPES = [['flyby', 'FLY-BY'], ['flyover', 'FLY-OVER'], ['hover', 'HOVER']];
/** Map tools: [id, button, what a click or drag does]. */
const TOOLS = [
  ['wpt', 'WPT', 'click: add a waypoint; right-click one: delete it'],
  ['dep', 'DEP', 'click: departure point (START AT puts the aircraft there, on the ground)'],
  ['dest', 'DEST', 'click: destination point, landed on directly'],
  ['select', 'SELECT', 'click an obstacle: edit it; drag: move it; drag the round handle: turn it; Del: delete'],
  ['block', 'BLOCK', 'drag a rectangle: a block of the NEW height'],
  ['cyl', 'CYL', 'drag from the centre out: a cylinder'],
  ['wall', 'WALL', 'drag, or click the two ends: a wall'],
  ['channel', 'CHANNEL', 'drag, or click the two ends of the centreline: a channel (two walls, the gap between)'],
];
const EDIT_TOOLS = new Set(['select', 'block', 'cyl', 'wall', 'channel']);
const D2R = Math.PI / 180;
const R2D = 180 / Math.PI;
const PHASE_CLASS = {
  PREFLIGHT: 'c-white', TAKEOFF: 'c-cyan', CLIMB: 'c-cyan', CRUISE: 'c-green', DESCENT: 'c-cyan', APPROACH: 'c-cyan',
  LANDING: 'c-amber', LANDED: 'c-green', GO_AROUND: 'c-amber',
};

// ---- Web Mercator ---------------------------------------------------------------------------------
function worldPx(lat, lon, z) {
  const s = MIS.TILE_PX * 2 ** z;
  const sl = Math.sin(Math.max(-85.05, Math.min(85.05, lat)) * D2R);
  return [((lon + 180) / 360) * s, (0.5 - Math.log((1 + sl) / (1 - sl)) / (4 * Math.PI)) * s];
}

function fromWorldPx(x, y, z) {
  const s = MIS.TILE_PX * 2 ** z;
  const n = Math.PI - (2 * Math.PI * y) / s;
  return [R2D * Math.atan(Math.sinh(n)), (x / s) * 360 - 180];
}

/** Point at a distance (m) along a true course (deg) from a point, on the sphere. */
function destPoint(lat, lon, brgDeg, d) {
  const a = d / geo.R_MEAN;
  const p1 = lat * D2R;
  const b = brgDeg * D2R;
  const p2 = Math.asin(Math.sin(p1) * Math.cos(a) + Math.cos(p1) * Math.sin(a) * Math.cos(b));
  const l2 = lon * D2R + Math.atan2(Math.sin(b) * Math.sin(a) * Math.cos(p1), Math.cos(a) - Math.sin(p1) * Math.sin(p2));
  return { lat: p2 * R2D, lon: ((l2 * R2D + 540) % 360) - 180 };
}

const angDiff = (a, b) => Math.abs((((a - b) % 360) + 540) % 360 - 180);

/** Field elevation (m), 0 when the database does not know it. */
function elevOf(ap) {
  return isNum(ap.elev_m) ? ap.elev_m : 0;
}

function elevText(ap) {
  return isNum(ap.elev_m) ? `${Math.round(ap.elev_m)} m` : 'elevation unknown (0 m used)';
}

/** A departure or destination picked on the map (no runway, no elevation of its own). */
function mapPoint(ident, lat, lon) {
  return { pt: true, ident, name: `map point ${lat.toFixed(5)}, ${lon.toFixed(5)}`, lat, lon, runways: [] };
}

const isPoint = (ap) => !!(ap && ap.pt);

/** Latitude and longitude of an uploaded waypoint: as uploaded (WGS-84), or from its place in the
    simulator's frame for a simulator that does not report them. */
const wptGeo = (w) => (isNum(w.lat) && isNum(w.lon) ? { lat: w.lat, lon: w.lon } : geo.toGeo(w.n, w.e));

/** A runway whose two thresholds are known (helipads and some small fields have none). */
function hasEnds(r) {
  return isNum(r.le_lat) && isNum(r.le_lon) && isNum(r.he_lat) && isNum(r.he_lon) && !!r.le_ident && !!r.he_ident;
}

function fmtDur(s) {
  if (!isNum(s) || s < 0) return '---';
  const m = Math.floor(s / 60);
  return `${m}:${String(Math.round(s - m * 60)).padStart(2, '0')}`;
}

function card(title, ...kids) {
  return h('div', { class: 'card' }, h('h3', null, title), ...kids);
}

function field(kvEl, label, cls = '') {
  const v = h('span', { class: 'fv ' + cls }, '---');
  kvEl.append(h('span', { class: 'fk' }, label), v);
  return v;
}

export class MissionPanel {
  /** opts.view: the map and the mission progress only, to look at (the telemetry window): no
      planning, no obstacle editing, nothing sent to the simulator, nothing stored; the map follows
      the aircraft until it is dragged. */
  constructor(pane, store, net, input, opts = {}) {
    this.viewOnly = opts.view === true;
    this.store = store;
    this.net = net;
    this.input = input;
    this.visible = false;
    this.needDraw = true;
    this.lastDraw = 0;
    this.tiles = new Map();
    this.trail = [];
    this.follow = this.viewOnly;
    this.mis = null; // status.mission
    this.simPlan = null; // the simulator's plan of the route being entered (status.mission.plan)
    this.planState = ''; // '', 'start' (not at the departure), 'flight' (a mission is flown), 'checking', 'done'
    this.planToken = Math.floor(Math.random() * 1e9); // numbers of this page's plan requests
    this.planFix = ''; // 'steps': levels are set from the next plan
    this.jobKey = null; // the simulator's terrain build as last seen (run and state)
    this.terrainTimer = null;
    this.tool = 'wpt';
    this.ed = new ObstacleEditor(this);
    const saved = storageGet(MIS.STORE_KEY, {}) || {};
    this.terrainOn = saved.tc !== false; // UPLOAD sends the minimum safe altitudes
    this.plan = {
      dep: null,
      dest: null,
      rwy: typeof saved.rwy === 'string' ? saved.rwy : 'auto',
      alt: isNum(saved.alt) ? saved.alt : MIS.ALT_DEFAULT,
      spd: isNum(saved.spd) ? saved.spd : MIS.SPD_DEFAULT,
      type: 'flyby',
      wpts: Array.isArray(saved.wpts) ? saved.wpts.filter((w) => w && isNum(w.lat) && isNum(w.lon)).slice(0, MIS.USER_MAX) : [],
      fafAlt: isNum(saved.fafAlt) ? saved.fafAlt : null, // STEP CLIMBS: level of the final approach fix
    };
    this.view = { lat: geo.getOrigin().lat, lon: geo.getOrigin().lon, z: MIS.ZOOM_START };
    this._build(pane);
    store.on('status', (s) => this._status(s));
    geo.onOrigin(() => {
      this.trail = [];
      this.needDraw = true;
      this._updatePlan();
      // the origin moved elsewhere (a scenario's geo line, another client): show the new place
      const o = geo.getOrigin();
      if (geo.distanceBearing(this.view.lat, this.view.lon, o.lat, o.lon).dist > MIS.RECENTRE_M) {
        this.view.lat = o.lat;
        this.view.lon = o.lon;
        this.fitPending = true;
      }
    });
    const pt = (v) => v && isNum(v.lat) && isNum(v.lon);
    airports.load().then(() => {
      if (pt(saved.depPt)) this.setDeparturePoint(saved.depPt.lat, saved.depPt.lon);
      else if (saved.dep) this.setDeparture(saved.dep, false);
      if (pt(saved.destPt)) this.setDestinationPoint(saved.destPt.lat, saved.destPt.lon);
      else if (saved.dest) this.setDestination(saved.dest);
      if (!saved.dep && !saved.dest && !pt(saved.depPt) && !pt(saved.destPt)) this._updatePlan();
    });
    window.addEventListener('keydown', (e) => {
      if (this.viewOnly) return;
      if (this.visible && !e.ctrlKey && !e.metaKey && !e.altKey && this.ed.key(e)) e.preventDefault();
    });
  }

  // ------------------------------------------------------------------ layout

  _build(p) {
    const grid = h('div', { class: 'cards fill mis-grid' + (this.viewOnly ? ' mis-view' : '') });
    p.append(grid);

    // route planning
    const mkAp = (ph) => {
      const inp = h('input', { type: 'text', placeholder: ph, list: '', class: 'mis-ap', spellcheck: 'false' });
      const dl = h('datalist', { id: `mis-dl-${ph.replace(/\W/g, '')}` });
      inp.setAttribute('list', dl.id);
      inp.addEventListener('input', () => {
        dl.textContent = '';
        for (const r of airports.search(inp.value, 8)) dl.append(h('option', { value: r.ident }, `${r.iata || ''} ${r.name}`));
      });
      return { inp, dl };
    };
    const dep = mkAp('departure');
    const dest = mkAp('destination');
    dep.inp.addEventListener('change', () => this.setDeparture(dep.inp.value));
    dest.inp.addEventListener('change', () => this.setDestination(dest.inp.value));
    this.ui = { dep: dep.inp, dest: dest.inp };
    this.ui.depName = h('div', { class: 'hint mis-apname' });
    this.ui.destName = h('div', { class: 'hint mis-apname' });
    this.ui.rwy = h('select', { title: 'Landing runway (AUTO: the one best aligned with the arrival)' });
    this.ui.rwy.addEventListener('change', () => {
      this.plan.rwy = this.ui.rwy.value;
      this._updatePlan();
    });
    const num = (v, min, max, step, title) => h('input', { type: 'number', value: v, min, max, step, title });
    this.ui.alt = num(this.plan.alt, MIS.ALT_MIN, MIS.ALT_MAX, 10, 'Cruise height above the departure, m');
    this.ui.spd = num(this.plan.spd, MIS.SPD_MIN, MIS.SPD_MAX, 5, 'Cruise ground speed, m/s');
    this.ui.alt.addEventListener('input', () => {
      this._clearSteps(false); // a cruise set by hand: the step levels are made again from it
      this._updatePlan();
    });
    this.ui.spd.addEventListener('input', () => this._updatePlan());
    this.ui.type = h('div', { class: 'seg' });
    this.ui.typeBtns = {};
    for (const [v, l] of TYPES) {
      const b = h('button', { class: 'btn sm', onclick: () => this._setType(v), title: 'Type of the next waypoint you click' }, l);
      this.ui.typeBtns[v] = b;
      this.ui.type.append(b);
    }
    this._setType('flyby');
    this.ui.wlist = h('div', { class: 'mis-wlist' });
    this.ui.preview = h('div', { class: 'code mis-preview' });
    this.ui.planMsg = h('div', { class: 'hint' });
    this.ui.start = h('button', { class: 'btn warn', onclick: () => this.startAtDeparture(), title: 'Move the simulator origin to the departure and put the aircraft there, rotor turning' }, 'START AT DEP');
    this.ui.upload = h('button', { class: 'btn', onclick: () => this.upload(), title: 'Send the route to the three flight computers' }, 'UPLOAD');
    this.ui.engage = h('button', { class: 'btn', onclick: () => this.engage(), title: 'Collective to the detent, then the FMS button' }, 'ENGAGE');
    this.ui.why = h('div', { class: 'hint mis-why' });
    this.ui.simTerrain = h('div', { class: 'hint mis-simterrain' });
    this.ui.terrain = h('div', { class: 'hint mis-terrain' });
    this.ui.raise = h('button', { class: 'btn sm warn', onclick: () => this.raiseCruise(), title: 'The whole route at the highest minimum safe altitude' }, 'RAISE CRUISE');
    this.ui.steps = h('button', { class: 'btn sm warn', onclick: () => this.stepClimbs(), title: 'Waypoints are added along the route and each leg is flown at its own minimum safe altitude: high only where the ground is' }, 'STEP CLIMBS');
    this.ui.build = h('button', { class: 'btn sm warn', onclick: () => this.buildTerrain(), title: 'The simulator downloads the elevation of the route corridor (free AWS Terrain Tiles) into its terrain folder and makes its grids; no network is needed afterwards' }, 'BUILD TERRAIN');
    this.ui.tcheck = h('button', { class: 'btn sm', onclick: () => this._setTerrainOn(!this.terrainOn), title: 'ON: the route is uploaded with the minimum safe altitude of every leg and the flight computers refuse a leg below its minimum. OFF: no minima (low flights between obstacles)' }, 'TERRAIN CHECK');
    this.ui.perf = h('div', { class: 'hint mis-terrain mis-perf' });
    this.ui.spdOk = h('button', { class: 'btn sm warn', onclick: () => this.setSpeedOk(), title: 'The fastest cruise the power allows on this route' }, 'SET SPEED');
    this.ui.fuel = h('div', { class: 'hint mis-terrain mis-perf' });
    this.ui.job = h('div', { class: 'hint mis-terrain mis-job' });
    for (const b of [this.ui.raise, this.ui.steps, this.ui.build, this.ui.spdOk]) b.hidden = true;
    const row = (label, ...els) => h('div', { class: 'row' }, h('label', null, label), ...els);
    grid.append(card('Mission plan',
      row('FROM', dep.inp, dep.dl, this.ui.depName),
      row('TO', dest.inp, dest.dl, this.ui.destName),
      row('RUNWAY', this.ui.rwy, h('label', null, 'CRUISE'), this.ui.alt, h('span', { class: 'hint' }, 'm'), this.ui.spd, h('span', { class: 'hint' }, 'm/s')),
      row('CLICK', this.ui.type, h('button', { class: 'btn sm', onclick: () => this.clearWaypoints() }, 'CLEAR')),
      this.ui.wlist,
      this.ui.preview,
      h('div', { class: 'row' }, this.ui.start, this.ui.upload, this.ui.engage),
      this.ui.why,
      h('div', { class: 'row mis-terrain-row' }, this.ui.terrain, h('div', { class: 'mis-fix' }, this.ui.raise, this.ui.steps, this.ui.build, this.ui.tcheck)),
      this.ui.job,
      h('div', { class: 'row mis-terrain-row' }, this.ui.perf, this.ui.spdOk),
      this.ui.fuel,
      this.ui.simTerrain,
      this.ui.planMsg));

    // map
    this.ui.canvas = h('canvas', { class: 'mis-canvas' });
    this.box = new CanvasBox(this.ui.canvas);
    this.ui.followBtn = h('button', { class: 'btn sm', onclick: () => this._setFollow(!this.follow), title: 'Keep the aircraft in the middle of the map' }, 'FOLLOW');
    this.ui.tools = {};
    const tools = h('div', { class: 'mis-tools seg' });
    for (const [id, label, tip] of TOOLS) {
      const b = h('button', { class: 'btn sm', onclick: () => this.setTool(id), title: tip }, label);
      if (EDIT_TOOLS.has(id) && id !== 'select') b.classList.add('mis-obstool');
      this.ui.tools[id] = b;
      tools.append(b);
    }
    this.ui.mapTitle = h('h3', null, '');
    const mapHost = h('div', { class: 'mis-map' }, this.ui.canvas, tools,
      h('div', { class: 'mis-attrib' }),
      h('div', { class: 'mis-mapbtns' },
        h('button', { class: 'btn sm', onclick: () => this.fit(), title: 'Show the whole route' }, 'FIT'),
        this.ui.followBtn,
        h('button', { class: 'btn sm', onclick: () => this._zoom(1) }, '+'),
        h('button', { class: 'btn sm', onclick: () => this._zoom(-1) }, '−')));
    mapHost.querySelector('.mis-attrib').innerHTML = MIS.ATTRIB_HTML;
    const mapCard = h('div', { class: 'card mis-mapcard' }, this.ui.mapTitle, mapHost);
    grid.append(mapCard);
    this._mapEvents(this.ui.canvas);

    // progress
    const kv = h('div', { class: 'kv two' });
    this.ui.p = {
      phase: field(kv, 'PHASE', 'big'),
      route: field(kv, 'ROUTE'),
      leg: field(kv, 'LEG'),
      dtg: field(kv, 'TO GO'),
      eta: field(kv, 'TIME TO GO'),
      xte: field(kv, 'CROSS-TRACK'),
      alt: field(kv, 'ALT TARGET'),
      spd: field(kv, 'SPEED TARGET'),
      msa: field(kv, 'MIN SAFE ALT'),
      fuel: field(kv, 'FUEL AT DEST'),
      flags: field(kv, 'STATE'),
    };
    this.ui.reason = h('div', { class: 'hint mis-reason' });
    grid.append(h('div', { class: 'mis-col' }, card('Mission', kv, this.ui.reason), this.ed.card()));
    if (this.viewOnly) {
      this.tool = 'view'; // clicks on the map do nothing; drag pans, the wheel zooms
      this.ui.canvas.style.cursor = 'grab';
      setText(this.ui.mapTitle, 'Map: route, flown path and obstacles. Drag to pan, wheel to zoom, FOLLOW to keep the aircraft in the middle.');
      this._setFollow(true);
    } else {
      this.setTool('wpt');
      this._setTerrainOn(this.terrainOn, true);
    }
  }

  /** Choose the map tool. */
  setTool(id) {
    if (!TOOLS.some((t) => t[0] === id)) return;
    this.tool = id;
    this.ed.cancel();
    this.ed.pendingTool = id;
    for (const k in this.ui.tools) this.ui.tools[k].classList.toggle('on', k === id);
    const t = TOOLS.find((x) => x[0] === id);
    setText(this.ui.mapTitle, `Map, ${t[1]}: ${t[2]}. Drag the map to pan, wheel to zoom.`);
    this.ui.canvas.style.cursor = id === 'select' ? 'default' : 'crosshair';
    this.needDraw = true;
  }

  _setType(v) {
    this.plan.type = v;
    for (const k in this.ui.typeBtns) this.ui.typeBtns[k].classList.toggle('on', k === v);
  }

  _setFollow(on) {
    this.follow = on;
    this.ui.followBtn.classList.toggle('on', on);
    this.needDraw = true;
  }

  // ------------------------------------------------------------------ plan

  setDeparturePoint(lat, lon) {
    this.plan.dep = mapPoint('DEP', lat, lon);
    this.ui.dep.value = '';
    setText(this.ui.depName, `${this.plan.dep.name} (map)`);
    this._updatePlan();
  }

  setDestinationPoint(lat, lon) {
    this.plan.dest = mapPoint('DEST', lat, lon);
    this.ui.dest.value = '';
    setText(this.ui.destName, `${this.plan.dest.name} (map), landed on directly`);
    const sel = this.ui.rwy;
    sel.textContent = '';
    sel.append(h('option', { value: 'auto' }, '---'));
    this._updatePlan();
  }

  setDeparture(ident, center = true) {
    const ap = airports.get(ident);
    this.plan.dep = ap;
    this.ui.dep.value = ap ? ap.ident : '';
    setText(this.ui.depName, ap ? `${ap.name}, ${elevText(ap)}` : 'unknown airport');
    if (ap && center) {
      this.view.lat = ap.lat;
      this.view.lon = ap.lon;
    }
    this._updatePlan();
    if (ap && center) this.fit();
  }

  setDestination(ident) {
    const ap = airports.get(ident);
    this.plan.dest = ap;
    this.ui.dest.value = ap ? ap.ident : '';
    setText(this.ui.destName, ap ? `${ap.name}, ${elevText(ap)}` : 'unknown airport');
    const sel = this.ui.rwy;
    sel.textContent = '';
    sel.append(h('option', { value: 'auto' }, 'AUTO'));
    if (ap) {
      for (const r of ap.runways.filter(hasEnds)) {
        sel.append(h('option', { value: r.le_ident }, r.le_ident));
        sel.append(h('option', { value: r.he_ident }, r.he_ident));
      }
    }
    if (![...sel.options].some((o) => o.value === this.plan.rwy)) this.plan.rwy = 'auto';
    sel.value = this.plan.rwy;
    this._updatePlan();
    this.fit();
  }

  clearWaypoints() {
    this.plan.wpts = [];
    this.plan.fafAlt = null;
    this._updatePlan();
  }

  /** Forget the levels STEP CLIMBS gave (and, with points, the waypoints it added). */
  _clearSteps(points) {
    const P = this.plan;
    if (points) P.wpts = P.wpts.filter((w) => !w.auto);
    for (const w of P.wpts) delete w.alt;
    P.fafAlt = null;
    this.planFix = '';
  }

  /** Approach options of an airport: landing point and course for each runway end whose thresholds are known. */
  _approaches(ap) {
    const out = [];
    for (const r of ap.runways.filter(hasEnds)) {
      const half = Math.min(MIS.TD_FROM_THR_M, r.length_m / 2);
      const ends = [
        [r.le_ident, r.le_lat, r.le_lon, geo.distanceBearing(r.le_lat, r.le_lon, r.he_lat, r.he_lon).brg],
        [r.he_ident, r.he_lat, r.he_lon, geo.distanceBearing(r.he_lat, r.he_lon, r.le_lat, r.le_lon).brg],
      ];
      for (const [id, lat, lon, crs] of ends) {
        const td = destPoint(lat, lon, crs, half);
        out.push({ id, crs, td });
      }
    }
    return out;
  }

  /** Elevation the route's altitudes are measured from: the departure airport's, or for a map
      point the simulator origin's (the origin does not move). */
  _baseElev() {
    return isPoint(this.plan.dep) ? geo.getOrigin().elev : elevOf(this.plan.dep);
  }

  /** The route as the FMS will fly it: [{lat, lon, alt, spd, type, label}] (alt above the
      departure; 'gnd' for a landing point on the ground under a map point). */
  _route() {
    const P = this.plan;
    if (!P.dep || !P.dest) return { wpts: [], msg: 'Choose a departure and a destination (type an airport, or use the DEP and DEST map tools).' };
    const alt = Math.max(MIS.ALT_MIN, Math.min(MIS.ALT_MAX, Number(this.ui.alt.value) || MIS.ALT_DEFAULT));
    const spd = Math.max(MIS.SPD_MIN, Math.min(MIS.SPD_MAX, Number(this.ui.spd.value) || MIS.SPD_DEFAULT));
    P.alt = alt;
    P.spd = spd;
    const last = P.wpts.length ? P.wpts[P.wpts.length - 1] : P.dep;
    // a waypoint is flown at the cruise, or higher at its own level (STEP CLIMBS)
    const w = P.wpts.map((p, i) => ({ lat: p.lat, lon: p.lon, alt: Math.max(alt, isNum(p.alt) ? p.alt : 0), spd, type: p.type || 'flyby', label: String(i + 1) }));
    if (isPoint(P.dest)) {
      // landed on directly: the FMS's approach profile from the last waypoint
      w.push({ lat: P.dest.lat, lon: P.dest.lon, alt: 'gnd', spd: Math.min(spd, MIS.FINAL_SPD), type: 'land', label: 'DEST' });
      let msg = this._legCheck(w);
      if (!msg && P.wpts.length && geo.distanceBearing(last.lat, last.lon, P.dest.lat, P.dest.lon).dist < MIS.FINAL_MIN_M) {
        msg = `The landing point must be at least ${MIS.FINAL_MIN_M} m from the last waypoint.`;
      }
      return { wpts: w, rwy: '', crs: geo.distanceBearing(last.lat, last.lon, P.dest.lat, P.dest.lon).brg, msg };
    }
    let td = { lat: P.dest.lat, lon: P.dest.lon };
    let crs = geo.distanceBearing(last.lat, last.lon, td.lat, td.lon).brg;
    let rwyId = '';
    const apps = this._approaches(P.dest);
    if (apps.length) {
      let best = apps.find((a) => a.id === P.rwy) || null;
      if (!best) {
        let bd = 1e9;
        for (const a of apps) {
          const want = geo.distanceBearing(last.lat, last.lon, a.td.lat, a.td.lon).brg;
          const d = angDiff(a.crs, want);
          if (d < bd) {
            bd = d;
            best = a;
          }
        }
      }
      td = best.td;
      crs = best.crs;
      rwyId = best.id;
    }
    const faf = destPoint(td.lat, td.lon, crs, -MIS.FAF_DIST_M);
    const landAlt = elevOf(P.dest) - this._baseElev();
    w.push({ lat: faf.lat, lon: faf.lon, alt: Math.max(alt, landAlt + MIS.ALT_MIN, isNum(P.fafAlt) ? P.fafAlt : 0), spd, type: 'flyby', label: 'FAF' });
    w.push({ lat: td.lat, lon: td.lon, alt: landAlt, spd: Math.min(spd, MIS.FINAL_SPD), type: 'land', label: P.dest.ident });
    return { wpts: w, rwy: rwyId, crs, msg: this._legCheck(w) };
  }

  /** Legs too short for the FMS, waypoints too far from the origin, or too many waypoints: the
      message, else ''. */
  _legCheck(w) {
    let msg = '';
    let prev = this.plan.dep;
    const o = { lat: this.plan.dep.lat, lon: this.plan.dep.lon };
    for (const p of w) {
      if (geo.distanceBearing(prev.lat, prev.lon, p.lat, p.lon).dist < MIS.LEG_MIN_M) msg = `Waypoint ${p.label} is closer than ${MIS.LEG_MIN_M} m to the one before it.`;
      const far = geo.distanceBearing(o.lat, o.lon, p.lat, p.lon).dist;
      if (!msg && far > MIS.POS_MAX_M) {
        msg = `Waypoint ${p.label} is ${Math.round(far / 1000)} km from the departure: ` +
          `the flight computers take waypoints within ${MIS.POS_MAX_M / 1000} km of it (what their numbers hold; the fuel ends a flight long before).`;
      }
      if (!msg && Math.abs(p.lat) > MIS.LAT_MAX) msg = `Waypoint ${p.label} is beyond ${MIS.LAT_MAX} deg of latitude.`;
      prev = p;
    }
    if (w.length > MIS.ROUTE_MAX) msg = `At most ${MIS.USER_MAX} waypoints.`;
    return msg;
  }

  _updatePlan() {
    const r = this._route();
    this.planned = r;
    const P = this.plan;
    const ptOf = (ap) => (isPoint(ap) ? { lat: +ap.lat.toFixed(6), lon: +ap.lon.toFixed(6) } : undefined);
    if (!this.viewOnly) storageSet(MIS.STORE_KEY, {
      dep: P.dep && !isPoint(P.dep) ? P.dep.ident : undefined, dest: P.dest && !isPoint(P.dest) ? P.dest.ident : undefined,
      depPt: ptOf(P.dep), destPt: ptOf(P.dest), rwy: P.rwy, alt: P.alt, spd: P.spd, tc: this.terrainOn,
      fafAlt: isNum(P.fafAlt) ? P.fafAlt : undefined,
      wpts: P.wpts.map((p) => ({ lat: +p.lat.toFixed(6), lon: +p.lon.toFixed(6), type: p.type, alt: isNum(p.alt) ? p.alt : undefined, auto: p.auto ? true : undefined })),
    });
    // waypoint list
    const wl = this.ui.wlist;
    wl.textContent = '';
    P.wpts.forEach((p, i) => {
      wl.append(h('span', { class: 'mis-wchip', title: `${p.lat.toFixed(5)}, ${p.lon.toFixed(5)}` },
        `${i + 1} ${p.auto ? 'STEP' : (TYPES.find((t) => t[0] === p.type) || TYPES[0])[1]}${isNum(p.alt) && p.alt > P.alt ? ` ${Math.round(p.alt)} m` : ''}`,
        h('button', { class: 'btn sm', onclick: () => { P.wpts.splice(i, 1); this._updatePlan(); }, title: 'Delete' }, '×')));
    });
    if (!P.wpts.length) wl.append(h('span', { class: 'hint' }, isPoint(P.dest) ? 'No waypoints: direct to the landing point.' : 'No waypoints: direct to the final approach fix.'));
    // preview
    if (r.wpts.length) {
      let dist = 0;
      let t = MIS.EXTRA_S;
      let prev = P.dep;
      for (const p of r.wpts) {
        const d = geo.distanceBearing(prev.lat, prev.lon, p.lat, p.lon).dist;
        dist += d;
        t += d / p.spd;
        prev = p;
      }
      this.planDist = dist;
      this.planTime = t;
      const base = this._baseElev();
      setText(this.ui.preview, `${P.dep.ident} → ${P.dest.ident}  ${(dist / 1000).toFixed(1)} km  about ${fmtDur(t)} min\n` +
        `cruise ${Math.round(P.alt)} m above ${isPoint(P.dep) ? 'the origin' : P.dep.ident} (${Math.round(P.alt + base)} m MSL), ${P.spd} m/s\n` +
        (isPoint(P.dest)
          ? `landing on the ground at the map point (${Math.round(r.crs)}° true), ${r.wpts.length} waypoints`
          : `final ${(MIS.FAF_DIST_M / 1000).toFixed(1)} km to runway ${r.rwy || '-'} (${Math.round(r.crs)}° true), ${r.wpts.length} waypoints`));
    } else {
      setText(this.ui.preview, r.msg);
    }
    this._planState(r.msg);
    this.needDraw = true;
    clearTimeout(this.terrainTimer);
    this.terrainTimer = setTimeout(() => this._planRequest(), MIS.TERRAIN_DELAY_MS);
  }

  // ------------------------------------------------------------------ terrain check and performance

  /** The route as `route addgeo` commands (altitudes above mean sea level). */
  _routeCmds(r) {
    const base = this._baseElev();
    const cmds = ['route clear'];
    for (const p of r.wpts) {
      const alt = p.alt === 'gnd' ? 'gnd' : (base + p.alt).toFixed(1);
      cmds.push(`route addgeo ${p.lat.toFixed(7)} ${p.lon.toFixed(7)} ${alt} ${p.spd.toFixed(1)} ${p.type}`);
    }
    return cmds;
  }

  /** Ask the simulator to plan the route being entered: it becomes the simulator's draft (what
      UPLOAD sends anyway), and the plan comes back in the status with this request's number. */
  _planRequest() {
    if (this.viewOnly) return;
    if (!this.mis) {
      // no status from the simulator yet: whether a mission is being flown is not known
      this.terrainTimer = setTimeout(() => this._planRequest(), MIS.TERRAIN_DELAY_MS);
      return;
    }
    const r = this.planned;
    this.simPlan = null;
    if (!r || !r.wpts.length || r.msg) {
      this.planState = '';
    } else if (!this._atDeparture()) {
      this.planState = 'start'; // the simulator plans in its own frame, from where the aircraft stands
    } else if (this.mis && !['PREFLIGHT', 'LANDED', '---'].includes(this.mis.phase)) {
      // a mission is being flown: its route was planned at the upload, and a plan takes the
      // simulator up to a second, so none is asked for until the aircraft is on the ground
      this.planState = 'flight';
    } else {
      this.planState = 'checking';
      this.planToken = (this.planToken + 1) % 4000000000;
      for (const c of this._routeCmds(r)) this.send(c);
      this.send(`route plan ${this.planToken}`);
    }
    this._terrainText();
  }

  /** "34.85N 119.40W (25 km from KSBP San Luis Obispo)": the nearest airport with an ICAO code. */
  _place(lat, lon) {
    const ll = `${Math.abs(lat).toFixed(2)}${lat >= 0 ? 'N' : 'S'} ${Math.abs(lon).toFixed(2)}${lon >= 0 ? 'E' : 'W'}`;
    const a = airports.nearest(lat, lon, 1, (x) => x.type !== 'heliport' && /^[A-Z]{4}$/.test(x.ident))[0];
    return a && a.dist_m < MIS.TERRAIN_PLACE_M ? `${ll} (${Math.round(a.dist_m / 1000)} km from ${a.ident} ${a.municipality || a.name})` : ll;
  }

  /** The simulator's own ground along the uploaded route: how much of it its terrain grids miss. */
  _simTerrainText(m) {
    const t = m.uploaded && m.uploaded.terrain;
    if (!t || !(t.off_km >= 0.5)) return '';
    return `Simulator ground: ${fmt(t.off_km, 0)} of ${fmt(t.km, 0)} km of this route are beyond its terrain grids ` +
      "(there it holds the nearest grid's edge height, or the IG's ground while the IG is connected). " +
      'BUILD TERRAIN makes the grids along the route.';
  }

  _setTerrainOn(on, quiet = false) {
    this.terrainOn = on;
    setText(this.ui.tcheck, on ? 'TERRAIN CHECK ON' : 'TERRAIN CHECK OFF');
    this.ui.tcheck.classList.toggle('on', on);
    if (!quiet) this._updatePlan();
  }

  /** The terrain check of the plan, its fixes, and the performance. */
  _terrainText() {
    const pl = this.simPlan;
    const ui = this.ui;
    const show = (el, on) => { el.hidden = !on; };
    for (const b of [ui.raise, ui.steps, ui.build, ui.spdOk]) show(b, false);
    setClass(ui.terrain, 'hint mis-terrain');
    setClass(ui.perf, 'hint mis-terrain mis-perf');
    setText(ui.perf, '');
    setText(ui.fuel, '');
    this.needDraw = true;
    if (this.planState === '') {
      setText(ui.terrain, '');
      return;
    }
    if (this.planState === 'start') {
      setText(ui.terrain, `Terrain: START AT ${isPoint(this.plan.dep) ? 'the departure' : this.plan.dep.ident} first: the simulator checks the route against its terrain from where the aircraft stands.`);
      return;
    }
    if (this.planState === 'flight') {
      setText(ui.terrain, 'Terrain: the route being flown was checked at its upload. A plan entered now is checked when the aircraft is on the ground, or at UPLOAD.');
      return;
    }
    if (!pl) {
      setText(ui.terrain, 'Terrain: the simulator is checking the route ...');
      return;
    }
    const legs = pl.legs || [];
    const r = this.planned || { wpts: [] };
    const label = (k) => (r.wpts[k] ? r.wpts[k].label : String(k + 1));
    const off = this.terrainOn ? '' : ' TERRAIN CHECK is OFF: the route is uploaded without minima and the flight computers do not check it.';
    if (!pl.covered) {
      const k = legs.findIndex((l) => !l.land && !isNum(l.msa));
      const pc = k >= 0 ? Math.floor(legs[k].cover * 100) : 0;
      setText(ui.terrain, `TERRAIN: not checked. The simulator's terrain grids hold ${pc} % of the corridor of leg ${k + 1} to ${label(k)} ` +
        `(${fmt(pl.corridor_km, 0)} km either side). BUILD TERRAIN downloads the elevation along the ${fmt(pl.km, 0)} km of the route (free, once) ` +
        `and the route is checked.${this.terrainOn ? ' Until then the route is not uploaded.' : off}`);
      setClass(ui.terrain, 'hint mis-terrain c-amber');
      show(ui.build, true);
      this._perfText(pl);
      return;
    }
    const en = legs.filter((l) => !l.land && isNum(l.msa));
    const top = en.reduce((a, l) => (!a || l.msa > a.msa ? l : a), null);
    const what = (l) => `terrain ${Math.round(l.terrain)} m near ${this._place(l.t_lat, l.t_lon)} + ${Math.round(l.clr)} m${l.mtn ? ' (mountainous)' : ''}`;
    if (pl.worst >= 0 && legs[pl.worst]) {
      const l = legs[pl.worst];
      const lows = legs.filter((x) => x.low).length;
      const base = this._baseElev();
      const need = Math.ceil((pl.msa_max - base) / MIS.TERRAIN_ROUND_M) * MIS.TERRAIN_ROUND_M;
      setText(ui.terrain, `TERRAIN: leg ${pl.worst + 1} to ${label(pl.worst)} at ${Math.round(Math.min(l.level, pl.worst > 0 ? l.entry : l.level))} m MSL is ` +
        `${Math.round(pl.short)} m below its minimum safe altitude ${Math.round(l.msa)} m MSL (${what(l)}, ${fmt(pl.corridor_km, 0)} km either side)` +
        `${lows > 1 ? `; ${lows} legs are below their minimum` : ''}. ` +
        (this.terrainOn ? 'The flight computers refuse this route.' : off));
      setClass(ui.terrain, 'hint mis-terrain c-red');
      setText(ui.raise, `RAISE CRUISE TO ${need} m`);
      show(ui.raise, true);
      show(ui.steps, true);
    } else if (top) {
      let t = `Terrain: every leg is at or above its minimum safe altitude (highest ${Math.round(top.msa)} m MSL: ${what(top)}).`;
      let cls = 'c-green';
      const prof = (p, name, from) => {
        if (!p) return;
        if (p.margin < 0) {
          t += ` ${name.toUpperCase()}: ${Math.round(-p.margin)} m too low ${fmt(p.at_km, 1)} km from ${from} (terrain ${Math.round(p.terrain)} m, the path at ${Math.round(p.alt)} m).`;
          cls = 'c-red';
        } else {
          t += ` The ${name} clears the terrain by ${Math.round(p.margin)} m.`;
        }
      };
      prof(pl.climb, 'climb-out', 'the departure');
      prof(pl.descent, 'descent', 'the landing point');
      const short = legs.findIndex((x) => x.climb_short);
      if (short >= 0) {
        t += ` Leg ${short + 1} to ${label(short)} is too short for its climb (${fmt(legs[short].climb_km, 0)} km needed, ${fmt(legs[short].km, 0)} km long).`;
        if (cls === 'c-green') cls = 'c-amber';
      }
      setText(ui.terrain, t + off);
      setClass(ui.terrain, `hint mis-terrain ${this.terrainOn ? cls : 'c-amber'}`);
    } else {
      setText(ui.terrain, `Terrain: the route has no en-route leg (the leg to the landing point is the approach).${off}`);
    }
    this._perfText(pl);
  }

  /** Performance from the simulator's helicopter model, at the mass on board and its atmosphere. */
  _perfText(pl) {
    const ui = this.ui;
    if (!pl.hover_dep) return;
    const pc = (f) => (f ? `${f.margin >= 0 ? '+' : ''}${fmt(f.margin, 0)} %` : '---');
    const en = (pl.legs || []).filter((l) => l.cruise);
    const worst = en.reduce((a, l) => (!a || l.cruise.margin < a.cruise.margin ? l : a), null);
    let t = `Performance at ${Math.round(pl.mass)} kg, ${fmt(pl.oat, 0)} °C at the field (power margin to the limits): ` +
      `hover ${pc(pl.hover_dep)} at the departure, ${pc(pl.hover_dest)} at the destination`;
    if (pl.climb_top) {
      t += `; climb ${fmt(pl.climb_grad * 100, 1)} % at ${fmt(pl.climb_spd, 0)} m/s (${fmt(pl.grad_min * 100, 1)} % needed) ` +
        `${pl.climb_low ? `${pc(pl.climb_low)} at the departure, ` : ''}${pc(pl.climb_top)} arriving at ${Math.round(pl.climb_top.alt)} m`;
    }
    if (worst) t += `; cruise ${pc(worst.cruise)} at ${Math.round(worst.cruise.alt)} m, ${fmt(worst.cruise.tas, 0)} m/s`;
    t += '.';
    if (!pl.perf_ok) {
      const cruiseShort = worst && !(worst.cruise.trim && worst.cruise.margin >= pl.margin_min);
      t += ` NOT ENOUGH POWER (less than ${fmt(pl.margin_min, 0)} % in hand): ` +
        (pl.spd_ok > 0 ? `cruise at ${fmt(pl.spd_ok, 0)} m/s or slower.`
          : cruiseShort ? 'a lighter aircraft, a cooler day or a lower route is needed.'
            : 'the hover or the climb: a lighter aircraft, a cooler day or a lower route is needed.');
      if (pl.spd_ok > 0) {
        setText(ui.spdOk, `SET SPEED ${fmt(pl.spd_ok, 0)} m/s`);
        ui.spdOk.hidden = false;
      }
    }
    setText(ui.perf, t);
    setClass(ui.perf, `hint mis-terrain mis-perf ${pl.perf_ok ? 'c-green' : 'c-red'}`);
    this._fuelText(pl);
  }

  /** Fuel required for the route against the fuel on board (the simulator's fuel and engine model). */
  _fuelText(pl) {
    const f = pl.fuel;
    const ui = this.ui;
    if (!f) {
      setText(ui.fuel, '');
      return;
    }
    const kg = (x) => fmt(x, 0);
    const parts = `take-off ${kg(f.taxi)} + route ${kg(f.trip)} + approach and landing ${kg(f.approach)} + ` +
      `reserve ${kg(f.reserve)} (${kg(f.reserve_min)} min at cruise, 14 CFR 91.167)`;
    const t = f.ok
      ? `Fuel: ${kg(f.required)} kg needed (${parts}), ${kg(f.onboard)} kg on board: ${kg(f.margin)} kg spare. ` +
        `Flight ${fmtDur(f.time_s)} min, landing with ${kg(f.landing)} kg.`
      : `FUEL: ${kg(-f.margin)} kg SHORT. ${kg(f.required)} kg needed (${parts}), ${kg(f.onboard)} kg on board. ` +
        `Flight ${fmtDur(f.time_s)} min, landing with ${kg(f.landing)} kg` +
        (f.landing > 0 ? `, ${fmt((f.landing / f.reserve) * f.reserve_min, 0)} min of cruise: less than the reserve.` : ': the tanks are empty before the destination.') +
        ' A higher cruise burns less a kilometre (thinner air), a slower one more: try another level or speed.';
    setText(ui.fuel, t);
    setClass(ui.fuel, `hint mis-terrain mis-perf ${f.ok ? 'c-green' : 'c-red'}`);
  }

  /** One click: the whole route at the highest minimum safe altitude. */
  raiseCruise() {
    const pl = this.simPlan;
    if (!pl || !(pl.msa_max > 0)) return;
    const need = Math.ceil((pl.msa_max - this._baseElev()) / MIS.TERRAIN_ROUND_M) * MIS.TERRAIN_ROUND_M;
    this._clearSteps(true);
    this.ui.alt.value = String(Math.min(MIS.ALT_MAX, Math.max(MIS.ALT_MIN, need, this.plan.alt)));
    this._updatePlan();
  }

  /** One click: the fastest cruise the power allows (the simulator's plan says which). */
  setSpeedOk() {
    const pl = this.simPlan;
    if (!pl || !(pl.spd_ok > 0)) return;
    this.ui.spd.value = String(Math.max(MIS.SPD_MIN, Math.min(MIS.SPD_MAX, pl.spd_ok)));
    this._updatePlan();
  }

  /** One click: waypoints are added so that no leg is longer than STEP_LEG_M (as far as the
      route's waypoints go), and when the simulator has planned that route each waypoint gets the
      level its legs need (_applySteps): the route is high only where the ground is. */
  stepClimbs() {
    const P = this.plan;
    const r0 = this.planned;
    if (!P.dep || !P.dest || !r0 || !r0.wpts.length) return;
    this._clearSteps(true);
    const r = this._route();
    const en = r.wpts.filter((p) => p.type !== 'land');
    const end = isPoint(P.dest) ? P.dest : en[en.length - 1]; // the fix of an airport, the point landed on
    const anchors = [P.dep, ...P.wpts, end];
    const segs = [];
    for (let i = 1; i < anchors.length; i++) {
      const db = geo.distanceBearing(anchors[i - 1].lat, anchors[i - 1].lon, anchors[i].lat, anchors[i].lon);
      segs.push({ a: anchors[i - 1], d: db.dist, brg: db.brg, n: 0 });
    }
    let free = MIS.USER_MAX - P.wpts.length;
    while (free > 0) {
      const s = segs.reduce((a, x) => (x.d / (x.n + 1) > a.d / (a.n + 1) ? x : a), segs[0]);
      if (s.d / (s.n + 1) <= MIS.STEP_LEG_M) break;
      s.n++;
      free--;
    }
    const out = [];
    segs.forEach((s, i) => {
      for (let k = 1; k <= s.n; k++) {
        const q = destPoint(s.a.lat, s.a.lon, s.brg, (s.d * k) / (s.n + 1));
        out.push({ lat: q.lat, lon: q.lon, type: 'flyby', auto: true });
      }
      if (i < P.wpts.length) out.push(P.wpts[i]);
    });
    P.wpts = out;
    this.planFix = 'steps';
    this._updatePlan();
  }

  /** The levels of STEP CLIMBS from the simulator's plan of the route: every waypoint at the
      higher of its leg's minimum and the next leg's (a leg is entered at or above its minimum, so
      the climb is made before the high ground), never under the cruise, and a climb fits in its
      leg at the planned gradient (the level before is raised until it does). */
  _applySteps(pl) {
    const P = this.plan;
    const r = this.planned;
    const legs = pl.legs || [];
    if (!pl.covered || !r || legs.length !== r.wpts.length) return;
    const base = this._baseElev();
    const up = (x) => Math.ceil(x / MIS.TERRAIN_ROUND_M) * MIS.TERRAIN_ROUND_M;
    const lvl = legs.map((l, k) => {
      if (l.land || !isNum(l.msa)) return null;
      const nx = legs[k + 1];
      return Math.max(P.alt, up(Math.max(l.msa, nx && !nx.land && isNum(nx.msa) ? nx.msa : 0) - base));
    });
    for (let k = lvl.length - 1; k > 0; k--) {
      if (lvl[k] === null || lvl[k - 1] === null) continue;
      const can = legs[k].km * 1000 * pl.climb_grad * MIS.STEP_FIT;
      if (lvl[k] - lvl[k - 1] > can) lvl[k - 1] = up(lvl[k] - can);
    }
    P.wpts.forEach((w, k) => {
      if (lvl[k] !== null && lvl[k] > P.alt) w.alt = Math.min(MIS.ALT_MAX, lvl[k]);
      else delete w.alt;
    });
    const faf = P.wpts.length; // the fix of an airport follows the waypoints
    P.fafAlt = !isPoint(P.dest) && isNum(lvl[faf]) && lvl[faf] > P.alt ? Math.min(MIS.ALT_MAX, lvl[faf]) : null;
    this._updatePlan();
  }

  /** One click: the simulator builds its terrain grids along the route (or stops building). */
  buildTerrain() {
    const j = this.mis && this.mis.terrain_job;
    this.send(j && j.state === 'running' ? 'terrain cancel' : 'terrain build');
  }

  /** The simulator's terrain build: progress, result; a finished build has the route checked again. */
  _jobText(m) {
    const j = m.terrain_job;
    const ui = this.ui;
    const key = j ? `${j.runs}:${j.state}` : '';
    const changed = key !== this.jobKey;
    const first = this.jobKey === null;
    this.jobKey = key;
    if (!j || j.state === 'idle') {
      setText(ui.job, '');
      setText(ui.build, 'BUILD TERRAIN');
      return;
    }
    const running = j.state === 'running';
    setText(ui.build, running ? 'STOP BUILDING' : 'BUILD TERRAIN');
    if (running) ui.build.hidden = false;
    setText(ui.job, running ? `Building terrain: ${j.total ? `${j.done} of ${j.total} grids` : 'starting'}${j.text ? ` (${j.text})` : ''}`
      : j.state === 'done' ? `Terrain built: ${j.text}. It is kept in the simulator's terrain folder: no network is needed for this route again.`
        : `Terrain not built: ${j.text}`);
    setClass(ui.job, `hint mis-terrain mis-job ${running ? 'c-cyan' : j.state === 'done' ? 'c-green' : 'c-amber'}`);
    if (changed && !first && j.state === 'done') this._updatePlan(); // the new grids: check again
  }

  /** Whether the simulator origin is at the departure (always, for a map point: it keeps the origin). */
  _atDeparture() {
    const o = geo.getOrigin();
    const d = this.plan.dep;
    if (isPoint(d)) return true;
    return !!d && geo.distanceBearing(o.lat, o.lon, d.lat, d.lon).dist < 1 && Math.abs(o.elev - +elevOf(d).toFixed(1)) < 0.5;
  }

  _planState(msg) {
    const r = this.planned || { wpts: [] };
    const ok = r.wpts.length > 0 && !msg;
    const atDep = this._atDeparture();
    this.ui.upload.disabled = !ok || !atDep;
    this.ui.start.disabled = !this.plan.dep;
    setText(this.ui.start, this.plan.dep ? `START AT ${isPoint(this.plan.dep) ? 'DEP POINT' : this.plan.dep.ident}` : 'START AT DEP');
    let hint = msg || '';
    if (!hint && this.plan.dep && !atDep) hint = `Press START AT ${this.plan.dep.ident}: the route is measured from the departure.`;
    setText(this.ui.planMsg, hint);
  }

  // ------------------------------------------------------------------ commands

  send(c) {
    if (this.viewOnly) return false;
    return this.net.send(c);
  }

  startAtDeparture() {
    const d = this.plan.dep;
    if (!d) return;
    const r = this.planned && this.planned.wpts.length ? this.planned.wpts[0] : null;
    const hdg = r ? Math.round(geo.distanceBearing(d.lat, d.lon, r.lat, r.lon).brg) % 360 : 0;
    if (isPoint(d)) {
      // on the ground at the point, the origin kept (the obstacles stay where they are)
      const l = geo.toLocal(d.lat, d.lon);
      this.send(`start ground_run n=${l.n.toFixed(1)} e=${l.e.toFixed(1)} hdg=${hdg}`);
      this.input.onReset('ground');
      this.trail = [];
      this._updatePlan();
      return;
    }
    const elev = +elevOf(d).toFixed(1);
    geo.setOrigin({ lat: d.lat, lon: d.lon, elev, name: d.ident });
    this.send(`env elev ${elev}`); // simulators without geo origin
    this.send(`geo origin ${d.lat.toFixed(6)} ${d.lon.toFixed(6)} ${elev} ${d.ident}`); // older simulators reject it: harmless
    this.send(`start ground_run hdg=${hdg}`);
    this.input.onReset('ground');
    this.trail = [];
    this._updatePlan();
  }

  upload() {
    const r = this._route();
    if (!r.wpts.length || r.msg || !this._atDeparture()) return;
    // waypoints go up as WGS-84 latitude and longitude with their altitude above mean sea level
    // (route addgeo): nothing of the route depends on the simulator's local frame. With the
    // terrain check on, the simulator adds the minimum safe altitude of every leg from its
    // terrain grids, and does not upload a route whose corridor the grids do not hold.
    const cmds = [`route terrain ${this.terrainOn ? 'on' : 'off'}`, ...this._routeCmds(r), 'route activate'];
    for (const c of cmds) this.send(c);
  }

  engage() {
    if (this.mis && this.mis.engaged) {
      this.send('btn fms');
      return;
    }
    // this page's lever (keyboard, the browser's gamepad); the simulator puts its own controller's
    // lever in the detent on "route engage"
    this.input.coll = MIS.DETENT;
    setTimeout(() => this.send('route engage'), MIS.ENGAGE_DELAY_MS);
  }

  /** The input flying: the game controller (read by the simulator or by this page) or the keyboard. */
  _inputKind() {
    const pad = (this.store.status && this.store.status.pad) || {};
    const inp = this.input; // null on a page that only shows (the telemetry window)
    const padFlies = inp ? (inp.nativeOwns && !inp.kbdDriving) || inp.source === 'gamepad' : !!(pad.enabled && pad.connected);
    if (padFlies) {
      const xbox = pad.kind === 'XBOX' || /xbox|xinput|045e/i.test((inp && inp.padName) || '');
      return { kind: 'pad', tri: xbox ? 'Y' : '\u25B3 (Y)' };
    }
    return { kind: 'kbd', tri: 'C' };
  }

  /** Why the FMS did not engage (or dropped out), and the remedy for the input in use. */
  _whyText(m) {
    if (!m || m.engaged || !m.why || !WHY_REMEDY[m.why]) return '';
    const k = this._inputKind();
    return `FMS not engaged: ${m.why_text || m.why}. ${WHY_REMEDY[m.why][k.kind](k)}.`;
  }

  // ------------------------------------------------------------------ status

  _status(s) {
    const m = s && s.mission;
    const upId = m && m.uploaded ? m.uploaded.id : null;
    if (upId !== null && upId !== this.upId && !this.plan.dep && !this.plan.dest) this.fitPending = true; // a route from elsewhere
    this.upId = upId;
    this.mis = m || null;
    // a mission that has ended: the plan being entered is checked again (it was not, in flight)
    const flyingNow = !!m && !['PREFLIGHT', 'LANDED', '---'].includes(m.phase);
    if (this.wasFlying && !flyingNow && !this.viewOnly) this._updatePlan();
    this.wasFlying = flyingNow;
    this.ed.status(s);
    const P = this.ui.p;
    if (!m) {
      setText(P.phase, '---');
      setText(this.ui.reason, 'This simulator does not report missions.');
      return;
    }
    // a go-around: which way it goes, and whether the terrain under it was checked (a route
    // without the go-around terrain minimum: manual, a mission file, the terrain check off)
    const ga = m.go_around;
    setText(P.phase, ga ? `${m.phase} ${ga.way === 'straight' ? 'STRAIGHT' : `${ga.way.toUpperCase()} ${ga.near ? 2 : 3} km`}` +
      `${ga.terrain ? '' : ', terrain not checked'}` : m.phase);
    setClass(P.phase, 'fv big ' + (PHASE_CLASS[m.phase] || ''));
    setText(P.route, m.route_id ? `${m.route} #${m.route_id}` : m.route);
    setClass(P.route, 'fv ' + (m.route === 'OK' ? 'c-green' : m.route === 'PENDING' || m.route === 'NONE' ? 'c-white' : 'c-red'));
    setText(P.leg, m.n ? `${Math.min(m.leg + 1, m.n)} / ${m.n}  wpt ${fmt(m.wpt_dist / 1000, 2)} km` : '---');
    // targets mean something only while a mission is flown; after touchdown the lanes keep the last ones
    const flying = m.phase !== 'LANDED' && m.phase !== 'PREFLIGHT' && m.phase !== '---';
    setText(P.dtg, `${fmt(m.phase === 'LANDED' ? 0 : m.dtg / 1000, 1)} km`);
    setText(P.eta, m.phase === 'LANDED' ? fmtDur(0) : fmtDur(m.eta));
    setText(P.xte, flying ? `${fmt(m.xte, 0)} m` : '---');
    setText(P.alt, flying ? `${fmt(m.alt_tgt, 0)} m MSL (${m.alt_dev >= 0 ? '+' : ''}${fmt(m.alt_dev, 0)})` : '---');
    setText(P.spd, flying ? `${fmt(m.spd_tgt, 0)} m/s` : '---');
    // the active leg's minimum safe altitude, and the one that applies now (the climb-out and the
    // approach go below the leg's)
    const sa = flying && m.msa ? m.msa : null;
    setText(P.msa, sa ? `${fmt(sa.leg, 0)} m MSL${sa.min > 0 && sa.min < sa.leg - 0.5 ? ` (now ${fmt(sa.min, 0)})` : ''}${sa.below ? '  BELOW' : ''}` : '---');
    setClass(P.msa, 'fv ' + (sa && sa.below ? 'c-amber' : ''));
    // the fuel the flight computers predict at the destination, against the final reserve
    const fu = flying && m.fuel ? m.fuel : null;
    setText(P.fuel, fu ? `${fmt(fu.dest, 0)} kg (reserve ${fmt(fu.reserve, 0)})${fu.low ? '  LOW' : ''}` : '---');
    setClass(P.fuel, 'fv ' + (fu && fu.low ? 'c-amber' : ''));
    if (!this.viewOnly) {
      if (m.plan && m.plan.token === this.planToken && this.planState === 'checking') {
        this.simPlan = m.plan;
        this.planState = 'done';
        if (this.planFix === 'steps') {
          this.planFix = '';
          this._applySteps(m.plan);
        } else {
          this._terrainText();
        }
      }
      this._jobText(m);
    }
    const fl = [];
    if (m.engaged) fl.push('FMS');
    else if (m.avail) fl.push('AVAILABLE');
    if (m.oei) fl.push('OEI');
    if (m.turn) fl.push('TURN');
    if (m.gates) fl.push('GATES');
    if (m.unstable) fl.push('UNSTABLE');
    if (m.fix) fl.push('TO FIX');
    if (m.hold) fl.push('HOLD');
    if (m.go_arounds) fl.push(`GA ${m.go_arounds}`);
    setText(P.flags, fl.join(' ') || '---');
    setClass(P.flags, 'fv ' + (m.oei || m.unstable ? 'c-amber' : m.engaged ? 'c-green' : ''));
    setText(this.ui.reason, m.reason || '');
    const why = this._whyText(m);
    setText(this.ui.why, why);
    setClass(this.ui.why, 'hint mis-why' + (why ? ' c-amber' : ''));
    setText(this.ui.simTerrain, this._simTerrainText(m));
    setText(this.ui.engage, m.engaged ? 'DISENGAGE' : 'ENGAGE');
    setClass(this.ui.engage, 'btn' + (m.engaged ? ' on' : m.avail ? ' armed' : ''));
    this.ui.engage.disabled = !m.engaged && !m.avail;
    this._planState(this.planned && this.planned.msg);
  }

  // ------------------------------------------------------------------ map

  _zoom(dz, sx, sy) {
    const z2 = Math.max(MIS.ZOOM_MIN, Math.min(MIS.ZOOM_MAX, this.view.z + dz));
    if (z2 === this.view.z) return;
    const w = this.box.w;
    const hh = this.box.h;
    if (isNum(sx) && isNum(sy)) {
      // keep the point under the cursor in place
      const [cx, cy] = worldPx(this.view.lat, this.view.lon, this.view.z);
      const [plat, plon] = fromWorldPx(cx + sx - w / 2, cy + sy - hh / 2, this.view.z);
      const [px2, py2] = worldPx(plat, plon, z2);
      [this.view.lat, this.view.lon] = fromWorldPx(px2 - sx + w / 2, py2 - sy + hh / 2, z2);
    }
    this.view.z = z2;
    this.needDraw = true;
  }

  /** Zoom and centre the map on the planned route (or the airports); without a plan, on the
      route uploaded to the lanes and the origin. */
  fit() {
    const pts = [];
    if (this.plan.dep) pts.push(this.plan.dep);
    if (this.planned) pts.push(...this.planned.wpts);
    if (this.plan.dest) pts.push(this.plan.dest);
    const up = this.mis && this.mis.uploaded && Array.isArray(this.mis.uploaded.wpts) ? this.mis.uploaded.wpts : [];
    if (!pts.length && up.length) pts.push(geo.getOrigin(), ...up.map(wptGeo));
    if (!pts.length || this.box.w < 10) return;
    let lo = [Infinity, Infinity];
    let hi = [-Infinity, -Infinity];
    for (const p of pts) {
      const [x, y] = worldPx(p.lat, p.lon, 0);
      lo = [Math.min(lo[0], x), Math.min(lo[1], y)];
      hi = [Math.max(hi[0], x), Math.max(hi[1], y)];
    }
    const span = Math.max((hi[0] - lo[0]) / (this.box.w * 0.8), (hi[1] - lo[1]) / (this.box.h * 0.8), 1e-9);
    this.view.z = Math.max(MIS.ZOOM_MIN, Math.min(14, Math.floor(-Math.log2(span))));
    [this.view.lat, this.view.lon] = fromWorldPx((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 0);
    this.needDraw = true;
  }

  _toScreen(lat, lon) {
    const [cx, cy] = worldPx(this.view.lat, this.view.lon, this.view.z);
    const [x, y] = worldPx(lat, lon, this.view.z);
    return [x - cx + this.box.w / 2, y - cy + this.box.h / 2];
  }

  _fromScreen(sx, sy) {
    const [cx, cy] = worldPx(this.view.lat, this.view.lon, this.view.z);
    return fromWorldPx(cx + sx - this.box.w / 2, cy + sy - this.box.h / 2, this.view.z);
  }

  _pickWaypoint(sx, sy) {
    let best = -1;
    let bd = MIS.PICK_PX;
    this.plan.wpts.forEach((p, i) => {
      const [x, y] = this._toScreen(p.lat, p.lon);
      const d = Math.hypot(x - sx, y - sy);
      if (d < bd) {
        bd = d;
        best = i;
      }
    });
    return best;
  }

  _mapEvents(c) {
    let down = null;
    let edit = false; // the obstacle editor has the pointer
    c.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      c.setPointerCapture(e.pointerId);
      if (EDIT_TOOLS.has(this.tool) && this.ed.down(this.tool, e.offsetX, e.offsetY)) {
        edit = true;
        return;
      }
      down = { x: e.offsetX, y: e.offsetY, lat: this.view.lat, lon: this.view.lon, drag: false };
    });
    c.addEventListener('pointermove', (e) => {
      if (edit || (!down && EDIT_TOOLS.has(this.tool))) {
        this.ed.move(e.offsetX, e.offsetY);
        return;
      }
      if (!down) return;
      const dx = e.offsetX - down.x;
      const dy = e.offsetY - down.y;
      if (!down.drag && Math.hypot(dx, dy) < MIS.DRAG_PX) return;
      down.drag = true;
      this._setFollow(false);
      const [cx, cy] = worldPx(down.lat, down.lon, this.view.z);
      [this.view.lat, this.view.lon] = fromWorldPx(cx - dx, cy - dy, this.view.z);
      this.needDraw = true;
    });
    c.addEventListener('pointerup', (e) => {
      if (edit) {
        edit = false;
        this.ed.up(e.offsetX, e.offsetY);
        return;
      }
      if (!down) return;
      const wasDrag = down.drag;
      down = null;
      if (wasDrag || EDIT_TOOLS.has(this.tool) || this.viewOnly) return;
      if (this.tool === 'dep' || this.tool === 'dest') {
        const [lat, lon] = this._fromScreen(e.offsetX, e.offsetY);
        if (this.tool === 'dep') this.setDeparturePoint(lat, lon);
        else this.setDestinationPoint(lat, lon);
        return;
      }
      if (this.plan.wpts.length >= MIS.USER_MAX) {
        setText(this.ui.planMsg, `At most ${MIS.USER_MAX} waypoints.`);
        return;
      }
      const [lat, lon] = this._fromScreen(e.offsetX, e.offsetY);
      this.plan.wpts.push({ lat, lon, type: this.plan.type });
      this._updatePlan();
    });
    c.addEventListener('contextmenu', (e) => {
      e.preventDefault();
      if (this.viewOnly) return;
      if (EDIT_TOOLS.has(this.tool)) {
        this.ed.contextMenu(e.offsetX, e.offsetY);
        return;
      }
      const i = this._pickWaypoint(e.offsetX, e.offsetY);
      if (i >= 0) {
        this.plan.wpts.splice(i, 1);
        this._updatePlan();
      }
    });
    c.addEventListener('wheel', (e) => {
      e.preventDefault();
      this._zoom(e.deltaY < 0 ? 1 : -1, e.offsetX, e.offsetY);
    }, { passive: false });
  }

  _tile(z, x, y) {
    const key = `${z}/${x}/${y}`;
    let t = this.tiles.get(key);
    if (t) {
      this.tiles.delete(key); // most recently used last
      this.tiles.set(key, t);
      return t;
    }
    const img = new Image();
    t = { img, ok: false };
    img.onload = () => {
      t.ok = true;
      this.needDraw = true;
    };
    img.src = MIS.TILE_URL.replace('{z}', z).replace('{x}', x).replace('{y}', y);
    this.tiles.set(key, t);
    while (this.tiles.size > MIS.TILE_CACHE) this.tiles.delete(this.tiles.keys().next().value);
    return t;
  }

  _aircraft() {
    const n = this.store.get('sim.pos_n');
    const e = this.store.get('sim.pos_e');
    if (!isNum(n) || !isNum(e)) return null;
    const g = geo.toGeo(n, e);
    const psi = this.store.get('sim.psi');
    // drawn on true north: the simulator's heading plus the grid convergence (as the IG shows it)
    return { lat: g.lat, lon: g.lon, n, e, psi: isNum(psi) ? psi + geo.gridConvergence(n, e) : psi };
  }

  tick(now) {
    const ac = this._aircraft();
    if (ac) {
      const last = this.trail[this.trail.length - 1];
      if (!last || Math.hypot(ac.n - last.n, ac.e - last.e) > MIS.TRAIL_STEP_M) {
        this.trail.push({ n: ac.n, e: ac.e });
        if (this.trail.length > MIS.TRAIL_MAX) this.trail.shift();
      }
    }
    if (!this.visible) return;
    if (!this.needDraw && now - this.lastDraw < MIS.REDRAW_MS) return;
    if (!this.box.begin()) return;
    if (this.fitPending !== false && this.box.w > 10) {
      this.fitPending = false;
      this.fit();
    }
    if (this.follow && ac) {
      this.view.lat = ac.lat;
      this.view.lon = ac.lon;
    }
    this.needDraw = false;
    this.lastDraw = now;
    this._draw(ac);
  }

  _draw(ac) {
    const ctx = this.box.ctx;
    const W = this.box.w;
    const H = this.box.h;
    const z = this.view.z;
    ctx.fillStyle = '#0b1218';
    ctx.fillRect(0, 0, W, H);
    // tiles
    const [cx, cy] = worldPx(this.view.lat, this.view.lon, z);
    const n = 2 ** z;
    const x0 = Math.floor((cx - W / 2) / MIS.TILE_PX);
    const x1 = Math.floor((cx + W / 2) / MIS.TILE_PX);
    const y0 = Math.max(0, Math.floor((cy - H / 2) / MIS.TILE_PX));
    const y1 = Math.min(n - 1, Math.floor((cy + H / 2) / MIS.TILE_PX));
    for (let ty = y0; ty <= y1; ty++) {
      for (let tx = x0; tx <= x1; tx++) {
        const t = this._tile(z, ((tx % n) + n) % n, ty);
        if (t.ok) ctx.drawImage(t.img, Math.round(tx * MIS.TILE_PX - cx + W / 2), Math.round(ty * MIS.TILE_PX - cy + H / 2));
      }
    }
    ctx.fillStyle = 'rgba(4, 7, 10, 0.35)'; // darken the map under the symbols
    ctx.fillRect(0, 0, W, H);

    // obstacles, under the routes; then those the flight computers sensed
    this.ed.draw(ctx);
    this.ed.drawSensed(ctx);

    // airports and runways; map points
    for (const ap of [this.plan.dep, this.plan.dest]) {
      if (!ap) continue;
      if (isPoint(ap)) {
        const [px, py] = this._toScreen(ap.lat, ap.lon);
        if (ap === this.plan.dep) {
          ctx.strokeStyle = '#3ad7f5';
          ctx.fillStyle = 'rgba(4, 7, 10, 0.7)';
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.rect(px - 7, py - 7, 14, 14);
          ctx.fill();
          ctx.stroke();
        } else {
          this._wptSymbol(ctx, px, py, 'land', '#3ad7f5');
        }
        this._label(ctx, ap.ident, px + 10, py - 8, '#3ad7f5');
        continue;
      }
      ctx.strokeStyle = '#f1f5f7';
      ctx.lineCap = 'round';
      for (const r of ap.runways.filter(hasEnds)) {
        const [ax, ay] = this._toScreen(r.le_lat, r.le_lon);
        const [bx, by] = this._toScreen(r.he_lat, r.he_lon);
        ctx.lineWidth = Math.max(2, Math.min(8, (r.width_m / 40) * (z - 9)));
        ctx.beginPath();
        ctx.moveTo(ax, ay);
        ctx.lineTo(bx, by);
        ctx.stroke();
      }
      const [px, py] = this._toScreen(ap.lat, ap.lon);
      this._label(ctx, ap.ident, px + 8, py - 8, '#3ad7f5');
    }

    // planned route (dashed) from the departure
    const plan = this.planned ? this.planned.wpts : [];
    if (plan.length && this.plan.dep) {
      ctx.setLineDash([6, 5]);
      ctx.strokeStyle = 'rgba(255, 99, 230, 0.75)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(...this._toScreen(this.plan.dep.lat, this.plan.dep.lon));
      for (const p of plan) ctx.lineTo(...this._toScreen(p.lat, p.lon));
      ctx.stroke();
      ctx.setLineDash([]);
      // legs below their minimum safe altitude (red), and the terrain that sets it
      const legs = this.simPlan && this.planState === 'done' && Array.isArray(this.simPlan.legs) && this.simPlan.legs.length === plan.length ? this.simPlan.legs : [];
      legs.forEach((l, k) => {
        if (!l.low) return;
        const a = k ? plan[k - 1] : this.plan.dep;
        ctx.strokeStyle = '#ff5a4f';
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(...this._toScreen(a.lat, a.lon));
        ctx.lineTo(...this._toScreen(plan[k].lat, plan[k].lon));
        ctx.stroke();
        const [tx, ty] = this._toScreen(l.t_lat, l.t_lon);
        ctx.fillStyle = '#ff5a4f';
        ctx.beginPath();
        ctx.moveTo(tx, ty - 8);
        ctx.lineTo(tx + 7, ty + 5);
        ctx.lineTo(tx - 7, ty + 5);
        ctx.closePath();
        ctx.fill();
        this._label(ctx, `${Math.round(l.terrain)} m`, tx + 9, ty + 4, '#ff5a4f');
      });
      for (const p of plan) {
        const [x, y] = this._toScreen(p.lat, p.lon);
        this._wptSymbol(ctx, x, y, p.type, '#ff63e6');
        this._label(ctx, p.label, x + 8, y + 14, '#ff63e6');
      }
    }

    // uploaded route (solid, active leg white), in the simulator frame
    const m = this.mis;
    const up = m && m.uploaded && Array.isArray(m.uploaded.wpts) ? m.uploaded.wpts : null;
    if (up && up.length) {
      const pts = up.map(wptGeo);
      const start = this.trail.length ? geo.toGeo(this.trail[0].n, this.trail[0].e) : null; // where the mission began
      for (let i = 0; i < pts.length; i++) {
        const a = i === 0 ? start : pts[i - 1];
        if (!a) continue;
        const active = m.route === 'OK' && m.n > 0 && i === m.leg;
        ctx.strokeStyle = active ? '#f1f5f7' : '#ff63e6';
        ctx.lineWidth = active ? 3 : 2;
        ctx.beginPath();
        ctx.moveTo(...this._toScreen(a.lat, a.lon));
        ctx.lineTo(...this._toScreen(pts[i].lat, pts[i].lon));
        ctx.stroke();
      }
    }

    // the planner's path round the obstacles (status.fms.path)
    this.ed.drawPath(ctx);

    // aircraft track and symbol
    if (this.trail.length > 1) {
      ctx.strokeStyle = 'rgba(62, 228, 94, 0.8)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      this.trail.forEach((p, i) => {
        const g = geo.toGeo(p.n, p.e);
        const [x, y] = this._toScreen(g.lat, g.lon);
        if (i) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
      });
      ctx.stroke();
    }
    if (ac) {
      const [x, y] = this._toScreen(ac.lat, ac.lon);
      const a = (isNum(ac.psi) ? ac.psi : 0) * D2R;
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(a);
      ctx.fillStyle = '#ffb526';
      ctx.strokeStyle = '#04070a';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(0, -11);
      ctx.lineTo(7, 8);
      ctx.lineTo(0, 4);
      ctx.lineTo(-7, 8);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // scale bar
    const mpp = (Math.cos(this.view.lat * D2R) * 2 * Math.PI * geo.WGS84_A) / (MIS.TILE_PX * n);
    const nice = [50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000, 100000];
    const len = nice.find((v) => v / mpp > 70) || nice[nice.length - 1];
    const px = len / mpp;
    ctx.strokeStyle = '#f1f5f7';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(10, H - 12);
    ctx.lineTo(10 + px, H - 12);
    ctx.stroke();
    this._label(ctx, len >= 1000 ? `${len / 1000} km` : `${len} m`, 12, H - 18, '#f1f5f7');
  }

  _wptSymbol(ctx, x, y, type, col) {
    ctx.strokeStyle = col;
    ctx.fillStyle = 'rgba(4, 7, 10, 0.7)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    if (type === 'land') {
      ctx.arc(x, y, 8, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
      this._label(ctx, 'H', x - 4, y + 4, col);
      return;
    }
    if (type === 'hover') ctx.arc(x, y, 6, 0, 2 * Math.PI);
    else if (type === 'flyover') ctx.rect(x - 5, y - 5, 10, 10);
    else {
      ctx.moveTo(x, y - 7);
      ctx.lineTo(x + 7, y);
      ctx.lineTo(x, y + 7);
      ctx.lineTo(x - 7, y);
      ctx.closePath();
    }
    ctx.fill();
    ctx.stroke();
  }

  _label(ctx, text, x, y, col) {
    ctx.font = '600 11px Consolas, "Cascadia Mono", monospace';
    ctx.lineWidth = 3;
    ctx.strokeStyle = 'rgba(4, 7, 10, 0.9)';
    ctx.strokeText(text, x, y);
    ctx.fillStyle = col;
    ctx.fillText(text, x, y);
  }
}

export { MIS as MISSION_CONSTANTS };
