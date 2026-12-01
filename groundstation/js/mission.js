// MISSION tab: plan a flight between two real airports on a map, upload the route to the flight
// computers, engage the flight-management system (FMS) and follow the mission.
//
// Steps: choose a departure and a destination, START AT the departure (moves the simulator's
// origin there and puts the aircraft on the ground with the rotor turning), click the map to add
// waypoints, set the cruise altitude and speed, UPLOAD, ENGAGE. The final approach fix is put on
// the destination runway's centreline FAF_DIST_M before the landing point. Commands follow
// docs/icd/ground-station-protocol.md (route ..., btn fms, env elev, geo origin, start).

import { h, setText, setClass, isNum, storageGet, storageSet, CanvasBox, fmt } from './util.js';
import * as geo from './geo.js';
import * as airports from './airports.js';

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
  ALT_MIN: 60, // cruise height above the departure, m
  ALT_MAX: 3000,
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
});

const TYPES = [['flyby', 'FLY-BY'], ['flyover', 'FLY-OVER'], ['hover', 'HOVER']];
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
  constructor(pane, store, net, input) {
    this.store = store;
    this.net = net;
    this.input = input;
    this.visible = false;
    this.needDraw = true;
    this.lastDraw = 0;
    this.tiles = new Map();
    this.trail = [];
    this.follow = false;
    this.mis = null; // status.mission
    const saved = storageGet(MIS.STORE_KEY, {}) || {};
    this.plan = {
      dep: null,
      dest: null,
      rwy: typeof saved.rwy === 'string' ? saved.rwy : 'auto',
      alt: isNum(saved.alt) ? saved.alt : MIS.ALT_DEFAULT,
      spd: isNum(saved.spd) ? saved.spd : MIS.SPD_DEFAULT,
      type: 'flyby',
      wpts: Array.isArray(saved.wpts) ? saved.wpts.filter((w) => w && isNum(w.lat) && isNum(w.lon)).slice(0, MIS.USER_MAX) : [],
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
    airports.load().then(() => {
      if (saved.dep) this.setDeparture(saved.dep, false);
      if (saved.dest) this.setDestination(saved.dest);
      if (!saved.dep && !saved.dest) this._updatePlan();
    });
  }

  // ------------------------------------------------------------------ layout

  _build(p) {
    const grid = h('div', { class: 'cards fill mis-grid' });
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
    this.ui.alt.addEventListener('input', () => this._updatePlan());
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
    const row = (label, ...els) => h('div', { class: 'row' }, h('label', null, label), ...els);
    grid.append(card('Mission plan',
      row('FROM', dep.inp, dep.dl, this.ui.depName),
      row('TO', dest.inp, dest.dl, this.ui.destName),
      row('RUNWAY', this.ui.rwy, h('label', null, 'CRUISE'), this.ui.alt, h('span', { class: 'hint' }, 'm'), this.ui.spd, h('span', { class: 'hint' }, 'm/s')),
      row('CLICK', this.ui.type, h('button', { class: 'btn sm', onclick: () => this.clearWaypoints() }, 'CLEAR')),
      this.ui.wlist,
      this.ui.preview,
      h('div', { class: 'row' }, this.ui.start, this.ui.upload, this.ui.engage),
      this.ui.planMsg));

    // map
    this.ui.canvas = h('canvas', { class: 'mis-canvas' });
    this.box = new CanvasBox(this.ui.canvas);
    this.ui.followBtn = h('button', { class: 'btn sm', onclick: () => this._setFollow(!this.follow), title: 'Keep the aircraft in the middle of the map' }, 'FOLLOW');
    const mapHost = h('div', { class: 'mis-map' }, this.ui.canvas,
      h('div', { class: 'mis-attrib' }),
      h('div', { class: 'mis-mapbtns' },
        h('button', { class: 'btn sm', onclick: () => this.fit(), title: 'Show the whole route' }, 'FIT'),
        this.ui.followBtn,
        h('button', { class: 'btn sm', onclick: () => this._zoom(1) }, '+'),
        h('button', { class: 'btn sm', onclick: () => this._zoom(-1) }, '−')));
    mapHost.querySelector('.mis-attrib').innerHTML = MIS.ATTRIB_HTML;
    const mapCard = card('Map: click to add a waypoint, right-click one to delete it, drag to pan, wheel to zoom', mapHost);
    mapCard.classList.add('mis-mapcard');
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
      flags: field(kv, 'STATE'),
    };
    this.ui.reason = h('div', { class: 'hint mis-reason' });
    grid.append(card('Mission', kv, this.ui.reason));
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
    this._updatePlan();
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

  /** The route as the FMS will fly it: [{lat, lon, alt, spd, type, label}] (alt above the departure). */
  _route() {
    const P = this.plan;
    if (!P.dep || !P.dest) return { wpts: [], msg: 'Choose a departure and a destination.' };
    const alt = Math.max(MIS.ALT_MIN, Math.min(MIS.ALT_MAX, Number(this.ui.alt.value) || MIS.ALT_DEFAULT));
    const spd = Math.max(MIS.SPD_MIN, Math.min(MIS.SPD_MAX, Number(this.ui.spd.value) || MIS.SPD_DEFAULT));
    P.alt = alt;
    P.spd = spd;
    const last = P.wpts.length ? P.wpts[P.wpts.length - 1] : P.dep;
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
    const landAlt = elevOf(P.dest) - elevOf(P.dep);
    const w = P.wpts.map((p, i) => ({ lat: p.lat, lon: p.lon, alt, spd, type: p.type || 'flyby', label: String(i + 1) }));
    w.push({ lat: faf.lat, lon: faf.lon, alt: Math.max(alt, landAlt + MIS.ALT_MIN), spd, type: 'flyby', label: 'FAF' });
    w.push({ lat: td.lat, lon: td.lon, alt: landAlt, spd: Math.min(spd, MIS.FINAL_SPD), type: 'land', label: P.dest.ident });
    let msg = '';
    let prev = P.dep;
    for (const p of w) {
      if (geo.distanceBearing(prev.lat, prev.lon, p.lat, p.lon).dist < MIS.LEG_MIN_M) msg = `Waypoint ${p.label} is closer than ${MIS.LEG_MIN_M} m to the one before it.`;
      prev = p;
    }
    if (w.length > MIS.ROUTE_MAX) msg = `At most ${MIS.USER_MAX} waypoints.`;
    return { wpts: w, rwy: rwyId, crs, msg };
  }

  _updatePlan() {
    const r = this._route();
    this.planned = r;
    const P = this.plan;
    storageSet(MIS.STORE_KEY, {
      dep: P.dep && P.dep.ident, dest: P.dest && P.dest.ident, rwy: P.rwy, alt: P.alt, spd: P.spd,
      wpts: P.wpts.map((p) => ({ lat: +p.lat.toFixed(6), lon: +p.lon.toFixed(6), type: p.type })),
    });
    // waypoint list
    const wl = this.ui.wlist;
    wl.textContent = '';
    P.wpts.forEach((p, i) => {
      wl.append(h('span', { class: 'mis-wchip', title: `${p.lat.toFixed(5)}, ${p.lon.toFixed(5)}` },
        `${i + 1} ${(TYPES.find((t) => t[0] === p.type) || TYPES[0])[1]}`,
        h('button', { class: 'btn sm', onclick: () => { P.wpts.splice(i, 1); this._updatePlan(); }, title: 'Delete' }, '×')));
    });
    if (!P.wpts.length) wl.append(h('span', { class: 'hint' }, 'No waypoints: direct to the final approach fix.'));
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
      setText(this.ui.preview, `${P.dep.ident} → ${P.dest.ident}  ${(dist / 1000).toFixed(1)} km  about ${fmtDur(t)} min\n` +
        `cruise ${Math.round(P.alt)} m above ${P.dep.ident} (${Math.round(P.alt + elevOf(P.dep))} m MSL), ${P.spd} m/s\n` +
        `final ${(MIS.FAF_DIST_M / 1000).toFixed(1)} km to runway ${r.rwy || '-'} (${Math.round(r.crs)}° true), ${r.wpts.length} waypoints`);
    } else {
      setText(this.ui.preview, r.msg);
    }
    this._planState(r.msg);
    this.needDraw = true;
  }

  /** Whether the simulator origin is at the departure. */
  _atDeparture() {
    const o = geo.getOrigin();
    const d = this.plan.dep;
    return !!d && geo.distanceBearing(o.lat, o.lon, d.lat, d.lon).dist < 1 && Math.abs(o.elev - +elevOf(d).toFixed(1)) < 0.5;
  }

  _planState(msg) {
    const r = this.planned || { wpts: [] };
    const ok = r.wpts.length > 0 && !msg;
    const atDep = this._atDeparture();
    this.ui.upload.disabled = !ok || !atDep;
    this.ui.start.disabled = !this.plan.dep;
    setText(this.ui.start, this.plan.dep ? `START AT ${this.plan.dep.ident}` : 'START AT DEP');
    let hint = msg || '';
    if (!hint && this.plan.dep && !atDep) hint = `Press START AT ${this.plan.dep.ident}: the route is measured from the departure.`;
    setText(this.ui.planMsg, hint);
  }

  // ------------------------------------------------------------------ commands

  send(c) {
    return this.net.send(c);
  }

  startAtDeparture() {
    const d = this.plan.dep;
    if (!d) return;
    const elev = +elevOf(d).toFixed(1);
    geo.setOrigin({ lat: d.lat, lon: d.lon, elev, name: d.ident });
    this.send(`env elev ${elev}`); // simulators without geo origin
    this.send(`geo origin ${d.lat.toFixed(6)} ${d.lon.toFixed(6)} ${elev} ${d.ident}`); // older simulators reject it: harmless
    const r = this.planned && this.planned.wpts.length ? this.planned.wpts[0] : null;
    const hdg = r ? Math.round(geo.distanceBearing(d.lat, d.lon, r.lat, r.lon).brg) % 360 : 0;
    this.send(`start ground_run hdg=${hdg}`);
    this.input.onReset('ground');
    this.trail = [];
    this._updatePlan();
  }

  upload() {
    const r = this._route();
    if (!r.wpts.length || r.msg || !this._atDeparture()) return;
    const cmds = ['route clear'];
    for (const p of r.wpts) {
      const l = geo.toLocal(p.lat, p.lon);
      cmds.push(`route add ${l.n.toFixed(1)} ${l.e.toFixed(1)} ${p.alt.toFixed(1)} ${p.spd.toFixed(1)} ${p.type}`);
    }
    cmds.push('route activate');
    for (const c of cmds) this.send(c);
  }

  engage() {
    if (this.mis && this.mis.engaged) {
      this.send('btn fms');
      return;
    }
    this.input.coll = MIS.DETENT;
    setTimeout(() => this.send('route engage'), MIS.ENGAGE_DELAY_MS);
  }

  // ------------------------------------------------------------------ status

  _status(s) {
    const m = s && s.mission;
    const upId = m && m.uploaded ? m.uploaded.id : null;
    if (upId !== null && upId !== this.upId && !this.plan.dep && !this.plan.dest) this.fitPending = true; // a route from elsewhere
    this.upId = upId;
    this.mis = m || null;
    const P = this.ui.p;
    if (!m) {
      setText(P.phase, '---');
      setText(this.ui.reason, 'This simulator does not report missions.');
      return;
    }
    setText(P.phase, m.phase);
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
    if (!pts.length && up.length) pts.push(geo.getOrigin(), ...up.map((w) => geo.toGeo(w.n, w.e)));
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
    c.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      down = { x: e.offsetX, y: e.offsetY, lat: this.view.lat, lon: this.view.lon, drag: false };
      c.setPointerCapture(e.pointerId);
    });
    c.addEventListener('pointermove', (e) => {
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
      if (!down) return;
      const wasDrag = down.drag;
      down = null;
      if (wasDrag) return;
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
    return { lat: g.lat, lon: g.lon, n, e, psi: this.store.get('sim.psi') };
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

    // airports and runways
    for (const ap of [this.plan.dep, this.plan.dest]) {
      if (!ap) continue;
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
      const pts = up.map((w) => geo.toGeo(w.n, w.e));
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
