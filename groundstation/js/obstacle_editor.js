// MISSION tab, obstacle editor: draw blocks, cylinders, walls and channels on the map, select,
// move, rotate, resize and delete them, save and load named sets, and say whether the planner is
// told of them. The simulator holds the set (status.obstacles); every change is an `obs` command
// (docs/icd/ground-station-protocol.md, section "Obstacles"). The path the FMS's planner made
// round them (status.mission.fms.path) is drawn on top, with its state (status.mission.fms.plan);
// the obstacle the aircraft is too close to (status.mission.fms.prox) is marked.
//
// A HIDDEN obstacle (the HIDDEN tick for new shapes, or of the selected one: `hidden=1`) stands in
// the world and can be hit, but is not sent to the flight computers with the route: they know of
// it only when the forward cameras see it (docs/design/camera.md). It is drawn with a dashed edge.
//
// Map tools (MissionPanel): SELECT (click an obstacle; drag it to move it; drag the round handle to
// turn it), BLOCK (drag a rectangle; the height comes from NEW HEIGHT), CYL (drag from the centre
// out to the radius), WALL (drag, or click the two ends), CHANNEL (drag, or click the two ends of
// the centreline). Delete or right-click deletes; Esc cancels.

import { h, setText, setClass, isNum, fmt, isTyping } from './util.js';
import * as geo from './geo.js';
import { marginShown, showMargin } from './obstacles3d.js';

// ---- Editor constants (one block) -------------------------------------------------------------------
export const OBSED = Object.freeze({
  HEIGHT_DEFAULT: 60, // new block, cylinder or wall, m
  THICK_DEFAULT: 3, // new wall, m
  GAP_DEFAULT: 90, // new channel, m (the planner flies through 2 x 25 m margin and more)
  CH_HEIGHT_DEFAULT: 100, // new channel walls, m
  SIZE_MIN: 1, // smallest drawn length, width or wall length, m
  R_MIN: 0.5, // smallest drawn radius, m
  MARGIN_M: 25, // planner's lateral margin when neither it nor the simulator reports one
  HANDLE_PX: 22, // rotation handle beyond the end of the length axis, px
  HANDLE_R_PX: 6,
  PICK_PX: 6, // click tolerance round an obstacle, px
  DRAG_PX: 4,
  FILL: 'rgba(238, 232, 218, 0.9)', // light concrete, opaque enough to read on the map
  FILL_ROOF: 'rgba(170, 165, 155, 0.6)',
  FILL_HIDDEN: 'rgba(255, 99, 230, 0.32)', // a hidden obstacle: not sent to the flight computers
  EDGE_HIDDEN: '#ff63e6',
  EDGE: '#15191d',
  MIN_PX: 1.5, // a thin wall is drawn at least 2 x MIN_PX wide
  SEL: '#3ad7f5',
  LABEL: '#ffd27a',
  MARGIN: 'rgba(255, 90, 74, 0.85)',
  PATH: '#3ad7f5',
  PATH_ACTIVE: '#f1f5f7',
  AVOID: '#ffb526',
  PROX: '#ff4a3a', // the obstacle the aircraft is too close to
  OK: '#3ee45e',
  WARN: '#ffb526',
  SENSED: '#ff9d2e', // a sensed obstacle kept by the flight computers (the vision computer found it)
  SENSED_FILL: 'rgba(255, 157, 46, 0.18)',
});

const D2R = Math.PI / 180;
const SHAPE_NAME = { block: 'BLOCK', cyl: 'CYLINDER', wall: 'WALL', roof: 'ROOF' };
const PLAN_CLASS = { READY: 'c-green', PLANNING: 'c-white', HOLD: 'c-amber', FAILED: 'c-red', OFF: '' };
/** Why the planner failed (status.mission.fms.plan_err): [state text, what to do]. */
const PLAN_ERR = {
  GOAL: ['LANDING POINT BLOCKED', 'The landing point is inside an obstacle or its margin: move one of them and UPLOAD again.'],
  NO_PATH: ['NO PATH', 'The planner found no way round the obstacles: the FMS holds. Move or delete an obstacle and UPLOAD again.'],
  FULL: ['PATH TOO LONG', 'The path round the obstacles needs more points than the planner holds: simplify the course and UPLOAD again.'],
  WORK: ['SEARCH TOO LONG', 'The planner ran out of search effort: simplify the course and UPLOAD again.'],
};
const pathFlags = (p) => (Array.isArray(p.flags) ? p.flags : []);

/** Metres per screen pixel at a latitude on the map's zoom level. */
function mppAt(lat, z) {
  return (Math.cos(lat * D2R) * 2 * Math.PI * geo.WGS84_A) / (256 * 2 ** z);
}

const num = (v, min, max, step, title) => h('input', { type: 'number', value: v, min, max, step, title });

export class ObstacleEditor {
  /** p: the MissionPanel (map transforms, send, redraw). */
  constructor(p) {
    this.p = p;
    this.ob = null; // status.obstacles
    this.fms = null; // status.mission.fms (planner)
    this.cfg = null; // planner parameters (fms.plan_cfg)
    this.path = null; // the planner's last complete path
    this.pathWait = false; // a new path's pages are arriving
    this.proxId = 0; // obstacle the aircraft is too close to (0: none)
    this.sel = null; // { id } or { g }
    this.act = null; // pointer action in progress
    this.pending = null; // first point of a wall or channel drawn by two clicks
    this.hover = null; // cursor (local n, e) while a two-click shape waits
    this.expect = null; // ids and groups before an add: the new one is selected
    this.propsKey = '';
  }

  // ------------------------------------------------------------------ card

  card() {
    const u = (this.ui = {});
    u.count = h('span', { class: 'hint' }, '');
    u.knowOn = h('button', { class: 'btn sm', onclick: () => this.p.send('obs know on'), title: 'The flight computers are sent the obstacles with the route (UPLOAD)' }, 'ON');
    u.knowOff = h('button', { class: 'btn sm', onclick: () => this.p.send('obs know off'), title: 'The flight computers are sent an empty obstacle list: the route is flown as drawn' }, 'OFF');
    u.margin = h('button', { class: 'btn sm', onclick: () => this._toggleMargin(), title: 'Show the planner\'s danger margin round the obstacles, on the map and in the 3D view' }, 'MARGIN');
    u.h = num(OBSED.HEIGHT_DEFAULT, 1, 3000, 5, 'Height of a new block, cylinder or wall, m');
    u.thick = num(OBSED.THICK_DEFAULT, 1, 100, 1, 'Thickness of a new wall, m');
    u.gap = num(OBSED.GAP_DEFAULT, 2, 2000, 5, 'Gap between the walls of a new channel, m');
    u.chh = num(OBSED.CH_HEIGHT_DEFAULT, 1, 3000, 10, 'Height of the walls of a new channel, m');
    u.roof = h('input', { type: 'checkbox', title: 'A new channel has a roof (a tunnel): the planner treats it as solid' });
    u.hidden = h('input', { type: 'checkbox', title: 'New shapes are hidden: they stand in the world and can be hit, but are not sent to the flight computers with the route (the cameras have to see them)' });
    u.props = h('div', { class: 'obs-props' });
    u.setName = h('input', { type: 'text', placeholder: 'set name', class: 'obs-setname', spellcheck: 'false', title: 'Letters, digits, - and _' });
    u.sets = h('select', { title: 'Saved obstacle sets (the simulator\'s obstacles/ folder)' });
    u.plan = h('span', { class: 'fv' }, '---');
    u.planWhy = h('div', { class: 'hint' });
    u.near = h('span', { class: 'fv' }, '---');
    u.checks = h('div', { class: 'obs-checks' });
    u.hint = h('div', { class: 'hint obs-hint' });
    const kv = h('div', { class: 'kv two' }, h('span', { class: 'fk' }, 'PLAN'), u.plan, h('span', { class: 'fk' }, 'CLOSEST'), u.near);
    const c = h('div', { class: 'card obs-card' },
      h('h3', null, 'Obstacles', u.count),
      h('div', { class: 'row' }, h('label', null, 'PLANNER'), h('span', { class: 'seg' }, u.knowOn, u.knowOff), u.margin),
      h('div', { class: 'row' }, h('label', null, 'NEW'), h('span', { class: 'hint' }, 'H'), u.h, h('span', { class: 'hint' }, 'WALL'), u.thick,
        h('label', { class: 'obs-roof' }, u.hidden, ' HIDDEN')),
      h('div', { class: 'row' }, h('label', null, 'CHANNEL'), h('span', { class: 'hint' }, 'GAP'), u.gap, h('span', { class: 'hint' }, 'H'), u.chh,
        h('label', { class: 'obs-roof' }, u.roof, ' ROOF')),
      u.props,
      h('div', { class: 'row' }, h('label', null, 'SETS'), u.setName,
        h('button', { class: 'btn sm', onclick: () => this._save(), title: 'Save the obstacles under this name' }, 'SAVE'),
        u.sets, h('button', { class: 'btn sm', onclick: () => this._load(), title: 'Replace the obstacles with the saved set' }, 'LOAD'),
        h('button', { class: 'btn sm danger', onclick: () => this._clear(), title: 'Delete every obstacle' }, 'CLEAR')),
      kv, u.planWhy, u.checks, u.hint);
    this._renderProps(true);
    return c;
  }

  _toggleMargin() {
    showMargin(!marginShown());
    this.p.needDraw = true;
    this._refreshCard();
  }

  _save() {
    const n = this.ui.setName.value.trim();
    if (!/^[A-Za-z0-9_-]{1,47}$/.test(n)) {
      this.say('A set name is 1 to 47 letters, digits, - or _.');
      return;
    }
    this.p.send(`obs save ${n}`);
  }

  _load() {
    const n = this.ui.sets.value;
    if (n) this.p.send(`obs load ${n}`);
  }

  _clear() {
    if (this.ob && this.ob.list && this.ob.list.length && window.confirm('Delete every obstacle?')) {
      this.sel = null;
      this.p.send('obs clear');
    }
  }

  say(t) {
    setText(this.ui.hint, t);
  }

  /** Planner's lateral margin: from the planner, else the simulator's display value. */
  margin() {
    if (this.cfg && isNum(this.cfg.margin_m)) return this.cfg.margin_m;
    return this.ob && isNum(this.ob.margin) ? this.ob.margin : OBSED.MARGIN_M;
  }

  /** What the planner does with a channel. */
  channelVerdict(c) {
    if (c.roof && !(this.cfg && this.cfg.roof_solid === false)) return { text: 'ROOFED: SOLID, NOT FLOWN THROUGH', col: OBSED.WARN };
    const m = this.margin();
    return c.gap > 2 * m
      ? { text: `FLYABLE: GAP ${Math.round(c.gap)} m > 2 × ${fmt(m, 0)} m MARGIN`, short: 'THROUGH', col: OBSED.OK }
      : { text: `TOO NARROW: GAP ${Math.round(c.gap)} m ≤ 2 × ${fmt(m, 0)} m, FLOWN AROUND`, short: 'AROUND', col: OBSED.WARN };
  }

  // ------------------------------------------------------------------ status

  status(s) {
    this.ob = (s && s.obstacles) || null;
    const mf = (s && s.mission && s.mission.fms) || null;
    this.fms = mf;
    this.sensed = (s && s.mission && s.mission.sensed) || null; // kept by the flight computers
    this.cfg = (mf && mf.plan_cfg) || null;
    // a new path's pages take up to 3 s to arrive (path null): the previous one stays drawn
    if (!mf || mf.plan === 'OFF') this.path = null;
    else if (Array.isArray(mf.path)) this.path = mf.path;
    this.pathWait = !!mf && mf.plan !== 'OFF' && !Array.isArray(mf.path);
    // the planner names an obstacle by its index + 1 in the list uploaded (obstacles.up_ids)
    const ids = this.ob && Array.isArray(this.ob.up_ids) ? this.ob.up_ids : [];
    this.proxId = mf && mf.prox > 0 && mf.prox <= ids.length ? ids[mf.prox - 1] : 0;
    const ob = this.ob;
    if (ob && this.expect) {
      const nw = (ob.ch || []).find((c) => !this.expect.gs.has(c.g));
      const no = (ob.list || []).find((o) => !o.g && !this.expect.ids.has(o.id));
      if (nw) this.sel = { g: nw.g };
      else if (no) this.sel = { id: no.id };
      if (nw || no) this.expect = null;
    }
    if (this.sel && !this._selected()) this.sel = null;
    this._refreshCard(s);
    this.p.needDraw = true;
  }

  _refreshCard(s) {
    const u = this.ui;
    if (!u) return;
    const ob = this.ob;
    const list = ob && Array.isArray(ob.list) ? ob.list : [];
    const nHid = list.filter((o) => o.hid).length;
    setText(u.count, ob ? `${list.length} / ${ob.max || 32}${nHid ? `  (${nHid} hidden)` : ''}` : 'not reported by this simulator');
    const know = !ob || ob.know !== false;
    setClass(u.knowOn, 'btn sm' + (know ? ' on' : ''));
    setClass(u.knowOff, 'btn sm' + (!know ? ' on-amber' : ''));
    setClass(u.margin, 'btn sm' + (marginShown() ? ' on' : ''));
    // saved sets
    const sets = ob && Array.isArray(ob.sets) ? ob.sets : [];
    const key = sets.join('|');
    if (u.sets._k !== key) {
      const keep = u.sets.value;
      u.sets.textContent = '';
      for (const n of sets) u.sets.append(h('option', { value: n }, n));
      if (sets.includes(keep)) u.sets.value = keep;
      u.sets._k = key;
    }
    // planner state
    const f = this.fms;
    const plan = f && typeof f.plan === 'string' ? f.plan : null;
    const path = this.path || [];
    const err = plan === 'FAILED' ? PLAN_ERR[f.plan_err] || PLAN_ERR.NO_PATH : null;
    if (!plan) {
      setText(u.plan, 'no planner in this build');
      setClass(u.plan, 'fv');
    } else {
      let t = `${plan}${path.length ? `  ${path.length} points` : ''}`;
      if (err) t = `FAILED: ${err[0]}`;
      else if (this.pathWait) t = `${plan}: PATH ARRIVING`;
      setText(u.plan, t);
      setClass(u.plan, 'fv ' + (PLAN_CLASS[plan] || ''));
    }
    const mis = s ? s.mission : this.p.mis;
    let why = '';
    if (err) why = err[1];
    else if (ob && mis && mis.uploaded && ob.rev !== ob.up_rev) why = 'The obstacles changed after the last UPLOAD: press UPLOAD to send them.';
    else if (ob && !know) why = 'The planner is not told of the obstacles: the route is flown as drawn.';
    setText(u.planWhy, why);
    setClass(u.planWhy, 'hint' + (plan === 'FAILED' ? ' c-red' : why ? ' c-amber' : ''));
    // closest obstacle, collision
    if (ob && ob.collided) {
      setText(u.near, `COLLISION: ${ob.hit}`);
      setClass(u.near, 'fv c-red');
    } else if (this.proxId) {
      setText(u.near, `TOO CLOSE TO #${this.proxId}${isNum(ob.closest) ? `  ${fmt(ob.closest, 0)} m` : ''}`);
      setClass(u.near, 'fv c-red');
    } else if (ob && isNum(ob.closest)) {
      setText(u.near, `${fmt(ob.closest, 0)} m  #${ob.closest_id}`);
      setClass(u.near, 'fv ' + (ob.closest < this.margin() ? 'c-amber' : ''));
    } else {
      setText(u.near, '---');
      setClass(u.near, 'fv');
    }
    // scenario checks
    const checks = ob && Array.isArray(ob.checks) ? ob.checks : [];
    const ck = JSON.stringify(checks);
    if (u.checks._k !== ck) {
      u.checks._k = ck;
      u.checks.textContent = '';
      for (const c of checks) {
        const name = c.kind === 'landed' ? `LANDED WITHIN ${Math.round(c.r)} m` : 'NO COLLISION';
        const col = c.res === 'PASS' ? 'c-green' : c.res === 'FAIL' ? (c.pending ? 'c-amber' : 'c-red') : '';
        u.checks.append(h('div', { class: 'obs-check' },
          h('span', { class: 'fv ' + col }, `${c.res}`), ` ${name}`, c.pending ? h('span', { class: 'hint' }, ' (pending)') : null,
          h('div', { class: 'hint' }, c.text)));
      }
    }
    this._renderProps(false);
  }

  _selected() {
    if (!this.sel || !this.ob) return null;
    if (this.sel.g) {
      const c = (this.ob.ch || []).find((x) => x.g === this.sel.g);
      return c ? { kind: 'channel', c } : null;
    }
    const o = (this.ob.list || []).find((x) => x.id === this.sel.id);
    return o ? { kind: o.shape, o } : null;
  }

  // ------------------------------------------------------------------ properties

  _renderProps(force) {
    const u = this.ui;
    const s = this._selected();
    const key = s ? (s.c ? `g${s.c.g}` : `${s.o.id}`) : '';
    if (force || key !== this.propsKey) {
      this.propsKey = key;
      u.props.textContent = '';
      this.fields = {};
      if (!s) {
        u.props.append(h('div', { class: 'hint' }, 'SELECT tool: click an obstacle to edit it.'));
        return;
      }
      const target = s.c ? `g${s.c.g}` : String(s.o.id);
      const field = (label, k, min, max, step, title) => {
        const inp = num('', min, max, step, title);
        inp.addEventListener('change', () => {
          const v = Number(inp.value);
          if (isNum(v)) this.p.send(`obs move ${target} ${k}=${v}`);
        });
        this.fields[k] = inp;
        return [h('span', { class: 'hint' }, label), inp];
      };
      const title = s.c ? `CHANNEL g${s.c.g}` : `${SHAPE_NAME[s.o.shape] || s.o.shape} #${s.o.id}`;
      u.props.append(h('div', { class: 'row' }, h('label', { class: 'obs-seltitle' }, title),
        h('button', { class: 'btn sm danger', onclick: () => this.deleteSelected(), title: 'Delete (Del)' }, 'DELETE')));
      const row = (...k) => u.props.append(h('div', { class: 'row tight' }, ...k));
      if (s.kind === 'block') {
        row(...field('LEN', 'len', 1, 10000, 1, 'Length along the heading, m'), ...field('WID', 'wid', 1, 10000, 1, 'Width, m'),
          ...field('HDG', 'hdg', 0, 359, 1, 'Heading of the length, deg'));
      } else if (s.kind === 'cyl') {
        row(...field('R', 'r', 0.5, 5000, 1, 'Radius, m'));
      } else if (s.kind === 'wall') {
        row(...field('LEN', 'len', 1, 10000, 1, 'Length, m'), ...field('THICK', 'thick', 1, 100, 1, 'Thickness, m'),
          ...field('HDG', 'hdg', 0, 359, 1, 'Heading, deg'));
      } else if (s.kind === 'channel') {
        const roof = h('input', { type: 'checkbox', title: 'Roof over the channel' });
        roof.addEventListener('change', () => this.p.send(`obs move ${target} roof=${roof.checked ? 1 : 0}`));
        this.fields.roof = roof;
        row(...field('GAP', 'gap', 2, 2000, 5, 'Gap between the walls, m'), ...field('THICK', 'thick', 1, 100, 1, 'Wall thickness, m'),
          h('label', { class: 'obs-roof' }, roof, ' ROOF'));
        this.fields.verdict = h('div', { class: 'obs-verdict' });
        u.props.append(this.fields.verdict);
      }
      const hid = h('input', { type: 'checkbox', title: 'Hidden: not sent to the flight computers with the route' });
      hid.addEventListener('change', () => this.p.send(`obs move ${target} hidden=${hid.checked ? 1 : 0}`));
      this.fields.hidden = hid;
      row(...field('HEIGHT', 'height', 1, 3000, 5, 'From the bottom to the top, m'), ...field('BASE', 'base', 0, 3000, 5, 'Bottom above the ground, m'),
        h('label', { class: 'obs-roof' }, hid, ' HIDDEN'));
      this.fields.info = h('div', { class: 'hint' });
      u.props.append(this.fields.info);
    }
    if (!s) return;
    const F = this.fields;
    const put = (k, v) => {
      const inp = F[k];
      if (inp && document.activeElement !== inp && isNum(v)) inp.value = String(Math.round(v * 10) / 10);
    };
    if (F.hidden && document.activeElement !== F.hidden) F.hidden.checked = !!(s.c ? s.c.hid : s.o.hid);
    if (s.c) {
      const c = s.c;
      put('gap', c.gap);
      put('thick', c.thick);
      put('height', c.top - c.bot);
      put('base', c.bot - c.gnd);
      if (document.activeElement !== F.roof) F.roof.checked = !!c.roof;
      const v = this.channelVerdict(c);
      setText(F.verdict, v.text);
      F.verdict.style.color = v.col;
      const len = Math.hypot(c.n2 - c.n1, c.e2 - c.e1);
      setText(F.info, `${Math.round(len)} m long, walls ${Math.round(c.top - c.gnd)} m above the ground${c.hid ? '; hidden: not sent to the flight computers' : ''}`);
    } else {
      const o = s.o;
      put('len', 2 * o.hl);
      put('wid', 2 * o.hw);
      put('thick', 2 * o.hw);
      put('r', o.hl);
      put('hdg', o.hdg);
      put('height', o.top - o.bot);
      put('base', o.bot - o.gnd);
      setText(F.info, `N ${Math.round(o.n)} E ${Math.round(o.e)}, top ${Math.round(o.top - o.gnd)} m above the ground${o.hid ? '; hidden: not sent to the flight computers' : ''}`);
    }
  }

  deleteSelected() {
    const s = this._selected();
    if (!s) return;
    this.p.send(s.c ? `obs del g${s.c.g}` : `obs del ${s.o.id}`);
    this.sel = null;
    this._renderProps(true);
  }

  // ------------------------------------------------------------------ geometry

  /** Local north and east of a screen point. */
  _local(x, y) {
    const [lat, lon] = this.p._fromScreen(x, y);
    return geo.toLocal(lat, lon);
  }

  _screen(n, e) {
    const g = geo.toGeo(n, e);
    return this.p._toScreen(g.lat, g.lon);
  }

  _mpp() {
    return mppAt(this.p.view.lat, this.p.view.z);
  }

  /** Corners (local) of a box footprint, grown by m. */
  static corners(o, m = 0) {
    const c = Math.cos(o.hdg * D2R);
    const s = Math.sin(o.hdg * D2R);
    const L = o.hl + m;
    const W = o.hw + m;
    return [[L, W], [L, -W], [-L, -W], [-L, W]].map(([u, v]) => ({ n: o.n + u * c - v * s, e: o.e + u * s + v * c }));
  }

  /** Obstacle under a local point (tol: metres of slack); the topmost drawn. */
  _hit(p, tol) {
    const list = this.ob && Array.isArray(this.ob.list) ? this.ob.list : [];
    for (let i = list.length - 1; i >= 0; i--) {
      const o = list[i];
      const dn = p.n - o.n;
      const de = p.e - o.e;
      if (o.shape === 'cyl') {
        if (Math.hypot(dn, de) <= o.hl + tol) return o;
      } else {
        const c = Math.cos(o.hdg * D2R);
        const s = Math.sin(o.hdg * D2R);
        if (Math.abs(dn * c + de * s) <= o.hl + tol && Math.abs(de * c - dn * s) <= o.hw + tol) return o;
      }
    }
    return null;
  }

  /** Centre, heading and half length of the selection (for its rotation handle). */
  _axis(sel) {
    if (!sel) return null;
    if (sel.c) {
      const c = sel.c;
      const hl = Math.hypot(c.n2 - c.n1, c.e2 - c.e1) / 2;
      return { n: (c.n1 + c.n2) / 2, e: (c.e1 + c.e2) / 2, hdg: Math.atan2(c.e2 - c.e1, c.n2 - c.n1) / D2R, hl };
    }
    if (sel.o.shape === 'cyl' || sel.o.shape === 'roof') return null;
    return { n: sel.o.n, e: sel.o.e, hdg: sel.o.hdg, hl: sel.o.hl };
  }

  _handle(sel) {
    const a = this._axis(sel);
    if (!a) return null;
    const d = a.hl + OBSED.HANDLE_PX * this._mpp();
    return { n: a.n + d * Math.cos(a.hdg * D2R), e: a.e + d * Math.sin(a.hdg * D2R), a };
  }

  // ------------------------------------------------------------------ pointer (tools)

  /** A pointer press with an editor tool; true when it is taken. */
  down(tool, x, y) {
    const p = this._local(x, y);
    const mpp = this._mpp();
    if (tool === 'select') {
      const sel = this._selected();
      const hd = this._handle(sel);
      if (hd) {
        const [hx, hy] = this._screen(hd.n, hd.e);
        if (Math.hypot(hx - x, hy - y) <= OBSED.HANDLE_R_PX + 4) {
          this.act = { kind: 'rotate', axis: hd.a, hdg: hd.a.hdg, x, y };
          return true;
        }
      }
      const o = this._hit(p, OBSED.PICK_PX * mpp);
      if (!o) {
        if (this.sel) {
          this.sel = null;
          this._renderProps(true);
          this.p.needDraw = true;
        }
        return false; // the map pans
      }
      this.sel = o.g ? { g: o.g } : { id: o.id };
      this._renderProps(true);
      this.act = { kind: 'move', from: p, d: { n: 0, e: 0 }, x, y, drag: false };
      this.p.needDraw = true;
      return true;
    }
    if (tool === 'block' || tool === 'cyl' || tool === 'wall' || tool === 'channel') {
      this.act = { kind: 'draw', tool, a: this.pending || p, b: p, x, y, drag: false, two: !!this.pending };
      return true;
    }
    return false;
  }

  move(x, y, buttons) {
    const p = this._local(x, y);
    if (!this.act) {
      if (this.pending) {
        this.hover = p;
        this.p.needDraw = true;
      }
      return;
    }
    const A = this.act;
    if (!A.drag && Math.hypot(x - A.x, y - A.y) >= OBSED.DRAG_PX) A.drag = true;
    if (A.kind === 'draw') A.b = p;
    else if (A.kind === 'move') A.d = { n: p.n - A.from.n, e: p.e - A.from.e };
    else if (A.kind === 'rotate') A.hdg = (Math.atan2(p.e - A.axis.e, p.n - A.axis.n) / D2R + 360) % 360;
    this.p.needDraw = true;
  }

  up(x, y) {
    const A = this.act;
    this.act = null;
    if (!A) return;
    this.p.needDraw = true;
    if (A.kind === 'move') {
      if (A.drag && (Math.abs(A.d.n) > 0.05 || Math.abs(A.d.e) > 0.05)) {
        const s = this._selected();
        if (s) this.p.send(`obs move ${s.c ? `g${s.c.g}` : s.o.id} dn=${A.d.n.toFixed(2)} de=${A.d.e.toFixed(2)}`);
      }
      return;
    }
    if (A.kind === 'rotate') {
      const s = this._selected();
      if (!s || !A.drag) return;
      if (s.c) {
        const ax = A.axis;
        const c = Math.cos(A.hdg * D2R);
        const sn = Math.sin(A.hdg * D2R);
        const p1 = { n: ax.n - ax.hl * c, e: ax.e - ax.hl * sn };
        const p2 = { n: ax.n + ax.hl * c, e: ax.e + ax.hl * sn };
        this.p.send(`obs move g${s.c.g} n1=${p1.n.toFixed(2)} e1=${p1.e.toFixed(2)} n2=${p2.n.toFixed(2)} e2=${p2.e.toFixed(2)}`);
      } else {
        this.p.send(`obs move ${s.o.id} hdg=${A.hdg.toFixed(1)}`);
      }
      return;
    }
    // drawing
    const a = A.a;
    const b = A.b;
    const two = A.tool === 'wall' || A.tool === 'channel';
    if (!A.drag && two && !A.two) {
      this.pending = a; // first end; the next click is the other
      this.hover = a;
      this.say(`${A.tool === 'wall' ? 'WALL' : 'CHANNEL'}: click the other end (Esc cancels).`);
      return;
    }
    this.pending = null;
    this.hover = null;
    this._create(A.tool, a, b);
  }

  /** Cancel a drawing in progress (Esc). */
  cancel() {
    this.act = null;
    this.pending = null;
    this.hover = null;
    this.p.needDraw = true;
  }

  _height(inp, dflt) {
    const v = Number(inp.value);
    return isNum(v) && v > 0 ? v : dflt;
  }

  _create(tool, a, b) {
    const H = this._height(this.ui.h, OBSED.HEIGHT_DEFAULT);
    const f = (v) => v.toFixed(1);
    const ob = this.ob || { list: [], ch: [] };
    const exp = { ids: new Set((ob.list || []).map((o) => o.id)), gs: new Set((ob.ch || []).map((c) => c.g)) };
    let cmd = null;
    if (tool === 'block') {
      const len = Math.abs(b.n - a.n);
      const wid = Math.abs(b.e - a.e);
      if (len < OBSED.SIZE_MIN || wid < OBSED.SIZE_MIN) {
        this.say('BLOCK: drag a rectangle on the map.');
        return;
      }
      cmd = `obs add block n=${f((a.n + b.n) / 2)} e=${f((a.e + b.e) / 2)} len=${f(len)} wid=${f(wid)} hdg=0 height=${H}`;
    } else if (tool === 'cyl') {
      const r = Math.hypot(b.n - a.n, b.e - a.e);
      if (r < OBSED.R_MIN) {
        this.say('CYL: drag from the centre out to the radius.');
        return;
      }
      cmd = `obs add cyl n=${f(a.n)} e=${f(a.e)} r=${f(r)} height=${H}`;
    } else {
      if (Math.hypot(b.n - a.n, b.e - a.e) < OBSED.SIZE_MIN) {
        this.say(`${tool.toUpperCase()}: the two ends are too close.`);
        return;
      }
      const ends = `n1=${f(a.n)} e1=${f(a.e)} n2=${f(b.n)} e2=${f(b.e)}`;
      if (tool === 'wall') {
        cmd = `obs add wall ${ends} thick=${this._height(this.ui.thick, OBSED.THICK_DEFAULT)} height=${H}`;
      } else {
        cmd = `obs add channel ${ends} gap=${this._height(this.ui.gap, OBSED.GAP_DEFAULT)} ` +
          `height=${this._height(this.ui.chh, OBSED.CH_HEIGHT_DEFAULT)} roof=${this.ui.roof.checked ? 1 : 0}`;
      }
    }
    if (this.ui.hidden.checked) cmd += ' hidden=1';
    this.expect = exp;
    this.p.send(cmd);
    this.say('');
  }

  /** Right-click: delete the obstacle under the cursor; true when there was one. */
  contextMenu(x, y) {
    const o = this._hit(this._local(x, y), OBSED.PICK_PX * this._mpp());
    if (!o) return false;
    this.p.send(o.g ? `obs del g${o.g}` : `obs del ${o.id}`);
    if (this.sel && (this.sel.id === o.id || (o.g && this.sel.g === o.g))) this.sel = null;
    this._renderProps(true);
    return true;
  }

  /** Keys while the MISSION tab is shown: Delete, Esc; true when used. */
  key(e) {
    if (isTyping(e.target)) return false;
    if (e.key === 'Delete' && this.sel) {
      this.deleteSelected();
      return true;
    }
    if (e.key === 'Escape' && (this.pending || this.act || this.sel)) {
      this.cancel();
      this.sel = null;
      this._renderProps(true);
      return true;
    }
    return false;
  }

  // ------------------------------------------------------------------ drawing

  /** Obstacles (under the route), then the planner's path. */
  draw(ctx) {
    const ob = this.ob;
    const list = ob && Array.isArray(ob.list) ? ob.list : [];
    const mpp = this._mpp();
    const A = this.act;
    const sel = this._selected();
    const moving = A && A.kind === 'move' && A.drag ? A.d : null;
    const rot = A && A.kind === 'rotate' && A.drag ? A : null;
    const isSel = (o) => !!sel && ((sel.c && o.g === sel.c.g) || (sel.o && sel.o.id === o.id));
    const showMargin = marginShown();
    const m = this.margin();

    const shape = (o, grow, dn, de, hdgOver, pivot) => {
      let oo = o;
      if (dn || de) oo = { ...oo, n: oo.n + dn, e: oo.e + de };
      if (isNum(hdgOver)) {
        // turned about the pivot (a channel turns about its middle)
        const d = (hdgOver - pivot.hdg) * D2R;
        const rn = oo.n - pivot.n;
        const re = oo.e - pivot.e;
        oo = { ...oo, n: pivot.n + rn * Math.cos(d) - re * Math.sin(d), e: pivot.e + rn * Math.sin(d) + re * Math.cos(d), hdg: oo.hdg + (hdgOver - pivot.hdg) };
      }
      ctx.beginPath();
      if (oo.shape === 'cyl') {
        const [x, y] = this._screen(oo.n, oo.e);
        ctx.arc(x, y, Math.max(1.5, (oo.hl + grow) / mpp), 0, 2 * Math.PI);
      } else {
        const m = OBSED.MIN_PX * mpp; // thin walls stay visible zoomed out
        const box = grow > 0 ? oo : { ...oo, hl: Math.max(oo.hl, m), hw: Math.max(oo.hw, m) };
        ObstacleEditor.corners(box, grow).forEach((c, i) => {
          const [x, y] = this._screen(c.n, c.e);
          if (i) ctx.lineTo(x, y);
          else ctx.moveTo(x, y);
        });
        ctx.closePath();
      }
      return oo;
    };

    // danger margin
    if (showMargin && m > 0) {
      ctx.setLineDash([5, 4]);
      ctx.strokeStyle = OBSED.MARGIN;
      ctx.lineWidth = 1.2;
      for (const o of list) {
        if (o.shape === 'roof') continue;
        shape(o, m, 0, 0);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }
    // bodies
    for (const o of list) {
      const s = isSel(o);
      const pv = rot && s ? rot.axis : null;
      const oo = shape(o, 0, s && moving ? moving.n : 0, s && moving ? moving.e : 0, pv ? rot.hdg : undefined, pv);
      ctx.fillStyle = o.hid ? OBSED.FILL_HIDDEN : o.shape === 'roof' ? OBSED.FILL_ROOF : OBSED.FILL;
      ctx.fill();
      if (o.shape === 'roof') {
        ctx.save();
        ctx.clip();
        ctx.strokeStyle = 'rgba(40, 40, 40, 0.45)';
        ctx.lineWidth = 1;
        const [cx, cy] = this._screen(oo.n, oo.e);
        const R = (oo.hl + oo.hw) / mpp;
        for (let k = -R; k < R; k += 7) {
          ctx.beginPath();
          ctx.moveTo(cx + k - R, cy - R);
          ctx.lineTo(cx + k + R, cy + R);
          ctx.stroke();
        }
        ctx.restore();
        shape(o, 0, s && moving ? moving.n : 0, s && moving ? moving.e : 0, pv ? rot.hdg : undefined, pv);
      }
      const prox = this.proxId && (o.id === this.proxId || (o.g && list.some((x) => x.id === this.proxId && x.g === o.g)));
      ctx.strokeStyle = prox ? OBSED.PROX : s ? OBSED.SEL : o.hid ? OBSED.EDGE_HIDDEN : OBSED.EDGE;
      ctx.lineWidth = prox ? 3.5 : s ? 2.5 : o.hid ? 1.8 : 1.2;
      if (o.hid) ctx.setLineDash([5, 3]);
      ctx.stroke();
      ctx.setLineDash([]);
    }
    if (this.proxId) {
      const o = list.find((x) => x.id === this.proxId);
      if (o) {
        const [x, y] = this._screen(o.n, o.e);
        this.p._label(ctx, 'TOO CLOSE', x - 30, y - 10, OBSED.PROX);
      }
    }
    // labels: height of each; channels by their middle
    const chs = ob && Array.isArray(ob.ch) ? ob.ch : [];
    for (const o of list) {
      if (o.g) continue;
      const [x, y] = this._screen(o.n, o.e);
      this.p._label(ctx, `${Math.round(o.top - o.gnd)} m`, x - 12, y + 4, OBSED.LABEL);
      if (o.hid) this.p._label(ctx, 'HIDDEN', x - 20, y + 17, OBSED.EDGE_HIDDEN);
    }
    for (const c of chs) {
      const [x, y] = this._screen((c.n1 + c.n2) / 2, (c.e1 + c.e2) / 2);
      const v = this.channelVerdict(c);
      this.p._label(ctx, `${Math.round(c.top - c.gnd)} m  gap ${Math.round(c.gap)} m`, x - 40, y - 4, OBSED.LABEL);
      this.p._label(ctx, c.roof ? 'ROOFED' : v.short, x - 22, y + 10, v.col);
      if (c.hid) this.p._label(ctx, 'HIDDEN', x - 20, y + 23, OBSED.EDGE_HIDDEN);
    }
    // rotation handle of the selection
    if (sel && !moving) {
      const hd = this._handle(sel);
      if (hd) {
        const a = rot ? { ...hd.a, hdg: rot.hdg } : hd.a;
        const d = a.hl + OBSED.HANDLE_PX * mpp;
        const hn = a.n + d * Math.cos(a.hdg * D2R);
        const he = a.e + d * Math.sin(a.hdg * D2R);
        const [x0, y0] = this._screen(a.n, a.e);
        const [x1, y1] = this._screen(hn, he);
        ctx.strokeStyle = OBSED.SEL;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(x0, y0);
        ctx.lineTo(x1, y1);
        ctx.stroke();
        ctx.fillStyle = '#04070a';
        ctx.beginPath();
        ctx.arc(x1, y1, OBSED.HANDLE_R_PX, 0, 2 * Math.PI);
        ctx.fill();
        ctx.stroke();
      }
    }
    // a shape being drawn
    const D = A && A.kind === 'draw' ? A : this.pending ? { tool: this.pendingTool, a: this.pending, b: this.hover || this.pending } : null;
    if (D && D.a && D.b) this._drawPreview(ctx, D, mpp);
  }

  _drawPreview(ctx, D, mpp) {
    const { a, b } = D;
    const tool = D.tool || this.p.tool;
    ctx.save();
    ctx.setLineDash([4, 3]);
    ctx.strokeStyle = OBSED.SEL;
    ctx.fillStyle = 'rgba(58, 215, 245, 0.15)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    if (tool === 'block') {
      const o = { n: (a.n + b.n) / 2, e: (a.e + b.e) / 2, hl: Math.abs(b.n - a.n) / 2, hw: Math.abs(b.e - a.e) / 2, hdg: 0 };
      ObstacleEditor.corners(o).forEach((c, i) => {
        const [x, y] = this._screen(c.n, c.e);
        if (i) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
      });
      ctx.closePath();
    } else if (tool === 'cyl') {
      const [x, y] = this._screen(a.n, a.e);
      ctx.arc(x, y, Math.hypot(b.n - a.n, b.e - a.e) / mpp, 0, 2 * Math.PI);
    } else {
      const len = Math.hypot(b.n - a.n, b.e - a.e);
      const hdg = Math.atan2(b.e - a.e, b.n - a.n) / D2R;
      const ctr = { n: (a.n + b.n) / 2, e: (a.e + b.e) / 2, hl: len / 2, hdg };
      const parts = [];
      if (tool === 'wall') {
        parts.push({ ...ctr, hw: this._height(this.ui.thick, OBSED.THICK_DEFAULT) / 2 });
      } else {
        const gap = this._height(this.ui.gap, OBSED.GAP_DEFAULT);
        const t = 5;
        const off = (gap + t) / 2;
        const rn = -Math.sin(hdg * D2R);
        const re = Math.cos(hdg * D2R);
        for (const sgn of [-1, 1]) parts.push({ ...ctr, n: ctr.n + sgn * off * rn, e: ctr.e + sgn * off * re, hw: t / 2 });
      }
      for (const o of parts) {
        ObstacleEditor.corners(o).forEach((c, i) => {
          const [x, y] = this._screen(c.n, c.e);
          if (i) ctx.lineTo(x, y);
          else ctx.moveTo(x, y);
        });
        ctx.closePath();
      }
    }
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }

  /** The planner's path (status.mission.fms.path; the last complete one while a new one
      arrives): avoidance points marked, climb-over legs labelled, the leg to the active point
      white, a line from the aircraft to that point. */
  /** The sensed obstacles the flight computers keep (status.mission.sensed): dashed orange boxes
      with their identity and top; a top that was never seen is marked "OPEN". */
  drawSensed(ctx) {
    const sn = this.sensed;
    if (!sn || !Array.isArray(sn.boxes)) return;
    ctx.save();
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 2;
    for (const b of sn.boxes) {
      if (![b.n, b.e, b.hl, b.hw, b.hdg].every(isNum)) continue;
      const h = b.hdg * D2R;
      const c = Math.cos(h);
      const s = Math.sin(h);
      const pts = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, w]) =>
        this._screen(b.n + a * b.hl * c - w * b.hw * s, b.e + a * b.hl * s + w * b.hw * c));
      ctx.beginPath();
      pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
      ctx.closePath();
      ctx.fillStyle = OBSED.SENSED_FILL;
      ctx.fill();
      ctx.strokeStyle = OBSED.SENSED;
      ctx.stroke();
      const [x, y] = this._screen(b.n, b.e);
      this.p._label(ctx, `SENSED ${b.id} ${b.open ? 'OPEN' : `▲${Math.round(b.top)} m`}`, x + 8, y - 8, OBSED.SENSED);
    }
    ctx.restore();
  }

  drawPath(ctx) {
    const f = this.fms;
    const path = this.path || [];
    if (path.length < 1) return;
    const pts = path.filter((p) => isNum(p.n) && isNum(p.e)).map((p) => ({ ...p, xy: this._screen(p.n, p.e) }));
    const leg = f && isNum(f.path_leg) ? f.path_leg : -1;
    const ac = this.p._aircraft();
    if (ac && leg >= 0 && leg < pts.length && !this.pathWait) {
      ctx.save();
      ctx.setLineDash([3, 4]);
      ctx.strokeStyle = OBSED.PATH_ACTIVE;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(...this._screen(ac.n, ac.e));
      ctx.lineTo(...pts[leg].xy);
      ctx.stroke();
      ctx.restore();
    }
    ctx.globalAlpha = this.pathWait ? 0.45 : 1;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1];
      const b = pts[i];
      const active = i === leg;
      ctx.strokeStyle = active ? OBSED.PATH_ACTIVE : OBSED.PATH;
      ctx.lineWidth = active ? 3.5 : 2.5;
      ctx.beginPath();
      ctx.moveTo(...a.xy);
      ctx.lineTo(...b.xy);
      ctx.stroke();
      if (isNum(a.alt) && isNum(b.alt) && (pathFlags(b).includes('climb') || b.alt - a.alt > 5)) {
        const [x, y] = [(a.xy[0] + b.xy[0]) / 2, (a.xy[1] + b.xy[1]) / 2];
        this.p._label(ctx, `▲ ${Math.round(b.alt)} m`, x + 6, y - 6, OBSED.PATH);
      }
    }
    for (const p of pts) {
      const [x, y] = p.xy;
      ctx.beginPath();
      if (pathFlags(p).includes('avoid') || p.avoid === true) {
        ctx.fillStyle = OBSED.AVOID;
        ctx.moveTo(x, y - 6);
        ctx.lineTo(x + 6, y);
        ctx.lineTo(x, y + 6);
        ctx.lineTo(x - 6, y);
        ctx.closePath();
      } else {
        ctx.fillStyle = OBSED.PATH;
        ctx.arc(x, y, 3, 0, 2 * Math.PI);
      }
      ctx.fill();
    }
    ctx.globalAlpha = 1;
  }
}
