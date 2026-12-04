// AZOS telemetry window (telemetry.html): the ground station's flight data for a second monitor,
// without the 3D view: FMA and primary flight display, engines and rotor, fuel and drive train,
// crew alerts, the map (route, flown path, obstacles), the flight computer lanes with the law,
// phase and injected faults, the mission progress and three live plots. It reuses the ground
// station's displays and sends no pilot input or flight command: it can be open next to the Unreal
// IG or the ground station without flying the aircraft.

import { Store } from './store.js';
import { Net } from './net.js';
import { PFD, FMA } from './pfd.js';
import { EngineDisplay, CasList } from './engines.js';
import { DrivetrainDisplay } from './drivetrain.js';
import { StripChart } from './charts.js';
import { MissionPanel } from './mission.js';
import * as geo from './geo.js';
import { ORIGIN_EPS_DEG, ORIGIN_EPS_M } from './world/world_config.js';
import { followApp } from './app_window.js';
import { OverlayLayer } from './overlay_layer.js';
import { installHelpKey } from './guide.js';
import { crashInfo } from './advice.js';
import { $, h, fmt, fmtAuto, fmtTime, isNum, reportError, setText, setClass } from './util.js';

const TM = Object.freeze({
  PLOT_WINDOW_S: 60, // plotted history
  PLOT_MS: 66, // plots redrawn at about 15 Hz
  TOPBAR_MS: 500,
  LANES: ['A', 'B', 'C'],
  // [title, signals]: height, speeds, rotor and drive-train torque
  PLOTS: [
    ['HEIGHT m', ['fcs.alt', 'fcs.cmd_alt', 'fcs.agl']],
    ['SPEED m/s', ['fcs.ias', 'fcs.gs', 'fcs.hdot']],
    ['ROTOR AND TORQUE %', ['fcs.nr', 'fcs.mgb_tq']],
  ],
});

const store = new Store();
const net = new Net(store);
followApp(store);

// ------------------------------------------------------------------------------- flight displays

const fma = new FMA($('#fma'), store);
const pfd = new PFD($('#pfd'), store);
const engines = new EngineDisplay($('#eng'), store);
const dt = new DrivetrainDisplay($('#dt'), store);
dt.visible = true;
// the CAS panel is wide here: why the selected or newest alert is on and what to do, inside it
const cas = new CasList($('#cas'), store, net, { aural: false, readOnly: true, advice: 'panel' });

// the controls and help card, when it is asked for in any window (F1 or ? here too)
const help = new OverlayLayer(document.body, store, { advice: false, notes: false, help: true });
help.root.classList.add('ov-fixed');
help.onHelpClick = () => net.send('ui help off');
installHelpKey(net, store, (what) => help.toggleLocalHelp(what));

// a crash: a banner with the reason and what was hit (status.crash; status.crashed of an older simulator)
const crashEl = { box: $('#tm-crash'), title: $('#tm-crash-title'), reason: $('#tm-crash-reason') };
store.on('status', (s) => {
  const c = crashInfo(s);
  crashEl.box.hidden = !c;
  if (!c) return;
  setText(crashEl.title, c.title);
  setText(crashEl.reason, c.text);
});

// map and mission progress: the mission panel in its view mode, its cards moved where they belong
const hidden = $('#tm-hidden');
const mission = new MissionPanel(hidden, store, net, null, { view: true });
mission.visible = true;
$('#tm-map').append(mission.ui.canvas.closest('.mis-mapcard'));
$('#tm-mis').append(mission.ui.p.phase.closest('.card'));

// the simulator's origin places the map (as the ground station's world card does)
store.on('status', (s) => {
  const g = s && s.geo;
  if (!g || !isNum(g.lat) || !isNum(g.lon)) return;
  const o = { lat: g.lat, lon: g.lon, elev: isNum(g.elev) ? g.elev : 0, name: g.name || '' };
  const c = geo.getOrigin();
  const same = Math.abs(o.lat - c.lat) < ORIGIN_EPS_DEG && Math.abs(o.lon - c.lon) < ORIGIN_EPS_DEG &&
    Math.abs(o.elev - (c.elev || 0)) < ORIGIN_EPS_M && o.name === (c.name || '');
  if (!same) geo.setOrigin(o);
  else geo.confirmOrigin();
});

// ------------------------------------------------------------------------------- plots

const plots = TM.PLOTS.map(([title, names]) => {
  const canvas = h('canvas');
  const head = h('div', { class: 'tm-plot-h' }, h('b', null, title));
  $('#tm-plots').append(h('div', { class: 'tm-plot' }, head, canvas));
  const chart = new StripChart(store, canvas, { timeLabels: true });
  const vals = names.map((n) => {
    chart.add(n);
    const s = chart.series.find((x) => x.name === n);
    const v = h('span', { class: 'mono' }, '---');
    head.append(h('span', null, h('i', { style: `background:${s.color}` }), n.replace(/^fcs\./, '').toUpperCase() + ' ', v));
    return { n, v };
  });
  return { chart, vals };
});

// ------------------------------------------------------------------------------- lanes

function field(kv, label) {
  const v = h('span', { class: 'fv' }, '---');
  kv.append(h('span', { class: 'fk' }, label), v);
  return v;
}

const lanesEl = h('div', { class: 'tm-lanes' });
const lanes = {};
for (const L of TM.LANES) {
  const badge = h('span', { class: 'badge' }, '---');
  const kv = h('div', { class: 'kv' });
  const f = { state: field(kv, 'STATE'), health: field(kv, 'HEALTH'), pbit: field(kv, 'PBIT'), cpu: field(kv, 'CPU %'),
    mis: field(kv, 'MISCOMPARES'), faults: field(kv, 'FAULTS') };
  const el = h('div', { class: 'tm-lane' }, h('h3', null, `LANE ${L}`, badge), kv);
  lanesEl.append(el);
  lanes[L] = { el, badge, f };
}
const fcc = {
  law: h('span', { class: 'fv big' }, '---'),
  phase: h('span', { class: 'fv big' }, '---'),
  inj: h('div', { class: 'tm-inj none' }, 'no injected faults'),
};
$('#tm-sys').append(lanesEl, h('div', { class: 'tm-fcc' },
  h('span', { class: 'fk' }, 'LAW'), fcc.law, h('span', { class: 'fk' }, 'PHASE'), fcc.phase, fcc.inj));

const STATE_CLS = { OPERATE: 'c-green', BOOT: 'c-cyan', PBIT: 'c-cyan', OFF: 'c-dim', FAILED: 'c-red', HALTED: 'c-red' };
const HEALTH_CLS = { OK: 'c-green', DEGRADED: 'c-amber', FAILED: 'c-red' };
const LAW_CLS = { NORMAL: 'c-green', DEGRADED: 'c-amber', DIRECT: 'c-red' };

store.on('status', (s) => {
  const list = Array.isArray(s.lanes) ? s.lanes : [];
  for (const L of TM.LANES) {
    const u = lanes[L];
    const ln = list.find((q) => String(q.id) === L);
    if (!ln) {
      setText(u.badge, 'NO DATA');
      setClass(u.badge, 'badge');
      continue;
    }
    const engaged = !!ln.engaged;
    const failed = ln.health === 'FAILED' || ln.state === 'FAILED' || ln.state === 'HALTED';
    setText(u.badge, engaged ? 'ENGAGED' : 'DISENGAGED');
    setClass(u.badge, 'badge ' + (engaged ? 'green' : ln.state === 'OFF' ? '' : 'amber'));
    setClass(u.el, 'tm-lane' + (failed ? ' failed' : engaged ? '' : ' disengaged'));
    setText(u.f.state, String(ln.state || '---'));
    setClass(u.f.state, 'fv ' + (STATE_CLS[ln.state] || ''));
    setText(u.f.health, String(ln.health || '---'));
    setClass(u.f.health, 'fv ' + (HEALTH_CLS[ln.health] || ''));
    setText(u.f.pbit, String(ln.pbit || '---'));
    setClass(u.f.pbit, 'fv ' + ({ PASS: 'c-green', FAIL: 'c-red' }[ln.pbit] || ''));
    setText(u.f.cpu, fmt(Number(ln.cpu_pct), 1));
    setText(u.f.mis, String(ln.miscompares ?? '---'));
    setClass(u.f.mis, 'fv' + (Number(ln.miscompares) > 0 ? ' c-amber' : ''));
    setText(u.f.faults, String(ln.faults ?? '---'));
    setClass(u.f.faults, 'fv' + (Number(ln.faults) > 0 ? ' c-amber' : ''));
  }
  const law = s.law || store.label('fcs.law') || '---';
  setText(fcc.law, law);
  setClass(fcc.law, 'fv big ' + (LAW_CLS[law] || ''));
  setText(fcc.phase, s.phase || store.label('fcs.phase') || '---');
  const inj = Array.isArray(s.injected) ? s.injected.map(String) : [];
  setText(fcc.inj, inj.length ? `INJECTED: ${inj.join(' · ')}` : 'no injected faults');
  setClass(fcc.inj, 'tm-inj' + (inj.length ? '' : ' none'));
  // top bar
  setText(tb.run, s.paused ? 'PAUSED' : `${Number(s.speed) || 1}×`);
  setClass(tb.run, 'mono' + (s.paused ? ' c-amber' : ''));
  setText(tb.phase, s.phase || '---');
  setText(tb.law, law);
  setClass(tb.law, 'mono ' + (LAW_CLS[law] || ''));
  const ig = s.ig || {};
  setText(tb.ig, ig.connected ? `LINKED${isNum(Number(ig.fps)) && Number(ig.fps) > 0 ? ' ' + Math.round(ig.fps) + ' FPS' : ''}` : ig.enabled ? 'WAITING' : 'OFF');
  setClass(tb.ig, 'mono' + (ig.connected ? ' c-green' : ig.enabled ? ' c-amber' : ' c-dim'));
  const g = s.geo;
  if (g && isNum(g.lat)) setText(tb.geo, `${g.name || 'origin'}  ${g.lat.toFixed(4)} ${g.lon.toFixed(4)}`);
  tb.launcher.hidden = false;
  appHost = !!s.app;
});

// ------------------------------------------------------------------------------- top bar

const tb = {
  dot: $('#conn-dot'),
  conn: $('#conn-text'),
  time: $('#tb-time'),
  run: $('#tb-run'),
  phase: $('#tb-phase'),
  law: $('#tb-law'),
  ig: $('#tb-ig'),
  geo: $('#tb-geo'),
  launcher: $('#tb-launcher'),
};
let appHost = false;
net.on('state', (s) => {
  setClass(tb.dot, 'dot' + (s === 'open' ? ' ok' : s === 'closed' ? ' bad' : ''));
  setText(tb.conn, s === 'open' ? 'CONNECTED' : s === 'closed' ? 'NO LINK - RETRY' : 'CONNECTING');
});
tb.launcher.addEventListener('click', (e) => {
  if (appHost) net.send('ui open launcher');
  else window.open('launcher.html', '_blank');
  e.currentTarget.blur();
});
$('#err-toast').addEventListener('click', (e) => {
  e.currentTarget.hidden = true;
  e.currentTarget.textContent = '';
});

// ------------------------------------------------------------------------------- loop

function step(name, fn) {
  try {
    fn();
  } catch (err) {
    reportError(name, err);
  }
}

let lastPlot = 0;
let lastBar = 0;
function loop(now) {
  step('PFD', () => pfd.draw(now));
  step('engine display', () => engines.draw(now));
  step('drive train', () => dt.draw(now));
  step('map', () => mission.tick(now));
  if (now - lastPlot >= TM.PLOT_MS) {
    lastPlot = now;
    step('plots', () => {
      for (const p of plots) {
        p.chart.draw(store.simT, TM.PLOT_WINDOW_S, null);
        for (const v of p.vals) setText(v.v, fmtAuto(store.get(v.n)));
      }
    });
  }
  if (now - lastBar >= TM.TOPBAR_MS) {
    lastBar = now;
    setText(tb.time, fmtTime(store.simT));
    document.body.classList.toggle('stale', store.stale);
  }
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
net.connect();

window.azosTelemetry = { store, net, fma, pfd, engines, dt, cas, mission, plots, help }; // for tests and debugging
