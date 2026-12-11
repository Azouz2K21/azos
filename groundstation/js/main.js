// AZOS ground station entry point: builds every view, wires the top bar and runs the display loop.
//
// ?view=off: no 3D view (the AZOS app's mission and scenario windows, docs/icd/ground-station-
// protocol.md "AZOS app"): the panels and the flight data only; the page sends no pilot input and
// is named after its tab (the app finds its window by that title).

import { Store } from './store.js';
import { Net } from './net.js';
import { PFD, FMA } from './pfd.js';
import { EngineDisplay, CasList } from './engines.js';
import { Input } from './input.js';
import { Panels } from './panels.js';
import { followApp } from './app_window.js';
import { OverlayLayer } from './overlay_layer.js';
import { installHelpKey } from './guide.js';
import { CameraWindow } from './camera_view.js';
import { $, fmtTime, isTyping, reportError, setText, setClass } from './util.js';
import { CAMERA } from './visual_config.js';

const params = new URLSearchParams(location.search);
const viewOff = params.get('view') === 'off';
const VIEW_OFF_TITLES = { mis: 'AZOS Mission & Obstacles', scn: 'AZOS Scenarios' };

const store = new Store();
const net = new Net(store);

let scene = null;
if (viewOff) {
  document.body.classList.add('view-off');
  document.title = VIEW_OFF_TITLES[params.get('tab')] || document.title;
  $('#view3d').hidden = true;
} else {
  const { Scene3D } = await import('./scene3d.js'); // three.js and the world: only with the 3D view
  scene = new Scene3D($('#view3d'), store);
}
const fma = new FMA($('#fma'), store);
const pfd = new PFD($('#pfd'), store);
const engines = new EngineDisplay($('#eng'), store);
const cas = new CasList($('#cas'), store, net);
const input = new Input(net, store, $('#input-ind'), { fly: !viewOff });
const panels = new Panels($('#tabs'), $('#tab-body'), store, net, input);
followApp(store);

// pilot guidance: the state notes over the 3D view (what a press did: "ENGINES: FLY", "HOVER not
// available: on the ground") and the controls and help card over the page (F1 or ?, or "ui help
// on" from any window). The advice of the alerts is on the CAS panel.
const notes = viewOff ? null : new OverlayLayer($('#view3d'), store, { advice: false, notes: true, help: false });
const help = new OverlayLayer(document.body, store, { advice: false, notes: false, help: true });
help.root.classList.add('ov-fixed');
help.onHelpClick = () => net.send('ui help off');
installHelpKey(net, store, (what) => help.toggleLocalHelp(what));

// ---------------------------------------------------------------- top bar
const tb = {
  dot: $('#conn-dot'),
  conn: $('#conn-text'),
  time: $('#tb-time'),
  run: $('#tb-run'),
  rx: $('#tb-rx'),
  fps: $('#tb-fps'),
  inp: $('#tb-input'),
  tx: $('#tb-tx'),
  pause: $('#tb-pause'),
};

net.on('state', (s) => {
  setClass(tb.dot, 'dot' + (s === 'open' ? ' ok' : s === 'closed' ? ' bad' : ''));
  setText(tb.conn, s === 'open' ? 'CONNECTED' : s === 'closed' ? 'NO LINK - RETRY' : 'CONNECTING');
});
net.on('tx', ({ cmd, ok }) => {
  setText(tb.tx, ok ? cmd : `${cmd}  (not sent: offline)`);
  setClass(tb.tx, 'mono tx' + (ok ? '' : ' bad'));
});

// why the simulation is paused (status.pause.by)
const PAUSE_WHY = {
  ig_menu: "by the IG's menu: close it in the IG (Esc, OPTIONS) or RESUME here",
  ig_start_check: 'the IG is checking the start spot',
  ground_station: 'from a ground station page',
  controller: 'from the controller (OPTIONS)',
  command: 'by a command or a scenario',
};
const pauseBanner = $('#pause-banner');
const ownerBanner = $('#owner-banner');
let ownerTaken = null;
$('#pause-resume').addEventListener('click', () => net.send('sim resume'));
$('#owner-open').addEventListener('click', () => {
  if (ownerTaken) window.open(`${location.protocol}//${location.hostname}:${ownerTaken.port}/`, '_blank');
});
$('#owner-take').addEventListener('click', () => {
  if (ownerTaken && ownerTaken.addr) net.send(`ig connect ${ownerTaken.addr}`);
});
store.on('status', (s) => {
  const app = s.app || {};
  setText($('#tb-sim'), app.port ? `:${app.port} PID ${app.pid}` : `:${location.port}`);
  const by = (s.pause && s.pause.by) || '';
  pauseBanner.hidden = !s.paused || !!s.crashed;
  setText($('#pause-why'), PAUSE_WHY[by] || 'the simulation is stopped');
  const ig = s.ig || {};
  ownerTaken = !ig.enabled && ig.taken_by ? ig.taken_by : null;
  ownerBanner.hidden = !ownerTaken;
  if (ownerTaken) {
    setText($('#owner-why'), `the IG at ${ownerTaken.addr} shows the simulator on port ${ownerTaken.port} (PID ${ownerTaken.pid})`);
  }
});

const banner = $('#crash-banner');
const crashReason = $('#crash-reason');
const crashTitle = $('#crash-banner .crash-title');
store.on('status', (s) => {
  setText(tb.run, s.paused ? 'PAUSED' : `${Number(s.speed) || 1}×`);
  tb.run.title = s.paused ? `Paused ${PAUSE_WHY[(s.pause && s.pause.by) || ''] || ''}` : '';
  setClass(tb.run, 'mono' + (s.paused ? ' paused' : ''));
  setText(tb.pause, s.paused ? 'RESUME' : 'PAUSE');
  banner.hidden = !s.crashed;
  if (s.crashed) {
    // an obstacle hit (status.obstacles.collided) is named as such
    const hit = !!(s.obstacles && s.obstacles.collided);
    setText(crashTitle, hit ? 'COLLISION' : 'CRASHED');
    banner.classList.toggle('collision', hit);
    setText(crashReason, s.crash_reason || 'no reason given');
  }
});
store.on('schema', () => {
  banner.hidden = true;
});
// forward camera: a floating window with the left camera's live picture (?camera=1 opens it)
const camwin = new CameraWindow(net, store);
const tbCamera = $('#tb-camera');
tbCamera.addEventListener('click', () => {
  setClass(tbCamera, 'btn sm' + (camwin.toggle() ? ' on' : ''));
  tbCamera.blur();
});
if (params.get('camera') === '1') tbCamera.click();
tb.pause.addEventListener('click', () => {
  const paused = store.status && store.status.paused;
  net.send(paused ? 'sim resume' : 'sim pause');
  tb.pause.blur();
});
banner.addEventListener('click', (e) => {
  const b = e.target.closest('[data-reset]');
  if (b) panels.resetSim(b.dataset.reset);
});

// camera (V, the camera button, or R1 on a gamepad)
// glance at the panel in the cockpit view (P: tap to toggle, or hold; D-pad left on a gamepad), here
// and in the image generator's cockpit view ("ig glance": each one turns its view; a press held
// GLANCE.HOLD_S or longer that turned it to the panel turns it back on release, as here)
const igGlance = { at: null, on: false };
const igCockpit = () => {
  const ig = (store.status && store.status.ig) || {};
  return !!ig.connected && ig.ig_view === 'cockpit';
};
window.addEventListener('keydown', (e) => {
  if (e.code === 'KeyP' && !e.repeat && !isTyping(e.target) && !e.ctrlKey && !e.metaKey && !e.altKey) {
    if (scene) scene.glanceKey(true);
    if (!igCockpit()) return;
    net.send('ig glance');
    igGlance.on = !igGlance.on;
    igGlance.at = performance.now();
  }
});
window.addEventListener('keyup', (e) => {
  if (e.code !== 'KeyP') return;
  if (scene) scene.glanceKey(false);
  if (igGlance.at !== null && igGlance.on && igCockpit() && performance.now() - igGlance.at >= CAMERA.COCKPIT.GLANCE.HOLD_S * 1000) {
    net.send('ig glance');
    igGlance.on = false;
  }
  igGlance.at = null;
});
if (scene) {
  input.onCamera = () => scene.cycleCamera();
  $('#cam-btn').addEventListener('click', (e) => {
    scene.cycleCamera();
    e.currentTarget.blur();
  });
  window.addEventListener('keydown', (e) => {
    if (e.code === 'KeyV' && !e.repeat && !isTyping(e.target) && !e.ctrlKey && !e.metaKey && !e.altKey) scene.cycleCamera();
  });
  input.onGlance = () => scene.toggleGlance();
  const camParam = params.get('cam');
  if (camParam) {
    const i = ['chase', 'cockpit', 'orbit', 'tower'].indexOf(camParam.toLowerCase());
    if (i >= 0) scene.setMode(i);
  }
}

$('#err-toast').addEventListener('click', (e) => {
  e.currentTarget.hidden = true;
  e.currentTarget.textContent = '';
});

// ---------------------------------------------------------------- display loop
let last = performance.now();
let frames = 0;
let statT = last;
let lastSeq = 0;

function step(name, fn) {
  try {
    fn();
  } catch (err) {
    reportError(name, err);
  }
}

function loop(now) {
  const dt = Math.min(0.1, Math.max(0, (now - last) / 1000));
  last = now;
  if (scene) step('3D view', () => scene.update(dt, now));
  step('PFD', () => pfd.draw(now));
  step('engine display', () => engines.draw(now));
  if (scene) step('inceptor indicator', () => input.drawIndicator());
  step('panels', () => panels.tick(now));
  frames++;
  if (now - statT >= 500) {
    const span = (now - statT) / 1000;
    setText(tb.fps, String(Math.round(frames / span)));
    setText(tb.rx, `${Math.round((store.frameSeq - lastSeq) / span)} Hz`);
    lastSeq = store.frameSeq;
    frames = 0;
    statT = now;
    setText(tb.time, fmtTime(store.simT));
    document.body.classList.toggle('stale', store.stale);
    setText(tb.inp, input.sourceText);
    setClass(tb.inp, 'mono' + (input.focused ? '' : ' c-amber'));
  }
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
net.connect();

// handle for debugging from the browser console
window.gs = { store, net, scene, pfd, fma, engines, cas, input, panels, buses: panels.bus, camwin, notes, help };
