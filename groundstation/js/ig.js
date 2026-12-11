// Image generator (the Unreal Engine IG over CIGI 3.3, docs/icd/cigi-ig.md): a badge in the top
// bar and a card with the link, the IG's terrain answer, the ground contact and the view buttons. Reads the "ig"
// object of the status message; sends "ig view <name>".

import { h, fmt, isNum, setText, setClass } from './util.js';

const VIEWS = [['cockpit', 'COCKPIT'], ['chase', 'CHASE'], ['orbit', 'ORBIT'], ['tower', 'TOWER'], ['free', 'FREE']];
const HOT_STALE_S = 2; // the simulator uses an answer for 2 s

/** Top bar badge: IG off, waiting for the IG, or connected with its frame rate. */
function badge() {
  const dot = h('span', { class: 'dot' });
  const text = h('span', { class: 'mono' }, 'OFF');
  const item = h('div', { class: 'tb-item', title: 'Image generator (CIGI): ig connect <host:port> or --ig' },
    h('span', { class: 'lbl' }, 'IG'), dot, text);
  const bar = document.getElementById('topbar');
  const before = bar && bar.querySelector('.tb-item.grow');
  if (bar) bar.insertBefore(item, before || null);
  return { dot, text };
}

/** The IG card for the WEATHER / SIM tab; also adds the top bar badge. */
export function igCard(store, send) {
  const top = badge();
  const kv = h('div', { class: 'kv' });
  const f = {};
  const field = (key, label) => {
    f[key] = h('span', { class: 'fv' }, '---');
    kv.append(h('span', { class: 'fk' }, label), f[key]);
  };
  field('link', 'LINK');
  field('owner', 'FED BY');
  field('addr', 'IG ADDRESS');
  field('fps', 'IG FRAMES');
  field('lat', 'ROUND TRIP');
  field('hot', 'IG TERRAIN');
  field('agl', 'HEIGHT ABOVE IT');
  field('ground', 'GROUND CONTACT');
  field('err', 'ERRORS');
  field('origin', 'ORIGIN');

  const views = h('div', { class: 'seg' });
  const viewBtns = {};
  for (const [id, label] of VIEWS) {
    viewBtns[id] = h('button', { class: 'btn', onclick: () => send(`ig view ${id}`) }, label);
    views.append(viewBtns[id]);
  }
  const card = h('div', { class: 'card', style: 'grid-column: 1 / -1' },
    h('h3', null, 'Image generator (Unreal Engine, CIGI 3.3)'),
    kv,
    h('div', { class: 'row' }, h('label', null, 'VIEW'), views),
    h('p', { class: 'hint' }, 'Start the IG with ig\\unreal\\run_ig.bat, then "ig connect 127.0.0.1:47100" (or start the simulator with --ig). The simulator\'s ground follows the terrain the IG draws: what you see is what you hit ("ig ground off": the simulator\'s own terrain). Controller R1: next view; OPTIONS (or Esc in the IG): the IG\'s menu.'));

  store.on('status', (s) => {
    const ig = s && s.ig;
    const app = (s && s.app) || {};
    if (!ig || !ig.enabled) {
      const t = ig && ig.taken_by;
      setClass(top.dot, 'dot' + (t ? ' bad' : ''));
      setText(top.text, t ? `TAKEN BY :${t.port}` : 'OFF');
      setText(f.link, ig ? (t ? 'closed: another simulator took the IG' : 'off') : 'not reported by this simulator');
      setText(f.owner, t ? `the simulator on port ${t.port} (PID ${t.pid})` : '---');
      for (const k of ['addr', 'fps', 'lat', 'hot', 'agl', 'ground', 'err', 'origin']) setText(f[k], '---');
      for (const id in viewBtns) viewBtns[id].classList.remove('on');
      return;
    }
    const ok = !!ig.connected;
    setClass(top.dot, 'dot ' + (ok ? 'ok' : 'bad'));
    setText(top.text, ok ? `${fmt(ig.fps, 0)} Hz` : 'NO IG');
    setText(f.link, ok ? 'connected' : 'waiting for the IG');
    setText(f.owner, ig.owner === false ? 'another simulator on this computer still holds the IG'
      : `this simulator${app.port ? ` (port ${app.port}, PID ${app.pid})` : ''}`);
    setText(f.addr, ig.addr ? `${ig.addr}${isNum(ig.local_port) ? ` (from port ${ig.local_port})` : ''}` : '---');
    setText(f.fps, ok ? `${fmt(ig.fps, 1)} Hz, frame ${ig.ig_frame}` : '---');
    setText(f.lat, ok && isNum(ig.latency_ms) ? `${fmt(ig.latency_ms, 1)} ms` : '---');
    const hot = ig.hot || {};
    const fresh = hot.valid && isNum(hot.age) && hot.age < HOT_STALE_S;
    setText(f.hot, fresh ? `${fmt(hot.msl, 2)} m MSL` : hot.valid === false ? 'no terrain there' : '---');
    setText(f.agl, fresh && isNum(hot.agl) ? `${fmt(hot.agl, 1)} m` : '---');
    const g = ig.ground || {};
    setText(f.ground, g.source === 'ig' ? `IG terrain (${fmt(g.corr, 1)} m from the simulator's)` : g.source ? "the simulator's terrain" : '---');
    setText(f.err, isNum(ig.errors) ? String(ig.errors) : '---');
    const o = ig.origin;
    setText(f.origin, o && isNum(o.lat) ? `${fmt(o.lat, 5)} ${fmt(o.lon, 5)}, ${fmt(o.elev, 1)} m` : '---');
    for (const id in viewBtns) viewBtns[id].classList.toggle('on', id === ig.view);
  });
  return card;
}
