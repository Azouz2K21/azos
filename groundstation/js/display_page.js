// Display-only page for external renderers (docs/icd/ground-station-protocol.md, "Display page"):
//
//   display.html?d=pfd|nd|eng|cas[&w=<px>&h=<px>][&ws=<host:port>]
//
// Draws exactly one live display with the cockpit's drawing code (displays.js) on a canvas of a
// fixed w x h pixels (default DISPLAYS.PX[d]), scaled to fill the window without distortion, on a
// black, opaque background. It connects to the simulator like the main page (net.js: the page's own
// host, or ?ws=) and sends nothing. While the link is down it shows NO LINK over the picture; a bad
// parameter shows an error instead of a display.

import { Store } from './store.js';
import { Net } from './net.js';
import { FixedDisplay, DISPLAY_KINDS } from './displays.js';
import { DISPLAYS } from './visual_config.js';

const msg = document.getElementById('msg');

function show(text, cls) {
  msg.textContent = text;
  msg.className = cls;
  msg.hidden = false;
}

/** { kind, w, h } from the query string; throws with a message for the page on a bad value. */
function parse(search) {
  const q = new URLSearchParams(search);
  const d = q.get('d');
  const kind = (d || '').toLowerCase();
  if (!DISPLAY_KINDS.includes(kind)) {
    throw new Error(`d= must be one of ${DISPLAY_KINDS.join(', ')} (got ${d === null ? 'nothing' : `'${d}'`})`);
  }
  const [dw, dh] = DISPLAYS.PX[kind];
  const px = (name, def) => {
    const s = q.get(name);
    if (s === null || s === '') return def;
    const v = Number(s);
    if (!Number.isInteger(v) || v < DISPLAYS.MIN_PX || v > DISPLAYS.MAX_PX) {
      throw new Error(`${name}= must be a whole number of pixels from ${DISPLAYS.MIN_PX} to ${DISPLAYS.MAX_PX} (got '${s}')`);
    }
    return v;
  };
  return { kind, w: px('w', dw), h: px('h', dh) };
}

function start({ kind, w, h }) {
  document.title = `AZOS ${kind.toUpperCase()}`;
  const store = new Store();
  const net = new Net(store);
  const disp = new FixedDisplay(kind, store, w, h);
  disp.canvas.id = 'display';
  document.body.appendChild(disp.canvas);
  net.on('state', (s) => {
    if (s === 'open') msg.hidden = true;
    else show(`NO LINK  ${net.url}`, 'link');
  });
  net.connect();
  const frame = (now) => {
    disp.draw(now);
    requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
  window.azosDisplay = { kind, w, h, store, net, display: disp }; // for tests and debugging
}

let opts = null;
try {
  opts = parse(location.search);
} catch (err) {
  show(`DISPLAY PAGE: ${err.message}`, 'error');
}
if (opts) start(opts);
