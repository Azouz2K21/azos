// Overlay page for external renderers (docs/icd/ground-station-protocol.md, "Overlay page"):
//
//   overlay.html[?ig=1][&ws=<host:port>][&bg=sky|ground|split|<css colour>]
//
// The pilot guidance of the flying view (overlay_layer.js) on a transparent background, to be
// composited over the image generator's picture: the advice card of the alert to read now, short
// state notes, and the controls and help card while "ui help" is on. It connects to the simulator
// like the display pages (net.js: the page's own host, or ?ws=) and draws nothing while there is
// nothing to say, also while the link is down. F1 or ? (when the page has the keyboard) asks the
// simulator for the help card, as the image generator's menu does.
//
// ?ig=1: the image generator shows the page. The page then never draws what the image generator
// draws itself: its crash screen (the page draws no crash card without the parameter either) and
// its "Loading scenery" (the layer is quiet while status.ig.solid.spot.pending is true, with or
// without the parameter) and its note on scenery that has not loaded (without the parameter the
// page shows that note while status.ig.no_scenery is true).
//
// ?bg= gives the page a background for tests and screenshots (a bright sky, dark ground, both, or
// a CSS colour); without it the page is transparent.

import { Store } from './store.js';
import { Net } from './net.js';
import { OverlayLayer } from './overlay_layer.js';
import { installHelpKey } from './guide.js';

const BACKGROUNDS = ['sky', 'ground', 'split'];

const q = new URLSearchParams(location.search);
const bg = q.get('bg');
if (bg && BACKGROUNDS.includes(bg)) document.body.classList.add(`bg-${bg}`);
else if (bg && (window.CSS && CSS.supports('color', bg))) document.body.style.background = bg;

const store = new Store();
const net = new Net(store);
const byIg = q.get('ig') === '1'; // composited by the image generator
const layer = new OverlayLayer(document.getElementById('host'), store,
  { advice: true, notes: true, help: true, quietWhileLoading: true, scenery: !byIg });
layer.onHelpClick = () => net.send('ui help off');
installHelpKey(net, store, (what) => layer.toggleLocalHelp(what));
net.connect();

window.azosOverlay = { store, net, layer, ig: byIg }; // for tests and debugging
