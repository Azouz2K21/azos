// The AZOS app's windows (docs/icd/ground-station-protocol.md, "AZOS app"): the launcher, the
// telemetry window and the ground station pages the simulator opens in app windows (`ui open`)
// carry ?app=1 in their address. When the user quits AZOS the simulator sends
// {"type":"app","event":"quit"}: an app window shows that AZOS has quit and closes itself. A page
// opened by hand (no app=1) is left alone: the simulator may keep running.

import { h } from './util.js';

export const APP_CLOSE_MS = 1500; // the quit message is shown this long before the window closes

const CSS = `
.app-quit { position: fixed; inset: 0; z-index: 1000; display: flex; align-items: center; justify-content: center;
  background: rgba(2, 4, 6, .88); color: #f1f5f7; font: 600 22px "Segoe UI", Roboto, Arial, sans-serif; text-align: center; }
.app-quit small { display: block; margin-top: 10px; font: 14px Consolas, monospace; color: #6f8494; }
`;

/** True when the page was opened by the AZOS app (?app=1). */
export function inApp() {
  return new URLSearchParams(location.search).get('app') === '1';
}

function overlay(text, sub) {
  if (!document.getElementById('app-quit-css')) {
    const st = document.createElement('style');
    st.id = 'app-quit-css';
    st.textContent = CSS;
    document.head.append(st);
  }
  let el = document.querySelector('.app-quit');
  if (!el) {
    el = h('div', { class: 'app-quit' });
    document.body.append(el);
  }
  el.replaceChildren(document.createTextNode(text), h('small', null, sub));
}

/** Follow the app messages of a page's store: quit shows a message and closes an app window. */
export function followApp(store) {
  store.on('app', (m) => {
    if (!m || m.event !== 'quit' || !inApp()) return; // a page opened by hand keeps working
    overlay('AZOS has quit', 'this window closes');
    setTimeout(() => window.close(), APP_CLOSE_MS);
  });
}
