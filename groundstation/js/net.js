// WebSocket link to the simulator (docs/icd/ground-station-protocol.md).
// JSON messages in, one plain-text command per frame out. Reconnects every 2 s. Binary messages
// (the camera picture, for clients that sent `cam watch on`) are passed on as 'binary' events.

import { Emitter } from './store.js';

const RECONNECT_MS = 2000;

function defaultUrl() {
  const p = new URLSearchParams(location.search).get('ws');
  if (p) {
    if (/^wss?:\/\//.test(p)) return p;
    return 'ws://' + p + (p.includes('/') ? '' : '/ws');
  }
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  return `${proto}//${location.host || 'localhost:8080'}/ws`;
}

export class Net extends Emitter {
  constructor(store) {
    super();
    this.store = store;
    this.url = defaultUrl();
    this.ws = null;
    this.state = 'idle'; // idle | connecting | open | closed
    this._timer = 0;
  }

  get open() {
    return !!this.ws && this.ws.readyState === 1;
  }

  connect() {
    clearTimeout(this._timer);
    this._setState('connecting');
    let ws;
    try {
      ws = new WebSocket(this.url);
    } catch (err) {
      this._setState('closed');
      this._retry();
      return;
    }
    this.ws = ws;
    ws.binaryType = 'arraybuffer';
    ws.onopen = () => {
      if (this.ws === ws) this._setState('open');
    };
    ws.onmessage = (ev) => {
      if (this.ws !== ws) return;
      if (typeof ev.data !== 'string') {
        this.emit('binary', ev.data);
        return;
      }
      let m;
      try {
        m = JSON.parse(ev.data);
      } catch {
        return;
      }
      this._dispatch(m);
    };
    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.ws = null;
      this._setState('closed');
      this._retry();
    };
    ws.onerror = () => {
      /* onclose follows */
    };
  }

  /** Send one command string. Returns true when it was handed to the socket. */
  send(cmd) {
    const ok = this.open;
    if (ok) this.ws.send(cmd);
    if (!cmd.startsWith('in ')) this.emit('tx', { cmd, ok });
    return ok;
  }

  _retry() {
    clearTimeout(this._timer);
    this._timer = setTimeout(() => this.connect(), RECONNECT_MS);
  }

  _setState(s) {
    this.state = s;
    this.emit('state', s);
  }

  _dispatch(m) {
    const S = this.store;
    switch (m && m.type) {
      case 'schema':
        S.setSchema(m);
        break;
      case 'frame':
        S.pushFrame(m);
        break;
      case 'status':
        S.setStatus(m);
        break;
      case 'event':
        S.addEvent(m);
        break;
      case 'bus':
        S.bus = m;
        S.emit('bus', m);
        break;
      case 'maint_reply':
        S.emit('maint', m);
        break;
      case 'scenarios':
        S.scenarios = m;
        S.emit('scenarios', m);
        break;
      case 'os_config':
        S.osConfig = m;
        S.emit('os_config', m);
        break;
      case 'bit_config':
        S.bitConfig = m;
        S.emit('bit_config', m);
        break;
      case 'pad':
        S.emit('pad', m);
        break;
      case 'app':
        S.emit('app', m); // the AZOS app (docs/icd/ground-station-protocol.md, "AZOS app")
        break;
      default:
        break;
    }
  }
}
