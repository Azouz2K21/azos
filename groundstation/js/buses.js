// BUS tab: the avionics buses of one lane as the simulator sees them on the wires
// (docs/icd/avionics-buses.md). The simulator streams, at 5 Hz while a lane is watched
// (`bus watch <lane>`), a {"type":"bus"} message with the load and counters of every bus, the
// latest frame of every identifier, the new frames since the last message (capped), the lane's
// HAL bus fault counters and records, its CBIT results and the status of every catalogue label and CAN
// message (CAN-A actuator bus, CAN-B engine and airframe bus) as the lane's HAL sees it. The
// status message carries the CBIT results of all three lanes. Bus faults are injected with
// `bus <bus> <lane> <fault> [v]`.

import { h, isNum, setText, setClass, storageGet, storageSet } from './util.js';

const LANES = ['A', 'B', 'C'];
const LOG_MAX = 600; // frames kept in the scrolling log
const SHOW_MAX = 250; // rows drawn
const DRAW_MS = 200; // redraw at most this often

// faults each bus accepts (sim/devices/buses.c k_allowed) and their default values
const A429_FAULTS = ['ber', 'drop', 'babble', 'label', 'ssm', 'ncd', 'sdi', 'off'];
const BUS_FAULTS = {
  ahrs: A429_FAULTS, adc: A429_FAULTS, ra: A429_FAULTS, gnss: A429_FAULTS, wrap: ['ber', 'drop', 'off'],
  can: ['ber', 'drop', 'babble', 'stuck', 'crc', 'rci', 'dlc', 'echo', 'off', 'busoff'],
  canb: ['ber', 'drop', 'babble', 'stuck', 'crc', 'rci', 'dlc', 'echo', 'off', 'busoff'],
  cane: ['ber', 'drop', 'babble', 'stuck', 'crc', 'rci', 'dlc', 'echo', 'off', 'busoff'],
  ccdl: ['ber', 'drop', 'babble', 'off'], imu: ['ber', 'stuck', 'off'], ain: ['ber', 'off'], mag: ['ber', 'off'],
  i2c: ['ber', 'nack'], board: ['temp', 'volt', 'current', 'fram'], din: ['switch'],
};
const FAULT_VALUE = {
  ber: ['1e-3', 'bit error rate'], drop: ['0.5', 'probability'], babble: ['0.5', 'probability'],
  nack: ['1', 'probability'], temp: ['110', 'deg C'], volt: ['20', 'V'], current: ['3.5', 'A'],
  switch: ['1', 'engine 1|2, 3 rotor brake'], fram: ['7', 'page'],
};
const FAULT_HINT = {
  ber: 'random bit errors on the wire', drop: 'frames lost', babble: 'a node transmits garbage',
  stuck: 'repeats its last frame (frozen counter)', label: 'wrong label', ssm: 'SSM failure warning',
  ncd: 'SSM no computed data (a sensor without a measurement)',
  sdi: 'SDI of another installation', off: 'wire open', busoff: 'controller driven bus-off',
  crc: 'wrong E2E CRC', rci: 'wrong RCI', dlc: 'wrong length', echo: 'no self-reception',
  nack: 'devices do not acknowledge', temp: 'board temperature', volt: 'rail voltage',
  current: 'lane current', fram: 'flip a byte in an NVM page', switch: 'engine switch (1, 2) or rotor brake lever (3), both contacts',
};
const LEVEL_TEXT = ['PASS', 'WARN', 'FAIL'];
// message status (busmon.c msgs_json) and its colour
const MSG_CLASS = {
  OK: 'green', TX: '', NONE: '', NCD: 'amber', INVALID: 'amber', REJECT: 'amber', STALE: 'red', SSM: 'red',
};
const MSG_HINT = {
  OK: 'fresh and valid', TX: 'sent by this lane', NONE: 'never received', NCD: 'no computed data',
  INVALID: 'the node reports its data invalid', REJECT: 'frames rejected by the end-to-end check',
  STALE: 'older than its timeout (3 intervals)', SSM: 'failure warning or functional test',
};
const LEVEL_CLASS = ['green', 'amber', 'red'];

function select(options, value) {
  const s = h('select', null, options.map((o) => h('option', { value: o }, o)));
  s.value = value;
  return s;
}

function pct(x) {
  return isNum(x) ? `${(100 * x).toFixed(1)}` : '--';
}

function secs(t) {
  return isNum(t) ? t.toFixed(4) : '--';
}

export class BusPanel {
  constructor(pane, store, net) {
    this.store = store;
    this.net = net;
    this.visible = false;
    this.lane = storageGet('azos.gs.bus.lane', 'A');
    if (!LANES.includes(this.lane)) this.lane = 'A';
    this.paused = false;
    this.view = 'log'; // log | latest | msgs
    this.filter = '';
    this.log = []; // [t, bus, id, hex, len, decoded, err]
    this.msg = null;
    this.dirty = true;
    this.lastDraw = 0;
    this.rows = 0; // frames received
    this._build(pane);

    store.on('bus', (m) => this._onBus(m));
    store.on('status', (s) => this._onStatus(s));
    net.on('state', (s) => {
      if (s === 'open' && this.visible) this._watch();
    });
  }

  // ------------------------------------------------------------------ layout

  _build(p) {
    const grid = h('div', { class: 'cards fill bus-grid' });
    p.append(grid);

    // left: lane, buses, controller
    this.laneSeg = h('div', { class: 'seg' });
    this.laneBtns = {};
    for (const l of LANES) {
      const b = h('button', { class: 'btn', onclick: () => this.setLane(l) }, `LANE ${l}`);
      this.laneBtns[l] = b;
      this.laneSeg.append(b);
    }
    this.busBody = h('tbody');
    this.canInfo = h('div', { class: 'mono' });
    this.ageText = h('span', { class: 'hint' });
    grid.append(h('div', { class: 'card bus-col' },
      h('h3', null, 'Buses', this.ageText),
      h('div', { class: 'row' }, this.laneSeg),
      h('div', { class: 'bus-scroll' },
        h('table', { class: 'bus-table' },
          h('thead', null, h('tr', null, h('th', null, 'BUS'), h('th', null, 'LOAD %'), h('th', null, 'FR/S'),
            h('th', null, 'FRAMES'), h('th', null, 'ERR'), h('th', null, 'FAULT'))),
          this.busBody)),
      this.canInfo,
      this._injector()));

    // middle: frames
    this.viewSeg = h('div', { class: 'seg' },
      h('button', { class: 'btn', onclick: () => this.setView('log') }, 'LOG'),
      h('button', { class: 'btn', onclick: () => this.setView('latest') }, 'LATEST PER ID'),
      h('button', { class: 'btn', onclick: () => this.setView('msgs') }, 'MESSAGES'));
    this.pauseBtn = h('button', { class: 'btn', onclick: () => this.setPaused(!this.paused) }, 'PAUSE');
    this.filterIn = h('input', { type: 'text', class: 'bus-filter', placeholder: 'filter: bus, id, text', spellcheck: 'false' });
    this.filterIn.addEventListener('input', () => {
      this.filter = this.filterIn.value.trim().toLowerCase();
      this.dirty = true;
    });
    this.frameCount = h('span', { class: 'hint' });
    this.frameHead = h('tr');
    this.frameBody = h('tbody');
    grid.append(h('div', { class: 'card bus-col' },
      h('h3', null, 'Frames', this.frameCount),
      h('div', { class: 'row' }, this.viewSeg, this.pauseBtn, this.filterIn,
        h('button', { class: 'btn sm', onclick: () => { this.log = []; this.dirty = true; } }, 'CLEAR')),
      h('div', { class: 'bus-scroll frames' },
        h('table', { class: 'bus-table frames' }, h('thead', null, this.frameHead), this.frameBody))));

    // right: CBIT and HAL faults
    this.cbitBody = h('tbody');
    this.faultBody = h('tbody');
    this.recBody = h('tbody');
    grid.append(h('div', { class: 'card bus-col' },
      h('h3', null, 'CBIT'),
      h('div', { class: 'bus-scroll cbit' },
        h('table', { class: 'bus-table' },
          h('thead', null, h('tr', null, h('th', null, 'TEST'), h('th', null, 'PERIOD'), h('th', null, 'LAST S'),
            h('th', null, 'RUNS'), h('th', null, 'FAILS'), h('th', null, 'DETAIL'), h('th', null, 'A B C'))),
          this.cbitBody)),
      h('h3', null, 'HAL bus faults'),
      h('div', { class: 'bus-scroll faults' },
        h('table', { class: 'bus-table' },
          h('thead', null, h('tr', null, h('th', null, 'CODE'), h('th', null, 'NAME'), h('th', null, 'COUNT'))),
          this.faultBody),
        h('table', { class: 'bus-table recs' },
          h('thead', null, h('tr', null, h('th', null, 'T S'), h('th', null, 'CODE'), h('th', null, 'SEV'),
            h('th', null, 'WHERE'), h('th', null, 'DETAIL'))),
          this.recBody))));

    this.setView(this.view);
    this.setLane(this.lane, false);
  }

  _injector() {
    const sBus = select(Object.keys(BUS_FAULTS), 'can');
    const sFault = select(BUS_FAULTS.can, 'ber');
    const val = h('input', { type: 'text', class: 'bus-val', value: '1e-3', spellcheck: 'false' });
    const unit = h('span', { class: 'hint' });
    const preview = h('div', { class: 'code' });
    const cmd = () => {
      const v = val.value.trim();
      const tail = FAULT_VALUE[sFault.value] && v !== '' ? ` ${v}` : '';
      return `bus ${sBus.value} ${this.lane} ${sFault.value}${tail}`;
    };
    const upd = () => {
      const fv = FAULT_VALUE[sFault.value];
      val.disabled = !fv;
      setText(unit, fv ? fv[1] : '');
      setText(preview, cmd());
      preview.title = FAULT_HINT[sFault.value] || '';
    };
    sBus.addEventListener('change', () => {
      const list = BUS_FAULTS[sBus.value];
      sFault.replaceChildren(...list.map((o) => h('option', { value: o }, o)));
      sFault.value = list[0];
      val.value = (FAULT_VALUE[list[0]] || [''])[0];
      upd();
    });
    sFault.addEventListener('change', () => {
      val.value = (FAULT_VALUE[sFault.value] || [''])[0];
      upd();
    });
    val.addEventListener('input', upd);
    this._updInjector = upd;
    upd();
    return h('div', { class: 'bus-inject' },
      h('div', { class: 'row' }, h('label', null, 'INJECT'), sBus, sFault, val, unit),
      preview,
      h('div', { class: 'row' },
        h('button', { class: 'btn warn', onclick: () => this.net.send(cmd()) }, 'INJECT ON LANE'),
        h('button', { class: 'btn sm', onclick: () => this.net.send(`bus ${sBus.value} ${this.lane} none`) }, 'RESTORE'),
        h('button', { class: 'btn sm danger', onclick: () => this.net.send('bus clear') }, 'CLEAR ALL')));
  }

  // ------------------------------------------------------------------ control

  setVisible(v) {
    if (v === this.visible) return;
    this.visible = v;
    if (v) {
      this._watch();
      this.dirty = true;
    } else {
      this.net.send('bus watch off');
    }
  }

  setLane(l, send = true) {
    this.lane = l;
    storageSet('azos.gs.bus.lane', l);
    for (const k of LANES) this.laneBtns[k].classList.toggle('on', k === l);
    this.log = [];
    this.msg = null;
    this.dirty = true;
    if (this._updInjector) this._updInjector();
    if (send && this.visible) this._watch();
  }

  setView(v) {
    this.view = v;
    const [a, b, c] = this.viewSeg.children;
    a.classList.toggle('on', v === 'log');
    b.classList.toggle('on', v === 'latest');
    c.classList.toggle('on', v === 'msgs');
    const heads = {
      log: ['TIME S', 'BUS', 'ID / LABEL', 'RAW', 'DECODED'],
      latest: ['TIME S', 'BUS', 'ID / LABEL', 'RAW', 'DECODED', 'RATE', 'COUNT'],
      msgs: ['BUS', 'ID / LABEL', 'MESSAGE', 'DIR', 'STATUS', 'AGE MS', 'COUNT', 'INFO'],
    };
    this.frameHead.replaceChildren(...heads[v].map((t) => h('th', null, t)));
    this.dirty = true;
  }

  setPaused(p) {
    this.paused = p;
    setText(this.pauseBtn, p ? 'RESUME' : 'PAUSE');
    this.pauseBtn.classList.toggle('on-amber', p);
    this.dirty = true;
  }

  _watch() {
    this.net.send(`bus watch ${this.lane}`);
  }

  // ------------------------------------------------------------------ data

  _onBus(m) {
    if (!m || m.lane !== this.lane) return;
    this.msg = m;
    if (!this.paused && Array.isArray(m.log)) {
      for (const r of m.log) this.log.push(r);
      this.rows += m.log.length;
      if (this.log.length > LOG_MAX) this.log.splice(0, this.log.length - LOG_MAX);
    }
    this.dirty = true;
  }

  _onStatus(s) {
    if (Array.isArray(s.bus_cbit)) {
      this.cbitAll = s.bus_cbit;
      this.dirty = true;
    }
  }

  // ------------------------------------------------------------------ drawing

  tick(now) {
    if (!this.visible || !this.dirty || now - this.lastDraw < DRAW_MS) return;
    this.lastDraw = now;
    this.dirty = false;
    const m = this.msg;
    if (m) {
      this._drawBuses(m);
      this._drawCbit(m);
      this._drawFaults(m);
    }
    if (!this.paused || this.view === 'log') this._drawFrames(m);
    setText(this.ageText, m ? `lane ${m.lane} at ${m.t.toFixed(1)} s` : 'waiting for the simulator');
  }

  _drawBuses(m) {
    const rows = (m.buses || []).map((b) => {
      const bad = b.errors > 0;
      const loadCls = b.load > 0.7 ? 'c-red' : b.load > 0.5 ? 'c-amber' : '';
      return h('tr', { title: b.kind },
        h('td', null, b.name.toUpperCase()),
        h('td', { class: 'num ' + loadCls },
          h('span', { class: 'bar', style: `width:${Math.min(100, 100 * b.load).toFixed(0)}%` }), pct(b.load)),
        h('td', { class: 'num' }, isNum(b.fps) ? b.fps.toFixed(0) : '--'),
        h('td', { class: 'num' }, String(b.frames)),
        h('td', { class: 'num' + (bad ? ' c-amber' : '') }, String(b.errors)),
        h('td', { class: b.fault ? 'c-red' : 'hint' }, b.fault || '-'));
    });
    this.busBody.replaceChildren(...rows);
    // one line per CAN controller (CAN-A, CAN-B): error state, queue and the design load
    const cans = Array.isArray(m.can) ? m.can : m.can ? [m.can] : [];
    this.canInfo.replaceChildren(...cans.map((c) => {
      const passive = c.tec >= 128 || c.rec >= 128;
      const state = c.bus_off ? 'BUS-OFF' : passive ? 'PASSIVE' : 'ACTIVE';
      const design = isNum(c.load_design) ? `  WC ${c.load_design.toFixed(1)}%` : '';
      return h('div', {
        class: 'bus-can' + (c.bus_off ? ' c-red' : passive ? ' c-amber' : ''),
        title: `${c.name}: ${isNum(c.kbps) ? c.kbps + ' kbit/s, ' : ''}error ${state.toLowerCase()}, `
          + 'worst-case design load from the schedule (docs/icd/avionics-buses.md)',
      }, `${c.name || 'CAN'}  TEC ${c.tec} REC ${c.rec}  ${state}  TXQ ${c.tx_queue}${design}`);
    }));
  }

  _match(r) {
    if (!this.filter) return true;
    return `${r[1]} ${r[2]} ${r[3]} ${r[5]}`.toLowerCase().includes(this.filter);
  }

  _drawMsgs(m) {
    const list = ((m && m.msgs) || []).filter((r) => !this.filter || r.join(' ').toLowerCase().includes(this.filter));
    let bad = 0;
    const rows = list.slice(0, SHOW_MAX).map((r) => {
      const [bus, id, name, dir, age, count, st, info] = r;
      if (st !== 'OK' && st !== 'TX') bad++;
      return h('tr', { class: MSG_CLASS[st] === 'red' ? 'err' : '' },
        h('td', null, String(bus).toUpperCase()),
        h('td', { class: 'mono' }, id),
        h('td', null, name),
        h('td', { class: 'hint' }, dir.toUpperCase()),
        h('td', null, h('span', { class: 'badge ' + (MSG_CLASS[st] || ''), title: MSG_HINT[st] || '' }, st)),
        h('td', { class: 'num' }, age >= 0 ? String(age) : '-'),
        h('td', { class: 'num' }, count >= 0 ? String(count) : '-'),
        h('td', { class: 'hint' }, info || ''));
    });
    this.frameBody.replaceChildren(...rows);
    setText(this.frameCount, `${list.length} messages and labels, ${bad} not OK`);
  }

  _drawFrames(m) {
    if (this.view === 'msgs') {
      this._drawMsgs(m);
      return;
    }
    let src;
    if (this.view === 'log') {
      src = this.log.filter((r) => this._match(r)).slice(-SHOW_MAX).reverse().map((r) => [r]);
    } else {
      const ids = (m && m.ids) || [];
      src = ids.filter((e) => this._match(e.f))
        .sort((a, b) => (a.f[1] < b.f[1] ? -1 : a.f[1] > b.f[1] ? 1 : a.f[2] < b.f[2] ? -1 : a.f[2] > b.f[2] ? 1 : 0))
        .slice(0, SHOW_MAX).map((e) => [e.f, e]);
    }
    const rows = src.map(([r, e]) => {
      const tr = h('tr', { class: r[6] ? 'err' : '' },
        h('td', { class: 'num' }, secs(r[0])),
        h('td', null, String(r[1]).toUpperCase()),
        h('td', { class: 'mono' }, r[2]),
        h('td', { class: 'mono raw' }, r[3]),
        h('td', { class: 'dec' }, r[5]));
      if (e) tr.append(h('td', { class: 'num' }, isNum(e.rate) ? e.rate.toFixed(1) : '--'), h('td', { class: 'num' }, String(e.count)));
      return tr;
    });
    this.frameBody.replaceChildren(...rows);
    setText(this.frameCount, this.view === 'log'
      ? `${this.log.length} kept, ${this.rows} received${this.paused ? ' - PAUSED' : ''}`
      : `${src.length} identifiers`);
  }

  _drawCbit(m) {
    const tests = (m.cbit && m.cbit.tests) || [];
    const all = this.cbitAll || [];
    const rows = tests.map((t) => {
      const lv = LEVEL_TEXT[t.level] || '?';
      const lanes = h('td', { class: 'lanes' }, all.map((ln) => {
        const x = ln.tests && ln.tests[t.id];
        const lvl = x ? x.level : -1;
        return h('span', { class: 'badge ' + (lvl >= 0 ? LEVEL_CLASS[lvl] : ''), title: `lane ${ln.lane}: ${x ? x.fails : '-'} fails` }, ln.lane);
      }));
      return h('tr', { class: t.level ? 'lvl' + t.level : '' },
        h('td', null, h('span', { class: 'badge ' + LEVEL_CLASS[t.level] }, lv), ' ', t.name),
        h('td', { class: 'num' }, `${t.period_ms} ms`),
        h('td', { class: 'num' }, t.last_s.toFixed(2)),
        h('td', { class: 'num' }, String(t.runs)),
        h('td', { class: 'num' + (t.fails ? ' c-amber' : '') }, String(t.fails)),
        h('td', { class: 'num mono' }, t.fails ? `0x${t.detail.toString(16).toUpperCase()}` : '-'),
        lanes);
    });
    this.cbitBody.replaceChildren(...rows);
  }

  _drawFaults(m) {
    const fl = (m.hal_faults || []).map((f) => h('tr', null,
      h('td', { class: 'mono' }, f.code), h('td', null, f.name), h('td', { class: 'num c-amber' }, String(f.count))));
    if (!fl.length) fl.push(h('tr', null, h('td', { class: 'hint', colspan: 3 }, 'no bus fault detected')));
    this.faultBody.replaceChildren(...fl);
    const sev = ['INFO', 'WARN', 'FAULT', 'FATAL'];
    const rl = (m.hal_log || []).map((r) => h('tr', { title: `source ${r.src}` },
      h('td', { class: 'num' }, r.t.toFixed(3)),
      h('td', null, h('span', { class: 'mono' }, r.code), ' ', r.name),
      h('td', { class: r.sev >= 2 ? 'c-red' : 'c-amber' }, sev[r.sev] || String(r.sev)),
      h('td', { class: 'mono hint' }, `${r.file}:${r.line} ${r.func}`),
      h('td', { class: 'num mono' }, `0x${Number(r.detail).toString(16).toUpperCase()}`)));
    this.recBody.replaceChildren(...rl);
  }
}
