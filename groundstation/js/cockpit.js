// Cockpit interior of the 3D model: instrument panel with three live displays (PFD and engine
// page drawn by pfd.js / engines.js into canvas textures, a navigation display drawn here),
// glareshield with master warning / caution lamps, crew seats, centre pedestal, overhead
// console, and the pilot's controls (cyclic, collective, pedals) moving with the inputs the flight
// control system received (fcs.pilot_lon / lat / coll / ped). The windscreen frame and posts are
// the airframe itself (heli_model.js cuts the window openings out of the skin and its lining).
// Dimensions and colours: visual_config.js (COCKPIT).

import * as THREE from '../vendor/three.module.min.js';
import { PFD } from './pfd.js';
import { EngineDisplay } from './engines.js';
import { bodyV as V } from './heli_model.js';
import { clamp, isNum, D2R, KT_PER_MPS, wrap360, MONO, COL } from './util.js';
import { AIRCRAFT, COCKPIT as C } from './visual_config.js';

const K = C.COLORS;
const SEAT_Z = [-AIRCRAFT.EYE[2], AIRCRAFT.EYE[2]]; // left (copilot) and right (pilot) seat centre lines
const SEAT_NAMES = ['left', 'right'];

function canvas(w, h) {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  return c;
}

function canvasTexture(c) {
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = C.TEX_ANISOTROPY;
  return t;
}

export class Cockpit {
  constructor(heli, store) {
    this.heli = heli;
    this.store = store;
    this.group = new THREE.Group();
    this.group.name = 'cockpit';
    heli.root.add(this.group);
    this.lastDraw = 0;
    this.textures = [];
    this._buildPanel();
    this._buildControls();
    this._buildSeatsAndConsoles();
    this.group.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = false;
        o.receiveShadow = true;
      }
    });
  }

  /** Eye position in the model frame (right seat). */
  eyeLocal(out = new THREE.Vector3()) {
    return out.copy(V(AIRCRAFT.EYE[0], AIRCRAFT.EYE[1], AIRCRAFT.EYE[2]));
  }

  // ---------------------------------------------------------------- panel and displays

  _buildPanel() {
    const G = this.group;
    const dark = new THREE.MeshStandardMaterial({ color: K.panel, roughness: 0.8 });
    const black = new THREE.MeshStandardMaterial({ color: K.black, roughness: 0.6 });
    const P = C.PANEL;
    const panel = new THREE.Group();
    panel.name = 'ck_panel';
    panel.position.copy(V(P.X, P.Y));
    panel.rotation.x = P.TILT_DEG * D2R;
    G.add(panel);
    panel.add(new THREE.Mesh(new THREE.BoxGeometry(...P.SIZE), dark));
    const hood = new THREE.Mesh(new THREE.BoxGeometry(...C.HOOD.SIZE), black);
    hood.position.set(0, C.HOOD.Y, C.HOOD.Z);
    hood.rotation.x = C.HOOD.TILT_RAD;
    panel.add(hood);
    const lip = new THREE.Mesh(new THREE.BoxGeometry(...C.HOOD_LIP.SIZE), black);
    lip.position.set(0, C.HOOD_LIP.Y, C.HOOD_LIP.Z);
    panel.add(lip);

    // displays: copilot ND (left), engine page (centre), pilot PFD (right)
    const S = C.SCREEN;
    const mkScreen = (name, x, [w, h]) => {
      const c = canvas(w, h);
      const tex = canvasTexture(c);
      this.textures.push(tex);
      const bezel = new THREE.Mesh(new THREE.BoxGeometry(S.W + S.BEZEL, S.H + S.BEZEL, S.BEZEL_DEPTH), black);
      bezel.position.set(x, S.Y, S.Z - S.BEZEL_DEPTH / 2 - 0.0005);
      panel.add(bezel);
      const m = new THREE.Mesh(new THREE.PlaneGeometry(S.W, S.H), new THREE.MeshBasicMaterial({ map: tex, toneMapped: false }));
      m.name = `ck_display_${name}`;
      m.position.set(x, S.Y, S.Z);
      panel.add(m);
      return { c, tex, mesh: m, w, h };
    };
    this.nd = mkScreen('nd', -S.X, C.SCREEN_PX);
    this.eng = mkScreen('engine', 0, C.SCREEN_PX);
    this.pfdS = mkScreen('pfd', S.X, C.PFD_PX);
    // the ground station's own display drawing, on detached canvases of fixed size
    this.pfd = new PFD(this.pfdS.c, this.store);
    this.pfd.box.maxDpr = 1;
    this.engDisp = new EngineDisplay(this.eng.c, this.store);
    this.engDisp.box.maxDpr = 1;
    this.ndCtx = this.nd.c.getContext('2d');

    // master warning / caution lamps on the glareshield, in front of the pilot
    const lampGeo = new THREE.BoxGeometry(...C.LAMP_SIZE);
    this.mwLamp = new THREE.Mesh(lampGeo, new THREE.MeshBasicMaterial({ color: K.mwOff, toneMapped: false }));
    this.mwLamp.name = 'ck_lamp_master_warning';
    this.mwLamp.position.set(...C.LAMP_POS[0]);
    panel.add(this.mwLamp);
    this.mcLamp = new THREE.Mesh(lampGeo, new THREE.MeshBasicMaterial({ color: K.mcOff, toneMapped: false }));
    this.mcLamp.name = 'ck_lamp_master_caution';
    this.mcLamp.position.set(...C.LAMP_POS[1]);
    panel.add(this.mcLamp);

    // row of soft keys below the displays
    const KY = C.KEYS;
    const [kw, kh] = KY.PX;
    const keys = canvas(kw, kh);
    const kg = keys.getContext('2d');
    kg.fillStyle = K.keyFace;
    kg.fillRect(0, 0, kw, kh);
    const pitch = kw / KY.COUNT;
    for (let i = 0; i < KY.COUNT; i++) {
      kg.fillStyle = K.key;
      kg.fillRect(i * pitch + pitch * 0.25, kh * 0.22, pitch * 0.76, kh * 0.56);
      kg.fillStyle = i % 5 === 0 ? K.keyLed : K.keyLegend;
      kg.fillRect(i * pitch + pitch * 0.44, kh * 0.31, pitch * 0.38, kh * 0.05);
    }
    const kt = canvasTexture(keys);
    this.textures.push(kt);
    const row = new THREE.Mesh(new THREE.PlaneGeometry(...KY.SIZE), new THREE.MeshStandardMaterial({ map: kt, roughness: 0.7 }));
    row.position.set(0, KY.Y, KY.Z);
    panel.add(row);
    // whiskey compass on the windscreen centre post
    const comp = new THREE.Mesh(new THREE.BoxGeometry(...C.COMPASS.SIZE), black);
    comp.position.copy(V(C.COMPASS.X, C.COMPASS.Y));
    G.add(comp);
    this.panel = panel;
  }

  // ---------------------------------------------------------------- controls

  _buildControls() {
    const G = this.group;
    const metal = new THREE.MeshStandardMaterial({ color: K.metal, roughness: 0.45, metalness: 0.6 });
    const grip = new THREE.MeshStandardMaterial({ color: K.grip, roughness: 0.7 });
    const boot = new THREE.MeshStandardMaterial({ color: K.boot, roughness: 0.95 });
    const red = new THREE.MeshStandardMaterial({ color: K.button });
    const CY = C.CYCLIC;
    const CO = C.COLLECTIVE;
    const PD = C.PEDALS;
    this.cyclics = [];
    this.collectives = [];
    this.pedals = [];
    SEAT_Z.forEach((z, k) => {
      const seat = SEAT_NAMES[k];
      // cyclic: pivot at the floor, stick up to a grip
      const piv = new THREE.Group();
      piv.name = `ck_cyclic_${seat}`;
      piv.position.copy(V(CY.X, CY.Y, z));
      G.add(piv);
      piv.add(new THREE.Mesh(new THREE.SphereGeometry(CY.BOOT_R, 12, 8, 0, Math.PI * 2, 0, Math.PI / 2), boot));
      const stick = new THREE.Mesh(new THREE.CylinderGeometry(CY.R[0], CY.R[1], CY.LENGTH, 10), metal);
      stick.position.y = CY.LENGTH / 2;
      stick.rotation.x = CY.RAKE_RAD;
      piv.add(stick);
      const g = new THREE.Mesh(new THREE.CapsuleGeometry(CY.GRIP.R, CY.GRIP.LENGTH, 4, 10), grip);
      g.position.set(...CY.GRIP.POS);
      g.rotation.x = CY.GRIP.RAKE_RAD;
      piv.add(g);
      const btn = new THREE.Mesh(new THREE.CylinderGeometry(CY.BUTTON.R, CY.BUTTON.R, CY.BUTTON.H, 8), red);
      btn.position.set(...CY.BUTTON.POS);
      piv.add(btn);
      this.cyclics.push(piv);
      // collective: pivot behind, lever forward at the left of the seat
      const cp = new THREE.Group();
      cp.name = `ck_collective_${seat}`;
      cp.position.copy(V(CO.X, CO.Y, z + CO.INBOARD));
      G.add(cp);
      const lever = new THREE.Mesh(new THREE.CylinderGeometry(CO.R, CO.R, CO.LENGTH, 10), metal);
      lever.rotation.x = Math.PI / 2;
      lever.position.z = -CO.LENGTH / 2;
      cp.add(lever);
      const head = new THREE.Mesh(new THREE.BoxGeometry(...CO.HEAD), grip);
      head.position.z = -(CO.LENGTH + CO.HEAD[2] / 6);
      cp.add(head);
      for (const at of CO.TWIST.AT) {
        const tw = new THREE.Mesh(new THREE.CylinderGeometry(CO.TWIST.R, CO.TWIST.R, CO.TWIST.LENGTH, 12), grip);
        tw.rotation.x = Math.PI / 2;
        tw.position.z = -at;
        cp.add(tw);
      }
      this.collectives.push(cp);
      // pedals: each swings about a lateral hinge below its pad
      for (const [pname, s] of [['l', -1], ['r', 1]]) {
        const p = new THREE.Group();
        p.name = `ck_pedal_${seat}_${pname}`;
        p.position.copy(V(PD.X, PD.Y - PD.PIVOT_DROP, z + s * PD.SPREAD));
        const pad = new THREE.Mesh(new THREE.BoxGeometry(...PD.SIZE), metal);
        pad.position.y = PD.PIVOT_DROP;
        pad.rotation.x = PD.RAKE_RAD;
        p.add(pad);
        const arm = new THREE.Mesh(new THREE.CylinderGeometry(PD.ARM_R, PD.ARM_R, PD.PIVOT_DROP, 8), metal);
        arm.position.y = PD.PIVOT_DROP / 2;
        p.add(arm);
        p.userData.side = s;
        G.add(p);
        this.pedals.push(p);
      }
    });
  }

  // ---------------------------------------------------------------- seats, pedestal, overhead

  _buildSeatsAndConsoles() {
    const G = this.group;
    const seat = new THREE.MeshStandardMaterial({ color: K.seat, roughness: 0.95 });
    const frame = new THREE.MeshStandardMaterial({ color: K.seatFrame, roughness: 0.6, metalness: 0.4 });
    const dark = new THREE.MeshStandardMaterial({ color: K.console, roughness: 0.8 });
    const ST = C.SEAT;
    const box = (part, mat, z, rake = 0) => {
      const m = new THREE.Mesh(new THREE.BoxGeometry(...part.SIZE), mat);
      m.position.copy(V(part.X, part.Y, z));
      m.rotation.x = rake;
      G.add(m);
    };
    for (const z of SEAT_Z) {
      box(ST.PAN, seat, z);
      box(ST.BACK, seat, z, ST.RAKE_RAD);
      box(ST.HEAD, seat, z, ST.RAKE_RAD);
      box(ST.LEG, frame, z);
    }
    // centre pedestal with radio and engine control panels
    const PE = C.PEDESTAL;
    const [pw, ph] = PE.PX;
    const pc = canvas(pw, ph);
    const g = pc.getContext('2d');
    g.fillStyle = K.pedestal;
    g.fillRect(0, 0, pw, ph);
    const rowH = ph / PE.ROWS;
    g.font = `${PE.FONT_PX}px ${MONO}`;
    C.PEDESTAL_TEXT.forEach((t, r) => {
      g.fillStyle = K.pedestalWindow;
      g.fillRect(pw * 0.06, r * rowH + rowH * 0.25, pw * 0.88, rowH * 0.7);
      g.fillStyle = r < 2 ? K.radio : K.legend;
      g.fillText(t, pw * 0.09, r * rowH + rowH * 0.7);
    });
    const pt = canvasTexture(pc);
    this.textures.push(pt);
    const face = new THREE.MeshStandardMaterial({ map: pt, roughness: 0.7 });
    const ped = new THREE.Mesh(new THREE.BoxGeometry(...PE.SIZE), [dark, dark, face, dark, dark, dark]);
    ped.position.copy(V(PE.X, PE.Y));
    ped.rotation.x = PE.RAKE_RAD;
    G.add(ped);
    const OH = C.OVERHEAD;
    const oh = new THREE.Mesh(new THREE.BoxGeometry(...OH.SIZE), dark);
    oh.position.copy(V(OH.X, OH.Y));
    G.add(oh);
  }

  // ---------------------------------------------------------------- per frame

  /** inside: camera in the cockpit (draw the displays often). */
  update(dt, now, inside) {
    const S = this.store;
    const g = (n, d) => {
      const v = S.get(n);
      return isNum(v) ? v : d;
    };
    const lon = clamp(g('fcs.pilot_lon', 0), -1, 1);
    const lat = clamp(g('fcs.pilot_lat', 0), -1, 1);
    const coll = clamp(g('fcs.pilot_coll', 0), 0, 1);
    const ped = clamp(g('fcs.pilot_ped', 0), -1, 1);
    const cyc = C.CYCLIC.MAX_DEG * D2R;
    for (const c of this.cyclics) c.rotation.set(-lon * cyc, 0, -lat * cyc);
    for (const c of this.collectives) c.rotation.x = (C.COLLECTIVE.BASE_DEG + coll * C.COLLECTIVE.RANGE_DEG) * D2R;
    const swing = Math.atan2(C.PEDALS.TRAVEL, C.PEDALS.PIVOT_DROP);
    for (const p of this.pedals) {
      // the right pedal of each pair goes forward (-z) with right pedal input
      p.rotation.x = -p.userData.side * ped * swing;
    }
    const a = S.status && S.status.annunc;
    const [period, onTime] = C.LAMP_BLINK_MS;
    const blink = now % period < onTime;
    this.mwLamp.material.color.set(a && a.master_warning && blink ? K.mwOn : K.mwOff);
    this.mcLamp.material.color.set(a && a.master_caution ? K.mcOn : K.mcOff);

    if (now - this.lastDraw >= (inside ? C.DRAW_INSIDE_MS : C.DRAW_OUTSIDE_MS)) {
      this.lastDraw = now;
      this._drawScreens(now);
    }
  }

  _drawScreens(now) {
    for (const [disp, scr] of [[this.pfd, this.pfdS], [this.engDisp, this.eng]]) {
      const b = disp.box;
      if (b.w !== scr.w || b.h !== scr.h) b.pending = [scr.w, scr.h]; // detached canvas: fixed size
      const before = disp.lastDraw !== undefined ? disp.lastDraw : disp.last;
      disp.draw(now);
      const after = disp.lastDraw !== undefined ? disp.lastDraw : disp.last;
      if (after !== before) scr.tex.needsUpdate = true;
    }
    this._drawND();
    this.nd.tex.needsUpdate = true;
  }

  /** Navigation display: heading-up compass rose, track, wind, waypoint bearing, speeds. */
  _drawND() {
    const N = C.ND;
    const ctx = this.ndCtx;
    const W = this.nd.c.width;
    const H = this.nd.c.height;
    const S = this.store;
    const g = (n) => S.get(n);
    const font = (px, bold = false) => `${bold ? 'bold ' : ''}${px}px ${MONO}`;
    const F = N.FONT_PX;
    ctx.fillStyle = '#000';
    ctx.fillRect(0, 0, W, H);
    const psi = isNum(g('fcs.psi')) ? g('fcs.psi') : g('sim.psi');
    const cx = W / 2;
    const cy = H * N.CY_FRAC;
    const R = H * N.R_FRAC;
    ctx.save();
    ctx.translate(cx, cy);
    ctx.strokeStyle = COL.white;
    ctx.fillStyle = COL.white;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, R, 0, Math.PI * 2);
    ctx.stroke();
    if (isNum(psi)) {
      ctx.font = font(F, true);
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (let d = 0; d < 360; d += 5) {
        const a = (d - psi) * D2R;
        const s = Math.sin(a);
        const c = -Math.cos(a);
        const len = d % 10 === 0 ? N.TICK_PX[0] : N.TICK_PX[1];
        ctx.beginPath();
        ctx.moveTo(s * R, c * R);
        ctx.lineTo(s * (R - len), c * (R - len));
        ctx.stroke();
        if (d % 30 === 0) {
          const t = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[d] || String(d / 10);
          ctx.fillText(t, s * (R - N.LABEL_IN_PX), c * (R - N.LABEL_IN_PX));
        }
      }
      // ground track
      const vn = g('sim.vn');
      const ve = g('sim.ve');
      if (isNum(vn) && isNum(ve) && Math.hypot(vn, ve) > N.MIN_TRACK_SPEED) {
        const a = (Math.atan2(ve, vn) / D2R - psi) * D2R;
        ctx.strokeStyle = COL.green;
        ctx.setLineDash([8, 6]);
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.sin(a) * R, -Math.cos(a) * R);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      // waypoint bearing
      const st = S.status;
      const sel = st && st.sel;
      const pn = g('sim.pos_n');
      const pe = g('sim.pos_e');
      if (sel && isNum(sel.wp_n) && isNum(sel.wp_e) && isNum(pn) && isNum(pe) && (sel.wp_n !== 0 || sel.wp_e !== 0)) {
        const brg = Math.atan2(sel.wp_e - pe, sel.wp_n - pn) / D2R;
        const a = (brg - psi) * D2R;
        ctx.strokeStyle = COL.magenta;
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.moveTo(Math.sin(a) * (R - 2 * N.LABEL_IN_PX), -Math.cos(a) * (R - 2 * N.LABEL_IN_PX));
        ctx.lineTo(Math.sin(a) * (R + 6), -Math.cos(a) * (R + 6));
        ctx.stroke();
        const dist = Math.hypot(sel.wp_n - pn, sel.wp_e - pe);
        ctx.setTransform(1, 0, 0, 1, 0, 0);
        ctx.fillStyle = COL.magenta;
        ctx.font = font(F);
        ctx.textAlign = 'right';
        ctx.fillText(`WPT ${String(Math.round(wrap360(brg))).padStart(3, '0')}  ${(dist / 1000).toFixed(1)} KM`, W - 12, F + 8);
        ctx.setTransform(1, 0, 0, 1, cx, cy);
      }
    }
    // aircraft symbol
    ctx.strokeStyle = COL.amber;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(0, -18);
    ctx.lineTo(0, 16);
    ctx.moveTo(-14, -2);
    ctx.lineTo(14, -2);
    ctx.moveTo(-6, 12);
    ctx.lineTo(6, 12);
    ctx.stroke();
    ctx.restore();
    // heading box
    const bw = F * 3.8;
    const bh = F * 1.6;
    ctx.fillStyle = '#000';
    ctx.strokeStyle = COL.white;
    ctx.lineWidth = 2;
    ctx.fillRect(cx - bw / 2, cy - R - bh - 6, bw, bh);
    ctx.strokeRect(cx - bw / 2, cy - R - bh - 6, bw, bh);
    ctx.fillStyle = COL.white;
    ctx.font = font(F + 2, true);
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(isNum(psi) ? String(Math.round(wrap360(psi)) % 360).padStart(3, '0') : '---', cx, cy - R - 6 - bh / 2);
    // speeds and wind
    ctx.textAlign = 'left';
    ctx.font = font(F);
    const gs = g('sim.gs');
    const tas = g('sim.tas');
    ctx.fillStyle = COL.green;
    ctx.fillText(`GS ${isNum(gs) ? Math.round(gs * KT_PER_MPS) : '---'}`, 12, F + 8);
    ctx.fillText(`TAS ${isNum(tas) ? Math.round(tas * KT_PER_MPS) : '---'}`, 12, 2 * F + 14);
    const wn = g('sim.wind_n');
    const we = g('sim.wind_e');
    if (isNum(wn) && isNum(we) && isNum(psi)) {
      const sp = Math.hypot(wn, we);
      const from = wrap360(Math.atan2(-we, -wn) / D2R);
      ctx.fillStyle = COL.cyan;
      ctx.fillText(`${String(Math.round(from)).padStart(3, '0')}/${Math.round(sp * KT_PER_MPS)}`, 12, H - 2 * F);
      ctx.save();
      ctx.translate(40, H - 4.5 * F);
      ctx.rotate((from + 180 - psi) * D2R); // the arrow points where the wind blows to
      ctx.strokeStyle = COL.cyan;
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(0, F);
      ctx.lineTo(0, -F);
      ctx.lineTo(-7, -F / 2);
      ctx.moveTo(0, -F);
      ctx.lineTo(7, -F / 2);
      ctx.stroke();
      ctx.restore();
    }
    ctx.fillStyle = COL.dim;
    ctx.textAlign = 'right';
    ctx.fillText('ND', W - 12, H - F);
  }

  dispose() {
    for (const t of this.textures) t.dispose();
    this.group.traverse((o) => {
      if (o.geometry) o.geometry.dispose();
    });
  }
}
