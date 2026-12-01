// Sound of the ground station, all synthesized with Web Audio (no samples):
//
//   AudioEngine  one shared AudioContext, started by the first click or key press on the page
//                (browsers allow sound only after a user gesture); master volume and mute kept
//                in localStorage; a compressor before the output.
//   HeliSound    the aircraft as heard from the current camera:
//                  main rotor blade-passage thump at BLADES x rotor frequency, louder with thrust,
//                  with a broadband swish modulated at the same rate; blade slap (blade-vortex
//                  interaction) in descents at moderate speed and in loaded turns;
//                  per engine: turbine whine from N1 (2nd harmonic too), combustion roar while lit,
//                  starter whine below light-off, so starts, shutdowns and flame-outs are audible
//                  engine by engine; fenestron buzz at 10 x 9.07 x rotor frequency; main gearbox
//                  whine; wind noise with airspeed; rain.
//                  Outside views: inverse-distance level, air absorption (low-pass with distance)
//                  and Doppler shift from the rate of change of distance. Cockpit view: outside
//                  sounds through a cabin low-pass, gearbox and rain on the canopy louder.
//   AuralAlerts  the crew alerting aural alerts: warning tones with the CAS message spoken
//                (speechSynthesis), a chime for a new caution (status.annunc.aural / master_caution).
//
// Failures (no Web Audio, context refused, no speech synthesis) are reported on the page.
// Constants: visual_config.js (AUDIO).

import { clamp, isNum, storageGet, storageSet, reportError } from './util.js';
import { AUDIO as AU, AIRCRAFT } from './visual_config.js';

const KEY_VOL = 'azos.gs.volume';
const KEY_MUTE = 'azos.gs.mute';
const KEY_AURAL = 'azos.gs.aural';

// ------------------------------------------------------------------ engine (shared context)

class AudioEngine {
  constructor() {
    this.ctx = null;
    this.available = !!(window.AudioContext || window.webkitAudioContext);
    this.volume = clamp(Number(storageGet(KEY_VOL, AU.VOLUME)) || 0, 0, 1);
    this.muted = storageGet(KEY_MUTE, false) === true;
    this.listeners = new Set();
    this.readyFns = [];
    if (!this.available) {
      reportError('Sound', 'Web Audio is not available in this browser: no aircraft sound or aural alerts');
      return;
    }
    const start = () => this.start();
    window.addEventListener('pointerdown', start, { capture: true });
    window.addEventListener('keydown', start, { capture: true });
  }

  /** Create (or resume) the context; must run inside a user gesture the first time. */
  start() {
    if (!this.available) return;
    if (!this.ctx) {
      try {
        this.ctx = new (window.AudioContext || window.webkitAudioContext)();
      } catch (err) {
        this.available = false;
        reportError('Sound', `audio could not be started (${(err && err.message) || err})`);
        this._emit();
        return;
      }
      const C = AU.COMPRESSOR;
      this.comp = this.ctx.createDynamicsCompressor();
      this.comp.threshold.value = C.threshold;
      this.comp.knee.value = C.knee;
      this.comp.ratio.value = C.ratio;
      this.comp.attack.value = C.attack;
      this.comp.release.value = C.release;
      this.master = this.ctx.createGain();
      this.master.gain.value = this.level;
      this.master.connect(this.comp).connect(this.ctx.destination);
      this.noise = this._noiseBuffer();
      const fns = this.readyFns;
      this.readyFns = [];
      for (const f of fns) {
        try {
          f(this);
        } catch (err) {
          reportError('Sound', err);
        }
      }
    }
    if (this.ctx.state === 'suspended') this.ctx.resume().catch((err) => reportError('Sound', err));
    this._emit();
  }

  get running() {
    return !!this.ctx && this.ctx.state === 'running';
  }

  /** Effective output level 0..1. */
  get level() {
    return this.muted ? 0 : this.volume;
  }

  /** Call fn(engine) once the context exists. */
  onReady(fn) {
    if (this.ctx) fn(this);
    else this.readyFns.push(fn);
  }

  onChange(fn) {
    this.listeners.add(fn);
    fn(this);
  }

  _emit() {
    for (const f of this.listeners) f(this);
  }

  setVolume(v) {
    this.volume = clamp(v, 0, 1);
    storageSet(KEY_VOL, this.volume);
    this._apply();
  }

  setMuted(m) {
    this.muted = !!m;
    storageSet(KEY_MUTE, this.muted);
    if (this.muted && window.speechSynthesis) window.speechSynthesis.cancel();
    this._apply();
  }

  _apply() {
    if (this.master) this.master.gain.setTargetAtTime(this.level, this.ctx.currentTime, AU.RAMP_S);
    this._emit();
  }

  _noiseBuffer() {
    const n = Math.floor(this.ctx.sampleRate * AU.NOISE_S);
    const b = this.ctx.createBuffer(1, n, this.ctx.sampleRate);
    const d = b.getChannelData(0);
    for (let i = 0; i < n; i++) d[i] = Math.random() * 2 - 1;
    return b;
  }

  /** A looping white-noise source (started). */
  noiseSource() {
    const s = this.ctx.createBufferSource();
    s.buffer = this.noise;
    s.loop = true;
    s.loopStart = Math.random() * AU.NOISE_S * 0.5;
    s.start();
    return s;
  }
}

let engine = null;
/** The shared audio engine. */
export function getAudio() {
  if (!engine) engine = new AudioEngine();
  return engine;
}

// ------------------------------------------------------------------ aircraft sound

/** Periodic wave of a pulse train: harmonic k has amplitude exp(-k / decay). */
function pulseWave(ctx, harmonics, decay) {
  const re = new Float32Array(harmonics + 1);
  const im = new Float32Array(harmonics + 1);
  for (let k = 1; k <= harmonics; k++) re[k] = Math.exp(-k / decay);
  return ctx.createPeriodicWave(re, im);
}

export class HeliSound {
  constructor(audio) {
    this.audio = audio;
    this.ok = false;
    this.range = 0;
    this.rangeRate = 0;
    this.doppler = 1;
    audio.onReady(() => this._build());
  }

  _build() {
    const A = this.audio;
    const ctx = A.ctx;
    this.ctx = ctx;
    const gain = (v = 0) => {
      const g = ctx.createGain();
      g.gain.value = v;
      return g;
    };
    const filter = (type, f, q = 0.7) => {
      const b = ctx.createBiquadFilter();
      b.type = type;
      b.frequency.value = f;
      b.Q.value = q;
      return b;
    };
    const osc = (type, f, wave) => {
      const o = ctx.createOscillator();
      if (wave) o.setPeriodicWave(wave);
      else o.type = type;
      o.frequency.value = f;
      o.start();
      return o;
    };

    // outside chain: sources -> air absorption -> cabin wall -> distance gain -> master
    this.ext = gain(1);
    this.absorb = filter('lowpass', AU.ABSORB_HZ[1]);
    this.cabin = filter('lowpass', AU.OPEN_LOWPASS_HZ);
    this.extOut = gain(0);
    this.ext.connect(this.absorb).connect(this.cabin).connect(this.extOut).connect(A.master);
    // inside / local chain (no distance): gearbox, wind, rain
    this.local = gain(1);
    this.local.connect(A.master);

    // main rotor blade passage
    this.rotor = osc(null, 26, pulseWave(ctx, AU.ROTOR.HARMONICS, AU.ROTOR.DECAY));
    this.rotorG = gain();
    this.rotor.connect(this.rotorG).connect(this.ext);
    // swish: band-passed noise, amplitude-modulated at the blade-passage rate
    this.swishSrc = A.noiseSource();
    this.swishF = filter('bandpass', AU.SWISH.HZ, AU.SWISH.Q);
    this.swishG = gain();
    this.swishSrc.connect(this.swishF).connect(this.swishG).connect(this.ext);
    this.swishLfo = osc('sine', 26);
    this.swishDepth = gain();
    this.swishLfo.connect(this.swishDepth).connect(this.swishG.gain);
    // blade slap: sharp impulsive wave, high-passed
    this.slap = osc(null, 26, pulseWave(ctx, AU.SLAP.HARMONICS, AU.SLAP.HARMONICS));
    this.slapF = filter('highpass', AU.SLAP.HIGHPASS_HZ);
    this.slapG = gain();
    this.slap.connect(this.slapF).connect(this.slapG).connect(this.ext);

    // engines
    const T = AU.TURBINE;
    this.engines = [0, 1].map(() => {
      const e = {};
      e.whine = osc('sine', 1000);
      e.whine2 = osc('sine', 2000);
      e.whineG = gain();
      e.whine2G = gain();
      e.whine.connect(e.whineG).connect(this.ext);
      e.whine2.connect(e.whine2G).connect(this.ext);
      e.roarSrc = A.noiseSource();
      e.roarF = filter('bandpass', T.ROAR_HZ[0], T.ROAR_Q);
      e.roarG = gain();
      e.roarSrc.connect(e.roarF).connect(e.roarG).connect(this.ext);
      e.starter = osc('sawtooth', T.STARTER_HZ[0]);
      e.starterF = filter('lowpass', T.STARTER_LOWPASS_HZ);
      e.starterG = gain();
      e.starter.connect(e.starterF).connect(e.starterG).connect(this.ext);
      return e;
    });

    // fenestron: buzz with two side tones (uneven blade spacing spreads the tone)
    const TL = AU.TAIL;
    this.tail = osc('sawtooth', 600);
    this.tailF = filter('bandpass', 600, TL.Q);
    this.tailG = gain();
    this.tail.connect(this.tailF).connect(this.tailG).connect(this.ext);
    this.tailSide = TL.SIDEBAND.map(() => {
      const o = osc('triangle', 600);
      const g = gain();
      o.connect(g).connect(this.ext);
      return { o, g };
    });

    // gearbox (heard mainly inside)
    this.gear = AU.GEARBOX.HZ.map(() => {
      const o = osc('sine', 2000);
      const g = gain();
      o.connect(g).connect(this.local);
      return { o, g };
    });
    // wind
    this.windSrc = A.noiseSource();
    this.windF = filter('lowpass', 300);
    this.windG = gain();
    this.windSrc.connect(this.windF).connect(this.windG).connect(this.local);
    // rain
    this.rainSrc = A.noiseSource();
    this.rainF = filter('highpass', AU.RAIN.HIGHPASS_HZ);
    this.rainG = gain();
    this.rainSrc.connect(this.rainF).connect(this.rainG).connect(this.local);
    this.ok = true;
  }

  _set(param, v) {
    param.setTargetAtTime(isNum(v) ? v : 0, this.ctx.currentTime, AU.RAMP_S);
  }

  /**
   * s: { nr %, thrustKn, trThrustKn, n1: [%, %], lit: [bool, bool], starter: [0/1, 0/1] (optional),
   *      tas m/s, descent m/s (+ down),
   *      nz g, rain 0..1, range m (camera to rotor hub), inside bool, view: 'CHASE'|'COCKPIT'|'ORBIT'|'TOWER',
   *      paused bool }
   */
  update(dt, s) {
    if (!this.ok || !this.audio.running) return;
    const set = (p, v) => this._set(p, v);
    const nr = clamp(isNum(s.nr) ? s.nr : 0, 0, 130) / 100;
    const live = s.paused ? 0 : 1;

    // distance, Doppler, absorption
    const range = Math.max(0, isNum(s.range) ? s.range : 0);
    if (dt > 0) {
      const rate = (range - this.range) / dt;
      this.rangeRate += (clamp(rate, -AU.SPEED_OF_SOUND / 2, AU.SPEED_OF_SOUND / 2) - this.rangeRate) * Math.min(1, dt * AU.DOPPLER_SMOOTH);
    }
    this.range = range;
    const moving = s.view === 'ORBIT' || s.view === 'TOWER';
    this.doppler = moving ? clamp(AU.SPEED_OF_SOUND / (AU.SPEED_OF_SOUND + this.rangeRate), ...AU.DOPPLER_RANGE) : 1;
    const dop = this.doppler;
    const d = s.inside ? 0 : range;
    const dist = AU.REF_DIST / Math.max(AU.REF_DIST, d);
    set(this.extOut.gain, live * dist * (s.inside ? AU.INSIDE_GAIN : 1));
    set(this.absorb.frequency, clamp(AU.ABSORB_HZ[1] * Math.exp(-d / AU.ABSORB_DIST), AU.ABSORB_HZ[0], AU.ABSORB_HZ[1]));
    set(this.cabin.frequency, s.inside ? AU.CABIN_LOWPASS_HZ : AU.OPEN_LOWPASS_HZ);

    // main rotor
    const fRotor = (nr * AIRCRAFT.OMEGA0) / (2 * Math.PI);
    const fBpf = AIRCRAFT.BLADES * fRotor * dop;
    const R = AU.ROTOR;
    const load = clamp((isNum(s.thrustKn) ? s.thrustKn : 0) / R.THRUST_REF_KN, 0, 1.6);
    const spin = clamp(nr / R.SPOOL_NR, 0, 1); // fades in as the rotor spools up
    set(this.rotor.frequency, Math.max(1, fBpf));
    set(this.rotorG.gain, R.GAIN * spin * nr * (R.BASE + (1 - R.BASE) * load));
    set(this.swishLfo.frequency, Math.max(1, fBpf));
    const SW = AU.SWISH;
    const sw = SW.GAIN * spin * nr * nr * (SW.BASE + (1 - SW.BASE) * load);
    set(this.swishG.gain, sw * (1 - SW.DEPTH / 2));
    set(this.swishDepth.gain, (sw * SW.DEPTH) / 2);
    // blade slap: blade-vortex interaction in moderate-speed descents, or a loaded turn
    const S = AU.SLAP;
    const ramp = (x, [a, b]) => clamp((x - a) / (b - a), 0, 1);
    const desc = isNum(s.descent) ? s.descent : 0;
    const tas = isNum(s.tas) ? s.tas : 0;
    const bvi = ramp(desc, S.DESCENT) * ramp(tas, S.SPEED_IN) * (1 - ramp(tas, S.SPEED_OUT));
    const turn = ramp(isNum(s.nz) ? s.nz : 1, S.NZ);
    set(this.slap.frequency, Math.max(1, fBpf));
    set(this.slapG.gain, S.GAIN * spin * Math.max(bvi, turn));

    // engines
    const T = AU.TURBINE;
    this.engines.forEach((e, i) => {
      const n1 = clamp(isNum(s.n1 && s.n1[i]) ? s.n1[i] : 0, 0, 120) / 100;
      const lit = !!(s.lit && s.lit[i]);
      set(e.whine.frequency, Math.max(1, T.HZ_PER_N1 * 100 * n1 * dop));
      set(e.whine2.frequency, Math.max(1, 2 * T.HZ_PER_N1 * 100 * n1 * dop));
      set(e.whineG.gain, T.GAIN * n1 * n1);
      set(e.whine2G.gain, T.GAIN * T.HARM2 * n1 * n1);
      set(e.roarF.frequency, T.ROAR_HZ[0] + (T.ROAR_HZ[1] - T.ROAR_HZ[0]) * n1);
      set(e.roarG.gain, lit ? T.ROAR_GAIN * (T.ROAR_IDLE + (1 - T.ROAR_IDLE) * n1) : 0);
      // starter motor: the truth signal when the simulator sends it, otherwise unlit and slow
      const st = s.starter && s.starter[i];
      const cranking = isNum(st) ? st > 0.5 : !lit && n1 > 0.01 && n1 * 100 < T.STARTER_N1;
      set(e.starter.frequency, (T.STARTER_HZ[0] + T.STARTER_HZ[1] * n1 * 100) * dop);
      set(e.starterG.gain, cranking ? T.STARTER_GAIN : 0);
    });

    // fenestron
    const TL = AU.TAIL;
    const fTail = AIRCRAFT.TR_BLADES * AIRCRAFT.TR_RATIO * fRotor * dop;
    const tLoad = TL.BASE + (1 - TL.BASE) * clamp(Math.abs(isNum(s.trThrustKn) ? s.trThrustKn : 0) / TL.THRUST_REF_KN, 0, 1.5);
    set(this.tail.frequency, Math.max(1, fTail));
    set(this.tailF.frequency, Math.max(20, fTail));
    set(this.tailG.gain, TL.GAIN * spin * nr * tLoad);
    this.tailSide.forEach((t, k) => {
      set(t.o.frequency, Math.max(1, fTail * TL.SIDEBAND[k]));
      set(t.g.gain, TL.GAIN * TL.SIDEBAND_GAIN * spin * nr * tLoad);
    });

    // local sounds: gearbox, wind, rain
    const G = AU.GEARBOX;
    const near = s.inside ? G.INSIDE : AU.REF_DIST / Math.max(AU.REF_DIST, range);
    this.gear.forEach((g, k) => {
      set(g.o.frequency, Math.max(1, G.HZ[k] * nr * dop));
      set(g.g.gain, live * G.GAIN * G.TONE_GAINS[k] * spin * near);
    });
    const W = AU.WIND;
    const windView = s.inside ? W.INSIDE : s.view === 'CHASE' ? 1 : 0;
    set(this.windF.frequency, W.HZ[0] + W.HZ[1] * tas);
    set(this.windG.gain, live * W.GAIN * windView * Math.min(1.5, (tas / W.REF_TAS) ** 2));
    const RN = AU.RAIN;
    set(this.rainG.gain, RN.GAIN * clamp(isNum(s.rain) ? s.rain : 0, 0, 1) * (s.inside ? RN.INSIDE : 1));
  }

  /** Node and parameter summary (for tests and the console). */
  describe() {
    if (!this.ok) return { ok: false, running: this.audio.running };
    const v = (p) => Math.round(p.value * 1000) / 1000;
    return {
      ok: true, running: this.audio.running, state: this.ctx.state, master: v(this.audio.master.gain),
      rotor: { hz: v(this.rotor.frequency), gain: v(this.rotorG.gain) },
      slap: v(this.slapG.gain), swish: v(this.swishG.gain),
      engines: this.engines.map((e) => ({ whineHz: v(e.whine.frequency), whine: v(e.whineG.gain), roar: v(e.roarG.gain), starter: v(e.starterG.gain) })),
      tail: { hz: v(this.tail.frequency), gain: v(this.tailG.gain) },
      gear: this.gear.map((g) => ({ hz: v(g.o.frequency), gain: v(g.g.gain) })),
      wind: v(this.windG.gain), rain: v(this.rainG.gain),
      ext: v(this.extOut.gain), absorbHz: v(this.absorb.frequency), cabinHz: v(this.cabin.frequency), doppler: Math.round(this.doppler * 1000) / 1000,
    };
  }
}

// ------------------------------------------------------------------ aural alerts

/** Aural alert generator: repeated warning tones with the message spoken, a chime for a new caution. */
export class AuralAlerts {
  constructor(onState) {
    this.audio = getAudio();
    this.onState = onState;
    this.enabled = storageGet(KEY_AURAL, true) !== false;
    this.warning = null;
    this.timer = null;
    this.cautionWas = false;
    this.speechMissingReported = false;
    this.onState(this.enabled);
  }

  toggle() {
    this.enabled = !this.enabled;
    storageSet(KEY_AURAL, this.enabled);
    if (!this.enabled && window.speechSynthesis) window.speechSynthesis.cancel();
    this.onState(this.enabled);
  }

  set(warning, caution) {
    if (caution && !this.cautionWas) this.chime();
    this.cautionWas = caution;
    if (warning === this.warning) return;
    this.warning = warning;
    clearInterval(this.timer);
    this.timer = null;
    if (warning) {
      this.sound();
      this.timer = setInterval(() => this.sound(), AU.ALERT.REPEAT_MS);
    } else if (window.speechSynthesis) {
      window.speechSynthesis.cancel();
    }
  }

  get audible() {
    return this.enabled && this.audio.level > 0;
  }

  tone(freqs, dur) {
    const A = this.audio;
    if (!this.audible || !A.ctx) return;
    const ctx = A.ctx;
    const t0 = ctx.currentTime;
    freqs.forEach((f, i) => {
      const o = ctx.createOscillator();
      const g = ctx.createGain();
      o.type = 'square';
      o.frequency.value = f;
      g.gain.setValueAtTime(0.0001, t0 + i * dur);
      g.gain.exponentialRampToValueAtTime(AU.ALERT.GAIN, t0 + i * dur + 0.01);
      g.gain.exponentialRampToValueAtTime(0.0001, t0 + (i + 1) * dur - 0.01);
      o.connect(g).connect(A.master);
      o.start(t0 + i * dur);
      o.stop(t0 + (i + 1) * dur);
    });
  }

  chime() {
    this.tone(AU.ALERT.CHIME_HZ, AU.ALERT.CHIME_NOTE_S);
  }

  sound() {
    if (!this.audible || !this.warning) return;
    const [hi, lo] = AU.ALERT.WARN_HZ;
    this.tone([hi, lo, hi, lo], AU.ALERT.WARN_NOTE_S);
    if (!(window.speechSynthesis && window.SpeechSynthesisUtterance)) {
      if (!this.speechMissingReported) {
        this.speechMissingReported = true;
        reportError('Sound', 'speech synthesis is not available: warnings are tones only');
      }
      return;
    }
    const words = this.warning.replace(/\bENG\b/g, 'engine').replace(/\bFCS\b/g, 'F C S')
      .replace(/\bOEI\b/g, 'one engine inoperative').toLowerCase();
    const u = new SpeechSynthesisUtterance(words);
    u.rate = AU.ALERT.SPEECH_RATE;
    u.volume = this.audio.level;
    setTimeout(() => {
      if (this.audible && this.warning) window.speechSynthesis.speak(u);
    }, AU.ALERT.SPEAK_DELAY_MS);
  }
}
