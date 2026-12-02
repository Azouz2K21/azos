// CAS aural alerts in the ground station (H135 Helionix style): a warning is the attention tone then
// the voice, repeated every few seconds until acknowledged; a caution the single chime then the
// voice, once; advisories are silent.
//
// The simulator decides what to say and when (sim/aural.c) and who says it (status.aural.player):
// the image generator when it is connected with its sound on, else the ground station. So an alert
// is heard exactly once: this page plays only when the player is "gs", and of several ground
// station pages (the telemetry window, a second tab) only one, the holder of a Web Lock.
//
// The sounds are the WAV files of groundstation/aural (tools/gen_aural.py): tone-warning,
// tone-caution and <clip>.wav (status.aural.clip, e.g. eng-1-fail); a missing clip is spoken with
// speechSynthesis instead. Browsers allow sound only after a click or a key press on the page: until
// then a small note asks for one click (once per page load). Volume and mute: the ground station's
// (audio.js); AURAL ON/OFF on the CAS panel turns the alerts alone off on this page.

import { getAudio } from './audio.js';
import { reportError, storageGet, storageSet } from './util.js';
import { AUDIO as AU } from './visual_config.js';

const KEY_AURAL = 'azos.gs.aural';
const LOCK = 'azos-aural-player';
const BASE = 'aural/';
const GAP_S = 0.15; // between the attention sound and the voice
const MAX_AHEAD_S = 8; // alerts queued further ahead than this are dropped (a backlog after a pause)

export class AuralPlayer {
  /** store: the status store; onState(enabled): the AURAL ON/OFF button. */
  constructor(store, onState) {
    this.audio = getAudio();
    this.onState = onState || (() => {});
    this.enabled = storageGet(KEY_AURAL, true) !== false;
    this.leader = !(navigator.locks && navigator.locks.request); // no Web Locks: every page plays
    this.seq = null; // the last alert seen (the first one is not new)
    this.player = '';
    this.clips = new Map(); // name -> Promise<AudioBuffer | null>
    this.busyUntil = 0;
    this.played = 0;
    this.note = null;
    if (!this.leader) {
      // held until the page closes; the next page waiting gets it then
      navigator.locks.request(LOCK, () => {
        this.leader = true;
        this._note();
        return new Promise(() => {});
      }).catch((err) => reportError('Sound', err));
    }
    this.audio.onChange(() => this._note());
    store.on('status', (s) => this.update(s));
    this.onState(this.enabled);
  }

  toggle() {
    this.enabled = !this.enabled;
    storageSet(KEY_AURAL, this.enabled);
    if (!this.enabled && window.speechSynthesis) window.speechSynthesis.cancel();
    this.onState(this.enabled);
    this._note();
  }

  /** A status message: a new alert (status.aural.seq changed) is played if it is this page's. */
  update(s) {
    const a = s && s.aural;
    if (!a || typeof a.seq !== 'number') return;
    this.player = a.player === 'ig' ? 'ig' : 'gs';
    this._note();
    if (this.seq === null || a.seq === this.seq) {
      this.seq = a.seq;
      return;
    }
    this.seq = a.seq;
    if (this.player !== 'gs' || !this.enabled || !this.leader) return;
    if (a.kind !== 'warning' && a.kind !== 'caution') return;
    this.play(a.kind, typeof a.clip === 'string' ? a.clip : '', typeof a.text === 'string' ? a.text : '');
  }

  get audible() {
    return this.enabled && this.audio.level > 0 && this.audio.running;
  }

  /** The attention sound, then the voice (or the text spoken when the clip is missing). */
  async play(kind, clip, text) {
    if (!this.audible) return;
    const ctx = this.audio.ctx;
    const tone = await this._clip(`tone-${kind}`);
    const voice = clip ? await this._clip(clip) : null;
    let t = Math.max(ctx.currentTime, this.busyUntil);
    if (t - ctx.currentTime > MAX_AHEAD_S) return;
    if (tone) t = this._start(tone, t) + GAP_S;
    if (voice) {
      t = this._start(voice, t);
    } else if (text && window.speechSynthesis && window.SpeechSynthesisUtterance) {
      const u = new SpeechSynthesisUtterance(text.toLowerCase());
      u.rate = AU.ALERT.SPEECH_RATE;
      u.volume = this.audio.level;
      setTimeout(() => this.audible && window.speechSynthesis.speak(u), Math.max(0, (t - ctx.currentTime) * 1000));
    }
    this.busyUntil = t + GAP_S;
    this.played++;
  }

  _start(buffer, t) {
    const ctx = this.audio.ctx;
    const src = ctx.createBufferSource();
    const g = ctx.createGain();
    src.buffer = buffer;
    g.gain.value = AU.ALERT.GAIN;
    src.connect(g).connect(this.audio.master);
    src.start(t);
    return t + buffer.duration;
  }

  /** A clip, loaded once (null when it is not there). */
  _clip(name) {
    if (!this.clips.has(name)) {
      const p = fetch(BASE + encodeURIComponent(name) + '.wav')
        .then((r) => (r.ok ? r.arrayBuffer() : Promise.reject(new Error(`HTTP ${r.status}`))))
        .then((b) => this.audio.ctx.decodeAudioData(b))
        .catch((err) => {
          reportError('Sound', `aural clip ${name}.wav: ${(err && err.message) || err}`);
          return null;
        });
      this.clips.set(name, p);
    }
    return this.clips.get(name);
  }

  /** "Click to enable sound": while this page would play the alerts and the browser holds sound back. */
  _note() {
    const want = this.leader && this.enabled && this.player === 'gs' && this.audio.available && !this.audio.running;
    if (want && !this.note) {
      this.note = document.createElement('div');
      this.note.className = 'aural-note';
      this.note.textContent = 'Click to enable sound alerts';
      this.note.title = 'Browsers play sound only after a click or a key press on the page';
      this.note.addEventListener('click', () => this.audio.start());
      // in the top bar, right of the last command (not over the IG badge); fixed on pages without one
      const grow = document.querySelector('#topbar .tb-item.grow');
      if (grow) grow.after(this.note);
      else document.body.append(this.note);
    } else if (!want && this.note) {
      this.note.remove();
      this.note = null;
    }
  }
}
