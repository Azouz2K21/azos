// The pilot guidance layer of a flying view: what overlay.html draws over the image generator's
// picture, and what the ground station draws over its 3D view. It draws NOTHING while there is
// nothing to say.
//
//   advice  the card of the alert to read now (status.advice.current): the message in its alert
//           colour, why, what to do, the values to watch and which button acknowledges. It stays
//           OVERLAY.LINGER_S after the acknowledge or after the alert went out, then leaves.
//           "ui advice off" (status.app.ui.advice) hides it.
//   notes   state notes: events of level NOTE and REFUSED ("ENGINES: FLY", "HOVER not available:
//           on the ground"), each for OVERLAY.NOTE_S.
//   help    the controls and help card (guide.js) while status.app.ui.help is set.
//   scenery with opts.scenery (overlay.html without ig=1): a lasting note while the image
//           generator's scenery has not loaded where the aircraft is (status.ig.no_scenery): it
//           then draws flat ground at the simulator's height. The Unreal IG draws its own note.
//
// With opts.quietWhileLoading (overlay.html) the layer draws nothing at all while the image
// generator checks the start spot and shows its own "Loading scenery" (status.ig.solid.spot.pending;
// a status without the field counts as not loading): the notes of that time are dropped, not kept.
//
// Sizes follow the host's height (the unit --u is 1 % of it), so the type is as large at 1440p as at
// 1080p; every text sits on a dark translucent plate, readable over bright sky and dark ground.

import { h } from './util.js';
import { adviceCard, updateValues, currentAdvice, ackHint } from './advice.js';
import { helpCard, helpShown } from './guide.js';

export const OVERLAY = Object.freeze({
  LINGER_S: 6, // the advice card stays this long after the acknowledge or the alert going out
  NOTE_S: 3.2, // a state note is shown this long
  NOTES_MAX: 3, // notes shown at once (the oldest leaves first)
  NOTE_LEVELS: ['NOTE', 'REFUSED'],
  VALUES_MS: 250, // live values of the card are refreshed this often
  SCENERY_TEXT: "SCENERY NOT LOADED here (network): flat ground at the simulator's height",
  UNIT_MIN_PX: 6.5, // the unit (1 % of the host's height) is kept within these, px
  UNIT_MAX_PX: 22,
});

export class OverlayLayer {
  /** opts: advice, notes, help (each true to draw it); quietWhileLoading (draw nothing while the
      image generator loads the scenery of a new start); scenery (the note while the image
      generator's scenery has not loaded: status.ig.no_scenery). */
  constructor(host, store, opts = {}) {
    this.store = store;
    this.opts = { advice: opts.advice !== false, notes: opts.notes !== false, help: opts.help !== false,
      quietWhileLoading: opts.quietWhileLoading === true, scenery: opts.scenery === true };
    this.quiet = false; // the image generator is loading the scenery: nothing is drawn
    this.root = h('div', { class: 'ov' });
    this.adviceEl = h('div', { class: 'ov-advice' });
    this.notesEl = h('div', { class: 'ov-notes' });
    this.helpEl = h('div', { class: 'ov-help' });
    this.root.append(this.adviceEl, this.notesEl, this.helpEl);
    host.append(this.root);
    this.card = null; // the card shown
    this.shown = null; // its alert
    this.sig = '';
    this.leaveAt = 0; // when a card that is no longer current leaves, ms
    this.notes = []; // [{ el, until }]
    this.localHelp = false; // help switch of a simulator that has none
    this.helpOn = false;
    this.sceneryEl = h('div', { class: 'ov-note ov-REFUSED ov-scenery' }, OVERLAY.SCENERY_TEXT);
    this.sceneryOn = false; // the note is shown
    const size = () => {
      const u = Math.max(OVERLAY.UNIT_MIN_PX, Math.min(OVERLAY.UNIT_MAX_PX, host.clientHeight / 100));
      this.root.style.setProperty('--u', `${u.toFixed(2)}px`);
    };
    size();
    if (typeof ResizeObserver !== 'undefined') new ResizeObserver(size).observe(host);
    store.on('status', (s) => this.onStatus(s));
    store.on('event', (e) => this.onEvent(e));
    setInterval(() => this.tick(), OVERLAY.VALUES_MS);
    this.helpEl.addEventListener('click', () => this.onHelpClick && this.onHelpClick());
  }

  /** True when the layer draws nothing at all. */
  get empty() {
    return this.quiet || (!this.card && !this.notes.length && !this.helpOn && !this.sceneryOn);
  }

  /** The image generator is checking the start spot (it shows "Loading scenery" meanwhile). */
  static loading(s) {
    const spot = s && s.ig && s.ig.solid && s.ig.solid.spot;
    return !!(spot && spot.pending === true);
  }

  onStatus(s) {
    if (this.opts.quietWhileLoading) {
      const quiet = OverlayLayer.loading(s);
      if (quiet !== this.quiet) {
        this.quiet = quiet;
        this.root.classList.toggle('quiet', quiet);
        if (quiet) while (this.notes.length) this.notes.shift().el.remove(); // nothing comes back afterwards
      }
    }
    if (this.opts.scenery) this.setScenery(!!(s && s.ig && s.ig.no_scenery === true));
    if (this.opts.advice) this.updateAdvice(s);
    if (this.opts.help) {
      const shown = helpShown(s);
      this.setHelp(shown === null ? this.localHelp : shown);
    }
  }

  /** Help switch for a simulator without "ui help" (an older one): 'toggle', 'on' or 'off'. */
  toggleLocalHelp(what) {
    this.localHelp = what === 'toggle' ? !this.localHelp : what === 'on';
    this.setHelp(this.localHelp);
  }

  /** The image generator's scenery has not loaded where the aircraft is: a note for as long as it lasts. */
  setScenery(on) {
    if (on === this.sceneryOn) return;
    this.sceneryOn = on;
    if (on) this.notesEl.prepend(this.sceneryEl);
    else this.sceneryEl.remove();
  }

  setHelp(on) {
    if (on === this.helpOn) return;
    this.helpOn = on;
    this.helpEl.replaceChildren(...(on ? [helpCard()] : []));
    this.root.classList.toggle('helping', on);
  }

  updateAdvice(s) {
    const on = !(s.app && s.app.ui && s.app.ui.advice === false);
    const cur = on ? currentAdvice(s) : null;
    const now = performance.now();
    if (cur) {
      const more = Number(s.advice.unack) - 1;
      const note = more > 0 ? `+${more} more` : '';
      const sig = JSON.stringify([cur.text, cur.level, cur.why, cur.do, note, ackHint(s)]);
      if (sig !== this.sig) {
        this.sig = sig;
        this.card = adviceCard(cur, { ack: ackHint(s), note });
        this.adviceEl.replaceChildren(this.card);
      }
      this.shown = cur;
      this.leaveAt = 0;
      updateValues(this.card, cur, this.store);
    } else if (this.card && on) {
      if (!this.leaveAt) {
        // acknowledged, or the alert went out: the card stays a little, marked, then leaves
        const still = (Array.isArray(s.cas) ? s.cas : []).some((c) => c.text === this.shown.text);
        this.leaveAt = now + OVERLAY.LINGER_S * 1000;
        this.card.classList.add('leaving');
        const ack = this.card.querySelector('.adv-ack');
        if (ack) ack.textContent = still ? 'ACKNOWLEDGED' : 'CLEARED';
        this.sig = '';
      }
    } else if (this.card) {
      this.dropCard(); // the advice was switched off
    }
  }

  dropCard() {
    this.card = null;
    this.shown = null;
    this.sig = '';
    this.leaveAt = 0;
    this.adviceEl.replaceChildren();
  }

  onEvent(e) {
    const level = String((e && e.level) || '').toUpperCase();
    if (!this.opts.notes || this.quiet || !OVERLAY.NOTE_LEVELS.includes(level)) return;
    const el = h('div', { class: `ov-note ov-${level}` }, String(e.text || ''));
    this.notes.push({ el, until: performance.now() + OVERLAY.NOTE_S * 1000 });
    this.notesEl.append(el);
    while (this.notes.length > OVERLAY.NOTES_MAX) this.notes.shift().el.remove();
  }

  tick() {
    const now = performance.now();
    while (this.notes.length && now >= this.notes[0].until) this.notes.shift().el.remove();
    if (this.card && this.leaveAt && now >= this.leaveAt) this.dropCard();
    if (this.card && this.shown && !this.leaveAt) updateValues(this.card, this.shown, this.store);
  }
}
