// Advice of the crew alerts, as the simulator serves it (sim/advice.c; docs/icd/ground-station-
// protocol.md "Pilot guidance"): every alert of status.cas carries why it is on and what to do, and
// status.advice.current is the alert to read now (the newest unacknowledged warning, else caution).
// The words come from the alert advice database (advice/cas.ini, docs/design/alert-advice.md):
// nothing here holds a copy of them. This module only draws them:
//
//   adviceFor(status, text)   the alert of status.cas with that text (FUEL LOW 12 MIN is FUEL LOW)
//   pickAdvice(status, text)  the selected alert, else the one to read now, else the first warning
//                             or caution of the list
//   adviceCard(adv, opts)     a DOM card: the message in its alert colour, Why, Do, live values
//   liveValues(adv, store)    the values worth watching with their limit, read from the frames
//   ackHint(status)           which button acknowledges, for the input in use
//   crashInfo(status)         a crash in words: title, what happened, and the ways to fly again
//                             (status.crash; status.crashed of a simulator without it)

import { h, isNum, fmt } from './util.js';

const LEVELS = ['WARNING', 'CAUTION', 'ADVISORY'];

/** The message of a CAS line without what the display adds to it ("FUEL LOW 12 MIN"). */
export function alertKey(text) {
  return String(text || '').replace(/ \d+ MIN$/, '');
}

/** The alert with this text in status.cas, with its advice, or null. */
export function adviceFor(status, text) {
  const cas = status && Array.isArray(status.cas) ? status.cas : [];
  const key = alertKey(text);
  const c = cas.find((q) => String(q.text) === key);
  return c && typeof c.why === 'string' ? { ...c, level: String(c.level || 'ADVISORY').toUpperCase(), unack: c.new === true } : null;
}

/** The alert to read now (status.advice.current), or null. */
export function currentAdvice(status) {
  const c = status && status.advice && status.advice.current;
  return c && typeof c.why === 'string' ? { ...c, level: String(c.level || 'CAUTION').toUpperCase(), unack: true } : null;
}

/**
 * The alert whose advice a CAS panel shows: the selected one while it is active, else the one to
 * read now, else the first warning or caution of the list (advisories only when selected).
 */
export function pickAdvice(status, selected) {
  const sel = selected ? adviceFor(status, selected) : null;
  if (sel) return sel;
  const cur = currentAdvice(status);
  if (cur) return cur;
  const cas = status && Array.isArray(status.cas) ? status.cas : [];
  const first = cas.find((q) => q.level === 'WARNING' || q.level === 'CAUTION');
  return first ? adviceFor(status, first.text) : null;
}

/** Which button acknowledges, for the controller in use (status.pad) and the keyboard. */
export function ackHint(status) {
  const p = (status && status.pad) || {};
  const kind = String(p.kind || '').toUpperCase();
  if (p.connected && kind === 'XBOX') return 'X button or M: acknowledge';
  return 'Square button or M: acknowledge';
}

/** [{ label, text, bad }] of an alert's live values: the value now, its unit and its limit. */
export function liveValues(adv, store) {
  const list = adv && Array.isArray(adv.values) ? adv.values : [];
  const out = [];
  for (const v of list) {
    const x = store && store.has(v.signal) ? store.get(v.signal) : NaN;
    if (!isNum(x)) continue;
    const dp = Math.abs(x) >= 100 ? 0 : Math.abs(x) >= 10 ? 1 : 2;
    const lim = isNum(v.limit) ? Number(v.limit) : NaN;
    const bad = isNum(lim) && (v.kind === 'min' ? x < lim : v.kind === 'max' ? x > lim : false);
    const limit = isNum(lim) ? ` (${v.kind} ${fmt(lim, Number.isInteger(lim) ? 0 : 1)})` : '';
    out.push({ label: String(v.label), text: `${fmt(x, dp)} ${v.unit}${limit}`, bad });
  }
  return out;
}

/**
 * A card with the advice of one alert. opts.ack: the acknowledge hint (unacknowledged alerts);
 * opts.source: show where the procedure comes from; opts.note: a line under the title ("+2 more").
 * The live values go in the element returned as card.values; fill them with updateValues().
 */
export function adviceCard(adv, opts = {}) {
  const level = LEVELS.includes(adv.level) ? adv.level : 'ADVISORY';
  const steps = Array.isArray(adv.do) ? adv.do : [];
  const values = h('div', { class: 'adv-values' });
  const card = h('div', { class: `adv adv-${level}` },
    h('div', { class: 'adv-head' },
      h('span', { class: 'adv-msg' }, String(adv.text || '')),
      h('span', { class: 'adv-level' }, level),
      opts.note ? h('span', { class: 'adv-note' }, opts.note) : null),
    h('div', { class: 'adv-row' }, h('span', { class: 'adv-k' }, 'Why:'), h('span', { class: 'adv-why' }, String(adv.why || ''))),
    h('div', { class: 'adv-row' }, h('span', { class: 'adv-k' }, 'Do:'),
      h('ol', { class: 'adv-do' }, ...steps.map((s) => h('li', null, String(s))))),
    values,
    opts.ack ? h('div', { class: 'adv-ack' }, opts.ack) : null,
    opts.source && adv.source ? h('div', { class: 'adv-src' }, `Source: ${adv.source}`) : null);
  card.values = values;
  return card;
}

/** Fill the live values of a card (call at a few Hz: the values come with the frames). */
export function updateValues(card, adv, store) {
  const vals = liveValues(adv, store);
  const sig = vals.map((v) => `${v.label}|${v.text}|${v.bad}`).join('\n');
  if (card.values._sig === sig) return;
  card.values._sig = sig;
  card.values.replaceChildren(...vals.map((v) => h('span', { class: 'adv-val' + (v.bad ? ' bad' : '') },
    h('b', null, v.label), ' ', v.text)));
}

/**
 * A crash as a window shows it, or null when the aircraft has not crashed:
 * { title: 'CRASHED' | 'COLLISION', text, again: [{ id, label, hint, cmd }] }. The reason, what was
 * hit and the commands come from the simulator (status.crash); an older simulator gives only the
 * flag and the reason.
 */
export function crashInfo(status) {
  const s = status || {};
  const c = s.crash || { crashed: !!s.crashed, reason: s.crash_reason || '' };
  if (!c.crashed) return null;
  const reason = String(c.reason || 'no reason given');
  const hit = String(c.hit || '');
  let text = reason;
  if (c.kind === 'obstacle' && hit) text = hit.charAt(0).toUpperCase() + hit.slice(1);
  else if (c.kind === 'ground' && hit) text = `${reason}: the aircraft hit ${hit}`;
  else if (c.kind === 'in_flight') text = `${reason}, in flight`;
  const again = Array.isArray(c.again) && c.again.length ? c.again
    : [{ id: 'start', label: 'FLY AGAIN FROM THE START LOCATION', hint: 'on the ground, engines off', cmd: 'sim reset ground' }];
  return { title: c.kind === 'obstacle' ? 'COLLISION' : 'CRASHED', text: `${text}.`, again };
}
