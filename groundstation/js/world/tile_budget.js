// Budget of Google Photorealistic 3D Tiles requests. Google bills Map Tiles requests beyond a free
// monthly allowance, so every request this page makes to GOOGLE_TILES_HOST is counted and capped
// (docs/design/google-tiles-budget.md):
//
//   * One counter for every client on this computer, the ground station and the Unreal IG alike:
//     the simulator keeps it in a file (sim/gtiles.c). GET GOOGLE_TILES_API_URL answers today's
//     and this month's totals (UTC) and the caps from local_config.json; POST {"delta": n} adds n.
//   * install() wraps window.fetch (3DTilesRendererJS and its Google plugin load everything with
//     fetch): a Google request is counted when it is made, and the count is posted in batches, at
//     most every GOOGLE_TILES_FLUSH_MS and at once when the page is hidden or closed.
//   * Before each request, the last known totals plus the requests not yet posted are checked
//     against the caps. At a cap the request is refused (it never leaves the browser), GOOGLE 3D
//     stops, the world switches to SATELLITE and a message names the limit.
//   * Without the simulator's counter (a simulator without the endpoint, another web server, an
//     error) this browser counts alone in localStorage, with the caps read from local_config.json,
//     and the WORLD card says so. Its requests are posted once the counter answers again.

import { storageGet, storageSet } from '../util.js';
import * as settings from './world_settings.js';
import * as C from './world_config.js';

const listeners = new Set();
const S = {
  source: 'starting', // 'shared' (the simulator's counter), 'local' (this browser only)
  why: '', // local: why the shared counter is not used
  utcDay: '',
  utcMonth: '',
  day: 0, // totals known for utcDay / utcMonth
  month: 0,
  pending: 0, // counted here, not posted yet
  inflight: 0, // being posted
  unshared: 0, // counted in local mode, posted when the shared counter is back
  dailyCap: null, // null: no daily limit
  monthlyCap: C.GOOGLE_TILES_MONTHLY_CAP_DEFAULT,
  capNote: '',
  stopped: null, // 'daily' or 'monthly' once a limit has stopped GOOGLE 3D
  refused: 0, // requests refused since the page loaded
};
let readyPromise = null;
let flushTimer = 0;
let notifyTimer = 0;
let nativeFetch = null;

function utcKeys(d = new Date()) {
  const iso = d.toISOString();
  return { day: iso.slice(0, C.ISO_DAY_CHARS), month: iso.slice(0, C.ISO_MONTH_CHARS) };
}

/** Today's and this month's totals (UTC), with the requests not posted yet. */
function totals() {
  const k = utcKeys();
  const extra = S.pending + S.inflight;
  return {
    utcDay: k.day,
    utcMonth: k.month,
    day: (k.day === S.utcDay ? S.day : 0) + extra,
    month: (k.month === S.utcMonth ? S.month : 0) + extra,
  };
}

/** The limit reached, 'monthly' or 'daily', or null: one more request would exceed it. */
export function limitReached() {
  const t = totals();
  if (S.monthlyCap !== null && t.month >= S.monthlyCap) return 'monthly';
  if (S.dailyCap !== null && t.day >= S.dailyCap) return 'daily';
  return null;
}

/** Why GOOGLE 3D is stopped, naming the limit ('' when it is not). */
export function message() {
  const r = limitReached();
  if (!r) return '';
  const t = totals();
  const cap = r === 'monthly' ? S.monthlyCap : S.dailyCap;
  const field = r === 'monthly' ? C.LOCAL_CONFIG_MONTHLY_CAP_FIELD : C.LOCAL_CONFIG_DAILY_CAP_FIELD;
  if (cap === 0) return `Google 3D is disabled: ${field} is 0 in groundstation/local_config.json. Showing SATELLITE.`;
  const when = r === 'monthly' ? `this month (${t.utcMonth} UTC)` : `today (${t.utcDay} UTC)`;
  return `Google 3D stopped: the ${r} limit of ${cap} Google tile requests is reached ${when}, ` +
    `${field} in groundstation/local_config.json. Showing SATELLITE.`;
}

/** Counts and caps for the WORLD card and the overlay. */
export function state() {
  return { ...S, ...totals(), reached: limitReached() };
}

/** One line for the 3D view: "Google tiles 345/900 this month · 12 today (UTC)". */
export function summary() {
  const s = state();
  const of = (n, cap) => (cap === null ? `${n}` : `${n}/${cap}`);
  return `Google tiles ${of(s.month, s.monthlyCap)} this month · ${of(s.day, s.dailyCap)} today (UTC)` +
    (s.source === 'local' ? ' · this browser only' : '');
}

export function onChange(f) {
  listeners.add(f);
  return () => listeners.delete(f);
}

function notify() {
  if (notifyTimer) return;
  notifyTimer = setTimeout(() => {
    notifyTimer = 0;
    const s = state();
    for (const f of listeners) f(s);
  }, C.GOOGLE_TILES_UI_MS);
}

/** A limit is reached: say which, and leave GOOGLE 3D for SATELLITE. */
function stop(reason) {
  const msg = message();
  if (S.stopped !== reason) console.warn('world: ' + msg);
  S.stopped = reason;
  settings.report('budget', 'error', msg);
  // after the current call (a fetch from inside the tiles renderer): the mode change disposes it
  if (settings.getMode() === 'google') setTimeout(() => settings.getMode() === 'google' && settings.setMode('satellite'), 0);
  notify();
}

/** After new totals: stop GOOGLE 3D at a limit, or clear the message once below them again. */
function check() {
  const r = limitReached();
  if (r && settings.getMode() === 'google') stop(r);
  else if (!r && S.stopped) {
    S.stopped = null;
    settings.report('budget', null);
  }
  notify();
}

// ------------------------------------------------------------------------- this browser's count

function readLocal() {
  const d = storageGet(C.LS_GOOGLE_TILES, null);
  const ok = d && typeof d === 'object' && d.days && typeof d.days === 'object' && d.months && typeof d.months === 'object';
  return ok ? d : { version: 1, days: {}, months: {} };
}

function prune(obj, keep) {
  for (const k of Object.keys(obj).sort().reverse().slice(keep)) delete obj[k];
}

/** Add n to this browser's count (n = 0: just read it). */
function addLocal(n) {
  const d = readLocal();
  const k = utcKeys();
  d.days[k.day] = (Number(d.days[k.day]) || 0) + n;
  d.months[k.month] = (Number(d.months[k.month]) || 0) + n;
  prune(d.days, C.GOOGLE_TILES_KEEP_DAYS);
  prune(d.months, C.GOOGLE_TILES_KEEP_MONTHS);
  storageSet(C.LS_GOOGLE_TILES, d);
  S.utcDay = k.day;
  S.utcMonth = k.month;
  S.day = d.days[k.day];
  S.month = d.months[k.month];
}

/** Count in this browser only: the shared counter cannot be used. */
async function goLocal(why) {
  await settings.loadLocalConfig();
  const caps = settings.localCaps();
  if (S.source === 'shared') {
    // carry the shared totals known so far into this browser's count
    const d = readLocal();
    if (S.utcDay) d.days[S.utcDay] = Math.max(Number(d.days[S.utcDay]) || 0, S.day);
    if (S.utcMonth) d.months[S.utcMonth] = Math.max(Number(d.months[S.utcMonth]) || 0, S.month);
    storageSet(C.LS_GOOGLE_TILES, d);
  }
  if (S.source !== 'local') console.warn(`world: the simulator's Google tiles counter is unavailable (${why}); counting in this browser only`);
  S.source = 'local';
  S.why = why;
  S.dailyCap = caps.daily;
  S.monthlyCap = caps.monthly;
  S.capNote = caps.note;
  addLocal(0);
  check();
}

// ------------------------------------------------------------------------- the shared counter

function applyShared(j) {
  const back = S.source === 'local';
  S.source = 'shared';
  S.why = '';
  S.utcDay = String(j.utcDay || '');
  S.utcMonth = String(j.utcMonth || '');
  S.day = Number(j.day) || 0;
  S.month = Number(j.month) || 0;
  S.dailyCap = Number.isInteger(j.dailyCap) ? j.dailyCap : null;
  S.monthlyCap = Number.isInteger(j.monthlyCap) ? j.monthlyCap : C.GOOGLE_TILES_MONTHLY_CAP_DEFAULT;
  S.capNote = String(j.capNote || '');
  if (back && S.unshared > 0) {
    S.pending += S.unshared; // counted while the counter was away: post them now
    S.unshared = 0;
    schedule();
  }
  check();
}

const validAnswer = (j) => j && typeof j === 'object' && Number.isFinite(j.day) && Number.isFinite(j.month);

/** Read the shared totals and caps (or fall back to this browser's count). */
async function refresh() {
  let why = '';
  try {
    const r = await nativeFetch(C.GOOGLE_TILES_API_URL, { cache: 'no-store' });
    const j = await r.json().catch(() => null);
    if (r.ok && validAnswer(j)) {
      applyShared(j);
      return;
    }
    why = (j && j.error) || `HTTP ${r.status}`;
  } catch (err) {
    why = (err && err.message) || String(err);
  }
  await goLocal(why);
}

function schedule() {
  if (!flushTimer) {
    flushTimer = setTimeout(() => {
      flushTimer = 0;
      flush(false);
    }, C.GOOGLE_TILES_FLUSH_MS);
  }
}

/** Post the requests counted (leaving: the page is being hidden or closed). */
async function flush(leaving) {
  const n = S.pending;
  if (n <= 0) return;
  if (S.source !== 'shared') {
    S.pending = 0;
    S.unshared += n;
    addLocal(n);
    notify();
    return;
  }
  const body = JSON.stringify({ delta: n });
  if (leaving) {
    // a beacon is delivered even when the page closes; the next read corrects the totals
    let sent = false;
    try {
      sent = navigator.sendBeacon(C.GOOGLE_TILES_API_URL, new Blob([body], { type: 'application/json' }));
    } catch {
      sent = false;
    }
    if (sent) {
      S.pending -= n;
      S.day += n;
      S.month += n;
    }
    return;
  }
  S.pending -= n;
  S.inflight += n;
  let why = '';
  try {
    const r = await nativeFetch(C.GOOGLE_TILES_API_URL, {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body, cache: 'no-store', keepalive: true,
    });
    const j = await r.json().catch(() => null);
    S.inflight -= n;
    if (r.ok && validAnswer(j)) {
      applyShared(j);
      return;
    }
    why = (j && j.error) || `HTTP ${r.status}`;
  } catch (err) {
    S.inflight -= n;
    why = (err && err.message) || String(err);
  }
  S.pending += n;
  await goLocal(why);
  flush(false); // into this browser's count
}

// ------------------------------------------------------------------------- the fetch guard

function isGoogle(input) {
  try {
    const url = typeof input === 'string' ? input : input instanceof URL ? input.href : (input && input.url) || '';
    return new URL(url, location.href).hostname === C.GOOGLE_TILES_HOST;
  } catch {
    return false;
  }
}

async function guarded(input, init) {
  await ready();
  const r = limitReached();
  if (r) {
    S.refused++;
    if (S.stopped !== r || settings.getMode() === 'google') stop(r);
    throw new Error(message());
  }
  S.pending++;
  schedule();
  const now = limitReached();
  if (now) stop(now); // that was the last request allowed: stop before the renderer asks for more
  else notify();
  return nativeFetch(input, init);
}

/** The shared totals and caps are known (or this browser counts alone). */
export function ready() {
  install();
  if (!readyPromise) readyPromise = refresh();
  return readyPromise;
}

/** Wrap window.fetch so that every Google Map Tiles request is counted and capped (once). */
export function install() {
  if (nativeFetch) return;
  nativeFetch = window.fetch.bind(window);
  window.fetch = (input, init) => (isGoogle(input) ? guarded(input, init) : nativeFetch(input, init));
  window.addEventListener('pagehide', () => flush(true));
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'hidden') flush(true);
  });
  setInterval(() => {
    if (settings.getMode() === 'google' && document.visibilityState === 'visible') refresh();
  }, C.GOOGLE_TILES_REFRESH_MS);
  ready();
}

/** May GOOGLE 3D start? When a limit is reached: no, with the message, and SATELLITE is selected. */
export async function allowGoogle() {
  await ready();
  const r = limitReached();
  if (!r) return true;
  stop(r);
  return false;
}
