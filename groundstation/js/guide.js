// Pilot guide: the controls and help card (shown on request in every window: F1 or ?, the image
// generator's menu, "ui help on|off|toggle") and the first flight in five steps (the launcher's
// HOW TO FLY). One text for every window: the overlay of the flying view, the ground station, the
// telemetry window and the launcher all draw it from here.
//
// The controller mapping is docs/controller.md (sim/pad_map.c, js/input.js); the keys are those of
// the ground station (js/input.js, js/main.js) and of the image generator's window (docs/flying.md).

import { h, isTyping } from './util.js';

// [what, controller (PS5; Xbox in brackets), keyboard]
const SECTIONS = [
  {
    title: 'START AND STOP',
    intro: 'You start on the ground: on a helipad, else at the end of the longest runway, facing along it.',
    rows: [
      ['Engines one step up: OFF, IDLE, FLY', 'D-pad up', 'ENGINES tab, cockpit switches'],
      ['Wait for the note ENGINES: IDLE, then step up to FLY', '', ''],
      ['Wait for the note ROTOR AT FLIGHT SPEED: ready to lift off', '', 'ENG display'],
      ['Engines one step down (on the ground)', 'D-pad down, hold 1 s', 'ENGINES tab'],
      ['Rotor brake on or off (on the ground, engines off, below 50 % NR)', 'L3 (LS), hold 1 s', 'K held 1 s; ENGINES tab'],
    ],
  },
  {
    title: 'FLY BY HAND',
    rows: [
      ['Stick: forward, back, left, right', 'Left stick', 'W S A D'],
      ['Pedals: turn the nose', 'L2 / R2 (LT / RT)', 'Q / E'],
      ['Lever (collective): up to climb, down to descend; it stays', 'Right stick up / down', 'R / F'],
      ['Lift off: raise the lever above the middle', '', ''],
      ['Hold this height: lever to its detent', 'Triangle (Y)', 'C'],
      ['Hands off: holds its place, or its speed above 30 kt of airspeed', '', ''],
      ['Fine control', 'L1 (LB) held', 'Shift'],
      ['Land: HOVER, then lower the lever slowly', '', ''],
    ],
  },
  {
    title: 'AUTOPILOT',
    rows: [
      ['HOVER: slow down and hold the spot', 'Cross (A)', 'AUTOPILOT tab'],
      ['Next mode: ALT, HDG, SPD hold what you have now, then HOVER, AUTO LAND, off', 'D-pad right', 'AUTOPILOT tab'],
      ['On the ground with the rotor at 100 %: AUTO T/O (takes off, hovers at 10 m)', 'D-pad right', 'AUTOPILOT tab'],
      ['Autopilot off (moving a control also takes over)', 'Circle (B)', 'Space'],
      ['A chosen height, heading or speed; NAV to a point', '', 'AUTOPILOT tab'],
      ['MISSION: fly a route by itself', '', 'MISSION tab: UPLOAD, ENGAGE'],
    ],
  },
  {
    title: 'ALERTS',
    intro: 'Red warning: spoken until acknowledged. Amber caution: spoken once. The card says why and what to do.',
    rows: [
      ['Acknowledge', 'Square (X)', 'M'],
      ['All alerts, with why and what to do', '', 'CAS display, CAS panel'],
      ['BACKUP FCS: the backup control unit takes over (guarded switch)', 'Create (View), hold 2 s', 'B held 2 s; FCS tab'],
    ],
  },
  {
    title: 'VIEW, MENU, HELP',
    rows: [
      ['Next view: cockpit, chase, orbit, tower', 'R1 (RB)', 'V; in Unreal 1 2 3 4'],
      ['Look round', 'R1 held + right stick', 'Mouse'],
      ['Glance at the instrument panel and back', 'D-pad left', 'P'],
      ['Vision camera picture: what the obstacle cameras see, with the obstacles found', 'R3 (RS)', 'I in Unreal'],
      ['Planned route in the scene, on and off', 'Menu: Show route', 'Menu in Unreal'],
      ['Menu (pauses); fly again after a crash', 'OPTIONS (Menu)', 'Esc in Unreal'],
      ['This card on and off', 'Menu: Help', 'F1 or ?'],
    ],
  },
];

// The first flight, with the controller: [step, what happens]
const FIRST_FLIGHT = [
  ['Press D-pad up.', 'Both engines start. Wait for the note ENGINES: IDLE (about 15 s).'],
  ['Press D-pad up again.', 'ENGINES: FLY. Wait for the note ROTOR AT FLIGHT SPEED (about 20 s).'],
  ['Push the right stick up, gently.', 'The lever rises and the helicopter lifts off. Press Triangle (Y) to hold the height.'],
  ['Fly with the left stick.', 'Let it go: the helicopter holds its place, or its speed. Cross (A) is HOVER: it slows down and stops.'],
  ['To land: Cross (A), then right stick down, slowly.', 'Or press D-pad right until the note says AUTO LAND.'],
];

const WHERE = [
  ['Autopilot', 'Cross (A) HOVER, D-pad right the next mode, Circle (B) off. Chosen heights, headings and speeds: GROUND STATION, AUTOPILOT tab.'],
  ['Missions', 'MISSION & OBSTACLES: choose a destination, UPLOAD, ENGAGE. The helicopter takes off, flies the route and lands by itself.'],
  ['Alerts', 'A card says why an alert is on and what to do. Square (X) acknowledges. Failures to practise: SCENARIOS.'],
  ['Help in flight', 'F1 or ? in a window, Help in the Unreal menu (OPTIONS or Esc): every control on one card.'],
  ['Keyboard', 'In the ground station: W S A D stick, Q E pedals, R F lever, C hold height, Space autopilot off, M acknowledge.'],
];

/** The controls and help card: every control on one screen, controller and keyboard. */
export function helpCard() {
  const col = (s) => h('section', { class: 'help-sec' },
    h('h3', null, s.title),
    s.intro ? h('p', { class: 'help-intro' }, s.intro) : null,
    h('table', null, ...s.rows.map(([what, pad, keys]) => h('tr', { class: pad || keys ? '' : 'plain' },
      h('td', { class: 'what' }, what), h('td', { class: 'pad' }, pad), h('td', { class: 'keys' }, keys)))));
  return h('div', { class: 'help-card', role: 'dialog', 'aria-label': 'Controls and help' },
    h('div', { class: 'help-head' },
      h('span', { class: 'help-title' }, 'AZOS  CONTROLS AND HELP'),
      h('span', { class: 'help-legend' }, h('b', { class: 'pad' }, 'CONTROLLER'), ' PS5 (Xbox)   ', h('b', { class: 'keys' }, 'KEYBOARD, WINDOWS')),
      h('span', { class: 'help-close' }, 'F1, ? or the menu closes this')),
    h('div', { class: 'help-cols' },
      h('div', { class: 'help-col' }, col(SECTIONS[0]), col(SECTIONS[1])),
      h('div', { class: 'help-col' }, col(SECTIONS[2]), col(SECTIONS[3]), col(SECTIONS[4]))));
}

/** The first flight in five steps with the controller, and where the rest is (the launcher). */
export function howToFly() {
  return h('div', { class: 'howto' },
    h('ol', { class: 'howto-steps' }, ...FIRST_FLIGHT.map(([step, then]) => h('li', null, h('b', null, step), ' ', then))),
    h('dl', { class: 'howto-where' }, ...WHERE.flatMap(([k, v]) => [h('dt', null, k), h('dd', null, v)])));
}

/** Whether a status says the help card is shown (status.app.ui.help), or null for a simulator
    that does not say (an older one: the page keeps its own switch). */
export function helpShown(status) {
  const ui = status && status.app && status.app.ui;
  return ui && typeof ui.help === 'boolean' ? ui.help : null;
}

/**
 * F1 or ? shows and hides the help card in every window ("ui help toggle"); Esc hides it while it
 * is shown. local(toggle) is called instead when the simulator has no such command (an older one).
 */
export function installHelpKey(net, store, local) {
  window.addEventListener('keydown', (e) => {
    const typing = isTyping(e.target);
    const shown = helpShown(store.status);
    const help = e.key === 'F1' || (e.key === '?' && !typing && !e.ctrlKey && !e.altKey && !e.metaKey);
    const esc = e.key === 'Escape' && shown === true;
    if (!help && !esc) return;
    e.preventDefault();
    if (e.repeat) return;
    if (shown === null) {
      if (local) local(help ? 'toggle' : 'off');
    } else {
      net.send(help ? 'ui help toggle' : 'ui help off');
    }
  });
}
