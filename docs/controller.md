# Game controller: mapping and feedback

The simulator flies with a game controller (a PS5 DualSense first; a PS4 or Xbox controller
works the same, without the DualSense extras). Two programs can read it:

- **The simulator, natively** (`sim/pad_native.c`, SDL3, when the build finds
  `third_party/SDL3`; `sh tools/get_sdl3.sh` fetches it). It reads the controller without a
  window and in the background, at 200 Hz, so the controller keeps flying while another program
  (an image generator) has the focus, and it drives the rumble motors, the adaptive triggers,
  the lightbar, the player LEDs and the mute LED.
- **The ground station** (`groundstation/js/input.js`, Gamepad API) while its page has the
  focus. It has rumble only (Gamepad API `dual-rumble`), from the levels the simulator sends.

While the simulator has a controller open (`status.pad.enabled` and `connected`), the ground
station leaves the gamepad alone; its keyboard still flies (it sends inputs while a flight key
is held, then until the stick and pedals are back at centre). The native controller takes
control back when a stick moves by more than the take-over threshold or a button is pressed.
`pad off` hands the controller to the ground station, `pad on` takes it back.

## Mapping

The same in both programs. The constants live in `sim/pad_params.h` and `input.js`;
`tests/unit/test_pad.c` reads `input.js` and checks that they are equal.

PS5 names first, Xbox names in brackets.

| Control | Does |
|---|---|
| Left stick | Cyclic (forward = nose down, +lon) |
| Right stick up / down | Collective lever rate, up to 50 % of travel per second; centred = lever stays |
| Right stick left / right, L2 / R2 [LT / RT] | Pedals (L2 left, R2 right, added to the stick) |
| L1 [LB] held | Fine stick and pedals (35 %) |
| ✕ [A] | HOVER (`btn hover`) |
| ○ [B] | Autopilot off (`btn ap_off`) |
| □ [X] | Acknowledge MASTER WARNING and MASTER CAUTION (also ends a repeating warning voice) |
| △ [Y] | Lever to the hold detent (0.5): the FMS and HOVER take the collective from there |
| R1 [RB] tap | Next camera: the image generator's cockpit, chase, orbit, tower, cockpit ... (`ig view next`); without an image generator the ground station's 3D camera |
| R1 [RB] held + right stick | Look round: the image generator's chase or orbit camera turns (in the cockpit, the head); the pedals hold and the lever stays meanwhile; the chase camera eases back behind the aircraft after release |
| D-pad left | Glance at the panel and back (ground station and image generator cockpit views) |
| R3 [RS] (right stick click) | The image generator's vision camera picture on or off (`ig camera`): what the forward obstacle cameras see, with the boxes of the obstacles the vision computer reports ([cigi-ig.md](icd/cigi-ig.md#vision-camera)) |
| D-pad right | The next autopilot mode (`ap next`). In flight: ALT, HDG, SPD (while the forward-flight law flies), HOVER, AUTO LAND, then autopilot off; ALT, HDG and SPD first set their selection to the present altitude, heading and forward speed, so they hold what the aircraft has. On the ground: AUTO T/O. The lever goes to the hold detent first (as triangle) and the button follows 0.5 s later. Not used while the mission flies or AUTO T/O climbs. A state note says what engaged, or why not |
| OPTIONS [Menu] | With the image generator's menu (`status.ig.menu.avail`): open or close it (the simulation pauses while it is open); else pause / resume |
| D-pad up | Each engine switch one step up (OFF, IDLE, FLY) |
| D-pad down held 1 s | On the ground only: each engine switch one step down |
| Create [View] held 2 s | Guarded BACKUP FCS switch (`bcu sw on`): the backup control unit takes the actuators. The hold stands for the guard. One way: the switch is opened, and the unit reset on the ground, on the FCS tab |
| L3 [LS] (left stick click) held 1 s | Rotor brake lever (`sw rbrk ON` / `OFF`): applied if released, released if applied. The hold stands for the release button of the lever. Apply it only on the ground, below 50 % NR, both engines off (keyboard: K held 1 s) |

**In the image generator's menu** (open: the controller does not fly; stick, pedals and lever
hold): D-pad up / down move, D-pad left / right change a value (view, volume), ✕ [A] selects,
○ [B] goes back or closes, OPTIONS [Menu] closes. The menu (`ig/unreal/.../AzosMenu.h`):
Resume, View, Engines (right or ✕: both engine switches a step up; left: a step down, on the
ground only), Autopilot (a page: HOVER, ALT, HDG, SPD, AUTO T/O, AUTO LAND, the loaded mission,
All off, Back), Controls and help (F1), Advice of the alerts on/off, Open telemetry window, Open
ground station, Sound on/off, Volume, Status text (H), Show route (the FMS's route in the
scene, on at the start), Vision camera (I, R3: the camera picture, off at the start), Quit the
image generator (asks first).
After a crash the crash screen offers Fly again from here, Fly again from the start location,
Change location and Menu.

**Keyboard** (the image generator's window): Esc the menu (mouse, arrows, Enter, Backspace work
in it), 1-5 cockpit / chase / orbit / tower / free, 0 back to the simulator's view, C reset the
head look, P glance, M acknowledge, H status text, I the vision camera picture, F1 the help
card. In the ground station: C the lever to the detent, M acknowledge, P glance (also the image
generator's when it shows the cockpit), B held 2 s the guarded BACKUP FCS switch, F1 or ? the
help card, Space autopilot off.

**ENGAGE** on the MISSION tab with the simulator's controller active puts its lever in the
detent and presses the FMS button 0.5 s later (`route engage`, HLR-FCS-216): one click. When the
FMS does not engage, the tab says why (`status.mission.why`) and what to do with the input in
use.

| Constant | Value | `pad_params.h` | `input.js` |
|---|---|---|---|
| Stick dead zone | 12 % | `PAD_DEAD` | `DEAD` |
| Trigger dead zone | 5 % | `PAD_TRIG_DEAD` | `TRIG_DEAD` |
| Fine stick | 35 % | `PAD_FINE` | `FINE` |
| Lever rate | 0.5 / s | `PAD_COLL_RATE` | `COLL_RATE_PAD` |
| Take-over movement | 0.25 | `PAD_TAKEOVER` | `TAKEOVER` |
| Engine-down hold | 1 s | `PAD_ENG_DOWN_HOLD_S` | `ENG_DOWN_HOLD_MS` |
| BACKUP FCS hold | 2 s | `PAD_BACKUP_HOLD_S` | `BACKUP_HOLD_MS` |

D-pad right was the one control of the mapping still free in flight (in the image generator's
menu it changes a value; the menu is open then and the controller does not fly). The guarded
BACKUP FCS switch therefore sits on Create [View], held 2 s: a button no other action uses, so
the hold cannot also step the autopilot. R3 [RS], the right stick click, shows the image
generator's vision camera picture: a press that does not fly, away from R1 + right stick (look
round, which moves the stick but does not click it). L3 [LS], held 1 s, moves the rotor brake
lever: a hold, so that a stick pressed while flying does not move it (CS 27.1151 asks that the
brake cannot be applied inadvertently in flight). The touchpad and the PS button stay unused.

A controller that has just appeared ignores the buttons already held. With `pad set coll r2`
the native controller flies the lever with R2 (absolute position, an adaptive trigger) and the
pedals with the right stick.

On the stick lever the native controller adds the feel of the lever: it slows to 30 % through
the detent band (a notch, with a click on the light motor) and to 25 % beyond the soft stop
when pushing up.

**Disconnect.** When the open controller goes away the stick and pedals are centred, the lever
is held, and the event log says so; when it comes back (or another one is connected) it is
opened again and takes control on its next movement.

## Feedback

`sim/pad_haptics.c` computes the feedback at 100 Hz from the aircraft state; the rumble is sent
at 50 Hz. The heavy, low-frequency motor carries what the airframe does at low frequency; the
light, high-frequency motor carries vibration and buzz. Contributions add as a root sum of
squares, are scaled by the master intensity, and levels under 3 % are sent as 0.

| Effect (`fx.`) | Source | Motor |
|---|---|---|
| `seat` | Vertical and lateral specific force through a 0.5 Hz high-pass (jolts, not the steady 1 g) | low (vertical), high (lateral) |
| `rotor` | 1/rev beat at the rotor rate and 4/rev (about 26 Hz), growing with speed and load | low, high |
| `drive` | Drive train and tail drive vibration: the HUMS signals of the drive-train model when it is built in, else an estimate | high |
| `etl` | Translational lift shudder between 8 and 15 m/s | low |
| `vrs` | Vortex ring buffet: descent above 0.35 of the hover induced velocity at low speed | both, random |
| `stall` | Retreating blade stall: blade loading CT/σ near its limit at high advance ratio | both |
| `turb` | Rate of change of turbulence and gust velocity | high |
| `engine` | Start whine fading as the rotor comes up, light-off thump, rotor run-up shake on the ground | high, low |
| `ground` | Touchdown bump with sink rate, hard landing (2.5 m/s and more), sliding on the skids | low, high |
| `failures` | Patterns: flame-out (bang, yaw swing, spool-down), tail rotor drive (double bang, buzz), hydraulics (two thuds, faint buzz), servo jam (sharp double knock) | both |
| `soft_stop` | Lever beyond the power-limit soft stop: 8 Hz knock growing with the push | low |
| `detent` | Lever entering the detent: 35 ms click | both |
| `shaker` | Envelope shaker of the flight computers: 10 Hz rattle | high (some low) |

**Tactile cues.** The three lanes compute the cues (`apps/fcs/src/fcs_cue.c`, HLR-FCS-190 to
197) and drive them, voted, through the HAL inceptor-cue output; the simulator takes the median
of the lanes:

- collective soft stop at the power limit (torque, TOT or N1, all-engines or OEI limits): the
  lever position where the present excess power is used up;
- collective detent at hover power (the zero vertical-speed detent) or at the trim collective
  in the direct heave mode;
- cyclic and pedal shaker at the bank and pitch limits of the active law, near the never-exceed
  speed, at low rotor speed and in the vortex-ring region.

**Triggers** (DualSense, `out.triggers`). With the lever on the stick the triggers are the
pedals: a light resistance (`pedal_feel`, 0..8), stiffer while the lever is pushed into the
soft stop, and vibrating (25 Hz) with the shaker. With the lever on R2, R2 has the light
resistance, a firmer zone at the detent and a wall from the soft stop; L2 vibrates with the
shaker. Controllers with trigger motors (Xbox) get the shaker and the push on those.

**Lights.** Lightbar (`out.lightbar`): flashing red at 2 Hz with MASTER WARNING, amber with
MASTER CAUTION, otherwise the calm colour (`calm`, default 0,48,64). Player LEDs
(`out.player_leds`): the three middle LEDs are the servo engage relays of lanes A, B and C.
Mute LED (`out.mute_led`): autopilot disengaged with the rotor turning.

**Leaving.** On exit (Ctrl+C), on `pad off` and on a controller change the simulator stops the
rumble, turns the trigger effects off, clears the player and mute LEDs and sets the lightbar to
a dim blue. A controller that has gone cannot be reached; it gets its outputs again
when it is opened. Each rumble command lasts 0.2 s, so the rumble stops by itself if the
simulator stalls or is killed; trigger effects then stay until the controller is opened again
or switched off.

## Settings

Kept by the simulator in `controller.cfg` in its NVM folder, changed from the CONTROLLER tab
or with `pad set <key> <value>`:

| Key | Values |
|---|---|
| `intensity` | 0..1 (default 0.7) |
| `native` | 1: the simulator reads the controller; 0: the ground station does |
| `coll` | `stick` (right stick rate) or `r2` (R2 position) |
| `pedal_feel` | 0..8 trigger resistance of the pedals |
| `calm` | lightbar colour `r,g,b` |
| `select` | preferred controller name (empty: the first PS5, else the first found) |
| `fx.<effect>` | 0 / 1 for each effect above |
| `out.<output>` | 0 / 1 for `triggers`, `lightbar`, `player_leds`, `mute_led` |

## Simulator options and commands

| Option | Does |
|---|---|
| `--no-pad` | Do not open a controller (automated tests) |
| `--pad-list` | List the controllers and exit (nothing is sent to them) |
| `--pad-probe` | List, open the preferred controller, one 300 ms rumble pulse at 25 %, reset, exit |

Commands (`docs/icd/ground-station-protocol.md`): `pad list`, `pad select <n>`, `pad on`,
`pad off`, `pad test` (1.5 s: rumble pattern, trigger resistance, caution then warning colour),
`pad pulse`, `pad set <key> <value>`, `pad save`.

**Bluetooth.** A DualSense over Bluetooth starts in its simple report mode; SDL switches it to
the enhanced reports when it opens it, which the triggers, LEDs and rumble need. If they do not
respond over Bluetooth, use USB or reconnect the controller with the simulator running.
