# AZOS

AZOS is a small time-partitioned real-time operating system for flight-critical software,
written in C99. On top of it runs a triplex fly-by-wire flight control computer for a light
twin-engine helicopter: a digital replacement for a legacy mechanical and hydro-mechanical
flight control system, in which the computer commands the servo actuators and the engines.
A software-in-the-loop simulator and a browser ground station let you fly it on your own
computer and watch every signal.

![The AZOS ground station: HOVER pressed in cruise. The FMA shows HOVER DECEL; the charts show the
altitude held and the nose coming up to about 7 degrees to slow down.](docs/images/ground-station.png)

*The ground station in cruise, a few seconds after HOVER was pressed: 3D view, primary flight
display with the flight-mode annunciator, rotor and engine gauges, crew alerting, and live signal
charts.*

The project is laid out as a DO-178C template: high-level requirements in a document,
low-level requirements as Doxygen tags on every function, tests tagged with what they
verify, and a traceability tool that ties them together (on <!--n:date-->2026-12-03<!--/n-->: <!--n:hlr-->421<!--/n--> high-level and
<!--n:llr-->1688<!--/n--> low-level requirements; <!--n:cases-->683<!--/n--> test cases, <!--n:cases_unit-->464<!--/n--> unit and <!--n:cases_scn-->219<!--/n--> closed-loop scenarios, <!--n:tagged-->521<!--/n--> of them
tagged with the requirements they verify; every requirement traced, and <!--n:llr_tested-->1446<!--/n--> of the <!--n:llr-->1688<!--/n--> low-level
requirements named by a test). The counts are rewritten from the sources by `make counts`. The life-cycle data (plans,
standards, requirements, design, verification cases and results, configuration index, safety
assessment and accomplishment summary) starts at [docs/do178c/README.md](docs/do178c/README.md).
A system safety assessment of the flight control system as built (functional hazard assessment,
fault trees for loss of and erroneous flight control, FMEA, common cause analysis, and every
failure condition against the test that shows it, with the gaps) is in
[docs/safety/README.md](docs/safety/README.md); like everything here it is a demonstration, not
reviewed by an authority.
How it works, with a glossary of every term and variable, is explained in
[docs/design/README.md](docs/design/README.md).

> **Demonstration project.** AZOS has not been reviewed by a certification authority, its
> tools are not qualified, and it must not be used to fly anything real. What it does not do yet
> is listed under [Known limits](#known-limits).

**What you need** (the software is free): Windows 11 with MinGW-w64 gcc and GNU make, Python 3.9 or later
(standard library only, nothing to install with pip), and Edge or Chrome. A PS5, PS4 or Xbox
controller is optional (the keyboard flies too), and so is SDL3 for the controller's feedback.
The Unreal image generator needs Unreal Engine 5.8, Visual Studio 2022 Build Tools, Cesium for
Unreal, a DirectX 12 graphics card, about 70 GB of disk and a free Cesium ion token. Linux and
WSL build the simulator and run every test. Versions, install steps, keys and ports:
**[docs/SETUP.md](docs/SETUP.md)**.

## Quick start (Windows)

1. Install what [docs/SETUP.md](docs/SETUP.md) lists, build once (`make`, see [Fly it](#fly-it)),
   then put AZOS in the Start menu, from the repository folder:

   ```
   powershell -ExecutionPolicy Bypass -File tools\app\install.ps1
   ```

2. Pin it: **Start > All > AZOS**, right-click, **Pin to taskbar** (Windows lets only you pin).
3. Click **AZOS** on the taskbar. The simulator starts hidden on the first free port from 8090
   to 8099 (no console window; its output goes to `logs\`, which also says which build runs) and the
   **AZOS launcher** opens. Click AZOS again at any time, even twice quickly, to bring the
   launcher back: it never starts a second simulator.
4. In the launcher, **FLY IN UNREAL** starts the Unreal image generator on your Unreal monitor
   with the free Cesium world and connects it ([High-fidelity graphics](#high-fidelity-graphics-unreal-engine));
   **TELEMETRY** opens the flight data, map, lanes and plots on the other monitor.

![The AZOS launcher](docs/images/launcher.png)

| Launcher button | What it does |
|---|---|
| FLY IN UNREAL | starts the Unreal IG (the packaged build in `D:\AzosIG\package`, else the editor's game mode) on the chosen monitor and connects it; STOP UNREAL next to its status stops it |
| HOW TO FLY | the first flight in five steps with the controller, and where the autopilot, the missions and the help are. Open when the launcher starts, until you close it once ([Help, state notes and alert advice](#help-state-notes-and-alert-advice)) |
| TELEMETRY | flight data without a 3D view, for a second monitor: primary flight display, engines and rotor, fuel and drive train, crew alerts, map with the route, flown path and obstacles, the three lanes and injected faults, live plots. It only shows: it sends no pilot input |
| GROUND STATION | the full ground station, with its 3D view |
| MISSION & OBSTACLES, SCENARIOS | the ground station's MISSION or SCENARIOS tab without the 3D view |
| CHANGE LOCATION | an airport (ICAO, IATA, name or city), then a runway end or helipad: **START AT**; or click a point on the map and give a heading: **START AT MAP POINT**. The simulator restarts on the ground there (rotor turning unless you untick it); Unreal and every window follow |
| SETTINGS | the monitor for Unreal and for the other windows (a sketch of your monitors shows which is which), Unreal's sound, and the scenery: free Cesium (default) or Google 3D (billed per tile; it shows this month's Google tile requests against the cap) |
| QUIT AZOS | stops the Unreal IG and the simulator AZOS started, and closes the AZOS windows |

After a crash the launcher shows a red card with what happened (the reason, and what was hit) and
the ways to fly again: FLY AGAIN FROM HERE (a hover 30 m above the place), FLY AGAIN FROM THE START
LOCATION, CHANGE LOCATION. The telemetry window shows a CRASHED banner with the reason.

![The AZOS telemetry window in cruise: primary flight display and mode annunciator, rotor and
engine gauges, fuel and drive train, map, height, speed and rotor plots, the three lanes, crew
alerts and mission progress](docs/images/telemetry-window.png)

The windows open without browser tabs or address bar (Edge, else Chrome, on a profile of their
own) and group under the AZOS taskbar button. The settings are kept in
`groundstation/app_settings.json`. Remove the entry with `tools\app\uninstall.ps1`. Needs Python
3.9 or later and Edge or Chrome; the starter runs `make sitl` first when `make` is on the PATH.

## Fly it

**Windows** (MinGW-w64 or MSYS2 with `gcc` and `make` on the PATH): double-click `run.bat`,
or from a terminal:

```
run.bat                  # on the ground, engines off
run.bat --reset hover    # in a hover at 30 m
run.bat --reset cruise   # in cruise at 300 m and 40 m/s
run.bat --scenario microburst_approach   # any scenario in scenarios/
```

**Linux, macOS or WSL** (`gcc` or `clang`, `make`):

```
./run.sh --reset hover
```

The script builds `build/azos_sitl`, starts it, and opens the ground station at
<http://localhost:8080/>, or on the next free port when another program has 8080 (the simulator
prints the address; `--port N` asks for one port and stops if it is taken). Ctrl+C stops it.

### Controls

| Key | Control |
|---|---|
| W / S | Cyclic forward / back |
| A / D | Cyclic left / right |
| Q / E | Left / right pedal |
| R / F | Raise / lower the collective (it stays where you put it) |
| C | Collective to 0.5, the hold detent |
| Shift | Fine stick (35 %) |
| Space | Autopilot off |
| M | Press MASTER WARNING and MASTER CAUTION (acknowledge the alerts) |
| B, held 2 s | Guarded BACKUP FCS switch: the backup control unit takes the actuators |
| F1 or ? | Controls and help card, on and off in every window |
| Esc | In the Unreal image generator's window: its menu (the simulation pauses) |
| V | Camera: chase, cockpit, orbit, tower (mouse drag orbits, or looks around in the cockpit; wheel zooms) |
| P | Cockpit view: glance at the panel (all five displays) and back; tap to toggle, or hold |

The page must have focus for the inputs to be sent. In the Unreal image generator's window the
keys are Esc (menu), F1 (help card), M (acknowledge), P (glance at the panel), H (status text), I
(the vision camera's picture, also R3) and 1 to 5 (cockpit, chase, orbit, tower, free camera; 0
back to the simulator's view). The FCS tab has
the buttons that are not on a key: MON RESET (clear a tripped lane monitor, on the ground),
BACKUP RESET, FCC RESET and the lane power switches.

**PS5 controller** (DualSense, by USB or Bluetooth; a PS4 or Xbox controller works the same, Xbox
names in brackets). Use Chrome or Edge, click the page, then press any button once so the
browser shows the controller to the page; INPUT in the top bar then shows `PS5 PAD`.

| Control | Does |
|---|---|
| Left stick | Cyclic |
| Right stick left / right | Pedals |
| Right stick up / down | Raise / lower the collective (it stays where you leave it) |
| L2 / R2 (LT / RT) | Left / right pedal |
| L1 held (LB) | Fine stick (35 %) |
| ✕ (A) | HOVER: slow down and hold the spot |
| ○ (B) | Autopilot off |
| □ (X) | Acknowledge MASTER WARNING and MASTER CAUTION |
| △ (Y) | Collective to 0.5, the hold detent |
| R1 (RB) | Camera: the image generator's cockpit, chase, orbit, tower; without it the ground station's 3D camera |
| R1 (RB) held + right stick | Look round (the image generator's cameras); the pedals and the lever hold meanwhile |
| D-pad left | Cockpit view: glance at the panel and back |
| R3 (RS), right stick click | Unreal view: the vision camera picture on and off (also key I there) |
| D-pad right | Next autopilot mode. In flight: ALT, HDG, SPD (hold the height, heading and speed you have now), HOVER, AUTO LAND, then off. On the ground with the rotor at flight speed: AUTO T/O (takes off and hovers at 10 m) |
| D-pad up | Engine switches one step up: OFF, IDLE, FLY |
| D-pad down, held 1 s | On the ground: engine switches one step down (in flight only the ENGINES tab does this) |
| Create (View), held 2 s | Guarded BACKUP FCS switch: the backup control unit takes the actuators (also key B held 2 s, or the button under its guard on the FCS tab) |
| OPTIONS (Menu) | With the Unreal image generator: its menu (the simulation pauses; D-pad moves, ✕ selects, ○ goes back). Without it: pause / resume |

With the controller a whole flight needs no keyboard: D-pad up twice (IDLE, then FLY once the
engines reach IDLE), right stick up to lift off, △ to hold the height, ✕ to stop and hover. Or let
the autopilot do it: D-pad right on the ground is AUTO T/O, and D-pad right in the hover steps to
AUTO LAND. Every press is answered by a short note in the flying view (`ENGINES: IDLE`,
`AUTOPILOT: HOVER`, or why it was refused).

### Controller feedback

On Windows the simulator can read the controller itself, without a window and in the
background (so it keeps flying while an image generator has the focus), and make you feel the
aircraft through it. It needs SDL3 (zlib licence), which is not in the repository:

```
sh tools/get_sdl3.sh     # pinned SDL3 release, SHA-256 checked, into third_party/SDL3
make                     # finds it, links it and copies SDL3.dll next to azos_sitl.exe
```

Without it everything builds and runs as before and the browser reads the controller (with
rumble through the browser). `sh tools/make_release.sh` packs a Windows zip with `SDL3.dll`.

What you feel, computed from the aircraft and the flight computers:

- **Rumble**: jolts and bumps, the rotor (1/rev beat and 4/rev buzz, growing with speed and
  load), the drive train, translational-lift shudder, vortex-ring and retreating-blade-stall
  buffet, turbulence and gusts, the engine start and rotor run-up, touchdowns and hard landings,
  and a distinct pattern for an engine flame-out, a tail rotor drive failure, a hydraulic
  failure and a servo jam.
- **Tactile cues** of the flight control lanes, voted like the other outputs: a soft stop on the
  collective at the power limit (torque, TOT or N1; it moves down to the one-engine-inoperative
  limit after an engine failure), a detent at hover power, and a shaker at the bank, pitch and
  speed limits, at low rotor speed and in the vortex-ring region.
- **DualSense adaptive triggers**: the pedal triggers resist, stiffen while the collective is
  pushed into the soft stop and vibrate with the shaker (or, with `pad set coll r2`, R2 is the
  collective lever with the detent and the soft stop in its travel).
- **Lights**: the lightbar flashes red with MASTER WARNING and is amber with MASTER CAUTION, the
  player LEDs show the engaged lanes A, B, C, the mute LED lights when the autopilot is off.

The **CONTROLLER** tab shows the controller in use, its live inputs, both motors and every effect
with its switch, the cues on a lever, the trigger effects and the LEDs, and sets the intensity,
the lever mode and the pedal feel (saved by the simulator in `controller.cfg` in its NVM
folder). **TEST** plays a short pattern with trigger resistance and the alert colours.

| Simulator option or command | Does |
|---|---|
| `--no-pad` | Leave the controller alone (automated tests) |
| `--pad-list` / `--pad-probe` | List the controllers / and send one mild 300 ms pulse, then exit |
| `pad list`, `pad select <n>` | Controllers found; use another one |
| `pad off` / `pad on` | Let the browser read the controller / the simulator |
| `pad test` | 1.5 s demonstration of the feedback |
| `pad set <key> <value>` | Settings, for example `pad set intensity 0.5`, `pad set fx.rotor 0` |

A DualSense works by USB or Bluetooth; over Bluetooth SDL switches it to the enhanced reports
that the triggers and LEDs need. The mapping, the feedback model and the settings are in
[docs/controller.md](docs/controller.md).

### First flight

1. ENGINES tab: put both engine switches to **IDLE**, wait for IDLE, then **FLY**.
   The engines start under digital control and the rotor governs at 100 %.
2. Hold **R** to raise the collective above 0.5. The aircraft lifts off; press **C** to hold
   the height. With the stick centred it holds its position; deflecting the stick commands a
   ground speed (translational-rate command).
3. Push **W** to fly forward. Above 15 m/s of airspeed it changes to forward flight: the stick
   moves the speed reference, which is held when you let go; **A**/**D** bank, and the heading is
   held when the stick is centred again. (The airspeed decides, not the ground speed: into a
   20 m/s wind the change comes at 5 m/s over the ground, with a 20 m/s tail wind at 35 m/s.)
4. Press **HOVER** on the AUTOPILOT tab at any speed: the aircraft slows down at 1.5 m/s²
   holding heading and altitude (FMA: HOVER DECEL) and then holds the spot (HOVER HOLD).
5. Lower the collective with **F** to descend and land.

Then break it: on the FAULTS tab inject a sensor fault in one lane, halt a lane, blow out or
flame out an engine, give it a hot or hung start, fail a hydraulic system, starve an engine of
fuel, fail a fuel pump, drain the main gearbox oil or put metal on a chip detector; on the
ACTUATORS tab, fail one actuator's motor electronics channel or jam a servo; on the ELEC tab,
fail a generator, short a bus or cut its power for a moment; and watch the
voting, the crew alerts, the lane panels on the FCS tab and the signal charts. New warnings and
cautions light MASTER WARNING or MASTER CAUTION and sound an aural alert until you press the
lamp (or **M**). The MAINT tab is the maintenance terminal (`status`,
`faultlog`, `clearlog`, `params`, `rig`, `ibit`); maintenance mode, rigging and initiated BIT
need the aircraft on the ground with the engines off.

### Help, state notes and alert advice

Three things tell the pilot what is going on, in the flying view and in every window. They are
the same everywhere because the simulator makes them and sends them with its status.

**Controls and help card.** F1 or ? in a window, or Help in the image generator's menu, shows every
control on one screen, controller and keyboard: starting the engines, lifting off, holding the
height, each autopilot mode and how to engage it, the views, acknowledging, the menu. The same key
(or Esc, or a click on the card) hides it. The command is `ui help on|off|toggle`; every window
follows.

![The controls and help card over the outside view](docs/images/overlay-help.png)

**State notes.** When something you did takes effect, a short line says so for about three
seconds: `ENGINES: STARTING`, `ENGINES: IDLE`, `ENGINES: FLY`, `ROTOR AT FLIGHT SPEED: READY TO
LIFT OFF`, `AUTOPILOT: ALT HDG`, `AUTOPILOT OFF: a control was moved`, `MISSION ENGAGED`. When it
does not, the note is amber and gives the reason: `HOVER not available: on the ground`, `AUTO LAND
not available: ground speed above 5 m/s (HOVER first)`, `ENGINE 1 did not start: its start was
aborted. Switch OFF, then start again`. The notes are also in the EVENTS tab (PILOT NOTES).

**Alert advice.** Every crew alert comes with why it is on and what to do, in at most three
steps. The newest unacknowledged warning (else caution) is shown as a card in the flying view; it
names the cause when the simulator knows it (an injected failure, or the fault record), shows the
values to watch against their limits, and says which button acknowledges. A few seconds after the
acknowledge it leaves. An alert that is only the consequence of another waits for it: after a
double engine failure the card stays on DUAL ENG OUT (the autorotation) when BATT ONLY comes on.

![The advice card of an engine failure and a state note, over the outside view](docs/images/overlay-advice.png)

*`overlay.html` with a test background: the advice card of ENG 1 FAIL after `fault eng 1
flameout`, and the note of the HOVER button.*

| Where | What it shows |
|---|---|
| `overlay.html` | The page made to be drawn over the image generator's outside view: transparent, and empty while there is nothing to say. The advice card (top left), the notes (top right) and the help card on request ([ground-station-protocol.md](docs/icd/ground-station-protocol.md), "Overlay page") |
| Ground station | Click an alert in the CAS panel for its advice; a new warning or caution opens the card by itself (ADVICE ON/OFF on the panel turns that off in every window: `ui advice on\|off`, kept for the next start). The notes appear over the 3D view |
| Telemetry window | The advice of the selected or newest alert inside the CAS panel, with its source |
| Cockpit CAS display (`display.html?d=cas`) | The alert list, and under it WHY and DO for the newest alert |

The engine display (`display.html?d=eng`, and the engine panel of the windows) shows each engine's
switch and its state in words (OFF, STARTING, IDLE, FLY), and the cockpit PFD carries the mode
annunciator: the engaged autopilot modes in green (`AP HOVER HOLD`), `AP OFF` when none is, and
the control law when it is not NORMAL.

The advice is a database, `advice/cas.ini`: one entry per alert with the message, why, do, the
source of the procedure and what makes the action right for this simulator (how long a part
lasts in its model, which modes are lost, what the flight computers do by themselves). The
sources are the FAA Helicopter Flying Handbook (FAA-H-8083-21B, chapter 11), the EHEST leaflet
HE 11 for the levels of urgency, and the type-certificate data sheets for the limits; the
electrical alerts follow the feed table of [docs/design/electrical-power.md](docs/design/electrical-power.md)
(one bus lost: carry on; battery only: land inside the endurance, the computers stop with it).
`python tools/gen_advice.py --check` (in `make params-check` and CI) fails when an alert has no
entry and prints the lines to add. Format, sources and every entry:
[docs/design/alert-advice.md](docs/design/alert-advice.md). It is training material for this
simulator, not a flight manual.

![The launcher at its first start: HOW TO FLY is open](docs/images/launcher-howto.png)

### Scenarios, failures and weather

The **SCENARIOS** tab puts the aircraft in a situation and runs it: 50 of them, from a cold
start on the pad to an engine failure on take-off, a tail rotor drive failure (in cruise, in a
3 m and a 30 m hover, in the climb-out and on a mission), a
main gearbox oil pressure loss, chip lights, a low-fuel diversion, a microburst on the
approach, departures in a 20 m/s head or tail wind, hot and high (a take-off, and a hover at the
ceiling), fog at night, and training runs with failures at random times. Each is a short text file in `scenarios/`: the weather, the start, the autopilot
modes, and commands at set or random times after the release.

```
name Engine 1 failure in cruise
category Emergencies
order 10
desc Cruise at 300 m and 50 m/s. Engine 1 flames out after 15 s and cannot relight. ...
start air height=300 speed=50 hdg=90
at 15 fault eng 1 flameout
```

**Start anywhere** sets any position, height, heading, speed and climb, trimmed in the present
weather. The **FAULTS** tab has one-click failures (an engine, both engines, a blow-out,
hydraulics, the tail rotor drive, a jammed tail rotor control, a lane hardover, fuel starvation, a boost pump, a fuel leak,
main gearbox oil loss, a gearbox chip, a slipping freewheel, a random one), now, in 10 or 30 s
or at a random time, and a card for every drive-train, oil and fuel failure. **WEATHER / SIM** sets wind with shear and gusts, the temperature and field
elevation (it shows the density altitude), visibility, cloud, rain, the time of day and a
microburst ahead of the aircraft; the 3D view draws them.

**Sensor noise.** Every sensor the computers read has the errors of a real unit, taken from
datasheets where one is public (STIM300 IMU, NEO-M8 GNSS, HMR2300 magnetometer) and assumed
for the class of equipment otherwise:

- noise, bias drift and temperature effects;
- rotor vibration at 4/rev;
- pitot-static lag and downwash;
- GNSS multipath and outages;
- radar-altimeter dropouts;
- pilot tremor and switch bounce.

The computers receive raw pressures, air temperature and magnetic field and compute the air
data themselves. They filter, vote and monitor the inputs, and give each raw-sensor failure
its own fault code. `noise off|nominal|high` sets the level (`noise imu 2` scales one sensor
group), and `fault pitot|static|tat|mag|imu_hw <lane> <mode>` fails a raw sensor. See
[docs/design/noise-models.md](docs/design/noise-models.md) for the models, the monitors and the
measured false-alarm rate and detection times.

![SCENARIOS tab: engine 1 failure in cruise, 11 s to the failure](docs/images/scenarios.png)

![The storm scenario on the WEATHER / SIM tab: rain, low cloud and strong wind in cruise](docs/images/weather.png)

### Missions between airports

The **MISSION** tab flies a whole mission on its own. Choose a departure and a destination
among the airports of the world (OurAirports, by code, name or city), press **START AT** the
departure (`geo origin` moves the simulator's origin, field elevation and terrain there, see
[Real world](#real-world), and the aircraft waits on the ground with the rotor turning), click the OpenStreetMap map to add fly-by, fly-over
or hover waypoints, set the cruise height and speed, check the distance and time, then **UPLOAD**
and **ENGAGE**. The page puts the final approach fix on the destination runway's centreline 3 km
before the landing point.

The flight-management system in each lane (`apps/fcs/src/fcs_fms.c`, P0, 40 Hz) checks the
route (CRC-32 over the serialised fields, values, leg lengths, final leg) and loads it only when
the three lanes agree on it over the CCDL. It takes off with AUTO T/O, climbs, follows the legs
with L1 guidance and anticipated fly-by turns, starts the descent at the top of descent, slows to
25 m/s at the final approach fix, flies a 7 deg approach to a hover 15 m above the landing point
and lands with AUTO LAND. Below 150 m on the approach it watches the glide path, speed and
cross-track gates: outside one for 2 s it goes around, comes back to a fix 3 km out and tries
again (twice at most, then it hovers and leaves the landing to the pilot). With one engine out it
slows to 35 m/s, carries on and descends to touchdown itself. Any stick, pedal or lever input
takes over; FMS again resumes the mission. Every rejection and monitor raises its own fault in
the fault log. Above the radar altimeter's 400 m range the height above ground comes from the
flight plan's aerodrome elevation, or from the ground elevation learned from the radar, never
from the altitude above sea level (the PFD shows RA dashes there); a learned elevation that
disagrees with the flight plan's at the departure or the destination is reported.
`scenarios/mission_kpdx_kttd.scn` is the 17 km flight from Portland International
to Troutdale ready to engage. It sets the geo origin to KPDX first (a `geo origin` line), so the
map, the 3D world, the terrain and the IG open at Portland; the MISSION map moves to a new
origin and fits a route uploaded from elsewhere. From a terminal, `route load` and
`route engage` do the same (`docs/icd/ground-station-protocol.md`).

**Terrain-safe routes.** After START AT the simulator plans the route you are entering from its
own terrain grids, and the page shows the plan
([mission-planning.md](docs/design/mission-planning.md)):

- The **minimum safe altitude** of every en-route leg: the highest terrain within 8 km either
  side plus 300 m, or 600 m over mountains (ICAO Annex 2, 5.1.2). A leg below its minimum is
  named in red with the terrain, the place and the altitude needed, and drawn in red on the map.
  **RAISE CRUISE** puts the whole route at the highest minimum; **STEP CLIMBS** adds waypoints
  every 40 km or so and flies each leg at its own minimum, high only where the ground is.
- **BUILD TERRAIN**, when the grids do not hold the route: one click and the simulator downloads
  the elevation along the route in the background (free AWS Terrain Tiles, no key), with the
  progress on the page. It is kept in the terrain folder, so the route needs no network again.
- The **performance** from the helicopter model at the mass on board and the day's temperature:
  the power margin in the hover at both ends, in the climb to the highest level and in the
  cruise. When the power does not allow the plan, **SET SPEED** takes the fastest cruise it does.
- The **fuel**: what the route needs (take-off, each leg at its cruise's fuel flow in the wind
  set, approach and landing, and a final reserve of 30 minutes at cruise, the IFR helicopter
  reserve of 14 CFR 91.167) against the fuel in the simulator's tanks, with the spare or the
  shortfall and the fuel at the landing. Los Angeles to San Francisco as first entered (300 m,
  75 m/s) runs the tanks dry 50 km short; at 4000 m and 70 m/s it needs 552 kg of the 557 kg on
  board and lands with 96 kg, the reserve and 5 kg.

UPLOAD sends the minima with the route, and the flight computers enforce them: a route with a
leg below its minimum is refused in every lane (the Mission card says which leg, the terrain and
the altitude needed), the vertical path never goes under the active leg's minimum, and in flight
the BELOW MSA caution sounds when the aircraft is more than 30 m under it (the climb-out and the
approach excepted). Whatever the cruise speed, the climb is flown at 50 m/s, where the full climb
rate is available (8 %); the cruise speed is taken up when the level is held. The descent is
flown at 50 m/s too, down a 4 deg path, and after a leg held high by its minimum the target
comes down that path from where it was, not in a step. In cruise the flight computers predict
the fuel at the destination from the fuel on board, the fuel flow and the time to go, show it on
the Mission card (FUEL AT DEST, with the reserve), and sound DEST FUEL LOW when it is below the
30 minute reserve. TERRAIN CHECK OFF uploads without minima, for low flights between obstacles.
When ENGAGE does nothing the page says why next to it (e.g. the collective out of its hold
detent) and what to press with the input in use.

**Long flights.** The route goes up as WGS-84 latitude, longitude and altitude. The flight
computers keep every position as an integer code (9 mm), navigate from an anchor that follows
the aircraft and fly each leg as the great circle to its end, in a frame centred there. A
mission is limited by the fuel, not by a distance from the departure: KLAX to KSFO (543 km) is
one route. What is left are the limits of the numbers themselves: 89 deg of latitude, and
4000 km from the departure to any waypoint
([long-range-navigation.md](docs/design/long-range-navigation.md) has the error budget: 0.2 m
at 542 km).

**Los Angeles to San Francisco.** On the MISSION tab:

1. FROM `KLAX`, TO `KSFO`, **START AT KLAX** (the aircraft is placed at the end of runway 7L,
   1.5 km from the airport's reference point; the plan starts from there).
2. The first time only: **BUILD TERRAIN** (the elevation along the route, about 105 MB of free
   tiles, a few minutes; kept for the next time).
3. TERRAIN is red: the direct leg at 300 m is 2692 m under its minimum of 3030 m (2422 m of
   terrain west of Mount Pinos + 600 m); the power is short at 75 m/s that low, and the fuel by
   204 kg. **RAISE CRUISE TO 3000 m** (above the field: 3038 m) makes terrain and performance
   green; the fuel stays red, 39 kg short.
4. Set the CRUISE to 3960 m (3998 m) and 70 m/s: all green, 553 kg needed with the 92 kg
   reserve, 2 kg spare, landing with 94 kg after 2 h 25 min.
5. **UPLOAD** (every lane accepts it), the collective in its hold detent, **ENGAGE**. The tanks
   are full at START AT and the rotor turning on the ground burns about 3.5 kg a minute: after a
   long BUILD TERRAIN press START AT KLAX again (it fills them) before UPLOAD.
6. To watch it in under 40 minutes: WEATHER / SIM, Simulation, SPEED **4**.

The flight computers take off, climb at 50 m/s to 4000 m, accelerate to 70 m/s, fly the great
circle with a track error of about 5 m and FUEL AT DEST about 121 kg (reserve 92), descend at
50 m/s, slow to 25 m/s at the final approach fix of runway 28L and land. The test of it, from
the take-off to the landing: 2 h 22 min of flight, 447 kg of fuel used, 109 kg usable at the
landing, 2.1 m from the landing point; every lane's position within 4.4 m of the aircraft's and
the three lanes on the same position code.

**The full flights in the tests** (`tests/scenarios/test_long_flights.c`, planned by the
simulator as the MISSION tab plans them): 250 km over a mountain from Los Angeles' latitude
(made in memory, so no terrain data and no network), with a step climb to 2440 m over it, in the
default suite; KLAX to KSFO over the real terrain in the `long` group, run on demand because it
takes 15 to 30 minutes of test time:

```
make scenarios-long AZOS_TERRAIN=<terrain folder>    # or:
AZOS_LONG=1 AZOS_TERRAIN=<terrain folder> python tools/run_scenarios.py --timeout 7200 long:
```

The terrain folder is the one the simulator built with BUILD TERRAIN (`azos_sitl --terrain`,
default `terrain_cache`), or `python tools/build_terrain.py --route=KLAX/KSFO --out <folder>`.
Each flight prints its time, fuel, track error, terrain clearance, landing accuracy and every
lane's position error ([mission-planning.md](docs/design/mission-planning.md) section 11).

![KPDX to Troutdale mission at its start: the route on the map, the aircraft on the ground at Portland](docs/images/mission-kpdx.png)

![KLAX to KSFO at 300 m and 75 m/s: the leg is 2692 m below its minimum safe altitude (2422 m of terrain west of Mount Pinos plus 600 m), the power and the fuel short, with RAISE CRUISE, STEP CLIMBS and SET SPEED](docs/images/mission-terrain-check.png)

![The same route after RAISE CRUISE: terrain and performance green, the fuel 39 kg short of the route and the 30 minute reserve](docs/images/mission-fuel-short.png)

![At 3998 m and 70 m/s: terrain, performance and fuel green (2 kg spare), uploaded and accepted by every lane, ready to engage](docs/images/mission-terrain-safe.png)

![BUILD TERRAIN for a route the grids do not hold yet: the simulator downloads the elevation along it, with the progress on the page](docs/images/mission-build-terrain.png)

![KLAX to KSFO in cruise at sim speed 4: 3998 m, 70 m/s, minimum safe altitude 3210 m, fuel at the destination 122 kg against a reserve of 92 kg](docs/images/mission-klax-ksfo-cruise.png)

### Obstacles and point destinations

The MISSION map also builds the world the helicopter flies through: blocks, towers, walls and
channels, and a departure and destination anywhere on the map instead of at an airport. The
route upload carries the obstacles to the three lanes, whose flight management plans a path
round, over or through them ([obstacle-avoidance.md](docs/design/obstacle-avoidance.md)); the
simulator checks the helicopter against every one, and a contact is a crash.

The toolbar at the top of the map holds **WPT DEP DEST SELECT BLOCK CYL WALL CHANNEL**; the
**Obstacles** card under Mission sets the sizes of new shapes and edits the selected one. Every
edit is an `obs` command to the simulator, so a terminal can do the same
([ground-station-protocol.md](docs/icd/ground-station-protocol.md#obstacles)).

1. **Start somewhere.** START AT an airport as above, or pick **DEP**, click the map, and press
   **START AT DEP POINT**: the aircraft waits on the ground at that point, rotor turning (the
   origin stays where it is).
2. **A block.** Set its height in **NEW H** (m above the ground), pick **BLOCK** and drag a
   rectangle. **CYL** drags a tower from its centre out.
3. **A wall.** Set **WALL** (thickness, m) and the height, pick **WALL** and drag from one end to
   the other, or click the two ends.
4. **A channel.** Set **GAP**, **H** and **ROOF** (a roof makes it a tunnel), pick **CHANNEL** and
   drag its centreline. The map labels it THROUGH when the gap is wider than twice the planner's
   margin (25 m each side), AROUND otherwise.
5. **Edit.** With **SELECT**, click an obstacle to edit its sizes and heights in the card, drag it
   to move it, drag the round handle to turn it, and press Delete (or right-click) to remove it.
   **MARGIN** draws the planner's margin round each one. Heights are written on the map and in
   the 3D view, which shows the obstacles as concrete.
6. **A destination.** Pick **DEST** and click the landing point. The route ends with a landing
   on the ground there, flown on the flight management's own approach (no runway needed; the
   last waypoint before it must be at least 500 m away). Add WPT waypoints between if you like.
7. **Fly.** **UPLOAD** sends the route and the obstacles (the card's PLANNER switch **OFF** sends
   none: the route is flown as drawn), then **ENGAGE**. The card shows the planner's state, why a
   plan failed, the closest obstacle and the scenario checks.
8. **Save the set.** Type a name under SETS and **SAVE**; choose a set and **LOAD** to bring it
   back, **CLEAR** to remove every obstacle. Sets are files `obstacles/<name>.obs`, kept by
   latitude and longitude, so they come back in place wherever the origin is.
   `obstacles/demo_course.obs` is the course below, at KPDX.

![MISSION tab: a tower, a block, a wall and a channel on the map with their heights, a departure and a destination point; the route (magenta) and the flight computers' path round the tower and the wall's end and through the channel (cyan, avoidance points amber); the channel selected, its gap wide enough to fly through](docs/images/obstacle-editor.png)

The route (magenta) runs straight through the tower and the wall; the path the flight computers
plan (cyan, avoidance points as amber diamonds, climbs labelled with their altitude) goes round
the tower and the wall's end and through the channel.

**Collision.** Each part of the helicopter (fuselage, boom, fin, skids, both rotors) is checked
against every obstacle 200 times a second when one is near. A contact raises the alert
`COLLISION: main rotor hit obstacle 1 (cyl)` in EVENTS, freezes the aircraft as a crash does and
shows a red banner titled COLLISION; RESET GROUND, HOVER or CRUISE starts again. To see one, turn
the PLANNER switch off and fly a route through an obstacle.

![3D view: the main rotor has hit a tower on the route, with the planner switch off; the COLLISION banner](docs/images/obstacle-collision.png)

**Scenarios.** The SCENARIOS tab's **Obstacles** category has five flights from KPDX to a
landing point 2 km east: a wall across the route, a tall block (go round), a long low block
(climb over), a channel wide enough to fly through, and a narrow one (go round). Each checks that
the aircraft lands within 30 m of the destination without a collision (`check no_collision` and
`check landed 30` in the file). With the planner all five pass: the scenario tests fly them
to the end and require both checks. Scenario files set up their own obstacles with
`obs add ...` lines ([obstacles.md](docs/design/obstacles.md)).

Nothing new is needed to run it. The saved sets are in the repository's `obstacles/` folder
(`run.bat` and `run.sh` start the simulator there); `azos_sitl --obstacles <dir>` uses another.
The Unreal IG draws them too, in concrete on its own terrain, red while the proximity alert
names one, with the mission destination as a small yellow marker ([cigi-ig.md](docs/icd/cigi-ig.md#obstacles)).

![demo_course.obs in the IG, chase view: the tower and the block of the course among the white OSM buildings of KPDX, the helicopter hovering west of them](docs/images/ig-obstacles-chase.png)

![The same from the cockpit](docs/images/ig-obstacles-cockpit.png)

![The channel of demo_course.obs: two walls 150 m high and 90 m apart, the helicopter at its entrance](docs/images/ig-obstacles-channel.png)

![Hovering 7 m from the tower: the proximity alert turns it red, and the overlay gives the OBSTACLE caution's advice](docs/images/ig-obstacles-proximity.png)

![The mission destination, the route's landing point: a yellow disc on the ground with a pole](docs/images/ig-obstacles-destination.png)

The pictures: `geo origin 45.588699 -122.598000 9.4 KPDX`, `obs load demo_course`, `route load
0,400,60,25,flyby 0,3200,gnd,25,land` (the landing point is the yellow marker), then
`start air n=0 e=150 height=60 hdg=90` (the course), `n=0 e=1700` (the channel), `n=-30 e=598`
(beside the tower), `n=-25 e=3200 height=20 hdg=0` (the destination), each with `btn hover`.

#### How the helicopter avoids obstacles

The obstacles placed on the MISSION map go up with the route. The flight computers do the rest
on board, the three lanes on their own and in agreement:

- **A safety margin of 25 m** is kept round every obstacle: the rotor radius (5.1 m), the
  satellite position error (5 m), the path-tracking error in wind (10 m) and 5 m spare. Over an
  obstacle the aircraft stays at least 15 m above its top.
- **Round, over or through.** Each leg of the route is checked. When an obstacle is in the way,
  the flight computers plan the shortest way: **round** it, **over** it when climbing is shorter
  (never above 300 m over the route's origin; a taller obstacle is always flown round), or
  **through a channel** between two obstacles when the gap is wider than twice the margin (50 m).
  Near obstacles the speed falls to 20 m/s. The route's waypoints stay in the path; the planner
  only adds points. The MISSION map shows the planned path.
- **Never under.** A bridge, an overhang or a tunnel roof counts as solid down to the ground: the
  aircraft goes round or over it, never under it.
- **The landing point** needs a clear column 25 m round it down to the ground. The final approach
  is flown along the last leg if it is clear, else into the wind, else from another direction.
  When no straight approach is clear (a courtyard), the aircraft hovers above the point, higher
  than the obstacles round it, and descends vertically at 1.5 m/s at most.
- **No path.** If the destination or a waypoint is inside a margin, or there is no way round or
  over, the FMS cannot be engaged and the caution **FMS NO PATH** says why (in the fault log). In
  flight, a new route or a new plan without a path makes the FMS stop and hover where it is; the
  pilot takes over. A go-around flies a racetrack back to the final, checked whole against the
  obstacles and the terrain minimum the route carries, to the right or the left; when neither is
  clear it climbs straight ahead to a safe altitude and hovers (**FMS GA STRAIGHT**), and when
  its climb-out is blocked it hovers where it is.
- **OBSTACLE.** If the aircraft comes closer than 15 m to an obstacle (beside it, below its top
  plus 10 m), whoever is flying, the caution **OBSTACLE** comes on and the stick shaker runs,
  stronger as the aircraft gets closer. With the FMS flying, it stops and hovers.
- **Limits.** The obstacles known are the uploaded ones and, with the
  [vision computer](#vision-computer), those the forward cameras and the obstacle lidar find ahead. At most 32
  obstacles and 48 path points. On each leg the planner uses two altitudes: the leg's own and one
  climb over the obstacles; a path needing more is flown round or refused. Planning takes a
  fraction of a second; until it is done the FMS cannot be engaged, or keeps flying its last
  path. When the FMS stops in a hover it decelerates like the hover mode: about 300 m from
  30 m/s.

Both pictures come from one flight over the course above (`obstacles/demo_course.obs`). The
flight started on the ground at the DEP point: START AT DEP POINT, then UPLOAD, then ENGAGE.

![MISSION tab in flight: the route (white and magenta) runs straight through the tower and the wall; the flight computers' path (cyan, avoidance points amber) goes round the tower, round the wall's north end and through the channel; the aircraft is in the channel, 0.6 km from the destination, with the FMS flying](docs/images/obstacle-path-mission.png)

![3D view: the helicopter flying through the channel, 60 m up between walls 150 m high and 90 m apart, its track (cyan) behind it on the channel's centre line](docs/images/obstacle-channel-3d.png)

The design, the numbers and their reasons are in
[docs/design/obstacle-avoidance.md](docs/design/obstacle-avoidance.md); the requirements are
HLR-FCS-140 to HLR-FCS-149.

### Forward cameras

The aircraft has two cameras under its nose that look ahead, so that it can come to see
obstacles nobody told it about. The simulator draws their pictures itself, from what it already
knows (the terrain grid, the obstacles, the weather, the time of day): no map or satellite
imagery is used, no graphics card and no Unreal, and the same run gives the same pictures bit for
bit, so the tests draw them too.

- **The pair.** 2.0 m apart, 480 × 270 pixels each, 51° wide, 10 frames a second, delivered
  60 ms after the exposure. A surface 570 m ahead, where a stop from 40 m/s must begin, stands
  1.75 pixels apart in the two pictures.
- **What the picture has.** Ground and terrain, the obstacles as textured concrete, sky and
  cloud; fog (contrast falls as exp(−3.9 × distance / visibility)), rain, overcast, sunset, dusk
  and night; sun glare; a lens with distortion and a sensor with automatic exposure and noise.
  Obstacle edges are placed to a tenth of a pixel, the same in both pictures.
- **See it.** **CAMERA** on the ground station's top bar opens a window with the left picture,
  live, its frame counter, pictures per second, exposure and the time the simulator took to draw
  the frame (9 to 12 ms of one processor per stereo frame over open ground). ↗ puts it in a
  window of its own (`camera.html`).
- **Hidden obstacles.** On the MISSION tab tick **HIDDEN** in the Obstacles card, then draw a
  block, a tower, a wall or a channel. It is drawn with a dashed magenta edge. It stands in the
  world, can be hit, and is in the cameras' picture, but UPLOAD does not send it to the flight
  computers. (`obs add ... hidden=1` from a terminal.)
- **Break it.** FAIL LEFT / RIGHT in the camera window: `fail` (no picture), `freeze` (the same
  picture again and again), `blind` (flooded with light), `shift` (knocked 0.5° out of alignment).

The vision computer (below) turns the two pictures into obstacle reports, and the three flight
computers use them: they fly round an obstacle nobody told them about.

![The camera window: the left camera's live picture. The tower and the block in front were hidden from the flight computers; the wall behind was uploaded](docs/images/camera-window.png)

![The left camera 400 m from a block: clear noon, fog with 600 m visibility, overcast, the heaviest rain, sunset, and dusk half an hour later](docs/images/camera-weather.png)

![MISSION tab with the camera window open: two hidden obstacles (magenta, dashed) on the route; the flight computers' path (cyan) goes round the wall they were told of, and straight through the hidden ones](docs/images/obstacle-hidden.png)

### Vision computer

A unit of its own, outside the three lanes (`apps/vision`, on AZOS with its own schedule; the
simulator runs it as a fourth AZOS instance). It finds obstacles in the two pictures and tells
the lanes, 40 times a second, over a link to each lane. Classic, explainable steps with bounded
work, no learned model: rectify, stereo matching to a sixteenth of a pixel, take the ground away
with the attitude and height, gather what stands up into a 2 km map of 4 m cells over many
pictures, and report each obstacle as a box (place, size, top, confidence, identity) once it has
held for 3 pictures and is within 400 m. The report has a counter, the picture's time, a status
that says whether it can be used (cameras, alignment, navigation, pace) and a CRC.

- **See it.** The vision computer, its cameras and the obstacle lidar run from the start of the
  app and whenever you fly freely (a scenario switches them itself; **VISION ON / OFF** in the
  camera window, or `vision on|off`). Each reported obstacle gets a box with its identity and
  range, and a line in the list below the picture. Draw a hidden block or tower ahead (MISSION
  tab, HIDDEN) to give it something to find.
- **Break it.** `cam fault right shift` (out of alignment), `vision nav 2 hdg 10` (the
  navigation sources disagree), `vision link a off`: the report says NOT VALID and why.
- **Numbers** (rendered pictures, measured by `make vision-eval`): see
  [docs/design/vision.md](docs/design/vision.md) section 9.
- **At night: the obstacle lidar.** An eye-safe 1.55 µm scanning lidar under the nose (40° × 24°,
  10 scans a second with the camera frames) gives the vision computer ranges that do not need
  light; its echoes go into the same map, so the report and the lanes' use of it are unchanged.
  The unit fuses both while both are valid, leaves the cameras out once their pictures fail in
  the dark and the lidar out when fog or rain shortens its reach; LIDAR FAIL tells the crew when it is lost. It also finds 25 mm wires, which the cameras
  do not. On with the vision computer; `lidar off`, `lidar fault fail|freeze|bloom|blind|bit` to
  break it. A unit that goes silent, restarts or has every report refused shows VISION FAIL
  alone; after a restart the lanes hear it again within three reports
  ([docs/design/night-sensing.md](docs/design/night-sensing.md)).

**The flight computers use the reports** (since pull request #91, HLR-FCS-300 to 311). Each lane
checks every report (CRC, counter, age, status), the three lanes exchange and vote what they
received, and an obstacle is believed only after it has been seen in several pictures (more when
it is first seen much nearer than expected, as a false one in rain is). A believed obstacle goes
into the same map as the uploaded ones: the flight management plans a new path round it, or holds
short of it in a hover when no path is found. OBSTACLE AHEAD and VISION FAIL are cautions with
their advice. The reports can only add obstacles, never remove an uploaded one, so a vision
computer that fails or lies cannot make the aircraft less safe than one without it. Flown by hand
the aircraft is not steered round a sensed obstacle; the caution is the cue. Design, measured
clearances and limits: [docs/design/sensed-obstacles.md](docs/design/sensed-obstacles.md).

![The MISSION map in cruise at 30 m/s: a hidden block, found by the cameras and kept by the lanes as SENSED 3, and the lanes' new path round it to the north (cyan)](docs/images/sensed-mission-map.png)

![The camera window with the vision computer's report: a hidden tower and block, boxed with identity and range, listed below](docs/images/vision-camera-window.png)

How the picture is drawn, the numbers and their reasons, and the tests:
[docs/design/camera.md](docs/design/camera.md).

### Real world

The simulator can fly from any airport on Earth, over real terrain, with real imagery in the 3D
view.

**Pick an airport.** In the AZOS launcher, **CHANGE LOCATION** (see [Quick start](#quick-start-windows));
or on **WEATHER / SIM**, the **World** card searches 71,000 airports and
heliports (OurAirports) by ICAO or IATA code, name or city. Choose the spot: the airport
reference point, a runway threshold or a helipad. With **ALIGN WITH RUNWAY** ticked the aircraft
faces down the runway. **SET ORIGIN** moves the simulator's flat world there
(`geo origin <lat> <lon> <elev_m> <name>`, see `docs/icd/ground-station-protocol.md`). The
simulator resets on the ground at that spot, and the 3D view loads the place. The simulator keeps
the last origin you set in `geo_origin.cfg`, next to its NVM folder (`build/geo_origin.cfg` by
default), and starts there next time; the first start, or one with no such file, is at
Seattle-Tacoma (KSEA, 47.46380, -122.30800, 132 m). Scenario origins are not kept; delete the
file to go back to KSEA. Until the simulator's first status arrives, the ground station shows the
last origin it saw in this browser, or nothing: no imagery is fetched for a place it does not know.

**Three worlds**, chosen on the same card and remembered by the browser:

- **SATELLITE** (default, no key needed): Esri World Imagery draped over AWS Terrain Tiles
  elevation. Detail streams in around the camera, and the terrain reaches to the horizon.
- **GOOGLE 3D**: Google Photorealistic 3D Tiles (buildings, trees, bridges) with your own Map
  Tiles API key. Satellite terrain shows until the tiles arrive. If the key is missing or
  refused, the card and the 3D view say why, and the satellite world stays.
- **PROCEDURAL**: the generic fields-and-helipad scenery. It needs no network.

**Real terrain under the skids.** The simulator's ground is flat unless it has a terrain grid
for the origin. Make one once per spot (about 40 x 40 km at 30 m, a minute or two the first
time):

```
python tools/build_terrain.py --airport KSEA --spot 16L     # a runway threshold (or a helipad: --spot H1)
python tools/build_terrain.py --airport EGLL                # the airport reference point
python tools/build_terrain.py --lat 46.55 --lon 7.98        # anywhere
python tools/build_terrain.py --route=KLAX/KSFO             # a mission: patches along the route
```

Grids go to `terrain_cache/` (gitignored). `geo origin` (START AT) loads every grid made for the
origin by itself, and the World card shows `sim terrain` or `sim flat`. Skid contact on slopes,
crash detection, the radar altimeter, `sim.agl` and the wind near the ground then follow the
terrain. A mission between airports needs the ground along the whole route: the MISSION tab's
BUILD TERRAIN makes it with one click (the simulator runs the tool itself), or `--route` from a
terminal: 20 km patches at 60 m covering 9 km either side of every leg (airport codes or
`lat,lon` points separated by `/`, the first the origin), some 105 MB with the elevation tiles
for KLAX to KSFO (542 km). Off every grid the
simulator holds the nearest grid's edge height (with the Unreal IG connected, its ground). It
never downloads anything itself: what it flies over is what is in the folder, so runs repeat.
`geo terrain <file>|off` loads a grid or removes it by hand. `azos_sitl --terrain <dir>` sets
another folder; with `--out <dir>` the tool writes there, e.g. both on a big drive
(`D:/AzosIG/terrain_cache`).

**A Google Map Tiles API key** (only for GOOGLE 3D):

1. In the Google Cloud console (https://console.cloud.google.com/), create or pick a project
   and attach a billing account. Google Maps Platform requires one, and has a monthly free
   allowance.
2. Under *APIs & Services > Library*, enable the **Map Tiles API**.
3. Under *APIs & Services > Credentials*, choose *Create credentials > API key*. Restrict it:
   *API restrictions* to the Map Tiles API, and *Website restrictions* to
   `http://localhost:8080/*` and `http://localhost:8090/*` to `http://localhost:8099/*` (the
   AZOS app's ports), and any other port you use.
4. Give the key to the ground station in one of two ways:
   - Paste it into the **KEY** field of the World card. It stays in that browser's local
     storage only.
   - Or create `groundstation/local_config.json`, which is gitignored and must never be
     committed:

   ```json
   {"googleMapTilesKey": "AIza..."}
   ```

   A key typed in the browser wins over the file. A missing file, invalid JSON, an empty string
   or `PASTE_YOUR_KEY_HERE` all mean "no key", and other fields in the file are ignored. The
   ground station reads the file once at start-up. It never logs the key, and shows only its
   last 4 characters.

   Like any browser-side key, it travels in the tile request URLs and can be seen in the
   browser's network tools. The website restriction is what protects it.

**Google 3D budget.** Google bills the 3D Tiles per request (1,000 free a month, then about $6
per 1,000). The ground station and the Unreal IG count every request to `tile.googleapis.com` in
one file, so together they stay under the caps: `%LOCALAPPDATA%\AzosIG\google_tiles_usage.json`
on Windows, `$XDG_STATE_HOME/azos/` or `~/.local/state/azos/` on Linux. The simulator keeps it
for the ground station (`/api/google-tiles`). Set the caps in `local_config.json`:

```json
{"googleMapTilesKey": "AIza...", "googleTilesMonthlyCap": 900, "googleTilesDailyCap": 100}
```

- `googleTilesMonthlyCap`: requests per UTC month, 900 when absent; 0 turns GOOGLE 3D off.
- `googleTilesDailyCap`: requests per UTC day, no daily limit when absent; 0 turns GOOGLE 3D off.

The World card's TILES row shows the month and today against the caps, and the 3D view shows
the same next to Google's attribution. At a cap the ground station stops asking for tiles,
switches to SATELLITE and says which limit was reached; GOOGLE 3D works again in the next UTC day
or month. If the simulator's counter does not answer (an older simulator, or the file cannot be
written), the browser counts in its own storage and the World card says so: that count is not
shared with the IG. Every request is counted, so the figure is an upper bound on what Google
bills. Design: [docs/design/google-tiles-budget.md](docs/design/google-tiles-budget.md).

![World card: the TILES row with the month and today against the caps, one counter with the IG](docs/images/google-3d-budget.png)

![The daily cap reached: back to SATELLITE, and the card says which limit stopped the tiles](docs/images/google-3d-cap-reached.png)

**Attribution.** The 3D view shows the credits each provider requires while its data is on
screen:

- Esri, Maxar, Earthstar Geographics, and the GIS User Community for the imagery.
- Terrain Tiles (Mapzen, AWS Open Data) and their sources for the elevation.
- Google and the data providers it lists for the 3D tiles.

`THIRD_PARTY.md` lists every external library, data set and service.

![Seattle-Tacoma, 30 m above the runway 16L threshold in the SATELLITE world](docs/images/real-world-ksea-30m.png)

![Seattle-Tacoma from 500 m: terminal, runways and Mount Rainier on the horizon](docs/images/real-world-ksea-500m.png)

### The ground station

**Telemetry.** The SIGNALS tab charts any of the simulator's signals (aircraft truth, every
lane's flight software, engines, actuators, voting) in up to four strip charts, with freeze,
cursor read-out and CSV export. Here engine 1 has blown out in a hover at 30 m: its torque
drops to zero, engine 2 takes the load and the rotor speed holds at 100 %, and the automatic
relight brings engine 1 back within about 5 s; the attitude barely moves.

![SIGNALS tab: engine 1 blow-out and automatic relight in a hover](docs/images/telemetry.png)

**Engines.** Each engine's state machine as the FADEC runs it, with the active state lit: both
engines in ACCEL, 9 s after their switches went to IDLE.

![ENGINES tab: engine state machines during a start](docs/images/engines.png)

**Drive train and fuel.** The same tab shows what the flight computer reads from its monitoring
sensors: the main and supply tanks with their transfer and boost pumps, filter and low-level
lights, fuel flow, pressure, burn and endurance, N2 against NR (the needles split when a
freewheel overruns or slips), engine and gearbox oil pressures and temperatures, gearbox torque,
chip lights and rotor and tail shaft vibration, each against the flight software's limits. Here
engine 2's freewheel slipped: its N2 ran to the 118 % trip, the FADEC cut its fuel and N2 runs
down below NR, while a tail gearbox chip and a failed transfer pump are lit. The NR dial carries
the two N2 needles, and FUEL LOW on the CAS shows the endurance in minutes. A stopped engine
has no oil pressure, so its OIL P bar is grey rather than red.

![ENGINES tab: drive train, oil and fuel synoptic](docs/images/drivetrain.png)

**Crew alerting.** A hydraulic failure and an engine flame-out in cruise: the flight software
lights MASTER WARNING and MASTER CAUTION, the engine tries to relight, and engine 2 goes to its
one-engine-inoperative rating. A warning is spoken until it is acknowledged, a caution once.
Click an alert for why it is on and what to do
([Help, state notes and alert advice](#help-state-notes-and-alert-advice)).

![CAS: engine 1 failed and hydraulic system 1 lost in a hover: MASTER WARNING and MASTER CAUTION lit, and the advice card of the newest alert](docs/images/cas.png)

**Redundancy.** Lane B's processor has halted in a hover: the other two lanes find it silent,
vote it out and open its engage relay; lanes A and C keep flying, their health DEGRADED. The same
tab shows the backup control unit (armed, hearing all twelve actuator channels, with its guarded
BACKUP FCS switch, SWITCH OFF and BACKUP RESET) and the three lane monitors with the share of
their band in use; lane B's has no lane to check (MON FAIL).

![FCS tab: lane B halted, failed and disengaged; lanes A and C fly on, the backup control unit armed, lane B's monitor without a check](docs/images/lanes.png)

**Actuators.** Each servo actuator has three Motor Control Electronics (MCE) channels, one per
lane. Each channel closes its own position and current loops and monitors itself. Here four
failures are in at once: an open coil on FWD channel A, a stuck-open bypass valve on LEFT, a
current-sensor bias on RIGHT channel C and a halted MCE on TAIL channel B. Each one is found and
alerted (ACT ... DEGRADED). The failed channels are isolated, and the remaining channels hold the
hover with under 0.5 % force fight. Design and measured detection times:
[docs/design/actuators-mce.md](docs/design/actuators-mce.md).

![ACTUATORS tab: four actuator failures, each isolated](docs/images/actuators.png)

**Electrical power.** Two engine-driven generators, a battery, DC BUS 1 and DC BUS 2 tied through
the battery bus, an essential bus behind diodes and two shed buses, as on the H135. Lane A, its
sensors and its actuator channels are fed from DC BUS 1, lane B from DC BUS 2 and lane C from the
essential bus, so no single electrical failure removes more than one lane. Here DC BUS 1 has
shorted to ground: its bus tie opened in 30 ms and its generator tripped, lanes B and C rode
through the dip on the 200 ms of hold-up of their power supplies, and lane A, the engine display
and generator 1 are lost. A lane that loses its bus shuts down in order and, when the bus comes
back, restarts and re-engages by itself (2 s after a 1 s interrupt, with no step in the servo
commands). On the battery alone the flight computers show the endurance (about 30 min) with
the warning BATT ONLY. Design, feed table and measured numbers:
[docs/design/electrical-power.md](docs/design/electrical-power.md).

![ELEC tab: DC BUS 1 shorted to ground; lane A and the engine display are off, the others rode through](docs/images/elec.png)

**Backup flight control.** The three lanes run the same software except for their control laws,
so one error can be in all three. A small backup control unit stands against that: its own
computer and software (<!--n:loc_backup sp-->1 256<!--/n--> lines in four files of `apps/backup`, integers only, no operating system, nothing
shared with the lanes), its own rate gyros and inceptor sensors, its own link to the actuators'
electronics, which decide whether to follow it. It has one law: stick to servo with rate
damping. It engages by itself 70 ms after no lane drives the actuators any more, or when the
pilot lifts the guard and presses **BACKUP FCS** (the only answer to three lanes that agree on a
wrong command). Here all three lanes have halted in the hover: the backup has the twelve
actuator channels, the attitude moved by 0.3 deg, the displays fed by the lanes are blank. A
scripted pilot lands it from the hover, the cruise and an approach; it is a rate-damped
helicopter with no holds, and how hard that is to fly is in
[docs/design/backup-fcs.md](docs/design/backup-fcs.md).

![FCS tab: the three lanes halted, the backup control unit engaged with all twelve actuator channels, BACKUP FCS warning](docs/images/backup-fcs.png)

**Lane monitors.** Beside each lane runs a monitor of its own (`apps/monitor`: <!--n:loc_monitor_code-->754<!--/n--> lines without
comments, integers only, no operating system, nothing shared with the lanes or the backup unit),
making each lane a command/monitor pair. The monitor reads the lane's gyros and inceptors through
its own receivers, works out the direct law, and reads back from the actuators' electronics the
commands the servos actually took. When a command stays outside the band a correct lane can
command for 125 ms, it opens a relay in series with the lane's engage relay. The lanes' normal law
keeps to an envelope the monitor can compute (the direct law, a trim limited in rate, an
augmentation limited in size, attitude references limited in rate, and the monitor's own band
kept to), so the band is narrow. If the three lanes send the same wrong command, all three are
cut off and the backup control unit takes over by itself: a forward servo runaway of 0.5 half
strokes per second is in the backup's hands 0.34 s after it starts, with 1.1 deg of upset (126
deg when a pilot closes BACKUP FCS after 1.5 s), and the slow one of 0.05 per second after 1.48 s
with 7.6 deg. A drift slower than the trim or a frozen command still needs the pilot. A trip is
latched until MON RESET on the ground; a monitor that fails says so (MON FAIL) and never cuts its
lane off. No monitor trips a correct lane in any of the <!--n:cases-->683<!--/n--> test cases. The FCS tab shows the three monitors;
try the scenario "Fast runaway in the cruise, lane monitors" or FAULTS, 3 LANES RUNAWAY. Design,
margins and what the band cannot catch:
[docs/design/lane-monitor.md](docs/design/lane-monitor.md).

![ELEC tab on the battery alone with 17 % of charge: BATT ONLY and BATT LOW, 2 min of endurance, shed buses dropped](docs/images/elec-battery-only.png)

**Operating system.** The OS tab of lane B after an injected trap: CBIT found it and reset the
lane, and the record is still in the lane's non-volatile fault log after the reboot. The table
and timeline show every process of the FLIGHT schedule at its tick, with budgets and measured
times. Execution times are the processor time of the simulator's thread, so other programs on
the desktop do not cause budget overruns; a lane that ends a tick more than 50 ms late in real
time logs a missed deadline ([docs/design/os-timing.md](docs/design/os-timing.md)).

![OS tab: schedule, major-frame timeline, CBIT results and fault log of lane B](docs/images/os.png)

**Built-in tests.** The BIT tab puts every test of a lane in one place: the flight software's
power-up, initiated and continuous BIT (its monitors grouped by system), the AZOS kernel CBIT
(RAM, CODE, CONFIG, CPU, TIMER, WDG, STACK, TRAP), each actuator's MCE channel BIT, the sensor
monitors and the bus driver CBIT. Each test shows its status, its last run, how many times it
failed and the fault-log entries it raised. Here an open coil on FWD channel B, an invalid IMU
on lane C and a CAN bus-off on lane A are in, and lane A has been reset by a trap: its PBIT
failed on the sensor step after the reboot.

![BIT tab: flight software, kernel, MCE, sensor and bus tests of lane A](docs/images/bit.png)

**Avionics buses.** The BUS tab shows the frames on one lane's buses with their decoded values,
the load and error count of each bus, the state and design load of both CAN controllers, the
status of every label and CAN message as the lane's HAL sees it (MESSAGES view: fresh, stale,
SSM, invalid, rejected), the continuous built-in test results of all three lanes and the HAL
fault records. It can also inject bus faults. Here lane
B's CAN bus has a bit error rate of 2e-3 and its AHRS line 1e-2. Error frames are shown in red,
the controller is error passive, and the A429 parity CBIT test has failed on lane B only.

![BUS tab: bus faults injected on lane B](docs/images/buses.png)

**Flying in wind.** The flight computers have no sideslip sensor: they estimate the sideslip
from the lateral acceleration, with the tail rotor's side force taken out, and from the wind they
estimate. In forward flight the nose stays in the relative wind and a track is held with a crab
angle. Here the autopilot cruises east at 50 m/s with 10 m/s from the north: the heading is 090,
the green track diamond is 11 deg down wind of it, and the sideslip is half a degree (it was
11 deg while the nose followed the ground track). Under the aircraft symbol the slip ball shows
the lateral acceleration and, beside it, the estimated sideslip; the ball sits slightly left
because the aircraft flies with 2 deg of left bank against the tail rotor.

![Primary flight display in a 10 m/s cross wind: heading 090, track diamond 11 deg right, slip ball and estimated sideslip above the heading readout, wind 359/10](docs/images/pfd-slip.png)

**Tail rotor drive failure.** When the tail rotor drive fails, the three lanes detect it within
0.4 s from two independent kinds of evidence (the tail gearbox speed against the rotor speed,
and the yaw not answering the tail rotor command), vote it, and raise TAIL ROTOR with its voice
alert. The response follows the published procedure (FAA Helicopter Flying Handbook, chapter
11). Above 36 m/s of airspeed the aircraft flies on under power on the fin: between 52 and
65 m/s with about 12 deg of sideslip, the track and the height held, and a mission continues to
its landing point. In the hover, or below that speed, the engines go to idle at once. The
landing is always an automatic autorotative landing: a glide at 30 m/s, a flare, and a run-on at
about 1.8 m/s of descent and 10 m/s over the ground. A 3 m hover ends at 1.6 m/s and a 12 m
hover at 3.2 m/s. A hover between 13 and about 280 m is inside the avoid area of the
height-velocity diagram of this model and ends in a hard landing or worse (8 m/s from 30 m).
Detection, procedure, numbers and limits are in
[docs/design/tail-rotor-failure.md](docs/design/tail-rotor-failure.md).

![Primary flight display 35 s after a tail rotor drive failure in cruise: heading 101, track diamond on 090, sideslip 12 deg with the slip ball at its stop, altitude held](docs/images/pfd-tail-rotor.png)

**3D view and sound.** The aircraft is a light twin of the H135 class, and every moving part
follows the simulator's truth signals: the servo rods tilt and raise the swashplate, the pitch
links twist each blade (collective and cyclic), the blades flap and cone, the fenestron blades
change pitch with the pedals, the skids flex on landing, and in the cockpit the cyclic,
collective and pedals move with the pilot's inputs. Four cameras (**V**): chase, cockpit (drag
to look around, double-click to look ahead), orbit, and a tower observer on the ground. The
toolbar at the top right of the view sets the graphics quality (LOW, MEDIUM, HIGH; MEDIUM is
the default and is meant for a laptop's integrated GPU) and the sound. The sound is synthesized
in the browser from the same signals: rotor and blade slap, both turbines (starter, light-off,
spool), fenestron, gearbox, wind and rain, muffled in the cockpit and Doppler-shifted outside,
with the aural alerts of the CAS. It starts at the first click on the page, because browsers
allow sound only after one.

`python tools/export_heli_glb.py` writes the same model as binary glTF
(`assets/models/azos_heli.glb`) for other image generators; `docs/design/heli-model.md` lists
its articulated nodes, pivots, cockpit and display surfaces and the signals that drive them.
`display.html?d=pfd` (or `nd`, `eng`, `cas`) on the simulator's port shows one live display full
window, for a renderer that puts web pages on those surfaces
(`docs/icd/ground-station-protocol.md`).

![Orbit camera, hovering at 28 m over Seattle-Tacoma, HIGH quality](docs/images/view-hover.png)

![Cockpit camera at 300 m over Seattle, 77 kt: pilot's eye in the right seat, live displays](docs/images/view-cockpit.png)

![Close-up on the ground: rotor head, cabin and skids](docs/images/view-rotor-head.png)

## High-fidelity graphics (Unreal Engine)

An optional image generator (IG) in Unreal Engine 5.8 draws the helicopter over the real world:
Cesium World Terrain with aerial imagery and OpenStreetMap buildings (free), or Google
Photorealistic 3D Tiles (billed per tile). The simulator drives it over CIGI 3.3 on UDP
(`docs/icd/cigi-ig.md`): position and attitude at 60 Hz with rates for extrapolation, the
articulated rotor (hub, blade flap, lead-lag and feathering, swashplate, servos), cockpit
controls, lights, engines, sun, visibility, wind, cloud and rain. The IG answers each frame and
reports the terrain height under the aircraft, which is the simulator's ground: what is seen is
what is hit, and nothing that is drawn can be flown through (below). The IG has a cockpit view with mouse head look, chase, orbit, tower and free
views, sky atmosphere, volumetric clouds and fog, rain with wet surfaces, downwash dust, heat
haze, landing light and searchlight, a rotor disc instead of strobing blades and a procedural
rotor sound. Without a Cesium ion token or a Google key it shows a flat ground.

**What you need** (about 100 GB of disk): Unreal Engine 5.8 from the Epic Games Launcher;
Visual Studio 2022 or its Build Tools with "Desktop development with C++", MSVC v143, a
Windows 10/11 SDK and the ".NET Framework 4.8 SDK" component (the editor build needs it); a GPU
with DirectX 12. `setup.ps1` keeps the project's large folders (Cesium plugin, build output,
caches, about 12 GB) in `D:\AzosIG\project` and links them into the project, and points the
engine's shader and derived-data caches (Zen) at `D:\AzosIG\Zen` and `D:\AzosIG\DDC` instead of
`%LOCALAPPDATA%` (for its own runs and `run_ig.bat`/`build.ps1`). `run_ig.bat` also starts the IG
with `-userdir=D:\AzosIG\project`, so Cesium's request cache (`cesium-request-cache.sqlite`, next
to the project otherwise) and the web browser's cache (`%LOCALAPPDATA%\UnrealEngine\AzosIG`
otherwise) stay on that drive too. `-WorkDir` chooses another place; `-Jobs 2` compiles with two
processes at a time on a computer short of memory.

**The world** is chosen by `"igWorld"` in `groundstation/local_config.json` (ignored by git), or
`-AzosWorld=` on the IG's command line:

| `igWorld` | World | Needs |
|---|---|---|
| `"cesium"` (default with a token) | Cesium World Terrain, Bing Maps Aerial imagery (Sentinel-2 if Bing is refused), Cesium OSM Buildings | a free [Cesium ion](https://ion.cesium.com) account (Community plan) and its access token in `"cesiumIonToken"` |
| `"google"` | Google Photorealistic 3D Tiles | a Google Cloud API key with the Map Tiles API in `"googleMapTilesKey"`; billed per tile (below) |
| `"flat"` (default without a token) | flat ground at the origin's elevation | nothing |

```json
{"igWorld": "cesium", "cesiumIonToken": "YOUR-ION-TOKEN", "googleMapTilesKey": "YOUR-KEY"}
```

The environment variables `AZOS_CESIUM_ION_TOKEN` and `AZOS_GOOGLE_MAP_TILES_KEY` take
precedence over the file. The token and the key are read when the IG starts and given only to the
actors it spawns: they are never written into the Unreal project (do not use the editor's
"Connect to Cesium ion"), never logged and never shown. Cesium and Unreal's HTTP module do write
request URLs into the log, so a filter in front of the IG's log file (`D:\AzosIG\project\Saved\Logs`)
and console window replaces the token, the key and any `access_token=` or `key=` URL value with
`<redacted>` in every line; the log says "Log redaction: on" with a self-test at start
(`ig/unreal/AzosIG/Source/AzosIG/Private/AzosLogRedaction.h`). Each provider's attribution
(Cesium ion, Microsoft Bing, OpenStreetMap contributors, Google) is shown at the bottom of the
picture.

**Google bills the 3D Tiles per request** (1,000 free a month, then about $6 per 1,000). The IG
counts every request it makes to `tile.googleapis.com` in the same file as the ground station
(`%LOCALAPPDATA%\AzosIG\google_tiles_usage.json`), under the same caps in `local_config.json`,
and shows the count at the bottom of the picture, above Google's attribution; at a cap it stops
the tiles and shows the flat ground with a message. See [Google 3D budget](#real-world) and
[docs/design/google-tiles-budget.md](docs/design/google-tiles-budget.md). One view along the
ground with Cesium's default settings takes over 1,000 requests, so the IG loads Google's tiles
with a low-tile profile (coarser detail, no preloading, nothing beyond 4 km; `Google*` keys in
`ig/unreal/AzosIG/Config/DefaultGame.ini`), and `-AzosFrozenView` loads tiles only for requested
pictures. For a test, `-GoogleTilesMonthlyCap=<n>` / `-GoogleTilesDailyCap=<n>` on the IG's
command line override the caps.

**The helicopter** is the ground station's model, read when the IG starts from
`assets/models/azos_heli.glb` (`python tools/export_heli_glb.py` writes it; a packaged IG reads
`AzosIG/Models/azos_heli.glb` next to its executable, `-AzosModel=<file>` another file). A small
reader in the IG keeps the file's node tree and pivots, so the rotor head, swashplate, pitch links,
blades, servos, fenestron, skids, cockpit controls and lamps move as `docs/design/heli-model.md`
describes. Without the file the IG draws a simple placeholder (also `-AzosModel=none`).

**The cockpit displays** are the simulator's own display pages (`display.html?d=pfd|nd|eng|cas`,
`docs/icd/ground-station-protocol.md`) on the model's `SCREEN_*` surfaces: one off-screen browser
per page (Unreal's Web Browser plugin, Chromium Embedded), drawn into a texture 30 times a second
at the page's own size (PFD 640 x 480, the others 512 x 384) and shown as a lit screen under a
slightly reflective glass; the standby shows the PFD's picture. The pages come from the
simulator's web server at the CIGI host's address, on the port the simulator gives over CIGI
(whatever `--port` it was started with; `-AzosDisplayPort=<n>` or `DisplayPort` in
`DefaultGame.ini` sets one instead). The IG asks for a page over HTTP first and shows it only when
it is the AZOS display page (title `AZOS display`), so another web server on that port (a WSL
port forward, say) leaves the screens dark. Without the simulator the screens stay dark and the IG
asks again every 5 s; they are redrawn only while
the camera is near the cockpit, and `-AzosDisplays=0` turns them off. The IG's cockpit view is
the ground station's: it rests straight ahead and 12 deg down with a 64 deg vertical field of view
(96 deg horizontal at 16:9), and P, the controller's D-pad left or `ig glance` glance at the panel,
15 deg left and 24 deg down, with all five displays in view, and back. The simulator sends the
look over CIGI, and `tools/check_rules.py --check` keeps it equal to the ground station's.

```
powershell -ExecutionPolicy Bypass -File ig\unreal\setup.ps1   # Cesium for Unreal, compile, materials
ig\unreal\run_ig.bat                                           # the IG (editor game mode or packaged)
azos_sitl --ig 127.0.0.1:47100                                 # or "ig connect 127.0.0.1:47100"
powershell -ExecutionPolicy Bypass -File ig\unreal\build.ps1   # optional: standalone build in D:\AzosIG\package
```

In the IG: Esc (or the controller's OPTIONS) opens the menu and pauses the simulation: Resume,
View, Engines, Autopilot, Controls and help, Advice of the alerts, Open telemetry window, Open
ground station, Sound and volume, Show status text, Show route, Vision camera, Quit
(mouse, arrows and Enter, or the controller's D-pad, cross and circle). Keys: 1 cockpit, 2 chase,
3 orbit, 4 tower, 5 free, 0 back to the simulator's view, mouse to look, wheel to zoom, P glance
at the panel (cockpit), C back to the resting look, WASD/QE to fly the free camera, M acknowledge
the warning or caution, I the vision camera's picture (also the controller's R3), H status text
(hidden by default). The controller's R1 steps through cockpit, chase, orbit and tower; R1 held
with the right stick looks round ([docs/controller.md](docs/controller.md)). The IG draws the
FMS's route in the scene (white legs, the active leg magenta, a way round an obstacle amber; Show
route in the menu, on by default), and I or R3 shows what the aircraft's vision camera sees, with
the boxes of the obstacles the vision computer reports, in a picture at the bottom right
(`docs/icd/cigi-ig.md`, "Route" and "Vision camera";
pictures [before](docs/images/ig-route-camera-before.jpg) and
[after](docs/images/ig-route-camera-after.jpg)). Warnings and cautions are spoken in the IG while
it is connected with its sound on, else in the ground station. The simulator's ground contact follows
the terrain the IG draws (`docs/icd/cigi-ig.md`, "Ground contact"). `-AzosMonitor=<n>` (or
`Monitor` in `DefaultGame.ini`) puts the IG borderless full screen on monitor n (numbered as the
AZOS app numbers them, by their Windows device names; the IG log lists them); without `-log` the
IG has no console window and logs to `Saved\Logs\AzosIG.log`. The ground station shows the link on its
top bar and an IG card with view buttons on the WEATHER / SIM
tab; `ig view`, `ig light`, `ig search`, `ig origin`, `ig date` and `hot` control it from the
simulator's command line. The IG's origin follows `geo origin`; `ig origin` overrides it until
the geo origin changes again. `python tools/mock_cigi_ig.py --check` tests the simulator's side of
the link without the engine.

**Nothing you can see can be flown through** (`docs/icd/cigi-ig.md`, "Solid scenery"). The
buildings of the Cesium world are solid: when any part of the helicopter (fuselage, tail boom,
fin, skids, main or tail rotor) touches one, the flight ends as a collision, with the same
COLLISION banner and resets as an obstacle hit (`Collision: main rotor with a building`). A roof
is no landing place. The main rotor against a slope the IG draws is a collision too, and an
aircraft that gets under the drawn terrain in the air ends as `Ground impact`; the IG never draws
the helicopter under its terrain, not even for the frames this takes against a cliff. Where the
scenery has not loaded (a network fault leaves a hole), the IG draws a flat ground at the
simulator's height and says so for as long as it lasts. The simulator decides; the IG only reports
(`ig collide off` turns it off). `ig/unreal/tests/solid_trials.py` tries to break all of this with
the real IG and prints what happened.

**The start is always in the clear.** Starting at an airport never puts the aircraft on the
airport's reference point (at KLAX that is among the terminals): it stands on a helipad, or on the
low end of the longest runway, facing along it. After every start, reset or change of location the
IG shows "Loading scenery" until the terrain and the buildings there are loaded and it has checked
the spot (no roof overhead, nothing within the rotor disc and 3 m, even ground); a start in or
against a building is moved to the nearest clear spot, with a note that says how far. The
simulation waits meanwhile: a second or two at a place seen before, up to 25 s at a new one
(`ig spot off` turns the check off).

**A crash is unmistakable.** An impact sound, a jolt and a flash, then the crash screen over the
frozen view: CRASHED or COLLISION, the simulator's reason in words, and four choices for the
controller, the keyboard or the mouse: Fly again from here, Fly again from the start location,
Change location, Menu. A reset from the ground station closes it as well.

![The IG's crash screen after a collision with a building](docs/images/ig-crash-screen.png)

**The menu flies the aircraft too** (`docs/icd/cigi-ig.md`, "Pilot aids"). At the first picture
a note says where to look: "OPTIONS / Esc: menu and help" (8 s). The menu has, besides the view,
sound and windows: **Engines** (right or Enter: both engine control switches a step up, OFF, IDLE,
FLY; left: a step down, on the ground only; the row shows the engines' state in the same words as
the notes, OFF, STARTING, IDLE, FLY), **Autopilot** (a page with HOVER, ALT, HDG, SPD, AUTO T/O,
AUTO LAND, the loaded mission and All off: each turns on or off as its panel button does, the
engaged ones say ON, and the flight resumes), **Controls and help** (the help card over the
picture, as F1 in a window) and **Advice of the alerts** on or off. The cockpit's engine control
switches turn to where they are (OFF, IDLE, FLY), whoever moved them, and the MASTER WARNING
(flashing) and MASTER CAUTION lamps above the PFD light as the annunciators do. The simulator's overlay
page (`overlay.html?ig=1`: the advice of the newest alert, the state notes, the help card) is
drawn over the picture in every view; `-AzosOverlay=0` turns it off.

![The IG's menu with the pilot aids rows](docs/images/ig-menu-aids.png)

![The autopilot page of the IG's menu](docs/images/ig-menu-autopilot.png)

![Cockpit view after a flight computer lane stopped: the MASTER CAUTION lamp lit above the PFD and the overlay's advice card (why, what to do) over the picture](docs/images/ig-cockpit-caution-advice.png)

![Scenery that failed to load: flat ground at the simulator's height, and a note while it lasts](docs/images/ig-scenery-not-loaded.png)

![The IG's menu over the chase view, in a hover at Seattle-Tacoma: the simulation paused](docs/images/ig-menu.png)

![The IG's cockpit view glancing at the panel after an engine 1 flame-out in a hover: MASTER WARNING and MASTER CAUTION lit above the PFD, ENG 1 FAIL on the CAS display (spoken until acknowledged) and its advice card over the picture](docs/images/ig-cockpit-cas.png)

## Known limits

AZOS is a demonstration, and these are the things it does not do, or does only in part, today.
Each gap of the safety assessment is listed with what is proposed for it in
[docs/safety/verification-matrix.md](docs/safety/verification-matrix.md) section 2.

**Flying and the flight computers**

- **Night sensing is the lidar alone.** From about 19:36 in the simulator's light the cameras'
  pictures fail their check and the obstacle lidar looks alone: to about 440 m for a 25 mm wire
  at night, less in rain and fog (137 m in fog of 300 m, when the lidar is left out and LIDAR FAIL
  comes). With the lidar off or failed at night, VISION FAIL comes on and only the uploaded
  obstacles are known. A seen wire is flown over 15 m above it, as any obstacle with a known top;
  by day the cameras still take steep ground for obstacles (the lidar does not); a vision
  computer that never sends a frame gives no caution. No radar for heavy weather; the Unreal
  image generator does not draw wires yet
  ([night-sensing.md](docs/design/night-sensing.md) section 12).
- **The cameras look ahead only**, to about 400 m in clear air (330 m in rain). Rain can make
  false obstacles, which cost detours and holds, not safety. Flown by hand, the aircraft is not
  steered round a sensed obstacle; OBSTACLE AHEAD is the cue
  ([sensed-obstacles.md](docs/design/sensed-obstacles.md) section 10).
- **The lane monitors miss slow drifts.** A wrong command that the three lanes agree on is cut off
  when it leaves the monitors' band; a drift slower than the trim (0.005 per second) or a frozen
  command stays inside it and is still the pilot's to find (gap G1, narrowed).
- **Engine control without the lanes** (gap G3, reduced): each engine has its own dual-channel
  engine control unit, which governs alone when the lanes are silent, and a hydromechanical
  reversion in its fuel metering unit, tested at every start. What is left: the reversion and
  the units' hardware are assumed, not a supplier's ([engine-control-units.md](docs/design/engine-control-units.md)
  sections 9 and 11); the lanes still carry their old engine control law as a model of the engine,
  to be replaced by a small observer; and the units share one software (level A), answered only
  by the reversion.
- **Engine limits rest on an assumed torquemeter** (gaps G16, G18). The units hold the torque
  within 1 % of its limit in a fast pull only with the torquemeter assumed for them (20 ms lag,
  0.3 % noise); with a lag of 50 ms a full-lever step passes the limit by 4.8 % for a quarter of
  a second. Their N1, N2, TOT and lever readings are still ideal in the simulator.
- **The collective limit of the lanes** (gap G19) does not catch a pull that runs out of power
  unless the torque overshoots, which the units no longer do: in a pull held through the soft
  stop the rotor falls to 94.8 % before it recovers, and after a short full pull the aircraft
  dips about 1 m. A limit on the rotor speed margin is measured and planned
  ([engine-control-units.md](docs/design/engine-control-units.md) section 11).
- **Radar altimeter without a track.** When no radar altimeter tracks and neither the flight plan
  nor the ground last learned shows the aircraft at least 600 m up (no reference, or ground more
  than 162 m below it), the flight computers do not guess the height: HEIGHT INVALID comes on and
  AUTO LAND is not available until a radar tracks again; the crew lands by hand
  ([control-law-design.md](docs/design/control-law-design.md), radar altimeter).
- **The lanes' obstacle map** holds at most 32 obstacles and a path of 48 points
  ([obstacle-avoidance.md](docs/design/obstacle-avoidance.md) section 7).
- **Tail rotor drive failure** in a hover between about 13 m and 280 m still ends in a hard
  landing or a crash, and there is no response in the DIRECT law or on the backup unit (gap G14).
- **The backup control unit** has no attitude display of its own when the three lanes are lost
  (G2), latent failures that only a pre-flight test would find (G5, not built), and it shares the
  essential bus with lane C (G8). The motor control electronics' firmware is common to every
  channel and to the backup path (G4).
- **Common sensor errors.** A wrong value common to one sensor type passes the vote (G6).
- **The tests' pilot is a script**, not a person (G11); double and triple failures are flown only
  where the hazard assessment names them (G12).

**Software and process**

- It runs on a desktop computer through the host port, not on flight hardware: no memory
  protection unit, no worst-case execution time analysis, the same compiler for the lanes and the
  backup (G9). The tools are not qualified and nothing has had an independent review.
- <!--n:llr_untested-->242<!--/n--> of the <!--n:llr-->1688<!--/n--> low-level requirements are not
  named by a test (every high-level requirement is). Structural coverage was last measured on
  2026-12-01 and never for the backup unit, the lane monitors and the vision computer.
- <!--n:params_assumed-->1262<!--/n--> of the <!--n:params-->4720<!--/n--> parameters and the
  severity of <!--n:faults_assumed-->166<!--/n--> of the <!--n:faults-->456<!--/n--> fault codes are
  assumed: no document gives them ([assumed-data.md](docs/design/assumed-data.md)).
- The AZOS app and the Unreal image generator are Windows only. GOOGLE 3D scenery is billed per
  tile request; AZOS caps it at 900 requests a month, inside Google's free 1,000.

## What is inside

```
             lane A                     lane B                     lane C
   +------------------------+  +------------------------+  +------------------------+
   | P0 FCS     DAL A  0-4  |  |  same partitions,      |  |  same partitions,      |
   | P1 ENGINE  DAL A  5-6  |  |  control law B         |  |  control law C         |
   | P2 HEALTH  DAL B  7-8  |  |  (Q16.16 fixed point)  |  |  (state space,         |
   | P3 IO      DAL D  9    |  |                        |  |   trapezoidal)         |
   | control law A (float)  |  |                        |  |                        |
   +-----------+------------+  +-----------+------------+  +-----------+------------+
               |    AZOS kernel and HAL in every lane                  |
               +---- cross-channel data link (sensors, commands) ------+
                                       |
          engage relays (2-out-of-3 disconnect) -> 4 servo actuators, 2 engines
```

The numbers after the DAL are the 625 µs ticks of each 6.25 ms minor frame that the partition owns.

**AZOS kernel** (`kernel/`). Time-triggered, ARINC 653 style: a 40 Hz major frame (25 ms)
made of four 160 Hz minor frames (6.25 ms), each of ten 625 µs ticks. The time base is set in
`kernel/include/azos/azos_limits.h`. Each partition owns a fixed window of ticks; processes are
released by a static schedule table, in every minor frame, in selected minor frames, or once
per major frame (or every N major frames). Sampling and queuing ports between partitions,
execution budgets, a health monitor with per-partition rules (log, restart the partition, reset
the module), a watchdog, configuration CRC, an event log and slack-time background processes.

Kernel 1.1.0 adds what a certifiable partitioned RTOS (ARINC 653, DO-178C level A) is expected
to have. *Module schedules*: up to four schedule tables (here FLIGHT and MAINT), switched only at
a major-frame boundary by an authorised partition. *Space partitioning*: each partition's data
is a memory region; every port service checks the caller's buffers against the regions, and the
processor port is told to load its MPU on every partition switch (the host port models the MPU
in software). *Monitoring*: stack use and high-water mark of every process, processor time of
every partition, minimum, maximum and average execution times. *Central fault log*: every fault
is one record of time, code, severity, source (lane, partition, process), file, function, line
and detail, written with `AZOS_FAULT(os, code, detail)`, protected by a CRC-16, logged once while
active, kept in a 64-record RAM ring that reports its own overflow and copied to NVM in slack
time so it survives a reset; codes and file IDs come from central catalogues
(`azos_faults.h`, `azos_files.h`). *Continuous BIT* in the time left after the slack processes:
a March test over all kernel and partition RAM, CRC-32 of the code image and configuration,
processor known-answer tests (integer, shifts, multiply and divide, floating point with
denormals, NaN and infinity), a timer cross-check against an independent clock, the watchdog
window, stack guards and the trap counter, each with its own fault code. *Identification* of
the kernel version, configuration part number and CRCs, and project types (`azos_types.h`).
The ground station's **OS** tab shows all of it per lane: the schedule of every process with its
rate, release times, budget and measured times, a timeline of one major frame, partition time,
the CBIT results table and the fault log (`fault os <lane> trap|cpu` injects a fault;
`fault os <lane> overrun|stall <us>` a timing fault).

**Hardware abstraction layer** (`hal/include/hal.h`). The flight software reaches hardware only
through a table of function pointers: sensors, cockpit, servo commands and engage relay, engine
interface, cross-channel data link, watchdog, NVM, maintenance port. `hal/sitl/` implements it
for the simulator; a board would implement the same table. The kernel reaches the processor
through a port (`ports/host/` runs it on a desktop OS). So the application is not tied to a
HAL implementation, and the control law is not tied to the application: each lane plugs one
of three dissimilar control-law implementations in through `fcs_claw_ops_t`.

**Flight software** (`apps/fcs/`), per lane:

- *Rate groups*: 160 Hz every minor frame (input, voting, navigation, modes, guidance, control
  law, output, engine control, BIT), 80 Hz in alternate minor frames (engine monitoring,
  continuous BIT, fault management, telemetry, maintenance I/O) and 40 Hz once per major frame
  (operating-system health). Timers and persistence counts are written as times
  (`FCS_FRAMES(ms)`), so they hold their meaning if the frame rate changes.
- *Sensors and voting*: IMU, AHRS, air data, radar altimeter, GNSS, inceptors, servo positions
  and rotor speed, exchanged over the CCDL and mid-value voted with persistence monitoring.
- *Flight phases*: power-up, PBIT, ground off, maintenance, engine start, ground idle, ground
  run, take-off, hover, forward flight, landing, autorotation, shutdown, PBIT fail.
- *Control laws*: NORMAL (translational-rate command and position hold at low speed, speed and
  heading hold in forward flight, vertical speed and altitude hold), DEGRADED (rate command)
  and DIRECT (stick to servo with rate damping). Autopilot: altitude, heading, speed,
  navigation to a waypoint, hover from any speed (decelerate, then hold position), automatic
  take-off and landing.
- *Protections*: pitch, bank and yaw-rate command limits, torque and rotor-droop collective
  limits.
- *Engines*: a FADEC state machine per engine (OFF, CRANK, LIGHTOFF, ACCEL, IDLE, FLY, OEI,
  RELIGHT, SHUTDOWN, MOTOR, ABORT, FAILED): automatic start, start aborts (hot, hung, no
  light-off, slow starter, timeout) with dry motoring, idle governing, rotor speed governing
  with a run-up ramp and rate damping, topping on N1, TOT and torque, torque sharing,
  one-engine-inoperative limits, and automatic relight after a flame-out in flight.
- *Drive train and fuel*: per-lane monitoring of N2, fuel flow and pressure, engine and gearbox
  oil, chip detectors, freewheels, fuel pumps, filters, supply-tank low level and vibration, each
  with its own persistence, fault code and crew alert (ENG OIL PRESS, MGB OIL PRESS, ENG
  OVERSPEED, FUEL PRESS, XFER PUMP, FUEL LOW, FUEL LEAK, CHIP, VIBRATION and others); fuel
  quantity, burn and endurance for the crew and flight management; an N2 overspeed trip and N2
  topping in the FADEC.
- *Redundancy*: output voting, lane monitoring and 2-out-of-3 disconnect, integrator and
  guidance equalisation, re-engagement after an FCC reset.
- *Electrical power*: each lane measures its own supply, rides through interrupts of up to
  150 ms, shuts down in order when its bus is lost (the other lanes do not vote it failed) and
  restarts and re-engages by itself when the bus is back; generator, bus and battery monitoring
  with the battery endurance and the alerts GEN n DISCON, DC BUS n OFF, ESS BUS OFF, BATT ONLY,
  BATT LOW, BATT DISCON, BATT DISCH, BUS TIE OPEN and FCC POWER.
- *Actuators*: each lane commands its own MCE channel of each actuator over a checked actuator
  bus, and accepts its status. The lanes share the channel records over the CCDL. Each lane
  equalises its channel's current towards the median against force fight, and disengages a
  channel that keeps fighting. Each channel and actuator failure has its own fault code; the
  crew alerts are ACT ... DEGRADED and ACT ... FAIL; the actuators are checked in PBIT, IBIT
  (one lane's channels at a time) and CBIT.
- *Health*: PBIT, continuous BIT, initiated BIT (pressure, servo stroke, relay, memory), a
  RAM test in slack time, fault log in NVM, and crew alerts (warnings, cautions, advisories)
  with MASTER WARNING, MASTER CAUTION and aural alerts driven through the HAL, independently of
  the display path.
- *Maintenance mode*: on the ground with the rotor stopped; servo rigging, IBIT, fault log.

**Simulator** (`sim/`, test equipment): a six-degree-of-freedom helicopter model, the three
lanes on their own AZOS instances, the CCDL, relays, watchdogs, NVM files, wind and turbulence,
the engine power turbines and freewheels, oil systems, main and tail gearboxes, the fuel
system (main and supply tanks, transfer and boost pumps, filters, leaks) with the aircraft mass
following the fuel burnt, the electrical power system (generators, battery, buses, contactors
with their protection, and the hold-up of every consumer), and fault injection, stepped together
once per AZOS tick (1.6 kHz). It
also models the actuators: three electro-hydraulic swashplate servos (dual tandem rams,
jam-tolerant valve, three-coil direct-drive valve motor) and an electromechanical tail actuator.
Each has three MCE channels running their own firmware: loops, monitors, self-test and watchdog.
It carries the two [forward cameras](#forward-cameras) and draws their pictures with its own
software renderer, ten stereo frames a second.
`azos_sitl` runs it in real
time and serves the
ground station (`groundstation/`) over the WebSocket protocol in
`docs/icd/ground-station-protocol.md`.

**Avionics buses** (`hal/drivers/`, `sim/devices/`, ICD in `docs/icd/avionics-buses.md`). The
lanes reach their sensors, actuators, engines and each other through bit-exact protocol
messages:

- *ARINC 429*: AHRS, air data (including raw pitot and static pressure, TAT, OAT and probe
  heat), radar altimeter and GNSS, with label, SDI, SSM and parity checks. The FCC also
  transmits a maintenance word, which comes back on a wrap-around receiver.
- *CAN 2.0B with ARINC 825 identifiers*: two buses per lane. CAN-A (1 Mbit/s) carries only
  the actuator motor control electronics (MCE, one channel per lane on each actuator), with one
  message definition and one encoder and decoder shared by the FCC and the MCE firmware. CAN-B
  (500 kbit/s) carries the engine interface units (N1, N2, TOT, torque, oil, fuel flow and
  pressure, chips, filters), the drive-train monitor (gearbox oil, chips, vibration, torque),
  the fuel quantity unit, the electrical power monitor and the mission data loader's
  flight-management route. Every payload
  has an end-to-end CRC-8 and an alive counter. Worst-case loads are 26.9 % and 48.0 %; a unit
  test computes the worst case of every bus from the schedule tables and fails above 50 %.
- *Cross-channel data link*: HDLC frames with a CRC-32 on RS-422. The sensor and command
  messages inside are serialised byte by byte in a versioned layout with their own CRC-32; each
  receive check (length, CRC, version, type, lane) has its own fault code. The lanes also share
  their flight-management state (route, waypoint, phase): a lane that alone differs takes the
  others' waypoint and phase, and a lasting disagreement raises FMS DISAGREE.
- *Board buses*: an SPI IMU burst with checksum (temperature, diagnostics, self-test), an SPI
  ADC and magnetometer with CRC-16, I2C TMP117, INA226 and FRAM, plus discretes.

Every sensor, actuator, engine, drive-train, fuel and route value reaches the flight software
through the bus that carries it; nothing is passed from the simulator to a lane by register.
The drivers are airborne code: fixed-width types, byte-by-byte encoding and no dynamic memory.
The simulator models the timing: bit-level CAN arbitration with stuffing and error counters,
word times, latency and bus load. The SITL HAL decodes the real frames, and receive-side
errors drive the validity flags.

Every detection reports its own fault code, with time, severity, source, file, function, line
and detail. Seventeen continuous built-in tests watch error rates, refresh, wrap-around, bus
load, board temperature and power, and the NVM CRC. The command `bus <bus> <lane> <fault>`
injects bit errors, lost or babbling frames, stuck counters, wrong labels, bus-off and more.
`tests/scenarios/test_bus_faults.c` proves each check in closed loop.

## Build and test

What to install first, and how CI runs (a Windows job and a WSL Ubuntu job on one self-hosted
runner): [docs/SETUP.md](docs/SETUP.md).

```
make            # unit tests, scenario tests, the vision evaluation and the simulator
make test       # <!--n:cases_unit-->464<!--/n--> unit test cases and <!--n:cases_scn-->219<!--/n--> closed-loop scenarios (scenarios in parallel)
make scenarios-serial   # the scenarios one after the other in one process
make scenarios-long     # on demand: KLAX to KSFO over the real terrain (AZOS_TERRAIN=<folder>)
make sitl       # the simulator only
make coverage   # tests built with gcov instrumentation
make trace      # requirements traceability check (Python 3)
make rules      # coding rules (tools/check_rules.py): 0 findings
make counts     # rewrite the counts the documents quote (CI checks them: refresh_counts.py --check)
make params     # regenerate the parameter headers and fault catalogues from params/ and faults/,
                # the function names of the fault records (tools/gen_func_names.py) and the
                # alert advice table from advice/ (tools/gen_advice.py) and the robustness
                # table from robustness/ (tools/gen_robustness.py)
make params-check  # check them: in step with the databases and sources, values in range, codes unique,
                # an advice entry for every crew alert, a robustness entry for every fault code;
                # also the aural clips and the tests of the tools
make nosdl      # simulator and unit tests built without SDL3 (in build/nosdl), unit tests run
```

Constants and fault codes are not written in the code: every value is an entry of the parameter
database (`params/*.ini`, with unit, range and source) and every fault code an entry of the fault
catalogue database (`faults/*.ini`). The `*_params.h`, `azos_limits.h`, `azos_faults.h`,
`bus_faults.h` and `fcs_faults.h` headers are generated from them; edit the database and run
`make params` ([docs/design/parameters.md](docs/design/parameters.md),
[docs/design/fault-catalogue.md](docs/design/fault-catalogue.md)). The advice of the crew alerts
is a third database (`advice/cas.ini`, [docs/design/alert-advice.md](docs/design/alert-advice.md)):
a new alert in the CAS table needs its entry there.

The scenario tests fly with nominal sensor noise. Set `AZOS_NOISE=off` or `AZOS_NOISE=high` to
use another level.

`make scenarios` (and `make test`) runs the scenario cases in parallel with
`tools/run_scenarios.py`: one process per case, longest first, CPUs - 1 at a time
(`SCEN_JOBS=N` to change), the longest case on a processor core of its own when it would
otherwise outlast all the others. It prints the full output of each failed case and fails if any
case fails. The scenario binary takes `--list`, `--case NAME` and `--shard I/N` (every N-th case from
the I-th) to run part of the suite by hand. `python tools/obstacle_sweep.py --exe <scenario
binary>` flies the close-obstacle vision mission with the block moved over a 27-point grid and
prints the clearance of each run ([sensed-obstacles.md](docs/design/sensed-obstacles.md)
section 9).

`python3 tools/trace.py --sdd --matrix` regenerates the design description
(`docs/do178c/SDD-LLR.md`) and the trace matrix from the source.

The unit tests (`tests/unit/`) exercise the kernel and the flight software functions. The
scenario tests (`tests/scenarios/`) fly the three lanes against the helicopter model: take-off
and hover, wind, cruise, HOVER from cruise, 20 m/s head and tail winds (the forward-flight law follows the airspeed), a
10 m/s cross wind in cruise and on a mission leg (nose in the relative wind, track held with a
crab angle), lane hardover and halt, sensor faults, CCDL babble,
engine start, hot and hung starts, blow-out and relight, engine failures, rotor governing,
autorotation entry, the automatic autorotative landing, a tail rotor drive failure in cruise, in
the hover, in the climb-out and on a mission, master warning and caution, maintenance mode, IBIT, complete missions between
airports (calm, wind, go-around, engine failure, pilot override, bad uploads), flights among
obstacles (the example scenarios, a route flown into a wall, the landing check) and the fault log
across a power cycle, and every drive-train, oil and fuel failure from the sensor to the crew alert:
fuel starvation, pumps and filter, low fuel and endurance, a fuel leak, engine and gearbox oil
loss, chip lights, a freewheel overspeed and vibration, with no false alerts in normal flight;
and every electrical failure: a generator, a short on each bus, the battery alone to the end of
its charge, power interrupts with the restart of a lane in flight, and both DC buses lost.

Airborne code (kernel, port, HAL, flight software) builds with `-Wall -Wextra -Wpedantic
-Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes -Wmissing-prototypes -Wcast-qual
-Wundef -Wformat=2 -Werror`. It uses no dynamic memory and no recursion.

## Repository layout

| Path | Contents |
|---|---|
| `kernel/` | AZOS kernel |
| `ports/host/` | AZOS port for a desktop OS |
| `hal/` | HAL interface, its SITL implementation and the avionics bus drivers (`hal/drivers/`) |
| `apps/fcs/` | Flight control software; `lanes/` holds the three control-law implementations |
| `apps/backup/` | Backup control unit (its own computer: integers, no operating system) |
| `apps/monitor/` | Lane monitor, one beside each lane (integers, no operating system) |
| `apps/vision/` | Vision computer: obstacles from the two forward cameras (a fourth AZOS instance) |
| `sim/` | Helicopter model, simulation backplane, bus device models (`sim/devices/`), WebSocket server, `azos_sitl` |
| `groundstation/` | Browser ground station |
| `assets/models/` | The helicopter as glTF (`tools/export_heli_glb.py`) |
| `ig/unreal/` | Unreal Engine image generator (CIGI 3.3) |
| `scenarios/` | Scenario files for the SCENARIOS tab and `--scenario` |
| `obstacles/` | Saved obstacle sets of the MISSION map (`obs save`, `obs load`) |
| `params/` | Parameter database: every constant with type, unit, range and source (headers generated from it) |
| `faults/` | Fault catalogue database: every fault code with severity, meaning, detection, crew alert and maintenance message |
| `advice/` | Alert advice database: for every crew alert, why it is on, what to do and the source of the procedure (the table the simulator serves is generated from it) |
| `robustness/` | Robustness database: every input check and monitor with its debounce, latch and reset rule, and the fault codes it covers ([docs/design/robustness.md](docs/design/robustness.md)) |
| `tests/` | Unit tests, closed-loop scenario tests and the tests of the tools (`tests/tools/`) |
| `docs/` | What to install ([SETUP.md](docs/SETUP.md)), the controller ([controller.md](docs/controller.md)), interface control documents (`docs/icd/`), design notes (`docs/design/`), DO-178C life-cycle data (`docs/do178c/`) and the system safety assessment (`docs/safety/`); pictures in `docs/images/` |
| `tools/` | Traceability tool, coding-rule checker, document counts, scenario runner, obstacle sweep, glossary, parameter, fault catalogue, alert advice, aural and robustness generators and importers, airport and terrain builders, mock ground-station server and IG, the AZOS app (`tools/app/`) |

## Licence

MIT, see `LICENSE`. three.js in `groundstation/vendor/` is under its own MIT licence. Other
third-party code, data and services, and the software the Unreal image generator downloads or
needs: see `THIRD_PARTY.md`.
