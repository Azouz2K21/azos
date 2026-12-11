# Flying AZOS

*Part of the [AZOS](../README.md) documentation. What to install first: [SETUP.md](SETUP.md). The ground station's tabs: [ground-station.md](ground-station.md). The Unreal image generator: [unreal.md](unreal.md).*

## The AZOS app (Windows)

1. Install what [SETUP.md](SETUP.md) lists, build once (`make`, see [Build and test](building.md)),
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
   with the free Cesium world and connects it ([High-fidelity graphics](unreal.md));
   **TELEMETRY** opens the flight data, map, lanes and plots on the other monitor.

![The AZOS launcher](images/launcher.png)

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
alerts and mission progress](images/telemetry-window.png)

The windows open without browser tabs or address bar (Edge, else Chrome, on a profile of their
own) and group under the AZOS taskbar button. The settings are kept in
`groundstation/app_settings.json`. Remove the entry with `tools\app\uninstall.ps1`. Needs Python
3.9 or later and Edge or Chrome; the starter runs `make sitl` first when `make` is on the PATH.

## From a terminal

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

## Controls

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
| K, held 1 s | Rotor brake lever: on, or off. Only on the ground, both engines off, below 50 % NR: the rotor then stops in 20 to 40 s. With the brake on an engine does not start, and ROTOR BRAKE comes on |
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
| L3 (LS), left stick click, held 1 s | Rotor brake lever: on, or off (also key K held 1 s, or ROTOR BRAKE on the ENGINES tab) |
| OPTIONS (Menu) | With the Unreal image generator: its menu (the simulation pauses; D-pad moves, ✕ selects, ○ goes back). Without it: pause / resume |

With the controller a whole flight needs no keyboard: D-pad up twice (IDLE, then FLY once the
engines reach IDLE), right stick up to lift off, △ to hold the height, ✕ to stop and hover. Or let
the autopilot do it: D-pad right on the ground is AUTO T/O, and D-pad right in the hover steps to
AUTO LAND. Every press is answered by a short note in the flying view (`ENGINES: IDLE`,
`AUTOPILOT: HOVER`, or why it was refused).

## Controller feedback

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
[controller.md](controller.md).

## First flight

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

## Help, state notes and alert advice

Three things tell the pilot what is going on, in the flying view and in every window. They are
the same everywhere because the simulator makes them and sends them with its status.

**Controls and help card.** F1 or ? in a window, or Help in the image generator's menu, shows every
control on one screen, controller and keyboard: starting the engines, lifting off, holding the
height, each autopilot mode and how to engage it, the views, acknowledging, the menu. The same key
(or Esc, or a click on the card) hides it. The command is `ui help on|off|toggle`; every window
follows.

![The controls and help card over the outside view](images/overlay-help.png)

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

![The advice card of an engine failure and a state note, over the outside view](images/overlay-advice.png)

*`overlay.html` with a test background: the advice card of ENG 1 FAIL after `fault eng 1
flameout`, and the note of the HOVER button.*

| Where | What it shows |
|---|---|
| `overlay.html` | The page made to be drawn over the image generator's outside view: transparent, and empty while there is nothing to say. The advice card (top left), the notes (top right) and the help card on request ([ground-station-protocol.md](icd/ground-station-protocol.md), "Overlay page") |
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
electrical alerts follow the feed table of [design/electrical-power.md](design/electrical-power.md)
(one bus lost: carry on; battery only: land inside the endurance, the computers stop with it).
`python tools/gen_advice.py --check` (in `make params-check` and CI) fails when an alert has no
entry and prints the lines to add. Format, sources and every entry:
[design/alert-advice.md](design/alert-advice.md). It is training material for this
simulator, not a flight manual.

![The launcher at its first start: HOW TO FLY is open](images/launcher-howto.png)

## Scenarios, failures and weather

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
[design/noise-models.md](design/noise-models.md) for the models, the monitors and the
measured false-alarm rate and detection times.

![SCENARIOS tab: engine 1 failure in cruise, 11 s to the failure](images/scenarios.png)

![The storm scenario on the WEATHER / SIM tab: rain, low cloud and strong wind in cruise](images/weather.png)

## Missions between airports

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
([mission-planning.md](design/mission-planning.md)):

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
([long-range-navigation.md](design/long-range-navigation.md) has the error budget: 0.2 m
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
lane's position error ([mission-planning.md](design/mission-planning.md) section 11).

![KPDX to Troutdale mission at its start: the route on the map, the aircraft on the ground at Portland](images/mission-kpdx.png)

![KLAX to KSFO at 300 m and 75 m/s: the leg is 2692 m below its minimum safe altitude (2422 m of terrain west of Mount Pinos plus 600 m), the power and the fuel short, with RAISE CRUISE, STEP CLIMBS and SET SPEED](images/mission-terrain-check.png)

![The same route after RAISE CRUISE: terrain and performance green, the fuel 39 kg short of the route and the 30 minute reserve](images/mission-fuel-short.png)

![At 3998 m and 70 m/s: terrain, performance and fuel green (2 kg spare), uploaded and accepted by every lane, ready to engage](images/mission-terrain-safe.png)

![BUILD TERRAIN for a route the grids do not hold yet: the simulator downloads the elevation along it, with the progress on the page](images/mission-build-terrain.png)

![KLAX to KSFO in cruise at sim speed 4: 3998 m, 70 m/s, minimum safe altitude 3210 m, fuel at the destination 122 kg against a reserve of 92 kg](images/mission-klax-ksfo-cruise.png)

## Obstacles and point destinations

The MISSION map also builds the world the helicopter flies through: blocks, towers, walls and
channels, and a departure and destination anywhere on the map instead of at an airport. The
route upload carries the obstacles to the three lanes, whose flight management plans a path
round, over or through them ([obstacle-avoidance.md](design/obstacle-avoidance.md)); the
simulator checks the helicopter against every one, and a contact is a crash.

The toolbar at the top of the map holds **WPT DEP DEST SELECT BLOCK CYL WALL CHANNEL**; the
**Obstacles** card under Mission sets the sizes of new shapes and edits the selected one. Every
edit is an `obs` command to the simulator, so a terminal can do the same
([ground-station-protocol.md](icd/ground-station-protocol.md#obstacles)).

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

![MISSION tab: a tower, a block, a wall and a channel on the map with their heights, a departure and a destination point; the route (magenta) and the flight computers' path round the tower and the wall's end and through the channel (cyan, avoidance points amber); the channel selected, its gap wide enough to fly through](images/obstacle-editor.png)

The route (magenta) runs straight through the tower and the wall; the path the flight computers
plan (cyan, avoidance points as amber diamonds, climbs labelled with their altitude) goes round
the tower and the wall's end and through the channel.

**Collision.** Each part of the helicopter (fuselage, boom, fin, skids, both rotors) is checked
against every obstacle 200 times a second when one is near. A contact raises the alert
`COLLISION: main rotor hit obstacle 1 (cyl)` in EVENTS, freezes the aircraft as a crash does and
shows a red banner titled COLLISION; RESET GROUND, HOVER or CRUISE starts again. To see one, turn
the PLANNER switch off and fly a route through an obstacle.

![3D view: the main rotor has hit a tower on the route, with the planner switch off; the COLLISION banner](images/obstacle-collision.png)

**Scenarios.** The SCENARIOS tab's **Obstacles** category has five flights from KPDX to a
landing point 2 km east: a wall across the route, a tall block (go round), a long low block
(climb over), a channel wide enough to fly through, and a narrow one (go round). Each checks that
the aircraft lands within 30 m of the destination without a collision (`check no_collision` and
`check landed 30` in the file). With the planner all five pass: the scenario tests fly them
to the end and require both checks. Scenario files set up their own obstacles with
`obs add ...` lines ([obstacles.md](design/obstacles.md)).

Nothing new is needed to run it. The saved sets are in the repository's `obstacles/` folder
(`run.bat` and `run.sh` start the simulator there); `azos_sitl --obstacles <dir>` uses another.
The Unreal IG draws them too, in concrete on its own terrain, red while the proximity alert
names one, with the mission destination as a small yellow marker ([cigi-ig.md](icd/cigi-ig.md#obstacles)).

![demo_course.obs in the IG, chase view: the tower and the block of the course among the white OSM buildings of KPDX, the helicopter hovering west of them](images/ig-obstacles-chase.png)

![The same from the cockpit](images/ig-obstacles-cockpit.png)

![The channel of demo_course.obs: two walls 150 m high and 90 m apart, the helicopter at its entrance](images/ig-obstacles-channel.png)

![Hovering 7 m from the tower: the proximity alert turns it red, and the overlay gives the OBSTACLE caution's advice](images/ig-obstacles-proximity.png)

![The mission destination, the route's landing point: a yellow disc on the ground with a pole](images/ig-obstacles-destination.png)

The pictures: `geo origin 45.588699 -122.598000 9.4 KPDX`, `obs load demo_course`, `route load
0,400,60,25,flyby 0,3200,gnd,25,land` (the landing point is the yellow marker), then
`start air n=0 e=150 height=60 hdg=90` (the course), `n=0 e=1700` (the channel), `n=-30 e=598`
(beside the tower), `n=-25 e=3200 height=20 hdg=0` (the destination), each with `btn hover`.

### How the helicopter avoids obstacles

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

![MISSION tab in flight: the route (white and magenta) runs straight through the tower and the wall; the flight computers' path (cyan, avoidance points amber) goes round the tower, round the wall's north end and through the channel; the aircraft is in the channel, 0.6 km from the destination, with the FMS flying](images/obstacle-path-mission.png)

![3D view: the helicopter flying through the channel, 60 m up between walls 150 m high and 90 m apart, its track (cyan) behind it on the channel's centre line](images/obstacle-channel-3d.png)

The design, the numbers and their reasons are in
[design/obstacle-avoidance.md](design/obstacle-avoidance.md); the requirements are
HLR-FCS-140 to HLR-FCS-149.

## Forward cameras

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

![The camera window: the left camera's live picture. The tower and the block in front were hidden from the flight computers; the wall behind was uploaded](images/camera-window.png)

![The left camera 400 m from a block: clear noon, fog with 600 m visibility, overcast, the heaviest rain, sunset, and dusk half an hour later](images/camera-weather.png)

![MISSION tab with the camera window open: two hidden obstacles (magenta, dashed) on the route; the flight computers' path (cyan) goes round the wall they were told of, and straight through the hidden ones](images/obstacle-hidden.png)

## Vision computer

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
  [design/vision.md](design/vision.md) section 9.
- **At night: the obstacle lidar.** An eye-safe 1.55 µm scanning lidar under the nose (40° × 24°,
  10 scans a second with the camera frames) gives the vision computer ranges that do not need
  light; its echoes go into the same map, so the report and the lanes' use of it are unchanged.
  The unit fuses both while both are valid, leaves the cameras out once their pictures fail in
  the dark and the lidar out when fog or rain shortens its reach; LIDAR FAIL tells the crew when it is lost. It also finds 25 mm wires, which the cameras
  do not. On with the vision computer; `lidar off`, `lidar fault fail|freeze|bloom|blind|bit` to
  break it. A unit that goes silent, restarts or has every report refused shows VISION FAIL
  alone; after a restart the lanes hear it again within three reports
  ([design/night-sensing.md](design/night-sensing.md)).

**The flight computers use the reports** (since pull request #91, HLR-FCS-300 to 311). Each lane
checks every report (CRC, counter, age, status), the three lanes exchange and vote what they
received, and an obstacle is believed only after it has been seen in several pictures (more when
it is first seen much nearer than expected, as a false one in rain is). A believed obstacle goes
into the same map as the uploaded ones: the flight management plans a new path round it, or holds
short of it in a hover when no path is found. OBSTACLE AHEAD and VISION FAIL are cautions with
their advice. The reports can only add obstacles, never remove an uploaded one, so a vision
computer that fails or lies cannot make the aircraft less safe than one without it. Flown by hand
the aircraft is not steered round a sensed obstacle; the caution is the cue. Design, measured
clearances and limits: [design/sensed-obstacles.md](design/sensed-obstacles.md).

![The MISSION map in cruise at 30 m/s: a hidden block, found by the cameras and kept by the lanes as SENSED 3, and the lanes' new path round it to the north (cyan)](images/sensed-mission-map.png)

![The camera window with the vision computer's report: a hidden tower and block, boxed with identity and range, listed below](images/vision-camera-window.png)

How the picture is drawn, the numbers and their reasons, and the tests:
[design/camera.md](design/camera.md).

## Real world

The simulator can fly from any airport on Earth, over real terrain, with real imagery in the 3D
view.

**Pick an airport.** In the AZOS launcher, **CHANGE LOCATION** (see [The AZOS app](#the-azos-app-windows));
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
bills. Design: [design/google-tiles-budget.md](design/google-tiles-budget.md).

![World card: the TILES row with the month and today against the caps, one counter with the IG](images/google-3d-budget.png)

![The daily cap reached: back to SATELLITE, and the card says which limit stopped the tiles](images/google-3d-cap-reached.png)

**Attribution.** The 3D view shows the credits each provider requires while its data is on
screen:

- Esri, Maxar, Earthstar Geographics, and the GIS User Community for the imagery.
- Terrain Tiles (Mapzen, AWS Open Data) and their sources for the elevation.
- Google and the data providers it lists for the 3D tiles.

`THIRD_PARTY.md` lists every external library, data set and service.

![Seattle-Tacoma, 30 m above the runway 16L threshold in the SATELLITE world](images/real-world-ksea-30m.png)

![Seattle-Tacoma from 500 m: terminal, runways and Mount Rainier on the horizon](images/real-world-ksea-500m.png)
