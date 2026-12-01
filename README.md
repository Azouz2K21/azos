# AZOS

AZOS is a small time-partitioned real-time operating system for flight-critical software,
written in C99. On top of it runs a triplex fly-by-wire flight control computer for a light
twin-engine helicopter: a digital replacement for a legacy mechanical and hydro-mechanical
flight control system, in which the computer commands the servo actuators and the engines.
A software-in-the-loop simulator and a browser ground station let you fly it on your own
computer and watch every signal.

![The AZOS ground station: HOVER pressed in cruise. The FMA shows HOVER DECEL; the charts show the
speed coming down at 1.5 m/s², the pitch held at about 8° and the altitude held.](docs/images/ground-station.png)

*The ground station in cruise, a few seconds after HOVER was pressed: 3D view, primary flight
display with the flight-mode annunciator, rotor and engine gauges, crew alerting, and live signal
charts.*

The project is laid out as a DO-178C template: high-level requirements in a document,
low-level requirements as Doxygen tags on every function, tests tagged with what they
verify, and a traceability tool that ties them together. The life-cycle data (plans,
standards, requirements, design, verification cases and results, configuration index, safety
assessment and accomplishment summary) starts at [docs/do178c/README.md](docs/do178c/README.md).

> **Demonstration project.** AZOS has not been reviewed by a certification authority, its
> tools are not qualified, and it must not be used to fly anything real.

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
<http://localhost:8080/>. Ctrl+C stops it.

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
| V | Camera: chase, cockpit, orbit (mouse drag orbits, wheel zooms) |

The page must have focus for the inputs to be sent.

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
| R1 (RB) | Camera |
| D-pad up | Engine switches one step up: OFF, IDLE, FLY |
| D-pad down, held 1 s | On the ground: engine switches one step down (in flight only the ENGINES tab does this) |
| OPTIONS (Menu) | Pause / resume |

With the controller a whole flight needs no keyboard: D-pad up twice (IDLE, then FLY once the
engines reach IDLE), right stick up to lift off, △ to hold the height, ✕ to stop and hover.

### First flight

1. ENGINES tab: put both engine switches to **IDLE**, wait for IDLE, then **FLY**.
   The engines start under digital control and the rotor governs at 100 %.
2. Hold **R** to raise the collective above 0.5. The aircraft lifts off; press **C** to hold
   the height. With the stick centred it holds its position; deflecting the stick commands a
   ground speed (translational-rate command).
3. Push **W** to fly forward. Above 15 m/s it changes to forward flight: the stick moves the
   speed reference, which is held when you let go; **A**/**D** bank, and the heading is held
   when the stick is centred again.
4. Press **HOVER** on the AUTOPILOT tab at any speed: the aircraft slows down at 1.5 m/s²
   holding heading and altitude (FMA: HOVER DECEL) and then holds the spot (HOVER HOLD).
5. Lower the collective with **F** to descend and land.

Then break it: on the FAULTS tab inject a sensor fault in one lane, halt a lane, blow out or
flame out an engine, give it a hot or hung start, or fail a hydraulic system, and watch the
voting, the crew alerts, the lane panels on the FCS tab and the signal charts. New warnings and
cautions light MASTER WARNING or MASTER CAUTION and sound an aural alert until you press the
lamp (or **M**). The MAINT tab is the maintenance terminal (`status`,
`faultlog`, `clearlog`, `params`, `rig`, `ibit`); maintenance mode, rigging and initiated BIT
need the aircraft on the ground with the engines off.

### Scenarios, failures and weather

The **SCENARIOS** tab puts the aircraft in a situation and runs it: 23 of them, from a cold
start on the pad to an engine failure on take-off, a tail rotor drive failure in cruise, a
microburst on the approach, hot and high, fog at night, and training runs with failures at
random times. Each is a short text file in `scenarios/`: the weather, the start, the autopilot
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
hydraulics, the tail rotor drive, a lane hardover, a random one), now, in 10 or 30 s or at a
random time. **WEATHER / SIM** sets wind with shear and gusts, the temperature and field
elevation (it shows the density altitude), visibility, cloud, rain, the time of day and a
microburst ahead of the aircraft; the 3D view draws them.

![SCENARIOS tab: engine 1 failure in cruise, 11 s to the failure](docs/images/scenarios.png)

![Cruise into a storm: rain, low cloud and 27 m/s of wind at 400 m](docs/images/weather.png)

### The ground station

**Telemetry.** The SIGNALS tab charts any of the simulator's signals (aircraft truth, every
lane's flight software, engines, actuators, voting) in up to four strip charts, with freeze,
cursor read-out and CSV export. Here engine 1 has blown out in a hover: its N1 and torque drop,
engine 2 takes the load, the rotor droops and the aircraft sinks about 10 m, until the
automatic relight brings engine 1 back a few seconds later and the height is recovered.

![SIGNALS tab: engine 1 blow-out and automatic relight in a hover](docs/images/telemetry.png)

**Engines.** Each engine's state machine as the FADEC runs it, with the active state lit: engine
1 already in FLY, engine 2 in LIGHTOFF of its start.

![ENGINES tab: engine state machines during a start](docs/images/engines.png)

**Crew alerting.** A hydraulic failure and an engine flame-out in cruise: the flight software
lights MASTER WARNING and MASTER CAUTION, the engine tries to relight, and engine 2 goes to its
one-engine-inoperative rating.

![CAS: master warning and master caution lit](docs/images/cas.png)

**Redundancy.** Lane B driven hard over: the other two lanes vote it out and open its engage
relay; lanes A and C keep flying. The chart compares each lane's servo command with the voted one.

![FCS tab: lane B failed and disengaged](docs/images/lanes.png)

## High-fidelity graphics (Unreal Engine)

An optional image generator (IG) in Unreal Engine 5.8 draws the helicopter over Google
Photorealistic 3D Tiles. The simulator drives it over CIGI 3.3 on UDP
(`docs/icd/cigi-ig.md`): position and attitude at 60 Hz with rates for extrapolation, the
articulated rotor (hub, blade flap, lead-lag and feathering, swashplate, servos), cockpit
controls, lights, engines, sun, visibility, wind, cloud and rain. The IG answers each frame and
reports the terrain height under the aircraft; the simulator shows it but never uses it for
ground contact. The IG has a cockpit view with mouse head look, chase, orbit, tower and free
views, sky atmosphere, volumetric clouds and fog, rain with wet surfaces, downwash dust, heat
haze, landing light and searchlight, a rotor disc instead of strobing blades and a procedural
rotor sound. Without a Google key it shows a flat ground.

**What you need** (about 100 GB of disk): Unreal Engine 5.8 from the Epic Games Launcher;
Visual Studio 2022 or its Build Tools with "Desktop development with C++", MSVC v143, a
Windows 10/11 SDK and the ".NET Framework 4.8 SDK" component (the editor build needs it); a GPU
with DirectX 12. `setup.ps1` keeps the project's large folders (Cesium plugin, build output,
caches, about 12 GB) in `D:\AzosIG\project` and links them into the project; `-WorkDir`
chooses another place. For the 3D Tiles, a Google Cloud API key with the
Map Tiles API enabled, in `groundstation/local_config.json` (ignored by git):

```json
{"googleMapTilesKey": "YOUR-KEY"}
```

or in the environment variable `AZOS_GOOGLE_MAP_TILES_KEY`. The key is sent in a request
header and never logged.

**Google bills the 3D Tiles per request** (1,000 free a month, then about $6 per 1,000). The IG
counts every request it makes to `tile.googleapis.com`, per calendar day (UTC), in
`%LOCALAPPDATA%\AzosIG\google_tiles_usage.json` (shared by every IG on the computer), and shows
today's count and the cap at the bottom of the picture, above Google's attribution. When the
count reaches the daily cap it stops the tiles, shows the flat ground with a message, and
starts again the next UTC day. The cap is `"googleTilesDailyCap"` in the same
`local_config.json` (a whole number of requests, 2000 when absent, 0 turns Google off):

```json
{"googleMapTilesKey": "YOUR-KEY", "googleTilesDailyCap": 2000}
```

Every tile, not only the first of a session, is counted, so the figure is an upper bound on
what Google bills; one flight over a city can use several hundred requests.

```
powershell -ExecutionPolicy Bypass -File ig\unreal\setup.ps1   # Cesium for Unreal, compile, materials
ig\unreal\run_ig.bat                                           # the IG (editor game mode or packaged)
azos_sitl --ig 127.0.0.1:47100                                 # or "ig connect 127.0.0.1:47100"
powershell -ExecutionPolicy Bypass -File ig\unreal\build.ps1   # optional: standalone build in D:\AzosIG\package
```

In the IG: 1 cockpit, 2 chase, 3 orbit, 4 tower, 5 free, 0 back to the simulator's view, mouse
to look, wheel to zoom, WASD/QE to fly the free camera, M sound, H status text. The ground
station shows the link on its top bar and an IG card with view buttons on the WEATHER / SIM
tab; `ig view`, `ig light`, `ig search`, `ig origin`, `ig date` and `hot` control it from the
simulator's command line. `python tools/mock_cigi_ig.py --check` tests the simulator's side of
the link without the engine.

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
- *Redundancy*: output voting, lane monitoring and 2-out-of-3 disconnect, integrator and
  guidance equalisation, re-engagement after an FCC reset.
- *Health*: PBIT, continuous BIT, initiated BIT (pressure, servo stroke, relay, memory), a
  RAM test in slack time, fault log in NVM, and crew alerts (warnings, cautions, advisories)
  with MASTER WARNING, MASTER CAUTION and aural alerts driven through the HAL, independently of
  the display path.
- *Maintenance mode*: on the ground with the rotor stopped; servo rigging, IBIT, fault log.

**Simulator** (`sim/`, test equipment): a six-degree-of-freedom helicopter model, the three
lanes on their own AZOS instances, the CCDL, relays, watchdogs, NVM files, wind and turbulence,
and fault injection, stepped together once per AZOS tick (1.6 kHz). `azos_sitl` runs it in real
time and serves the
ground station (`groundstation/`) over the WebSocket protocol in
`docs/icd/ground-station-protocol.md`.

## Build and test

```
make            # unit tests, scenario tests and the simulator
make test       # 37 unit test cases and 24 closed-loop scenarios
make sitl       # the simulator only
make coverage   # tests built with gcov instrumentation
make trace      # requirements traceability check (Python 3)
```

`python3 tools/trace.py --sdd --matrix` regenerates the design description
(`docs/do178c/SDD-LLR.md`) and the trace matrix from the source.

The unit tests (`tests/unit/`) exercise the kernel and the flight software functions. The
scenario tests (`tests/scenarios/`) fly the three lanes against the helicopter model: take-off
and hover, wind, cruise, HOVER from cruise, lane hardover and halt, sensor faults, CCDL babble,
engine start, hot and hung starts, blow-out and relight, engine failures, rotor governing,
autorotation entry, master warning and caution, maintenance mode, IBIT and the fault log across
a power cycle.

Airborne code (kernel, port, HAL, flight software) builds with `-Wall -Wextra -Wpedantic
-Wshadow -Wconversion -Wdouble-promotion -Wstrict-prototypes -Wmissing-prototypes -Wcast-qual
-Wundef -Wformat=2 -Werror`. It uses no dynamic memory and no recursion.

## Repository layout

| Path | Contents |
|---|---|
| `kernel/` | AZOS kernel |
| `ports/host/` | AZOS port for a desktop OS |
| `hal/` | HAL interface and its SITL implementation |
| `apps/fcs/` | Flight control software; `lanes/` holds the three control-law implementations |
| `sim/` | Helicopter model, simulation backplane, WebSocket server, `azos_sitl` |
| `groundstation/` | Browser ground station |
| `ig/unreal/` | Unreal Engine image generator (CIGI 3.3) |
| `scenarios/` | Scenario files for the SCENARIOS tab and `--scenario` |
| `tests/` | Unit tests and closed-loop scenario tests |
| `docs/` | Interface control document and DO-178C life-cycle data |
| `tools/` | Traceability tool, mock ground-station server |

## Licence

MIT, see `LICENSE`. three.js in `groundstation/vendor/` is under its own MIT licence. Software that the
Unreal image generator downloads or needs is listed in `THIRD_PARTY.md`.
