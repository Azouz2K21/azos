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
How it works, with a glossary of every term and variable, is explained in
[docs/design/README.md](docs/design/README.md).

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

The **SCENARIOS** tab puts the aircraft in a situation and runs it: 24 of them, from a cold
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
to Troutdale ready to engage; from a terminal, `route load` and `route engage` do the same
(`docs/icd/ground-station-protocol.md`).

### Real world

The simulator can fly from any airport on Earth, over real terrain, with real imagery in the 3D
view.

**Pick an airport.** On **WEATHER / SIM**, the **World** card searches 71,000 airports and
heliports (OurAirports) by ICAO or IATA code, name or city. Choose the spot: the airport
reference point, a runway threshold or a helipad. With **ALIGN WITH RUNWAY** ticked the aircraft
faces down the runway. **SET ORIGIN** moves the simulator's flat world there
(`geo origin <lat> <lon> <elev_m> <name>`, see `docs/icd/ground-station-protocol.md`). The
simulator resets on the ground at that spot, and the 3D view loads the place.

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
```

Grids go to `terrain_cache/` (gitignored). `geo origin` loads the matching grid by itself, and
the World card shows `sim terrain` or `sim flat`. Skid contact on slopes, the radar altimeter,
`sim.agl` and the wind near the ground then follow the terrain. `geo terrain <file>|off` loads
a grid or removes it by hand. `azos_sitl --terrain <dir>` sets another folder.

**A Google Map Tiles API key** (only for GOOGLE 3D):

1. In the Google Cloud console (https://console.cloud.google.com/), create or pick a project
   and attach a billing account. Google Maps Platform requires one, and has a monthly free
   allowance.
2. Under *APIs & Services > Library*, enable the **Map Tiles API**.
3. Under *APIs & Services > Credentials*, choose *Create credentials > API key*. Restrict it:
   *API restrictions* to the Map Tiles API, and *Website restrictions* to
   `http://localhost:8080/*` (and any other port you use).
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

**Operating system.** The OS tab of lane B after an injected trap: CBIT found it and reset the
lane, and the record is still in the lane's non-volatile fault log after the reboot. The table
and timeline show every process of the FLIGHT schedule at its tick, with budgets and measured
times; one budget overrun on the loaded desktop host is logged as a caution.

![OS tab: schedule, major-frame timeline, CBIT results and fault log of lane B](docs/images/os.png)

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
the CBIT results table and the fault log (`fault os <lane> trap|cpu` injects a fault).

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
make test       # 86 unit test cases and 41 closed-loop scenarios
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
autorotation entry, master warning and caution, maintenance mode, IBIT, complete missions between
airports (calm, wind, go-around, engine failure, pilot override, bad uploads) and the fault log across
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
| `scenarios/` | Scenario files for the SCENARIOS tab and `--scenario` |
| `tests/` | Unit tests and closed-loop scenario tests |
| `docs/` | Interface control document and DO-178C life-cycle data |
| `tools/` | Traceability tool, mock ground-station server |

## Licence

MIT, see `LICENSE`. three.js in `groundstation/vendor/` is under its own MIT licence. Other
third-party code, data and services: see `THIRD_PARTY.md`.
