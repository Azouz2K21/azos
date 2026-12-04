# AZOS

[![ci](https://github.com/Azouz2K21/azos/actions/workflows/ci.yml/badge.svg?branch=develop)](https://github.com/Azouz2K21/azos/actions/workflows/ci.yml)
[![licence: MIT](https://img.shields.io/badge/licence-MIT-blue.svg)](LICENSE)

AZOS is a time-partitioned real-time operating system for flight-critical software, written in
C99, and the avionics of a light twin-engine helicopter built on it: a triplex fly-by-wire flight
control computer, an independent backup control unit, engine control units, a vision computer and
a flight management system. A six-degree-of-freedom simulator runs all of it on a desktop
computer, with fault injection, a browser ground station and an Unreal Engine image generator. It
is developed the way DO-178C asks: requirements, design, code and tests traced to each other, and
the trace checked by CI.

![The AZOS ground station in cruise: 3D view, primary flight display, engine gauges, crew alerts and signal charts](docs/images/ground-station.png)

*The ground station a few seconds after HOVER was pressed in cruise: the flight-mode annunciator
shows HOVER DECEL, and the charts show the altitude held while the nose comes up to slow down.*

> **Demonstration project.** AZOS is a personal project. It follows DO-178C but has not been
> reviewed by a certification authority, its tools are not qualified, and the aircraft data it
> does not have is assumed. It must not be used to fly anything real. See [Status](#status).

## What is in it

**Airborne software** (C99, no dynamic memory, no recursion)

- **AZOS kernel** (`kernel/`): time-triggered and partitioned in the ARINC 653 style. A 40 Hz
  major frame of four 160 Hz minor frames, each of ten 625 µs ticks; static schedule tables;
  sampling and queuing ports; execution budgets; a health monitor; memory regions with an MPU
  hook; a central fault log copied to NVM; and continuous built-in tests in the slack time.
- **Hardware abstraction layer** (`hal/`): the flight software reaches sensors, actuators,
  engines and the other lanes only through one table of functions, and through bit-exact bus
  drivers: ARINC 429, CAN with ARINC 825 identifiers, an HDLC cross-channel data link, SPI and
  I2C.
- **Triplex flight control computer** (`apps/fcs/`): three lanes, each on its own AZOS instance
  with four partitions. Each lane runs a different implementation of the control laws:
  floating point, Q16.16 fixed point, and state space. The lanes exchange their sensors and
  commands over the cross-channel data link, vote on them (mid-value, with persistence
  monitoring) and disconnect a lane that disagrees, two out of three. Control laws NORMAL,
  DEGRADED and DIRECT; attitude, torque and rotor-droop protections; an autopilot with automatic take-off, hover and
  landing; power-up, continuous and initiated built-in tests; crew alerting.
- **Lane monitors** (`apps/monitor/`): a small computer beside each lane that checks the servo
  commands the lane's actuator channels take and cuts the lane off when they stay outside the
  band of a correct command. It covers a wrong command that all three lanes agree on.
- **Backup control unit** (`apps/backup/`): an independent, dissimilar computer (integers only,
  no operating system, 200 Hz) with a direct law and rate damping. It takes the actuators by
  itself when the three lanes are lost, or when the pilot selects it with a guarded switch.
- **Engine control units** (`apps/ecu/`): one dual-channel unit per engine, supervised by the
  lanes over an engine bus. Each starts, governs and limits its own engine, changes over to its
  second channel on a failure, governs alone when the lanes are silent, and falls back to a
  hydromechanical governor in the fuel metering unit when both channels are lost.
- **Vision computer** (`apps/vision/`): a unit of its own on AZOS that finds obstacles ahead
  with two forward cameras (stereo matching, no learned model) and an obstacle lidar, which
  looks alone at night. It reports to the three lanes, which check and vote on the reports
  before they use them.
- **Flight management** (in each lane): routes between airports, checked and loaded only when
  the three lanes agree on them; minimum safe altitudes from terrain data, enforced on board;
  automatic take-off, climb, cruise, descent, approach, landing and go-around; and a path
  planned round uploaded and sensed obstacles.

**Test equipment**

- **Simulator** (`sim/`): a six-degree-of-freedom helicopter model with its engines, drive
  train, fuel, electrical power, actuators and their motor control electronics, sensors with
  noise models, wind, turbulence and weather, and the avionics buses with their timing. Every
  value reaches a lane through the bus that carries it. Faults can be injected into sensors,
  buses, lanes, actuators, engines, power and the operating system.
- **Ground station** (`groundstation/`): a browser page served by the simulator. A 3D view over
  real imagery and terrain, a primary flight display, engine and drive-train synoptics, crew
  alerts with advice, a mission map with an obstacle editor, a page for each system (lanes,
  actuators, electrical power, built-in tests, operating system, buses), fault injection,
  scenarios and live signal charts. It flies with the keyboard or a game controller.
- **AZOS app** (`tools/app/`, Windows): a Start-menu entry that starts the simulator and opens
  a launcher and a telemetry window.
- **Unreal Engine image generator** (`ig/unreal/`, optional): Unreal Engine 5.8 draws the
  helicopter, cockpit and weather over Cesium world terrain or Google Photorealistic 3D Tiles,
  driven by the simulator over CIGI 3.3.

## Architecture

```mermaid
flowchart TB
  GS["Ground station and AZOS app<br/>browser"]
  SIM["Simulator<br/>6-DOF helicopter model, sensors, buses,<br/>electrical power, weather, fault injection"]
  IG["Image generator<br/>Unreal Engine 5"]
  GS <-- "WebSocket" --> SIM
  SIM -- "CIGI 3.3" --> IG

  subgraph AIR["Airborne software, C99"]
    VIS["Vision computer<br/>stereo cameras and obstacle lidar<br/>on the AZOS kernel"]
    subgraph FCC["Flight control computer: three lanes, each on the AZOS kernel and HAL, voting over the CCDL"]
      direction LR
      LA["Lane A<br/>floating-point control law"]
      LB["Lane B<br/>Q16.16 fixed-point control law"]
      LC["Lane C<br/>state-space control law"]
      LA ~~~ LB ~~~ LC
    end
    MON["Lane monitors<br/>one beside each lane"]
    BCU["Backup control unit<br/>independent and dissimilar"]
    ECU["Engine control units 1 and 2<br/>two channels each"]
  end

  ACT["4 flight control actuators<br/>3 motor control channels each"]
  ENG["2 engines<br/>hydromechanical reversion in each fuel metering unit"]

  SIM <== "avionics buses, through the HAL" ==> FCC
  VIS -- "obstacle reports" --> FCC
  MON -. "checks the commands, cuts off its lane" .-> FCC
  FCC -- "servo commands" --> ACT
  BCU -- "when the lanes are lost" --> ACT
  FCC -- "supervision" --> ECU
  ECU -- "fuel demand" --> ENG
```

Each lane is one AZOS module of four partitions (flight control, engine, health, input and
output) with fixed windows in every 6.25 ms minor frame. The parts are described in
[docs/architecture.md](docs/architecture.md), and explained with their equations and reasoning in
the [design notes](docs/design/README.md).

## Screenshots

| | |
|---|---|
| ![The telemetry window](docs/images/telemetry-window.png) | ![The Unreal image generator](docs/images/ig-route-camera-after.jpg) |
| *The AZOS app's telemetry window in cruise: flight display, engines, fuel and drive train, map, the three lanes, crew alerts and mission progress.* | *The Unreal image generator: the flight management's route drawn in the scene and the vision computer's picture of an obstacle it has found.* |
| ![The FCS tab with lane B failed](docs/images/lanes.png) | ![The MISSION tab with a path round obstacles](docs/images/obstacle-path-mission.png) |
| *Lane B halted and disengaged: lanes A and C fly on, the backup control unit stays armed.* | *A route through a tower and a wall, and the path the flight computers planned round them.* |
| ![The camera window with the vision computer's report](docs/images/vision-camera-window.png) | ![The ELEC tab with a shorted bus](docs/images/elec.png) |
| *The camera window with the vision computer's report: two obstacles boxed with identity and range.* | *DC BUS 1 shorted to ground: lane A is off, the others rode through.* |

More pictures, with what each one shows: [docs/flying.md](docs/flying.md),
[docs/ground-station.md](docs/ground-station.md) and [docs/unreal.md](docs/unreal.md).

## Quick start (Windows)

You need MinGW-w64 gcc and GNU make on the PATH, Python 3.9 or later (standard library only) and
Edge or Chrome. Versions, optional parts and install steps are in [docs/SETUP.md](docs/SETUP.md).

```
git clone https://github.com/Azouz2K21/azos.git
cd azos
run.bat --reset hover
```

`run.bat` builds the simulator, starts it in a hover at 30 m and opens the ground station in the
browser. Fly with W, A, S, D (cyclic), Q and E (pedals), R and F (collective); F1 shows every
control. Then open the FAULTS tab and fail something: a sensor, a lane, an engine or a hydraulic
system.

- A first flight step by step, the controls, scenarios, missions and obstacles:
  [docs/flying.md](docs/flying.md).
- The AZOS app (Start menu, launcher, telemetry window):
  `powershell -ExecutionPolicy Bypass -File tools\app\install.ps1`, then
  [docs/flying.md](docs/flying.md#the-azos-app-windows).
- The Unreal image generator: [docs/unreal.md](docs/unreal.md).
- Linux, macOS or WSL: `./run.sh --reset hover`. Linux and WSL also run every test.

## How it is verified

The life-cycle data is laid out as DO-178C lays it out, and the tools keep it in step with the
code.

| Data | Where |
|---|---|
| Plans and standards (PSAC, SDP, SVP, SCMP, SQAP; requirements, design and code standards) | [docs/do178c/](docs/do178c/README.md) |
| High-level requirements | [SRS-HLR.md](docs/do178c/SRS-HLR.md) |
| Low-level requirements: a Doxygen tag on every function, collected into the design description | [SDD-LLR.md](docs/do178c/SDD-LLR.md) |
| Trace data, generated: requirement to design to test | [trace-matrix.md](docs/do178c/trace-matrix.md) |
| Verification cases, procedures and results; structural coverage | [SVCP.md](docs/do178c/SVCP.md) |
| Configuration index and accomplishment summary | [SCI.md](docs/do178c/SCI.md), [SAS.md](docs/do178c/SAS.md) |
| System safety assessment: hazard assessment, fault trees, FMEA, common cause analysis, each failure condition against its test | [docs/safety/](docs/safety/README.md) |
| Interface control documents: avionics buses, engine bus, ground-station protocol, image-generator link | [docs/icd/](docs/icd/) |

On <!--n:date-->2026-12-03<!--/n-->: <!--n:hlr-->420<!--/n--> high-level and
<!--n:llr-->1686<!--/n--> low-level requirements, every one traced; <!--n:cases-->681<!--/n-->
test cases (<!--n:cases_unit-->463<!--/n--> unit cases and <!--n:cases_scn-->218<!--/n-->
closed-loop scenarios that fly the lanes against the helicopter model),
<!--n:tagged-->519<!--/n--> of them tagged with the requirements they verify;
<!--n:llr_tested-->1444<!--/n--> of the low-level requirements are named by a test. These counts
are rewritten from the sources by `make counts`, and CI fails when one is out of date.

- **Every pull request, and every push to `main` or `develop`,** builds on Windows (MinGW
  gcc 11) and on Ubuntu (gcc 13), then runs the unit tests, every scenario, the trace check, the coding-rule check, the checks of the
  parameter, fault, alert-advice and robustness databases, and the count check
  ([ci.yml](.github/workflows/ci.yml)).
- **Warnings are errors** in airborne code: `-Wall -Wextra -Wpedantic -Wshadow -Wconversion`
  and more, with `-Werror`.
- **Constants and fault codes are kept in databases** (`params/`, `faults/`), each with its
  unit, range and source. The headers are generated from them, and a coding-rule check keeps
  literal values out of the code unless a waiver states why.
- **Structural coverage** is measured with gcov (`make coverage`): 97.4 % of statements and
  86.7 % of branches on 2026-12-01, over 45 airborne source files. It has not been measured
  since, nor for the backup unit, the lane monitors, the vision computer and the engine control
  units, and MC/DC is not measured ([SAS.md](docs/do178c/SAS.md)).

How to build and run each of these: [docs/building.md](docs/building.md).

## Technology

| Part | Built with | Lines |
|---|---|---|
| Kernel, host port, HAL drivers and flight control software of the lanes (hand-written) | C99 | <!--n:loc_lanes sp-->33 498<!--/n--> |
| Simulator (`sim/`) | C99 | <!--n:loc:sim sp-->56 404<!--/n--> |
| Tests (`tests/`) | C99 | <!--n:loc_tests sp-->51 213<!--/n--> |
| Ground station | JavaScript, HTML and CSS, three.js for the 3D view | <!--n:loc_gs sp-->25 312<!--/n--> |
| Image generator | C++ for Unreal Engine 5.8, Cesium for Unreal | <!--n:loc_ig sp-->13 568<!--/n--> |
| Tools: trace, coding rules, generators, scenario runner, terrain and airport builders, the app | Python 3, standard library only | <!--n:loc_py sp-->15 278<!--/n--> |

Builds with GNU make and gcc on Windows (MinGW-w64) and Linux. CI is GitHub Actions on a
self-hosted runner. The backup control unit, the lane monitors, the engine control units and the
vision computer are C99 as well.

## Status

- **Version.** Release 1.1.0 (tag `v1.1.0`, branch `main`) is the last baseline. This page
  describes `develop`, which has added <!--n:hlr_added-->334<!--/n--> high-level requirements
  since then and is not yet a baseline ([SCI.md](docs/do178c/SCI.md) section 2.7).
- **Not certified.** A personal demonstration project: DO-178C in method, with no authority
  review, no qualified tools and no independent review of the work.
- **Host only.** It runs on a desktop computer through the host port. There is no flight
  hardware, so no memory protection unit and no worst-case execution time analysis.
- **Assumed data.** <!--n:params_assumed-->1261<!--/n--> of the <!--n:params-->4716<!--/n-->
  parameters are assumed, because no public document gives them for this aircraft. Each is
  marked, with its rationale ([assumed-data.md](docs/design/assumed-data.md)).
- **Known limits.** The cameras look ahead only; the lane monitors miss slow drifts; a tail
  rotor drive failure in a hover between about 13 m and 280 m still ends in a hard landing or a
  crash; the backup unit has no attitude display of its own; the tests' pilot is a script. The
  full list, with the gap of the safety assessment behind each: [docs/known-limits.md](docs/known-limits.md).

## Documentation

| Page | What it holds |
|---|---|
| [docs/SETUP.md](docs/SETUP.md) | What to install, versions, keys, ports |
| [docs/flying.md](docs/flying.md) | The AZOS app, controls, first flight, scenarios and failures, missions, obstacles, cameras and vision, real-world scenery |
| [docs/ground-station.md](docs/ground-station.md) | The ground station tab by tab |
| [docs/controller.md](docs/controller.md) | Flying with a PS5, PS4 or Xbox controller |
| [docs/unreal.md](docs/unreal.md) | The Unreal Engine image generator: setup, worlds, views, menu |
| [docs/architecture.md](docs/architecture.md) | What is inside: kernel, HAL, flight software, simulator, avionics buses |
| [docs/building.md](docs/building.md) | Make targets, tests, generators and checks |
| [docs/known-limits.md](docs/known-limits.md) | What AZOS does not do, or does only in part |
| [docs/design/](docs/design/README.md) | Design notes: control laws, actuators, electrical power, backup unit, lane monitors, engine control units, vision, flight management, obstacles, and a glossary of every term and signal |
| [docs/icd/](docs/icd/) | Interface control documents |
| [docs/do178c/](docs/do178c/README.md) | DO-178C life-cycle data |
| [docs/safety/](docs/safety/README.md) | System safety assessment |

## Repository layout

| Path | Contents |
|---|---|
| `kernel/` | AZOS kernel |
| `ports/host/` | AZOS port for a desktop OS |
| `hal/` | HAL interface, its SITL implementation and the avionics bus drivers (`hal/drivers/`) |
| `apps/fcs/` | Flight control software; `lanes/` holds the three control-law implementations |
| `apps/backup/` | Backup control unit (its own computer: integers, no operating system) |
| `apps/monitor/` | Lane monitor, one beside each lane (integers, no operating system) |
| `apps/ecu/` | Engine control unit, two channels for each engine |
| `apps/vision/` | Vision computer: obstacles from the two forward cameras and the lidar (a fourth AZOS instance) |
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
| `docs/` | The pages listed under [Documentation](#documentation); pictures in `docs/images/` |
| `tools/` | Traceability tool, coding-rule checker, document counts, scenario runner, obstacle sweep, glossary, parameter, fault catalogue, alert advice, aural and robustness generators and importers, airport and terrain builders, mock ground-station server and IG, the AZOS app (`tools/app/`) |

## Licence

MIT, see [LICENSE](LICENSE). three.js in `groundstation/vendor/` is under its own MIT licence.
Other third-party code, data and services, and the software the Unreal image generator downloads
or needs: see [THIRD_PARTY.md](THIRD_PARTY.md).
