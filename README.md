# AZOS

AZOS is a small time-partitioned real-time operating system for flight-critical software,
written in C99. On top of it runs a triplex fly-by-wire flight control computer for a light
twin-engine helicopter: a digital replacement for a legacy mechanical and hydro-mechanical
flight control system, in which the computer commands the servo actuators and the engines.
A software-in-the-loop simulator and a browser ground station let you fly it on your own
computer and watch every signal.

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
| V | Camera: chase, cockpit, orbit (mouse drag orbits, wheel zooms) |

A gamepad works too: left stick cyclic, right stick X pedals, right stick Y collective rate.
The page must have focus for the inputs to be sent.

### First flight

1. ENGINES tab: put both engine switches to **IDLE**, wait for IDLE, then **FLY**.
   The engines start under digital control and the rotor governs at 100 %.
2. Hold **R** to raise the collective above 0.5. The aircraft lifts off; press **C** to hold
   the height. With the stick centred it holds its position; deflecting the stick commands a
   ground speed (translational-rate command).
3. Push **W** to fly forward. Above 15 m/s it changes to forward flight: the stick moves the
   speed reference, which is held when you let go; **A**/**D** bank, and the heading is held
   when the stick is centred again.
4. Lower the collective with **F** to descend and land.

Then break it: on the FAULTS tab inject a sensor fault in one lane, halt a lane, flame out an
engine or fail a hydraulic system, and watch the voting, the crew alerts, the lane panels on
the FCS tab and the signal charts. The MAINT tab is the maintenance terminal (`status`,
`faultlog`, `clearlog`, `params`, `rig`, `ibit`); maintenance mode, rigging and initiated BIT
need the aircraft on the ground with the engines off.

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

The numbers after the DAL are the 1 ms ticks of each 10 ms minor frame that the partition owns.

**AZOS kernel** (`kernel/`). Time-triggered, ARINC 653 style: 1 ms ticks, a 10 ms minor
frame and a 100 ms major frame. Each partition owns a fixed window of ticks; processes are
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

- *Rate groups*: 100 Hz every minor frame (input, voting, navigation, modes, guidance, control
  law, output, engine control, BIT), 50 Hz in alternate minor frames (engine monitoring,
  continuous BIT, fault management, telemetry, maintenance I/O) and 10 Hz once per major frame
  (operating-system health).
- *Sensors and voting*: IMU, AHRS, air data, radar altimeter, GNSS, inceptors, servo positions
  and rotor speed, exchanged over the CCDL and mid-value voted with persistence monitoring.
- *Flight phases*: power-up, PBIT, ground off, maintenance, engine start, ground idle, ground
  run, take-off, hover, forward flight, landing, autorotation, shutdown, PBIT fail.
- *Control laws*: NORMAL (translational-rate command and position hold at low speed, speed and
  heading hold in forward flight, vertical speed and altitude hold), DEGRADED (rate command)
  and DIRECT (stick to servo with rate damping). Autopilot: altitude, heading, speed,
  navigation to a waypoint, hover hold, automatic take-off and landing.
- *Protections*: pitch, bank and yaw-rate command limits, torque and rotor-droop collective
  limits.
- *Engines*: start sequence, idle and fly governing on rotor speed, topping on N1, TOT and
  torque, torque sharing, one-engine-inoperative limits, failure detection.
- *Redundancy*: output voting, lane monitoring and 2-out-of-3 disconnect, integrator and
  guidance equalisation, re-engagement after an FCC reset.
- *Health*: PBIT, continuous BIT, initiated BIT (pressure, servo stroke, relay, memory), a
  RAM test in slack time, fault log in NVM, and crew alerts (warnings, cautions, advisories).
- *Maintenance mode*: on the ground with the rotor stopped; servo rigging, IBIT, fault log.

**Simulator** (`sim/`, test equipment): a six-degree-of-freedom helicopter model, the three
lanes on their own AZOS instances, the CCDL, relays, watchdogs, NVM files, wind and turbulence,
and fault injection, stepped together at 1 kHz. `azos_sitl` runs it in real time and serves the
ground station (`groundstation/`) over the WebSocket protocol in
`docs/icd/ground-station-protocol.md`.

## Build and test

```
make            # unit tests, scenario tests and the simulator
make test       # 37 unit test cases and 19 closed-loop scenarios
make sitl       # the simulator only
make coverage   # tests built with gcov instrumentation
make trace      # requirements traceability check (Python 3)
```

`python3 tools/trace.py --sdd --matrix` regenerates the design description
(`docs/do178c/SDD-LLR.md`) and the trace matrix from the source.

The unit tests (`tests/unit/`) exercise the kernel and the flight software functions. The
scenario tests (`tests/scenarios/`) fly the three lanes against the helicopter model: take-off
and hover, wind, cruise, lane hardover and halt, sensor faults, CCDL babble, engine failures,
autorotation entry, maintenance mode, IBIT and the fault log across a power cycle.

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
| `tests/` | Unit tests and closed-loop scenario tests |
| `docs/` | Interface control document and DO-178C life-cycle data |
| `tools/` | Traceability tool, mock ground-station server |

## Licence

MIT, see `LICENSE`. three.js in `groundstation/vendor/` is under its own MIT licence.
