# What is inside

*Part of the [AZOS](../README.md) documentation. The design notes, with the equations and the reasoning: [design/README.md](design/README.md).*

This page covers the kernel, the HAL, the flight software of the three lanes, the simulator and
the avionics buses. The computers beside the lanes each have a design note of their own: the lane
monitors ([lane-monitor.md](design/lane-monitor.md)), the backup control unit
([backup-fcs.md](design/backup-fcs.md)), the engine control units
([engine-control-units.md](design/engine-control-units.md)) and the vision computer
([vision.md](design/vision.md), [night-sensing.md](design/night-sensing.md),
[sensed-obstacles.md](design/sensed-obstacles.md)).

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
It carries the two [forward cameras](flying.md#forward-cameras) and draws their pictures with its own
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
