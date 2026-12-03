# Engine control units

This note covers the engine control of the simulated aircraft after gap G3 of the options note
([options-dissimilar-lanes.md](../safety/options-dissimilar-lanes.md), "Engine control without the
lanes"): one dual-channel engine control unit per engine (ECU 1, ECU 2, a FADEC each), supervised by
the three flight control lanes over an engine bus of their own, and a hydromechanical reversion
governor in each fuel metering unit for the case where both channels of a unit are lost. It is
option G3-B with G3-A as its reversion, decided by the project owner.

The system requirement it answers: **rotor speed governing must not be lost with the flight
control lanes** (FHA SFC-31; software FHA open item 6).

| Item | Code |
| --- | --- |
| Software of a channel: self-test, inputs, lane supervision, modes, engine control, limits, channel monitoring, outputs, fault records | `apps/ecu/ecu.c`, `apps/ecu/ecu_ctl.c`, `apps/ecu/ecu.h` |
| Engine bus payloads, cross-channel and cross-engine frames | `apps/ecu/ecu_link.c`, `apps/ecu/ecu_link.h` |
| Parameters, fault codes | `params/ecu.ini`, `faults/ecu.ini` |
| The units in the simulator: power, sensors, switches, channel selection, fuel metering unit, failures | `sim/ecu_host.c`, `sim/ecu_host.h`, `params/sim_ecu.ini` |
| Engine bus in the lanes | `hal/drivers/bus_icd.c` (CAN-E entries), `hal/sitl/hal_sitl_bus.c` (`hal_sitl_ecu_write`, `hal_sitl_ecu_read`), `sim/devices/dev_can.c` |
| What the lanes send | `apps/fcs/src/fcs_engine.c` (`send_supervision`) |
| Interface | [engine-bus.md](../icd/engine-bus.md) |
| Requirements | HLR-ECU-001 to HLR-ECU-015, HLR-ECU-018, HLR-ECU-019, HLR-FCS-400 (HLR-ECU-016 and 017 kept for pull request 2) |
| Tests | `tests/unit/test_ecu.c`, `tests/scenarios/test_ecu_scenarios.c`, `s_ecu_landings` in `tests/scenarios/test_backup_scenarios.c` |
| Robustness | `robustness/ecu.ini` |

Demonstration project: the architecture follows published practice for full-authority digital
engine controls of light twins, but no part of it has been reviewed by an authority. Every
property of the units and the fuel metering units that is not defined for this aircraft is in
[assumed-data.md](assumed-data.md) and `params/sim_ecu.ini`.

## 1 What changes, and why

Until now the engine control ran in partition P1 of the three lanes (`fcs_engine.c`). Whatever
takes the three lanes away (a common software error that halts them, the three lane monitors
tripping) took the engine control with it, and the backup control unit flies the rotor but cannot
govern it. The landings on the backup worked only because the simulator's fuel metering units
were given an **assumed** reversion governor (backup-fcs.md section 8).

After this change:

| | Before | After |
| --- | --- | --- |
| Start, fuel scheduling, NR/N2 governing, limits (TOT, torque, N1, N2 topping), overspeed, OEI logic, relight | P1 of each lane, voted fuel demand | each ECU, for its own engine, in the channel in control |
| Engine switches | voted by the lanes (debounced 100 ms) | hard-wired to both channels of their own ECU (same debounce); the lanes still read them for the displays |
| Rotor speed governed on | the lanes' voted NR | the unit's own N2 (power turbine) sensors, NR reference from the lanes |
| Collective anticipation | the lanes' collective output | the lanes' collective output; the unit's own lever sensor when the lanes are silent |
| Lanes silent | nothing governs (assumed reversion governor) | each ECU governs alone (AUTONOMOUS), announced |
| One ECU channel lost | - | change-over to the other channel, bumpless |
| Both channels of an ECU lost | - | the fuel metering unit's hydromechanical reversion governor (G3-A), a defined function with a pre-flight test and an alert |
| Lanes' role | engine control | supervisors: references, crew selections, monitoring, alerts |

What it costs: a second software product at level A, an interface that is now a bus, and a new
common mode: an error common to the four channels' software (one source) affects both engines.
The reversion governor of each fuel metering unit has no software at all and answers that common
mode (section 9).

## 2 Architecture

```mermaid
flowchart LR
  subgraph LANES["Lanes A, B, C (P1: supervision)"]
    LA["FCC A"]; LB["FCC B"]; LC["FCC C"]
  end
  subgraph ECU1["ECU 1"]
    A1["channel A"] <-- "cross-channel link" --> B1["channel B"]
  end
  subgraph ECU2["ECU 2"]
    A2["channel A"] <-- "cross-channel link" --> B2["channel B"]
  end
  LA -- "CAN-E A" --- ECU1
  LB -- "CAN-E B" --- ECU1
  LC -- "CAN-E C" --- ECU1
  LA -- "CAN-E A" --- ECU2
  LB -- "CAN-E B" --- ECU2
  LC -- "CAN-E C" --- ECU2
  ECU1 <-- "cross-engine link" --> ECU2
  SW1["ENG 1 switch, collective lever,<br/>WOW, engine 1 sensors"] --> ECU1
  SW2["ENG 2 switch, collective lever,<br/>WOW, engine 2 sensors"] --> ECU2
  ECU1 -- "torque motor coil A or B,<br/>shut-off valve, starter, igniters" --> FMU1["FMU 1<br/>(reversion governor)"]
  ECU2 -- "coil A or B, ..." --> FMU2["FMU 2<br/>(reversion governor)"]
```

- **Two units, two channels each.** Each ECU is mounted on its engine and has two identical
  channels A and B, each a computer of its own with its own power, sensors (one winding or
  element of each dual sensor), its own lever sensor, its own contacts of the engine switch and its
  own weight-on-wheels contact. One channel is **in control**: it drives the torque motor of the
  fuel metering valve and the engine discretes. The other is in **standby**: it computes the
  same, tracks the channel in control and takes over when that channel fails (section 6).
- **Engine bus.** Each lane has one engine bus (CAN-E, 500 kbit/s, ARINC 825 with the end-to-end
  protection of the lanes' other CAN buses): three buses, each wired to the four ECU channels.
  The lanes send a supervision message per engine every 6.25 ms; each channel sends two status
  messages ([engine-bus.md](../icd/engine-bus.md)). A babbling or failed engine bus removes one
  lane's supervision only.
- **Cross-channel link** inside each unit (state, fuel, governor, sensor values: the standby
  tracks, a channel with a failed sensor borrows its partner's value) and a **cross-engine link**
  between the two units (state, torque, N1: OEI logic and torque sharing).
- **Fuel metering unit (FMU).** A metering valve moved by a torque motor with two coils (one per
  channel), a metering valve position sensor read by both channels, a fuel shut-off valve whose
  solenoid the channel in control opens through a contact of the engine switch (the switch at OFF
  closes it whatever the units do), and the hydromechanical reversion governor (section 8). All of
  it is assumed for this aircraft.
- **Power.** Each channel is fed by its own winding of the engine's permanent-magnet alternator
  above 40 % N1, and below that from an aircraft bus (channel A from DC BUS 1, channel B from DC
  BUS 2). A running engine's control does not depend on the aircraft's electrical system.

## 3 Software

One software product, the same in the four channels, with the engine number and the channel
letter read from pin-programming discretes.

| | Primary lane | Engine control unit channel |
| --- | --- | --- |
| Source | `kernel/`, `ports/`, `hal/`, `apps/fcs/` | `apps/ecu/` only (plus the type names of `azos_types.h`) |
| Operating system | AZOS, four partitions, 160 Hz | none: one function called every 5 ms (200 Hz) |
| Arithmetic | float (lanes A, C), Q16.16 (lane B) | float |
| Inputs | everything the lane has | its own engine sensors, lever, switch contacts, WOW; the three engine buses; the partner channel; the other engine's unit |
| Outputs | servo commands | fuel demand to its torque motor coil, shut-off valve, starter, igniters; status on the engine buses |
| Software level | A | A |

It shares no source with the lanes, the backup unit or the monitors (HLR-ECU-001; the unit test
`ECU source: no include outside the unit, size` checks it). The control law is the one P1 ran,
re-implemented in the unit with its own helpers and its own parameter names (`ECU_*` for
`FCS_ENG_*`), so that the tuning measured with the lanes carries over; what changed is listed in
section 5.

Each frame, in this order (HLR-ECU-002): self-test, inputs (sensors, switch, WOW, lever, partner,
other engine, lanes), supervision and mode, engine state machine, overspeed, fuel control, channel
monitoring, outputs and status, watchdog toggle.

## 4 Supervision by the lanes, and governing alone

The lanes' P1 sends each ECU, every minor frame, on its engine bus (HLR-FCS-400):

| Item | Use in the ECU |
| --- | --- |
| Collective output, 0..1 | anticipation: feedforward fuel `ECU_WF_FF0 + ECU_WF_FF1 x collective` |
| NR reference, % | governor reference (normally 100 %), limited to 95..105 % |
| On ground (voted WOW) | relight or failure latch, OEI ratings, overspeed arming |
| Idle request (automatic autorotative landing) | a switch at FLY taken as IDLE, flight-idle N1 |
| Start inhibit (maintenance mode) | no start from OFF |
| OEI training (engine 1, engine 2, none) | section 7.4 |

**Selection.** A lane's message is accepted when its identifier, CRC, alive counter (not
repeated, a jump of at most 2) and length are right, its "valid" flag is set and its values are in
range; it stays **fresh** for `ECU_SUP_STALE_FRAMES` (20 ms, three of its intervals). From the
fresh lanes the unit takes the median (three), the mean (two) or the one value of the collective
and of the NR reference, and the majority of each flag (HLR-ECU-005). A wrong lane is outvoted as
in the lanes' own vote.

**Lanes silent.** When no lane's message has been fresh for `ECU_LANES_LOST_FRAMES` (100 ms), the
unit changes to **AUTONOMOUS** (HLR-ECU-006): collective anticipation from its own lever sensor,
NR reference `ECU_NR_REF_AUTO` (100 %), ground from its own WOW contact (debounced 50 ms), no idle
request, no start inhibit, no OEI training. The change is reported in the status messages (mode),
recorded (`ECU_FLT_LANES_LOST`) and, when the lanes come back, recorded again. Until the
persistence has run, the unit holds the last references: the governor never stops, because its
loop closes on the unit's own N2 sensors, not on anything the lanes send. Back to SUPERVISED after
`ECU_LANES_BACK_FRAMES` (500 ms) of fresh messages, so that a lane that restarts and stops again
does not toggle the mode.

A step in the anticipation at the change (lanes' collective output against the lever, which differ
only while an autopilot mode moves the collective) is absorbed by the fuel rate limits
(`ECU_WF_ACC`, `ECU_WF_DEC`) and the governor.

## 5 Engine control

The functions of P1, moved (HLR-ECU-007 to HLR-ECU-011): the state machine (OFF, CRANK, LIGHTOFF,
ACCEL, IDLE, FLY, OEI, RELIGHT, SHUTDOWN, MOTOR, FAILED, ABORT), start aborts and dry motoring,
idle governing on N1, rotor speed governing in FLY and OEI (feedforward, PI on N2 with rate damping,
reference ramp at run-up, torque sharing), the flight-idle floor, the topping loops on N1, TOT,
torque and N2 (AEO and OEI limits), the fuel rate limits, failure detection and automatic relight,
OEI detection, the N2 overspeed trip, shutdown and resuming control of an engine already running.

What differs from P1:

| | P1 | ECU |
| --- | --- | --- |
| Governed speed | voted NR (lanes' sensors) | own N2 (power turbine), the partner's if its own has failed; equal to NR while the engine drives the rotor |
| Frame | 6.25 ms | 5 ms; every time constant and persistence is in seconds or ms and converted |
| Other engine's state, torque, N1 (OEI, sharing) | the same partition | cross-engine link; without it: no torque sharing, OEI by droop (section 7.3) |
| Engine switch | lanes' vote, debounced | own contacts, debounced the same way (section 7.1) |
| Ground | lanes' WOW | lanes' (supervised) or own (autonomous) |
| Sensor validity | the lanes' EIU data valid flag | own range, staleness and wire-break checks per sensor, partner's value as fallback |

## 6 Channels and change-over

**Selection hardware** (HLR-ECU-013): each channel drives a HEALTHY discrete. At power-up channel A
is in control if healthy, otherwise B. The control passes to the other channel when the channel in
control is not healthy (its HEALTHY discrete low, its watchdog run out, or unpowered) and the
other is healthy. It does not come back by itself: a channel that recovers stays in standby until
the unit is powered again, so that an intermittent fault cannot make the control pass to and fro.
With neither channel healthy, no coil is energised and the fuel metering unit reverts (section 8).

**Channel health** (HLR-ECU-012): a channel is healthy when its self-test passed, it has a usable
N1 and N2 (its own or its partner's over the cross-channel link) and, while it drives, the current
read back from its coil follows its demand within `ECU_DRIVE_TOL` (a coil or driver fault is
confirmed after `ECU_DRIVE_FRAMES`, 20 ms). A failed TOT, torque or lever sensor with no partner
value degrades the function (the limit it feeds is not applied, the anticipation comes from the
lanes) and is recorded, but does not make the channel unhealthy: the other channel would have no
more.

**Tracking** (HLR-ECU-014): the channel in standby runs the state machine on its own inputs but
takes the engine state, the relight count and the governor reference from its partner (fresh
cross-channel frame), and sets its fuel demand to the position of the metering valve it reads and
its governor integrator so that its next demand equals it. When it takes over, the fuel does not
step.

**Measured:** section 10.

## 7 Inputs and their handling

### 7.1 Engine switch

The switch is wired to both channels of its own ECU (two contacts per channel, as for the lanes:
IDLE and FLY; neither closed is OFF). The #98 semantics are kept (HLR-ECU-004):

- a new position is taken after it has been read `ECU_SW_FRAMES` (100 ms) in a row; the first read
  after a start is taken as it is;
- both contacts closed is an invalid code: the last valid position is kept at once, and a record
  (`ECU_FLT_SW_BOTH`) is made when it lasts `ECU_SW_BOTH_FRAMES` (100 ms);
- the transit of a break-before-make switch from FLY to IDLE reads OFF for less than the debounce
  and does not shut the engine down; a move to OFF does, 0.1 s later. Independently of the units,
  the switch's own contact closes the shut-off valve at OFF.

### 7.2 Sensors and lever

N1, N2, TOT and torque: each channel has its own element of each sensor. A reading is used when it
is in range, its converter has made a new conversion within `ECU_SENS_STALE_FRAMES` (20 ms) and no
wire break is reported; it is good again after `ECU_SENS_OK_FRAMES` (100 ms) of good readings.
Otherwise the partner's reading over the cross-channel link is used, and if neither is usable the
function that needs it is left out (N1 and N2: the channel is not healthy). The collective lever
sensor is checked the same way and used only in AUTONOMOUS.

### 7.3 Cross-engine link and OEI

Each channel in control sends the other unit, every frame, its engine's state, torque and N1. While
it is fresh (`ECU_XENG_STALE_FRAMES`, 20 ms), the OEI logic and the torque sharing are those of P1.
Without it: no sharing term; the other engine is taken as delivering power, and OEI is entered by
**droop** instead: in flight, own torque above the AEO limit and N2 below `ECU_OEI_DROOP_N2` (97 %)
for `ECU_OEI_DROOP_FRAMES` (0.5 s), and left when N2 is back above the reference minus 1 % with the
torque below the AEO limit. The overspeed trip is then disarmed in flight (the unit cannot know
that the other engine still delivers, and a trip of the last engine is the worse failure); the N2
topping loop still limits.

### 7.4 OEI training

Selected by the lanes for one engine (the field exists on the bus; no cockpit control sends it
yet, and adding one is a crew interface change for the project lead). The unit of the "failed"
engine governs it at the flight-idle N1 (as for the idle request); the other unit takes the OEI
state but keeps the AEO limits, so that no training uses the OEI ratings.

## 8 Reversion: the hydromechanical governor (G3-A)

When neither channel of a unit energises a coil, a spring-loaded transfer valve in the fuel
metering unit passes the metering to a hydromechanical governor: a flyweight governor on N2 that,
from the last metered flow, adds fuel in proportion to the underspeed (`WORLD_FMU_REV_GAIN`, 0.03
of the flow range per 1 % of N2: droop), never below `WORLD_FMU_REV_WF_MIN`. No start, no limits,
no OEI rating; the engine switch at OFF still closes the shut-off valve.

To make it a defined function and not a latent one (event FMU of [FTA.md](../safety/FTA.md)):

- **Requirement** HLR-ECU-016: what it must hold (rotor 94 to 110 % through a landing from the
  cruise, a descent and the hover on the backup unit with both engines on reversion).
- **Indication**: a position switch on the transfer valve, read by both channels and by the
  engine interface unit, tells the lanes that the reversion governs: caution **ENG 1 FUEL REV** /
  **ENG 2 FUEL REV** (with its advice and aural clip). The same switch lights its lamp directly
  (section 8.1).
- **Pre-flight test** (HLR-ECU-017): at every start, on the ground only (weight on wheels, the
  collective lever below 5 % of its travel), 10 s after the engine reached ground idle with the
  switch at IDLE, the channel in control removes its coil current for 3 s: the transfer valve must
  report the reversion and N1 must stay above its floor (60 %); then it drives again. The test
  **aborts and restores the coil current at once** when the switch leaves IDLE, a fault of the unit
  appears, the weight comes off the wheels, the lever is raised or N1 falls below the floor; an
  aborted test is repeated at the next start, a failed one is recorded (`ECU_FLT_REV_TEST`) and
  reported: caution **ENG 1 REV FAIL**, no-go. The N1 dip during the test is reported in the status
  (and in section 10). The exposure of a reversion that does not take over drops from the 50 h of
  the FTA to one flight.

### 8.1 How the engine alerts reach the crew, with and without the lanes

Agreed with the project lead (2026-12-03). The crew alerting system is in the lanes (P2), so each
new alert has a second path that needs no lane:

| Alert | Raised by (lanes alive) | Without the lanes | Inhibit |
| --- | --- | --- | --- |
| **ENG n FUEL REV** (caution, aural) | the lanes, from the transfer valve switch (EIU, CAN-B) or no valid status from either channel with the engine running | the transfer valve switch lights the ENG n FUEL REV lamp of the engine annunciator and MASTER CAUTION through a hard-wired OR, no software | none |
| **ENG n REV FAIL** (caution, ground) | the lanes, from status 2 of the unit (reversion test failed) | the unit's caution discrete (below) | in flight (the test is ground only) |
| **ENG n ECU** (caution) | the lanes: a channel of the unit not healthy (from either channel's status), or the unit hears no lane while the lanes hear it | the unit's caution discrete, for a lost channel only | the "no lane heard" part is folded into BACKUP FCS: not raised while the backup unit is engaged (the cause is already announced); "one channel lost" always shows |

**Caution discrete** (HLR-ECU-018): each channel drives a discrete to the engine annunciator,
diode-ORed between the two channels of a unit, lit while its partner is not healthy or the
reversion test has failed; never for "no lane heard". The annunciator also lights MASTER CAUTION
through its hard-wired OR with the lanes' output. A test with the lanes silent shows the lamps
(pull request 2: `tests/scenarios/test_ecu_scenarios.c`).

## 9 Common modes and what remains

| Common mode | Effect | Answer |
| --- | --- | --- |
| An error in the lanes' software | lanes silent or wrong | silent: AUTONOMOUS; wrong: outvoted (median), and a wrong reference is limited to 95..105 % NR |
| An error common to the four ECU channels | both engines | the reversion governor of each FMU (no software), tested at every start |
| Loss of the aircraft's electrical power | - | the units run on their alternators once the engines run |
| A lever sensor wrong in AUTONOMOUS | anticipation wrong | the governor corrects; anticipation only scales the feedforward |
| Cross-engine link lost | no sharing, OEI by droop | section 7.3 |

What remains for the safety documents: the reversion's own failure, now announced at each start
(G5 narrowed), and the common software error of the units (a new basic event of the FTA, level A).

## 10 What was measured

Pull request 1, on the simulator (`ecu authority off` is the default; the figures with the units in
control use `ecu authority on`). Rotor speed is NR in percent.

**Shadow** (`engine control units: shadow beside the lanes, ground start, hover, cruise`). The lanes
drive; the units run their own start and governor on the same engines. Every channel reaches FLY
by itself in the ground start, without an abort. The fuel demand of the channel in control against
what the lanes meter, while the engine delivers power:

| Phase | Frames compared | Mean difference | Largest | Over 0.05 |
| --- | --- | --- | --- | --- |
| Ground start and run-up | 12 842 | 0.0099 | 0.0279 | 0 |
| Ground run | 4 000 | 0.0125 | 0.0252 | 0 |
| Hover | 8 000 | 0.0099 | 0.0227 | 0 |
| Cruise | 8 000 | 0.0099 | 0.0232 | 0 |

**Rotor speed, before and after.** "Before" is the lanes governing, or with the lanes silent the
fuel metering units' reversion governors (the model of today); "after" is the units governing.

| Case | Before | After |
| --- | --- | --- |
| Collective pull of 0.15 in the hover, held 8 s | 99.52 to 100.61 | 99.52 to 100.62 |
| Cruise, authority given to the units in flight | - | 99.93 to 100.06 |
| Three lanes halt in the hover, 10 s untouched | 99.96 to 100.04 (reversion) | 99.86 to 100.04 (AUTONOMOUS) |
| Backup landing from the hover | 99.7 to 106.9 (reversion) | 98.3 to 101.7 |
| Backup landing from the approach | 96.1 to 103.4 (reversion) | 98.4 to 101.7 |
| Backup landing from the cruise | 97.8 to 102.0 (lanes alive, guarded switch) | 97.5 to 101.7 (lanes halted) |

The backup landings with the units governing touch down as the others (0.18 m/s down, under
0.6 m/s over the ground) with no change of the pilot's workload; the units stay AUTONOMOUS from
the halt to the engines' shutdown and the metering units never revert.

**Channels** (`engine control units: change-over in the cruise, both channels lost, restart`).
Channel A's coil open: channel B in control after 20 ms (the coil current monitor), the metering
unit on its own governor for those 20 ms, rotor 99.96 to 100.04 %; B's caution discrete after
200 ms. Both channels of ENG 1 lost: ENG 1 on its reversion governor, rotor 99.96 to 100.10 %.
Both restarted: B takes the running engine back without a start, rotor 99.90 to 100.36 %. In the
unit tests (a simple N2 model) the fuel step at a change-over is 0.0001.

**OEI.** The OEI logic of the units (cross-engine link, and by N2 droop without it) is tested in
`tests/unit/test_ecu.c`; the closed-loop OEI figures come with pull request 2, when the engine
scenarios run against the units.

## 11 Delivery

**Pull request 1** (this note, the interface, the units in the simulator, the lanes still in
control): the design and [engine-bus.md](../icd/engine-bus.md); `apps/ecu` complete (control, modes,
channels, tracking); CAN-E in the lanes' HAL and the simulator's bus model; the lanes' supervision
message (HLR-FCS-400); `sim/ecu_host.c` with failures and the selection hardware; the units in
shadow by default, in control with `ecu authority on`; unit tests and the shadow and authority
scenarios; parameters, fault codes, requirements, robustness rows.

**Pull request 2** (authority and safety): the units in control by default; P1 of the lanes
reduced to supervision (the engine state for P0 and P2 from the units' status, the exceedance
monitors on the EIU data); the reversion of section 8 in the fuel metering unit model with its
transfer valve switch, the pre-flight test and the alerts of section 8.1 (agreed with the project
lead), the engine annunciator lamps and their test with the lanes silent, advice entries and aural
clips; all engine scenarios and the backup landings against the new split, with the NR figures
before and after (cruise, hover, OEI, backup landings) sent to the project lead; FHA
SFC-31, FTA event FMU and a new event for the units' common software, the software FHA open item
6, the options note (G3), the verification matrix, CAS advice.
