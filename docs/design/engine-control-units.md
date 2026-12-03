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
| Pre-flight test of the reversion | `apps/ecu/ecu_rev.c` |
| Engine bus payloads, cross-channel and cross-engine frames | `apps/ecu/ecu_link.c`, `apps/ecu/ecu_link.h` |
| Parameters, fault codes | `params/ecu.ini`, `faults/ecu.ini` |
| The units in the simulator: power, sensors, switches, channel selection, fuel metering unit, failures | `sim/ecu_host.c`, `sim/ecu_host.h`, `params/sim_ecu.ini` |
| Engine bus in the lanes | `hal/drivers/bus_icd.c` (CAN-E entries), `hal/sitl/hal_sitl_bus.c` (`hal_sitl_ecu_write`, `hal_sitl_ecu_read`), `sim/devices/dev_can.c` |
| What the lanes send, read and announce | `apps/fcs/src/fcs_engine.c` (`send_supervision`, `ecu_follow`, `ecu_monitor`), `apps/fcs/src/fcs_health.c` (faults 400 to 404, the alerts) |
| Interface | [engine-bus.md](../icd/engine-bus.md) |
| Requirements | HLR-ECU-001 to HLR-ECU-023, HLR-FCS-400 to HLR-FCS-406 |
| Tests | `tests/unit/test_ecu.c`, `tests/scenarios/test_ecu_scenarios.c`; `s_ecu_landings`, `s_rev_landings` and `s_ecu_backup_alerts` in `tests/scenarios/test_backup_scenarios.c` |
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

### 4.1 What the lanes do: supervisors

The units drive the fuel metering units. Partition P1 of each lane (HLR-FCS-400 to HLR-FCS-405):

- sends the supervision message;
- reads the status of the four channels every frame (`ecu_follow`). The engine state, abort
  reason, relight count, failure latch and fuel demand that the lane publishes to the flight
  control (P0), the health management and the crew alerts (P2) and the telemetry are those of
  the **channel in control** of each unit. The crew sees the state of the controller that acts;
- monitors the engines as before (exceedances on the engine interface unit's data, drive train,
  oil, fuel) with the limits of the published state;
- monitors the units (`ecu_monitor`) and raises the alerts of section 8.1.

**The lane's own model.** P1 keeps the engine control law it had (start, idle, governing, limits,
relight, OEI). It runs beside the units on the same engine data and is the source of the
published engine state when no channel in control of a unit has been heard for
`FCS_ENG_ECU_HOLD_FRAMES` (100 ms): both channels lost, the engine on its reversion governor, and
the lanes must still know whether it delivers power. When that happens the model is first put in
the last state the unit reported. Its fuel demand goes to the engine interface unit as before,
but **no fuel metering unit takes it**. In the simulator `ecu authority off` gives it the metering
units again, with the units in shadow: that configuration is how the "before" figures of
section 10 are measured in the same program, and is not a configuration of the aircraft.

Left open (section 11): the law in P1 is more than an observer needs. Replacing it by a small
state observer, and retiring its requirements and its command message on CAN-B, is a pull request
of its own.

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
| Governed speed | voted NR (lanes' sensors) | own N2 (power turbine), the partner's if its own has failed; equal to NR while the engine drives the rotor. While its own torque is below `ECU_ENGAGE_TQ` (10 %: the freewheel not engaged, after a relight or a late start) and the other engine delivers power, the higher of its own N2 and the other engine's N2 from the cross-engine link, which is the rotor speed |
| Frame | 6.25 ms | 5 ms; every time constant and persistence is in seconds or ms and converted |
| Other engine's state, torque, N1 (OEI, sharing) | the same partition | cross-engine link; without it: no torque sharing, OEI by droop (section 7.3) |
| Engine switch | lanes' vote, debounced | own contacts, debounced the same way (section 7.1) |
| Ground | lanes' WOW | lanes' (supervised) or own (autonomous) |
| Sensor validity | the lanes' EIU data valid flag | own range, staleness and wire-break checks per sensor, partner's value as fallback |
| N1 topping | on the limit (in practice it stopped 0.3 % short) | held `ECU_N1_TOP_MARGIN` (0.2 %) under the active limit, so that the steady state is below the limit and not on it (section 10.5) |
| Torque topping | on the limit (in practice 2.9 % short), on the torque as read | on the limit (0.5 % short), on the torque 0.112 s ahead (section 5.1, HLR-ECU-023), with a transient allowance that is a requirement: not above the limit + 2 % for 0.5 s (HLR-ECU-022), checked after every test case |

### 5.1 Torque topping: filter and anticipation

The topping loops are integrators: each frame the fuel may be at most the present fuel plus a gain
times the margin to the limit. On the torque this loop has a gain of 78 per second around an
engine whose gas generator follows the fuel with a lag of about 0.5 s: two lags in a row and
almost no damping. In a fast pull the fuel is far ahead of the torque when the torque reaches the
limit, and the torque goes on rising while the loop takes the fuel back: 6 to 11 % over the limit
for 0.3 to 0.4 s (gap G16), then under it by as much.

**What the loop acts on** (HLR-ECU-023, `ecu_ctl.c tq_filter`, `tq_ahead`): the torque reading
goes through two first-order stages of 25 ms (`ECU_TQ_TAU`). The rate is the change of the second
stage per frame. The loop is given

    second stage + rate x 2 x (25 ms - 5 ms) + rate x ECU_TQ_LEAD_S

The middle term puts back what the two stages are behind on a steady rate; the last is the
anticipation, 0.112 s. A torque rising at 40 %/s is limited from 73.5 % (limit 78 %); a torque
falling at 40 %/s from above the limit is let go at 82.5 %. The loop is now damped: for the linear
loop critical damping is at 0.15 s of anticipation; the fuel rate limits and the torquemeter's own
lag move the best value, which was found by measurement (section 10.6).

- **Both ways.** A falling torque is anticipated like a rising one. Anticipating the rise only
  would take fuel off for a torque already coming back (the undershoot after a pull), and it would
  turn torquemeter noise into a bias: half of the noise would count and the engine would be held
  under its limit by it.
- **Noise.** The filter is designed for the torquemeter assumed for the unit: 0.3 % 1 sigma of
  white noise at the frame rate, 0.1 % resolution, 20 ms lag (section 7.2,
  [assumed-data.md](assumed-data.md)). The torque the loop acts on then carries 0.5 % 1 sigma,
  against 0.3 % on the reading, with no bias (unit test `ECU torque topping`). One stage on the
  rate alone left 6 %/s of noise on it; two stages of 50 ms were too slow for the pull.
- **No usable reading.** Without a usable torque reading (own and partner's) there is no torque
  loop, the rate is 0 and the stages start again on the first usable reading. A step of the
  reading (a change of the torquemeter in use) passes the two stages; what it can do to the fuel
  is bounded by the fuel rate limits (`ECU_WF_ACC`, `ECU_WF_DEC`) as before.
- **The channel in standby** runs the same filter on its own reading, so that a change-over finds
  the stages current.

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
  the switch's own contact closes the shut-off valve at OFF after the hold time of the valve's
  solenoid (`WORLD_SOV_HOLD_MS`, 100 ms, assumed): without that hold the hard-wired path shut the
  engine down in the transit (found by the scenario `engine switch: FLY to IDLE through neither
  contact` when the units took the authority).

### 7.2 Sensors and lever

N1, N2, TOT and torque: each channel has its own element of each sensor. A reading is used when it
is in range, its converter has made a new conversion within `ECU_SENS_STALE_FRAMES` (20 ms) and no
wire break is reported; it is good again after `ECU_SENS_OK_FRAMES` (100 ms) of good readings.
Otherwise the partner's reading over the cross-channel link is used, and if neither is usable the
function that needs it is left out (N1 and N2: the channel is not healthy). The collective lever
sensor is checked the same way and used only in AUTONOMOUS.

**What the simulator gives each channel** (`sim/ecu_host.c`). Until pull request 3 every reading
of a unit was the model's value itself, with no lag and no noise, while the lanes' sensors had
their error models. A loop tuned on such a reading proves little, so the **torque** reading now
has an error model: a first-order lag of 20 ms (`ECUH_TQ_TAU_MS`: torquemeter and input filter),
then the white noise and the resolution of the torquemeter channel of the sensor error models
(0.3 % 1 sigma, 0.1 %), each channel with its own random stream, at the noise level set in the
simulator (nominal by default; high: 0.75 %; off: the torque itself). All of it is assumed
([assumed-data.md](assumed-data.md)): the engine supplier's to confirm. What it changed in the
suite is in section 10.6. **N1, N2, TOT and the lever are still ideal** in the unit's inputs
(gap G18 of the safety verification matrix): the N1 and TOT topping loops and the N2 governor
have not been shown on readings with errors.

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
metering unit passes the metering to a hydromechanical governor (HLR-ECU-016): a flyweight
governor on N2 that, from the last metered flow, adds fuel in proportion to the underspeed
(`WORLD_FMU_REV_GAIN`, 0.03 of the flow range per 1 % of N2: droop), never below
`WORLD_FMU_REV_WF_MIN`. No start, no limits, no OEI rating; the engine switch at OFF still closes
the shut-off valve.

**Idle stop.** With the engine switch at IDLE the governor holds the last metered flow and only
reduces it on an N2 overspeed: it never adds fuel. Without it the pre-flight test at ground idle
would run the rotor up toward 100 %. In flight on the reversion, IDLE therefore does not bring the
engine to idle: it keeps its flow and stops governing the underspeed; OFF stops it. **Assumed, and
the engine supplier's to confirm** ([assumed-data.md](assumed-data.md)).

To make the reversion a defined function and not a latent one (event FMU of
[FTA.md](../safety/FTA.md)):

- **Requirement** HLR-ECU-016: what it must hold (rotor 94 to 110 % through a landing from the
  cruise, a descent and the hover on the backup unit with both engines on reversion; measured in
  section 10).
- **Indication**: a position switch on the transfer valve, on one line to both channels, to the
  engine interface unit (engine data 3) and to the ENG n FUEL REV lamp: caution
  **ENG 1 FUEL REV** / **ENG 2 FUEL REV** (section 8.1).
- **Pre-flight test** (HLR-ECU-017, `ecu_rev.c`): at every start, **on the ground only**, the
  channel in control removes its coil current for 3 s.

### 8.0 The pre-flight test

| | |
| --- | --- |
| Conditions, all of them, to begin and to continue | the channel in control and healthy, its partner healthy, the cross-channel link fresh, its own N1 and lever sensors usable; the engine in IDLE and the switch (debounced) at IDLE; its own weight-on-wheels contact **and** the ground state in use on the ground; the collective lever below 5 % (`ECU_REV_LEVER_MAX`) |
| Begins | 10 s (`ECU_REV_WAIT_FRAMES`) after ground idle, and 10 s after an aborted test |
| Does | removes the coil current for 3 s (`ECU_REV_OPEN_FRAMES`); the shut-off valve stays open, the channel stays in control and healthy (no change-over); its fuel demand follows the metering valve, so the fuel does not step when it drives again |
| Passes | the transfer valve reports the reversion within 0.5 s (`ECU_REV_SW_FRAMES`) and through the 3 s, N1 stays above 60 % (`ECU_REV_N1_FLOOR`), and the valve reports "normal" within 0.5 s of the channel driving again. Recorded with the N1 dip (`ECU_FLT_REV_PASS`, detail in 0.01 %) |
| **Aborts, coil current restored in the same frame** | the switch leaves IDLE, a fault of the unit appears, the weight comes off the wheels, the lever is raised. The test stays due; no alert; recorded (`ECU_FLT_REV_ABORT`, the cause) |
| **Fails, coil current restored in the same frame** | N1 below the floor; no report of the reversion (the line that lights the lamp: the test is the only check that path gets); the valve does not come back. Latched until a test passes or a power cycle; `ECU_FLT_REV_TEST` with the cause; caution **ENG n REV FAIL**, no-go |
| While it runs | the channel sets its TEST discrete and reports "test running": the ENG n FUEL REV lamp lights for the 3 s, **without** MASTER CAUTION, aural or CAS line (section 8.1) |

**Not tested.** The test of a start is due from the moment the engine leaves OFF. A crew that
selects FLY within 13 s of ground idle skips it: the unit counts the start (starts in a row
without a passed test, `ECU_FLT_REV_SKIP`, for maintenance; HLR-ECU-021) and, while no test has
passed since the unit's power-up, the lanes show the advisory **ENG n REV UNTESTED** on the
ground ("return to IDLE for 15 s to test, or accept"). Decided by the project lead: a test
skipped without a word would make the reversion latent again. The count is lost at a power cycle
(no non-volatile store is modelled).

The standby channel holds the same test state (passed, failed, due, count) through the
cross-channel frame, so a change-over does not lose it. The exposure of a reversion that does not
take over drops from the 50 h of the FTA to one flight.

### 8.1 How the engine alerts reach the crew, with and without the lanes

Agreed with the project lead (2026-12-03). The crew alerting system is in the lanes (P2), so each
alert has a second path that needs no lane: the **engine annunciator**, two lamps per engine and a
hard-wired OR into MASTER CAUTION, no software (HLR-ECU-020).

| Alert | Raised by (lanes alive) | Without the lanes | Inhibit |
| --- | --- | --- | --- |
| **ENG n FUEL REV** (caution, aural) | the lanes, after 50 ms, from the transfer valve switch (engine interface unit, or a channel's status 2); with the engine interface unit's data not valid, from 0.5 s of silence of both channels with the engine running (HLR-FCS-402) | the same switch lights the **ENG n FUEL REV lamp** and MASTER CAUTION | during the pre-flight test only: see below |
| **ENG n REV FAIL** (caution, ground) | the lanes, from status 2 of either channel (HLR-FCS-403) | the unit's caution discrete lights the **ENG n ECU lamp** and MASTER CAUTION | in flight (the test is ground only) |
| **ENG n ECU** (caution) | the lanes: for 1 s a channel not healthy or not heard, or the channel in control hearing no lane while the lanes hear it (HLR-FCS-404) | the unit's caution discrete, for a lost channel only, lights the **ENG n ECU lamp** and MASTER CAUTION | "no lane heard" is folded into BACKUP FCS: not shown while BACKUP FCS is on (the cause is already announced); "one channel lost" always shows |
| **ENG n REV UNTESTED** (advisory: no aural, no master lamp) | the lanes, on the ground: the switch at FLY, the engine running, no test passed since the unit's power-up, for 0.5 s (HLR-FCS-405) | none: an advisory | in flight; cleared by a passed test |

**The lamp during the test.** The test really moves the valve, so the lamp lights for 3 s at
every start: it shows the crew that the test ran. It raises no caution because:

- the lanes do not count the valve's report while a channel reports "test running", **on the
  ground**, for **at most 4 s** (`FCP_ECU_TEST_HOLD`: 3 s + 0.5 s for the valve + 0.5 s);
- the annunciator does not let the lamp light MASTER CAUTION while a channel holds its TEST
  discrete, on the ground, for at most 4 s (its own timer, `ECUH_TEST_HOLD_MS`).

A valve still on the reversion governor when the test ends, a report without "test running", or a
test reported for longer than 4 s raises the full caution at once (tested: `revheld`, and both
channels lost in flight).

**Caution discrete** (HLR-ECU-018): each channel drives a discrete to the engine annunciator,
diode-ORed between the two channels of a unit, lit while its partner is not healthy (200 ms) or
the reversion test has failed; never for "no lane heard". With the lanes lost, one lamp per
engine therefore covers the lost channel and the failed test.

The scenario `engine control units: alerts with the lanes alive and silent` shows each path: with
the three lanes halted, a channel lost lights the ENG 1 ECU lamp and MASTER CAUTION, both lost
light the ENG 1 FUEL REV lamp; "no lane heard" lights nothing.

## 9 Common modes and what remains

| Common mode | Effect | Answer |
| --- | --- | --- |
| An error in the lanes' software | lanes silent or wrong | silent: AUTONOMOUS; wrong: outvoted (median), and a wrong reference is limited to 95..105 % NR |
| An error common to the four ECU channels | both engines | the reversion governor of each FMU (no software), tested at every start |
| Loss of the aircraft's electrical power | - | the units run on their alternators once the engines run |
| A lever sensor wrong in AUTONOMOUS | anticipation wrong | the governor corrects; anticipation only scales the feedforward |
| Cross-engine link lost | no sharing, OEI by droop | section 7.3 |

What remains (safety documents updated with pull request 2): the reversion's own failure is found
at each start (event FMU: one flight of exposure instead of 50 h; G5 narrowed), unless the crew
skips the test, which the advisory shows; the common software error of the four channels is a
basic event of the FTA (CM-ECU, level A), answered by the reversion.

## 10 What was measured

On the simulator. Rotor speed is NR in percent. Sections 10.1 to 10.3 are pull request 1 (the
lanes drove by default, the units with `ecu authority on`); section 10.4 is pull request 2 (the
units drive by default; `ecu authority off` gives the "before").

### 10.1 Shadow, rotor speed, channels (pull request 1)

**Shadow** (`engine control units: shadow beside the lanes, ground start, hover, cruise`; since pull request 2 with `ecu authority off`). The lanes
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

### 10.4 The units in control (pull request 2)

All engine scenarios, the backup landings and the full suites pass with the units driving. Three
things had to change in the unit and the lanes to get there; each is a finding:

| Found by | What happened | Change |
| --- | --- | --- |
| `engine switch: FLY to IDLE through neither contact` | the hard-wired shut-off closed the valve in the 5 ms transit of the switch | the hold time of the valve's solenoid on that path (100 ms, assumed). Switch at OFF to valve shut: **100.0 ms** (97.5 ms with the lanes): the unit's debounce and the hold run side by side, not one after the other |
| `engine blow-out in a hover: automatic relight` | a relit engine took 8 s to pick up load (10.7 m lost): its governor reference ramped from its own N2 (70 %) at the run-up rate | while its own torque is below 10 % the unit governs on the rotor speed (the other engine's N2), as P1 did with the voted NR (section 5) |
| the same, `blow-out in a low hover`, and `hot and high: lever through the soft stop and back` | 6.1 m lost against 4.0 m, lowest height from 10 m 5.5 m against 7.4 m; after an overpull with all engines the torque dipped to 43 % against 55 %. The unit holds an engine closer to its torque limit than P1 did (all engines: 0.5 % short against 2.9 %; one inoperative: 127.8 % on average against 126 % for a limit of 128 %). The lanes' collective limit, tuned with P1, then saw no torque margin and held the collective back | with the units in control the collective limit takes the torque margin plus the difference of the two (`GUI_TQ_LANE_TOP_MARGIN` 2.9 % less `GUI_TQ_UNIT_TOP_MARGIN` 0.5 %): it works again at the point it was tuned for (HLR-FCS-406). One rule whatever the number of engines; decided by the project lead |
| the six `long flight at ... noise` cases (no fault may be logged) | a start of the simulator in flight powers the four channels up at that instant: for their 100 ms of self-test no coil was energised, the metering units reverted and the lanes, already running in that start, logged ENG n FUEL REV | an artefact of the start, not of the aircraft: after a start of the simulator with an engine running its metering unit holds its flow for at most `ECUH_START_GRACE_MS` (300 ms) while its unit comes up. A real power-up of both channels in flight does revert, and is announced |
| `buses: nominal frames decoded, no false alarm` | each lane counted 8 "CAN node invalid" bus faults at such a start: a channel in its 100 ms self-test sends its status with "valid" clear, and the lanes' bus layer took that for a fault of the bus | a channel that reports itself not valid is a state of the unit (ENG n ECU after 1 s), not a bus fault: the lanes read the units' status without logging one |
| `BIT: initiated BIT failures and abort` | the case forced "an engine leaves OFF" by writing the lanes' own engine state, which the lanes no longer publish | the case writes the unit's engine state; its assertion is unchanged |
| `hot and high: density altitude, power and TOT` | at 40 deg C and 2500 m the case asked for more than 2.0 m lost in 4 s; with the units 0.8 m. The units hold the N1 limit (100.0 %); P1 stopped 0.3 % short (99.7 %) and lost 5.5 m | the case now asserts what it is for: the engines on the N1 limit (within 0.5 %) and not over it, TOT and torque below theirs, and the aircraft still going down after 10 s (figures below). How fast it sinks depends on where the rotor sits against the 98 % droop limit of the collective: 0.2 % of N1 moves it from 0.8 m to 13.9 m in 4 s |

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

**Rotor speed and heights with the collective limit calibrated for the units** (HLR-FCS-406).
"Before": the lanes governing (pull request 1). "After": the units governing.

| Case | Before | After |
| --- | --- | --- |
| Ground start to FLY: rotor peak; torque peak; TOT peak | 101.98; 40.5 %; 699 C | 101.95; 38.2 %; 699 C |
| Governed on the ground after the start, 10 s | 99.95 to 100.11 | 99.96 to 100.08 |
| Engine 1 out in the cruise, 18 s | 97.72 to 100.83, 0.3 m lost | 97.72 to 100.81, 0.3 m lost |
| Engine 1 blow-out (0.2 s) in the hover at 30 m, relight, 15 s | 96.92 to 102.26, **4.0 m** lost | 96.94 to 102.41, **3.3 m** lost |
| The same at 10 m, 20 s | 97.18 to 102.26, lowest height **7.4 m** | 97.21 to 102.40, lowest height **8.0 m** |
| Backup landing from the hover (three lanes halt) | 99.7 to 106.9 (reversion) | 98.3 to 101.7 |
| Backup landing from the approach (three lanes halt) | 96.1 to 103.4 (reversion) | 98.4 to 101.7 |
| Backup landing from the cruise (guarded switch, lanes alive) | 97.8 to 102.0 | 97.8 to 101.9 |
| Backup landing from the cruise, three lanes halted | - | 97.4 to 101.7 |
| Lever through the soft stop for 8 s and back, 30 deg C, 2000 m, all engines: lowest torque after; lowest collective; height at the return; height lost; rotor from 5 s on | 55 %; 0.52; 80.1 m; 0.0 m; 99.9 to 100.3 | 54 %; 0.53; 82.9 m; 0.0 m; 99.9 to 100.3 |
| Pull through the soft stop, hot and high preset: lowest rotor speed, 0.5 s pull; 3.5 s pull | 99.5; 96.0 | 99.5; 95.3 |
| 40 deg C, 2500 m, beyond the hover ceiling: height lost in 4 s; N1 | 5.5 m; 99.7 % | 13.9 m; 99.8 %. In 10 s: 32.9 m, going down at 3.4 m/s, rotor 97.8 % (with the N1 loop on the limit itself, before section 10.5: 0.8 m; 100.0 %; 5.1 m in 10 s) |

**Considered and not kept.** Two other collective limits were measured with the units governing.
The figures are kept for a later handling review.

| Case | Lanes governing | Units, limit as it was (torque margin) | Units, rotor speed only | Units, margin + 2.4 % (kept) |
| --- | --- | --- | --- | --- |
| Blow-out in the hover at 30 m: height lost | 4.0 m | 6.1 m | 3.3 m | 3.3 m |
| The same at 10 m: lowest height | 7.4 m | about 5.5 m | 8.0 m | 8.0 m |
| Lever through the soft stop and back: lowest torque (the scenario asks 45 %) | 55 % | **43 %**; rotor 100.3 % at the return, 101.6 % after | 57 %; rotor 98.7 % at the return, 100.5 % after | 54 % |
| Pull through the soft stop, 0.5 s: lowest rotor speed; height lost after | 99.5 %; none | 99.5 %; none | **94.4 %, 7.6 s to settle; 21.7 m** | 99.5 %; none |
| The same, 3.5 s | 96.0 % | 98.4 % | 92.5 % | 95.3 % |

- *The limit as it was*: no rotor droop in an overpull is its merit; it holds the collective at
  the limit, costs 2 m after an engine failure in the hover and misses the scenario's 45 %.
- *Rotor speed only* (the torque margin not used while a unit limits the torque; the torque only
  as a backstop 3 % over its limit): right in principle, one limiter of the torque instead of
  two, and the best after an engine failure. But **the rotor speed term of the collective limit
  (`GUI_NR_DROOP` 98 %, `GUI_K_NR_COLL`) is too weak to hold the rotor by itself**: after a 0.5 s
  pull the rotor fell to 94.4 % and the aircraft lost 21.7 m. Its gain was lowered earlier after
  an engine failure finding. **Open handling item**: a collective limit on the rotor speed that
  can stand alone, after which the torque margin term and this calibration can go.

**Both units lost as well: the reversion governors** (HLR-ECU-016; `backup: landings with both
engine control units lost`). The three lanes halted and the four channels halted, the backup unit
flying, both FUEL REV lamps and MASTER CAUTION lit by the annunciator:

| Landing | Rotor | Limit |
| --- | --- | --- |
| From the hover | 99.7 to 106.9 | 94 to 110 |
| From the cruise | 96.6 to 104.1 | 94 to 110 |
| From the approach | 96.3 to 103.5 | 94 to 110 |

In the hover with both units lost and the lanes silent: 99.92 to 100.07 %; ENG 1 then set to IDLE
on the reversion: its flow held (not raised), engine 2 holds the rotor, 100.01 to 100.02 %; OFF
shuts it down.

**Pre-flight reversion test** (`pre-flight reversion test, lamp without caution`): both units test
10 s after ground idle. Lamp lit 3.00 s per engine, MASTER CAUTION never, no CAS line. **N1 dip:
0.00 % (ENG 1) and 0.11 % (ENG 2)**, N1 between 69.89 and 70.28 %; no fuel step at the end. The
model's reversion holds the idle flow exactly, so the dip says little about a real unit: it is
recorded at every test for trend. Failures (`reversion test failures`):

| Injected | Result |
| --- | --- |
| Transfer valve stuck (`revstuck`) | N1 fell to 57.5 %: coil current back at the 60 % floor, the engine stayed in IDLE and recovered to 70 %; ENG 1 REV FAIL, ENG 1 ECU lamp |
| Lamp line open (`revline`) | no report after 0.5 s: failed, the lamp never lit; ENG 1 REV FAIL |
| Valve stays on reversion (`revheld`) | failed 0.5 s after the test; hold-off ended at 3.50 s: ENG 1 FUEL REV with MASTER CAUTION, and ENG 1 REV FAIL |

**Alerts** (`alerts with the lanes alive and silent`, `ENG n ECU folded into BACKUP FCS`): a
channel halted: the unit's lamp after 0.2 s, ENG 1 ECU in the three lanes after 1.0 to 1.3 s;
both halted: ENG 1 FUEL REV within 0.2 s; a unit that hears no lane: ENG 2 ECU after 1.0 to 1.4 s,
no lamp, and not while BACKUP FCS is on. FLY selected before the test: ENG n REV UNTESTED on the
ground, no master lamp, cleared after 15 s at IDLE.

### 10.5 Engine limits with the units in control: the exceedance survey

*The figures of this section are those of pull request 2: the plain topping loop on an ideal
torque reading, the guard at 8 %, two cases with bounds of their own. Section 10.6 gives what the
same loop does on the torquemeter now modelled, and the figures after pull request 3 (anticipation,
guard 5.5 %, one case with its own bound).*

Because the units hold the engines closer to their limits than the lanes' own engine control
did, every test case is now watched (HLR-ECU-022, `tests/mon_watch.c`): while an engine delivers
power the simulator records the largest torque, N1 and TOT above the active limit, the longest
time above it, and the longest time above the limit + 2 % of torque. The active limit is the
take-off (AEO) limit, and the 30 s OEI limit **from the moment the other engine stops delivering
power**, not from the unit's OEI state: the detection takes about 0.3 s, during which the
remaining engine already carries the load (measured against the AEO limit that moment shows
+31 % in every engine failure, which says nothing about the limiting).

**What is required, and what is only guarded.** No transient torque rating of these engines or of
the transmission is in the project's data; the engine supplier is to give one
([assumed-data.md](assumed-data.md)). The requirement is the project's own definition of an
exceedance: the torque does not stay above its limit + 2 % for 0.5 s. The peak is guarded at
8 % over the limit, which is what the aircraft does today with either engine control, so that it
does not grow unseen. A case fails if it breaks either.

**Result over the whole suite (198 cases), the units in control:**

- N1: held 0.2 % under its limit in the steady state (`ECU_N1_TOP_MARGIN`; on the limit itself
  the unit rode it between 99.92 and 100.03 %). Above the limit in 6 cases, each time at a start of the simulator in the air at or near the hover
  ceiling: at most +1.36 % (+1.59 % with the lanes' own engine control), for at most 0.75 s. In
  one of them (`hot and high: density altitude, power and TOT`, +0.11 % for 0.75 s) the lanes log
  their N1 exceedance fault; they log it with their own engine control too (+0.11 %, 0.76 s).
- TOT: never above its limit.
- Torque: no case stays above the limit + 2 % for 0.5 s except the injected runaway below. Every
  case beyond +3 % (peak over the limit, time above the limit + 2 %):

| Case | Engine control units | Lanes' own engine control (develop) |
| --- | --- | --- |
| `monitors: common runaway from 0.05 to 2 per second in cruise, hover and approach` | +20.6 %, 0.53 s, overtorque fault logged | +23.5 %, 0.58 s, overtorque fault logged |
| `raw faults detected: pitot-static` | +11.1 %, 0.37 s | +12.4 %, 0.39 s |
| `tactile cue: soft stop at the N1 limit in a hot and high climb` | +6.7 %, 0.27 s | +7.6 %, 0.30 s |
| `height above ground at Seattle-Tacoma (132 m), above the radar range` | +6.1 %, 0.26 s | never above the limit |
| `terrain: a route below its minimum is refused; at its minimum it is flown over the ridge` | +5.0 %, 0.23 s | +5.2 %, 0.23 s |
| `backup: runaway command of three lanes in the cruise, recovery by reaction time` | +3.2 %, 0.16 s | +2.5 %, 0.13 s |
| `tail rotor drive monitor: no trip in gusts, pedal steps, engine failures, slow tail servo` | +3.1 %, 0.14 s | +2.5 %, 0.10 s |

- The other 191 cases: at most +1.8 %. Longest time above the limit itself: 2.7 s at +0.09 %.
- The lanes logged a torque exceedance fault in one case only, the injected runaway, which logs
  it with the lanes' own engine control too.

**The two cases that inject a failure** are marked in the suite with their own bounds, a little
above today's figures, so that a regression still fails:

- `monitors: common runaway from 0.05 to 2 per second`: a runaway of the three lanes' commands
  raises the collective itself; no engine control can hold the torque through it. Bounded at
  +22 % and 0.6 s. The consequence is recorded in the FHA (SFC-04): the lanes log the overtorque,
  an overtorque inspection after such an event.
- `raw faults detected: pitot-static`: the lever stepped to full travel in the cruise with the
  static ports blocked. Bounded at +12 % and 0.45 s. A finding on the flight control side, with
  either engine control; not fixed here (section 11, item 9).

### 10.6 Engine handling at the limits (pull request 3)

**The torque reading was ideal.** Every figure of sections 10.4 and 10.5 was measured with the
units reading the model's torque itself. With the torquemeter of section 7.2 (20 ms lag, 0.3 %
1 sigma of noise, 0.1 % resolution) the plain topping loop of pull request 2 does not meet its own
bounds: +8.5 % in the hot and high climb (guard 8 %) and +13.6 % in the full-lever step with the
static ports blocked (its own bound 12 %). The anticipation of section 5.1 (HLR-ECU-023) meets
them on that torquemeter. Torque over the limit, the largest of each case:

| Case | Plain loop, ideal reading (pull request 2) | Plain loop, torquemeter | Anticipation, torquemeter (this pull request) |
| --- | --- | --- | --- |
| `tactile cue: soft stop at the N1 limit in a hot and high climb` | +6.68 %, 0.27 s above the band | **+8.50 %**, 0.32 s | +0.02 % |
| `height above ground at Seattle-Tacoma (132 m), above the radar range` | +6.13 %, 0.26 s (the lanes' own engine control: never above the limit) | +7.91 %, 0.30 s | never above the limit |
| `terrain: a route below its minimum is refused; at its minimum it is flown over the ridge` | +5.04 %, 0.23 s | +5.42 %, 0.24 s | +0.15 % |
| `raw faults detected: pitot-static` (full-lever step in the cruise) | +11.12 %, 0.37 s | **+13.64 %**, 0.42 s | +1.02 %, never above the band |
| `backup: runaway command of three lanes in the cruise, recovery by reaction time` | +3.22 %, 0.16 s | +4.46 %, 0.21 s | +0.07 % |
| `tail rotor drive monitor: no trip in gusts, pedal steps, engine failures, slow tail servo` | +3.15 %, 0.14 s | +3.91 %, 0.17 s | +0.31 % |
| `engine blow-out in a hover: automatic relight` | +1.10 % | +1.98 % | +0.26 % |
| `hot and high: pull through the soft stop and back, rotor speed settles` | +1.80 % | +2.04 % | +0.15 % |
| `hot and high: lever through the soft stop and back, no sink, at the hover ceiling too` | +1.77 % | +2.12 % | +0.26 % |
| `tactile cue: soft stop moves to the OEI limit` | +1.63 % | +2.04 % | never above the limit |

After an engine failure in the hover the remaining engine comes up to its 30 s limit as fast as
before. `engine control units: rotor speed with the lanes and with the units`, engine 1 blow-out:

| | Lanes governing | Units, plain loop, ideal reading | Units, plain loop, torquemeter | Units, anticipation, torquemeter |
| --- | --- | --- | --- | --- |
| At 30 m: height lost (asserted: at most 4.0 m) | 3.87 m | 3.32 m | 3.45 m | 3.32 m |
| At 10 m: lowest height (asserted: at least 7.4 m) | 7.51 m | 7.95 m | 7.92 m | 7.90 m |

**What the torquemeter alone moved** (the same with the plain loop and with the anticipation; no
assertion fails): `hot and high: lever through the soft stop and back`, 30 deg C and 2000 m: back
in the detent at 82.5 m instead of 82.9 m; at the hover ceiling at 58.5 m instead of 60.0 m,
rotor from 5 s on 98.8 instead of 99.0 %. `hot and high: density altitude, power and TOT`: 13.8 m
lost in 4 s instead of 13.9 m. Rotor speed governing: after the ground start 99.95 to 100.11 %
instead of 99.96 to 100.08 % (peak 101.96 instead of 101.95 %); engine 1 out in the cruise 97.73
to 100.81 % instead of 97.72 to 100.81 %.

**How the two values were found** (the hot and high climb and the Seattle case, torquemeter as
assumed):

| Filter stages, anticipation | Torque over the limit | Engine failure at 30 m, 10 m | Note |
| --- | --- | --- | --- |
| 2 x 50 ms, none | +9.1 %, +8.5 % | 3.79 m, 7.81 m | the filter by itself costs height: the rate lags the pull |
| 2 x 50 ms, 0.09 s | +2.6 %, +2.7 % | 3.62 m, 7.74 m | too slow |
| 2 x 25 ms, 0.08 s | +1.6 %, +1.7 % | 3.30 m, 7.94 m | |
| 2 x 25 ms, 0.104 s | +0.1 %, +0.2 % | 3.31 m, 7.92 m | |
| **2 x 25 ms, 0.112 s** | **+0.02 %, none** | **3.32 m, 7.90 m** | kept |
| 2 x 25 ms, 0.12 s | none | 3.33 m, 7.89 m | |
| 2 x 25 ms, 0.136 s | none | 3.37 m, 7.88 m | 0.5 s into a full pull the torque is still more than 1 % under the limit |

**Sensitivity** (13 cases each; torque over the limit, engine failure at 30 m and 10 m):

| Variation | Fast pulls (climb, Seattle, terrain) | Full-lever step in the cruise | Engine failure | What does not hold |
| --- | --- | --- | --- | --- |
| As designed | +0.02 %, none, +0.15 % | +1.02 % | 3.32 m, 7.90 m | - |
| Anticipation +25 % (0.14 s) | none, none, +0.11 % | +0.11 % | 3.37 m, 7.87 m | the 0.5 s pull of the hot and high case stops more than 1 % under the limit: its check "the pull reached the torque limit" fails |
| Anticipation -25 % (0.084 s) | +1.36 %, +1.45 %, +1.72 % | +3.84 %, 0.17 s above the band | 3.30 m, 7.94 m | the torque passes the limit; the 0.5 s pull is caught by the collective limit again (below) |
| Torquemeter noise high (0.75 %) | none, +0.32 %, +0.14 % | +1.81 % | 3.47 m, 7.77 m | - |
| Torquemeter lag 50 ms | +2.26 %, +2.47 %, +2.58 % | **+4.78 %, 0.21 s above the band** | 3.40 m, 7.92 m | above the band, for less than its 0.5 s: the worst case found; it sets the guard |
| Filter stages 15 ms | none, none, +0.06 % | +0.89 % | 3.44 m, 7.88 m | - |
| Filter stages 40 ms | +0.65 %, +0.78 %, +0.73 % | +1.76 % | 3.41 m, 7.82 m | - |
| Ideal torque reading | none, none, +0.05 % | +0.02 % | 3.30 m, 7.94 m | - |

The window of the anticipation is narrow on both sides: under 0.104 s the torque passes the
limit, from 0.136 s on a 0.5 s pull has not reached it. That is not a property of the unit. A
0.5 s pull ends just as the torque arrives at the limit, and what the aircraft does after the
release depends on the lanes' collective limit having caught or not (next paragraph).

**The guard.** `ECU_TQ_TRANS_PEAK` goes from 8 % to **5.5 %**: the worst credible case of the
table above (the full-lever step with a torquemeter lag of 50 ms, +4.78 %) plus 0.7 %. As
designed no case of the suite passes +1.2 %. `raw faults detected: pitot-static` no longer
carries a bound of its own. `monitors: common runaway` keeps one: there the three lanes' commands
raise the collective themselves.

**Gap G17: the lever step, not the air data** (`engine control units: full-lever step in the
cruise, alone and with the static ports blocked`). The three runs apart, plain loop on the ideal
reading: the lever stepped to full travel alone +11.12 %, 0.37 s above the band; with the static
ports blocked the same to the second decimal; the static ports blocked with the lever in the
detent: never near the limit, and the collective does not move. The air data fault response is
not involved. What loads the engines is the heave law: a full lever is a vertical speed error
beyond its limit of 4 m/s, and its proportional term (0.06 per m/s) steps the collective by 0.24
in 25 ms. **The lanes' collective limit does not see it: it is off above 15 % of torque margin**
(`GUI_TQ_MARGIN_LIM`; 12.6 % with the calibration of HLR-FCS-406). In a hot and high hover the
margin is under that and the same lever gives a ramp of 0.16 per second instead. This dependency
is recorded here and in [control-law-design.md](control-law-design.md) section 5.8; the unit's
anticipation takes the step to +1 %, and nothing was changed in the lanes for it.

**The 0.5 s pull, and what the collective limit catches.** `hot and high: pull through the soft
stop and back` pulls the lever to the top for 0.5 s and for 3.5 s and lets it back into the
detent. With the plain loop the 0.5 s pull showed no sink at all after the release; with the
anticipation the aircraft dips 1.0 m below the height of the release and comes back (the case
allows 5 m). The same pulls in other air, torquemeter as assumed:

| Air | Plain loop: 0.5 s pull | Anticipation: 0.5 s pull | 3.5 s pull, lowest rotor speed (plain, anticipation) | "The pull reached the torque limit" |
| --- | --- | --- | --- | --- |
| 20 deg C, 2000 m | rotor 99.5 %, no sink | 99.3 %, dip 0.9 m | 95.4 %, 94.9 % | yes, both |
| 30 deg C, 2000 m (the case) | 99.5 %, no sink | 99.2 %, dip 1.0 m | 95.2 %, 94.8 % | yes, both |
| 35 deg C, 2000 m | 98.7 %, dip 1.0 m | the same | 95.0 %, 95.0 % | no, both: N1 limits first |
| 30 deg C, 2500 m | 98.5 %, dip 1.0 m | the same | 95.0 %, 95.0 % | no, both |
| 35 deg C, 2500 m | 97.8 %, dip 1.1 m | the same | 95.2 %, 95.2 % | no, both |

The dip is what the aircraft already did wherever N1 limits first. "No sink" existed only where
the torque passed its limit by more than 0.4 %: the collective limit works on the torque margin
plus 2.4 % (HLR-FCS-406) and lets the collective rise at 0.19 per second with the engines on
their limit, more than the 0.16 per second the heave law asks, so it catches only on an
overshoot. And the heave law gives the collective back, at the release, up to the last limit
that caught, which makes two outcomes of one pull. With the anticipation there is one. Both
causes are in the lanes and are the subject of section 11, item 7.

## 11 Delivery

**Pull request 1** (this note, the interface, the units in the simulator, the lanes still in
control): the design and [engine-bus.md](../icd/engine-bus.md); `apps/ecu` complete (control, modes,
channels, tracking); CAN-E in the lanes' HAL and the simulator's bus model; the lanes' supervision
message (HLR-FCS-400); `sim/ecu_host.c` with failures and the selection hardware; the units in
shadow by default, in control with `ecu authority on`; unit tests and the shadow and authority
scenarios; parameters, fault codes, requirements, robustness rows.

**Pull request 2** (authority and safety, delivered): the units in control by default; P1 of the
lanes as supervisor (section 4.1: the engine state for P0 and P2 from the units' status, the
exceedance monitors on the engine interface unit's data); the reversion of section 8 in the fuel
metering unit model with its transfer valve switch, the pre-flight test, the engine annunciator
and the four alerts of section 8.1 with their advice entries and aural clips (the advisory has
none); the tests with the lanes silent; all engine scenarios and the backup landings against the
new split with the figures of section 10.4; the collective limit calibrated for the units
(HLR-FCS-406); FHA SFC-31, FTA events FMU, ECU and CM-ECU, the software FHA open item 6, the
options note (G3 reduced), the verification matrix.

**Pull request 3** (engine handling at the limits, delivered): the anticipation of the torque
topping loop and its filter (section 5.1, HLR-ECU-023); the unit's torquemeter no longer ideal in
the simulator (section 7.2); the two causes of gap G17 apart; the guard of the suite at 5.5 %;
`LLR-ECU-CTL-015` and `-016` corrected (the governor of an engine entering FLY always starts from
the present fuel, `LLR-ECU-CTL-018`; "integrator at 0" was overwritten in the same frame, as in
the lanes' `LLR-FCS-ENG-032`); the figures of section 10.6.

**Left open** (the lanes' own engine law, the collective limit, and a supplier):

1. P1 still carries the old engine control law as its model of the engine (section 4.1), with
   its requirements (HLR-FCS-049 to 059, 155, 156) and its engine command message on CAN-B, which
   no fuel metering unit takes. Replace it by a state observer (running, delivering, failed from
   N1, the switch and the other engine) and retire the law, its parameters and the message.
2. The simulator's `ecu authority off` goes with it; the "before" figures are then history.
3. The engine annunciator lamps are in the simulator's state and events only: no lamp is drawn in
   the ground station or the image generator. With the lanes silent the crew of the simulator
   sees MASTER CAUTION and the event log.
4. The reversion governor, the transfer valve, the solenoid hold and the annunciator timer are
   assumed ([assumed-data.md](assumed-data.md)): the engine supplier's to confirm.
5. The count of starts without a reversion test is lost at a power cycle (no non-volatile store).
6. OEI training has no cockpit control (not approved); the function is in the units.
7. **The lanes' collective limit** (section 10.6, and
   [control-law-design.md](control-law-design.md) section 5.8). Three things found in pull
   request 3, none changed in it: it is off above 15 % of torque margin, so a full-lever step in
   the cruise reaches the rotor as a step; it works on the torque margin only, so it never catches
   where N1 or TOT limits first; and with the engines on their torque limit it catches only on an
   overshoot, which the units no longer make. Its rotor speed term cannot hold the rotor alone
   (section 10.4, "considered and not kept"; rotor down to 94.8 % in a 3.5 s pull through the
   soft stop). After the release of a short pull the heave law gives the collective back up to
   the last limit that caught: two outcomes of one pull before pull request 3, one now (a dip of
   1 m). What was measured toward a limit on the rotor speed margin is in the hand-off of pull
   request 3 and in the pull request's text.
8. Closed in pull request 3: the units' torque topping no longer passes the limit in a fast pull
   (HLR-ECU-023, section 10.6; gap G16). What remains of it: the torquemeter is assumed, and a
   lag of 50 ms instead of 20 ms brings back 2.3 to 4.8 %; the engine supplier is to give the
   torquemeter's data and a transient rating.
9. Closed in pull request 3: the full-lever step in the cruise was separated from the air data
   fault (gap G17): the step alone loads the engines, the fault adds nothing. The units hold it
   within 1 % of the limit; the lanes still pass the step (item 7).
10. **The unit's N1, N2, TOT and lever readings are ideal in the simulator** (section 7.2; gap
    G18). Only the torque reading has an error model. N2 matters most: it is what the unit
    governs the rotor on, and its governor has a rate term.
