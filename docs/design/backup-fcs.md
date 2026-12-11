# Backup control unit

This note covers the independent backup flight control of the simulated aircraft: a small
computer of its own that flies the helicopter when no primary lane can, or when the pilot
selects it. It protects against an error common to the three primary lanes, which run the same
software except for their control laws.

| Item | Code |
| --- | --- |
| Software of the unit: sensors, law, mixing, trim, engagement, fault records | `apps/backup/bcu.c`, `apps/backup/bcu.h` |
| Backup link frames | `apps/backup/bcu_link.c`, `apps/backup/bcu_link.h` |
| Parameters, fault codes | `params/bcu.ini`, `faults/bcu.ini` |
| The unit's computer in the simulator: power, own sensors, discretes, link, failures | `sim/bcu_host.c`, `sim/bcu_host.h`, `params/sim_bcu.ini` |
| Arbitration in the motor control electronics (MCE) | `sim/mce.c` (`backup_in`), `sim/actuator.c` |
| What the lanes do: stand down, alerts | `apps/fcs/src/fcs_act.c`, `fcs_p0_io.c`, `fcs_health.c` |
| Common fault of the three lanes (failure injection) | `sim/world.c` (`world_common_fault`), `sim/devices/dev_can.c` |
| Requirements | HLR-BCU-001 to HLR-BCU-012, HLR-FCS-279, HLR-FCS-280, HLR-HAL-082 |
| Engines without the lanes | the engine control units ([engine-control-units.md](engine-control-units.md)); behind them the reversion governors, assumed: `sim/world.c` (`engine_reversion`), `params/sim_world.ini` |
| Tests | `tests/unit/test_bcu.c`, `tests/unit/test_act.c` (`t_mce_backup`), `tests/scenarios/test_backup_scenarios.c` |

Demonstration project: the architecture follows published practice for fly-by-wire aircraft with
a dissimilar backup, but no part of it has been reviewed by an authority.

## 1 Why, and what "dissimilar" means here

The three lanes vote, so one wrong lane is outvoted. They cannot outvote an error they share.
The lanes' control laws are three different implementations, but that is <!--n:loc_laws sp-->1 335<!--/n--> of the <!--n:loc_lanes sp-->33 584<!--/n--> lines
each lane runs; the kernel, the HAL drivers, the voting, the modes, the mission functions and the
health monitoring are the same code three times.

The backup control unit (BCU) shares none of it:

| | Primary lane | Backup control unit |
| --- | --- | --- |
| Source | `kernel/`, `ports/`, `hal/`, `apps/fcs/` | `apps/backup/` only (plus the type names of `azos_types.h`) |
| Operating system | AZOS, four partitions, 160 Hz | none: one function called every 5 ms (200 Hz) |
| Arithmetic | float (lane A, C), Q16.16 (lane B) | 32-bit integers, Q15, divisions by constants only |
| Sensors | AHRS, air data, radar altimeter, GNSS, the lane's inceptor sensors | its own three rate gyros and four inceptor sensors |
| Law | modes, holds, envelope protection, three laws | one law: stick to servo with rate damping, fixed gains |
| Data from other computers | CCDL, votes | none; from the MCE only "is a lane driving you" and the ram position |
| Path to the actuators | CAN-A to its own MCE channel | the backup link to all twelve MCE channels |
| Power | DC BUS 1, DC BUS 2, essential bus | essential bus (with lane C) |
| Size | <!--n:loc_lanes sp-->33 584<!--/n--> lines (without the generated headers, <!--n:date-->2026-12-11<!--/n-->) | <!--n:loc_backup sp-->1 256<!--/n--> lines in four files |

The check that the unit shares no source is in the build: `apps/backup` includes only its own
headers and `azos/azos_types.h` (which brings the port's basic type names with it), and a unit
test reads its source files for any other include (`t_independent` in `tests/unit/test_bcu.c`).

What is **not** dissimilar: the processor type and the compiler (the simulator runs everything
on the host), the actuators and their MCE (the arbitration between lane and backup is in the
MCE: section 5), and the people who wrote both.

## 2 How it runs

**Its own computer, no AZOS partition.** A partition of the lanes' AZOS schedule would put the
backup behind the kernel it is meant to back up. The unit is a bare-metal cyclic executive: a
timer calls `bcu_step` every `BCU_FRAME_US` (5 ms), the function runs to its end and returns.
There is no task, no queue, no interrupt other than the timer, no dynamic memory, no recursion,
no floating point. A watchdog output is toggled once per frame.

In the simulator the unit's computer is `sim/bcu_host.c`: it calls `bcu_step` every eighth
simulator step (8 x 625 us), fills the unit's device registers (`bcu_io_t`) from its own sensor
models, carries its frames to and from the MCE model, and takes its power from the electrical
model (consumer `BACKUP UNIT` on the essential bus, 4 A assumed, 200 ms hold-up).

Each frame, in this order (HLR-BCU-002):

1. **Sensors.** Three rate gyros (50 counts per deg/s, +-640 deg/s) and four inceptor position
   sensors (30 000 counts at full travel), each with a sample counter.
2. **Backup link input.** One status frame from each of the twelve MCE channels.
3. **Engagement.**
4. **Law**, trim and servo mixing.
5. **Outputs.** One command frame to all MCE channels; discretes "engaged" and "fault".

## 3 The law

One law, no modes (HLR-BCU-004, HLR-BCU-005). With the inceptors normalised (lever 0 to 1, the
others -1 to 1) and the rates in rad/s:

```
collective   = lever                                                   + trim_c
longitudinal = 0.6 stick_lon + 0.5 q                                   + trim_lon
lateral      = 0.6 stick_lat - 0.3 p                                   + trim_lat
pedal        = 0.6 pedal     - 0.5 r - 0.6 (collective - 0.5)          + trim_ped

z0    = 0.6 (2 collective - 1)
FWD   = z0 - 0.4 longitudinal      LEFT = z0 + 0.4 lateral
RIGHT = z0 - 0.4 lateral           TAIL = pedal
```

The gains are those of the primary direct law (`CLAW_KDIR`, `CLAW_KQD`, `CLAW_KPD`, `CLAW_KRD`,
`CLAW_KPED_FF`), written again as integers in `params/bcu.ini` (`BCU_KS` 168/256 on counts,
`BCU_KQ` 1464, `BCU_KP` 878, `BCU_KR` 1464, `BCU_KFF` 154); nothing is included from the lanes.
There is no attitude, speed, height or heading hold, no envelope protection, no turn
coordination and no trim other than the one below. A failed gyro set (stale, out of range or
reporting a failure) takes the damping away and leaves the stick (HLR-BCU-003).

**Trim (HLR-BCU-010).** The normal law holds the swashplate and the tail rotor where the
inceptors alone would not put them (in the hover the lever is in its detent and the collective
is where the height hold wants it). While it stands by, the unit therefore computes the axes
that correspond to the **measured ram positions** (the inverse of the mixing) and lets each trim
follow the difference to its own law with a time constant of 2.56 s (`BCU_TRIM_DIV` 512 frames).
At the engagement the trims freeze: the servo commands start where the rams are, and the
inceptors move the servos from there. The follow-up is slow on purpose: a wrong primary command
of the last second is mostly not taken into the trim (after 1 s, 32 % of a step).

The price of the trim: the lever's travel is shifted by the collective trim (with a trim of
+0.1 the lever at its lower stop still gives 0.1 of collective).

## 4 Engagement

```
                  every actuator driven by a lane for 1 s
   STANDBY ------------------------------------------------> STANDBY, ARMED
      |                                                          |
      | guarded switch closed 20 ms                              | airborne, every actuator heard,
      |                                                          | none driven by a lane for 50 ms
      v                                                          v
   ENGAGED (by pilot) <-------- latched --------------------> ENGAGED (automatic)
      |
      | on the ground, switch open, BACKUP RESET held 0.5 s
      v
   STANDBY, not armed
```

- **Automatic (HLR-BCU-007).** The unit does not judge the lanes. It asks the MCE one question:
  is your lane driving you? A channel is driven while its lane's engage relay is closed and it
  receives fresh, intact commands; the lanes open their relays themselves when they are voted
  out, when they find themselves wrong, when they lose power, and their watchdogs do it when
  they halt. "No primary lane valid" is therefore seen as: no channel of any actuator driven.
  After 50 ms of that, airborne, with every actuator heard, the unit engages. It is armed only
  after it has seen every actuator driven for 1 s, so it never engages at power-up or on the
  ground before the lanes have engaged.
  "Driven" is the lane's presence at the channel, not the state of the power stage. A short on
  the battery bus pulls every bus down for 59 ms while it is cleared, and no power stage drives
  its coil meanwhile; the lanes ride through on their hold-up. In the first build the unit took
  that for the loss of the lanes and engaged (the electrical scenario "battery bus short" caught
  it). A channel now keeps saying "my lane drives me" through a low supply, and the unit does
  not engage (scenario "backup: power interrupts, essential bus lost, battery only").
- **By the pilot (HLR-BCU-008).** The guarded BACKUP FCS switch, closed for 20 ms. This is the
  only protection against three lanes that agree on a wrong command: nothing on board can tell
  that from a right one. The switch has two poles: one to the unit, one to every MCE channel
  (section 5). In the simulator: the **BACKUP FCS** button under its **GUARD** box on the FCS
  tab, the **B** key held 2 s, or Create [View] held 2 s on the controller (the hold stands for
  the guard); `bcu sw on`.
- **Latched (HLR-BCU-009).** Once engaged the unit stays engaged whatever the lanes do. Going
  back needs the aircraft on the ground (the unit's own weight-on-wheels discrete), the switch
  open and BACKUP RESET held 0.5 s (`bcu reset`), pressed after the engagement: a reset seen
  closed all the time since the engagement (held from the air through the touchdown, or stuck)
  does nothing, and closed for 5 s it is reported as BCU RESET STUCK (HLR-BCU-013). The unit then
  sends the reset flag for ten frames; the MCE channels leave backup mode and the lanes engage
  again as after any disengagement. A channel still in backup mode 200 ms after the reset flag is
  reported (BCU HANDBACK, HLR-BCU-015).
- **Through a restart (HLR-BCU-016).** The MCE channels keep backup mode latched while the unit
  restarts (IR-MCE-05), standing by until they hear engaged frames again. A unit that came back
  in standby would leave every actuator undriven. So, within 1 s of its start, a unit that finds
  every actuator in backup mode and none driven by a lane for 50 ms engages again, taking the
  rams where they are as its trims (BCU ENGAGE RESUME).

**Robustness of the inputs (HLR-BCU-013, HLR-BCU-014).** The weight-on-wheels discrete is taken
after 100 ms steady both ways. One bad gyro or inceptor sample is held (the last good one is
used) and reported only after 4 in a row; a gyro set is used again only after 200 ms without a
failure, and is given up after three failures until the unit is powered again; an inceptor step
of more than 0.1 of full travel in a frame is used one frame late, when the next sample confirms
it, and more than 8 held samples in 1 s are reported. Every report of the unit is confirmed
both ways (set after its persistence, cleared after 200 ms without the condition), so its fault
output, and the MCE's "backup available" behind it, do not chatter. The whole table, with the
reason for each value, is in [robustness.md](robustness.md) section 3.

## 5 Arbitration in the motor control electronics

The decision who drives an actuator is in the actuator's own electronics, not in the lanes
(which may be wrong) and not in the unit alone (which may be wrong too). The MCE firmware is
equipment software; here it is part of the simulator (`sim/mce.c`), and what it must do is
written as interface requirements:

| ID | Requirement on each MCE channel |
| --- | --- |
| IR-MCE-01 | Take a command frame of the backup link only with the right sync byte, CRC-8 and a new sequence number. The backup link is heard for 25 ms (`MCE_BACKUP_TIMEOUT`) after such a frame. |
| IR-MCE-02 | Enter backup mode only when the link is heard, the frame has the engage flag, and either the channel's own switch pole is closed, or the channel has not been engaged by its lane for 20 ms (`MCE_BACKUP_LANE_DELAY`) **and** no other channel of the actuator reports on the intra-actuator link that its lane drives it. |
| IR-MCE-03 | In backup mode follow the position command of the backup link; ignore the lane's commands and its reset; drop the latched lane-link findings (command timeout, command invalid); keep every hardware monitor. |
| IR-MCE-04 | In backup mode, stand by (power stage off, bypass) while the link is not heard or the frame has no engage flag. Do not go back to the lane. |
| IR-MCE-05 | Leave backup mode only on a frame with the reset flag and without the engage flag, or at a power cycle. |
| IR-MCE-06 | Send a status frame every cycle: identity, flags "driven by my lane", "in backup mode", "failed", "switch closed", and the ram position. Tell the lane in status 2 that the channel is in backup mode, and that the backup is available (link heard, the unit reports no fault, and it does not claim an actuator that a lane drives). |

What follows from IR-MCE-02:

- A unit that sends engaged frames by mistake (failure injection `fault bcu erroneous`: every
  servo hard over) moves nothing while any lane drives the actuator. The lanes see "backup not
  available" and raise **BACKUP FCS FAIL**.
- A switch pole shorted at the MCE does nothing without the unit's engage flag; a pole shorted
  at the unit makes the unit send engage flags that the channels do not follow. The unit
  compares its pole with what the channels report and raises `BCU_FLT_SWITCH` after 200 ms.
- With the switch closed the pilot overrides three healthy lanes. That is the intent.

**Backup link.** One command frame from the unit to all channels and one status frame from each
channel every 5 ms, on a point-to-multipoint serial link of its own (not CAN-A, not the CCDL);
layouts in [avionics-buses.md](../icd/avionics-buses.md) section 11.

## 6 What the lanes and the crew see

| Situation | Lanes | Crew |
| --- | --- | --- |
| Backup engaged, a lane alive | Each lane whose MCE channel reports backup mode opens its engage relay, keeps running, and raises `FLT_BACKUP_ACTIVE` (HLR-FCS-279) | Warning **BACKUP FCS**, MASTER WARNING, voice "backup flight control" |
| Backup engaged, no lane alive | - | The unit's own "engaged" discrete lights MASTER WARNING and the BACKUP FCS annunciator and starts the voice. The displays fed by the lanes are blank |
| Backup not available: unit off, halted, link lost, a sensor of the unit failed, or the unit claims actuators that lanes drive | `FLT_BACKUP_UNAVAIL` after 1 s (HLR-FCS-280) | Caution **BACKUP FCS FAIL**, MASTER CAUTION |
| Reset on the ground | Lanes re-engage, faults clear | Alerts go out |

In the simulator the primary flight display, the navigation display and the CAS list are drawn
from the lanes' telemetry. With all three lanes halted they show no data, and a pilot at the
ground station flies by the outside view (image generator or 3D view). A real aircraft has an
independent standby instrument; the simulator's standby shows the lanes' data and goes blank
with them (section 9).

## 7 Failure injection

| Command | What it does |
| --- | --- |
| `fault common halt` | All three lanes halt in the same step (their watchdogs then open the relays) |
| `fault common freeze` | All three lanes keep sending the servo commands of the moment the fault began. The frames are well formed, the lanes' wrap-around check passes, the lanes agree: no monitor trips except the slow SERVO TRACKING caution |
| `fault common ramp [rate]` | As freeze, and the forward servo command runs away at `rate` half strokes per second (default 0.05) |
| `fault common none` | Removes it (halted lanes restart) |
| `fault bcu halt` | The unit's processor halts |
| `fault bcu gyro` | Its gyro unit reports a failure |
| `fault bcu incept` | Its inceptor converter stops |
| `fault bcu erroneous` | It sends engaged frames with every servo hard over, whatever its software computes |
| `bcu sw on`, `bcu sw off`, `bcu reset` | The guarded switch and the reset button |

FAULTS tab: quick buttons **3 LANES HALT** and **3 LANES FROZEN**, cards "Common fault, 3 lanes"
and "Backup control unit". Scenarios `backup_halt_hover`, `backup_frozen_cruise`,
`backup_halt_approach`, `backup_runaway_cruise`, `backup_unit_fail` (category Backup).

## 8 Tests, pass criteria and what was measured

Unit tests (`tests/unit/test_bcu.c`, 14 cases): the link frames with every single bit error
refused; the law and the mixing against their real-number values, and the inverse of the mixing
over the whole travel; every sensor check; what is heard from the MCE; the automatic engagement
(armed, airborne, every actuator heard, 50 ms, latched); the guarded switch and the reset on the
ground; the trim (follows, 63 % after one time constant, frozen when engaged, no step); the
guarded-switch monitor; the fault records; glitching inputs (`t_glitches`: a gyro spike every
third frame held with no report, an intermittent gyro set given up after three failures,
inceptor spikes held and a real step taken one frame late, refused link frames every third frame
not reported); the discretes (`t_discretes`: weight-on-wheels bounce on the ground engages
nothing, a reset held from the air does nothing, a stuck reset is reported, a fresh press
resets, the hand-back read-back); the restart while engaged (`t_resume`); and that the unit's source includes nothing outside
`apps/backup` but the type names. `tests/unit/test_act.c` (`t_mce_backup`): IR-MCE-01 to 06 on
the actuator plant, among them a unit that claims the actuators for 1 s while the lanes drive
them (no channel follows, the rams stay within 0.01) and the same with one lane lost.

Scenario tests (`tests/scenarios/test_backup_scenarios.c`, 11 cases), all flown with the three
lanes, the unit, the MCE, the electrical system and the helicopter model together. Values in
brackets are what the tests measure today; the limit before them is what the test asserts.

**Engagement.** Watched for 2 s after the failure (or after the switch), inceptors not moved.
"Command step" is the largest difference between a servo command of the unit and the measured
ram position in the frame the unit engages.

| Flight phase, failure | Backup has the actuators after | Actuators not driven | Command step | Attitude | Heading | Body rate |
| --- | --- | --- | --- | --- | --- | --- |
| Limit, automatic engagement | 100 ms | 60 ms | 0.02 (0.03 in the descent) | 2 deg (1 deg in the hover) | 2 deg (hover) | 5 deg/s (3 in the hover) |
| Hover, three lanes halt | 70 ms | 48 ms | 0.0088 | 0.28 deg | 0.46 deg | 0.4 deg/s |
| Cruise, three lanes halt | 70 ms | 48 ms | 0.0083 | 0.14 deg | 0.45 deg | 0.7 deg/s |
| Approach, three lanes halt | 70 ms | 48 ms | 0.0102 | 0.67 deg | 0.08 deg | 0.4 deg/s |
| Limit, guarded switch | 50 ms | 10 ms | 0.02 (0.03 in the descent) | 2 deg | - | 5 deg/s |
| Hover, frozen command, switch after 1 s | 20 ms | 0 ms | 0.0052 | 0.38 deg | 0.52 deg | 0.5 deg/s |
| Cruise, frozen command, switch after 1 s | 20 ms | 0 ms | 0.0081 | 0.23 deg | 0.50 deg | 0.6 deg/s |
| Approach, frozen command, switch after 1 s | 20 ms | 0 ms | 0.0056 | 0.69 deg | 0.28 deg | 0.5 deg/s |
| Hover, healthy lanes, switch | 20 ms | 0 ms | 0.0025 | 0.27 deg | 0.48 deg | 0.4 deg/s |
| Hover, lane A halted, lanes B and C hard over and disconnect | 80 ms | 46 ms | 0.050 (the unit takes the rams back from where the hard-over had put them) | 1.22 deg | 0.71 deg | 2.2 deg/s |
| Hover, both main buses lost, then lane C halts (4 channels powered) | 70 ms | 48 ms | 0.0067 | 0.72 deg | 2.0 deg | 1.4 deg/s |

The 70 ms of the automatic engagement are: 25 ms until the MCE channels give up waiting for
their halted lanes, 50 ms of the unit's confirmation running from then, and one frame. In those
48 ms no channel holds the rams; the tail actuator drifts by 0.011 of its half stroke and comes
back.

**Landing on the backup.** A scripted pilot moves only the four inceptors. He looks every 50 ms,
acts on what he saw 0.25 s before, moves an inceptor no faster than 1.5 travels per second,
holds an attitude with the stick, a speed with the attitude, a rate of descent with the lever
and the heading with the pedals, and leads with the rates he sees. He is given the true
attitude, speed over the ground and height (section 9). He slows down and descends by height
bands, touches down, lowers the lever and switches the engines off.

| Case | Touchdown after | Rate of descent | Speed over the ground | Roll, pitch | Largest attitude on the way | Rotor speed | Inceptor travel |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Limit | - | 1.5 m/s | 1.5 m/s | 6 deg | 20 deg | 94 to 110 % | - |
| Hover, three lanes halt | 45 s | 0.17 m/s | 0.16 m/s | -3.1, 0.0 deg | 3.7 deg | 99.7 to 107.0 % | 0.6 |
| Cruise (40 m/s, 300 m), frozen command, switch after 3 s | 120 s | 0.19 m/s | 0.53 m/s | -3.1, -0.3 deg | 6.9 deg | 97.7 to 102.1 % | 3.7 |
| Approach (25 m/s, 137 m, 1.7 m/s down), three lanes halt | 77 s | 0.16 m/s | 0.53 m/s | -3.1, -0.3 deg | 4.8 deg | 96.1 to 103.4 % | 2.1 |
| Hover, healthy lanes, switch | 45 s | 0.19 m/s | 0.17 m/s | -3.0, 0.0 deg | 3.7 deg | 98.1 to 101.4 % | 0.5 |

(The hover attitude of this helicopter is 3 deg left wing low.) "Inceptor travel" is the sum of
the movements of the four inceptors, in full travels. From the cruise the stick ends 0.57 of its
travel aft of where it was: the trim is frozen at the cruise, and the stick alone brings the
aircraft to the hover; 0.43 of the travel is left.

**A wrong command that the lanes agree on.** Frozen command in the cruise: in 3 s without
control the attitude moves by 1.4 deg; nothing but the pilot notices. Runaway of the forward
servo command at 5 % of travel per second in the cruise:

| Backup selected after | Pitch and pitch rate at the switch | Largest attitude change afterwards | 15 s later |
| --- | --- | --- | --- |
| 1.0 s | 2.8 deg, 8.1 deg/s | 5.4 deg | back at the cruise attitude and 40 m/s |
| 1.5 s | 8.7 deg, 15.4 deg/s | 17.3 deg | the same |
| 2.0 s | 18.4 deg, 23.1 deg/s | 39.9 deg | roll 8.8 deg off; back at the cruise attitude 25 s after the switch |
| 2.5 s | 32.0 deg, 31.6 deg/s | 64.5 deg | recovered in the model |
| 3.0 s | 50.7 deg, 43.7 deg/s | 97.9 deg | recovered in the model |

The test asserts the recovery up to 2.0 s (15 s after the switch up to 1.5 s, 25 s at 2.0 s).
With the flight model mapped to the EC135 data ([flight-model-validation.md](flight-model-validation.md))
the aircraft pitches up faster than before (23 deg/s against 16.6 deg/s at 2.0 s), and the scripted
pilot overcontrols for about 10 s before he settles. Beyond 2.0 s the model survives and the
scripted pilot recovers, but a 65 or 98 deg upset is not a result to rely on. Near the ground there
is no such margin at all.

**Failures of the unit.** A unit that sends engaged hard-over frames for 3 s with healthy lanes:
no channel follows (ram movement 0.004, the hover's own), BACKUP FCS FAIL after 1 s. Unit halted,
its inceptor converter stopped, its gyros failed, the essential bus shorted: BACKUP FCS FAIL
within 1.5 s each time. A 100 ms interrupt of the essential bus: not noticed (200 ms hold-up);
a 1 s interrupt: the unit restarts and is armed again 1 s after its power is back. Reset on the
ground: the unit stands by and the three lanes are engaged again 0.5 s after BACKUP RESET; in
the air, or with the switch closed, nothing happens.

### How hard it is to fly

Stated plainly, from the scripted pilot (no human has flown it in this project):

- **It is a rate-damped helicopter and nothing more.** No attitude, height, heading, speed or
  position is held. With the inceptors untouched after the engagement the attitude stays within
  10 deg for more than a minute, in the hover and in the cruise (the trim leaves the aircraft
  where the lanes had it), but it drifts; the primary system holds the hover indefinitely.
- **Workload.** Landing from the hover takes 0.6 full travels of inceptor movement in calm air
  and 3.8 in 8 m/s of wind with turbulence 0.5 (touchdown at 0.27 m/s down, 0.12 m/s over the
  ground, attitude up to 6 deg). On the primary system the hover is held without any input.
- **Pilot delay.** With the pilot's delay raised from 0.25 s to 0.40 s and 0.60 s the landing is
  unchanged but the inceptor travel doubles (0.7, 1.2). At 0.80 s it is a pilot-induced
  oscillation: 19 deg of attitude on the way, a touchdown at 2.6 m/s over the ground with
  12 deg of roll. The margin to a slow or distracted pilot is real but not large.
- **Without the unit's gyros** (a second failure) the damping is gone. The scripted pilot still
  lands from the hover in calm air, with three times the inceptor travel (1.7). He can do so
  only because he leads with the rates he sees; without that lead he lost control within 15 s.
- **From the cruise** the pilot must slow down with the stick alone against a trim frozen at
  40 m/s, hold the heading with his feet through the change of torque, and bring the lever up
  as the speed goes: 120 s of continuous work on four inceptors.
- **Nothing protects the envelope**: torque, rotor speed, bank and descent rate are the pilot's.
- **Attitude reference.** In these tests the pilot is given the true attitude. With the lanes
  halted the simulator shows none (section 9): in cloud this landing is not demonstrated.

### Engines without the lanes

The engine control is a partition of the same three lanes (P1). When the lanes halt, nothing
governs the rotor. With the fuel flow simply held, the first landing test ended with the rotor at
125 % when the lever came down, and a landing from a descent was not possible at all (the held
flow is the descent's, less than the hover needs). The simulator's fuel metering units therefore
have a **reversion governor, assumed**: with no fuel demand from any lane, each unit adds fuel in
proportion to the underspeed of its power turbine from the last demand (0.03 of the demand range
per 1 % of speed: a mechanical governor with droop), and the engine switch at OFF closes the
fuel shut-off valve directly (`sim/world.c`, `engine_reversion`; `WORLD_FMU_REV_GAIN`,
`WORLD_FMU_REV_WF_MIN`). With it the rotor stays between 96 and 107 % through the landings
above. There is no start, no torque or temperature limit, and no one-engine-inoperative logic in
that state. No such unit is defined for this aircraft; it stood for the requirement that
**rotor speed governing must not be lost with the flight control lanes** (FHA open item 6).

**Since 2026-12-03** the engines no longer go with the lanes: each has its own engine control
unit, which governs alone when the lanes halt (rotor 97.4 to 101.7 % through the landings on the
backup). The governor described above is now the reversion behind those units, a defined and
tested function, used only when both channels of a unit are lost as well (rotor 96.3 to 106.9 %
then): [engine-control-units.md](engine-control-units.md) sections 8 and 10.4.


## 9 Limitations and follow-ups

- **A wrong command common to the three lanes.** See section 8 for the reaction time that was
  enough and the one that was not. Since 2026-12-02 a monitor beside each lane
  ([lane-monitor.md](lane-monitor.md)) cuts its lane off when the command leaves its band; when
  all three are cut off nothing drives the actuators and this unit engages by itself, as for three
  halted lanes. A command inside the band (the 0.05/s runaway of section 8 among them) is still
  found by the pilot only.
- **Essential bus.** The unit shares the essential bus with lane C. A short on that bus removes
  lane C and the backup together; lanes A and B fly on and raise BACKUP FCS FAIL.
- **Standby instrument.** The simulator's standby display is fed by the lanes. A standby
  attitude from the backup unit's own gyros (it has no attitude reference: rates only) or from a
  model of an independent instrument is not built.
- **Engines.** The backup control unit does not control the engines. With the lanes halted the
  rotor is governed only by the assumed reversion governors of the fuel metering units (section
  8): droop of several per cent, no limits, no start. The engine control open item of the FHA
  stays open.
- **MCE firmware** is part of the simulator and not developed as airborne software here; the
  arbitration (IR-MCE-01 to 06) is tested at unit level on the actuator plant.
- **Same compiler and host** for the lanes and the unit in this project.
