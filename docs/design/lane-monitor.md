# Lane monitors (command/monitor pairs)

This note covers the monitor beside each primary lane: a small computer of its own that checks
the servo commands its lane's MCE channels actually take and cuts the lane off when they stay
outside the band a correct command lies in. It is option B of the options note
([options-dissimilar-lanes.md](../safety/options-dissimilar-lanes.md)), decided by the project
owner on 2026-12-02. Its job is the case the backup unit could not cover alone: a wrong command
common to the three lanes (gap G1). When all three monitors cut their lanes off, nothing drives the
actuators and the backup control unit takes them by itself ([backup-fcs.md](backup-fcs.md)).

| Item | Code |
| --- | --- |
| Software of the monitor: self-test, sensors, read-back, relay, arming, band, outputs, fault records | `apps/monitor/mon.c`, `apps/monitor/mon.h` |
| Tap and status frames | `apps/monitor/mon_link.c`, `apps/monitor/mon_link.h` |
| Parameters, fault codes | `params/mon.ini`, `faults/mon.ini` |
| The monitor's computer in the simulator: power, discretes, relay, watchdog, failures, measurement | `sim/mon_host.c`, `sim/mon_host.h`, `params/sim_mon.ini` |
| Tap and status in the motor control electronics (MCE) | `sim/actuator.c` (`act_sys_mon_tap`, `act_sys_mon_status`), `sim/mce.c` |
| Status 2 bits | `hal/include/hal.h` (`HAL_MCE_DISC_MON_OK`, `HAL_MCE_DISC_MON_TRIP`), `hal/drivers/mce_icd.c` |
| What the lanes do: faults, alerts | `apps/fcs/src/fcs_health.c` (`mon_faults`), `fcs_lane.c` (CAS table) |
| Requirements | HLR-MON-001 to HLR-MON-015, HLR-FCS-330 to HLR-FCS-332 |
| Tests | `tests/unit/test_mon.c`, `tests/unit/test_act.c` (`t_mce_monitor`), `tests/scenarios/test_backup_scenarios.c` (lane monitor scenarios), `tests/mon_watch.c` (no false trip in any case) |

Demonstration project: the architecture follows published practice for command/monitor
fly-by-wire computers, but no part of it has been reviewed by an authority.

## 1 What it is, and what it shares

| | Primary lane | Lane monitor |
| --- | --- | --- |
| Source | `kernel/`, `ports/`, `hal/`, `apps/fcs/` | `apps/monitor/` only (plus the type names of `azos_types.h`) |
| Operating system | AZOS, four partitions, 160 Hz (6.25 ms) | none: one function called every 5 ms (200 Hz) |
| Arithmetic | float (lanes A, C), Q16.16 (lane B) | 32-bit integers, Q15, divisions by constants only |
| What it computes | modes, holds, envelope, three laws | the direct law and a band around it |
| Inputs | everything the lane has | the lane's rate gyros and inceptor sensors, through its own receivers; the commands its MCE channels took |
| Outputs | servo commands | one relay in series with the lane's engage relay; a status frame to the MCE |
| Size | 31 317 lines | 1 137 lines in four files, 695 without comments and blank lines |
| Software level | A | A |

It shares no source with the lanes or the backup unit (HLR-MON-001; the unit test
`MON source: no include outside the monitor, size` checks the includes and the size). It shares
with the lanes their sensors (deliberately: it must judge the command from what the lane was
told) and the requirement of the direct law. A mistake in that requirement is common to both.

## 2 How it runs

Every 5 ms (`mon_step`): self-test, sensors, read-back, relay, arming, band, outputs. The frame is
not the lanes' 6.25 ms, so the two never share a timing error. It toggles a watchdog output once
per frame; a monitor that stops toggling has its trip coil disabled and its status frames stopped
by the hardware (in the simulator, after 3 frames).

## 3 The pair and the relay

Each lane's engage path now runs through two relays in series: the lane's own (lane running, MCE
engage, no forced open, watchdog) and its monitor's. In the simulator (`sim/world.c`):
`relay = lane running && engage && !forced_open && watchdog && mon_host_closed(lane)`.

The monitor's relay is **latching**: a trip coil opens it, only a closing coil closes it, and it
keeps its position without power, so a trip survives a power cycle. The monitor reads the relay's
auxiliary contact. It drives the trip coil while tripped, and finds a relay failure when the
contact does not follow the coils for MON_RELAY_FRAMES (50 ms): open with no trip, or closed
although tripped (a welded contact). On the ground at start it tests the relay: the trip coil for
MON_RTEST_FRAMES (50 ms), then the closing coil. A monitor that starts with its relay open starts
tripped: a lane cut off in flight stays cut off through a restart.

## 4 The centre of the band: the direct law

From the median of the last three samples of each input (HLR-MON-006):

- collective = lever
- longitudinal = 0.6 stick + 0.5 q (MON_KS, MON_KQ)
- lateral = 0.6 stick - 0.3 p (MON_KP)
- pedal = 0.6 pedal - 0.5 r - 0.6 (lever - 0.5) (MON_KR, MON_KFF)

The read-back is turned into the same axes by the inverse of the lanes' swashplate mixing:
z0 = (left + right) / 2, collective = z0 / 1.2 + 0.5, longitudinal = (z0 - forward) / 0.4,
lateral = (left - right) / 0.8, pedal = tail. All in Q15 with gains times 256; the known-answer
test of section 9 checks both functions every frame.

## 5 Inputs

| Input | Taken | Unusable (stops the checks, never trips) |
| --- | --- | --- |
| Rate gyros (the lane's unit, own receiver) | median of 3 | no new message for 20 ms; sequence number not advancing 3 times (frozen); at the end of the range; status word not 0; a jump of more than 10 deg/s in 5 ms after 3 good samples in a row (latched) |
| Inceptor sensors (own converter) | median of 3 | no new conversion for 20 ms; beyond full travel by 5 %; the converter's reference channel not alternating between its two levels 3 times (frozen) or off its level |
| Read-back of each MCE channel (tap frame) | median of 3, then a filter of 2 frames | no valid frame for 20 ms; wrong sync, CRC or actuator (refused); the lane command counter not advancing for 10 frames while the lane drives (the lane stopped sending) |

An axis is checked only while the lane drives every channel it is made of (DRIVEN, not BACKUP in
the tap flags): the collective, longitudinal and lateral axes need the three swashplate servos,
the pedal the tail servo.

## 6 The band

Since the follow-up of 2026-12-02 the lanes keep their output in an envelope the monitor can
compute (control-law-design.md section 3.10, HLR-FCS-333): direct law + trim (rate-limited) +
augmentation (size-limited). The band is that envelope plus a margin. For each axis checked:

- **centre** = the direct law of section 4, but with the cyclic and pedal inceptors taken as zero
  unless DIRECT LAW is selected: in NORMAL and DEGRADED laws the stick commands an attitude or a
  rate, not the swashplate.
- **e** = read-back axis - centre.
- **trim** follows e only while the axis is inside the band, and is held while it is out, so that
  a runaway cannot drag it:
  - longitudinal and lateral: by at most MON_TRIM_STEP_CYC per frame (0.035/s; the lanes' trim
    moves at most 0.03/s), plus MON_KC times the change of the followed collective;
  - collective and pedal: with the time constant MON_TRIM_DIV (2 s), as before.
- **deviation** = e - trim.
- **edges**: MON_BAND_LON and MON_BAND_LAT 0.2 (the lanes' augmentation 0.12, plus 0.08 for the
  monitor's own sensors, read-back filter and trim estimate); MON_BAND_COLL and MON_BAND_PED 0.6,
  not narrowed. Widened
  - on the stabilising side, by 0.03 per deg/s of the body rate (MON_WQ, MON_WP, MON_WR): the
    laws' extra rate damping;
  - on the side of the pilot's input, by 0.6 per unit of inceptor travel (MON_WSTICK, the direct
    law's stick gain): a lane in DIRECT law by itself (body rates lost) and what the normal and
    degraded laws add toward what the pilot asks for;
  - on the longitudinal and lateral axes, either side, by MON_KC (1.5) times the measured
    collective's distance from the collective followed with MON_COLL_DIV (3 s): at speed the
    cyclic trim moves with the collective faster than any trim follows.
- With the pilot's hands off, the collective steady and the aircraft not rotating, the band is
  0.2 either side of the direct law and the trim. That is where a common wrong command shows.

The pedal band is not narrowed because the tail servo goes to mid-travel after a tail rotor drive
failure, which the monitor does not know; the collective band, because the heave loop moves the
collective far from the lever (autorotation, height hold). Until 2026-12-02 (PR #94) the band was
0.6 on every axis with a 2 s trim follower and a 0.5 s trip: section 13.2.

## 7 Debounce

| Measure | Value | Why |
| --- | --- | --- |
| Persistence: up/down counter, +1 per frame out, -1 per frame in; trip at MON_TRIP_FRAMES | 25 frames (125 ms) | The longest excursion of a correct lane counts to 9 (a jammed swashplate servo; margin 2.8); passing excursions do not add up. 100 frames (0.5 s) until 2026-12-02 |
| Hysteresis: an axis out comes back in only MON_HYST inside its edge | 0.02 | Above the noise of the deviation (below 0.01 at high sensor noise): no chatter on the edge |
| Rate check: a change of e by more than MON_RATE_MAX in one frame counts as out | 0.1 per 5 ms | A command that keeps shaking trips even inside the band; correct steps last single frames |
| Read-back filtering: median of 3, then 1/2 per frame | 3 frames | One bad frame does not move the read-back |
| Sensor median of 3 | 3 frames | One bad sample does not move the centre |
| Trim, cyclic axes: largest step per frame (MON_TRIM_STEP_CYC) | 0.035/s | A little faster than the lanes' trim (0.03/s), much slower than the reference runaway (0.125/s on the pitch axis) |
| Excursion record (MON_FLT_EXCURSION) at half the trip count | 12 frames | Records how close a good lane came |

## 8 Arming, masks, latch and reset

An axis is checked only when all of these hold (HLR-MON-007):

| Condition | Mask |
| --- | --- |
| The monitor is able to check (section 10) and has not tripped | - |
| Off the ground for MON_AIR_FRAMES | 2 s after lift-off (the lane's ground law and the lift-off transient) |
| No change of the DIRECT LAW switch for MON_MASK_LAW_FRAMES | 2 s after each change (the law transient) |
| The lane drives every channel of the axis | engagement, backup handover: an axis newly checked is re-centred for MON_SETTLE_FRAMES (100 ms) first |

A trip is latched. MON RESET (a discrete) clears a trip or a relay failure only on the ground,
held for MON_RESET_FRAMES (0.5 s); the monitor then pulses the closing coil for 50 ms. In the air
the reset does nothing (HLR-MON-010). In the simulator `mon reset` holds the discrete for 1 s; the
FCS tab has a MON RESET button.

## 9 Self-test, clock and watchdog

- **Power-up**: MON_PBIT_FRAMES (200 ms) before anything is checked, and the relay test on the
  ground.
- **Continuous**: every frame a known-answer test of the law, the unmixing and the median with
  stored inputs and answers (MON_KAT_*). A failure latches the monitor failed until its next start.
- **Clock**: every frame the counts of an independent 1 MHz oscillator are compared with 5000 ± 5 %;
  4 net frames out (up one per frame out, down one per frame in) latch a clock failure.
- **Watchdog**: hardware, section 2.

## 10 Fail passive, and what the crew sees

A monitor that cannot check (self-test or clock failed, a sensor group unusable, its relay failed)
clears its "able to check" bit; a read-back it cannot trust clears that actuator's "heard" bit. It
never trips on account of its own failure (HLR-MON-014): the unit test
`MON fail passive: its own failures never trip` drives each one with the command outside the band.

| Monitor state | MCE status 2 bits of the lane's channels | Lanes | Crew |
| --- | --- | --- | --- |
| Checking | MON_OK | - | - |
| Tripped | MON_OK, MON_TRIP | FLT_MON_TRIP (370), detail the lane, at once | **MON TRIP** caution; with all three, BACKUP FCS as well |
| Not able to check, or not heard for 25 ms | neither | FLT_MON_FAIL (371), detail the lane, after HLT_PERSIST_MON (1 s), for an engaged channel not in backup mode | **MON FAIL** caution; the lane flies on |

Every lane that is alive reads every lane's channel records (its own channels directly, the others
through the CCDL channel records, which already carried the discretes: no CCDL change), so a lane
cut off by its monitor is reported by the other two (HLR-FCS-330, 331). The advice of both
cautions is in `advice/cas.ini`.

The monitor keeps its own fault log (HLR-MON-015): a ring of MON_LOG_N (16) records of the eight
fields of every AZOS fault record (time, code, severity, source, file, function, line, detail),
written once per occurrence, with the codes and texts of its own catalogue (`faults/mon.ini`).
The detail of a trip is the axis times MON_DETAIL_AXIS plus the reason (1 size, 2 rate); of a
relay failure, which way the contact disagreed (MON_DETAIL_*).

The telemetry carries the bits in the channel records of the actuator view (HLR-FCS-332); the
simulator also publishes each monitor's own state as `mon.A.*` (state, relay, trip axis, faults,
the share of the band used per axis) and the lanes' view as `fcs.mon_A_ok`, `fcs.mon_A_trip`.
The FCS tab shows the three monitors.

## 11 Interface with the MCE (IR-MCE-07 to IR-MCE-09)

- **IR-MCE-07 Tap.** Every 5 ms each MCE channel sends its lane's monitor a tap frame of 6 bytes:
  sync 0xA7; actuator x 16 + the 4-bit counter of the lane command frame the command came from;
  flags (DRIVEN 0x01: the channel's lane drives it; BACKUP 0x02: the backup unit does); the
  position command the channel took, Q15, most significant byte first; CRC-8 (polynomial 0x2F,
  start 0xFF). The command is the one the servo follows, after the bus and the MCE's decoding.
- **IR-MCE-08 Status in.** The monitor sends each of its lane's channels a status frame of 4
  bytes every 5 ms: sync 0xA9, sequence number, flags (bit a: actuator a heard; 0x10 able to
  check; 0x20 tripped), CRC-8. A channel takes a frame only with a new sequence number.
- **IR-MCE-09 Status out.** A channel reports MON_OK in its status 2 while the last frame is at
  most 25 ms old (MCE_MON_TIMEOUT), says "able to check" and hears this actuator; MON_TRIP while
  it says "tripped". Both travel in bits 12 and 13 of the status 2 link word (BP_MCE_LINK_MON_OK,
  BP_MCE_LINK_MON_TRIP).

The MCE takes no action on the monitor's status: the relay does the cutting off.

## 12 Failure injection

Ground-station commands (docs/icd/ground-station-protocol.md):

| Command | What happens |
| --- | --- |
| `fault common ramp <rate>` | A wrong command common to the three lanes: every command frozen, the forward servo running away at `rate` per second (±2). Above the band, every monitor trips and the backup takes over |
| `fault common freeze` | A frozen common command |
| `fault lane B hardover` | One lane's wrong command: the vote takes it out first |
| `fault common ramp 0.005` | A slow drift inside the band: the trim follows it |
| `fault mon <A\|B\|C\|all> frozen` | The monitor's read-back freezes (the tap counter stops): MON FAIL after 1 s |
| `fault mon <lane> halt` | The monitor halts: its watchdog disables the trip coil, the status stops: MON FAIL |
| `fault mon <lane> gyro` | The monitor's gyro input freezes: MON FAIL |
| `fault mon <lane> clock` | The monitor's clock runs 15 % slow: clock failure latched, MON FAIL |
| `fault mon <lane> relay` | The relay contact welds closed: latent until a trip, which then finds it |
| `fault mon <lane> none`, `mon reset` | Clear the failure; MON RESET |

The FAULTS tab has a quick button **3 LANES RUNAWAY** (`fault common ramp 0.5`) and a card "Lane
monitor" (lane, failure); the FCS tab shows the three monitors and has MON RESET. The scenario
library has `monitor_runaway_cruise` (category Backup).

## 13 What was measured

### 13.1 No false trip, and the margins

Every scenario case (171) and every unit case (407) runs with the three monitors active, and
`tests/mon_watch.c` fails any case in which a monitor trips unless the case says it expects one.
The cases that expect a trip are the monitor scenarios themselves, the library scenario
`monitor_runaway_cruise` (the scenario library case asserts that the three monitors trip there
and that no monitor trips in any other library scenario) and one more: "elec: battery only,
endurance counts down to the end", which asserts that no monitor has tripped up to the last
seconds of the battery. There the aircraft is lost (yaw rate past 90 deg/s against full pedal)
while the lanes still run and command full authority on every axis, and the monitor of lane A
trips before the lanes stop. That is the band seeing a correct law flying a lost aircraft; it
changes nothing.

With `AZOS_MON_MEASURE=1` the monitors count their trips without opening a relay, and with
`AZOS_MON_STATS=<file>` every case writes its margins. Over the 164 other scenario cases, with
the monitors active (run of the merged tree, 2026-12-02):

| Axis | Largest count of a correct lane (trip at 100) | Case | Largest deviation / edge (any case) |
|---|---|---|---|
| Longitudinal | 66 frames (0.33 s): margin 1.5 | law on airspeed: 20 m/s tail wind, acceleration down wind, HOVER | 1.71 (automatic autorotative landing) |
| Lateral | 62 frames | tail rotor drive failure in cruise: flight on the fin, AUTO LAND | 1.70 (same case) |
| Pedal | 13 frames | tail rotor drive monitor: pedal steps, engine failures | 1.54 (same case) |
| Collective | 1 frame | vision missions: an obstacle close ahead | 0.87 (hot and high: lever through the soft stop) |

64 of the 164 cases count at all; 36 reach 25 frames and 7 reach the excursion record at 50: the
law on airspeed with a tail wind, both tail rotor drive failures, the go-around, the autopilot's
heading changes in the cruise, the magnetometer faults and the dual engine failure. A correct lane
leaves the band in 42 cases (up to 1.7 times the edge, for single frames up to 0.3 s) and changes
its deviation by more than the rate check in one frame in 64 (up to 10 times MON_RATE_MAX). The
up/down counter is what keeps these from tripping: the band alone would not.

### 13.2 How the band was chosen

The first band was 0.25 either side with a 1 s trim and a trip after 40 frames (200 ms). It cut
off a correct lane in 32 of the 163 scenario cases. 49 of them were traced frame by frame
(`AZOS_MON_TRACE=<file>`: lane A's read-back, centre, inceptors and rates every frame) and
replayed offline against candidate bands. What the traces show is the shape of the normal law,
not noise:

- it **steps its attitude references**: a go-around puts the longitudinal axis from trim to -1.0
  in one frame; the roll of a tail rotor drive failure puts the lateral axis to +1.0; an engine
  failure puts the pedal to its stop. Each lasts up to 0.3 s, at full authority;
- it **opposes a rotation** with all its authority, well beyond the direct law's rate damping;
- it **winds up against a jammed servo** in the direction the pilot asks.

A correct command can therefore sit outside any band narrower than the whole authority for 0.3 s.
The band chosen accepts that and makes the bare band (0.6) the side that pushes the aircraft with
the pilot's hands off, widened on the stabilising side by the rate and on the pilot's side by the
stick (section 6); the trim follows in 2 s; the trip needs a net 0.5 s out. The ram jam of a
swashplate servo needs both the stick widening and a trim of 2 s or faster; the largest count of
a correct lane (66 frames) sets the trip at 100.

That band (PR #94) is what the monitors had until the follow-up: 0.6 on every axis, the trim
following in 2 s, a trip after 0.5 s. Over the 164 scenario cases of the merged tree a correct
lane counted up to 66 frames (longitudinal), 62 (lateral), 13 (pedal) and 1 (collective), left
the band in 42 cases and counted at all in 64.

**The follow-up (b).** With the steps rate-limited and the law split into the direct law, a
trim limited in rate and an augmentation limited in size (control-law-design.md 3.10), a
correct command can no longer sit far from the direct law, and the band shrank to the envelope.
Two findings shaped it:

- the first centre kept the direct law's stick term. In NORMAL law the attitude loop cancels it
  while the stick is held, so the trim follower took the cancellation in, and the release of the
  stick after a hover translation tripped lane A. The centre now leaves the stick out and the
  stick widens its own side (section 6);
- an augmentation of 0.12 broke the automatic autorotative landings (overstress): at speed the
  cyclic trim moves by about 1.4 per unit of collective and the rotor speed governor moves the
  collective by 0.5 in 0.6 s. Even 0.4 was not enough. The envelope and the band now widen with
  the collective's distance from its followed value (MON_KC, MON_COLL_DIV), which the monitor
  reads back, so a steady collective costs nothing.

### 13.3 A wrong command common to the three lanes

`fault common ramp <rate>`: the three lanes freeze their commands and the forward servo command
runs away at `rate` half strokes per second. Cruise at 40 m/s; hover; approach. "Today" is the
aircraft without monitors (`fault mon all halt`): the scripted pilot sees the upset and closes the
BACKUP FCS switch after 1.5 s. "Monitors": the monitors cut the lanes off and the backup takes
over by itself; the same pilot starts flying after 1.5 s. Attitude is the largest change from the
attitude before the fault, at the hand-over and over the whole run (15 s);
`tests/scenarios/test_backup_scenarios.c`, "monitors: common runaway ...".

| Where | Rate, /s | Today: attitude at the switch (1.5 s), largest, outcome | Monitors trip | Backup has the actuators | Attitude at the hand-over, largest | Outcome |
|---|---|---|---|---|---|---|
| Cruise | +2 | 165.6, 234.1 deg, crashed | 0.63 s | 0.68 s | 30.7, 161.2 deg | not recovered |
| Cruise | -2 | crashed before the switch (59.6 deg) | 0.63 s | 0.68 s | 17.5, 53.3 deg | crashed |
| Cruise | +0.5 | 126.3, 163.7 deg, not recovered | 0.93 s | 0.98 s | 28.0, 62.8 deg | not recovered |
| Cruise | -0.5 | 53.5, 181.4 deg, crashed | 0.93 s | 0.97 s | 22.4, 48.5 deg | **recovered** |
| Cruise | +0.3 | 55.2, 181.7 deg, not recovered | 1.17 s | 1.22 s | 29.9, 53.0 deg | **recovered** |
| Cruise | +0.2 | 34.4, 58.1 deg, not recovered | 1.47 s | 1.52 s | 34.4, 57.6 deg | not recovered |
| Cruise | +0.05 | 8.2, 10.4 deg, recovered | no trip | (switch at 1.5 s) | 8.2, 10.4 deg | recovered |
| Hover | +2 / -2 | - | 0.63 s | 0.68 s | 27.7 / 28.3, 174 / 172 deg | crashed |
| Hover | +0.5 | - | 0.92 s | 0.97 s | 30.8, 88.2 deg | crashed |
| Hover | +0.05 | - | no trip | (switch at 1.5 s) | 11.6, 16.3 deg | recovered |
| Approach | +2 / -2 | - | 0.63 s | 0.68 s | 29.1 / 22.8, 182 / 97 deg | not recovered |
| Approach | +0.5 | - | 0.93 s | 0.98 s | 29.0, 79.8 deg | not recovered |
| Approach | +0.05 | - | no trip | (switch at 1.5 s) | 8.8, 11.7 deg | recovered |

The reference of the options note is the slow runaway (0.05/s) in the cruise: 13 deg when the
pilot switches after 1.5 s and 28 deg after 2 s (backup scenario "runaway command of three lanes
in the cruise, recovery by reaction time": 4.5, 13.2, 27.7, 43.9 and 60.1 deg after 1.0 to 3.0 s).
What the table says:

- **From about 0.2/s** the monitors cut the three lanes off and the backup has the actuators
  without the pilot, 0.68 to 1.52 s after the fault: the time to leave the band plus 0.5 s. A
  runaway faster than the pilot's 1.5 s now ends at the hand-over with 17 to 34 deg of upset
  instead of 53 to 166 deg. The trip times do not depend on the flight condition.
- **That upset is still large.** The scripted pilot recovers two of the six caught runaways in
  the cruise and none in the hover or on the approach: the backup is a rate-damped helicopter
  with no holds, and 30 deg with the rate the runaway built is more than the script recovers
  from. It is a script, not a pilot (gap G11), but the result is reported as it is, not as a pass.
- **The slow runaway of the reference is not caught**: at 0.05/s the command needs longer to
  leave the band than the pilot needs to switch, and the trim follows part of it. With or
  without the monitors the pilot switches, at the same 8.2 deg in this script (13.2 deg in the
  reference scenario, whose pilot is the reaction-time test's).

The assertions: for every rate of at least 0.3/s, all three monitors trip within 1.3 s, the
backup has the actuators within 0.1 s of the last trip, every lane shows MON TRIP and BACKUP FCS,
and the attitude at the hand-over and the largest attitude are less than today's; at 0.05/s no
monitor trips.

### 13.4 The other injected failures

| Injection | Result |
|---|---|
| Drift: `fault common ramp 0.005`, 8 s, nobody switches | no trip (the trim follows it); 12.9 deg in 8 s |
| Frozen common command, 4 s | no trip; 2.0 deg |
| One lane hard over (`fault lane B hardover`) | the vote takes lane B out first; no monitor trips |
| Monitor B halted, its read-back frozen, its gyro input frozen, its clock 15 % slow | MON FAIL after 1.02 to 1.05 s in each case; the three lanes stay engaged; no trip |
| Monitor A's relay welded (latent: no alert), then a common runaway at 2/s | all three monitors trip; lanes B and C are cut off, lane A is not (its relay cannot open) and goes on driving the wrong command, so the backup does not take over. Monitor A finds its relay failed: MON FAIL for lane A in every lane, MON TRIP; the pilot must select BACKUP FCS. Two failures, one of them latent: the relay test at start is the barrier |
| Trip in the air (cruise, 0.3/s), landing on the backup, MON RESET | touchdown after 120 s at 0.19 m/s down; MON RESET in the air does nothing; on the ground the three lanes engage again 0.5 s after the reset |

## 14 What the band cannot catch

- **A common wrong command smaller or slower than the band.** On the side that pushes the
  aircraft the band is 0.6 of full authority (0.24 of the forward servo's stroke); more on the
  other side while the aircraft rotates or the pilot moves the stick; and the trim follows what
  stays inside for 2 s. The runaway of the reference, 0.05/s, is not caught: the pilot must
  switch, as before. A drift of 0.005/s is not caught either. Below about 0.2/s the monitors add
  nothing to the pilot.
- **A wrong command on the stabilising side, or on the side the pilot asks for.** The band is
  widened there for the normal law's own authority: a wrong command that drives the aircraft
  further into a rotation that is already there, or further than the pilot asked, has up to the
  full authority before it shows.
- **The collective.** The collective axis has no rate damping; its band is 0.6 either side of
  the lever and the trim follows the rest: a collective error is caught only when it is large and
  fast.
- **A frozen common command** stays inside the band (2 deg in 4 s) until the aircraft drifts far
  enough for the law to want more than the band; the pilot finds it, as before.
- **The time.** 0.5 s of persistence plus the time to leave the band: the upset at the hand-over
  is 17 to 34 deg, and the scripted pilot does not recover it in the hover or on the approach.
  Close to the ground (SFC-05) nothing is shown recoverable.
- **What the monitor shares with the lanes.** The requirement of the direct law, the swashplate
  mixing and the sensors: a wrong gyro or inceptor reading common to the lane and its monitor
  moves the centre with the command. And whatever comes after the tap in the MCE (servo loop,
  firmware: gap G4).
- **Where it does not look.** On the ground, for 2 s after lift-off, for 2 s after a change of the
  DIRECT LAW switch, for 100 ms after an axis comes back to the lane, and on an axis the lane does
  not drive. While a monitor cannot check (MON FAIL) its lane is not protected.
- **A welded relay** is found only by the relay test at start or by a trip; until then a lane may
  be unprotected without an alert.

## 15 Follow-up: a law the monitor can bound (done)

The first band was wide because the normal law stepped its attitude references at full
authority. The project owner decided on 2026-12-02 to change that next, in a separate change:
rate-limit the steps of the attitude references and split the normal law into the direct law,
an augmentation limited in size and a trim limited in rate, then tighten the band to that
envelope so that the 0.05/s runaway of the reference is caught. That is done
(control-law-design.md sections 3.10 and 3.11, HLR-FCS-333 and HLR-FCS-334); sections 6, 7, 13
and 14 describe the result, with the numbers of the first band kept in 13.2 and 13.3.
