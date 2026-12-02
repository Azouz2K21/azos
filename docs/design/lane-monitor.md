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
| Size | 30 925 lines | 1 134 lines in four files, 694 without comments and blank lines |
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

For each axis checked:

- **e** = read-back axis - centre.
- **trim** follows e with a time constant of MON_TRIM_DIV (400 frames, 2 s), only while the axis
  is inside the band; out of the band it is held, so that a runaway cannot drag it.
- **deviation** = e - trim.
- **edges**: MON_BAND_* (0.60 of full authority on every axis) either side, widened
  - on the stabilising side, by 0.03 per deg/s of the body rate (MON_WQ, MON_WP, MON_WR): the
    normal law may oppose a rotation with all its authority;
  - on the side of the pilot's input, by 1.0 per unit of inceptor travel (MON_WSTICK, cyclic and
    pedal): what the pilot asks for, the normal law may give with all its authority (it winds up
    against a jammed servo).
- The side that pushes the aircraft with the pilot's hands off has the bare band. That is where
  a common wrong command shows.

Why the band is this wide is the subject of section 13: the normal law of the lanes steps its
attitude reference, so a correct command can leave the direct law by its whole authority for
0.3 s. A narrower band trips good lanes.

## 7 Debounce

| Measure | Value | Why |
| --- | --- | --- |
| Persistence: up/down counter, +1 per frame out, -1 per frame in; trip at MON_TRIP_FRAMES | 100 frames (0.5 s) | The longest excursion of a correct lane counts to 61 (margin 1.6); passing excursions do not add up |
| Hysteresis: an axis out comes back in only MON_HYST inside its edge | 0.02 | Above the noise of the deviation (below 0.01 at high sensor noise): no chatter on the edge |
| Rate check: a change of e by more than MON_RATE_MAX in one frame counts as out | 0.1 per 5 ms | A command that keeps shaking trips even inside the band; correct steps last single frames |
| Read-back filtering: median of 3, then 1/2 per frame | 3 frames | One bad frame does not move the read-back |
| Sensor median of 3 | 3 frames | One bad sample does not move the centre |
| Excursion record (MON_FLT_EXCURSION) at half the trip count | 50 frames | Records how close a good lane came |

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
cautions is in `advice/cas.ini`. The telemetry carries the bits in the channel records of the
actuator view (HLR-FCS-332); the simulator also publishes each monitor's own state as `mon.A.*`
(state, relay, trip axis, faults, the share of the band used per axis) and the lanes' view as
`fcs.mon_A_ok`, `fcs.mon_A_trip`. The FCS tab shows the three monitors.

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

## 13 What was measured

<!-- MEASURED -->

## 14 What the band cannot catch

<!-- LIMITS -->

## 15 Follow-up: a law the monitor can bound

<!-- FOLLOWUP -->
