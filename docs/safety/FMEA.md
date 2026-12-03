# Failure modes and effects analysis: lanes, buses, power, sensors, actuators, backup unit

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-FMEA | Draft A | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. Functional FMEA at the level of the items the simulator models; not a piece-part FMEA. |

One row per failure mode of one item, everything else healthy. "Class" is the class of the
effect of that single failure (FHA scale: MIN, MAJ, HAZ, CAT). "Test" names the closed-loop
scenario case (`tests/scenarios`, by its name in the test list) or the unit case that injects
the failure and checks the effect; "-" means no test injects it (listed as a gap in
[verification-matrix.md](verification-matrix.md)). The alert is the crew alert text; the fault
code is in [fault-catalogue.md](../design/fault-catalogue.md).

## 1 Flight computer lanes

| ID | Item | Failure mode | Local effect | Effect on the system and the aircraft | Detection and alert | Compensation | Class | Test |
|---|---|---|---|---|---|---|---|---|
| L1 | Lane processor | Halts | No commands, watchdog not served | The lane's MCE channels stop driving after 25 ms without a command; its watchdog opens its relay at 250 ms. Two lanes fly on | Watchdog; CCDL silence; FCC LANE x | 2 of 3 lanes; lane restart by FCC RESET | MIN | lane halt: watchdog disengages it |
| L2 | Lane processor | Wrong servo command (hardover) | Its channels are driven wrong | The other two channels of each actuator hold against it; the other two lanes open its relay (2-of-3 hardware disconnect) | Cross-lane command monitor, 2-of-3 hardware disconnect, MCE wrap-around; FCC LANE x | 2 of 3 lanes | MIN | lane hardover: 2oo3 disconnect, flight continues |
| L3 | Lane processor | Timing: overrun, stall | Frame late or lost | As L1 when it lasts; a single late frame is ridden through | AZOS deadline and health monitor | Module restart | MIN | OS timing faults: processor overrun, real-time stall, processor check |
| L4 | CCDL link of a lane | Babbling or silent | The lane's data are not received | The lane is not used in the votes of the others and is disconnected | CCDL checks (length, CRC, version, lane) | 2 of 3 lanes | MIN | CCDL babble: link rejected; buses: CCDL message checks (length, CRC, version, type, lane) end to end |
| L5 | Lane CAN-A to its MCE | Bus-off, cut | Its channels get no commands | Its relay loop opens; two lanes fly on | CAN error counters; FCC LANE x | 2 of 3 lanes | MIN | buses: CAN bus-off disengages the lane, recovery after the fault |
| L6 | Lane, health partition | Corrupt outputs of P2 | Wrong maintenance or BIT requests to P0 | None in flight: P0 refuses them without weight on wheels and a stopped rotor | - | Interlock in P0 | MIN | health partition fault cannot move servos or disengage lanes in flight |
| L7 | **Lanes, common software** | The three halt (one error) | No lane drives any channel | **The backup control unit engages by itself after 70 ms**; direct law with rate damping; with halted lanes no flight displays, and the rotor governed only by the reversion governors of the fuel metering units | The unit's "engaged" discrete: MASTER WARNING, BACKUP FCS | Backup control unit | HAZ | backup: three lanes halt in the hover / on the approach, automatic engagement, landing |
| L8a | **Lanes, common software** | The three send the same wrong command that leaves the band of the lane monitors (a runaway from the reference 0.05 half strokes per second up) | Every channel follows the wrong command | **The three lane monitors cut their lanes off 0.17 to 1.43 s after the fault and the backup takes the actuators by itself about 50 ms later**, with 0.9 to 7.8 deg of upset (8.2 to 166 deg when the pilot switches after 1.5 s without monitors) | MON TRIP (each lane), BACKUP FCS | Lane monitors; backup unit | **MAJ**: the scripted pilot recovers all 15 cases, in the cruise, the hover and on the approach (with the first band, 2 of 6 in the cruise and none elsewhere: HAZ to CAT) | monitors: common runaway from 0.05 to 2 per second in cruise, hover and approach |
| L8b | **Lanes, common software** | The three send the same wrong command that stays inside the band, or slower than the trim (frozen; drift slower than 0.035/s of the cyclic) | Every channel follows the wrong command | **Not detected on board.** The aircraft leaves controlled flight at the rate of the error until the pilot selects the backup | Pilot only; SERVO TRACKING caution after seconds | Guarded BACKUP FCS switch | HAZ at height if selected within about 2 s; **CAT** near the ground or later. Since the band was narrowed (2026-12-02) the reference runaway (0.05/s) is L8a, not L8b; what is left is slower than the trim: a drift of 0.005/s gives 12.9 deg in 8 s | backup: frozen command of three lanes in the cruise, guarded switch, landing; backup: runaway command of three lanes in the cruise, recovery by reaction time; monitors: a drift inside the band and a frozen common command |
| L9 | Lanes, one lost and the two left both wrong | Each of the two finds itself wrong and opens its relay | No channel driven by a lane, lanes alive | As L7, with the lanes' displays and engine control still there (attitude within 1.3 deg while the backup takes the rams back) | BACKUP FCS from the lanes | Backup control unit | HAZ | backup: no lane engaged with two lanes alive |
| L10 | Lane processor | A servo command, integrator or guidance state that is not a number (NaN, infinity) in its command message | The lane's message cannot be voted | The lane is left out of every vote in the same frame; the other lanes' command goes on without a step; after 50 ms the other lanes vote it out and it opens its own relay. With two lanes engaged the other lane flies alone. Before review R1-007 the NaN became the voted command, written as -1.0 on every servo | Cross-lane command monitor (a value that is not a number counts with any number of lanes); FCC LANE x; FLT_LANE_CMD_NAN | 2 of 3 lanes; 1 of 2 | MIN | lane votes: one lane's command not a number, each lane in turn; two lanes engaged, one gives a command or an integrator not a number |
| L11 | **Lanes, common software** | The three give a command that is not a number in the same frame | No command to vote | The last voted command is held for less than 50 ms; each lane latches its own fault and opens its relay; as L9 (relays open at 47 ms, backup engaged at 95 ms, rams moved 0.0003 while held, attitude within 3.6 deg) | BACKUP FCS and FCC LANE A, B, C from the lanes; FLT_LANE_CMD_NAN | Backup control unit | HAZ | lane votes: all three lanes not a number, the command held under 50 ms, backup engages |
| L12 | Lane sensor or inceptor read | A value that is not a number, marked valid, in one lane, two or all three | The lane's group cannot be voted | The group is taken as invalid for that lane and the others' is used; with all three, as the loss of that sensor (the group's alert, the law reversion). Before review R1-007 an inceptor sample that is not a number became full deflection, and two such lanes carried the vote | FLT_SENSOR_INVALID; SENSOR DEGRADED, or the group's own alert | 2 of 3 sensors; the reversion of the laws | MIN | lane votes: a sensor not a number, in lanes A and C and in all three |

## 2 Electrical power

| ID | Item | Failure mode | Local effect | Effect on the system and the aircraft | Detection and alert | Compensation | Class | Test |
|---|---|---|---|---|---|---|---|---|
| E1 | Generator 1 or 2 | Off line | Its bus fed through the ties | The other generator carries both buses (140 A of 160 A); shed buses stay; no lane notices | GEN x DISCON | Bus ties | MIN | elec: generator failure, the other carries both buses |
| E2 | Both generators | Off line | Battery feeds every bus | 72 A, 28.5 min to the reserve; all lanes stop together when the battery is empty | BATT ONLY (warning), BATT LOW below 5 min | Battery; shed buses dropped; land | HAZ | elec: battery only, endurance counts down to the end |
| E3 | DC BUS 1 | Short to ground | Bus dead; tie trips in 29 ms | Lane A, its sensors and MCE channels, the engine display lost; the other buses dip for 29 ms and their lanes ride through | DC BUS 1 OFF, FCC LANE A, FCC POWER | Selective protection; 200 ms hold-up | MIN | elec: DC BUS 1 short, lane A lost, the others ride through |
| E4 | DC BUS 2 | Short to ground | As E3 | Lane B and the navigation display lost | DC BUS 2 OFF, FCC LANE B | As E3 | MIN | elec: DC BUS 2 short, lane B lost, the others ride through |
| E5 | Essential bus | Short to ground | Bus dead; feeds trip | **Lane C, the backup control unit, the PFD and the CAS display lost together** | ESS BUS OFF, FCC LANE C, BACKUP FCS FAIL | Two lanes; the other displays | MAJ | elec: essential bus short, lane C lost, the others ride through; backup: power interrupts, essential bus lost, battery only |
| E6 | Battery bus | Short to ground | Ties and battery contactor trip in 59 ms; every bus is low for that time and no MCE power stage drives its coil | Each generator keeps its own bus; the essential bus is fed through its diodes; no lane lost. **The backup must not take this for the loss of the lanes** (it did in the first build: the channels now report their lane as driving through a supply dip) | BATT DISCON, BUS TIE OPEN | Diode feeds of the essential bus; hold-up; "lane drives" flag independent of the power stage | MIN | elec: battery bus short, no lane lost; backup: power interrupts, essential bus lost, battery only |
| E7 | DC BUS 1 and DC BUS 2 (two failures) | Both shorted | Both generators lost | Lane C and the backup unit on the battery: 26 A, 78 min | DC BUS 1 OFF, DC BUS 2 OFF, BATT ONLY | Essential bus on the battery | HAZ | elec: worst combination, both DC buses lost, one lane on the battery |
| E8 | A bus | Interrupt up to 150 ms | Voltage below 16 V | None: lanes and the backup unit ride through | Fault record PWR INTERRUPT | Hold-up | MIN | elec: power interrupts, ride-through, shutdown, restart and rejoin |
| E9 | A bus | Interrupt longer than 200 ms | Its lane shuts down in order and restarts | The lane is away, announced on the CCDL, and re-engages by itself 1.2 to 2.0 s after the cut; step of the voted command 0.002 | FCC POWER | Restart and resynchronisation over the CCDL; three rejoins, then voted failed | MIN | elec: power interrupts, ride-through, shutdown, restart and rejoin; elec: a lane that keeps losing its power is voted failed after three rejoins |
| E10 | Battery | Failed or disconnected | No battery | None with a generator on line | BATT DISCON | Generators | MIN | elec model: unit cases (`test_elec.c`) |
| E11 | Bus tie | Open | Buses not tied | None until a generator fails | BUS TIE OPEN | - | MIN | elec model: unit cases |
| E12 | Lane power supply | Output low (supply below 22 V) | The lane measures its own input | Announced; the lane stays in | FCC POWER | - | MIN | elec: lane supply low on a nearly empty battery |
| E13 | Electrical power monitor (CAN-B) | Data missing or wrong | Lanes have no electrical data | Electrical alerts hold their last state; lane supplies are measured separately | ELEC DATA fault record | - | MIN | electrical monitoring unit cases |

## 3 Sensors

| ID | Item | Failure mode | Local effect | Effect on the system and the aircraft | Detection and alert | Compensation | Class | Test |
|---|---|---|---|---|---|---|---|---|
| S1 | AHRS of one lane | Bias | One of three values off | Excluded by the vote | Vote miscompare; SENSOR DEGRADED | 2 of 3 | MIN | single AHRS bias excluded by the vote |
| S2 | AHRS, all | Attitude lost | No attitude | Reversion to the DEGRADED law (rates only) | FCS DEGRADED | Law reversion | MAJ | loss of attitude: reversion to DEGRADED law |
| S3 | IMU of one lane | Stuck, noisy, biased | Raw fault | Detected by the input conditioning before the vote | Raw-data monitors (fault record, sensor alert) | 2 of 3 | MIN | raw faults detected: IMU |
| S4 | Pitot-static, air temperature, heaters | Blocked, iced | Wrong air data in a lane | Excluded; with all air data lost the forward-flight law works on ground speed | Raw-data monitors; FCS GND SPEED when all is lost | Vote; fall-back | MIN / MAJ | raw faults detected: pitot-static; raw faults detected: heaters and air temperature probe; law on airspeed: air data lost in a head wind, FCS GND SPEED |
| S5 | Magnetometer | Disturbed | Wrong heading in a lane | Excluded | Raw-data monitors | Vote | MIN | raw faults detected: magnetometer and heading |
| S6 | GNSS | Jump of position and altitude (all lanes) | Position wrong | The approach gates find the approach unstable; go-around and second approach | Unstable-approach monitor | Go-around | MAJ | mission: unstable approach, go-around and second approach |
| S7 | Radar altimeter | Failed, no return, or out of range | No radar height from that radar | Height above ground from the other radars; with none, from the plan's aerodrome or the ground last learned | A failure warning or a stale label at any height, or no computed data beside a radar that tracks below 600 m: SENSOR DEGRADED after 2 s, RADALT FAIL when all three are out. No computed data from every radar in flight is no track, not a failure: nothing raised while the height without the radar is 600 m or more (HLR-FCS-136, 350; gap G15 closed); with it missing or lower, HEIGHT INVALID after 2 s, AUTO LAND not available, each radar logged for maintenance (FLT_RA_NO_TRACK) (HLR-FCS-351 to 353) | Vote over the others | MIN | height above ground at Seattle-Tacoma (132 m), above the radar range; radar altimeter: cruise above its range raises nothing, the descent hands back; radar altimeter: a failure above the range is still found; radar altimeter: no data low down is a failure, a high reading is voted out; radar altimeter: no track without a height that confirms it: HEIGHT INVALID; radar altimeter: no track in the flare of AUTO LAND: dropped, the hover held; radar altimeter: no track in a 30 deg orbit: HEIGHT INVALID after the 10 s bound; unit cases `navigation: radar altimeter without a track is out of range in flight`, `navigation: height above ground declared invalid without a radar track` |
| S8 | Inceptor sensors of one lane | Wrong | One of three values off | Excluded by the vote | Vote miscompare | 2 of 3 | MIN | vote unit cases (`test_fcs.c`); no scenario |
| S9 | Supply voltage sensor of a lane | Wrong | The lane believes its supply low or lost | Reads low: announced only. Reads below 16 V for 150 ms: the lane shuts itself down in order and comes back | FCC POWER | 2 of 3; rejoin limit | MIN | elec unit cases (lane supply management) |
| S10 | **One sensor type, all lanes** | The same wrong value in the three lanes | The vote passes it | The normal law follows wrong data within its authority; the pilot overrides with the inceptors, or selects the direct law | Reasonableness monitors where they exist | DIRECT LAW switch; backup | MAJ to HAZ | - |

## 4 Actuators and motor control electronics

| ID | Item | Failure mode | Local effect | Effect on the system and the aircraft | Detection and alert | Compensation | Class | Test |
|---|---|---|---|---|---|---|---|---|
| A1 | MCE channel | Coil open or short, current sensor, LVDT, over-temperature, processor halt, bus | The channel's monitors trip; it goes to FAILED and its coil is off | Two channels move the actuator; no effect on the position | ACT x DEGRADED | 2 of 3 channels | MIN | actuators: each MCE channel failure detected and isolated in flight |
| A2 | MCE channel | Power stage stuck on | Uncommanded coil current | The other channels hold; the channel is isolated | Force-fight monitor; ACT x DEGRADED | 2 of 3 channels | MIN | actuators: each MCE channel failure detected and isolated in flight |
| A3 | MCE channels | Second and third channel of one actuator | One channel left, then none | With one: full function at reduced force margin. With none: that servo is not driven | ACT x FAIL (warning) | - | MAJ, then **CAT** | actuators: second and third channel failures |
| A4 | Swashplate servo | Main valve slide jam | Valve stuck | The jam-tolerant valve shears through or bypasses; the servo keeps moving | ACTUATOR | Second slide, bypass | MIN | actuators: main valve slide jam and bypass valve open |
| A5 | Swashplate servo | Ram jam | The servo does not move | **Loss of control of one swashplate input** | ACT x FAIL | None in this design (single ram) | CAT | actuators: ram jam of a swashplate servo and of the tail EMA |
| A6 | Tail actuator (EMA) | Jam | Fixed tail rotor pitch | Yaw control lost; run-on landing | ACT TAIL FAIL | - | HAZ | actuators: ram jam of a swashplate servo and of the tail EMA |
| A7 | Hydraulic system 1 or 2 | Pressure lost | Half of each tandem ram | Servos at reduced rate and force | HYD x PRESS | Second system | MAJ | actuators: hydraulic system losses |
| A8 | Both hydraulic systems | Pressure lost | Swashplate servos without power | Loss of control | HYD 1 PRESS, HYD 2 PRESS | None | CAT | actuators: hydraulic system losses |
| A9 | LVDT of a channel | Offset | Channels of one actuator pull against each other | The channel that fights is disengaged | Force-fight monitor | 2 of 3 channels | MIN | actuators: force fight from an LVDT offset disengages the channel |
| A10 | **MCE firmware, all channels** | Common error | Any | Any, on both the primary and the backup path | None | None | **CAT** | - |
| A11 | Tail rotor drive shaft | Fails | No tail rotor thrust | Yaw to the right. At 36 m/s and above: flight on the fin under power at 52 to 65 m/s, then an automatic autorotative landing; below 36 m/s or in the hover: engines to idle and the automatic autorotative landing | Tail gearbox speed against rotor speed **and** yaw not answering the tail servo, latched 2 of 3 after 0.30 to 0.40 s (pull request #82); TAIL ROTOR warning, AUTOROT LAND, HOVER UNAVAIL | Yaw loop off in the three laws; speed band and sideslip limit; engines to idle; automatic autorotative landing | HAZ in the cruise, CAT in the hover between about 13 m and 280 m (gap G14) | tail rotor drive failure in cruise / in a 3 m and a 30 m hover / in the climb-out / during a mission |
| A12 | Tail gearbox speed sensor | Reads low | One of the two conditions of the tail rotor detection is met | None alone: TAIL ROTOR without a response, and after 3 s the sensing is reported as suspect (`FLT_TR_SPD_UNCONFIRMED`). With a yaw disturbance at that moment: false detection, engines to idle in the hover (SFC-52) | TAIL ROTOR (`FLT_TR_SPEED_LOW`) | Two conditions, 2-of-3 latch | MIN alone; HAZ to CAT with a coincident yaw disturbance | tail rotor drive monitor: no trip in gusts, pedal steps, engine failures, slow tail servo (the yaw part) |

## 5 Backup control unit

| ID | Item | Failure mode | Local effect | Effect on the system and the aircraft | Detection and alert | Compensation | Class | Test |
|---|---|---|---|---|---|---|---|---|
| B1 | Unit processor | Halts | No command frames | None while the lanes fly; no backup | MCE channels: link not heard; BACKUP FCS FAIL after 1 s | Watchdog restart; lanes | MIN | backup: failures of the unit, no take-over from healthy lanes, BACKUP FCS FAIL |
| B2 | Unit | **Sends engaged frames with wrong commands** | Every channel receives them | **None: no channel follows while a lane drives its actuator and the switch is open** | Channels report "not available"; BACKUP FCS FAIL | Arbitration in the MCE | MIN | the same; `t_mce_backup` (unit) |
| B3 | Unit gyros | Stale, out of range, failed | Rates taken as zero | Standing by: announced. Engaged: no rate damping, the stick still flies the aircraft | Unit fault flag; BACKUP FCS FAIL | - | MIN standing by; HAZ engaged (the scripted pilot lands from the hover with three times the inceptor travel) | the same (landing from the hover without rate damping) |
| B4 | Unit inceptor sensors | Converter stops or a value out of range | Last valid position held | Standing by: announced. Engaged: that axis no longer follows the pilot | Unit fault flag; BACKUP FCS FAIL | - | MIN standing by; **CAT engaged** | the same (standing by only) |
| B5 | Unit power (essential bus) | Lost | Unit off | As B1, with lane C (E5) | BACKUP FCS FAIL, ESS BUS OFF | Two lanes | MAJ | backup: power interrupts, essential bus lost, battery only |
| B6 | Unit power | Interrupt up to 200 ms / longer | Rides through / restarts | Armed again 1 s after the restart; its trim follows with a time constant of 2.6 s | BACKUP FCS FAIL while off | Hold-up | MIN | the same |
| B7 | Guarded switch, pole to the unit | Shorted closed | The unit engages and sends engaged frames | None: the channels do not see their pole closed and their lanes drive them | BCU_FLT_SWITCH; BACKUP FCS FAIL | Two poles | MIN | `t_switch_monitor` (`test_bcu.c`), `t_mce_backup` (`test_act.c`) |
| B8 | Guarded switch, pole to the MCE | Shorted closed | The channels would follow an engaged unit at once | None until the unit engages; then no delay protection | BCU_FLT_SWITCH; BACKUP FCS FAIL | Two poles | MIN (latent part of SFC-12) | `t_switch_monitor` |
| B9 | Guarded switch | Open circuit (both poles) | Pilot cannot select the backup | None; the automatic engagement is not affected | **Not detected** | Pre-flight test | MAJ (latent) | - |
| B10 | Unit weight-on-wheels discrete | Stuck at "ground" | The unit will not engage by itself in flight | None; the guarded switch still engages it | **Not detected** | Pre-flight test | MAJ (latent) | `t_engage_auto` (no automatic engagement with the discrete at "ground") |
| B11 | Unit weight-on-wheels discrete | Stuck at "air" | The unit engages when the lanes are switched off on the ground; the reset is refused | Nuisance on the ground | BACKUP FCS on the ground | Maintenance | MIN | `t_engage_pilot_and_reset` (no reset in the air) |
| B12 | Backup link, one channel | Open or corrupted | That channel is not heard, or refuses frames (CRC) | Standing by: none. Engaged: that channel stands by, two channels drive | BCU_FLT_LINK_CRC; channel not heard | 2 of 3 channels | MIN | `t_link_in`, `t_mce_backup` |
| B13 | Backup link, all channels of one actuator | Open | The unit cannot see or drive that actuator | No automatic engagement (the unit does not know the state of the primary system) | BCU_FLT_LINK_NONE; BACKUP FCS FAIL | Lanes | MIN while the lanes fly | `t_link_in`, `t_engage_auto` |
| B14 | Unit software | Error | Any | Standing by: at worst B2. Engaged: SFC-12 | Development assurance (level A), small size | - | CAT when engaged | all backup cases |

## 6 Lane monitors

One monitor beside each lane ([lane-monitor.md](../design/lane-monitor.md)), its relay in series
with the lane's engage relay.

| ID | Item | Failure mode | Local effect | Effect on the system and the aircraft | Detection and alert | Compensation | Class | Test |
|---|---|---|---|---|---|---|---|---|
| M1 | Monitor processor | Halts | No status frames; the watchdog disables its trip coil | Its lane flies on, unprotected against a common wrong command | MCE: status not heard for 25 ms; MON FAIL after 1 s | Watchdog: no trip from a halted monitor | MIN (latent part of L8a for that lane) | monitors: their own failures, MON FAIL, the lane flies on |
| M2 | Monitor clock | Runs slow or fast | Its debounce times are wrong | Clock failure latched after 4 frames out of 5 %; it stops checking | MON FAIL | Fail passive | MIN | the same; `MON self-test` (unit) |
| M3 | Monitor gyro or inceptor input | Stale, frozen, out of range, failed, a jump | The centre of the band cannot be computed | It stops checking; never trips | MON FAIL | Fail passive | MIN | the same; `MON sensors` (unit) |
| M4 | Tap frames from one MCE channel | Lost, corrupted, frozen counter | That read-back cannot be trusted | The axes made of it are not checked | Heard bit cleared: MON FAIL for that channel | Fail passive | MIN | `MON read-back` (unit); monitors: their own failures |
| M5 | Monitor software or arithmetic | Wrong result | Known-answer test fails | Latched failed until restart; never trips | MON FAIL | Continuous known-answer test | MIN | `MON self-test`, `MON fail passive` (unit) |
| M6 | Monitor | **Trips a correct lane** (false trip) | Its relay opens | The lane is cut off; two lanes fly on (as L1); latched until the ground | MON TRIP | 2 of 3 lanes; MON RESET on the ground | MIN | every case of the suites runs with the monitors and fails on a trip: none (lane-monitor.md section 13.1) |
| M7 | Monitor relay | Welded closed | It cannot cut its lane off | **Latent**; with L8a, that lane keeps driving the wrong command and the backup does not engage: back to L8b | Relay test at every start; the monitor finds it when it trips (MON FAIL) | Relay test at start | MAJ (latent, one flight) | monitors: their own failures (welded relay) |
| M8 | Monitor relay | Opens by itself, or a coil fails | The lane is cut off | As L1 | Relay failure: MON FAIL; the lane's relay open | 2 of 3 lanes | MIN | `MON relay` (unit) |
| M9 | Monitors, common software | The three trip correct lanes at once | No lane drives | As L7: the backup engages by itself | MON TRIP x 3, BACKUP FCS | Backup unit | HAZ (as L7) | no such trip in any case (section 13.1); development assurance level A, 695 lines |
| M10 | Monitors, common software | None of them trips | The protection is not there | As L8b for every error | Not detected | Development assurance; known-answer tests | MIN until L8 | the runaway cases |
| M11 | MON RESET discrete | Stuck closed | A trip would clear on the ground only | None in the air (the reset is refused with weight off wheels) | - | Ground only | MIN | `MON reset` (unit) |

## 7 Summary

- 70 failure modes. Single failures with a catastrophic effect: **A5** (ram jam: mechanical,
  outside this assessment), **A8** (both hydraulic systems: two failures, listed for
  completeness), **A10** (common MCE firmware) and **L8b near the ground** (a common wrong
  command inside the band of the lane monitors: a drift or a frozen command). L8a (outside the
  band, now from the reference runaway of 0.05/s up) is cut off without the pilot; from 0.2/s the
  backup has the actuators within 0.55 s with at most 1.9 deg of upset, and the scripted pilot
  recovers every case of the runaway table, in the cruise, the hover and on the approach.
  B4 and B14 are catastrophic only once the backup is engaged, that is after the loss of the
  three lanes.
- Failures that stay hidden: **B9** and **B10** (the guarded switch open, the unit's
  weight-on-wheels discrete stuck). Both need a pre-flight test, which is not built. **M7** (a
  monitor's relay welded) is hidden for one flight at most: the monitor tests its relay at every
  start on the ground.
- Every other row is detected, announced, and shown by a test.
