# Failure conditions and the tests that show the behaviour

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-VM | Draft A | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. |

Every failure condition of the FHA ([FHA.md](FHA.md)) against the closed-loop scenario test that
injects its causes and checks what the aircraft and the crew get. A scenario test flies the
three lanes, the backup unit, the motor control electronics, the electrical system and the
helicopter model together (`tests/scenarios`, run by `make test`; the names are those of the
test list, shortened where several cases of one family are meant). "Fly it" names the ground-station scenario (`scenarios/*.scn`, SCENARIOS tab) with
which a pilot can see the same failure. The numbers are the pass criteria of the test, with the
value measured today in brackets.

## 1 Matrix

| Failure condition | Shown by (scenario test) | Pass criteria (measured) | Fly it | Gap |
|---|---|---|---|---|
| SFC-01 Total loss of flight control | Not reachable by one failure: every single failure below leaves a command source. Combinations: [FTA.md](FTA.md) tree 1 | - | - | G4, G5 |
| SFC-02 Three lanes lost, backup engaged | backup: three lanes halt in the hover, automatic engagement, landing | backup has the actuators within 100 ms (70 ms), actuators not driven for less than 60 ms (48 ms), command step below 0.02 (0.0088), attitude within 1 deg in 2 s (0.28 deg); touchdown below 1.5 m/s down (0.17) and 1.5 m/s over the ground (0.16) | `backup_halt_hover` | G2, G3, G11 |
| | backup: three lanes halt on the approach, automatic engagement, landing | the same limits (70 ms, 48 ms, 0.0102, 0.67 deg); touchdown 0.16 m/s down, 0.53 m/s over the ground after 77 s | `backup_halt_approach` | |
| | backup: no lane engaged with two lanes alive | backup engaged, the lanes alive show BACKUP FCS (80 ms, 1.22 deg) | - | |
| | backup: engagement transients in hover, cruise and approach | six engagements: attitude within 2 deg (0.14 to 0.69 deg), rates below 5 deg/s (0.4 to 0.7) | - | |
| | backup: how it flies: inceptors untouched, rough air; backup: how it flies: a slower pilot | attitude within 10 deg for more than 10 s with the inceptors untouched (60 s); landing in 8 m/s of wind with turbulence; landing with a pilot delay of 0.40 and 0.60 s (at 0.80 s: oscillation, reported, not a pass) | - | G11 |
| SFC-03 Erroneous control not removed | Not shown: it is the case the tests below avoid | - | - | **G1** |
| SFC-04 Erroneous common command removed by the pilot | backup: frozen command of three lanes in the cruise, guarded switch, landing | no lane notices in 3 s (1.4 deg of attitude); after the switch the backup has the actuators within 50 ms (20 ms), command step below 0.02 (0.0038); landing from the cruise 0.19 m/s down, 0.53 m/s over the ground after 120 s | `backup_frozen_cruise` | |
| | backup: runaway command of three lanes in the cruise, recovery by reaction time | recovered to within 3 deg and 3 m/s of the cruise when the backup is selected within 2.0 s (upset 4.5 deg after 1.0 s, 13.2 deg after 1.5 s, 27.7 deg after 2.0 s; 43.9 and 60.1 deg after 2.5 and 3.0 s, reported only) | `backup_runaway_cruise` | **G1** |
| SFC-05 Erroneous common command near the ground | **No test**: no reaction time is short enough | - | - | **G1** |
| SFC-06 Erroneous command of one lane | lane hardover: 2oo3 disconnect, flight continues | the lane is disconnected, the flight continues | `lane_hardover_turn` | |
| SFC-07 Loss of one lane | lane halt: watchdog disengages it; lane power cycle and FCC reset re-engage; buses: CAN bus-off disengages the lane, recovery after the fault | two lanes engaged | - | |
| SFC-08 Loss of two lanes | elec: worst combination, both DC buses lost, one lane on the battery | one lane engaged in the NORMAL law; height within 1.1 m in the cruise | `elec_worst_case` | |
| SFC-09 Loss of the backup, announced | backup: failures of the unit, no take-over from healthy lanes, BACKUP FCS FAIL; backup: power interrupts, essential bus lost, battery only | BACKUP FCS FAIL within 1.5 s of a halt of the unit, of a failure of its gyros or its inceptor converter, and of the loss of the essential bus; not before 0.9 s | `backup_unit_fail` | |
| SFC-10 Loss of the backup, latent | **No test**: guarded switch open circuit, weight-on-wheels discrete stuck at "ground" (unit cases show what each does) | - | - | **G5** |
| SFC-11 Inadvertent engagement of the backup | backup: failures of the unit (the unit sends engaged hard-over frames for 3 s); backup: power interrupts (every bus low for 59 ms: no engagement); unit case `t_mce_backup` (the same with one lane lost) | no channel follows; ram movement below 0.01 (0.004) | `backup_unit_fail` | The guarded switch closed by mistake: the guard only |
| SFC-12 Erroneous backup command while engaged | **No scenario** (the unit's software is the only barrier). Unit cases of the law, the mixing, the trim and the link (`test_bcu.c`) | - | - | G10 |
| SFC-13 Backup does not engage | Unit cases `t_engage_auto`, `t_link_in`: armed only after the lanes drove every actuator; airborne; every actuator heard | - | - | G5 |
| SFC-14 Step at the hand-over or at a re-engagement | backup: engagement transients in hover, cruise and approach; backup: guarded switch with healthy lanes, landing, reset on the ground only; elec: power interrupts, ride-through, shutdown, restart and rejoin | backup: command step below 0.02, 0.03 in a descent (0.0025 to 0.0102). Lane re-engagement: voted command step below 0.01 (0.0021), attitude below 0.5 deg (0.30) | - | A step of 0.0187 in the tail servo command when a restarted lane's sensors join the vote (follow-up of the electrical work) |
| SFC-15 Law reversion | loss of attitude: reversion to DEGRADED law | FCS DEGRADED | `attitude_loss` | |
| SFC-20 One generator | elec: generator failure, the other carries both buses | the other generator below its 160 A rating (140 A), buses above 26 V (26.8 V), no lane event | `elec_generator_failure` | |
| SFC-21 Battery only | elec: battery only, endurance counts down to the end | BATT ONLY at once; endurance 28.5 min, one minute less per minute; BATT LOW below 5 min; all lanes run to the end | `elec_battery_only` | The crew must land in time |
| SFC-22 One bus | elec: DC BUS 1 short / DC BUS 2 short / essential bus short / battery bus short | the lane on that bus shuts down in order; the others ride through a 29 ms dip (59 ms for the battery bus); two lanes engaged (three for the battery bus) | `elec_bus_short`, `elec_ess_bus_short` | |
| SFC-23 DC BUS 1 and DC BUS 2 | elec: worst combination, both DC buses lost, one lane on the battery; backup: power interrupts, essential bus lost, battery only | lane C engaged, 26 A, 78 min; the backup armed; when lane C then halts the backup has the actuators within 100 ms (70 ms) with the four channels that have power | `elec_worst_case` | |
| SFC-24 Total loss of power | Unit case "elec feed table: one failure removes at most one lane, two never all" | every single failure and all 36 pairs | - | Triple failures not flown |
| SFC-25 Interrupt on one bus | elec: power interrupts, ride-through, shutdown, restart and rejoin; elec: a lane that keeps losing its power is voted failed after three rejoins | 100 ms: no lane event. 170 ms: re-engaged 1.17 s after the cut. 1 s: after 2.04 s | `elec_power_interrupt` | |
| SFC-26 Interrupt on all buses beyond the hold-up | **No test**; no single failure in the model does it | - | - | G7 |
| SFC-27 Wrong electrical indication | Unit cases of the electrical monitors (each with its threshold and persistence, `test_elec.c`) | - | - | Wrong data from the one electrical power monitor not flown |
| SFC-30 Loss of both engines or of the rotor speed | dual engine failure: autorotation entry; freewheel slip: N2 overspeed trip, OEI | (criteria of those tests) | `dual_engine_failure` | Software FHA open item 6 |
| SFC-31 Engine control lost with the lanes | backup: three lanes halt in the hover / on the approach | rotor within 94 to 110 % through the landing (96.1 to 107.0 %) on the assumed reversion governors; below 95 % 4 s after the engine switches are put to OFF | `backup_halt_hover` | **G3** |
| SFC-40 BACKUP FCS not announced | backup: three lanes halt in the hover (no lane alive: MASTER WARNING and the voice from the unit, acknowledged); backup: frozen command (from the lanes) | MASTER WARNING and BACKUP FCS present 2 s after the failure | - | |
| SFC-41 Loss of the flight displays | **No test** of the display path | - | `backup_halt_hover` | **G2** |
| SFC-50 Tail rotor drive | tail rotor drive failure: lower the collective, the fin holds. In review (pull request #82), not in develop: `s_tr_cruise`, `s_tr_hover`, `s_tr_climb_out`, `s_tr_mission`, `s_autorotative_landing` | today: at 50 m/s with the collective lowered by the crew 0.3 s after the failure: heading within 20 deg, attitude below 30 deg, descending, no crash. In review (as stated by its author): detection latched 0.30 to 0.40 s after the failure; flight on the fin at 52 to 65 m/s; automatic autorotative landing | `tail_rotor_drive` | **G13** |
| SFC-52 False tail rotor detection | In review (pull request #82), not in develop: `s_tr_no_nuisance` | - | - | **G13** |
| SFC-53 Tail rotor failure not detected | **No test**: DIRECT law has a warning only; on the backup control unit nothing | - | - | **G13** |
| SFC-51 Tail actuator jam | actuators: ram jam of a swashplate servo and of the tail EMA | ACT TAIL FAIL | `jammed_tail_servo` | |

## 2 Gaps

| ID | Gap | Why it matters | Proposed |
|---|---|---|---|
| **G1** | A wrong command common to the three lanes is not detected on board. The runaway test asserts the recovery only when the backup is selected within 2.0 s, and by then the upset is 28 deg; there is no test near the ground because there is nothing to show | Dominant cut set of the tree "erroneous flight control" | Options note: a command/monitor pair in each lane |
| **G2** | With the three lanes halted the simulator has no attitude display (the standby is fed by the lanes). The landings are flown by a scripted pilot who is given the true attitude | SFC-41; a backup landing in cloud is not shown | A standby instrument model independent of the lanes |
| **G3** | No engine control without the lanes. The landings on the backup rely on reversion governors of the fuel metering units and a hard-wired fuel shut-off that are assumed in the simulator | SFC-31. Without them the first landing ended in a rotor overspeed, and a landing from a descent is not possible | An engine control that does not go with the flight control lanes (software FHA open item 6) |
| **G4** | The MCE firmware is common to all channels and to the backup path; the arbitration is tested at unit level (`t_mce_backup`) and in the scenarios, but the firmware is simulator code | Single point in both fault trees | A backup direct mode outside the channel's processor; MCE firmware developed as airborne software |
| **G5** | Latent failures of the backup: guarded switch open circuit, weight-on-wheels discrete stuck at "ground", a reversion governor that does not take over | SFC-10, SFC-13, SFC-31 | A pre-flight test of the backup (engage on the ground, check the servos follow, reset) |
| G6 | A wrong value common to one sensor type passes the vote | FMEA S10 | Monitors across sensor types |
| G7 | The hold-up time (200 ms) is assumed; an interrupt of all buses beyond it is not tested | SFC-26 | Data of a real supply; a test with all buses interrupted |
| G8 | The backup shares the essential bus with lane C | One failure removes a lane and the backup | A second feed for the unit |
| G9 | The same compiler and host for the lanes and the backup unit in this project | A tool error would be common to both | Target hardware and tool chains; option D of the options note |
| G10 | An error of the backup's own software when it is engaged has no barrier | SFC-12 | Kept small (985 lines, integers, no modes) for review; independent verification |
| G11 | A scripted pilot, not a human: workload and reaction times are those of the script. With a delay of 0.8 s the script oscillates | SFC-02, SFC-04 | Piloted evaluation in the simulator |
| **G13** | Tail rotor drive failure: no detection, no alert and no response by the flight software in develop today; the test relies on a scripted crew action; the hover case is not flown. A detection and response function is in review (pull request #82; [FHA.md](FHA.md) section 5, as stated by its author). Its stated limits remain when it is merged: hard landing or crash from a hover between about 13 m and 280 m (only 3 m and 30 m are regression tests); touchdown above the skid limit with more than 5 m/s of tail wind; no response in the DIRECT law, on the backup control unit, or for a stuck tail rotor control; a false detection in the hover removes engine power (SFC-52) | SFC-50, SFC-52, SFC-53 | Bring these documents up to date at its merge; assess the tail gearbox speed sensor for a common wrong value; regression tests across the hover height band |
| G12 | Double and triple failures are flown only where the FHA names them (both generators, both main buses, two lanes, lanes and then the unit's gyros) | - | - |
