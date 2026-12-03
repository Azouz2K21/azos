# Functional hazard assessment of the flight control system

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-FHA | Draft A | Demonstration project. Illustrative only: not derived from an aircraft-level FHA, not reviewed by safety specialists or a certification authority. |

## 1 Purpose and method

This is the system-level functional hazard assessment of the flight control system as built
after the redundancy work: three primary lanes, the electrical power system that feeds them, and
the independent backup control unit. It follows the style of ARP4761: functions, the ways each
can fail, the effect on the aircraft and the crew, a classification. It does not replace the
software FHA ([../do178c/FHA.md](../do178c/FHA.md)), which gives the software levels and keeps
its own identifiers (FC1 to FC22); the last column says which of those a condition refines.

Classification, with the probability each class calls for in a small rotorcraft programme (per
flight hour; the usual scale of AC 29-2C section 29.1309, used here as an illustration only):

| Class | Effect | Target |
|---|---|---|
| Catastrophic (CAT) | Loss of the aircraft | extremely improbable, 1e-9, and no single failure |
| Hazardous (HAZ) | Large reduction of safety margins, crew at the limit of its capability | extremely remote, 1e-7 |
| Major (MAJ) | Significant reduction of margins or increase of workload | remote, 1e-5 |
| Minor (MIN) | Slight reduction of margins, crew actions well within capability | probable, 1e-3 |

Assumptions (also those of the software FHA):

- A fly-by-wire helicopter with **no mechanical reversion**. The swashplate servos and the tail
  rotor actuator are moved only by their motor control electronics (MCE).
- One pilot, visual conditions for the backup landing (the backup has no attitude hold and the
  simulator's standby instrument is fed by the lanes).
- Structure, rotor, the actuators' mechanical parts and the hydraulic supplies are outside this
  assessment except where a failure changes what the flight control system must do.
- Flight phases: ground, hover and low speed (H), cruise (C), approach and landing (A).

## 2 Functions

| ID | Function | Carried by |
|---|---|---|
| SF1 | Control the main and tail rotor from the inceptors | lanes (P0), MCE, actuators; backup control unit |
| SF2 | Augment stability and handling, protect the envelope | lanes (P0) |
| SF3 | Hold and fly upper modes and missions | lanes (P0) |
| SF4 | Manage the redundancy of SF1 (vote, monitor, engage, hand over to the backup) | lanes (P0), MCE, backup control unit |
| SF5 | Supply electrical power to SF1 to SF4 and SF7 | generators, battery, buses, power supplies |
| SF6 | Control the engines and the rotor speed | lanes (P1) |
| SF7 | Tell the crew (alerts, displays) | lanes (P2, P3), backup unit annunciator |
| SF8 | Counter the main rotor torque (tail rotor and its drive) | tail rotor drive, tail actuator, lanes |

## 3 Failure conditions

| ID | Function | Failure condition | Phase | Effect on the aircraft and crew | Class | Software FHA |
|---|---|---|---|---|---|---|
| SFC-01 | SF1 | **Total loss of flight control**: no lane and no backup drives the actuators | all flight | The rotor controls are free; loss of the aircraft | CAT | FC1 |
| SFC-02 | SF1 | Loss of the three primary lanes, **backup engaged** | all flight | Direct law with rate damping: no hold, no protection, no upper mode. Flight displays lost when the lanes are dead. Landing as soon as possible, high workload | HAZ | FC1, FC5 |
| SFC-03 | SF1 | **Erroneous control not removed**: a wrong servo command (hardover, runaway, oscillation, frozen) reaches the actuators and stays | all flight | Loss of control or structural overload | CAT | FC2 |
| SFC-04 | SF1 | Erroneous control from the primary system **removed by the pilot** selecting the backup, **or by the lane monitors** (the three lanes cut off, the backup engages by itself) | C, H at height | An upset limited by the pilot's reaction, or by the monitors' trip time (0.6 to 1.5 s), then SFC-02. A runaway that raises the collective also takes the engines over their torque limit: 5.6 % over, 0.25 s above the limit + 2 % (measured 2026-12-03 at a runaway of 2 per second, with the anticipation of the units' torque topping, HLR-ECU-023; before it 21 % for 0.5 s, and 23 % with the engine control in the lanes). That is under the lanes' overtorque fault (the limit + 2 % for 0.5 s), so no fault is logged; whether a peak of 5.6 % calls for an inspection is the engine supplier's to say (no transient rating in the project's data) | HAZ | FC2 |
| SFC-05 | SF1 | Erroneous control from the primary system common to the lanes **close to the ground** | A, H low | No time to recognise and select the backup: ground contact | CAT | FC2 |
| SFC-06 | SF1 | Erroneous command of **one** lane | all | Outvoted and disconnected by the other two; a transient within limits | MIN | FC3 |
| SFC-07 | SF4 | Loss of one lane (any cause) | all | Two lanes fly on; no effect on handling | MIN | FC3 |
| SFC-08 | SF4 | Loss of two lanes | all | One lane flies on, the backup stands by; land as soon as practical | MAJ | FC3 |
| SFC-09 | SF4 | Loss of the backup control unit, **announced** | all | No effect while the lanes are healthy; the protection against a common error is gone | MIN | - |
| SFC-10 | SF4 | Loss of the backup control unit, **not announced** (latent) | all | As SFC-09, and the crew may select a backup that is not there | MAJ | FC22 |
| SFC-11 | SF4 | **Inadvertent engagement of the backup** with healthy lanes (unit, switch or MCE failure, or a supply dip read as the loss of the lanes) | all flight | Loss of the normal law without cause: SFC-02 | HAZ | FC21 |
| SFC-12 | SF4 | **Erroneous command of the backup unit while engaged** | all flight | The only means of control is wrong: loss of the aircraft | CAT (with SFC-02 as its condition) | FC20 |
| SFC-13 | SF4 | Backup does not engage when the three lanes are lost | all flight | SFC-01 | CAT | FC20 |
| SFC-14 | SF4 | Step or loss of control at the hand-over to the backup, or at the re-engagement of a restarted lane | all flight | Transient; loss of control if large near the ground | HAZ | - |
| SFC-15 | SF2 | Reversion to the degraded or the direct law of the lanes | flight | Workload; no attitude hold | MAJ / HAZ | FC4, FC5 |
| SFC-16 | SF4 | **A lane cut off by its monitor without cause** (false trip); the three at once by an error common to the monitors | all flight | One lane: as SFC-07. Three: SFC-02 | MIN (one); HAZ (three) | - |
| SFC-17 | SF4 | Loss of a lane monitor: announced (MON FAIL), or latent (its relay cannot open) | all | None until a common wrong command; then that lane is not cut off and the backup does not engage by itself: SFC-04, SFC-05 | MIN announced; MAJ latent | - |
| SFC-20 | SF5 | Loss of one generator | all | The other carries both buses; no lane affected | MIN | - |
| SFC-21 | SF5 | Loss of both generators (**battery only**) | flight | All lanes powered for about 28 min; land within the endurance shown | HAZ | - |
| SFC-22 | SF5 | Loss of one bus (DC BUS 1, DC BUS 2 or the essential bus) | all | One lane lost; with the essential bus also the backup unit and the PFD | MIN (MAJ for the essential bus) | - |
| SFC-23 | SF5 | Loss of DC BUS 1 **and** DC BUS 2 | flight | One lane and the backup on the battery, about 78 min | HAZ | - |
| SFC-24 | SF5 | **Total loss of electrical power** to the lanes and the backup | flight | SFC-01 | CAT | - |
| SFC-25 | SF5 | Power interrupt on one bus | all | Up to 150 ms: no effect. Longer: one lane restarts and rejoins in 1 to 2 s | MIN | - |
| SFC-26 | SF5 | Power interrupt on all buses longer than the hold-up (200 ms) | flight | All lanes and the backup restart together: SFC-01 for the restart time | CAT | - |
| SFC-27 | SF5 | Wrong electrical indication (endurance, bus state) | flight | Crew lands too late or without need | MAJ | - |
| SFC-30 | SF6 | Loss of control of both engines, or of the rotor speed | flight | Autorotation, or rotor overspeed | CAT | FC9, FC12 |
| SFC-31 | SF6 | **Loss of engine control with the lanes** (SFC-02 by halt). Since 2026-12-03 the engine control is not in the lanes: each engine's control unit governs alone when the lanes are silent (limits, OEI logic and relight kept). The condition is now the loss of **both channels of a unit**, or of the four by their common software | flight; flight on the backup | One unit lost: that engine on the reversion governor of its fuel metering unit (droop, no torque or temperature limit, no restart), the other normal: ENG n FUEL REV. Both units lost: both on reversion, rotor 96.3 to 106.9 % through a landing on the backup. Without the reversion governors: rotor overspeed or droop | HAZ with the governors, CAT without (classification unchanged; the loss of one unit alone is not classified separately here) | FC9 |
| SFC-40 | SF7 | BACKUP FCS not announced when the backup flies | flight on the backup | Crew flies a direct law believing it has holds | HAZ | FC14 |
| SFC-41 | SF7 | Loss of the flight displays with the lanes | flight on the backup | Attitude by outside view only | MAJ in visual conditions (CAT in cloud) | FC13 |
| SFC-50 | SF8 | Loss of the tail rotor drive | all flight | No anti-torque: yaw to the right. At speed the fin holds the heading with reduced power; the landing is an autorotation or a run-on. In the hover the aircraft spins unless the torque is removed at once | HAZ in the cruise, CAT in the hover (between about 13 m and 280 m even with the response of section 5) | - |
| SFC-52 | SF8 | **False detection of a tail rotor drive failure** (with the response of section 5) | hover, low speed | The engines go to flight idle and the aircraft enters an autorotative landing with a healthy tail rotor | HAZ; CAT from the hover heights where the autorotative landing is hard | - |
| SFC-53 | SF8 | Tail rotor drive failure not detected, or detected late | all flight | As SFC-50 without the response: the pilot alone | as SFC-50 | - |
| SFC-51 | SF8 | Jam or loss of the tail actuator | all flight | Fixed tail rotor pitch | HAZ | - |

## 4 What the classification asks of the architecture

- **SFC-01, SFC-03, SFC-12, SFC-24 (CAT):** no single failure, and no combination that is not
  extremely improbable. The fault trees ([FTA.md](FTA.md)) show which combinations remain.
- **A single software error may be common to the three lanes**; the lanes' software is level A
  and that alone is not taken as sufficient: SFC-01 by a common error is answered by the backup
  control unit (automatic), SFC-03 by a common error only by the pilot (SFC-04, SFC-05).
  This is the main finding of the assessment; see [CCA.md](CCA.md) and the options note.
- **The backup control unit carries SFC-12**: its software is level A, and it must not be able to
  cause SFC-11 by itself. The arbitration in the MCE (a channel follows the unit only when no
  lane drives the actuator, or with the guarded switch) gives that.
- **SFC-13 and SFC-10** make the availability of the backup a monitored item (BACKUP FCS FAIL).
- **SFC-26** sets the requirement that no single power failure interrupts more than one bus
  for longer than the hold-up time: the feed table and the selective protection of
  [electrical-power.md](../design/electrical-power.md).
- **SFC-31** showed that the backup flight control is of use only if the rotor speed is still
  governed when the lanes are lost. Answered on 2026-12-03 (gap G3): an engine control unit per
  engine that governs alone without the lanes, and behind it the reversion governor of each fuel
  metering unit as a defined function (HLR-ECU-016), tested at every start and announced
  ([engine-control-units.md](../design/engine-control-units.md)). The reversion governor itself
  is still assumed and not a supplier's.
- **SFC-50** (tail rotor drive) has no redundancy to manage: the flight control system can
  only help the pilot with the right response (section 5).

## 5 Tail rotor drive failure: the response merged with pull request #82

Since pull request #82 (merge commit 6546fbf, 2026-12-02) the flight software detects a tail
rotor drive failure, alerts the crew and responds by itself (HLR-FCS-230 to 239; design note
[tail-rotor-failure.md](../design/tail-rotor-failure.md)). The rows below were checked against
the code and the tests in develop.

| | In develop |
|---|---|
| Requirements | HLR-FCS-230 to 239: detection, vote and latch, alerting, yaw channel, flight under power, autopilot modes, hover and low speed, mission, automatic autorotative landing, engines to idle |
| Detection | Two kinds of evidence, both needed: the tail gearbox output speed more than 15 % below the rotor speed for 100 ms (`FCS_DRV_TR_SPD_DIFF`, `FCS_DRV_TR_SPD_MS`; a new sensor on the drive-train CAN message 3), **and** the yaw not answering the tail servo (yaw rate 8 deg/s above its command while the servo stands 0.12 of its travel against it, for 100 ms). Without the speed sensor the yaw evidence alone, with stronger thresholds. Each lane's detection is exchanged over the CCDL (layout version 5) and latched 2 of 3 (`TRF_VOTE_MIN`): 0.30 to 0.40 s after the failure in the scenario tests |
| Alerts | TAIL ROTOR (warning, MASTER WARNING, voice), AUTOROT LAND (caution, voice), HOVER UNAVAIL (advisory); fault codes 241 to 245 |
| Crew advice | The alert card of pull request #77 (`advice/cas.ini`): why each of the three alerts came and what to do; AUTOROT LAND and DUAL ENG OUT tell the pilot to flare by hand in DEGRADED law, where the automatic landing does not run |
| Response at or above 36 m/s | The yaw loop goes off in the three laws; flight on the fin under power at 52 to 65 m/s with the track held (`TRF_V_LO`, `TRF_V_HI`), the collective limited by the sideslip, no descent under power below 100 m; HOVER, AUTO T/O and AUTO LAND as a hover landing refused; a mission continues and ends in an automatic autorotative landing; AUTO LAND asks for one at any time |
| Response in the hover, the low-speed law or below 36 m/s | Engines to flight idle at once (`TRF_V_IDLE`), then an automatic autorotative landing (glide, flare, level, slide) |
| Tests | Scenario cases (`tests/scenarios/test_safety_scn.c`): "tail rotor drive failure in cruise", "... in a 3 m and a 30 m hover", "... in the climb-out", "... during a mission", "tail rotor drive monitor: no trip in gusts, pedal steps, engine failures, slow tail servo", "automatic autorotative landing after a failure of both engines". Unit cases `t_tail_evidence`, `t_tail_vote_and_response`, `t_claw_yaw_off` (`tests/unit/test_safety.c`). Fly it: `tail_rotor_drive`, `tail_rotor_hover`, `tail_rotor_hover_30m`, `tail_rotor_climb_out`, `tail_rotor_mission` |

Measured in the scenario tests:

| Case | Result |
|---|---|
| Cruise 50 m/s | yaw rate at most 16 deg/s, attitude 8 deg, sideslip 12.7 deg; track and height held; then AUTO LAND: touchdown 1.7 m/s down, 9.5 m/s over the ground |
| 3 m hover | touchdown 1.55 m/s down, 0.7 m/s over the ground |
| 30 m hover | **hard landing**, 8.0 m/s down, level within 6 deg (asserted: no worse than a hard landing) |
| Climb-out at 25 m/s | touchdown 1.9 m/s down, 9.5 m/s over the ground |
| Mission | on to the end of the route, touchdown 1.8 m/s down, 9.9 m/s, 90 m beyond the landing point |

The limits of the response, carried here as hazards (design note section 9):

| Limit | Consequence | Failure condition |
|---|---|---|
| Hover between about 13 m and 280 m | Hard landing or crash: 3.9 m/s from 15 m, 8 m/s from 30 m, 12.6 m/s from 50 m, crash from 80 m and 100 m, 4.1 m/s from 200 m; it lands from 300 m. Only 3 m and 30 m are regression tests | SFC-50 stays CAT in that band (the helicopter's height-velocity diagram, not a software matter) |
| Tail wind above 5 m/s on the landing track | Touchdown above the 15 m/s skid limit (17.5 m/s with 8 m/s of tail wind): the automatic landing is flown along the track | SFC-50 |
| DIRECT law | Warning from the tail gearbox speed only: the yaw evidence is not evaluated, so no detection and no response | SFC-53 |
| DEGRADED law | Detection, alerts and engines to idle as in NORMAL law, but the landing is the old autorotation law and the pilot flies the flare | SFC-50 |
| Stuck tail rotor control (`fault act tail jam`) | Can be injected and is shown by the servo monitoring (ACT TAIL FAIL); no dedicated response | SFC-51 |
| On the backup control unit | No detection, no alert, no response: the backup has no such function | SFC-50 with SFC-02 |

What this assessment adds to it:

- **SFC-52, false detection.** The response in the hover removes engine power at once. A false
  detection there is itself hazardous to catastrophic. The two independent conditions (shaft
  speed and yaw response) and the 2-of-3 latch stand against it: the speed evidence alone raises
  the warning and no response, and after 3 s it is reported as suspect sensing
  (`FLT_TR_SPD_UNCONFIRMED`). The tail gearbox speed sensor and its CAN message must still be
  assessed for a failure that gives the same wrong speed to the three lanes while the aircraft
  happens to yaw (a gust, a pedal input); "tail rotor drive monitor: no trip ..." shows the
  second part alone does not trip it.
- **Common mode.** The detection and the response are in the software common to the three lanes
  (CCA section 1.1); an error there is of the kind CM-SW-E of the fault trees.
- **Engines to idle** is a command of the lanes to both engines: it joins the engine control
  open item of the software FHA.
