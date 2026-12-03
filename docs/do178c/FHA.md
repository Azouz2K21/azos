# Functional Hazard Assessment (FHA)

| Document | Revision | Status |
|---|---|---|
| AZOS-FHA | Draft A | Demonstration project. Illustrative only: not derived from an aircraft-level FHA, not reviewed by safety specialists or a certification authority. |

## 1 Purpose and assumptions

This is the FHA of the software: it gives each partition its level. The assessment of the system
as built (three lanes, electrical power, backup control unit), with fault trees, an FMEA, a
common cause analysis and the tests that show each failure condition, is in
[../safety/README.md](../safety/README.md).

The FHA identifies the functions of the flight control system, how they can fail, how severe
each failure condition is, and from that the software level (DAL) of each part of the
software. It belongs to the system safety process (in the style of ARP4761), not to DO-178C,
but DO-178C takes its software levels from it.

Assumptions:

- A legacy twin-engine helicopter has its mechanical and hydro-mechanical flight controls
  replaced by full-authority fly-by-wire, and its hydro-mechanical engine fuel controls replaced
  by a dual-channel engine control unit per engine, supervised by the flight control computer
  (until 2026-12-03 the engine control ran in the same computer). There is **no mechanical
  reversion** of the flight controls; each fuel metering unit keeps a hydromechanical reversion
  governor (assumed, [engine-control-units.md](../design/engine-control-units.md) section 8).
- The flight control computer has three lanes; each lane drives the servos through its own
  engage relay. Servos, hydraulics and sensors have their own redundancy, outside the scope of
  this software. The lanes are fed from three electrical buses, so that no single electrical
  failure removes more than one lane; the software's part is to ride through short supply
  interrupts and to leave and rejoin the vote in order when a lane loses its power
  ([electrical-power.md](../design/electrical-power.md)).
- All three lanes run the same software, so a software error can affect all lanes at once.
  The dissimilar control laws reduce this risk for the control-law code only and are not used
  to lower any level.
- A backup control unit with its own software, sensors and path to the actuators flies the
  aircraft with a direct law when no lane drives the actuators, or when the pilot selects it with
  a guarded switch ([backup-fcs.md](../design/backup-fcs.md)). It is not used to lower any level
  either: it changes what the loss of all lanes (FC1) leads to, and gives the crew a way out of
  an erroneous command common to the lanes (FC2). Its own software is level A (it is the only
  means of control when it is engaged).
- Classification uses the usual severity scale: Catastrophic, Hazardous, Major, Minor,
  No safety effect. The mapping to software level is Catastrophic to A, Hazardous to B,
  Major to C, Minor to D, No safety effect to E.

## 2 Functions

| ID | Function | Software |
|---|---|---|
| F1 | Command the main and tail rotor servos from the pilot's inceptors (primary flight control) | P0 |
| F2 | Stability and control augmentation: control laws, law reversion, envelope protection | P0 |
| F3 | Upper modes: holds, navigation, automatic take-off and landing | P0 |
| F4 | Redundancy management: sensor and command voting, lane monitoring, engagement | P0 |
| F5 | Engine control: start, fuel scheduling, limits, failure detection | the engine control units (`apps/ecu`); P1 supervises them, publishes their engine states and monitors |
| F6 | Rotor speed governing | P1 |
| F7 | Crew alerting (warnings, cautions, advisories) | P2, displayed through P3 |
| F8 | Built-in test and fault management | P2 |
| F9 | Ground maintenance: maintenance mode, rigging, initiated BIT, fault log | P2, P3 |
| F10 | Telemetry to the displays and the ground station | P3 |
| F11 | Partitioning, scheduling and health monitoring of all of the above | kernel, port, HAL |
| F12 | Sensing of obstacles ahead that were not uploaded (vision computer, a unit of its own) | vision computer (`apps/vision`) |

## 3 Failure conditions

| ID | Failure condition | Phase | Effect | Class |
|---|---|---|---|---|
| FC1 | Loss of servo commands from all lanes | all flight | loss of control | Catastrophic |
| FC2 | Erroneous servo command (hardover or oscillation) passed to the servos | all flight | loss of control or structural overload | Catastrophic |
| FC3 | Loss of one lane | all | redundancy reduced, no effect on control | Minor |
| FC4 | Reversion to DEGRADED law | flight | higher workload, no attitude hold | Major |
| FC5 | Reversion to DIRECT law | flight | large workload increase, degraded handling | Hazardous |
| FC6 | Loss of upper modes | flight | workload increase | Minor |
| FC7 | Erroneous upper-mode command (for example AUTO LAND or altitude hold) | near the ground | possible ground contact if not detected | Hazardous |
| FC8 | Loss of envelope protection | flight | over-torque or rotor droop possible if pilot exceeds limits | Major |
| FC9 | Loss of control of both engines, or uncommanded shutdown of both | flight | forced autorotation | Catastrophic |
| FC10 | Loss of control of one engine | flight | OEI, landing as soon as practical | Major |
| FC11 | Erroneous fuel command (over-speed, over-temperature, over-torque) on one engine | flight | engine damage, possible engine loss | Hazardous |
| FC12 | Loss of rotor speed governing | flight | rotor droop or over-speed | Hazardous |
| FC13 | Loss of crew alerting | flight | crew unaware of failures | Major |
| FC14 | Misleading or missing warning (engine fail, rotor low, FCS DIRECT) | flight | wrong or late crew action | Hazardous |
| FC15 | Loss or wrong result of BIT and fault management | ground, flight | latent fault not detected; lane redundancy lost unknowingly | Major |
| FC16 | Servos driven by a maintenance function (rigging, IBIT) in flight | flight | loss of control | Catastrophic |
| FC17 | Engine start during maintenance | ground | injury to maintenance personnel | Hazardous |
| FC18 | Loss or error of telemetry, maintenance replies or fault log | all | maintenance information lost | Minor |
| FC19 | Failure of partitioning: a lower-level partition corrupts or starves P0 or P1 | all | any of FC1, FC2, FC9 | Catastrophic |
| FC20 | Erroneous command of the backup control unit while it is engaged, or its failure to engage when no lane drives the actuators | flight without the lanes | loss of control | Catastrophic |
| FC21 | Backup control unit takes the actuators from healthy lanes | all flight | loss of the normal law without cause: direct law, large workload increase | Hazardous |
| FC22 | Loss of the backup control unit not announced | all | the protection against a common error of the lanes is gone unknowingly | Major |
| FC23 | Loss of obstacle sensing, detected (VISION FAIL) | flight | the aircraft flies by the uploaded obstacles and the pilot's lookout alone, as without the function; crew told | Minor |
| FC24 | Erroneous obstacle sensing not detected: an obstacle ahead missed, or a false one reported | flight, near obstacles | missed: the protection the function adds is lost without the crew knowing (collision only if the pilot's lookout also fails); false: an unneeded slow-down, hover or detour, workload | Major |
| FC25 | Loss of the obstacle lidar, detected (LIDAR FAIL) | flight | by day the cameras still look, but wires are seen late or not at all; at night obstacle sensing is lost as in FC23 (VISION FAIL comes too); crew told | Minor |

## 4 Resulting software levels

| Software | Functions | Worst failure conditions | DAL |
|---|---|---|:-:|
| Kernel, processor port, HAL | F11 | FC1, FC2, FC9, FC19 | A |
| P0 FCS | F1 to F4 | FC1, FC2 | A |
| P1 ENGINE | F5 (supervision), F6 | FC9 (wrong supervision of both units: bounded by the units' own checks) | A |
| Engine control units (`apps/ecu`, four channels, one software) | F5 | FC9 (both engines run the same software; answered by the reversion governors) | A |
| P2 HEALTH | F7, F8, F9 | FC14 | B |
| P3 IO | F10, transport for F7 and F9 | FC18 | D |
| Backup control unit (`apps/backup`, its own computer) | F1 without the lanes | FC20, FC21 | A |
| Vision computer | F12 | FC24, FC25 | C |

These are the levels used in [SRS-HLR.md](SRS-HLR.md) and recorded in the partition table of
`apps/fcs/src/fcs_lane.c`, where each partition carries its DAL letter (the kernel checks only
that the letter is A to E).

The vision computer's level C holds because it commands nothing: the lanes check every report
(CRC, counter, age, plausibility, persistence, agreement between lanes) and a vision failure
never removes an uploaded obstacle or makes the aircraft less careful
([vision.md](../design/vision.md) section 1; the lanes' side and its safety argument in
[sensed-obstacles.md](../design/sensed-obstacles.md) section 8). It runs on its own processor, so FC19 does not
arise between it and the lanes.

## 5 Open items

The levels above hold only if no lower-level software can cause a higher-level failure
condition. The current design has data flows that need either a safety argument or a change:

1. **P2 (B) to P0 (A):** power-up BIT result, FCC reset count, maintenance mode, rigging
   command, IBIT servo drive, IBIT engage-relay test and auxiliary pump request.
   *Resolved for FC16 and for the relay test:* P0 now ignores the rigging and IBIT servo drive
   and the IBIT engage-relay test unless its own voted data show weight on wheels and the rotor
   below 5 % (an engine that runs drives the rotor above that), and ignores maintenance mode
   without the maintenance switch (LLR-FCS-OUT-010, `apps/fcs/src/fcs_p0_io.c`, `read_ports`).
   The scenario "health partition fault cannot move servos or disengage lanes in flight"
   corrupts P2 in every lane during a hover: without the interlock the aircraft crashes or all
   lanes disengage; with it nothing happens. *Still to argue:* a spurious FCC reset count only
   clears vote-outs, and a lane re-engages only after its command has agreed with the vote for
   1 s, so a faulty lane cannot re-engage; an erroneous auxiliary pump request has no flight
   effect. These arguments need review.
2. **P2 (B) to P1 (A):** the engine start inhibit. An erroneous inhibit prevents a start on the
   ground (no flight effect); a missing inhibit relates to FC17 (Hazardous, level B), which is
   consistent with P2's level.
3. **P2 (B) to the displays through P3 (D):** the crew alert list travels in the telemetry frame
   sent by P3. A misleading warning (FC14) is Hazardous, so either the display path needs
   level B, or warnings need an independent path that does not depend on P3.
   *Partly resolved:* P2 now drives the MASTER WARNING and MASTER CAUTION lamps and the aural
   alert itself through the HAL (HLR-FCS-074, HLR-HAL-008), so a P3 failure cannot hide a new
   warning: the lamp and the aural alert still come. *Still open:* the text of the alert reaches
   the crew only through P3, and a P3 fault could show a false message; the display path or a
   check of the displayed list against P2 is still needed.
4. **P3 (D) to P2 (B):** maintenance commands from the maintenance port. They are accepted only
   in maintenance mode (interlocks in P2), so the risk is bounded by item 1.
5. **Partitioning (FC19):** AZOS provides time partitioning and port access control but no
   memory protection on the host. A target implementation needs hardware memory protection and
   a partitioning analysis before levels can be mixed on one processor.
6. **Common-mode software error in the engine control (FC9). Reduced, 2026-12-03.** Until then
   both engines were controlled by P1 in the three lanes, and with the lanes halted nothing
   controlled the engines but an assumed reversion governor. Now (gap G3, option G3-B with G3-A):
   - each engine has its own dual-channel engine control unit (`apps/ecu`, level A), which
     shares no source with the lanes and governs alone when the lanes are silent. **The
     requirement "rotor speed governing must not be lost with the flight control lanes" is met**
     (HLR-ECU-006; landings on the backup with the units governing);
   - an error common to the four channels (one software) still takes both engine controls: it is
     answered by the hydromechanical reversion governor of each fuel metering unit, which has no
     software, is a defined function (HLR-ECU-016), is tested at every start (HLR-ECU-017) and
     announced (ENG n FUEL REV, ENG n REV FAIL, ENG n REV UNTESTED).
   *Still open:* the reversion governor and the units' hardware are assumed; a real programme
   needs the engine supplier's fuel control and its failure data. P1 still carries the old
   control law as its model of the engine (it drives nothing in the aircraft); it should become a
   small observer. The supervision the lanes send is a common input to both units: the units
   bound it (NR reference 95 to 105 %, median of the lanes, flags by majority).
7. **Erroneous command common to the three lanes (FC2):** the lanes cannot detect it and the
   backup control unit does not judge the lanes; only the pilot's guarded switch removes it. The
   system safety assessment ([../safety/README.md](../safety/README.md)) treats this as its main finding
   and the options note there proposes a command/monitor pair in each lane.
8. **Motor control electronics:** the arbitration between the lanes and the backup control unit
   (FC21) is in the MCE firmware, which is common to all channels and is simulator code here.

