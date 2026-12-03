# Common cause analysis

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-CCA | Draft A | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. There is no aircraft installation: the zonal part states assumptions, not findings. |

The fault trees ([FTA.md](FTA.md)) treat the three lanes, the backup control unit, the buses and
the actuator channels as independent. This analysis asks what they have in common, in the three
parts usual for ARP4761: common mode analysis, zonal safety analysis, particular risks.

## 1 Common mode analysis

For each pair of things that the trees put under an AND, what is the same in both, and what
stands against it.

### 1.1 The three primary lanes

| What is common | How much | What a common error does | What stands against it | Left over |
|---|---|---|---|---|
| Requirements (one SRS) | All <!--n:hlr_lanes-->338<!--/n--> high-level requirements of the lanes (HLR-AZOS, HLR-FCS, HLR-HAL) on <!--n:date-->2026-12-03<!--/n--> | The three lanes do the same wrong thing, correctly | Reviews; the backup unit has its own <!--n:hlr_pre:BCU-->18<!--/n--> requirements and the lane monitors their own <!--n:hlr_pre:MON-->16<!--/n-->, written for a different, simpler function | A wrong requirement that also holds for the backup (the swashplate geometry, the sign of a control) |
| Source code other than the control laws | <!--n:loc_common sp-->32 220<!--/n--> of <!--n:loc_lanes sp-->33 555<!--/n--> lines (<!--n:pct_common-->96.0<!--/n--> %, on <!--n:date-->2026-12-03<!--/n-->; without the generated headers): kernel, port, HAL drivers, voting, modes, mission, engine control, health | Halt, exception, deadline overrun in all three (CM-SW-L); or the same wrong command (CM-SW-E) | Level A development; **the backup control unit**: automatic for CM-SW-L; for CM-SW-E **the lane monitors** (1.3), which cut the three lanes off when the command leaves their band, then the backup by itself; below the band the pilot | **CM-SW-E inside the band depends on the pilot** (gap G1, narrowed) |
| Control laws | <!--n:loc_laws sp-->1 335<!--/n--> lines (978 before the envelope of 2026-12-02), three implementations (float, Q16.16, state space) | A coding error in one law makes that lane disagree and be outvoted | Dissimilarity, cross-lane monitor | An error in what the three laws are asked to do |
| Compiler, processor type | The same for the three | Wrong code generated three times | Not addressed in this project (host build) | Open; option D of the options note |
| Parameter and fault databases (`params/`, `faults/`) | One set of generated headers | A wrong gain or threshold in the three | Range checks at build time, tests against the model | A wrong value inside its range |
| Data loaded in flight (route, obstacles) | The same upload to the three | The same wrong route | CRC, validation and cross-lane agreement of the upload; the pilot can take over | A valid but wrong route |
| Sensors by type | One AHRS, air data, GNSS and radar altimeter type; one unit per lane | The same wrong value three times passes the vote | Raw-data monitors, law reversion, the pilot's inceptors keep authority, DIRECT LAW switch, the backup uses none of these sensors | Slow common drift within the monitors (FMEA S10, gap G6) |
| Mode logic and crew inputs | Voted buttons and switches | - | Majority of three | - |

### 1.2 Primary lanes and the backup control unit

The backup unit exists to break the common modes of 1.1. What it still shares with the lanes:

| What is common | What stands against it | Left over |
|---|---|---|
| Source code | **None shared.** `apps/backup` includes only its own headers and the type names of `azos_types.h`; a unit test reads its source for any other include. No kernel, no HAL, no floating point | The type-name header (15 typedefs) and the port's basic types it includes |
| Sensors | Its own gyros and inceptor sensors, on its own interface; it uses no attitude, air data, GNSS or radar height | The inceptors themselves (the grips and their mechanics) are one set |
| Data from the lanes | None. From the MCE: "a lane drives me" and the ram position | A wrong ram position from all three channels of an actuator shifts the trim (it does not engage or disengage anything) |
| Path to the actuators | Its own link to every MCE channel | **The MCE channel itself**: processor, firmware, power stage (1.4) |
| Electrical power | Essential bus | **Shared with lane C.** One bus failure takes lane C and the backup; lanes A and B remain. A bus of its own, or a second feed from the battery bus through a diode, would remove this |
| Arithmetic and tools | Integer only, against float and Q16.16 | The same compiler and host in this project |
| Engagement logic | In the unit (when) and in the MCE (whether to follow) | Both use "is a lane driving": a channel that wrongly reports "driven" on every actuator blocks the automatic engagement; the guarded switch does not depend on it |
| The people and the review | - | The same author and no independent review in this project |

### 1.3 Primary lanes and their monitors

The lane monitors ([lane-monitor.md](../design/lane-monitor.md)) exist to break CM-SW-E. What each
monitor still shares with its lane:

| What is common | What stands against it | Left over |
|---|---|---|
| Source code | **None shared.** `apps/monitor` includes only its own headers and the type names of `azos_types.h`; the unit test `MON source` reads its source for any other include and counts its lines (<!--n:loc_monitor sp-->1 227<!--/n--> in four files, <!--n:loc_monitor_code-->754<!--/n--> without comments and blank lines). No kernel, no HAL, no floating point, no shared library with the backup unit either | The type-name header |
| Requirements | Its own <!--n:hlr_pre:MON-->16<!--/n--> (HLR-MON); the band is a bound on the law, not the law | **The direct law and the swashplate mixing** are the lanes' requirements, restated: an error in them is in the centre of the band too |
| Sensors | Its own receivers and converters | **The lane's gyros and inceptor sensors themselves**, deliberately: the monitor judges the command against what the lane was told. A wrong rate or stick position moves the centre with the command (gap G6 for the gyros) |
| What it checks | The command the MCE channel took, after the bus and the channel's decoding (tap frame) | The MCE firmware that sends the tap and the servo loop after it (1.4, G4) |
| Timing | A 5 ms frame against the lanes' 6.25 ms; its own oscillator, checked every frame; its own watchdog | - |
| Electrical power | In the simulator the monitor is powered with its lane | A lane and its monitor are lost together: as the loss of the lane |
| The three monitors | The same software in the three | **CM-MON**: an error common to the three monitors could trip three correct lanes (the backup then takes over, as CM-SW-L) or keep them all from tripping (back to the pilot). Level A, small enough for a line-by-line review; no false trip in any of the <!--n:cases-->695<!--/n--> test cases |
| Arithmetic and tools | Integer only | The same compiler and host in this project (G9) |
| The people and the review | - | The same author and no independent review in this project |

### 1.4 Motor control electronics

Twelve channels (three per actuator) run one firmware; here it is part of the simulator
(`sim/mce.c`). It is common to the three lanes **and** to the backup path, and it holds the
arbitration between them. A common error there is a single point for both top events (CM-MCE).
Nothing in the architecture stands against it. A real design would use channels of two designs,
or give the backup a direct mode that does not pass through the channel's processor. **Gap G4.**

### 1.5 Electrical power

| What is common | What a common failure does | What stands against it | Shown by |
|---|---|---|---|
| The battery bus ties DC BUS 1 and DC BUS 2 | A short on one bus pulls the others down until the tie opens (29 ms; 59 ms for the battery bus) | Selective protection; every lane and the backup hold up for 200 ms | elec: DC BUS 1 / DC BUS 2 / essential bus / battery bus short |
| Each generator on its own engine | A double engine failure takes both generators | The battery (28.5 min), while the aircraft autorotates | elec: battery only; dual engine failure: autorotation entry |
| Essential bus | Lane C, backup unit, PFD and CAS display | Lanes A and B on other buses; the other displays | elec: essential bus short |
| Ground returns, the electrical power monitor | A wrong electrical indication in the three lanes | Each lane measures its own supply itself; the monitor's data are used for alerts only | elec unit cases |
| Hold-up capacitors of one design | Shorter hold-up than specified in all lanes: a bus fault clearing in 29 to 59 ms would restart the lanes on the affected buses | Margin: 200 ms against 59 ms. The value is assumed, not from a unit | - (gap G7) |
| The supply dip while a bus fault is cleared reaches every bus | Every MCE power stage is off for 29 to 59 ms, on all three lanes' channels at once | The lanes and the MCE logic ride through. The backup unit must not read the dip as "no lane drives": found by test (it engaged), corrected in the channel's status flag | elec: battery bus short; backup: power interrupts |
| Engine control and the lanes | Until 2026-12-03 the loss of the three lanes was also the loss of the engine control. Now each engine has its own control unit (no source shared with the lanes), which governs alone when the lanes are silent. New common cause: one software in the four channels of the two units | Each unit checks and bounds the lanes' supervision; the hydromechanical reversion governor of each fuel metering unit (no software, tested at every start) answers the units' common software; hard-wired fuel shut-off | backup: three lanes halt (rotor 96 to 107 %); gap G3 |

No single electrical failure in the model removes more than one lane; the unit case "elec feed
table" checks every single failure and every pair (36 pairs: none removes all three lanes; three
leave one).

## 2 Zonal safety analysis: assumptions

There is no airframe, so no zone can be inspected. The independence claimed in the trees holds
only if an installation keeps these rules; each is an **assumption to be made a requirement**:

| ID | Assumption |
|---|---|
| Z1 | The three lanes are in separate boxes or separated compartments; no single connector or harness carries the signals of two lanes. |
| Z2 | The backup control unit is not in the bay of the lanes, and its harness to the MCE (the backup link) runs apart from the lanes' CAN-A harnesses. |
| Z3 | The backup unit's gyros and inceptor sensors are separate parts with their own wiring, not second outputs of the lanes' sensors. |
| Z4 | DC BUS 1, DC BUS 2 and the essential bus are in separate distribution boxes; the feeders of the three lanes do not share a bundle. |
| Z5 | The two poles of the guarded BACKUP FCS switch are wired by different routes to the unit and to the MCE. |
| Z6 | The three MCE channels of an actuator are on separate boards with separate supplies (lane A, B, C buses), as the feed table says. |
| Z7 | Hydraulic systems 1 and 2 do not share a line, a reservoir or a zone where one burst reaches both. |
| Z8 | The battery and its contactor are outside the zones of both generators' feeders. |
| Z9 | No fluid line runs above the avionics bays. |

## 3 Particular risks: assumptions

| Risk | What it could take together | Assumption or state |
|---|---|---|
| Lightning, HIRF | Lanes, backup unit, MCE | Qualification of each unit (DO-160 sections 20 and 22) and shielding; not addressed here. The lanes' restart in flight (1.2 to 2.0 s) and the backup's (armed after 1 s) are what the software offers after an upset that resets everything; all together that is SFC-26 |
| Engine or rotor burst, bird strike | Harness routes | Z1, Z2, Z4 |
| Fire in the avionics bay | Lanes | Z2: the backup elsewhere |
| Loss of cooling | Lanes together | Not modelled |
| Software loading error | The same wrong load in the three lanes | Program memory test at power-up (PBIT); the backup has its own part number |
| Maintenance error | The same wrong rigging or the same connector swapped in the three lanes | Rigging and IBIT on the ground; the IBIT channel test; not analysed further |
| Icing of the air data probes | Air data of the three lanes | Heater monitors; fall-back of the forward-flight law to ground speed (shown by test) |
| GNSS interference | GNSS of the three lanes | Navigation coasts; unstable-approach monitor; the pilot |

## 4 Findings

| ID | Finding | Where it goes |
|---|---|---|
| G1 | A wrong command common to the three lanes is removed only by the pilot. **Narrowed** (2026-12-02): the lane monitors cut the three lanes off when the command leaves their band and the backup engages by itself. With the normal law kept to an envelope and the band narrowed (same day), that is every runaway from the reference one (0.05/s: backup at 1.31 to 1.48 s, 7.4 to 7.8 deg) up (from 0.2/s: within 0.55 s, at most 1.9 deg), all recovered by the scripted pilot; a drift slower than the trim (0.005/s: 12.9 deg in 8 s) and a frozen command are still removed only by the pilot. New common element: the lanes now carry the monitor's band (HLR-FCS-333), one requirement implemented in the lanes and in the monitor | Lane monitors built (option B); normal law with an envelope ([lane-monitor.md](../design/lane-monitor.md) section 15) |
| G4 | The MCE firmware is common to all channels and to both paths | Follow-up: backup direct mode outside the channel's processor |
| G6 | A wrong value common to one sensor type passes the vote | Follow-up: analytic monitors across sensor types |
| G7 | The hold-up time is an assumed value | To be taken from a real power supply |
| G8 | The backup unit shares the essential bus with lane C | Follow-up: a second feed for the unit |
| G9 | Same compiler and host for the lanes and the backup | Target hardware; option D |
