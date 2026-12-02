# Fault trees: loss of flight control, erroneous flight control

| Document | Revision | Status |
|---|---|---|
| AZOS-SA-FTA | Draft A | Demonstration project. Illustrative only: not reviewed by safety specialists or a certification authority. Qualitative trees of the architecture as built; every failure rate is an **assumed** round figure used only to rank the branches. |

## 1 Reading the trees

Each tree is written twice: as a diagram and as an indented list. `AND` needs all its inputs,
`OR` any one. Basic events are in the table of section 2. A basic event marked **CM** is a
common-mode event: one cause that fails several redundant parts at once; it has no rate here
(software errors are controlled by development assurance, not counted) and is carried through
the trees as it stands. Minimal cut sets are the smallest combinations of basic events that give
the top event; a cut set of one event is a single point of failure.

The top events are the two catastrophic failure conditions of the FHA ([FHA.md](FHA.md)):
SFC-01, total loss of flight control, and SFC-03, erroneous control that is not removed.

## 2 Basic events and assumed rates

Per flight hour, for a flight of 1 h unless a latency is given. **All assumed.**

| Event | Meaning | Rate | Detected by |
|---|---|---|---|
| LANE | A lane stops driving its channels (processor, memory, its sensors voted out, its CAN-A, an exception in that lane only) | 1e-4 | the other lanes (CCDL), watchdog, FCC LANE x FAIL |
| LANE-E | A lane sends a wrong command (one lane only) | 1e-5 | cross-lane monitor, 2-of-3 disconnect, MCE wrap-around |
| GEN | A generator off line | 2e-4 | GEN x DISCON |
| BUS | A bus shorted or its feed lost (DC BUS 1, DC BUS 2, ESS, each) | 1e-6 | DC BUS x OFF / ESS BUS OFF |
| BAT | Battery failed or disconnected | 1e-5 | BATT DISCON |
| BCU | Backup control unit lost (processor, power supply, link driver, its inceptor sensors) | 5e-5 | BACKUP FCS FAIL (lanes, through the MCE) |
| FMU | Reversion governor of a fuel metering unit does not take over (latent, 50 h; needed only when no lane commands the engines) | 1e-6, exposure 50 h | nothing on board |
| BCU-L | The same, not announced (the monitor path itself failed), latent up to 50 h | 5e-6, exposure 50 h | pre-flight check only |
| BCU-E | Backup control unit sends wrong engaged frames | 1e-6 | MCE arbitration; BACKUP FCS FAIL |
| WOW | The backup unit's weight-on-wheels discrete stuck at "ground" (latent, 50 h) | 1e-6, exposure 50 h | nothing on board |
| SW-P | Guarded switch pole to the MCE shorted closed (latent, 50 h) | 1e-6, exposure 50 h | BCU_FLT_SWITCH, BACKUP FCS FAIL |
| MCE | One MCE channel lost | 5e-5 | ACT x CH y, lanes |
| MCE-3 | The three channels of one actuator lost, independent causes | (5e-5)^3 | ACT x FAIL |
| HYD | One hydraulic system lost | 1e-4 | HYD x |
| JAM | Ram of a swashplate servo jammed | 1e-9 (design of the servo, outside this assessment) | ACT x JAM |
| PILOT | The pilot does not select the backup in time after a wrong command common to the lanes | 1 near the ground; 0.1 at height (a guess, not a human-factors figure) | - |
| **CM-SW-L** | An error in the software common to the three lanes halts or disconnects all of them | CM | backup unit (automatic) |
| **CM-SW-E** | An error in the software or the requirements common to the three lanes gives the same wrong command in all | CM | nothing on board; the pilot |
| **CM-MCE** | An error in the MCE firmware, the same in all twelve channels, in the primary and in the backup path | CM | nothing |
| **CM-PWR** | One event takes all buses beyond the hold-up time (not found in the model; see [CCA.md](CCA.md)) | CM | - |
| **CM-ENV** | Lightning, HIRF, fire, water in the avionics bay: lanes and backup unit together | CM (zonal assumptions) | - |

## 3 Tree 1: total loss of flight control (SFC-01)

```mermaid
flowchart TD
  T1["SFC-01 no command source drives an actuator, or an actuator cannot follow"]
  T1 --- O1{OR}
  O1 --- P1["P1 no command source"]
  O1 --- P2["P2 an actuator cannot follow"]
  O1 --- CMMCE(["CM-MCE"])
  O1 --- CMENV(["CM-ENV"])
  P1 --- A1{AND}
  A1 --- P11["P11 three lanes lost"]
  A1 --- P12["P12 backup not driving"]
  P11 --- O11{OR}
  O11 --- CMSWL(["CM-SW-L"])
  O11 --- L3["LANE x 3, independent"]
  O11 --- P3["power of the three lanes: P13"]
  P12 --- O12{OR}
  O12 --- BCU(["BCU or BCU-L"])
  O12 --- ESS(["BUS (ESS)"])
  O12 --- WOWN["WOW and guarded switch not used"]
  P2 --- O2{OR}
  O2 --- JAM(["JAM"])
  O2 --- MCE3(["MCE-3"])
  O2 --- HYD2["HYD x 2"]
```

```
SFC-01  OR
  P1 no command source                                    AND
    P11 the three lanes do not drive                      OR
      CM-SW-L                                             common mode
      LANE(A) and LANE(B) and LANE(C)                     3 independent
      P13 power of the three lanes                        OR
        BUS(1) and BUS(2) and BUS(ESS)                    3 independent
        GEN(1) and GEN(2) and BAT                         3 independent
        GEN(1) and GEN(2) and flight continued beyond the battery endurance (28 min)
        CM-PWR                                            common mode
    P12 the backup does not drive                         OR
      BCU, BCU-L                                          loss of the unit, announced or latent
      BUS(ESS)                                            its supply (with lane C)
      WOW and the pilot does not use the guarded switch   automatic engagement inhibited
      (P13 also removes the backup: it is on the essential bus)
  P2 an actuator cannot follow                            OR
    JAM                                                   mechanical single point, by design 1e-9
    MCE-3                                                 the three channels of one actuator
    HYD(1) and HYD(2)                                     swashplate servos without pressure
  CM-MCE                                                  firmware common to all channels and both paths
  CM-ENV                                                  zonal: lanes and backup together
```

Minimal cut sets, by order:

| Order | Cut set | Illustrative probability per hour | Comment |
|---|---|---|---|
| 1 | CM-MCE | - | **Single point (common mode).** The backup path ends in the same MCE processor and firmware as the primary path. Gap G4 |
| 1 | JAM | 1e-9 | Mechanical, by design of the servo (jam-tolerant valve; the ram itself is a single load path) |
| 1 | CM-ENV | - | Depends on the installation: [CCA.md](CCA.md) |
| 2 | CM-SW-L, BCU-L | CM x 2.5e-4 | The case the backup unit was built for; its own loss must be announced. The latent part is what remains |
| 2 | CM-SW-L, BUS(ESS) | CM x 1e-6 | The backup shares the essential bus with lane C |
| 2 | CM-SW-L, WOW (pilot does not select) | CM x 5e-5 x PILOT | Latent stuck discrete: gap G5 |
| 2 | HYD(1), HYD(2) | 1e-8 | Above the target for CAT with these assumed rates: outside this assessment (hydraulic design) |
| 3 | GEN(1), GEN(2), endurance exceeded | 4e-8 x (crew does not land in 28 min) | BATT ONLY and BATT LOW warnings, endurance on the ELEC page |
| 3 | GEN(1), GEN(2), BAT | 4e-13 | |
| 3 | BUS(1), BUS(2), BUS(ESS) | 1e-18 | |
| 3 | MCE-3 | 1.3e-13 per actuator | |
| 4 | LANE x 3, BCU | 5e-17 | Independent hardware failures do not matter; common causes do |

## 4 Tree 2: erroneous flight control not removed (SFC-03)

```mermaid
flowchart TD
  T2["SFC-03 a wrong servo command reaches the actuators and stays"]
  T2 --- O1{OR}
  O1 --- E1["E1 wrong command common to the lanes, backup not selected in time"]
  O1 --- E2["E2 wrong command of one lane not removed"]
  O1 --- E3["E3 wrong command of the backup unit followed"]
  O1 --- E4["E4 wrong data common to the lanes"]
  O1 --- CMMCE(["CM-MCE"])
  E1 --- A1{AND}
  A1 --- CMSWE(["CM-SW-E"])
  A1 --- PILOT(["PILOT"])
  E2 --- A2{AND}
  A2 --- LE(["LANE-E"])
  A2 --- V["vote, 2-of-3 disconnect and MCE force fight all fail: second LANE-E the same way, or CM-SW-L in the monitors"]
  E3 --- O3{OR}
  O3 --- A31["BCU-E and SW-P (latent)"]
  O3 --- A32["BCU-E while engaged: with P11 of tree 1"]
```

```
SFC-03  OR
  E1 wrong command common to the three lanes               AND
    CM-SW-E                                                common mode (software or requirement)
    PILOT                                                  backup not selected in time
  E2 wrong command of one lane not removed                 AND
    LANE-E
    the other two lanes do not disconnect it               OR
      a second LANE-E in the same direction                independent
      an error in the common monitor software              CM-SW-L kind
    (and the two healthy MCE channels of each actuator cannot hold against the third)
  E3 wrong command of the backup unit followed             OR
    BCU-E and SW-P                                         the channels believe the switch is closed
    BCU-E while the backup is engaged                      = P11 of tree 1 and BCU-E
    BCU-E and inadvertent closing of the guarded switch
  E4 wrong data common to the three lanes                  OR
    the same wrong sensor data in the three lanes (one sensor type, one disturbance)
    the same wrong route or parameter data loaded in the three lanes
  CM-MCE
```

Minimal cut sets:

| Order | Cut set | Illustrative probability per hour | Comment |
|---|---|---|---|
| 1 | CM-MCE | - | As tree 1 |
| 2 | **CM-SW-E, PILOT** | CM x (0.1 to 1) | **The dominant set.** The only barrier is a human action with about 2 s to spare in the cruise ([verification-matrix.md](verification-matrix.md), SFC-04) and none near the ground (SFC-05). Gap G1; options note |
| 2 | LANE-E, LANE-E (same direction, same hour) | 1e-10 x (same direction) | Within the target |
| 2 | BCU-E, SW-P (latent 50 h) | 1e-6 x 5e-5 = 5e-11 | SW-P is monitored by the unit (BCU_FLT_SWITCH), so its latency is short in practice |
| 2 | BCU-E, guarded switch closed by mistake | 1e-6 x (human) | The guard |
| 2 | CM-SW-L, BCU-E | CM x 1e-6 | A unit that fails when it is needed |
| 2 | E4, no reversion | not counted | The lanes vote data they each read; one wrong source type passes the vote. Gap G6 |

## 5 Findings

1. **No single hardware failure** of a lane, a bus, a generator, the battery, an MCE channel or
   the backup unit gives either top event. Shown by test for each of them
   ([verification-matrix.md](verification-matrix.md)).
2. **Loss by a common software error of the lanes** (CM-SW-L) is covered by the backup unit,
   automatically, provided the unit's own loss is announced. The remaining exposure is the
   latent part of the unit (BCU-L, WOW).
3. **Erroneous control by a common software error of the lanes** (CM-SW-E) is covered only by
   the pilot. This is the weakest branch of both trees and the reason for the options note.
4. **The MCE firmware is common to every channel and to both paths** (CM-MCE). The arbitration
   that makes the backup independent of the lanes is in that firmware. A real design would give
   the backup a path that does not pass through the channel's processor (an analogue or
   programmable-logic direct mode). Not built here.
5. **Electrical power**: with the assumed rates the loss of all three lanes and the backup by
   power failures is far below the target; the governing case is the battery endurance after a
   double generator failure, which depends on the crew landing in time.
6. **Engines.** Tree 1 ends at the flight controls. With the three lanes lost the rotor is
   governed only by the assumed reversion governors of the fuel metering units (event FMU,
   latent); without them a landing on the backup is not possible from a descent. The engine
   control is therefore part of the same common-mode question as the flight control (software
   FHA, open item 6).
7. **Independent hardware failures are not what limits this architecture**; the common-mode
   events are. The numbers only show that.
