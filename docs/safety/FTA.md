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
| FMU | Reversion governor of a fuel metering unit does not take over (needed only when both channels of its engine control unit are lost). Since 2026-12-03 found at every start by the pre-flight test of the engine control unit (transfer valve, its position switch and lamp line, N1 held for 3 s): exposure one flight instead of 50 h, unless the crew skips the test, which ENG n REV UNTESTED shows | 1e-6, exposure 1 h (50 h before) | pre-flight test: ENG n REV FAIL; skipped: ENG n REV UNTESTED |
| ECU | Both channels of one engine control unit lost (independent failures: channel, its power, its coil) | 1e-7 | ENG n ECU at the first channel, ENG n FUEL REV at the second (lamps without the lanes) |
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
| **CM-SW-E** | An error in the software or the requirements common to the three lanes gives the same wrong command in all. Split by what the lane monitors see: **CM-SW-E/out**, the command leaves the band (a forward servo runaway from the reference 0.05/s up) and **CM-SW-E/in**, it stays inside or the trim follows it (a drift slower than the trim, a frozen command, an error on a widened side) | CM | /out: the lane monitors, which cut the three lanes off (the backup then engages by itself); /in: the pilot |
| MON | A lane monitor cannot check (processor, clock, its sensors or read-back lost), announced | 5e-5 | MON FAIL (lanes, through the MCE status) |
| MON-R | A lane monitor's relay cannot open (contact welded), latent until the relay test at the next start | 1e-6, exposure 1 h | relay test at start; the monitor when it trips |
| MON-T | A lane monitor trips a correct lane (false trip) | 1e-5 | MON TRIP; the other two lanes fly on |
| **CM-MON** | An error common to the three monitors (one source, one compiler) trips the three correct lanes, or keeps any of them from tripping | CM | trips: the backup engages by itself; no trip: as CM-SW-E/in |
| RECOV | After the hand-over, the backup does not recover the upset of a common runaway (0.9 to 7.8 deg at the hand-over, [lane-monitor.md](../design/lane-monitor.md) section 13.3) | 0.1 at height and 0.3 near the ground: the scripted pilot recovered all 15 cases, the approach ones from 25 m; a script, not a pilot (G11). With the first band (17 to 34 deg) it was 0.7 at height and 1 near the ground | - |
| **CM-MCE** | An error in the MCE firmware, the same in all twelve channels, in the primary and in the backup path | CM | nothing |
| **CM-ECU** | An error in the software common to the four channels of the two engine control units (level A, one source, no source shared with the lanes) stops or misleads both engine controls | CM | stopped: the reversion governor of each fuel metering unit takes over (event FMU), ENG n FUEL REV; a wrong fuel demand of both: the lanes' exceedance monitors and the crew (not removed) |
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
  O11 --- CMMON(["CM-MON (trips)"])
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
      CM-MON (false trips of the three monitors)          common mode of the monitors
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
| 2 | CM-MON, BCU-L | CM x 2.5e-4 | A common error of the monitors that trips three correct lanes is a loss of the three lanes, which the backup takes, as CM-SW-L. No false trip in any of the 578 test cases (lane-monitor.md section 13.1) |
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
  O1 --- E1["E1 wrong command common to the lanes not removed"]
  O1 --- E2["E2 wrong command of one lane not removed"]
  O1 --- E3["E3 wrong command of the backup unit followed"]
  O1 --- E4["E4 wrong data common to the lanes"]
  O1 --- CMMCE(["CM-MCE"])
  E1 --- O1E{OR}
  O1E --- A1{AND}
  A1 --- CMSWEI(["CM-SW-E/in"])
  A1 --- PILOT(["PILOT"])
  O1E --- A1B{AND}
  A1B --- CMSWEO(["CM-SW-E/out"])
  A1B --- RECOV(["RECOV"])
  O1E --- A1C{AND}
  A1C --- CMSWEO2(["CM-SW-E/out"])
  A1C --- MONX["MON or MON-R on any lane, or CM-MON"]
  A1C --- PILOT2(["PILOT"])
  E2 --- A2{AND}
  A2 --- LE(["LANE-E"])
  A2 --- V["vote, 2-of-3 disconnect and MCE force fight all fail: second LANE-E the same way, or CM-SW-L in the monitors"]
  E3 --- O3{OR}
  O3 --- A31["BCU-E and SW-P (latent)"]
  O3 --- A32["BCU-E while engaged: with P11 of tree 1"]
```

```
SFC-03  OR
  E1 wrong command common to the three lanes not removed   OR
    CM-SW-E/in and PILOT                                   inside the band (drift, frozen): the
                                                           pilot, as before
    CM-SW-E/out and RECOV                                  cut off by the monitors (0.05/s and
                                                           up); the backup does not recover
    CM-SW-E/out and a monitor that cannot cut its lane     OR
      off, and PILOT                                         MON (x3), MON-R (x3), CM-MON
                                                           one lane keeps driving: no automatic
                                                           hand-over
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
| 2 | **CM-SW-E/in, PILOT** | CM x (0.1 to 1) | **Still the dominant set, smaller.** Errors slower than the trim (a drift: 12.9 deg in 8 s at 0.005/s), a frozen command, an error on a side the band widens: the only barrier is a human action, with seconds to spare in the cruise and none near the ground (SFC-05). The reference runaway (0.05/s) is no longer in it. Gap G1 |
| 2 | **CM-SW-E/out, RECOV** | CM x (0.1 to 0.3) | The lane monitors take the pilot's reaction time out: the backup has the actuators 0.23 to 0.55 s after a runaway from 0.2/s (0.9 to 1.9 deg of upset instead of 34 to 166 deg at a 1.5 s switch) and 1.31 to 1.48 s after the reference one (7.4 to 7.8 deg). The scripted pilot recovers all 15 cases, in the cruise, the hover and on the approach (with the first band, 0.6 wide: 2 of 6 in the cruise). RECOV is kept because the pilot is a script (G11). Gap G1 |
| 3 | CM-SW-E/out, MON or MON-R, PILOT | CM x 1.5e-4 x PILOT | One lane whose monitor cannot cut it off keeps driving the wrong command, and the backup does not engage while it drives. MON is announced (MON FAIL); MON-R is found by the relay test at every start |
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
3. **Erroneous control by a common software error of the lanes** (CM-SW-E). Since option B of
   the options note was built (2026-12-02), a lane monitor beside each lane cuts its lane off when
   the command it reads back from the MCE stays outside its band, and the backup takes the
   actuators when all three are cut off. The follow-up decided on the same day keeps the normal
   law in an envelope the monitor can compute (references rate-limited, augmentation limited,
   the lanes' output kept to the monitor's band: control-law-design.md section 3.10), so the band
   is 0.2 instead of 0.6 and the trip comes after 125 ms instead of 0.5 s. Every runaway from the
   reference one (0.05/s) up is now cut off without the pilot, with at most 7.8 deg of upset at
   the hand-over, and the scripted pilot recovers all of them. Errors that stay inside the band (a
   drift slower than the trim, a frozen command, an error on a side the band widens) are still
   covered only by the pilot, and they remain the weakest branch of both trees
   ([lane-monitor.md](../design/lane-monitor.md) section 14).
4. **The MCE firmware is common to every channel and to both paths** (CM-MCE). The arbitration
   that makes the backup independent of the lanes is in that firmware. A real design would give
   the backup a path that does not pass through the channel's processor (an analogue or
   programmable-logic direct mode). Not built here.
5. **Electrical power**: with the assumed rates the loss of all three lanes and the backup by
   power failures is far below the target; the governing case is the battery endurance after a
   double generator failure, which depends on the crew landing in time.
6. **Engines.** Tree 1 ends at the flight controls. Until 2026-12-03 the engine control went with
   the lanes: with the three lanes lost the rotor was governed only by the assumed reversion
   governors of the fuel metering units (event FMU, latent for 50 h). Now each engine has its own
   control unit, which governs alone when the lanes are silent: **the loss of the lanes (CM-SW-L)
   no longer takes the rotor speed governing with it**. The loss of governing of both engines
   needs CM-ECU (or ECU twice) **and** FMU on both, and FMU is no longer latent beyond one flight.
   What the numbers cannot show: CM-ECU with a wrong fuel demand of both engines (not a stop) is
   a new common mode at level A, with the reversion out of reach while the channels drive; and
   the reversion governor is assumed, not a supplier's (software FHA, open item 6).
7. **Independent hardware failures are not what limits this architecture**; the common-mode
   events are. The numbers only show that.
