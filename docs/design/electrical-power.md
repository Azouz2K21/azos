# Electrical power system

This note covers the electrical power system of the simulated aircraft, how it feeds the three
flight computer lanes, their actuator electronics, sensors and displays, what each electrical
failure does, and what the flight software does about its own supply: monitoring, ride-through
of short interrupts, orderly shutdown, and restart in flight with automatic re-engagement.

| Item | Code |
| --- | --- |
| Electrical model (simulation): sources, buses, contactors, protection, hold-up, commands | `sim/elec.c`, `sim/elec.h`, `params/sim_elec.ini` |
| Lane and MCE power from the model, supply voltage sensor | `sim/world.c` (`elec_world_step`, `lane_apply_power`), `sim/sensors.c`, `sim/mce.c` |
| Electrical data on CAN-B | `hal/drivers/bus_icd.c`, `sim/devices/dev_can.c`, `hal/sitl/hal_sitl_bus.c` (`hal_sitl_elec_read`) |
| HAL interface | `hal/include/hal.h` (`hal_power_t`, `hal_elec_t`, `elec_read`) |
| Flight software: lane supply (P0) | `apps/fcs/src/fcs_power.c`, `apps/fcs/src/fcs_p0_io.c`, `params/fcs_power.ini` |
| Flight software: electrical monitors, endurance, alerts (P2) | `apps/fcs/src/fcs_elec.c`, `apps/fcs/src/fcs_health.c` (`pwr_faults`), `params/fcs_elec.ini` |
| Ground station ELEC page | `groundstation/js/elec.js` |
| Tests | `tests/unit/test_elec.c`, `tests/scenarios/test_elec_scenarios.c`, `scenarios/elec_*.scn` |
| Requirements | HLR-HAL-080, HLR-HAL-081, HLR-FCS-270 to 278 in `docs/do178c/SRS-HLR.md` |

## 1 Architecture

A 28 V DC system of the H135 / EC135 class. The architecture follows the public description of
the EC135 T2+ in the UK Air Accidents Investigation Branch's Aircraft Accident Report 3/2015
(G-SPAO, published 23 October 2015), sections 1.11.4.2 (page 32), 1.11.4.3 (page 33) and 2.1.6
(page 81): two engine-driven generators; a battery that supplies the aircraft when both
generators are off line (BAT DISCH); shed buses that are "automatically
disconnected in the event of the loss of electrical power from both engine-driven generators"
and are given back by the guarded SHED BUS switch (NORM / EMERG). The report gives no ratings,
resistances, protection settings or loads, and no other public document was found that does:
every such value is `assumed` in `params/sim_elec.ini` (42 of its 63 parameters; the others are
definitions, standard voltages and settings of the test equipment), of the order of the class of
equipment.

```mermaid
flowchart LR
    G1(("GEN 1<br/>28 V, 160 A")) -->|GC1| B1["DC BUS 1"]
    G2(("GEN 2<br/>28 V, 160 A")) -->|GC2| B2["DC BUS 2"]
    BAT(("BATTERY<br/>24 V, 40 Ah")) -->|BC| BB["BATT BUS"]
    EPU(("EPU<br/>ground")) -->|EPU contactor| BB
    B1 ---|BTC1| BB
    BB ---|BTC2| B2
    B1 -->|"EF1 (diode)"| ESS["ESS BUS"]
    B2 -->|"EF2 (diode)"| ESS
    BB -->|"EBC (diode)"| ESS
    B1 -->|SBC1| S1["SHED BUS 1"]
    B2 -->|SBC2| S2["SHED BUS 2"]
    B1 --> LA["FCC lane A, sensor set A,<br/>MCE channel A x4, ENG display"]
    B2 --> LB["FCC lane B, sensor set B,<br/>MCE channel B x4, ND"]
    ESS --> LC["FCC lane C, sensor set C,<br/>MCE channel C x4, PFD, CAS display"]
    BB --> STBY["standby instrument"]
```

- **Sources.** Each starter-generator is driven by its engine's gas generator and can come on
  line above 50 % N1 (it drops off below 45 %). It is regulated at 28 V behind 4 mohm and limits
  its current at 240 A (1.5 times its rating). The battery is a 40 Ah nickel-cadmium battery of
  20 cells: 25.6 V open circuit when full, 23.6 V at the knee of its discharge curve (10 % of
  charge left), 18 V when empty, 20 mohm. It is charged with at most 40 A, tapering over the
  last 20 % of charge. External power (EPU, 28 V) is connected when the simulator starts on the
  ground with the engines off and leaves as soon as a generator is on line or the aircraft
  leaves the ground.
- **Buses.** DC BUS 1 and DC BUS 2 are each fed by their generator through a generator
  contactor (GC) and tied to the battery bus by a bus tie contactor (BTC). In normal operation
  both ties are closed: the generators are paralleled through the battery bus and charge the
  battery. The essential bus is fed through three diodes, from DC BUS 1 (EF1), DC BUS 2 (EF2)
  and the battery bus (EBC): it takes its current from whichever is highest and cannot feed
  back into a fault on another bus. Each DC bus has a shed bus behind a shedding contactor
  (SBC), closed while a generator or external power is on line, or with SHED BUS in EMERG.
- **Cockpit switches.** BAT MSTR, GEN 1, GEN 2 (ON after OFF resets a tripped generator),
  BUS TIE 1, BUS TIE 2 (NORM / OFF), SHED BUS (NORM / EMERG), EPU.

## 2 Feed table

The rule: **no single electrical failure removes more than one lane.** Each lane, its sensor
set and its MCE channel of each of the four actuators take their power from one bus, and the
three lanes use three different buses. The displays the crew needs to keep flying are split the
same way.

| Consumer | Bus | Load at 28 V | Hold-up |
| --- | --- | --- | --- |
| FCC lane A: computer, sensor set A (IMU, AHRS, air data, radar altimeter, GNSS, inceptor sensors), MCE channel A of the four actuators | DC BUS 1 | 8 A | 200 ms (computer, sensors, MCE logic); the MCE power stages have none |
| FCC lane B, sensor set B, MCE channels B | DC BUS 2 | 8 A | 200 ms |
| FCC lane C, sensor set C, MCE channels C | ESS BUS | 8 A | 200 ms |
| Backup control unit with its own gyros and inceptor sensors ([backup-fcs.md](backup-fcs.md)) | ESS BUS | 4 A | 200 ms |
| Primary flight display (PFD) | ESS BUS | 3 A | 50 ms |
| Caution and advisory display (CAS) | ESS BUS | 2 A | 50 ms |
| Engine and vehicle display (ENG) | DC BUS 1 | 3 A | 50 ms |
| Navigation display (ND) | DC BUS 2 | 3 A | 50 ms |
| Standby instrument | BATT BUS | 1 A | none |
| Other essential loads (radios, audio, engine control units, warning unit) | ESS BUS | 12 A | not modelled |
| Other loads of DC BUS 1 and of DC BUS 2 (fuel pumps, probe heating, lights) | DC BUS 1, DC BUS 2 | 16 A each | not modelled |
| Shed bus loads (cabin, mission equipment, landing light) | SHED BUS 1, SHED BUS 2 | 25 A each | not modelled |

The table is `elec_consumers` in `sim/elec.c`; the loads are constant resistances (the load
current follows the bus voltage). Total: 134 A at 28 V with everything on (two generators at
71 A each, the battery taking 10 A at 95 % of charge), 72 A on the battery alone (shed buses
off, buses at 24 V).

The unit test "elec feed table: one failure removes at most one lane, two never all" checks the
rule on the model, by injecting every single failure and every pair of failures:

| Single failure | Lanes powered | Also lost |
| --- | --- | --- |
| Generator 1 or generator 2 | 3 | nothing: the other generator carries both buses and the shed buses (140 A) |
| DC BUS 1 short | 2 (B, C) | generator 1, ENG display |
| DC BUS 2 short | 2 (A, C) | generator 2, ND |
| ESS BUS short | 2 (A, B) | the backup control unit, PFD, CAS display (the standby instrument is on the battery bus) |
| BATT BUS short | 3 | battery, standby instrument; the buses are no longer tied |
| Battery | 3 | the reserve for a double generator failure |
| Bus tie 1 or 2 stuck open | 3 | nothing until its generator fails |

Of the 36 pairs of these failures none removes every lane; three leave one lane: DC BUS 1 +
DC BUS 2 (lane C, on the battery), DC BUS 1 + ESS BUS (lane B) and DC BUS 2 + ESS BUS (lane A).
A third failure can remove them all (three bus shorts, or both generators and the battery):
that is outside what the architecture tolerates.

## 3 Model (`sim/elec.c`)

Each simulator step (625 us):

1. **Control logic** commands every contactor from the switches, the generator speeds, the
   trips and the injected failures. A contactor follows its command after 10 ms.
2. **Network.** The four buses are the nodes of a resistive network: generators and battery as
   voltage sources behind their resistance, ties (2 mohm), feeders (10 mohm and a 0.4 V diode),
   loads and injected shorts (5 mohm to ground) as conductances. The node voltages are found by
   Gaussian elimination. The feeder diodes (conducting or blocked) and the sources (voltage
   source, at its current limit, or not conducting) are states: the network is solved again
   until none changes, at most 8 times (2 or 3 in normal operation).
3. **Protection** runs on the solution (table below) and trips contactors. A trip is latched
   until a reset (`elec reset`, a GEN or BUS TIE switch to ON, or the removal of the fault).
4. **Battery.** The charge falls by current x time, and rises with 90 % efficiency. An empty
   battery delivers nothing.
5. **Power supplies.** Every consumer with a hold-up time has a reservoir: it runs down while
   the input is below 16 V, the supply stops when it is empty, and it recharges in 1 s. A
   stopped supply starts again when its input has been above 18 V for 20 ms.

| Protection | Trips | When | Why this setting |
| --- | --- | --- | --- |
| Bus tie, first stage | that BTC | tie current above 400 A for 20 ms | above one generator's limit (240 A): only the tie next to a fault on DC BUS 1 or 2 carries more (the other generator and the battery, about 1000 A) |
| Bus tie, second stage | both BTC | a tied bus below 16 V with a source in its limit, for 50 ms | separates the system when the first stage has not found the fault (a fault on the battery bus) |
| Generator | its GC | in current limit with its own bus below 16 V for 100 ms | after the ties: a generator feeding a fault on its own bus |
| Battery | BC | discharge above 500 A for 60 ms | after the first tie stage, so that a fault on a DC bus leaves the battery connected |
| Essential bus feeder | EF1, EF2, EBC | feeder current above 100 A for 20 ms | three times the essential bus load |

The lanes take their power through this model: a lane runs while its power switch is on and its
power supply delivers (`lane_apply_power`), the voltage it measures is the one at the input of
its supply, sampled every step (`sensors.c`), and the supply voltage of its MCE channels is its
bus voltage (`act_sys_supply`). An MCE channel below 18 V inhibits its power stage and goes to
STANDBY (its UNDERVOLT bit), and engages again when the voltage is back.

## 4 What each failure does

Measured by `tests/scenarios/test_elec_scenarios.c` in a 30 m hover under the flight control
system (cruise at 300 m for the worst combination), with nominal sensor noise. "Dip" is the
time the other buses spend below 16 V while the protection clears the fault. Attitude and height
are the largest changes in the 4 to 5 s after the failure; without any failure the hover wanders
by 0.8 deg and 0.06 m in 20 s.

| Failure (command) | Electrical effect | Lanes | Crew alerts | Aircraft |
| --- | --- | --- | --- | --- |
| Generator 1 (`fault elec gen 1 fail`) | GC1 opens in 10 ms; generator 2 carries 140 A; no bus below 26.8 V; shed buses stay on | 3 engaged, none sees it | GEN 1 DISCON | 0.5 deg, 0.03 m |
| DC BUS 1 short (`fault elec bus 1 short`) | BTC1 trips at 20 ms and opens at 30 ms, GC1 trips at 100 ms; the other buses dip to 8.5 V for 29 ms | A shuts down in order (announced) 150 ms after the short and stops at 200 ms; B and C ride through and log one interrupt each | DC BUS 1 OFF, GEN 1 DISCON, FCC LANE A, FCC POWER, BUS TIE OPEN | 0.6 deg, 0.04 m |
| DC BUS 2 short | mirror image | B lost; A and C ride through | DC BUS 2 OFF, GEN 2 DISCON, FCC LANE B, FCC POWER, BUS TIE OPEN | 0.6 deg, 0.07 m |
| ESS BUS short (`fault elec bus ess short`) | the three feeders trip at 20 ms and open at 30 ms; DC BUS 1, 2 and BATT BUS dip to 10 V for 29 ms; both generators stay | C lost; A and B ride through | ESS BUS OFF, FCC LANE C, FCC POWER, BACKUP FCS FAIL; the PFD and the CAS display go dark | 0.6 deg, 0.11 m |
| BATT BUS short (`fault elec bus batt short`) | no tie carries more than 240 A, so the second stage opens both ties at 60 ms and the battery contactor follows at 70 ms; DC BUS 1 and 2 dip to 7 V for 59 ms; the essential bus stays on its diodes | 3 engaged; each logs one interrupt | BATT DISCON, BUS TIE OPEN | 0.5 deg, 0.03 m |
| Battery only (`fault elec battonly`) | both GC open, shed buses drop 10 ms later; the battery gives 72 A at 24.0 V (buses above 22.7 V) | 3 engaged | BATT ONLY (warning, master warning, aural), GEN 1 DISCON, GEN 2 DISCON | 0.5 deg, 0.03 m |
| Battery only, to the end | endurance 28.5 min at 95 % of charge, 1.0 min less per minute; BATT LOW below 5 min; below 10 % of charge the voltage falls (FCC POWER below 22 V); at 0 % the buses collapse | all three stop at the same time, 200 ms after the voltage falls below 16 V | BATT LOW (warning), FCC POWER | not controlled after that: the flight must end within the endurance |
| Interrupt of 100 ms on DC BUS 1 (`fault elec interrupt 1 100`) | DC BUS 1 at 0 V for 100 ms | A rides through and stays engaged; one FLT_PWR_INTERRUPT record, 100 ms | none | 0.4 deg |
| Interrupt of 170 ms | as above | A disengages at 150 ms, announces its power-down, keeps running, and re-engages by itself 1.17 s after the interrupt began | FCC LANE A, FCC POWER, for 1 s | section 5.3 |
| Interrupt of 1 s | as above | A stops at 200 ms, restarts 20 ms after the bus is back, and re-engages by itself 2.04 s after the interrupt began | FCC LANE A, FCC POWER, for 2 s | section 5.3 |
| Worst combination: DC BUS 1 short, then DC BUS 2 short (cruise) | both generators and both DC buses lost; the battery feeds the essential bus only: 26 A, 24.3 V | C alone, NORMAL law, the backup control unit standing by | BATT ONLY, DC BUS 1 OFF, DC BUS 2 OFF, GEN 1 DISCON, GEN 2 DISCON, FCC LANE A, FCC LANE B, FCC POWER | height within 1.1 m, speed within 0.2 m/s, a turn flown; endurance 78 min |

Every interrupt of a bus is seen by its lane at the next frame, because the lane measures the
input of its supply; no lane is voted failed in any of these cases (`voted_out` stays 0).

## 5 Flight software

### 5.1 Supply voltage of each lane (HLR-FCS-270, HLR-HAL-081)

Each lane reads the voltage at the input of its own power supply every frame (160 Hz) and
sends it to the others in its sensor message. The supply voltages are **not voted and not
compared** across lanes any more: the lanes are on three buses whose voltages differ by design
(the essential bus is a diode drop lower, and a bus can be on the battery while another is on a
generator). Before this change a lane whose bus differed by 2 V from the others' for 100 ms was
latched as a failed input. P2 raises `FLT_POWER_LOW` (detail: the lane) when a lane's supply
stays below 22 V for 0.2 s, which gives FCC POWER. 22 V is the lower limit of the normal steady
state of a 28 V DC system (MIL-STD-704F); the old threshold of 24 V would be on whenever the
battery alone feeds the buses.

### 5.2 Ride-through and orderly shutdown (HLR-FCS-271, HLR-FCS-272)

`fcs_pwr_step` (P0, every frame) follows the supply:

```mermaid
stateDiagram-v2
    [*] --> OK
    OK --> INTERRUPT: supply below PWR_INT_V (16 V)
    INTERRUPT --> OK: supply back (record FLT_PWR_INTERRUPT with its length)
    INTERRUPT --> DOWN: 150 ms (PWR_SHUTDOWN_MS) without supply
    DOWN --> OK: supply back before the hold-up ended
    DOWN --> [*]: hold-up ends at 200 ms (PWR_HOLDUP_MS): the processor stops
```

- **INTERRUPT.** Nothing changes for the lane: it keeps every function and stays engaged. Its
  MCE channels have no hold-up for their power stages, so they go to STANDBY for the length of
  the interrupt and the other two channels of each actuator carry it.
- **DOWN.** The lane sets its state to OFF, opens its engage relay, and says so in its CCDL
  messages (the lane state field: no change of the CCDL layout). P2 raises
  `FLT_PWR_SHUTDOWN`; its record is in the NVM fault log within 25 ms, before the hold-up ends,
  so the restarted lane's log says why it stopped.
- The 50 ms between shutdown and the end of the hold-up are 8 frames, enough for the other
  lanes to receive the announcement even with a frame lost.

The hold-up time is a property of the power supply (the simulator's `ELEC_FCC_HOLDUP_S`); the
flight software's `PWR_HOLDUP_MS` and `PWR_SHUTDOWN_MS` must match the hardware. Both are
`assumed`: no power supply has been chosen (200 ms is of the order of the power interruption
tests of RTCA DO-160G section 16 for category A equipment).

### 5.3 Lane away, restart in flight and re-engagement (HLR-FCS-273, HLR-FCS-274)

A lane whose CCDL link goes silent is voted failed by the others and stays out until the crew
presses FCC RESET (HLR-FCS-015). A lane that only lost its power has no fault, so:

- The other lanes mark a lane that reported the state OFF as **away** (`fcs_pwr_peer`). An away
  lane is not voted failed for its silent link; `FLT_PWR_LANE_AWAY` and FCC POWER show why it is
  missing.
- When its power is back the lane starts (or, if its processor never stopped, goes from OFF to
  PBIT), passes its power-up BIT, and while disengaged takes the vote of the engaged lanes'
  control-law integrators and guidance states over the CCDL every frame (HLR-FCS-017). It
  re-engages by itself when its command has agreed with the voted command within 0.06 for 1 s
  (`VOT_REENGAGE_FRAMES`). The others then clear the mark and record `FLT_PWR_REJOIN`.
- After three rejoins of a lane (`PWR_REJOIN_MAX`) the others raise `FLT_PWR_REJOIN_LIMIT` and
  no longer take its power-down as an announcement: the next time it is voted failed like any
  silent lane and needs FCC RESET. A supply that keeps dropping is a failure.
- A lane switched off by its own power switch (`sw lane A OFF`, which acts behind the hold-up
  reservoir) stops at once without an announcement, and is voted failed as before.

Measured in the hover (`elec: power interrupts, ride-through, shutdown, restart and rejoin`),
the second before the re-engagement against the second that starts with it:

| Case | Re-engaged after | Largest step of a voted servo command, frame to frame | Attitude change in 1 s | Largest body rate |
| --- | --- | --- | --- | --- |
| 170 ms interrupt (processor kept running) | 1.17 s | 0.0020 (0.0029 the second before) | 0.14 deg (0.23 deg) | 0.27 deg/s (0.34 deg/s) |
| 1 s interrupt (processor restarted) | 2.04 s | 0.0021 (0.0185 the second before, see below) | 0.30 deg (0.29 deg) | 0.40 deg/s (1.06 deg/s) |

The re-engagement itself cannot be told from the normal activity of the commands (0.002 of half
stroke per frame). The test requires less than 0.01 and less than 0.5 deg.

**One step is not at the re-engagement but when the restarted lane's sensors come back.** Three
milliseconds after lane A boots, its first sensor message joins the sensor vote. The voted
heading then goes from the mean of two AHRS (lanes B and C) to the middle value of three; with
the simulated AHRS heading errors of about 1 deg between units, that is a step of 0.8 deg in the
voted heading and of 0.0185 in the tail servo command in one frame, followed by a yaw rate of
1.1 deg/s while the heading hold takes it out. The same step happens in the other direction
when a lane is lost (three sources to two). It is a property of the existing sensor vote
(mid-value of three, mean of two), not of the power functions, and is small; fading the voted
value over a second when the number of sources changes would remove it. It is listed in
section 9.

### 5.4 Electrical monitoring and alerts (HLR-FCS-275 to HLR-FCS-277)

The electrical power monitor sends nine one-value messages on each lane's CAN-B every 200 ms
(`docs/icd/avionics-buses.md` section 3): four bus voltages, three currents, the battery's
state of charge and a status word. P2 reads them in every CBIT run (80 Hz) and runs one monitor
per condition (`fcs_elec_monitor`); each has its own fault code and persistence.

| Monitor | Condition | Persistence | Fault | Alert |
| --- | --- | --- | --- | --- |
| Data | the nine messages not all fresh and valid | 1 s | `FLT_ELEC_DATA` | none; the other monitors hold |
| Generator 1, 2 | off line while its engine is in IDLE, FLY or OEI | 1 s | `FLT_ELEC_GEN_OFF` | GEN 1 DISCON, GEN 2 DISCON (caution) |
| DC BUS 1, DC BUS 2, ESS BUS | below 16 V | 0.5 s | `FLT_ELEC_BUS_OFF` | DC BUS 1 OFF, DC BUS 2 OFF, ESS BUS OFF (caution) |
| Battery only | no generator, no external power, battery discharging more than 2 A; in flight or with an engine running | 1 s | `FLT_ELEC_BATT_ONLY` | BATT ONLY (warning) |
| Battery low | battery only with less than 5 min of endurance | 1 s | `FLT_ELEC_BATT_LOW` | BATT LOW (warning) |
| Battery off line | battery contactor open | 1 s | `FLT_ELEC_BATT_OFF` | BATT DISCON (caution) |
| Battery discharging | more than 2 A with a generator or external power on line | 10 s | `FLT_ELEC_BATT_DISCH` | BATT DISCH (caution) |
| Bus tie 1, 2 | open | 1 s | `FLT_ELEC_TIE_OPEN` | BUS TIE OPEN (advisory) |

The bus-off persistence (0.5 s) is longer than the longest dip while a fault on another bus is
cleared (59 ms), so a dip never raises an alert. The lane supply alerts are in section 5.1 to
5.3: FCC POWER (caution) while `FLT_POWER_LOW`, `FLT_PWR_SHUTDOWN` or `FLT_PWR_LANE_AWAY` is
active.

**Endurance (HLR-FCS-276).** While the battery is the only source: (state of charge - 10 %) x
40 Ah / battery current, in minutes. The flight computers' figure is within 0.5 min of the
model's own. On the ground with the engines off and no external power the endurance is shown
but BATT ONLY is not raised.

The warnings BATT ONLY and BATT LOW sound the attention tone and the voice; the cautions sound
the chime and the voice once (`groundstation/aural/`, `tools/gen_aural.py`).

## 6 Failure injection and switches

Commands (`docs/icd/ground-station-protocol.md`); the FAULTS tab has an Electrical card and
three one-click failures, the ELEC tab a button for each.

- `fault elec gen <1|2|both> <fail|none>`: generator failure.
- `fault elec bus <1|2|batt|ess> <short|none>`: bus shorted to ground; `none` repairs it and
  resets the protection.
- `fault elec batt <fail|none>`: battery open circuit.
- `fault elec tie <1|2> <open|none>`: bus tie contactor stuck open.
- `fault elec interrupt <1|2|batt|ess> <ms>`: the bus is cut off from everything for 1 to
  60000 ms and comes back by itself.
- `fault elec battonly`: both generators fail. `fault elec none`: remove every electrical
  failure and reset the protection. `fault clear` does the same with all the other failures.
- `elec sw <bat|gen1|gen2|tie1|tie2|epu> <on|off>` (`norm` for `on`), `elec sw shed
  <norm|emer>`, `elec reset` (reset the tripped contactors), `elec soc <percent>` (set the
  battery's charge).

Scenarios (SCENARIOS tab, category Electrical): generator 1 failure in cruise; DC BUS 1 short
in a hover; essential bus short in cruise; battery only with 10 min of endurance; power
interrupts of 100 ms and 1 s on DC BUS 1; both DC buses lost (the worst combination).

## 7 Ground station

The **ELEC** tab draws the system: sources with their state and current, the four buses with
voltage and load (green; amber below 22 V; red below 16 V), every contactor (closed, open,
tripped), the diode feeders, and each consumer of the feed table in green or red. Beside it:
the switches, the failures, and what the flight computers know (each lane's supply voltage,
supply state, engagement and interrupts ridden through, the endurance they compute, and their
electrical detections). The PFD, ND, engine display and CAS display show NO POWER when their
bus is off (`displayOff` in `groundstation/js/util.js`), on the main page, in the cockpit view
and on the display pages of the image generator.

![ELEC tab: DC BUS 1 shorted to ground. Its bus tie and its generator contactor have tripped, lane A and the engine display are off, lanes B and C rode through](../images/elec.png)

Signals: `elec.*` (the model's truth), `fcs.elec_*` (what the lanes read), `lane<X>.supply_v`,
`lane<X>.pwr`, `lane<X>.pwr_interrupts`, `lane<X>.away` (`ground-station-protocol.md`).

## 8 Tests and pass criteria

| Test | Checks (pass criteria) |
| --- | --- |
| Unit, model (7 cases) | load sharing within 1 A; Kirchhoff's current law within 0.05 A; a generator failure leaves every bus above 26.5 V; a short on DC BUS 1 or the essential bus is cleared for the others in 20 to 40 ms, on the battery bus in 50 to 75 ms, with exactly the expected contactors tripped; battery charge, endurance and empty; hold-up 200 ms and start 20 ms within 3 steps; the feed table rule for every single failure and every pair |
| Unit, commands and HAL (1 case) | 22 malformed commands refused; every switch and failure; the nine CAN-B values within their LSB of the model; the NULL argument fault |
| Unit, flight software (5 cases) | ride-through one frame short of 150 ms, shutdown at 150 ms; away and the rejoin limit; endurance; every monitor one run before and at its persistence; alert table and telemetry |
| Scenario: nominal | 20 s: no alert, no interrupt, buses above 27 V, the lanes' figures within 0.05 V of the model |
| Scenario: generator failure | 3 lanes engaged throughout, buses above 26 V, generator 2 below its rating, no interrupt record, attitude within 1 deg, height within 0.5 m |
| Scenario: bus shorts (4 cases) | exactly the expected lane lost, the others engaged and never voted failed, one interrupt record each, the expected alerts and faults in every running lane, attitude within 2 deg and height within 1 m over 4 s |
| Scenario: battery only | 3 lanes engaged, buses above 22.5 V, endurance 20 to 45 min and within 0.5 min of the model, 1.0 +- 0.15 min less after a minute, BATT LOW below 5 min, all lanes stopped when empty |
| Scenario: interrupts | 100 ms: engaged throughout, one record of 100 +- 13 ms, command step below 0.01; 170 ms and 1 s: re-engaged by itself within 1.5 s and 5 s, command step at re-engagement below 0.01, attitude change below 0.5 deg, the shutdown record in the NVM log, every alert gone afterwards |
| Scenario: worst combination | lane C alone in NORMAL law, the alerts of both buses, endurance above 60 min, height within 10 m and speed within 3 m/s over 34 s with a turn |
| Scenario: rejoin limit | three rejoins, then voted failed, then back with FCC RESET |
| Scenario: supply low | on a nearly empty battery every lane reports all three supplies low; none takes it for an interrupt |

## 9 Limitations and follow-ups

- **Values.** 42 of the 63 model parameters and 6 of the 19 flight-software parameters are
  assumed. The architecture is from a public report; the numbers are not.
- **One essential bus.** The aircraft the architecture is taken from has two; the model has one,
  which is why lane C and the backup of the PFD depend on a single bus.
- **Loads** are constant resistances. The engine start current, the electric hydraulic pump and
  the heating loads are not modelled, and the fuel pumps, engine control units and warning unit
  do not lose their function with their bus yet: only the lanes, the MCE channels, the sensors
  of each lane and the displays do.
- **Sensors** stop with their lane's power supply and have its hold-up time; a real sensor set
  has its own, and an AHRS takes time to align after a restart, which the model does not have.
- **Sensor vote step** when a lane's sensors leave or rejoin the vote (section 5.3): 0.8 deg of
  voted heading, 0.0185 of tail servo command. Follow-up: fade the voted value when the number
  of sources changes.
- **Battery** has no temperature, and the 26 V and 115 V AC systems are not modelled.
- **CAN-B** is at 48.0 % of its 50 % design limit with the electrical data (47.9 %) and the
  tail gearbox output speed added to drive train 3 afterwards.
