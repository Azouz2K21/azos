# Actuators and Motor Control Electronics (MCE)

This note covers the four flight-control actuators, the Motor Control Electronics (MCE) that drive
them, and the flight software that commands and monitors them. The aircraft is like an H135
(2.7 t). It has three main-rotor swashplate servos (FWD, LEFT and RIGHT) and one tail-rotor
pitch actuator (TAIL).

| Item | Code |
| --- | --- |
| Actuator and electronics model (simulation) | `sim/actuator.c`, `sim/actuator.h`, `sim/actuator_params.h` |
| MCE channel firmware (simulation) | `sim/mce.c` |
| Actuator bus messages | `hal/include/hal.h` (`hal_mce_cmd_t`, `hal_mce_status_t`) |
| Flight software: commands, acceptance, equalisation, monitors | `apps/fcs/src/fcs_act.c`, `apps/fcs/include/fcs_act.h`, `apps/fcs/include/fcs_act_params.h` |
| Flight software: fault codes and crew alerts | `apps/fcs/src/fcs_act_health.c` |
| Flight software: IBIT channel test | `apps/fcs/src/fcs_bit.c` (`ibit_channels`) |
| Ground station ACTUATORS view | `groundstation/js/actuators.js` |
| Tests | `tests/unit/test_act.c`, `tests/scenarios/test_act_scenarios.c` |
| Requirements | HLR-FCS-170 to 185 and HLR-HAL-040 and 041 in `docs/do178c/SRS-HLR.md` |

## 1 Architecture

Each actuator has three MCE channels, one per flight-control lane. Lane A drives channel A of
every actuator, lane B drives channel B, and lane C drives channel C. Each channel has its own
processor, power stage, coil (or winding set), current sensors, ram LVDT and power supply (its
lane's power). The three channels of one actuator push on the same mechanism. Their forces add
up, so a channel that disagrees fights the others; the result is not an average.

```mermaid
flowchart LR
    subgraph FCC["Flight control computer"]
        LA["Lane A"]
        LB["Lane B"]
        LC["Lane C"]
    end
    LA <-->|"CCDL: channel records"| LB
    LB <-->|"CCDL"| LC
    LA <-->|"CCDL"| LC

    subgraph ACT["One actuator (x4)"]
        MA["MCE channel A"]
        MB["MCE channel B"]
        MC["MCE channel C"]
        MA -.-|"ICCL heartbeat"| MB
        MB -.-|"ICCL"| MC
        MA -.-|"ICCL"| MC
        MOT["Force / torque summing:<br/>DDV, 3 coils on one armature (FWD, LEFT, RIGHT)<br/>brushless motor, 3 winding sets (TAIL)"]
        MA -->|"coil A current"| MOT
        MB -->|"coil B current"| MOT
        MC -->|"coil C current"| MOT
        MOT --> MECH["Tandem ram on hydraulic systems 1 and 2<br/>or gearbox and ball screw"]
        MECH --> LV["Ram LVDTs, one per channel"]
        LV --> MA
        LV --> MB
        LV --> MC
    end

    LA -->|"CAN-A servo command 160 Hz<br/>engage discrete"| MA
    MA -->|"CAN-A MCE status 1 and 2"| LA
    LB --> MB
    MB --> LB
    LC --> MC
    MC --> LC
```

- **Main-rotor servos (EHSA).** These are electro-hydraulic servo actuators. Each one has a
  dual tandem ram: half 1 runs on hydraulic system 1 and half 2 on system 2. Each half has a
  spring-loaded bypass valve that opens below 60 bar. A jam-tolerant dual-slide main control
  valve is driven by a direct-drive valve (DDV) motor with three coils, one per channel. If the
  primary slide jams, the secondary slide moves against its preload and keeps metering.
- **Tail-rotor actuator (EMA).** This is an electromechanical actuator: a brushless motor with
  three winding sets (one per channel), a 4:1 gearbox and a 5 mm ball screw.
- **Lanes.** Each lane sends its command to its own channel of each actuator over the actuator
  bus, and receives that channel's status. The lanes swap the channel records over the CCDL, so
  every lane sees all twelve channels.
- **ICCL.** The channels of one actuator exchange heartbeats over an intra-actuator link (ICCL).
  Each channel reports which of the others it hears (`xalive`). The lanes use this to tell a
  halted MCE from a lost bus.

### Simulated physics (`sim/actuator.c`)

The model runs at the world rate of 1.6 kHz. It has 8 substeps per step (12.8 kHz) for the
electrical, valve and motor dynamics.

| Part | Model | Main values (`sim/actuator_params.h`) |
| --- | --- | --- |
| Coil / winding set | R-L with back-EMF, solved exactly per substep; copper resistance follows temperature | DDV: 8 ohm, 6 mH, 12 N/A, 2 A rated. EMA: 0.6 ohm, 1.2 mH, 0.05 Nm/A, 12 A rated |
| Power stage | 28 V H-bridge, 0.05 ohm switches; when isolated, a 30 ohm clamp | Supply noise 0.05 V |
| DDV slide | Mass, spring, flow force that rises with pressure, damping; sum of the three coil forces | 0.5 mm rated opening, stop at 1.15 |
| Secondary slide | Held by a 15 N preload; moves only when the primary slide is jammed | Reported displaced above 0.05 mm |
| Tandem ram | Quasi-static flow through the metering edges against the load, per half; bypassed halves carry nothing | 207 bar, 6 cm² per half, 90 mm/s no-load rate (2 strokes/s) |
| EMA mechanism | Motor inertia, Coulomb and viscous friction, efficiency that depends on load direction | 60 mm/s at 300 rad/s |
| Loads | Main rotor: steady load from rotor speed and thrust, stiffness, and a 4/rev vibration at each servo's azimuth. Tail: centring stiffness | `LOAD_*` |
| Thermal | One node for the coil and one for the electronics, each with heat capacity and resistance to a 40 °C ambient | Over-temperature failure adds heat to the electronics |

## 2 Actuator bus messages

The lane and its channel of each actuator talk over CAN-A (1 Mbit/s, one bus per lane). The
frames are defined once in `hal/drivers/bus_icd.c` and encoded and decoded by one module,
`hal/drivers/mce_icd.c`, used by the FCC HAL and by the simulated MCE firmware alike. Each
frame carries the ARINC 825 end-to-end protection (CRC-8 and alive counter, with the data ID of
the actuator and lane, so a frame delivered to the wrong channel fails its check). Byte layouts,
scaling and response times: `docs/icd/avionics-buses.md`, section 3.

| Frame | Direction, timing | Content |
| --- | --- | --- |
| Servo command | lane to channel, every FCC frame (160 Hz) | position demand (int16, -1..1 of half stroke, equalisation included), flags engage and reset |
| MCE status 1 | channel to lane, 2.5 ms after each command | LVDT position, command echo (int16, -1..1), flag LVDT valid |
| MCE status 2 | channel to lane, 3.05 ms after each command | BIT word (`HAL_MCE_BIT_*`, section 4), state and ICCL link bits, coil current (int16, mA), discretes (bypass valves, engage discrete seen, EMA) |

The HAL merges the latest status 1 and status 2 of each actuator into `hal_mce_status_t`. The
current travels in the later status, so that the force-fight monitor uses a sample taken as
late as possible before the FCS reads it at the start of the next frame.

**Channel record on the CCDL and in the FCS view, 8 bytes per channel (`put_rec`):** state
(`FCS_CH_*`: 0 NO DATA, 1 TEST, 2 STANDBY, 3 ENGAGED, 4 FAILED, 5 LOST), lane flags
(`FCS_ACTF_*`), xalive, disc, the BIT word (16 bits) and the current (int16, mA). The view
also carries, for each actuator, the equalisation (int16, units of 1e-4), the force fight
(percent, one byte) and the actuator flags (`FCS_ACTU_*`).

## 3 MCE channel firmware (`sim/mce.c`)

```mermaid
stateDiagram-v2
    [*] --> TEST: power up, or reset command
    TEST --> STANDBY: self-test passed (100 ms)
    TEST --> FAILED: self-test failed (BIT PBIT)
    STANDBY --> ENGAGED: engage discrete AND engage flag AND fresh command AND supply good
    ENGAGED --> STANDBY: discrete open OR engage flag clear OR undervoltage
    STANDBY --> FAILED: latched failing bit
    ENGAGED --> FAILED: latched failing bit
    FAILED --> TEST: reset flag (after an FCC reset)
```

- **Engagement.** A channel engages only when two independent things agree: the lane's engage
  discrete (its servo engage relay) and the engage flag in a fresh, intact command. The power
  stage runs only in ENGAGED and TEST. In every other state it is isolated (supply switch open,
  bridge off).
- **Command checks.** A command is accepted only with a new seq, a matching check word and
  |pos| <= 1.05. After 4 consecutive bad commands, CMD INVALID latches. If the channel is
  engaged and gets no good command for 25 ms, CMD TIMEOUT latches.
- **Self-test.** At power-up and on reset, the channel drives ±10 % of rated current for 100 ms
  and checks the peak current it measures (open coil if it is below half the expected value).
  It also runs every monitor during the test.
- **Watchdog.** A halted processor leaves the bridge at its last demand until the hardware
  watchdog isolates it, 10 ms later.
- **Backup mode.** Each channel also listens to the backup control unit on a link of its own
  and decides itself whether to follow it: only when the unit's frame says "engaged" and either
  the guarded switch pole at the channel is closed, or the channel's own lane has not driven it
  for 20 ms and no other channel of the actuator says its lane drives it. In backup mode the
  position command is the unit's, the lane's commands and resets are ignored, the latched
  CMD TIMEOUT and CMD INVALID are dropped and every hardware monitor stays; only the unit's reset
  frame on the ground, or a power cycle, gives the channel back to its lane. The channel tells
  its lane "backup mode" and "backup available" in status 2. The rules are IR-MCE-01 to 06 of
  [backup-fcs.md](backup-fcs.md) section 5; `t_mce_backup` in `tests/unit/test_act.c` tests them.

### Loops (all inside the channel, on its own sensors)

```mermaid
flowchart LR
    C["pos command<br/>(lane, + equalisation)"] --> E1(("−"))
    LV["own LVDT<br/>(sum-checked)"] --> E1
    E1 --> P["position P<br/>DDV 33 rated openings per unit<br/>EMA 40 /s → motor speed"]
    P --> E2(("−"))
    IN["slide position (DDV)<br/>motor speed (EMA)"] --> E2
    E2 --> S["slide PD (DDV)<br/>speed P (EMA)"]
    S --> D["+ dither<br/>±0.05 A / ±0.3 A, 200 Hz"]
    D --> E3(("−"))
    IS["control current sensor"] --> E3
    E3 --> PI["current PI<br/>800 Hz crossover,<br/>zero on the coil pole"]
    PI --> PWM["28 V bridge → coil"]
```

- The position loop runs at 1.6 kHz. The slide (or speed) and current loops run at 12.8 kHz.
- With three coils the ram follows a 0.2 step to 90 % in 102 to 113 ms with at most 0.0005
  overshoot (rate limited at 2 strokes/s). This matches the 25 ms lag of the original servo
  model for small inputs. With two coils the bandwidth is 34 rad/s; with one, 22 rad/s.
- The dither keeps a current demand present while the loop is settled, so the open-coil
  monitor can see a coil that carries no current.

## 4 Monitors

Each monitor sets its own bit in the status word. A bit in `HAL_MCE_BIT_FAILING` latches the
channel into FAILED; the others only report.

| Bit | Monitor | Condition | Persistence | Effect |
| --- | --- | --- | --- | --- |
| CMD_TIMEOUT | Command freshness | engaged, no good command | 25 ms | FAILED |
| CMD_INVALID | Command integrity | bad seq, check word or range | 4 commands | FAILED |
| LVDT | LVDT sum check | \|a + b − 1\| > 0.15, or sum < 0.01 | 2 ms | FAILED |
| COIL_OPEN | Current follows demand | filtered \|i\| < 0.3 × filtered \|demand\|, demand > 12 mA (DDV) / 0.1 A (EMA) | 10 ms | FAILED |
| COIL_SHORT | Resistance estimate | (v − back-EMF)·i / i² < 0.4 × expected resistance (temperature-corrected), after 30 ms of driving; or over-current with low impedance | 10 ms (0.5 ms for over-current) | FAILED |
| PWR_STAGE | Power stage | bridge current > 1.25 × rated with normal impedance, or \|v_out − v_cmd\| > 0.3 × supply | 0.5 ms / 2 ms | FAILED |
| ISENSE | Two current sensors | filtered \|control − monitor\| > 0.15 A (DDV) / 1.5 A (EMA) | 10 ms | FAILED |
| OVERTEMP | Temperatures | coil > 180 °C or electronics > 125 °C | 50 ms | FAILED |
| TEMP_WARN | Temperatures | coil > 160 °C or electronics > 110 °C | none | report |
| UNDERVOLT | Supply | < 18 V | none | power stage inhibited (STANDBY), report |
| JAM | Ram jam | engaged; every engaged channel on the ICCL commands the same (within 0.02) and sees an error > 0.02 of the same sign; ram moved < 0.005; not with both halves bypassed | 100 ms | report |
| SEC_SLIDE | Secondary slide | displaced > 0.05 mm (primary slide jammed) | none | report |
| PBIT | Self-test | a failing bit during the self-test | | FAILED |

The jam monitor requires every engaged channel to agree. Without that, one channel with an LVDT
offset would look like a jam to itself. In that case the force-fight monitor (section 5) picks
out the bad channel instead.

## 5 Flight software (`apps/fcs`)

**Input (P0, t0, `fcs_act_input`).** The lane accepts a status when its seq is new and its check
word matches.
- After 3 consecutive bad statuses, the own channel is LOST with the INVALID flag, and the lane
  commands it off.
- With no status for 3 frames (18.75 ms), the channel is LOST, and the other lanes' records give
  the cause:
  - HALT: the channel's ICCL bit is clear in the other channels' reports.
  - BUS: its ICCL bit is set, so the channel is alive but deaf.
  - LOST: no other record is available to tell.

**Output (P0, t4, `fcs_act_output`).** Each frame the lane builds its four commands: position
plus equalisation, engage, reset, seq and check word. The wrap-around monitor reads back the
bus command, so the existing wrap-around behaviour and relay logic are unchanged.

**Equalisation.** Every lane sees all the channel currents (through the CCDL). Each lane trims
its own command so that its channel's current moves towards the median of the engaged channels'
currents:

`eq ← clamp(eq − gain × (i_own − i_median) × 6.25 ms, ±0.01)`, with gain 0.03 /(A·s) for the DDV
and 0.0028 for the EMA.

This removes the steady force fight caused by LVDT and slide calibration spreads. Measured with
equalisation in hover and cruise manoeuvres: 0.6 % simulated force fight, at most 0.0030
equalisation. Without it, the same spreads give 1.8 to 2.7 %.

**Force-fight monitor.** If the own current differs from the median by more than half the rated
current for 500 ms, the lane commands its channel off, latched until an FCC reset
(`FLT_ACT_FORCE_FIGHT`).

**Actuator monitor (`unit_monitor`).**
- RAM JAMMED and SLIDE JAMMED come from any channel's JAM or SEC_SLIDE bit.
- BYPASS 1 (2): a channel reports that half's bypass open while its hydraulic system is above
  100 bar, for 200 ms.
- NO CHANNEL: the lane is engaged with no channel engaged, for 200 ms.
- NO HYD POWER: both bypasses are open.

**Faults (P2, CBIT, `fcs_act_cbit`).** Every failure path has its own `FLT_` code, set at a
single call site. The detail is actuator × 16 + lane for a channel, or the actuator alone for
an actuator finding.

| Code | Name in the fault log | Code | Name in the fault log |
| --- | --- | --- | --- |
| 100 FLT_MCE_CMD_TIMEOUT | MCE CMD TIMEOUT | 112 FLT_MCE_NO_STATUS | MCE NO STATUS |
| 101 FLT_MCE_CMD_INVALID | MCE CMD INVALID | 113 FLT_MCE_PBIT | MCE SELF-TEST |
| 102 FLT_MCE_LVDT | MCE LVDT | 114 FLT_MCE_TEMP_WARN | MCE TEMP HIGH |
| 103 FLT_MCE_COIL_OPEN | MCE COIL OPEN | 120 FLT_ACT_RAM_JAM | ACT RAM JAM |
| 104 FLT_MCE_COIL_SHORT | MCE COIL SHORT | 121 FLT_ACT_SPOOL_JAM | ACT SPOOL JAM |
| 105 FLT_MCE_PWR_STAGE | MCE POWER STAGE | 122 FLT_ACT_BYPASS1 | ACT BYPASS 1 OPEN |
| 106 FLT_MCE_ISENSE | MCE CURRENT SENSOR | 123 FLT_ACT_BYPASS2 | ACT BYPASS 2 OPEN |
| 107 FLT_MCE_OVERTEMP | MCE OVERTEMP | 124 FLT_ACT_FORCE_FIGHT | ACT FORCE FIGHT |
| 108 FLT_MCE_UNDERVOLT | MCE UNDERVOLT | 125 FLT_ACT_NO_CHANNEL | ACT NO CHANNEL |
| 109 FLT_MCE_HALT | MCE HALT | 126 FLT_ACT_IBIT_CHANNEL | ACT IBIT CHANNEL |
| 110 FLT_MCE_BUS_LOSS | MCE BUS LOSS | | |
| 111 FLT_MCE_STATUS_INVALID | MCE STATUS INVALID | | |

**Crew alerts (`fcs_act_cas`).**

| Alert | Raised when |
| --- | --- |
| ACT FWD / LEFT / RIGHT / TAIL FAIL (warning) | ram jammed; no channel engaged; or, in flight, both bypasses open |
| ACT FWD / LEFT / RIGHT / TAIL DEGRADED (caution) | slide jammed; a bypass open with pressure; or a channel with a failing bit, halted, bus lost, invalid, lost or force fighting. Not raised when FAIL is |

A channel that is only disengaged (lane off, standby) raises no alert.

**BIT.**

| BIT | What it does |
| --- | --- |
| PBIT | Each MCE runs its own self-test. A failed one is logged as `FLT_MCE_PBIT` plus the finding's code. The lane's PBIT still passes and the actuator runs on its other channels (HLR-FCS-182) |
| IBIT | After the stroke step, each lane in turn engages only its own channels (the others are commanded off) and strokes every actuator to 0.3 for 1.2 s. An actuator more than 0.1 off logs `FLT_ACT_IBIT_CHANNEL` and fails IBIT |
| CBIT | The monitors above, continuously |

**Reset.** FCC RESET (`btn fcc_reset`) sends reset requests for 4 frames to FAILED channels. A
channel then repeats its self-test and comes back if it passes. The reset also clears the
lanes' disengage commands and force-fight findings.

## 6 Failure modes and detection times

These times are measured in closed loop by `tests/scenarios/test_act_scenarios.c`, with the
aircraft in a 30 m hover under the FCS. Times are from the moment of injection:
- MCE: the MCE's own monitor sets its bit.
- Fault: the fault is active in the fault table of all three lanes.
- Alert: the CAS message is up.

Times are quantised by the FCC frames (6.25 ms) and the health partition's schedule. "Ram err"
is the largest difference between ram position and voted command. "Att" is the largest pitch or
roll change.

| Failure (command) | Actuator, channel | MCE | Fault | Alert | Ram err | Att | After |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Coil open (`coil_open`) | FWD A | 11.2 ms | 29.4 ms | 30.6 ms DEGRADED | 0.005 | 0.20° | 2 channels, force fight 0.3 % |
| Coil open | TAIL B | 13.8 ms | 29.4 ms | 43.1 ms | 0.003 | 0.20° | 0.5 % |
| Coil short (`coil_short`) | LEFT B / RIGHT A | 0.6 ms | 16.9 ms | 30.6 ms | 0.003 | 0.20° | 0.2 % |
| Power stage stuck on (`stuck_on`) | RIGHT C / TAIL C | 1.2 ms | 16.9 ms | 30.6 ms | 0.003 | 0.20° | 0.2 to 0.4 % |
| MCE halt (`halt`) | TAIL A | (none; watchdog isolates at 10 ms) | 29.4 ms MCE HALT | 43.1 ms | 0.003 | 0.20° | 0.5 % |
| Bus loss (`bus`) | FWD B | 21.2 ms CMD TIMEOUT | 29.4 ms MCE BUS LOSS | 43.1 ms | 0.005 | 0.20° | 0.3 % |
| LVDT winding open (`lvdt`) | TAIL C | 1.9 ms | 16.9 ms | 30.6 ms | 0.003 | 0.20° | 0.4 % |
| Current-sensor bias (`isense`, 0.5 A) | LEFT A | 10.6 ms | 29.4 ms | 30.6 ms | 0.002 | 0.20° | 0.3 % |
| Second channel (coil short after coil open) | FWD B | 0.6 ms | 16.9 ms | 30.6 ms | 0.005 | 0.15° | 1 channel left, still DEGRADED |
| Third channel (coil open) | FWD C | 11.2 ms | 216.9 ms ACT NO CHANNEL | 230.6 ms FAIL | 0.004 | 0.05° | no channel: actuator holds (hydraulic lock) |
| Over-temperature (`overtemp`, 30 K/s) | | TEMP WARN at 2.38 s | OVERTEMP 0.56 s later | 0.58 s later | | | channel FAILED |
| Slide jam (`fault act fwd spool`) with 0.4 forward cyclic | FWD | SEC SLIDE | 16.9 ms after the slide moves | 30.6 ms DEGRADED | 0.284 (normal lag in the manoeuvre) | 16.8° (commanded) | secondary slide meters; aircraft stops again |
| Bypass stuck open (`bypass1`) | LEFT | | 216.9 ms ACT BYPASS 1 OPEN | 218.1 ms | 0.002 | 0.07° | one half carries the load |
| Bypass stuck open (`bypass2`) | RIGHT | | 216.9 ms ACT BYPASS 2 OPEN | 218.1 ms | 0.003 | 0.14° | |
| Ram jam (`fault act fwd jam`) with pitch input | FWD | JAM | 116.9 ms ACT RAM JAM | 130.6 ms FAIL | 0.403 | 5.96° | controllable, no crash over 15 s |
| Ram jam (`fault act tail jam`) with pedal | TAIL | JAM | 116.9 ms | 130.6 ms FAIL | 1.014 | heading 8.5° | yaw authority lost |
| LVDT 5 % offset (through the LVDT hook) | RIGHT C | (none) | 516.9 ms ACT FORCE FIGHT | 530.6 ms | 0.018 | 0.34° | channel commanded to STANDBY; no false jam |

Other cases in the suite:
- Nominal force fight in hover and cruise manoeuvres: 0.6 % simulated, 0 % in the FCS view
  (rounded), and a largest nominal ram lag of 0.374 in rate-limited manoeuvres.
- A failed channel stays latched until FCC RESET, then re-engages.
- Hydraulic system losses: with one system lost, its bypass valves open by design, the other
  half carries on, and no actuator alert is raised. With both lost, the three main-rotor servos
  show ACT FAIL (no hydraulic power); the electric tail actuator does not.
- An open coil at power-up is found by the MCE self-test (MCE SELF-TEST logged, lane PBIT
  passes).
- The IBIT channel test passes when healthy and fails when one lane's channel cannot move its
  actuator.

Unit tests (`tests/unit/test_act.c`) check the loops and monitors on a stand-alone plant:
- Coil open: 13.1 ms. Coil short: 1.2 ms. Stuck on: 1.9 ms. LVDT: 2.5 ms. Current sensor:
  11.3 ms. Bus loss: 19.4 ms.
- Over-temperature at 200 K/s: 476 ms.
- Ram jam on a 0.2 step: 101 ms.
- Slide jam: the secondary slide moves after 1 ms.

## 7 Failure injection

Each failure is a ground-station command (`docs/icd/ground-station-protocol.md`), so the
scenario files can use them too. The ACTUATORS tab has a button for each one.

- `fault mce <fwd|left|right|tail> <A|B|C> <coil_open|coil_short|stuck_on|halt|bus|lvdt|isense|overtemp|none> [value]`
- `fault act <fwd|left|right|tail> <jam|slow|spool|bypass1|bypass2|none>` (`spool` and the
  bypasses on the main-rotor servos only)
- `fault clear` removes all of them.

Interfaces for the other packages:
- **LVDT error model.** `act_sys_t::lvdt_hook` (`sim/actuator.h`) is called for each channel's
  LVDT reading. The sensor-noise package can add its errors there.
- **Telemetry.** `sim/sitl_main.c` (`act_signals`) publishes the per-actuator and per-channel
  signals `act.<act>.*` and `act.<act>.<A|B|C>.*` in the `Actuators (MCE)` group.

## 8 Cost

With the CRC tables and per-step coil coefficients, the actuator model costs 5.19 µs per 625 µs
world step (12.35 µs before those changes). The whole simulator runs at 18.8 times real time on
the development PC.

## 9 Limitations

- **Main-servo ram jam.** The swashplate is not re-mixed around a jammed main-rotor servo.
  The FAIL warning is given and the aircraft stayed controllable in the tests (attitude within
  6°), but the pilot loses part of the cyclic and collective authority.
- **Tail ram jam.** A jam of the tail EMA leaves the tail-rotor pitch fixed, so yaw control is
  lost (the crew alert is ACT TAIL FAIL).
- **Slide jam.** A jam of the primary slide is found only when the valve has to open further
  than the secondary slide's preload allows. Near null it is harmless and stays unseen.
- **Rate limit.** The ram rate is limited to about 2 strokes/s (as in the original lag model).
  Fast manoeuvres show up to 0.37 of lag between command and ram.
- **Simplified models.** The ram flow is quasi-static (no oil compressibility) and the EMA
  motor is modelled in its q-axis only (no commutation).
