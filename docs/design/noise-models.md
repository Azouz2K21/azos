# Sensor noise and error models, and how the flight software copes

Every signal the aircraft sends to the flight control computers (FCC) carries the errors a
real sensor would have: noise, bias, drift, scale-factor and misalignment errors, lag,
quantisation, rotor vibration, temperature effects, dropouts and raw-sensor failures. The
flight software conditions those inputs, monitors them and votes them without nuisance
failures, and it still catches real faults, each with its own fault code.

| Part | Files |
|---|---|
| Error models (simulator, `double`) | `sim/sensors.c`, `sim/sensors.h`, `sim/noise.c`, `sim/noise.h`, `sim/noise_params.h` |
| Conditioning and raw-sensor monitors (DAL A) | `apps/fcs/src/fcs_cond.c`, `apps/fcs/include/fcs_cond.h`, `apps/fcs/include/fcs_filter_params.h` |
| Navigation and air-data reliability (DAL A) | `apps/fcs/src/fcs_nav.c`, `apps/fcs/include/fcs_nav_params.h` |
| Vote tolerances | `apps/fcs/src/fcs_vote.c` |
| Detection reporting (DAL B) | `apps/fcs/src/fcs_bit.c`, `fcs_health.c`, `fcs_maint.c` |
| Requirements | HLR-FCS-100 to HLR-FCS-119 in `docs/do178c/SRS-HLR.md` |
| Tests | `tests/unit/test_noise.c`, `tests/scenarios/test_noise_scn.c` |

Every constant has a unit and a source in its header. A *datasheet* value is quoted from the
named public datasheet or standard. An *assumed* value is an engineering estimate for that
class of equipment.

## 1. Levels, scaling and seeds

| Control | Effect |
|---|---|
| `noise off` / `noise nominal` / `noise high` | Error level. The default is `nominal`. |
| `noise <group> <x>` | Scales one group (0 to 10). The groups are `imu ahrs air radalt gnss incept lvdt nr eng hyd btn vib mag tat`. |
| `noise seed <n>` | Seed for the next start. Each seed gives a reproducible set of sensor units and noise. |
| `AZOS_NOISE=off\|nominal\|high` | Level used by the scenario tests (`tests/scenarios/test_scenarios.c`). |

The errors fall into three categories, and each level sets a gain on each category:

| Category | `off` | `nominal` | `high` |
|---|:-:|:-:|:-:|
| Random (white noise, random walks, Gauss-Markov processes) | 0 | 1 | 2.5 |
| Environment (vibration, downwash, multipath, EMI, tremor, dropout and outage rates) | 0 | 1 | 2.0 |
| Calibration (biases, scale factors, misalignment, offsets) | 0 | 1 | 1.5 |

`high` stands for units at the edge of their specification flown in a harsh environment.

The random numbers come from xorshift64* (Vigna 2016), seeded through the splitmix64
finaliser. There are three streams:

- **Unit:** fixed per seed and lane. It sets each unit's calibration errors.
- **Run:** redrawn at each start. It drives the noise processes.
- **Common:** the environment all lanes share, such as GNSS atmosphere errors and the rotor vibration amplitude.

The lanes therefore see independent sensor errors on top of the same physical environment.

### Noise primitives (`sim/noise.c`)

| Primitive | Model |
|---|---|
| `nz_gauss` | Normal deviate (Marsaglia polar method) |
| `nz_gm` | First-order Gauss-Markov: exact discretisation `x' = a x + sigma sqrt(1 - a^2) w`, with `a = exp(-dt/tau)` |
| `nz_rw` | Random walk `x' = x + k sqrt(dt) w` |
| `nz_white_sigma` | Per-sample sigma of a white process of density N at rate fs: `N sqrt(fs)` |
| `nz_johnson_vrms` | Thermal noise `sqrt(4 k T R B)` |
| `nz_biquad_lowpass` | Second-order Butterworth (bilinear transform) |
| `nz_quant`, `nz_clip`, `nz_lag` | Quantisation, saturation and first-order lag |

## 2. Error models by sensor

Each lane has its own unit of every sensor. The rates are those of the real data buses. The
error terms are listed in the order the model applies them.

### IMU: Safran Sensonor STIM300 (datasheet TS1524), 1.6 kHz

The error model is that of the STIM300 sensing element; the lane board reads it through an
ADIS1647x-style SPI burst ([avionics-buses.md](../icd/avionics-buses.md) section 5), whose 16-bit
words carry ±819 deg/s and ±8.19 g. A value beyond a word sets the burst's saturation bit, as the
sensor's own ±400 deg/s and ±10 g ranges do, so the usable accelerometer range is ±8.19 g
([assumed-data.md](assumed-data.md) section 5, h).

- **Gyro:**
  - ARW 0.15 deg/sqrt(h) (datasheet);
  - bias instability 0.3 deg/h (datasheet), a Gauss-Markov process with τ 300 s;
  - rate random walk 0.02 deg/h/sqrt(h);
  - turn-on bias 5 deg/h (1σ);
  - residual temperature coefficient 0.1 deg/h/K;
  - scale factor ±500 ppm and misalignment ±1 mrad (datasheet);
  - range ±400 deg/s with saturation, and 0.22 deg/h resolution.
- **Accelerometer:**
  - VRW 0.07 m/s/sqrt(h) (datasheet);
  - bias instability 0.05 mg (datasheet);
  - turn-on bias 0.75 mg;
  - temperature coefficient 0.02 mg/K;
  - scale factor 300 ppm and misalignment 1 mrad;
  - range ±10 g, with about 2 µg resolution.
- **Internal filter:** a 66 Hz second-order low-pass.
- **Thermal model:**
  - the powered avionics bay settles 22 ± 4 °C above outside air with τ 900 s;
  - the IMU runs 8 °C above the bay with τ 300 s;
  - the temperature errors are referred to 25 °C.
- **Rotor vibration:**
  - Main components:
    - 4/rev (blade passage, 26.4 Hz at 100 % NR). The vertical level follows a speed table: 0.05 g in hover, a 0.12 g peak in transition near 15 m/s, 0.04 g in cruise and 0.10 g at 70 m/s.
    - 8/rev at 0.3 of the 4/rev level.
    - 1/rev from residual imbalance: 0.015 g lateral and 0.007 g vertical.
    - Angular 4/rev at 0.25 deg/s in roll and pitch.
  - Level and modulation:
    - the levels scale with NR²;
    - the amplitude beats by 15 % (Gauss-Markov, τ 2 s).
  - Mounts: each lane's mount differs by ±15 % in gain and ±15° in phase.
- **Status and temperature words:**
  - the status word carries the saturation and BIT-fail bits;
  - self-test result;
  - temperature in 0.01 °C steps.
- **Faults:** `fault imu_hw <lane> status|selftest|overtemp`. The over-temperature fault ramps 0.5 °C/s to above 85 °C.

### AHRS (certified-AHRS class), 100 Hz

- **Attitude errors:**
  - levelling error per power-on of 0.15° (1σ);
  - wander of 0.05° (Gauss-Markov, τ 60 s);
  - erection error of 0.05 rad per g of horizontal acceleration (τ 30 s, ±30 % between lanes);
  - output noise of 0.01°.
- **Heading errors:**
  - residual compass deviation: 0.3° constant plus 0.4° one-cycle terms;
  - magnetic disturbance of 0.3° (τ 20 s);
  - output noise of 0.02°.
- **Resolution:** ARINC 429 BNR, 15 bits over 180°.

### Pitot-static system: raw pressures, 32 Hz

The FCC no longer receives airspeed and altitude. It receives the raw **static pressure**,
**total pressure** and **probe heater current**, and computes the air data itself (§3).

- **Static transducer:** bias 6 Pa (about 0.5 m), temperature coefficient 0.25 Pa/K, noise 0.25 Pa and resolution 0.1 Pa.
- **Impact pressure:** zero offset 2 Pa and noise 1.5 Pa.
- **Pneumatic lag:** static line 0.25 ± 0.05 s; pitot line 0.1 s.
- **Static-source position error:** 1 % of the impact pressure (1σ). Each lane's static source is a cross-plumbed left and right port pair, which leaves a sideslip error of 0.05 of the impact pressure per radian (1σ, from port asymmetry). A single side port would see about 0.3. With a single port per lane on opposite sides, the 15° sideslip of the cruise autopilot (§7) gave a 26 m lane-to-lane pressure-altitude difference at `high`.
- **Pitot position error:** 1 % (1σ).
- **Rotor downwash (below 15 m/s with the rotor turning):**
  - static error of 18 Pa per port plus a fluctuation of 7 Pa (τ 1.5 s);
  - pitot error of 2 m/s per probe plus a fluctuation of 3 m/s (τ 0.5 s);
  - both fade out as the airspeed rises.
- **Icing:** an unheated pitot in visible moisture below +5 °C ices up at 1/60 of a full blockage per second.
- **Faults (`fault pitot|static <lane> <mode>`):**
  - pitot `blocked` (drain open: the line bleeds to static, τ 2 s), `blocked_sealed` (pressure trapped), `heater` (current drops to 0, icing possible) and `water` (2 s lag plus 50 Pa disturbances);
  - static `blocked` (pressure frozen).

### Total air temperature probe (heated platinum RTD)

- **Probe:** recovery factor 0.98, and a de-icing heater error of 1 °C at rest that fades out by Mach 0.3.
- **Errors:** RTD calibration 0.1 °C (IEC 60751 class A), noise 0.05 °C, time constant 2 s and resolution 0.25 °C (ARINC 429 label 211).
- **Heater current:** 2 A.
- **Faults (`fault tat <lane> heater|open|stuck`):** an open circuit reads 500 °C; `stuck` freezes the reading.

### Magnetometer (Honeywell HMR2300 class), 50 Hz

- **Earth field:** the World Magnetic Model WMM2025 (NOAA/NCEI and BGS, public domain;
  `sim/wmm.c`, coefficients in `params/sim_wmm.ini`) at the geo origin and the present date,
  computed when the origin is set (`world_mag_update`): in late 2026 about 52 500 nT,
  inclination 68.6° and declination 14.8° E at KSEA, and 49 500 nT, 67.2° and 2.8° E at
  52 N 5 E. The GNSS receiver sends the declination as the magnetic variation (ARINC 429
  label 147).
- **Residual errors after compensation:**
  - hard iron 100 nT per axis;
  - soft iron 1 % per matrix term;
  - electrical loads 50 nT (τ 10 s);
  - pitot heater current 30 nT/A along z;
  - rotor 1/rev at 30 nT.
- **Sensor:** noise 5 nT and resolution 6.7 nT (datasheet).
- **Faults (`fault mag <lane> stuck|bias|invalid`):** `bias` adds 5000 nT, standing for a magnetised part.

### Radar altimeter (low-range, ED-30 / DO-155 class), 50 Hz

- **Range model:** slant range from the antenna 1.53 m above the skids.
- **Errors:** scale 0.5 % (1σ), zero offset 0.1 m, noise 0.05 m plus 0.4 % of height, and resolution 0.125 ft.
- **Range limit:** 762 m (2500 ft).
- **Dropouts:**
  - start above 600 m and above 25° of bank or pitch, at up to 2/s, each lasting 0.1 to 0.6 s;
  - there is no track above 40° of bank or pitch.
- **Output:** out of track (above the range, at a steep attitude, in a dropout) the height is
  sent with SSM no computed data; the injected fault `invalid` sends failure warning
  (`sim/devices/dev_a429.c`), and the bus fault `ncd` sends no computed data at any height.

### GNSS (u-blox NEO-M8 class), 10 Hz

- **Common-mode error** (shared by the three receivers):
  - 1 m horizontal and 2 m vertical, τ 300 s.
- **Receiver error:** 0.4 m horizontal and 0.8 m vertical, τ 30 s.
- **Epoch noise:** 0.1 m horizontal and 0.2 m vertical.
- **Velocity noise:** 0.05 m/s horizontal (datasheet) and 0.1 m/s vertical.
- **Ground multipath:**
  - below 20 m: 1 m horizontal and 1.5 m vertical, τ 5 s;
  - also 0.1 m/s on the velocity.
- **Latency:** 30 to 80 ms.
- **Outages:** on average every 900 s per receiver, each lasting 0.5 to 3 s.

### Engine and rotor sensors (FADEC-class channels), 50 Hz

| Signal | Errors | Resolution |
|---|---|---|
| N1 | jitter 0.03 % | 0.01 % |
| TOT thermocouple | time constant 0.6 s ± 3 %; calibration 0.25 % of reading (ASTM E230 type K); cold-junction error 0.5 °C plus 0.02 °C/K of bay temperature; noise 0.5 °C | 0.25 °C |
| Torque | offset 0.3 %, noise 0.3 % | 0.1 % |
| Oil pressure | noise 0.02 bar | 0.01 bar |
| NR | jitter 0.015 % | 0.01 % |

N1 and torque are computed every simulator step. TOT and oil pressure are computed at the
engine data rate.

These are the lanes' channels (the engine interface unit's data). **The engine control units have
their own sensors** (`sim/ecu_host.c`): their torque reading has the noise and the resolution of
the torque row above, each channel with its own random stream, behind a first-order lag of 20 ms
(`ECUH_TQ_TAU_MS`: torquemeter and input filter), and no offset; it follows the noise level like
the rest. Their N1, N2, TOT and lever readings have no error model yet (gap G18 of the safety
verification matrix).

### Pilot inceptors (5 kΩ potentiometers, 12-bit ADC)

| Term | Value |
|---|---|
| Thermal (Johnson) noise of the wiper | `sqrt(4 k T R B)`, with B = 157 Hz (the noise bandwidth of the 100 Hz RC input filter) |
| ADC input noise | 0.5 LSB |
| Reference noise | 10 ppm |
| Quantisation | 12 bits |
| Rigging offset per lane | 0.3 % of span |
| EMI spikes | 0.02/s per channel, 1 to 5 % of span, one FCS sample long |
| Physiological tremor | 8 to 12 Hz (Elble and Koller 1990): 0.2 % at the cyclic, 0.1 % at the pedals, 0.05 % at the collective |
| 4/rev biodynamic feedthrough at the cyclic | 0.15 % at 0.08 g |

### Push buttons

Each button has two poles with up to 1 ms skew between them.

- **On press:** 1 to 4 bounce edges, between 0.3 and 8 ms after the make (J. Ganssle, *A Guide to Debouncing*).
- **Press length:** 80 to 250 ms.
- **On release:** a 50 % chance of up to 2 re-make edges.

### Hydraulic pressure and bus voltage

- **Hydraulic pressure:** noise 0.5 bar and offset 1 bar.
- **Bus voltage:** noise 0.05 V and offset 0.1 V.
- **Servo LVDTs:** these belong to the actuator package, which keeps its simple model.

## 3. Conditioning in the flight software (`fcs_cond.c`, 160 Hz, before the cross-lane exchange)

All airborne code uses only fixed-width integers, `float` and `bool`.

| Signal | Conditioning | Why |
|---|---|---|
| IMU (6 axes) | Notch at 4/rev, scheduled on the voted NR (Q = 3), bypassed below 50 % NR | Removes the blade-passage vibration with 2.2° lag at 3 Hz. 0.5 g of 4/rev is reduced to under 0.0001 g. |
| Accelerations | Second-order Butterworth low-pass at 10 Hz after the notch (navigation only) | Removes 8/rev and residual vibration. |
| Static and total pressure | Range check, then CAS (Saint-Venant), ISA pressure altitude, and vertical speed (frame difference plus a 0.5 s lag) | The FCC computes the air data from the raw pressures. |
| TAT and heater currents | Range check; heater current below 1 A for 2 s is a fault | Heater monitoring. |
| Magnetometer | Field strength within ±30 % of 49 500 nT for 1 s; frozen-sample check | Monitoring. |
| Inceptors | Median of the last 3 samples, then a second-order low-pass at 8 Hz; spike counter | Removes one-sample EMI spikes, tremor and 4/rev feedthrough. |
| Cyclic, pedals and collective detent | Dead band with 0.01 hysteresis | Tremor does not chatter at the edge of the dead band or the detent. |
| Buttons | 350 ms lockout after an accepted press; stuck after 5 s held | Covers press and release bounce. |
| TOT | Lead-lag (1 + 0.6 s)/(1 + 0.05 s), bilinear transform | Cancels the thermocouple lag. Without it the TOT topping loop oscillated at hot and high. |
| Sensor invalid flags | Persistence per group before a report; the data leave the vote at once | Persistence times: IMU and AHRS 0.1 s, air data 0.5 s, radar altimeter 2 s, GNSS 5 s, engines 0.5 s, magnetometer 1 s. |

A filter whose output is not finite is reset and reported (`FLT_COND_FILTER`).

### Cross-lane vote tolerances (`fcs_vote.c`)

- **Radar altimeter:** the miscompare threshold grows by 6 % of height. This is two times 3σ of the 0.5 % scale error at `high`.
- **Airspeed and pressure vertical speed:** not compared below 15 m/s, because of rotor downwash.
- **Magnetometer:** threshold of 4000 nT per axis. This is 3.7σ of the lane-to-lane difference at `high`: 1.5 % soft iron on 49.5 µT plus 150 nT hard iron gives 1.1 µT. The earlier 1500 nT threshold failed healthy sensors at `high`.
- **TAT:** 5 °C for 10 s.

## 4. Navigation (`fcs_nav.c`)

### Horizontal complementary filter

- **Inputs:** inertial acceleration from the conditioned IMU, corrected by the GNSS.
- **Gains:** Kv 0.8/s, Kpv 0.1/s² and Kp 0.5/s.
- **Delay compensation:** a 16-frame (100 ms) buffer.
- **Innovation gates:** 30 m and 5 m/s. A rejected epoch is reported after 1 s; after 2 s of continuous rejection the filter resets to the GNSS.
- **Coasting:** up to 5 s without GNSS.
- **Settling:** the filter counts as settled after 5 s using the GNSS.

### Vertical complementary filter

- **Gains:** K_hdot 1.2/s and K_alt 0.8/s.
- **References:**
  - the GNSS altitude;
  - below 50 m of radar height, the radar height plus a ground elevation estimate, because GNSS height noise near the ground is 1 to 2 m. The estimate follows (GNSS altitude − radar height) with τ 30 s at and above 10 m/s of ground speed. Below 10 m/s τ grows as 1/speed, so the estimate averages over 300 m of track: the terrain under a hovering aircraft does not change, but the GNSS height error does. With a fixed 30 s, a 30 m hover at `high` wandered between 27 and 40 m following the GNSS error; now it stays within 29.7 to 31.2 m (§6);
  - otherwise the pressure altitude minus a barometric bias estimated against the GNSS with τ 60 s.
- **Reference shift:** a reset or realignment adds its step to the altitude and position references, so altitude hold and position hold do not jump.
- **Validity:** a filter started on an unbiased pressure altitude becomes valid only after 1 s, once the pressure vertical speed has settled.

### CCDL equalisation of slow states

The slow estimator states travel on the CCDL: ground elevation, barometric bias and wind. A
lane that restarts takes the voted values, so it re-engages without a miscompare.

The wind has two parts in heading axes. Along the heading it is the ground speed less the true
airspeed (60 s, frozen while airspeed and prediction disagree). Across the heading it follows the
sideslip measured from the balance of the side forces (lateral specific force against the tail
rotor's side force, 5 s, from 15 m/s of airspeed), and is remembered below. The sideslip
estimate of the yaw law is the angle of the ground velocity less this wind from the heading
([control-law-design.md](control-law-design.md) section 5.5, HLR-FCS-243).

### Reliability monitors

| Monitor | Declared when | Fault |
|---|---|---|
| Airspeed | Measured minus (GNSS velocity − wind) along the heading differs by more than 10 m/s for 3 s (checked above 20 m/s; the wind is frozen while the difference exceeds 5 m/s) | `FLT_AIRSPEED_UNREL` (216) |
| Pressure altitude | Pressure altitude − bias − GNSS altitude exceeds 60 m for 5 s | `FLT_BARO_ALT_UNREL` (217) |
| Pressure vertical speed | Differs from the GNSS vertical speed by more than 3 m/s + 20 % of it for 5 s | `FLT_BARO_VS_UNREL` (218) |
| Heading | Magnetic heading (tilt-compensated, plus the GNSS magnetic variation) differs from the AHRS heading by more than 10° for 5 s (checked below 40° of bank and pitch) | `FLT_HDG_DISAGREE` (219) |

Each declaration clears after 10 s of agreement.

## 5. Fault codes

Each detection point has its own code. Where a code carries a lane, the detail field holds
it.

| Code | Name | Detection |
|---:|---|---|
| 200 | `FLT_SENSOR_INVALID` | Invalid indication persisted (detail = group × 16 + lane) |
| 201 | `FLT_IMU_STATUS` | IMU status word: saturation or BIT fail |
| 202 | `FLT_IMU_TEMP` | IMU outside −40 to 85 °C for 1 s |
| 203 | `FLT_IMU_STUCK` | Raw IMU identical for 100 ms while the vote changes |
| 204 | `FLT_IMU_SELFTEST` | IMU self-test failed |
| 205 | `FLT_PRESS_RANGE` | Raw static or impact pressure out of range for 100 ms |
| 206 | `FLT_PITOT_HEAT` | Pitot heater current below 1 A for 2 s |
| 207 | `FLT_TAT_HEAT` | TAT heater current below 1 A for 2 s |
| 208 | `FLT_TAT_RANGE` | TAT outside −70 to 100 °C |
| 209 | `FLT_TAT_MISCOMPARE` | TAT more than 5 °C from the others for 10 s |
| 210 | `FLT_MAG_RANGE` | Field strength more than 30 % off for 1 s |
| 211 | `FLT_MAG_STUCK` | Raw field identical for 1 s while the vote changes |
| 212 | `FLT_COND_FILTER` | Non-finite filter output; the filter is reset |
| 213 | `FLT_NOTCH_SCHED` | NR invalid; the notch is not scheduled |
| 214 | `FLT_INCEPT_SPIKE` | More than 8 inceptor spikes in 1 s |
| 215 | `FLT_BTN_STUCK` | Button held for 5 s |
| 216 to 219 | air data and heading | See §4 |
| 220 | `FLT_NAV_GNSS_REJECT` | GNSS rejected by the gate for 1 s |
| 221 | `FLT_NAV_RESET` | Navigation filter diverged and was reset |

## 6. Verification and results

### Unit tests (`tests/unit/test_noise.c`, 16 cases)

These are measured on 250 s of a lane's static IMU output at `nominal`.

| Check | Measured | Expected |
|---|---|---|
| Gyro Allan deviation at 1 s | 8.91 deg/h | ARW 9.00 deg/h (pass: within 15 %) |
| Gyro Allan deviation at 10 s | 2.17 deg/h | 2.85 deg/h (pass: within 30 %; with only 25 independent 10 s spans the estimator itself has about 20 % uncertainty) |
| Accelerometer Allan deviation at 1 s | 0.109 mg | VRW 0.119 mg |
| Gyro PSD, 1 to 20 Hz | 3.92e-9 (rad/s)²/Hz | 3.81e-9 (pass: within 10 %) |
| Gauss-Markov Allan peak | 0.616 σ | 0.62 σ (IEEE Std 952 Annex C) |
| Johnson noise: 5 kΩ at 70 °C over 157 Hz; 1 kΩ at 300 K in 1 Hz | 0.122 µV; 4.07 nV | `sqrt(4kTRB)` |
| Notch gain | 0.000 at f0, 0.98 at f0/2 | |
| 0.5 g of 4/rev after the notch | 0.0000 g | |
| TOT ramp error | probe 48.3 °C behind; compensated −4.4 °C | |
| Inceptor spikes | one every 25 frames: not reported; one every 4 frames: reported | |

The other cases cover:

- the air-data formulas;
- the IMU, magnetometer and pressure monitors;
- filter divergence and reset;
- pilot shaping;
- invalid persistence;
- a one-to-one check that every detection bit gives its own fault code.

### Long flights without false alarms (`tests/scenarios/test_noise_scn.c`)

Each flight lasts about 10 minutes and is flown at `nominal` and at `high`; each flight at each
level is a test case of its own (six cases), so that a parallel run (`tools/run_scenarios.py`)
spreads them over processes. The test samples every 0.1 s and fails on any of these:

- a lane not engaged;
- a lane not in OPERATE;
- an input group failed;
- any active fault.

It also fails if any fault is logged during the flight.

The approach flight flies the `approach` scenario to the pad, decelerates to a hover with
HOVER, holds the hover, and then lands with AUTO LAND.

Measured on 2026-12-01 on the code of `develop` at commit 5e6d96e (Windows build, gcc `-O2`),
each flight run on its own:

| Flight | Level | Time | Height band | Horizontal drift | Nav velocity error (rms) | TAS error (rms) | Faults |
|---|---|---:|---|---:|---:|---:|---:|
| Hover at 30 m | nominal | 600 s | 29.8 to 30.2 m | 2.9 m | 0.04 m/s | — | 0 |
| Hover at 30 m | high | 600 s | 29.7 to 31.2 m | 5.1 m | 0.07 m/s | — | 0 |
| Cruise, 300 m at 50 m/s | nominal | 600 s | 299.3 to 306.1 m | — | 0.04 m/s | 0.10 m/s | 0 |
| Cruise, 300 m at 50 m/s | high | 600 s | 298.8 to 315.3 m† | — | 0.07 m/s | 0.18 m/s | 0 |
| Approach, hover and landing | nominal | 563 s | down to touchdown | — | 0.08 m/s | 0.13 m/s | 0 (touchdown 0.43 m/s) |
| Approach, hover and landing | high | 563 s | down to touchdown | — | 0.10 m/s | 0.20 m/s | 0 (touchdown 0.48 m/s) |

† The altitude above 50 m is GNSS-referenced, and the GNSS common-mode vertical error at `high`
is 5 m (1σ, τ 300 s).

When the noise models were first merged the cruise TAS error was 1.2 to 1.3 m/s rms, mostly the
pitot reading low in a 15° sideslip that the cruise autopilot then built up; the sideslip was
fixed later (HLR-FCS-135, §7).

**False-alarm rate:** there were 0 false alarms in 2.9 lane-hours, over all six flights and
three lanes at both levels. At the 95 % confidence level that bounds the rate below about
1 per lane-hour (3 / 2.9 h). The host logged no partition-budget fault in these flights; when
the noise models were first merged it logged 145, all from the wall-clock budget measurement
that the host port has since replaced (§7).

### Fault detection times

Each fault is injected in cruise after 20 s, at `nominal`. Five seconds after detection, the
test checks that all three lanes are still engaged and that the aircraft has not crashed. The
full-lever climb case skips the engagement check.

| Fault injected | Code | Detected after | Limit |
|---|---:|---:|---:|
| IMU status word BIT fail (lane A) | 201 | 0.02 s | 1 s |
| IMU self-test failed (lane B) | 204 | 0.02 s | 1 s |
| IMU over-temperature, ramp 0.5 °C/s from about 45 °C (lane C) | 202 | 80.0 s (1 s after crossing 85 °C) | 150 s |
| Pitot heater failed (lane A) | 206 | 2.02 s | 5 s |
| TAT probe heater failed (lane B) | 207 | 2.02 s | 5 s |
| TAT probe open circuit (lane C) | 208 | 0.02 s | 1 s |
| TAT probe stuck, then outside air +20 °C (lane A, reported by lane B) | 209 | 10.6 s | 60 s |
| Magnetometer invalid (lane A) | 200 (detail 160) | 1.01 s | 3 s |
| Magnetometer frozen, in a turn (lane B) | 211 | 3.21 s | 10 s |
| Common 5 µT magnetometer bias, all lanes | 219 | 5.03 s | 20 s |
| All pitot inlets blocked | 216 | 3.92 s | 20 s |
| All static ports blocked, full-lever climb (7.5 m/s) | 218 | 5.68 s | 20 s |
| All static ports blocked, ALT 300 to 500 m | 217 | 29.9 s | 90 s |

Each detection time is the persistence plus the time the condition takes to build up. For the
TAT probe, the outside air has to warm past the 5 °C threshold first. For the static ports,
the climb has to open a 60 m difference first.

### Existing scenarios with noise on

When the noise models were merged, the closed-loop suite had 33 scenario cases from before plus
the 6 long flights above, and it passed at every level:

| `AZOS_NOISE` | Result | Run time |
|---|---|---:|
| `off` | 33 of 33 | 50 s |
| `nominal` (default) | 39 of 39 | 5 min 21 s (with the long flights) |
| `high` | 33 of 33 | 49 s |

The noise cases set their own levels, so they run only with `AZOS_NOISE` unset or `nominal`.
Every scenario case added since runs at the default level, `nominal`, in every CI run (84 cases
on 2026-12-01; [SVCP.md](../do178c/SVCP.md) section 4).

The engine-failure take-off (`scenarios/eng2_fail_takeoff.scn`) was also flown with 20 noise
seeds at `nominal` and 20 at `high`, with no hard landing.

## 7. Limitations and open points

- **Assumed parameters:** most environmental parameters are assumptions for the class of equipment, marked *assumed* in `sim/noise_params.h`. Vibration levels, downwash, multipath and the AHRS errors should be replaced with measured data when it is available.
- **Partition budget faults on the host:** `FLT_OS_BUDGET` (40) used to measure wall-clock execution time, which the Windows scheduler stretched whenever other programs ran, as during parallel builds. The host port now measures the processor time of the simulator's thread ([os-timing.md](os-timing.md)), and the long flights of §6 logged none. The long-flight test still counts these faults separately and does not treat them as sensor false alarms, because cache and memory contention from other programs can still lengthen a release. In an unloaded run with the wall clock the largest execution time was 155 µs (vote) against a 300 µs budget.
- **Allan deviation at 10 s:** the tolerance is 30 %, because the estimator uncertainty is large for a 250 s record. A longer record would tighten it, at the cost of test time.
- **Engine limiter:** TOT topping at hot and high relies on the lead compensation. Its gain of 12 amplifies thermocouple noise, so the limiter stays the most noise-sensitive loop.
- **Simulator hold:** the simulator holds the aircraft for up to 8 s while the lanes start. Position is frozen and velocity stays at trim, which the navigation filter sees as inconsistent. The vertical alignment gate (FNP_V_ALIGN) and the reference shift handle it. A real aircraft starts on the ground.
- **Sideslip in autopilot cruise (resolved):** when the noise models were merged, the aircraft in the `cruise` scenario with ALT, HDG and SPD engaged built up 15° of sideslip over about 200 s and drifted south at 13 m/s with the heading held at 090; the pitot read about 3.5 % low as a result. It happened with noise off too. The forward-flight lateral channel has since been fixed (HLR-FCS-135): the scenario test `s_ap_cruise_sideslip` (`tests/scenarios/test_missions.c`) flies ten minutes of autopilot cruise and requires the sideslip to stay below 3° and the heading within 1° of the selection, and the cruise TAS error of §6 is now 0.1 to 0.2 m/s rms.
- **Magnetometer vote threshold:** it is sized for `high` calibration errors. A single-lane magnetometer bias smaller than about 4 µT (about 10° of heading) is caught by the heading cross-check, not by the vote.
