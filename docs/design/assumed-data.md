# Assumed data

A parameter or fault severity is `assumed` when no document gives its value: it was chosen for
the model or the design and has not been checked against data
([parameters.md](parameters.md) section 2, [fault-catalogue.md](fault-catalogue.md) section 1).
Every assumed parameter has a one-line `rationale` in its entry; the tables of parameters.md
section 5 show it. This note lists the public data the values were checked against, what is
still assumed and why, what real data would replace it, what the value affects, and the values
that differ from their source.

After the reviews of December 2026, **719 of 3157 parameters** (none unused) and **94 of 327
fault codes** are assumed (before the first review: 997 of 3070 parameters, 33 of them used
nowhere, and 210 fault codes). The electrical power system added 48 assumed parameters and 4
assumed fault severities afterwards, and the tail rotor drive failure response 59 assumed
parameters (section 2; `python tools/gen_params.py --check` and
`python tools/gen_faults.py --check` print the present totals). The reviewed entries name their source: an HLR, a design note, an
ICD, a standard, a definition or a data sheet. The second review (section 5) set the engine,
rotor-speed and never-exceed-speed limits to the type-certificate data sheets.

## 1 Public data used

| Document | Edition | What was checked |
|---|---|---|
| UK CAA type-certificate data sheet UK.TC.R.00064, EC135 (the UK validation of EASA.R.009) | Issue 03, 29 January 2026; section 15, EC135 T2+ | Main rotor: bearingless, 4 blades, diameter 10.20 m (III.2, III.4.2). Fenestron: 10 blades, diameter 1.00 m (III.2, III.4.3). Two Arrius 2B2 (III.5.1) and their installed limits (page 118, III.5.3.1: AEO take-off 2 x 78 % torque, 100 % N1, 897 deg C; AEO maximum continuous 2 x 69 %, 99 %, 879 deg C; OEI 30 s 128 %, 105 %, 1024 deg C). Usable fuel 700.5 l (III.7.1). VNE 155 KIAS at MSL (page 119, III.8). Rotor speed 97 to 104 % power on; power off at most 106 %, at least 85 % above 1900 kg (page 119, III.9). Maximum mass 2910 kg (III.12) |
| EASA type-certificate data sheet E.029, Arrius 2 series engines | Issue 09, 15 March 2019 | Arrius 2B2 ratings: take-off 480 kW, maximum continuous 432 kW, OEI 485 kW continuous, 544 kW 2 min, 557 kW 30 s (page 7, III.6). TOT limits: take-off 897, maximum continuous 879, 30 s OEI 1024, 2 min OEI 994, OEI continuous 942, starting 819 unlimited and 910 for 5 s (page 9, IV.2.1). Oil pressure at least 130 kPa above 60 % N1 (page 9, IV.3.2). N1: 100 % = 54117 rpm, 60 % least stabilised (page 10, IV.4.1) |
| NOAA/NCEI and BGS, The US/UK World Magnetic Model for 2025-2030 (WMM2025) | WMM.COF and WMM2025_TestValues.txt of the WMM2025 release (December 2024) | Gauss coefficients and secular variation (`sim/wmm_params.h` from `params/sim_wmm.ini`); the model reproduces the published test values to 0.01 nT and 0.006 deg of declination (unit test "World Magnetic Model WMM2025 against NOAA test values") |
| UK Air Accidents Investigation Branch, Aircraft Accident Report 3/2015, EC135 T2+ G-SPAO | published 23 October 2015; sections 1.11.4.2 (page 32), 1.11.4.3 (page 33) and 2.1.6 (page 81) | Architecture of the electrical power system only: two engine-driven generators, a battery that supplies the aircraft when both are off line (BAT DISCH), shed buses disconnected automatically with both generators lost and restored by the guarded SHED BUS switch (NORM / EMERG). No rating, resistance, protection setting or load ([electrical-power.md](electrical-power.md)) |
| CIGI ICD version 3.3 (SISO), [cigi-ig.md](../icd/cigi-ig.md) | as cited in the ICD | IG message rates, phases, identifiers, view and light values, minor version, timestamp tick |
| Standards and definitions | as cited in each entry | ISA (ICAO Doc 7488), standard gravity (3rd CGPM, 1901), WGS 84 (NIMA TR8350.2), IEC 60028 (copper), G. Marsaglia, Xorshift RNGs (2003), IEEE Std 952 (Allan variance), IEEE 802.3 (CRC-32, Ethernet frame), RFC 768 (UDP), RFC 8259 (JSON), ISO 8601 (dates), ISO/IEC 9899 (`struct tm`), NXP UM10204 (I2C), TI INA226 and TMP117 data sheets, ASTM D1655 (Jet A-1 density) |

The EASA copy of the EC135 data sheet could not be fetched by a script (the EASA site asks for
a browser), so the UK validation, which reproduces it, is cited.

## 2 Parameters that stay assumed

| Area | Database files (assumed) | Why assumed | What would replace it | What it affects |
|---|---|---|---|---|
| Tactile cues and envelope shaker | `fcs_cue.ini` (13) | Onsets and gains chosen for the model; no flight manual | Flight-manual limits and a pilot-in-the-loop evaluation | When and how hard the sticks shake |
| Flight management | `fcs_fms.ini` (14) | Capture hysteresis, gains and time estimates set in the mission scenarios | Flight-test tuning and handling-qualities evaluation | Guidance path, phase changes, displayed times |
| Input conditioning and navigation | `fcs_filter.ini` (8), `fcs_nav.ini` (3) | Thresholds and constants without sensor test data | Data sheets and noise tests of the chosen sensors | Detection time and false-alarm rate of the monitors, navigation start-up |
| Sizes of the target | `kernel.ini` (3), `kernel_faults.ini` (2), `fcs_lane.ini` (1), `hal_bus.ini` (4) | Log depths, a stack size, the CCDL FIFO and magnetometer self-test bits with no target hardware | Target memory map, worst-case stack analysis, the chosen device's data sheet | Memory use, records kept, self-test pass band |
| Helicopter model | `sim_heli.ini` (95), `sim_drivetrain.ini` (4) | Inertias, blade aerodynamics, hub stiffness, fuselage and tail areas, engine dynamics, hydraulics, skids: not in the public data sheets (section 1 gives what is) | Manufacturer data (flight manual, maintenance manual, engine installation manual), published system identification or flight test | The handling of the model and so every closed-loop scenario |
| Electrical power system | `sim_elec.ini` (43), `fcs_power.ini` (2), `fcs_elec.ini` (4) | Generator and battery ratings and resistances, protection settings, loads, hold-up times and the battery data of the endurance: the public report gives the architecture, not the numbers | Electrical load analysis, generator control unit and battery data sheets, the power supply specification of the flight computer (hold-up time) | The dip while a bus fault is cleared (30 to 60 ms) against the hold-up time (200 ms), the battery endurance (30 min), the alert thresholds |
| Backup control unit | `bcu.ini` (5), `sim_bcu.ini` (4), `sim_world.ini` (2: `WORLD_FMU_REV_*`) | The scale and range of the unit's own gyros and inceptor sensors and their errors; its load (4 A, in `sim_elec.ini`); the reversion governor of the fuel metering units that governs the rotor when no lane commands the engines, and the hard-wired fuel shut-off: no such units are defined | Data sheets of the chosen gyro and position sensors; the engine manufacturer's fuel control unit | The trim and the rate damping of the backup law; the rotor speed during a landing on the backup (96 to 107 %) |
| Tail rotor drive failure and autorotative landing | `fcs_tail.ini` (23), `fcs_guid.ini` (`GUI_AR_*`, 29), `fcs_drivetrain.ini` (`FCS_DRV_TR_SPD_*`, 4), `fcs_nav.ini` (`FNP_SLIP_FUS_S`, `FNP_SLIP_CQ_MIN`), `sim_heli.ini` (`HELI_TR_RUNDOWN_S`) | Detection thresholds, the speed band, the sideslip limit and the glide, flare and cushion of the landing are tuned on this model ([tail-rotor-failure.md](tail-rotor-failure.md)); the run-down time of the fan is a guess | The flight manual's procedure and speeds for the type, fin and fuselage aerodynamic data, flight-test autorotation data, the tail gearbox sensor's data sheet | Detection time and false alarms, the sideslip and the height held on the fin, the touchdown of the autorotative landing |
| Actuators and MCE | `sim_actuator.ini` (53) | No actuator or electronics chosen | Actuator specification and acceptance-test data | Servo response and the timing of the MCE monitors |
| Sensor errors | `sim_noise.ini` (190) | Class figures of an assumed sensor set ([noise-models.md](noise-models.md)); the IMU error model is a STIM300 while its bus is an ADIS1647x-style burst (section 5, h) | Data sheets of the chosen units (for example STIM300, u-blox NEO-M8) and Allan-variance tests | Monitor false alarms, filter accuracy, the long noise flights |
| Wind and gusts | `sim_world.ini` (13) | Shapes of the wind, gust and microburst models, not fitted to data | A standard model (MIL-HDBK-1797 discrete gusts, FAA microburst data) | Disturbance scenarios |
| Game controller | `sim_pad.ini` (131) | Feel set by hand on a DualSense | Human-factors evaluation | Piloted sessions, and the controller feedback checked by the cue scenarios |
| Mission planning against the terrain | `sim_route_plan.ini` (9) | The corridors and clearances of the climb-out, the approach and the go-around (`RPL_GA_CLR_M`, 50 m over the terrain under the racetracks, the final phase of a PANS-OPS missed approach; `RPL_GA_WIND_MS`, the 20 m/s wind that sizes the racetracks checked), the take-off and landing fuel allowances and the power margin, chosen for the model ([mission-planning.md](mission-planning.md) section 3) | An operator's procedure design to PANS-OPS (Doc 8168) for each site, and the operator's fuel policy | Whether a route is accepted, and the go-around terrain minimum the flight computers receive |
| Test equipment | `sim_ig.ini` (67), `sim_terrain.ini` (17), `sim_gtiles.ini` (25), `sim_dev.ini` (31), `sim_mission.ini` (5), `sim_bit.ini` (5), `sim_commands.ini` (1) | Settings of the visuals, terrain, tiles budget, bus models and fault injection, chosen for the test equipment | None needed: they become `design` once reviewed as test-equipment settings | Visuals, logs and injected faults; not the flight software |

## 3 Fault severities that stay assumed

| Codes | Why assumed | What would replace it | What it affects |
|---|---|---|---|
| 94 flight-software codes without a crew alert (`faults/fcs.ini`) | CAUTION is the importer's default; no document classifies a fault that the crew is not told about | The functional hazard assessment and system safety assessment (ARP4761) | The severity of the record in the fault logs and on the ground station; the response is set by the detection code |

The 122 severities reviewed in this pass follow the rule of fault-catalogue.md section 1: the
level of the crew alert in the CAS table of HLR-FCS-072, or the log severity of the HAL call
sites (avionics-buses.md section 8); `FLT_FAULT_CLEARED` is INFO by
[control-law-design.md](control-law-design.md) section 7.4.

## 4 Values that differ from their source

The first review changed one simulator value to its source: `HELI_A_TR`, the Fenestron disc area,
from 0.8 to 0.785 m² (pi D² / 4 of the 1.00 m diameter in the EC135 data sheet). The second
review (section 5) changed the engine, rotor-speed and VNE values. What still differs:

| Parameter | Value | Source says | Why kept |
|---|---|---|---|
| Model TOT map (`sim_heli.ini`) | 864 deg C at 100 % N1, 40 deg C, 2500 m | The Arrius 2B2 is TOT-limited at 897 deg C on hot days, before 100 % N1 | No public TOT-against-power data to fit it to. With the official limits the model engines reach the N1 limit before the TOT limit everywhere; the TOT branch of the limiter and of the cue stays verified by unit tests |
| Time-limited ratings | not implemented | Maximum continuous 2 x 69 %, 99 %, 879 deg C; OEI 2 min 994 deg C and continuous 942 deg C (III.5.3.1, E.029 IV.2.1) | The FADEC tops at the take-off (AEO) and 30 s OEI limits only, with no rating timers. Follow-up |
| `CUE_VNE` with altitude | 79.7 m/s at every altitude | VNE 155 KIAS at MSL; its reduction with density altitude is in the flight manual, which is not public | The sea-level value is used everywhere, which is not conservative at altitude. Follow-up |

Sources that were wrong and are now corrected (no value changed): `FNP_BARO_VS_REL` (a
"standard" that is HLR-FCS-116), the `BP_A429_*` entries whose source was their group heading,
`FMS_LIM_XT` (unit m), `FCP_TAT_RECOVERY`, `HELI_MASS` (its source called the 2700 kg operating
mass the maximum take-off mass, which is 2910 kg) and 36 simulator entries whose source only
repeated the group heading or the description (now `assumed` with a rationale).

## 5 Official-data review (December 2026): decisions

Each value below is in its database entry with the document, edition, page and paragraph. The
behaviour was rechecked with every unit and closed-loop test; the figures come from those runs.

| Item | Decision | Before → after | Behaviour and tests |
|---|---|---|---|
| a. Engine power, transmission limit | Model engine at the Arrius 2B2 take-off and maximum continuous ratings (E.029 page 7, III.6). 100 % torque of the flight software is 432 kW (`CUE_W_PER_TQ`), so the 30 s OEI limit of 128 % is 553 kW, within 1 % of the 557 kW rating. AEO torque limit 2 x 78 % (III.5.3.1), the transmission limit | `HELI_P_ENG_REF` 500 → 480 kW, `HELI_P_MCP` 450 → 432 kW, `CUE_W_PER_TQ` 4500 → 4320 W/%, `FCS_ENG_AEO_TQ_MAX` 100 → 78 % | A vertical climb at sea level and 2700 kg now takes the full 2 x 78 % at 5.8 m/s (lever 0.8: 4.2 m/s). The FADEC's torque limiter then limit-cycled (torque 84 → 31 %), so its gain is scaled by `FCS_ENG_LIM_TQ_SCALE` 0.25 (at 1 it limit-cycles; at 0.1 it overshoots in the hot-and-high recovery) |
| b. TOT, N1, torque, oil | Installed take-off (AEO) and 30 s OEI limits of III.5.3.1; start abort at the unlimited starting TOT, 819 deg C (E.029 IV.2.1); oil 130 kPa (E.029 IV.3.2) | AEO N1 102 → 100 %, TOT 850 → 897 deg C; OEI TOT 900 → 1024 deg C, torque 130 → 128 % (N1 105 % unchanged); start 850 → 819 deg C; oil 1.2 → 1.3 bar | Hot days are N1-limited (40 deg C, 2500 m: N1 99.7 %, TOT 864 deg C). The hot-and-high scenario and the power-limit cue case now check the N1 limit (cue stop source N1 at 30 deg C, 2500 m). An OEI hover at 2700 kg needs 127.5 %, so the OEI cue case flies with 300 kg of fuel (116 %) |
| c. Rotor speed (`HLT_NR_*`) | III.9: 97 % power on, 106 % power off; new `HLT_NR_LOW_OFF`, 85 %, for power off (above 1900 kg) | low 95 → 97 %, high 108 → 106 %; `GUI_NR_DROOP` 95 → 98 % | The rotor-droop protection acts 1 % above the alert. After a pull through the soft stop at 30 deg C and 2000 m the rotor is back in the band at once (it took 5.9 s at 95 %; HLR-FCS-201 asks 5 s). Beyond the hover ceiling the protection gives height away (40 deg C, 2500 m: 5 m lost in 4 s, rotor kept) |
| d. `CUE_VNE`, IAS or TAS | 155 KIAS = 79.7 m/s (III.8). The cue uses the FCS airspeed: the calibrated airspeed from the voted raw pressures (IAS without position error), else the predicted airspeed (wind estimate and ground speed, so TAS-like), else the ground speed (LLR-FCS-NAV-006) | 82 → 79.7 m/s | The speed shaker starts 2.3 m/s earlier; cue cases pass unchanged |
| e. Magnetic field | WMM2025 in the simulator at the geo origin and date (`sim/wmm.c`), replacing three fixed values for 52 N 5 E. The GNSS sends the variation as ARINC 429 label 147; the FCS adds the voted variation of the last valid fix to the magnetic heading, which is invalid until one has arrived. The fixed declination `FNP_MAG_DECL` is removed | KSEA: 2.6 → 14.8 deg E; 52 N 5 E: 2.6 → 2.8 deg E (the date) | The magnetic-heading monitor is right at any origin. CCDL sensor message 248 → 252 bytes (layout version 3), CCDL load 14.1 %, GNSS receiver 3.3 %. Unit tests: NOAA test values, the origin change, the heading with the variation |
| f. CBIT warnings | `BP_FLT_CB_VOLT_WARN` and `BP_FLT_CB_CUR_WARN` ADVISORY: their call sites log `BP_SEV_WARNING`, which fault-catalogue.md section 1 maps to ADVISORY | CAUTION → ADVISORY | Ground-station and log severity only |
| g. Fenestron gear ratio | One value, `IG_TR_GEAR_RATIO` 9.07 (about 3584 / 395 rpm), used by the simulator, ground station, Unreal IG and mock IG; `check_rules.py --check` keeps them equal. Assumed, since neither speed is in the data sheet | 8.95 and 9.07 → 9.07 | Fenestron animation only |
| h. IMU | Two models kept and documented. The error model is the STIM300 sensing element (TS1524, the only public data set of this class); the lane-board interface is an ADIS1647x-style SPI burst (the HAL driver's ICD); no single real part has both. Made consistent: a value beyond a 16-bit word (the accelerometer word reaches ±8.19 g, below the STIM300's ±10 g) now sets the burst's saturation bit, so the IMU is declared bad instead of being clipped silently | silent clip → saturation reported | Scenario "raw faults detected: IMU": a 900 deg/s rate, beyond the ±819 deg/s word, gives `FLT_IMU_STATUS` in 0.02 s. Follow-up: choose one real unit and take both models from it |
| i. Tests | Power-up BIT, initiated BIT, FCC reset and master-lamp acknowledgement (LLR-FCS-BIT-001 to 022), lane restart in flight (HLR-FCS-057), automatic take-off and landing (HLR-FCS-038), height above ground, airspeed and load factor (HLR-FCS-023) | | 8 new scenario cases, 3 new unit tests |
