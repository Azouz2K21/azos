# Assumed data

A parameter or fault severity is `assumed` when no document gives its value: it was chosen for
the model or the design and has not been checked against data
([parameters.md](parameters.md) section 2, [fault-catalogue.md](fault-catalogue.md) section 1).
Every assumed parameter has a one-line `rationale` in its entry; the tables of parameters.md
section 5 show it. This note lists the public data the values were checked against, what is
still assumed and why, what real data would replace it, what the value affects, and the values
that differ from their source.

After the review of December 2026, **706 of 3037 parameters** (none unused) and **88 of 314
fault codes** are assumed (before: 997 of 3070 parameters, 33 of them used nowhere, and 210 fault
codes). The reviewed entries name their source: an HLR, a design note, an ICD, a standard, a
definition or a data sheet.

## 1 Public data used

| Document | Edition | What was checked |
|---|---|---|
| UK CAA type-certificate data sheet UK.TC.R.00064, EC135 (the UK validation of EASA.R.009) | Issue 03, 29 January 2026; section 15, EC135 T2+ | Main rotor: bearingless, 4 blades, diameter 10.20 m (III.2, III.4.2). Fenestron: 10 blades, diameter 1.00 m (III.2, III.4.3). Two Arrius 2B2 (III.5.1) and their installed limits (III.5.3.1). Usable fuel 700.5 l (III.7.1). VNE 155 KIAS at MSL (III.8). Rotor speed 97 to 104 % power on, up to 106 % power off (III.9). Maximum mass 2910 kg (III.12) |
| EASA type-certificate data sheet E.029, Arrius 2 series engines | Issue 09, 15 March 2019 | Arrius 2B2 ratings: take-off 480 kW, maximum continuous 432 kW, OEI 485 kW continuous, 544 kW 2 min, 557 kW 30 s (III.6). TOT limits (IV.2.1). Oil pressure at least 130 kPa above 60 % N1 (IV.3.2). N1: 100 % = 54117 rpm, 60 % least stabilised (IV.4.1) |
| CIGI ICD version 3.3 (SISO), [cigi-ig.md](../icd/cigi-ig.md) | as cited in the ICD | IG message rates, phases, identifiers, view and light values, minor version, timestamp tick |
| Standards and definitions | as cited in each entry | ISA (ICAO Doc 7488), standard gravity (3rd CGPM, 1901), WGS 84 (NIMA TR8350.2), IEC 60028 (copper), G. Marsaglia, Xorshift RNGs (2003), IEEE Std 952 (Allan variance), IEEE 802.3 (CRC-32, Ethernet frame), RFC 768 (UDP), RFC 8259 (JSON), ISO 8601 (dates), ISO/IEC 9899 (`struct tm`), NXP UM10204 (I2C), TI INA226 and TMP117 data sheets, ASTM D1655 (Jet A-1 density) |

The EASA copy of the EC135 data sheet could not be fetched by a script (the EASA site asks for
a browser), so the UK validation, which reproduces it, is cited.

## 2 Parameters that stay assumed

| Area | Database files (assumed) | Why assumed | What would replace it | What it affects |
|---|---|---|---|---|
| Tactile cues and envelope shaker | `fcs_cue.ini` (14) | Onsets and gains chosen for the model; no flight manual | Flight-manual limits and a pilot-in-the-loop evaluation | When and how hard the sticks shake |
| Flight management | `fcs_fms.ini` (14) | Capture hysteresis, gains and time estimates set in the mission scenarios | Flight-test tuning and handling-qualities evaluation | Guidance path, phase changes, displayed times |
| Input conditioning and navigation | `fcs_filter.ini` (8), `fcs_nav.ini` (3) | Thresholds and constants without sensor test data | Data sheets and noise tests of the chosen sensors | Detection time and false-alarm rate of the monitors, navigation start-up |
| Sizes of the target | `kernel.ini` (3), `kernel_faults.ini` (2), `fcs_lane.ini` (1), `hal_bus.ini` (4) | Log depths, a stack size, the CCDL FIFO and magnetometer self-test bits with no target hardware | Target memory map, worst-case stack analysis, the chosen device's data sheet | Memory use, records kept, self-test pass band |
| Helicopter model | `sim_heli.ini` (97), `sim_drivetrain.ini` (4) | Inertias, blade aerodynamics, hub stiffness, fuselage and tail areas, engine dynamics, hydraulics, skids: not in the public data sheets (section 1 gives what is) | Manufacturer data (flight manual, maintenance manual, engine installation manual), published system identification or flight test | The handling of the model and so every closed-loop scenario |
| Actuators and MCE | `sim_actuator.ini` (55) | No actuator or electronics chosen | Actuator specification and acceptance-test data | Servo response and the timing of the MCE monitors |
| Sensor errors | `sim_noise.ini` (197) | Class figures of an assumed sensor set ([noise-models.md](noise-models.md)) | Data sheets of the chosen units (for example STIM300, u-blox NEO-M8) and Allan-variance tests | Monitor false alarms, filter accuracy, the long noise flights |
| Wind and gusts | `sim_world.ini` (13) | Shapes of the wind, gust and microburst models, not fitted to data | A standard model (MIL-HDBK-1797 discrete gusts, FAA microburst data) | Disturbance scenarios |
| Game controller | `sim_pad.ini` (134) | Feel set by hand on a DualSense | Human-factors evaluation | Piloted sessions, and the controller feedback checked by the cue scenarios |
| Test equipment | `sim_ig.ini` (67), `sim_terrain.ini` (22), `sim_gtiles.ini` (26), `sim_dev.ini` (31), `sim_mission.ini` (5), `sim_bit.ini` (5), `sim_commands.ini` (1) | Settings of the visuals, terrain, tiles budget, bus models and fault injection, chosen for the test equipment | None needed: they become `design` once reviewed as test-equipment settings | Visuals, logs and injected faults; not the flight software |

## 3 Fault severities that stay assumed

| Codes | Why assumed | What would replace it | What it affects |
|---|---|---|---|
| 86 flight-software codes without a crew alert (`faults/fcs.ini`) | CAUTION is the importer's default; no document classifies a fault that the crew is not told about | The functional hazard assessment and system safety assessment (ARP4761) | The severity of the record in the fault logs and on the ground station; the response is set by the detection code |
| `BP_FLT_CB_VOLT_WARN`, `BP_FLT_CB_CUR_WARN` (`faults/hal_bus.ini`) | The catalogue says CAUTION, the call site logs a warning (section 4) | A decision on the catalogue severity | As above |

The 122 severities reviewed in this pass follow the rule of fault-catalogue.md section 1: the
level of the crew alert in the CAS table of HLR-FCS-072, or the log severity of the HAL call
sites (avionics-buses.md section 8); `FLT_FAULT_CLEARED` is INFO by
[control-law-design.md](control-law-design.md) section 7.4.

## 4 Values that differ from their source

None of these was changed: the flight software and the scenarios are tuned to the model, so a
change needs its own analysis and tests. One simulator value was changed to its source:
`HELI_A_TR`, the Fenestron disc area, from 0.8 to 0.785 m² (pi D² / 4 of the 1.00 m diameter
in the EC135 data sheet); all 84 closed-loop scenarios pass with it.

| Parameter | Value | Source says | Why kept |
|---|---|---|---|
| `HELI_P_ENG_REF` | 500 kW at 100 % N1 | Arrius 2B2 take-off rating 480 kW at 99.9 % N1 (E.029 III.6, IV.4.1) | The cue analysis (`CUE_TQF_PER_N1`) rests on the model engine |
| `HELI_P_MCP` | 450 kW | Arrius 2B2 maximum continuous rating 432 kW (E.029 III.6) | It is the 100 % torque of the flight software (`CUE_W_PER_TQ`) |
| `FCS_ENG_AEO_TOT_MAX`, `FCS_ENG_OEI_TOT_MAX`, `FCS_ENG_TOT_START_MAX` | 850, 900, 850 deg C | Arrius 2B2: 897 take-off, 879 maximum continuous, 942 OEI continuous, 994 for 2 min, 1024 for 30 s, 910 for 5 s at start (E.029 IV.2.1) | The model engine's TOT map is not the Arrius's; the limits are set against the model |
| `FCS_ENG_AEO_N1_MAX` | 102 % | Take-off 99.9 % of 54117 rpm (E.029 IV.4.1); 100 % in the EC135 data sheet (III.5.3.1) | As above |
| `FCS_ENG_OEI_TQ_MAX` | 130 % | 128 % for 30 s OEI (EC135 data sheet III.5.3.1) | Different torque scale: the model's 100 % is 450 kW of one engine |
| `FCS_DRV_ENG_OIL_P_MIN` | 1.2 bar above 60 % N1 | At least 130 kPa above 60 % N1 (E.029 IV.3.2) | Design value of the drive-train monitor |
| `HLT_NR_LOW`, `HLT_NR_HIGH` | 95 %, 108 % | 97 to 104 % power on, up to 106 % power off (EC135 data sheet III.9) | Alerts set for the model rotor ([control-law-design.md](control-law-design.md) section 7.2) |
| `CUE_VNE` | 82 m/s (159 kt) | VNE 155 KIAS (79.7 m/s) at MSL (EC135 data sheet III.8) | Cue tuning; the model's structural limit is 95 m/s |
| `NZP_MAG_DECL`, `NZP_MAG_INCL`, `NZP_MAG_F` | 2.6 deg, 67.6 deg, 49500 nT | They are the WMM2025 field near 52 N 5 E, the start location before pull request #55; the default origin is now KSEA, where the declination is about 15 deg E | Kept until the field follows the start location (the simulator's geo origin work). It sets the simulated magnetometer, and so the magnetic heading the flight software compares with the AHRS (LLR-FCS-NAV-113, 114) |
| `BP_FLT_CB_VOLT_WARN`, `BP_FLT_CB_CUR_WARN` | CAUTION | The call site logs `BP_SEV_WARNING`, which the rule of fault-catalogue.md section 1 makes ADVISORY | Catalogue severities are shown on the ground station; left for a decision |
| `IG_TR_GEAR_RATIO` | 8.95 | The ground station's `visual_config` uses 9.07 | The ground station is outside this pass |

Sources that were wrong and are now corrected (no value changed): `FNP_BARO_VS_REL` (a
"standard" that is HLR-FCS-116), the `BP_A429_*` entries whose source was their group heading,
`FMS_LIM_XT` (unit m), `FCP_TAT_RECOVERY`, `HELI_MASS` (its source called the 2700 kg operating
mass the maximum take-off mass, which is 2910 kg) and 36 simulator entries whose source only
repeated the group heading or the description (now `assumed` with a rationale).
