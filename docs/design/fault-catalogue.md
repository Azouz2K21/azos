# Fault catalogue

Every fault code that AZOS can log is defined in one place: the **fault catalogue database**, one
text file per code space in [`faults/`](../../faults/). The code lists that the software is built
with are **generated** from it by `tools/gen_faults.py`:

| Database file | Code space | Generated |
|---|---|---|
| `faults/kernel.ini` | AZOS fault log, kernel range 0x0001-0x0FFF | `kernel/include/azos/azos_faults.h` (the `AZOS_KERNEL_FAULTS` X-macro) |
| `faults/hal_bus.ini` | HAL bus fault log of each lane | `hal/drivers/bus_faults.h` (`BP_FLT_*`, `BP_FAULTS`, `BP_FAULTS_MAINT`), included by `bus_params.h`; the bus monitor (`sim/devices/busmon.c`) names its codes from `BP_FAULTS_MAINT` |
| `faults/fcs.ini` | Flight-software fault table and NVM fault log of partition P2, 16-bit codes 1-24575; each FCS fault record also goes to the AZOS fault log as code 0x2000 + code (`apps/fcs/include/fcs_fault_log.h`, the FCS catalogue being each lane's application catalogue) | `apps/fcs/include/fcs_faults.h` (`fcs_fault_t`, `fcs_fault_code_t`, `FCS_FAULTS`, `FCS_FAULTS_MAINT`), included by `fcs_types.h`; the maintenance port (`fcs_fault_name`) names its codes from `FCS_FAULTS_MAINT` |
| all | | `groundstation/js/fault_catalogue.js` (code to name, severity, text, crew alert, maintenance message) and the tables below |

The constants of the fault log (code ranges, record layout, source field) are parameters:
`params/kernel_faults.ini`, generated into `kernel/include/azos/azos_fault_params.h`
([parameters.md](parameters.md)).

Requirement: HLR-AZOS-061 ([SRS-HLR.md](../do178c/SRS-HLR.md)).

## 1 What an entry says

Every point that detects a fault has its own code, and its entry answers the questions of the
crew, the maintenance engineer and the reviewer:

| Key | Meaning |
|---|---|
| `code` | The code (decimal or `0x` hexadecimal), unique in its catalogue and inside the catalogue's `code_min` .. `code_max` |
| `severity` | On the kernel scale: `INFO`, `ADVISORY`, `CAUTION`, `WARNING`, `FATAL` (`azos_severity_t`) |
| `log_sev` | The severity the HAL bus log writes (`BP_SEV_*`), when it has its own scale |
| `text` | Meaning, one sentence (kernel: the meaning string of the catalogue, byte for byte) |
| `detail` | What the record's detail field holds |
| `source` | Subsystem that raises it (file names in brackets) |
| `detection` | Monitor, threshold and persistence: the function or table that raises it, the parameters it uses |
| `alert` | Crew alert (CAS message) it leads to, or `none` |
| `maint` | Maintenance message (the name the maintenance page and the bus monitor show) |
| `response` | What the software does when it is raised (reconfiguration, latch, reset) |
| `hlr` | The requirements of the monitor (`?` until traced) |
| `status` | `assumed`, `imported` or `reviewed`, as for parameters |

**Where a severity comes from.** The kernel codes have the severity of the kernel catalogue. A
flight-software code with a crew alert has the level of that alert in the CAS table of
HLR-FCS-072 ([SRS-HLR.md](../do178c/SRS-HLR.md)), the highest one when it has several; a HAL bus
code has the log severity of its call sites ([avionics-buses.md](../icd/avionics-buses.md)
section 8: info gives INFO, warning ADVISORY, fault CAUTION). Such entries are `reviewed`. A
flight-software code without a crew alert has CAUTION, the importer's default, and stays
`assumed` until the system safety assessment gives its severity
([assumed-data.md](assumed-data.md) section 3).

The file syntax is the one of the parameter database ([parameters.md](parameters.md) section 2):
a `[catalogue]` section first, then one section per code (named after its symbol), with
`[group: title]` sections between them. Keys of `[catalogue]`: `header`, `guard`, `template`
(`kernel`, `enum` or `defines`), `prefix` (every name starts with it), `xmacro` (name of the
generated X-macro), `enum_type` and `none` (enumeration only), `dal`, `space`, `brief`, `doc`,
`code_min`, `code_max`, `width` (bits of the stored code), `code_type` (the unsigned project type
a code is stored in; the enumeration header then defines `<enum>_code_t` as that type, and every
code must fit it), `reserved` (ranges held for other work, `a-b, c-d: reason`), `llr`, `trace`.

## 2 Checks

`python3 tools/gen_faults.py --check` (CI, `make params-check`) fails when:

- a generated file differs from what the database gives;
- a code is used twice in a catalogue, lies outside the catalogue range or in a reserved range;
- an entry has no code, severity, text, source or status, or an unknown key;
- an identifier with a catalogue prefix (`AZOS_FLT_`, `BP_FLT_`, `FLT_`) is used in the sources
  but is not in that catalogue (so a new detection point cannot use a code nobody defined);
- an entry names an HLR that is not in the SRS.

The unit test `tests/unit/test_params.c` compiles the generated headers and checks every code,
severity and text of the X-macros against the database, the maintenance messages of the
`_MAINT` X-macros (and the names the bus monitor and `fcs_fault_name` give) against the database,
and the kernel's own lookup (`azos_fault_def`) against the kernel catalogue.

## 3 Workflow

**Adding a fault.** Add an entry to the catalogue of its code space with a free code (not in a
reserved range), run `make params`, use the symbol at the detection point. The ground-station
module and these tables follow: the BIT tab (`groundstation/js/bit.js`) names flight-software
faults from `fault_catalogue.js` (the maintenance message), and falls back to the names the lane
sends in `bit_config` only for a code the catalogue does not have.

**Code width.** The flight-software fault log stores 16-bit codes (`fcs_fault_entry_t::code`,
NVM fault log layout version 3), so `faults/fcs.ini` has `code_type = azos_u16` and codes up to
65535; the generated `fcs_faults.h` defines `fcs_fault_code_t` as `azos_u16`. A `reserved` key holds
a range free for work in progress on another branch; no range is held at present.

**Importing.** `python3 tools/import_faults.py` reads a hand-written list (the kernel X-macro,
the `BP_FLT_*` defines of a hand-written `bus_params.h`, the `fcs_fault_t` enumeration of a
hand-written `fcs_types.h`) and merges it into the database like `import_params.py`: new codes
are added, changed codes and texts replace the old ones (texts only while not reviewed), codes
no longer in the list are removed unless `--keep` is given. It fills the other keys from the
sources: the maintenance names of `fcs_maint.c` and `sim/devices/busmon.c`, the functions that
use the code (detection) and their `@trace` HLRs, the detection tables of `fcs_drivetrain.c`,
the HAL severity of the `HAL_SITL_FAULT` calls, and a crew alert and severity for the
flight-software codes from the CAS table (marked `assumed`). `--strip` then replaces the
enumeration in `fcs_types.h` by `#include "fcs_faults.h"`.

## 4 Summary and tables

Generated by `tools/gen_faults.py`.

<!-- BEGIN GENERATED: fault-summary (tools/gen_faults.py; edits here are overwritten) -->

| Database file | Generated header | Code space | Codes | Assumed | Imported | Reviewed | Reserved |
|---|---|---|---|---|---|---|---|
| `faults/bcu.ini` | `apps/backup/bcu_faults.h` | fault log of the backup control unit (bcu_fault, BCU_FAULT): codes 1-255, its own log, not shared with the flight computer lanes | 13 | 11 | 0 | 2 | - |
| `faults/fcs.ini` | `apps/fcs/include/fcs_faults.h` | FCS fault table and NVM fault log of partition P2 (fcs_fault_log.h): 16-bit codes 1-24575, written to the AZOS fault log as 0x2000 + code (application range) | 170 | 108 | 0 | 62 | - |
| `faults/hal_bus.ini` | `hal/drivers/bus_faults.h` | HAL bus fault log of each lane (hal_sitl_bus_fault, HAL_FAULT_SITL): group (source BP_SRC_\*, 0-7) in the high byte, index (0-63) in the low byte | 112 | 1 | 26 | 85 | - |
| `faults/kernel.ini` | `kernel/include/azos/azos_faults.h` | AZOS fault log (azos_fault_raise, AZOS_FAULT): kernel range 0x0001-0x0FFF | 78 | 0 | 78 | 0 | - |
| `faults/vision.ini` | `apps/vision/include/vis_faults.h` | Fault log of the vision computer's AZOS instance (its own unit, not a lane): codes 1-31, written to the AZOS fault log as 0x2000 + code (application range); one bit each in the application's record of the faults detected and not yet gone (vis_app.h) | 13 | 13 | 0 | 0 | - |
| **total** |  |  | 386 | 133 | 104 | 149 |  |

Severities: INFO 3, ADVISORY 124, CAUTION 208, WARNING 43, FATAL 8.

<!-- END GENERATED: fault-summary -->

<!-- BEGIN GENERATED: fault-tables (tools/gen_faults.py; edits here are overwritten) -->

### faults/bcu.ini

Header `apps/backup/bcu_faults.h`; fault log of the backup control unit (bcu_fault, BCU_FAULT): codes 1-255, its own log, not shared with the flight computer lanes; 13 codes.

| Code | Name | Severity | Text | Crew alert | Maintenance | Detection | Response | HLR | Status |
|---|---|---|---|---|---|---|---|---|---|
| `1` | `BCU_FLT_GYRO_STALE` | CAUTION | Backup rate gyros: no new sample for 20 ms Detail: frames without a new sample. | none | BCU GYRO STALE | bcu.c sensors(): the sample counter of the gyro unit unchanged for BCU_STALE_FRAMES frames | rate damping off while it lasts; the stick still commands the servos | HLR-BCU-003 | assumed |
| `2` | `BCU_FLT_GYRO_RANGE` | CAUTION | Backup rate gyros: a rate at the end of the range Detail: axis (0 roll, 1 pitch, 2 yaw). | none | BCU GYRO RANGE | bcu.c sensors(): a gyro count at or beyond BCU_GYRO_SAT | rate damping off while it lasts | HLR-BCU-003 | assumed |
| `3` | `BCU_FLT_GYRO_STATUS` | CAUTION | Backup rate gyros: the unit reports a failure Detail: status word of the gyro unit. | none | BCU GYRO STATUS | bcu.c sensors(): gyro status word not 0 | rate damping off while it lasts | HLR-BCU-003 | assumed |
| `4` | `BCU_FLT_INCEPT_STALE` | CAUTION | Backup inceptor sensors: no new conversion for 20 ms Detail: frames without a new conversion. | none | BCU INCEPTOR STALE | bcu.c sensors(): the conversion counter unchanged for BCU_STALE_FRAMES frames | the last valid inceptor positions are held | HLR-BCU-003 | assumed |
| `5` | `BCU_FLT_INCEPT_RANGE` | CAUTION | Backup inceptor sensors: a position outside its range Detail: axis (0 collective, 1 longitudinal, 2 lateral, 3 pedal). | none | BCU INCEPTOR RANGE | bcu.c sensors(): a count beyond BCU_INCEPT_FS + BCU_INCEPT_TOL, or a collective below -BCU_INCEPT_TOL | the last valid position of that axis is held | HLR-BCU-003 | assumed |
| `6` | `BCU_FLT_LINK_NONE` | CAUTION | No motor control electronics channel of an actuator answers on the backup link Detail: actuator (0 FWD, 1 LEFT, 2 RIGHT, 3 TAIL). | none | BCU LINK NONE | bcu.c link_in(): no valid status frame from any channel of the actuator for BCU_LINK_TIMEOUT_FRAMES frames | no automatic engagement while it lasts (the state of the primary system is not known) | HLR-BCU-006 | assumed |
| `7` | `BCU_FLT_LINK_CRC` | CAUTION | A status frame of the backup link failed its check (sync, identity or CRC) Detail: actuator x 4 + channel. | none | BCU LINK CRC | bcu.c link_in(): bcu_link_sts_decode() refused the frame | the frame is not used | HLR-BCU-006 | assumed |
| `8` | `BCU_FLT_NO_CHANNEL` | WARNING | Backup engaged and no channel of an actuator follows it Detail: actuator (0 FWD, 1 LEFT, 2 RIGHT, 3 TAIL). | none | BCU NO CHANNEL | bcu.c link_in(): engaged and no channel of the actuator reports backup mode for BCU_LINK_TIMEOUT_FRAMES frames | none possible: that actuator is not driven | HLR-BCU-006 | assumed |
| `9` | `BCU_FLT_ENGAGE_AUTO` | WARNING | Backup engaged by itself: no primary lane drives any actuator Detail: frames since the primary system was last seen driving. | BACKUP FCS | BCU ENGAGE AUTO | bcu.c engage(): armed, airborne, the state of every actuator known and none driven by a lane for BCU_ENGAGE_FRAMES frames | the backup commands the servos until a reset on the ground | HLR-BCU-007 | reviewed |
| `10` | `BCU_FLT_ENGAGE_PILOT` | WARNING | Backup engaged by the guarded BACKUP FCS switch Detail: 0. | BACKUP FCS | BCU ENGAGE PILOT | bcu.c engage(): the switch discrete closed for BCU_SWITCH_FRAMES frames | the backup commands the servos until a reset on the ground | HLR-BCU-008 | reviewed |
| `11` | `BCU_FLT_RESET` | INFO | Backup disengaged by the reset on the ground Detail: 0. | none | BCU RESET | bcu.c engage(): engaged, weight on wheels, the switch open and the reset discrete closed for BCU_RESET_FRAMES frames | the motor control electronics go back to their lanes | HLR-BCU-009 | assumed |
| `12` | `BCU_FLT_PARAM` | CAUTION | A service of the backup control unit was called with a NULL argument Detail: 0. | none | BCU PARAM | bcu.c bcu_step() | the frame is not run | HLR-BCU-011 | assumed |
| `13` | `BCU_FLT_SWITCH` | CAUTION | Guarded switch: the unit and the MCE channels read it differently for 200 ms Detail: 1: closed at the unit only; 2: closed at an MCE channel only. | none | BCU SWITCH DISAGREE | bcu.c engage(): the switch discrete of the unit against the switch flag of the status frames | reported; the unit still engages on its own discrete (the channels follow only with theirs) | HLR-BCU-008 | assumed |

### faults/fcs.ini

Header `apps/fcs/include/fcs_faults.h`; FCS fault table and NVM fault log of partition P2 (fcs_fault_log.h): 16-bit codes 1-24575, written to the AZOS fault log as 0x2000 + code (application range); 170 codes.

| Code | Name | Severity | Text | Crew alert | Maintenance | Detection | Response | HLR | Status |
|---|---|---|---|---|---|---|---|---|---|
| `1` | `FLT_PBIT_CPU` | CAUTION | PBIT: processor test failed | none | PBIT CPU | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `2` | `FLT_PBIT_RAM` | CAUTION | PBIT: RAM test failed | none | PBIT RAM | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `3` | `FLT_PBIT_ROM` | CAUTION | PBIT: program CRC wrong | none | PBIT ROM CRC | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `4` | `FLT_PBIT_NVM` | CAUTION | PBIT: NVM test failed | none | PBIT NVM | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `5` | `FLT_PBIT_WDG` | CAUTION | PBIT: watchdog test failed | none | PBIT WATCHDOG | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `6` | `FLT_PBIT_CONFIG` | CAUTION | PBIT: AZOS configuration CRC wrong | none | PBIT CONFIG CRC | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `7` | `FLT_PBIT_IO` | CAUTION | PBIT: input/output wrap-around test failed | none | PBIT IO WRAP | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `8` | `FLT_PBIT_CCDL` | CAUTION | PBIT: a CCDL partner did not answer within 3 s (recorded, not a failure) | none | PBIT CCDL | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `9` | `FLT_PBIT_SENSORS` | CAUTION | PBIT: one of this lane's own IMU, AHRS, inceptor, rotor-speed or servo-position sensors was not valid within 3 s | none | PBIT SENSORS | fcs_bit.c fcs_bit_pbit_step() | - | HLR-FCS-060 | assumed |
| `10` | `FLT_FAULT_CLEARED` | INFO | A fault written to the fault log since power-up is no longer detected Detail: occurrences of the fault since P2 started (saturated at 255) \* 8388608 + its code \* 256 + its detail (FLR_OCC_SCALE, FLR_DETAIL_SCALE). | none | FAULT CLEARED | fcs_health.c fcs_fault_report() | - | HLR-FCS-215 | reviewed |
| `20` | `FLT_SENSOR` | ADVISORY | Sensor Detail: group \* 16 + lane. | SENSOR DEGRADED | SENSOR | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `21` | `FLT_INPUT` | CAUTION | Input Detail: input \* 16 + lane. | none | INPUT | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `30` | `FLT_CCDL_LINK` | CAUTION | CCDL link Detail: lane. | none | CCDL LINK | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `31` | `FLT_LANE_VOTED_OUT` | CAUTION | Lane voted out Detail: lane. | FCC LANE A, FCC LANE B, FCC LANE C | LANE VOTED OUT | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `32` | `FLT_LANE_WRAP` | CAUTION | Output wrap Detail: actuator. | none | OUTPUT WRAP | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `33` | `FLT_LANE_MISCOMPARE` | CAUTION | This lane's command miscompared with the vote | none | LANE MISCOMPARE | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `40` | `FLT_OS_BUDGET` | CAUTION | OS budget Detail: process. | none | OS BUDGET | fcs_health.c os_events() | - | HLR-AZOS-013 HLR-FCS-061 | assumed |
| `41` | `FLT_OS_OVERRUN` | CAUTION | AZOS frame overrun | none | OS FRAME OVERRUN | fcs_health.c os_events() | - | HLR-AZOS-013 HLR-FCS-061 | assumed |
| `42` | `FLT_OS_SEQUENCE` | CAUTION | AZOS sequence error (a critical process missed its release) | none | OS SEQUENCE | fcs_health.c os_events() | - | HLR-AZOS-013 HLR-FCS-061 | assumed |
| `43` | `FLT_OS_OTHER` | CAUTION | Other AZOS health-monitor error (detail: error class) | none | OS ERROR | fcs_health.c os_events() | - | HLR-AZOS-013 HLR-FCS-061 | assumed |
| `50` | `FLT_ACT_TRACK` | CAUTION | Servo tracking Detail: actuator. | none | SERVO TRACKING | fcs_health.c fcs_proc_cbit(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | assumed |
| `55` | `FLT_HYD_LOW` | CAUTION | Hyd press low Detail: system. | HYD 1 PRESS, HYD 2 PRESS | HYD PRESS LOW | fcs_health.c fcs_proc_cbit(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | reviewed |
| `56` | `FLT_POWER_LOW` | CAUTION | Lane supply voltage below 22 V Detail: lane. | FCC POWER | POWER LOW | fcs_health.c pwr_faults(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | reviewed |
| `60` | `FLT_ENG_FAIL` | WARNING | Engine fail Detail: engine. | ENG 1 FAIL, ENG 2 FAIL | ENGINE FAIL | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `61` | `FLT_ENG_START_ABORT` | CAUTION | Engine start aborted (detail: engine) | ENG 1 START ABORT, ENG 2 START ABORT | START ABORT | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `62` | `FLT_ENG_OVERTEMP` | CAUTION | TOT above its limit (detail: engine) | ENG 1 TOT HIGH, ENG 2 TOT HIGH | ENGINE TOT | fcs_health.c fcs_proc_cbit(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | reviewed |
| `63` | `FLT_ENG_OVERTORQUE` | CAUTION | Torque above its limit plus 2 % (detail: engine) | ENG 1 OVERTORQUE, ENG 2 OVERTORQUE | ENGINE TORQUE | fcs_health.c fcs_proc_cbit(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | reviewed |
| `64` | `FLT_ENG_N1_HIGH` | CAUTION | N1 above its limit (detail: engine) | none | ENGINE N1 | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `65` | `FLT_ENG_FLAMEOUT` | WARNING | Engine flameout Detail: engine. | ENG 1 FAIL, ENG 2 FAIL, ENG 1 RELIGHT, ENG 2 RELIGHT | ENGINE FLAMEOUT | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `70` | `FLT_NR_LOW` | WARNING | Rotor speed below 97 % in flight (85 % with no engine delivering power) | ROTOR LOW | ROTOR LOW | fcs_health.c fcs_proc_cbit(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | reviewed |
| `71` | `FLT_NR_HIGH` | WARNING | Rotor speed above 106 % | ROTOR HIGH | ROTOR HIGH | fcs_health.c fcs_proc_cbit(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-072 HLR-FCS-073 HLR-FCS-103 HLR-FCS-112 HLR-FCS-164 HLR-FCS-166 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-197 | reviewed |
| `80` | `FLT_LAW_DEGRADED` | CAUTION | Control law DEGRADED | FCS DEGRADED | LAW DEGRADED | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `81` | `FLT_LAW_DIRECT` | WARNING | Control law DIRECT | FCS DIRECT | LAW DIRECT | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `90` | `FLT_IBIT_FAIL` | ADVISORY | IBIT fail Detail: step. | IBIT IN PROGRESS | IBIT FAIL | fcs_bit.c ibit_end() | - | HLR-FCS-065 | reviewed |
| `91` | `FLT_CUE_WRITE` | CAUTION | Inceptor cue output rejected by the HAL Detail: lane. | none | INCEPTOR CUE OUTPUT | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `92` | `FLT_CUE_ENG_DATA` | CAUTION | Collective soft stop without valid engine data Detail: lane. | none | CUE ENGINE DATA | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `93` | `FLT_CUE_NAV_DATA` | CAUTION | Envelope shaker without valid attitude Detail: lane. | none | CUE NAV DATA | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | assumed |
| `100` | `FLT_MCE_CMD_TIMEOUT` | CAUTION | MCE channel lost its commands (latched by the MCE) | none | MCE CMD TIMEOUT | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `101` | `FLT_MCE_CMD_INVALID` | CAUTION | MCE channel received invalid commands | none | MCE CMD INVALID | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `102` | `FLT_MCE_LVDT` | CAUTION | MCE channel ram LVDT failed | none | MCE LVDT | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `103` | `FLT_MCE_COIL_OPEN` | CAUTION | Coil or winding open | none | MCE COIL OPEN | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `104` | `FLT_MCE_COIL_SHORT` | CAUTION | Coil or winding shorted | none | MCE COIL SHORT | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `105` | `FLT_MCE_PWR_STAGE` | CAUTION | Power stage failed (stuck on, over-current) | none | MCE POWER STAGE | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `106` | `FLT_MCE_ISENSE` | CAUTION | Current sensors disagree | none | MCE CURRENT SENSOR | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `107` | `FLT_MCE_OVERTEMP` | CAUTION | Coil or electronics over temperature | none | MCE OVERTEMP | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `108` | `FLT_MCE_UNDERVOLT` | CAUTION | Channel supply low | none | MCE UNDERVOLT | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `109` | `FLT_MCE_HALT` | CAUTION | MCE processor halted (silent on the bus and the cross-channel link) | none | MCE HALT | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `110` | `FLT_MCE_BUS_LOSS` | CAUTION | Actuator bus to the MCE channel lost (channel alive on the link) | none | MCE BUS LOSS | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `111` | `FLT_MCE_STATUS_INVALID` | CAUTION | MCE status words fail their check word | none | MCE STATUS INVALID | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `112` | `FLT_MCE_NO_STATUS` | CAUTION | No MCE status, cause unknown (no other lane's view) | none | MCE NO STATUS | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `113` | `FLT_MCE_PBIT` | CAUTION | MCE self-test failed at power-up or reset | none | MCE SELF-TEST | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `114` | `FLT_MCE_TEMP_WARN` | CAUTION | Coil or electronics temperature high | none | MCE TEMP HIGH | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `120` | `FLT_ACT_RAM_JAM` | WARNING | Ram jammed Detail: actuator. | ACT FWD FAIL, ACT LEFT FAIL, ACT RIGHT FAIL, ACT TAIL FAIL | ACT RAM JAM | fcs_act_health.c fcs_act_cbit() | - | HLR-FCS-178 HLR-FCS-179 | reviewed |
| `121` | `FLT_ACT_SPOOL_JAM` | WARNING | Main control valve primary slide jammed Detail: actuator. | ACT FWD FAIL, ACT LEFT FAIL, ACT RIGHT FAIL, ACT TAIL FAIL | ACT SPOOL JAM | fcs_act_health.c fcs_act_cbit() | - | HLR-FCS-178 HLR-FCS-179 | reviewed |
| `122` | `FLT_ACT_BYPASS1` | CAUTION | Bypass valve of ram half 1 open with system 1 pressure Detail: actuator. | ACT FWD DEGRADED, ACT LEFT DEGRADED, ACT RIGHT DEGRADED, ACT TAIL DEGRADED | ACT BYPASS 1 OPEN | fcs_act_health.c fcs_act_cbit() | - | HLR-FCS-178 HLR-FCS-179 | reviewed |
| `123` | `FLT_ACT_BYPASS2` | CAUTION | Bypass valve of ram half 2 open with system 2 pressure Detail: actuator. | ACT FWD DEGRADED, ACT LEFT DEGRADED, ACT RIGHT DEGRADED, ACT TAIL DEGRADED | ACT BYPASS 2 OPEN | fcs_act_health.c fcs_act_cbit() | - | HLR-FCS-178 HLR-FCS-179 | reviewed |
| `124` | `FLT_ACT_FORCE_FIGHT` | CAUTION | Own channel fights the others: disengaged by the FCC | none | ACT FORCE FIGHT | fcs_act_health.c channel_faults() | - | HLR-FCS-179 HLR-FCS-182 | assumed |
| `125` | `FLT_ACT_NO_CHANNEL` | WARNING | No engaged channel while the lanes are engaged Detail: actuator. | ACT FWD FAIL, ACT LEFT FAIL, ACT RIGHT FAIL, ACT TAIL FAIL | ACT NO CHANNEL | fcs_act_health.c fcs_act_cbit() | - | HLR-FCS-178 HLR-FCS-179 | reviewed |
| `126` | `FLT_ACT_IBIT_CHANNEL` | CAUTION | IBIT: an actuator does not follow one lane's channel alone | none | ACT IBIT CHANNEL | fcs_bit.c ibit_channels() | - | HLR-FCS-183 | assumed |
| `130` | `FLT_FMS_ROUTE_CRC` | CAUTION | Route upload: CRC mismatch | none | FMS ROUTE CRC | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `131` | `FLT_FMS_ROUTE_COUNT` | CAUTION | Route upload: waypoint count Detail: count. | none | FMS ROUTE COUNT | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `132` | `FLT_FMS_ROUTE_VALUE` | CAUTION | Route upload: value out of range Detail: waypoint. | none | FMS ROUTE VALUE | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `133` | `FLT_FMS_ROUTE_TYPE` | CAUTION | Route upload: unknown waypoint type Detail: waypoint. | none | FMS ROUTE TYPE | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `134` | `FLT_FMS_ROUTE_LAND` | CAUTION | Route upload: landing point missing or not last Detail: waypoint. | none | FMS ROUTE LANDING | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `135` | `FLT_FMS_ROUTE_LEG` | CAUTION | Route upload: leg too short Detail: waypoint. | none | FMS ROUTE LEG | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `136` | `FLT_FMS_ROUTE_FINAL` | CAUTION | Route upload: final leg too short Detail: waypoint. | none | FMS ROUTE FINAL | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `137` | `FLT_FMS_ROUTE_MISMATCH` | CAUTION | Lanes disagree on the route Detail: lane bits. | none | FMS ROUTE MISMATCH | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `138` | `FLT_FMS_SEQUENCE` | CAUTION | Leg sequencing error Detail: waypoint. | none | FMS SEQUENCING | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `139` | `FLT_FMS_UNSTABLE` | CAUTION | Unstable approach, go-around Detail: gate bits. | none | FMS UNSTABLE APPROACH | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `140` | `FLT_FMS_GA_LIMIT` | CAUTION | Go-around limit reached Detail: go-arounds. | none | FMS GO-AROUND LIMIT | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `141` | `FLT_FMS_BANK_LIMIT` | CAUTION | Bank command at its limit Detail: waypoint. | none | FMS BANK LIMIT | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `142` | `FLT_FMS_PATH_LIMIT` | CAUTION | Vertical path not held Detail: waypoint. | none | FMS PATH LIMIT | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `143` | `FLT_FMS_NAV_LOST` | CAUTION | Navigation invalid in a mission | none | FMS NAV INVALID | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `144` | `FLT_FMS_NAV_RANGE` | CAUTION | Navigation data not finite | none | FMS NAV RANGE | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `145` | `FLT_FMS_ELEV` | CAUTION | Radar ground elevation differs from the flight-plan aerodrome elevation Detail: 1 departure, 2 destination. | none | FMS FIELD ELEVATION | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-132 | assumed |
| `150` | `FLT_ENG_OIL_PRESS` | WARNING | Engine oil pressure low while running | ENG 1 OIL PRESS, ENG 2 OIL PRESS | ENG OIL PRESS | fcs_drivetrain.c eng_monitors() DTE_OIL_PRESS, persistence FCS_DRV_ENG_OIL_P_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `151` | `FLT_ENG_OIL_TEMP` | CAUTION | Engine oil temperature high | ENG 1 OIL TEMP, ENG 2 OIL TEMP | ENG OIL TEMP | fcs_drivetrain.c eng_monitors() DTE_OIL_TEMP, persistence FCS_DRV_TEMP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `152` | `FLT_ENG_CHIP` | CAUTION | Engine chip detector bridged | ENG 1 CHIP, ENG 2 CHIP | ENG CHIP | fcs_drivetrain.c eng_monitors() DTE_CHIP, persistence FCS_DRV_CHIP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `153` | `FLT_ENG_N2_HIGH` | WARNING | N2 above the overspeed alert limit | ENG 1 OVERSPEED, ENG 2 OVERSPEED | ENG N2 OVERSPEED | fcs_drivetrain.c eng_monitors() DTE_N2_HIGH, persistence FCS_DRV_N2_HIGH_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `154` | `FLT_ENG_OSP_TRIP` | WARNING | N2 overspeed trip: the engine was shut down | ENG 1 OVERSPEED, ENG 2 OVERSPEED | ENG OVERSPEED TRIP | fcs_drivetrain.c eng_monitors() DTE_OSP_TRIP, persistence FCS_DRV_LATCHED_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `155` | `FLT_ENG_FREEWHEEL` | CAUTION | N2 above the rotor speed while running: freewheel slipping | none | FREEWHEEL SLIP | fcs_drivetrain.c eng_monitors() DTE_FREEWHEEL, persistence FCS_DRV_FREEWHEEL_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `156` | `FLT_FUEL_PRESS` | CAUTION | Engine-inlet fuel pressure low while running | FUEL 1 PRESS, FUEL 2 PRESS | FUEL PRESS | fcs_drivetrain.c eng_monitors() DTE_FUEL_PRESS, persistence FCS_DRV_FUEL_P_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `157` | `FLT_FUEL_FILTER` | CAUTION | Fuel filter impending bypass | FUEL 1 FILTER, FUEL 2 FILTER | FUEL FILTER | fcs_drivetrain.c eng_monitors() DTE_FUEL_FILTER, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `158` | `FLT_FUEL_PUMP` | CAUTION | Supply-tank boost pump of this side not delivering | FUEL 1 PUMP, FUEL 2 PUMP | FUEL BOOST PUMP | fcs_drivetrain.c eng_monitors() DTE_FUEL_PUMP, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `159` | `FLT_FUEL_XFER` | CAUTION | Transfer pump of this side not delivering with fuel in the main tank | XFER PUMP | FUEL XFER PUMP | fcs_drivetrain.c eng_monitors() DTE_XFER_PUMP, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `160` | `FLT_FUEL_LOW_LEVEL` | CAUTION | Supply-tank low-level switch of this side closed | FUEL LOW | FUEL LOW LEVEL | fcs_drivetrain.c eng_monitors() DTE_LOW_LEVEL, persistence FCS_DRV_LOW_LEVEL_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `161` | `FLT_ENG_MON_INVALID` | CAUTION | Engine monitoring sensors reported invalid | none | ENG MON SENSOR INVALID | fcs_drivetrain.c eng_monitors() DTE_SENS_INVALID, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `162` | `FLT_ENG_MON_RANGE` | CAUTION | Engine monitoring reading out of range | none | ENG MON RANGE | fcs_drivetrain.c eng_monitors() DTE_SENS_RANGE, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `170` | `FLT_MGB_OIL_PRESS` | WARNING | Main gearbox oil pressure low with the rotor driven | MGB OIL PRESS | MGB OIL PRESS | fcs_drivetrain.c sys_monitors() DTS_MGB_OIL_PRESS, persistence FCS_DRV_TEMP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `171` | `FLT_MGB_OIL_TEMP` | WARNING | Main gearbox oil temperature high | MGB OIL TEMP | MGB OIL TEMP | fcs_drivetrain.c sys_monitors() DTS_MGB_OIL_TEMP, persistence FCS_DRV_TEMP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `172` | `FLT_MGB_CHIP` | CAUTION | Main gearbox chip detector bridged | MGB CHIP | MGB CHIP | fcs_drivetrain.c sys_monitors() DTS_MGB_CHIP, persistence FCS_DRV_CHIP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `173` | `FLT_TGB_CHIP` | CAUTION | Tail gearbox chip detector bridged | TGB CHIP | TGB CHIP | fcs_drivetrain.c sys_monitors() DTS_TGB_CHIP, persistence FCS_DRV_CHIP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `174` | `FLT_TGB_OIL_TEMP` | CAUTION | Tail gearbox oil temperature high | TGB OIL TEMP | TGB OIL TEMP | fcs_drivetrain.c sys_monitors() DTS_TGB_OIL_TEMP, persistence FCS_DRV_TEMP_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `175` | `FLT_VIB_MR_1R` | CAUTION | Main rotor once-per-revolution vibration high | VIBRATION | VIB MR 1/REV | fcs_drivetrain.c sys_monitors() DTS_VIB_1R, persistence FCS_DRV_VIB_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `176` | `FLT_VIB_MR_NR` | CAUTION | Main rotor blade-passage vibration high | VIBRATION | VIB MR N/REV | fcs_drivetrain.c sys_monitors() DTS_VIB_NR, persistence FCS_DRV_VIB_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `177` | `FLT_VIB_TR_SHAFT` | CAUTION | Tail drive shaft vibration high | VIBRATION | VIB TR SHAFT | fcs_drivetrain.c sys_monitors() DTS_VIB_TR, persistence FCS_DRV_VIB_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `178` | `FLT_FUEL_LOW_QTY` | CAUTION | Fuel on board below the low-fuel quantity | FUEL LOW | FUEL LOW QTY | fcs_drivetrain.c sys_monitors() DTS_FUEL_LOW, persistence FCS_DRV_FUEL_LOW_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `179` | `FLT_FUEL_LEAK` | CAUTION | Fuel on board falling faster than the engines burn it | FUEL LEAK | FUEL LEAK | fcs_drivetrain.c sys_monitors() DTS_FUEL_LEAK, persistence FCS_DRV_LATCHED_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | reviewed |
| `180` | `FLT_DT_SENS_INVALID` | CAUTION | Transmission sensors reported invalid | none | DT SENSOR INVALID | fcs_drivetrain.c sys_monitors() DTS_DT_SENS_INVALID, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `181` | `FLT_DT_SENS_RANGE` | CAUTION | Transmission reading out of range | none | DT SENSOR RANGE | fcs_drivetrain.c sys_monitors() DTS_DT_SENS_RANGE, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `182` | `FLT_FUEL_SENS_INVALID` | CAUTION | Fuel system sensors reported invalid | none | FUEL SENSOR INVALID | fcs_drivetrain.c sys_monitors() DTS_FUEL_SENS_INVALID, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `183` | `FLT_FUEL_SENS_RANGE` | CAUTION | Fuel quantity reading out of range | none | FUEL QTY RANGE | fcs_drivetrain.c sys_monitors() DTS_FUEL_SENS_RANGE, persistence FCS_DRV_DISCRETE_MS; fcs_drivetrain.c fcs_dt_report_faults() | - | HLR-FCS-166 | assumed |
| `200` | `FLT_SENSOR_INVALID` | ADVISORY | Sensor invalid indication persisted Detail: group \* 16 + lane. | SENSOR DEGRADED | SENSOR INVALID | fcs_health.c fcs_proc_cbit() | - | HLR-FCS-061 HLR-FCS-063 HLR-FCS-103 HLR-FCS-112 HLR-FCS-166 HLR-FCS-179 HLR-FCS-197 | reviewed |
| `201` | `FLT_IMU_STATUS` | CAUTION | IMU status word reports a failure or saturation Detail: lane. | none | IMU STATUS | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `202` | `FLT_IMU_TEMP` | CAUTION | IMU temperature outside its operating range Detail: lane. | none | IMU TEMP | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `203` | `FLT_IMU_STUCK` | CAUTION | IMU output frozen while the other IMUs change Detail: lane. | none | IMU FROZEN | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `204` | `FLT_IMU_SELFTEST` | CAUTION | IMU self-test failed Detail: lane. | none | IMU SELF-TEST | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `205` | `FLT_PRESS_RANGE` | CAUTION | Raw static or impact pressure out of range Detail: lane. | none | PITOT-STATIC RANGE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `206` | `FLT_PITOT_HEAT` | CAUTION | Pitot heater current low Detail: lane. | none | PITOT HEAT | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `207` | `FLT_TAT_HEAT` | CAUTION | Air temperature probe heater current low Detail: lane. | none | TAT PROBE HEAT | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `208` | `FLT_TAT_RANGE` | CAUTION | Air temperature probe reading out of range Detail: lane. | none | TAT PROBE RANGE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `209` | `FLT_TAT_MISCOMPARE` | CAUTION | Air temperature probe disagrees with the others Detail: lane. | none | TAT PROBE MISCOMPARE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `210` | `FLT_MAG_RANGE` | CAUTION | Magnetometer field strength out of range Detail: lane. | none | MAG FIELD RANGE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `211` | `FLT_MAG_STUCK` | CAUTION | Magnetometer output frozen while the others change Detail: lane. | none | MAG FROZEN | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `212` | `FLT_COND_FILTER` | CAUTION | A conditioning filter produced a non-finite output and was reset Detail: lane. | none | INPUT FILTER RESET | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `213` | `FLT_NOTCH_SCHED` | CAUTION | Rotor speed invalid: rotor notch filters not scheduled Detail: lane. | none | ROTOR NOTCH UNSCHEDULED | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `214` | `FLT_INCEPT_SPIKE` | CAUTION | Inceptor spikes above the allowed rate Detail: lane. | none | INCEPTOR SPIKES | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `215` | `FLT_BTN_STUCK` | CAUTION | A push button reported pressed continuously Detail: 0. | none | BUTTON STUCK | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `216` | `FLT_AIRSPEED_UNREL` | ADVISORY | Airspeed disagrees with GNSS ground speed and estimated wind Detail: 0. | AIR DATA FAIL | AIRSPEED UNRELIABLE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | reviewed |
| `217` | `FLT_BARO_ALT_UNREL` | ADVISORY | Pressure altitude disagrees with GNSS altitude Detail: 0. | AIR DATA FAIL | BARO ALT UNRELIABLE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | reviewed |
| `218` | `FLT_BARO_VS_UNREL` | ADVISORY | Pressure vertical speed disagrees with GNSS vertical speed Detail: 0. | AIR DATA FAIL | BARO VS UNRELIABLE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | reviewed |
| `219` | `FLT_HDG_DISAGREE` | CAUTION | Magnetic heading disagrees with the AHRS heading Detail: 0. | none | HEADING DISAGREE | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `220` | `FLT_NAV_GNSS_REJECT` | ADVISORY | GNSS rejected by the navigation innovation gate Detail: 0. | GNSS FAIL | NAV GNSS REJECTED | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | reviewed |
| `221` | `FLT_NAV_RESET` | CAUTION | Navigation filter diverged and was reset Detail: 0. | none | NAV FILTER RESET | fcs_cond.c fcs_cond_cbit() | - | HLR-FCS-112 | assumed |
| `230` | `FLT_OS_DEADLINE` | CAUTION | AZOS frame deadline missed in real time Detail: error class. | none | OS DEADLINE | fcs_health.c os_events(); fcs_maint.c fcs_fault_name() | - | HLR-AZOS-013 HLR-FCS-061 HLR-FCS-062 HLR-FCS-179 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `240` | `FLT_LAW_GND_SPEED` | ADVISORY | Forward-flight mode selected on ground speed less the last wind: no usable airspeed Detail: 0. | FCS GND SPEED | LAW ON GND SPEED | fcs_modes.c forward_mode(): airborne with air data invalid in every lane or the airspeed declared unreliable (NF_LAW_GS); fcs_cond.c fcs_cond_cbit() | the forward-flight mode is entered and left on the ground velocity along the heading less the estimated wind, or on the ground speed when no wind estimate is held | HLR-FCS-241 | reviewed |
| `241` | `FLT_TR_DRIVE_FAIL` | WARNING | Tail rotor drive failure: gearbox speed below the rotor speed and the yaw not answering, in two lanes Detail: 0. | TAIL ROTOR | TR DRIVE FAIL | fcs_tail.c fcs_tail_step(): this lane's detection (speed evidence of P1 with the yaw evidence, or the strong yaw evidence without the speed) voted two out of three over the CCDL, latched; fcs_tail.c fcs_tail_cbit() | yaw loop off, airspeed held in 52 to 65 m/s, track held, collective limited by the sideslip, hover modes off; below 36 m/s or in the low-speed law, engines to idle and automatic autorotative landing | HLR-FCS-230 HLR-FCS-231 HLR-FCS-232 | reviewed |
| `242` | `FLT_TR_SPEED_LOW` | WARNING | Tail gearbox output speed below the rotor speed Detail: 0. | TAIL ROTOR | TR SPEED LOW | fcs_drivetrain.c sys_monitors() DTS_TR_SPEED, persistence FCS_DRV_TR_SPD_MS; fcs_drivetrain.c fcs_dt_report_faults() | speed evidence of the tail rotor drive monitor (fcs_tail.c); no automatic response on its own | HLR-FCS-230 | reviewed |
| `243` | `FLT_TR_AUTOROT` | CAUTION | Engines commanded to idle by the flight computers: automatic autorotative landing Detail: 0. | AUTOROT LAND | TR AUTOROTATION | fcs_tail.c fcs_tail_step(): failure latched in flight below TRF_V_IDLE or in the low-speed law, or landing requested (AUTO LAND, flight management); fcs_tail.c fcs_tail_cbit() | both engines at FLY are taken to IDLE; glide, flare and cushion flown by the guidance | HLR-FCS-236 HLR-FCS-239 | reviewed |
| `244` | `FLT_TR_NO_HOVER` | ADVISORY | Hover modes not available: tail rotor drive failed in flight Detail: 0. | HOVER UNAVAIL | TR NO HOVER | fcs_tail.c fcs_tail_step(): failure latched and airborne; fcs_tail.c fcs_tail_cbit() | HOVER, AUTO T/O and AUTO LAND are disengaged and refused | HLR-FCS-235 | reviewed |
| `245` | `FLT_TR_SPD_UNCONFIRMED` | ADVISORY | Tail gearbox speed low for 3 s without a yaw disturbance: speed sensing suspected Detail: 0. | none | TR SPEED UNCONFIRMED | fcs_tail.c evidence(): speed evidence without yaw evidence for TRF_ONLY_FRAMES in flight; fcs_tail.c fcs_tail_cbit() | none (the warning TAIL ROTOR of FLT_TR_SPEED_LOW stays; no automatic response) | HLR-FCS-230 | reviewed |
| `260` | `FLT_FMS_ROUTE_TERRAIN` | CAUTION | Route upload: a leg below its minimum safe altitude Detail: waypoint. | none | FMS ROUTE TERRAIN | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-255 | assumed |
| `261` | `FLT_FMS_BELOW_MSA` | CAUTION | Below the minimum safe altitude of the active leg Detail: waypoint. | BELOW MSA | FMS BELOW MSA | fcs_fms.c msa_monitor(): in a mission, airborne, more than FMS_MSA_TOL below the lowest of the leg's minimum, the climb-out line from where the mission started and the approach path, for FMS_MSA_MS; fcs_health.c fms_faults(), evaluate_cas() | caution BELOW MSA with its aural alert; the FMS, when engaged, climbs back to its vertical path, which is never below the minimum | HLR-FCS-061 HLR-FCS-257 | assumed |
| `262` | `FLT_FMS_FUEL_DEST` | CAUTION | Fuel predicted at the destination below the final reserve Detail: none. | DEST FUEL LOW | FMS FUEL DEST | fcs_fms.c fuel_monitor(): in a mission, airborne, in cruise, descent or approach, the usable fuel less the present burn over the time to touchdown is below the burn over FMS_FUEL_RESERVE_S, for FMS_FUEL_MS; fcs_health.c fms_faults(), evaluate_cas() | caution DEST FUEL LOW with its aural alert; the mission goes on: the crew decides (land short, slow to the best-range speed, climb) | HLR-FCS-061 HLR-FCS-258 | assumed |
| `280` | `FLT_VIS_FAIL` | CAUTION | No valid sensed-obstacle report agreed by the lanes for 1 s, once one has been seen or 10 s after the unit's first report: the vision computer, its cameras or its links have failed, or it cannot see Detail: status bits of the last report voted (HAL_VIS_ST_\*). | VISION FAIL | VISION FAIL | fcs_vis.c fcs_vis_step(); fcs_health.c fcs_proc_cbit(), evaluate_cas() | crew alert; the sensed obstacles kept and the uploaded ones stay in the map | HLR-FCS-308 | assumed |
| `281` | `FLT_VIS_LINK` | ADVISORY | This lane's link from the vision computer has carried no accepted report for 0.5 s, once one has been heard Detail: none. | none | VISION LINK | fcs_vis.c fcs_vis_link(); fcs_health.c fcs_proc_cbit() | none: the other lanes' reports keep the function (the vote) | HLR-FCS-300 | assumed |
| `282` | `FLT_VIS_REPORT` | ADVISORY | A report on this lane's link from the vision computer was refused (held 2 s) Detail: reason: 1-10 the report check (vis_icd_result_t), 11 counter not advancing, 12 pictures too old in a report that says valid, 13 not given by the HAL. | none | VISION REPORT | fcs_vis.c fcs_vis_link(); fcs_health.c fcs_proc_cbit() | none (the report is not used) | HLR-FCS-300 | assumed |
| `283` | `FLT_VIS_VOTE` | ADVISORY | The lanes have offered different sensed-obstacle reports with the same counter, or kept different sensed obstacles, for 1 s Detail: disagreeing lanes, bit per lane. | none | VISION VOTE | fcs_vis.c fcs_vis_step(); fcs_health.c fcs_proc_cbit() | none: the report of most lanes is used; a different path in one lane raises FMS DISAGREE | HLR-FCS-301 | assumed |
| `284` | `FLT_VIS_IMPLAUSIBLE` | ADVISORY | A sensed obstacle was refused as implausible: too far from the aircraft, too small or too large, or its top too far from the ground (held 2 s) Detail: its identity. | none | VISION IMPLAUSIBLE | fcs_vis.c fcs_vis_step(); fcs_health.c fcs_proc_cbit() | none (the obstacle is not used) | HLR-FCS-302 | assumed |
| `285` | `FLT_VIS_AHEAD` | CAUTION | A sensed obstacle is ahead within 15 s on the ground track, or the FMS is avoiding one (and for 3 s after) Detail: kept sensed obstacle. | OBSTACLE AHEAD | OBSTACLE AHEAD | fcs_vis.c fcs_vis_alert(); fcs_health.c fcs_proc_cbit(), evaluate_cas() | crew alert; in a mission the FMS plans round it and holds a hover when it cannot in time | HLR-FCS-305 HLR-FCS-306 HLR-FCS-307 | assumed |
| `286` | `FLT_VIS_FULL` | CAUTION | A sensed obstacle kept by the lanes did not fit in the obstacle map: the FMS holds a hover Detail: sensed obstacles left out. | OBSTACLE AHEAD | VISION MAP FULL | fcs_fms_path.c sensed_step(); fcs_vis.c fcs_vis_alert(); fcs_health.c evaluate_cas() | the FMS, engaged in a mission, holds a hover | HLR-FCS-304 | assumed |
| `300` | `FLT_CCDL_LENGTH` | CAUTION | CCDL message of the wrong length for its channel | none | CCDL MSG LENGTH | fcs_health.c ccdl_faults(); fcs_maint.c fcs_fault_name() | - | HLR-FCS-062 HLR-FCS-179 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `301` | `FLT_CCDL_CRC` | CAUTION | CCDL message CRC-32 wrong | none | CCDL MSG CRC | fcs_health.c ccdl_faults(); fcs_maint.c fcs_fault_name() | - | HLR-FCS-062 HLR-FCS-179 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `302` | `FLT_CCDL_VERSION` | CAUTION | CCDL message layout version unknown | none | CCDL MSG VERSION | fcs_health.c ccdl_faults(); fcs_maint.c fcs_fault_name() | - | HLR-FCS-062 HLR-FCS-179 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `303` | `FLT_CCDL_TYPE` | CAUTION | CCDL message type not that of its channel | none | CCDL MSG TYPE | fcs_health.c ccdl_faults(); fcs_maint.c fcs_fault_name() | - | HLR-FCS-062 HLR-FCS-179 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `304` | `FLT_CCDL_LANE` | CAUTION | CCDL message lane field not the sending lane | none | CCDL MSG LANE | fcs_health.c ccdl_faults(); fcs_maint.c fcs_fault_name() | - | HLR-FCS-062 HLR-FCS-179 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `305` | `FLT_FMS_DISAGREE` | CAUTION | Lanes' FMS state (active route, leg, phase) disagree Detail: lane bits. | none | FMS LANE DISAGREE | fcs_health.c fms_faults(); fcs_health.c evaluate_cas(); fcs_maint.c fcs_fault_name() | - | HLR-FCS-061 HLR-FCS-062 HLR-FCS-072 HLR-FCS-073 HLR-FCS-132 HLR-FCS-164 HLR-FCS-179 HLR-FCS-180 HLR-FCS-181 HLR-FCS-202 HLR-FCS-211 HLR-FCS-213 | assumed |
| `310` | `FLT_FMS_OBST_CRC` | CAUTION | Obstacle list refused by the FMS: CRC mismatch | none | FMS OBST CRC | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-140 | assumed |
| `311` | `FLT_FMS_OBST_VALUE` | CAUTION | Obstacle list refused by the FMS: count, shape, position, size, heading or height Detail: obstacle. | none | FMS OBST VALUE | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-140 | assumed |
| `312` | `FLT_FMS_OBST_MISMATCH` | CAUTION | Lanes disagree on the obstacle list Detail: lane bits. | none | FMS OBST MISMATCH | fcs_health.c fms_faults() | - | HLR-FCS-061 HLR-FCS-140 | assumed |
| `313` | `FLT_FMS_OBST_MISSING` | CAUTION | No agreed obstacle list for the loaded route | none | FMS OBST MISSING | fcs_health.c fms_faults(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-140 HLR-FCS-147 | assumed |
| `314` | `FLT_FMS_PLAN_GOAL` | CAUTION | No path: a waypoint or the landing column is inside an obstacle's margin Detail: waypoint. | none | FMS PLAN WPT BLOCKED | fcs_health.c fms_faults(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-143 HLR-FCS-147 | assumed |
| `315` | `FLT_FMS_NO_PATH` | CAUTION | No path round or over the obstacles Detail: waypoint. | none | FMS NO PATH | fcs_health.c fms_faults(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-143 HLR-FCS-144 HLR-FCS-147 | assumed |
| `316` | `FLT_FMS_PROXIMITY` | CAUTION | Aircraft closer to an obstacle than the proximity limit Detail: obstacle. | none | FMS OBST PROXIMITY | fcs_health.c fms_faults(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-148 | assumed |
| `317` | `FLT_FMS_GA_BLOCKED` | CAUTION | Go-around blocked by an obstacle: hover Detail: obstacle. | none | FMS GA BLOCKED | fcs_health.c fms_faults(); fcs_health.c evaluate_cas() | - | HLR-FCS-061 HLR-FCS-149 | assumed |
| `340` | `FLT_ELEC_DATA` | CAUTION | Electrical power monitor data missing or invalid for 1 s Detail: 0. | none | ELEC DATA | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | the electrical monitors hold their last result; no electrical alert is raised or removed | HLR-FCS-061 HLR-FCS-275 | assumed |
| `341` | `FLT_ELEC_GEN_OFF` | CAUTION | Generator off line with its engine running for 1 s Detail: generator (0, 1). | GEN 1 DISCON, GEN 2 DISCON | ELEC GEN OFF | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-277 | reviewed |
| `342` | `FLT_ELEC_BUS_OFF` | CAUTION | Bus voltage below 16 V for 0.5 s Detail: bus (0 DC BUS 1, 1 DC BUS 2, 2 ESS BUS). | DC BUS 1 OFF, DC BUS 2 OFF, ESS BUS OFF | ELEC BUS OFF | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-277 | reviewed |
| `343` | `FLT_ELEC_BATT_ONLY` | WARNING | No generator on line and the battery discharging, in flight or with an engine running, for 1 s Detail: 0. | BATT ONLY | ELEC BATT ONLY | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert with the endurance in the telemetry | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-276 HLR-FCS-277 | reviewed |
| `344` | `FLT_ELEC_BATT_LOW` | WARNING | On battery only with less than 5 min of endurance for 1 s Detail: 0. | BATT LOW | ELEC BATT LOW | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-276 HLR-FCS-277 | reviewed |
| `345` | `FLT_ELEC_BATT_OFF` | CAUTION | Battery not connected to the battery bus for 1 s Detail: 0. | BATT DISCON | ELEC BATT OFF | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-277 | reviewed |
| `346` | `FLT_ELEC_BATT_DISCH` | CAUTION | Battery discharging with a generator or external power on line for 10 s Detail: 0. | BATT DISCH | ELEC BATT DISCH | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-277 | reviewed |
| `347` | `FLT_ELEC_TIE_OPEN` | ADVISORY | Bus tie open for 1 s Detail: bus tie (0, 1). | BUS TIE OPEN | ELEC TIE OPEN | fcs_elec.c fcs_elec_cbit(); fcs_elec.c fcs_elec_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-275 HLR-FCS-277 | reviewed |
| `350` | `FLT_PWR_INTERRUPT` | CAUTION | Lane supply interrupted and back within the hold-up time: ridden through Detail: length of the interrupt, frames of 6.25 ms (saturated at 255). | none | PWR INTERRUPT | fcs_power.c fcs_pwr_step(), fcs_pwr_peers(); fcs_health.c fcs_pwr_faults() | none: the lane stays engaged | HLR-FCS-061 HLR-FCS-271 | assumed |
| `351` | `FLT_PWR_SHUTDOWN` | CAUTION | Lane supply lost for 150 ms: the lane disengaged and announced its power-down Detail: lane. | FCC POWER | PWR SHUTDOWN | fcs_power.c fcs_pwr_step(), fcs_pwr_peers(); fcs_health.c fcs_pwr_faults() | the lane opens its engage relay and reports state OFF on the CCDL until its hold-up ends | HLR-FCS-061 HLR-FCS-072 HLR-FCS-272 | reviewed |
| `352` | `FLT_PWR_LANE_AWAY` | CAUTION | Another lane announced its power-down and has not rejoined Detail: lane. | FCC POWER | PWR LANE AWAY | fcs_power.c fcs_pwr_step(), fcs_pwr_peers(); fcs_health.c fcs_pwr_faults() | the lane is not voted failed while its link is silent | HLR-FCS-061 HLR-FCS-072 HLR-FCS-273 | reviewed |
| `353` | `FLT_PWR_REJOIN` | CAUTION | A lane re-engaged by itself after a power loss Detail: lane. | none | PWR REJOIN | fcs_power.c fcs_pwr_step(), fcs_pwr_peers(); fcs_health.c fcs_pwr_faults() | none (record) | HLR-FCS-061 HLR-FCS-274 | assumed |
| `354` | `FLT_PWR_REJOIN_LIMIT` | CAUTION | A lane lost its power PWR_REJOIN_MAX times: its next power-down is a lane failure Detail: lane. | none | PWR REJOIN LIMIT | fcs_power.c fcs_pwr_step(), fcs_pwr_peers(); fcs_health.c fcs_pwr_faults() | the lane is voted failed like any lane whose link fails; an FCC reset is needed | HLR-FCS-061 HLR-FCS-273 | assumed |
| `360` | `FLT_BACKUP_ACTIVE` | WARNING | The backup control unit flies the aircraft: an MCE channel of the lane is in backup mode Detail: lane. | BACKUP FCS | BACKUP ACTIVE | fcs_act.c fcs_act_input(); fcs_health.c fcs_proc_cbit(), evaluate_cas() | the lane disengages and stays ready; reset on the ground only | HLR-FCS-061 HLR-FCS-072 HLR-FCS-279 | reviewed |
| `361` | `FLT_BACKUP_UNAVAIL` | CAUTION | The backup control unit is not heard by the MCE channels of the lane for 1 s Detail: lane. | BACKUP FCS FAIL | BACKUP UNAVAILABLE | fcs_act.c fcs_act_input(); fcs_health.c fcs_proc_cbit(), evaluate_cas() | crew alert | HLR-FCS-061 HLR-FCS-072 HLR-FCS-280 | reviewed |

### faults/hal_bus.ini

Header `hal/drivers/bus_faults.h`; HAL bus fault log of each lane (hal_sitl_bus_fault, HAL_FAULT_SITL): group (source BP_SRC_\*, 0-7) in the high byte, index (0-63) in the low byte; 112 codes.

| Code | Name | Severity | Text | Crew alert | Maintenance | Detection | Response | HLR | Status |
|---|---|---|---|---|---|---|---|---|---|
| `0x0001` | `BP_FLT_NULL_ENG_MON` | ADVISORY | engine_mon_read called with a NULL output Detail: engine. | none | engine mon NULL | hal_sitl_bus.c hal_sitl_engine_mon_read() | - | HLR-HAL-002 HLR-HAL-024 HLR-HAL-060 HLR-HAL-061 | reviewed |
| `0x0002` | `BP_FLT_NULL_DRIVETRAIN` | ADVISORY | drivetrain_read called with a NULL output Detail: 0. | none | drive train NULL | hal_sitl_bus.c hal_sitl_drivetrain_read() | - | HLR-HAL-002 HLR-HAL-024 HLR-HAL-060 HLR-HAL-061 | reviewed |
| `0x0003` | `BP_FLT_NULL_FUEL` | ADVISORY | fuel_read called with a NULL output Detail: 0. | none | fuel NULL | hal_sitl_bus.c hal_sitl_fuel_read() | - | HLR-HAL-002 HLR-HAL-024 HLR-HAL-060 HLR-HAL-061 | reviewed |
| `0x0004` | `BP_FLT_NULL_MAG` | ADVISORY | mag_read called with a NULL output Detail: 0. | none | mag NULL | hal_sitl_bus.c hal_sitl_mag_read() | - | HLR-HAL-002 HLR-HAL-026 HLR-HAL-064 | reviewed |
| `0x0005` | `BP_FLT_NULL_ROUTE` | ADVISORY | route_read called with a NULL output Detail: 0. | none | route NULL | hal_sitl_bus.c hal_sitl_route_read() | - | HLR-FCS-121 HLR-HAL-002 HLR-HAL-065 | reviewed |
| `0x0006` | `BP_FLT_BUS_SEND_PARAM` | ADVISORY | bus_send called with a NULL message or a length above HAL_BUS_MAX Detail: length. | none | bus send arg | hal_sitl.c s_bus_send() | - | HLR-HAL-007 | imported |
| `0x0007` | `BP_FLT_MAINT_SEND_PARAM` | ADVISORY | maint_send called with a NULL message Detail: 0. | none | maint send NULL | hal_sitl.c s_maint_send() | - | HLR-HAL-007 | imported |
| `0x0008` | `BP_FLT_MAINT_FULL` | ADVISORY | Maintenance reply lines full: a reply line was not sent Detail: length. | none | maint replies full | hal_sitl.c s_maint_send() | - | HLR-HAL-007 | imported |
| `0x0009` | `BP_FLT_BIT_RAM` | CAUTION | Processor RAM test failed Detail: 0. | none | RAM test | hal_sitl.c s_bit_ram() | - | HLR-HAL-003 | imported |
| `0x000A` | `BP_FLT_BIT_ROM_PARAM` | ADVISORY | bit_rom called with a NULL pointer Detail: 0. | none | ROM test NULL | hal_sitl.c s_bit_rom() | - | HLR-HAL-003 | imported |
| `0x000B` | `BP_FLT_BIT_WDG` | CAUTION | Watchdog test failed Detail: 0. | none | watchdog test | hal_sitl.c s_bit_wdg() | - | HLR-HAL-003 | imported |
| `0x000C` | `BP_FLT_CUE_REJECT` | ADVISORY | Tactile cue rejected: NULL, or soft stop, detent or shaker level out of range Detail: 0. | none | cue rejected | hal_sitl.c s_inceptor_cue_write() | - | HLR-HAL-050 HLR-HAL-051 | imported |
| `0x000D` | `BP_FLT_NULL_IMU` | ADVISORY | imu_read called with a NULL output Detail: 0. | none | IMU NULL | hal_sitl_bus.c hal_sitl_imu_read() | - | HLR-HAL-002 HLR-HAL-026 HLR-HAL-035 HLR-HAL-064 | imported |
| `0x000E` | `BP_FLT_NULL_AHRS` | ADVISORY | ahrs_read called with a NULL output Detail: 0. | none | AHRS NULL | hal_sitl_bus.c hal_sitl_ahrs_read() | - | HLR-HAL-002 HLR-HAL-020 HLR-HAL-021 | imported |
| `0x000F` | `BP_FLT_NULL_AIR` | ADVISORY | air_read called with a NULL output Detail: 0. | none | air data NULL | hal_sitl_bus.c hal_sitl_air_read() | - | HLR-HAL-002 HLR-HAL-020 HLR-HAL-021 HLR-HAL-063 | imported |
| `0x0010` | `BP_FLT_NULL_RADALT` | ADVISORY | radalt_read called with a NULL output Detail: 0. | none | radalt NULL | hal_sitl_bus.c hal_sitl_radalt_read() | - | HLR-HAL-002 HLR-HAL-020 HLR-HAL-021 | imported |
| `0x0011` | `BP_FLT_NULL_GNSS` | ADVISORY | gnss_read called with a NULL output Detail: 0. | none | GNSS NULL | hal_sitl_bus.c hal_sitl_gnss_read() | - | HLR-HAL-002 HLR-HAL-020 HLR-HAL-021 HLR-HAL-033 | imported |
| `0x0012` | `BP_FLT_NULL_INCEPTORS` | ADVISORY | inceptors_read called with a NULL output Detail: 0. | none | inceptors NULL | hal_sitl_bus.c hal_sitl_inceptors_read() | - | HLR-HAL-002 HLR-HAL-027 HLR-HAL-035 | imported |
| `0x0013` | `BP_FLT_NULL_ROTOR` | ADVISORY | rotor_read called with a NULL output Detail: 0. | none | rotor NULL | hal_sitl_bus.c hal_sitl_rotor_read() | - | HLR-HAL-002 HLR-HAL-031 HLR-HAL-035 | imported |
| `0x0014` | `BP_FLT_NULL_ENGINE` | ADVISORY | engine_read called with a NULL output or an engine not below HAL_ENGINES Detail: engine. | none | engine NULL | hal_sitl_bus.c hal_sitl_engine_read() | - | HLR-HAL-002 HLR-HAL-024 | imported |
| `0x0015` | `BP_FLT_NULL_ACT_FB` | ADVISORY | act_fb_read called with a NULL output Detail: 0. | none | servo feedback NULL | hal_sitl_bus.c hal_sitl_act_fb_read() | - | HLR-HAL-002 HLR-HAL-024 HLR-HAL-027 HLR-HAL-031 HLR-HAL-032 HLR-HAL-041 HLR-HAL-062 | imported |
| `0x0016` | `BP_FLT_NULL_POWER` | ADVISORY | power_read called with a NULL output Detail: 0. | none | power NULL | hal_sitl_bus.c hal_sitl_power_read() | - | HLR-HAL-002 HLR-HAL-028 HLR-HAL-035 | imported |
| `0x0017` | `BP_FLT_NULL_COCKPIT` | ADVISORY | cockpit_read called with a NULL output Detail: 0. | none | cockpit NULL | hal_sitl_bus.c hal_sitl_cockpit_read() | - | HLR-HAL-002 HLR-HAL-004 HLR-HAL-031 HLR-HAL-035 | imported |
| `0x0018` | `BP_FLT_NULL_ACT_CMD` | ADVISORY | act_write called with a NULL command Detail: 0. | none | servo command NULL | hal_sitl_bus.c hal_sitl_act_write() | - | HLR-HAL-005 HLR-HAL-030 HLR-HAL-032 HLR-HAL-040 HLR-HAL-062 | imported |
| `0x0019` | `BP_FLT_NULL_ENGINE_CMD` | ADVISORY | engine_write called with a NULL command Detail: 0. | none | engine command NULL | hal_sitl_bus.c hal_sitl_engine_write() | - | HLR-HAL-005 HLR-HAL-030 | imported |
| `0x001A` | `BP_FLT_CCDL_SEND_PARAM` | ADVISORY | ccdl_send called with a NULL message, a channel not below HAL_CCDL_CHANNELS or a length above HAL_CCDL_MAX Detail: length. | none | CCDL send arg | hal_sitl_bus.c hal_sitl_ccdl_send() | - | HLR-HAL-006 HLR-HAL-025 HLR-HAL-035 | imported |
| `0x001B` | `BP_FLT_CCDL_RECV_PARAM` | ADVISORY | ccdl_recv called with a NULL pointer, or a lane or channel out of range Detail: sending lane. | none | CCDL receive arg | hal_sitl_bus.c hal_sitl_ccdl_recv() | - | HLR-HAL-006 HLR-HAL-025 | imported |
| `0x001C` | `BP_FLT_NULL_NVM` | ADVISORY | nvm_read or nvm_write called with a NULL buffer Detail: address. | none | NVM NULL | hal_sitl_bus.c fram_access() | - | HLR-HAL-007 HLR-HAL-029 HLR-HAL-035 | imported |
| `0x001D` | `BP_FLT_NULL_ANNUNC` | ADVISORY | annunc_write called with a NULL argument Detail: 0. | none | annunciators NULL | hal_sitl_bus.c hal_sitl_annunc_write() | - | HLR-HAL-008 HLR-HAL-031 | imported |
| `0x001E` | `BP_FLT_BIT_IO` | CAUTION | I/O wrap-around test failed Detail: 0. | none | I/O test | hal_sitl_bus.c hal_sitl_bit_io() | - | HLR-HAL-003 HLR-HAL-028 HLR-HAL-035 | imported |
| `0x001F` | `BP_FLT_NULL_OBST` | ADVISORY | obstacles_read called with a NULL output Detail: 0. | none | obstacles NULL | hal_sitl_bus.c hal_sitl_obstacles_read() | returns HAL_E_PARAM; nothing is written | HLR-HAL-002 HLR-HAL-068 | reviewed |
| `0x0020` | `BP_FLT_NULL_ELEC` | ADVISORY | elec_read called with a NULL output Detail: 0. | none | elec NULL | hal_sitl_bus.c hal_sitl_elec_read() | returns HAL_E_PARAM; nothing is written | HLR-HAL-002 HLR-HAL-080 | reviewed |
| `0x0021` | `BP_FLT_NULL_VIS` | ADVISORY | vis_recv called with a NULL output Detail: 0. | none | vision link NULL | hal_sitl_bus.c hal_sitl_vis_recv() | returns HAL_E_PARAM; nothing is written | HLR-HAL-002 HLR-HAL-102 | assumed |
| `0x0101` | `BP_FLT_A429_PARITY` | ADVISORY | Word with even parity Detail: channel &lt;&lt; 8 \| label. | none | A429 parity | hal_sitl_bus.c a429_word_in() | - | HLR-HAL-020 HLR-HAL-021 HLR-HAL-035 | reviewed |
| `0x0102` | `BP_FLT_A429_SDI` | ADVISORY | Word with the SDI of another installation Detail: channel &lt;&lt; 8 \| label. | none | A429 SDI | hal_sitl_bus.c a429_word_in() | - | HLR-HAL-020 HLR-HAL-021 HLR-HAL-035 | reviewed |
| `0x0103` | `BP_FLT_A429_SSM` | CAUTION | SSM failure warning or test (onset) Detail: SSM &lt;&lt; 12 \| channel &lt;&lt; 8 \| label. | none | A429 SSM fail | hal_sitl_bus.c a429_word_in() | - | HLR-HAL-020 HLR-HAL-021 HLR-HAL-035 | reviewed |
| `0x0104` | `BP_FLT_A429_TIMEOUT` | CAUTION | Label not refreshed within its timeout (onset) Detail: channel &lt;&lt; 8 \| label. | none | A429 timeout | hal_sitl_bus.c label_fresh() | - | HLR-HAL-021 HLR-HAL-035 | reviewed |
| `0x0105` | `BP_FLT_A429_BCD` | ADVISORY | BCD digit above 9 Detail: channel &lt;&lt; 8 \| label. | none | A429 BCD digit | hal_sitl_bus.c a429_word_in() | - | HLR-HAL-020 HLR-HAL-021 HLR-HAL-035 | reviewed |
| `0x0106` | `BP_FLT_A429_LABEL` | ADVISORY | Label not in the receiver's catalogue Detail: channel &lt;&lt; 8 \| label. | none | A429 unknown label | hal_sitl_bus.c a429_word_in() | - | HLR-HAL-020 HLR-HAL-021 HLR-HAL-035 | reviewed |
| `0x0107` | `BP_FLT_A429_OVERRUN` | ADVISORY | Receive FIFO overrun Detail: channel. | none | A429 FIFO overrun | hal_sitl_bus.c a429_drain() | - | HLR-HAL-020 HLR-HAL-035 | reviewed |
| `0x0108` | `BP_FLT_A429_TXFULL` | ADVISORY | Transmit FIFO full: a word was not sent Detail: label. | none | A429 TX full | hal_sitl_bus.c maint_send() | - | HLR-HAL-020 HLR-HAL-037 | reviewed |
| `0x0109` | `BP_FLT_GNSS_TEAR` | ADVISORY | GNSS fix words not from one burst: fix not used Detail: label. | none | GNSS torn fix | hal_sitl_bus.c hal_sitl_gnss_read() | - | HLR-HAL-002 HLR-HAL-020 HLR-HAL-021 HLR-HAL-033 | reviewed |
| `0x0201` | `BP_FLT_CAN_E2E_CRC` | ADVISORY | Payload CRC wrong (corrupt or masquerade) Detail: message index. | none | CAN E2E CRC | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0202` | `BP_FLT_CAN_E2E_REP` | ADVISORY | Alive counter repeated (stuck sender) Detail: message index. | none | CAN E2E repeated | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0203` | `BP_FLT_CAN_E2E_SEQ` | ADVISORY | Alive counter jumped (messages lost) Detail: message index. | none | CAN E2E sequence | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0204` | `BP_FLT_CAN_ID` | ADVISORY | Identifier not in the receive catalogue Detail: identifier bits 2-17. | none | CAN unknown ID | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0205` | `BP_FLT_CAN_RCI` | ADVISORY | Frame with the RCI of another lane Detail: message index. | none | CAN wrong RCI | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0206` | `BP_FLT_CAN_DLC` | ADVISORY | Frame with an unexpected length Detail: message index &lt;&lt; 8 \| DLC. | none | CAN wrong DLC | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0207` | `BP_FLT_CAN_TIMEOUT` | CAUTION | Message not refreshed within its timeout (onset) Detail: message index. | none | CAN timeout | hal_sitl_bus.c can_fresh() | - | HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x0208` | `BP_FLT_CAN_BUSOFF` | CAUTION | Controller bus-off (onset) Detail: bus &lt;&lt; 16 \| transmit error count. | none | CAN bus-off | hal_sitl_bus.c can_drain() | - | HLR-HAL-022 HLR-HAL-035 | reviewed |
| `0x0209` | `BP_FLT_CAN_OVERRUN` | ADVISORY | Receive FIFO overrun Detail: bus &lt;&lt; 16 \| frames lost. | none | CAN FIFO overrun | hal_sitl_bus.c can_drain() | - | HLR-HAL-022 HLR-HAL-035 | reviewed |
| `0x020A` | `BP_FLT_CAN_TXFULL` | ADVISORY | Transmit queue full: a command was not sent Detail: message index. | none | CAN TX full | hal_sitl_bus.c can_send() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-030 HLR-HAL-035 | reviewed |
| `0x020B` | `BP_FLT_CAN_STATUS` | CAUTION | Node reports its data invalid (onset) Detail: message index. | none | CAN node invalid | hal_sitl_bus.c can_valid() | - | HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x020C` | `BP_FLT_CAN_PASSIVE` | ADVISORY | Controller error passive (onset) Detail: bus &lt;&lt; 16 \| TEC &lt;&lt; 8 \| REC. | none | CAN error passive | hal_sitl_bus.c can_drain() | - | HLR-HAL-022 HLR-HAL-035 | reviewed |
| `0x020D` | `BP_FLT_CAN_E2E_LOST` | INFO | Alive counter skipped one value: a message was lost, data accepted Detail: message index. | none | CAN E2E lost | hal_sitl_bus.c can_frame_in() | - | HLR-HAL-022 HLR-HAL-023 HLR-HAL-024 HLR-HAL-035 | reviewed |
| `0x020E` | `BP_FLT_CAN_BUSERR` | ADVISORY | Error frames on the bus (bus error interrupt) Detail: bus &lt;&lt; 16 \| error frames since the last report. | none | CAN bus error | hal_sitl_bus.c can_drain() | - | HLR-HAL-022 HLR-HAL-035 | reviewed |
| `0x020F` | `BP_FLT_CAN_ROUTE` | ADVISORY | Route segment out of turn or malformed: route assembly restarted Detail: segment &lt;&lt; 8 \| expected segment. | none | route segment | hal_sitl_bus.c route_segment() | - | HLR-HAL-065 | reviewed |
| `0x0210` | `BP_FLT_CAN_ROUTE_LEN` | ADVISORY | Route header with more than HAL_ROUTE_MAX waypoints: route not assembled Detail: count. | none | route length | hal_sitl_bus.c route_segment() | - | HLR-HAL-065 | reviewed |
| `0x0211` | `BP_FLT_CAN_OBST` | ADVISORY | Obstacle segment out of turn: obstacle list assembly restarted Detail: segment &lt;&lt; 8 \| expected segment. | none | obstacle segment | hal_sitl_bus.c obst_segment(): a segment other than the one expected while a list is being assembled | the assembly restarts at the next segment 0; the last list accepted is kept | HLR-HAL-068 | reviewed |
| `0x0212` | `BP_FLT_CAN_OBST_LEN` | CAUTION | Obstacle list header with more than HAL_OBST_MAX obstacles: list refused Detail: count. | none | obstacle count | hal_sitl_bus.c obst_segment(): count byte of segment 0 above HAL_OBST_MAX | the list is refused: obstacles_read returns HAL_E_INVALID until a good list is assembled | HLR-HAL-068 HLR-HAL-069 | reviewed |
| `0x0213` | `BP_FLT_CAN_OBST_CRC` | CAUTION | Obstacle list CRC-32 wrong: list refused Detail: upload number. | none | obstacle CRC | hal_sitl_bus.c obst_segment(), obst_icd.c obst_icd_decode(): the CRC-32 of the assembled list differs from its CRC field | the list is refused: obstacles_read returns HAL_E_INVALID until a good list is assembled | HLR-HAL-068 HLR-HAL-069 | reviewed |
| `0x0214` | `BP_FLT_CAN_OBST_VALUE` | CAUTION | Obstacle with an unknown kind, a value not finite or out of range, or a bottom not below its top: list refused Detail: obstacle index &lt;&lt; 8 \| check (obst_icd_result_t: 3 kind, 4 position, 5 size, 6 heading, 7 heights). | none | obstacle value | hal_sitl_bus.c obst_segment(), obst_icd.c obst_icd_check() | the list is refused: obstacles_read returns HAL_E_INVALID until a good list is assembled | HLR-HAL-068 HLR-HAL-069 | reviewed |
| `0x0301` | `BP_FLT_CCDL_FCS` | ADVISORY | Frame check sequence wrong Detail: sending lane. | none | CCDL FCS | hal_sitl_bus.c ccdl_event() | - | HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0302` | `BP_FLT_CCDL_ABORT` | ADVISORY | Frame aborted or too long Detail: sending lane. | none | CCDL abort | hal_sitl_bus.c ccdl_event() | - | HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0303` | `BP_FLT_CCDL_ADDR` | ADVISORY | Frame with the address of another lane Detail: sending lane &lt;&lt; 8 \| address. | none | CCDL address | hal_sitl_bus.c ccdl_event() | - | HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0304` | `BP_FLT_CCDL_FORMAT` | ADVISORY | Frame too short, wrong control field or channel Detail: sending lane. | none | CCDL format | hal_sitl_bus.c ccdl_event() | - | HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0305` | `BP_FLT_CCDL_RXOVR` | ADVISORY | Receive FIFO overrun Detail: sending lane. | none | CCDL RX overrun | hal_sitl_bus.c ccdl_drain() | - | HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0306` | `BP_FLT_CCDL_TXFULL` | ADVISORY | Transmit FIFO full: a message was not sent Detail: channel. | none | CCDL TX full | hal_sitl_bus.c hal_sitl_ccdl_send() | - | HLR-HAL-006 HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0307` | `BP_FLT_CCDL_SHORT` | ADVISORY | Frame shorter than header and FCS Detail: sending lane. | none | CCDL short frame | hal_sitl_bus.c ccdl_event() | - | HLR-HAL-025 HLR-HAL-035 | reviewed |
| `0x0308` | `BP_FLT_CCDL_RX_SIZE` | ADVISORY | Latest message larger than the receive buffer: not delivered Detail: message length. | none | CCDL RX too long | hal_sitl_bus.c hal_sitl_ccdl_recv() | - | HLR-HAL-006 HLR-HAL-025 | imported |
| `0x0401` | `BP_FLT_IMU_XFER` | CAUTION | IMU SPI transfer failed Detail: 0. | none | IMU transfer | hal_sitl_bus.c hal_sitl_imu_read() | - | HLR-HAL-002 HLR-HAL-026 HLR-HAL-035 | reviewed |
| `0x0402` | `BP_FLT_IMU_SUM` | ADVISORY | IMU burst checksum wrong Detail: checksum received. | none | IMU checksum | hal_sitl_bus.c hal_sitl_imu_read() | - | HLR-HAL-002 HLR-HAL-026 HLR-HAL-035 | reviewed |
| `0x0403` | `BP_FLT_IMU_DIAG` | CAUTION | IMU diagnostic flags set (onset) Detail: DIAG_STAT. | none | IMU diagnostic | hal_sitl_bus.c hal_sitl_imu_read() | - | HLR-HAL-002 HLR-HAL-026 HLR-HAL-035 | reviewed |
| `0x0404` | `BP_FLT_IMU_STALE` | CAUTION | IMU sample counter stopped (onset) Detail: counter. | none | IMU stale | hal_sitl_bus.c hal_sitl_imu_read() | - | HLR-HAL-002 HLR-HAL-026 HLR-HAL-035 | reviewed |
| `0x0411` | `BP_FLT_AIN_XFER` | CAUTION | Analogue-input SPI transfer failed Detail: 0. | none | ADC transfer | hal_sitl_bus.c ain_sample() | - | HLR-HAL-027 HLR-HAL-035 | reviewed |
| `0x0412` | `BP_FLT_AIN_CRC` | ADVISORY | Analogue-input frame CRC wrong Detail: CRC received. | none | ADC CRC | hal_sitl_bus.c ain_sample() | - | HLR-HAL-027 HLR-HAL-035 | reviewed |
| `0x0413` | `BP_FLT_AIN_STATUS` | ADVISORY | Analogue-input status: data not ready or device error Detail: STATUS. | none | ADC status | hal_sitl_bus.c ain_sample() | - | HLR-HAL-027 HLR-HAL-035 | reviewed |
| `0x0414` | `BP_FLT_AIN_EXC` | CAUTION | RVDT excitation monitor out of range (onset) Detail: mV. | none | RVDT excitation | hal_sitl_bus.c hal_sitl_inceptors_read() | - | HLR-HAL-002 HLR-HAL-027 HLR-HAL-035 | reviewed |
| `0x0415` | `BP_FLT_MAG_XFER` | CAUTION | Magnetometer SPI transfer failed Detail: 0. | none | MAG transfer | hal_sitl_bus.c mag_poll() | - | HLR-HAL-026 HLR-HAL-035 HLR-HAL-039 | reviewed |
| `0x0416` | `BP_FLT_MAG_CRC` | ADVISORY | Magnetometer frame CRC wrong Detail: CRC received. | none | MAG CRC | hal_sitl_bus.c mag_poll() | - | HLR-HAL-026 HLR-HAL-035 HLR-HAL-039 | reviewed |
| `0x0417` | `BP_FLT_MAG_STATUS` | CAUTION | Magnetometer overflow or self-test failure (onset) Detail: STATUS. | none | MAG status | hal_sitl_bus.c mag_poll() | - | HLR-HAL-026 HLR-HAL-035 HLR-HAL-039 | reviewed |
| `0x0501` | `BP_FLT_I2C_NACK` | CAUTION | Transaction not acknowledged after retries Detail: address. | none | I2C NACK | hal_sitl_bus.c i2c_xfer() | - | HLR-HAL-028 HLR-HAL-035 | reviewed |
| `0x0502` | `BP_FLT_I2C_RETRY` | ADVISORY | Transaction retried Detail: address. | none | I2C retry | hal_sitl_bus.c i2c_xfer() | - | HLR-HAL-028 HLR-HAL-035 | reviewed |
| `0x0503` | `BP_FLT_I2C_RANGE` | ADVISORY | Power monitor reading out of range Detail: raw. | none | VBUS range | hal_sitl_bus.c hal_sitl_power_read() | - | HLR-HAL-002 HLR-HAL-028 HLR-HAL-035 | reviewed |
| `0x0504` | `BP_FLT_I2C_AGREE` | ADVISORY | Power monitor reads disagree Detail: raw difference. | none | VBUS disagree | hal_sitl_bus.c hal_sitl_power_read() | - | HLR-HAL-002 HLR-HAL-028 HLR-HAL-035 | reviewed |
| `0x0505` | `BP_FLT_I2C_ID` | CAUTION | Device ID wrong (I/O test) Detail: address. | none | I2C device ID | hal_sitl_bus.c hal_sitl_bit_io() | - | HLR-HAL-003 HLR-HAL-028 HLR-HAL-035 | reviewed |
| `0x0506` | `BP_FLT_I2C_TEMP` | ADVISORY | Temperature reading implausible Detail: raw. | none | temp implausible | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0507` | `BP_FLT_NVM_RANGE` | ADVISORY | NVM access outside the FRAM Detail: address. | none | NVM range | hal_sitl_bus.c fram_access() | - | HLR-HAL-007 HLR-HAL-029 HLR-HAL-035 | reviewed |
| `0x0601` | `BP_FLT_DIN_SWITCH` | ADVISORY | Engine switch with both contacts closed Detail: engine. | none | engine switch | hal_sitl_bus.c hal_sitl_cockpit_read() | - | HLR-HAL-002 HLR-HAL-004 HLR-HAL-031 HLR-HAL-035 | reviewed |
| `0x0602` | `BP_FLT_NR_SIGNAL` | CAUTION | Rotor speed pickup: no signal (onset) Detail: 0. | none | NR no signal | hal_sitl_bus.c hal_sitl_rotor_read() | - | HLR-HAL-002 HLR-HAL-031 HLR-HAL-035 | reviewed |
| `0x0701` | `BP_FLT_CB_A429_PARITY` | CAUTION | CBIT: ARINC 429 parity error rate Detail: channel &lt;&lt; 16 \| errors. | none | CBIT A429 parity | hal_sitl_bus.c cbit_a429() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0702` | `BP_FLT_CB_A429_SSM` | CAUTION | CBIT: ARINC 429 SSM error rate Detail: channel &lt;&lt; 16 \| words. | none | CBIT A429 SSM | hal_sitl_bus.c cbit_a429() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0703` | `BP_FLT_CB_A429_REFRESH` | CAUTION | CBIT: ARINC 429 label refresh Detail: channel &lt;&lt; 8 \| label. | none | CBIT A429 refresh | hal_sitl_bus.c cbit_a429() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0704` | `BP_FLT_CB_A429_WRAP` | CAUTION | CBIT: ARINC 429 wrap-around word missing or different Detail: word received. | none | CBIT A429 wrap | hal_sitl_bus.c cbit_a429() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0705` | `BP_FLT_CB_CAN_PASSIVE` | ADVISORY | CBIT: CAN error passive Detail: bus &lt;&lt; 16 \| TEC &lt;&lt; 8 \| REC. | none | CBIT CAN passive | hal_sitl_bus.c cbit_can() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0706` | `BP_FLT_CB_CAN_BUSOFF` | CAUTION | CBIT: CAN bus-off Detail: bus &lt;&lt; 16 \| TEC. | none | CBIT CAN bus-off | hal_sitl_bus.c cbit_can() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0707` | `BP_FLT_CB_CAN_E2E` | CAUTION | CBIT: CAN E2E error rate Detail: bus &lt;&lt; 16 \| errors. | none | CBIT CAN E2E | hal_sitl_bus.c cbit_can() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0708` | `BP_FLT_CB_CAN_REFRESH` | CAUTION | CBIT: CAN message refresh Detail: message index. | none | CBIT CAN refresh | hal_sitl_bus.c cbit_can() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0709` | `BP_FLT_CB_CAN_LOAD` | ADVISORY | CBIT: CAN bus load Detail: bus &lt;&lt; 16 \| load %. | none | CBIT CAN load | hal_sitl_bus.c cbit_can() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x070A` | `BP_FLT_CB_CAN_WRAP` | CAUTION | CBIT: CAN self-reception missing or different Detail: bus &lt;&lt; 16 \| frames echoed. | none | CBIT CAN wrap | hal_sitl_bus.c cbit_can() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x070B` | `BP_FLT_CB_CCDL` | CAUTION | CBIT: CCDL frame error rate Detail: partner &lt;&lt; 16 \| errors. | none | CBIT CCDL | hal_sitl_bus.c cbit_links() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x070C` | `BP_FLT_CB_IMU` | CAUTION | CBIT: IMU SPI failures Detail: failures. | none | CBIT IMU | hal_sitl_bus.c cbit_links() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x070D` | `BP_FLT_CB_AIN` | CAUTION | CBIT: analogue-input SPI failures Detail: failures. | none | CBIT ADC | hal_sitl_bus.c cbit_links() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x070E` | `BP_FLT_CB_MAG` | CAUTION | CBIT: magnetometer SPI failures Detail: failures. | none | CBIT MAG | hal_sitl_bus.c cbit_links() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x070F` | `BP_FLT_CB_I2C` | CAUTION | CBIT: I2C failures Detail: failures. | none | CBIT I2C | hal_sitl_bus.c cbit_links() | - | HLR-HAL-036 HLR-HAL-037 | reviewed |
| `0x0710` | `BP_FLT_CB_TEMP_WARN` | ADVISORY | CBIT: board temperature above the warning limit Detail: deg C x 10. | none | CBIT temp warn | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0711` | `BP_FLT_CB_TEMP_FAIL` | CAUTION | CBIT: board temperature above the failure limit or unreadable Detail: deg C x 10. | none | CBIT temp fail | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0712` | `BP_FLT_CB_VOLT_WARN` | ADVISORY | CBIT: power rail outside the warning band Detail: mV. | none | CBIT volt warn | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0713` | `BP_FLT_CB_VOLT_FAIL` | CAUTION | CBIT: power rail outside the failure band or unreadable Detail: mV. | none | CBIT volt fail | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0714` | `BP_FLT_CB_CUR_WARN` | ADVISORY | CBIT: lane current above the warning limit Detail: mA. | none | CBIT current warn | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0715` | `BP_FLT_CB_CUR_FAIL` | CAUTION | CBIT: lane current above the failure limit Detail: mA. | none | CBIT current fail | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |
| `0x0716` | `BP_FLT_CB_NVM` | CAUTION | CBIT: FRAM page read-back CRC differs or unreadable Detail: page. | none | CBIT NVM CRC | hal_sitl_bus.c cbit_board() | - | HLR-HAL-036 HLR-HAL-038 | reviewed |

### faults/kernel.ini

Header `kernel/include/azos/azos_faults.h`; AZOS fault log (azos_fault_raise, AZOS_FAULT): kernel range 0x0001-0x0FFF; 78 codes.

| Code | Name | Severity | Text | Crew alert | Maintenance | Detection | Response | HLR | Status |
|---|---|---|---|---|---|---|---|---|---|
| `0x0001` | `AZOS_FLT_FRAME_OVERRUN` | CAUTION | Tick arrived before the previous tick's work finished. Detail: ticks pending. | none |  | azos_core.c azos_tick_isr() | - | HLR-AZOS-002 HLR-AZOS-007 | imported |
| `0x0002` | `AZOS_FLT_BUDGET` | CAUTION | Process exceeded its execution budget. Detail: execution time, us. | none |  | azos_core.c release_processes() | - | HLR-AZOS-003 HLR-AZOS-004 HLR-AZOS-005 HLR-AZOS-006 HLR-AZOS-017 HLR-AZOS-030 HLR-AZOS-040 HLR-AZOS-046 | imported |
| `0x0003` | `AZOS_FLT_SEQUENCE` | WARNING | Critical process missed releases in a major frame. Detail: releases missed. | none |  | azos_core.c end_major() | - | HLR-AZOS-014 HLR-AZOS-045 | imported |
| `0x0004` | `AZOS_FLT_STACK` | WARNING | Process used more stack than its budget. Detail: bytes used. | none |  | azos_core.c check_stack() | - | HLR-AZOS-040 | imported |
| `0x0005` | `AZOS_FLT_DEADLINE` | CAUTION | Tick's work ended after the frame deadline, real time. Detail: tick age at the end, us. | none |  | azos_core.c check_deadline() | - | HLR-AZOS-070 | imported |
| `0x0010` | `AZOS_FLT_PORT_ACCESS` | WARNING | Partition used a port it does not own. Detail: port index. | none |  | azos_ports.c check_access() | - | HLR-AZOS-011 | imported |
| `0x0011` | `AZOS_FLT_PORT_OVERFLOW` | ADVISORY | Queuing port full; message discarded. Detail: port index. | none |  | azos_ports.c azos_queuing_send() | - | HLR-AZOS-010 HLR-AZOS-011 HLR-AZOS-037 | imported |
| `0x0020` | `AZOS_FLT_MEM_BUFFER` | WARNING | Service buffer outside the caller's memory rights. Detail: region, +0x100 for a write. | none |  | azos_memory.c azos_mem_buffer_check() | - | HLR-AZOS-037 HLR-AZOS-038 | imported |
| `0x0021` | `AZOS_FLT_MEM_FAULT` | WARNING | Memory protection fault signalled by the port. Detail: region, +0x100 for a write. | none |  | azos_memory.c azos_mem_fault() | - | HLR-AZOS-038 | imported |
| `0x0030` | `AZOS_FLT_CONFIG_CHECK` | FATAL | Configuration tables changed (on-demand check). Detail: CRC found. | none |  | azos_integrity.c azos_config_check() | - | HLR-AZOS-016 HLR-AZOS-059 | imported |
| `0x0040` | `AZOS_FLT_CBIT_RAM` | FATAL | CBIT RAM March test failed. Detail: area index x 2^24 + byte offset of the word. | none |  | azos_cbit.c ram_step() | - | HLR-AZOS-043 | imported |
| `0x0041` | `AZOS_FLT_CBIT_CODE` | FATAL | CBIT code image CRC differs from the boot reference. Detail: CRC found. | none |  | azos_cbit.c code_step() | - | HLR-AZOS-043 | imported |
| `0x0042` | `AZOS_FLT_CBIT_CONFIG` | FATAL | CBIT configuration CRC differs from the one at initialisation. Detail: CRC found. | none |  | azos_cbit.c config_step() | - | HLR-AZOS-043 | imported |
| `0x0043` | `AZOS_FLT_CBIT_CPU` | FATAL | CBIT processor known-answer test failed. Detail: number of the first failing check. | none |  | azos_cbit.c cpu_step() | - | HLR-AZOS-041 | imported |
| `0x0044` | `AZOS_FLT_CBIT_TIMER` | WARNING | CBIT tick time drifted from the port's reference clock. Detail: drift, us. | none |  | azos_cbit.c timer_step() | - | HLR-AZOS-042 | imported |
| `0x0045` | `AZOS_FLT_CBIT_WDG` | WARNING | CBIT watchdog serviced outside its window, or not seen by the watchdog. Detail: us. | none |  | azos_cbit.c wdg_step() | - | HLR-AZOS-045 | imported |
| `0x0046` | `AZOS_FLT_CBIT_STACK` | WARNING | CBIT stack high-water mark above budget (detail: process) or guard word lost (0x100+). | none |  | azos_cbit.c stack_step() | - | HLR-AZOS-047 | imported |
| `0x0047` | `AZOS_FLT_CBIT_TRAP` | WARNING | CBIT unexpected processor traps counted by the port. Detail: new traps. | none |  | azos_cbit.c trap_step() | - | HLR-AZOS-048 | imported |
| `0x0060` | `AZOS_FLT_LOG_OVERFLOW` | ADVISORY | Fault log full; oldest record overwritten. Detail: records overwritten so far. | none |  | azos_faults.c append(); azos_faults.c azos_fault_clear() | - | HLR-AZOS-056 HLR-AZOS-057 | imported |
| `0x0061` | `AZOS_FLT_ACTIVE_FULL` | ADVISORY | Active-fault table full; fault logged without de-duplication. Detail: its code. | none |  | azos_faults.c note(); azos_faults.c azos_fault_clear() | - | HLR-AZOS-056 HLR-AZOS-057 | imported |
| `0x0062` | `AZOS_FLT_CODE_UNKNOWN` | CAUTION | Fault code in no catalogue. Detail: the code. | none |  | azos_faults.c azos_fault_at() | - | HLR-AZOS-055 HLR-AZOS-056 HLR-AZOS-059 | imported |
| `0x0063` | `AZOS_FLT_NVM_WRITE` | CAUTION | Fault record could not be written to non-volatile memory. Detail: NVM offset. | none |  | azos_faults.c nvm_put() | - | HLR-AZOS-058 | imported |
| `0x0064` | `AZOS_FLT_NVM_LOST` | ADVISORY | Fault records overwritten before reaching non-volatile memory. Detail: records lost. | none |  | azos_faults.c nvm_put() | - | HLR-AZOS-058 | imported |
| `0x0080` | `AZOS_FLT_REPORTED_BUDGET` | CAUTION | Budget error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0081` | `AZOS_FLT_REPORTED_FRAME` | CAUTION | Frame overrun reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0082` | `AZOS_FLT_REPORTED_ACCESS` | WARNING | Access error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0083` | `AZOS_FLT_REPORTED_OVERFLOW` | ADVISORY | Port overflow reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0084` | `AZOS_FLT_REPORTED_SEQUENCE` | WARNING | Sequence error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0085` | `AZOS_FLT_REPORTED_APPLICATION` | CAUTION | Application error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0086` | `AZOS_FLT_REPORTED_NUMERIC` | CAUTION | Numeric error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0087` | `AZOS_FLT_REPORTED_HARDWARE` | FATAL | Hardware error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0088` | `AZOS_FLT_REPORTED_CONFIG` | FATAL | Configuration error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0089` | `AZOS_FLT_REPORTED_MEMORY` | WARNING | Memory error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x008A` | `AZOS_FLT_REPORTED_STACK` | WARNING | Stack error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x008B` | `AZOS_FLT_REPORTED_IMAGE` | FATAL | Code image error reported through azos_hm_report. Detail: as reported. | none |  | code AZOS_FLT_REPORTED_FIRST + error class of the report; azos_hm.c azos_hm_report_at() | - | HLR-AZOS-012 HLR-AZOS-059 | imported |
| `0x0100` | `AZOS_FLT_INIT_PORT` | WARNING | azos_init refused a missing port or one without an execution clock, watchdog or module reset service; the instance stays uninitialised. Detail: 0. | none |  | azos_core.c azos_init() | - | HLR-AZOS-001 HLR-AZOS-055 | imported |
| `0x0101` | `AZOS_FLT_INIT_CONFIG` | WARNING | azos_init refused the configuration; the instance stays uninitialised. Detail: first check that failed (1 identification, 2 partitions, 3 processes, 4 tables, 5 schedules, 6 regions, 7 fault catalogue). | none |  | azos_core.c azos_init() | - | HLR-AZOS-001 HLR-AZOS-055 | imported |
| `0x0102` | `AZOS_FLT_START_STATE` | ADVISORY | azos_start called when the instance is not READY. Detail: kernel state. | none |  | azos_core.c azos_start() | - | HLR-AZOS-002 HLR-AZOS-055 | imported |
| `0x0103` | `AZOS_FLT_PROCESS_STATS` | ADVISORY | azos_process_stats called without an output or for a process not configured. Detail: process index. | none |  | azos_core.c azos_process_stats() | - | HLR-AZOS-017 HLR-AZOS-055 | imported |
| `0x0104` | `AZOS_FLT_PROCESS_ENABLE` | ADVISORY | azos_process_enable called for a process not configured. Detail: process index. | none |  | azos_core.c azos_process_enable() | - | HLR-AZOS-014 HLR-AZOS-055 | imported |
| `0x0105` | `AZOS_FLT_PROCESS_CRITICAL` | WARNING | Request to disable a critical process refused. Detail: process index. | none |  | azos_core.c azos_process_enable() | - | HLR-AZOS-003 HLR-AZOS-014 HLR-AZOS-055 | imported |
| `0x0110` | `AZOS_FLT_PART_RESTART_PARAM` | ADVISORY | azos_partition_restart called for a partition not configured. Detail: partition index. | none |  | azos_partition.c azos_partition_restart() | - | HLR-AZOS-008 HLR-AZOS-055 | imported |
| `0x0111` | `AZOS_FLT_PART_RESTART_ACCESS` | WARNING | Partition asked to restart another partition. Detail: partition index. | none |  | azos_partition.c azos_partition_restart() | - | HLR-AZOS-008 HLR-AZOS-055 | imported |
| `0x0112` | `AZOS_FLT_PART_STOP_PARAM` | ADVISORY | azos_partition_stop called for a partition not configured. Detail: partition index. | none |  | azos_partition.c azos_partition_stop() | - | HLR-AZOS-008 HLR-AZOS-055 | imported |
| `0x0113` | `AZOS_FLT_PART_STOP_ACCESS` | WARNING | Partition asked to stop another partition. Detail: partition index. | none |  | azos_partition.c azos_partition_stop() | - | HLR-AZOS-008 HLR-AZOS-055 | imported |
| `0x0118` | `AZOS_FLT_SCHED_SET_PARAM` | ADVISORY | azos_schedule_set called for a schedule not configured. Detail: schedule index. | none |  | azos_schedule.c azos_schedule_set() | - | HLR-AZOS-031 HLR-AZOS-055 | imported |
| `0x0119` | `AZOS_FLT_SCHED_SET_ACCESS` | WARNING | Partition without schedule-change authority asked for a module schedule. Detail: schedule index. | none |  | azos_schedule.c azos_schedule_set() | - | HLR-AZOS-031 HLR-AZOS-055 | imported |
| `0x011A` | `AZOS_FLT_SCHED_SET_STATE` | ADVISORY | azos_schedule_set called while the instance is HALTED. Detail: schedule index. | none |  | azos_schedule.c azos_schedule_set() | - | HLR-AZOS-031 HLR-AZOS-055 | imported |
| `0x011B` | `AZOS_FLT_SCHED_STATUS` | ADVISORY | azos_schedule_status called without an output. Detail: 0. | none |  | azos_schedule.c azos_schedule_status() | - | HLR-AZOS-032 HLR-AZOS-055 | imported |
| `0x0120` | `AZOS_FLT_PORT_PARAM` | ADVISORY | Port service called for a port not configured or without a buffer. Detail: port index. | none |  | azos_ports.c check_access() | - | HLR-AZOS-011 HLR-AZOS-055 | imported |
| `0x0121` | `AZOS_FLT_PORT_KIND` | ADVISORY | Sampling service called for a queuing port, or a queuing service for a sampling port. Detail: port index. | none |  | azos_ports.c check_access() | - | HLR-AZOS-011 HLR-AZOS-055 | imported |
| `0x0122` | `AZOS_FLT_PORT_WRITE_SIZE` | ADVISORY | Sampling message empty or longer than the port's message size. Detail: length, bytes. | none |  | azos_ports.c azos_sampling_write() | - | HLR-AZOS-009 HLR-AZOS-055 | imported |
| `0x0123` | `AZOS_FLT_PORT_READ_SIZE` | ADVISORY | Sampling read buffer smaller than the message held. Detail: message length, bytes. | none |  | azos_ports.c azos_sampling_read() | - | HLR-AZOS-009 HLR-AZOS-055 | imported |
| `0x0124` | `AZOS_FLT_PORT_STALE` | ADVISORY | Sampling message older than the port's refresh period. Detail: port index. | none |  | azos_ports.c azos_sampling_read() | - | HLR-AZOS-009 HLR-AZOS-055 | imported |
| `0x0125` | `AZOS_FLT_PORT_SEND_SIZE` | ADVISORY | Queuing message empty or longer than the port's message size. Detail: length, bytes. | none |  | azos_ports.c azos_queuing_send() | - | HLR-AZOS-010 HLR-AZOS-055 | imported |
| `0x0126` | `AZOS_FLT_PORT_RECEIVE_SIZE` | ADVISORY | Queuing receive buffer smaller than the oldest message; the message stays queued. Detail: message length, bytes. | none |  | azos_ports.c azos_queuing_receive() | - | HLR-AZOS-010 HLR-AZOS-055 | imported |
| `0x0130` | `AZOS_FLT_MEM_CHECK_PARAM` | ADVISORY | azos_mem_check called with a NULL address or a zero length. Detail: length, bytes. | none |  | azos_memory.c azos_mem_check() | - | HLR-AZOS-038 HLR-AZOS-055 | imported |
| `0x0140` | `AZOS_FLT_LOG_READ_PARAM` | ADVISORY | azos_fault_read called without an output. Detail: age asked for. | none |  | azos_faults.c azos_fault_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x0141` | `AZOS_FLT_LOG_READ_AGE` | ADVISORY | azos_fault_read asked for a record older than the records held. Detail: age asked for. | none |  | azos_faults.c azos_fault_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x0142` | `AZOS_FLT_LOG_RECORD_CRC` | CAUTION | Fault record in RAM does not match its CRC. Detail: age of the record. | none |  | azos_faults.c azos_fault_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x0143` | `AZOS_FLT_LOG_STATUS_PARAM` | ADVISORY | azos_fault_status called without an output. Detail: 0. | none |  | azos_faults.c azos_fault_status() | - | HLR-AZOS-055 HLR-AZOS-056 | imported |
| `0x0144` | `AZOS_FLT_LOG_ACTIVE_PARAM` | ADVISORY | azos_fault_active_read called without an output or for an index past the active-fault table. Detail: index. | none |  | azos_faults.c azos_fault_active_read() | - | HLR-AZOS-055 HLR-AZOS-056 | imported |
| `0x0145` | `AZOS_FLT_LOG_CLEAR_ACCESS` | WARNING | Caller without fault authority asked to clear a fault. Detail: its code. | none |  | azos_faults.c azos_fault_clear() | - | HLR-AZOS-055 HLR-AZOS-056 | imported |
| `0x0146` | `AZOS_FLT_LOG_CLEAR_UNKNOWN` | ADVISORY | Request to clear a fault that has no entry in the active-fault table. Detail: its code. | none |  | azos_faults.c azos_fault_clear() | - | HLR-AZOS-055 HLR-AZOS-056 | imported |
| `0x0147` | `AZOS_FLT_LOG_CLEAR_ALL_ACCESS` | WARNING | Caller without fault authority asked to clear every fault. Detail: 0. | none |  | azos_faults.c azos_fault_clear_all() | - | HLR-AZOS-055 HLR-AZOS-056 | imported |
| `0x0148` | `AZOS_FLT_LOG_FLUSH_NO_NVM` | ADVISORY | azos_fault_flush called without non-volatile memory for the log. Detail: 0. | none |  | azos_faults.c azos_fault_flush() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x0149` | `AZOS_FLT_LOG_FLUSH_INCOMPLETE` | CAUTION | Fault records still pending after a flush. Detail: records pending. | none |  | azos_faults.c azos_fault_flush() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x014A` | `AZOS_FLT_LOG_ERASE_ACCESS` | WARNING | Caller without fault authority asked to erase the fault log. Detail: 0. | none |  | azos_faults.c azos_fault_erase() | - | HLR-AZOS-055 HLR-AZOS-056 | imported |
| `0x014B` | `AZOS_FLT_LOG_NVM_READ_PARAM` | ADVISORY | azos_fault_nvm_read called without an output. Detail: age asked for. | none |  | azos_faults.c azos_fault_nvm_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x014C` | `AZOS_FLT_LOG_NVM_READ_NO_NVM` | ADVISORY | azos_fault_nvm_read called without non-volatile memory for the log. Detail: age asked for. | none |  | azos_faults.c azos_fault_nvm_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x014D` | `AZOS_FLT_LOG_NVM_READ_AGE` | ADVISORY | azos_fault_nvm_read asked for a record older than the records held. Detail: age asked for. | none |  | azos_faults.c azos_fault_nvm_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x014E` | `AZOS_FLT_LOG_NVM_READ_FAIL` | CAUTION | Non-volatile memory read of a fault record failed. Detail: NVM offset, bytes. | none |  | azos_faults.c azos_fault_nvm_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x014F` | `AZOS_FLT_LOG_NVM_RECORD_CRC` | CAUTION | Fault record in non-volatile memory does not match its CRC. Detail: age of the record. | none |  | azos_faults.c azos_fault_nvm_read() | - | HLR-AZOS-055 HLR-AZOS-058 | imported |
| `0x0150` | `AZOS_FLT_HM_LOG_READ_PARAM` | ADVISORY | azos_log_read called without an output. Detail: age asked for. | none |  | azos_hm.c azos_log_read() | - | HLR-AZOS-013 HLR-AZOS-055 | imported |
| `0x0151` | `AZOS_FLT_HM_LOG_READ_AGE` | ADVISORY | azos_log_read asked for an event older than the events held. Detail: age asked for. | none |  | azos_hm.c azos_log_read() | - | HLR-AZOS-013 HLR-AZOS-055 | imported |
| `0x0158` | `AZOS_FLT_IDENT_PARAM` | ADVISORY | azos_ident called without an output. Detail: 0. | none |  | azos_integrity.c azos_ident() | - | HLR-AZOS-050 HLR-AZOS-055 | imported |
| `0x0159` | `AZOS_FLT_CBIT_RESULT_PARAM` | ADVISORY | azos_cbit_result called without an output or for a test that does not exist. Detail: test number. | none |  | azos_cbit.c azos_cbit_result() | - | HLR-AZOS-044 HLR-AZOS-055 | imported |
| `0x015A` | `AZOS_FLT_CBIT_INJECT_PARAM` | ADVISORY | azos_cbit_cpu_inject called for a processor check that does not exist. Detail: check number. | none |  | azos_cbit.c azos_cbit_cpu_inject() | - | HLR-AZOS-041 HLR-AZOS-055 | imported |

### faults/vision.ini

Header `apps/vision/include/vis_faults.h`; Fault log of the vision computer's AZOS instance (its own unit, not a lane): codes 1-31, written to the AZOS fault log as 0x2000 + code (application range); one bit each in the application's record of the faults detected and not yet gone (vis_app.h); 13 codes.

| Code | Name | Severity | Text | Crew alert | Maintenance | Detection | Response | HLR | Status |
|---|---|---|---|---|---|---|---|---|---|
| `1` | `VIS_FLT_CALIB` | CAUTION | Camera calibration not read or not accepted Detail: 0: the left camera's calibration memory failed its check; 1: the right one's; 2: the calibrations were read but do not give a rectification (vis_rect_init). | none: the report never has the alignment bit, so the lanes take the vision computer as failed (VISION FAIL) | VIS CALIBRATION | vis_app.c sense_init(), at every start of partition SENSE | No picture is worked on until the partition is started again | HLR-VIS-010 | assumed |
| `2` | `VIS_FLT_CAM_LOST` | CAUTION | Camera sends no picture Detail: Camera: 0 left, 1 right. | none: the report's camera bit is clear (VISION FAIL in the lanes) | VIS CAMERA LOST | vis_app.c cams_read(): no new picture for VIS_CAM_TIMEOUT_US | The report's camera and valid bits are clear while it lasts | HLR-VIS-011 | assumed |
| `3` | `VIS_FLT_CAM_FROZEN` | CAUTION | Camera picture frozen Detail: Camera: 0 left, 1 right. | none: the report's camera bit is clear (VISION FAIL in the lanes) | VIS CAMERA FROZEN | vis_mon.c vis_pic_check(): the sampled pixels have the same signature as the camera's last picture; persistence VIS_CHK_BAD_N pictures (vis_app.c picture_done()) | The picture is not worked on; the camera bit is clear until VIS_CHK_GOOD_N good pictures | HLR-VIS-011 HLR-VIS-013 | assumed |
| `4` | `VIS_FLT_CAM_FLAT` | CAUTION | Camera picture without contrast Detail: Camera: 0 left, 1 right. | none: the report's camera bit is clear (VISION FAIL in the lanes) | VIS CAMERA NO CONTRAST | vis_mon.c vis_pic_check(): spread of the sampled grey levels below VIS_FLAT_DN (a blinded or fouled lens, or too little light); persistence VIS_CHK_BAD_N pictures | The picture is not worked on; the camera bit is clear until VIS_CHK_GOOD_N good pictures | HLR-VIS-011 HLR-VIS-013 | assumed |
| `5` | `VIS_FLT_CAM_PAIR` | CAUTION | Pictures of the two cameras are not of one exposure Detail: Frame counter of the right picture less that of the left one. | none | VIS CAMERA PAIR | vis_app.c cams_read(): both cameras gave a new picture with different frame counters | The pair is not worked on (counted as dropped); a lasting fault ends in VIS_FLT_PACE | HLR-VIS-011 | assumed |
| `6` | `VIS_FLT_ALIGN` | CAUTION | Camera pair out of alignment Detail: Patches matched best in another row \* 256 + patches tested. | none: the report's alignment bit is clear (VISION FAIL in the lanes) | VIS CAMERA ALIGNMENT | vis_mon.c vis_align_bad(): more than half of at least VIS_AL_MIN_TESTED textured patches match clearly better VIS_AL_TOL rows or more up or down; persistence VIS_CHK_BAD_N pictures | The pictures are not worked on; the alignment bit is clear until VIS_CHK_GOOD_N good pairs | HLR-VIS-012 HLR-VIS-013 | assumed |
| `7` | `VIS_FLT_NAV_SOURCE` | ADVISORY | Navigation source without attitude, position or height Detail: Source: 0 installation 1, 1 installation 2. | none | VIS NAV SOURCE | vis_app.c nav_read_all(): the source's validity bits lack HAL_VIS_NAV_ATT, _POS or _HGT | The other source is used alone while it lasts | HLR-VIS-004 | assumed |
| `8` | `VIS_FLT_NAV_DISAGREE` | CAUTION | Navigation sources disagree Detail: vis_nav_why_t: 2 roll or pitch, 3 heading, 4 position, 5 height. | none: the report's navigation bit is clear (VISION FAIL in the lanes) | VIS NAV DISAGREE | vis_app.c vis_nav_choose() on the newest reading: tolerances VIS_NAV_ATT_TOL_RAD, VIS_NAV_HDG_TOL_RAD, VIS_NAV_POS_TOL_M, VIS_NAV_HGT_TOL_M and VIS_NAV_HGT_TOL_REL | Neither source is used: pictures are matched but nothing goes into the map | HLR-VIS-004 | assumed |
| `9` | `VIS_FLT_NAV_LOST` | CAUTION | No navigation for a picture's exposure Detail: vis_nav_why_t: 1 no source usable, 2 to 5 the sources disagree, 6 no reading brackets the exposure. | none: the report's navigation bit is clear (VISION FAIL in the lanes) | VIS NAV LOST | vis_app.c start_pair(): the navigation history gives no usable fix at the exposure | The picture is matched (the camera checks run) but nothing goes into the map | HLR-VIS-003 HLR-VIS-004 | assumed |
| `10` | `VIS_FLT_PORT` | CAUTION | Partition port service failed Detail: azos_status_t of the service. | none | VIS PORT | vis_app.c: azos_sampling_write or azos_sampling_read returned an error other than "no message yet" or "stale" | The report carries no fresh obstacles (VIS_FLT_PACE follows) | HLR-VIS-005 | assumed |
| `11` | `VIS_FLT_PACE` | CAUTION | Obstacle list not recent Detail: Age of the obstacle list, ms (saturated at 65535; 65535 also when there is none). | none: the report's pace bit is clear (VISION FAIL in the lanes) | VIS PACE | vis_app.c vis_report_build(): the port message is stale or the exposure of its pictures is more than VIS_PACE_MAX_US old | The report says so; the obstacles it carries are the last ones, with their age | HLR-VIS-043 | assumed |
| `12` | `VIS_FLT_LINK` | CAUTION | Link to a lane did not take the report Detail: Lane: 0 A, 1 B, 2 C. | none: the lane sees no new report (VISION FAIL in that lane) | VIS LINK | vis_app.c report_send(): hal_vis_ops_t link_send returned an error | The next report is sent as usual | HLR-VIS-042 | assumed |
| `13` | `VIS_FLT_ENCODE` | CAUTION | Report could not be serialised Detail: Obstacle count of the report. | none: the lanes see no new report (VISION FAIL) | VIS REPORT ENCODE | vis_app.c report_send(): vis_icd_encode returned 0 | Nothing is sent this time | HLR-VIS-040 | assumed |

<!-- END GENERATED: fault-tables -->
