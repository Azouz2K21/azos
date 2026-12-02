# Software Configuration Index (SCI)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCI | Draft C (`develop`, 2026-12-01) | Demonstration project. |

## 1 Identification

| Item | Value |
|---|---|
| Software | AZOS kernel `1.1.0` (`AZOS_VERSION`; `1.0.0` in release 1.1.0), configuration format 2 (`AZOS_CONFIG_FORMAT`), flight control software `AZOS-FCS 1.1.0` (`FCS_VERSION`) |
| Baseline | release 1.1.0: annotated tag `v1.1.0` on `main`, the merge of `release/1.1.0` (from `develop`). Previous baseline: tag `v1.0.0`. This index describes `develop` after release 1.1.0 (pull requests #20 to #57, section 2.7), which is not yet a baseline. |
| Full file list with content hashes | `git ls-files -s` at the baseline commit |

## 2 Configuration items

### 2.1 Airborne software

| Item | Path | Files |
|---|---|---|
| Kernel interface | `kernel/include/azos/azos.h`, `azos_types.h` (project types), `azos_files.h` (file table); generated: `azos_limits.h`, `azos_cbit_params.h`, `azos_fault_params.h`, `azos_faults.h` (fault catalogue) | 7 |
| Kernel implementation | `kernel/src/azos_core.c`, `azos_hm.c`, `azos_integrity.c`, `azos_partition.c`, `azos_ports.c`, `azos_schedule.c`, `azos_memory.c`, `azos_faults.c`, `azos_cbit.c`, `azos_tables.c` (CRC table), `azos_internal.h` | 11 |
| Host processor port | `ports/host/azos_port_host.c`, `azos_port_host.h`, `azos_port_types.h`; generated: `azos_port_host_params.h` (host clock constants and frame deadline) | 4 |
| HAL interface | `hal/include/hal.h`; generated: `hal_params.h` | 2 |
| SITL HAL | `hal/sitl/hal_sitl.c`, `hal_sitl.h`, `hal_sitl_bus.c`, `hal_sitl_bus.h` | 4 |
| Avionics bus drivers | `hal/drivers/a429.c`, `a429.h`, `bus_icd.c`, `bus_icd.h`, `can.c`, `can.h`, `crc.c`, `crc.h`, `crc_tables.c`, `crc_tables.h`, `e2e.c`, `e2e.h`, `hdlc.c`, `hdlc.h`, `i2c.c`, `i2c.h`, `mce_icd.c`, `mce_icd.h`, `spi.c`, `spi.h`; generated: `bus_params.h`, `bus_faults.h` | 22 |
| Flight software headers | `apps/fcs/include/fcs_act.h`, `fcs_ccdl.h`, `fcs_cond.h`, `fcs_cue.h`, `fcs_drivetrain.h`, `fcs_dt_types.h`, `fcs_elec.h`, `fcs_fault_log.h`, `fcs_fms.h`, `fcs_internal.h`, `fcs_lane.h`, `fcs_power.h`, `fcs_ser.h`, `fcs_types.h`, `fcs_util.h`; generated: `fcs_faults.h` and the 19 `fcs_*_params.h` | 33 |
| Flight software | `apps/fcs/src/fcs_act.c`, `fcs_act_health.c`, `fcs_bit.c`, `fcs_ccdl.c`, `fcs_cond.c`, `fcs_control.c`, `fcs_cue.c`, `fcs_drivetrain.c`, `fcs_elec.c`, `fcs_engine.c`, `fcs_fms.c`, `fcs_guidance.c`, `fcs_health.c`, `fcs_io.c`, `fcs_lane.c`, `fcs_maint.c`, `fcs_modes.c`, `fcs_nav.c`, `fcs_power.c`, `fcs_p0_io.c`, `fcs_ser.c`, `fcs_util.c`, `fcs_vote.c` | 21 |
| Backup control unit (a software item of its own) | `apps/backup/bcu.c`, `bcu.h`, `bcu_link.c`, `bcu_link.h`; generated `bcu_params.h` (from `params/bcu.ini`), `bcu_faults.h` (from `faults/bcu.ini`) |
| Control-law implementations | `apps/fcs/lanes/claw_a.c`, `claw_b.c`, `claw_c.c` | 3 |

The airborne software has no parameter data items in the strict sense of DO-178C 11.22: its
configuration (partitions, schedule, ports, health-monitor rules) is compiled in from
`apps/fcs/src/fcs_lane.c`, and its CRC-32 is reported by the maintenance `params` command.

Its constants and fault codes are controlled as data in the spirit of a parameter data item: one
database, under configuration control like the code, from which the headers are generated
(HLR-AZOS-060, HLR-AZOS-061). The databases are the configuration items; the generated files
are listed so that a reviewer knows not to change them by hand.

| Item | Path |
|---|---|
| Parameter database | `params/*.ini`: `kernel.ini`, `kernel_cbit.ini`, `kernel_faults.ini`, `port_host.ini`, `hal.ini`, `hal_bus.ini` and the 19 `fcs_*.ini` (`fcs_act`, `fcs_bit`, `fcs_ccdl`, `fcs_claw`, `fcs_core`, `fcs_cue`, `fcs_drivetrain`, `fcs_elec`, `fcs_engine`, `fcs_envelope`, `fcs_filter`, `fcs_fms`, `fcs_guid`, `fcs_health`, `fcs_lane`, `fcs_maint`, `fcs_modes`, `fcs_nav`, `fcs_power`, `fcs_util`, `fcs_vote`) for the airborne software; the 18 `sim_*.ini` for the simulator; `bcu.ini` (backup control unit, generated into `apps/backup/bcu_params.h`) |
| Fault catalogue database | `faults/kernel.ini`, `faults/hal_bus.ini`, `faults/fcs.ini`, `faults/bcu.ini` |
| Generated from the parameter database | `kernel/include/azos/azos_limits.h`, `azos_cbit_params.h`, `azos_fault_params.h`, `ports/host/azos_port_host_params.h`, `hal/include/hal_params.h`, `hal/drivers/bus_params.h`, `apps/fcs/include/fcs_*_params.h`, `sim/*_params.h`, `sim/devices/dev_params.h`, `tests/unit/params_table.h`, the tables of `docs/design/parameters.md` |
| Generated from the fault catalogue database | `kernel/include/azos/azos_faults.h`, `hal/drivers/bus_faults.h`, `apps/fcs/include/fcs_faults.h`, `groundstation/js/fault_catalogue.js`, `tests/unit/faults_table.h`, the tables of `docs/design/fault-catalogue.md` |
| Generated from the source files | `groundstation/js/func_names.js` (CRC-16 and name of each function of the AZOS file table, for the fault records; `tools/gen_func_names.py`) |

### 2.2 Build and verification items

| Item | Path |
|---|---|
| Build procedure | `Makefile` (targets `all`, `test`, `unit`, `scenarios`, `scenarios-serial`, `scenarios-long`, `sitl`, `coverage`, `trace`, `rules`, `glossary`, `params`, `params-check`, `nosdl`, `clean`) |
| Data item tools | `tools/azos_db.py` (shared), `tools/gen_params.py`, `tools/gen_faults.py`, `tools/gen_func_names.py` (generators and checks), `tools/import_params.py`, `tools/import_faults.py` (importers of hand-written headers), `tests/tools/test_data_tools.py` (their tests) |
| Code standard check | `tools/check_rules.py` and its ratchet `tools/rules_baseline.json` (SCS.md section 3) |
| Documentation generator | `tools/gen_glossary.py` (data dictionary of `docs/design/glossary.md`) |
| Continuous integration | `.github/workflows/ci.yml` |
| Unit test framework | `tests/ut.c`, `tests/ut.h` |
| Unit tests | `tests/unit/main.c`, `test_act.c`, `test_app.c`, `test_azos.c`, `test_azos_os.c`, `test_bcu.c`, `test_bit.c`, `test_buses.c`, `test_cigi.c` (with `cigi_golden.inc`, made by `tools/cigi_golden.py`), `test_cue.c`, `test_drivetrain.c`, `test_elec.c`, `test_fcs.c`, `test_fcs_faults.c`, `test_fms.c`, `test_gtiles.c`, `test_noise.c`, `test_pad.c`, `test_params.c`, `test_terrain.c`; generated tables `tests/unit/params_table.h`, `tests/unit/faults_table.h` |
| Scenario tests | `tests/scenarios/test_scenarios.c`, `test_act_scenarios.c`, `test_backup_scenarios.c`, `test_bus_faults.c`, `test_cue_scenarios.c`, `test_drivetrain_scn.c`, `test_elec_scenarios.c`, `test_missions.c`, `test_noise_scn.c`; run-time estimates `case_times.txt` |
| Trace tool | `tools/trace.py` |
| Scenario runner | `tools/run_scenarios.py` (parallel, one process per case) |
| Doxygen configuration | `Doxyfile` |
| Repository settings | `.gitignore`, `.gitattributes` (line endings), `LICENSE`, `README.md` |
| README pictures | `docs/images/*.png` (screenshots of the ground station; not verification data) |

### 2.3 Life cycle data

All in `docs/do178c/`: `README.md`, `FHA.md`, `PSAC.md`, `SDP.md`, `SVP.md`, `SCMP.md`,
`SQAP.md`, `SRS-standards.md`, `SDS-standards.md`, `SCS.md`, `SRS-HLR.md`, `SVCP.md`, `SCI.md`,
`SAS.md`, and the generated `SDD-LLR.md` and `trace-matrix.md`.

System safety assessment, in `docs/safety/`: `README.md`, `FHA.md`, `FTA.md`, `FMEA.md`,
`CCA.md`, `verification-matrix.md`, `options-dissimilar-lanes.md` (illustrative, not reviewed by
an authority; input to the software FHA, not DO-178C data).

### 2.4 Verification environment and tools in the baseline (not airborne)

| Item | Contents |
|---|---|
| `sim/` | helicopter model (`heli.c`), sensor models and their errors (`sensors.c`, `noise.c`), actuators and their motor control electronics (`actuator.c`, `mce.c`), engines, drive train and fuel (`drivetrain.c`), terrain and the start location kept in `geo_origin.cfg` (`terrain.c`, `geo_start.c`), simulation backplane with the three lanes, weather, fault injection and NVM (`world.c`), scenarios and missions (`scenario.c`, `mission.c`), text commands (`commands.c`), WebSocket server (`server.c`), OS and BIT view messages (`os_json.c`, `bit_json.c`), image-generator link over CIGI 3.3 (`cigi.c`, `ig_host.c`, `ig_geo.c`), game controller input and feedback (`pad_*.c`), Google 3D Tiles request counter shared with the IG (`gtiles.c`), AZOS app host: app windows, the Unreal IG process, app settings and the instance file (`app_host.c`, `app_tables.c`), real-time simulator `azos_sitl` (`sitl_main.c`); constants in the generated `sim/*_params.h` |
| `sim/devices/` | avionics bus device models, fault injection and bus monitor (`buses.c`, `dev_a429.c`, `dev_can.c`, `dev_ccdl.c`, `dev_spi.c`, `dev_i2c.c`, `busmon.c`, `bus_types.h`, `buses.h`, `busmon.h`, generated `dev_params.h`) |
| `scenarios/` | scenario files (`*.scn`) loaded by the simulator and the scenario tests |
| `groundstation/` | browser ground station (test equipment; `js/os.js` is the OS tab, `js/bit.js` the BIT tab, `js/buses.js` the BUS tab, `js/actuators.js` the ACTUATORS tab, `js/world/` the scenery; `launcher.html` and `telemetry.html` with `js/launcher.js`, `js/telemetry.js` and `js/app_window.js` are the AZOS app's launcher and telemetry windows); `groundstation/vendor/` holds three.js, 3DTilesRendererJS and the Draco decoder under their licences ([THIRD_PARTY.md](../../THIRD_PARTY.md)) |
| `ig/unreal/` | image generator in Unreal Engine, driven over CIGI 3.3 ([cigi-ig.md](../icd/cigi-ig.md)) |
| `assets/models/` | 3D helicopter model (`azos_heli.glb`, made by `tools/export_heli_glb.py`) |
| `tools/get_sdl3.sh` | fetches SDL3 (game controller) into `third_party/SDL3`, which is not under version control |
| `docs/icd/ground-station-protocol.md` | protocol between `azos_sitl` and the ground station |
| `docs/icd/avionics-buses.md` | interface control document of the avionics buses (every message between a lane and its sensors, actuators, engines, board devices and the other lanes) |
| `docs/icd/cigi-ig.md` | interface between the simulator and the image generator |
| `tools/mock_gs_server.py`, `tools/mock_cigi_ig.py` | stand-ins for `azos_sitl` and for the image generator when testing the other side |
| `tools/build_airports.py`, `tools/build_terrain.py` | build the airport list and the terrain grids from the sources of [THIRD_PARTY.md](../../THIRD_PARTY.md) |
| `tools/make_release.sh` | packs the Windows release zip of the simulator and the ground station |
| `run.bat`, `run.sh` | build and start the simulator |
| `tools/app/` | the AZOS app: Start-menu starter `azos_app.pyw`, `install.ps1` and `uninstall.ps1` of the Start-menu entry, the icon `azos.ico` and `make_icon.py` that draws it (and the ground station's favicons) |

### 2.5 Referenced but not in this baseline

| Item | Referenced by | Status |
|---|---|---|
| `apps/demo/` | `Makefile` (include path, `DEMO_SRC`) | not present |
| `hal/bench` (stand-alone bench HAL) and a target processor port | `hal/include/hal.h` comment | not present |

### 2.6 Changes from release 1.0.0

| Pull request | Change | Requirements |
|---|---|---|
| #12 | Engine control: twelve states (CRANK, LIGHTOFF, ACCEL, MOTOR, RELIGHT added), start aborts with a reason and dry motoring, automatic relight in flight | HLR-FCS-050, 051, 052, 055 and the CAS table changed; HLR-FCS-059 new |
| #13 | MASTER WARNING, MASTER CAUTION and aural alert decided by P2 and driven through the new HAL operation `annunc_write` | HLR-FCS-074, HLR-HAL-008 new |
| #14 | HOVER from any speed (deceleration, then position hold), hover phase in telemetry | HLR-FCS-048 new |
| #15 | Rotor speed governor: bumpless FLY entry, run-up reference ramp, rate damping | HLR-FCS-053 changed |
| #16 | Build: `sim/sitl_main.c` rebuilt when a header changes | none (build procedure) |
| #17 | README pictures | none |

### 2.7 Changes on `develop` since release 1.1.0 (not yet in a baseline)

152 HLRs were added (86 in release 1.1.0, 238 now). Pull requests #20 to #23 were merged
locally (merge commits named after their branches); the others on GitHub.

| Pull request | Change | New requirements |
|---|---|---|
| #20 | 40 Hz major frame of four 160 Hz minor frames | none (HLRs and LLRs of the schedule changed) |
| #21 | CCDL: replayed messages rejected, every cross-lane input monitored | none (changed) |
| #22 | CI on the self-hosted runner | none (plans) |
| #23, #32 | Ground station: flying with a game controller; tactile cues and the CONTROLLER tab | HLR-HAL-050, 051; HLR-FCS-190 to 197 |
| #24 | Scenarios, failures and weather; FADEC fixes | HLR-FCS-049 |
| #25, #28, #40 | Ground station: scenery, airports, terrain, imagery, Google 3D tiles and their budget, BIT tab | none (test equipment) |
| #26 | Coding rules TYPES, MAGIC and FAULT checked in CI (`tools/check_rules.py`) | none (standards) |
| #27 | Glossary, data dictionary and control-law design document | none (design notes) |
| #29 | Kernel 1.1.0: module schedules, memory regions and MPU hook, stack and partition-time monitoring, identification, project types, central fault log with NVM copy, continuous BIT, OS view | HLR-AZOS-030 to 032, 035 to 038, 040 to 048, 050, 052 to 059 |
| #30 | Engines, drive train and fuel: sensors, models, monitoring and crew alerts | HLR-FCS-150 to 168 |
| #31 | Avionics data buses: ARINC 429, CAN/ARINC 825, HDLC CCDL, SPI, I2C | HLR-HAL-020 to 039 |
| #33 | Actuators and motor control electronics | HLR-HAL-040, 041; HLR-FCS-170 to 185 |
| #34, #46 | Ground station: 3D view, model, sound and cockpit interior | none (test equipment) |
| #35 | Sensor noise models, input conditioning and navigation monitors | HLR-FCS-100 to 119 |
| #36 | Automatic missions: flight management, height above ground, turn coordination | HLR-FCS-120 to 135 |
| #37, #42, #44, #54 | Unreal Engine image generator over CIGI 3.3 | none (test equipment) |
| #38 | Scenario tests in parallel | none (verification procedure) |
| #39 | Parameter and fault catalogue databases | HLR-AZOS-060, 061 |
| #41, #53 | Hot-and-high rotor speed recovery; host timing on processor time with a real-time frame deadline and a stated error bound | HLR-AZOS-070 to 073; HLR-FCS-200 to 202 |
| #43 | Every signal over its bus, CAN-B, one MCE protocol, serialised CCDL, FMS equalisation | HLR-HAL-060 to 067; HLR-FCS-210 to 214 |
| #45, #52 | FCS fault record: the 8-field AZOS record from every FCS detection | HLR-FCS-215 |
| #47 to #51 | Coding rules to zero findings in the kernel, port, HAL, flight software and simulator | none (code standard) |
| #55 | Ground-station and simulator follow-ups: NVM fault log layout 3 with the site of each detection, function names of the fault records, one call site per drive-train detection, the geo origin kept across starts, the cockpit camera | none (HLR-FCS-062 and 214 text brought to layout 3 afterwards) |
| #56 | Ground-station cockpit view resting ahead with a glance at the panel (P, D-pad left); no default origin before the simulator's first status | none (test equipment) |
| #57 | Coding rule FAULT: the health monitor's `AZOS_HM_RAISE` counts as a fault report (one waiver fewer) | none (code standard) |

## 3 Executable object code

| Executable | Built from | Command |
|---|---|---|
| `build/unit_tests[.exe]` | airborne objects + tests | `make` or `make unit` |
| `build/azos_sitl[.exe]` | airborne objects + `sim/` | `make sitl` |
| `build/scenario_tests[.exe]` | airborne objects + `sim/` + `tests/scenarios/` | `make scenarios` |

There is no target executable. Build output is not under version control; it is rebuilt from
the baseline commit with the environment below.

## 4 Software life cycle environment (11.15)

| Tool | Version used for the results in SVCP.md section 4 | CI |
|---|---|---|
| Operating system | Windows 11 | self-hosted runner `azos-local` (runner 2.338.2) on the same PC: Windows 11 and Ubuntu 24.04 on WSL |
| C compiler | gcc 11.2.0 | gcc 11.2.0 (Windows job), gcc 13.3.0 (Linux job) |
| Build | GNU Make 4.3, Git Bash | the same; GNU Make 4.3 under WSL |
| Python | 3.9.6 | 3.9.6 (Windows job), 3.12.3 (Linux job), for the trace, rules, glossary and data item tools (standard library only) |
| git | 2.33.0 | `actions/checkout@v4`; git 2.43 under WSL for the clean export |
| gcov / gcovr | gcov 13.3 on Ubuntu 24.04 (WSL) for the coverage in SVCP.md section 4; gcovr not installed | not used |
| Doxygen | not installed for this revision | not used |

Compiler options are those of the `Makefile` (`STD`, `DEFS`, `OPT`, `WARN_AIR`, `WARN_SIM`).
