# Software Configuration Index (SCI)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCI | Draft B (release 1.1.0) | Demonstration project. |

## 1 Identification

| Item | Value |
|---|---|
| Software | AZOS kernel `1.1.0` (`AZOS_VERSION`; `1.0.0` in release 1.1.0), configuration format 2 (`AZOS_CONFIG_FORMAT`), flight control software `AZOS-FCS 1.1.0` (`FCS_VERSION`) |
| Baseline | release 1.1.0: annotated tag `v1.1.0` on `main`, the merge of `release/1.1.0` (from `develop`). Previous baseline: tag `v1.0.0`. |
| Full file list with content hashes | `git ls-files -s` at the baseline commit |

## 2 Configuration items

### 2.1 Airborne software

| Item | Path | Files |
|---|---|---|
| Kernel interface | `kernel/include/azos/azos.h`, `azos_limits.h`, `azos_types.h` (project types), `azos_faults.h` (fault catalogue), `azos_files.h` (file table) | 5 |
| Kernel implementation | `kernel/src/azos_core.c`, `azos_hm.c`, `azos_integrity.c`, `azos_partition.c`, `azos_ports.c`, `azos_schedule.c`, `azos_memory.c`, `azos_faults.c`, `azos_cbit.c`, `azos_internal.h` | 10 |
| Host processor port | `ports/host/azos_port_host.c`, `azos_port_host.h`, `azos_port_host_params.h` (host clock constants and frame deadline), `azos_port_types.h` | 4 |
| HAL interface | `hal/include/hal.h` | 1 |
| SITL HAL | `hal/sitl/hal_sitl.c`, `hal_sitl.h`, `hal_sitl_bus.c`, `hal_sitl_bus.h` | 4 |
| Avionics bus drivers | `hal/drivers/a429.c`, `a429.h`, `bus_icd.c`, `bus_icd.h`, `bus_params.h`, `can.c`, `can.h`, `crc.c`, `crc.h`, `crc_tables.c`, `crc_tables.h`, `e2e.c`, `e2e.h`, `hdlc.c`, `hdlc.h`, `i2c.c`, `i2c.h`, `spi.c`, `spi.h` | 19 |
| Flight software headers | `apps/fcs/include/fcs_internal.h`, `fcs_lane.h`, `fcs_types.h`, `fcs_util.h` | 4 |
| Flight software | `apps/fcs/src/fcs_bit.c`, `fcs_control.c`, `fcs_engine.c`, `fcs_guidance.c`, `fcs_health.c`, `fcs_io.c`, `fcs_lane.c`, `fcs_maint.c`, `fcs_modes.c`, `fcs_nav.c`, `fcs_p0_io.c`, `fcs_util.c`, `fcs_vote.c` | 13 |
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
| Parameter database | `params/*.ini`: `kernel.ini`, `kernel_cbit.ini`, `kernel_faults.ini`, `hal.ini`, `hal_bus.ini`, `fcs_act.ini`, `fcs_cue.ini`, `fcs_drivetrain.ini`, `fcs_envelope.ini`, `fcs_filter.ini`, `fcs_fms.ini`, `fcs_guid.ini`, `fcs_nav.ini`, `fcs_ccdl.ini`, `fcs_maint.ini`, `port_host.ini` (airborne) and `sim_*.ini` (simulator) |
| Fault catalogue database | `faults/kernel.ini`, `faults/hal_bus.ini`, `faults/fcs.ini` |
| Generated from the parameter database | `kernel/include/azos/azos_limits.h`, `azos_cbit_params.h`, `azos_fault_params.h`, `ports/host/azos_port_host_params.h`, `hal/include/hal_params.h`, `hal/drivers/bus_params.h`, `apps/fcs/include/fcs_*_params.h`, `sim/*_params.h`, `sim/devices/dev_params.h`, `tests/unit/params_table.h`, the tables of `docs/design/parameters.md` |
| Generated from the fault catalogue database | `kernel/include/azos/azos_faults.h`, `hal/drivers/bus_faults.h`, `apps/fcs/include/fcs_faults.h`, `groundstation/js/fault_catalogue.js`, `tests/unit/faults_table.h`, the tables of `docs/design/fault-catalogue.md` |

### 2.2 Build and verification items

| Item | Path |
|---|---|
| Build procedure | `Makefile` (targets `all`, `test`, `unit`, `scenarios`, `scenarios-serial`, `sitl`, `coverage`, `trace`, `rules`, `glossary`, `params`, `params-check`, `clean`) |
| Data item tools | `tools/azos_db.py` (shared), `tools/gen_params.py`, `tools/gen_faults.py` (generators and checks), `tools/import_params.py`, `tools/import_faults.py` (importers of hand-written headers), `tests/tools/test_data_tools.py` (their tests) |
| Continuous integration | `.github/workflows/ci.yml` |
| Unit test framework | `tests/ut.c`, `tests/ut.h` |
| Unit tests | `tests/unit/main.c`, `tests/unit/test_act.c`, `tests/unit/test_azos.c`, `tests/unit/test_azos_os.c`, `tests/unit/test_bit.c`, `tests/unit/test_buses.c`, `tests/unit/test_cigi.c`, `tests/unit/test_cue.c`, `tests/unit/test_drivetrain.c`, `tests/unit/test_fcs.c`, `tests/unit/test_fms.c`, `tests/unit/test_gtiles.c`, `tests/unit/test_noise.c`, `tests/unit/test_pad.c`, `tests/unit/test_params.c`, `tests/unit/test_terrain.c`; generated tables `tests/unit/params_table.h`, `tests/unit/faults_table.h` |
| Trace tool | `tools/trace.py` |
| Doxygen configuration | `Doxyfile` |
| Repository settings | `.gitignore`, `.gitattributes` (line endings), `LICENSE`, `README.md` |
| README pictures | `docs/images/*.png` (screenshots of the ground station; not verification data) |

### 2.3 Life cycle data

All in `docs/do178c/`: `README.md`, `FHA.md`, `PSAC.md`, `SDP.md`, `SVP.md`, `SCMP.md`,
`SQAP.md`, `SRS-standards.md`, `SDS-standards.md`, `SCS.md`, `SRS-HLR.md`, `SVCP.md`, `SCI.md`,
`SAS.md`, and the generated `SDD-LLR.md` and `trace-matrix.md`.

### 2.4 Verification environment and tools in the baseline (not airborne)

| Item | Contents |
|---|---|
| `sim/` | helicopter model (`heli.c`), simulation backplane with the three lanes, fault injection and NVM (`world.c`), text commands (`commands.c`, constants in `commands_params.h`), WebSocket server (`server.c`), OS view messages (`os_json.c`), BIT view messages (`bit_json.c`), Google 3D Tiles request counter shared with the IG (`gtiles.c`), real-time simulator `azos_sitl` (`sitl_main.c`) |
| `tests/scenarios/` | closed-loop scenario tests, run by `make test`; `case_times.txt` holds run-time estimates that order the parallel run |
| `tools/run_scenarios.py` | runs the scenario cases in parallel, one process per case (`make scenarios`) |
| `groundstation/` | browser ground station (test equipment; `js/os.js` is the OS tab, `js/bit.js` the BIT tab, `js/buses.js` the BUS tab); `groundstation/vendor/` holds three.js under its MIT licence |
| `sim/devices/` | avionics bus device models, fault injection and bus monitor (`buses.c`, `dev_a429.c`, `dev_can.c`, `dev_ccdl.c`, `dev_spi.c`, `dev_i2c.c`, `busmon.c`, `bus_types.h`, `dev_params.h`) |
| `docs/icd/ground-station-protocol.md` | protocol between `azos_sitl` and the ground station |
| `docs/icd/avionics-buses.md` | interface control document of the avionics buses (every message between a lane and its sensors, actuators, engines, board devices and the other lanes) |
| `tools/mock_gs_server.py` | stand-in for `azos_sitl` when testing the ground station |
| `run.bat`, `run.sh` | build and start the simulator |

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

### 2.7 Changes on `feature/os-features` (kernel 1.1.0, not yet in a baseline)

| Change | Requirements |
|---|---|
| Module schedules (ARINC 653 Part 2): up to four schedules with their own process, slack and window selection, changed at a major-frame boundary by an authorised partition | HLR-AZOS-030 to 032 new |
| Memory regions per partition, buffer checks in every port service, memory fault entry, MPU hook | HLR-AZOS-035 to 038 new |
| Stack monitoring per release; partition processor time; process minimum, maximum and average times | HLR-AZOS-040, 046 new |
| Identification (kernel version, configuration part number and format, configuration and image CRCs) | HLR-AZOS-050 new |
| Project types and byte-order helpers | HLR-AZOS-053, 054 new |
| Central fault log: 8-field records with CRC-16, active-fault table, overflow, NVM copy, fault catalogue and file table; health-monitor errors routed through it | HLR-AZOS-055 to 059 new |
| Continuous BIT in slack time: RAM (March C-), code and configuration CRC-32, processor known answers, timer cross-check, watchdog window, stacks and guard words, traps | HLR-AZOS-041 to 045, 047, 048 new |
| Host port models of the new processor services | HLR-AZOS-052 new |
| Lane configuration: CBIT on, module identity, fault authority for P2, kernel fault log in NVM at offset 6400 | LLR-FCS-LAN-403 changed |
| OS tab in the ground station, `os_config` message and `os` status block, `fault os` command | none (test equipment) |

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
