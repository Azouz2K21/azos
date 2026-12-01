# Software Configuration Index (SCI)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCI | Draft B (release 1.1.0) | Demonstration project. |

## 1 Identification

| Item | Value |
|---|---|
| Software | AZOS kernel `1.0.0` (`AZOS_VERSION`, unchanged since release 1.0.0), flight control software `AZOS-FCS 1.1.0` (`FCS_VERSION`) |
| Baseline | release 1.1.0: annotated tag `v1.1.0` on `main`, the merge of `release/1.1.0` (from `develop`). Previous baseline: tag `v1.0.0`. |
| Full file list with content hashes | `git ls-files -s` at the baseline commit |

## 2 Configuration items

### 2.1 Airborne software

| Item | Path | Files |
|---|---|---|
| Kernel interface | `kernel/include/azos/azos.h`, `azos_limits.h` | 2 |
| Kernel implementation | `kernel/src/azos_core.c`, `azos_hm.c`, `azos_integrity.c`, `azos_partition.c`, `azos_ports.c`, `azos_internal.h` | 6 |
| Host processor port | `ports/host/azos_port_host.c`, `azos_port_host.h` | 2 |
| HAL interface | `hal/include/hal.h` | 1 |
| SITL HAL | `hal/sitl/hal_sitl.c`, `hal_sitl.h`, `hal_sitl_bus.c`, `hal_sitl_bus.h` | 4 |
| Avionics bus drivers | `hal/drivers/a429.c`, `a429.h`, `bus_icd.c`, `bus_icd.h`, `bus_params.h`, `can.c`, `can.h`, `crc.c`, `crc.h`, `e2e.c`, `e2e.h`, `hdlc.c`, `hdlc.h`, `i2c.c`, `i2c.h`, `spi.c`, `spi.h` | 17 |
| Flight software headers | `apps/fcs/include/fcs_internal.h`, `fcs_lane.h`, `fcs_types.h`, `fcs_util.h` | 4 |
| Flight software | `apps/fcs/src/fcs_bit.c`, `fcs_control.c`, `fcs_engine.c`, `fcs_guidance.c`, `fcs_health.c`, `fcs_io.c`, `fcs_lane.c`, `fcs_maint.c`, `fcs_modes.c`, `fcs_nav.c`, `fcs_p0_io.c`, `fcs_util.c`, `fcs_vote.c` | 13 |
| Control-law implementations | `apps/fcs/lanes/claw_a.c`, `claw_b.c`, `claw_c.c` | 3 |

The airborne software has no parameter data items; its configuration (partitions, schedule,
ports, health-monitor rules) is compiled in from `apps/fcs/src/fcs_lane.c`, and its CRC-32 is
reported by the maintenance `params` command.

### 2.2 Build and verification items

| Item | Path |
|---|---|
| Build procedure | `Makefile` (targets `all`, `test`, `unit`, `scenarios`, `sitl`, `coverage`, `trace`, `clean`) |
| Continuous integration | `.github/workflows/ci.yml` |
| Unit test framework | `tests/ut.c`, `tests/ut.h` |
| Unit tests | `tests/unit/main.c`, `tests/unit/test_azos.c`, `tests/unit/test_buses.c`, `tests/unit/test_fcs.c` |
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
| `sim/` | helicopter model (`heli.c`), simulation backplane with the three lanes, fault injection and NVM (`world.c`), WebSocket server (`server.c`), real-time simulator `azos_sitl` (`sitl_main.c`) |
| `tests/scenarios/` | closed-loop scenario tests, run by `make test` |
| `groundstation/` | browser ground station (test equipment); `groundstation/vendor/` holds three.js under its MIT licence |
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
| Python | 3.9.6 | 3.9.6 (Windows job), 3.12.3 (Linux job), for the trace check |
| git | 2.33.0 | `actions/checkout@v4`; git 2.43 under WSL for the clean export |
| gcov / gcovr | gcov 13.3 on Ubuntu 24.04 (WSL) for the coverage in SVCP.md section 4; gcovr not installed | not used |
| Doxygen | not installed for this revision | not used |

Compiler options are those of the `Makefile` (`STD`, `DEFS`, `OPT`, `WARN_AIR`, `WARN_SIM`).
