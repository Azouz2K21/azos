# Software Development Plan (SDP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SDP | Draft B (`develop`, 2026-12-01) | Demonstration project. Not reviewed by a certification authority. |

## 1 Scope

This plan covers the development of the AZOS airborne software: the kernel (`kernel/`), the
processor port (`ports/`), the HAL (`hal/`) and the flight control software (`apps/fcs/`). The
simulator (`sim/`) and the test code (`tests/`) are verification tools, not airborne software;
they are built with the same compiler but a relaxed warning set and are not subject to the code
standard.

## 2 Standards

| Activity | Standard |
|---|---|
| Requirements | [SRS-standards.md](SRS-standards.md) |
| Design | [SDS-standards.md](SDS-standards.md) |
| Code | [SCS.md](SCS.md) |

## 3 Development environment

| Item | Choice |
|---|---|
| Language | C99 (ISO/IEC 9899:1999), `-std=c99` |
| Compiler and linker | gcc 11.2.0 (MinGW, Windows) and gcc 13.3 (Ubuntu 24.04 on WSL), locally and in CI |
| Build | GNU make with the repository `Makefile` (needs a POSIX shell; on Windows Git Bash and MinGW-w64) |
| Tools | Python 3 (standard library only) for `tools/trace.py`, `tools/check_rules.py`, `tools/gen_glossary.py`, `tools/run_scenarios.py` and the data item tools `tools/gen_params.py`, `tools/gen_faults.py`, `tools/gen_func_names.py`, `tools/import_params.py`, `tools/import_faults.py`; gcov and gcovr for coverage; Doxygen for browsable documentation |
| Configuration management | git, hosted on GitHub; CI on GitHub Actions with a self-hosted runner on the developer's PC |
| Host platforms | Linux and Windows desktop; no target processor yet |

Exact tool versions used for a baseline are recorded in [SCI.md](SCI.md).

## 4 Processes

### 4.1 Requirements

HLRs are written in [SRS-HLR.md](SRS-HLR.md), one entry per requirement, allocated to a
component or partition and given the DAL of that component (from [FHA.md](FHA.md)). Each HLR
states one externally visible behaviour.

Output: SRS-HLR.md. Note: in this repository the HLRs were written after the code existed, by
reading the low-level requirements (see SAS.md). The plan for new work is requirements first.

### 4.2 Design

The architecture is fixed by the kernel model (`kernel/include/azos/azos.h`) and the lane
configuration (`apps/fcs/include/fcs_lane.h`, `apps/fcs/src/fcs_lane.c`): four partitions,
the schedule table, the port table and the health-monitor rules. The low-level requirements
are written in the Doxygen block of each function, with `@llr` tags, and each block names its
parent HLRs with one `@trace` tag. There is no separate design document to keep in step: the
LLR listing [SDD-LLR.md](SDD-LLR.md) is generated from the source.

Design rules that every change must keep:

- Processes run to completion in their partition's tick window and never block or wait.
- A partition touches only its own data structure (`p0` to `p3` of `fcs_lane_t`); data between
  partitions move only through AZOS sampling or queuing ports.
- All storage is static and sized at build time (`kernel/include/azos/azos_limits.h`).
- Devices are reached only through the HAL operations table (`hal/include/hal.h`).
- The three control-law implementations (`apps/fcs/lanes/claw_a.c`, `claw_b.c`, `claw_c.c`)
  implement the same control laws (HLR-FCS-047) in different forms; a change to the control law
  is made to all three and checked by the back-to-back tests in `tests/unit/test_fcs.c`.

### 4.3 Coding

Code follows [SCS.md](SCS.md). Airborne code is compiled with the airborne warning set of the
`Makefile` (`WARN_AIR`), which includes `-Werror`, so code with warnings does not build.

Constants and fault codes are not written in code: a new value is an entry of the parameter
database (`params/*.ini`) and a new fault code an entry of the fault catalogue database
(`faults/*.ini`), with unit, range and source; `make params` generates the headers, which are
committed with the database ([parameters.md](../design/parameters.md),
[fault-catalogue.md](../design/fault-catalogue.md), SCS rule 19).

### 4.4 Integration

All airborne objects are linked with the simulator library and the tests into host executables
(`build/unit_tests`, and when present `build/azos_sitl` and `build/scenario_tests`). There is
no target integration yet; when a target exists, a target port under `ports/` and a target HAL
under `hal/` will be added and the same tests rerun on it.

## 5 Transition criteria

| Transition | Criteria |
|---|---|
| Change ready for review (pull request opened) | builds with no warnings; `make test` passes; `python3 tools/trace.py --check`, `make rules` and `make params-check` pass; every new or changed function has `@llr` and `@trace`; new LLRs have a test or are listed as untested |
| Merge to `develop` | CI green on Ubuntu and Windows; review comments closed; SDD-LLR.md and trace-matrix.md regenerated and committed |
| Merge to `main` (baseline) | SVP activities for the baseline done; SCI.md and SAS.md updated; problem reports reviewed |

## 6 Additional considerations

- Requirements, design and code are produced by one developer. The independence required by
  DO-178C for level A and B verification objectives is therefore not available (see SVP.md).
- The repository has no deactivated code by design, but the trace and coverage analyses may
  find dead or unused code; such findings become problem reports (see SAS.md).
