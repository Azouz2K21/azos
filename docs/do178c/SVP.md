# Software Verification Plan (SVP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SVP | Draft B (`develop`, 2026-12-01) | Demonstration project. Not reviewed by a certification authority. Coverage and independence objectives planned, not achieved. |

## 1 Scope and approach

Verification covers the airborne software (`kernel/`, `ports/`, `hal/`, `apps/`). It combines
reviews, analyses and requirements-based tests. Tests are written from the requirements, never
from the code structure; structural coverage then shows how much of the code those tests
exercised, and any gap is resolved by adding a requirement, adding a test, or removing code.

## 2 Verification activities

| Activity | Applies to | Method | Output |
|---|---|---|---|
| HLR review | SRS-HLR.md | checklist: accurate, consistent with the system description, verifiable, conforms to SRS-standards, traceable to the FHA | review record |
| LLR review | `@llr` blocks, SDD-LLR.md | checklist: complete with respect to the parent HLRs, verifiable, conforms to SDS-standards, no unintended function | review record |
| Code review | `*.c`, `*.h` | checklist: implements its LLRs and nothing else, conforms to SCS.md, no dead code | review record |
| Trace analysis | all trace tags | `python3 tools/trace.py --check`, then a manual review of the matrix | console log, trace-matrix.md |
| Parameter and fault catalogue check | `params/*.ini`, `faults/*.ini` and the files generated from them | `make params-check`: generated files in step, values in range, names and codes unique, fault codes used in code present in the catalogue; the unit test `tests/unit/test_params.c` compares every compiled value and code with the database; review of each entry's unit, range and source (status `reviewed`) | console log, test log, review record |
| Unit and software integration tests | kernel, HAL, FCS functions | requirements-based test cases in `tests/unit/` | test log |
| Closed-loop scenario tests | the complete lane software | test cases in `tests/scenarios/` that fly the three-lane software against the aircraft and engine model in `sim/` | test log |
| Back-to-back tests | the three control laws | same inputs to implementations A, B and C, outputs compared (`tests/unit/test_fcs.c`) | test log |
| Simulator model tests | the models of `sim/` (verification environment) | unit and scenario cases without a requirement tag that check the models of the sensors, actuators and MCE, drive train, terrain, CIGI link and game controller against their references (SVCP.md section 1) | test log |
| Code standard check | airborne code and simulator | `make rules` (`tools/check_rules.py`): rules TYPES, MAGIC and FAULT of SCS.md, with reviewed waivers | console log |
| Structural coverage analysis | airborne code | `make coverage` (gcov), report with gcovr | coverage report and analysis of gaps |
| Data and control coupling analysis | interfaces between components and partitions | review of the port table, HAL operations and call structure against the tests | analysis record |
| Timing and resource analysis | processes and partitions | budgets of `fcs_lane.c` (`LNP_BUDGET_*_US` of `params/fcs_lane.ini`, `FMS_BUDGET_US`), AZOS execution statistics (HLR-AZOS-017) on target hardware | analysis record |

`tests/scenarios/` and `sim/` are built and run by `make test`. The simulator is a
verification tool: it is not qualified, so a scenario result is evidence about the software
only as far as the aircraft and hardware models are representative.

## 3 Requirements-based testing

Each test case is a C function in `tests/` preceded by a comment naming what it verifies:

```c
/* @verifies LLR-AZOS-TIM-002 HLR-AZOS-007 */
static void frame_overrun_detected(void)
```

The tag may name LLRs and HLRs. A test that verifies an HLR directly (rather than only through
its LLRs) names the HLR. Test cases cover, for each requirement:

- **Normal range:** representative values, each equivalence class, boundary values, and each
  state transition named in the requirement.
- **Robustness:** invalid inputs (NULL pointers, out-of-range indexes and sizes, NaN and
  infinite values for real inputs), stale or corrupt messages, failures injected through the
  SITL HAL (`hal/sitl/hal_sitl.h` register block), and timing faults (budget and frame
  overruns).

Unit tests use the small framework in `tests/ut.h` and `tests/ut.c`. Each case prints `ok` or
`FAIL` with the failing check, and the test executable exits with the number of failed cases,
so a failure stops `make test` and CI.

Scenario tests run the three lanes in one process against the simulator (one process per case
when `make test` runs them in parallel with `tools/run_scenarios.py`), inject failures
(sensor, lane, CCDL, engine, hydraulic) and check the closed-loop response against the HLRs
(for example: a single lane failure causes no transient beyond a stated limit; an engine
failure in the hover leads to OEI and the ENG FAIL warning).

## 4 Structural coverage

| DAL | Coverage required by DO-178C | Planned means |
|:-:|---|---|
| A | statement, decision and MC/DC; plus analysis of object code not traceable to source | statement and branch coverage with gcov; MC/DC by analysis or by a tool that measures it (none selected) |
| B | statement and decision | gcov statement and branch coverage |
| C | statement | gcov |
| D | none | none |

Coverage is measured with the requirements-based tests only. `make coverage` rebuilds with
`-O0 --coverage` and runs the tests; the gcovr report is written under `coverage/` (not under
version control). gcov branch coverage is not the same as decision coverage and gives no MC/DC;
the difference has to be closed by analysis. Coverage has been measured for release 1.1.0 and
for `develop` on 2026-12-01 ([SVCP.md](SVCP.md) section 4) with the scenario tests included,
which exercise code beyond the requirements they name; **the gaps have not been analysed and no
coverage credit is claimed.**

## 5 Independence

DO-178C asks for verification independence on several objectives at levels A and B (for
example review of requirements and code, and coverage analysis). AZOS is written and verified
by one person, so **independence is not achieved**. In a real project, reviews and coverage
analysis of level A and B items would be done by someone who did not write the item, and the
review record would name the reviewer.

## 6 Tools used in verification

`tools/trace.py`, `tools/check_rules.py`, `tools/run_scenarios.py`, the simulator, gcov and
gcovr are verification tools. None is qualified (see PSAC.md section 7). The trace tool's results are therefore checked by a manual review of the trace
matrix, and no coverage credit is taken.

## 7 Regression and re-verification

CI (`.github/workflows/ci.yml`) builds everything, then checks the parameter and fault catalogue
databases and runs the unit tests, the scenario cases, the trace check, the coding-rule ratchet
and the glossary check side by side (`tools/ci_tests.sh`: the same commands as `make
params-check`, `make test`, `make trace` and `make rules`, each run to its end) on
Windows (gcc 11.2) and on a clean export under Ubuntu (WSL, gcc 13.3) on every push to `main` or
`develop` and on every pull request from the repository, using the self-hosted runner on the
developer's PC. After a change, the affected
requirements, design and code are reviewed again, and all tests are rerun.

## 8 Procedures and records

How to run each activity and where its results go is in [SVCP.md](SVCP.md). Review records,
test logs and coverage reports are verification results (DO-178C 11.14); for this project they
are the CI logs and the records listed in SVCP.md.
