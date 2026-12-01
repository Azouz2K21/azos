# Software Verification Cases and Procedures (SVCP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SVCP | Draft B (release 1.1.0) | Demonstration project. Not reviewed by a certification authority. |

This document says how to run each verification activity of [SVP.md](SVP.md) and where its
results go. All commands run from the repository root in a POSIX shell (on Windows, Git Bash
with MinGW-w64 gcc and GNU make).

## 1 Test cases

A test case is one C function in `tests/` with a `@verifies` comment directly above it, listed
in its suite's case table with a readable name:

```c
/* @verifies LLR-AZOS-SCH-011 LLR-AZOS-SCH-012 HLR-AZOS-003 */
static void process_enable_rules(void)
...
static const ut_case_t cases[] = { ..., { "process enable rules", process_enable_rules }, ... };
```

| Suite | File | Content |
|---|---|---|
| AZOS kernel | `tests/unit/test_azos.c` | configuration check, scheduling, time base, frame overrun and the real-time frame deadline, partitions, ports, health monitor, event log, watchdog, slack, statistics, integrity services; uses a test port with a settable clock and tick age |
| AZOS OS services | `tests/unit/test_azos_os.c` | 33 cases for kernel 1.1.0: project types and byte order; module schedules (configuration checks, change at a major frame, warm starts, status); memory regions, MPU switching, buffer checks in the port services and memory faults; stacks; partition time; identification; the fault log (record fields from `AZOS_FAULT`, CRC-16, encoding, logging only on activation, clearing and authority, overflow, full active table, catalogue and unknown codes, health-monitor routing, NVM copy across a restart, damaged records and header, write failures, flush and erase); CBIT, each test shown to detect an injected fault (stuck RAM bit, changed code byte, changed configuration table, forced processor-check failure, stalled and fast reference clock, late watchdog, stack over budget, damaged guard words, a trap); and the host port services, including its clocks (a wait costs no processor time, busy work counts in full, the processor time does not run faster than real time, the execution clock reads the processor time at each release start and otherwise once per 100 us) and the kernel on the host port (a 20 ms wait is no budget overrun, 3 ms of processor time is and measures within AZOS_PORT_HOST_EXEC_ERR_US of 3 ms, a 60 ms wait in real time misses the frame deadline). Uses a test port with every optional service and fault injection |
| Flight control software | `tests/unit/test_fcs.c` | utilities, voting, and back-to-back runs of the three control-law implementations in every law, on the ground, with rigging, limits and transitions |
| Scenarios | `tests/scenarios/test_scenarios.c` | 24 closed-loop cases that fly the three lanes against the simulator in `sim/`: power-up, engine start (phase order, run-up torque and overspeed), rotor governing (single-engine run-up, hover band), take-off, hover, wind, cruise, HOVER from cruise, lane hardover, halt and power cycle, sensor faults, CCDL babble, engine failures, blow-out and automatic relight, hot and hung starts, autorotation entry, master warning and caution, maintenance, a corrupted health partition, IBIT and the fault log |

The inputs, expected results and pass criteria of each case are the `UT_ASSERT`, `UT_EQ` and
`UT_NEAR` checks in its body; the comment above the case and the requirement it names are the
case's description. [trace-matrix.md](trace-matrix.md) lists the cases against the
requirements.

## 2 Procedures

### 2.1 Build

```sh
make clean
make -j4 all                 # unit tests, scenario tests and the simulator
```

Pass: exit status 0. Any compiler warning in airborne code fails the build (`-Werror`).
Output: `build/obj/` (objects and dependency files), `build/unit_tests[.exe]`.

### 2.2 Requirements-based tests

```sh
set -o pipefail; mkdir -p build
make test 2>&1 | tee build/test-log.txt
```

Each case prints `ok` or `FAIL`; a failing check prints the file, line, expression and the
values. The run ends with `N cases, M failed` and the executable exits with the number of
failed cases (at most 100), which makes `make` fail. Pass: `0 failed` and exit status 0.

The scenario cases run in parallel (`tools/run_scenarios.py`, called by `make scenarios`): each
case runs alone in its own process (`scenario_tests --case NAME`), longest first, so a case
cannot depend on another. The runner prints one `ok`/`FAIL` line per case with its run time,
then the whole output of each failed case, and ends with `N cases, M failed`; its exit status
is 1 when any case fails. `make scenarios-serial` runs all cases in one process, as before.

### 2.3 Trace check

```sh
make params-check                            # databases: generated files in step, ranges, codes
make trace                                   # python3 tools/trace.py --check
python3 tools/trace.py --sdd --matrix        # regenerate the SDD and the trace matrix
git diff --stat docs/do178c                  # generated files must be committed if changed
```

Pass: `Trace check passed`. The summary gives the requirement counts and coverage of the trace;
LLRs without a test and LLRs without "shall" are listed as warnings for review.

### 2.4 Structural coverage

```sh
make coverage                # clean, rebuild with -O0 --coverage, run the tests (scenarios serial)
mkdir -p coverage
gcovr -r . --filter 'kernel/' --filter 'ports/' --filter 'hal/' --filter 'apps/' \
      --html-details coverage/index.html build/obj
```

Coverage data (`*.gcno`, `*.gcda`) are written next to the objects in `build/obj/`. The report
in `coverage/` is not under version control; for a baseline it is archived with the CI logs.
Each line or branch not covered is analysed and resolved as SVP.md section 4 says. This
procedure has not yet been run for a baseline.

### 2.5 Design documentation (no verification credit)

```sh
doxygen Doxyfile             # HTML in docs/doxygen/
```

### 2.6 Reviews

Reviews use the checklists of SVP.md section 2. The record of a review is a Markdown file in
`docs/do178c/records/` (to be created) naming the items and their commit, the reviewer, the
findings and their closure, or the review comments of the pull request that carried the change.

## 3 Results

| Result | Where |
|---|---|
| Build and test logs | GitHub Actions log of the commit (Ubuntu and Windows); local runs in `build/test-log.txt` |
| Trace check | console output of `make trace`; `docs/do178c/trace-matrix.md` and `SDD-LLR.md` at the commit |
| Coverage | `coverage/` (archived with the baseline) |
| Reviews and analyses | `docs/do178c/records/` or the pull request |

## 4 Results observed for this revision

Branch `feature/os-features` (kernel 1.1.0), on 2026-12-01, on Windows 11 with gcc 11.2.0, GNU
Make 4.3 and Python 3.9.6 (not yet on Ubuntu, not from a clean `git archive`):

- Build of `all` with the airborne warning set: no warnings.
- Unit tests: 69 cases (23 kernel, 30 OS services, 16 flight control software), 0 failed.
  Scenario tests: 33 cases, 0 failed.
- Trace check: passed; 112 HLRs, 502 LLRs; every LLR traces to an HLR and every HLR has an LLR;
  279 of 502 LLRs (55.6 %) and 101 of 112 HLRs (directly or through an LLR) are named by a
  test, including every kernel and port LLR.
- Structural coverage: not measured for this branch.
- The ground station OS tab was checked against `azos_sitl` in headless Microsoft Edge (all
  three lanes running, then an injected trap and processor-check failure shown in the NVM fault
  log after the lane resets).

Release 1.1.0, on 2026-11-30, on Windows 11 with gcc 11.2.0, GNU Make 4.3 and Python 3.9.6, and
on Ubuntu 24.04 (WSL) with gcc 13.3, from a clean `git archive` of `release/1.1.0`:

- `make test`: 37 unit cases (23 kernel, 14 flight control software) and 24 scenario cases,
  0 failed, on both hosts.
- `make trace`: passed with no warnings; 86 HLRs, 358 LLRs; every LLR traces to an HLR and every
  HLR has an LLR; 127 of 358 LLRs (35.5 %) and 74 of 86 HLRs (directly or through an LLR) are
  named by a test.
- `make coverage` on Ubuntu, unit and scenario tests together, measured with gcov (gcovr was
  not installed): statements 91.0 % (3051 of 3353), branches taken 77.1 % (1839 of 2386) over
  the airborne files. Lowest: `fcs_maint.c` (63.5 % of statements), `azos_port_host.c` (80.0 %),
  `fcs_guidance.c` (80.5 %), `fcs_modes.c` (85.6 %). MC/DC is not measured. No credit is taken:
  the tools are not qualified, the scenario tests exercise code beyond the requirements they
  name, and the gaps have not been analysed.
- Reviews: not done.
- Release 1.0.0, for comparison: 19 scenario cases, 82 HLRs, 342 LLRs, statements 90.5 %,
  branches 75.8 %.
