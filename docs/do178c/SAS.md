# Software Accomplishment Summary (SAS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SAS | Draft B (release 1.1.0) | Demonstration project. Template with the honest status of this repository; not a compliance statement. |

## 1 Summary

AZOS is a demonstration of how a DO-178C project is organised. **The software does not comply
with DO-178C and is not fit for flight.** The plans, standards, requirements, trace data and
tests exist and are consistent with each other as far as the trace tool can check, but none of
the life cycle data has been reviewed by a certification authority, no review with independence
has been carried out, no tool is qualified, structural coverage has been measured once without
analysis or credit, and the software has never run on target hardware.

## 2 Software identification

See [SCI.md](SCI.md): AZOS kernel `1.1.0`, AZOS-FCS `1.1.0`, release baseline `v1.1.0`
(annotated tag on `main`; kernel `1.0.0`). Previous baseline: `v1.0.0`. Kernel 1.1.0 (branch
`feature/os-features`, not yet in a baseline) adds module schedules, memory regions and an MPU
hook, stack and partition-time monitoring, identification, project types, a central fault log
with an NVM copy and continuous BIT (HLR-AZOS-030 to 059).

## 3 Software characteristics (measured 2026-12-01 on `feature/os-features`; release 1.1.0 in brackets)

| Characteristic | Value |
|---|---|
| Airborne source (lines, including comments) | kernel 5452 (1819), port 511 (129), HAL 618, flight software 6766 (6468) |
| Airborne functions | 317 (220), each with at least one LLR |
| High-level requirements | 112 (86) |
| Low-level requirements | 502 (358) |
| Test code (lines) | 3968 (1853) |
| Test cases | 69 unit test cases (37), 33 closed-loop scenario test cases (24) |
| Verification environment (lines) | simulator 5077 (3472) (`sim/`), plus the ground station |
| Parameters and fault codes | parameter database `params/` and fault catalogue database `faults/` (HLR-AZOS-060, 061; counts and review status in [parameters.md](../design/parameters.md) section 5 and [fault-catalogue.md](../design/fault-catalogue.md) section 4); the values are compiled in, so there is no parameter data item |
| Execution time, memory use, timing margins on target | not measured (no target) |

## 4 Status by process

| Process | DO-178C objectives (Annex A) | Status | Evidence |
|---|---|---|---|
| Planning | A-1 | Plans and standards drafted; not reviewed; no authority involvement | PSAC, SDP, SVP, SCMP, SQAP, standards |
| Requirements | A-2 (HLR) | 112 HLRs written. **Deviation:** written after the code, by reading the LLRs, so they describe what the code does rather than a system specification. Not reviewed (A-3 not done) | SRS-HLR.md |
| Design | A-2 (LLR, architecture) | 502 LLRs, one or more per function, all traced. Not reviewed (A-4 not done). Derived requirements not identified | `@llr` blocks, SDD-LLR.md |
| Coding and integration | A-2 | Code builds with the airborne warning set and `-Werror` on Ubuntu (gcc 13.3) and Windows (gcc 11.2). Code standard checked by script only (A-5 partly) | SVCP.md section 4, SCS.md |
| Testing | A-6, A-7 | 69 unit and 33 closed-loop scenario test cases pass. 279 of 502 LLRs (55.6 %) and 101 of 112 HLRs (directly or through an LLR) are named by a test; every kernel and port LLR is named by a test. The scenarios run against an unqualified simulator. No target testing | SVCP.md section 4, trace-matrix.md |
| Structural coverage | A-7 | Measured with gcov on Ubuntu for release 1.1.0: statements 91.0 %, branches 77.1 %; not yet measured for kernel 1.1.0; MC/DC not measured; gaps not analysed; no credit | SVCP.md section 4 |
| Verification independence | A-3 to A-7 | **Not achieved** (single developer) | |
| Configuration management | A-8 | git, branches, pull requests; releases are annotated tags on `main` (`v1.0.0`, `v1.1.0`); up to release 1.1.0 the GitHub-hosted CI jobs were not started (account billing) and every change was built and tested locally on both hosts from a clean `git archive`; since then CI runs on a self-hosted runner on the developer's PC (Windows and WSL Ubuntu); problem reports not yet raised as issues | SCMP.md |
| Quality assurance | A-9 | **Not achieved** (no independent SQA); no records | SQAP.md |
| Certification liaison | A-10 | None | |
| Tool qualification | DO-330 | No tool qualified | PSAC.md section 7 |

## 5 Open problems at this revision

Found while writing these documents. Each would become a problem report (SCMP.md section 5).

| # | Item | Problem |
|---|---|---|
| 1 | LLR module code `ENG` | Used for lane engagement (`fcs_p0_io.c`, ENG-001 to 004) and engine control (`fcs_engine.c`, ENG-010 to 035) |
| 2 | FHA.md section 5 | Data from P2 (B) and P3 (D) still reach P0 and the displays. Partly resolved in 1.1.0: P2 drives MASTER WARNING, MASTER CAUTION and the aural alert through the HAL (HLR-FCS-074), so a P3 fault cannot hide a new warning; the alert text still travels through P3 (D) although a misleading warning is Hazardous. The arguments for the FCC reset count and the auxiliary pump request need review |
| 3 | SCS.md section 4 | Coding deviations D1 to D7; 79 lines over 100 characters (none in the kernel or port) |
| 4 | trace-matrix.md | 223 LLRs, all in the HAL and the flight software, are not named by a test. The scenario tests exercise much of that code (statement coverage 91.0 % in release 1.1.0) but name HLRs, not LLRs |
| 5 | SVCP.md section 4 | Structural coverage gaps not analysed; lowest in `fcs_maint.c` (63.5 % of statements); MC/DC not measured |
| 9 | HLR-FCS-053 | On the ground at flat pitch the rotor speed moved over about 2 % peak to peak in the 20 s after a run-up (measured with a test driver); the +-0.5 % band of the requirement applies in steady flight, where it is met (hover 0.39 %, cruise 0.11 % peak to peak). No requirement covers the ground case and it has not been analysed |
| 6 | SRS-standards.md section 4 | Derived requirements are not identified and have not been given to the safety assessment |
| 7 | PSAC.md section 4 | No hardware memory protection (kernel 1.1.0 checks buffers against the memory regions and calls an MPU hook, but the host port models the MPU in software); no partitioning analysis; no worst-case execution time analysis. The CBIT tests (HLR-AZOS-041 to 048) have only run in simulation; their periods and tolerances are not justified by a safety analysis |
| 8 | SRS-HLR.md | The HLRs were written after the code (section 4, Requirements) |

Closed in release 1.1.0 (pull requests #12 to #16 on `develop`): a rotor run-up overtorqued the
engines (up to 138 %) because the FLY governor started with the idle fuel added to its own
feedforward; HOVER did nothing above 10 m/s; the crew alerts were acknowledged by the ground
station, not by the flight software; `azos_sitl` was not rebuilt when a header changed and
crashed after an incremental build.

Closed in release 1.0.0 (pull requests #8 and #9 on `develop`): four LLRs without "shall";
the PBIT to OPERATE or FAILED transition had no LLR; dead code `fcs_lowpass`; LLR-FCS-ENG-013
did not match the code; `NR_STOPPED` had two values; P0 applied the rigging and IBIT servo drive
and the IBIT relay test requested by P2 without its own ground interlock (a P2 fault could move
a servo or disengage every lane in flight); the trace check was not part of CI.

## 6 Compliance statement

None. A compliance statement can only be made for a baseline whose plans have been accepted,
whose verification is complete with the required independence and coverage, and whose open
problems have been assessed. This section is kept as the place for that statement.
