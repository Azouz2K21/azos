# Software Accomplishment Summary (SAS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SAS | Draft A | Demonstration project. Template with the honest status of this repository; not a compliance statement. |

## 1 Summary

AZOS is a demonstration of how a DO-178C project is organised. **The software does not comply
with DO-178C and is not fit for flight.** The plans, standards, requirements, trace data and
tests exist and are consistent with each other as far as the trace tool can check, but none of
the life cycle data has been reviewed by a certification authority, no review with independence
has been carried out, no tool is qualified, structural coverage has been measured once without
analysis or credit, and the software has never run on target hardware.

## 2 Software identification

See [SCI.md](SCI.md): AZOS `1.0.0`, AZOS-FCS `1.0.0`, branch `docs/do178c` based on `develop`
commit `9eca43c`. No released baseline.

## 3 Software characteristics (measured 2026-11-30)

| Characteristic | Value |
|---|---|
| Airborne source (lines, including comments) | kernel 1819, port 129, HAL 595, flight software 6120 |
| Airborne functions | 213, each with at least one LLR |
| High-level requirements | 82 |
| Low-level requirements | 342 |
| Test code (lines) | 1663 |
| Test cases | 37 unit test cases, 19 closed-loop scenario test cases |
| Verification environment (lines) | simulator 3404 (`sim/`), plus the ground station |
| Execution time, memory use, timing margins on target | not measured (no target) |

## 4 Status by process

| Process | DO-178C objectives (Annex A) | Status | Evidence |
|---|---|---|---|
| Planning | A-1 | Plans and standards drafted; not reviewed; no authority involvement | PSAC, SDP, SVP, SCMP, SQAP, standards |
| Requirements | A-2 (HLR) | 82 HLRs written. **Deviation:** written after the code, by reading the LLRs, so they describe what the code does rather than a system specification. Not reviewed (A-3 not done) | SRS-HLR.md |
| Design | A-2 (LLR, architecture) | 340 LLRs, one or more per function, all traced. Not reviewed (A-4 not done). Derived requirements not identified | `@llr` blocks, SDD-LLR.md |
| Coding and integration | A-2 | Code builds with the airborne warning set and `-Werror` on Ubuntu (gcc 13.3) and Windows (gcc 11.2). Code standard checked by script only (A-5 partly) | SVCP.md section 4, SCS.md |
| Testing | A-6, A-7 | 37 unit and 19 closed-loop scenario test cases pass. 127 of 342 LLRs (37.1 %) and 68 of 82 HLRs (directly or through an LLR) are named by a test. The scenarios run against an unqualified simulator. No target testing | SVCP.md section 4, trace-matrix.md |
| Structural coverage | A-7 | Measured once with gcov on Ubuntu: statements 90.5 %, branches 75.8 %; MC/DC not measured; gaps not analysed; no credit | SVCP.md section 4 |
| Verification independence | A-3 to A-7 | **Not achieved** (single developer) | |
| Configuration management | A-8 | git, branches, pull requests; CI defined but not running (account Actions limit); no release baseline; problem reports not yet raised as issues | SCMP.md |
| Quality assurance | A-9 | **Not achieved** (no independent SQA); no records | SQAP.md |
| Certification liaison | A-10 | None | |
| Tool qualification | DO-330 | No tool qualified | PSAC.md section 7 |

## 5 Open problems at this revision

Found while writing these documents. Each would become a problem report (SCMP.md section 5).

| # | Item | Problem |
|---|---|---|
| 1 | LLR module code `ENG` | Used for lane engagement (`fcs_p0_io.c`, ENG-001 to 004) and engine control (`fcs_engine.c`, ENG-010 to 028) |
| 2 | FHA.md section 5 | Data from P2 (B) and P3 (D) still reach P0 and the displays: the crew alert list travels through P3 (D) although a misleading warning is Hazardous; the arguments for the FCC reset count and the auxiliary pump request need review |
| 3 | SCS.md section 4 | Coding deviations D1 to D6; 79 lines over 100 characters |
| 4 | trace-matrix.md | 215 LLRs are not named by a test. The scenario tests exercise much of that code (statement coverage 90.5 %) but name HLRs, not LLRs |
| 5 | SVCP.md section 4 | Structural coverage gaps not analysed; lowest in `fcs_maint.c` (64 % of statements); MC/DC not measured |
| 6 | SRS-standards.md section 4 | Derived requirements are not identified and have not been given to the safety assessment |
| 7 | PSAC.md section 4 | No memory protection; no partitioning analysis; no worst-case execution time analysis |
| 8 | SRS-HLR.md | The HLRs were written after the code (section 4, Requirements) |

Closed at this revision (pull requests #8 and #9 on `develop`): four LLRs without "shall";
the PBIT to OPERATE or FAILED transition had no LLR; dead code `fcs_lowpass`; LLR-FCS-ENG-013
did not match the code; `NR_STOPPED` had two values; P0 applied the rigging and IBIT servo drive
and the IBIT relay test requested by P2 without its own ground interlock (a P2 fault could move
a servo or disengage every lane in flight); the trace check was not part of CI.

## 6 Compliance statement

None. A compliance statement can only be made for a baseline whose plans have been accepted,
whose verification is complete with the required independence and coverage, and whose open
problems have been assessed. This section is kept as the place for that statement.
