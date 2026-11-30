# Software Accomplishment Summary (SAS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SAS | Draft A | Demonstration project. Template with the honest status of this repository; not a compliance statement. |

## 1 Summary

AZOS is a demonstration of how a DO-178C project is organised. **The software does not comply
with DO-178C and is not fit for flight.** The plans, standards, requirements, trace data and
tests exist and are consistent with each other as far as the trace tool can check, but none of
the life cycle data has been reviewed by a certification authority, no review with independence
has been carried out, no tool is qualified, structural coverage has not been measured, and the
software has never run on target hardware.

## 2 Software identification

See [SCI.md](SCI.md): AZOS `1.0.0`, AZOS-FCS `1.0.0`, branch `docs/do178c` based on `develop`
commit `2163f5e`. No released baseline.

## 3 Software characteristics (measured 2026-11-30)

| Characteristic | Value |
|---|---|
| Airborne source (lines, including comments) | kernel 1819, port 129, HAL 590, flight software 6029 |
| Airborne functions | 212, each with at least one LLR |
| High-level requirements | 82 |
| Low-level requirements | 340 |
| Test code (lines) | 1122 |
| Test cases | 37 unit test cases |
| Execution time, memory use, timing margins on target | not measured (no target) |

## 4 Status by process

| Process | DO-178C objectives (Annex A) | Status | Evidence |
|---|---|---|---|
| Planning | A-1 | Plans and standards drafted; not reviewed; no authority involvement | PSAC, SDP, SVP, SCMP, SQAP, standards |
| Requirements | A-2 (HLR) | 82 HLRs written. **Deviation:** written after the code, by reading the LLRs, so they describe what the code does rather than a system specification. Not reviewed (A-3 not done) | SRS-HLR.md |
| Design | A-2 (LLR, architecture) | 340 LLRs, one or more per function, all traced. Not reviewed (A-4 not done). Derived requirements not identified | `@llr` blocks, SDD-LLR.md |
| Coding and integration | A-2 | Code builds with the airborne warning set and `-Werror` on Ubuntu and Windows. Code standard checked by script only (A-5 partly) | CI, SCS.md |
| Testing | A-6, A-7 | 37 requirements-based unit test cases pass. 128 of 340 LLRs (37.6 %) and 35 of 82 HLRs (directly or through an LLR) are named by a test. No scenario tests in this baseline. No target testing | SVCP.md section 4, trace-matrix.md |
| Structural coverage | A-7 | Not measured; no credit | `make coverage` exists, not run |
| Verification independence | A-3 to A-7 | **Not achieved** (single developer) | |
| Configuration management | A-8 | git, branches, CI; no release baseline; problem reports not yet raised as issues | SCMP.md |
| Quality assurance | A-9 | **Not achieved** (no independent SQA); no records | SQAP.md |
| Certification liaison | A-10 | None | |
| Tool qualification | DO-330 | No tool qualified | PSAC.md section 7 |

## 5 Open problems at this revision

Found while writing these documents. Each would become a problem report (SCMP.md section 5).

| # | Item | Problem |
|---|---|---|
| 1 | `hal/sitl/hal_sitl.c:255` LLR-HAL-SITL-023; `apps/fcs/src/fcs_engine.c:222` LLR-FCS-ENG-024; `apps/fcs/src/fcs_modes.c:46` LLR-FCS-MOD-004; `apps/fcs/src/fcs_modes.c:50` LLR-FCS-MOD-005 | LLR text has no "shall" (SRS-standards rule 2.1); reported as warnings by the trace check |
| 2 | `apps/fcs/src/fcs_p0_io.c`, `decide_engage` | The change of lane state from PBIT to OPERATE (BIT passed) or FAILED (BIT failed) is implemented but stated by no LLR (it is in HLR-FCS-003) |
| 3 | `apps/fcs/src/fcs_util.c`, `fcs_lowpass` (LLR-FCS-UTL-006) | Not called by any airborne code: dead code unless a use is added; remove or justify |
| 4 | `apps/fcs/src/fcs_engine.c`, `transitions` (LLR-FCS-ENG-013) | The LLR says control of a running engine resumes with the fuel demand "at its feedforward value"; the code uses the feedforward in FLY but a fixed 0.3 in IDLE |
| 5 | LLR module code `ENG` | Used for lane engagement (`fcs_p0_io.c`, ENG-001 to 004) and engine control (`fcs_engine.c`, ENG-010 to 028) |
| 6 | `apps/fcs/src/fcs_maint.c`, `fcs_modes.c` | `NR_STOPPED` is 5 % in one file (maintenance interlock) and 10 % in the other (flight phase): two meanings under one name |
| 7 | FHA.md section 5 | Data from P2 (B) and P3 (D) reach P0 and P1 (A) and the displays; in particular P0 applies the rigging command without its own ground interlock |
| 8 | SCS.md section 4 | Coding deviations D1 to D6; 78 lines over 100 characters |
| 9 | trace-matrix.md | 212 LLRs have no test, including all of the SITL HAL, engine control, BIT, fault management, maintenance, navigation, modes and guidance |
| 10 | SRS-standards.md section 4 | Derived requirements are not identified and have not been given to the safety assessment |
| 11 | `.github/workflows/ci.yml` | The trace check is not run in CI |
| 12 | PSAC.md section 4 | No memory protection; no partitioning analysis; no worst-case execution time analysis |

## 6 Compliance statement

None. A compliance statement can only be made for a baseline whose plans have been accepted,
whose verification is complete with the required independence and coverage, and whose open
problems have been assessed. This section is kept as the place for that statement.
