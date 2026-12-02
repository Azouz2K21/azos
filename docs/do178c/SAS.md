# Software Accomplishment Summary (SAS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SAS | Draft C (`develop`, 2026-12-01) | Demonstration project. Template with the honest status of this repository; not a compliance statement. |

## 1 Summary

AZOS is a demonstration of how a DO-178C project is organised. **The software does not comply
with DO-178C and is not fit for flight.** The plans, standards, requirements, trace data and
tests exist and are consistent with each other as far as the trace tool can check, but none of
the life cycle data has been reviewed by a certification authority, no review with independence
has been carried out, no tool is qualified, structural coverage has been measured without
analysis or credit, and the software has never run on target hardware.

## 2 Software identification

See [SCI.md](SCI.md): AZOS kernel `1.1.0`, AZOS-FCS `1.1.0`, release baseline `v1.1.0`
(annotated tag on `main`; kernel `1.0.0`). Previous baseline: `v1.0.0`. This summary describes
`develop` on 2026-12-01, after pull requests #20 to #57 ([SCI.md](SCI.md) section 2.7), which is
not yet a baseline: kernel 1.1.0 (module schedules, memory regions and an MPU hook, stack and
partition-time monitoring, identification, project types, a central fault log with an NVM copy
and continuous BIT, HLR-AZOS-030 to 061, 070 to 073), and in the flight software input
conditioning, flight management, tactile cues, actuators and their MCE, drive-train and fuel
monitoring, and every signal over its avionics bus. Since then (not counted in section 3): the
electrical power system, with the lanes fed from three buses, ride-through of supply interrupts,
orderly shutdown, restart and automatic re-engagement in flight, and electrical monitoring
(HLR-HAL-080, 081, HLR-FCS-270 to 278; [electrical-power.md](../design/electrical-power.md));
and the backup control unit, a second software item with no source in common with the lanes
(HLR-BCU-001 to 012, HLR-FCS-279, 280, HLR-HAL-082; [backup-fcs.md](../design/backup-fcs.md)).
Open with it: a wrong command common to the three lanes is removed only by the pilot's guarded
switch, and the engine control has no backup; the system safety assessment is in
[../safety/README.md](../safety/README.md).

## 3 Software characteristics (measured 2026-12-01 on `develop`; release 1.1.0 in brackets)

| Characteristic | Value |
|---|---|
| Airborne source (lines, including comments and the generated headers) | kernel 6930 (1819), port 903 (129), HAL 10764 (618), flight software 20593 (6468) |
| Airborne functions | 646 (220), each with at least one LLR |
| High-level requirements | 238 (86): 199 DAL A, 36 DAL B, 3 DAL D |
| Low-level requirements | 988 (358): kernel 222, port 30, HAL 181, flight software 555 |
| Test code (lines) | 19385 (1853) |
| Test cases | 204 unit test cases (37), 84 closed-loop scenario test cases (24); 221 of the 288 name the requirements they verify, the other 67 check the simulator and test equipment |
| Verification environment (lines) | simulator 32224 (3472) (`sim/`), ground station 19733 without its third-party libraries |
| Parameters and fault codes | parameter database `params/` and fault catalogue database `faults/` (HLR-AZOS-060, 061; counts and review status in [parameters.md](../design/parameters.md) section 5 and [fault-catalogue.md](../design/fault-catalogue.md) section 4); the values are compiled in, so there is no parameter data item |
| Execution time, memory use, timing margins on target | not measured (no target) |

## 4 Status by process

| Process | DO-178C objectives (Annex A) | Status | Evidence |
|---|---|---|---|
| Planning | A-1 | Plans and standards drafted; not reviewed; no authority involvement | PSAC, SDP, SVP, SCMP, SQAP, standards |
| Requirements | A-2 (HLR) | 238 HLRs written. **Deviation:** written after the code, by reading the LLRs, so they describe what the code does rather than a system specification. Not reviewed (A-3 not done) | SRS-HLR.md |
| Design | A-2 (LLR, architecture) | 988 LLRs, one or more per function, all traced. Not reviewed (A-4 not done). Derived requirements not identified | `@llr` blocks, SDD-LLR.md |
| Coding and integration | A-2 | Code builds with the airborne warning set and `-Werror` on Ubuntu (gcc 13.3) and Windows (gcc 11.2). Code standard rules TYPES, MAGIC and FAULT checked by `tools/check_rules.py` in CI with 0 findings and 45 waived lines; the other rules by script (A-5 partly) | SVCP.md section 4, SCS.md |
| Testing | A-6, A-7 | 204 unit and 84 closed-loop scenario test cases pass. 740 of 988 LLRs (74.9 %) and 235 of 238 HLRs (directly or through an LLR) are named by a test; by level, 196 of 199 DAL A HLRs and every DAL B and D HLR. The scenarios run against an unqualified simulator. No target testing | SVCP.md section 4, trace-matrix.md |
| Structural coverage | A-7 | Measured with gcov on Ubuntu (WSL), unit and scenario tests together: statements 97.4 %, branches 86.7 % (45 airborne source files); release 1.1.0: statements 91.0 %, branches 77.1 %. MC/DC not measured; gaps not analysed; no credit | SVCP.md section 4 |
| Verification independence | A-3 to A-7 | **Not achieved** (single developer) | |
| Configuration management | A-8 | git, branches, pull requests; releases are annotated tags on `main` (`v1.0.0`, `v1.1.0`); up to release 1.1.0 the GitHub-hosted CI jobs were not started (account billing) and every change was built and tested locally on both hosts from a clean `git archive`; since then CI runs on a self-hosted runner on the developer's PC (Windows and WSL Ubuntu); problem reports not yet raised as issues | SCMP.md |
| Quality assurance | A-9 | **Not achieved** (no independent SQA); no records | SQAP.md |
| Certification liaison | A-10 | None | |
| Tool qualification | DO-330 | No tool qualified | PSAC.md section 7 |

## 5 Open problems at this revision

Found while writing these documents. Each would become a problem report (SCMP.md section 5).

| # | Item | Problem |
|---|---|---|
| 1 | LLR module code `ENG` | Used for lane engagement (`fcs_p0_io.c`, ENG-001 to 004), engine control (`fcs_engine.c`, ENG-010 to 035, 101 and 504 to 507) and the drive-train part of engine monitoring (`fcs_drivetrain.c`, ENG-501 to 503) |
| 2 | FHA.md section 5 | Data from P2 (B) and P3 (D) still reach P0 and the displays. Partly resolved in 1.1.0: P2 drives MASTER WARNING, MASTER CAUTION and the aural alert through the HAL (HLR-FCS-074), so a P3 fault cannot hide a new warning; the alert text still travels through P3 (D) although a misleading warning is Hazardous. The arguments for the FCC reset count and the auxiliary pump request need review |
| 3 | SCS.md sections 4 and 5 | Coding deviations D3 to D8 open (D1 and D2 closed); 414 hand-written lines of the airborne code over 100 characters (1 in the kernel, none in the port) |
| 4 | trace-matrix.md | 219 LLRs are not named by a test: 208 in the flight software, 7 in the HAL, 3 in the kernel (the CBIT parameter header and two configuration checks, LLR-AZOS-CFG-415 and 416), 1 in the port (its parameter header). Every HLR is named by a test, directly or through an LLR (the BIT LLRs of `fcs_bit.c` and HLR-FCS-023, 038 and 057 got tests in the official-data pass). The scenario tests exercise much of the remaining code but name HLRs, not LLRs |
| 5 | SVCP.md section 4 | Structural coverage gaps not analysed; lowest in `fcs_maint.c` (88.7 % of statements); MC/DC not measured |
| 9 | HLR-FCS-053 | On the ground at flat pitch the rotor speed moved over about 2 % peak to peak in the 20 s after a run-up (measured with a test driver); the +-0.5 % band of the requirement applies in steady flight, where it is met (hover 0.39 %, cruise 0.11 % peak to peak). No requirement covers the ground case and it has not been analysed |
| 6 | SRS-standards.md section 4 | Derived requirements are not identified and have not been given to the safety assessment |
| 7 | PSAC.md section 4 | No hardware memory protection (kernel 1.1.0 checks buffers against the memory regions and calls an MPU hook, but the host port models the MPU in software); no partitioning analysis; no worst-case execution time analysis. The CBIT tests (HLR-AZOS-041 to 048) have only run in simulation; their periods and tolerances are not justified by a safety analysis |
| 8 | SRS-HLR.md | The HLRs were written after the code (section 4, Requirements) |
| 10 | [assumed-data.md](../design/assumed-data.md) | 719 of 3157 parameters and the severity of 94 of 327 fault codes are `assumed`: no document gives them (each assumed parameter has a one-line rationale). The engine, rotor-speed and VNE limits now follow the type-certificate data sheets (section 5 of that note); the model TOT map, the time-limited engine ratings and the VNE reduction with altitude still differ (section 4) |
| 11 | Simulator | The IMU error model follows a STIM300-class unit while the IMU bus model is an ADIS-style SPI device; no real part has both. Kept and documented (assumed-data.md section 5, h); the burst now reports saturation when a value exceeds its 16-bit word (the accelerometer word reaches ±8.19 g, the STIM300 ±10 g). A real unit has not been chosen ([noise-models.md](../design/noise-models.md), [avionics-buses.md](../icd/avionics-buses.md)) |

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
