# Software Accomplishment Summary (SAS)

| Document | Revision | Status |
|---|---|---|
| AZOS-SAS | Draft D (`develop`, 2026-12-02) | Demonstration project. Template with the honest status of this repository; not a compliance statement. |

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
`develop` on 2026-12-02, after pull requests #20 to #98 ([SCI.md](SCI.md) section 2.7), which
is not yet a baseline. Since release 1.1.0: kernel 1.1.0 (module schedules, memory regions and
an MPU hook, stack and partition-time monitoring, identification, project types, a central
fault log with an NVM copy and continuous BIT); in the flight software input conditioning,
flight management with routes of any length, terrain-safe routes, mission fuel and a planner
round uploaded obstacles, tactile cues, actuators and their MCE, drive-train and fuel
monitoring, every signal over its avionics bus, the forward-flight law on airspeed and
coordinated flight in wind, the electrical power system with restart in flight, the tail
rotor drive failure response, the use of the vision computer's reports, and the envelope of
the normal law. Three software items of their own sit beside the lanes: the backup control
unit (`apps/backup`, HLR-BCU), a lane monitor beside each lane (`apps/monitor`, HLR-MON) and
the vision computer (`apps/vision`, HLR-VIS). The system safety assessment is in
[../safety/README.md](../safety/README.md): a wrong command common to the three lanes is now
cut off by the lane monitors unless it is slower than the trim or frozen (gap G1, narrowed),
and the engine control still goes with the lanes (gap G3, open).

## 3 Software characteristics (measured 2026-12-02 on `develop`; release 1.1.0 in brackets)

| Characteristic | Value |
|---|---|
| Airborne source (lines, including comments and the generated headers) | kernel <!--n:loc:kernel-->6933<!--/n--> (1819), port <!--n:loc:ports-->1010<!--/n--> (129), HAL <!--n:loc:hal-->13430<!--/n--> (618), flight software <!--n:loc:apps/fcs-->33415<!--/n--> (6468); backup control unit <!--n:loc:apps/backup-->2125<!--/n-->, lane monitor <!--n:loc:apps/monitor-->2598<!--/n-->, vision computer <!--n:loc:apps/vision-->6965<!--/n--> |
| Airborne functions and headers with an LLR | <!--n:llr_funcs-->1196<!--/n--> (220): kernel <!--n:llr_funcs_area:kernel-->156<!--/n-->, port <!--n:llr_funcs_area:port-->27<!--/n-->, HAL <!--n:llr_funcs_area:hal-->217<!--/n-->, flight software <!--n:llr_funcs_area:fcs-->549<!--/n-->, backup unit <!--n:llr_funcs_area:backup-->34<!--/n-->, lane monitor <!--n:llr_funcs_area:monitor-->30<!--/n-->, vision computer <!--n:llr_funcs_area:vision-->116<!--/n--> |
| High-level requirements | <!--n:hlr-->424<!--/n--> (86): <!--n:hlr_dal:A-->318<!--/n--> DAL A, <!--n:hlr_dal:B-->71<!--/n--> DAL B, <!--n:hlr_dal:C-->31<!--/n--> DAL C, <!--n:hlr_dal:D-->4<!--/n--> DAL D; AZOS <!--n:hlr_pre:AZOS-->50<!--/n-->, HAL <!--n:hlr_pre:HAL-->49<!--/n-->, FCS <!--n:hlr_pre:FCS-->242<!--/n-->, BCU <!--n:hlr_pre:BCU-->16<!--/n-->, MON <!--n:hlr_pre:MON-->16<!--/n-->, VIS <!--n:hlr_pre:VIS-->29<!--/n--> |
| Low-level requirements | <!--n:llr-->1696<!--/n--> (358): kernel <!--n:llr_area:kernel-->222<!--/n-->, port <!--n:llr_area:port-->30<!--/n-->, HAL <!--n:llr_area:hal-->221<!--/n-->, flight software <!--n:llr_area:fcs-->926<!--/n-->, backup unit <!--n:llr_area:backup-->49<!--/n-->, lane monitor <!--n:llr_area:monitor-->48<!--/n-->, vision computer <!--n:llr_area:vision-->118<!--/n--> |
| Test code (lines) | <!--n:loc_tests-->52791<!--/n--> (1853) |
| Test cases | <!--n:cases_unit-->470<!--/n--> unit test cases (37), <!--n:cases_scn-->226<!--/n--> closed-loop scenario test cases (24); <!--n:tagged-->530<!--/n--> of the <!--n:cases-->696<!--/n--> name the requirements they verify, the other <!--n:untagged-->166<!--/n--> check the simulator and test equipment; one more scenario on demand (KLAX to KSFO) |
| Verification environment (lines) | simulator <!--n:loc:sim-->57635<!--/n--> (3472) (`sim/`), ground station <!--n:loc_gs-->25446<!--/n--> without its third-party libraries, Unreal image generator <!--n:loc_ig-->13619<!--/n--> (`ig/unreal/AzosIG/Source`), Python tools <!--n:loc_py-->16445<!--/n--> |
| Parameters and fault codes | parameter database `params/` (<!--n:params-->4791<!--/n--> parameters, <!--n:params_assumed-->1284<!--/n--> assumed) and fault catalogue database `faults/` (<!--n:faults-->460<!--/n--> codes, <!--n:faults_assumed-->169<!--/n--> severities assumed) (HLR-AZOS-060, 061; review status in [parameters.md](../design/parameters.md) section 5, [fault-catalogue.md](../design/fault-catalogue.md) section 4 and [assumed-data.md](../design/assumed-data.md)); the values are compiled in, so there is no parameter data item |
| Execution time, memory use, timing margins on target | not measured (no target) |

## 4 Status by process

| Process | DO-178C objectives (Annex A) | Status | Evidence |
|---|---|---|---|
| Planning | A-1 | Plans and standards drafted; not reviewed; no authority involvement | PSAC, SDP, SVP, SCMP, SQAP, standards |
| Requirements | A-2 (HLR) | <!--n:hlr-->424<!--/n--> HLRs written. **Deviation:** written after the code, by reading the LLRs, so they describe what the code does rather than a system specification. Not reviewed (A-3 not done) | SRS-HLR.md |
| Design | A-2 (LLR, architecture) | <!--n:llr-->1696<!--/n--> LLRs, one or more per function, all traced. Not reviewed (A-4 not done). Derived requirements not identified | `@llr` blocks, SDD-LLR.md |
| Coding and integration | A-2 | Code builds with the airborne warning set and `-Werror` on Ubuntu (gcc 13.3) and Windows (gcc 11.2). Code standard rules TYPES, MAGIC and FAULT checked by `tools/check_rules.py` in CI with 0 findings and 50 waived lines; the other rules by script (A-5 partly) | SVCP.md section 4, SCS.md |
| Testing | A-6, A-7 | <!--n:cases_unit-->470<!--/n--> unit and <!--n:cases_scn-->226<!--/n--> closed-loop scenario test cases pass. <!--n:llr_tested-->1453<!--/n--> of <!--n:llr-->1696<!--/n--> LLRs (<!--n:llr_tested_pct-->85.7<!--/n--> %) and every HLR (<!--n:hlr-->424<!--/n-->, directly or through an LLR) are named by a test. The scenarios run against an unqualified simulator. No target testing | SVCP.md section 4, trace-matrix.md |
| Structural coverage | A-7 | Last measured on 2026-12-01 with gcov on Ubuntu (WSL), unit and scenario tests together: statements 97.4 %, branches 86.7 % (45 airborne source files); release 1.1.0: statements 91.0 %, branches 77.1 %. Not measured again for this revision (the backup unit, the lane monitors and the vision computer have never been measured). MC/DC not measured; gaps not analysed; no credit | SVCP.md section 4 |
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
| 3 | SCS.md sections 4 and 5 | Coding deviations D3 to D8 open (D1 and D2 closed); 1026 hand-written lines of the airborne code over 100 characters (2 in the kernel, none in the port) |
| 4 | trace-matrix.md | <!--n:llr_untested-->243<!--/n--> LLRs are not named by a test: <!--n:llr_untested_area:fcs-->204<!--/n--> in the flight software, <!--n:llr_untested_area:vision-->18<!--/n--> in the vision computer, <!--n:llr_untested_area:hal-->10<!--/n--> in the HAL, <!--n:llr_untested_area:monitor-->4<!--/n--> in the lane monitor, <!--n:llr_untested_area:kernel-->3<!--/n--> in the kernel (the CBIT parameter header and two configuration checks, LLR-AZOS-CFG-415 and 416), <!--n:llr_untested_area:port-->1<!--/n--> in the port (its parameter header) and <!--n:llr_untested_area:backup-->1<!--/n--> in the backup unit. Every HLR is named by a test, directly or through an LLR. The scenario tests exercise much of the remaining code but name HLRs, not LLRs |
| 5 | SVCP.md section 4 | Structural coverage gaps not analysed; lowest in `fcs_maint.c` (88.7 % of statements on 2026-12-01); not measured since, nor ever for the backup unit, the lane monitors and the vision computer; MC/DC not measured |
| 9 | HLR-FCS-053 | On the ground at flat pitch the rotor speed moved over about 2 % peak to peak in the 20 s after a run-up (measured with a test driver); the +-0.5 % band of the requirement applies in steady flight, where it is met (hover 0.39 %, cruise 0.11 % peak to peak). No requirement covers the ground case and it has not been analysed |
| 6 | SRS-standards.md section 4 | Derived requirements are not identified and have not been given to the safety assessment |
| 7 | PSAC.md section 4 | No hardware memory protection (kernel 1.1.0 checks buffers against the memory regions and calls an MPU hook, but the host port models the MPU in software); no partitioning analysis; no worst-case execution time analysis. The CBIT tests (HLR-AZOS-041 to 048) have only run in simulation; their periods and tolerances are not justified by a safety analysis |
| 8 | SRS-HLR.md | The HLRs were written after the code (section 4, Requirements) |
| 10 | [assumed-data.md](../design/assumed-data.md) | <!--n:params_assumed-->1284<!--/n--> of <!--n:params-->4791<!--/n--> parameters (<!--n:params_assumed_air-->256<!--/n--> of them airborne) and the severity of <!--n:faults_assumed-->169<!--/n--> of <!--n:faults-->460<!--/n--> fault codes are `assumed`: no document gives them (each assumed parameter has a one-line rationale). The engine, rotor-speed and VNE limits now follow the type-certificate data sheets (section 5 of that note); the model TOT map, the time-limited engine ratings and the VNE reduction with altitude still differ (section 4) |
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
