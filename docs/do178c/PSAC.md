# Plan for Software Aspects of Certification (PSAC)

| Document | Revision | Status |
|---|---|---|
| AZOS-PSAC | Draft B (`develop`, 2026-12-01) | Demonstration project. Not submitted to or reviewed by a certification authority. |

## 1 Purpose

This plan states how the AZOS airborne software would be shown to meet the objectives of
DO-178C. It is written as a realistic template for this repository. AZOS is a demonstration
project: there is no aircraft programme, no applicant, and no agreement with a certification
authority. Where this plan says "will", it describes the intended process; [SAS.md](SAS.md)
records what has actually been done.

## 2 System overview

The system is a full-authority fly-by-wire flight control system for a legacy twin-engine
helicopter, replacing its mechanical and hydro-mechanical flight controls and its
hydro-mechanical engine fuel controls. The pilot's cyclic, collective and pedals are read as
sensors; a triplex flight control computer (lanes A, B and C) drives the three swashplate servos
and the tail-rotor servo through engage relays, and commands the fuel flow, ignition and
starter of both engines. The lanes exchange data over a cross-channel data link (CCDL). No
mechanical reversion is assumed. Failure conditions and their classification are in
[FHA.md](FHA.md).

Electrical power comes from two engine-driven generators and a battery. Each lane, with its
sensor set and its channel of every actuator's motor control electronics, is fed from a different
bus (lane A DC BUS 1, lane B DC BUS 2, lane C the essential bus), so that no single electrical
failure removes more than one lane. Each lane's power supply holds it up for 200 ms; the lane
rides through shorter interrupts, shuts down in order on a longer loss, and restarts and
re-engages by itself when its bus is back
([electrical-power.md](../design/electrical-power.md), HLR-FCS-270 to HLR-FCS-278).

A **backup control unit** stands beside the three lanes against an error common to them. It is a
separate computer with its own software item (`apps/backup`, level A, HLR-BCU-001 to 012): no
source shared with the lanes, no operating system, integer arithmetic, one direct law with rate
damping, its own rate gyros and inceptor sensors, and its own link to the motor control
electronics, which decide whether to follow it. It engages by itself when no lane drives the
actuators, or by a guarded switch. It is planned, developed and verified as a second software
item under this plan: its own requirements section, its own parameter and fault databases
(`params/bcu.ini`, `faults/bcu.ini`), its own tests; the only data it shares with the lanes'
software are the type names. The lanes stand down and alert while it flies (HLR-FCS-279, 280;
[backup-fcs.md](../design/backup-fcs.md)).

## 3 Software overview

Each lane runs the same executable (only the control-law implementation is selected by lane
identity):

| Component | Directory | Role | DAL |
|---|---|---|:-:|
| AZOS kernel | `kernel/` | time-triggered, partitioned executive in the style of ARINC 653: static schedule tables and module schedules, tick windows, memory regions with an MPU hook, sampling and queuing ports, health monitor, central fault log with an NVM copy, continuous BIT, watchdog, stack and processor-time monitoring, integrity checks | A |
| Processor port | `ports/host/` | clock, watchdog and reset services for a desktop host, and software models of the MPU, stack painting, code image, NVM window, reference clock and trap counter | A |
| HAL | `hal/include/hal.h`, `hal/drivers/`, `hal/sitl/` | device interface; avionics bus drivers (ARINC 429, CAN/ARINC 825, HDLC, SPI, I2C, CRC, end-to-end protection, message layouts); software-in-the-loop implementation | A |
| P0 FCS | `apps/fcs/src` (`fcs_p0_io.c`, `fcs_ccdl.c`, `fcs_cond.c`, `fcs_vote.c`, `fcs_nav.c`, `fcs_modes.c`, `fcs_fms.c`, `fcs_guidance.c`, `fcs_cue.c`, `fcs_control.c`, `fcs_act.c`, `fcs_power.c`), `apps/fcs/lanes` | cross-channel data link, input conditioning and sensor voting, navigation, modes, flight management, guidance, tactile cues, control laws, output voting, actuator commands, lane monitoring, lane power supply management | A |
| P1 ENGINE | `apps/fcs/src/fcs_engine.c`, `fcs_drivetrain.c` | engine start, fuel control, rotor speed governing, limits, failure detection; drive-train, oil and fuel monitoring | A |
| P2 HEALTH | `fcs_bit.c`, `fcs_health.c`, `fcs_act_health.c`, `fcs_elec.c`, `fcs_maint.c` | BIT, fault management, actuator and MCE monitoring, electrical power system monitoring, crew alerting, fault log, maintenance, module schedule selection | B |
| P3 IO | `apps/fcs/src/fcs_io.c` | display-bus telemetry and the maintenance port | D |

`apps/fcs/src/fcs_lane.c` builds the configuration of all four partitions (partitions, 16
processes, schedules, ports, memory regions, health-monitor rules); `fcs_util.c` (utilities)
and `fcs_ser.c` (message serialisation for the CCDL, the FMS route and maintenance) are shared
by the partitions.

The time base is a 625 us tick, a 6.25 ms (160 Hz) minor frame of ten ticks and a 25 ms (40 Hz)
major frame of four minor frames. Each partition owns
fixed ticks of every minor frame (P0 ticks 0-4, P1 5-6, P2 7-8, P3 9). The software uses no
dynamic memory and no recursion, and its only interrupt entry point is the timer tick
(`azos_tick_isr`).

## 4 Certification considerations

- **Software levels.** As in the table above and justified in [FHA.md](FHA.md). The kernel,
  port and HAL are developed to level A because they support the level A partitions.
- **Partitioning (DO-178C 2.4.1).** Software of levels A, B and D shares one processor, so the
  claim that P2 and P3 cannot affect P0 and P1 rests on partitioning. AZOS provides time
  partitioning (fixed tick windows, execution budgets, watchdog on the release sequence) and
  partitioning at the port interface (a partition may use only its configured ports). Since
  kernel 1.1.0 it also defines space partitioning: each partition's data is a configured memory
  region (`p0` to `p3` in `fcs_lane_t`), every port service checks the caller's buffers against
  the regions (HLR-AZOS-037), and the port is asked to program its MPU for a partition each time
  one is entered (HLR-AZOS-036). The host port has no MPU: it records the regions and answers
  checks in software, so the partitions still share one address space without hardware
  enforcement. A real target needs an MPU or MMU behind that hook and a partitioning analysis;
  this is an open issue (section 9).
- **Dissimilarity.** The three control-law implementations are dissimilar (floating point,
  Q16.16 fixed point, state space with trapezoidal integration). No credit is taken for this
  dissimilarity in the software level; it is an additional design measure.
- **Previously developed and library code.** The airborne code uses the C library functions
  `memset`, `memcpy`, `strcmp`, `strlen`, `sinf`, `cosf`, `tanf`, `atanf`, `atan2f`, `sqrtf`,
  `powf`, `floorf`, `fminf` and `fmodf` of the compiler's run-time library (the kernel uses
  only `memset` and `memcpy`; the host port also calls the clock services of Windows or
  POSIX). That library code is part of the executable and will need its own verification or
  replacement for a real target.
- **Parameter data.** No parameter data item in the sense of DO-178C 6.6 and 11.22: all
  configuration is compiled in. The constants and fault codes are nevertheless managed as data in
  that spirit: every value is defined once in the parameter database (`params/*.ini`, with
  type, unit, valid range and source) and every fault code once in the fault catalogue database
  (`faults/*.ini`); the C headers are generated from them, the build stops on an out-of-range
  integer value, and CI checks that the generated files are in step (HLR-AZOS-060, HLR-AZOS-061;
  [parameters.md](../design/parameters.md), [fault-catalogue.md](../design/fault-catalogue.md)).
  Since the values are part of the executable, a change of a value is a change of the software
  and is verified as such. The generators are not qualified tools: their output is compiled and
  verified by the unit test `tests/unit/test_params.c`, which compares every compiled value with
  the database.
- **Target hardware.** None yet. The software runs on a desktop host under the simulator; the
  executable object code has not been run on target hardware.

## 5 Software life cycle

The processes are planning, requirements, design, coding, integration, verification,
configuration management, quality assurance and certification liaison. They are defined in:

| Process | Plan or standard |
|---|---|
| Development (requirements, design, code, integration) | [SDP.md](SDP.md), [SRS-standards.md](SRS-standards.md), [SDS-standards.md](SDS-standards.md), [SCS.md](SCS.md) |
| Verification | [SVP.md](SVP.md), [SVCP.md](SVCP.md) |
| Configuration management | [SCMP.md](SCMP.md) |
| Quality assurance | [SQAP.md](SQAP.md) |

The life cycle is iterative: a feature branch carries a change through requirements, design,
code and tests together, and a merge to `develop` is the transition point at which all of them
must be consistent (see SDP transition criteria).

## 6 Software life cycle data

The data items and where they are kept are listed in [README.md](README.md) and
[SCI.md](SCI.md). Requirements, design, code, tests and trace data are all kept in the git
repository; the trace data and the LLR listing are generated by `tools/trace.py`.

## 7 Tools

| Tool | Use | Qualification |
|---|---|---|
| gcc (C99) | compile and link | development tool, not qualified; its output is verified by testing the executable |
| GNU make | build | not qualified; the build is controlled by the `Makefile` under CM |
| Python 3 and `tools/trace.py` | trace checks, SDD and trace matrix generation | verification tool; would need qualification at TQL-5 (DO-330) if its checks replace a manual trace review. **Not qualified**: its output is reviewed by hand |
| `tools/check_rules.py` | code standard rules TYPES, MAGIC and FAULT (SCS.md section 3) | verification tool; TQL-5 if it replaced the code review of those rules. **Not qualified** |
| `tools/gen_params.py`, `tools/gen_faults.py` (with `tools/azos_db.py`) | generate the parameter and fault headers from the databases, and check them | development tools: their output is part of the executable. **Not qualified**; the output is verified by `tests/unit/test_params.c`, which compares every compiled value and fault code with the databases, and the generators by `tests/tools/test_data_tools.py` |
| `tools/run_scenarios.py` | runs the scenario cases in parallel | verification tool; it reports each case's exit status. Not qualified |
| `tools/gen_glossary.py` | data dictionary of the glossary | no credit taken |
| `tools/refresh_counts.py` | the counts the documents quote (requirements, test cases, databases, lines) | no credit taken |
| `tools/gen_func_names.py` | function-name table of the fault records for the ground station (`groundstation/js/func_names.js`), and its check | test equipment data; no credit taken |
| The simulator (`sim/`, `azos_sitl`, scenario tests) | closed-loop test environment of the scenario tests | verification environment: the scenario results depend on its models. **Not qualified**; its own unit tests check the models ([SVCP.md](SVCP.md) section 1) |
| gcov (via `make coverage`) and gcovr | structural coverage | verification tool; TQL-5 needed if coverage credit is claimed. **Not qualified**; no credit claimed (gcovr was not installed for the measurement in SVCP.md section 4: the totals were summed from gcov's own report) |
| git, GitHub, GitHub Actions (self-hosted runner) | configuration management, review, continuous integration | not qualified; no certification credit |
| Doxygen | browsable design documentation | no credit taken |

## 8 Schedule and liaison

There is no certification schedule and no stage of involvement with an authority. For a real
programme the four standard reviews (planning, development, verification, final) would be
held at the points named in the SDP transition criteria.

## 9 Open issues

1. No hardware memory protection (the MPU hook is modelled in software on the host port);
   partitioning analysis not performed.
2. Data flows from lower-level partitions into level A partitions (P2 to P0 and P1) need a
   safety justification or a higher level for the sending function (see FHA.md section 5).
3. No target hardware; worst-case execution time not analysed. Budgets are monitored, but the
   lane configuration sets the health-monitor rule for budget overruns to LOG in every
   partition, because execution time on a desktop host is not deterministic. The host port
   measures execution time as the processor time of the simulator's thread, so time taken by
   other programs is no longer charged to a process, and watches a 50 ms frame deadline in
   real time (HLR-AZOS-070 to HLR-AZOS-072, docs/design/os-timing.md). Cache and memory
   contention from other programs still lengthen the measured times.
4. Structural coverage, reviews and independence are planned, not achieved (see SAS.md).
5. Compiler run-time library code is not verified.
