# AZOS Software Requirements Specification (high-level requirements)

| Document | Revision | Status |
|---|---|---|
| AZOS-SRS | Draft B (`develop`, 2026-12-02) | Demonstration project. Not reviewed by a certification authority. |

## 1 Introduction

### 1.1 Purpose and scope

This document holds the high-level requirements (HLR) of the AZOS airborne software:

- the AZOS kernel (`kernel/`) and its processor port (`ports/`);
- the hardware abstraction layer interface and its software-in-the-loop implementation (`hal/`);
- the flight control software of the triplex flight control computer (`apps/fcs/`);
- the application of the vision computer, which finds obstacles with the forward stereo cameras
  (`apps/vision/`);
- the backup control unit, an independent computer that takes the actuators when no lane
  drives them (`apps/backup/`, section 22);
- the lane monitor beside each lane, which makes each lane a command/monitor pair
  (`apps/monitor/`, section 25).

On <!--n:date-->2026-12-11<!--/n--> it holds <!--n:hlr-->427<!--/n--> HLRs: <!--n:hlr_pre:AZOS-->50<!--/n--> HLR-AZOS, <!--n:hlr_pre:HAL-->49<!--/n--> HLR-HAL, <!--n:hlr_pre:FCS-->245<!--/n--> HLR-FCS, <!--n:hlr_pre:BCU-->16<!--/n--> HLR-BCU, <!--n:hlr_pre:MON-->16<!--/n--> HLR-MON
and <!--n:hlr_pre:VIS-->29<!--/n--> HLR-VIS; <!--n:hlr_dal:A-->321<!--/n--> at DAL A, <!--n:hlr_dal:B-->71<!--/n--> at DAL B, <!--n:hlr_dal:C-->31<!--/n--> at DAL C and <!--n:hlr_dal:D-->4<!--/n--> at DAL D (`python tools/trace.py
--check` prints the totals).

The HLRs state what the software does, as seen from outside each component. How it is done is
stated by the low-level requirements (LLR), which live in the Doxygen block of each function
and are collected in [SDD-LLR.md](SDD-LLR.md). The trace from every HLR to its LLRs and tests is
in [trace-matrix.md](trace-matrix.md). The way requirements are written is defined in
[SRS-standards.md](SRS-standards.md).

AZOS is a demonstration of how a DO-178C project is organised. The requirements below describe
the behaviour the code implements today. They are not derived from a real aircraft system
specification, they have not been through an independent review, and the numbers in them
(gains, limits, thresholds) are those of the simulation model, not of a real helicopter.

### 1.2 How to read an entry

Each requirement has a heading of the form `### HLR-<AREA>-<NNN> <title>`, which
`tools/trace.py` reads, followed by:

- **Requirement:** one "shall" statement.
- **Rationale:** why the requirement exists.
- **Allocation:** the component or partition that implements it.
- **DAL:** the software level of that component or partition (see [FHA.md](FHA.md)). Where an
  HLR is shared by partitions of different levels, the level of the partition that owns the
  function is shown and the other partitions are named in the allocation; data that crosses
  from a lower-level to a higher-level partition is listed as an open item in FHA.md.

Areas: `AZOS` kernel and processor port, `HAL` hardware abstraction layer, `FCS` flight control
software, `BCU` backup control unit, `MON` lane monitor. Numbers are grouped by function and gaps are left for growth. HLR-AZOS-019 was
withdrawn; withdrawn numbers are not reused.

### 1.3 System overview

The flight control computer has three identical lanes, A, B and C. Each lane is one processor
running one AZOS instance with four partitions:

| Partition | Name | DAL | Tick window (of 10 per minor frame) | Functions |
|---|---|:-:|---|---|
| P0 | FCS | A | 0 to 4 | sensor exchange and voting, navigation, modes, guidance, control law, output voting, lane monitoring, servo drive |
| P1 | ENGINE | A | 5 to 6 | engine start, fuel control, rotor speed governing, limiting, failure detection |
| P2 | HEALTH | B | 7 to 8 | power-up, continuous and initiated BIT, fault management, crew alerting, fault log, maintenance mode |
| P3 | IO | D | 9 | display-bus telemetry, maintenance port |

Time base: 625 us tick, 6.25 ms minor frame (160 Hz), 25 ms major frame of four minor frames
(40 Hz). The lanes exchange sensor data and
servo commands over a cross-channel data link (CCDL). The aircraft is a twin-engine helicopter
with a main rotor driven through a swashplate (three servos: forward, left, right) and a tail
rotor (one servo).

## 2 AZOS kernel and processor port

### HLR-AZOS-001 Configuration check at initialisation

- **Requirement:** AZOS shall check the complete static configuration (partition, schedule,
  slack, port and health-monitor tables) when it is initialised, and shall refuse to start with
  a configuration that is inconsistent or exceeds the build-time limits.
- **Rationale:** Configuration errors are found once, before operation, instead of showing up
  as run-time failures.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-002 Time base

- **Requirement:** AZOS shall count time in ticks of AZOS_TICK_US (625 us), minor frames of
  AZOS_TICKS_PER_MINOR ticks (10 ticks, 6.25 ms, 160 Hz) and major frames of
  AZOS_MINORS_PER_MAJOR minor frames (4, 25 ms, 40 Hz), advanced by a periodic timer interrupt, and shall make the time, tick, minor frame
  and major frame count available.
- **Rationale:** A fixed time base makes the schedule and every timing check deterministic.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-003 Time-triggered process release

- **Requirement:** AZOS shall release each enabled process at the tick and in the minor frames
  given by the static schedule table, in table order, and run it to completion, releasing no
  process whose partition is not in NORMAL mode.
- **Rationale:** A static, table-driven schedule can be analysed and tested before flight.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-004 Multi-rate scheduling

- **Requirement:** AZOS shall allow a process to run at a sub-multiple of the major-frame rate,
  set by a major-frame period and phase in addition to its minor-frame mask.
- **Rationale:** Slow functions run at their own rate without a second scheduler.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-005 Time partitioning

- **Requirement:** AZOS shall give each partition fixed tick windows that do not overlap those
  of any other partition, and shall release a partition's processes only inside its own
  windows.
- **Rationale:** One partition cannot take processor time from another, which allows software of
  different DALs on one processor.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-006 Execution budget monitoring

- **Requirement:** AZOS shall measure the execution time of every process release and report a
  budget error to the health monitor when it exceeds the process's configured budget.
- **Rationale:** An overrunning process is detected before it causes a frame overrun. AZOS does
  not pre-empt processes, so the overrun is detected when the process returns.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-007 Frame overrun detection

- **Requirement:** AZOS shall report a frame-overrun error to the health monitor when a tick
  arrives while the previous tick's work is still running or has not started, and shall still
  run the work of every tick signalled.
- **Rationale:** Lost time is detected and reported instead of silently shifting the schedule.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-008 Partition start, restart and stop

- **Requirement:** AZOS shall cold-start every partition when it starts, and shall warm-start
  (restart) or stop a partition on request of the health monitor or of that partition, applying
  a restart requested during a tick at the end of that tick.
- **Rationale:** A faulty partition can be recovered or isolated while the others keep running.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-009 Sampling ports

- **Requirement:** AZOS shall provide sampling ports, each holding the latest message from one
  source partition to one destination partition, and shall give the reader the age of the
  message and whether it is older than the port's refresh period.
- **Rationale:** Periodic data are passed between partitions with a freshness check.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-010 Queuing ports

- **Requirement:** AZOS shall provide queuing ports, each a first-in first-out queue of up to a
  configured number of messages from one source partition to one destination partition, and
  shall discard and report a message sent to a full queue.
- **Rationale:** Event data (such as maintenance commands) are passed without loss or
  reordering, and overflow is never silent.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-011 Port and partition access control

- **Requirement:** AZOS shall allow a port to be written only by its source partition and read
  only by its destination partition, and a partition's mode to be changed only by that
  partition or from outside all partitions; it shall refuse any other attempt and report port
  access violations to the health monitor.
- **Rationale:** Space partitioning at the interface: a partition can only reach the data it is
  configured to reach.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-012 Health monitor

- **Requirement:** AZOS shall handle every detected error with the rule configured for its error
  class and partition (or the module rules when no partition is concerned): ignore, log, restart
  the partition, stop the partition or reset the module, the action applying from a configured
  number of occurrences on, and shall make each handled error available to the application.
- **Rationale:** The reaction to every error is decided at design time and is the same every
  time, as in ARINC 653 health monitoring.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-013 Event log

- **Requirement:** AZOS shall record every logged error in a circular log of AZOS_LOG_DEPTH
  entries, each holding the major frame, minor frame, tick, partition, process, error class,
  action and detail, and shall let the application read it.
- **Rationale:** Errors can be analysed after the event and reported by the application's own
  fault management.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-014 Watchdog and release-sequence monitoring

- **Requirement:** AZOS shall service the hardware watchdog at the end of a major frame only when
  every critical process completed all the releases expected of it in that frame, shall report
  a sequence error for each shortfall, and shall not allow a critical process to be disabled.
- **Rationale:** A stalled or corrupted schedule leads to a watchdog reset instead of a silent
  loss of a critical function.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-015 Slack processing

- **Requirement:** AZOS shall run background (slack) processes of NORMAL partitions, round robin,
  in the time left in each tick after the time-triggered releases, starting no slack step once
  AZOS_SLACK_LIMIT_US of the tick has been used.
- **Rationale:** Background work such as memory tests uses spare time without delaying the
  schedule.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-016 Integrity checks

- **Requirement:** AZOS shall provide a CRC-32 (IEEE 802.3) service, a March C- RAM test service
  and a configuration check that recomputes the CRC of the configuration tables recorded at
  initialisation and reports any difference to the health monitor.
- **Rationale:** Corruption of memory or of the configuration is detected during operation.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-017 Execution statistics

- **Requirement:** AZOS shall keep, for every process, the release, overrun and missed-release
  counts and the last and largest execution time, and for the processor the last and largest
  minor-frame load, and shall make them and the kernel state available to the application.
- **Rationale:** Timing margins can be measured in test and monitored in operation.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-018 Static resource allocation

- **Requirement:** AZOS shall keep all its state in an instance provided by the caller and all
  port buffers in one pool of AZOS_PORT_POOL_BYTES laid out at initialisation, and shall
  allocate no memory after initialisation.
- **Rationale:** Memory use is fixed and known before flight; no allocation can fail in
  operation.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-020 Processor port

- **Requirement:** AZOS shall reach the processor only through a port interface that provides an
  execution clock, a watchdog service, a module reset service and optional critical-section
  services, and a host port shall provide these services on a desktop computer.
- **Rationale:** The kernel is independent of the processor; the host port lets the whole
  system run in simulation and test.
- **Allocation:** kernel, `ports/host`
- **DAL:** A

### HLR-AZOS-030 Module schedules

- **Requirement:** AZOS shall support up to AZOS_MAX_SCHEDULES module schedules, each selecting
  the schedule-table entries and slack processes that run and, optionally, its own partition
  tick windows, and shall check every schedule at initialisation against the rules of
  HLR-AZOS-001 and HLR-AZOS-005.
- **Rationale:** ARINC 653 Part 2 multiple module schedules: ground-only functions (maintenance)
  get their own time plan without changing the flight schedule.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-031 Module schedule change

- **Requirement:** AZOS shall let a partition with schedule-change authority request another
  schedule; the change shall take effect only at a major-frame boundary, after which the
  release accounting, watchdog monitoring and warm starts shall follow the new schedule.
- **Rationale:** A change in the middle of a major frame would break the time partitioning
  and the release-sequence monitoring.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-032 Module schedule status

- **Requirement:** AZOS shall give the active and next schedule, the number of schedules, the
  number of changes, the major frame of the last change and the schedule names.
- **Rationale:** ARINC 653 GET_MODULE_SCHEDULE_STATUS; the ground station shows the plan in use.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-035 Memory regions

- **Requirement:** AZOS shall accept a table of up to AZOS_MAX_REGIONS memory regions, each owned
  by one partition and readable by a configured set of others, reject at initialisation regions
  that are malformed or overlap each other, the AZOS instance or the port table, and decide for
  any partition and address range whether a read or write is allowed.
- **Rationale:** Space partitioning (ARINC 653, DO-178C robust partitioning): a partition's data
  is protected from the others.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-036 Memory protection unit hook

- **Requirement:** AZOS shall have the processor port program its memory protection unit for a
  partition each time a different partition is entered, and for no partition before any
  partition is started.
- **Rationale:** The hardware enforces space partitioning; switching only on a change of
  partition keeps the overhead low.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-037 Service buffer checks

- **Requirement:** Every AZOS port service shall check that the calling partition may read the
  message it passes and write every output it is given, and shall refuse the call
  (AZOS_E_ACCESS) and report a memory error otherwise.
- **Rationale:** A kernel service running with supervisor rights must not be used to read or
  write another partition's memory.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-038 Memory fault reporting

- **Requirement:** AZOS shall provide a buffer check service and a memory fault entry for the
  port's protection fault handler; both shall report a memory error to the health monitor
  attributed to the running partition and process with the region concerned.
- **Rationale:** A memory protection violation is handled by the health monitor like any other
  partition error.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-040 Stack monitoring

- **Requirement:** When the port provides stack services, AZOS shall measure the stack used by
  each release, keep the last value and the high-water mark of every process, and report a
  stack error when a release exceeds the process's stack budget.
- **Rationale:** Stack overflow is a common cause of memory corruption; measured margins are
  needed for the stack usage analysis.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-041 CBIT: processor known-answer tests

- **Requirement:** AZOS shall run, in slack time, known-answer tests of the processor: integer
  addition, subtraction, logic, shifts and rotation, multiplication and division (32 and 64
  bits, signed and unsigned), binary32 and binary64 arithmetic including denormals, NaN and
  infinity, and register bit patterns; a failure shall be logged with its own fault code and
  reported as a hardware error. A verification hook shall force one check to fail.
- **Rationale:** Continuous BIT of the processor (DO-254/ARP 4754A latent failure coverage).
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-042 CBIT: timer cross-check

- **Requirement:** When the port provides a reference clock independent of the tick, AZOS shall
  compare, in slack time, the AZOS time elapsed with the reference time elapsed and log a timer
  fault and report a hardware error when they differ by more than AZOS_CBIT_TIMER_TOL_US.
- **Rationale:** A drifting or stalled tick timer would corrupt every time-triggered function.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-043 CBIT: RAM, code and configuration

- **Requirement:** AZOS shall test, in bounded slack-time steps, all of its own RAM and every
  memory region with a non-destructive March C- test, and the code image and the configuration
  tables against CRC-32 references taken at initialisation; each failure shall be logged with
  its own fault code and reported (hardware, image or configuration error).
- **Rationale:** Continuous BIT detects latent memory faults and corruption of code or tables in
  operation, with full coverage over a measured cycle.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-044 CBIT: scheduling and results table

- **Requirement:** AZOS shall run the CBIT tests selected by the configuration, one bounded step
  per tick in the time left after the slack processes, in turn and no more often than each
  test's period, and shall keep for every test its period, verdict, last run time, runs,
  failures, completed full-coverage cycles, last cycle time, coverage and last failure detail.
- **Rationale:** The tests must not disturb the schedule; the results table shows that the
  tests run and how long full coverage takes.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-045 CBIT: watchdog

- **Requirement:** AZOS shall check, in slack time, that the watchdog is serviced once per major
  frame within a window of half to twice the major frame, as seen by AZOS and by the port's
  watchdog, and log a watchdog fault otherwise.
- **Rationale:** A watchdog serviced too often or never is a latent failure of the last line of
  defence.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-046 Partition processor time

- **Requirement:** AZOS shall measure the processor time used by each partition's releases and
  slack steps and give, for every partition, its last and largest share of a major frame and,
  for every process, its smallest, largest and average execution time.
- **Rationale:** Time partitioning is verified by measurement; the margins are shown to the
  crew and maintenance.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-047 CBIT: stacks and guard words

- **Requirement:** AZOS shall check, in slack time, the stack high-water mark of every process
  against its budget and the guard words at both ends of the AZOS instance, and log a stack
  fault (reporting a stack error for a damaged guard word).
- **Rationale:** Detects a stack that overflowed into neighbouring data and damage to the kernel
  state.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-048 CBIT: traps

- **Requirement:** When the port counts unexpected traps and exceptions, AZOS shall check the
  count in slack time and log a trap fault and report a hardware error for every increase.
- **Rationale:** An unexpected exception is evidence of a hardware or software fault even when
  it was recovered.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-050 Identification

- **Requirement:** AZOS shall reject a configuration that does not carry the expected format and
  shall give the kernel version, the configuration part number, the configuration CRC and the
  code image CRC.
- **Rationale:** Configuration management: the loaded software and tables can be identified on
  the aircraft (DO-178C 11.4, 11.16).
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-052 Host port services

- **Requirement:** The host port shall model the optional processor services on a desktop
  computer: memory protection checks, stack painting and measurement, the code image, a window
  of non-volatile memory, a reference clock and watchdog view from the simulator's backplane,
  and a trap counter for fault injection.
- **Rationale:** Every kernel function can be run and tested in simulation.
- **Allocation:** `ports/host`
- **DAL:** A

### HLR-AZOS-053 Byte-order helpers

- **Requirement:** AZOS shall provide services that load and store 16-, 32- and 64-bit unsigned
  values in little-endian and big-endian byte order at any byte address, whatever the
  processor's own byte order.
- **Rationale:** Records in non-volatile memory and on data links have one defined layout on
  every processor.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-054 Project types

- **Requirement:** The kernel and its ports shall use only the project types of azos_types.h
  (fixed-size integers, binary32 and binary64, boolean, character and size), mapped by each
  port's azos_port_types.h and checked for size and signedness at compile time, and shall
  provide a defined conversion of a 32-bit pattern to a signed value.
- **Rationale:** MISRA C Dir 4.6 and AUTOSAR Platform_Types: the size of every object is known
  and the same on every processor.
- **Allocation:** kernel, `ports/host`
- **DAL:** A

### HLR-AZOS-055 Fault record

- **Requirement:** AZOS shall record every fault in a record of eight fields: time (us), fault
  code, severity, source (module, partition, process), file ID, function (name in RAM, CRC-16
  of the name in non-volatile memory), line and a signed detail, each record protected by a
  CRC-16, and shall provide AZOS_FAULT to record a fault at the place of the call.
- **Rationale:** Maintenance must know exactly where and when each fault was detected.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-056 Active faults

- **Requirement:** AZOS shall log a fault only when it becomes active (first detection, or
  detection after it was cleared), keep a table of up to AZOS_FAULT_ACTIVE_MAX active faults
  with occurrence counts and first and last detection times, and let only authorised partitions
  or the supervisor clear faults and erase the log.
- **Rationale:** A fault that persists does not flood the log; its occurrences are still
  counted.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-057 Fault log overflow

- **Requirement:** When the RAM fault log of AZOS_FAULT_LOG_DEPTH records is full, AZOS shall
  overwrite the oldest record, count the overwritten records and log the overflow as a fault of
  its own; a full active-fault table shall also be logged as a fault.
- **Rationale:** The newest faults matter most; a lost record is never silent.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-058 Fault log persistence

- **Requirement:** When the port provides non-volatile memory, AZOS shall copy every fault record
  to a ring in it in slack time, one record per tick, write all pending records before a module
  reset, continue the ring after a restart, and let maintenance read the records back with
  their CRC checked.
- **Rationale:** Faults survive a reset or power loss for the maintenance read-out.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-059 Fault catalogue and file table

- **Requirement:** AZOS shall define every kernel fault code with its name, severity and meaning
  in one catalogue and every source file ID in one file table, accept an application catalogue
  of codes in the HAL and application ranges, log an unknown code as a fault of its own, and
  route every health-monitor error (detected by the kernel or reported by an application)
  through the fault log with a code that tells the detection point.
- **Rationale:** One central list of faults and files that all partitions and the ground station
  share.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-060 Parameter database

- **Requirement:** Every constant that sets the behaviour of the airborne software (rates, sizes,
  limits, thresholds, gains, persistence times, codes of interfaces) shall be defined once, in
  the parameter database (params/*.ini), with its type, value, unit, valid range, source and
  assurance level; the software shall be built with the values of that database, and the build
  shall stop when an integer parameter is outside its valid range.
- **Rationale:** One reviewed place for every value (in the spirit of a parameter data item,
  DO-178C 6.6 and 11.22): a value change is a change of one database entry, visible in review and
  in the configuration index, and an out-of-range value cannot reach the executable.
- **Allocation:** kernel, HAL, flight software (generated headers, docs/design/parameters.md)
- **DAL:** A

### HLR-AZOS-061 Fault catalogue database

- **Requirement:** Every fault code that the airborne software can log (kernel, HAL bus drivers,
  flight software) shall be defined once, in the fault catalogue database (faults/*.ini), with a
  code unique in its code space, a severity, a meaning, the subsystem and detection that raise
  it, the crew alert and the maintenance message; the code lists the software is built with
  shall be generated from that database.
- **Rationale:** One list of faults that the software, the maintenance read-out, the ground
  station and the documents share, so that a code means the same everywhere.
- **Allocation:** kernel, HAL, flight software (generated headers, docs/design/fault-catalogue.md)
- **DAL:** A

### HLR-AZOS-070 Execution clock and frame deadline

- **Requirement:** AZOS shall read every process and slack execution time from the port's
  execution clock and, when the port gives the age of the present tick in real time, shall check
  at the end of every tick's work that the age is not above the port's frame deadline (the tick
  period when the port gives none), and otherwise report a frame-overrun error to the health
  monitor with the fault code AZOS_FLT_DEADLINE and the age as detail.
- **Rationale:** A budget is a share of the processor, so it is measured on the clock the port
  says counts the processor's work; a missed frame is a fault whatever used the time. On a
  target the tick interrupt finds a late tick (HLR-AZOS-007); where the tick is not an interrupt
  (the host port) the deadline is checked on the real-time age instead, and the fault code
  tells the two detection points apart.
- **Allocation:** kernel
- **DAL:** A

### HLR-AZOS-071 Host execution clock: processor time

- **Requirement:** The host port's execution clock shall be the processor time used by the
  calling thread, in microseconds: on Windows the thread's cycle count divided by the rate of the
  time-stamp counter, measured against the performance counter when the port is initialised; on
  POSIX the thread's CPU-time clock. The processor time shall be read at the start of every
  release; between release starts it may be read at most once per 100 us of real time, with
  shorter stretches counted in real time. A release of up to 10 ms of processor time shall not
  be measured more than AZOS_PORT_HOST_EXEC_ERR_US (10 us) short of it.
- **Rationale:** On a desktop computer other programs take the processor from the simulator.
  Measured in real time, that time was charged to whichever process had been running and showed
  as budget overruns that the flight software did not cause. The thread's processor time
  charges a process with its own work only (docs/design/os-timing.md). Reading it is a system
  call; read at every use it made the scenario tests 36 % slower. A stretch shorter than 100 us
  cannot hide a preemption that makes a release exceed a budget (250 us or more). Reading it at
  each release start keeps the real time counted before the release, when the thread did not
  run, from being taken off the release. The time-stamp counter's rate is measured in real time
  because the thread's own cycles while it spins are fewer on a loaded host, which made the
  processor time run up to 30 % faster than real time.
- **Allocation:** `ports/host`
- **DAL:** A

### HLR-AZOS-072 Host frame deadline

- **Requirement:** When the simulator's backplane runs in real time, the host port shall give
  as tick age the real time since the backplane released the lane's present tick, and as frame
  deadline two major frames (50 ms); when it does not, the tick age shall be 0.
- **Rationale:** The real-time loop of the simulator catches up at most two major frames of
  simulated time and drops the rest, so a lane later than that has lost time it does not get
  back. The tests run the backplane as fast as the computer allows, where real time has no
  meaning for the flight software.
- **Allocation:** `ports/host`, `sim`
- **DAL:** A

### HLR-AZOS-073 Timing fault injection

- **Requirement:** On a command the simulator shall make a chosen lane's next IMU read (in the
  input process) either keep the processor busy for a given time (an overrun) or wait for a
  given real time without using the processor (a stall), from 1 us to 1 s.
- **Rationale:** Shows on the running simulator that the budget monitor sees processor time
  only and the deadline monitor real time, and that both detect a real fault.
- **Allocation:** `hal/sitl`, `sim`
- **DAL:** A

## 3 Hardware abstraction layer

### HLR-HAL-001 Platform independence

- **Requirement:** The flight software shall reach every device only through one table of HAL
  operations and a context pointer, and the HAL shall give the lane identity read from the
  lane's strapping.
- **Rationale:** The same application runs unchanged on every platform that provides the
  operations (simulator, bench, target).
- **Allocation:** `hal/include/hal.h`, `hal/sitl`
- **DAL:** A

### HLR-HAL-002 Device inputs with validity

- **Requirement:** Each HAL input service (IMU, AHRS, air data, radar altimeter, GNSS, inceptors,
  rotor speed, engines, actuator feedback, power, cockpit, engine monitoring, transmission and
  fuel system, magnetometer, flight-management route, obstacle list) shall return the latest
  data of its device and a status that tells whether the device reports them valid.
- **Rationale:** The application never uses data a device has declared invalid.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-003 Hardware test services

- **Requirement:** The HAL shall report a failed device through the status of its read service,
  and shall provide RAM, program-memory CRC, watchdog and I/O wrap-around test services.
- **Rationale:** Built-in test can check the hardware without knowing the platform.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-004 Latched cockpit pushbuttons

- **Requirement:** The HAL shall latch each cockpit pushbutton press until the cockpit discretes
  are next read.
- **Rationale:** A short press between two reads is not lost.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-005 Actuator and engine outputs

- **Requirement:** The HAL shall pass this lane's servo position commands, servo engage relay and
  auxiliary pump commands, and the engine fuel flow, fuel valve, ignition and starter commands,
  to the hardware.
- **Rationale:** All outputs that move the aircraft go through one defined interface.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-006 Cross-channel data link

- **Requirement:** The HAL shall broadcast a message of up to HAL_CCDL_MAX bytes from this lane
  on each of HAL_CCDL_CHANNELS CCDL channels, and shall return the latest message received from
  each lane on each channel.
- **Rationale:** The lanes exchange sensor data and commands for voting and monitoring.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-007 Data bus, maintenance port and non-volatile memory

- **Requirement:** The HAL shall send messages of up to HAL_BUS_MAX bytes on the display data bus,
  exchange text lines of up to HAL_MAINT_MAX bytes with the maintenance port, and read and write
  HAL_NVM_SIZE bytes of non-volatile memory, rejecting bus messages and memory accesses outside
  these limits.
- **Rationale:** Telemetry, maintenance and the fault log need these services.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-008 Crew annunciator outputs

- **Requirement:** The HAL shall drive the crew annunciators of the lane: the MASTER WARNING and
  MASTER CAUTION lamps and the aural alert generator, which sounds the alert it is given by
  message number.
- **Rationale:** The crew is alerted through a path that does not pass through the displays.
- **Allocation:** `hal/sitl`
- **DAL:** B

### HLR-HAL-020 ARINC 429 sensor interfaces

- **Requirement:** The HAL shall receive the AHRS, the air data computer, the radar altimeter and
  the GNSS receiver on four ARINC 429 receivers (100 kbit/s, the radar altimeter 12.5 kbit/s),
  decode every label of the catalogue in `docs/icd/avionics-buses.md` bit-exactly from its 32-bit
  word (label bit-reversed in bits 1-8, SDI in bits 9-10, BNR, BCD or discrete data, SSM in bits
  30-31, odd parity in bit 32), and transmit the lane's maintenance word (label 350) on its
  ARINC 429 output.
- **Rationale:** The sensors are separate line-replaceable units with standard digital outputs;
  the decoding must match the transmitters' word layouts exactly.
- **Allocation:** `hal/drivers` (a429, bus_icd), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-021 ARINC 429 receive validation

- **Requirement:** The HAL shall accept an ARINC 429 word only with odd parity, a label in the
  receiver's catalogue, its own installation's SDI and BCD digits not above 9; it shall declare
  a label's data invalid while its SSM is failure warning, no computed data or functional test,
  or when the label has not been refreshed within three transmit intervals; each rejected word,
  SSM onset and timeout onset shall be reported with its own fault code. For the radar
  altimeter it shall report a fresh label with no computed data apart from the other causes.
- **Rationale:** Corrupt, misrouted, failed or stale sensor data must not reach the voters, and
  the maintenance crew must see which check found it. A radar altimeter sends no computed data
  when it has no track, above its range, which is not a failure (HLR-FCS-136).
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-022 CAN and ARINC 825 interface

- **Requirement:** The HAL shall exchange the actuator, engine, drive-train, fuel and route
  messages on the lane's own CAN 2.0B buses (HLR-HAL-060) using 29-bit ARINC 825 identifiers
  (LCC, FID, LCL, PVT, DOC and RCI = lane) and big-endian 16-bit fields, and shall reject a frame
  whose identifier is not in the catalogue, whose RCI is another lane's or whose length is not
  the catalogue length.
- **Rationale:** Buses per lane keep a failed lane or bus from affecting the other lanes'
  actuator channels; standard identifiers give deterministic arbitration priorities.
- **Allocation:** `hal/drivers` (can, bus_icd), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-023 CAN end-to-end protection

- **Requirement:** Every CAN message shall carry in byte 0 a CRC-8/SAE-J1850 over its 16-bit data
  ID (DOC | RCI << 14) and bytes 1 onwards, and in the low nibble of byte 1 an alive counter
  0..14; the receiver shall reject a wrong CRC, a repeated counter and a counter jump of more
  than two, accept one lost message, and report each case with its own fault code.
- **Rationale:** The CAN CRC does not protect against a masquerading, stuck or repeating node or
  corruption inside a controller.
- **Allocation:** `hal/drivers` (e2e, crc), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-024 CAN node data validity

- **Requirement:** The HAL shall declare the data of an MCE, engine, drive-train or fuel message
  invalid when no payload of it was accepted within three transmit intervals or the node's valid
  flag is clear, and report the onset of each condition.
- **Rationale:** Stale or self-declared invalid node data must be excluded like an invalid sensor.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-025 CCDL framing

- **Requirement:** The HAL shall send each CCDL message on the lane's RS-422 link (10 Mbit/s, 8N1)
  as an HDLC-like frame (flag 0x7E, escape 0x7D with XOR 0x20, address 0xA0 + lane, control 0x03,
  channel, message, CRC-32 least significant byte first) and deliver only frames with a correct
  CRC, the sending lane's address, the control and channel fields and a valid length, reporting
  CRC errors, aborts, short frames, address and format errors and overruns each with its own
  code.
- **Rationale:** The cross-lane link must not pass a corrupt or misdirected message to the voters.
- **Allocation:** `hal/drivers` (hdlc, crc), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-026 SPI inertial and magnetic sensors

- **Requirement:** The HAL shall read the IMU with a 22-byte burst (16-bit big-endian words and a
  16-bit sum checksum) and the magnetometer with a 15-byte frame protected by a CRC-16/CCITT every
  10 ms, and shall declare the data invalid and report when the transfer fails, the check fails,
  the IMU diagnostic flags are set or the IMU sample counter stops.
- **Rationale:** The inertial data drive the inner loops; a corrupt or frozen sample must not be
  used.
- **Allocation:** `hal/drivers` (spi), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-027 SPI analogue inputs

- **Requirement:** The HAL shall read the inceptor demodulators, the hydraulic pressure
  transducers and the RVDT excitation monitor from a 30-byte ADC frame (eight 24-bit channels,
  CRC-16/CCITT) once per timer value, and declare the inceptors invalid and report when the frame
  fails its CRC or status or the excitation is out of range.
- **Rationale:** A failed converter or excitation must not be read as a pilot input.
- **Allocation:** `hal/drivers` (spi), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-028 I2C board devices

- **Requirement:** The HAL shall read the board temperature sensor (TMP117), the power monitor
  (INA226: rail voltage and lane current) and the FRAM over I2C at 400 kHz, retry a transaction
  that is not acknowledged twice, check the device identities, and report every retry, failed
  transaction, out-of-range reading and pair of disagreeing voltage readings.
- **Rationale:** Board health and the non-volatile memory depend on this bus.
- **Allocation:** `hal/drivers` (i2c), `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-029 Non-volatile memory in FRAM

- **Requirement:** The HAL shall keep the lane's non-volatile memory in the FRAM, accessed in
  transactions of at most 64 bytes, and shall know the CRC-32 of every 1 KiB page from start-up
  and after each write.
- **Rationale:** The fault log and configuration survive power cycles; their corruption must be
  detectable.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-030 Command outputs on the buses

- **Requirement:** The HAL shall send every servo and engine command as an end-to-end protected
  CAN message each time it is called (once per minor frame) and set the engage-relay and pump
  discrete outputs; a command that cannot be queued shall be reported.
- **Rationale:** The actuators and engines detect a lost or frozen command stream from the
  counter and their command timeout.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-031 Discrete inputs and outputs

- **Requirement:** The HAL shall read the cockpit switches, weight-on-wheels, the engage-relay
  read-back and the two contacts of each engine switch from the discrete inputs, measure rotor
  speed from the period of the phonic-wheel pickup, drive the relays and annunciators through
  the discrete outputs, and report an engine switch with both contacts closed for
  BP_DIN_BOTH_READS reads in a row (keeping its last valid position) and a rotor pickup without
  signal.
- **Rationale:** Discrete signals have no message checks; plausibility checks replace them.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-032 Actuator motor control electronics

- **Requirement:** For each of the four actuators the lane shall exchange with its own MCE
  channel on CAN-A a servo command (position, engage and reset requests) every minor frame and
  two statuses, each once per minor frame (HLR-HAL-062), and shall give the servo positions as
  valid feedback only while status 1 of all four channels is valid.
- **Rationale:** Each actuator has one channel per lane so that a lane, its bus or its channel
  can fail without affecting the others; the force-fight level shows disagreement between
  channels.
- **Allocation:** `hal/drivers` (bus_icd), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-033 GNSS position words

- **Requirement:** The HAL shall assemble latitude and longitude from a coarse word (20 bits and
  sign) and a fine word (11 bits) of one output burst into a 32-bit angle with a least
  significant bit of 180 / 2^31 degrees, and shall not use a fix whose words come from different
  bursts, reporting it.
- **Rationale:** A position assembled from words of two fixes can be wrong by the distance moved
  between them.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-034 Check sequences

- **Requirement:** The CRC-8/SAE-J1850, CRC-15/CAN, CRC-16/CCITT-FALSE and CRC-32/ISO-HDLC
  functions shall give the check values of the CRC catalogue for the nine ASCII bytes
  "123456789" (0x4B, 0x059E, 0x29B1 and 0xCBF43926).
- **Rationale:** Every message check depends on the same, standard, algorithms as the devices.
- **Allocation:** `hal/drivers` (crc)
- **DAL:** A

### HLR-HAL-035 Bus fault reporting

- **Requirement:** The HAL shall report every detected bus or device failure with its own fault
  code, a severity, a source, the detecting file, function and line, the time and a detail word;
  it shall count every detection per code and keep the last 64 records, recording a repeated
  code at most every 100 ms.
- **Rationale:** No failure is detected silently; maintenance can tell which check found it.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-036 Continuous built-in test of the buses

- **Requirement:** The HAL shall run continuous built-in tests at fixed periods (10 ms, 100 ms or
  1 s) with persistence: ARINC 429 parity and SSM rates and label refresh, CAN controller error
  state (error passive, bus-off), E2E error rate, message refresh and bus load (70 %), CCDL frame
  error rate, IMU, ADC and magnetometer SPI checks and I2C failures; it shall keep for each test
  its runs, fails, last run, level and detail, and a failing test shall report its own code.
- **Rationale:** Degrading buses are found before they cause a loss of data.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-037 Wrap-around tests

- **Requirement:** The HAL shall check that its ARINC 429 maintenance word comes back unchanged on
  the wrap-around receiver within three transmit intervals, and that the CAN frames it sends are
  received back by its controller, and shall report a failure of either.
- **Rationale:** The lane's own transmitters are tested in operation.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-038 Board monitoring

- **Requirement:** The HAL shall warn above 85 deg C and fail above 105 deg C board temperature,
  warn outside 24-30.5 V and fail outside 22-32 V rail voltage, warn above 2.5 A and fail above
  3 A lane current, and fail when an NVM page read back does not match its CRC.
- **Rationale:** Overheating, a failing supply or corrupt memory is reported before it causes a
  lane failure.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-039 Raw sensor and drive-train data

- **Requirement:** The HAL shall give the raw air data, IMU status and magnetometer field, MCE
  statuses, engine monitoring, drive-train, fuel, route and obstacle data to the flight software
  only through its read operations (air, IMU, magnetometer, actuator feedback, engine monitoring,
  drive train, fuel, route and obstacle reads), each decoded from the bus messages that carry it
  (HLR-HAL-061 to HLR-HAL-065, HLR-HAL-068), with no other path from the devices to the lane.
- **Rationale:** Air data, heading, engine and drive-train monitoring and the flight management
  use these signals; one checked path means no signal bypasses the bus checks.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-040 Actuator bus commands

- **Requirement:** The HAL shall send to the lane's Motor Control Electronics (MCE) channel of
  each actuator, with the lane's servo commands, one actuator-bus command per actuator
  (`hal_mce_cmd_t`: position command, engage and reset requests) as the servo command frame on
  CAN-A (HLR-HAL-062).
- **Rationale:** Each lane drives one channel of every actuator over its own actuator bus; the
  frame's end-to-end protection gives freshness and integrity.
- **Allocation:** `hal/drivers` (mce_icd), `hal/sitl`
- **DAL:** A

### HLR-HAL-041 Actuator bus statuses

- **Requirement:** The HAL shall deliver to the lane, with the actuator feedback, the status of
  the lane's MCE channel of each actuator decoded from its status frames (`hal_mce_status_t`:
  status 2 frames accepted, frames rejected in a row, channel state, discretes, intra-actuator
  link bits, BIT word, ram position, position command and current; HLR-HAL-062).
- **Rationale:** The lane judges freshness and integrity from the accepted and rejected counts
  (HLR-FCS-171).
- **Allocation:** `hal/drivers` (mce_icd), `hal/sitl`
- **DAL:** A

### HLR-HAL-050 Inceptor cue output

- **Requirement:** The HAL shall provide an inceptor cue output that drives the feel hardware of
  the active inceptors of the lane with a collective soft-stop lever position (0..1, 1 meaning
  no stop), a collective detent lever position (0..1, negative meaning no detent), a cyclic and
  pedal shaker level (0..1), the shaker sources, the limit giving the soft stop, a
  one-engine-inoperative flag and a validity flag; a platform without active inceptors shall
  leave the output out of its operations.
- **Rationale:** Tactile cues from the flight computers reach the pilot's hands through the
  same HAL boundary as the other outputs, so that the flight software does not depend on the
  inceptor hardware.
- **Allocation:** `hal/include`, `hal/sitl`
- **DAL:** A

### HLR-HAL-051 Inceptor cue range check and reporting

- **Requirement:** The HAL shall reject an inceptor cue whose soft stop or shaker level is
  outside 0..1 or whose detent is above 1, keep the last accepted cue, count the rejection
  and return HAL_E_PARAM, and it shall count every accepted cue.
- **Rationale:** Out-of-range cues would drive the feel actuators past their travel; the
  counters let the platform and the tests see both outcomes.
- **Allocation:** `hal/sitl`
- **DAL:** A

### HLR-HAL-060 Bus assignment of each lane

- **Requirement:** Each lane shall have two CAN 2.0B buses: CAN-A at 1 Mbit/s carrying only the
  servo commands to and the statuses from the lane's channel of each actuator MCE, and CAN-B at
  500 kbit/s carrying the engine commands and the engine interface unit, drive-train
  monitoring unit, fuel quantity unit and mission data loader messages. A message shall travel
  only on the bus of its catalogue entry, and each bus shall have its own controller, error
  counters, faults and CBIT results.
- **Rationale:** The actuator loop does not share its bus with slower airframe traffic; a
  babbling or failed engine, gearbox, fuel or loader node cannot delay or block a servo command.
- **Allocation:** `hal/drivers` (bus_icd), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-061 Engine monitoring, drive-train and fuel data over CAN-B

- **Requirement:** The HAL shall give the engine monitoring data (N2, fuel flow, fuel pressure,
  oil temperature, chip and filter-bypass flags), the drive-train data (gearbox oil pressure and
  temperatures, chip flags, rotor and tail shaft vibration, gearbox torque) and the fuel data
  (three tank quantities, low-level, boost and transfer pump switches) only from the CAN-B
  messages that carry them (engine data 2 and 3, drive train 1 to 3, fuel 1 and 2), and shall
  return them as valid only while every message used is fresh, has passed its end-to-end check
  and carries its node's valid flag.
- **Rationale:** These signals reach the flight software through the same checked path as every
  other bus signal; a stale or failed node is excluded like a failed sensor.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-062 Actuator-bus protocol

- **Requirement:** The servo command (position, engage and reset requests) and the two MCE
  status messages (status 1: LVDT position, command echo, current and LVDT-valid flag; status 2:
  BIT word, channel state, intra-actuator link bits and discretes), each sent once per minor
  frame on CAN-A with end-to-end protection, shall be defined once and encoded and decoded by
  one set of functions used by both the lane's HAL and the MCE. The MCE shall accept a command
  only when its end-to-end check passes (a counter jump re-synchronising) and its position is
  within 1.05; the HAL shall give for each channel the latest accepted status, the number of
  status 2 messages accepted and the number of status messages rejected in a row.
- **Rationale:** One definition on both sides removes the risk of the two ends of the link
  disagreeing on a field; the lane judges freshness and integrity from the accepted count and
  the reject count (HLR-FCS-171).
- **Allocation:** `hal/drivers` (mce_icd, e2e), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-063 Raw air data

- **Requirement:** The HAL shall give the total and static pressures (labels 242 and 246, 20-bit
  BNR, 50 Hz), the total air temperature (211, 10 Hz) and the pitot and air temperature probe
  heater currents (263 and 264, 5 Hz) from the air data module's ARINC 429 words with the
  computed air data, and only while all of them are valid.
- **Rationale:** The flight software computes air data from the raw pressures and monitors the
  probe heaters; these values need the same parity, SDI, SSM and refresh checks as the
  computed data.
- **Allocation:** `hal/drivers` (a429, bus_icd), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-064 IMU status and magnetometer

- **Requirement:** The HAL shall give with the IMU rates and accelerations the IMU temperature,
  its saturation, temperature and built-in-test status bits and its self-test result, all from
  the checked SPI burst; and it shall give the magnetic field from the last magnetometer frame
  that passed its CRC, valid while that frame is at most 30 ms old and the device does not
  report a failure.
- **Rationale:** The heading and sensor monitors need these values, from the same checked
  transfers as the inertial data.
- **Allocation:** `hal/drivers` (spi), `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-065 Flight-management route over CAN-B

- **Requirement:** The HAL shall assemble the flight-management route from the mission data
  loader's route segments on CAN-B (five bytes of the route serialisation per segment, in turn),
  restart the assembly and report it when a segment is out of order, forget the route when the
  loader holds none, and give the route only while the route message is fresh and a complete
  route has been assembled.
- **Rationale:** The route reaches the lanes over a checked bus like any other data; its own
  CRC (HLR-FCS-121) is checked by the flight management.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-066 Bus load

- **Requirement:** The worst-case load of every bus and link of a lane (each ARINC 429 receiver,
  the lane's ARINC 429 transmitter, CAN-A, CAN-B and the lane's CCDL transmitter) computed from
  the message schedule tables with every frame at its longest (CAN fully stuffed, CCDL with
  every byte escaped) shall not exceed 50 %.
- **Rationale:** Margin for growth and for retransmissions after errors; the analysis uses the
  same tables as the encoders, so a change to a message is checked at once.
- **Allocation:** `hal/drivers` (bus_icd, hdlc)
- **DAL:** A

### HLR-HAL-067 Maintenance word pages

- **Requirement:** The lane shall send on its ARINC 429 output the maintenance word (label 350)
  every 50 ms in two pages in turn, each with a 2-bit sequence count, the page number and the
  results of 16 CBIT tests (page p: tests 16 p to 16 p + 15), so that every CBIT test is reported
  at 10 Hz.
- **Rationale:** A single word has room for 16 results only; with 17 tests (0 to 16) the NVM
  page check would otherwise never reach the maintenance recorder.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-068 Obstacle list over CAN-B

- **Requirement:** The HAL shall assemble the obstacle list (up to 32 obstacles, each a box or a
  vertical cylinder with its centre, half sizes, heading, bottom and top, uploaded with a route
  under the route's upload number) from the mission data loader's obstacle segments on CAN-B
  (five bytes of the list serialisation per segment, in turn); it shall restart the assembly and
  report it when a segment is out of turn, forget the list when the loader holds none, refuse and
  report a list whose header announces more than 32 obstacles, whose CRC-32 is wrong or whose
  values fail the checks of HLR-HAL-069, and give the list only while the obstacle message is
  fresh, a list has been accepted and none has been refused since.
- **Rationale:** The obstacle list reaches the lanes over a checked bus like the route; a list
  that fails its checks is not used at all, so the flight software never plans around part of a
  list or a corrupted obstacle. An empty list is a valid upload (no obstacles known).
- **Allocation:** `hal/drivers` (obst_icd, bus_icd), `hal/sitl` (hal_sitl_bus)
- **DAL:** B

### HLR-HAL-069 Obstacle list serialisation and checks

- **Requirement:** The obstacle list shall be serialised, its CRC-32 computed and its values
  checked by one set of functions used by the HAL, the mission data loader and the flight
  software: header (upload number, count), each obstacle (kind, north, east, half length, half
  width, heading, bottom, top, group), then the CRC-32 (ISO-HDLC) of every byte before it,
  integers least significant byte first and floats as their IEEE-754 bits. A list shall pass the
  checks only when its count is at most 32 and every obstacle has a known kind, a finite centre
  within 200 km of the origin, half sizes above 0 and at most 5 km, a heading from 0 to below
  360 deg, a bottom at or above -1000 m, a top at or below 10000 m and a top above its bottom.
- **Rationale:** One definition on both ends removes the risk of the loader and the lanes
  disagreeing on a field; the range checks keep a corrupted or wrong value out of the planner.
- **Allocation:** `hal/drivers` (obst_icd)
- **DAL:** B

### HLR-HAL-080 Electrical power system data

- **Requirement:** The HAL shall give each lane the aircraft's electrical power system as its
  monitor sends it on CAN-B every 200 ms, one value per message at the lowest priority of the
  bus: the voltages of DC BUS 1, DC BUS 2, the essential bus and the battery bus, the generator
  1, generator 2 and battery currents (battery positive when discharging), the battery state of
  charge and a status word (each generator on line, battery connected, each bus tie closed, each
  shed bus connected, external power connected, a contactor held open by its protection). The
  data shall be valid only while the nine messages are fresh and carry their data-valid flag.
- **Rationale:** The crew alerts of the electrical system and the battery endurance are computed
  by the flight computers; the data reach them like every other signal, through a checked bus
  message (HLR-HAL-023, HLR-HAL-024).
- **Allocation:** `hal/sitl` (hal_sitl_bus), `hal/drivers` (bus_icd)
- **DAL:** B

### HLR-HAL-081 Lane supply voltage

- **Requirement:** The power read of the HAL shall give the voltage at the input of the lane's
  own power supply (the bus that feeds the lane), sampled at each call, so that a lane running on
  its hold-up energy sees the loss of its supply in the frame in which it happens.
- **Rationale:** Ride-through and orderly shutdown (HLR-FCS-271, HLR-FCS-272) need the input
  voltage, not the regulated voltage behind the hold-up reservoir.
- **Allocation:** `hal/sitl` (hal_sitl_bus)
- **DAL:** A

### HLR-HAL-082 Backup state of the motor control electronics

- **Requirement:** The status of each MCE channel given by the HAL shall say whether the channel
  is in backup mode (it follows the backup control unit instead of its lane) and whether it
  receives valid command frames from the backup control unit, as two bits of the link word of the
  MCE status 2 message.
- **Rationale:** A lane must know that the backup control unit has taken the actuators, so that
  it stands down and tells the crew, and that the backup is available at all.
- **Allocation:** `hal/drivers` (mce_icd)
- **DAL:** A
### HLR-HAL-100 Sensed-obstacle report serialisation

- **Requirement:** The sensed-obstacle report of the vision computer shall be serialised, its
  CRC-32 computed and its values checked by one set of functions used by the vision computer, the
  lanes' HAL and the simulator's link monitor: header (layout version, message counter, frame
  counter, exposure time, age, status, obstacle count: 17 bytes), each obstacle (identity,
  confidence, flags, age, latitude and longitude codes, half length, half width, heading, top: 28
  bytes), then the CRC-32 (ISO-HDLC) of every byte before it, integers least significant byte
  first and floats as their IEEE-754 bits, at most 8 obstacles (245 bytes). It shall be sent on
  the vision computer's RS-422 link to each lane (1 Mbit/s, 8N1) as an HDLC-like frame of
  address 0xB0 and channel 0 (HLR-HAL-025 framing).
- **Rationale:** One definition on both ends removes the risk of the sender and the receivers
  disagreeing on a field; the CAN-B bus has no room left for it (avionics-buses.md section 12).
- **Allocation:** `hal/drivers` (vis_icd, hdlc): run by the lanes and by the vision computer
  (`apps/vision`, DAL C), which uses the same code
- **DAL:** B

### HLR-HAL-101 Sensed-obstacle report checks

- **Requirement:** A received report shall be accepted only when its length is the one its
  obstacle count gives, its count is at most 8, its CRC-32 is right, its layout version is 1 and
  every obstacle has an identity from 1 to 255 not used by another obstacle of the report, a
  latitude within the poles, half sizes above 0 and at most 1500 m, a heading from 0 to below
  180 deg, a top from -1000 m to 10000 m, a confidence of at most 100 % and no unknown flag; the
  first failed check shall be given with the index of the obstacle that failed it.
- **Rationale:** The flight computers must not trust the vision computer blindly: a corrupted or
  absurd report is refused whole, before any of it reaches the planner.
- **Allocation:** `hal/drivers` (vis_icd): the lanes' check of data from a DAL C unit
- **DAL:** B

### HLR-HAL-102 Vision link receiver

- **Requirement:** The lane HAL shall receive the vision computer's link (RS-422, 1 Mbit/s,
  8N1) through its own UART receive FIFO, deframe it (HLR-HAL-025) and keep the information
  field of the last good frame of address 0xB0, control 0x03 and channel 0 that is at most 256
  bytes long, with the number of such frames since start; every other frame end shall be counted
  as refused. It shall give the latest report and both counts on request (vis_recv), and say
  when no report has been received.
- **Rationale:** The lanes judge the link by the reports themselves (HLR-FCS-300): the frame
  count tells a new report from the one already checked, so a report that stops coming is seen
  as silence, not as a repeated report.
- **Allocation:** `hal/sitl` (hal_sitl_bus.c)
- **DAL:** B

## 4 FCS: lane architecture

### HLR-FCS-001 Partitioned lane software

- **Requirement:** Each lane shall run the flight software as four AZOS partitions (P0 FCS, P1
  ENGINE, P2 HEALTH, P3 IO) on a fixed schedule table, with the flight and engine control
  processes released every 6.25 ms minor frame (160 Hz), and with data passing between partitions only
  through AZOS ports.
- **Rationale:** Functions of different criticality are separated so that each can be
  developed and verified at its own DAL.
- **Allocation:** lane configuration (`fcs_lane.c`), all partitions
- **DAL:** A

### HLR-FCS-002 Triplex lanes with dissimilar control laws

- **Requirement:** The flight control computer shall have three lanes running the same software
  except for the control-law implementation, which shall differ between lanes: floating point
  with forward-Euler integration in lane A, Q16.16 fixed point in lane B, and a state-space form
  with trapezoidal integration in lane C.
- **Rationale:** Three lanes tolerate one lane failure; dissimilar control-law code makes it less
  likely that one coding error affects all lanes.
- **Allocation:** lane configuration, P0
- **DAL:** A

### HLR-FCS-003 Lane state

- **Requirement:** Each lane shall be in state PBIT from power-up until its power-up BIT ends,
  then OPERATE if the BIT passed and FAILED if it failed; it shall become FAILED when it latches
  a self-detected fault and return to OPERATE only on an FCC reset with the power-up BIT passed.
- **Rationale:** The lane state decides whether the lane may drive the servos and is reported to
  the crew.
- **Allocation:** P0
- **DAL:** A

## 5 FCS: sensors, voting and CCDL

### HLR-FCS-010 Sensor acquisition and exchange

- **Requirement:** Every minor frame each lane shall read its own sensors and cockpit discretes,
  send them with a counter and a CRC-32 to the other lanes over the CCDL, and accept a message
  from another lane only when it is intact, comes from the expected lane and carries a counter
  later than that of the last message accepted (after the link has been lost, any new counter,
  so that a restarted lane is taken back).
- **Rationale:** Every lane votes on the same set of sensor data; corrupt, repeated, replayed or
  out-of-order messages are not used.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-011 Sensor value voting

- **Requirement:** Each lane shall vote each sensor group from the sensors taking part: the
  middle value of three, the mean of two, the value of one; angles shall be voted correctly
  across the 0 / 2 pi wrap.
- **Rationale:** One erroneous sensor cannot pass to the control laws.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-012 Sensor failure detection and isolation

- **Requirement:** With three sensors taking part, each lane shall latch as failed a sensor that
  differs from the voted value by more than the group threshold for VOT_SENSOR_PERSIST (100 ms,
  16) consecutive frames, shall exclude failed, invalid and non-finite sensors from the vote, and
  shall declare a group valid while at least one sensor takes part. The hydraulic pressures, the
  power-bus voltage and the cockpit selections received over the CCDL shall be voted, monitored
  and excluded in the same way, each with its own threshold.
- **Rationale:** A failed sensor is removed so that a second failure can still be handled.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-013 Discrete signal voting

- **Requirement:** Each lane shall majority-vote the weight-on-wheels, maintenance and direct-law
  switches and the cockpit pushbuttons over the fresh lane messages, and take the middle
  position of each engine control switch. With three lanes taking part, a lane whose discrete,
  or pushbutton word, differs from the vote for VOT_DISCRETE_PERSIST (1 s) shall have that input
  latched failed and excluded from the vote.
- **Rationale:** All lanes act on the same discrete inputs, one failed switch contact cannot
  change a mode, and a contact that stays wrong is found before a second failure.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-014 Output command voting

- **Requirement:** Each lane shall send its servo commands to the other lanes over the CCDL every
  minor frame and drive its servos with the value vote of the commands of the engaged lanes that
  are not voted out (its own command when no lane takes part).
- **Rationale:** The servos receive the same command from every healthy lane, and one faulty
  lane is outvoted.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-015 Cross-lane monitoring

- **Requirement:** Each lane shall vote failed a lane whose CCDL link has failed, or whose command
  differs from the vote by more than VOT_OUTPUT_THRESHOLD (0.06) for VOT_OUTPUT_PERSIST (50 ms, 8)
  consecutive frames, and a lane voted failed by both other lanes shall be voted out until an FCC reset.
- **Rationale:** A faulty lane is found and removed by the healthy lanes.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-016 Lane self-monitoring and output engagement

- **Requirement:** Each lane shall close its servo engage relay only while it is OPERATE with no
  latched self-detected fault, and shall latch a self-detected fault when its own command
  miscompares with the vote, when it is voted out, or when the read-back of its servo drive
  differs from its command (wrap-around monitor).
- **Rationale:** A lane that knows or is told it is faulty disconnects itself from the servos.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-017 Lane equalisation

- **Requirement:** Each lane shall keep its control-law state consistent with the other lanes by
  equalising its integrators to the vote of the integrators of the lanes in the output vote,
  computing protection limits from the voted servo command, and, with no lane engaged in flight,
  tracking the voted servo positions. A disengaged lane shall also take the vote of the engaged
  lanes' guidance states (velocity-loop integrators and commands, position, altitude, heading
  and speed references).
- **Rationale:** Integrators of different lanes would otherwise drift apart and trip the output
  monitors; tracking gives a bumpless engagement.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-018 FCC reset and re-engagement

- **Requirement:** An FCC RESET pressed by the crew shall clear each lane's latched faults and
  vote-outs, after which a lane shall re-engage only once its command has agreed with the vote
  for VOT_REENGAGE_FRAMES (1 s), or at once when no other lane is engaged.
- **Rationale:** A lane disconnected by a transient can be recovered by the crew, but only if it
  is shown to agree with the others.
- **Allocation:** P0; P2 counts the FCC RESET presses
- **DAL:** A

## 6 FCS: navigation

### HLR-FCS-020 Attitude and angular rates

- **Requirement:** Each lane shall provide attitude and heading from the voted AHRS and body
  rates from the voted IMU, valid only while those groups are valid, with angles kept in their
  defined ranges.
- **Rationale:** The control laws need attitude and rates and must know when they are lost.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-021 Velocity and position

- **Requirement:** Each lane shall provide position, north-east velocity, velocity in the heading
  frame and ground speed from a complementary filter of the inertial accelerations corrected
  toward the voted GNSS (HLR-FCS-114), valid while the GNSS has been used within the last 5 s.
- **Rationale:** Translational rate command, position hold and navigation need velocity and
  position.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-022 Altitude and vertical speed

- **Requirement:** Each lane shall estimate altitude and vertical speed with a complementary
  filter that integrates the vertical acceleration and is corrected toward the GNSS altitude
  and vertical speed (below 50 m radar height, toward a ground elevation estimate plus the radar
  height), or toward the barometric values corrected for their bias without GNSS.
- **Rationale:** The vertical axis needs a smooth, low-lag vertical speed.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-023 Height above ground, airspeed and load factor

- **Requirement:** Each lane shall provide height above ground (the radar altimeter when valid and
  in range, otherwise as HLR-FCS-134), airspeed (calibrated airspeed from the raw pressures;
  while it is declared unreliable, the airspeed predicted from the velocity and wind; without
  either, ground speed) and load factor.
- **Rationale:** Landing, autorotation, flight phases and protections depend on these values.
- **Allocation:** P0
- **DAL:** A

## 7 FCS: modes, phases and laws

### HLR-FCS-030 Pilot inceptor shaping

- **Requirement:** The FCS shall apply a dead band to the cyclic and pedal inputs, and shall map
  the collective lever to a vertical-speed command that is zero inside a centre detent and
  rises linearly to CLIMB_MAX at full up and to -DESC_MAX at full down.
- **Rationale:** Small unintended inputs give no command, and the lever centre is a defined
  hands-off position.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-031 Flight phase

- **Requirement:** Each lane shall determine the flight phase every minor frame (POWER_UP, PBIT,
  PBIT_FAIL, MAINTENANCE, GROUND_OFF, ENGINE_START, GROUND_IDLE, GROUND_RUN, SHUTDOWN, TAKEOFF,
  HOVER, FORWARD_FLIGHT, LANDING, AUTOROTATION) from the BIT status, maintenance mode, weight on
  wheels, engine states, rotor speed, height and vertical speed.
- **Rationale:** Modes, monitors and alerts depend on the phase of flight.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-032 Control law selection and reversion

- **Requirement:** Each lane shall select DIRECT law when the pilot selects it or the body rates
  are invalid, otherwise DEGRADED law when the attitude is invalid, otherwise NORMAL law; a
  reversion from NORMAL shall be kept until an FCC reset finds the conditions for NORMAL
  restored.
- **Rationale:** The aircraft stays controllable with reduced sensor data, and the law does not
  toggle on an intermittent fault.
- **Allocation:** P0
- **DAL:** A

## 8 FCS: guidance and control laws

### HLR-FCS-033 Low-speed velocity command and position hold

- **Requirement:** In NORMAL law at low speed with valid velocity, the cyclic shall command ground
  velocity (translational rate command), and with the cyclic centred position hold shall engage
  near the hover; without valid velocity the cyclic shall command attitude.
- **Rationale:** Low workload near the ground and in the hover, with a fall-back when GNSS
  velocity is lost.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-034 Forward-flight mode

- **Requirement:** The FCS shall enter forward-flight mode when airborne above 15 m/s and leave
  it below 10 m/s or on the ground, the speed being that of HLR-FCS-240 and HLR-FCS-241; in
  this mode the longitudinal cyclic shall change a speed reference held by the velocity loop and
  the lateral cyclic shall command bank angle.
- **Rationale:** At speed the pilot sets a speed and a turn instead of a ground velocity.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-035 Heading hold and turn coordination

- **Requirement:** The FCS shall command yaw rate from the pedals at low speed, coordinate turns in
  forward flight, and hold the present heading when the controlling inceptor is centred.
- **Rationale:** Heading stays where the pilot left it, and turns at speed need no pedal.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-036 Vertical axis control

- **Requirement:** The FCS shall control the collective in one of the heave modes: vertical-speed
  command from the lever, altitude hold with the lever in the detent, ground mode on the
  ground, and direct lever control when altitude is not valid.
- **Rationale:** Height is held hands-off; the pilot keeps direct authority when the estimate is
  lost.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-037 Autopilot modes

- **Requirement:** The FCS shall provide the autopilot modes ALT, HDG, SPD, NAV, HOVER, AUTO T/O
  and AUTO LAND, engaged by cockpit buttons only when available and disengaged by AP OFF, by a
  pilot input on an axis the mode controls, or when the law is not NORMAL, with AP DISCONNECT
  shown for 2 s when modes drop.
- **Rationale:** Upper modes reduce workload but always yield to the pilot and to a law
  reversion.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-048 Automatic hover

- **Requirement:** HOVER engaged at any speed shall bring the aircraft to a hover: in forward
  flight the FCS shall reduce the speed reference at 1.5 m/s^2 while holding heading and
  altitude; at low speed it shall slow the velocity command along the ground track at
  1.5 m/s^2; below 1 m/s ground speed it shall hold the present position. The FCS shall report
  the hover phase (DECEL, HOLD) for the flight-mode annunciator.
- **Rationale:** One button stops the aircraft from cruise, for example to inspect a site or
  to wait, with a smooth deceleration the crew can predict.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-038 Automatic take-off and landing

- **Requirement:** AUTO T/O shall climb at 1.5 m/s to AUTO_TO_HEIGHT (10 m) and then hold altitude,
  and AUTO LAND shall descend at 1 m/s above 5 m and 0.5 m/s below and end at touchdown.
- **Rationale:** Repeatable vertical take-off and landing in the hover.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-039 Autorotation assistance

- **Requirement:** When no engine delivers power in flight, or the power loss of HLR-FCS-247 is
  declared, the FCS shall govern rotor speed with the collective (heave mode NR_GOV, biased by
  the lever; HLR-FCS-248, HLR-FCS-249) and, below 25 m with more than 8 m/s forward speed,
  command a flare of at least 12 deg nose up. In DIRECT law it shall do neither.
- **Rationale:** Rotor speed must be kept after a total power loss for a safe landing. DIRECT law
  is the reversion of last resort and stays raw.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-040 Flight envelope protections

- **Requirement:** The FCS shall keep its commands within fixed attitude, rate, acceleration and
  speed limits, limit the descent rate by height above ground, and limit the collective when
  the engine torque margin is below 15 % or, outside autorotation, the rotor speed is below 98 %.
  In DIRECT law the collective is not limited.
- **Rationale:** The pilot or an upper mode cannot command the aircraft outside its envelope,
  overtorque the engines or droop the rotor. DIRECT law is the reversion of last resort, flown as
  a mechanical control: the pilot keeps the rotor speed and the torque, and a held lever after a
  double engine failure stalls the rotor (scenario "departure: both engines lost in DIRECT law").
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-041 NORMAL law

- **Requirement:** In NORMAL law in flight, the control law shall give attitude command with rate
  damping and integral action in pitch and roll, yaw-rate command with collective feedforward
  in yaw, and the commanded heave mode on the collective, within the envelope of HLR-FCS-333.
- **Rationale:** The full-authority law used with all sensors available.
- **Allocation:** P0 (control-law implementation of each lane)
- **DAL:** A

### HLR-FCS-042 DEGRADED law

- **Requirement:** In DEGRADED law the cyclic shall command pitch rate (20 deg/s at full
  deflection) and roll rate (40 deg/s) and the pedals yaw rate (30 deg/s), with the lever
  setting the collective directly.
- **Rationale:** Rate command needs only body rates, so it remains when attitude is lost.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-043 DIRECT law

- **Requirement:** In DIRECT law the servo commands shall be proportional to the inceptors, with
  rate damping while body rates are valid and with no integrators.
- **Rationale:** The last-resort law depends on as few sensors as possible.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-044 On-ground control

- **Requirement:** On the ground in NORMAL law, the control law shall bring the collective to flat
  pitch unless a climb is commanded, give the cyclic 0.3 of its flight authority with the
  attitude integrators held at zero, and command the tail rotor directly from the pedals.
- **Rationale:** No integrator wind-up or dynamic rollover tendency while on the ground.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-045 Servo mixing and limits

- **Requirement:** The control law shall limit the axis commands (pitch, roll and yaw to -1..1,
  collective to 0..1 and to the collective limit) and mix them into the forward, left and
  right swashplate servos and the tail-rotor servo, each limited to -1..1.
- **Rationale:** Servo commands stay within actuator travel, and the protections act on the
  collective.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-046 Law-change transients

- **Requirement:** A change of control law or of weight on wheels shall not cause a step in the
  axis commands; the difference shall fade out over time.
- **Rationale:** A reversion or touchdown does not jolt the aircraft.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-047 Equivalent dissimilar implementations

- **Requirement:** The three control-law implementations shall implement the same control laws,
  so that, given the same inputs, their servo commands agree within the output monitor
  threshold in every law.
- **Rationale:** Dissimilar code must not cause healthy lanes to be voted out.
- **Allocation:** P0 (`apps/fcs/lanes`)
- **DAL:** A

### HLR-FCS-200 Heave integrator at the collective limit

- **Requirement:** When the collective limit cuts the heave command, the control law shall take
  off the heave integrator only the amount by which the command exceeds the limit, so that a
  limit that follows the present collective brings the collective down at the limit's own rate,
  and the collective returns to the heave command when the limit is released.
- **Rationale:** The torque and rotor-droop limits of HLR-FCS-040 are set from the present
  collective. Clamping the integrator to such a limit also took the proportional term off the
  collective every frame: with the lever back in the detent after a pull through the soft stop,
  the rotor still drooped and the aircraft still climbing, the collective ran down to flat pitch
  in a few frames. At 30 deg C and 2000 m the aircraft sank 46 m; at 35 deg C and 2500 m it
  sank 74 m and the rotor stayed at 90..95 % for 35 s while the height hold climbed back at the
  power limit (control-law design, section 5.8; figures with the limits before the
  type-certificate data of assumed-data.md section 5).
- **Allocation:** P0 (control-law implementation of each lane)
- **DAL:** A

### HLR-FCS-201 Rotor speed after a pull through the soft stop

- **Requirement:** After the lever is pulled through the collective soft stop and back to the
  hold detent, the aircraft shall descend no more than 5 m below the height at which the lever
  reached the detent, and rotor speed shall be within 97..103 % no later than 5 s after the
  lever reached the detent and stay within it, where the power available allows a hover at
  100 % rotor speed. Where it does not, the rotor-droop limit of HLR-FCS-040 gives height away
  to hold the rotor speed.
- **Rationale:** 97 % is the onset of the low-rotor shaker (HLR-FCS-194) and the ROTOR LOW
  warning (the power-on minimum of the type certificate), so in the band the pilot gets no
  rotor-speed cue. 5 s: the rotor holds 0.5 x 2000 kg m^2 x (41.5 rad/s)^2 = 1.72 MJ at 100 %;
  from 90 % (shaker at full level) to 97 % it needs 0.23 MJ. At 30 deg C and 2000 m the hover
  takes 73 % torque on each engine against the 78 % take-off limit, and the rotor-droop limit
  at 98 % stops the collective before the rotor reaches 97 %: the rotor stays in the band
  (with the limit at 95 % it took 5.9 s). 5 m covers the vertical-speed transient after the
  detent. Above the hover ceiling (35 deg C or more at 2500 m and 2700 kg, N1-limited) no
  rotor-speed band can be held with height: the requirement leaves that case to HLR-FCS-040.
- **Allocation:** P0 (heave law and protections), P1 (rotor-speed governor)
- **DAL:** A

## 9 FCS: engine control

### HLR-FCS-050 Engine control

- **Requirement:** Partition P1 shall control the fuel flow, fuel valve, ignition and starter of
  both engines every minor frame, through a state machine for each engine driven by its cockpit
  engine control switch (OFF, IDLE, FLY), with the states OFF, CRANK, LIGHTOFF, ACCEL (the
  phases of a start), IDLE, FLY, OEI, RELIGHT, SHUTDOWN, MOTOR (dry motoring), ABORT and
  FAILED, and shall report each engine's state, the reason of its last start abort and its
  relight attempts.
- **Rationale:** The flight control computer replaces the hydro-mechanical engine controls.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-051 Engine start and start abort

- **Requirement:** When the switch leaves OFF, P1 shall start the engine automatically: crank it
  with the starter, add ignition and fuel at N1 12 %, accelerate it after light-off, and change
  to IDLE at N1 66 %. It shall abort the start when the switch returns to OFF, when the starter
  does not reach N1 12 % in 15 s, when no light-off is seen within 10 s of fuel on (no
  light-off), when TOT exceeds 819 deg C (hot start), when N1 rises by less than 1 % in 10 s
  before idle (hung start), or when the start lasts more than 45 s; after an abort with fuel
  injected it shall motor the engine with the starter and no fuel for 10 s before waiting in
  ABORT for the switch to OFF.
- **Rationale:** Hot, hung and failed starts are stopped before they damage the engine, and
  unburnt fuel is purged before the next attempt.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-052 Fuel scheduling

- **Requirement:** P1 shall schedule fuel during the start, govern N1 to 70 % at IDLE, limit the
  rate of change of fuel and keep a minimum fuel flow while the engine runs, schedule the
  relight fuel, and command no fuel, ignition or starter with the fuel valve closed in OFF,
  SHUTDOWN, FAILED and ABORT (MOTOR: starter only).
- **Rationale:** Avoids flame-out, compressor surge and fuel in a stopped engine.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-053 Rotor speed governing

- **Requirement:** With an engine in FLY or OEI, P1 shall govern main rotor speed to 100 % with a
  collective feedforward, a proportional-integral loop on rotor speed and rotor speed rate
  damping, holding it within +-0.5 % in steady flight. On entering FLY or OEI the governor
  shall take over the fuel without a step and bring the rotor up to 100 % on a reference that
  rises at 5 %/s, so that the rotor run-up needs no more than the all-engines torque limit.
- **Rationale:** Rotor speed must stay near nominal through collective changes, and a rotor
  run-up from idle or from rest must not overtorque the drive train.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-054 Engine limits

- **Requirement:** P1 shall limit fuel so that N1, TOT and torque stay within their limits (both
  engines operating: 100 %, 897 deg C, 78 %; one engine inoperative: 105 %, 1024 deg C, 128 %),
  without the limiting reducing the rotor speed governing while a limit is not approached, and
  shall report the smallest torque margin and any exceedance.
- **Rationale:** Engine limits are protected automatically, and P0 uses the margin for the
  collective limit. The limits are the installed take-off (AEO) and 30 s OEI limits of the EC135
  T2+ type certificate (UK.TC.R.00064 Issue 03, III.5.3.1; torque 100 % = 432 kW); time-limited
  ratings are not implemented (assumed-data.md section 4). On a hot or high day the engines run
  close to a limit in normal flight: the governor must still hold the rotor speed there.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-055 Engine failure detection

- **Requirement:** P1 shall detect a flame-out when an engine's N1 stays below 55 % for 0.3 s in
  IDLE, FLY or OEI: in flight it shall start an automatic relight (HLR-FCS-059); on the ground
  it shall declare the engine FAILED. It shall report a failure and a relight in progress.
- **Rationale:** An engine failure triggers OEI operation, the crew alert and autorotation
  assistance.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-056 One engine inoperative

- **Requirement:** When the other engine stops delivering power in flight, or is losing power
  (its torque below half of this engine's and its N1 at least 5 % lower), P1 shall change an
  engine in FLY to OEI, with the OEI limits, return it to FLY on the ground or when the other
  engine delivers power again and carries at least 80 % of this engine's torque, and report the
  OEI condition.
- **Rationale:** The remaining engine may use its contingency rating after an engine failure. A
  relit engine takes several seconds to accelerate: removing the contingency rating as soon as
  it is lit would leave the aircraft short of power, which near the ground is a hard landing.
  The split arms the rating within about half a second of a flame-out, long before the failed
  engine's N1 falls far enough to declare the failure; requiring both torque and N1 to split
  keeps a single failed torque sensor from raising the limits.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-057 Resuming control of a running engine

- **Requirement:** When P1 starts and finds an engine already running (switch at IDLE or FLY,
  valid engine data, N1 at or above 66 %), it shall take control in the state of the switch
  without cutting fuel.
- **Rationale:** A restart of the computer in flight must not shut down a running engine.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-058 Torque sharing

- **Requirement:** With both engines delivering power (FLY or OEI) and the other engine's N1 at
  or above 75 %, P1 shall add to each engine's fuel a correction proportional to the other
  engine's torque minus its own, limited to between 0 and a maximum, and integrate a positive
  difference into that engine's governor, so that sharing only ever raises the lower engine
  and the torques match.
- **Rationale:** The engines share the load evenly, without taking fuel from a healthy engine
  while the other one fails. The integral matches the torques after a relight, when the relit
  engine's governor starts from zero and the other engine's carries the whole load.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-059 Automatic relight

- **Requirement:** After a flame-out in flight, P1 shall try to relight the engine with ignition
  and a rising relight fuel schedule, without the starter, and return it to the state of its
  switch (FLY or IDLE) when N1 reaches 66 %. It shall declare the engine FAILED when it has not
  relit within 10 s or N1 falls below 15 %, and shut it down when the switch is set to OFF.
- **Rationale:** A transient flame-out (water, ice, a surge) is recovered without crew action;
  the other engine carries the load at its OEI rating meanwhile (HLR-FCS-056).
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-049 Flight idle

- **Requirement:** In FLY and OEI, P1 shall not reduce an engine below flight-idle N1 (65 %),
  even when the rotor speed is above the governed speed; the topping limits of HLR-FCS-054
  shall still apply.
- **Rationale:** When the air drives the rotor (a flare, a quick deceleration, a gust, an
  autorotative descent with the engines running) the governor removes fuel. Without a floor
  an engine that is still lit falls below the 55 % failure threshold of HLR-FCS-055 and is
  declared failed: with both engines this is a false dual engine failure, which starts
  relights, raises the warnings and changes the flight phase to autorotation. Holding flight
  idle lets the rotor overspeed above the engines instead (needle split), as on a real engine
  control. Found by the storm scenario.
- **Allocation:** P1
- **DAL:** A

## 10 FCS: health, BIT, fault management and crew alerting

### HLR-FCS-060 Power-up BIT

- **Requirement:** At power-up each lane shall run a power-up BIT (processor, RAM, program
  memory, configuration CRC, NVM, watchdog and I/O wrap-around tests, then the CCDL links in
  triplex operation and the lane's own sensor and servo data) and report the result to P0.
- **Rationale:** A lane with a latent hardware fault does not engage.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-061 Fault detection and tracking

- **Requirement:** P2 shall keep each detected fault, identified by code and detail, as active or
  inactive, apply a persistence time to analogue monitors before declaring a fault, record
  AZOS health-monitor events as faults, and derive the lane health (OK, DEGRADED or FAILED).
- **Rationale:** One place knows every fault of the lane, for alerting, logging and maintenance.
- **Allocation:** P2 (P1 supplies the engine monitoring data)
- **DAL:** B

### HLR-FCS-062 Fault log

- **Requirement:** P2 shall record the first activation of each fault after power-up in a fault
  log in NVM (sequence number, time, power cycle, fault, flight phase, law, lane, site of the
  detection and CRC; layout in HLR-FCS-214), keeping the newest LOG_CAP (200) records across
  power cycles and identifying corrupt records.
- **Rationale:** Faults can be found and repaired after the flight.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-063 Continuous BIT

- **Requirement:** During operation each lane shall monitor the sensors, CCDL links, lane
  vote-outs, its own wrap-around and miscompare, servo tracking, hydraulic pressure, bus
  voltage, rotor speed, control law and engine indications, and shall test a RAM region and the
  AZOS configuration CRC in the background.
- **Rationale:** Faults that occur in operation are detected and reported.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-064 Health partition restart

- **Requirement:** A warm restart of P2 shall keep the power-up BIT result, the FCC reset count
  and the fault-log position, so that it does not disengage the lane.
- **Rationale:** Recovery of the DAL B partition must not reduce the redundancy of the DAL A
  functions.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-065 Initiated BIT

- **Requirement:** On request, on the ground with the rotor stopped, both engines off and the
  power-up BIT passed, P2 shall run an initiated BIT (hydraulic pressure, servo stroke, engage
  relay and memory tests), abort it if the aircraft leaves the ground or an engine leaves OFF,
  and report its progress and result.
- **Rationale:** The maintainer can check the actuators and the engage path before flight.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-072 Crew alerting

- **Requirement:** P2 shall evaluate the crew alerts of Table 1 every fault-management frame and
  list the active ones with warnings first, then cautions, then advisories.
- **Rationale:** The crew is told of every condition that needs action, most urgent first.
- **Allocation:** P2
- **DAL:** B

Table 1: crew alerts. "Available" means the status message from P0 or P1 is fresh; a fault is
"active" in the P2 fault table (HLR-FCS-061).

| Message | Level | Condition |
|---|---|---|
| ENG 1 FAIL, ENG 2 FAIL | Warning | engine status available and the engine reports a failure, is relighting or is in state FAILED |
| ROTOR LOW | Warning | rotor-low fault active |
| ROTOR HIGH | Warning | rotor-high fault active |
| FCS DIRECT | Warning | active law DIRECT |
| DUAL ENG OUT | Warning | airborne and neither engine in FLY or OEI |
| FCS DEGRADED | Caution | active law DEGRADED |
| FCC LANE A, B, C | Caution | the lane is not engaged, is voted out, or its CCDL link has failed |
| HYD 1 PRESS, HYD 2 PRESS | Caution | hydraulic-low fault of that system active |
| OEI | Caution | engine status reports one engine inoperative |
| ENG 1 TOT HIGH, ENG 2 TOT HIGH | Caution | over-temperature fault of that engine active |
| ENG 1 OVERTORQUE, ENG 2 OVERTORQUE | Caution | over-torque fault of that engine active |
| ACTUATOR | Caution | a servo tracking fault active |
| AHRS FAIL, IMU FAIL | Caution | the voted group is invalid |
| ENG 1 START ABORT, ENG 2 START ABORT | Caution | engine status reports the start aborted |
| FCC POWER | Caution | a lane supply fault active (HLR-FCS-277) |
| ENG 1 OIL PRESS, ENG 2 OIL PRESS | Warning | engine status available and the engine oil pressure detection confirmed (HLR-FCS-151) |
| MGB OIL PRESS | Warning | engine status available and the main gearbox oil pressure detection confirmed (HLR-FCS-153) |
| MGB OIL TEMP | Warning | engine status available and the main gearbox oil temperature detection confirmed (HLR-FCS-153) |
| ENG 1 OVERSPEED, ENG 2 OVERSPEED | Warning | engine status available and the N2 high detection confirmed or the overspeed trip latched (HLR-FCS-155) |
| ENG 1 OIL TEMP, ENG 2 OIL TEMP | Caution | engine status available and the engine oil temperature detection confirmed (HLR-FCS-151) |
| ENG 1 CHIP, ENG 2 CHIP, MGB CHIP, TGB CHIP | Caution | engine status available and the chip detection of that engine or gearbox confirmed (HLR-FCS-152) |
| TGB OIL TEMP | Caution | engine status available and the tail gearbox oil temperature detection confirmed (HLR-FCS-153) |
| FUEL LOW | Caution | engine status available and the fuel state reports FUEL LOW (HLR-FCS-160, HLR-FCS-165) |
| FUEL 1 PRESS, FUEL 2 PRESS | Caution | engine status available and the fuel pressure detection of that engine confirmed (HLR-FCS-157) |
| FUEL 1 FILTER, FUEL 2 FILTER | Caution | engine status available and the filter detection of that engine confirmed (HLR-FCS-158) |
| FUEL 1 PUMP, FUEL 2 PUMP | Caution | engine status available and the boost pump detection of that side confirmed (HLR-FCS-159) |
| XFER PUMP | Caution | engine status available and the transfer pump detection of either side confirmed (HLR-FCS-159) |
| FUEL LEAK | Caution | engine status available and the leak detection confirmed (HLR-FCS-165) |
| VIBRATION | Caution | engine status available and any vibration detection confirmed (HLR-FCS-161) |
| GNSS FAIL, RADALT FAIL, AIR DATA FAIL | Advisory | the voted group is invalid |
| SENSOR DEGRADED | Advisory | a group is valid but one of its lane sensors is failed or invalid, or a lane's cross-lane input is latched failed, or a drive-train, engine monitoring or fuel sensor detection is confirmed (HLR-FCS-162) |
| MAINT MODE | Advisory | maintenance mode active |
| IBIT IN PROGRESS | Advisory | initiated BIT running |
| ENG 1 STARTING, ENG 2 STARTING | Advisory | the engine is in CRANK, LIGHTOFF or ACCEL |
| ENG 1 RELIGHT, ENG 2 RELIGHT | Advisory | engine status reports an automatic relight in progress |
| AP DISCONNECT | Advisory | P0 reports autopilot modes dropped in the last 2 s |
| FCC FAULT LOGGED | Advisory | the fault log holds records and faults are tracked (see HLR-FCS-073) |
| BACKUP FCS | Warning | FLT_BACKUP_ACTIVE active: an MCE channel of the lane follows the backup control unit (HLR-FCS-279) |
| BACKUP FCS FAIL | Caution | FLT_BACKUP_UNAVAIL active: the backup control unit is not heard (HLR-FCS-280) |
| ACT FWD FAIL, ACT LEFT FAIL, ACT RIGHT FAIL, ACT TAIL FAIL | Warning | see HLR-FCS-181 |
| ACT FWD DEGRADED, ACT LEFT DEGRADED, ACT RIGHT DEGRADED, ACT TAIL DEGRADED | Caution | see HLR-FCS-180 |
| FMS DISAGREE | Caution | FLT_FMS_DISAGREE active (HLR-FCS-213) |
| OBSTACLE | Caution | FLT_FMS_PROXIMITY active (HLR-FCS-148) |
| FMS NO PATH | Caution | FLT_FMS_OBST_MISSING, FLT_FMS_PLAN_GOAL, FLT_FMS_NO_PATH or FLT_FMS_GA_BLOCKED active (HLR-FCS-147, HLR-FCS-149) |
| FCS GND SPEED | Advisory | FLT_LAW_GND_SPEED active: airborne without usable air data, the forward-flight mode is selected on the ground speed less the last estimated wind (HLR-FCS-241) |
| BELOW MSA | Caution | FLT_FMS_BELOW_MSA active: in a mission, below the minimum safe altitude that applies (HLR-FCS-257) |
| DEST FUEL LOW | Caution | FLT_FMS_FUEL_DEST active: the fuel predicted at the destination is below the final reserve (HLR-FCS-258) |
| HEIGHT INVALID | Caution | FLT_HGT_INVALID active: no radar altimeter tracks and the height without the radar does not confirm them out of range, so the height above ground is declared invalid (HLR-FCS-351, HLR-FCS-352) |

### HLR-FCS-074 Master warning, master caution and aural alerts

- **Requirement:** P2 shall treat a warning or caution as unacknowledged when its condition becomes
  true, light MASTER WARNING while any warning and MASTER CAUTION while any caution is
  unacknowledged, and sound the aural alert of the first unacknowledged warning in the order of
  Table 1. A press of MASTER WARNING (MASTER CAUTION) shall acknowledge all present warnings
  (cautions); an acknowledged alert stays listed while its condition holds, with its off-delay
  (HLR-FCS-336), and is new again when the condition returns after it. P2 shall drive the lamps and the aural alert through the HAL every
  fault-management frame, not through the display path of P3, and report the unacknowledged
  alerts in its telemetry.
- **Rationale:** A new alert gets the crew's attention until it has been seen, without hiding
  the list; the alerting does not depend on the level D display path (FHA.md section 5).
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-073 Crew alert inhibition

- **Requirement:** P2 shall inhibit crew alerts where they would be nuisance alerts: lane alerts
  during POWER_UP and PBIT, alerts for other lanes in single-lane (simplex) operation, DUAL ENG
  OUT on the ground, FCC FAULT LOGGED in flight and in maintenance mode, and LIDAR FAIL while no
  report of the vision computer is accepted (HLR-FCS-363).
- **Rationale:** Nuisance alerts reduce the crew's trust in real ones.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-202 Missed frame deadline

- **Requirement:** P2 shall record an AZOS frame-overrun event with the fault code
  AZOS_FLT_DEADLINE as the fault FLT_OS_DEADLINE, with the error class as detail, and any other
  frame-overrun event as FLT_OS_OVERRUN.
- **Rationale:** Each detection point has its own fault code: maintenance can tell a lane that
  finished its work late in real time (HLR-AZOS-070) from a tick that interrupted unfinished
  work (HLR-AZOS-007).
- **Allocation:** P2
- **DAL:** B

## 11 FCS: maintenance

### HLR-FCS-080 Maintenance mode

- **Requirement:** P2 shall enter maintenance mode only when the maintenance switch is on, the
  aircraft is on the ground, the rotor is stopped, both engines are OFF, the power-up BIT has
  passed and no initiated BIT runs, and shall leave it when the switch is turned off, the
  aircraft leaves the ground or the rotor turns.
- **Rationale:** Functions that move the controls on the ground are only possible when it is safe.
- **Allocation:** P2 (P0 suppresses command miscompares in rotor-stopped phases)
- **DAL:** B

### HLR-FCS-081 Servo rigging

- **Requirement:** In maintenance mode the FCS shall let a maintainer drive one servo at a time to
  a position in -1..1 with the other servos at zero (rigging), and shall end rigging when
  maintenance mode ends. The servo drive of rigging and IBIT shall reach the servos only while
  the flight-critical partition's own data show weight on wheels and the rotor below 5 %.
- **Rationale:** Servo travel and rigging can be checked without external equipment, and no
  fault of the maintenance functions can move a servo in flight (FHA.md FC16).
- **Allocation:** P2 (the rigging function, level B); P0 applies the drive behind its own
  interlock (level A)
- **DAL:** A

### HLR-FCS-082 Maintenance terminal

- **Requirement:** Each lane shall provide a text command interface on the maintenance port with
  the commands status, faultlog, params, ibit, clearlog and rig, accept clearlog and rig only
  in maintenance mode, and answer an unknown command with UNKNOWN COMMAND.
- **Rationale:** The maintainer reads status and the fault log and starts tests from a terminal.
- **Allocation:** P3 (line transport), P2 (command handling)
- **DAL:** D

### HLR-FCS-083 Engine start inhibit

- **Requirement:** P1 shall not begin an engine start while P2 inhibits engine starts (maintenance
  mode active or initiated BIT running).
- **Rationale:** The rotor must not turn while people work on the controls or the IBIT drives
  the servos.
- **Allocation:** P1 (P2 sets the inhibit)
- **DAL:** A

## 12 FCS: telemetry

### HLR-FCS-090 Telemetry

- **Requirement:** Each lane shall send a telemetry frame on the display data bus every 12.5 ms (80 Hz) with
  the flight-control, engine and health data (including the active crew alerts), the AZOS
  processor load, the control-law execution time, the budget overrun count and the AZOS event
  count.
- **Rationale:** Displays and the ground station show the state of the system and its timing
  margins.
- **Allocation:** P3 (P0, P1 and P2 publish their parts)
- **DAL:** D

## 13 FCS: drive train, engine oil and fuel

The limits, persistence times and constants of this section are those of
`apps/fcs/include/fcs_drivetrain_params.h`, each with its unit and source. A detection is
"confirmed" when its condition has held for its persistence time; each detection has its own
fault code (`FLT_ENG_OIL_PRESS` = 150 to `FLT_FUEL_SENS_RANGE` = 183 in `fcs_types.h`).

### HLR-FCS-150 Drive-train and fuel sensors

- **Requirement:** P1 shall read through the HAL, each lane its own sensors, every minor frame the
  engine monitoring sensors (N2, fuel flow, engine-inlet fuel pressure, oil temperature, chip
  detector and fuel filter impending-bypass switch of each engine) and every other minor frame
  the transmission sensors (main gearbox oil pressure and temperature, tail gearbox oil
  temperature, main gearbox torque, main rotor 1/rev and blade-passage vibration, tail drive
  shaft vibration, main and tail gearbox chip detectors) and the fuel system sensors (quantity
  of the main and both supply tanks, supply-tank low-level switches, boost and transfer pump
  pressure switches), and shall use an analogue reading only when its read is valid and the
  reading lies within its range.
- **Rationale:** The monitors of this section work on the lane's own sensors, so that every lane
  computes the same alerts without loading the cross-channel link; a failed or out-of-range
  sensor must not raise or hide an alert.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-151 Engine oil monitoring

- **Requirement:** P1 shall detect, per engine, an oil pressure below 1.3 bar for 2 s while the
  engine runs (IDLE, FLY or OEI) with N1 at or above 60 %, and an oil temperature above
  115 deg C for 2 s; P2 shall raise ENG n OIL PRESS (warning) and ENG n OIL TEMP (caution).
- **Rationale:** An engine run without oil pressure seizes within about a minute: the crew must
  shut it down or land at once. High oil temperature precedes bearing distress.
- **Allocation:** P1 (P2 raises the alerts)
- **DAL:** A

### HLR-FCS-152 Chip detectors

- **Requirement:** P1 shall detect an engine, main gearbox or tail gearbox chip detector that
  stays bridged for 1 s; P2 shall raise ENG n CHIP, MGB CHIP or TGB CHIP (caution).
- **Rationale:** Metal particles on a chip detector are the first sign of bearing or gear
  distress: the crew lands as soon as practicable before the part fails.
- **Allocation:** P1 (P2 raises the alerts)
- **DAL:** A

### HLR-FCS-153 Transmission oil monitoring

- **Requirement:** P1 shall detect a main gearbox oil pressure below 1.5 bar for 2 s with the
  rotor speed above 70 %, a main gearbox oil temperature above 110 deg C for 2 s and a tail
  gearbox oil temperature above 110 deg C for 2 s; P2 shall raise MGB OIL PRESS (warning), MGB
  OIL TEMP (warning) and TGB OIL TEMP (caution).
- **Rationale:** A main gearbox without oil runs for a limited time before it fails and the
  drive to both rotors is lost: the crew must land immediately.
- **Allocation:** P1 (P2 raises the alerts)
- **DAL:** A

### HLR-FCS-154 Freewheel monitoring

- **Requirement:** P1 shall detect, per running engine, an N2 more than 5 % above the rotor speed
  for 0.5 s (freewheel slipping) and report it as a fault.
- **Rationale:** A slipping freewheel unloads the power turbine, which overspeeds while the
  rotor loses that engine's power; the fault tells the maintainer why the overspeed happened.
- **Allocation:** P1 (P2 records the fault)
- **DAL:** A

### HLR-FCS-155 N2 overspeed protection

- **Requirement:** P1 shall shut an engine down (FAILED, fuel valve closed) when its N2 exceeds
  118 % for 10 ms while its fuel valve may be open, except in flight when the other engine does
  not deliver power, shall detect an N2 above 110 % for 0.2 s, and P2 shall raise ENG n
  OVERSPEED (warning) on either.
- **Rationale:** An unloaded power turbine reaches burst speed in a fraction of a second; a
  shutdown in two frames prevents an uncontained failure. The last engine delivering power in
  flight is not shut down by this protection.
- **Allocation:** P1 (P2 raises the alert)
- **DAL:** A

### HLR-FCS-156 N2 topping

- **Requirement:** In FLY and OEI, P1 shall reduce an engine's fuel while its N2 is above 108 %,
  in the same way as the other topping loops (HLR-FCS-054).
- **Rationale:** Limits a power-turbine overspeed that the rotor speed governor does not see
  before the overspeed protection shuts the engine down.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-157 Fuel pressure monitoring

- **Requirement:** P1 shall detect, per running engine, an engine-inlet fuel pressure below
  0.5 bar for 1 s; P2 shall raise FUEL n PRESS (caution).
- **Rationale:** Low fuel pressure precedes a flame-out by fuel starvation or vapour lock.
- **Allocation:** P1 (P2 raises the alert)
- **DAL:** A

### HLR-FCS-158 Fuel filter monitoring

- **Requirement:** P1 shall detect, per engine, a fuel filter impending-bypass switch closed for
  2 s; P2 shall raise FUEL n FILTER (caution).
- **Rationale:** A clogging filter (contaminated fuel) will soon bypass unfiltered fuel to the
  engine; the crew lands as soon as practicable.
- **Allocation:** P1 (P2 raises the alert)
- **DAL:** A

### HLR-FCS-159 Fuel pump monitoring

- **Requirement:** P1 shall detect, per side, a supply-tank boost pump pressure switch open for
  2 s, and a transfer pump pressure switch open for 2 s while the main tank holds more than
  15 kg; P2 shall raise FUEL n PUMP and XFER PUMP (caution).
- **Rationale:** Without its boost pump an engine feeds by suction only and may flame out at
  altitude; without transfer the supply tank empties while fuel remains in the main tank.
- **Allocation:** P1 (P2 raises the alerts)
- **DAL:** A

### HLR-FCS-160 Supply tank low level

- **Requirement:** P1 shall detect a supply-tank low-level switch closed for 10 s and report FUEL
  LOW.
- **Rationale:** The supply tanks hold the last minutes of fuel for each engine; the switches are
  independent of the quantity probes.
- **Allocation:** P1 (P2 raises the alert)
- **DAL:** A

### HLR-FCS-161 Vibration monitoring

- **Requirement:** P1 shall detect a main rotor 1/rev vibration above 0.5 in/s, a blade-passage
  vibration above 1.0 in/s or a tail drive shaft vibration above 0.75 in/s, each for 5 s; P2
  shall raise VIBRATION (caution).
- **Rationale:** Rising drive-train vibration shows a rotor out of track, a damaged blade or a
  failing shaft bearing before it fails (health and usage monitoring).
- **Allocation:** P1 (P2 raises the alert)
- **DAL:** A

### HLR-FCS-162 Monitoring sensor failures

- **Requirement:** P1 shall detect, for each engine's monitoring sensors, for the transmission
  sensors and for the fuel system sensors, a read reported invalid for 2 s and a reading out of
  range for 2 s, each as its own detection; P2 shall raise SENSOR DEGRADED.
- **Rationale:** A failed monitoring sensor removes an alert; the crew and the maintainer are
  told.
- **Allocation:** P1 (P2 raises the alert)
- **DAL:** A

### HLR-FCS-163 Fuel quantity and endurance

- **Requirement:** P1 shall compute the fuel on board (sum of the tank quantities, filtered with a
  5 s time constant), the burn (sum of the engine fuel flows, filtered with a 10 s time
  constant) and the endurance ((fuel on board - 3 kg unusable) / burn, 0 to 999 min, computed
  only with valid data and a burn of at least 20 kg/h), with their validity.
- **Rationale:** The crew and the flight management plan the landing on the fuel remaining at the
  present burn.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-164 Drive-train crew alerts

- **Requirement:** P2 shall raise the drive-train, engine oil and fuel alerts of Table 1 from the
  detections and the fuel state that P1 reports.
- **Rationale:** Every confirmed detection reaches the crew with the level its urgency needs.
- **Allocation:** P2 (P1 reports the detections)
- **DAL:** B

### HLR-FCS-165 Low fuel quantity and fuel leak

- **Requirement:** P1 shall detect a fuel on board below 50 kg for 10 s and report FUEL LOW, and
  shall detect a fuel leak when, over three consecutive 15 s windows, the fuel on board falls by
  more than the fuel the engines burned plus 60 kg/h; P2 shall raise FUEL LOW and FUEL LEAK
  (caution).
- **Rationale:** About ten minutes of fuel remain at FUEL LOW; a leak empties the tanks faster
  than the endurance shows.
- **Allocation:** P1 (P2 raises the alerts)
- **DAL:** A

### HLR-FCS-166 Drive-train fault reporting

- **Requirement:** P2 shall report each confirmed drive-train, engine oil and fuel detection as an
  active fault with its own fault code (with the engine as detail for the per-engine
  detections), and as inactive when the detection clears.
- **Rationale:** Every failure path is recorded with its own code for the fault log and
  maintenance; no detection is a silent flag.
- **Allocation:** P2 (P1 confirms the detections)
- **DAL:** B

### HLR-FCS-167 Drive-train telemetry

- **Requirement:** P1 shall publish to P3 for the telemetry the N2, fuel flow, fuel pressure, oil
  pressure and oil temperature of each engine, the transmission readings, the tank quantities,
  the chip, filter, pump and low-level discretes, the detections and the fuel state.
- **Rationale:** The displays and the ground station show the drive train and fuel system.
- **Allocation:** P1 (P3 sends the telemetry)
- **DAL:** D

### HLR-FCS-168 Fuel state to the flight management

- **Requirement:** P1 shall publish the fuel state (HLR-FCS-163) and FUEL LOW to P0 every minor
  frame.
- **Rationale:** The flight management function uses the endurance to check the route and the
  diversion fuel.
- **Allocation:** P1 (P0 receives it)
- **DAL:** A

## 14 FCS: tactile cueing of the active inceptors

### HLR-FCS-190 Tactile cueing

- **Requirement:** Each lane shall compute, every minor frame, a collective soft stop, a
  collective detent and a cyclic and pedal shaker level for the active inceptors, and shall
  drive them through the HAL inceptor cue output (HLR-HAL-050).
- **Rationale:** Tactile cues let the pilot fly to the power and envelope limits with the eyes
  outside, instead of watching the torque and attitude indications.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-191 Collective soft stop at the power limit

- **Requirement:** Airborne with an engine delivering power, the soft stop shall be at the
  collective lever position at which the smallest of the torque, TOT and N1 margins of the
  delivering engines is used up, estimated from the excess shaft power through the climb-rate
  sensitivity of the rotor (momentum theory, from hover to forward flight) in the
  vertical-speed modes and through the collective sensitivity in the direct heave mode, and it
  shall report which limit gives the stop.
- **Rationale:** A soft stop at the first engine limit lets the pilot pull to the available
  power without exceeding it; the margins are those P1 applies.
- **Allocation:** P0 (P1 publishes the margins)
- **DAL:** A

### HLR-FCS-192 Soft stop at the one-engine-inoperative limits

- **Requirement:** With one engine inoperative, the soft stop shall be computed from the margins
  to the one-engine-inoperative limits applied by P1 and the cue shall carry the
  one-engine-inoperative flag.
- **Rationale:** After an engine failure the stop moves to the higher contingency limits of
  the remaining engine, and the pilot feels that it has moved.
- **Allocation:** P0 (P1 publishes the margins and the OEI state)
- **DAL:** A

### HLR-FCS-193 Collective detent

- **Requirement:** The detent shall be at the zero vertical-speed lever position in the NORMAL
  law vertical-speed modes, at the trim collective learned in steady level flight in the direct
  heave mode, and absent otherwise.
- **Rationale:** A detent at hover power or trim gives the pilot a tactile reference to return
  to.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-194 Envelope shaker

- **Requirement:** Airborne, the shaker level shall rise from 0 to 1 as the aircraft approaches
  and passes the bank and pitch limits of the active law, the never-exceed speed, the low rotor
  speed limit or the vortex-ring state boundary (descent rate at low speed away from the
  ground), and the shaker shall report its sources.
- **Rationale:** A stick shaker warns of the envelope limits through the hands.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-195 Cross-lane vote of the cues

- **Requirement:** Each lane shall send its cue to the other lanes in its command message and
  drive the HAL with the value vote of the cue values, the bit-by-bit majority of the sources
  and flags, over the lanes taking part in the servo vote, and with its own cue when none takes
  part.
- **Rationale:** All lanes drive the same cue, and a failed lane cannot command a wrong cue.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-196 Cue inhibition and invalid data

- **Requirement:** The cue shall be invalid and at rest (no stop, no detent, no shaker) with the
  rotor stopped or in a test phase; the soft stop shall be absent on the ground, in
  autorotation, with no engine delivering power or without valid data from a delivering engine;
  the shaker shall be 0 on the ground and each shaker condition shall be used only with valid
  data.
- **Rationale:** A cue computed from invalid data or in a phase where it means nothing would
  mislead the pilot.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-197 Cue fault reporting

- **Requirement:** A cue output rejected by the HAL, a soft stop lost for invalid engine data and
  a shaker computed without valid attitude or air data shall each set a distinct fault of the
  lane (FLT_CUE_WRITE, FLT_CUE_ENG_DATA, FLT_CUE_NAV_DATA) in fault management.
- **Rationale:** Loss of a cue is recorded for maintenance; it does not need a crew alert because
  the indications on the displays remain.
- **Allocation:** P0 (P2 sets the faults)
- **DAL:** A

## 15 FCS: actuators and motor control electronics

Each of the four actuators (three swashplate electro-hydraulic servo actuators and the tail
electromechanical actuator) has one Motor Control Electronics (MCE) channel per lane. A lane
commands only its own channel of each actuator; the channels of one actuator sum their forces on
the valve spool or motor shaft. Design: `docs/design/actuators-mce.md`.

### HLR-FCS-170 Actuator bus commands

- **Requirement:** Each lane shall send every minor frame (160 Hz) to its MCE channel of each
  actuator a command holding the position command (the servo command plus the lane's
  equalisation offset, limited to -1..1) and the engage and reset requests, as the servo command
  frame of the actuator-bus protocol (HLR-HAL-062), whose end-to-end protection covers the
  actuator and lane addresses (data ID) and an alive counter.
- **Rationale:** An MCE accepts only fresh, intact commands addressed to it, so a stale, corrupted
  or misrouted command cannot move an actuator.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-171 Actuator status acceptance

- **Requirement:** Each lane shall accept a status from its MCE channel of an actuator only when
  the HAL's count of accepted status messages has changed (each having passed its end-to-end
  check, HLR-HAL-062), and shall declare the channel LOST when no status has been accepted for 3
  frames (18.75 ms) or when 3 status messages in a row were rejected (cause: invalid status).
- **Rationale:** Decisions on a channel are taken only on fresh, intact data from it.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-172 Cause of a lost channel

- **Requirement:** For a LOST own channel, a lane shall name the cause from the other lanes'
  channels of the same actuator: MCE bus loss while any of them still hears the channel on the
  intra-actuator link, MCE halt when those reporting all hear it silent, and unknown when no
  other lane's data are available.
- **Rationale:** Maintenance replaces the MCE after a halt and checks the bus after a bus loss.
- **Allocation:** P0
- **DAL:** B

### HLR-FCS-173 Channel data exchange

- **Requirement:** Each lane shall send in its CCDL command message, for its MCE channel of each
  actuator, the channel state, the lane's findings on it, the intra-actuator link bits, the
  discretes, the BIT word and the current, so that each lane holds the data of all twelve
  channels.
- **Rationale:** Equalisation, force-fight monitoring and the actuator monitors need the other
  channels of each actuator.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-174 Force-fight equalisation

- **Requirement:** While its own and at least one other channel of an actuator are engaged and no
  rigging or IBIT drives the servos, each lane shall integrate an equalisation offset on its
  position command that drives its channel's current toward the median of the engaged channels'
  currents (gain 0.03 per A per s for a swashplate servo, 0.0028 for the tail actuator), limited to
  0.01 of the stroke; the offset shall be 0 while its own channel is not engaged.
- **Rationale:** Sensor and rigging tolerances otherwise make the channels fight through the summed
  force and heat the coils; the limit keeps a faulty channel from dragging the actuator.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-175 Force-fight monitor

- **Requirement:** A lane shall command its channel of an actuator off, latched until an FCC
  reset, when the channel's current differs from the median of the engaged channels' currents by
  more than 50 % of the rated current for 500 ms.
- **Rationale:** A channel fighting the others beyond what equalisation corrects (for example from
  a position sensor error its own MCE cannot see) is removed before it degrades the actuator.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-176 Channel engagement and reconfiguration

- **Requirement:** A lane shall request engagement of its MCE channel of an actuator only while
  the lane is engaged, the channel is not commanded off (HLR-FCS-175 or an invalid status) and no
  IBIT channel test gives the actuators to another lane. The failure or loss of an MCE channel
  shall not disengage the lane, which goes on commanding its other channels; the actuator goes on
  with its remaining channels.
- **Rationale:** Actuator redundancy is managed per channel; a lane with good computing and
  sensors stays engaged.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-177 Channel reset

- **Requirement:** On an FCC reset, each lane shall clear the force-fight and invalid-status
  commands of its channels and, for 4 frames, request a reset of its channels that are FAILED.
- **Rationale:** A channel whose failure has cleared self-tests and re-engages only when the crew
  asks for it.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-178 Actuator monitors

- **Requirement:** Each lane shall find an actuator jammed when a channel reports a ram jam, its
  main valve slide jammed when a channel reports the secondary slide moved, a bypass valve open
  when a channel reports it open while that hydraulic system is above 100 bar for 200 ms, without
  a channel when none is engaged while the lane is engaged for 200 ms, and unpowered when a channel
  reports both bypass valves open.
- **Rationale:** Failures of the actuator itself, not of one channel, call for crew action.
- **Allocation:** P0
- **DAL:** B

### HLR-FCS-179 Actuator fault codes

- **Requirement:** P2 shall set a distinct fault code for each MCE BIT finding (command time-out,
  invalid command, LVDT, open coil, coil short, power stage, current sensor, over-temperature,
  temperature warning, under-voltage, self-test) and each lane finding on a channel (MCE halt, bus
  loss, invalid status, no status, force fight), with the detail actuator x 16 + lane, and for
  each actuator finding (ram jam, valve slide jam, bypass valve of half 1 open, bypass valve of
  half 2 open, no channel) with the actuator as detail. A channel failure shall be active in the fault table of
  every lane within 100 ms of its MCE reporting it or of its status stopping.
- **Rationale:** Every failure path ends in a fault that maintenance can read; none is a silent
  flag.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-180 Actuator degraded alert

- **Requirement:** P2 shall show ACT FWD, ACT LEFT, ACT RIGHT or ACT TAIL DEGRADED (caution) while
  the actuator is not failed (HLR-FCS-181) and one of its channels reports a failing BIT finding,
  is halted, has lost its bus, reports invalid statuses, has stopped reporting or has been
  commanded off for force fight, or the actuator has a jammed valve slide or a bypass valve open
  with pressure.
- **Rationale:** The actuator still works but has lost redundancy.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-181 Actuator failed alert

- **Requirement:** P2 shall show ACT FWD, ACT LEFT, ACT RIGHT or ACT TAIL FAIL (warning) while the
  actuator is jammed, has no engaged channel while the lane is engaged, or, in flight, has both
  bypass valves open.
- **Rationale:** The actuator no longer follows its command.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-182 MCE self-test at power-up

- **Requirement:** P2 shall report an MCE channel that failed its power-up self-test with the
  self-test fault code and the code of the finding, without failing the lane's power-up BIT.
- **Rationale:** The lane engages and the actuator runs on its remaining channels; actuator
  redundancy is managed per channel (HLR-FCS-176).
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-183 IBIT channel test

- **Requirement:** After its stroke test, IBIT shall give the actuators to each lane's MCE channels
  alone for 1.5 s in turn, command every actuator to 0.3 of the stroke and fail, logging the
  actuator and lane, when an actuator is more than 0.1 from the command after 1.2 s.
- **Rationale:** Finds a channel that cannot drive its actuator alone, a latent failure the other
  two hide in normal operation.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-184 Actuator data in status and telemetry

- **Requirement:** P0 shall publish to P2 and in its telemetry the state, findings, link bits,
  discretes, BIT word and current of all twelve channels and the equalisation offset, force-fight
  level and findings of the four actuators.
- **Rationale:** Fault management, crew alerting and the ground station work from the same data.
- **Allocation:** P0
- **DAL:** B

### HLR-FCS-185 Wrap-around of the actuator-bus command

- **Requirement:** The output wrap-around monitor shall compare the servo drive read back with the
  position command sent on the actuator bus, equalisation offset included.
- **Rationale:** The equalisation offset (up to 1 % of the stroke) is part of the command and must
  not count as a wrap-around error.
- **Allocation:** P0
- **DAL:** A

## 16 FCS: input conditioning, raw sensors and navigation monitors

The requirements of this section make the software tolerate realistic sensor noise and errors
(white noise, bias, scale factor, quantisation, rotor vibration, latency, dropouts, contact
bounce) without nuisance failures, while it still detects real faults. Every detection has its
own fault code (HLR-FCS-112). The numbers are in `apps/fcs/include/fcs_filter_params.h` and
`apps/fcs/include/fcs_nav_params.h`; the sensor error models the software was tuned against are
described in `docs/design/noise-models.md`.

### HLR-FCS-100 Sensor input conditioning

- **Requirement:** Each lane shall filter its own sensor readings before it sends them on the
  CCDL: body rates and accelerations through a notch at the main-rotor blade-passage frequency
  (4 per revolution) scheduled with the voted rotor speed, accelerations also through a 10 Hz
  low-pass, and the turbine outlet temperature through a lead-lag that cancels the
  thermocouple lag.
- **Rationale:** Rotor vibration and sensor noise must not reach the voting monitors, the
  control laws or the engine limiters; a lagging TOT makes the topping loop overshoot.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-101 Pilot inceptor conditioning

- **Requirement:** Each lane shall remove one-sample spikes from its inceptor readings and
  low-pass filter them, and shall shape the voted cyclic and pedal through a dead band with
  hysteresis and the collective detent with hysteresis, so that inceptor noise alone neither
  commands the aircraft nor takes it out of an automatic mode.
- **Rationale:** Potentiometer noise, interference and hand tremor at the edge of a dead band
  would otherwise toggle pilot override and hold modes.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-102 Cockpit button debounce

- **Requirement:** Each lane shall act on a voted cockpit pushbutton press at most once per
  350 ms lockout and shall report a button pressed without a break for 5 s as stuck.
- **Rationale:** Contact bounce must not toggle a mode twice; a stuck button is found before it
  is needed.
- **Allocation:** P0, P2 (report)
- **DAL:** A

### HLR-FCS-103 Sensor invalid persistence

- **Requirement:** Each lane shall report a sensor group of a lane as invalid to health
  monitoring only after that lane's reading has been invalid for the persistence time of the
  group (100 ms to 5 s), with its own fault code, separate from a sensor failed by the vote.
- **Rationale:** GNSS dropouts and single bad frames are normal and must not raise failures; a
  lasting loss is still reported.
- **Allocation:** P0, P2 (report)
- **DAL:** A

### HLR-FCS-104 Air data from raw pressures

- **Requirement:** Each lane shall compute the calibrated airspeed (compressible flow), the ISA
  pressure altitude and the pressure vertical speed from its own static and total pressures,
  and the Mach number and true airspeed from them and the air temperature; a pressure that is
  not finite or out of range shall make the lane's air data invalid at once and be reported
  after 100 ms.
- **Rationale:** The air-data sensors are raw transducers; the conversion and its range checks
  are the flight software's.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-105 Air temperature and density altitude

- **Requirement:** Each lane shall derive the static air temperature from the total air
  temperature probe, vote it over the lanes with a valid probe, report a probe out of range or
  differing from the vote by more than 5 deg C for 10 s, report a pitot or probe heater
  current below 1 A for 2 s, and provide outside air temperature, true airspeed and density
  altitude.
- **Rationale:** True airspeed, density altitude and the wind estimate need the temperature; a
  failed heater leads to icing of the probe.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-106 IMU health monitoring

- **Requirement:** Each lane shall report and invalidate its own IMU when the IMU status word
  shows a saturation or a BIT failure, when its self-test fails, or when its temperature has
  been outside -40 to 85 deg C for 1 s.
- **Rationale:** The IMU's own monitoring finds failures the cross-lane vote finds late or not
  at all (a common temperature drift, a saturated axis).
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-107 IMU frozen-data detection

- **Requirement:** Each lane shall latch its own IMU as frozen, report it and invalidate it when
  its raw sample has stayed identical for 100 ms while the voted IMU moved.
- **Rationale:** A frozen IMU output is plausible to range checks and, while the aircraft is
  steady, to the vote.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-108 Magnetometer monitoring

- **Requirement:** Each lane shall report and invalidate its own magnetometer when the field
  strength differs from the expected strength by more than 30 % for 1 s, or when its raw
  sample has stayed identical for 1 s while the voted field changed.
- **Rationale:** A disconnected, saturated or frozen magnetometer must not reach the heading
  monitor.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-109 Vote tolerances for sensor errors

- **Requirement:** Each lane shall widen the radar-altimeter miscompare threshold in proportion
  to the voted height and shall not count airspeed and pressure vertical-speed miscompares
  below 15 m/s voted airspeed.
- **Rationale:** The radar-altimeter error grows with height and rotor downwash corrupts the
  pitot-static system at low speed; fixed thresholds would fail healthy sensors.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-110 Wind estimate

- **Requirement:** Each lane shall estimate the horizontal wind as the GNSS-aided velocity minus
  the true airspeed along the heading, filtered with a 60 s time constant, only while the
  airspeed is above 15 m/s, valid and consistent with the estimate; the component across the
  heading shall follow the measured sideslip instead (HLR-FCS-243).
- **Rationale:** The wind is needed to predict the airspeed for the airspeed monitor and for the
  crew; a failing airspeed sensor must not corrupt it.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-111 Magnetic heading

- **Requirement:** Each lane shall compute a true heading from the voted magnetometer, tilt
  compensated with the voted roll and pitch and corrected by the magnetic variation of the last
  valid voted GNSS fix (ARINC 429 label 147), while bank and pitch are below 40 deg; without a
  variation received there shall be no magnetic heading.
- **Rationale:** An independent heading source to monitor the AHRS heading.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-112 Detection reporting

- **Requirement:** Health monitoring shall report each conditioning and navigation detection of
  HLR-FCS-100 to HLR-FCS-119 with its own fault code, active while the detection is.
- **Rationale:** Maintenance must be able to tell the detections apart; no detection is a silent
  flag.
- **Allocation:** P2 (P0 publishes the detections)
- **DAL:** B

### HLR-FCS-113 Filter integrity

- **Requirement:** Each lane shall reset a conditioning filter whose output is not finite, pass
  the unfiltered value for that frame and report it, and shall bypass the rotor notch and
  report it when the voted rotor speed is invalid after the first second of operation.
- **Rationale:** A filter must not hold a corrupted state, and a notch at a wrong frequency
  adds phase lag without removing the vibration.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-114 Navigation filters

- **Requirement:** Each lane shall estimate velocity, position and altitude with complementary
  filters of the inertial accelerations corrected toward the voted GNSS, with the GNSS latency
  compensated, and shall coast on the inertial solution for up to 5 s without GNSS.
- **Rationale:** GNSS noise and its 10 Hz update must not reach the hold modes; short GNSS
  outages must not drop them.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-115 Airspeed reliability

- **Requirement:** Each lane shall declare the airspeed unreliable when it has differed from the
  airspeed predicted from the GNSS-aided velocity and the wind estimate by more than 10 m/s for
  3 s, report it, and clear the declaration after 10 s of agreement.
- **Rationale:** A blocked pitot or static port gives a plausible but wrong airspeed in all
  lanes at once, which the vote cannot find.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-116 Barometric altitude and vertical-speed reliability

- **Requirement:** Each lane shall declare the pressure altitude unreliable when, corrected for
  its bias, it has differed from the GNSS altitude by more than 60 m for 5 s, and the pressure
  vertical speed unreliable when it has differed from the GNSS vertical speed by more than
  3 m/s plus 20 % for 5 s; each shall be reported and cleared after 10 s of agreement.
- **Rationale:** A blocked static port freezes the pressure altitude and vertical speed in all
  lanes at once.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-117 Heading cross-check

- **Requirement:** Each lane shall report a heading disagreement when the magnetic heading has
  differed from the AHRS heading by more than 10 deg for 5 s, cleared after 10 s of
  agreement.
- **Rationale:** A slow AHRS heading drift common to all lanes is not found by the vote.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-118 GNSS gating and navigation reset

- **Requirement:** Each lane shall reject GNSS samples outside a position and velocity gate,
  report rejection lasting 1 s, reset the navigation filter to the GNSS after 2 s of rejection
  or when its estimate is not finite, report the reset, and shift the position and altitude
  hold references by the step the reset makes in the estimate.
- **Rationale:** A GNSS jump must not move the aircraft, a diverged filter must recover, and a
  reset must not be flown as a step command.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-119 Engine sensor conditioning and exceedance persistence

- **Requirement:** Each lane shall compensate the TOT thermocouple lag (HLR-FCS-100) and shall
  report an engine exceedance (TOT, torque, N1) only after it has persisted (1 s for TOT,
  0.5 s for torque and N1).
- **Rationale:** Sensor noise around a limit must not raise exceedance alerts, while a real
  exceedance is still reported.
- **Allocation:** P0 (TOT compensation), P1 (exceedances)
- **DAL:** A

## 17 FCS: flight management (automatic missions)

### HLR-FCS-120 Flight-management mode and mission phases

- **Requirement:** P0 shall provide a flight-management (FMS) autopilot mode that, once engaged
  with a route loaded and valid navigation, flies the route from the present position to the
  landing point through the phases PREFLIGHT, TAKEOFF, CLIMB, CRUISE, DESCENT, APPROACH,
  LANDING, LANDED and GO_AROUND; engaged on the ground with the rotor running it shall take off
  with AUTO T/O first. The FMS step shall run once per major frame (40 Hz).
- **Rationale:** The crew picks a departure and a destination and the aircraft flies the whole
  mission; the phase tells the crew what the automation is doing.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-121 Route upload, validation and integrity

- **Requirement:** Each lane shall read the route (up to 16 waypoints of position, altitude, leg
  speed and type fly-by, fly-over, hover or land, with an upload number, a reference point and a
  CRC-32; the fields are those of HLR-FCS-252) through the HAL and shall reject it, with the
  reason and the waypoint, when the CRC computed byte by byte over the serialised fields does
  not match, the count is 0 or above 16, a value is out of range, a type is
  unknown, the landing point is not the last waypoint (or appears earlier), two consecutive
  waypoints are closer than 50 m, or the final leg is shorter than 500 m.
- **Rationale:** A route is data from outside the aircraft; the FMS must not fly a corrupted
  route or one it cannot fly, and the crew must know why it was refused. A CRC over explicitly
  serialised fields does not depend on the processor's memory layout.
- **Allocation:** P0 (HAL route register)
- **DAL:** A

### HLR-FCS-122 Route agreement between lanes

- **Requirement:** Each lane shall send the upload number, CRC and validation result of its route
  to the other lanes over the CCDL and shall load the route only when every other operating lane
  reports the same number and CRC with a valid route; a disagreement lasting 1 s shall reject
  the route as a lane mismatch.
- **Rationale:** The three lanes must fly the same route, or their commands diverge and the
  mid-value vote averages two different missions.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-123 Flight-management autopilot mode, pilot override

- **Requirement:** The FMS button shall engage the FMS autopilot mode when it is available (route
  loaded, valid navigation, in flight or on the ground with the rotor running before the
  mission) and the lateral references are valid, and shall drop it when pressed again. While
  engaged, guidance shall use the FMS bank or ground-velocity, heading, speed and vertical-speed
  commands. The mode shall be dropped by AP OFF, the other autopilot mode buttons, a cyclic,
  pedal or collective input out of its detent, a law reversion or the loss of valid navigation
  (with the AP DISCONNECT annunciation when the FMS drops itself); the mission state shall be
  kept so that the FMS can be engaged again on the same leg.
- **Rationale:** The pilot can take control at any time without a separate disconnect action,
  and resume the mission afterwards.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-216 Flight-management engagement feedback

- **Requirement:** When the crew tries to engage the FMS mode and it does not engage, or it engages
  and is then dropped by the law or a pilot override, the telemetry shall give the reason: no
  route available, law not NORMAL, no valid velocity or attitude, collective lever out of its
  detent, cyclic out of its dead band, or pedals out of their dead band. An engagement, or a
  disengagement chosen by the crew (FMS, AP OFF or another mode button), shall clear it.
- **Rationale:** The FMS refused for a reason the crew cannot see (for example a collective lever
  left out of the hold detent) leaves the crew guessing; the ground station shows the reason with
  its remedy.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-124 Leg sequencing

- **Requirement:** The FMS shall sequence a fly-by waypoint with a turn anticipated by the lead
  distance of a 20 deg bank turn at the leg speed (track changes between 1 and 120 deg, lead at
  most half of either leg), a fly-over waypoint when reaching it, and a hover point after
  stopping over it for 10 s.
- **Rationale:** Fly-by turns keep the aircraft on a smooth path without overshoot; fly-over and
  hover points let the crew mark places the aircraft must pass over or stop at.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-125 Lateral guidance

- **Requirement:** In forward flight the FMS shall command bank by the L1 law (Park, Deyst and
  How) toward a reference point on the path made of the leg, the fly-by turn arc and the next
  leg, intercepting at 45 deg from far off the path, limited to 30 deg and 10 deg/s, and turn
  the nose toward the ground track; at low speed it shall command the ground velocity along the
  leg and back toward it.
- **Rationale:** L1 guidance follows straight legs and arcs with a single gain scheduled on
  speed and degrades gracefully in wind.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-126 Vertical guidance

- **Requirement:** The FMS shall climb to each leg's altitude and descend from the top of descent
  on a 4 deg path to later waypoints and on the approach profile to the landing point, never
  below 15 m above the ground, with a climb rate up to 4 m/s (1.5 m/s in the hover) and a
  descent rate up to 4 m/s.
- **Rationale:** A continuous descent that starts at the right distance meets the approach
  profile without level-offs or steep corrections.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-127 Speed schedule

- **Requirement:** The FMS shall command each leg's ground speed, reduced before the final
  approach fix (2 km out) to 25 m/s at 0.3 m/s^2, then to the hover at 0.4 m/s^2, and to a stop
  at hover points.
- **Rationale:** Arrives at the final approach fix at approach speed and decelerates to the
  hover over the landing point within the helicopter's comfortable deceleration.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-128 Approach and automatic landing

- **Requirement:** The FMS shall fly the final approach on a 7 deg glide path decelerating to a
  hover 15 m above the landing point, hold the position over it and engage AUTO LAND once
  stable (within 3 m of the hover height, within 3 m of the point and below 0.7 m/s for 3 s),
  ending in LANDED at touchdown with the FMS and HOVER modes dropped.
- **Rationale:** A helicopter approach on a 6 to 9 deg path to a hover keeps obstacle clearance
  and lets the aircraft settle before the vertical landing.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-129 Stabilised approach and go-around

- **Requirement:** Below 150 m above the landing point on the approach, an altitude off the path
  by more than the larger of 10 m and 15 % of the height, a ground speed 8 m/s above or 10 m/s
  below the target, or a cross-track error above 40 m, lasting 2 s, shall start a go-around:
  climb to 150 m above the landing point at 30 m/s, fly back to a fix on the final track by the
  racetrack of HLR-FCS-340 and fly a new approach. After two go-arounds the FMS shall fly the
  climb-out and hover at its end, or at the missed-approach altitude when reached first, and
  leave the landing to the crew.
- **Rationale:** An unstable approach close to the ground (wind shear, microburst, a guidance
  fault) is safer flown again than continued.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-130 One engine inoperative

- **Requirement:** With one engine inoperative the FMS shall report it, limit the speed target to
  the safe single-engine speed (35 m/s) and the climb rate to 1 m/s, continue the route, and
  descend to touchdown from the landing hover at 0.4 m/s instead of engaging AUTO LAND.
- **Rationale:** Near the minimum-power speed the remaining engine has the largest margin; a
  gentle descent keeps the torque within the single-engine limit at the landing.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-131 Mission telemetry

- **Requirement:** The telemetry shall carry the FMS phase, route status and rejected waypoint,
  upload number, active leg, waypoint count, mode flags, go-around count, distance and time to
  go, cross-track error, altitude and speed targets, distance to the active waypoint, course,
  altitude off the path and distance to the top of descent.
- **Rationale:** The crew and the ground station follow the mission and see why a route was
  refused.
- **Allocation:** P0 (P3 sends it)
- **DAL:** A

### HLR-FCS-132 Flight-management monitoring

- **Requirement:** The FMS shall report a distinct fault for each detection: each route
  rejection reason, a CRC mismatch, a lane mismatch, a leg sequencing error, an unstable
  approach, the go-around limit, a bank command at its limit for 3 s near the path, the
  vertical path not held (60 m), invalid navigation in a mission and non-finite navigation
  data; P2 shall record them in the fault log.
- **Rationale:** Every failure the FMS can detect must reach the crew and maintenance, not stay
  a silent flag.
- **Allocation:** P0 (detection), P2 (fault log)
- **DAL:** A

### HLR-FCS-133 Identical commands in every lane

- **Requirement:** The FMS of each lane shall compute from the voted navigation solution, the
  shared route and the cross-lane-agreed mode inputs only, so that all lanes compute the same
  commands.
- **Rationale:** The mid-value vote of the servo commands assumes the lanes fly the same
  mission; dissimilar control laws stay below the FMS, which feeds them identical references.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-134 Height above ground at elevated fields and above the radar's range

- **Requirement:** Each lane shall learn the ground elevation (altitude minus radar height,
  filtered) while the radar altimeter is valid within its range and use the radar height as the
  height above ground. Above the radar's range it shall use the altitude minus the flight-plan
  aerodrome elevation (the departure before the descent, the destination from the descent on)
  when a route is loaded, otherwise minus the last learned ground elevation, and otherwise mark
  the height invalid; it shall never use the altitude above mean sea level alone. Flight phases,
  automatic take-off and landing and the FMS shall use the height only while it is valid. Near
  the departure or the landing point, a learned ground elevation more than 30 m from the flight
  plan's for 2 s shall be reported as a fault and the flight plan's no longer used. The radar
  height shall be displayed only while it is valid within its range (dashes above it).
- **Rationale:** At an elevated field (Seattle-Tacoma, 132 m) the fallback to the barometric
  altitude showed the height above sea level as the radar height and fed it to height-based
  logic. A ground elevation learned or planned keeps the estimate meaningful above the radar's
  range; the comparison catches a wrong field elevation in the flight plan.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-135 Sideslip and heading in forward flight

- **Requirement:** In forward flight the FCS shall yaw at the turn rate of the flight path
  measured from bank and lateral acceleration, remove the sideslip (HLR-FCS-244; without usable
  air data, turn the nose toward the ground track), and hold the heading reference without a
  steady error (bank trim learned by heading hold), so that in calm air the sideslip stays below
  3 deg and the heading within 1 deg of the reference in autopilot cruise.
- **Rationale:** The coordinated-turn rate g tan(bank)/speed makes wings-level the only straight
  flight, while the tail rotor's side force needs a small bank: in 10 minutes of ALT/HDG/SPD
  cruise the aircraft built 15 deg of sideslip. The ground track is the sideslip reference only
  without air data: in a cross wind it makes the nose follow the track (sideslip equals the
  drift), which HLR-FCS-243 and HLR-FCS-244 removed.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-136 Radar altimeter out of range

- **Requirement:** A lane's radar altimeter that sends no computed data shall be taken as out of
  range, not failed, as HLR-FCS-350 says. Every lane shall know which radars send no computed
  data (FCS_CCDL_RA_NCD in the sensor message), so that the lanes decide alike. An
  out-of-range radar shall not count as invalid and shall keep the radar group usable (no
  RADALT FAIL); a radar that reports a failure, goes stale, sends no computed data while another
  tracks below FNP_RA_OOR_MIN (600 m) or on the ground, or disagrees with the others shall still
  be reported as before (HLR-FCS-103, HLR-FCS-012).
- **Rationale:** The radar altimeter tracks to 2500 ft (762 m) above the ground and sends no
  computed data above it, which is not a failure. Before this, a cruise more than 762 m above
  the ground showed RADALT FAIL and logged three sensor faults for the whole cruise (the KLAX to
  KSFO flight). Two cases were left open (no flight plan and no ground learned; ground more than
  162 m below the reference): HLR-FCS-350 to HLR-FCS-353 close them.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-350 Radar altimeter without a track

- **Requirement:** In flight, a radar altimeter that sends no computed data shall be failed only
  while another lane's radar altimeter tracks with a voted height below FNP_RA_OOR_MIN; on the
  ground (weight on wheels) it shall be failed. Otherwise it has no track, which is not a
  failure: the height above ground without the radar shall not make it a failure.
- **Rationale:** No computed data (SSM NCD) is how a working radar altimeter says it has no track
  (ARINC 429; docs/icd/avionics-buses.md, label 164): above its range, or when it cannot see the
  ground. On aircraft a radar altimeter is failed by its failure warning, by stale data or by a
  cross-check, not by NCD alone. The height without the radar is an elevation measured
  elsewhere (the flight plan's aerodrome, the last ground the radar saw): ground more than
  162 m below it turned NCD into RADALT FAIL and three sensor faults in a climb or a descent
  through the range, and with no such height at all (no plan, no ground learned since
  power-up) NCD was always a failure. A radar that tracks low beside one that does not is a
  real cross-check; on the ground the radar must see the ground.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-351 Height above ground without a radar track

- **Requirement:** In flight, while no radar altimeter tracks and at least one sends no computed
  data, the FCS shall use the height above ground without the radar (HLR-FCS-134) only while it
  is at least FNP_RA_OOR_MIN, which confirms the radars above their range. When that height is
  missing or below FNP_RA_OOR_MIN for FNP_HGT_PERSIST (2 s) with the attitude within the
  radar's beam (FNP_HGT_ATT, 25 deg of bank and pitch; beyond it for FNP_HGT_BEAM_HOLD, 10 s,
  at most), the height above ground shall be
  declared invalid and not used (not guessed); the declaration shall end at once when a radar
  altimeter tracks or the aircraft is on the ground, or when the height without the radar is
  at least FNP_RA_OOR_MIN + FNP_HGT_HYST (620 m).
- **Rationale:** Without a track the radars say the ground is more than 762 m below; a height
  without the radar below 600 m says it is not. One of them is wrong and the FCS cannot tell
  which: as on aircraft that lose the radio altitude, the height is then invalid and the
  functions that need it are not available (HLR-FCS-353), rather than flown on an elevation
  measured elsewhere. With no height without the radar at all, the same holds. The persistence
  is the radar's own (2 s); the hysteresis keeps a climb or descent at 600 m from switching the
  declaration on and off. Beyond its beam a radar altimeter loses the ground by design (a steep
  turn, an upset): that is no disagreement, and the height without the radar is kept, but only
  for the time a recovery takes: a sustained steep turn or an unrecovered upset must not bring
  back the guessed height.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-352 HEIGHT INVALID

- **Requirement:** While the height above ground is declared invalid (HLR-FCS-351) each lane shall
  report FLT_HGT_INVALID with the reason as detail (1: no height without the radar; 2: that
  height below FNP_RA_OOR_MIN) and P2 shall show the caution HEIGHT INVALID with its aural
  alert; the radar height display shows dashes. When the reason is 2, each lane shall also
  report FLT_RA_NO_TRACK for every radar altimeter that sends no computed data, with that lane
  as detail and no crew alert of its own.
- **Rationale:** The crew must know that the FCS has no height above ground and why the modes
  that need it are not available; a caution, because the height-based protections are gone.
  Every radar without a track where the plan or the last ground says the ground is within its
  range may be a common-mode radar fault: it stays in the fault log for maintenance, while the
  crew sees one alert, not a radar failure the FCS cannot confirm.
- **Allocation:** P0, P2
- **DAL:** A

### HLR-FCS-353 Modes that need the height above ground

- **Requirement:** While the height above ground is declared invalid, the AUTO LAND button shall
  not engage AUTO LAND, an engaged AUTO LAND shall be dropped with the AP DISCONNECT annunciation
  (HOVER staying engaged and holding the altitude), and the FMS shall not engage AUTO LAND at
  the landing point but hold the hover over it. Every other function that needs the height
  shall behave as without a height (HLR-FCS-134): AUTO T/O ends, no height-based descent-rate
  limit, no automatic flare of the autorotative landing.
- **Rationale:** An automatic landing schedules its descent on the height above ground; without a
  radar track it would descend on an elevation measured elsewhere. A hover held on the altitude
  is safe, and the crew lands by hand with the HEIGHT INVALID caution showing.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-140 Obstacle list with the route

- **Requirement:** The FMS shall take the obstacle list uploaded with a route only when it carries
  the route's upload number, passes its check (CRC, count, shape, finite position within range,
  size, heading and height) and every other operating lane holds the same list (number and CRC).
  A refused list shall be reported as a fault and shall not change the obstacles in use. After a
  route is loaded the FMS shall be planning (not available for engagement) until the agreed list
  of that route is in use and its path is ready; with no agreed list 3 s after the route was
  loaded it shall report the list missing and have no path. Without an obstacle (an empty list)
  the path shall be the route as uploaded. The lanes shall compare the CRC of the path they fly.
- **Rationale:** The route and its list are one upload: a path planned with another route's
  obstacles could cross the new ones. The list follows the route on CAN-B by up to 1.94 s
  (docs/icd/avionics-buses.md section 3). Every lane plans from the same rounded inputs, so the
  same path; a lane with another path is shown by the FMS disagreement monitor (HLR-FCS-213).
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-141 Obstacle map

- **Requirement:** The FMS shall represent each obstacle of the obstacle list (a box or a vertical
  cylinder standing on the ground, up to 32) by a convex octagon that contains the obstacle
  widened by a lateral safety margin of 25 m on every side, and its top raised by a vertical
  clearance of 15 m. An obstacle's bottom shall not be used: the FMS never flies under an
  obstacle (a bridge, an overhang or a tunnel roof counts as solid down to the ground).
- **Rationale:** The margin covers the main rotor radius (5.1 m), the navigation error and the
  path-tracking error (docs/design/obstacle-avoidance.md section 2). The octagon contains the
  margin circle round every corner, so a path outside it keeps the margin, and its 45 deg corners
  are turns the guidance flies. Flying under a structure would need a clearance the obstacle data
  cannot prove.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-142 Path planning round, over and through obstacles

- **Requirement:** From the present position (or the departure) the FMS shall plan a path through
  every route waypoint in order to the last, inserting avoidance points so that no leg crosses the
  octagon of an obstacle whose raised top is above the lowest altitude the aircraft can have on
  that leg. For each leg it shall take the shorter, each metre climbed above the leg altitude
  counting two metres of path, of: the shortest path round the obstacles at the leg's altitude,
  through any gap between octagons (a channel at least twice the margin wide is flown through);
  and a path that climbs over the obstacles in the way to their highest raised top, not above
  300 m over the route origin (or the leg altitude when higher), round the taller ones, when a
  climb at 75 % of the FMS climb rate reaches each raised top before its margin. The point where
  a climb leaves the last obstacle shall hold the altitude: no descent toward later points before
  it. Legs to avoidance points shall be flown at no more than 20 m/s, slowing from 600 m before
  the first. A point shall be fly-by only when the area of any fly-by turn there is clear of
  obstacles, otherwise fly-over. Without an obstacle in the way the path shall be the route.
- **Rationale:** The crew places blocks, walls and channels on the map and the aircraft must reach
  the destination without touching them, by the shortest way a helicopter can fly: round, over
  when shorter, or through a gap. Lower bounds of the altitude (climb gradient, descent ceilings
  over straight distances) keep every assumption conservative.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-143 Plans refused

- **Requirement:** The planner shall refuse a plan, giving the reason and the route waypoint at
  fault, when a waypoint lies within an obstacle's margin (whatever its height), when no path
  round or over the obstacles reaches a waypoint, when the path needs more than 48 points, or
  after 6 000 000 operations.
- **Rationale:** The FMS must not fly a path it cannot show clear; the crew needs to know which
  waypoint or obstacle to move.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-144 Bounded planning work

- **Requirement:** The planner shall keep its whole state in static memory, do at most 3000
  operations in an FMS step (or one unit of work, at most 516 operations) and continue in the
  next steps, and shall give the same path whatever the number of steps it takes.
- **Rationale:** The FMS shares the first tick of the frame with the input processing (625 us):
  planning is spread over FMS steps (about 30 us each at the 6 to 10 ns per operation measured).
  A deterministic job gives the same path in every lane.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-145 Landing at a point of the map

- **Requirement:** For a landing point the planner shall require the descent column (the point and
  the margin round it) to be clear of every obstacle. It shall keep the straight leg to the
  landing point when no obstacle rises above the approach path over it; otherwise it shall fly a
  straight 500 m final over which no obstacle rises above the approach path, trying in turn the
  direction of the last leg, into the wind (above 3 m/s), and the last leg's direction turned by
  +30, -30, +60, -60 ... 180 deg. When no final is clear it shall plan a steep approach: a hover
  above the landing point at the highest raised top of the obstacles within 100 m (at least 30 m
  above the point), then a vertical descent; above 300 m the plan shall be refused.
- **Rationale:** A helicopter lands in a clearing or a courtyard that no straight final reaches;
  the steep approach keeps the vertical clearance over every nearby obstacle until the aircraft
  is over a column known to be clear.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-146 Flying the planned path

- **Requirement:** The FMS shall fly the planned path (the route's waypoints and the avoidance
  points) as it flies a route, with these additions: no descent toward later points before the
  end of a climb over obstacles; a steep approach's vertical descent no faster than 1.5 m/s. When
  a new route is loaded in flight the path flown shall be kept until the new path is ready. A
  change of the one-engine-inoperative state en route, or a new obstacle list for the loaded
  route during a mission, shall start a new plan to the active waypoint, the path flown being
  kept until it is ready. A plan made during a mission while the aircraft flies on (these, and a
  new route's, to its first waypoint) shall start, in forward flight, from the lead-in point
  2.5 s ahead at the ground velocity when it is clear of every margin, as is the way there, and
  nearer than that waypoint, and the path flown shall go to it first while it is still ahead;
  else from the present position. When the mission starts more than 10 m
  from where its path was planned, or the FMS is engaged again after a hold of its own was ended,
  the FMS shall plan again from the present position and hover until the path is ready. The FMS
  telemetry shall give the path state (OFF, PLANNING, READY, FAILED, HOLD), the active path
  point and the path itself, page by page.
- **Rationale:** A descent started before the obstacle flown over is passed would cut its
  clearance. At no airspeed the vortex-ring risk grows from a sink rate of about 4 m/s (a third
  of the hover induced velocity).
  With one engine out the climb rate falls to 1 m/s: a climb over an obstacle planned with both
  engines may no longer be made. A first leg from far off the planned start may cut a margin.
  In forward flight the aircraft cannot leave its track at once (2 s to roll to the planning
  bank): a first leg at an angle to the track from the present position is flown up to 20 m off,
  beyond the 10 m tracking allowance of the margin; from the lead-in point the turn onto it is a
  planned fly-by turn. In a hover there is no such turn, so a plan held in a hover starts where
  the aircraft is.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-147 No path

- **Requirement:** When there is no path for the loaded route (obstacle list missing, a waypoint
  or the landing column inside a margin, no way round or over, or the planning limits), the FMS
  shall not be available for engagement, shall report the reason as a fault and shall show the
  caution FMS NO PATH; with the FMS engaged in flight it shall stop and hover where it is.
- **Rationale:** The crew must know why the FMS cannot fly the mission; holding a hover keeps the
  aircraft away from obstacles it would otherwise fly toward.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-148 Obstacle proximity monitor

- **Requirement:** In flight the FMS shall show the caution OBSTACLE, report a fault and give a
  shaker cue (rising from half at 15 m to full at the obstacle) while the aircraft is closer than
  15 m horizontally to an obstacle and below its top plus 10 m. When this starts with the FMS
  engaged in a mission, the FMS shall stop and hover where it is.
- **Rationale:** 15 m is the 25 m margin less its 10 m path-tracking allowance: closer, the
  tracking error has used up its share. Stopping keeps the aircraft from closing further; the
  crew takes over.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-149 Go-around among obstacles

- **Requirement:** When a go-around starts, the FMS shall check its whole way back to the
  approach against the obstacles (HLR-FCS-341); when its climb-out is in the way of one it shall
  instead hover, climbing to the missed-approach altitude (or the go-around terrain minimum,
  HLR-FCS-343, when higher), and report the go-around blocked (caution FMS NO PATH).
- **Rationale:** The planned path ends at the landing point: the climb-out beyond it and the way
  back are not part of the plan. A vertical climb over the final approach stays in airspace the
  plan has cleared.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-340 Go-around racetrack

- **Requirement:** A go-around shall fly a racetrack fixed when it starts: a climb-out straight
  ahead along the final track for the distance of the climb to 20 m below the missed-approach
  altitude at 75 % of the FMS climb rate (one engine inoperative: of its climb rate), at least
  75 m and at most 1500 m; a half circle to one side; an outbound leg parallel to the final track;
  and a second half circle onto the final track at the re-entry fix, from which a new approach
  is flown at the missed-approach level. The half circles' radius shall be the larger of the
  radius at 35 m/s and 20 deg of bank (343 m) and the radius at 35 m/s plus the wind speed and
  30 deg. The racetrack shall be computed from the position, the altitude and the wind rounded
  as for a plan (1 m, 1 m, 1 m/s), so that every lane flies the same.
- **Rationale:** The old go-around turned back toward the fix at whatever bank the reference
  point behind the aircraft gave, to a side set by noise, over ground nobody had checked (about
  620 m off the final in the mission of tests/scenarios), and then flew a second, unplanned
  reversal at the fix. A defined racetrack can be checked before it is flown (HLR-FCS-341) and
  shown to the crew; 20 deg is the planning bank of the turns, and the bank limit (30 deg) holds
  the circle with the wind behind.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-341 Go-around check and choice of the racetrack

- **Requirement:** Before a go-around is flown, the FMS shall check its whole racetrack against the
  obstacle map (uploaded and sensed obstacles, with the planner's margins: 25 m around and 15 m
  above): the climb-out against the obstacles above the altitude at its start, the half circles
  and the outbound leg against those above the altitude reached at the climb-out's end, and the
  final from the fix against those above the approach path. It shall try in order the racetrack
  to the right with the fix 3 km out, to the left, and both with the fix 2 km out, and fly the
  first one clear; flying another than the first it shall report it (advisory, no crew alert).
  The side tried first shall be held as route data, the right until routes can name one.
- **Rationale:** The margins are those every planned leg has (HLR-FCS-143). Turning away from an
  obstacle beside the final is the first way out; a nearer fix keeps the racetrack short of an
  obstacle further out. A route that names the side (a valley, a neighbour's airspace) can later
  set it without changing the check.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-342 Go-around with no racetrack clear

- **Requirement:** When the climb-out is clear and no racetrack is, the FMS shall fly the
  climb-out, climb to the highest raised top of the obstacles in the way of the racetracks or to
  the go-around terrain minimum (HLR-FCS-343), when higher than the missed-approach altitude and
  at most 300 m above the origin, hover at the climb-out's end, and show the caution FMS GA
  STRAIGHT (with its aural alert) until a new path or mission.
- **Rationale:** Straight ahead is the way the final approach already cleared; the hover above
  what blocks the turns leaves the way back to the crew. The caution is not FMS NO PATH: the
  aircraft is not stopped where the go-around began, and the crew must know it went on.
- **Allocation:** P0, P2 (alert)
- **DAL:** A

### HLR-FCS-343 Go-around terrain minimum

- **Requirement:** A route's landing point shall carry the go-around terrain minimum (its minimum
  safe altitude field, ICD avionics-buses.md section 3): the highest terrain under any of the
  racetracks (in a 20 m/s wind, either side of the final) plus 50 m, the obstacle clearance of a
  missed approach's final phase. A racetrack shall be clear only when the altitude reached at the
  climb-out's end is at or above that minimum. A route without it (manual routes, mission files,
  terrain check off, the grids not holding the racetracks' area) shall have the racetrack checked
  against the obstacles only, and the FMS shall report that the go-around's terrain was not
  checked (advisory and the mission telemetry, no crew alert); its value shall be checked as any
  minimum safe altitude (HLR-FCS-252) and shall refuse the route only out of that range.
- **Rationale:** The flight computers hold no terrain: the ground station plans the route over
  its terrain data and sends minima (HLR-FCS-255). The landing point's minimum was unused, so it
  carries the go-around's without a change of the route message. The en-route clearance (300 m)
  would put every racetrack near the ground below it, so every go-around would go straight ahead;
  a missed approach is flown on a known path at a low speed, where ICAO PANS-OPS keeps 50 m.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-344 Go-around among sensed obstacles

- **Requirement:** While a go-around's racetrack is flown, each change of the sensed obstacles
  shall have the rest of it checked again (HLR-FCS-341); when a sensed obstacle is in the way the
  FMS shall hover, climbing to the go-around's altitude, and report the go-around blocked. A new
  path that ends at the same landing point shall not restart the go-around flown.
- **Rationale:** The racetrack was clear of what was known when it started; the vision computer
  can see more on the way. A plan begun on the approach and finished in the go-around must not
  make the go-around start again from where the aircraft is.
- **Allocation:** P0
- **DAL:** A

## 18 FCS: cross-channel data link and flight-management equalisation

### HLR-FCS-210 CCDL message layout

- **Requirement:** Each CCDL message shall be serialised byte by byte in a fixed, versioned
  layout: version, message type ('S' sensors, 'C' commands), sending lane, lane state and a
  32-bit sequence number (little-endian), then the payload fields in a fixed order (integers
  little-endian, floats as their IEEE-754 bits), then a CRC-32 of all preceding bytes; the
  layout shall not depend on the compiler's structure layout.
- **Rationale:** Lanes built by different compilers or for different processors read the same
  bytes the same way; the version lets a layout change be detected instead of misread.
- **Allocation:** P0 (fcs_ccdl, fcs_ser)
- **DAL:** A

### HLR-FCS-211 CCDL message checks and faults

- **Requirement:** A lane shall use a CCDL message only when its length, CRC, version, type and
  sending lane are those expected, checked in that order, and shall report each failed check
  with its own fault (FLT_CCDL_LENGTH, FLT_CCDL_CRC, FLT_CCDL_VERSION, FLT_CCDL_TYPE,
  FLT_CCDL_LANE) whose detail gives the channel and the sending lane, held for 16 frames after
  the last rejection.
- **Rationale:** A message that passed the link's frame check can still be from another software
  version, of the wrong kind or misrouted; each cause is told apart for maintenance.
- **Allocation:** P0 (check), P2 (faults)
- **DAL:** A

### HLR-FCS-212 Flight-management state equalisation

- **Requirement:** Each lane shall send in its command message its active route (upload number
  and CRC, zero without a route), active waypoint and mission phase. A lane with a route loaded
  that alone differs, before its step, from two other operating lanes that agree among
  themselves on its route, waypoint and phase shall take their waypoint and phase after
  FMS_EQ_MS (250 ms).
- **Rationale:** A lane that has missed a sequencing step, or whose state was upset, rejoins the
  majority instead of flying another leg; the persistence keeps one-step sequencing lags
  between lanes from causing an equalisation, and a route is never taken from another lane.
- **Allocation:** P0 (fcs_fms, fcs_control)
- **DAL:** A

### HLR-FCS-213 Flight-management disagreement monitor

- **Requirement:** A lane that has differed from another operating lane in active route,
  waypoint or phase for FMS_DISAGREE_MS (1 s) shall report FLT_FMS_DISAGREE with the
  disagreeing lanes, show the FMS DISAGREE caution and the maintenance message
  FMS LANE DISAGREE; the fault shall clear when the lanes agree.
- **Rationale:** A disagreement that equalisation does not resolve (different routes, or a lane
  in the minority that does not recover) is shown to the crew and recorded for maintenance.
- **Allocation:** P0 (monitor), P2 (fault, alert)
- **DAL:** B

### HLR-FCS-214 16-bit fault codes and fault-log layout

- **Requirement:** FCS fault codes shall be held as 16-bit values wherever they are stored or
  sent (fault table, fault log, maintenance text). The fault log in NVM shall be serialised byte
  by byte (little-endian) with a layout version (3): a 20-byte header (marker, version, count,
  head, power cycles, sequence number, CRC-32) and 28-byte records (sequence number, time, power
  cycle, 16-bit code, detail, phase, law, lane, the site of the detection as source, file ID,
  function-name CRC and line, CRC-32). A version 1 or version 2 log shall keep its power cycle
  count and sequence number and have its records erased.
- **Rationale:** The fault catalogue holds more than 255 codes; old records with 8-bit codes
  would be misread with the new layout. The site of the detection lets maintenance find where a
  fault recorded before a power cycle was detected, as the AZOS fault log does.
- **Allocation:** P2 (fcs_maint, fcs_health)
- **DAL:** B

### HLR-FCS-215 FCS fault record

- **Requirement:** Every fault detection of the flight software shall be reported through one
  service that keeps the fault (code, detail) in the P2 fault table and writes a record of the
  AZOS fault log (HLR-AZOS-055) with the AZOS time, the code of the FCS catalogue placed in the
  AZOS application range, the catalogue severity, the source (lane, partition, process), the
  file, function and line of the detection point and the detail. A record shall be written when
  a fault is detected for the first time since power-up or since the fault log was cleared, and
  one FLT_FAULT_CLEARED record when that fault is then no longer detected; a fault that stays
  detected, or comes back, shall not be written again until the fault log is cleared. The P2
  fault table shall count every detection of each fault since P2 started and keep the time of the
  last; the maintenance status shall report both, and the FLT_FAULT_CLEARED record shall carry
  the count.
- **Rationale:** Maintenance must know when, where and by which partition and process each
  fault of the flight software was detected, in the same log and format as the kernel's, without
  a fault that persists or chatters filling the log; the count keeps an intermittent fault
  visible although it is written once.
- **Allocation:** P2 (fcs_health, fcs_lane, fcs_maint)
- **DAL:** B

## 19 FCS: flight safety (law selection on airspeed, coordinated flight, tail rotor, hot and high)

### HLR-FCS-230 Tail rotor drive failure: detection

- **Requirement:** Each lane shall detect a tail rotor drive failure in flight from two
  independent kinds of evidence together: the tail gearbox output speed more than 15 % below
  the rotor speed (transmission sensors of the lane, 100 ms persistence), and the yaw not
  answering: the yaw rate more than 4 deg/s above its command while the tail servo stands more
  than 0.12 of its travel on the opposing side of its trim position, or at its stop, for
  100 ms. When the tail gearbox speed is not monitored (sensors invalid), the yaw evidence alone
  shall detect it with 15 deg/s, 0.4 of travel and 400 ms. Speed evidence alone shall raise
  the warning but no automatic response, and after 3 s the speed sensing shall be reported as
  suspected.
- **Rationale:** The response is drastic (in the hover, engines to idle), so one kind of
  evidence is not enough: a failed speed pick-up must not start it, and a gust yaws the aircraft
  against the pedal for a moment. The failure itself shows in both within 0.3 s in the hover;
  in cruise, where the cambered fin carries most of the anti-torque, the yaw peaks near 6 deg/s
  and shows within 0.7 s.
- **Allocation:** P1 (speed monitor), P0 (yaw monitor, detection)
- **DAL:** A

### HLR-FCS-231 Tail rotor drive failure: vote and latch

- **Requirement:** The detections of the lanes shall be exchanged in the command message of the
  CCDL (layout version 5). The failure shall be latched in a lane when two lanes detect it, when
  the lane detects it with no other lane on the link, or when two other lanes report the latch;
  the idle command of HLR-FCS-236 shall be adopted from two other lanes in the same way. The
  latch shall be cleared only by an FCC reset while no lane detects the failure and the tail
  gearbox speed is not confirmed low. The latch shall be reached within 0.5 s of a drive failure
  in the hover and in cruise, and not at all in gusts, pedal steps, engine failures and the
  other scenarios of the library.
- **Rationale:** The lanes must take the response together; a lane that restarts must join them.
  A reset must not give the engines back while the rotor turns behind a broken shaft.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-232 Tail rotor drive failure: alerting

- **Requirement:** P2 shall raise the warning TAIL ROTOR, with MASTER WARNING and its aural
  alert, while the failure is latched (fault FLT_TR_DRIVE_FAIL) or the tail gearbox speed is
  confirmed low (FLT_TR_SPEED_LOW), and the caution AUTOROT LAND while the flight computers
  command the engines to idle (FLT_TR_AUTOROT); DUAL ENG OUT shall not be shown for engines at
  idle by that command.
- **Rationale:** The crew must know at once why the aircraft yaws and what the computers do
  about it.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-233 Tail rotor drive failure: yaw channel

- **Requirement:** With the failure latched, each control law shall hold its yaw integrator at
  zero and the tail servo at mid-travel, in every law and on the ground, with the transition
  faded as a law change; in forward flight the heading hold shall hold the ground track of the
  moment of the latch instead of the heading.
- **Rationale:** The tail rotor command has no effect any more: a yaw loop would run to its
  limits, and a heading hold would bank the aircraft against a nose that the fin has put
  elsewhere.
- **Allocation:** P0 (guidance, the three lanes)
- **DAL:** A

### HLR-FCS-234 Tail rotor drive failure: flight under power

- **Requirement:** With the failure latched in forward flight at or above 36 m/s of airspeed, the
  FCS shall keep the speed reference between 52 and 65 m/s of airspeed, estimate the sideslip
  with the fin alone, let the collective limit rise by at most 0.08 of travel per second and
  lower it while the sideslip estimate exceeds 14 deg. In cruise at 50 m/s the yaw rate shall
  stay below 25 deg/s, the bank and pitch below 20 deg, and after 20 s the sideslip below 16 deg
  with the airspeed within 2 m/s of the band, the track within 5 deg and the height held.
- **Rationale:** Published procedure for a complete loss of tail rotor thrust with airspeed: the
  fin gives directional stability if the speed is kept and the power reduced. In the model the
  fin holds the torque of level flight only above 38 m/s, with 13 deg of sideslip at 50 m/s and
  11 deg at 60 to 70 m/s, and stalls at 23 deg.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-235 Tail rotor drive failure: autopilot modes

- **Requirement:** With the failure latched in flight, HOVER, AUTO T/O and AUTO LAND shall be
  disengaged and their buttons refused, with the advisory HOVER UNAVAIL (FLT_TR_NO_HOVER); ALT,
  HDG (holding the track), SPD (inside the band), NAV and the flight management shall stay
  available under power. With the failure latched on the ground, AUTO T/O shall be refused.
- **Rationale:** A hover needs the tail rotor; the modes that only need the cyclic and the
  collective remain useful to reach a landing site.
- **Allocation:** P0, P2 (alert)
- **DAL:** A

### HLR-FCS-236 Tail rotor drive failure in the hover or at low speed

- **Requirement:** With the failure latched in flight in the low-speed law, or below 36 m/s of
  airspeed, the FCS shall command the engines to idle at once and fly the automatic
  autorotative landing (HLR-FCS-238). From a 3 m hover the touchdown shall be below 2.5 m/s of
  descent, 2 m/s of ground speed and 10 deg of bank and pitch, with the yaw rate below
  120 deg/s; from 80 m at 25 m/s in the climb, below 2.5 m/s of descent and 12 m/s of ground
  speed with the yaw rate below 30 deg/s. From a 30 m hover the touchdown shall be within
  12 deg of level, below 4 m/s of ground speed and below 9.1 m/s of descent.
- **Rationale:** Published procedure: in the hover, close the throttles and land; without
  airspeed for the fin, enter autorotation. The torque is the cause of the rotation, and the
  engines at idle remove it. A hover at 30 m is inside the height band from which no engine-off
  landing of the model is soft (the best collective schedule found touches down at 7.1 m/s; 12 m
  gives 3.2 m/s and 15 m 3.9 m/s; tail-rotor-failure.md section 6 has every height from 3 to
  400 m, with a hard landing or a crash between 13 and about 280 m); 9.1 m/s (30 ft/s) is the velocity change of the first seat dynamic test of
  CS 27.562(b), used here as the bound of a survivable landing, not of a soft one.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-237 Tail rotor drive failure during a mission or under the autopilot

- **Requirement:** With the failure latched under power, an engaged flight-management mission
  shall continue along its route inside the speed band without go-around; on the approach or
  the landing phase, when the distance to the landing point is the glide distance from the
  present height (ground speed x 0.75 x height / 9 m/s + 100 m), the autorotative landing shall
  be requested. Under power the FCS shall not command a descent below 100 m, and shall request
  the autorotative landing below 40 m. The AUTO LAND button shall request it at any time. In
  calm air the touchdown of a mission shall be within 250 m of its landing point and 40 m of
  the centre line of its last leg, below 2.5 m/s of descent and 12 m/s of ground speed.
- **Rationale:** Published procedure: fly to a suitable area under reduced power, then land in
  autorotation, the engines at idle before touchdown. A powered run-on landing is not possible
  in the model: below 38 m/s the fin does not hold the torque of level flight. The glide needs
  height: an approach flown down to the ground under power would arrive at 50 m/s.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-238 Automatic autorotative landing

- **Requirement:** In AUTOROTATION in NORMAL law with the cyclic centred, the FCS shall fly the
  landing: glide at 30 m/s of airspeed (the present airspeed when slower and below 120 m), with
  the collective governing rotor speed; flare to 20 deg nose up from the height the present
  rate of descent covers in 2.2 s until the ground speed is below 8 m/s, the cushion holding
  4.5 m; then 5 deg nose up and a descent of at most 1.5 m/s to the ground; the pitch command
  limited so that the tail stays 0.6 m clear. Entered in the low-speed law, the collective
  shall follow a profile of rate of descent against height (0.8 m/s at the ground, 1.5 m/s2),
  held from the start below 6 m. In autorotation the control laws shall add no pedal for the
  collective. After the touchdown the attitude shall be held level while the aircraft slides
  faster than 2 m/s, for 8 s at most, the collective coming down at 0.25 per second. Above 60 m
  with more than 3 m/s of wind, the tail rotor working and no lateral autopilot or flight
  management mode, the glide shall turn into the wind at 6 deg/s at most. In the flare the rotor speed shall be let rise to 102 % at the glide speed
  (100 % from 15 m/s above it). From 30 m/s at 200 m and from 45 m/s at 150 m the touchdown
  shall be below 2.8 m/s of descent and 14 m/s of ground speed with less than 8 deg of bank and
  pitch; over the safe envelope of autorotation-envelope.md (heights, speeds, masses and winds
  outside the height-velocity avoid area) the touchdown shall meet the same bounds, no entry
  there failing that the law of before landed.
- **Rationale:** The landing that the tail rotor procedure ends with must not depend on the crew
  finding the flare height; the same law serves a failure of both engines. A tail or cross wind
  adds to the ground speed at the touchdown; the landing is made into the wind and the turn
  completed by 200 ft (FAA-H-8083-21B chapter 11). The rotor speed stored in the flare is the
  energy of the cushion (AAIB 3/2015 appendix A: collective to cushion the landing).
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-239 Engines to idle

- **Requirement:** P0 shall pass the idle command of HLR-FCS-236 and HLR-FCS-237 to P1, and P1
  shall then treat an engine switch at FLY as a switch at IDLE and, in flight, govern the
  engines at the flight idle speed (65 % N1), at which they deliver less than the accessories
  take.
- **Rationale:** The crew's switches stay where they are; an FCC reset on the ground gives the
  engines back. At ground idle the two engines still deliver 58 kW to the rotor: that torque
  turned the aircraft through the flare with nothing to oppose it.
- **Allocation:** P0, P1
- **DAL:** A

### HLR-FCS-240 Forward-flight mode on airspeed

- **Requirement:** With usable air data (valid, and the airspeed not declared unreliable by
  HLR-FCS-115), the FCS shall enter the forward-flight mode when the voted calibrated airspeed is
  above 15 m/s and the ground speed along the heading above 5 m/s, and shall leave it when that
  airspeed is below 10 m/s or that ground speed below 2 m/s.
- **Rationale:** The forward-flight law (turns by bank, turn coordination, speed reference)
  belongs to the aerodynamic regime, which the airspeed gives: on ground speed, an aircraft
  flying at 30 m/s into a 20 m/s head wind fell back to the hover law, and one at 15 m/s of ground
  speed in a 20 m/s tail wind flew the forward-flight law backwards through the air. The ground
  speed floor keeps the low-speed law, which alone holds a position over the ground, for a hover
  or an approach to the hover in a wind above 15 m/s. The two bands are hysteresis.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-241 Law selection without air data

- **Requirement:** Without usable air data, the speed of HLR-FCS-240 shall be the ground
  velocity along the heading less the estimated wind (HLR-FCS-110) when a wind estimate is held,
  else the ground speed along the heading, and while airborne the FCS shall report it (fault
  FLT_LAW_GND_SPEED, advisory FCS GND SPEED).
- **Rationale:** The mode must stay available after the loss of air data. With the last wind the
  law does not change at the moment of the loss (an aircraft at 30 m/s into a 20 m/s wind would
  otherwise fall back to the hover law at once); the crew must know that the speed is no longer
  measured in the air, and that after a wind change the law changes at another airspeed.
- **Allocation:** P0, P2 (alert)
- **DAL:** A

### HLR-FCS-242 Airspeed where the air matters, ground speed where the ground does

- **Requirement:** The FCS shall use: the true airspeed (ground speed along the heading without
  usable air data) to turn the lateral acceleration into the coordinated turn rate; the
  horizontal airspeed (the voted airspeed above 15 m/s, else the ground velocity less the
  estimated wind, else the ground speed) for the vortex-ring cue; the ground speed for the
  HOVER deceleration, position hold, AUTO LAND and the translational-rate command. In the
  low-speed law, full forward cyclic shall command 18 m/s of ground speed plus the tail-wind
  component along the heading (ground speed less voted airspeed, filtered; nothing below 3 m/s,
  the whole component from 6 m/s, at most 30 m/s).
- **Rationale:** A turn is coordinated in the air mass, and the rotor meets its own wake at low
  airspeed, whatever the ground speed; stopping over a spot and landing are ground-referenced.
  Without the extension, an aircraft accelerating down wind in a 20 m/s wind would stop at 18 m/s
  of ground speed, below the airspeed of the forward-flight mode, and could not leave the hover
  law.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-243 Sideslip estimate

- **Requirement:** Each lane shall estimate the sideslip as the angle from the heading of the
  ground velocity less the estimated wind. The wind component across the heading shall follow,
  with a 5 s time constant, the sideslip measured from the balance of the side forces: the
  lateral specific force (IMU) against the side force of the tail rotor, computed from the voted
  tail servo position, rotor speed, yaw rate and air density, divided by the side force of the
  fin and the tail rotor per radian of sideslip. That measurement shall be used from 15 m/s of
  calibrated airspeed (in full from 25 m/s); below, the cross wind shall be remembered. The
  estimate shall be valid with a wind estimate held, valid velocity, attitude and true airspeed
  above 15 m/s, and the airspeed not declared unreliable.
- **Rationale:** The aircraft has no sideslip sensor. The ground track gives the sideslip only
  in calm air: in a cross wind the difference between track and heading is the drift angle, and
  a yaw law that removes it flies with that much sideslip. The lateral specific force is what
  the slip ball shows; the tail rotor's side force, which the rotor torque sets, has to be taken
  out of it first, or centring the ball would fly with several degrees of sideslip.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-244 Coordinated flight in wind

- **Requirement:** In forward flight the FCS shall add to the turn-rate command of HLR-FCS-135 a
  yaw rate of 0.2 /s times the estimated sideslip (at most 3 deg/s), and the ground-track term
  of HLR-FCS-135 only when no sideslip estimate is valid. The lateral guidance shall hold ground
  tracks: the flight management through its bank command, and NAV through a heading reference
  equal to the waypoint bearing less the drift angle. In a steady 10 m/s cross wind at 50 m/s
  the sideslip shall stay below 3 deg in autopilot cruise and on a mission leg, with the heading
  crabbed into the wind and the cross-track error of the mission leg below 30 m.
- **Rationale:** With the nose turned to the ground track, a 10 m/s cross wind at 50 m/s gave
  11 deg of sideslip on missions and in ALT/HDG/SPD cruise: side force on the cabin, more power,
  less margin to the fin's stall. The aircraft should fly through the air nose first and hold
  the track with a crab angle.
- **Allocation:** P0
- **DAL:** A

### HLR-FCS-245 Slip indication

- **Requirement:** The FCS telemetry shall carry the lateral specific force, the estimated
  sideslip and its validity, and the primary flight display shall show the slip ball (lateral
  specific force) under the roll scale and the estimated sideslip in degrees when it is valid.
- **Rationale:** The crew needs the conventional slip indication to judge the coordination, by
  hand or with the autopilot, and the estimate the yaw law uses.
- **Allocation:** P0, P3 (telemetry); ground station (display)
- **DAL:** A

### HLR-FCS-246 Coming off the collective limit

- **Requirement:** While the vertical-speed law holds the collective at the collective limit
  (HLR-FCS-040), the part of the proportional term that the limit takes off the heave integrator
  (HLR-FCS-200) shall be given back to the integrator as the demand falls, so that the
  collective leaves the limit by the present proportional term only; a limit that lets go while
  the demand lasts shall cause no step. After the lever has been at the top for 8 s and is back
  in the detent, at 30 deg C and 2000 m the aircraft shall lose less than 1 m with the rotor
  within 99..101 % from 5 s on, and at 35 deg C and 2500 m (the hover ceiling) less than 3 m
  with the rotor above 97 % and back at its hover speed from 30 s on.
- **Rationale:** In a climb that the power limit does not allow, back-calculation keeps the
  integrator below the limit by the saturated proportional term (0.24 of collective). When the
  lever came back to the detent that term changed sign and the collective fell by twice as much,
  to 0.30 against 0.655 in the hover: the engines ran down to 35 % torque, the aircraft sank,
  and the recovery ran into the torque limit and the rotor-droop limit (3.1 m lost at 30 deg C
  and 2000 m; 19.8 m at the hover ceiling, where no power is left to stop a sink, with the rotor
  at 97.9 % for more than 30 s).
- **Allocation:** P0 (control laws, the three lanes)
- **DAL:** A

### HLR-FCS-247 Power loss of both engines

- **Requirement:** In flight, when the larger voted engine torque is below 5 % and the voted
  rotor speed is below 98 % and falling faster than 2 %/s, or below 99.5 % and falling faster
  than 6 %/s, for 0.05 s, the FCS shall declare a power loss and enter AUTOROTATION (HLR-FCS-039)
  without waiting for the engine states. The declaration shall clear on the ground; when an
  engine torque exceeds 20 %; when the engine states have confirmed it and an engine delivers
  power again; and after 3 s without that confirmation. One engine failing, the lever put fully
  down, a flare and the one-engine-inoperative transients shall not declare it. From cruise at
  20 to 65 m/s the declaration shall follow the flame-out of both engines within 0.15 s.
- **Rationale:** The engine states (N1 below 55 % for 0.3 s) confirm a flame-out about 1.5 s
  after it, when a rotor at cruise power (23 %/s at 65 m/s) is already below the power-off
  minimum of the type certificate (85 %, UK CAA TCDS UK.TC.R.00064 III.9): with the late entry
  the double engine failure above 55 m/s was lost. The collective must be lowered at once
  (FAA-H-8083-21B chapter 11, p. 11-2; AAIB 3/2015 appendix G: the rotor reaches the transient
  power-off minimum in about 2 s). A flamed-out engine reads no torque at once (the freewheel
  overruns); the thresholds keep a margin of 2 over the least torque and 4 over the fastest
  rotor decay seen in the transients flown without a failure (control-law-design.md 5.7).
- **Allocation:** P0 (modes, the three lanes)
- **DAL:** A

### HLR-FCS-248 Autorotation entry

- **Requirement:** On entering AUTOROTATION in flight in NORMAL or DEGRADED law, the FCS shall
  lower the collective at 3 per second (the full range in a third of a second) until the rotor
  speed predicted 0.8 s ahead has drooped below 100 % and is back at it, or is 2 % above it
  (engines idled by the FCS, the rotor not yet drooped). In NORMAL law in forward flight with the cyclic centred it shall
  at the same time command aft cyclic: the pitch attitude of the entry plus 1 deg per m/s of
  airspeed above the glide speed (at most 15 deg), then the pitch that keeps the load factor at
  1 g x (rotor speed / 100 %)^2 (within +-20 deg), and at the end of the entry hand over to the
  speed loop without a step, which brings the airspeed to the glide speed (30 m/s, the least
  rate of descent) at 2.5 m/s2 down and 1.5 m/s2 up. In DIRECT law there shall be no entry.
- **Rationale:** FAA-H-8083-21B chapter 11, p. 11-3: "immediately apply simultaneous down
  collective, aft cyclic"; as the collective comes down at cruise the nose pitches down and the
  disc unloads, and the rotor then loses more speed than the collective alone recovers (at
  65 m/s 79 % with the attitude held, 85 % with the aft cyclic). EC135 T2+ checklist (AAIB
  3/2015 appendix A): collective to keep the rotor speed in limits, 60 KIAS for the least rate
  of descent.
- **Allocation:** P0 (guidance, the three lanes)
- **DAL:** A

### HLR-FCS-249 Rotor speed in autorotation

- **Requirement:** In AUTOROTATION in NORMAL and DEGRADED law after the entry, the collective
  shall hold the rotor speed predicted 0.8 s ahead at 100 % with a proportional-integral law,
  without the step of a reset at the end of the entry. From failures of both engines at 2700 kg
  at 20, 40, 55 and 65 m/s at 400 m and from the hover at 150, 300 and 500 m, the rotor speed
  from 0.5 s after the failure to the cushion shall stay within the power-off limits of the
  type certificate, 85 to 106 %.
- **Rationale:** UK CAA TCDS UK.TC.R.00064 III.9 (EC135 T2+): power off at most 106 %, at least
  85 % above 1900 kg. The governor of before (proportional on the present rotor speed, its
  integrator wound down to 0 during the entry) let the rotor reach 110 % after the 40 m/s
  entry; the prediction raises the collective as the rotor speed rises, as a pilot does on the
  needle's movement (FAA-H-8083-21B chapter 11, p. 11-3: raise the collective when the rpm is
  high).
- **Allocation:** P0 (guidance, the three lanes)
- **DAL:** A

## 20 FCS: long-range navigation and routes

Design and error budget: [long-range-navigation.md](../design/long-range-navigation.md).

### HLR-FCS-250 Positions as WGS-84 position codes

- **Requirement:** The flight software shall hold every position it keeps, votes, compares or
  sends to another lane (the GNSS position, the navigation position, the position-hold
  reference, the selected waypoint, the waypoints and path points of a route) as a WGS-84
  latitude and longitude in 32-bit position codes of pi / 2^31 rad, and shall compute metres
  only from differences of codes. The horizontal navigation filter shall work in metres north
  and east of an anchor position that follows the aircraft (moved to it when the estimate is more
  than 500 m away), so that the navigation position is valid, with the same resolution, at any
  distance from the start of the flight within 89 deg of latitude.
- **Rationale:** Metres from a fixed origin lose resolution and distort with distance: the
  former frame limited routes to 200 km. An integer code is exact, the same in every lane and on
  every processor, and its 9.3 mm are finer than any sensor; longitude differences wrap by
  themselves at 180 deg.
- **Allocation:** P0 (fcs_geo, fcs_nav, fcs_vote, fcs_guidance)
- **DAL:** A

### HLR-FCS-251 Legs flown as great circles, in the frame of their end

- **Requirement:** The FMS shall fly each leg of its path in a frame centred on the leg's end
  point: the azimuthal-equidistant projection about that point on the sphere of the WGS-84
  Gaussian radius of curvature there, written in the coordinates of the route (metres north and
  east of the route's reference point, continued at the leg's end). The leg shall be the great
  circle to its end; leg lengths and the distance to go shall be distances on that sphere. The
  aircraft's velocity shall be mapped from true north and east at the aircraft into the frame,
  and the FMS's velocity and heading commands back. The arithmetic of a frame point (single
  precision, from differences of position codes) shall be good to 0.01 m within 3 km of the
  centre and 1.5 m at 4000 km. Obstacles, the path planning and the path in the telemetry shall
  stay in the frame of the route's reference point.
- **Rationale:** A plane fixed at the departure distorts far from it; a frame per leg is exact
  where the FMS steers to (the active waypoint, the landing point) whatever the length of the
  route, and a leg to the centre of an azimuthal-equidistant frame is a straight line of true
  length. The coordinates of the route keep the numbers of short routes as they were.
- **Allocation:** P0 (fcs_geo, fcs_fms, fcs_fms_path)
- **DAL:** A

### HLR-FCS-252 Route upload as WGS-84 positions

- **Requirement:** The route shall be read as scaled integers: a reference point (latitude and
  longitude codes, elevation above mean sea level in cm: the departure, the centre of the frame
  of the obstacle list and the datum of the obstacle heights) and, for each waypoint, latitude
  and longitude codes, altitude above mean sea level in cm, the minimum safe altitude of the leg
  to it in cm (or none declared), the ground speed of the leg in cm/s and the type; the CRC-32
  of HLR-FCS-121 shall cover these fields serialised byte by byte. A route shall be rejected as
  a value out of range when a position is beyond 89 deg of latitude, a waypoint is farther than
  4000 km from the reference point, a leg is longer than 4000 km, or an altitude, a declared
  minimum or a speed is outside its limits.
- **Rationale:** The route is geodetic end to end: no local frame is shared between the loader
  and the lanes, and no rounding of a float decides whether two lanes hold the same route. The
  4000 km are what single-precision metres resolve to 0.25 m, far beyond the range of the fuel.
- **Allocation:** P0 (HAL route register)
- **DAL:** A

### HLR-FCS-253 Positions between the lanes

- **Requirement:** The CCDL messages (layout version 4) shall carry the GNSS position, the
  selected waypoint and the position-hold reference as position codes. Each lane shall vote the
  GNSS positions and the selected waypoints of the lanes in metres from one position (the
  navigation anchor, one lane's waypoint), with the miscompare thresholds of HLR-FCS-012, and a
  lane that is not engaged shall take the position-hold reference voted from the engaged lanes
  as a position.
- **Rationale:** The lanes may hold different anchors; a position code means the same in every
  lane, a distance from an anchor does not.
- **Allocation:** P0 (fcs_ccdl, fcs_vote, fcs_p0_io)
- **DAL:** A

### HLR-FCS-255 Minimum safe altitude of a route leg

- **Requirement:** The FMS shall reject a route (status TERRAIN, fault with the waypoint) in which
  a leg that declares a minimum safe altitude, other than the leg to the landing point, is flown
  below it (the altitude of its waypoint) or entered below it (the altitude of the waypoint
  before).
- **Rationale:** The minimum of each leg (the highest terrain in a corridor round the leg plus a
  clearance) is computed where the terrain is known, on the ground, and travels with the route
  under its CRC; the lanes then refuse a route into terrain whatever the loader's own checks.
  Entering a leg at or above its minimum makes a step climb happen before the high ground. The
  leg to the landing point is the approach (take-off and landing are excepted from en-route
  minima, ICAO Annex 2, 5.1.2; 14 CFR 91.177).
- **Allocation:** P0 (fcs_fms), P2 (fault)
- **DAL:** A

### HLR-FCS-256 Vertical path not below the minimum safe altitude

- **Requirement:** On a leg that declares a minimum safe altitude the FMS's altitude target shall
  not be below the lower of that minimum and its approach path to the landing point (the landing
  point's altitude plus the approach height of the route distance to it). On the leg after, the
  altitude target shall come down from where it was at the waypoint along the descent path
  gradient (4 deg), not in a step.
- **Rationale:** The FMS starts a descent toward a lower waypoint ahead before reaching it; over
  high ground that descent must wait for the leg that allows it. The descent to the landing
  point is the one flown below the en-route minimum, and only on the approach path the mission
  planning has checked against the terrain.
- **Allocation:** P0 (fcs_fms)
- **DAL:** A

### HLR-FCS-257 Below the minimum safe altitude

- **Requirement:** In a mission (started, with the FMS engaged or the crew flying), airborne on a
  leg that declares a minimum safe altitude, the FMS shall report the aircraft below it when its
  altitude is more than 30 m under the lowest of: that minimum; the climb-out line (the altitude
  at which the mission started plus 3.3 % of the distance from where it started, wherever the
  aircraft stood then); and the approach path to the landing point, for 3 s. P2 shall raise the fault and the caution
  BELOW MSA with its aural alert; both shall clear when the aircraft is no longer below.
- **Rationale:** A descent by hand with the mission under way, or a climb that does not keep up
  (one engine out), takes the aircraft below the altitude the route was accepted for; the crew
  must be told while there is height left. Take-off and landing are flown below the en-route
  minimum by necessity (ICAO Annex 2, 5.1.2; 14 CFR 91.177): the climb-out line is the
  procedure design gradient of an instrument departure (ICAO Doc 8168), the approach path the
  FMS's own.
- **Allocation:** P0 (fcs_fms: monitor), P2 (fault, alert)
- **DAL:** B

### HLR-FCS-258 Fuel at the destination

- **Requirement:** In a mission, airborne in cruise, descent or approach, and neither climbing
  nor accelerating to the cruise speed, the FMS shall predict the usable fuel at the destination
  from the fuel on board, the present fuel flow of both engines and its time estimate to
  touchdown, and shall report the prediction, with the final
  reserve (30 minutes at the fuel flow of the cruise), in its telemetry. When the prediction is below
  the final reserve for 30 s, P2 shall raise the fault and the caution DEST FUEL LOW with its
  aural alert; both shall clear when the prediction is 5 kg or more above the reserve, and when
  the mission ends.
- **Rationale:** A route is limited by the fuel, and wind, a lower level or a slower speed than
  planned change what is left at the end. The crew must know while there is still a choice
  (land short, change the speed or the level). The reserve is that of an IFR flight in a
  helicopter: 30 minutes at normal cruising speed after the first point of intended landing
  (14 CFR 91.167(a)(3); ICAO Annex 6 Part III). The prediction is not made in the climb, whose
  fuel flow would understate the range, nor in the acceleration that follows it, when the time
  to go at the present speed is too long (at the level-off of a flight from Los Angeles to San
  Francisco: 9 kg short of empty predicted at 50 m/s, 112 kg a minute later at 70 m/s).
- **Allocation:** P1 (fuel on board, fuel flow), P0 (fcs_fms: prediction), P2 (fault, alert)
- **DAL:** C

### HLR-FCS-259 Climb at the climb speed, descent at the descent speed

- **Requirement:** While the altitude target of a mission is more than 50 m above the aircraft,
  until it is less than 15 m above it, the FMS shall limit the speed target of the leg to the
  climb speed (50 m/s). The speed target above the climb speed shall then be granted at
  0.25 m/s2 while the aircraft is within 5 m under its altitude target or above it, and taken
  back at the same rate while it is more than 15 m under. In DESCENT and APPROACH the speed
  target shall not exceed the descent speed (50 m/s).
- **Rationale:** The climb rate the FMS commands (up to 4 m/s) must be available within the
  engine limits whatever speed is planned for the cruise: the climb-out is planned against the
  terrain, and monitored (HLR-FCS-257), with the gradient it gives. Near sea level a cruise at
  70 m/s takes nearly all the power the transmission allows; climbing at that speed the aircraft
  gained 1 m/s (1.5 %) and, in the first trial of a flight from Los Angeles to San Francisco,
  flew into the Santa Monica mountains 21 km after the take-off with the BELOW MSA caution on.
  At 50 m/s the same aircraft climbs at 4 m/s (8 %) from sea level to 4000 m. The acceleration
  to a fast cruise takes power too: at the guidance's own acceleration the level-off at 1000 m
  toward 70 m/s lost 60 m and fell back into the climb, again and again; granted at 0.25 m/s2,
  and taken back when the altitude sags, the speed asked for is reached when the power allows it
  and otherwise the fastest speed at which the level is held. Down the 4 deg descent path a
  ground speed of 65 m/s asks for 4.5 m/s, more than the 4 m/s the FMS descends at: in the first
  250 km flight the aircraft fell more than 60 m behind the path (path-limit fault); at 50 m/s
  the path takes 3.5 m/s.
- **Allocation:** P0 (fcs_fms)
- **DAL:** A

## 21 FCS: electrical power and lane power supply

Design, feed table and measured behaviour: [electrical-power.md](../design/electrical-power.md).

### HLR-FCS-270 Lane supply monitoring

- **Requirement:** Each lane shall measure the voltage at the input of its own power supply every
  frame and send it to the other lanes in its sensor message. The supply voltages shall not be
  voted or compared across lanes. A lane whose supply voltage stays below HLT_BUS_LOW_V (22 V)
  for HLT_PERSIST_POWER (0.2 s) shall raise FLT_POWER_LOW with the lane as detail, in every lane
  that receives the value, and the caution FCC POWER.
- **Rationale:** The lanes are fed from different buses (DC BUS 1, DC BUS 2, essential bus), so
  their supply voltages differ by design and a cross-lane comparison would fail a healthy lane
  when one bus is on the battery.
- **Allocation:** P0 (input, status), P2 (monitor, alert)
- **DAL:** A

### HLR-FCS-271 Ride-through of supply interrupts

- **Requirement:** A lane whose supply voltage falls below PWR_INT_V (16 V) shall keep every
  function and stay engaged while the interrupt is shorter than PWR_SHUTDOWN_MS (150 ms), and
  shall record each interrupt it rode through once, as FLT_PWR_INTERRUPT with its length.
- **Rationale:** The clearing of a fault on another bus pulls every bus down for up to 70 ms
  (electrical-power.md section 4); the power supply of a lane holds it up for PWR_HOLDUP_MS
  (200 ms), and no lane may be lost to such a transient.
- **Allocation:** P0 (fcs_power), P2 (record)
- **DAL:** A

### HLR-FCS-272 Orderly shutdown on loss of supply

- **Requirement:** A lane whose supply has been below PWR_INT_V for PWR_SHUTDOWN_MS (150 ms)
  shall open its servo engage relay, report the lane state OFF in its CCDL messages for as long
  as it runs, and raise FLT_PWR_SHUTDOWN, whose record shall be written to the NVM fault log
  before the hold-up time PWR_HOLDUP_MS (200 ms) ends.
- **Rationale:** The lane leaves the vote in a defined way before its processor stops, the other
  lanes learn that it left for lack of power and not for a fault, and the cause is in its fault
  log after the restart.
- **Allocation:** P0 (fcs_power, engagement), P2 (record)
- **DAL:** A

### HLR-FCS-273 Lane away for loss of supply

- **Requirement:** A lane that reported the state OFF shall be marked away by the other lanes:
  they shall not vote it failed for its silent CCDL link, and shall raise FLT_PWR_LANE_AWAY
  (detail: the lane) and the caution FCC POWER until it has rejoined. After PWR_REJOIN_MAX (3)
  rejoins of a lane, a further power-down of that lane shall not be accepted as an announcement
  (FLT_PWR_REJOIN_LIMIT): it shall then be voted failed like any lane whose link fails.
- **Rationale:** A vote-out is latched until the crew presses FCC RESET (HLR-FCS-015); a lane
  that only lost its power has no fault and should come back by itself when the power does, but a
  supply that keeps dropping is a failure.
- **Allocation:** P0 (fcs_power, lane monitoring), P2 (faults, alert)
- **DAL:** A

### HLR-FCS-274 Restart in flight and re-engagement

- **Requirement:** A lane that starts again in flight after a loss of its supply, or whose supply
  comes back before its hold-up time ends, shall pass its power-up BIT, take the engaged lanes'
  integrators and guidance states over the CCDL (HLR-FCS-017) and re-engage by itself only when
  its command has agreed with the voted command within VOT_OUTPUT_THRESHOLD (0.06) for
  VOT_REENGAGE_FRAMES (1 s). The re-engagement shall change no voted servo command by more than
  0.01 of half stroke from one frame to the next and shall change pitch and roll by less than
  0.5 deg.
- **Rationale:** The third lane is recovered without crew action after a power interrupt, and
  only once it computes the same command as the lanes that kept flying, so its return is not felt.
- **Allocation:** P0 (engagement, equalisation), P2 (record FLT_PWR_REJOIN)
- **DAL:** A

### HLR-FCS-275 Electrical power system monitoring

- **Requirement:** P2 shall read the electrical power system data (HLR-HAL-080) in every
  continuous BIT run (80 Hz) and raise, each from its own monitor: FLT_ELEC_DATA when the data
  have been missing or invalid for 1 s; FLT_ELEC_GEN_OFF (detail: generator) when a generator
  has been off line for 1 s while its engine is in IDLE, FLY or OEI; FLT_ELEC_BUS_OFF (detail:
  bus) when DC BUS 1, DC BUS 2 or the essential bus has been below ELC_BUS_OFF_V (16 V) for
  0.5 s; FLT_ELEC_BATT_ONLY when for 1 s no generator and no external power is on line and the
  battery discharges (above ELC_BAT_DISCH_A, 2 A), in flight or with an engine running;
  FLT_ELEC_BATT_LOW when, on battery only, the endurance (HLR-FCS-276) has been below
  ELC_ENDURANCE_LOW_MIN (5 min) for 1 s; FLT_ELEC_BATT_OFF when the battery has not been connected
  for 1 s; FLT_ELEC_BATT_DISCH when the battery has discharged for 10 s with a generator or
  external power on line; FLT_ELEC_TIE_OPEN (detail: tie) when a bus tie has been open for 1 s.
  While the data are invalid the other detections shall hold.
- **Rationale:** Every electrical failure that removes a source of the flight computers, or
  leaves them on the battery, is detected and recorded with its own code.
- **Allocation:** P2 (fcs_elec)
- **DAL:** B

### HLR-FCS-276 Battery endurance

- **Requirement:** While the battery is the only source, P2 shall compute the battery endurance
  in minutes as the charge above ELC_SOC_RESERVE (10 %) of ELC_BAT_CAP_AH (40 Ah) divided by the
  battery current, limited to 0 .. ELC_ENDURANCE_MAX_MIN, and report it in the telemetry;
  otherwise it shall report ELC_ENDURANCE_NONE.
- **Rationale:** On battery only the flight computers stop when the battery is empty: the crew
  must know how long they have to land.
- **Allocation:** P2 (fcs_elec)
- **DAL:** B

### HLR-FCS-277 Electrical crew alerts

- **Requirement:** P2 shall raise the crew alerts of Table 1b from the detections of HLR-FCS-275
  and HLR-FCS-270 to HLR-FCS-273.
- **Rationale:** The crew is told which source or bus is lost and, on battery only, that the
  flight must end within the endurance.
- **Allocation:** P2 (fcs_elec, fcs_health)
- **DAL:** B

Table 1b: electrical crew alerts.

| Message | Level | Condition |
|---|---|---|
| BATT ONLY | Warning | FLT_ELEC_BATT_ONLY active: no generator on line, the battery discharging, in flight or with an engine running |
| BATT LOW | Warning | FLT_ELEC_BATT_LOW active: on battery only with less than 5 min of endurance |
| GEN 1 DISCON, GEN 2 DISCON | Caution | FLT_ELEC_GEN_OFF of that generator active |
| DC BUS 1 OFF, DC BUS 2 OFF, ESS BUS OFF | Caution | FLT_ELEC_BUS_OFF of that bus active |
| BATT DISCON | Caution | FLT_ELEC_BATT_OFF active |
| BATT DISCH | Caution | FLT_ELEC_BATT_DISCH active |
| FCC POWER | Caution | FLT_POWER_LOW, FLT_PWR_SHUTDOWN or FLT_PWR_LANE_AWAY active |
| BUS TIE OPEN | Advisory | FLT_ELEC_TIE_OPEN active |

### HLR-FCS-278 Electrical telemetry

- **Requirement:** The telemetry shall carry the electrical power system data last read, their
  validity, the battery endurance, one bit per confirmed electrical detection, the supply voltage
  of each lane, the lane's supply state, the number of supply interrupts it rode through and the
  lanes away for loss of supply.
- **Rationale:** The ELEC page of the ground station and the scenario tests show what the flight
  computers know of the electrical system, not the simulator's truth.
- **Allocation:** P0 (lane supply), P2 (electrical system), P3
- **DAL:** D

## 22 Backup control unit

The backup control unit (BCU, `apps/backup`) is a separate computer with its own software. Its
design, the arbitration in the motor control electronics, the engagement transient and how it
flies are in [backup-fcs.md](../design/backup-fcs.md). The requirements of the arbitration in the
MCE are interface requirements on the actuator equipment (backup-fcs.md section 5, IR-MCE-01 to
06); here the MCE firmware is part of the simulator.

### HLR-FCS-279 Lanes while the backup control unit flies

- **Requirement:** While an MCE channel of a lane reports backup mode, the lane shall not be
  engaged, shall raise FLT_BACKUP_ACTIVE and the warning BACKUP FCS, and shall keep its state and
  every other function. It shall re-engage as after any disengagement (HLR-FCS-018) once no
  channel of its own reports backup mode.
- **Rationale:** The MCE no longer follow the lanes; a lane that kept its relay closed would report
  actuator and wrap-around faults that are not there. The crew is told by every lane that is
  alive that the aircraft is on the backup; the backup control unit itself lights MASTER WARNING
  when none is.
- **Allocation:** P0 (engagement), P2 (fault, alert)
- **DAL:** A

### HLR-FCS-280 Backup availability

- **Requirement:** A lane whose own MCE channels have a fresh status, of which none has received
  a valid command frame of the backup control unit and none is in backup mode, for
  HLT_PERSIST_BACKUP (1 s), shall raise FLT_BACKUP_UNAVAIL and the caution BACKUP FCS FAIL.
- **Rationale:** The backup control unit is used once in the life of an aircraft, if ever; its
  loss (its power, its processor, its link) must not stay hidden until the day it is needed.
- **Allocation:** P0 (status), P2 (fault, alert)
- **DAL:** B

### HLR-BCU-001 Independent software

- **Requirement:** The software of the backup control unit shall share no source file with the
  flight software of the primary lanes, the AZOS kernel, the processor port or the HAL, other
  than the type names of `azos_types.h` and its own generated parameter and fault code headers.
  It shall be one cyclic function without an operating system, with no dynamic memory, no
  recursion and no floating-point arithmetic.
- **Rationale:** The unit exists for the case of an error common to the three primary lanes; an
  error in any source they share would be common to the unit too. Integer arithmetic and no
  kernel keep the unit small enough to be reviewed line by line.
- **Allocation:** `apps/backup` (bcu, bcu_link)
- **DAL:** A

### HLR-BCU-002 Frame

- **Requirement:** The unit shall run its function once per BCU_FRAME_US (5 ms, 200 Hz): sensors,
  backup link input, engagement, law, outputs, in this order, and shall toggle its watchdog output
  once per frame.
- **Rationale:** A fixed sequence with nothing else in the computer; the rate is not the 160 Hz
  of the primary lanes.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-003 Own sensors

- **Requirement:** The unit shall use only its own rate gyros and its own inceptor position
  sensors. A gyro set that gives no new sample for BCU_STALE_FRAMES (20 ms), reports a failure or
  has a rate at the end of its range shall not be used: the rates shall be taken as zero. An
  inceptor position out of its range, or every position when the converter gives no new
  conversion for 20 ms, shall keep its last valid value. Each of these shall have its own fault
  code. Glitches and recovery: HLR-BCU-014.
- **Rationale:** Nothing of the primary system's sensors, buses or votes is in the backup path.
  Without rates the aircraft is still controlled from the stick; a stick position cannot be
  guessed, so the last one is held.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-004 Direct law with rate damping

- **Requirement:** The unit shall have one law with fixed gains and no modes: collective = lever;
  longitudinal = 0.6 x stick + 0.5 s/rad x pitch rate; lateral = 0.6 x stick - 0.3 s/rad x roll
  rate; pedal = 0.6 x pedal - 0.5 s/rad x yaw rate - 0.6 x (collective - 0.5); each plus the trim
  of HLR-BCU-010, computed in integers.
- **Rationale:** The simplest law that a pilot can fly: the stick moves the swashplate, the rates
  are damped. No attitude, speed or position is held, so no attitude reference, air data or
  navigation is needed and nothing can be in the wrong mode.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-005 Servo mixing

- **Requirement:** The unit shall limit the collective to 0 .. 1 and the other axes to -1 .. 1 and
  command: FWD = z0 - 0.4 x longitudinal, LEFT = z0 + 0.4 x lateral, RIGHT = z0 - 0.4 x lateral,
  TAIL = pedal, with z0 = 0.6 x (2 x collective - 1), each limited to -1 .. 1; and shall compute
  the axes from four measured servo positions by the inverse.
- **Rationale:** The geometry of the swashplate is a property of the aircraft; it is written
  again in the unit, not shared with the primary lanes.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-006 Backup link

- **Requirement:** Every frame the unit shall send one command frame to every MCE channel (sync,
  sequence number, flags engage and reset, four positions, CRC-8) and take the status frame of
  each channel (identity, flags driven-by-its-lane, in-backup-mode, failed and switch-seen, ram
  position, CRC-8) only when its sync, identity and CRC are right. A channel not heard for
  BCU_LINK_TIMEOUT_FRAMES (25 ms) shall not be used; the position of an actuator shall be the
  middle value of the channels heard. An actuator with no channel heard, a frame refused, and an
  actuator that does not follow the engaged unit shall each have a fault code.
- **Rationale:** The unit's own path to the actuators, and its only knowledge of the primary
  system: whether each actuator is driven by a lane, and where it is.
- **Allocation:** `apps/backup` (bcu, bcu_link)
- **DAL:** A

### HLR-BCU-007 Automatic engagement

- **Requirement:** The unit shall engage by itself when all of these hold: it is armed (every
  actuator was driven by a lane for BCU_ARM_FRAMES, 1 s, since its start or reset); its
  weight-on-wheels discrete, debounced (HLR-BCU-013), says airborne; a channel of every actuator is
  heard; and no actuator has been driven by a lane for BCU_ENGAGE_FRAMES (50 ms).
- **Rationale:** No primary lane valid: all failed, halted, or disconnected after disagreeing
  without a majority. 50 ms is longer than the 25 ms a channel waits for its lane and shorter than
  the time in which an unpowered rotor control matters. The unit never engages at power-up, on the
  ground, or when it cannot see the actuators.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-008 Engagement by the guarded switch

- **Requirement:** The unit shall engage when its guarded BACKUP FCS switch discrete has been
  closed for BCU_SWITCH_FRAMES (20 ms), whatever the primary lanes report.
- **Rationale:** An error that makes the three lanes agree on a wrong command cannot be seen by
  the lanes, the MCE or the unit; only the pilot can decide.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-009 Latch and reset on the ground

- **Requirement:** Once engaged the unit shall stay engaged. It shall go back to standby only
  with its weight-on-wheels discrete on the ground, the guarded switch open and its reset discrete
  closed for BCU_RESET_FRAMES (0.5 s) after it was seen open (HLR-BCU-013); it shall then send the
  reset flag for BCU_RESET_SEND_FRAMES frames and must be armed again before it engages by itself.
  A restart of the unit does not end the engagement (HLR-BCU-016).
- **Rationale:** A primary system that has been declared unfit in flight is not given the
  aircraft back in flight.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-010 Trim and engagement without a step

- **Requirement:** In standby, with every actuator known, the trim of each axis shall follow the
  difference between the axis that gives the measured servo positions and the axis of the law,
  with a time constant of BCU_TRIM_DIV frames (2.56 s); engaged, the trims shall be frozen. At an
  engagement from steady flight the servo commands of the unit shall be within 0.02 of the
  measured positions.
- **Rationale:** The primary law holds the swashplate and the tail rotor away from the positions
  the inceptors alone would give; without a trim the engagement would throw the controls to the
  stick positions. The slow follow-up keeps the last seconds of a wrong primary command mostly
  out of the trim.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-011 Fault records

- **Requirement:** Every failure path of the unit shall write, once per occurrence, a record of
  time, code, severity, source, file, function, line and detail into the unit's own log of
  BCU_LOG_N records, with the codes, severities and texts of its own catalogue
  (`faults/bcu.ini`).
- **Rationale:** The same eight fields as every AZOS fault record, without sharing the kernel's
  fault log.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-012 Annunciation

- **Requirement:** The unit shall set its "engaged" discrete output while engaged and its "fault"
  discrete output while a sensor or link fault is active.
- **Rationale:** The engaged output lights MASTER WARNING and the BACKUP FCS warning and starts
  the aural alert without any primary lane; the fault output tells maintenance.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-013 Discrete inputs of the unit

- **Requirement:** The unit shall take a new state of its weight-on-wheels discrete only after it
  has read that state for BCU_WOW_FRAMES (100 ms) in a row, and shall start on the ground. It
  shall count BACKUP RESET only after it has seen the reset discrete open while engaged, and
  shall report a reset discrete closed for BCU_RESET_STUCK_FRAMES (5 s) without a break, without
  making the backup unavailable.
- **Rationale:** A bounce of the oleo switch must neither let the unit engage on the ground nor
  keep it from engaging in the air; a reset button held or stuck closed through a landing must
  not hand the actuators back by itself. Details: [robustness.md](../design/robustness.md)
  section 3.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-014 Sensor and link confirmation

- **Requirement:** A gyro sample out of range or with a failure status, and an inceptor sample
  that jumps by more than BCU_INCEPT_JUMP from the position used, shall be held for that frame;
  the gyro set shall be failed after BCU_SEN_BAD_FRAMES (20 ms) of bad samples in a row and used
  again only after BCU_SEN_OK_FRAMES (200 ms) without one, and shall stay failed after
  BCU_GYRO_TRIPS failures until the unit is powered again. Every sensor and link fault of the unit
  shall be reported only after its condition has held for its confirmation time and shall clear
  only after BCU_SEN_OK_FRAMES without it; more than BCU_SPIKE_MAX held inceptor samples in 1 s
  shall be reported.
- **Rationale:** One bad sample must not step the servo commands (rate damping off for one
  frame is a step of up to 0.2 of an axis) or switch the backup's availability at the frame
  rate; an intermittent sensor is found and, for the gyros, taken out for good.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-015 Hand-back read-back

- **Requirement:** In standby, after the reset flag has been sent, a heard MCE channel that still
  reports backup mode for BCU_HANDBACK_FRAMES (200 ms) shall be reported as a fault of the unit.
- **Rationale:** A channel left in backup mode with the unit in standby stands its actuator by
  (IR-MCE-04): the lanes cannot drive it. The read-back of the hand-back finds it on the ground
  before take-off.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A

### HLR-BCU-016 Engagement kept through a restart

- **Requirement:** Within BCU_RESUME_FRAMES (1 s) of its start, before any engagement or reset,
  the unit shall engage again when every actuator is known and in backup mode and none is driven
  by a lane for BCU_ENGAGE_FRAMES (50 ms), with its trims set so that its first commands are the
  measured ram positions.
- **Rationale:** The engagement is latched in the MCE (IR-MCE-05) as well as in the unit. A unit
  that restarts while engaged (watchdog, power interrupt) would otherwise come back in standby,
  unarmed, while every channel stands by waiting for engaged frames: no lane and no backup would
  drive the actuators.
- **Allocation:** `apps/backup` (bcu)
- **DAL:** A
## 23 Vision computer (obstacle detection with the forward stereo cameras)

The vision computer is a unit of its own, outside the three lanes: a processor module running
AZOS with the application `apps/vision`, two cameras with a frame grabber, receivers on the
navigation data of two sensor installations and one RS-422 link to each lane. It finds obstacles
in the pictures of the forward stereo camera pair and tells the lanes where they are. The lanes
check every report and decide themselves what to do with it. Design, measured performance and
the reasons for the level: [vision.md](../design/vision.md).

### HLR-VIS-001 Vision computer configuration

- **Requirement:** The vision computer shall run AZOS with partition SENSE (ticks 0 to 8 of every
  minor frame), holding the input process at tick 0 and eight step processes at ticks 1 to 8 of
  every minor frame, and partition REPORT (tick 9), holding the report process at tick 9 of the
  first minor frame of every major frame (40 Hz); a sampling port from SENSE to REPORT with a
  refresh period of 12.5 ms; each partition's data a memory region only it may access; every CBIT
  test; and the health-monitor rules: SENSE restarted on a memory or access error and after
  three application errors, the module reset on a hardware, configuration or code image error.
- **Rationale:** The picture work is long and its time depends on the pictures; time
  partitioning keeps the report going at its own rate whatever the sensing partition does, so
  that the lanes learn at once when the sensing stops.
- **Allocation:** vision computer (vis_app)
- **DAL:** C

### HLR-VIS-002 Picture work in bounded releases

- **Requirement:** The sensing partition shall work on one picture pair at a time, cut into
  releases of bounded work (rectify 30 rows, prefilter 68 rows, check 4 alignment patches, one
  step of the smaller pictures, 6, 6 or 17 rows of matching, place 68 rows of disparities, 160
  columns of sightings, 128 rows of a map stage), so that a pair of 480 x 270 pictures needs at
  most 128 releases: eight minor frames' worth of releases in 100 ms, the camera's frame period.
- **Rationale:** Each release fits its tick; a whole picture fits the time until the next one.
- **Allocation:** vision computer, partition SENSE (vis_pipe, vis_app)
- **DAL:** C

### HLR-VIS-003 Navigation at the exposure

- **Requirement:** The input process shall read both navigation sources every minor frame into a
  history of the last 64 readings, carrying each source's position forward from the time it last
  changed with that source's velocity, for at most 0.5 s; and shall give the pipeline the
  attitude, position, altitude and height at a picture pair's exposure, interpolated between the
  two readings round it, or the newest reading when the exposure is at most 12.5 ms after it, and
  no fix when no reading is round it.
- **Rationale:** The pictures come 60 ms or more after their exposure, while the aircraft moves
  and turns; a sighting is placed with where the aircraft was when the picture was taken.
- **Allocation:** vision computer, partition SENSE (vis_app)
- **DAL:** C

### HLR-VIS-004 Choice of the navigation source

- **Requirement:** The vision computer shall use navigation source 1 when both sources have
  attitude, position and height and they agree (roll and pitch within 2 deg, heading within
  3 deg, positions within 30 m and heights within the larger of 10 m and 10 %), the one source
  that has all three when only one has, and none when neither has or the two disagree; it shall
  record a source without them and a disagreement.
- **Rationale:** A wrong attitude or height puts the ground where it is not (false obstacles) or
  hides real ones; two sources that disagree cannot be told apart, so neither is used.
- **Allocation:** vision computer, partition SENSE (vis_app)
- **DAL:** C

### HLR-VIS-005 Fault records of the vision computer

- **Requirement:** The vision computer shall record each fault of its catalogue
  (`faults/vision.ini`) in its AZOS fault log when the fault (code and detail) is detected after
  it was last not detected, with the catalogue given to AZOS as the application catalogue.
- **Rationale:** Maintenance finds why the vision computer stopped reporting, without a record
  every frame for a fault that lasts.
- **Allocation:** vision computer (vis_app)
- **DAL:** C

### HLR-VIS-010 Rectification

- **Requirement:** From the calibrations of the two cameras (pinhole model with two radial and
  two tangential distortion terms and the place of each camera on the aircraft) the vision
  computer shall make rectified pictures of 480 x 270 pixels with a focal length of 500 px whose
  rows are parallel to the line between the two optical centres, each pixel interpolated from the
  four nearest pixels of the camera's picture; it shall refuse calibrations of another picture
  size, without a positive focal length or with optical centres closer than 0.1 m.
- **Rationale:** Matching along rows needs the two pictures' rows to show the same things; the
  lens distortion and the mounting errors of real cameras would otherwise give wrong ranges.
- **Allocation:** vision computer, partition SENSE (vis_rect)
- **DAL:** C

### HLR-VIS-011 Picture checks

- **Requirement:** The vision computer shall take a camera as lost when it gives no new picture
  for 300 ms; take a picture as frozen when every seventh pixel is the same as in the camera's
  previous picture (the same signature) and as without contrast when the spread of those pixels'
  grey levels is below 3 grey levels; not work further on a pair with a frozen picture or a
  picture without contrast; and not work on two pictures whose frame counters differ.
- **Rationale:** A failed, frozen or blinded camera gives no obstacles, or false ones; the
  lanes must be told that the vision computer cannot see rather than that nothing is there.
- **Allocation:** vision computer, partition SENSE (vis_mon, vis_pipe, vis_app)
- **DAL:** C

### HLR-VIS-012 Alignment check

- **Requirement:** For every rectified pair the vision computer shall search 24 patches of
  9 x 9 pixels of the left picture with enough texture along and across the rows in the right
  picture, up to 32 pixels to the left and 6 rows up or down; when at least 6 patches were tested
  and more than half of them match best 2 or more rows away, at a cost below 0.7 times the best
  in their own row, it shall take the pair as out of alignment and not work further on it.
- **Rationale:** A camera knocked out of alignment no longer fits its calibration: rows no longer
  match and the ranges become wrong.
- **Allocation:** vision computer, partition SENSE (vis_mon, vis_pipe)
- **DAL:** C

### HLR-VIS-013 Persistence of the camera checks

- **Requirement:** A camera's picture check and the alignment check shall become bad after 2 bad
  pictures in a row and good again after 3 good ones.
- **Rationale:** One odd picture does not fail the vision computer, and a failed camera is not
  taken back on one good picture.
- **Allocation:** vision computer, partition SENSE (vis_app)
- **DAL:** C

### HLR-VIS-020 Stereo matching

- **Requirement:** The vision computer shall find the disparity of each pixel of the left
  rectified picture by the smallest sum of absolute differences of 9 x 9 windows of the
  horizontally prefiltered pictures, first at a quarter, then at half, then at full size (each
  size searching its own band of disparities: the quarter size the largest, of the nearest
  things, the full size the smallest, of the farthest), with a sixteenth of a pixel from a
  fit of the costs round the best; it shall give no disparity where the window has too little
  texture, its edges within about 27 deg of the horizontal outweigh the rest (the vertical
  gradient less twice the horizontal one, summed over the window, above zero), the best cost is
  too large for the texture, the best is at the end of the search, a
  second best more than one pixel away is nearly as good, or the right picture's best match
  points back more than one pixel away.
- **Rationale:** Range is the camera baseline times the focal length over the disparity; an
  unreliable disparity is worse than none because it makes false obstacles. Along a
  near-horizontal edge a match can slide: a tenth of a pixel of vertical misalignment moves it by
  more than half a pixel on an edge slanted 10 deg (the slanted horizon in a turn).
- **Allocation:** vision computer, partition SENSE (vis_rect, vis_stereo, vis_pipe)
- **DAL:** C

### HLR-VIS-021 Ground removal

- **Requirement:** With the roll, pitch and height of the fix, the vision computer shall turn
  each matched pixel into level axes and count it as standing above the ground only when it is
  higher than 3 m plus 3 % of its distance plus the height error of 0.35 pixels of disparity at
  its distance above the ground the height gives, and at most 60 m above the aircraft.
- **Rationale:** Most of each picture is ground; only what stands out of it can be an obstacle.
- **Allocation:** vision computer, partition SENSE (vis_ground)
- **DAL:** C

### HLR-VIS-022 Sightings

- **Requirement:** The vision computer shall gather the pixels standing above the ground into a
  table of directions and distances and give one sighting for each run of at least 6 such pixels
  at about the same distance in one direction, with its distance, the sigma of that distance, its
  top and whether its top was in the picture, nearest first; it shall drop the nearest sighting of
  a direction as floating when its lowest pixel is more than 10 m plus 3 % of its distance above
  both the ground and the line of sight of the picture's lower border in that direction.
- **Rationale:** A few pixels with a wrong disparity must not make an obstacle; a real one shows
  many pixels at one distance. Obstacles stand on the ground: a real one reaches down to its foot
  or out of the bottom of the picture; a sighting that hangs high above both is a mismatch (the
  far ground near the horizon, seen as false detections in the evaluation).
- **Allocation:** vision computer, partition SENSE (vis_ground, vis_pipe)
- **DAL:** C

### HLR-VIS-030 Obstacle map

- **Requirement:** The vision computer shall keep a map of 512 x 512 cells of 4 m fixed to the
  ground round the aircraft, add evidence to the cells along each sighting's line of sight within
  its sigma, take evidence from the cells in view that the pictures show to be free, and keep the
  map with the aircraft by emptying the rows and columns it leaves.
- **Rationale:** One picture's ranges at long distance are uncertain; evidence gathered over many
  pictures from different places finds the obstacle and forgets what was only noise.
- **Allocation:** vision computer, partition SENSE (vis_map, vis_pipe)
- **DAL:** C

### HLR-VIS-031 Obstacles and their identity

- **Requirement:** The vision computer shall take as an obstacle each group of touching cells with
  enough evidence, as a box on the ground (centre, half length, half width, direction of the
  length, top above mean sea level and whether the top was seen) at most 8 of them, the nearest
  first, and give each the identity of the obstacle of the picture before whose centre is within
  its size plus 12 m, or a new one.
- **Rationale:** The lanes follow an obstacle by its identity and need a box they can plan round.
- **Allocation:** vision computer, partition SENSE (vis_map)
- **DAL:** C

### HLR-VIS-032 Stable obstacles only

- **Requirement:** The vision computer shall report an obstacle only after it has been taken out
  of the map with the same identity in at least 3 pictures in a row, and only when its near side
  is within 400 m.
- **Rationale:** A report is stable before it is sent: noise that lasts a picture or two never
  reaches the lanes. The range error grows with the square of the range (1 sigma about 27 m at
  400 m, 110 m at 800 m) and beyond 400 m the edges of near obstacles give phantoms; 400 m is
  still enough to stop from 41 m/s.
- **Allocation:** vision computer, partition SENSE (vis_map, vis_app)
- **DAL:** C

### HLR-VIS-040 Sensed-obstacle report

- **Requirement:** The report process shall send in each report the message counter (one more
  than in the report before), the frame counter and exposure time of the last pictures whose
  obstacles were taken out, the time from that exposure to the report, the status and those
  obstacles (HLR-VIS-032), serialised and protected as HLR-HAL-100 states.
- **Rationale:** The lanes can tell a new report from an old one, how old its obstacles are and
  whether it was corrupted on the way.
- **Allocation:** vision computer, partition REPORT (vis_app, vis_icd)
- **DAL:** C

### HLR-VIS-041 Report status

- **Requirement:** The report status shall have a bit for each camera that is not lost and whose
  picture check is good, a bit for the alignment check good with calibrations accepted, a bit for
  the navigation usable now (HLR-VIS-004), a bit for the obstacle list recent (HLR-VIS-043), a
  valid bit when all five are set, and a bit when more obstacles were found than the report holds.
- **Rationale:** The lanes use the obstacles only when the vision computer itself says they can
  be used, and know why when they cannot (VISION FAIL).
- **Allocation:** vision computer, partitions SENSE and REPORT (vis_app)
- **DAL:** C

### HLR-VIS-042 Report sending

- **Requirement:** The report process shall send the report to each of the three lanes once per
  major frame (40 Hz) and record a link that does not take it.
- **Rationale:** Each lane checks and votes on what it received itself.
- **Allocation:** vision computer, partition REPORT (vis_app)
- **DAL:** C

### HLR-VIS-043 Pace check

- **Requirement:** The report process shall take the obstacle list as recent only when the
  sensing partition's message is fresh and the exposure of its pictures is at most 400 ms old,
  and record when it is not.
- **Rationale:** A sensing partition that stopped or fell behind leaves an old list: the lanes
  must not take it for what is ahead now.
- **Allocation:** vision computer, partition REPORT (vis_app)
- **DAL:** C

### HLR-VIS-050 Lidar calibration

- **Requirement:** At every start of partition SENSE the vision computer shall read the obstacle
  lidar's calibration record and accept it only when it fits the scan layout (160 x 96 beams, a
  beam step from 0.1 to 0.5 deg, a positive reference range and reflectance); otherwise it shall
  record why and work on no scan until the next start.
- **Rationale:** The beams are placed in the aircraft's axes with the lidar's as-built mounting;
  a wrong record would put every echo in the wrong place.
- **Allocation:** vision computer, partition SENSE (vis_app, vis_lidar)
- **DAL:** C

### HLR-VIS-051 One exposure, both sensors

- **Requirement:** The vision computer shall work on the lidar scan of a frame sync together with
  the camera pair of the same sync (the same exposure time), the aircraft's fix at that time
  serving both; a pair whose scan has not come within 30 ms (VIS_SYNC_WAIT_US) shall be worked on
  alone, and so shall a scan whose pair has not come or whose cameras are lost. When the cameras'
  part of the work stops (a picture or the alignment check fails, or the cameras are not used),
  the scan's part shall go on alone.
- **Rationale:** The two sensors look at the same moment, so their sightings fall in the same map
  with one fix; a failure of one sensor must not stop the other.
- **Allocation:** vision computer, partition SENSE (vis_app, vis_pipe)
- **DAL:** C

### HLR-VIS-052 Lidar ground and obstacle echoes

- **Requirement:** Each echo shall be placed in level axes with the attitude at the exposure and
  the lidar's as-built mounting. Going up each column of the scan, an echo shall be ground when it
  is farther than the ground below it and not steeper above it than 35 deg (the first ground of a
  column: within a 15 % slope of the ground under the aircraft); an echo that is not ground and
  stands more than 2 m plus 3 % of its range above the column's ground, and a first echo nearer
  than the beam's last standing so, shall be an obstacle echo. Echoes nearer than 1 m are the
  lidar's window.
- **Rationale:** The lidar measures the shape of what is ahead: terrain, even rising, is followed
  as ground; a face, a mast or a wire stands above it. The first echo catches a wire in front of
  the ground behind it.
- **Allocation:** vision computer, partition SENSE (vis_lidar)
- **DAL:** C

### HLR-VIS-053 Lidar sightings in the map

- **Requirement:** An obstacle echo shall go into the obstacle map only when at least 2 of its 8
  neighbouring beams (1 beyond 60 m) have an obstacle echo within 2 m plus 1 % of its range; it
  shall go in as a camera sighting does (HLR-VIS-030), with its top above mean sea level, marking
  the map from 1 m before it to 61 m behind it. Map cells shall lose evidence by the seen marks and
  nearest sightings of both sensors of the exposure. Obstacle echoes left out nearer than 50 m
  shall be counted.
- **Rationale:** Rain drops and single noise echoes stand alone; a face, a mast or a wire is seen
  in neighbouring beams. The lidar sees only the near face; the space hidden behind it is taken as
  occupied, as deep as the deepest obstacle the missions cross (60 m), until a later look sees
  through it, so the planner's margin is not measured from a box as thin as the face (a 40 m block
  was passed at 24.7 m with 21 m of hidden depth). One map, one confirmation rule and one report for both sensors keep the
  interface to the lanes (HLR-FCS-300 to HLR-FCS-311) the same.
- **Allocation:** vision computer, partition SENSE (vis_lidar, vis_pipe)
- **DAL:** C

### HLR-VIS-054 Lidar checks

- **Requirement:** The vision computer shall take the lidar as lost when no new scan has come for
  300 ms, and check every scan worked on for being frozen (the same echoes as the one before, with
  at least 64 echoes), bloomed (more than 80 % of the echoes saturated), blind (more than half the
  beams seeing the window) and its built-in test. The lidar check shall go bad after 2 bad scans
  and good after 3 good ones (VIS_CHK_BAD_N, VIS_CHK_GOOD_N); each cause shall be recorded. A
  scan whose own check is not clean, or of a lidar whose check is bad, shall add nothing to the
  map.
- **Rationale:** The lidar fails as the cameras do: it stops, freezes, is dazzled or its window is
  covered. Its own echoes must not make obstacles then.
- **Allocation:** vision computer, partition SENSE (vis_app, vis_lidar)
- **DAL:** C

### HLR-VIS-055 Lidar reach in the weather

- **Requirement:** For every new scan the vision computer shall work out the range at which the
  lidar sees a 25 mm wire of reflectance 0.4, from the extinction and background light the lidar
  measures and its calibration. The reach shall be short once it has stayed below 200 m for 1 s,
  and long enough again once it has stayed at least 250 m for 3 s; while it is short the cause
  shall be recorded.
- **Rationale:** Fog, rain and cloud shorten what the lidar sees; a wire must be seen far enough
  ahead to stop before it at the route speed (about 210 m at 30 m/s).
- **Allocation:** vision computer, partition SENSE (vis_app, vis_lidar)
- **DAL:** C

### HLR-VIS-056 Light for the cameras

- **Requirement:** The light shall be low for the cameras once their exposure time times gain has
  stayed at least 120 ms for 1 s, and good again once it has stayed at most 64 ms for 3 s.
- **Rationale:** At the end of the cameras' automatic exposure the pictures darken and their noise
  grows until the picture check fails: low light tells the crew and maintenance that the cameras
  are near their limit and a hand-over to the lidar alone is near (the vision status). It does not
  choose the sensors (HLR-VIS-057); the hysteresis keeps the indication steady at dusk.
- **Allocation:** vision computer, partition SENSE (vis_app)
- **DAL:** C

### HLR-VIS-057 Choice of sensors

- **Requirement:** The pictures of every pair shall be checked (HLR-VIS-011). They shall be matched
  unless the lidar is usable (calibrated, not lost, its check good) and a camera's picture check
  is bad (held over 2 bad and 3 good pictures, HLR-VIS-011). The lidar's echoes shall go into the
  map whenever its check is good and the scan's own check is clean, whatever the light.
- **Rationale:** While both sensors are valid they add sightings to one map, so an obstacle's box
  is the union of what each sees: the cameras' boxes are deeper than the face by their range
  error, the lidar's sharper. The cameras are dropped only when their pictures actually fail (at
  night the stereo matcher would only find noise), not on the light alone: at dusk the light is
  low while the pictures still pass, and dropping the cameras there narrowed the berth round a
  hidden block from 38.5 m to 24.7 m. Without a usable lidar the cameras are tried whatever the
  light, as before it was fitted.
- **Allocation:** vision computer, partition SENSE (vis_app, vis_pipe)
- **DAL:** C

### HLR-VIS-058 Lidar bit and report layout version 2

- **Requirement:** The report status shall have a lidar bit (bit 7) when the lidar is usable and
  its reach is not short. The valid bit shall be set when the navigation and the pace bits are,
  and either both camera bits and the alignment bit or the lidar bit. The report layout version
  shall be 2.
- **Rationale:** The lanes take the obstacles from the cameras, the lidar or both; the crew is
  told when the lidar is lost (HLR-FCS-361). A lane built for version 1 refuses a version-2
  report (HLR-HAL-101) rather than misread the new bit.
- **Allocation:** vision computer, partitions SENSE and REPORT (vis_app)
- **DAL:** C

### HLR-VIS-059 Lidar work in time

- **Requirement:** The lidar's part of an exposure shall be done in at most 6 releases, so that an
  exposure with both sensors needs at most 121 of the 128 releases of a frame period.
- **Rationale:** The vision computer keeps the camera rate with both sensors (HLR-VIS-002).
- **Allocation:** vision computer, partition SENSE (vis_pipe)
- **DAL:** C


## 24 FCS: sensed obstacles (the vision computer's reports in the lanes)

The vision computer (section 23) is a single DAL C unit. The lanes take its sensed obstacles as a
second source next to the uploaded obstacle list, distrust each report, agree on what they use,
and never let a failure of the vision remove an obstacle or make the aircraft less careful. The
design and the safety argument are in docs/design/sensed-obstacles.md.

### HLR-FCS-300 Report reception and checks

- **Requirement:** Each lane shall read the newest report of its own vision link every FMS step
  (40 Hz) and accept it only when it passes the report checks (HLR-HAL-101), its message counter
  is ahead of the last accepted one and, when it says valid, its pictures are at most 400 ms old
  (FVS_AGE_MAX_MS). A
  refused report shall be recorded for 2 s (FLT_VIS_REPORT, with the reason) and a link without
  an accepted report for 0.5 s, once one has been heard, as FLT_VIS_LINK; neither alerts the crew.
- **Rationale:** A corrupted, repeated or stale report must not reach the planner; one bad link
  is covered by the other lanes' copies (HLR-FCS-301).
- **Allocation:** FCS P0 (fcs_vis.c, fcs_vis_lane.c)
- **DAL:** B

### HLR-FCS-301 Exchange and vote of the report

- **Requirement:** Each lane shall send, every FMS step on CCDL channel 2, its latest accepted
  report (when accepted within 150 ms) and the CRC of its kept sensed obstacles; and shall use
  the report offered by the most lanes among its own message of the last step and the other
  operating lanes' messages of that step (on a tie the newest, then the lowest lane). Lanes
  offering a different report with the same counter, or keeping different sensed obstacles, for
  1 s shall be recorded (FLT_VIS_VOTE).
- **Rationale:** Every lane votes on the same messages, so every lane uses the same report in
  the same step, keeps the same obstacles and plans the same path (the lanes compare the path,
  HLR-FCS-212); a lane whose link or decoding went wrong is outvoted.
- **Allocation:** FCS P0 (fcs_vis.c, fcs_vis_lane.c)
- **DAL:** B

### HLR-FCS-302 Persistence and plausibility of a sensed obstacle

- **Requirement:** A sensed obstacle shall be taken only from voted reports whose status says
  valid, only when its centre is within 700 m of the aircraft, its half sizes from 0.5 to 600 m
  and its top within 50 m below to 1500 m above the ground under the aircraft (else recorded as
  FLT_VIS_IMPLAUSIBLE for 2 s), and only once its identity has been in at least 3 pictures over
  at least 300 ms (FVS_CONFIRM_N, FVS_CONFIRM_MS), with more evidence for a first sighting much
  nearer than expected (HLR-FCS-310). An identity not seen for 1 s before then shall be
  forgotten.
- **Rationale:** A false detection lasts a picture or two; a wrong place or size is a fault of
  the unit. The persistence costs 15 m at 50 m/s.
- **Allocation:** FCS P0 (fcs_vis.c)
- **DAL:** B

### HLR-FCS-303 Kept sensed obstacles

- **Requirement:** A confirmed obstacle shall be kept as a box: grown into a kept box it meets,
  else added (at most 8, the farthest from the aircraft forgotten for a new one). Each later
  report of its identity shall grow the kept box, along its own axes, to hold the reported box
  when that passes it by more than 3 m, and raise its top; a box never shrinks; a top not seen
  is raised by 300 m. A kept box shall stay whatever the vision computer reports or fails to
  report, and be forgotten only when its centre is more than 2 km from the aircraft.
- **Rationale:** The careful side: a later, smaller estimate cannot let a path closer, and a
  failed or blinded camera cannot remove an obstacle it has seen. An obstacle whose top was not
  seen is gone round, never over.
- **Allocation:** FCS P0 (fcs_vis.c)
- **DAL:** B

### HLR-FCS-304 Sensed obstacles in the obstacle map

- **Requirement:** The FMS shall put the kept sensed obstacles in its obstacle map after the
  obstacles of the agreed uploaded list, inflated like them, rebuilding that part when the kept
  set changes and no plan is running; the uploaded obstacles shall never be removed or changed
  because of the vision. When the map has no room for a kept obstacle the FMS, engaged in a
  mission, shall hold a hover and OBSTACLE AHEAD shall be on (FLT_VIS_FULL).
- **Rationale:** The sensed obstacles are a second source: everything the planner, the
  proximity monitor and the go-around check do for an uploaded obstacle they do for a sensed
  one, and nothing the vision does can take away what was uploaded.
- **Allocation:** FCS P0 (fcs_fms_path.c)
- **DAL:** B

### HLR-FCS-305 Plan round a sensed obstacle

- **Requirement:** In a mission with a path, en route (climb, cruise, descent), on the approach or
  in a go-around, a change of the kept obstacles that makes the path flown cross a sensed
  obstacle's margin within 3 km shall start a plan to the waypoint the active point leads to,
  from the lead-in point of HLR-FCS-146 in forward flight (or, while still flying to the lead-in
  point of the path flown, from that point), else from the present position; the path flown
  shall be kept until the plan is done, and the new path then flown, through the lead-in point
  while it is still ahead in forward flight. A plan that finds no path shall hold the hover with
  FMS NO PATH (HLR-FCS-147).
- **Rationale:** The same planner and the same rounded start in every lane give the same path
  (HLR-FCS-140); keeping the old path while planning keeps the aircraft on a known path. A sensed
  obstacle is often close when kept (150 m ahead at 20 m/s in the close-obstacle mission):
  planned from the present position, the roll onto a first leg at an angle took the aircraft
  13-20 m inside its path and into the proximity hover in 8 of 27 placements of the block
  (tools/obstacle_sweep.py).
- **Allocation:** FCS P0 (fcs_fms_path.c)
- **DAL:** B

### HLR-FCS-306 Stop short of a sensed obstacle

- **Requirement:** While that plan runs, the FMS, engaged and airborne, shall hold a hover as soon
  as the distance along the path flown to the crossing is within the stopping distance: ground
  speed times 1 s, plus its square over twice the automatic hover's deceleration (1.5 m/s^2),
  plus 30 m. When the plan is done the new path shall be flown from where the aircraft is.
- **Rationale:** When there is no safe path in time the aircraft slows to a hover short of the
  obstacle's margin rather than fly on toward it; the hold ends by itself when the path is ready.
- **Allocation:** FCS P0 (fcs_fms_path.c)
- **DAL:** B

### HLR-FCS-307 OBSTACLE AHEAD

- **Requirement:** The caution OBSTACLE AHEAD, with its aural alert, shall come on when a kept
  sensed obstacle lies on the ground track within the next 15 s (closer than 15 m beside its
  footprint, the aircraft lower than 15 m above its top, ground speed above 3 m/s), when the FMS
  is avoiding a sensed obstacle (HLR-FCS-305, HLR-FCS-306) or when a kept obstacle is left out of
  the map (HLR-FCS-304), and end 3 s after none of these holds, with the hysteresis, minimum
  on-time and minimum off-time of HLR-FCS-311. It shall come on once per obstacle (HLR-FCS-345).
- **Rationale:** The crew must know at once that the aircraft is about to turn or stop, and why;
  in flight by hand it is their only cue of an obstacle not on the map.
- **Allocation:** FCS P0 (fcs_vis.c), P2 (fcs_health.c)
- **DAL:** B

### HLR-FCS-345 OBSTACLE AHEAD once per obstacle

- **Requirement:** OBSTACLE AHEAD shall come on once for each kept sensed obstacle: not again for
  an obstacle it has already been on for, as the obstacle's box grows (in place or into a new box
  for the same identity) or as the FMS plans round it again; it shall come on for a kept obstacle
  it has not been on for, and for more obstacles left out of the map than when it was last on.
  An obstacle forgotten (2 km away) and seen again is a new one. While on, the caution stays on
  for any obstacle ahead, avoided or left out, as HLR-FCS-307 says.
- **Rationale:** A box grows as more of the obstacle is seen and the FMS plans again each time it
  crosses the new path: the caution and its voice came again 11.7 s after the first for the same
  block (docs/design/sensed-obstacles.md section 9), longer than the 1 s off-delay of
  HLR-FCS-336 can hide. A repeated caution for the same obstacle teaches the crew to ignore it.
- **Allocation:** FCS P0 (fcs_vis.c, fcs_fms_path.c)
- **DAL:** B

### HLR-FCS-308 VISION FAIL

- **Requirement:** The caution VISION FAIL, with its aural alert, shall come on when no valid voted
  report of a new picture has been used for 1 s (the stale-data timeout), once one has been or
  once the unit has talked for 10 s: from the first frame a lane's link received from it,
  accepted or refused, or the first voted report (FLT_VIS_FAIL, with the last status bits), and
  end as HLR-FCS-311 says. The kept sensed obstacles and the uploaded ones shall stay in the map.
- **Rationale:** The crew must know that obstacles not on the map are no longer looked for, also
  when the unit cannot see from its start (too dark, a failed camera) and when every report of a
  fitted unit is refused from its start (another layout version, a corrupt link): a refusal alone
  is a maintenance record the crew does not see in flight. The unit is taken as fitted once it
  talks, so an aircraft without it gives no caution, and its start gives none either. A fitted
  unit that never sends a frame gives none: no configuration tells the lanes it is fitted.
- **Allocation:** FCS P0 (fcs_vis.c), P2 (fcs_health.c)
- **DAL:** B

### HLR-FCS-309 Sensed obstacles in the telemetry

- **Requirement:** The lane telemetry shall give the number of kept sensed obstacles and of
  identities followed, whether the unit has been seen, VISION FAIL, OBSTACLE AHEAD and whether
  the last voted report was valid, and one kept obstacle (centre, half sizes, heading, top,
  identity, open top) per frame in turn.
- **Rationale:** The ground station shows what the lanes act on, not only what the camera sees.
- **Allocation:** FCS P0 (fcs_vis.c, fcs_p0_io.c)
- **DAL:** B

### HLR-FCS-310 A first sighting much nearer than expected

- **Requirement:** The lanes shall record the aircraft's position and heading every 250 ms
  (FVS_WAY_MS). A sensed obstacle whose identity is first reported when, at every record of the
  last 1.5 s (FVS_SEE_LATE_MS), its centre was within 20 deg of the heading (FVS_SEE_HALF_DEG)
  and its near side within 200 m of the aircraft (FVS_SEE_M, the range the vision computer
  reports at in any weather and light it calls valid) is much nearer than expected. Unless it
  meets an obstacle already kept, it shall be taken only after a persistence that grows with how
  much nearer than expected it is: one more picture and 100 ms more than HLR-FCS-302 asks for
  each 70 m its centre is inside 200 m, at most two (FVS_CLOSE_STEP_M, FVS_CLOSE_EXTRA_N), and
  only on a report whose confidence is at least 60 % (FVS_CLOSE_CONF_ON). A report of it below
  50 % (FVS_CLOSE_CONF_OFF), or that no longer meets the box first reported, shall start its
  count again; between the two the count goes on. It shall never be refused for being near.
- **Rationale:** The unit sees a real obstacle from 235 m or more in every valid weather; one
  first reported much nearer is either false (rain gives small obstacles 40 to 60 m ahead that
  last minutes at the confidence of a cell just confirmed, 50 %, falling) or real and hidden
  until then (out of a turn it was not in view and is not held back; from behind another
  obstacle or over a crest it was). A real one keeps being sighted, at the same place, so its
  confidence is 60 % or more when the persistence ends. The persistence grows where false ones
  come (40 to 70 m ahead) but not where a real one appearing at 150 m still has to be flown round
  (its first report about 150 m from its centre, no picture to spare); longer would not tell
  rain's false obstacles (they last minutes). The two thresholds of the confidence keep one near
  60 % from being believed on one picture and refused on the next. Refusing near sightings would
  lose the real ones; a false one kept close ahead holds the aircraft in the proximity hover.
- **Allocation:** FCS P0 (fcs_vis.c, fcs_vis_lane.c)
- **DAL:** B

### HLR-FCS-311 Debounce of the vision alerts

- **Requirement:** OBSTACLE AHEAD (FLT_VIS_AHEAD) and VISION FAIL (FLT_VIS_FAIL) shall each be
  latched: on when their condition comes, off only when their release condition has held without
  a break for a release time, never off sooner than a minimum on-time after coming on and never on
  sooner than a minimum off-time after going off. OBSTACLE AHEAD: released 3 s after its
  condition (HLR-FCS-307) ends; once an obstacle is ahead, the test shall go on with the distance
  beside the footprint and the height above the top 5 m larger, the look 2 s longer and the
  ground speed 1 m/s lower (FVS_AHEAD_HYST_M, FVS_AHEAD_HYST_S, FVS_AHEAD_V_HYST); on at least 5 s,
  off at least 2 s. VISION FAIL: released once valid reports of new pictures have come at most
  0.3 s apart for 2 s (FVS_FAIL_OK_MS, FVS_FAIL_CLEAR_MS); on at least 5 s, off at least 2 s. The
  maintenance faults FLT_VIS_LINK and FLT_VIS_VOTE shall end only 2 s (FVS_HOLD_MS) after their
  condition. A confirmed sensed obstacle shall stay confirmed (HLR-FCS-303).
- **Rationale:** A detection, a track or a unit hovering about a threshold must not set and clear
  a caution in turn: each time it comes the crew hears its voice message again. With these times
  a caution sounds at most once in 7 s however its input toggles; the release of VISION FAIL
  needs the unit back, not passing through a good moment. The alerts are the crew's: the flight
  management plans round a kept obstacle and holds before it whatever they show, so the minimum
  off-time acts on the caution only (it delays one whose condition lasts and drops one whose
  condition ends inside it). Belief has its own hysteresis (HLR-FCS-310) and is
  never taken back, so the kept set, and with it the plan, changes once for a detection that
  comes and goes.
- **Allocation:** FCS P0 (fcs_vis.c), P2 (fcs_health.c)
- **DAL:** B

### HLR-FCS-360 Report layout version

- **Requirement:** Each lane shall refuse a report whose layout version is not the one it was
  built for (2: with the lidar bit), recording FLT_VIS_REPORT, as any report failing its checks
  (HLR-HAL-101).
- **Rationale:** A version-1 unit never sets the lidar bit and a version-1 lane would not know it;
  a refused report is never used, so its status is not misread. A unit that sends only the other
  version is told to the crew by VISION FAIL 10 s after its first frame (HLR-FCS-308), alone
  (HLR-FCS-363): the refusal itself, FLT_VIS_REPORT, is a maintenance record.
- **Allocation:** FCS P0 (fcs_vis.c, vis_icd.c)
- **DAL:** B

### HLR-FCS-361 LIDAR FAIL

- **Requirement:** The caution LIDAR FAIL, with its aural alert, shall come on when no valid voted
  report of a new picture with the lidar bit has been used for 1 s, once one has been or once the
  unit's first report is 10 s old (FLT_VIS_LIDAR, with the last status bits), and end once such
  reports have come at most 0.3 s apart for 2 s; on at least 5 s, off at least 2 s, as VISION FAIL
  (HLR-FCS-308, HLR-FCS-311). The kept sensed obstacles shall stay in the map.
- **Rationale:** The crew must know that the night sensing is gone (lost, failed, switched off or
  short in the weather): at night the obstacles not on the map are then no longer looked for
  (VISION FAIL follows); in daylight the cameras still look, but wires are seen later. An
  aircraft whose unit never reports the lidar gets the caution 10 s after the unit starts. It is
  the caution for a lidar lost while reports are still accepted; without any report VISION FAIL
  alone is shown (HLR-FCS-363).
- **Allocation:** FCS P0 (fcs_vis.c), P2 (fcs_health.c)
- **DAL:** B

### HLR-FCS-362 Sensing state for the crew

- **Requirement:** The lane telemetry shall give, from the last voted report, whether the cameras
  (both camera bits and the alignment bit) and whether the lidar (the lidar bit) are available.
- **Rationale:** The crew and the ground station see which sensing is working, not only that the
  obstacle list is valid.
- **Allocation:** FCS P0 (fcs_vis.c)
- **DAL:** B

### HLR-FCS-363 One caution when no report is accepted

- **Requirement:** Each lane shall record FLT_VIS_NO_REPORT while no new report of the vision
  computer has been voted for 1 s once the unit has talked (HLR-FCS-308), held with the times of
  VISION FAIL (HLR-FCS-311), with the reason of the refusal held on its link or 0 for a silent
  link. While it is active the caution LIDAR FAIL shall be inhibited (HLR-FCS-073) and the
  telemetry shall not give it: VISION FAIL alone is shown.
- **Rationale:** One cause, one caution. A silent unit, another layout version or a corrupt link
  says nothing about the lidar; LIDAR FAIL is the caution for a lidar lost while reports are
  still accepted (also at night, with VISION FAIL, when the reports say that nothing looks).
  Holding it as VISION FAIL is held keeps LIDAR FAIL from sounding for the seconds in which a
  returning unit's reports release both.
- **Allocation:** FCS P0 (fcs_vis.c), P2 (fcs_health.c)
- **DAL:** B

### HLR-FCS-364 A vision computer that starts again

- **Requirement:** A lane that has accepted no report for 0.5 s (FVS_LINK_MS: the link silent or
  every report refused) shall take up a new sequence of message counters when 3 reports in a row
  (FVS_RESYNC_N) pass their checks with counters rising by exactly 1, whatever the last counter
  it accepted, and record FLT_VIS_RESTART. The lanes shall then take the unit's obstacle
  identities as new ones: no picture counted before the restart shall count toward believing an
  obstacle, and none of its identities shall be matched to a kept obstacle by its number. The
  kept sensed obstacles shall stay, and a report after the restart shall grow the kept obstacle
  it meets by position (HLR-FCS-303).
- **Rationale:** A unit that starts again (a watchdog reset, a power interruption) counts its
  reports from 1; the lanes refused every one as "counter not ahead" until the count passed the
  old one, so they were blind for as long as the unit had been up before. Silence alone is not
  the gate: a reset can be back within 0.5 s. One report played again or repeated never makes a
  rising run, so the protection against stale data stays (HLR-FCS-300). The unit numbers its
  obstacles anew after a start: an old number would lend its confirmation to another obstacle.
- **Allocation:** FCS P0 (fcs_vis.c), P2 (fcs_health.c)
- **DAL:** B

## 25 Lane monitors (command/monitor pairs)

Each lane has a monitor (`apps/monitor`): a separate small computer with its own software that
checks the commands the lane's motor control electronics (MCE) channels took against a band round
the direct law, and opens a relay in series with the lane's engage relay when they stay outside it.
The design, the band, its debounce and masks, the measured margins and what the band cannot catch
are in [lane-monitor.md](../design/lane-monitor.md). The requirements on the MCE firmware (the tap
frame, the status frame and the two status bits) are interface requirements on the actuator
equipment (lane-monitor.md section 11, IR-MCE-07 to 09); here the MCE firmware is part of the
simulator.

### HLR-MON-001 Independent software

- **Requirement:** The software of the lane monitor shall share no source file with the flight
  software of the lanes, the AZOS kernel, the processor port, the HAL or the backup control unit,
  other than the type names of `azos_types.h` and its own generated parameter and fault code
  headers. It shall be one cyclic function without an operating system, with no dynamic memory,
  no recursion and no floating-point arithmetic.
- **Rationale:** The monitor exists for the case of an error common to the three lanes (one
  source, one compiler, one law); an error in any source it shared with them would be common to it
  too. Integer arithmetic and no kernel keep it small enough to be reviewed line by line.
- **Allocation:** `apps/monitor` (mon, mon_link)
- **DAL:** A

### HLR-MON-002 Frame

- **Requirement:** The monitor shall run its function once per MON_FRAME_US (5 ms): self-test,
  sensors, read-back, relay, arming, band, outputs, in this order, and shall toggle its watchdog
  output once per frame.
- **Rationale:** A frame that is not the lanes' 6.25 ms, so that the two never share a timing
  error; the watchdog output lets the hardware isolate a monitor that stops.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-003 The lane's sensors through the monitor's own interfaces

- **Requirement:** The monitor shall read its lane's rate gyros and inceptor sensors through its
  own receivers, take the median of the last MON_MEDIAN_N samples of each, and shall find them
  unusable while stale (MON_STALE_FRAMES), out of range, reported failed by the gyro unit or
  frozen (a gyro message whose sequence number does not advance MON_GYRO_FROZEN_FRAMES times; an
  inceptor converter whose reference channel does not alternate MON_REF_FROZEN_FRAMES times), and
  from the moment a gyro jumps by more than MON_GYRO_STEP_MAX in one frame (latched).
- **Rationale:** The same sensors as the lane, so that the monitor computes what the lane should
  have commanded from what the lane was told; its own receivers, so that an error in the lane's
  input software is not shared. A sensor the monitor cannot trust must stop the checks
  (HLR-MON-014), never trip the lane.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-004 Read-back of the commands taken

- **Requirement:** The monitor shall read, from each of its lane's four MCE channels, a tap frame
  every 5 ms: the position command the channel took, whether the lane or the backup unit drives it,
  and the counter of the lane command frame it came from, protected by a CRC-8. It shall refuse a
  frame with a wrong sync byte, CRC or actuator, take the read-back as lost after
  MON_RB_STALE_FRAMES frames without a valid frame and as frozen after MON_RB_FROZEN_FRAMES frames
  with the same lane counter while the lane drives the channel, and filter the median of the last
  three commands.
- **Rationale:** The command the servo follows, after the bus and the MCE's own decoding, is what
  matters; an error common to the lanes that also fakes the echo they check (the wrap-around) is
  still seen. A tap the monitor cannot trust stops the checks of the axes it feeds.
- **Allocation:** `apps/monitor` (mon, mon_link)
- **DAL:** A

### HLR-MON-005 Command/monitor pair

- **Requirement:** Each lane shall have its own monitor, whose relay is in series with the lane's
  engage relay, so that the lane drives its MCE channels only while both are closed.
- **Rationale:** One monitor per lane keeps a lane's monitor from cutting off another lane; the
  relay in series takes the lane off its servos without the lane's software.
- **Allocation:** lane monitor hardware; simulator `sim/mon_host.c`, `sim/world.c`
- **DAL:** A

### HLR-MON-006 Centre of the band

- **Requirement:** The centre of the band shall be the direct law of the lanes computed from the
  monitor's inceptor and gyro readings (stick and pedal gain MON_KS, rate damping MON_KQ, MON_KP,
  MON_KR, collective to pedal MON_KFF), and the read-back shall be turned into axes with the inverse
  of the lanes' swashplate mixing (MON_MIX_COLL, MON_MIX_CYC).
- **Rationale:** The direct law is what any correct lane commands, plus the augmentation; it needs
  no attitude, air data or navigation, so the monitor stays small.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-007 Arming and masks

- **Requirement:** The monitor shall check an axis only while it is able to check (HLR-MON-014),
  has not tripped, has been airborne for MON_AIR_FRAMES, no law mask runs (MON_MASK_LAW_FRAMES
  after a change of the DIRECT LAW switch), and the lane drives every channel the axis is made of;
  an axis newly checked (engagement, return from the backup unit) shall be re-centred for
  MON_SETTLE_FRAMES first.
- **Rationale:** On the ground, in a law change and while the read-back settles, a correct command
  differs from the band for reasons that are not errors; the masks are short and named so that
  what they hide is known.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-008 Band, debounce and trip

- **Requirement:** For each axis checked the monitor shall compare the read-back minus the centre
  minus a trim with the band: MON_BAND_* either side, widened on the stabilising side in proportion
  to the body rate (MON_WQ, MON_WP, MON_WR) and, for the cyclic and pedal axes, on the side of
  the pilot's input in proportion to it (MON_WSTICK), a widening falling by no more than
  MON_WIDEN_FALL per frame (the read-back lags the command); the longitudinal and lateral bands shall
  also be widened either side by MON_KC times the measured collective's distance from the
  collective followed with MON_COLL_DIV. The trim shall follow the
  deviation only while inside the band: on the longitudinal and lateral axes at no more than
  MON_TRIM_STEP_CYC per frame plus MON_KC times the followed collective's change, on the
  collective and pedal with a time constant of MON_TRIM_DIV frames. An axis outside shall come back
  inside only MON_HYST within the edge; a change of the deviation by more than MON_RATE_MAX in one
  frame shall count as outside. A counter shall go up each frame outside and down each frame
  inside; at MON_TRIP_FRAMES the monitor shall trip and open its relay.
- **Rationale:** The band holds what a correct lane may command: the lanes keep their pitch and
  roll outputs within CLAW_ENV_CYC of the same follower of their output, with the same widenings
  (HLR-FCS-333), so the band leaves MON_BAND_LON - CLAW_ENV_CYC for the monitor's own sensors,
  read-back filter and timing. The cyclic trim follows no faster than a slow trim change, so a
  runaway faster than that leaves the band; the collective and pedal bands are not narrowed. The
  counter, the hysteresis and the rate check make a passing excursion harmless and a lasting one
  a trip in 125 ms (measured margins: docs/design/lane-monitor.md section 13).
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-009 Relay

- **Requirement:** The relay shall be latching: the trip coil opens it, only the closing coil
  closes it, and it keeps its position without power. The monitor shall drive the trip coil while
  tripped, start tripped when it finds the relay open at start, test the relay at start on the
  ground (open, then close) and find a relay failure when the contact does not follow the coils for
  MON_RELAY_FRAMES; a relay failure shall stop the checks and be reported.
- **Rationale:** A trip must survive a power cycle of the lane and its monitor; a relay that cannot
  open would hide a monitor that has stopped protecting.
- **Allocation:** `apps/monitor` (mon); relay hardware
- **DAL:** A

### HLR-MON-010 Reset on the ground only

- **Requirement:** A trip or a relay failure shall be cleared only with weight on wheels and the MON
  RESET discrete held for MON_RESET_FRAMES, after it was seen open (HLR-MON-016); the closing
  coil shall then be pulsed for MON_CLOSE_FRAMES. In the air the reset discrete shall do nothing.
- **Rationale:** A lane cut off for a wrong command must not come back in flight; on the ground,
  after maintenance has looked, a deliberate action brings it back.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-011 Self-test

- **Requirement:** The monitor shall run a known-answer test of its law, unmixing and median in
  every frame, and shall stay in its power-up test for MON_PBIT_FRAMES. A failed test shall latch
  the monitor failed until the next start.
- **Rationale:** The arithmetic the band is made of is checked continuously against stored
  answers, so that a failed processor or memory stops the checks rather than trips a good lane.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-012 Own clock and watchdog

- **Requirement:** The monitor shall compare each frame with an independent oscillator and latch a
  clock failure after MON_CLOCK_FRAMES net frames out of MON_OSC_TOL; its hardware watchdog shall
  disable the trip coil and stop the status frames of a monitor that stops toggling it.
- **Rationale:** A monitor running at the wrong rate would hold the wrong times of its debounce; a
  halted monitor must neither trip nor be taken for one that checks.
- **Allocation:** `apps/monitor` (mon); watchdog hardware
- **DAL:** A

### HLR-MON-013 Status to the MCE channels

- **Requirement:** The monitor shall send every frame to its lane's four MCE channels a status
  frame with a sequence number, the bit "able to check", the bit "tripped" and, for each actuator,
  whether its read-back is heard, protected by a CRC-8.
- **Rationale:** The MCE channels pass the monitor's state to the lanes in their status (IR-MCE-09),
  so that the crew is told without a new link to the lanes.
- **Allocation:** `apps/monitor` (mon, mon_link)
- **DAL:** A

### HLR-MON-014 Fail passive

- **Requirement:** A monitor that is not able to check (a self-test failed, a sensor unusable, its
  relay failed, a read-back lost or frozen) shall not trip on account of it, and shall clear its
  "able to check" bit, or the read-back's heard bit, while it lasts.
- **Rationale:** The monitor's own failures must never cut off a good lane; they are announced
  (MON FAIL, HLR-FCS-331) so that the loss of the protection is not hidden.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-MON-015 Fault records

- **Requirement:** Every failure path of the monitor shall write, once per occurrence, a record of
  time, code, severity, source, file, function, line and detail into the monitor's own log of
  MON_LOG_N records, with the codes, severities and texts of its own catalogue (`faults/mon.ini`).
- **Rationale:** The same eight fields as every AZOS fault record, without sharing the kernel's
  fault log.
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

### HLR-FCS-330 Lane cut off by its monitor

- **Requirement:** A lane shall raise FLT_MON_TRIP (detail: the lane whose monitor tripped) and the
  caution MON TRIP while a fresh status of an MCE channel of any lane reports that its monitor has
  tripped.
- **Rationale:** The lane cut off cannot be trusted to say so; every lane that is alive tells the
  crew which lane its monitor took away.
- **Allocation:** P0 (status), P2 (fault, alert)
- **DAL:** B

### HLR-FCS-331 Monitor unable to check

- **Requirement:** A lane shall raise FLT_MON_FAIL (detail: the lane) and the caution MON FAIL
  when, for HLT_PERSIST_MON (1 s), a fresh status of an engaged MCE channel of a lane, not in
  backup mode, does not report its monitor able to check.
- **Rationale:** A monitor that cannot check leaves the lane without its protection against a
  common error; it must not stay hidden until the day it is needed.
- **Allocation:** P0 (status), P2 (fault, alert)
- **DAL:** B

### HLR-FCS-332 Monitor states in telemetry

- **Requirement:** The lane's telemetry shall carry, in the channel record of every MCE channel of
  its actuator view, the channel's monitor bits: monitor able to check (HAL_MCE_DISC_MON_OK) and
  monitor tripped (HAL_MCE_DISC_MON_TRIP).
- **Rationale:** The ground station's FCS tab shows the three monitors as the lanes see them; a
  channel the lane does not hear has no record and its monitor is not shown as good.
- **Allocation:** P0 (actuator view)
- **DAL:** C

### HLR-FCS-333 Envelope of the augmented laws

- **Requirement:** In NORMAL and DEGRADED laws in flight, the pitch, roll and yaw outputs shall be
  the direct-law output of HLR-FCS-043 (with its rate damping), plus a trim (the integrator of
  the axis) that changes by no more than CLAW_TRIM_RATE per second in pitch and roll and
  CLAW_TRIM_RATE_YAW in yaw, plus an augmentation (the rest of the law) limited to CLAW_AUG_LON,
  CLAW_AUG_LAT or CLAW_AUG_PED either side, widened on the side that opposes the body rate by
  CLAW_AUG_WQ, CLAW_AUG_WP or CLAW_AUG_WR times the rate, on the side opposite the pilot's
  input by CLAW_KDIR times the input and, in pitch and roll, either side by CLAW_AUG_KC times the
  collective's distance from the collective followed with CLAW_AUG_TC (whose change also adds to
  the trim's). From CLAW_ENV_ARM after lift-off or the end of DIRECT law, the pitch and roll
  outputs shall moreover be kept within CLAW_ENV_CYC (widened as above, the stick term on the
  stick's side) of the output less the direct law's rate damping, followed at CLAW_ENV_RATE plus
  the collective's change: the lane monitor's band (HLR-MON-008) less a margin.
- **Rationale:** A correct lane's output then stays in an envelope the lane monitor computes from
  the inceptors, the rates and the collective (HLR-MON-008), and the band can be narrow enough to
  catch the slow common runaway of the reference (docs/design/lane-monitor.md section 13.3). The
  monitor's trim follows the read-back, so it takes in a lasting augmentation; following the
  output the same way inside the lane keeps a reversal of that augmentation inside the band
  (docs/design/control-law-design.md section 3.10). Inside the
  envelope the laws are those of HLR-FCS-041 and HLR-FCS-042; the handling before and after is in
  docs/design/control-law-design.md section 3.11.
- **Allocation:** P0 (control-law implementation of each lane)
- **DAL:** A

### HLR-FCS-334 Rate of the attitude references

- **Requirement:** In NORMAL law in flight, the pitch and roll attitude references given to the
  control law shall move toward the guidance's commands at no more than CLAW_THETA_REF_RATE and
  CLAW_PHI_REF_RATE; on the ground and in the other laws they shall be the commands.
- **Rationale:** A step of a reference (a mode change, a capture, the stick) becomes a ramp the
  aircraft can follow, so the attitude error, and with it the augmentation, stays small and
  inside the envelope of HLR-FCS-333 in normal manoeuvres.
- **Allocation:** P0 (control-law process)
- **DAL:** A

## 26 Robustness of the cockpit discretes and of the crew alerts

The robustness audit of docs/design/robustness.md: discretes taken only when steady, crew alerts
that do not come and go, the engage relay read back, and the monitor's ground and reset
discretes.

### HLR-FCS-335 Debounce of the voted switches

- **Requirement:** The lanes shall take a new voted state of the weight-on-wheels discrete, the
  maintenance switch and the DIRECT LAW switch only after it has been voted for VOT_WOW_DEBOUNCE
  or VOT_SWITCH_DEBOUNCE (50 ms) in a row, both ways, and a new voted position of an engine
  switch only after it has been voted for VOT_ENG_SW_DEBOUNCE (100 ms) in a row; the first vote
  after a start shall be taken as it is. The lanes' miscompare monitors shall use the votes
  before the debounce.
- **Rationale:** A touchdown bounce must not toggle the ground logic of the law, the engines and
  the FMS; a bouncing DIRECT LAW switch must not toggle the law; the transit of a
  break-before-make engine switch between FLY and IDLE reads neither contact, that is OFF, and
  must not shut the engine down. No user of these states needs them faster
  (docs/design/robustness.md section 6).
- **Allocation:** P0 (sensor vote)
- **DAL:** A

### HLR-FCS-336 Crew alert off-delay

- **Requirement:** A crew alert shall stay listed, with its acknowledgement and its master
  warning, master caution and aural alert, for CAS_OFF_DELAY (1 s) after its condition clears,
  unless it is inhibited (HLR-FCS-073) or the alert that replaces it has come on (an actuator's
  FAIL its DEGRADED; FCS DIRECT and FCS DEGRADED each other); a condition that comes back within
  that time shall continue the alert without annunciating it again. An alert shall still be listed in the run
  its condition becomes true.
- **Rationale:** A condition at the edge of its threshold must not make its message, the master
  lamps and the voice come and go faster than the crew can read them; the off-delay never makes
  an alert late.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-337 Engage relay read-back

- **Requirement:** Each lane shall record FLT_ENGAGE_RB when, for HLT_PERSIST_RELAY (0.1 s), a
  channel of its own with a valid status sees the lane's engage discrete other than the lane's
  engaged state, unless the lane is voted out or its monitor has tripped. The record shall be
  for maintenance only (no crew alert).
- **Rationale:** The relay is otherwise tested only by IBIT on the ground; a relay failed open,
  welded closed, or opened by a cause the lane does not know is then found in the flight it
  happens.
- **Allocation:** P2
- **DAL:** B

### HLR-MON-016 Ground and reset discretes of the monitor

- **Requirement:** The monitor shall take a new state of its weight-on-wheels discrete only after
  MON_GROUND_FRAMES (50 ms) in a row, both ways, starting from the state at its start. MON RESET
  shall act only when the reset discrete has been seen open since the trip or the relay failure
  it resets, and a reset discrete closed for MON_RESET_STUCK_FRAMES (5 s) shall be reported
  (MON_FLT_RESET_STUCK).
- **Rationale:** A ground glitch in flight must not disarm the monitor; a reset held through a
  touchdown, or stuck, must not reset a tripped monitor, as for BACKUP RESET (HLR-BCU-013).
- **Allocation:** `apps/monitor` (mon)
- **DAL:** A

## 27 Engine control units

One engine control unit (ECU) per engine (`apps/ecu`), each with two channels A and B. Each
channel is a separate small computer with its own software; it reads its own engine sensors,
engine switch, weight-on-wheels contact and collective lever sensor, and drives one coil of the
fuel metering unit's torque motor. The lanes supervise the units over the engine bus (CAN-E). The
design, the interfaces and the reversion to the fuel metering unit's hydromechanical governor are
in [engine-control-units.md](../design/engine-control-units.md) and
[engine-bus.md](../icd/engine-bus.md). The units drive the fuel metering units; partition P1 of
the lanes supervises them, publishes the engine states they report and monitors them
(HLR-FCS-400 to HLR-FCS-405). P1 keeps the engine control law it had as its own model of the
engine, the source of the published engine state when a unit is not heard; that law drives
nothing in the aircraft (in the simulator, `ecu authority off` gives it the fuel metering units
for comparison).

### HLR-ECU-001 Independent software

- **Requirement:** The software of an engine control unit channel shall share no source file with
  the flight software of the lanes, the AZOS kernel, the processor port, the HAL, the backup
  control unit or the lane monitors, other than the type names of `azos_types.h` and its own
  generated parameter and fault code headers. It shall be one cyclic function without an
  operating system, with no dynamic memory and no recursion. The same software shall run in the
  four channels; the engine and the channel shall come from pin-programming discretes.
- **Rationale:** Rotor speed governing must not be lost with the flight control lanes (gap G3 of
  options-dissimilar-lanes.md): an error in a source the units shared with the lanes would take
  both. One image for four channels keeps one configuration to verify.
- **Allocation:** `apps/ecu` (ecu, ecu_ctl, ecu_link)
- **DAL:** A

### HLR-ECU-002 Frame

- **Requirement:** A channel shall run its cyclic function every ECU_FRAME_US (5 ms) and toggle
  its watchdog output once per frame.
- **Rationale:** 200 Hz is above the lanes' 160 Hz engine control; a different frame keeps the two
  from sharing a timing error. A channel that stops toggling is reset by its watchdog and stops
  driving.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-003 Self-test

- **Requirement:** A channel shall start in PBIT and run a known-answer test of its CRC and median
  in its first frame. It shall change to RUN after ECU_PBIT_FRAMES (100 ms) when the test passed
  and to FAILED, never driving the coil, when it failed (ECU_FLT_KAT).
- **Rationale:** A channel whose arithmetic is wrong must not take control; 100 ms gives its
  sensors the time to be confirmed.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-004 Engine switch and weight on wheels

- **Requirement:** A channel shall read the engine switch of its engine on its own contacts: a
  new position taken after ECU_SW_FRAMES (100 ms) in a row; both contacts closed holding the last
  valid position at once and recorded after ECU_SW_BOTH_FRAMES (ECU_FLT_SW_BOTH). It shall take a
  new state of its own weight-on-wheels contact after ECU_WOW_FRAMES (50 ms) in a row, both ways.
- **Rationale:** The same semantics as the lanes' voted switch (#98), so that the crew sees no
  difference; the switch is hard-wired to the unit so that the engine can be started, run and
  shut down with the lanes lost.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-005 Acceptance and selection of the supervision

- **Requirement:** A channel shall take a supervision frame of a lane only when it has the
  identifier of its engine and that lane, a length of 8 bytes, a correct CRC, a counter that moved
  by 1 or 2, the valid flag, a collective within ECU_SUP_COLL_MIN..ECU_SUP_COLL_MAX, an NR reference
  within ECU_NR_REF_MIN..ECU_NR_REF_MAX (95-105 %) and an OEI training selection of 0 to 2. A lane
  shall be fresh for ECU_SUP_STALE_FRAMES (20 ms) after its last frame taken. From the fresh lanes
  the channel shall use the median (three), the mean (two) or the one value of the collective and
  of the NR reference, a flag set by at least half of them, and an OEI training selection only
  when all of them send the same.
- **Rationale:** One lane's wrong data cannot move the reference of three; a reference outside the
  power-on range of the rotor is refused whatever the lanes agree.
- **Allocation:** `apps/ecu` (ecu, ecu_link)
- **DAL:** A

### HLR-ECU-006 Governing alone

- **Requirement:** A channel shall start AUTONOMOUS and change to SUPERVISED when a lane has been
  fresh for ECU_LANES_BACK_FRAMES (500 ms) in a row. SUPERVISED shall change to AUTONOMOUS when no
  lane has been fresh for ECU_LANES_LOST_FRAMES (100 ms), recording ECU_FLT_LANES_LOST, and report
  it in its status. AUTONOMOUS, the channel shall take the collective from its own lever sensor
  (the partner's when its own is not usable), the NR reference ECU_NR_REF_AUTO (100 %), the ground
  from its own weight-on-wheels contact, no idle request, no start inhibit and no OEI training;
  between the loss of the lanes and AUTONOMOUS it shall hold the last references.
- **Rationale:** Rotor speed governing with collective anticipation goes on with every lane silent
  (G3-B); the persistence keeps a lane restart from toggling the mode.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-007 Engine states

- **Requirement:** The channel in control shall run the engine state machine of the lanes'
  partition P1 (OFF, CRANK, LIGHTOFF, ACCEL, IDLE, FLY, OEI, RELIGHT, SHUTDOWN, MOTOR, ABORT,
  FAILED) with the same thresholds, times and abort reasons (params/ecu.ini), on its own switch,
  readings and ground: start and its aborts, failure detection, relight in flight, shutdown and
  dry motoring, and resumption of an engine already running.
- **Rationale:** Moving the engine control to the units must not change what the crew sees of a
  start or a failure.
- **Allocation:** `apps/ecu` (ecu_ctl)
- **DAL:** A

### HLR-ECU-008 Fuel scheduling and N2 governing

- **Requirement:** In FLY and OEI the channel in control shall govern its engine's power turbine
  speed N2 to the NR reference in use: feedforward on the collective, PI loop on N2 with rate
  damping, torque sharing with the other engine, a reference ramp from the present N2 at the entry
  without a step of fuel, and the fuel rate limits and minimum of the lanes' P1.
- **Rationale:** The governor of P1, moved; collective anticipation keeps the droop of a collective
  pull as small as with the lanes.
- **Allocation:** `apps/ecu` (ecu_ctl)
- **DAL:** A

### HLR-ECU-009 Limits

- **Requirement:** The governed fuel shall be held above the flight idle N1 and limited by
  topping loops on N1, TOT and torque (OEI limits in OEI, AEO limits otherwise) and on N2 above
  ECU_N2_TOP; a loop shall act only with its reading usable, and the governor integrator shall
  follow what the loops remove.
- **Rationale:** The limits of P1, moved with the governor that they limit.
- **Allocation:** `apps/ecu` (ecu_ctl)
- **DAL:** A

### HLR-ECU-010 One engine inoperative and the cross-engine link

- **Requirement:** The units of the two engines shall exchange, every frame, the engine state, N1,
  torque and N2 of the channel in control on a cross-engine link. With the link fresh a channel
  shall enter OEI as P1 does (the other engine not delivering power, or losing it) and leave it as
  P1 does. Without it the channel shall enter OEI when its torque is above the AEO limit and N2
  below ECU_OEI_DROOP_N2 for ECU_OEI_DROOP_FRAMES (0.5 s) in flight, leave it when N2 is back
  within ECU_OEI_DROOP_EXIT of the reference with the torque below the AEO limit, and do no torque
  sharing.
- **Rationale:** OEI ratings must not depend on the lanes. Without the link, a rotor that droops at
  the AEO torque limit needs the OEI ratings whatever the other engine does.
- **Allocation:** `apps/ecu` (ecu, ecu_ctl, ecu_link)
- **DAL:** A

### HLR-ECU-011 N2 overspeed

- **Requirement:** A channel shall shut its engine down (FAILED, latched until the switch is set to
  OFF) when N2 stays above ECU_N2_TRIP (118 %) for ECU_N2_TRIP_FRAMES (10 ms) while fuel may flow,
  except in flight when the other engine is not known, from a fresh cross-engine frame, to deliver
  power.
- **Rationale:** As P1: a free power turbine bursts before the crew can act, and the trip must
  never shut down the last engine.
- **Allocation:** `apps/ecu` (ecu_ctl)
- **DAL:** A

### HLR-ECU-012 Sensors and channel health

- **Requirement:** A channel shall not use a reading out of its range, without a new conversion
  for ECU_SENS_STALE_FRAMES (20 ms) or with a wire break, and use it again after
  ECU_SENS_OK_FRAMES (100 ms) of good readings; it shall then use the partner's reading from the
  cross-channel frame. It shall be healthy, and set its HEALTHY discrete, only in RUN with a usable
  N1 and N2 and no coil drive fault; the coil current read back differing from the demand by more
  than ECU_DRIVE_TOL for ECU_DRIVE_FRAMES (20 ms) while it drives shall latch the coil drive fault.
- **Rationale:** A channel that cannot govern must say so, so that the selection passes control to
  its partner before the engine is affected.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-013 Control by one channel

- **Requirement:** A channel shall drive its coil, the shut-off valve, the starter and the
  igniters only while it is healthy and the selection discrete has it in control. A channel that
  takes control after it was in standby shall record ECU_FLT_CHANGEOVER.
- **Rationale:** One channel drives at a time; the selection hardware (design section 6) gives
  control to the healthy channel, A first, and never back automatically.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-014 Tracking by the channel in standby

- **Requirement:** The channels of a unit shall exchange, every frame, their state and readings on
  a cross-channel link. The channel in standby, with a fresh frame of its partner in control,
  shall take its engine state, abort reason, relights, governor reference, governor integrator and
  start time, and the fuel metering valve position as its fuel demand, so that it takes control
  without a step of fuel.
- **Rationale:** A change-over in flight must not disturb the rotor.
- **Allocation:** `apps/ecu` (ecu, ecu_ctl, ecu_link)
- **DAL:** A

### HLR-ECU-015 Status and fault records

- **Requirement:** A channel shall send status 1 every 10 ms and status 2 every 20 ms on each
  lane's engine bus (docs/icd/engine-bus.md), protected end to end, and keep a record of each
  fault it detects (time, code, severity, engine state, place, detail) in a ring of ECU_LOG_N.
- **Rationale:** The lanes announce the units' state to the crew and record it for maintenance.
- **Allocation:** `apps/ecu` (ecu, ecu_link)
- **DAL:** A

### HLR-ECU-016 Reversion of the fuel metering unit

- **Requirement:** With no coil of its torque motor energised, a fuel metering unit shall pass
  the metering to its hydromechanical governor without any software: from the last metered flow,
  fuel in proportion to the underspeed of the power turbine, never below a minimum flow, and with
  the engine switch at IDLE the last flow held and only reduced on an overspeed; the engine
  switch at OFF shall close the shut-off valve. With both engines on this governor the rotor
  speed shall stay within 94 to 110 % through a landing on the backup control unit from the
  cruise, a descent and the hover. A position switch on the transfer valve shall report the
  reversion to both channels of the unit and to the engine interface unit.
- **Rationale:** The answer to an error common to the four channels' software (gap G3-A): the
  engines must stay governed by something that has no software. Assumed for this aircraft
  (assumed-data.md): the engine supplier's to confirm.
- **Allocation:** fuel metering unit (hardware; modelled in `sim/world.c`, `sim/ecu_host.c`)
- **DAL:** A

### HLR-ECU-017 Pre-flight test of the reversion

- **Requirement:** At each start, on the ground only (its own weight-on-wheels contact and the
  ground state in use, the collective lever below ECU_REV_LEVER_MAX, 5 %), with the engine at
  ground idle and the engine switch at IDLE for ECU_REV_WAIT_FRAMES (10 s) and no fault of the
  unit, the channel in control shall remove its coil current for ECU_REV_OPEN_FRAMES (3 s). The
  test shall pass when the transfer valve reports the reversion within ECU_REV_SW_FRAMES (0.5 s)
  on the line that lights the ENG n FUEL REV lamp, N1 stays above ECU_REV_N1_FLOOR (60 %), and the
  valve no longer reports it within ECU_REV_SW_FRAMES after the channel drives again. The channel
  shall restore its coil current at once and abort the test when the engine switch leaves IDLE, a
  fault of the unit appears, the weight comes off the wheels or the lever is raised: the test
  stays due. N1 below the floor shall restore the coil current at once and fail the test, as shall
  a missing report of the reversion or a valve that does not come back. A failed test shall be
  latched until a test passes or the unit is powered again, recorded (ECU_FLT_REV_TEST) and
  reported in status 2 and by the caution discrete; a passed test shall be recorded with the N1
  dip (ECU_FLT_REV_PASS). While the test runs the channel shall set its TEST discrete and report it
  in status 2. The fuel shall not step when the channel drives again.
- **Rationale:** A reversion that is never exercised is a latent failure (event FMU of the FTA,
  50 h exposure); tested at each start its exposure is one flight. The conditions and the restore
  at once are those agreed with the project lead: the test must never take the governing away from
  an aircraft that is about to fly. The missing lamp report fails the test because the test is the
  only check that lamp path gets.
- **Allocation:** `apps/ecu` (ecu_rev, ecu)
- **DAL:** A

### HLR-ECU-018 Caution discrete

- **Requirement:** A channel in RUN shall set its caution discrete while its partner's HEALTHY
  discrete has been low for ECU_CAUTION_FRAMES (200 ms) or while the reversion test has failed
  (HLR-ECU-017), and never for the loss of the lanes; the
  caution discretes of the two channels and the two units shall be wired to the engine annunciator
  so that the crew sees the loss of a channel without the lanes.
- **Rationale:** ENG n ECU must reach the crew when the lanes are lost; the loss of the lanes is
  already announced by BACKUP FCS and must not add two more cautions.
- **Allocation:** `apps/ecu` (ecu)
- **DAL:** A

### HLR-ECU-019 OEI training

- **Requirement:** With all fresh lanes selecting OEI training of an engine, the unit of that
  engine shall run it at flight idle N1 (a switch at FLY taken as IDLE), and the unit of the other
  engine shall enter OEI with the AEO limits kept and report no OEI ratings.
- **Rationale:** OEI training without a cockpit control in this pull request: the lanes send 0;
  the function is there for the supervision word of the ICD and is tested by the unit tests.
- **Allocation:** `apps/ecu` (ecu, ecu_ctl)
- **DAL:** A

### HLR-ECU-020 Engine annunciator without the lanes

- **Requirement:** The position switch of each transfer valve shall light the ENG n FUEL REV lamp
  of the engine annunciator, and the caution discretes of the two channels of a unit its ENG n ECU
  lamp, without any software and without the lanes; each lit lamp shall light MASTER CAUTION
  through a hard-wired OR with the lanes' output. While a channel of the unit holds its TEST
  discrete, on the ground, and for at most ECUH_TEST_HOLD_MS (4 s) since it set it, the ENG n FUEL
  REV lamp shall not light MASTER CAUTION.
- **Rationale:** The crew alerting system is in the lanes; the engine alerts must reach the crew
  when the lanes are lost (condition of the project lead). The bounded hold-off keeps the
  pre-flight test from raising a caution at every start without letting a unit hide a real
  reversion.
- **Allocation:** engine annunciator (hardware; modelled in `sim/ecu_host.c`)
- **DAL:** A

### HLR-ECU-021 Reversion not tested

- **Requirement:** A channel shall report in status 2 whether a reversion test has passed since
  its power-up. The test of a start shall be due from the moment the engine leaves OFF; when the
  engine delivers power on the ground with the test still due, the channel shall count the start
  (starts in a row, at most 15, cleared by a passed test) and record it (ECU_FLT_REV_SKIP, detail
  the count). The channel in standby shall hold the same state as the channel in control.
- **Rationale:** A crew that selects FLY before the test has run would make the reversion latent
  again without anyone knowing: the lanes show an advisory (HLR-FCS-405) and maintenance sees how
  many starts in a row went untested.
- **Allocation:** `apps/ecu` (ecu_rev, ecu)
- **DAL:** A

### HLR-ECU-022 Limits: steady state and transient allowance

- **Requirement:** With a unit governing, the N1 of its engine shall be held
  ECU_N1_TOP_MARGIN (0.2 %) under its active limit in the steady state, and the torque of its
  engine shall not stay above its active limit plus ECU_TQ_TRANS_BAND (2 %) for ECU_TQ_TRANS_S
  (0.5 s). The active limits are the take-off (AEO) limits, and the 30 s OEI limits from the
  moment the other engine stops delivering power (its torque below ECU_ENGAGE_TQ), whether or not
  the unit has entered its OEI state yet.
- **Rationale:** A loop that holds a limit itself rides it and is over it half the time; with
  sensor noise that raises exceedance records. The torque loop keeps its small steady margin
  (0.5 %); its transient is bounded by the project's own definition of a torque exceedance
  (HLR-FCS-061, FCS_ENG_OVERTORQUE_MARGIN, 0.5 s). The OEI limit counts from the physical loss of
  the other engine because the detection takes about 0.3 s, during which the remaining engine
  already carries the load. **The peak is not a requirement:** no transient torque rating of
  these engines or of the transmission is in the project's data, and the engine supplier is to
  give one (assumed-data.md). The test suite guards the peak at ECU_TQ_TRANS_PEAK (11 %) over the
  limit, taken from what the aircraft does today, so that it does not grow unseen: +10.6 % for
  0.35 s at most, in a fast lever pull, since the rotor inertia of the AAIB data (1150 kg m²)
  droops the rotor 1.7 times faster than before (8 %, from +7.6 % with the lanes' own engine
  control). Decided by the project lead.
- **Allocation:** `apps/ecu` (ecu_ctl); checked after every test case (`tests/mon_watch.c`)
- **DAL:** A

### HLR-FCS-400 Supervision of the engine control units

- **Requirement:** Each lane shall send, every frame on its engine bus, the supervision of each
  engine (docs/icd/engine-bus.md section 1.2): valid while its inputs are valid, the collective
  output, the NR reference, on ground, the idle request, the start inhibit and no OEI training.
- **Rationale:** The units govern to the lanes' references while the lanes are there; the units
  check and select them (HLR-ECU-005).
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-401 Engine state from the engine control units

- **Requirement:** Each lane shall read the status of both channels of each engine control unit
  every frame. While a valid status of a channel in control is read, the engine state, abort
  reason, relight count, failure latch and fuel demand that the lane uses and publishes (to the
  flight control, the health management, the crew alerts and the telemetry) shall be that
  channel's. After FCS_ENG_ECU_HOLD_FRAMES (100 ms) without one it shall publish those of its own
  model of the engine, started from the last state the unit reported.
- **Rationale:** The units control the engines: the lanes must show and use the state of the
  controller that acts, not of a model beside it. With both channels of a unit lost the engine
  runs on its reversion governor and the lanes still need to know whether it delivers power.
- **Allocation:** P1
- **DAL:** A

### HLR-FCS-402 ENG n FUEL REV

- **Requirement:** A lane shall raise FLT_ECU_FUEL_REV (detail: the engine) and the caution
  ENG n FUEL REV when the transfer valve of the engine's fuel metering unit has been reported on
  its reversion governor for FCP_ECU_REV_PERSIST (50 ms), by the engine interface unit or by a
  channel of the unit, or when no channel of the unit has been heard for FCP_ECU_SILENT_PERSIST
  (0.5 s) with the engine running and the engine interface unit's monitoring data not valid (the
  position of the valve not known). The report of the valve shall not count while a channel reports
  its reversion test running, on the ground, for at most FCP_ECU_TEST_HOLD (4 s) since that report
  began.
- **Rationale:** On the reversion governor the engine has no limits, no start, no OEI rating and
  droops with the load: the crew must know. The pre-flight test moves the valve on purpose; the
  hold-off is bounded so that a valve that stays there, or a report without a test, alerts at once.
- **Allocation:** P1, P2
- **DAL:** A

### HLR-FCS-403 ENG n REV FAIL

- **Requirement:** On the ground, a lane shall raise FLT_ECU_REV_FAIL (detail: the engine) and the
  caution ENG n REV FAIL while a channel of the engine's unit reports that the reversion test
  failed.
- **Rationale:** No-go: the engine would not be governed if both channels of its unit were lost.
  In flight nothing can be done about it and the test is not run.
- **Allocation:** P1, P2
- **DAL:** A

### HLR-FCS-404 ENG n ECU

- **Requirement:** A lane shall raise FLT_ECU_CHANNEL (detail: the engine) when, for
  FCP_ECU_CH_PERSIST (1 s), a channel of the engine's unit has been not heard or not healthy with
  the other heard, or neither has been heard with the engine running. It shall raise
  FLT_ECU_NO_LANE when the channel in control has reported for FCP_ECU_LANES_PERSIST (1 s) that
  it hears no lane while the lane itself sends a valid supervision. The caution ENG n ECU shall be
  on while FLT_ECU_CHANNEL is active, or while FLT_ECU_NO_LANE is active and BACKUP FCS is not
  on.
- **Rationale:** One channel left means the next failure puts the engine on its reversion
  governor. A unit that hears no lane governs alone without the idle request and the start
  inhibit. While the backup control unit flies, the loss of the lanes is already announced
  (condition of the project lead): two more cautions would only add workload.
- **Allocation:** P1, P2
- **DAL:** A

### HLR-FCS-405 ENG n REV UNTESTED

- **Requirement:** On the ground, a lane shall raise FLT_ECU_REV_UNTESTED (detail: the engine) and
  the advisory ENG n REV UNTESTED when, for FCP_ECU_UNTESTED_PERSIST (0.5 s), the engine switch is
  at FLY, the engine runs, a channel of its unit is heard and none reports that the reversion
  test has passed since its power-up or that it failed. The advisory shall sound no aural alert
  and light no master lamp.
- **Rationale:** Decision of the project lead: a test skipped without a word makes the reversion
  latent again. The crew returns to IDLE for 15 s to test, or accepts.
- **Allocation:** P1, P2
- **DAL:** A

### HLR-FCS-406 Collective limiting with the engine control units

- **Requirement:** While every engine that delivers power is controlled by its engine control
  unit, the torque margin used by the collective limit of HLR-FCS-040 shall be the margin to the
  active limit plus the difference between the margin the lanes' own engine control left at the
  torque limit (GUI_TQ_LANE_TOP_MARGIN, 2.9 %) and the margin the units leave
  (GUI_TQ_UNIT_TOP_MARGIN, 0.5 %). With an engine not controlled by its unit, the margin to the
  active limit is used as before. The rule is the same with all engines operating and with one
  inoperative.
- **Rationale:** The collective limit was tuned with an engine control that stopped 2.9 % short
  of the torque limit. The units hold the engines 0.5 % from it, so the same limit held the
  collective back: 6.1 m lost in a hover engine failure against 4.0 m, and after a pull through
  the soft stop the torque dipped to 43 % against 55 %. The calibration puts the limit back at
  the point it was tuned for; the two margins are parameters so that it follows a retuning of
  either. A limit on the rotor speed alone was tried and rejected: the droop term is too weak to
  hold the rotor by itself (rotor 94.4 %, 21.7 m lost after a 0.5 s pull). Decided by the project
  lead.
- **Allocation:** P0, P1
- **DAL:** A

## 28 Rotor brake

The rotor brake is a caliper on a disc of the main rotor drive, worked from a lever in the
cockpit. The model, the limits and their sources are in docs/design/control-law-design.md
section 8.7.1.

### HLR-HAL-103 Rotor brake lever discrete

- **Requirement:** The lane HAL shall read the rotor brake lever from two discrete contacts, one
  closed with the lever released and one closed with the lever away from released, and give the
  lever as applied or released. Any other code shall keep the last valid position (released at
  power-up) and, once it has lasted BP_DIN_RBRK_BAD_READS reads (1 s), be reported once as
  BP_FLT_DIN_RBRK with the contacts read.
- **Rationale:** With two contacts a broken wire or a stuck contact gives an invalid code, not a
  wrong position. Both contacts are open while the lever travels, hence the 1 s. CS 27.1151(b)
  asks for a means to warn the crew when the brake is not completely released before takeoff;
  some types prevent a start with the brake on through a switch in the lever (AAIB bulletin
  3/2019, AW109SP G-FRRN).
- **Allocation:** `hal/sitl` (hal_sitl_bus.c)
- **DAL:** A

### HLR-FCS-407 Rotor brake lever vote

- **Requirement:** Each lane shall send its reading of the rotor brake lever to the other lanes
  in the sensor message; P0 shall take the majority of the lanes' readings as for the other
  cockpit switches (HLR-FCS-013), accept a change only after VOT_SWITCH_DEBOUNCE (HLR-FCS-335),
  and publish the voted lever to P2 every minor frame.
- **Rationale:** One lane's lever switch or wiring must not raise the caution or inhibit a start
  alone.
- **Allocation:** P0 (P2 receives it)
- **DAL:** A

### HLR-FCS-408 ROTOR BRAKE caution

- **Requirement:** With the voted rotor brake lever applied, P2 shall report FLT_RBRK_START for
  an engine whose switch is not OFF while the engine is OFF (a start asked for), FLT_RBRK_ENG_RUN
  for an engine starting, running or relighting for HLT_PERSIST_RBRK (0.5 s), and
  FLT_RBRK_NR_HIGH when the rotor speed is above HLT_RBRK_NR_MAX (50 %) or the aircraft is not on
  the ground for HLT_PERSIST_RBRK. While any of them is active the caution ROTOR BRAKE shall be
  shown.
- **Rationale:** The brake shall be applied only with both engines shut down (Airbus Helicopters
  SIN 2868-S-00, EC135/635) and below 50 % rotor speed (AAIB bulletin AAIB-28975, EC175 B
  G-MCSH, flight manual of an Airbus rotor brake); CS 27.1151(b) asks for a warning when it is
  not released before takeoff. A start with the brake on burnt a brake (AAIB bulletin 3/2019).
  A brake applied above 50 % needs a maintenance assessment (AAIB-28975): the faults stay in the
  fault log.
- **Allocation:** P2
- **DAL:** B

### HLR-FCS-409 Engine start inhibit by the rotor brake

- **Requirement:** While the voted rotor brake lever is applied and the aircraft is on the
  ground, P2 shall inhibit the engine starts: P1 shall not start an engine at OFF and the start
  inhibit shall be sent to the engine control units (HLR-FCS-400). In flight the lever shall not
  inhibit a start.
- **Rationale:** A start against the brake overheats it and loads the drive train (AAIB bulletin
  3/2019). In flight a relight must stay possible whatever the lever switch reads; the caution
  of HLR-FCS-408 tells the crew.
- **Allocation:** P2 (P1 and the engine control units act on it)
- **DAL:** A
