# Execution time and frame deadline on the host

This note explains how AZOS measures time on a desktop computer: which clock the budgets use,
which clock tells a missed frame, why they are different, and what the numbers are. The
requirements are HLR-AZOS-070 to HLR-AZOS-073 and HLR-FCS-202 in
[SRS-HLR.md](../do178c/SRS-HLR.md); the code is `kernel/src/azos_core.c`
(`release_processes`, `check_deadline`) and `ports/host/azos_port_host.c`.

## 1 The problem

AZOS gives every process a budget (300 µs for `input`, 500 µs for the control law; the table is
in [control-law-design.md](control-law-design.md) section 2.2). The kernel reads the port's
execution clock before and after each release, and a release longer than the budget is a budget
overrun (`AZOS_FLT_BUDGET`, FCS fault `OS BUDGET`).

Until this change the host port's execution clock was the wall clock. The simulator shares the
desktop's processors with every other program. When Windows takes the processor from the
simulator's thread in the middle of a release, for a scheduler quantum (tens of milliseconds) or
more, the whole wait is charged to that process. With the scenario suite running beside the simulator,
a 10-minute flight logged 7910 budget overruns over the three lanes, and the largest "execution
time" was 20 841 µs against budgets of 250 to 500 µs (section 6). None of them was caused by the
flight software.

## 2 Two clocks, two questions

| Question | Clock | Kernel code | Fault |
|---|---|---|---|
| Did this process use more than its share of the processor? | execution clock (`exec_clock_us`) | `release_processes`: budget, statistics; `run_slack`: slack limit; `azos_dispatch`: processor load | `AZOS_FLT_BUDGET` (0x0002), FCS `OS BUDGET` (40) |
| Did a tick come while the last tick's work was running? | the tick interrupt | `azos_tick_isr` | `AZOS_FLT_FRAME_OVERRUN` (0x0001), FCS `OS FRAME OVERRUN` (41) |
| Did a tick's work end later than the frame deadline, in real time? | tick age (`tick_age_us`), real time | `check_deadline`, at the end of every tick's work | `AZOS_FLT_DEADLINE` (0x0005), FCS `OS DEADLINE` (230) |

A budget is a share of the processor, so it is measured on the clock that counts the
processor's work for this thread and nothing else. A missed frame is a fault whatever used the
time, so it is measured in real time. Each detection point has its own fault code.

On a target board the execution clock is a cycle counter, nothing else runs on the processor,
and the tick is a timer interrupt: a tick that arrives while the previous tick's work is still
running is a frame overrun (`azos_tick_isr`). On the host the backplane (`sim/world.c`) calls
`azos_tick` for each lane in turn, so a tick can never interrupt the previous one and that check
never fires. The port's tick age takes its place.

## 3 The execution clock on the host

`azos_port_host_cpu_us` returns the processor time of the calling thread in microseconds,
truncated to 32 bits like every AZOS clock (it wraps every 71 minutes; the kernel only takes
differences).

| Host | Source | Resolution | Notes |
|---|---|---|---|
| Windows | `QueryThreadCycleTime` | one cycle of the time-stamp counter | Cycles, not time. The rate is measured once, at port initialisation: 5 spins of 2 ms against the performance counter, the largest rate kept (`host_cycles_per_ms`, LLR-PORT-HOST-702). A spin that the scheduler interrupts gives a lower rate, so the largest is the right one. Measured here: 3 798 670 cycles per ms (3.8 GHz). |
| Linux, other POSIX | `clock_gettime(CLOCK_THREAD_CPUTIME_ID)` | 1 ns | Kernel accounting, no conversion. |

`GetThreadTimes` was not used: it advances only at the scheduler's clock interrupt (15.6 ms by
default), coarser than any budget. Microsoft documents that the cycle count should not be
converted to time; the conversion here relies on an invariant time-stamp counter, which every
x86-64 processor since about 2008 has. The unit test `host port: processor time and real time`
checks the conversion on every run: 2 ms spins on the real-time clock must show at least 90 % of
it as processor time, and a 20 ms busy loop must not show more processor time than real time
(+1 %).

What processor time still counts: the thread's own work, its system calls and page faults, and
the slowdown when another program shares the core (SMT), the caches or the memory bus. These
make a release longer, but by tens of percent, not by the 30 to 50 times of a lost quantum.

**Reading it less often.** A processor-time reading is a system call: 0.30 µs on Windows here,
against 0.024 µs for the performance counter (10^6 reads each). The kernel reads the execution
clock about nine times per tick (each release twice, slack, CBIT and NVM steps, the tick's
start and end), and with every reading a processor-time reading the scenario suite took 146 s
instead of 107 s. So the port's execution clock (`host_exec_time`, LLR-PORT-HOST-708) reads the
processor time only when 100 µs of real time (`AZOS_PORT_HOST_CPU_READ_US`) have passed since the
last reading, and counts shorter stretches in real time:

- A stretch counted in real time is shorter than 100 µs, so a preemption hidden in it adds less
  than 100 µs to a release, below the smallest budget (250 µs). A scheduler preemption lasts
  milliseconds and always ends up in a stretch counted in processor time.
- A stretch counted in processor time gets the processor time used since the last reading less
  the real time already counted since then (never below 0 or above the stretch's real time).
  It is short by the time the thread did not run in that earlier part, less than 100 µs.
- In the tests one lane's tick takes 20 to 50 µs, so the processor time is read about once per
  lane and tick instead of nine times. A 3 ms busy loop measures 2998 to 3040 µs.

## 4 The frame deadline on the host

The port gives two more services (`azos_port_t`): `tick_age_us`, the real time since the present
tick was released, and `deadline_us`, the frame deadline. At the end of every tick's work
(after the releases, slack and restarts, before the time base advances) `check_deadline`
compares the two; a later end raises `AZOS_FLT_DEADLINE` with error class FRAME_OVERRUN and the
age in µs as detail. A port without `tick_age_us` is not checked; a port with `deadline_us` 0
gets the tick period.

On the host:

- `sim/world.c:world_step` sets the lane's `release_us` to the host's real time just before it
  calls that lane's `azos_tick`, so each lane is judged on its own work only. It does so only
  when the backplane runs in real time (`world_t.realtime`, set by `azos_sitl`). The tests run
  the backplane as fast as the computer allows, where real time has no meaning; the tick age is
  then 0 and nothing is checked.
- The deadline is 50 ms, two major frames (`AZOS_PORT_HOST_DEADLINE_US` in
  `ports/host/azos_port_host_params.h`). `azos_sitl`'s real-time loop catches up at most that
  much simulated time and drops the rest (`sim/sitl_main.c`, the same constant), so a lane later
  than 50 ms has lost time that the simulation does not get back. A shorter deadline would turn
  every scheduler quantum on a busy desktop into a fault; the tick period (625 µs) is what a
  target would use.
- The FCS records a deadline miss as `FLT_OS_DEADLINE` (230), detail the error class, and keeps
  `FLT_OS_OVERRUN` (41) for the tick interrupt (`fcs_health.c:os_events`, HLR-FCS-202). The
  health-monitor rule for FRAME_OVERRUN is LOG in every partition, as for BUDGET
  ([control-law-design.md](control-law-design.md) section 2.3): the lane keeps flying and the
  fault is in its log.
- The OS status of each lane carries `frame_overruns` and `deadline_misses`
  ([ground-station-protocol.md](../icd/ground-station-protocol.md)).

## 5 Injecting timing faults

| Command | Effect | Expected |
|---|---|---|
| `fault os <lane> overrun <us>` | The lane's next IMU read (in the `input` process, budget 300 µs) keeps the processor busy for `<us>` of processor time (`azos_port_host_burn`). | Above 300 µs: one budget overrun of `input` on that lane only. |
| `fault os <lane> stall <us>` | The next IMU read waits `<us>` of real time without the processor (`azos_port_host_wait`). It sleeps the whole remaining time at once: each wake-up costs processor time (about 10 µs in WSL 2), and 1 ms steps made a 60 ms stall a budget overrun there. | No budget overrun. Above 50 ms, in `azos_sitl`: one missed deadline on that lane. |
| `fault os <lane> cpu [check]` | Processor known-answer check `check` forced to fail (CBIT). | Module reset of the lane. This is not a timing fault. |

`<us>` is 1 to 1 000 000 (`CMD_FAULT_OS_MAX_US` in `sim/commands_params.h`). The injection is in
the SITL HAL (`hal/sitl/hal_sitl_bus.c:inject_timing`), inside a process, where a driver that
loops on a device or blocks on it would spend the time.

## 6 Measured

Windows 11, 16 logical processors, `azos_sitl` flying the `cruise` scenario (300 m, 50 m/s,
autopilot) for 10 minutes while `tools/run_scenarios.py` ran the scenario suite again and again
on 15 processes (full runs of 82 cases, none failed). Three builds flew: the wall clock (before
this change) and the first processor-time build, which read the processor time at every reading,
side by side under the same load (four suite runs); then the final build, which reads it once
per 100 µs (section 3), on its own (seven suite runs).

| 10 minutes, suite running | Wall clock (before) | Processor time, every reading | Processor time, once per 100 µs (final) |
|---|---|---|---|
| Budget overruns, lanes A / B / C | 3527 / 2279 / 2104 | 0 / 0 / 0 | 0 / 0 / 0 |
| Largest execution time of any process | 20 841 µs | 50 µs | 99 µs |
| Largest execution time of `input` (budget 300 µs), lanes A / B / C | 14 318 / 17 066 / 12 466 µs | 49 / 50 / 48 µs | 99 / 97 / 97 µs |
| Largest processor load of a minor frame, lanes A / B / C | 545 / 837 / 508 % (the waits counted) | 3.9 / 3.4 / 3.3 % | 4.7 / 4.2 / 4.7 % |
| Missed frame deadlines (50 ms) | not monitored | 1 (lane C, 81 ms late, at 588 s) | 0 |

The final build's largest execution times show the error of reading the processor time once per
100 µs: a release is charged at most 100 µs that the thread did not run (section 3), still a
third of the smallest budget. The one missed deadline of the second build is real: Windows held
the simulator's thread for 81 ms during lane C's tick, longer than the real-time loop catches
up, so the simulation lost that time. Two more such misses (lanes B and C, about 82 ms) happened
over the following 15 minutes while further suite runs loaded the host.

Injected at the end of the final build's flight, suite still running:

| Command | Lane A | Lanes B, C |
|---|---|---|
| `fault os A overrun 3000` | one budget overrun of `input`, detail 3016 µs | none |
| `fault os A stall 60000` | no budget overrun; one missed deadline, detail 60 899 µs | none |
| `fault os B stall 20000` | | lane B: none (below 50 ms) |
| `fault os A cpu` | CBIT processor check failed, module reset, lane A rebooted | none |

That flight used the first version of the stall injection (1 ms sleeps, see section 5). With
the final one, on a quiet host: `fault os A overrun 3000` one budget overrun on lane A (detail
3010 µs); `fault os A stall 60000` one missed deadline on lane A (60 400 µs) and no budget
overrun; `fault os B stall 20000` nothing; `fault os B stall 60000` one missed deadline on lane
B only (61 136 µs); `fault os C overrun 1000` one budget overrun of lane C's `input` only
(1019 µs); `fault os C stall 45000` and `fault os B overrun 200` nothing (below the deadline and
the budget); `fault os A cpu` reset lane A.

Scenario suite, same host, 15 processes, quiet otherwise:

| Build | Wall clock | Sum of case times |
|---|---|---|
| Before (wall clock, 80 cases) | 107 s, 115 s | 1409 s, 1504 s |
| Processor time read at every reading (82 cases) | 146 s | 1906 s |
| Processor time read once per 100 µs (82 cases) | 69 s, 82 s | 871 s, 980 s |

Run alone, a case takes the same time with every build (take-off and hover hold: 5.3 to 5.5 s;
actuators, MCE channel failures: 10.3 s). Under parallel load the wall-clock build is slower;
the likely cause is the work that thousands of false budget overruns cause (health-monitor
events, fault records, alerts), but this was not isolated.

Unit tests (`tests/unit/test_azos_os.c`, printed on every run), Windows and WSL 2: a 30 ms
wait costs 15 to 17 µs of processor time; a 20 ms busy loop shows 20 001 to 20 003 µs of
processor time; a process that waits 20 ms is charged 8 to 13 µs.

## 7 Limits

- No worst-case execution time analysis: the budgets are measured, not proven
  ([PSAC.md](../do178c/PSAC.md) open issue 3).
- A desktop can hold the simulator's thread for more than 50 ms (a heavily loaded machine, a
  laptop changing power state). That is logged as a missed deadline, correctly: the simulation
  lost real time.
- Processor time on Windows depends on the measured cycle rate. A wrong rate scales every
  execution time; the unit test above catches a rate more than 10 % too high (times too short)
  or 1 % too low (times too long).
- In a virtual machine the thread's processor time includes the time the host takes the virtual
  processor away, unless the guest is told that time (steal time). WSL 2 is not told (the steal
  column of `/proc/stat` stays 0). With the scenario suite running beside it on the same 16
  logical processors, the scenario `OS timing faults` saw 0 to 10 budget overruns of `input` per
  lane in its first 3 s there; the Windows simulator logged none in 10 minutes under that load
  (section 6). The scenario therefore checks the release
  that took the injection, not the overrun counts. A budget fault on a loaded virtual machine is
  not evidence against the flight software; the Windows simulator is the reference.
