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
| Windows | `QueryThreadCycleTime` | one cycle of the time-stamp counter | Cycles of the time-stamp counter (TSC) while the thread runs, divided by the TSC's rate. The rate is measured once, at port initialisation: the TSC cycles between two readings of the TSC and the performance counter 10 ms apart (`AZOS_PORT_HOST_CAL_US`), each TSC reading taken between two performance-counter readings at most 1 µs apart (`host_tsc_reading`, `host_cycles_per_ms`, LLR-PORT-HOST-709, -702). The TSC runs in real time whether the thread runs or not, so a preemption during the measurement does not bias it; the rate is known to within 0.02 %. Measured here: 3 800 000 cycles per ms (3.8 GHz). |
| Linux, other POSIX | `clock_gettime(CLOCK_THREAD_CPUTIME_ID)` | 1 ns | Kernel accounting, no conversion. The kernel counts it in its scheduler clock, the raw time-stamp counter, so the port's real time on Linux is `CLOCK_MONOTONIC_RAW`, not `CLOCK_MONOTONIC` (LLR-PORT-HOST-701; section 6, the time synchronisation of WSL 2). |

`GetThreadTimes` was not used: it advances only at the scheduler's clock interrupt (15.6 ms by
default), coarser than any budget. Microsoft documents that the cycle count should not be
converted to time; the conversion here relies on an invariant time-stamp counter, which every
x86-64 processor since about 2008 has (the port does not build for other Windows processors). The
unit test `host port: processor time and real time` checks the conversion on every run: 2 ms
spins on the real-time clock must show at least 90 % of it as processor time, and a 20 ms busy
loop must not show more processor time than real time (+0.1 %).

**The rate was measured wrongly before.** Before December 2026 the rate was the thread's own
cycles while it spun on the performance counter for 2 ms, the largest of five spins. On a loaded
host the scheduler takes part of every spin (a preemption, or another thread for a few tens of
microseconds), so even the largest of five was low: in 20 processes started under 8 busy
programs the kept rate was 77 % to 99.9 % of the TSC's, and 18 of them were more than 1 % low. A
low rate makes the processor time run faster than real time. `azos_port_host_burn(3000)` then
stopped after less than 3 ms of real work, and the execution clock, which never counts more
than the real time of a stretch, measured that real time: 2830 µs for a 3 ms burn, 2587 µs in
the scenario `OS timing faults`, 2560 µs with a 77 % rate. The same error made every release
look up to 30 % longer than it was, in the direction of false budget overruns.

What processor time still counts: the thread's own work, its system calls and page faults, and
the slowdown when another program shares the core (SMT), the caches or the memory bus. These
make a release longer, but by tens of percent, not by the 30 to 50 times of a lost quantum.

**Reading it less often.** A processor-time reading is a system call: 0.30 µs on Windows here,
against 0.024 µs for the performance counter (10^6 reads each). The kernel reads the execution
clock about nine times per tick (each release twice, slack, CBIT and NVM steps, the tick's
start and end), and with every reading a processor-time reading the scenario suite took 146 s
instead of 107 s. So the port's execution clock (`host_exec_time`, LLR-PORT-HOST-708) reads the
processor time at the start of every release, and otherwise only when 100 µs of real time
(`AZOS_PORT_HOST_CPU_READ_US`) have passed since the last reading; it counts shorter stretches in
real time:

- A stretch counted in real time is shorter than 100 µs, so a preemption hidden in it adds less
  than 100 µs to a release, below the smallest budget (250 µs). A scheduler preemption lasts
  milliseconds and always ends up in a stretch counted in processor time.
- A stretch counted in processor time gets the processor time used since the last reading less
  the real time already counted since then (never below 0 or above the stretch's real time).
  It is short by the time the thread did not run in those earlier stretches, less than 100 µs.
- That shortfall must not land in a release, where it would hide part of an overrun, so the
  start of every release reads the processor time. The port knows a release starts because the
  kernel paints the stack just before it reads the start time (LLR-AZOS-STK-001); the stack
  paint marks it (LLR-PORT-HOST-710). The shortfall of the stretches before the release is then
  taken off the kernel's own time between releases.
- In the tests one lane's tick takes 20 to 50 µs, so the processor time is read about 1.25
  times per lane and tick, almost all of them at release starts (1.2 releases per tick), instead
  of 8.4 times (counted over the scenario `take-off and hover hold`, 360 000 lane ticks: 3 024 000
  readings of the execution clock, 445 713 processor-time reads; 146 291 before the release-start
  reads). The suite's run time did not change measurably.

**Error bound.** A release is measured in one of two ways:

| Release | Measured | Error against its processor time |
|---|---|---|
| Lasts `AZOS_PORT_HOST_CPU_READ_US` (100 µs) of real time or more | Processor time from its start (read) to its end (read), limited to the real time between them | Short or long by less than 1 µs (whole-microsecond readings) plus the rate error over the release: Windows 0.02 % (`AZOS_PORT_HOST_CAL_US`); POSIX none beyond the conversions (real time is `CLOCK_MONOTONIC_RAW`, the same counter), 0.05 % allowed |
| Shorter | Its real time | Never short (less 1 µs); long by the preemptions inside it, and then still below 100 µs |

So a release of up to 10 ms of processor time is never measured more than 6 µs short, and
`AZOS_PORT_HOST_EXEC_ERR_US` (10 µs) is the bound the tests use: an injected 3 ms burn must
measure at least 2990 µs, in the unit tests and in the scenario `OS timing faults`. Before this
bound the tests allowed 100 µs (2900 µs), the shortfall the clock had when a release did not
start with a processor-time reading. Measured under load in section 6.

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

**An injected 3 ms burn under load** (December 2026, the change of section 3: rate of the
time-stamp counter, processor time read at each release start). The unit tests' host-port
cases and the scenario `OS timing faults` ran 50 times each, the build before the change and
the build after it alternately, while 8 busy loops (and the other work of the PC: test suites,
the simulator) loaded the 16 logical processors:

| Windows, gcc 11, 50 runs each | Before | After |
|---|---|---|
| Unit `host port: execution clock`, 3 ms busy: lowest / 5 % / median | 2523 / 2965 / 3000 µs | 3000 / 3000 / 3001 µs |
| Unit `host port: budget ...`, budget fault detail: lowest / 5 % / median | 2034 / 2915 / 3000 µs | 3001 / 3001 / 3002 µs |
| Scenario `OS timing faults`, lane A `input` (3 ms plus its own work): lowest / median | 2567 / 3030 µs | 3022 / 3031 µs |
| Runs with a failed case | 13: in 4 the clock (a 3 ms burn measured below 2900 µs in the two unit cases and the scenario, and once a 20 ms burn with more processor time than real time); in 10 a 20 ms wait that the loaded host made miss the 50 ms deadline (see below) | 0 |

| WSL 2, gcc 13, 50 runs each (8 busy loops in WSL) | Before | After |
|---|---|---|
| Unit `host port: execution clock`, 3 ms busy: lowest / 5 % / median | 2972 / 2999 / 3000 µs | 3001 / 3001 / 3002 µs |
| Unit `host port: budget ...`, budget fault detail: lowest / 5 % / median | 2999 / 2999 / 3000 µs | 3001 / 3002 / 3003 µs |
| Scenario `OS timing faults`, lane A `input`: lowest / median; counted more than 3.5 ms | 3022 / 3027 µs; 6 runs, up to 13 566 µs | 3025 / 3028 µs; 6 runs, up to 14 163 µs |
| Runs with a failed case | 0 | 1: lane C's `input`, not injected, counted 10 903 µs |

In WSL the thread's processor time is precise, so the old Windows rate error never applied
there; it was the transfer of up to 100 µs into the release (section 3) that put the lowest
before-value at 2972 µs. What remains in WSL is counting too much, not too little: the time the
host takes the virtual processor away counts as the thread's processor time (section 7). It hit
6 of 50 injected 3 ms releases on lane A with each build (7 to 11 ms added) and, once in 100
releases of 20 µs, lane C's `input` at the injection, which the scenario then checked to be
below 2990 µs (the build before checked below 2900 µs, which that release fails as well). The
port cannot see that time; the Windows build is the reference. The scenario now checks that
lanes B and C were not injected without depending on it: the command sets lane A's injection
only (exact), and lanes B and C must read less than the burn at the release that took it, the
burn being injected again, up to 4 times, while steal time makes one of them read more. A burn
charged to the wrong lane would read more every time; steal time (1 release in 100) four times
running, on either lane, is less than one run in a million. The stalls are checked below half
the 60 ms stall instead of below 3 ms, since steal time can add up to about 15 ms to the 20 µs
release.

The 20 ms wait in real time of `host port: budget ...` missed the 50 ms deadline whenever the
host held the test's thread for more than 30 ms after its sleep. That is a correct detection
(the kernel compares real time), so the test now allows a missed deadline only in a tick that
really ended more than 50 ms after its release, measured by the test itself.

The waits of the same test are charged what the thread's processor time shows. On a quiet host
that is 10 to 100 µs; in WSL 2 with the PC loaded (the scenario suite on Windows, busy loops in
WSL) it reached 398 µs for the 20 ms wait and 1020 µs for the 60 ms wait, above the 300 µs budget
of process a, and the test failed on its "no budget overrun" checks (December 2026). The port
was right: the release was charged its processor time to within 3 µs (1020 µs against 1017 µs
measured around the sleep inside the process, 1095 µs over the whole tick). The time is the
host's: WSL 2 counts the time the host takes the virtual processor away as the thread's
(section 7); a 3 ms burn read up to 14 253 µs in the same runs. The test now measures the
thread's processor time around every tick itself and checks for each release that its
execution time is no more than that, plus `AZOS_PORT_HOST_EXEC_ERR_US`, and that a budget
overrun is raised exactly when the execution time is above the budget. A wait counted in real
time would fail the first check by close to 20 or 60 ms under any load seen; on a quiet host the waits
still give no overrun, and the 3 ms burn must still be one overrun of at least 2990 µs.
`host port: execution clock` checks its 20 ms wait the same way, against the processor time
used meanwhile, instead of below 5 ms. Both cases then ran 40 times in WSL 2 under 32 busy loops
and the scenario suite on Windows: no failure; one wait was charged 621 µs and correctly raised
an overrun.

**Processor time faster than real time in WSL 2.** After that change the host-port cases still
failed now and then in WSL 2, right after a build: a 20 ms burn showed more processor time than
real time (+0.1 % allowed), and an injected 3 ms burn was measured below 2990 µs, in
`host port: execution clock` and in the budget fault of `host port: budget ...`. The load harness
(a WSL build, 16 to 24 busy loops in WSL, the scenario suite on Windows; the three cases run 60
times) reproduced it once in 60 runs, and a sampler of the kernel's clock discipline
(`adjtimex`) running beside it showed why: WSL 2 keeps its clock in step with the host by
slewing `CLOCK_MONOTONIC`, normally by about 50 to 110 ppm, but during that run with the tick
set to 9850 instead of 10000, 1.5 % slow; over 50 ms windows `CLOCK_MONOTONIC_RAW` ran up to
1.52 % ahead of it. The thread's processor time is counted in the kernel's scheduler clock, the
raw time-stamp counter, which is never slewed. So the port's real time, then `CLOCK_MONOTONIC`,
ran slower than the processor time, and the execution clock, which never counts more than the
real time of a stretch, cut the 3 ms burn to its slewed real time. The port was wrong there: it
compared two clocks of different rates. Its real time on Linux is now `CLOCK_MONOTONIC_RAW`
(LLR-PORT-HOST-701; `CLOCK_MONOTONIC` where a POSIX host has no raw clock), the same counter
as the processor time; the Windows performance counter is not slewed. The simulator's real-time
loop (`sim/sitl_main.c`) keeps `CLOCK_MONOTONIC`: it paces the simulation against the host's
clock, and a slew of 1.5 % there only stretches the simulation for a moment.

The cases themselves were checked for the same kind of fault. `host port: processor time and
real time` read the burn's processor time after its real time, so a host stall between the two
readings counted in the processor time only; the processor-time readings are now taken inside
the real-time readings. Its 30 ms wait must still use below 5 ms of processor time, now in the
best of up to five waits (a wake-up can be charged the milliseconds the host took; a clock that
counted real time would fail all five). A new check reads `CLOCK_MONOTONIC_RAW` on either side
of the port's real time. The three cases then ran 120 times under the harness: no failure. In one run the first 30 ms wait
was charged 5 ms or more and the second passed (the check before would have failed that run); the
20 ms burn never showed more processor time than real time. No slew as large as 1.5 % came up in
those runs (the largest seen, 0.36 % over 50 ms), so they show the cases hold under load; that
the port is no longer exposed to the slew follows from the clock it reads.

## 7 Limits

- No worst-case execution time analysis: the budgets are measured, not proven
  ([PSAC.md](../do178c/PSAC.md) open issue 3).
- A desktop can hold the simulator's thread for more than 50 ms (a heavily loaded machine, a
  laptop changing power state). That is logged as a missed deadline, correctly: the simulation
  lost real time.
- Processor time on Windows depends on the measured rate of the time-stamp counter. A wrong
  rate scales every execution time; the unit test above catches a rate more than 10 % too high
  (times too short) or 0.1 % too low (times too long, processor time faster than real time).
- The release start is known from the stack paint (section 3). A port without the stack
  services, or a kernel that read a release's start time before painting, would leave the
  shortfall of up to 100 µs in the release; the unit test `host port: execution clock` checks the
  mark.
- On Linux the port's real time is the raw counter (`CLOCK_MONOTONIC_RAW`). Over hours it drifts
  from the synchronised clock by the counter's frequency error (about 100 ppm in WSL 2 here); no
  check of the port depends on that, and the simulator's real-time loop keeps the synchronised
  clock.
- In a virtual machine the thread's processor time includes the time the host takes the virtual
  processor away, unless the guest is told that time (steal time). WSL 2 is not told (the steal
  column of `/proc/stat` stays 0). With the scenario suite running beside it on the same 16
  logical processors, the scenario `OS timing faults` saw 0 to 10 budget overruns of `input` per
  lane in its first 3 s there; the Windows simulator logged none in 10 minutes under that load
  (section 6). The scenario therefore checks the release
  that took the injection, not the overrun counts, and takes a high reading of a lane that was
  not injected only when it repeats (section 6). A budget fault on a loaded virtual machine is
  not evidence against the flight software; the Windows simulator is the reference.
