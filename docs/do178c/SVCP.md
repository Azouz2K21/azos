# Software Verification Cases and Procedures (SVCP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SVCP | Draft C (`develop`, 2026-12-01) | Demonstration project. Not reviewed by a certification authority. |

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

| Suite | File | Cases (with `@verifies`) | Content |
|---|---|---:|---|
| AZOS kernel | `tests/unit/test_azos.c` | 24 (24) | configuration check, scheduling, time base, frame overrun and the real-time frame deadline, partitions, ports, health monitor, event log, watchdog, slack, statistics, integrity services; uses a test port with a settable clock and tick age |
| AZOS OS services | `tests/unit/test_azos_os.c` | 33 (33) | kernel 1.1.0: project types and byte order; module schedules (configuration checks, change at a major frame, warm starts, status); memory regions, MPU switching, buffer checks in the port services and memory faults; stacks; partition time; identification; the fault log (record fields from `AZOS_FAULT`, CRC-16, encoding, logging only on activation, clearing and authority, overflow, full active table, catalogue and unknown codes, health-monitor routing, NVM copy across a restart, damaged records and header, write failures, flush and erase); CBIT, each test shown to detect an injected fault (stuck RAM bit, changed code byte, changed configuration table, forced processor-check failure, stalled and fast reference clock, late watchdog, stack over budget, damaged guard words, a trap); and the host port services, including its clocks (a wait costs no processor time, busy work counts in full, the processor time does not run faster than real time, the execution clock reads the processor time at each release start and otherwise once per 100 us) and the kernel on the host port (a 20 ms wait is no budget overrun, 3 ms of processor time is and measures within AZOS_PORT_HOST_EXEC_ERR_US of 3 ms, a 60 ms wait in real time misses the frame deadline). Uses a test port with every optional service and fault injection |
| Avionics buses | `tests/unit/test_buses.c` | 12 (12) | bus drivers of `hal/drivers`: CRCs against their standard check values, ARINC 429, CAN 2.0B and ARINC 825, end-to-end protection, HDLC framing, SPI and I2C device frames; the argument checks of the SITL HAL bus operations |
| Flight control software | `tests/unit/test_fcs.c` | 21 (21) | utilities, voting, and back-to-back runs of the three control-law implementations in every law, on the ground, with rigging, limits and transitions |
| FCS fault record | `tests/unit/test_fcs_faults.c` | 6 (6) | the 8-field AZOS record of an FCS detection, the logging policy, one-shot events, a full fault table, the legacy wrapper, a real detection point in closed loop and each drive-train detection from its own call site |
| Flight management | `tests/unit/test_fms.c` | 22 (22) | route CRC and validation, cross-lane agreement, leg geometry, L1 guidance, turn planning, approach profiles, leg sequencing, stabilised-approach gates, OEI and navigation monitoring, the minimum safe altitude of a leg (route check, vertical path, monitor), the climb speed, the fuel at the destination |
| Geodesy | `tests/unit/test_geo.c` | 9 (9) | the flight software's WGS-84 position codes, local frames and great-circle legs against a double-precision reference, the map of velocities, frames aligned with the route's, the vote of positions and the navigation anchor that follows the aircraft ([long-range-navigation.md](../design/long-range-navigation.md)) |
| Tactile cues | `tests/unit/test_cue.c` | 8 (8) | the cues of the active inceptors and the HAL cue output |
| Flight safety | `tests/unit/test_safety.c` | 14 (14) | forward-flight mode on airspeed with its ground-speed floor and its fall-back without air data, the speeds of the turn coordination, the vortex-ring cue and the low-speed speed range, the fault and the crew alert; the sideslip from the side-force balance, the wind across the heading, the sideslip term of the yaw law and the track hold of NAV; the heave law of the three lanes coming off the collective limit; the tail rotor drive monitor (speed and yaw evidence, persistence, no evidence from a gust or a pedal step), its vote, latch and reset, the speed band, the idle command and the landing requests; the yaw loop off and no pedal feedforward in autorotation in the three lanes |
| Actuators | `tests/unit/test_act.c` | 11 (7) | the actuator-bus protocol, channel records over the CCDL, status acceptance, force-fight equalisation and disengagement; 4 cases check the simulated MCE channels |
| Electrical power | `tests/unit/test_elec.c` | 13 (13) | the flight software's lane supply management (ride-through, shutdown, lanes away, rejoin limit) and electrical monitoring (every monitor with its persistence, endurance, alerts, telemetry) and the HAL electrical data; 7 cases check the simulator's electrical model, among them the feed table under every single failure and every pair |
| Backup control unit | `tests/unit/test_bcu.c` | 11 (11) | the unit's link frames (every single bit error refused), law and mixing in integers against their real values, sensor checks, what it hears from the MCE, automatic engagement, guarded switch and its two-pole monitor, reset on the ground, trim, fault records, and that its source includes nothing outside the unit ([backup-fcs.md](../design/backup-fcs.md)) |
| Lane monitor | `tests/unit/test_mon.c` | 13 (13) | the monitor beside each lane, in integers: link frames (every bit error refused), law and unmixing, self-test and clock, sensor and read-back checks, arming and masks, the band (trip time, up/down counter, hysteresis, trim, rate and stick widening, the widening falling at its limit, rate check), relay test and reset, fail passive, fault records, the frame and the source rules |
| Drive train and fuel | `tests/unit/test_drivetrain.c` | 17 (6) | the flight software's drive-train, oil and fuel monitoring; 11 cases check the simulator's drive-train model |
| Input conditioning and sensor models | `tests/unit/test_noise.c` | 20 (15) | the flight software's input conditioning; 4 cases check the simulated sensors against their datasheet figures (Allan deviation, power spectral density, random walk, Johnson-Nyquist noise) |
| Databases | `tests/unit/test_params.c` | 4 (4) | every compiled parameter value and fault code against the databases; the fault names of the maintenance port and the bus monitor as generated |
| Simulator and test equipment | `tests/unit/test_app.c`, `test_advice.c`, `test_bit.c`, `test_cigi.c`, `test_gtiles.c`, `test_pad.c`, `test_terrain.c` | 82 (0) | the BIT view of the lanes, the CIGI 3.3 link against golden bytes, the Google 3D Tiles budget, the game controller, the terrain grid and the start location (kept geo origin, else KSEA), the AZOS app host (pages, settings file, monitor choice, the IG and app window command lines, `ui open`, `app set`, `app quit`, the IG process started and stopped, the instance file and `/api/app`, the automatic port), the alert advice table and its choice of the advice to show. Test equipment: no requirement tags |
| Mission planning (simulator) | `tests/unit/test_route_plan.c` | 7 (0) | the simulator's flight planning against terrain made in memory: the corridor of a leg, minimum safe altitudes (300 m, 600 m over mountains), legs below, uncovered corridors, climb-out and descent, performance from the helicopter model, the fuel required, the upload with minima, the terrain built in the background with a stand-in tool ([mission-planning.md](../design/mission-planning.md)) |
| Forward cameras and hidden obstacles | `tests/unit/test_camera.c` | 13 (0) | the simulator's stereo cameras and their software renderer: the lens model, ground, terrain and obstacle outlines against positions worked out by hand, the same point in both pictures, fog, rain, cloud, light, exposure and noise, glare, frame timing, the injected camera failures, the commands and the picture message, the time of a frame; obstacles hidden from the flight computers ([camera.md](../design/camera.md)). Test equipment: no requirement tags |
| Scenarios | `tests/scenarios/test_scenarios.c` | 36 (29) | closed-loop cases that fly the three lanes against the simulator in `sim/`: power-up, engine start, rotor governing, take-off, hover, wind, cruise, HOVER from cruise, lane hardover, halt and power cycle, sensor faults, CCDL babble, engine failures, blow-out and relight, hot and hung starts, autorotation entry, master warning and caution, maintenance, a corrupted health partition, IBIT, the fault log, OS timing faults; 7 cases check the simulator (start anywhere, hot and high, microburst, gusts, tail-rotor drive failure) |
| Actuator scenarios | `tests/scenarios/test_act_scenarios.c` | 11 (11) | every injectable actuator and MCE failure in flight with its detection time, fault code, crew alert and transient; force fight; reconfiguration; actuator BIT |
| BIT scenarios | `tests/scenarios/test_bit_scenarios.c` | 7 (7) | power-up BIT of healthy and failed lanes and its CCDL wait; initiated BIT acceptance, steps, failures and aborts; FCC reset count; master-lamp acknowledgement; a lane restarted in flight taking back the running engines |
| Bus scenarios | `tests/scenarios/test_bus_faults.c` | 5 (5) | every signal carried as wire frames by the bus models; injected bus faults reported by the lane's HAL |
| Cue scenarios | `tests/scenarios/test_cue_scenarios.c` | 4 (4) | the cues in closed loop, through to the controller feedback |
| Flight-safety scenarios | `tests/scenarios/test_safety_scn.c` | 12 (12) | 20 m/s head and tail winds: hover, acceleration, slow forward flight, turn and HOVER with the forward-flight law on airspeed; air data lost in a head wind; a 10 m/s cross wind in autopilot cruise (steady, a wind step, gusts) and on a mission leg: sideslip, crab angle, cross-track error; hot and high with the lever through the soft stop and back, at 30 deg C / 2000 m and at the hover ceiling; a tail rotor drive failure in cruise (detection time, flight on the fin, AUTO LAND), in a 3 m and a 30 m hover, in the climb-out and during a mission, with limits on yaw rate, attitude, sideslip and the touchdown; no detection in a storm, pedal steps, engine failures or with a slow tail servo; the automatic autorotative landing after a failure of both engines |
| Electrical scenarios | `tests/scenarios/test_elec_scenarios.c` | 11 (11) | every electrical failure in flight (generator, a short on each bus, battery only to the end, power interrupts with the restart and re-engagement of a lane, the worst combination, the rejoin limit, a low supply) with the lanes kept and lost, the alerts and the transient ([electrical-power.md](../design/electrical-power.md)) |
| Backup scenarios | `tests/scenarios/test_backup_scenarios.c` | 16 (16) | an error common to the three lanes in the hover, the cruise and on the approach (all halt; all send the same frozen or runaway command): engagement time and transient, then a landing by a scripted pilot on the inceptors alone; no lane engaged with lanes alive; failures of the unit and no take-over from healthy lanes; the guarded switch and the reset on the ground; power interrupts; how it flies with a slower pilot, in rough air, without damping |
| Handling | `tests/scenarios/test_handling_scn.c` | 8 (1) | step responses and settling of the translational rate in the hover, bank, speed, yaw and heave; engine and tail rotor drive failures and the go-around, reported against loose bounds and compared before and after the envelope of the normal law ([control-law-design.md](../design/control-law-design.md) section 3.11) |
| Drive-train scenarios | `tests/scenarios/test_drivetrain_scn.c` | 10 (10) | each drive-train, oil and fuel failure: detection time, crew alert, fault code, consequence |
| Missions | `tests/scenarios/test_missions.c` | 16 (16) | complete routes flown by the flight management, with wind, an unstable approach, an engine failure, a pilot override and bad uploads; far from the route's reference point; a route across a ridge refused below its minimum safe altitude and flown at it, the BELOW MSA caution, the climb at the climb speed, the DEST FUEL LOW caution |
| Long flights | `tests/scenarios/test_long_flights.c` | 1 (1) | 250 km over a mountain from the automatic take-off to the landing, the route planned safe with a step climb (time, fuel, track error, terrain clearance, landing accuracy, position error of every lane); on demand (`AZOS_LONG=1`): Los Angeles to San Francisco, 542 km over the real terrain |
| Radar altimeter scenarios | `tests/scenarios/test_radalt_scn.c` | 3 (3) | climb through the radar's range to 1000 m, cruise and descend with nothing raised and the radar height used again below 400 m; a failure above the range still found; no computed data low down a failure; a high reading voted out (HLR-FCS-136) |
| Noise scenarios | `tests/scenarios/test_noise_scn.c` | 10 (10) | long flights at nominal and high noise without a false alarm, and raw-sensor faults detected in time ([noise-models.md](../design/noise-models.md)) |

In all 591 cases (411 unit, 180 scenario, as the two test programs count them); 442 name the
requirements they verify. The other 149 check the simulator and the test equipment, which the
scenario results depend on.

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
`make scenarios-long` runs the `long` group, which the default suite leaves out: the whole flight
from Los Angeles to San Francisco over the real terrain (`AZOS_LONG=1`; 15 to 30 minutes; it
needs the route's terrain grids in `AZOS_TERRAIN`, see `tests/scenarios/test_long_flights.c`).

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
procedure has not yet been run for a baseline. Where gcovr is not installed, `gcov -b -n -o
build/obj/<dir> <file>.c` for each airborne source gives its lines executed and branches taken
at least once, and the totals are their sums (section 4).

### 2.5 Design documentation (no verification credit)

```sh
doxygen Doxyfile             # HTML in docs/doxygen/
```

### 2.6 Reviews

Reviews use the checklists of SVP.md section 2. The record of a review is a Markdown file in
`docs/do178c/records/` (made with the first record) naming the items and their commit, the reviewer, the
findings and their closure, or the review comments of the pull request that carried the change.

## 3 Results

| Result | Where |
|---|---|
| Build and test logs | GitHub Actions log of the commit (Ubuntu and Windows); local runs in `build/test-log.txt` |
| Trace check | console output of `make trace`; `docs/do178c/trace-matrix.md` and `SDD-LLR.md` at the commit |
| Coverage | `coverage/` (archived with the baseline) |
| Reviews and analyses | `docs/do178c/records/` or the pull request |

## 4 Results observed for this revision

`develop` with the changes of this revision (commit d06b86d), on 2026-12-01, on Windows 11
with gcc 11.2.0, GNU Make 4.3 and Python 3.9.6, and on Ubuntu 24.04 (WSL) with gcc 13.3.0 and
Python 3.12.3 from a clean `git archive` of that commit:

- Build of `all` with the airborne warning set: no warnings, on both hosts.
- Unit tests: 204 cases, 0 failed. Scenario tests: 84 cases, 0 failed (in parallel with
  `tools/run_scenarios.py` on Windows; in one process by `make coverage` on Ubuntu).
- Trace check: passed; 238 HLRs, 988 LLRs; every LLR traces to an HLR and every HLR has an LLR;
  740 of 988 LLRs (74.9 %) and 235 of 238 HLRs (directly or through an LLR) are named by a
  test. Not named: 248 LLRs (237 flight software, 7 HAL, 3 kernel, 1 port) and HLR-FCS-023,
  038 and 057.
- Coding rules: `tools/check_rules.py --check` 0 findings; `gen_params.py --check` and
  `gen_faults.py --check` in step (3070 parameters, 997 assumed, 33 unused; 314 fault codes);
  `gen_glossary.py --check` up to date.
- `make coverage` on Ubuntu, unit and scenario tests together, summed from gcov (gcovr not
  installed), over 45 airborne source files: statements 97.4 % (9273 of 9524), branches 86.7 %
  (5838 of 6735). By area: flight software 96.9 % of statements and 86.5 % of branches, HAL
  97.3 % and 86.2 %, kernel 98.7 % and 87.6 %, port 100.0 % and 88.8 %. Lowest: `fcs_maint.c`
  88.7 % of statements (386 of 435), `fcs_bit.c` 91.6 %, `fcs_guidance.c` 93.1 %. MC/DC is not
  measured. No credit is taken: the tools are not qualified, the scenario tests exercise code
  beyond the requirements they name, and the gaps have not been analysed. The run took 37 min
  27 s.
- The long noise flights of [noise-models.md](../design/noise-models.md) section 6 were run
  again: no false alarm in 2.9 lane-hours.
- Reviews: not done.

After the review of the data sources ([assumed-data.md](../design/assumed-data.md)), on
2026-12-01: one simulator value changed (`HELI_A_TR`, 0.8 to 0.785 m², the Fenestron of the
EC135 type-certificate data sheet) and 33 parameters used nowhere removed; no executable airborne
code changed. Build with no warnings on both hosts; 204 unit and 84 scenario cases, 0 failed, on
Windows; `gen_params.py --check` in step with 3037 parameters, 706 assumed, none unused;
`gen_faults.py --check` in step with 314 fault codes, 88 assumed. Coverage was not measured again.

Kernel 1.1.0 on its branch `feature/os-features`, on 2026-12-01 (before its merge, pull request
#29): 69 unit and 33 scenario cases passed; 112 HLRs, 502 LLRs; the ground station OS tab was
checked against `azos_sitl` in headless Microsoft Edge (all three lanes running, then an
injected trap and processor-check failure shown in the NVM fault log after the lane resets).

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
