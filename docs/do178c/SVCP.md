# Software Verification Cases and Procedures (SVCP)

| Document | Revision | Status |
|---|---|---|
| AZOS-SVCP | Draft D (`develop`, 2026-12-02) | Demonstration project. Not reviewed by a certification authority. |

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
| AZOS kernel | `tests/unit/test_azos.c` | <!--n:file_cases:tests/unit/test_azos.c-->24 (24)<!--/n--> | configuration check, scheduling, time base, frame overrun and the real-time frame deadline, partitions, ports, health monitor, event log, watchdog, slack, statistics, integrity services; uses a test port with a settable clock and tick age |
| AZOS OS services | `tests/unit/test_azos_os.c` | <!--n:file_cases:tests/unit/test_azos_os.c-->33 (33)<!--/n--> | kernel 1.1.0: project types and byte order; module schedules (configuration checks, change at a major frame, warm starts, status); memory regions, MPU switching, buffer checks in the port services and memory faults; stacks; partition time; identification; the fault log (record fields from `AZOS_FAULT`, CRC-16, encoding, logging only on activation, clearing and authority, overflow, full active table, catalogue and unknown codes, health-monitor routing, NVM copy across a restart, damaged records and header, write failures, flush and erase); CBIT, each test shown to detect an injected fault (stuck RAM bit, changed code byte, changed configuration table, forced processor-check failure, stalled and fast reference clock, late watchdog, stack over budget, damaged guard words, a trap); and the host port services, including its clocks (a wait costs no processor time, busy work counts in full, the processor time does not run faster than real time, the execution clock reads the processor time at each release start and otherwise once per 100 us) and the kernel on the host port (a 20 ms wait is no budget overrun, 3 ms of processor time is and measures within AZOS_PORT_HOST_EXEC_ERR_US of 3 ms, a 60 ms wait in real time misses the frame deadline). Uses a test port with every optional service and fault injection |
| Avionics buses | `tests/unit/test_buses.c` | <!--n:file_cases:tests/unit/test_buses.c-->14 (14)<!--/n--> | bus drivers of `hal/drivers`: CRCs against their standard check values, ARINC 429, CAN 2.0B and ARINC 825, end-to-end protection, HDLC framing, SPI and I2C device frames, the worst-case load of every bus; the argument checks of the SITL HAL bus operations and the engine switch with both contacts closed |
| Obstacle list | `tests/unit/test_obstacles.c` | <!--n:file_cases:tests/unit/test_obstacles.c-->3 (3)<!--/n--> | the obstacle list sent with the route: serialisation and CRC-32 against the reference, value, count, CRC and length refusals, the SITL HAL's assembly from CAN-B segments ([obstacle-avoidance.md](../design/obstacle-avoidance.md)) |
| Flight control software | `tests/unit/test_fcs.c` | <!--n:file_cases:tests/unit/test_fcs.c-->23 (23)<!--/n--> | utilities, voting, and back-to-back runs of the three control-law implementations in every law, on the ground, with rigging, limits and transitions; the envelope of the normal law (bounded augmentation, trim rate, pitch and roll inside the lane monitor's band); the CCDL layout and checks; the fault log layout |
| FCS fault record | `tests/unit/test_fcs_faults.c` | <!--n:file_cases:tests/unit/test_fcs_faults.c-->8 (8)<!--/n--> | the 8-field AZOS record of an FCS detection, the logging policy, one-shot events, a full fault table, the legacy wrapper, an intermittent fault, a real detection point in closed loop, each drive-train detection from its own call site; the engage relay read-back; the crew alerts' off-delay |
| Flight management | `tests/unit/test_fms.c` | <!--n:file_cases:tests/unit/test_fms.c-->25 (25)<!--/n--> | route CRC and validation, cross-lane agreement, leg geometry, L1 guidance, turn planning, approach profiles, leg sequencing, stabilised-approach gates, OEI and navigation monitoring, the minimum safe altitude of a leg (route check, vertical path, monitor), the climb speed, the fuel at the destination |
| Obstacle path in the flight management | `tests/unit/test_fms_path.c` | <!--n:file_cases:tests/unit/test_fms_path.c-->19 (18)<!--/n--> | the obstacle list taken, refused or agreed between the lanes; the path planned round a wall over several steps and sent page by page; no path before and in flight; joining the path; a new plan after an engine failure or a new list; the proximity monitor (caution, cue, hover); a go-around blocked by an obstacle; no descent before a climb's end; the lanes' path CRC; sensed obstacles in the map after the uploaded ones, a stop short while planning, a full map, the lead-in point in forward flight ([sensed-obstacles.md](../design/sensed-obstacles.md)) |
| Obstacle planner | `tests/unit/test_plan.c` | <!--n:file_cases:tests/unit/test_plan.c-->11 (11)<!--/n--> | the planner of `fcs_plan.c`: margins, clipping and distances; the route unchanged without obstacles; round a wall and a tall block, over a low wall, through a channel or round it; refusals; the final approach direction, into wind, the steep approach; fly-by and fly-over points; bounded work per step with the same path at any budget; a path longer than its capacity |
| Sensed obstacles in the lanes | `tests/unit/test_fcs_vis.c` | <!--n:file_cases:tests/unit/test_fcs_vis.c-->16 (16)<!--/n--> | the vision computer's reports in each lane: link checks, the lane message codec, the vote of the lanes' messages, persistence and plausibility before an obstacle is kept, kept boxes that only grow, a first sighting much nearer than expected, a full set and boxes forgotten behind, VISION FAIL keeping what is kept, OBSTACLE AHEAD, a detection toggling at the thresholds, telemetry, parameters |
| Geodesy | `tests/unit/test_geo.c` | <!--n:file_cases:tests/unit/test_geo.c-->9 (9)<!--/n--> | the flight software's WGS-84 position codes, local frames and great-circle legs against a double-precision reference, the map of velocities, frames aligned with the route's, the vote of positions and of the selected waypoint, the navigation anchor that follows the aircraft, and the simulator 543 km from its origin ([long-range-navigation.md](../design/long-range-navigation.md)) |
| Tactile cues | `tests/unit/test_cue.c` | <!--n:file_cases:tests/unit/test_cue.c-->8 (8)<!--/n--> | the cues of the active inceptors and the HAL cue output |
| Flight safety | `tests/unit/test_safety.c` | <!--n:file_cases:tests/unit/test_safety.c-->18 (18)<!--/n--> | forward-flight mode on airspeed with its ground-speed floor and its fall-back without air data, the speeds of the turn coordination, the vortex-ring cue and the low-speed speed range, the fault and the crew alert; the sideslip from the side-force balance, the wind across the heading, the sideslip term of the yaw law and the track hold of NAV; the heave law of the three lanes coming off the collective limit; the tail rotor drive monitor (speed and yaw evidence, persistence, no evidence from a gust or a pedal step), its vote, latch and reset, the speed band, the idle command and the landing requests; the yaw loop off and no pedal feedforward in autorotation in the three lanes |
| Actuators | `tests/unit/test_act.c` | <!--n:file_cases:tests/unit/test_act.c-->11 (7)<!--/n--> | the actuator-bus protocol, channel records over the CCDL, status acceptance, force-fight equalisation and disengagement; 4 cases check the simulated MCE channels |
| Electrical power | `tests/unit/test_elec.c` | <!--n:file_cases:tests/unit/test_elec.c-->13 (13)<!--/n--> | the flight software's lane supply management (ride-through, shutdown, lanes away, rejoin limit) and electrical monitoring (every monitor with its persistence, endurance, alerts, telemetry) and the HAL electrical data; 7 cases check the simulator's electrical model, among them the feed table under every single failure and every pair |
| Backup control unit | `tests/unit/test_bcu.c` | <!--n:file_cases:tests/unit/test_bcu.c-->14 (14)<!--/n--> | the unit's link frames (every single bit error refused), law and mixing in integers against their real values, sensor checks with confirmation, glitches held, what it hears from the MCE, automatic engagement, guarded switch and its two-pole monitor, debounced discretes, a reset that needs a fresh press, the hand-back, a restart while engaged, reset on the ground, trim, fault records, and that its source includes nothing outside the unit ([backup-fcs.md](../design/backup-fcs.md)) |
| Lane monitor | `tests/unit/test_mon.c` | <!--n:file_cases:tests/unit/test_mon.c-->14 (14)<!--/n--> | the monitor beside each lane, in integers: link frames (every bit error refused), law and unmixing, self-test and clock, sensor and read-back checks, arming and masks, the band (trip time, up/down counter, hysteresis, trim, rate and stick widening, the widening falling at its limit, rate check), relay test, reset on the ground (held, stuck, fresh press), fail passive, fault records, the frame and the source rules ([lane-monitor.md](../design/lane-monitor.md)) |
| Engine control units | `tests/unit/test_ecu.c` | <!--n:file_cases:tests/unit/test_ecu.c-->13 (13)<!--/n--> | one channel of an engine control unit and the pair of a unit on a rig: engine bus frames against the lanes' encoder, link frames (every bit error refused), self-test, switch debounce, supervision by the lanes and governing alone, start and aborts, governing and limits, change-over without a fuel step, OEI, fault records; the pre-flight reversion test: ground idle only, pass, each abort with the coil current back in the same frame, each failure; no source shared with the lanes |
| Vision computer | `tests/unit/test_vision.c` | <!--n:file_cases:tests/unit/test_vision.c-->18 (18)<!--/n--> | the vision computer of `apps/vision`: the report's layout, CRC and refusals of every bit error; position codes; lens model and rectification; stereo disparity against the rendered truth; the aperture problem; ground removal; a block approached (place, size, identity, time); the map window; floating sightings; identities; frozen and flat pictures; the alignment check; the navigation source and its time; the camera checks; the report; the fault catalogue ([vision.md](../design/vision.md)) |
| Drive train and fuel | `tests/unit/test_drivetrain.c` | <!--n:file_cases:tests/unit/test_drivetrain.c-->18 (6)<!--/n--> | the flight software's drive-train, oil and fuel monitoring; 11 cases check the simulator's drive-train model |
| Input conditioning and sensor models | `tests/unit/test_noise.c` | <!--n:file_cases:tests/unit/test_noise.c-->21 (16)<!--/n--> | the flight software's input conditioning; 5 cases check the simulated sensors against their datasheet figures (Allan deviation, power spectral density, random walk, Johnson-Nyquist noise) and the World Magnetic Model WMM2025 against NOAA's test values |
| Databases | `tests/unit/test_params.c` | <!--n:file_cases:tests/unit/test_params.c-->4 (4)<!--/n--> | every compiled parameter value and fault code against the databases; the fault names of the maintenance port and the bus monitor as generated |
| Alert advice and pilot notes (test equipment) | `tests/unit/test_advice.c` | <!--n:file_cases:tests/unit/test_advice.c-->13 (0)<!--/n--> | the advice table (one entry per CAS message, sizes), the choice of the advice to show (a consequence waits for its cause, the newest unacknowledged warning, else caution), the cause named from the injected failure or the fault record, the state notes of the engines, the autopilot and refused buttons, the crash record, `ap next` and `ap hold` ([alert-advice.md](../design/alert-advice.md)) |
| AZOS app host (test equipment) | `tests/unit/test_app.c` | <!--n:file_cases:tests/unit/test_app.c-->10 (0)<!--/n--> | pages and worlds, the settings file, monitor numbers and choice, the IG and app window command lines, `ui open`, `ui help`, `ui advice`, `app set`, `app quit`, the IG process started and stopped, the instance file and `/api/app`, the automatic port |
| Aural alerts (test equipment) | `tests/unit/test_aural.c` | <!--n:file_cases:tests/unit/test_aural.c-->4 (0)<!--/n--> | a warning repeats until acknowledged, cautions once and spaced, the clip names from the alert texts; the controller's virtual R1 tap and look, the menu and the lever to the detent |
| BIT view (test equipment) | `tests/unit/test_bit.c` | <!--n:file_cases:tests/unit/test_bit.c-->4 (0)<!--/n--> | the BIT view of the lanes: power-up and initiated BIT runs, FCS fault activations, MCE BIT bits, status and catalogue messages |
| Forward cameras and hidden obstacles (test equipment) | `tests/unit/test_camera.c` | <!--n:file_cases:tests/unit/test_camera.c-->13 (0)<!--/n--> | the simulator's stereo cameras and their software renderer: the lens model, ground, terrain and obstacle outlines against positions worked out by hand, the same point in both pictures, fog, rain, cloud, light, exposure and noise, glare, frame timing, the injected camera failures, the commands and the picture message, the time of a frame; obstacles hidden from the flight computers ([camera.md](../design/camera.md)) |
| Image generator link (test equipment) | `tests/unit/test_cigi.c` | <!--n:file_cases:tests/unit/test_cigi.c-->30 (0)<!--/n--> | CIGI 3.3 packets against the ICD's golden bytes, malformed messages, geodesy against `geo.js`, the IG host's frames, port, cockpit look, Start of Frame and HOT answers, IG state, menu, views, aural and ground, commands, lights, weather and date, the origin, the solid-scenery packets ([cigi-ig.md](../icd/cigi-ig.md)) |
| Google 3D Tiles budget (test equipment) | `tests/unit/test_gtiles.c` | <!--n:file_cases:tests/unit/test_gtiles.c-->6 (0)<!--/n--> | UTC day and month, the usage file and its first format, 62 days and 24 months kept, the caps from `local_config.json`, the endpoint ([google-tiles-budget.md](../design/google-tiles-budget.md)) |
| Game controller (test equipment) | `tests/unit/test_pad.c` | <!--n:file_cases:tests/unit/test_pad.c-->14 (0)<!--/n--> | dead zones, axes, take-over, fine stick and lever, buttons and actions, R1 tap and look, the IG menu, the lever's detent and soft stop, rumble, patterns, cues, DualSense trigger and LED encoding, the settings file, the backend without SDL3, and the mapping equal to the ground station's ([controller.md](../controller.md)) |
| Mission planning (test equipment) | `tests/unit/test_route_plan.c` | <!--n:file_cases:tests/unit/test_route_plan.c-->7 (0)<!--/n--> | the simulator's flight planning against terrain made in memory: the corridor of a leg, minimum safe altitudes (300 m, 600 m over mountains), legs below, uncovered corridors, climb-out and descent, performance from the helicopter model, the fuel required, the upload with minima, the terrain built in the background with a stand-in tool ([mission-planning.md](../design/mission-planning.md)) |
| Obstacles in the simulator (test equipment) | `tests/unit/test_sim_obstacles.c` | <!--n:file_cases:tests/unit/test_sim_obstacles.c-->6 (0)<!--/n--> | the `obs` commands, the collision model (the clearance of each part, worked out by hand), the collision event and crash, the upload with the route, saved sets, the scenario lines `obs` and `check` ([obstacles.md](../design/obstacles.md)) |
| Terrain and start location (test equipment) | `tests/unit/test_terrain.c` | <!--n:file_cases:tests/unit/test_terrain.c-->9 (0)<!--/n--> | flat ground without a grid, bilinear heights and slopes, the image generator's ground correction, grid files and their search, several grids for one origin, a route against the grids, the kept start location (else KSEA) and the start spot at an airport's runway end or helipad, never its reference point |
| Scenarios | `tests/scenarios/test_scenarios.c` | <!--n:file_cases:tests/scenarios/test_scenarios.c-->37 (30)<!--/n--> | closed-loop cases that fly the three lanes against the simulator in `sim/`: power-up, engine start, rotor governing, take-off, hover, wind, cruise, HOVER from cruise, lane hardover, halt and power cycle, sensor faults, CCDL babble, engine failures, blow-out and relight, hot and hung starts, the engine switch through its contacts, autorotation entry, master warning and caution, maintenance, a corrupted health partition, IBIT, the fault log, OS timing faults; 7 cases check the simulator (start anywhere, the scenario library, timed and random commands, hot and high, microburst, gusts, real terrain) |
| Actuator scenarios | `tests/scenarios/test_act_scenarios.c` | <!--n:file_cases:tests/scenarios/test_act_scenarios.c-->11 (11)<!--/n--> | every injectable actuator and MCE failure in flight with its detection time, fault code, crew alert and transient; force fight; reconfiguration; actuator BIT |
| BIT scenarios | `tests/scenarios/test_bit_scenarios.c` | <!--n:file_cases:tests/scenarios/test_bit_scenarios.c-->7 (7)<!--/n--> | power-up BIT of healthy and failed lanes and its CCDL wait; initiated BIT acceptance, steps, failures and aborts; FCC reset count; master-lamp acknowledgement; a lane restarted in flight taking back the running engines |
| Bus scenarios | `tests/scenarios/test_bus_faults.c` | <!--n:file_cases:tests/scenarios/test_bus_faults.c-->5 (5)<!--/n--> | every signal carried as wire frames by the bus models; injected bus faults reported by the lane's HAL |
| Cue scenarios | `tests/scenarios/test_cue_scenarios.c` | <!--n:file_cases:tests/scenarios/test_cue_scenarios.c-->4 (4)<!--/n--> | the cues in closed loop, through to the controller feedback |
| Flight-safety scenarios | `tests/scenarios/test_safety_scn.c` | <!--n:file_cases:tests/scenarios/test_safety_scn.c-->14 (14)<!--/n--> | 20 m/s head and tail winds: hover, acceleration, slow forward flight, turn and HOVER with the forward-flight law on airspeed; air data lost in a head wind; a 10 m/s cross wind in autopilot cruise (steady, a wind step, gusts) and on a mission leg: sideslip, crab angle, cross-track error; hot and high with the lever through the soft stop and back, at 30 deg C / 2000 m and at the hover ceiling; a tail rotor drive failure in cruise (detection time, flight on the fin, AUTO LAND), in a 3 m and a 30 m hover, in the climb-out and during a mission, with limits on yaw rate, attitude, sideslip and the touchdown; no detection in a storm, pedal steps, engine failures or with a slow tail servo; the automatic autorotative landing after a failure of both engines |
| Electrical scenarios | `tests/scenarios/test_elec_scenarios.c` | <!--n:file_cases:tests/scenarios/test_elec_scenarios.c-->11 (11)<!--/n--> | every electrical failure in flight (generator, a short on each bus, battery only to the end, power interrupts with the restart and re-engagement of a lane, the worst combination, the rejoin limit, a low supply) with the lanes kept and lost, the alerts and the transient ([electrical-power.md](../design/electrical-power.md)) |
| Backup scenarios | `tests/scenarios/test_backup_scenarios.c` | <!--n:file_cases:tests/scenarios/test_backup_scenarios.c-->19 (19)<!--/n--> | an error common to the three lanes in the hover, the cruise and on the approach (all halt; all send the same frozen or runaway command): engagement time and transient, then a landing by a scripted pilot on the inceptors alone; the lane monitors: a common runaway from 0.05 to 2 per second cut off, a drift inside the band and a frozen command, a trip latched to MON RESET on the ground, their own failures (MON FAIL) and a welded relay, one lane hard over; no lane engaged with lanes alive; failures of the unit and no take-over from healthy lanes; the guarded switch and the reset on the ground; power interrupts; how it flies with a slower pilot, in rough air, without damping; the landings with the engine control units governing alone and with both units lost as well (reversion governors); ENG n ECU folded into BACKUP FCS |
| Engine control unit scenarios | `tests/scenarios/test_ecu_scenarios.c` | <!--n:file_cases:tests/scenarios/test_ecu_scenarios.c-->9 (9)<!--/n--> | the units beside the lanes' own engine law (shadow) and in control: collective pull, three lanes halted, change-over and loss of both channels, status on the engine bus; rotor speed with the lanes and with the units through a ground start, an engine failure in the cruise and a blow-out with relight in the hover and at 10 m; the pre-flight reversion test (lamp without caution, N1 dip, abort, the untested advisory), its three failures; the alerts with the lanes alive and with the lanes silent (engine annunciator), the reversion at FLY and with the switch at IDLE |
| Handling | `tests/scenarios/test_handling_scn.c` | <!--n:file_cases:tests/scenarios/test_handling_scn.c-->8 (1)<!--/n--> | step responses and settling of the translational rate in the hover, bank, speed, yaw and heave; engine and tail rotor drive failures and the go-around, reported against loose bounds and compared before and after the envelope of the normal law ([control-law-design.md](../design/control-law-design.md) section 3.11) |
| Drive-train scenarios | `tests/scenarios/test_drivetrain_scn.c` | <!--n:file_cases:tests/scenarios/test_drivetrain_scn.c-->13 (13)<!--/n--> | each drive-train, oil and fuel failure: detection time, crew alert, fault code, consequence |
| Missions | `tests/scenarios/test_missions.c` | <!--n:file_cases:tests/scenarios/test_missions.c-->17 (17)<!--/n--> | complete routes flown by the flight management, with wind, an unstable approach, an engine failure, a pilot override and bad uploads; the obstacle list uplinked with the route; far from the route's reference point; a route across a ridge refused below its minimum safe altitude and flown at it, the BELOW MSA caution, the climb at the climb speed, the DEST FUEL LOW caution; why the FMS did not engage; the height above ground at an elevated field; the autopilot cruise's sideslip |
| Long flights | `tests/scenarios/test_long_flights.c` | 1 (1), and 1 (1) on demand | 250 km over a mountain from the automatic take-off to the landing, the route planned safe with a step climb (time, fuel, track error, terrain clearance, landing accuracy, position error of every lane); on demand (`AZOS_LONG=1`, not counted in the totals): Los Angeles to San Francisco, 542 km over the real terrain |
| Obstacle scenarios | `tests/scenarios/test_obstacle_flights.c` | <!--n:file_cases:tests/scenarios/test_obstacle_flights.c-->3 (0)<!--/n--> | the obstacle scenario files (obstacles, destination, pending checks); a route flown into a wall with the planner not told; the landing check at a landing point on the map. Test equipment: the scenario checks |
| Obstacle missions | `tests/scenarios/test_obstacle_missions.c` | <!--n:file_cases:tests/scenarios/test_obstacle_missions.c-->13 (13)<!--/n--> | missions among uploaded obstacles: round a wall too high to climb and a tall block, over a low block, through a channel, a point landing in a courtyard with a steep approach, an obstacle beside the aircraft (OBSTACLE and hover), no path in flight (FMS NO PATH and hover), and the five example scenarios planned and flown ([obstacle-avoidance.md](../design/obstacle-avoidance.md)) |
| Radar altimeter scenarios | `tests/scenarios/test_radalt_scn.c` | <!--n:file_cases:tests/scenarios/test_radalt_scn.c-->7 (7)<!--/n--> | climb through the radar's range to 1000 m, cruise and descend with nothing raised and the radar height used again below 400 m; a failure above the range still found; no computed data low down a failure; a high reading voted out (HLR-FCS-136) |
| Noise scenarios | `tests/scenarios/test_noise_scn.c` | <!--n:file_cases:tests/scenarios/test_noise_scn.c-->10 (10)<!--/n--> | long flights at nominal and high noise without a false alarm, and raw-sensor faults detected in time ([noise-models.md](../design/noise-models.md)) |
| Vision computer scenarios | `tests/scenarios/test_vision_flights.c` | <!--n:file_cases:tests/scenarios/test_vision_flights.c-->8 (8)<!--/n--> | the vision computer in closed loop: a hidden block ahead reported on every link, camera failures, navigation sources and alignment, the links to the lanes, calibration memory and power, no false detection in the wall scenario ([vision.md](../design/vision.md)) |
| Vision missions | `tests/scenarios/test_vision_missions.c` | <!--n:file_cases:tests/scenarios/test_vision_missions.c-->26 (26)<!--/n--> | missions with obstacles hidden from the flight computers and found by the cameras: a block on the route at noon, in rain and at dusk, too dark to see (VISION FAIL before take-off), a wall with a gap, an obstacle inside the stopping distance, a camera failure in flight, brief and lasting false detections, rain and close obstacles on the descent, a detection toggling at the thresholds ([sensed-obstacles.md](../design/sensed-obstacles.md) section 9) |

In all <!--n:cases-->700<!--/n--> cases (<!--n:cases_unit-->472<!--/n--> unit, <!--n:cases_scn-->228<!--/n--> scenario, as the two test programs count them); <!--n:tagged-->534<!--/n--> name the
requirements they verify. The other <!--n:untagged-->166<!--/n--> check the simulator and the test equipment, which the
scenario results depend on. The on-demand flight from Los Angeles to San Francisco (`make
scenarios-long`) also names its requirements and is not counted.

Outside the two test programs:

| Item | File | Content |
|---|---|---|
| Tests of the data tools | `tests/tools/test_data_tools.py` | <!--n:tool_tests-->57<!--/n--> cases: the shared database reader, the parameter, fault catalogue, function-name, advice and robustness generators, the importers, the coding-rule checker, the terrain builder and the markers of the document counts, on data made for the test (`python tests/tools/test_data_tools.py`; in `make params-check` and CI) |
| Vision evaluation | `tests/eval/vis_eval.c` | `make vision-eval`: the vision computer on rendered flights, with the detection range, position and size errors, false detections and processing time of [vision.md](../design/vision.md) section 9, and the lanes' code on its reports ([sensed-obstacles.md](../design/sensed-obstacles.md) section 5). An evaluation, not a pass/fail test |
| Monitor watch | `tests/mon_watch.c`, `tests/mon_watch.h` | used by the scenario tests: fails a case when a lane monitor trips a correct lane ([lane-monitor.md](../design/lane-monitor.md)) |
| Obstacle sweep | `tools/obstacle_sweep.py` | the close-obstacle vision mission flown with the block moved over a 27-point grid ([sensed-obstacles.md](../design/sensed-obstacles.md) section 9) |
| Image generator tests | `ig/unreal/tests/cigi_codec_test.cpp` (`run_codec_test.py`), `ig/unreal/tests/solid_trials.py` | the IG's CIGI codec against the golden bytes without the engine; trials of the solid scenery with the real IG ([cigi-ig.md](../icd/cigi-ig.md)) |
| Mock IG | `tools/mock_cigi_ig.py --check` | the simulator's side of the CIGI link without Unreal |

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
When one case is expected to outlast all the others (the 250 km flight), the runner lets its
process run only on the two hardware threads of one processor core and the other cases only on
the other cores, until it ends: the same cases and the same binary, but the long case no longer
shares a core with another case and the run no longer waits for it alone (`--no-reserve`
switches this off).
`make scenarios-long` runs the `long` group, which the default suite leaves out: the whole flight
from Los Angeles to San Francisco over the real terrain (`AZOS_LONG=1`; 15 to 30 minutes; it
needs the route's terrain grids in `AZOS_TERRAIN`, see `tests/scenarios/test_long_flights.c`).

### 2.3 Trace check

```sh
make params-check                            # databases: generated files in step, ranges, codes,
                                             # aural clips, advice and robustness tables, tool tests
make trace                                   # python3 tools/trace.py --check
python3 tools/trace.py --sdd --matrix        # regenerate the SDD and the trace matrix
python3 tools/check_rules.py --check         # coding rules: 0 findings above the baseline
python3 tools/gen_glossary.py --check        # glossary in step with the sources
python3 tools/refresh_counts.py --check      # the counts quoted in the documents (make counts rewrites them)
make validate                                # flight model against EC135 data (flight-model-validation.md)
git diff --stat docs/do178c                  # generated files must be committed if changed
```

Pass: `Trace check passed`. The summary gives the requirement counts and coverage of the trace;
LLRs without a test, LLRs without "shall" and an `@verifies` tag the tool cannot read (not at
the start of a comment line) are listed as warnings for review.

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

`develop` at 887e02f (pull request #98) with the documentation pass of 2026-12-02 (this
revision: the corrections of the documents, two ground station script errors, a trace warning,
`tools/refresh_counts.py`), on 2026-12-02, on Windows 11 with gcc 11.2.0, GNU Make 4.3 and Python
3.9.6, and on Ubuntu 24.04 (WSL) with gcc 13.3.0 and Python 3.12.3 (a build of the same working
tree):

- Build of `all` with the airborne warning set: no warnings, on both hosts.
- Unit tests: 419 cases, 0 failed, on both hosts. Scenario tests: 181 cases, 0 failed (Windows,
  in parallel with `tools/run_scenarios.py` on 3 processes, about 19 minutes).
- Trace check: passed; 366 HLRs, 1525 LLRs; every LLR traces to an HLR and every HLR has an LLR;
  1283 of 1525 LLRs (84.1 %) and every HLR (directly or through an LLR) are named by a test; no
  `@verifies` tag left unread.
- Coding rules: `tools/check_rules.py --check` 0 findings (50 waiver lines). In step:
  `gen_params.py` (4277 parameters, 1176 assumed, none unused), `gen_faults.py` (413 fault
  codes, 151 assumed), `gen_func_names.py`, `gen_advice.py` (an advice entry for every crew
  alert), `gen_aural.py` (76 voice clips and 2 tones), `gen_robustness.py` (69 items, every one
  of the 413 fault codes covered), `gen_glossary.py` and `refresh_counts.py`; the tool tests
  (`tests/tools/test_data_tools.py`): 57 cases pass.
- Structural coverage was not measured again for this revision; the last measurement is the one
  of 2026-12-01 below.

The results of the previous revision:

`develop` with the changes of that revision (commit d06b86d), on 2026-12-01, on Windows 11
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
