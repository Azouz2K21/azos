# Software Configuration Index (SCI)

| Document | Revision | Status |
|---|---|---|
| AZOS-SCI | Draft D (`develop`, 2026-12-02) | Demonstration project. |

## 1 Identification

| Item | Value |
|---|---|
| Software | AZOS kernel `1.1.0` (`AZOS_VERSION`; `1.0.0` in release 1.1.0), configuration format 2 (`AZOS_CONFIG_FORMAT`), flight control software `AZOS-FCS 1.1.0` (`FCS_VERSION`) |
| Baseline | release 1.1.0: annotated tag `v1.1.0` on `main`, the merge of `release/1.1.0` (from `develop`). Previous baseline: tag `v1.0.0`. This index describes `develop` after release 1.1.0 (pull requests #20 to #98, section 2.7), which is not yet a baseline. |
| Full file list with content hashes | `git ls-files -s` at the baseline commit |

## 2 Configuration items

### 2.1 Airborne software

| Item | Path | Files |
|---|---|---|
| Kernel interface | `kernel/include/azos/azos.h`, `azos_types.h` (project types), `azos_files.h` (file table); generated: `azos_limits.h`, `azos_cbit_params.h`, `azos_fault_params.h`, `azos_faults.h` (fault catalogue) | 7 |
| Kernel implementation | `kernel/src/azos_core.c`, `azos_hm.c`, `azos_integrity.c`, `azos_partition.c`, `azos_ports.c`, `azos_schedule.c`, `azos_memory.c`, `azos_faults.c`, `azos_cbit.c`, `azos_tables.c` (CRC table), `azos_internal.h` | 11 |
| Host processor port | `ports/host/azos_port_host.c`, `azos_port_host.h`, `azos_port_types.h`; generated: `azos_port_host_params.h` (host clock constants and frame deadline) | 4 |
| HAL interface | `hal/include/hal.h`, `hal_vision.h` (the vision computer's HAL), `hal_vis_report.h` (the vision report); generated: `hal_params.h`, `hal_vision_params.h` | 5 |
| SITL HAL | `hal/sitl/hal_sitl.c`, `hal_sitl.h`, `hal_sitl_bus.c`, `hal_sitl_bus.h` | 4 |
| Avionics bus drivers | `hal/drivers/a429.c`, `a429.h`, `bus_icd.c`, `bus_icd.h`, `can.c`, `can.h`, `crc.c`, `crc.h`, `crc_tables.c`, `crc_tables.h`, `e2e.c`, `e2e.h`, `hdlc.c`, `hdlc.h`, `i2c.c`, `i2c.h`, `mce_icd.c`, `mce_icd.h`, `obst_icd.c`, `obst_icd.h` (obstacle list), `spi.c`, `spi.h`, `vis_icd.c`, `vis_icd.h` (vision report); generated: `bus_params.h`, `bus_faults.h` | 26 |
| Flight software headers | `apps/fcs/include/fcs_act.h`, `fcs_ccdl.h`, `fcs_cond.h`, `fcs_cue.h`, `fcs_drivetrain.h`, `fcs_dt_types.h`, `fcs_elec.h`, `fcs_fault_log.h`, `fcs_fms.h`, `fcs_geo.h`, `fcs_internal.h`, `fcs_lane.h`, `fcs_obst.h`, `fcs_plan.h`, `fcs_power.h`, `fcs_ser.h`, `fcs_types.h`, `fcs_util.h`, `fcs_vis.h`; generated: `fcs_faults.h` and the 25 `fcs_*_params.h` | 45 |
| Flight software | `apps/fcs/src/fcs_act.c`, `fcs_act_health.c`, `fcs_bit.c`, `fcs_ccdl.c`, `fcs_cond.c`, `fcs_control.c`, `fcs_cue.c`, `fcs_drivetrain.c`, `fcs_elec.c`, `fcs_engine.c`, `fcs_fms.c`, `fcs_fms_path.c`, `fcs_geo.c`, `fcs_guidance.c`, `fcs_health.c`, `fcs_io.c`, `fcs_lane.c`, `fcs_maint.c`, `fcs_modes.c`, `fcs_nav.c`, `fcs_obst.c`, `fcs_p0_io.c`, `fcs_plan.c`, `fcs_power.c`, `fcs_ser.c`, `fcs_tail.c`, `fcs_util.c`, `fcs_vis.c`, `fcs_vis_lane.c`, `fcs_vote.c` | 30 |
| Control-law implementations | `apps/fcs/lanes/claw_a.c`, `claw_b.c`, `claw_c.c` | 3 |
| Backup control unit (a software item of its own) | `apps/backup/bcu.c`, `bcu.h`, `bcu_link.c`, `bcu_link.h`; generated `bcu_params.h` (from `params/bcu.ini`), `bcu_faults.h` (from `faults/bcu.ini`) | 6 |
| Lane monitor (a software item of its own, one beside each lane) | `apps/monitor/mon.c`, `mon.h`, `mon_link.c`, `mon_link.h`; generated `mon_params.h` (from `params/mon.ini`), `mon_faults.h` (from `faults/mon.ini`) | 6 |
| Vision computer (a software item of its own, on AZOS) | `apps/vision/src/vis_app.c`, `vis_geo.c`, `vis_ground.c`, `vis_map.c`, `vis_mon.c`, `vis_pipe.c`, `vis_rect.c`, `vis_stereo.c`; `apps/vision/include/vis_app.h`, `vis_geo.h`, `vis_ground.h`, `vis_map.h`, `vis_mon.h`, `vis_pipe.h`, `vis_rect.h`, `vis_stereo.h`; generated `vis_params.h` (from `params/vision.ini`), `vis_faults.h` (from `faults/vision.ini`) | 18 |

The airborne software has no parameter data items in the strict sense of DO-178C 11.22: its
configuration (partitions, schedule, ports, health-monitor rules) is compiled in from
`apps/fcs/src/fcs_lane.c`, and its CRC-32 is reported by the maintenance `params` command.

Its constants and fault codes are controlled as data in the spirit of a parameter data item: one
database, under configuration control like the code, from which the headers are generated
(HLR-AZOS-060, HLR-AZOS-061). The databases are the configuration items; the generated files
are listed so that a reviewer knows not to change them by hand.

| Item | Path |
|---|---|
| Parameter database | `params/*.ini` (64 files, 4277 parameters on 2026-12-02): `kernel.ini`, `kernel_cbit.ini`, `kernel_faults.ini`, `port_host.ini`, `hal.ini`, `hal_bus.ini`, `hal_vision.ini` and the 25 `fcs_*.ini` (`fcs_act`, `fcs_bit`, `fcs_ccdl`, `fcs_claw`, `fcs_core`, `fcs_cue`, `fcs_drivetrain`, `fcs_elec`, `fcs_engine`, `fcs_envelope`, `fcs_filter`, `fcs_fms`, `fcs_geo`, `fcs_guid`, `fcs_health`, `fcs_lane`, `fcs_maint`, `fcs_modes`, `fcs_nav`, `fcs_plan`, `fcs_power`, `fcs_tail`, `fcs_util`, `fcs_vis`, `fcs_vote`) for the airborne software; `bcu.ini`, `mon.ini` and `vision.ini` for the backup unit, the lane monitor and the vision computer; the 29 `sim_*.ini` for the simulator |
| Fault catalogue database | `faults/kernel.ini`, `faults/hal_bus.ini`, `faults/fcs.ini`, `faults/bcu.ini`, `faults/mon.ini`, `faults/vision.ini` (413 fault codes on 2026-12-02) |
| Generated from the parameter database | `kernel/include/azos/azos_limits.h`, `azos_cbit_params.h`, `azos_fault_params.h`, `ports/host/azos_port_host_params.h`, `hal/include/hal_params.h`, `hal/drivers/bus_params.h`, `apps/fcs/include/fcs_*_params.h`, `sim/*_params.h`, `sim/devices/dev_params.h`, `tests/unit/params_table.h`, the tables of `docs/design/parameters.md` |
| Generated from the fault catalogue database | `kernel/include/azos/azos_faults.h`, `hal/drivers/bus_faults.h`, `apps/fcs/include/fcs_faults.h`, `apps/backup/bcu_faults.h`, `apps/monitor/mon_faults.h`, `apps/vision/include/vis_faults.h`, `groundstation/js/fault_catalogue.js`, `tests/unit/faults_table.h`, the tables of `docs/design/fault-catalogue.md` |
| Generated from the source files | `groundstation/js/func_names.js` (CRC-16 and name of each function of the AZOS file table, for the fault records; `tools/gen_func_names.py`) |
| Alert advice database | `advice/cas.ini`, generated into `sim/advice_table.c` (`tools/gen_advice.py`); the aural clips `groundstation/aural/` (`tools/gen_aural.py`) |
| Robustness table | `robustness/*.ini`, generated into [robustness.md](../design/robustness.md) (`tools/gen_robustness.py`) |

### 2.2 Build and verification items

| Item | Path |
|---|---|
| Build procedure | `Makefile` (targets `all`, `test`, `unit`, `scenarios`, `scenarios-serial`, `scenarios-long`, `vision-eval`, `sitl`, `coverage`, `trace`, `rules`, `glossary`, `params`, `params-check`, `nosdl`, `clean`); setup and requirements of the environment: [SETUP.md](../SETUP.md) |
| Data item tools | `tools/azos_db.py` (shared), `tools/gen_params.py`, `tools/gen_faults.py`, `tools/gen_func_names.py`, `tools/gen_advice.py`, `tools/gen_aural.py`, `tools/gen_robustness.py` (generators and checks), `tools/import_params.py`, `tools/import_faults.py` (importers of hand-written headers), `tests/tools/test_data_tools.py` (their tests) |
| Code standard check | `tools/check_rules.py` and its ratchet `tools/rules_baseline.json` (SCS.md section 3) |
| Documentation generator | `tools/gen_glossary.py` (data dictionary of `docs/design/glossary.md`) |
| Document counts | `tools/refresh_counts.py` (`make counts`): rewrites the counts that the documents quote between `<!--n:...-->` markers (requirements, test cases, databases, lines, waivers); CI runs `--check` |
| Continuous integration | `.github/workflows/ci.yml`; `tools/ci_tests.sh` (the checks, the unit tests and the scenario cases of a built tree, side by side) |
| Unit test framework | `tests/ut.c`, `tests/ut.h`; `tests/mon_watch.c`, `tests/mon_watch.h` (no lane monitor trips a correct lane in any case) |
| Unit tests | `tests/unit/main.c`, `test_act.c`, `test_advice.c`, `test_app.c`, `test_aural.c`, `test_azos.c`, `test_azos_os.c`, `test_bcu.c`, `test_bit.c`, `test_buses.c`, `test_camera.c`, `test_cigi.c` (with `cigi_golden.inc`, made by `tools/cigi_golden.py`), `test_cue.c`, `test_drivetrain.c`, `test_elec.c`, `test_fcs.c`, `test_fcs_faults.c`, `test_fcs_vis.c`, `test_fms.c`, `test_fms_path.c`, `test_geo.c` (with `geo_ut.h`), `test_gtiles.c`, `test_mon.c`, `test_noise.c`, `test_obstacles.c`, `test_pad.c`, `test_params.c`, `test_plan.c`, `test_route_plan.c`, `test_safety.c`, `test_sim_obstacles.c`, `test_terrain.c`, `test_vision.c`; generated tables `tests/unit/params_table.h`, `tests/unit/faults_table.h` |
| Scenario tests | `tests/scenarios/test_scenarios.c`, `test_act_scenarios.c`, `test_backup_scenarios.c`, `test_bit_scenarios.c`, `test_bus_faults.c`, `test_cue_scenarios.c`, `test_drivetrain_scn.c`, `test_elec_scenarios.c`, `test_handling_scn.c`, `test_long_flights.c`, `test_missions.c`, `test_noise_scn.c`, `test_obstacle_flights.c`, `test_obstacle_missions.c`, `test_radalt_scn.c`, `test_safety_scn.c`, `test_vision_flights.c`, `test_vision_missions.c`; run-time estimates `case_times.txt` |
| Evaluation | `tests/eval/vis_eval.c` (`make vision-eval`), `tools/obstacle_sweep.py` |
| Trace tool | `tools/trace.py` |
| Scenario runner | `tools/run_scenarios.py` (parallel, one process per case; the longest case on a processor core of its own) |
| Coding-rule baseline | `tools/rules_baseline.json` |
| Doxygen configuration | `Doxyfile` |
| Repository settings | `.gitignore`, `.gitattributes` (line endings), `LICENSE`, `README.md` and the user pages in `docs/` (`SETUP.md`, `flying.md`, `ground-station.md`, `controller.md`, `unreal.md`, `architecture.md`, `building.md`, `known-limits.md`) |
| Pictures of the README and the user pages | `docs/images/` (screenshots of the ground station, the AZOS app and the Unreal IG; not verification data) |

### 2.3 Life cycle data

All in `docs/do178c/`: `README.md`, `FHA.md`, `PSAC.md`, `SDP.md`, `SVP.md`, `SCMP.md`,
`SQAP.md`, `SRS-standards.md`, `SDS-standards.md`, `SCS.md`, `SRS-HLR.md`, `SVCP.md`, `SCI.md`,
`SAS.md`, and the generated `SDD-LLR.md` and `trace-matrix.md`.

System safety assessment, in `docs/safety/`: `README.md`, `FHA.md`, `FTA.md`, `FMEA.md`,
`CCA.md`, `verification-matrix.md`, `options-dissimilar-lanes.md` (illustrative, not reviewed by
an authority; input to the software FHA, not DO-178C data).

### 2.4 Verification environment and tools in the baseline (not airborne)

| Item | Contents |
|---|---|
| `sim/` | helicopter model (`heli.c`), sensor models and their errors (`sensors.c`, `noise.c`), actuators and their motor control electronics (`actuator.c`, `mce.c`), engines, drive train and fuel (`drivetrain.c`), terrain and the start location kept in `geo_origin.cfg` (`terrain.c`, `geo_start.c`), simulation backplane with the three lanes, weather, fault injection and NVM (`world.c`), scenarios and missions (`scenario.c`, `mission.c`), text commands (`commands.c`), WebSocket server (`server.c`), OS and BIT view messages (`os_json.c`, `bit_json.c`), image-generator link over CIGI 3.3 (`cigi.c`, `ig_host.c`, `ig_geo.c`), obstacles, collision and saved sets (`obstacles.c`), the planning of the MISSION tab (`route_plan.c`, `terrain_job.c`, `fms_path.c`), the forward cameras and their renderer (`camera.c`, `cam_render.c`, `cam_stream.c`), the hosts of the vision computer, the backup unit and the lane monitors (`vision_unit.c`, `bcu_host.c`, `mon_host.c`), the electrical power system (`elec.c`), the alert advice, notes and aural alerts (`advice.c`, `advice_table.c`, `aural.c`), the magnetic model (`wmm.c`), game controller input and feedback (`pad_*.c`), Google 3D Tiles request counter shared with the IG (`gtiles.c`), AZOS app host: app windows, the Unreal IG process, app settings and the instance file (`app_host.c`, `app_tables.c`), real-time simulator `azos_sitl` (`sitl_main.c`); constants in the generated `sim/*_params.h` |
| `sim/devices/` | avionics bus device models, fault injection and bus monitor (`buses.c`, `dev_a429.c`, `dev_can.c`, `dev_ccdl.c`, `dev_spi.c`, `dev_i2c.c`, `busmon.c`, `bus_types.h`, `buses.h`, `busmon.h`, generated `dev_params.h`) |
| `scenarios/` | scenario files (`*.scn`) loaded by the simulator and the scenario tests |
| `groundstation/` | browser ground station (test equipment; `js/os.js` is the OS tab, `js/bit.js` the BIT tab, `js/buses.js` the BUS tab, `js/actuators.js` the ACTUATORS tab, `js/world/` the scenery; `launcher.html` and `telemetry.html` with `js/launcher.js`, `js/telemetry.js` and `js/app_window.js` are the AZOS app's launcher and telemetry windows); `groundstation/vendor/` holds three.js, 3DTilesRendererJS and the Draco decoder under their licences ([THIRD_PARTY.md](../../THIRD_PARTY.md)) |
| `ig/unreal/` | image generator in Unreal Engine, driven over CIGI 3.3 ([cigi-ig.md](../icd/cigi-ig.md)) |
| `assets/models/` | 3D helicopter model (`azos_heli.glb`, made by `tools/export_heli_glb.py`) |
| `tools/get_sdl3.sh` | fetches SDL3 (game controller) into `third_party/SDL3`, which is not under version control |
| `docs/icd/ground-station-protocol.md` | protocol between `azos_sitl` and the ground station |
| `docs/icd/avionics-buses.md` | interface control document of the avionics buses (every message between a lane and its sensors, actuators, engines, board devices and the other lanes) |
| `docs/icd/cigi-ig.md` | interface between the simulator and the image generator |
| `tools/mock_gs_server.py`, `tools/mock_cigi_ig.py` | stand-ins for `azos_sitl` and for the image generator when testing the other side |
| `tools/build_airports.py`, `tools/build_terrain.py`, `tools/gen_airport_spots.py` | build the airport list, the start spots and the terrain grids from the sources of [THIRD_PARTY.md](../../THIRD_PARTY.md) |
| `obstacles/`, `robustness/`, `advice/` | saved obstacle sets of the MISSION map; the robustness table's database; the alert advice database |
| `tools/make_release.sh` | packs the Windows release zip of the simulator and the ground station |
| `run.bat`, `run.sh` | build and start the simulator |
| `tools/app/` | the AZOS app: Start-menu starter `azos_app.pyw`, `install.ps1` and `uninstall.ps1` of the Start-menu entry, the icon `azos.ico` and `make_icon.py` that draws it (and the ground station's favicons) |

### 2.5 Referenced but not in this baseline

| Item | Referenced by | Status |
|---|---|---|
| `apps/demo/` | `Makefile` (include path, `DEMO_SRC`) | not present |
| `hal/bench` (stand-alone bench HAL) and a target processor port | `hal/include/hal.h` comment | not present |

### 2.6 Changes from release 1.0.0

| Pull request | Change | Requirements |
|---|---|---|
| #12 | Engine control: twelve states (CRANK, LIGHTOFF, ACCEL, MOTOR, RELIGHT added), start aborts with a reason and dry motoring, automatic relight in flight | HLR-FCS-050, 051, 052, 055 and the CAS table changed; HLR-FCS-059 new |
| #13 | MASTER WARNING, MASTER CAUTION and aural alert decided by P2 and driven through the new HAL operation `annunc_write` | HLR-FCS-074, HLR-HAL-008 new |
| #14 | HOVER from any speed (deceleration, then position hold), hover phase in telemetry | HLR-FCS-048 new |
| #15 | Rotor speed governor: bumpless FLY entry, run-up reference ramp, rate damping | HLR-FCS-053 changed |
| #16 | Build: `sim/sitl_main.c` rebuilt when a header changes | none (build procedure) |
| #17 | README pictures | none |

### 2.7 Changes on `develop` since release 1.1.0 (not yet in a baseline)

<!--n:hlr_added-->341<!--/n--> HLRs were added (86 in release 1.1.0, <!--n:hlr-->427<!--/n--> now). Pull requests #20 to #23 were merged
locally (merge commits named after their branches); the others on GitHub.

| Pull request | Change | New requirements |
|---|---|---|
| #20 | 40 Hz major frame of four 160 Hz minor frames | none (HLRs and LLRs of the schedule changed) |
| #21 | CCDL: replayed messages rejected, every cross-lane input monitored | none (changed) |
| #22 | CI on the self-hosted runner | none (plans) |
| #23, #32 | Ground station: flying with a game controller; tactile cues and the CONTROLLER tab | HLR-HAL-050, 051; HLR-FCS-190 to 197 |
| #24 | Scenarios, failures and weather; FADEC fixes | HLR-FCS-049 |
| #25, #28, #40 | Ground station: scenery, airports, terrain, imagery, Google 3D tiles and their budget, BIT tab | none (test equipment) |
| #26 | Coding rules TYPES, MAGIC and FAULT checked in CI (`tools/check_rules.py`) | none (standards) |
| #27 | Glossary, data dictionary and control-law design document | none (design notes) |
| #29 | Kernel 1.1.0: module schedules, memory regions and MPU hook, stack and partition-time monitoring, identification, project types, central fault log with NVM copy, continuous BIT, OS view | HLR-AZOS-030 to 032, 035 to 038, 040 to 048, 050, 052 to 059 |
| #30 | Engines, drive train and fuel: sensors, models, monitoring and crew alerts | HLR-FCS-150 to 168 |
| #31 | Avionics data buses: ARINC 429, CAN/ARINC 825, HDLC CCDL, SPI, I2C | HLR-HAL-020 to 039 |
| #33 | Actuators and motor control electronics | HLR-HAL-040, 041; HLR-FCS-170 to 185 |
| #34, #46 | Ground station: 3D view, model, sound and cockpit interior | none (test equipment) |
| #35 | Sensor noise models, input conditioning and navigation monitors | HLR-FCS-100 to 119 |
| #36 | Automatic missions: flight management, height above ground, turn coordination | HLR-FCS-120 to 135 |
| #37, #42, #44, #54 | Unreal Engine image generator over CIGI 3.3 | none (test equipment) |
| #38 | Scenario tests in parallel | none (verification procedure) |
| #39 | Parameter and fault catalogue databases | HLR-AZOS-060, 061 |
| #41, #53 | Hot-and-high rotor speed recovery; host timing on processor time with a real-time frame deadline and a stated error bound | HLR-AZOS-070 to 073; HLR-FCS-200 to 202 |
| #43 | Every signal over its bus, CAN-B, one MCE protocol, serialised CCDL, FMS equalisation | HLR-HAL-060 to 067; HLR-FCS-210 to 214 |
| #45, #52 | FCS fault record: the 8-field AZOS record from every FCS detection | HLR-FCS-215 |
| #47 to #51 | Coding rules to zero findings in the kernel, port, HAL, flight software and simulator | none (code standard) |
| #55 | Ground-station and simulator follow-ups: NVM fault log layout 3 with the site of each detection, function names of the fault records, one call site per drive-train detection, the geo origin kept across starts, the cockpit camera | none (HLR-FCS-062 and 214 text brought to layout 3 afterwards) |
| #56 | Ground-station cockpit view resting ahead with a glance at the panel (P, D-pad left); no default origin before the simulator's first status | none (test equipment) |
| #57 | Coding rule FAULT: the health monitor's `AZOS_HM_RAISE` counts as a fault report (one waiver fewer) | none (code standard) |
| #58, #60 | Documentation: documents true to the code, sources of the parameter and fault data, [assumed-data.md](../design/assumed-data.md) | none |
| #59 | IG: the display port from the simulator, the AZOS page check, the cockpit view of the ground station | none (test equipment) |
| #61 to #65 | Obstacles: the obstacle list interface (MDL segments on CAN-B), the flight management's obstacle map and path planner, the path flown round the uploaded obstacles; obstacles, collision and scenarios in the simulated world | HLR-HAL-068, 069; HLR-FCS-140 to 149 |
| #66 | Official data: engine, rotor-speed and VNE limits from the type-certificate data sheets; WMM2025; BIT tests | none (values and tests) |
| #67, #68 | AZOS app: Start-menu entry, launcher, telemetry window, `ui open`, ports 8090 to 8099 chosen automatically | none (test equipment) |
| #69 | IG cockpit: menu, controller views, aural CAS, ground contact on the drawn terrain; mission terrain check | HLR-FCS-216 |
| #70 | Simulator terrain along a whole route (`build_terrain.py --route`) | none (test equipment) |
| #71 | IG package build | none (test equipment) |
| #72, #73, #75 | Flight safety: forward-flight law on airspeed, coordinated flight in wind (sideslip estimate, crab angle), hot and high heave anti-windup | HLR-FCS-240 to 246 |
| #74 | Electrical power system: generators, battery, buses, lane supply ride-through, restart and re-engagement in flight | HLR-HAL-080, 081; HLR-FCS-270 to 278 |
| #76 | Routes of any length: WGS-84 position codes, great-circle legs, CCDL layout 4 | HLR-FCS-250 to 253, 255 |
| #77 | Pilot guidance: alert advice, state notes, help card, overlay page | none (test equipment) |
| #78 | Solid world in the IG: buildings and ground cannot be flown through, clear start, crash screen | none (test equipment) |
| #79 | Terrain-safe routes: minimum safe altitudes enforced on board, terrain built from the MISSION tab | HLR-FCS-256, 257, 259 |
| #80 | Forward stereo cameras drawn by the simulator, hidden obstacles, camera window | none (test equipment) |
| #81 | Backup control unit: independent, dissimilar backup flight control (a software item of its own) | HLR-HAL-082; HLR-FCS-279, 280; HLR-BCU-001 to 012 |
| #82 | Tail rotor drive failure: detection, alerting, flight on the fin, automatic autorotative landing | HLR-FCS-230 to 239 |
| #83, #84, #87 | Host port: test cases robust under load, unslewed real time on Linux | none (changed) |
| #85 | Mission fuel, climb and descent speeds, KLAX to KSFO | HLR-FCS-258 (HLR-FCS-259 rewritten) |
| #86 | System safety assessment of the flight control system as built (`docs/safety/`) | none (safety assessment) |
| #88, #89 | IG: pilot aids (overlay, engines, autopilot, help and advice in the menu), the obstacles and the mission destination drawn | none (test equipment) |
| #90 | Vision computer: stereo obstacle detection, its report to the lanes (a software item of its own) | HLR-HAL-100, 101; HLR-VIS-001 to 005, 010 to 013, 020 to 022, 030 to 032, 040 to 043 |
| #91, #93 | Sensed obstacles in the lanes: checks, CCDL vote, kept boxes, replanning and stop short, OBSTACLE AHEAD and VISION FAIL; close sightings and the debounce of the vision alerts | HLR-HAL-102; HLR-FCS-300 to 311 |
| #92 | Radar altimeter out of range above 600 m is not a failure (gap G15 closed) | HLR-FCS-136 |
| #94, #95 | Lane monitors: a command/monitor pair for each lane; the NORMAL law with an envelope and a narrower band | HLR-MON-001 to 015; HLR-FCS-330 to 334 |
| #96 | FMS: plan round a sensed obstacle from a lead-in point; the L1 point past a turn's end | none (changed) |
| #97, #98 | Robustness audit: the table of every discrete, analog check and monitor; the backup unit's inputs, engagement and hand-over; debounce of the voted switches, crew alert off-delay, engage relay read-back, monitor ground and reset discretes | HLR-BCU-013 to 016; HLR-FCS-335 to 337; HLR-MON-016 |

## 3 Executable object code

| Executable | Built from | Command |
|---|---|---|
| `build/unit_tests[.exe]` | airborne objects + tests | `make` or `make unit` |
| `build/azos_sitl[.exe]` | airborne objects + `sim/` | `make sitl` |
| `build/scenario_tests[.exe]` | airborne objects + `sim/` + `tests/scenarios/` | `make scenarios` |
| `build/vis_eval[.exe]` | airborne objects + `sim/` + `tests/eval/` | `make vision-eval` |

There is no target executable. Build output is not under version control; it is rebuilt from
the baseline commit with the environment below.

## 4 Software life cycle environment (11.15)

| Tool | Version used for the results in SVCP.md section 4 | CI |
|---|---|---|
| Operating system | Windows 11 | self-hosted runner `azos-local` (runner 2.338.2) on the same PC: Windows 11 and Ubuntu 24.04 on WSL |
| C compiler | gcc 11.2.0 | gcc 11.2.0 (Windows job), gcc 13.3.0 (Linux job) |
| Build | GNU Make 4.3, Git Bash | the same; GNU Make 4.3 under WSL |
| Python | 3.9.6 | 3.9.6 (Windows job), 3.12.3 (Linux job), for the trace, rules, glossary and data item tools (standard library only) |
| git | 2.33.0 | `actions/checkout@v4`; git 2.43 under WSL for the clean export |
| gcov / gcovr | gcov 13.3 on Ubuntu 24.04 (WSL) for the coverage in SVCP.md section 4; gcovr not installed | not used |
| Doxygen | not installed for this revision | not used |

Compiler options are those of the `Makefile` (`STD`, `DEFS`, `OPT`, `WARN_AIR`, `WARN_SIM`).
