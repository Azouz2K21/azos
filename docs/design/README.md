# AZOS design notes

These notes explain how AZOS works, for engineers who are new to the project. They sit beside
the DO-178C life-cycle data in [../do178c/](../do178c/README.md): the requirements say **what**
the software must do, these notes explain **how** and **why**, with equations, diagrams and
the reasoning behind the numbers.

| Document | What it contains |
|---|---|
| [glossary.md](glossary.md) | Every term and abbreviation (helicopter, flight control, redundancy, engine, RTOS, DO-178C, simulator, sensors, buses, flight management, actuators, drive train, terrain and imagery), and a data dictionary generated from the code: every ground-station signal, status field, structure field, constant and enumeration |
| [control-law-design.md](control-law-design.md) | The triplex architecture (partitions, schedule, CCDL, voting, monitoring, engagement), the three control laws and their gains, response types and mode logic, guidance and flight management, engine control (FADEC) and drive-train monitoring, health and crew alerting, and the simulator model |
| [flight-model-validation.md](flight-model-validation.md) | The helicopter model against EC135 data: what was unrealistic, the public sources, how each parameter was mapped, the table of model against data (performance, OEI, rotor speed decay, autorotation, vortex ring state, bandwidth, derivatives) with plots, what is still different, and its test-equipment requirements (TE-FDM) |
| [noise-models.md](noise-models.md) | The error model of every sensor in the simulator, the input conditioning and reliability monitors of the flight software, their fault codes, and the long flights and fault-detection times that verify them |
| [actuators-mce.md](actuators-mce.md) | The four flight-control actuators and their motor control electronics: the simulated physics, the MCE channel firmware, the actuator-bus messages, the flight software's commands, equalisation and monitors, failure modes and detection times |
| [electrical-power.md](electrical-power.md) | The electrical power system: generators, battery, buses, ties and protection, the feed table (which bus feeds each lane, MCE channel, sensor set and display), what each electrical failure does with measured numbers, and the flight software's supply monitoring, ride-through, orderly shutdown and restart in flight |
| [backup-fcs.md](backup-fcs.md) | The independent backup control unit: why, what is dissimilar, how it runs (its own computer, 200 Hz, integers), the direct law with rate damping and its trim, automatic and pilot engagement, the arbitration in the motor control electronics, the alerts, failure injection, the measured engagement transients and landings, how hard it is to fly, the engines without the lanes | `apps/backup/`, `sim/bcu_host.c`, `sim/mce.c` |
| [obstacle-avoidance.md](obstacle-avoidance.md) | How the flight management plans a path round, over or through the obstacles of the MISSION map: the margin and inflated octagons, the visibility-graph A* search, the climb over, the landing point's final or steep approach, and the bounded work per frame |
| [mission-planning.md](mission-planning.md) | Terrain-safe routes: the minimum safe altitude of a leg from the terrain grids (ICAO Annex 2, 5.1.2), the climb-out and descent checks, the performance from the helicopter model, the terrain built by the simulator for a route, what the flight computers enforce (route refusal, vertical path, BELOW MSA caution) and the MISSION tab's fixes |
| [long-range-navigation.md](long-range-navigation.md) | Navigation and routes of any length: positions as WGS-84 position codes, the navigation anchor that follows the aircraft, the frames in which metres exist (each leg flown as a great circle in the frame of its end), the error budget with measured values, the limits that are left, and how the simulator's flat world is read far from its origin |
| [tail-rotor-failure.md](tail-rotor-failure.md) | Tail rotor drive failure: the published procedure it follows, detection from the tail gearbox speed and the yaw response with the vote across the lanes, flight on the fin, the automatic autorotative landing, why an autorotative and not a running landing, scenarios with their pass criteria, and the limits (30 m hover, tail wind) |
| [autorotation-envelope.md](autorotation-envelope.md) | The automatic autorotation flown over heights, speeds, masses and winds after a failure of both engines or of the tail rotor drive (`tools/autorot_sweep.py`): the pass criteria, the safe envelope, the avoid area of the height-velocity diagram and why, and the results against the law of before |
| [obstacles.md](obstacles.md) | The obstacles of the simulated world and the MISSION map: shapes and channels, hidden obstacles, storage by latitude and longitude, saved sets, the upload, the collision model of the helicopter's parts, scenario checks, the ground station's editor and 3D view, and their test-equipment requirements (TE-OBS) |
| [camera.md](camera.md) | The aircraft's forward stereo cameras as the simulator draws them, for the vision computer: the pair's numbers and why, the lens and its calibration data, the software renderer (ground, terrain map, obstacle outlines to a tenth of a pixel, fractal textures), light, fog, rain and cloud, the sensor, frame timing and the measured drawing time, the injected camera failures, the camera window, and their test-equipment requirements (TE-CAM) |
| [sensed-obstacles.md](sensed-obstacles.md) | The vision computer's reports in the three lanes: the checks of each lane, the exchange on CCDL channel 2 and the vote, persistence and plausibility, kept obstacles that only grow, the sensed obstacles in the FMS map, the plan round them and the stop short, OBSTACLE AHEAD and VISION FAIL, the safety argument, and the closed-loop missions with their numbers |
| [vision.md](vision.md) | The vision computer: why a unit of its own, its AZOS schedule, rectification, stereo matching on three picture sizes, ground removal, sightings, the obstacle map and identities, the work cut into bounded releases, the self-checks and report status, the evaluation on rendered pictures (detection range by size, speed, weather and light; errors; false detections per flight hour; time per picture), why no learned model and where one would go, the limits, and the simulated unit's test-equipment requirements (TE-VIS) |
| [night-sensing.md](night-sensing.md) | Night capability of the vision computer: the sensor trade study (lidar, thermal, radar, light), the simulated 1.55 µm obstacle lidar and its test-equipment requirements (TE-LID), the lidar path in the vision computer (ground following, obstacle echoes, rain, self-checks, reach), the choice of sensors by light and weather with hysteresis, report version 2 and LIDAR FAIL, the night and wire missions against the day ones, safety and known limits |
| [os-timing.md](os-timing.md) | Execution time and frame deadline on the host: the two clocks (the thread's processor time for budgets, real time for the 50 ms frame deadline), how each is read on Windows and POSIX, the fault codes, the `fault os` timing injections and measured numbers |
| [gs-ig-sync.md](gs-ig-sync.md) | Why the ground station and the Unreal IG showed different flights (two simulators on one IG, a pause left by the IG's menu, the IG's ground dropped in its stalls, the map's grid heading, two clocks, rounded positions) and what keeps them the same: one simulator per IG, no silent pause, one ground, one clock, and the comparison that checks it, with their test-equipment requirements (TE-SYNC) |
| [heli-model.md](heli-model.md) | The ground station's 3D helicopter model and its glTF export (`assets/models/azos_heli.glb`): axes, units, every articulated node with its pivot, sign and driving signal |
| [parameters.md](parameters.md) | The parameter database (`params/`): why, its format, the generator and importer, and the generated tables of every constant with unit, range, source and review status |
| [fault-catalogue.md](fault-catalogue.md) | The fault catalogue database (`faults/`): what an entry says, the checks, and the generated tables of every fault code with severity, crew alert, maintenance message and detection |
| [alert-advice.md](alert-advice.md) | The alert advice database (`advice/`): for every crew alert why it is on and what the pilot does, the format and wording rules, the sources, how the simulator names the direct cause, how to add an alert, and the generated table of every entry |
| [robustness.md](robustness.md) | The robustness audit: every discrete input, analog validity check and monitor with its debounce or persistence, hysteresis, latch and reset rule, stale-data check, alert chatter protection, power-up state and failure response, generated from `robustness/` by `tools/gen_robustness.py` and checked against the code; the fixes of the backup unit |
| [assumed-data.md](assumed-data.md) | The public data the parameters were checked against, what is still assumed and why, what real data would replace it and what it affects, and the values that differ from their sources |
| [google-tiles-budget.md](google-tiles-budget.md) | The monthly and daily caps on Google Photorealistic 3D Tiles requests, the usage file shared by the Unreal IG and the browser, and how clients write it |

The interfaces are controlled in [../icd/](../icd/ground-station-protocol.md): the avionics buses
([avionics-buses.md](../icd/avionics-buses.md)), the ground-station protocol
([ground-station-protocol.md](../icd/ground-station-protocol.md)) and the image-generator link
([cigi-ig.md](../icd/cigi-ig.md)).

**Where to start.** Read section 1 of [control-law-design.md](control-law-design.md) for the
picture, keep the [glossary](glossary.md) open beside it, and follow the `file:function`
references into the code. Section 11 of that document says where the functions with their own
notes (sensor errors, buses, flight management, RTOS services, terrain, graphics and audio) meet
the control laws.

**Keeping them current.** The data dictionary in the glossary, the parameter tables and the fault
tables are generated:

```
python3 tools/gen_glossary.py           # rewrite the generated tables
python3 tools/gen_glossary.py --check   # exit 1 if they are out of date
make params                             # parameter and fault headers, parameters.md section 5,
                                        # function names of the fault records
python3 tools/gen_faults.py             # fault headers and fault-catalogue.md
```

The rest is written by hand. control-law-design.md was checked against the code on `develop` at
commit 5e6d96e (its section 10 lists what that check found). When you change a control law, a
mode, a limit or the model, update the matching section; when you add a constant, a structure or
an enumeration, run the generators and add any new term to the hand-written part of the glossary.
