# ICD: simulator to ground station

Interface between the software-in-the-loop simulator (`azos_sitl`) and the browser ground
station (`groundstation/`). The ground station is test equipment, not airborne software.

## Transport

- The simulator serves the ground station's static files over HTTP on `http://localhost:8080/`
  (port set with `--port`).
- Live data uses one WebSocket on `ws://<host>/ws`.
- Server to client: JSON text frames.
- Client to server: plain-text command frames, one command per frame, fields separated by
  single spaces.

## Server to client

### `schema` (sent once on connect, and again after a simulator reset)

```json
{"type":"schema","rate_hz":30,
 "signals":[
   {"name":"sim.alt","unit":"m","group":"Aircraft (truth)"},
   {"name":"fcs.phase","unit":"","group":"FCS","enum":["POWER_UP","PBIT", "..."]}
 ]}
```

The order of `signals` is the order of the values in every `frame` message. A signal with an
`enum` array is an integer index into that array.

### `frame` (30 Hz)

```json
{"type":"frame","t":12.34,"v":[0.0, 1.5, ...]}
```

`t` is simulation time in seconds. `v` holds one number per schema signal.

### `status` (4 Hz)

```json
{"type":"status","t":12.3,"paused":false,"speed":1.0,
 "crashed":false,"crash_reason":"",
 "phase":"HOVER","law":"NORMAL",
 "modes":{"pitch":"TRC","roll":"TRC","yaw":"HDG HOLD","heave":"ALT HOLD",
          "ap":["ALT","HDG","HOVER"],"armed":[],"hover":"HOLD"},
 "sel":{"hdg":90.0,"alt":30.0,"spd":20.0,"wp_n":500.0,"wp_e":0.0},
 "lanes":[{"id":"A","engaged":true,"state":"OPERATE","health":"OK","pbit":"PASS",
           "impl":"float, parallel PID","cpu_pct":11.2,"max_exec_us":140,
           "overruns":0,"miscompares":0,"faults":0}],
 "engines":[{"id":1,"switch":"FLY","state":"FLY","abort":"NONE","relights":0},{"id":2,"switch":"FLY","state":"FLY","abort":"NONE","relights":0}],
 "cas":[{"level":"WARNING","text":"ENG 1 FAIL","new":true},{"level":"CAUTION","text":"FCC LANE B","new":false}],
 "annunc":{"master_warning":true,"master_caution":false,"aural":"ENG 1 FAIL"},
 "maint":{"active":false,"ibit":"IDLE","ibit_progress":0,"rig":""},
 "injected":["ahrs B bias 10"],
 "scenario":{"active":true,"id":"eng1_fail_cruise","name":"Engine 1 failure in cruise",
             "t":3.7,"pending":1,"next":11.3},
 "env":{"wind_from":230,"wind_speed":16,"turb":0.6,"shear":0.16,"gust_amp":10,"gust_period":5,
        "oat":15,"elev":0,"vis":3000,"cloud_base":400,"cloud_cover":0.95,"rain":0.8,"hour":17,
        "dens_alt":400,"sigma":0.962,"microburst":{"n":2739,"e":593,"radius":400,"speed":8}},
 "geo":{"lat":47.4479420,"lon":-122.3102760,"elev":119.10,"name":"KSEA RWY 16L","terrain":true},
 "os":[{"id":"A","state":"RUNNING", ...see "OS view"...}]}
```

- `modes.hover`: phase of the automatic hover while HOVER is engaged in flight: `DECEL` (slowing
  down at 1.5 m/s^2) or `HOLD` (holding the position); `null` otherwise.
- `lanes[].state`: `OFF`, `BOOT`, `PBIT`, `OPERATE`, `FAILED`, `HALTED`.
- `lanes[].health`: `OK`, `DEGRADED`, `FAILED`.
- `cas[].level`: `WARNING` (red), `CAUTION` (amber), `ADVISORY` (cyan). Sorted most severe first.
- `cas[].new`: the warning or caution has not been acknowledged yet (it flashes).
- `annunc`: the cockpit annunciators as the lanes drive them through the HAL (not the P3 display
  path): `master_warning`, `master_caution` (lamps), `aural` (the alert text the aural generator
  sounds, or `null`). Press the lamps with `btn mw_ack` and `btn mc_ack`.
- `engines[].state`: `OFF`, `CRANK`, `LIGHTOFF`, `ACCEL`, `IDLE`, `FLY`, `OEI`, `RELIGHT`,
  `SHUTDOWN`, `MOTOR`, `ABORT`, `FAILED`.
- `engines[].abort`: reason of the last start abort: `NONE`, `SWITCH`, `CRANK`, `NO LIGHT`, `HOT`,
  `HUNG`, `TIMEOUT`. `engines[].relights`: automatic relight attempts since power-up.
- `scenario`: the scenario started with `scn run` (`active` false and `id` empty otherwise).
  `t`: seconds since the aircraft was released to the flight control system (`null` while
  the lanes engage). `pending`: timed commands still to run, from the scenario or from `at`.
  `next`: seconds until the next one, or `null`.
- `env`: the weather as set. Wind from `wind_from` degrees at `wind_speed` m/s at 10 m, with
  `turb` (0..1), the shear exponent `shear` (power law from 10 m to 300 m) and gusts of
  `gust_amp` m/s every `gust_period` s. `oat` is the temperature at the field (deg C), `elev`
  the field elevation (m), `vis` the visibility (m), `cloud_base` (m above the field),
  `cloud_cover` and `rain` (0..1), `hour` the local time. `dens_alt` (m) and `sigma` (density
  ratio) are at the aircraft. `microburst` is its centre (north and east, m), core radius (m)
  and peak downdraft (m/s), or `null`.
- `geo`: the geo-reference, set with `geo origin` (see [Real world](#real-world-geo-reference)).
  `lat`, `lon`: origin, degrees WGS84, 7 decimals. `elev`: origin elevation, metres above mean
  sea level. `name`: free text (may be empty). `terrain`: a terrain grid is loaded (otherwise
  the ground is flat at the origin's elevation). Default: `52.0`, `5.0`, `0`, `AZOS pad`.

- `os`: the AZOS operating system of each lane; see "OS view" below.

`mission` (flight management, from the first engaged lane):

```json
"mission":{"phase":"CRUISE","route":"OK","reason":"route loaded in every lane","route_id":3,
           "leg":1,"n":3,"engaged":true,"avail":true,"oei":false,"turn":false,"gates":false,
           "unstable":false,"hold":false,"fix":false,"go_arounds":0,"dtg":10272,"eta":270,
           "xte":-0.4,"alt_tgt":309.4,"alt_dev":0.2,"spd_tgt":50.0,"wpt_dist":4120,"crs":101.3,
           "tod":4980,"draft":3,
           "uploaded":{"id":3,"elev":9.4,"crc":"5c1e09a2",
                       "wpts":[{"n":1149.0,"e":5297.0,"alt":300.0,"spd":50.0,"type":"flyby"}]}}
```

- `phase`: `PREFLIGHT`, `TAKEOFF`, `CLIMB`, `CRUISE`, `DESCENT`, `APPROACH`, `LANDING`, `LANDED`,
  `GO_AROUND` (`---` without telemetry).
- `route`: `NONE`, `OK` (loaded in every lane), `PENDING` (waiting for the other lanes to agree),
  or a rejection: `CRC`, `COUNT`, `VALUE`, `TYPE`, `LAND` (the landing point must be the last
  waypoint, and only the last), `LEG` (two waypoints closer than 50 m), `FINAL` (final leg
  shorter than 500 m), `MISMATCH` (the lanes hold different routes). `reason` says it in words,
  with the waypoint (from 1).
- `leg`: index of the active waypoint (0 = first); `n`: waypoints in the loaded route.
- Flags: `engaged` (FMS mode on), `avail` (it can be engaged), `oei` (one engine inoperative:
  speed limited to 35 m/s), `turn` (flying a fly-by turn), `gates` (stabilised-approach gates
  monitored), `unstable` (a gate exceeded), `hold` (hovering at a hover point or after the
  go-around limit), `fix` (going around to the re-entry fix).
- `dtg` distance to go to the landing point (m), `eta` time to go (s), `xte` cross-track error
  (m, positive right of the leg), `alt_tgt` altitude target (m above mean sea level), `alt_dev`
  altitude minus target (m), `spd_tgt` ground speed target (m/s), `wpt_dist` distance to the
  active waypoint (m), `crs` course of the leg (deg true), `tod` distance to the top of descent
  (m, 0 once descending).
- `draft`: waypoints entered with `route add` and not uploaded yet. `uploaded`: the last route
  sent to the lanes (upload number, origin elevation, CRC, waypoints) or `null`.

### OS view: `os_config` (sent on connect and when a lane boots, halts or is switched off)

The static AZOS tables of every lane, read from its configuration (`sim/os_json.c`):

```json
{"type":"os_config","tick_us":625,"ticks_per_minor":10,"minors_per_major":4,"major_us":25000,
 "cbit":["RAM","CODE","CONFIG","CPU","TIMER","WDG","STACK","TRAP"],
 "lanes":[{"id":"A","valid":true,"version":"1.1.0","ident":"AZOS-FCS-CFG AZOS-FCS 1.1.0",
   "config_crc":"C80DCC5C","image_crc":"D4C4E83D","module_id":0,"cbit_mask":255,
   "partitions":[{"name":"FCS","dal":"A","window":31}],
   "processes":[{"name":"input","part":0,"minor_mask":15,"tick":0,"major_period":1,"major_phase":0,
                 "budget_us":300,"critical":true,"stack_bytes":8192}],
   "slack":[{"name":"health_slack","part":2}],
   "schedules":[{"name":"FLIGHT","processes":65535,"slack":1,"warm_start":0,"windows":null}],
   "regions":[{"name":"p0","owner":0,"readers":0,"bytes":5120}]}]}
```

- `valid` is false while the lane is off or booting (no other field then).
- `window`, `minor_mask`, `processes`, `slack`, `warm_start`, `readers` are bit masks as in
  `azos.h`. A schedule's `windows` (one tick mask per partition) is `null` when it uses the
  partitions' own windows. A process is released at tick `tick` of every minor frame `m` with bit
  `m` set in `minor_mask`, in major frames where `major_count % major_period == major_phase`.

### OS view: `os` in `status`

```json
"os":[{"id":"A","state":"RUNNING","time_us":21250000,"major":850,"load":12,"load_max":31,
  "sched":{"cur":0,"next":0,"switches":0,"last_major":0},
  "parts":[{"mode":"NORMAL","cpu":11,"cpu_max":24,"restarts":0}],
  "procs":[{"rel":3400,"over":0,"missed":0,"last":12,"max":60,"min":0,"avg":9,"stack":256,
            "stack_max":256,"on":true}],
  "cbit":[{"v":"PASS","period":1,"last_us":21249375,"runs":8304,"fails":0,"cycles":18,
           "cycle_us":898125,"coverage":27960,"detail":0}],
  "flog":{"records":1,"held":1,"overflows":0,"repeats":2,"active":1,"worst":"CAUTION",
          "nvm_depth":64,"nvm_records":1,"nvm_held":1,"nvm_pending":0,"nvm_errors":0,"nvm_lost":0,
          "latest":[{"t_us":39007000,"code":2,"name":"AZOS_FLT_BUDGET","sev":"CAUTION","src":4353,
                     "file":"kernel/src/azos_core.c","func":"release_processes","func_crc":58872,
                     "line":413,"detail":499}],
          "nvm_latest":[...same fields, "func" is ""...],
          "active_list":[{"code":2,"name":"AZOS_FLT_BUDGET","src":4353,"sev":"CAUTION","n":3,
                          "first_us":39007000,"last_us":44360000}]}}]
```

- `state`: `RUNNING`, `HALTED`, or `BOOT` / `OFF` (no other field then). `load`, `cpu`: share of
  the last major frame in 0.1 %; `load_max`, `cpu_max`: largest share.
- `procs[]` follow `os_config.processes`; times in us, stack in bytes; `on`: released.
- `cbit[]` follow `os_config.cbit`: verdict `NOT_RUN`, `PASS`, `FAIL`, `UNAVAILABLE`; `period`
  in ticks; `cycles` full-coverage cycles and `cycle_us` the time of the last one; `coverage` in
  bytes (RAM, CODE, CONFIG) or checks; `detail` of the last failure.
- `flog.latest`: the newest RAM fault records (at most 12), `nvm_latest` the newest records kept
  in non-volatile memory (at most 6; they survive a lane reset and carry only the CRC-16 of the
  function name). `src` = lane << 12 | partition << 8 | process (partition 15: the module,
  process 255: none). Severities: `INFO`, `ADVISORY`, `CAUTION`, `WARNING`, `FATAL`.

### `scenarios` (sent on connect and in reply to `scn list`)

```json
{"type":"scenarios","list":[{"id":"hover","name":"Hover at 30 m","category":"Normal",
  "desc":"Hovering over the pad at 30 m. ...","start":"air"}],
 "presets":["calm","breezy","gusty","storm","hot_high","fog","night","cold"]}
```

`list` is sorted by category (`Normal`, `Emergencies`, `Systems`, `Weather`, `Training`), then
by order. `start` is `air`, `ground_run` (rotor turning) or `ground` (engines off).

### `maint_reply`

```json
{"type":"maint_reply","lane":"A","lines":["FAULT LOG (3 entries)","0001 ..."]}
```

### `event`

```json
{"type":"event","t":12.3,"level":"INFO","text":"Lane B disengaged: output miscompare"}
```

`level` is `INFO`, `WARN` or `ALERT`.

## Client to server

| Command | Meaning |
| --- | --- |
| `in <lon> <lat> <coll> <ped>` | Pilot inceptors. `lon`, `lat`, `ped` in [-1, 1], `coll` in [0, 1]. Stick forward, stick right and right pedal are positive. Sent at 50 Hz while the page has focus. |
| `btn <name>` | Momentary button: `ap_alt`, `ap_hdg`, `ap_spd`, `ap_nav`, `hover`, `auto_to`, `auto_land`, `ap_off`, `fcc_reset`, `ibit`, `mw_ack` (MASTER WARNING lamp), `mc_ack` (MASTER CAUTION lamp), `fms` (flight management: engage with a route loaded, the collective in its detent; press again to disengage) |
| `sw eng1 <OFF\|IDLE\|FLY>` | Engine 1 control switch (same for `eng2`) |
| `sw maint <ON\|OFF>` | Ground maintenance switch |
| `sw law <AUTO\|DIRECT>` | Pilot selection of direct law |
| `sw lane <A\|B\|C> <ON\|OFF>` | Lane power |
| `sel hdg <deg>` / `sel alt <m>` / `sel spd <m/s>` | Autopilot references |
| `sel wp <north_m> <east_m>` | Navigation waypoint |
| `route clear` | Empty the route being entered (the draft) |
| `route add <north_m> <east_m> <alt_m> <speed_mps> [flyby\|flyover\|hover\|land]` | Append a waypoint to the draft: north and east of the origin, altitude above the origin elevation, ground speed on the leg to it, type (fly-by when omitted). At most 16; the last must be the landing point (`land`) |
| `route activate` (or `route upload`) | Upload the draft to the three lanes, with a new upload number, the field elevation (`env elev`) as origin elevation and a CRC-32 |
| `route load <n,e,alt,spd[,type]> ...` | Clear, add every waypoint and upload, in one line |
| `route engage` | Press the FMS button (same as `btn fms`) |
| `route corrupt [A\|B\|C]` | Fault injection: upload with a corrupted CRC in every lane, or in one lane (the lanes disagree) |
| `fault <sensor> <lane> <mode> [value]` | Sensor fault. `sensor`: `imu`, `ahrs`, `air`, `radalt`, `gnss`, `incept`, `lvdt`, `nr`. `lane`: `A`, `B`, `C`. `mode`: `none`, `freeze`, `bias`, `noise`, `hardover`, `invalid`, `drift`. |
| `fault lane <A\|B\|C> <none\|halt\|hardover\|babble>` | Lane processor fault |
| `fault os <A\|B\|C> <trap\|cpu> [check]` | AZOS fault: an unexpected trap, or processor known-answer check `check` (1-16, default 1) forced to fail. Both are found by CBIT and end in a module reset; the record stays in the lane's NVM fault log. |
| `fault eng <1\|2> <none\|flameout\|blowout\|hotstart\|hungstart>` | Engine fault (`blowout`: the flame goes out for 0.2 s and can be relit; `flameout`: no combustion until removed) |
| `fault hyd <1\|2> <none\|fail>` | Hydraulic system fault |
| `fault act <fwd\|left\|right\|tail> <none\|jam\|slow>` | Actuator fault |
| `fault tr <drive\|none>` | Tail rotor drive failure: the tail rotor stops giving thrust |
| `fault random` | One failure picked at random (engine, hydraulics, tail rotor drive, lane, sensor, actuator) |
| `fault clear` | Remove every injected fault |
| `env wind <from_deg> <speed_mps> <turbulence_0_to_1>` | Wind at 10 m |
| `env shear <exponent>` | Wind shear: speed x (height / 10 m)^exponent, from 10 m to 300 m (0.14 open ground, 0.25 towns) |
| `env gust <amplitude_mps> [period_s]` | Discrete gusts |
| `env temp <deg_C>` / `env elev <m>` | Temperature and elevation of the field (density altitude) |
| `env vis <m>` / `env cloud <base_m> <cover_0_to_1>` / `env rain <0_to_1>` / `env time <hour>` | Visibility, cloud, rain, time of day (shown in the 3D view) |
| `env microburst <north_m> <east_m> [radius_m] [downdraft_mps]` | Microburst at a point; `env microburst ahead <distance_m> [radius_m] [downdraft_mps]` places it ahead of the aircraft; `env microburst off` |
| `env preset <calm\|breezy\|gusty\|storm\|hot_high\|fog\|night\|cold>` / `env reset` | Weather presets; ISA sea level, calm, clear and noon |
| `at <s> <command>` / `at <s1>..<s2> <command>` / `at clear` | Run a command after a delay, or at a random time in a window (the event log does not show which command) |
| `start <air\|ground_run\|ground> [n=] [e=] [height=] [hdg=] [speed=] [vs=]` | Start anywhere, trimmed in the present weather. `speed` is airspeed along the heading above 10 m/s, ground speed up to 10 m/s; `vs` is up positive |
| `scn run <id>` / `scn stop` / `scn list` | Run a scenario from `scenarios/`; cancel its timed commands; resend the list |
| `sim reset <ground\|hover\|cruise>` | Restart in a given condition |
| `sim pause` / `sim resume` / `sim speed <0.25..4>` | Time control |
| `geo origin <lat_deg> <lon_deg> <elev_m> [name ...]` | Move the origin of the flat world to a point on the Earth (see [Real world](#real-world-geo-reference)). The simulator resets on the ground at the origin, sets the field elevation (`env elev`) to `elev_m`, and loads a terrain grid made for this origin from its terrain folder, if there is one. Refused outside lat -89..89, lon -180..180, elev -500..9000 m |
| `geo terrain <file>` / `geo terrain off` | Load a terrain grid file made for the present origin (refused when it was made for another origin), or go back to flat ground. On the ground, the aircraft is reset onto the new ground |
| `maint <A\|B\|C> <command>` | Maintenance port command: `status`, `faultlog`, `clearlog`, `ibit`, `rig <fwd\|left\|right\|tail> <-1..1>`, `rig off`, `params` |

## Real world (geo-reference)

The simulator flies a flat world in metres; the geo-reference says where it sits on the Earth.
These conventions are shared by the ground station (`groundstation/js/geo.js`), the terrain
tool (`tools/build_terrain.py`) and any image generator. The command name, its argument order
and units, and the `status.geo` field names are stable.

- Origin: `lat`, `lon` in degrees WGS84; `elev` in metres above mean sea level (EGM96 geoid).
- Horizontal: simulator north and east (`sim.pos_n`, `sim.pos_e`, m) are the azimuthal
  equidistant projection about the origin on a sphere of the WGS84 Gaussian radius of curvature
  at the origin's latitude, R = sqrt(M N). Distance and bearing from the origin are kept.
  Inverse: bearing = atan2(e, n), angle = sqrt(n^2 + e^2) / R, then the great-circle destination
  from the origin.
- Vertical: `sim.alt` is height above the origin's elevation; height above mean sea level =
  `elev` + `sim.alt`; height above the WGS84 ellipsoid = that + the EGM96 geoid height N.
- Terrain: heights in a grid are above the origin's elevation, on the same north/east frame;
  water below mean sea level is held at 0 m above MSL (unless the origin is below sea level).
  `sim.agl` is the skids' height above that ground (truth).
- Terrain grid file (`terrain_cache/<lat>_<lon>.azt`, made by `tools/build_terrain.py`),
  little endian: 8 bytes `AZOSTER1`; 6 float64: origin lat, lon (deg), elevation the heights are
  relative to (m above MSL), spacing (m), north and east of point (0, 0) (m); 2 uint32: columns
  (east) `nx`, rows (north) `ny`; then `ny` x `nx` float32 heights, row 0 south. The simulator
  takes a grid whose origin is within 1e-4 deg of its own; the heights are moved to the elevation
  given in `geo origin`. Outside the grid the edge height is held (an event says so).
- `azos_sitl --terrain <dir>` sets the folder searched after `geo origin` (default
  `terrain_cache`).
- Every outcome is in the event log: grid loaded (size, height range), no grid for the origin,
  folder missing, corrupt files skipped, grid refused (wrong origin, bad file), aircraft off the
  grid and back.

The ground station also serves `local_config.json` (optional, gitignored, never committed):
`{"googleMapTilesKey": "<key>"}`. When the file is absent the simulator answers `{}`.

## Signals

Units: SI, angles in degrees, rates in deg/s, engine values in percent or deg C.

Aircraft truth, group `Aircraft (truth)`:

`sim.pos_n` m, `sim.pos_e` m, `sim.alt` m, `sim.vn` `sim.ve` `sim.vd` m/s, `sim.u` `sim.v` `sim.w`
m/s, `sim.tas` m/s, `sim.gs` m/s, `sim.phi` `sim.theta` `sim.psi` deg, `sim.p` `sim.q` `sim.r`
deg/s, `sim.nz` g, `sim.wow` (0/1), `sim.wind_n` `sim.wind_e` m/s, `sim.agl` m (skids above the
ground: the terrain grid, or flat ground at the origin's elevation).

Rotor and engines (truth), group `Rotor and engines (truth)`:

`sim.nr` %, `sim.thrust_kn` kN, `sim.power_kw` kW, `sim.tr_thrust_kn` kN,
`sim.eng1_n1` %, `sim.eng1_tot` degC, `sim.eng1_tq` %, `sim.eng1_running` (0/1), and the same
for `eng2`.

Actuators and blade pitch (truth), group `Actuators (truth)`:

`sim.act_fwd`, `sim.act_left`, `sim.act_right`, `sim.act_tail` (servo position, -1 to 1),
`sim.coll_deg`, `sim.lon_deg`, `sim.lat_deg`, `sim.tr_deg` deg, `sim.hyd1`, `sim.hyd2` bar.

Flight control computer, group `FCS` (from the first engaged lane):

`fcs.phase` (enum), `fcs.law` (enum), `fcs.hover` (enum `NONE`, `DECEL`, `HOLD`), `fcs.phi` `fcs.theta` `fcs.psi` deg, `fcs.p` `fcs.q` `fcs.r`
deg/s, `fcs.ias` m/s, `fcs.gs` m/s, `fcs.alt` m, `fcs.agl` m (height above ground: radar, flight-plan aerodrome elevation or held ground elevation; absent when unknown), `fcs.ra` m (radar height, absent above the radar's 400 m range), `fcs.agl_src` (enum `NONE`, `RADAR`, `PLAN`, `HELD`), `fcs.gnd_elev` m (ground elevation learned from the radar), `fcs.hdot` m/s, `fcs.vx` `fcs.vy`
m/s (forward and right ground speed in the heading frame), `fcs.nr` %,
`fcs.pilot_lon` `fcs.pilot_lat` `fcs.pilot_coll` `fcs.pilot_ped`,
`fcs.cmd_theta` `fcs.cmd_phi` `fcs.cmd_psi` deg, `fcs.cmd_hdot` m/s, `fcs.cmd_vx` `fcs.cmd_vy`
m/s, `fcs.cmd_alt` m, `fcs.out_coll` `fcs.out_lon` `fcs.out_lat` `fcs.out_ped`,
`fcs.servo_fwd` `fcs.servo_left` `fcs.servo_right` `fcs.servo_tail` (voted),
`fcs.eng1_state` (enum), `fcs.eng1_wf`, `fcs.eng1_abort` (enum), `fcs.eng1_relights`, `fcs.eng2_state`
(enum), `fcs.eng2_wf`, `fcs.eng2_abort` (enum), `fcs.eng2_relights`,
`fcs.cas_warn` `fcs.cas_caut` `fcs.cas_adv` (counts).

Lanes, groups `Lane A`, `Lane B`, `Lane C` (shown for A):

`laneA.engaged` (0/1), `laneA.health` (enum OK/DEGRADED/FAILED), `laneA.servo_fwd`
`laneA.servo_left` `laneA.servo_right` `laneA.servo_tail` (the lane's own command before
voting), `laneA.miscompare` (largest difference from the voted command), `laneA.cpu` % of the
minor frame, `laneA.claw_us` (control-law task time, microseconds), `laneA.overruns`.

Flight management, group `FMS` (from the first engaged lane):

`fms.phase` (enum), `fms.leg`, `fms.engaged` (0/1), `fms.dtg` m, `fms.eta` s, `fms.xte` m,
`fms.alt_tgt` m, `fms.alt_dev` m, `fms.spd_tgt` m/s, `fms.wpt_dist` m, `fms.go_arounds`.
