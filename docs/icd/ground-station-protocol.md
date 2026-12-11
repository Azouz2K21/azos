# ICD: simulator to ground station

Interface between the software-in-the-loop simulator (`azos_sitl`) and the browser ground
station (`groundstation/`). The ground station is test equipment, not airborne software.

## Transport

- The simulator serves the ground station's static files over HTTP on `http://localhost:8080/`.
  `--port N` uses port N and stops with an error when it is in use. Without `--port`, when 8080
  is in use, the simulator tries 8081, 8082, ... (`SRV_PORT_SEARCH` ports in all, 20), takes the
  first free one, prints `Port 8080 is in use: using port N.` and the address, and `--open`
  opens that address. With `--app` (started by the AZOS app) the search starts at 8090 instead
  (`APP_PORT_FIRST`, `APP_PORT_COUNT` ports: 8090 to 8099), because other programs come back to
  8080 (a WSL relay binds `127.0.0.1:8080` beside a program already there). A port counts as in
  use when another program holds it on any address: `127.0.0.1`, `[::1]` or the wildcard of
  either family, also when its bind does not exclude others (it could share the port, and
  `localhost` may resolve to `::1` first).
- Live data uses one WebSocket on `ws://<host>/ws`.
- Server to client: JSON text frames, and, only to a client that asked for it with
  `cam watch on`, the camera picture as binary frames ([Camera](#camera)).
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

`t` is simulation time in seconds (the IG Control timestamp of the CIGI link is the same clock).
`v` holds one number per schema signal: six significant digits, or two decimals from 100000 up
(`ST_NUM_FIXED_ABOVE`: positions far from the origin to the centimetre, as the IG gets them).

### `status` (4 Hz)

```json
{"type":"status","t":12.3,"paused":false,"speed":1.0,
 "crashed":false,"crash_reason":"","pause":{"by":""},
 "phase":"HOVER","law":"NORMAL",
 "modes":{"pitch":"TRC","roll":"TRC","yaw":"HDG HOLD","heave":"ALT HOLD",
          "ap":["ALT","HDG","HOVER"],"armed":[],"hover":"HOLD"},
 "sel":{"hdg":90.0,"alt":30.0,"spd":20.0,"wp_n":500.0,"wp_e":0.0},
 "lanes":[{"id":"A","engaged":true,"state":"OPERATE","health":"OK","pbit":"PASS",
           "impl":"float, parallel PI, forward Euler","cpu_pct":11.2,"max_exec_us":140,
           "overruns":0,"miscompares":0,"faults":0,"boots":1}],
 "engines":[{"id":1,"switch":"FLY","state":"FLY","abort":"NONE","relights":0},{"id":2,"switch":"FLY","state":"FLY","abort":"NONE","relights":0}],
 "fuel":{"valid":true,"qty_kg":412.6,"burn_kgh":238.4,"endurance_min":103.8,"low":false},
 "cas":[{"level":"WARNING","text":"ENG 1 FAIL","new":true,"why":"...","do":["..."],"source":"...","cause":"eng 1 flameout","fault":null,"values":[]},
        {"level":"CAUTION","text":"FCC LANE B","new":false,"why":"...","do":["..."],"source":"...","cause":null,"fault":null,"values":[]}],
 "advice":{"current":{"msg":0,"text":"ENG 1 FAIL","level":"WARNING","why":"...","do":["..."],"source":"...","cause":"eng 1 flameout","fault":null,"values":[]},"unack":1},
 "crash":{"crashed":false},
 "annunc":{"master_warning":true,"master_caution":false,"aural":"ENG 1 FAIL"},
 "maint":{"active":false,"ibit":"IDLE","ibit_progress":0,"rig":""},
 "injected":["ahrs B bias 10","fuel 2 pump","chip mgb on","bus can B ber 0.001"],
 "bus_cbit":[{"lane":"A","tests":[{"id":0,"name":"A429 parity rate","period_ms":1000,"last_s":12.000,
              "runs":12,"fails":0,"level":0,"detail":0}]}],
 "scenario":{"active":true,"id":"eng1_fail_cruise","name":"Engine 1 failure in cruise",
             "t":3.7,"pending":1,"next":11.3},
 "env":{"wind_from":230,"wind_speed":16,"turb":0.6,"shear":0.16,"gust_amp":10,"gust_period":5,
        "oat":15,"elev":0,"vis":3000,"cloud_base":400,"cloud_cover":0.95,"rain":0.8,"hour":17,
        "dens_alt":400,"sigma":0.962,"microburst":{"n":2739,"e":593,"radius":400,"speed":8}},
 "geo":{"lat":47.4479420,"lon":-122.3102760,"elev":119.10,"name":"KSEA RWY 16L","terrain":true},
 "os":[{"id":"A","state":"RUNNING"}],
 "bit":{"t":12.3,"lanes":[],"mce":[]},
 "pad":{"backend":"sdl","enabled":true,"connected":true,"active":true,
        "name":"DualSense Wireless Controller","kind":"PS5","conn":"usb","count":1,"error":""},
 "camera":{"on":true,"w":480,"h":270,"hz":10.00,"latency_ms":60.0,"baseline_m":2.00,"f_px":500.0,
           "seq":123,"t":12.300,"exp_ms":0.427,"gain":1.00,"mean":[94.0,93.8],"valid":[true,true],
           "fault":["none","none"],"noise":1.00,"frame_ms":9.50,"slice_ms":0.180}}
```

- `pause.by`: who paused the simulation while `paused`: `ig_menu` (the IG's menu is open),
  `ig_start_check` (the IG checks the start spot), `ground_station` (a page's PAUSE), `controller`
  (OPTIONS without the IG's menu), `command` (a scenario, the console); empty when running. The
  ground station shows a PAUSED banner with it and a RESUME button.
- `modes.hover`: phase of the automatic hover while HOVER is engaged in flight: `DECEL` (slowing
  down at 1.5 m/s^2) or `HOLD` (holding the position); `null` otherwise.
- `modes.armed`: always empty. Every AZOS autopilot mode engages when its button is pressed; none
  waits armed for a capture condition. The field is kept so that displays written for armed modes
  keep working.
- `lanes[].state`: `OFF`, `BOOT`, `PBIT`, `OPERATE`, `FAILED`, `HALTED`. `PBIT`, `OPERATE` and
  `FAILED` are the state the lane's software reports; `OFF` (lane powered off), `BOOT` (powered,
  software not running yet or no telemetry) and `HALTED` (stopped by its kernel) are the
  simulator's view of the processor ([control-law-design.md](../design/control-law-design.md)
  section 2.7).
- `lanes[].impl`: the name of the lane's control-law implementation without its lane tag ("A: ").
- `lanes[].boots`: the number of times the lane has started since the simulator started.
- `lanes[].health`: `OK`, `DEGRADED`, `FAILED`.
- `injected`: the failures in place, written as the command that injected them without
  `fault`, for example `act left bypass1`, `mce fwd A coil_open`, `mce tail C isense 5`.
- `cas[].level`: `WARNING` (red), `CAUTION` (amber), `ADVISORY` (cyan). Sorted most severe first.
- `cas[].new`: the warning or caution has not been acknowledged yet (it flashes).
- `annunc`: the cockpit annunciators as the lanes drive them through the HAL (not the P3 display
  path): `master_warning`, `master_caution` (lamps), `aural` (the alert text the aural generator
  sounds, or `null`). Press the lamps with `btn mw_ack` and `btn mc_ack`.
- `aural` (top level): the alert to say out loud, from the simulator's sequencer (`sim/aural.c`,
  H135 Helionix style: a warning is the attention tone and the voice, again every 5 s until
  acknowledged; a caution the chime and the voice, once; advisories are silent):
  `{"seq":7,"kind":"warning","text":"ENG 1 FAIL","clip":"eng-1-fail","warning":true,"player":"gs"}`.
  A new `seq` is a new sounding. `kind`: `warning`, `caution`, or empty before the first. `clip`: the voice file
  `aural/<clip>.wav` (`tools/gen_aural.py`). `warning`: a warning is unacknowledged. `player`:
  who plays it, `ig` (the image generator, connected with its sound on) or `gs` (this page,
  `js/aural.js`, one page only), so each alert is heard once.
- `cas[]` advice, `advice`, `crash`: see [Pilot guidance](#pilot-guidance).
- `engines[].state`: `OFF`, `CRANK`, `LIGHTOFF`, `ACCEL`, `IDLE`, `FLY`, `OEI`, `RELIGHT`,
  `SHUTDOWN`, `MOTOR`, `ABORT`, `FAILED`. The displays show it in words: `STARTING` for the three
  start states, `FLY (OEI)`, `STOPPING`, `ABORTED` (`engineWord` in `js/engines.js`).
- `engines[].abort`: reason of the last start abort: `NONE`, `SWITCH`, `CRANK`, `NO LIGHT`, `HOT`,
  `HUNG`, `TIMEOUT`. `engines[].relights`: automatic relight attempts since power-up.
- `fuel`: the fuel state the flight computer computes (source lane, HLR-FCS-163/168): `qty_kg`
  (filtered total of the three tank gauges), `burn_kgh` (filtered total of the two fuel-flow
  meters), `endurance_min` (usable fuel over the burn; `null` while the burn is below 20 kg/h or
  the quantity is invalid), `low` (the FUEL LOW caution condition: under 50 kg for 10 s, or a
  supply-tank low-level switch for 10 s). `valid` is false while a tank gauge is invalid or out of range.
- `injected`: one string per injected failure, in the words of its `fault` command without
  `fault` (sensor faults, `lane B halt`, `eng 1 flameout`, `fuel 2 pump`, `fuel main leak 150`,
  `oil mgb loss`, `chip eng1 on`, `freewheel 1 slip`, `vib tr on`, ...); bus faults as
  `bus <bus> <lane> <fault> [value]`. Sending `fault <first word> <second word> none` (for a
  bus fault `bus <bus> <lane> none`) removes it.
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
  the ground is flat at the origin's elevation). At start: the last origin set with `geo origin`
  from the ground station, kept in `geo_origin.cfg` next to the NVM folder (`--nvm`), else
  `47.46380`, `-122.30800`, `132`, `KSEA`; a `--scenario` with its own origin replaces it. The
  simulation library's own default (tests, `world_init`) is `52.0`, `5.0`, `0`, `AZOS pad`.

- `os`: the AZOS operating system of each lane (shortened in the example); see "OS view" below.
- `bit`: the built-in tests of each lane beyond `os` and `bus_cbit` (flight software PBIT, IBIT
  and CBIT, FCS faults, MCE BIT; shortened in the example); see "BIT view" below.
- `bus_cbit`: the continuous built-in test results of each lane
  (`docs/icd/avionics-buses.md` section 9). Each test has `id` (0-16), `name`, `period_ms`,
  `last_s` (simulation time of the last run), `runs`, `fails` (runs that failed), `level`
  (0 pass, 1 warning, 2 fail) and `detail` (the measured value or channel of the last
  non-passing run).
- `pad`: the game controller the simulator reads itself (see `pad` below). `backend`: `sdl`
  (built with SDL3) or `none`. `enabled`: native input allowed (not `--no-pad`) and switched on
  (`pad on`). `connected`: a controller is open. `active`: it has control of the cockpit
  inceptors (it takes control when a stick moves; an `in` command from the ground station takes
  it back). While `enabled` and `connected` are true the ground station does not read the
  gamepad itself, and sends `in` only while the keyboard flies. `kind`: `PS5`, `PS4`, `XBOX`, ...;
  `conn`: `usb` or `bluetooth`; `count`: controllers found; `error`: why there is none.
- `obstacles`: the obstacles of the simulated world, the collision and the scenario checks; see
  [Obstacles](#obstacles).
- `camera`: the forward stereo cameras (sim/camera.h); see [Camera](#camera).
- `ig`: the image generator link over CIGI 3.3 (`enabled`, `connected`, `addr`, `fps`, `hot`,
  `origin`, ...); fields in `docs/icd/cigi-ig.md`, "Simulator commands and status".
- `app`: the AZOS app host (monitors, app settings, the IG process it started); see
  [AZOS app](#azos-app).

### `bus` (5 Hz, only while a client watches a lane with `bus watch`)

```json
{"type":"bus","t":12.3,"lane":"B",
 "buses":[{"name":"can","kind":"CAN","load":0.2215,"fps":1920.0,"frames":23040,"errors":0,"fault":""}],
 "can":[{"name":"CAN-A","kbps":1000,"tec":0,"rec":0,"bus_off":false,"tx_queue":0,"load_design":26.9},
        {"name":"CAN-B","kbps":500,"tec":0,"rec":0,"bus_off":false,"tx_queue":0,"load_design":43.6}],
 "msgs":[["adc","242","total pressure","rx",4,-1,"OK",""],
         ["canb","0A4A0E81","engine data 3, ENG 1","rx",2,1968,"OK",""],
         ["canb","09720F81","route segment","rx",1,5904,"OK","route 3: 3 waypoints"]],
 "ids":[{"count":1968,"rate":160.0,"f":[12.2969,"can","08DA0801","FC 16 BA E2",4,"servo command 0: position -0.54 ...",0]}],
 "log":[[12.2969,"can","08DA0801","FC 16 BA E2",4,"servo command 0: position -0.54 ...",0]],
 "hal_faults":[{"code":"0x0201","name":"CAN E2E CRC","count":3}],
 "hal_log":[{"t":12.1,"code":"0x0201","name":"CAN E2E CRC","sev":1,"src":2,"file":"hal_sitl_bus.c",
             "func":"can_drain","line":812,"detail":4}],
 "cbit":{"lane":"B","tests":[...]}}
```

- `buses`: one entry per bus of the lane (`ahrs`, `adc`, `ra`, `gnss`, `wrap`, `can` (CAN-A, the
  actuator bus), `canb` (CAN-B, the engine and airframe bus), `ccdl`, `imu`, `ain`, `mag`, `i2c`,
  `board`, `din`, `cane` (CAN-E, the engine bus to the engine control units,
  [engine-bus.md](engine-bus.md))). `load` is the fraction of the bus time used in
  the last second. `fps` is frames per second. `frames` and `errors` count since start-up.
  `fault` is the injected fault, or empty.
- `can`: the lane's three CAN controllers (CAN-A, CAN-B, CAN-E): bit rate, transmit and receive error
  counters, bus-off, frames waiting to be sent, and the bus's worst-case design load in percent
  (`docs/icd/avionics-buses.md`, "Bus load").
- `msgs`: every catalogue label and CAN message instance of the lane as its HAL sees it,
  `[bus, id, name, direction, age ms, accepted count, status, info]`. `age` is -1 before the
  first one; `count` is -1 where the HAL does not count (ARINC 429, sent messages). `status`:
  `OK`, `NONE` (never received), `STALE` (older than its timeout), `SSM` (failure warning or
  test), `NCD`, `INVALID` (the node's valid flag is clear), `REJECT` (frames rejected by the
  end-to-end check in a row) or `TX` (sent by the lane). `info`: the maintenance word's page and
  failure bits, the route assembled (or "no route loaded"), or the reject count.
- A frame is `[t, bus, id, hex, length, decoded, error]`. `id` is the octal label (ARINC 429),
  8 hex digits (CAN), `<lane> ch<n>` (CCDL), `<addr>:<reg>` (I2C) or `CS<n>` (SPI). `error`
  is 1 for a frame received with an error (parity, error frame, bad FCS).
- `ids`: the latest good frame of each identifier on this lane, with its count and rate.
- `log`: at most 250 frames of this lane recorded since the last message.
- `hal_faults`: the lane's HAL bus fault counters (non-zero only).
- `hal_log`: the newest 24 HAL fault records (time, code, severity, source, file, function,
  line, detail).
- `cbit`: the lane's CBIT results, as in `status.bus_cbit`.

`mission` (flight management, from the first engaged lane):

```json
"mission":{"phase":"CRUISE","route":"OK","reason":"route loaded in every lane","route_id":3,
           "why":"","why_text":"","leg":1,"n":3,"engaged":true,"avail":true,"oei":false,"turn":false,"gates":false,
           "unstable":false,"hold":false,"fix":false,"go_arounds":0,"dtg":10272,"eta":270,
           "xte":-0.4,"alt_tgt":309.4,"alt_dev":0.2,"spd_tgt":50.0,"wpt_dist":4120,"crs":101.3,
           "tod":4980,"draft":3,
           "uploaded":{"id":3,"elev":9.4,"crc":"5c1e09a2","ref":{"lat":45.5887000,"lon":-122.5975000},
                       "obst":{"id":3,"n":0,"crc":"7a1b2c3d"},
                       "wpts":[{"n":1149.0,"e":5297.0,"alt":300.0,"spd":50.0,"type":"flyby",
                                "lat":45.5989930,"lon":-122.5295580,"alt_msl":309.4,"msa":null}],
                       "terrain":{"km":10.3,"off_km":0.0}},
           "terrain_check":true,"msa":{"leg":720,"min":720,"below":false},"go_around":null,
           "fuel":{"dest":118.4,"reserve":91.7,"low":false},
           "plan":{"token":7,"km":541.9,"terrain":true,"covered":true,"safe":false,"worst":0,"short":2872,
                   "msa_max":3210,"climb_grad":0.0533,"mass":2700,"oat":15.0,"perf_ok":false,"spd_ok":60,
                   "corridor_km":8.0,"margin_min":5,"grad_min":0.0330,
                   "climb":{"margin":40,"at_km":1.0,"terrain":41,"alt":89,"len_km":5.7},
                   "descent":{"margin":29,"at_km":0.3,"terrain":2,"alt":56,"len_km":3.3},
                   "hover_dep":{"trim":true,"alt":36,"tas":0.0,"vs":0.0,"torque":62.1,"power_kw":537,
                                "avail_kw":674,"margin":20.4,"ff_kgh":278.1},
                   "hover_dest":{"...":"as hover_dep"},"climb_top":{"...":"as hover_dep"},
                   "fuel":{"taxi":13.9,"trip":410.8,"approach":12.3,"reserve":91.7,"required":528.8,
                           "onboard":556.8,"margin":28.0,"landing":119.7,"time_s":8100,"reserve_min":30,"ok":true},
                   "legs":[{"km":539.90,"crs":320.0,"spd":75.0,"level":338,"entry":36,"land":false,"cover":1.000,
                            "msa":3210,"terrain":2608,"t_lat":34.81204,"t_lon":-119.18617,"mtn":true,"clr":600,
                            "low":true,"climb_km":5.7,"climb_short":false,"fuel":584.2,"cruise":{"...":"as hover_dep"}}]},
           "terrain_job":{"state":"running","done":12,"total":63,"text":"patch 13 of 63, 96 tiles downloaded","runs":1}}
```

- `phase`: `PREFLIGHT`, `TAKEOFF`, `CLIMB`, `CRUISE`, `DESCENT`, `APPROACH`, `LANDING`, `LANDED`,
  `GO_AROUND` (`---` without telemetry).
- `route`: `NONE`, `OK` (loaded in every lane), `PENDING` (waiting for the other lanes to agree),
  or a rejection: `CRC`, `COUNT`, `VALUE`, `TYPE`, `LAND` (the landing point must be the last
  waypoint, and only the last), `LEG` (two waypoints closer than 50 m), `FINAL` (final leg
  shorter than 500 m), `MISMATCH` (the lanes hold different routes), `TERRAIN` (a leg is flown,
  or entered, below the minimum safe altitude it declares, HLR-FCS-255). `reason` says it in
  words, with the waypoint (from 1). `VALUE` includes a position beyond 89 deg of latitude, a
  waypoint more than 4000 km from the route's reference point and a leg longer than that.
- `why`: why the FMS is not engaged: the reason the last press of the FMS button was refused, or
  the FMS dropped out (HLR-FCS-216); empty while engaged or before any press. `route` (no route
  loaded in every lane; `why_text` gives the route state), `law` (not the NORMAL law), `nav` (no
  valid velocity or attitude), `coll` (the collective is not in the hold detent), `cyclic` (the
  stick is out of centre), `pedals` (the pedals are pushed). `why_text` says it in words. The
  MISSION tab shows it next to ENGAGE with the remedy for the input in use.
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
- `terrain_check`: `route terrain on`: uploads carry the minimum safe altitude of every en-route
  leg. `msa` (or `null`: the active leg declares none, or no telemetry): the active leg's minimum
  (`leg`, m above mean sea level), the minimum that applies now (`min`: the lowest of it, the
  climb-out line and the approach path; 0 when none applies) and `below` (the BELOW MSA caution,
  HLR-FCS-257).
- `go_around` (or `null`: not in a go-around): the go-around flown (HLR-FCS-340 to 343): `way`
  (`right` or `left`: its racetrack's side; `straight`: no racetrack clear, climbing straight
  ahead to a safe altitude and hovering, the FMS GA STRAIGHT caution), `near` (the racetrack's
  re-entry fix is 2 km out, not 3 km) and `terrain` (false: the route has no go-around terrain
  minimum, so the racetrack was checked against the obstacles only). The ground station shows it
  after the phase, for example `GO_AROUND LEFT 3 km, terrain not checked`.
- `fuel` (or `null`: no prediction, HLR-FCS-258): the usable fuel the flight computers predict
  at the destination (`dest`, kg), the final reserve (`reserve`, kg: 30 minutes of the cruise's
  fuel flow) and `low` (the DEST FUEL LOW caution).
- `plan` (or `null`): the simulator's plan of the draft, made by `route plan` and at every
  upload ([mission-planning.md](../design/mission-planning.md)). `token`: the number given with
  `route plan`; `km`: length from the aircraft; `terrain`: a terrain grid is loaded; `covered`:
  every en-route leg has a minimum (the grids hold its corridor of `corridor_km` either side);
  `safe`: covered and no leg below its minimum; `worst`: the leg farthest below (from 0, -1:
  none) and by how much (`short`, m); `msa_max`: the highest minimum (m above mean sea level);
  `climb_grad`: the climb gradient planned on the first leg (the FMS's climb rate over its climb
  speed `climb_spd`, m/s), `grad_min` the gradient of the flight computers' climb-out line; `mass` (kg) and `oat` (deg C at the field): what the
  performance was computed at; `perf_ok`: every condition trims with `margin_min` per cent of
  power in hand; when a cruise does not, `spd_ok` is the fastest ground speed at which it does
  (m/s, 0: none, or not needed). `go_around` (or `null`: the grids do not hold its area, or no
  landing point): the go-around terrain minimum sent as the landing point's `msa` (`msa`, m above
  mean sea level), the highest terrain under the racetracks (`terrain`) and the half width of the
  area checked either side of the final (`half_km`). `climb` and `descent` (or `null`: not covered): the least margin of the
  climb-out and of the approach path over the terrain (`margin`, m, negative: terrain in the
  way), where (`at_km` from the departure or the landing point), the terrain and the path there
  (m above mean sea level) and the length checked. A performance condition (`hover_dep`,
  `hover_dest`, `climb_low` and `climb_top`: the climb at the climb speed leaving the departure
  and arriving at the highest level, a leg's `cruise`; `null` when not computed): `trim` (the model holds
  it), altitude, true airspeed, vertical speed, torque of each engine (%), power required and
  available (kW, both engines), `margin` (% of the power available) and fuel flow (kg/h, both
  engines). A leg: length, course in the simulator's frame, speed, the altitude it is flown at
  (`level`) and entered at (`entry`), `land` (the approach: no minimum), `cover` (part of its
  corridor the grids hold), and with a minimum `msa`, the terrain that sets it (`terrain`, m
  above mean sea level, at `t_lat`, `t_lon`), `mtn` (mountainous: `clr` is 600 m, else 300 m),
  `low` (flown or entered below it); `climb_km` the distance its climb takes and `climb_short`
  when that is more than the leg; `fuel` the fuel of the leg (kg). The plan's `fuel` (or `null`
  when a condition could not be trimmed): the take-off allowance (`taxi`), the en-route legs
  (`trip`), the landing leg and hover (`approach`), the final reserve (`reserve`, for
  `reserve_min` minutes at the last cruise's fuel flow), their sum (`required`), the usable fuel
  on board (`onboard`), `margin` (negative: short), the fuel at the landing (`landing`), all in
  kg, the flight time (`time_s`) and `ok`.
- `terrain_job`: the terrain build (`terrain build`): `state` (`idle`, `running`, `done`,
  `failed`), steps `done` of `total`, `text` (the last progress line, the result or the reason of
  a failure) and `runs` (builds started).
- `draft`: waypoints entered with `route add` or `route addgeo` and not uploaded yet.
  `uploaded`: the last route sent to the lanes or `null`: upload number, reference elevation
  (`elev`, m above mean sea level) and reference point (`ref`, deg WGS-84: the simulator's
  origin), CRC, and the waypoints. The route goes up as WGS-84 position codes
  ([avionics-buses.md](avionics-buses.md) section 3, route segments); each waypoint is given as
  uploaded (`lat`, `lon` in deg, `alt_msl` in m, `msa`: the minimum safe altitude of the leg to
  it in m above mean sea level, at the landing point the go-around terrain minimum, or `null`
  when none is declared) and in the simulator's frame
  (`n`, `e` in m from the origin, `alt` in m above the reference elevation). Its `obst` is
  the obstacle list sent with it on the mission data loader's obstacle segments (upload number,
  that of the route; obstacle count; CRC-32 of the list, [avionics-buses.md](avionics-buses.md)
  section 3, obstacle segments). Its `terrain`: the route's length from the aircraft (`km`) and
  how much of it is off the simulator's terrain grids (`off_km`, checked every 500 m at the
  upload; an event says it when 0.5 km or more). The MISSION tab then gives the
  `tools/build_terrain.py --route=...` command that makes grids along the route.
- `fms`: the path the flight computers fly round the obstacles (written by `sim/fms_path.c` from
  the FMS telemetry of the same lane; design in
  [obstacle-avoidance.md](../design/obstacle-avoidance.md) section 8):

```json
"fms":{"plan":"READY","plan_err":"NONE","path_leg":2,"path_n":6,"path_crc":"9e04c1d2","obst_n":1,
       "prox":0,
       "path":[{"n":0.0,"e":1471.0,"alt":100.0,"spd":20.0,"type":"flyby","wpt":0,"flags":["avoid"]},
               {"n":0.0,"e":4500.0,"alt":0.0,"spd":20.0,"type":"land","wpt":1,"flags":[]}],
       "plan_cfg":{"margin_m":25.0,"vclear_m":15.0,"climb_max_m":300.0,"avoid_spd":20.0,
                   "land_clear_m":25.0,"prox_m":15.0,"roof_solid":true}}
```

  - `plan`: `OFF` (no route), `PLANNING` (waiting for the route's obstacle list, then planning;
    the FMS cannot be engaged), `READY`, `FAILED` (no path: see `plan_err`), `HOLD` (the FMS
    stopped in a hover: no path in flight, or an obstacle too close).
  - `plan_err`: why the last plan failed: `NONE`, `GOAL` (a waypoint, or the landing point's
    descent column, inside an obstacle's margin), `NO_PATH` (no way round or over), `FULL` (the
    path needs more than 48 points), `WORK` (planning limit reached). `FAILED` with `NONE` means
    the obstacle list of the route never came (fault FMS OBST MISSING).
  - `path_leg`: index in `path` of the point flown to; `path_n`: points in the path; `path_crc`:
    its CRC-32 (the lanes compare it); `obst_n`: obstacles in use.
  - `prox`: the obstacle too close (closer than `prox_m` beside it and below its top plus 10 m),
    as its index in the uploaded list plus 1; 0 for none. It shows the caution OBSTACLE.
  - `path`: the points flown to, after the start (the present position or the departure), each
    with its position (m from the route origin), altitude (m above the origin elevation), ground
    speed on the leg to it (m/s), type, the route waypoint it is or leads to, and its flags:
    `avoid` (added round an obstacle), `climb` (at a raised altitude over obstacles), `hold`
    (end of a climb: no descent before it), `final` (start of the final approach chosen),
    `steep` (hover above the landing point, then a vertical descent), `slow` (speed reduced to
    `avoid_spd` before an avoidance point). The flight computers send the path 8 points every
    0.5 s; `path` is `null` until every page of the present path has been seen (at most 3 s).
    Without obstacles the path is the route itself.
  - `plan_cfg`: the planner's settings: lateral margin round every obstacle, vertical clearance
    over a top, highest altitude a path may climb to (m above the origin), speed near
    obstacles, the clear radius needed round the landing point's descent column, the proximity
    distance, and `roof_solid` (an obstacle with a gap under it is treated as solid down to the
    ground: the FMS never flies under it).
- `sensed`: the sensed obstacles the flight computers keep from the vision computer's reports
  (written by `sim/vision_unit.c` from the same lane's telemetry, one obstacle per 0.5 s in turn;
  design in [sensed-obstacles.md](../design/sensed-obstacles.md)):

```json
"sensed":{"n":1,"tracks":2,"seen":true,"fail":false,"ahead":true,"valid":true,"cams":true,
          "lidar":true,"lidar_fail":false,"boxes":[{"id":4,"n":2.1,"e":1801.5,"hl":24.0,"hw":31.5,"hdg":0.0,"top":462.0,"open":true}]}
```

  - `n`: obstacles kept; `tracks`: identities followed (seen, not yet or no longer kept).
  - `seen`: a valid report has been voted (the unit is fitted and has worked); `fail`: VISION
    FAIL; `ahead`: OBSTACLE AHEAD from a sensed obstacle; `valid`: the last report voted said
    valid; `cams`: it had both camera bits and the alignment bit (the cameras are available);
    `lidar`: it had the lidar bit (the obstacle lidar is available); `lidar_fail`: LIDAR FAIL as
    the crew is told (not while no report at all is voted: then VISION FAIL alone; HLR-FCS-361
    to HLR-FCS-363).
  - `boxes`: each kept obstacle gathered so far: its identity, centre (m from the simulator's
    origin), half length and half width (m), heading of the length axis (deg from the
    simulator's north), top (m above mean sea level) and `open` (its top was never seen: it was
    raised by 300 m). The map draws them dashed orange with their identity and top.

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
  "frame_overruns":0,"deadline_misses":0,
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
  the last major frame in 0.1 %; `load_max`, `cpu_max`: largest share. `frame_overruns`: ticks
  that came while the previous tick's work was running; `deadline_misses`: ticks whose work
  ended more than the frame deadline (50 ms) after the backplane released them, in real time
  (HLR-AZOS-070, [os-timing.md](../design/os-timing.md)).
- `procs[]` follow `os_config.processes`; times in us, stack in bytes; `on`: released.
- `cbit[]` follow `os_config.cbit`: verdict `NOT_RUN`, `PASS`, `FAIL`, `UNAVAILABLE`; `period`
  in ticks; `cycles` full-coverage cycles and `cycle_us` the time of the last one; `coverage` in
  bytes (RAM, CODE, CONFIG) or checks; `detail` of the last failure.
- `flog.latest`: the newest RAM fault records (at most 12), `nvm_latest` the newest records kept
  in non-volatile memory (at most 6; they survive a lane reset and carry only the CRC-16 of the
  function name: `func` is empty). The ground station gives the name of such a record from its
  `file` and `func_crc` with the table `groundstation/js/func_names.js`, generated from the
  source files of the AZOS file table by `tools/gen_func_names.py` (`--check` in CI); a CRC
  that is not in the table is shown as `crc 0x....`. `src` = lane << 12 | partition << 8 | process (partition 15: the module,
  process 255: none). Severities: `INFO`, `ADVISORY`, `CAUTION`, `WARNING`, `FATAL`.

### BIT view: `bit_config` (sent on connect)

Names for the BIT tab (`sim/bit_json.c`):

```json
{"type":"bit_config","fcs_faults":[[1,"PBIT CPU"],[2,"PBIT RAM"],[20,"SENSOR"],[100,"MCE CMD TIMEOUT"]],
 "pbit_steps":["CPU","RAM","ROM","CONFIG","NVM","WDG","IO","CCDL","SENSORS","DONE"],
 "ibit_steps":["PRESSURE","STROKE","CHANNELS","ENGAGE","MEMORY","DONE"],
 "bus_tests":["A429 parity rate","A429 SSM rate","..."]}
```

- `fcs_faults`: code and name of every FCS fault code the flight software names
  (`fcs_fault_name`, the names of the maintenance fault log). Codes without a name are left out.
  FCS fault codes are 16-bit (codes 300 and above exist); codes below 512 are listed.
- `bus_tests`: the bus CBIT tests by `id`, as in `bus_cbit`.

### BIT view: `bit` in `status`

What the BIT tab needs beyond `os` (kernel CBIT and fault log) and `bus_cbit`. The simulator
tracks it after every step; counts are since the simulator started.

```json
"bit":{"t":312.540,"hw_us":312540000,
 "lanes":[{"id":"A","run":true,"boots":1,
   "pbit":{"v":"PASS","step":"DONE","fault":0,"runs":1,"fails":0,"t":0.843},
   "ibit":{"v":"IDLE","step":"PRESSURE","progress":0,"runs":0,"fails":0,"t":null},
   "cbit":{"runs":24800,"t":312.533},
   "faults":[{"code":200,"detail":34,"active":true,"logged":true,"n":1,"t":267.629,
     "occ":1,"last_frame":53420,"last_s":267.100}],
   "bus":[{"test":4,"code":"0x0706","name":"CBIT CAN bus-off","t_us":311700000,"detail":256}],
   "kernel":[{"test":7,"code":71,"ram":0,"nvm":1,"t_us":181250000,"detail":1}]}],
 "mce":[{"act":"fwd","ch":[{"state":"ENGAGED","powered":true,"bits":0,"fails":0,"t_fail":null,"t_run":312.500}]}]}
```

- `t`: simulation time of the message (s), the clock of every other `t` here; `hw_us`: the
  lanes' hardware timer (us, 32 bits, wraps), the clock of `bus_cbit[].tests[].last_s` and
  `bus[].t_us`.
- `lanes[].run`: the lane is powered and running (otherwise `pbit.v` and `ibit.v` are `---`).
  `boots`: boots since the simulator started.
- `pbit`, `ibit`: the flight software's power-up and initiated BIT. `v`: `IDLE`, `RUNNING`,
  `PASS`, `FAIL`; `step`: the step running or reached (`bit_config`); `fault` (PBIT): the FCS
  fault code of the first failing check, 0 for none; `progress` (IBIT): %; `runs`: results
  (PASS or FAIL) seen; `fails`: of them FAIL; `t`: time of the last result, `null` for none.
- `cbit`: releases of the flight software's CBIT process (partition P2) in this boot, and the
  time of the last one.
- `faults`: every FCS fault (16-bit code and detail, as in the maintenance fault log) seen since the
  simulator started. `active`: now; `logged`: queued for the lane's NVM fault log in this boot;
  `n`: activations seen; `t`: the last one. A fault set and cleared within one frame counts once,
  when it is first logged. `occ`, `last_frame`, `last_s`: the flight software's own count and
  time while the fault is in its P2 fault table (`fcs_fault_entry_t`: detections since P2
  started, each re-detection after a clear counted; the P2 frame of the last one, and that frame
  in seconds of P2 uptime), the `COUNT` and `LAST T+` of `maint <lane> status`; `null` when the
  lane is not running or the fault is not in the table. The BIT tab shows `occ` and `last_s`
  when known, else `n`.
- `bus`: the newest records of the lane's bus driver fault log that come from a CBIT test (at
  most 8, newest first): `test` (the `bus_cbit` test `id`), `code`, `name`, `t_us`, `detail`.
- `kernel`: for each AZOS CBIT test (`test` as in `os_config.cbit`) whose fault (`code`,
  `AZOS_FLT_CBIT_RAM` + `test`) has records in the lane's fault logs: how many in the RAM log
  (`ram`) and in the NVM log (`nvm`, kept across lane resets), and the newest one's `t_us` (lane
  time of the boot that wrote it) and `detail`. `os.flog` gives only the newest records of each log.
- `mce[]`: each actuator's MCE channels, in lane order. `state`: `TEST`, `STANDBY`, `ENGAGED`,
  `FAILED`, or `OFF` when unpowered; `bits`: the `HAL_MCE_BIT_*` word; `fails`: BIT bits that
  came on; `t_fail`: the last one; `t_run`: the channel's last status word (its BIT runs
  continuously).

### `pad` (30 Hz)

The game controller and the feedback the simulator computes for it (`sim/pad_*.c`,
`docs/controller.md`). Sent whether or not a native controller is open, so the ground station
can play the rumble through the browser.

```json
{"type":"pad","backend":"sdl","enabled":true,"connected":true,"active":true,
 "name":"DualSense Wireless Controller","kind":"PS5","conn":"usb","count":1,"error":"",
 "caps":{"rumble":true,"rgb":true,"player":true,"trig_rumble":false,"ds5":true},
 "in":{"lon":0.000,"lat":0.120,"coll":0.540,"ped":0.000},
 "raw":{"ax":[0.000,0.000,0.136,0.000,0.000,0.000],"btn":0},
 "rumble":{"lo":0.081,"hi":0.212},
 "fx":{"seat":0.0,"rotor":0.05,"drive":0.03,"etl":0.0,"vrs":0.0,"stall":0.0,"turb":0.0,"engine":0.0,
       "ground":0.0,"failures":0.0,"soft_stop":0.0,"detent":0.0,"shaker":0.62},
 "trig":["vibrate 4","vibrate 4"],"trig_rumble":[0.27,0.27],
 "led":{"rgb":[0,48,64],"player":14,"mute":false},
 "cue":{"valid":true,"stop":0.712,"detent":0.500,"shaker":0.386,"src":1,"stop_src":2,"oei":false,"push":0.0},
 "pattern":null,"cam":3,"glance":1,
 "list":[{"name":"DualSense Wireless Controller","kind":"PS5","open":true}],
 "settings":{"intensity":0.70,"native":true,"coll":"stick","pedal_feel":2,"calm":[0,48,64],"select":"",
             "fx":{"seat":true,"rotor":true,"...":true},"out":{"triggers":true,"lightbar":true,"player_leds":true,"mute_led":true}}}
```

- The fields of `status.pad`, then `caps`: what the open controller can do (`ds5`: adaptive
  triggers and mute LED).
- `in`: inceptors from the controller mapping (what it writes to the cockpit while `active`);
  `raw`: axes (left X, left Y, right X, right Y down positive, L2, R2 0..1) and buttons (bit i:
  W3C standard-mapping button i).
- `rumble`: low-frequency (heavy) and high-frequency (light) motor levels 0..1 after the
  intensity; `fx`: each effect before the intensity. `trig`: left and right trigger effects
  (`off`, `resist <1..8>`, `resist zones`, `vibrate <1..8>`); `trig_rumble`: trigger motors of
  controllers that have them. `led`: lightbar colour, player LEDs (bits 0..4; lanes A, B, C on
  bits 1, 2, 3), mute LED.
- `cue`: the tactile cue the lanes drive through the HAL (median of the lanes): soft stop and
  detent positions on the lever (0..1; stop 1 none, detent negative none), shaker level,
  shaker sources `src` (bits: 1 bank, 2 pitch, 4 speed, 8 low rotor speed, 16 vortex ring),
  soft-stop limit `stop_src` (0 none, 1 torque, 2 TOT, 3 N1), `oei` (one-engine-inoperative
  limits), `push` (how far the cockpit lever is beyond the soft stop, 0..1).
- `pattern`: the failure or event pattern playing, or `null`. `cam`: counts R1 presses on the
  native controller (the ground station changes the camera when it changes). `glance`: counts
  D-pad left presses (the ground station's cockpit view glances at the panel, or back, when it
  changes).
- `list`: the controllers found; `settings`: as kept in `controller.cfg` in the NVM folder.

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
{"type":"maint_reply","lane":"A","lines":["FAULT LOG 3 RECORDS, POWER CYCLE 2",
 "#3 PC2 T+0.01s 31 LANE VOTED OUT CAUTION DETAIL 0 PBIT",
 "  SRC A/P2/9 FILE apps/fcs/src/fcs_health.c LINE 501 FUNC 0xE1E0", "...", "END"]}
```

The lines of the selected lane's maintenance port (`maint <lane> <command>`), as the flight
software writes them (`apps/fcs/src/fcs_maint.c`, at most 95 characters each). The reply to
`faultlog`: the number of records and the power cycle, then the newest 20 records of the lane's
NVM fault log (newest first, [avionics-buses.md](avionics-buses.md) "NVM fault log"), each on
two lines, then `END`:

- `#<seq> PC<power cycle> T+<s>s <code> <name> <severity> DETAIL <detail> <phase>`: sequence
  number, power cycle and time since that power-up (10 ms resolution) of the record, the FCS
  fault code and its maintenance message (`maint` in `faults/fcs.ini`), the severity of the
  catalogue (`INFO`, `ADVISORY`, `CAUTION`, `WARNING`, `FATAL`), the detail and the flight
  phase; `CORRUPT RECORD` when the record's CRC is wrong (no second line then).
- `  SRC <lane>/<partition>/<process> FILE <path> LINE <line> FUNC 0x<crc>`: the site of the
  detection: source (lane letter, `P<n>` or `MOD` for the module, process number, left out
  for none), source file, line and the CRC-16 of the function name (the record keeps only the
  CRC). The MAINT tab shows the function name after `FUNC` from `groundstation/js/func_names.js`
  (`tools/gen_func_names.py`), the CRC in brackets.

`status` lists each tracked fault as `ACTIVE|INACTIVE <name> (<code>/<detail>) COUNT <n> LAST
T+<s>s`: occurrences since the lane started and the time of the last one.

### `event`

```json
{"type":"event","t":12.3,"level":"INFO","text":"Lane B disengaged: output miscompare"}
```

`level` is `INFO`, `WARN` or `ALERT`, or a state note of the pilot guidance: `NOTE` (something the
pilot did took effect) or `REFUSED` (it did not, with the reason); see
[Pilot guidance](#pilot-guidance).

## Client to server

| Command | Meaning |
| --- | --- |
| `in <lon> <lat> <coll> <ped>` | Pilot inceptors. `lon`, `lat`, `ped` in [-1, 1], `coll` in [0, 1]. Stick forward, stick right and right pedal are positive. Sent at 50 Hz while the page has focus. |
| `btn <name>` | Momentary button: `ap_alt`, `ap_hdg`, `ap_spd`, `ap_nav`, `hover`, `auto_to`, `auto_land`, `ap_off`, `fcc_reset`, `ibit`, `mw_ack` (MASTER WARNING lamp), `mc_ack` (MASTER CAUTION lamp), `fms` (flight management: engage with a route loaded, the collective in its detent; press again to disengage) |
| `ap next` | The next autopilot mode, without the panel (the controller's D-pad right, the image generator's menu). In flight, in this order: ALT, HDG, SPD (only while the forward-flight law flies), HOVER, AUTO LAND, then autopilot off; ALT, HDG and SPD hold what the aircraft has now. On the ground: AUTO T/O. Not used while the mission flies or AUTO T/O climbs. With the simulator's game controller in use its lever goes to the hold detent first and the button follows 0.5 s later (as `route engage`). The flight computers decide whether the mode engages; the result is a state note |
| `ap hold <alt\|hdg\|spd>` | Set the selection to the present altitude, heading or forward speed (as `sel`) and engage the mode when it is not engaged |
| `sw eng1 <OFF\|IDLE\|FLY>` | Engine 1 control switch (same for `eng2`) |
| `sw maint <ON\|OFF>` | Ground maintenance switch |
| `sw rbrk <ON\|OFF>` | Rotor brake lever: applied or released. On the ground with both engines off and below 50 % NR it stops the rotor in 20 to 40 s; with an engine on, above 50 % NR or in flight it raises ROTOR BRAKE, and against a turning rotor the disc overheats (damaged at 350 deg C, pads destroyed at 650 deg C). Released at every start |
| `sw law <AUTO\|DIRECT>` | Pilot selection of direct law |
| `sw lane <A\|B\|C> <ON\|OFF>` | Lane power switch. It acts behind the lane's hold-up reservoir: OFF stops the lane at once, without the orderly shutdown of a lost bus (`fault elec ...`) |
| `sel hdg <deg>` / `sel alt <m>` / `sel spd <m/s>` | Autopilot references |
| `sel wp <north_m> <east_m>` | Navigation waypoint |
| `route clear` | Empty the route being entered (the draft) |
| `route add <north_m> <east_m> <alt_m> <speed_mps> [flyby\|flyover\|hover\|land]` | Append a waypoint to the draft: north and east of the origin, altitude above the origin elevation, ground speed on the leg to it, type (fly-by when omitted). At most 16; the last must be the landing point (`land`). `alt` may be `gnd`: the ground under the point (terrain, or the origin's elevation), for a landing point picked on the map |
| `route addgeo <lat_deg> <lon_deg> <alt_msl_m> <speed_mps> [type] [msa_m\|none]` | The same by WGS-84 latitude and longitude (within 89 deg of latitude), with the altitude above mean sea level (or `gnd`) and, after the type, the minimum safe altitude of the leg to the waypoint in m above mean sea level (`none`, or left out: none declared). The MISSION tab uploads with it: the route does not depend on the simulator's frame |
| `route activate` (or `route upload`) | Upload the draft to the three lanes as WGS-84 positions (scaled integers), with a new upload number, the simulator's origin as the route's reference point, the field elevation (`env elev`) as its elevation and a CRC-32, and the obstacle list with the same number ([Obstacles](#obstacles)) |
| `route load <n,e,alt,spd[,type]> ...` | Clear, add every waypoint and upload, in one line |
| `route terrain <on\|off>` | On: every upload carries the minimum safe altitude of each en-route leg, computed from the terrain grids (the highest terrain within 8 km plus 300 m, 600 m over mountains; [mission-planning.md](../design/mission-planning.md)), and a route whose corridor the grids do not hold is not uploaded (the command is refused, with a WARN event). Off (the default): no minima are added; one given with `route addgeo` goes up as given. The MISSION tab sends it before every upload (TERRAIN CHECK) |
| `route plan [number]` | Plan the draft: minimum safe altitudes, climb-out, descent and performance, reported in `status.mission.plan` with the number (0 to 4294967295) as its `token`. Nothing is uploaded |
| `terrain build` | Build the terrain grids along the draft (the uploaded route when the draft is empty), from the origin through where the aircraft stands: the simulator runs `tools/build_terrain.py --route` in the background (free AWS Terrain Tiles, kept in the terrain folder) and reports it in `status.mission.terrain_job`; when it is done the grids are loaded. Refused without a route or a terrain folder, or while a build runs |
| `terrain cancel` | Stop the build this simulator started |
| `terrain reload` | Load the grids of the present origin from the terrain folder again |
| `route engage` | Press the FMS button (same as `btn fms`). With the simulator's game controller in use and its lever out of the hold detent, the lever goes to the detent first (as triangle [Y]) and the button is pressed 0.5 s later (`SIM_MISSION_ENGAGE_DELAY_S`), so one ENGAGE is enough |
| `route corrupt [A\|B\|C]` | Fault injection: upload with a corrupted CRC in every lane, or in one lane (the lanes disagree) |
| `fault <sensor> <lane> <mode> [value]` | Sensor fault. `sensor`: `imu`, `ahrs`, `air`, `radalt`, `gnss`, `incept`, `lvdt`, `nr`. `lane`: `A`, `B`, `C`. `mode`: `none`, `freeze`, `bias`, `noise`, `hardover`, `invalid`, `drift`. |
| `fault lane <A\|B\|C> <none\|halt\|hardover\|babble>` | Lane processor fault |
| `fault common <halt\|freeze\|ramp [rate]\|none>` | One software error in all three lanes ([backup-fcs.md](../design/backup-fcs.md) section 7). `halt`: the three halt in the same step; the backup control unit engages by itself. `freeze`: the three keep sending the servo commands of that moment, well formed and in agreement: no lane detects it, and the lane monitors only once the command leaves their band. `ramp`: as freeze, and the forward servo command runs away at `rate` half strokes per second (0.05 when left out, up to 2); from about 0.2 per second the lane monitors cut the three lanes off and the backup engages by itself ([lane-monitor.md](../design/lane-monitor.md) section 13). `none` removes it; halted lanes restart |
| `fault bcu <halt\|gyro\|incept\|erroneous\|none>` | Backup control unit: its processor halts; its gyro unit reports a failure; its inceptor converter stops; it sends engaged frames with every servo hard over (no MCE channel follows while a lane drives the actuator). BACKUP FCS FAIL after 1 s in each case |
| `bcu sw <on\|off>` | Guarded BACKUP FCS switch (both poles). `on` engages the backup control unit after 20 ms, whatever the lanes do; `off` opens the switch, the unit stays engaged |
| `bcu reset` | BACKUP RESET, held 1 s: on the ground with the switch off the unit goes back to standby and the MCE channels to their lanes |
| `fault mon <A\|B\|C\|all> <halt\|frozen\|gyro\|clock\|relay\|none>` | Lane monitor: its processor halts (the watchdog disables its trip coil); its read-back freezes (the MCE tap counter stops); its gyro input freezes; its clock runs 15 % slow (latched until restart); its relay contact welds closed (latent until a trip). MON FAIL after 1 s, except the welded relay. The monitor never trips the lane on account of its own failure |
| `mon reset` | MON RESET, held 1 s: on the ground a tripped monitor clears its trip and closes its relay; in the air nothing |
| `fault ecu <1\|2\|all> <A\|B\|both> <halt\|n1\|n2\|lever\|xch\|xeng\|bus\|rx\|switch\|coil\|revstuck\|revheld\|revline\|none>` | Engine control unit channel ([engine-control-units.md](../design/engine-control-units.md) section 9): its processor halts (its watchdog drops its outputs after 15 ms); its N1, N2 or collective lever input reports a wire break; its cross-channel or cross-engine link is cut; its engine bus transceivers are dead (it hears no lane, no lane hears it); its engine bus receivers are dead (`rx`: it hears no lane, the lanes still hear it); both contacts of its engine switch input read closed; its fuel metering coil is open. The selection hardware passes control to the other channel when the one in control is not healthy. Three failures are of the engine's fuel metering unit (the channel argument is not used): `revstuck`, its transfer valve stuck in the normal position (no reversion: with no coil current the metering valve falls to its null); `revheld`, the valve stays on the reversion governor once there; `revline`, the line of its position switch open (no report to the units, the lanes or the lamp). `none` removes the failure (a halted channel restarts) |
| `ecu authority <on\|off>` | Who drives the fuel metering units. `on` (default): the channel each unit's selection hardware has in control, and with no channel driving, the metering unit's own reversion governor. `off`: the lanes' own model of the engine control, with the units beside it in shadow: a configuration of the simulator for comparison (the "before" figures), not of the aircraft. Kept across restarts of the simulator |
| `fault os <A\|B\|C> <trap\|cpu> [check]` | AZOS fault: an unexpected trap, or processor known-answer check `check` (1-16, default 1) forced to fail. Both are found by CBIT and end in a module reset; the record stays in the lane's NVM fault log. |
| `fault os <A\|B\|C> <overrun\|stall> <us>` | AZOS timing fault in the lane's next IMU read (input process), 1 to 1000000 us. `overrun`: keeps the processor busy for `us` of processor time, a budget overrun (`AZOS_FLT_BUDGET`, FCS `OS BUDGET`) when above the 300 us budget. `stall`: waits `us` of real time without the processor; no budget overrun, but a missed frame deadline (`AZOS_FLT_DEADLINE`, FCS `OS DEADLINE`) when above 50 ms. See [os-timing.md](../design/os-timing.md). |
| `fault eng <1\|2> <none\|flameout\|blowout\|hotstart\|hungstart>` | Engine fault (`blowout`: the flame goes out for 0.2 s and can be relit; `flameout`: no combustion until removed) |
| `fault hyd <1\|2> <none\|fail>` | Hydraulic system fault |
| `fault act <fwd\|left\|right\|tail> <none\|jam\|slow\|spool\|bypass1\|bypass2>` | Actuator fault. `jam`: the ram seizes where it is; `slow`: ram rate limited to 0.15 of full stroke per second; `spool`: the primary valve slide jams (main-rotor servos only; the secondary slide takes over); `bypass1`, `bypass2`: that half's bypass valve sticks open (main-rotor servos only). `none` removes them all |
| `fault mce <fwd\|left\|right\|tail> <A\|B\|C> <failure\|none> [value]` | Failure of one Motor Control Electronics channel (lane A, B or C drives channel A, B or C). `failure`: `coil_open` (coil or winding set open), `coil_short` (short across the coil terminals), `stuck_on` (power stage stuck on at full supply), `halt` (MCE processor stops), `bus` (MCE loses its actuator bus), `lvdt` (one secondary winding of the channel's ram LVDT opens), `isense` (bias on the control current sensor; `value` in A, default 0.5 A on the main-rotor servos and 5 A on the tail), `overtemp` (cooling lost; `value` is the heating rate in K/s, default 20). `none` removes the channel's failures; a halted MCE then restarts. A channel that has failed stays failed until `btn fcc_reset`. See docs/design/actuators-mce.md |
| `fault elec gen <1\|2\|both> <fail\|none>` | Generator failure: no output, its contactor opens (GEN n DISCON); the other generator carries both buses ([electrical-power.md](../design/electrical-power.md)) |
| `fault elec bus <1\|2\|batt\|ess> <short\|none>` | DC BUS 1, DC BUS 2, the battery bus or the essential bus shorted to ground: the protection isolates it in 30 to 70 ms and the lane, displays and generator on it are lost. `none` repairs it and resets the protection |
| `fault elec batt <fail\|none>` | Battery open circuit (BATT DISCON) |
| `fault elec tie <1\|2> <open\|none>` | Bus tie contactor stuck open (BUS TIE OPEN): its DC bus depends on its own generator |
| `fault elec interrupt <1\|2\|batt\|ess> <ms>` | Power interrupt: the bus is cut off for 1 to 60000 ms and comes back by itself. A lane rides through 150 ms, then shuts down in order and rejoins by itself when the bus is back |
| `fault elec battonly` / `fault elec none` | Both generators fail (BATT ONLY, the endurance counts down) / remove every electrical failure and reset the protection |
| `elec sw <bat\|gen1\|gen2\|tie1\|tie2\|epu> <on\|off>` / `elec sw shed <norm\|emer>` | Cockpit switches: BAT MSTR, GEN 1, GEN 2 (`on` also resets a tripped generator), BUS TIE 1 and 2 (`norm` is accepted for `on`), external power (on the ground only), SHED BUS |
| `elec reset` / `elec soc <percent>` | Reset the tripped contactors / set the battery's state of charge (0 to 100) |
| `fault tr <drive\|none>` | Tail rotor drive failure: the tail rotor stops giving thrust |
| `fault fuel <1\|2> <pump\|xfer\|filter\|starve\|none>` | Fuel system of engine 1 or 2. `pump`: the supply-tank boost pump fails (suction feed only: FUEL n PRESS and FUEL n PUMP; flame-out above about 3000 m pressure altitude). `xfer`: the transfer pump from the main tank fails (XFER PUMP; the supply tank drains and its low-level switch closes after about 5 min in cruise). `filter`: the filter clogs (FUEL n FILTER when the impending-bypass switch closes after 30 s, bypass at 40 s). `starve`: the feed line is blocked (FUEL n PRESS, flame-out 3 s later). `none` removes all four and clears the clog |
| `fault fuel main leak [kg_per_h]` / `fault fuel main none` | Main tank leak, 150 kg/h by default, 2000 at most (FUEL LEAK after three 15 s windows of unexplained loss) |
| `fault oil <1\|2> <leak\|hot\|none>` | Engine oil. `leak`: 2 l/min drains; the pressure starts to fall after about 1.5 min (ENG n OIL PRESS) and a loaded engine seizes 60 s after the pressure is lost. `hot`: the oil cooler fails (ENG n OIL TEMP). `none` refills the oil and frees a seized engine |
| `fault oil mgb <loss\|none>` | Main gearbox oil pump fails: MGB OIL PRESS at once, MGB OIL TEMP after about 4 min, the gearbox fails after about 9 min at cruise power |
| `fault chip <eng1\|eng2\|mgb\|tgb> <on\|none>` | Metal on a chip detector (ENG n CHIP, MGB CHIP, TGB CHIP); left on, the distress grows into a bearing failure |
| `fault freewheel <1\|2> <slip\|none>` | The freewheel unit of engine 1 or 2 slips: the power turbine runs away (ENG n OVERSPEED, the FADEC cuts the fuel at 118 % N2) |
| `fault vib <mr\|tr> <on\|none>` | Main rotor (1/rev) or tail rotor drive shaft vibration grows (VIBRATION, after about 110 s for the tail shaft); a tail shaft left on fails after about 7 min |
| `fault pitot <lane> <none\|blocked\|blocked_sealed\|heater\|water>` | Raw pitot probe of lane A, B or C (`docs/design/noise-models.md`). `blocked`: ram inlet blocked, drain open (the line bleeds to static); `blocked_sealed`: drain blocked too (pressure trapped); `heater`: heater current drops to 0 (icing possible); `water`: 2 s lag and 50 Pa disturbances. Codes 200 to 221 report the detections (FLT_PRESS_RANGE, FLT_PITOT_HEAT, FLT_AIRSPEED_UNREL...) |
| `fault static <lane> <none\|blocked>` | Static port of that lane blocked (pressure frozen) |
| `fault tat <lane> <none\|heater\|open\|stuck>` | Total air temperature probe: heater current lost, open circuit (reads 500 deg C) or reading frozen |
| `fault mag <lane> <none\|stuck\|bias\|invalid>` | Magnetometer: output frozen, 5000 nT bias or invalid |
| `fault imu_hw <lane> <none\|status\|overtemp\|selftest>` | IMU hardware: status word BIT fail, over-temperature (ramps 0.5 deg C/s past 85 deg C) or failed self-test |
| `noise <off\|nominal\|high>` / `noise <group>\|all <0..10>` / `noise seed <n>` | Sensor error level, per-group scale (`imu ahrs air radalt gnss incept lvdt nr eng hyd btn vib mag tat`) and the seed used at the next start |
| `fault random` | One failure picked at random (engine, hydraulics, tail rotor drive, lane, sensor, actuator, fuel, oil, chip, vibration) |
| `fault clear` | Remove every injected fault, including the actuator and MCE failures and the bus faults |
| `bus <bus> <lane> <fault> [value]` | Avionics bus fault (`docs/icd/avionics-buses.md` section 10). `bus`: `ahrs`, `adc`, `ra`, `gnss`, `wrap` (ARINC 429); `can`; `ccdl`; `imu`, `ain`, `mag` (SPI); `i2c`; `board`; `din`. `fault`: `ber [rate]` (1e-3), `drop [fraction]` (0.5), `babble [p]` (0.5), `stuck`, `label`, `ssm`, `sdi`, `off`, `busoff`, `crc`, `rci`, `dlc`, `echo`, `nack [fraction]` (1), `temp [deg_C]` (110), `volt [V]` (20), `current [A]` (3.5), `fram [page]` (7), `switch <1\|2\|3>` (1, 2: engine switch with both contacts closed; 3: rotor brake lever with both contacts closed). Each bus accepts only its own faults. `none` restores the bus. |
| `bus clear` | Remove every bus fault |
| `bus watch <A\|B\|C>` / `bus watch off` | Start or stop the `bus` monitor stream for one lane |
| `env wind <from_deg> <speed_mps> <turbulence_0_to_1>` | Wind at 10 m |
| `env shear <exponent>` | Wind shear: speed x (height / 10 m)^exponent, from 10 m to 300 m (0.14 open ground, 0.25 towns) |
| `env gust <amplitude_mps> [period_s]` | Discrete gusts |
| `env temp <deg_C>` / `env elev <m>` | Temperature and elevation of the field (density altitude) |
| `env vis <m>` / `env cloud <base_m> <cover_0_to_1>` / `env rain <0_to_1>` / `env time <hour>` | Visibility, cloud, rain, time of day (shown in the 3D view) |
| `env microburst <north_m> <east_m> [radius_m] [downdraft_mps]` | Microburst at a point; `env microburst ahead <distance_m> [radius_m] [downdraft_mps]` places it ahead of the aircraft; `env microburst off` |
| `env preset <calm\|breezy\|gusty\|storm\|hot_high\|fog\|night\|cold>` / `env reset` | Weather presets; ISA sea level, calm, clear and noon (`env reset` also puts full tanks back for the next start) |
| `env fuel <kg>` | Fuel on board, 0 to 560 kg (main tank 500, two supply tanks 30 each; the supply tanks take half each, up to 30 kg, the rest goes in the main tank). Applies now and at every later start or reset until changed. The aircraft mass follows the fuel |
| `at <s> <command>` / `at <s1>..<s2> <command>` / `at clear` | Run a command after a delay, or at a random time in a window (the event log does not show which command) |
| `start <air\|ground_run\|ground> [n=] [e=] [height=] [hdg=] [speed=] [vs=]` | Start anywhere, trimmed in the present weather. `speed` is airspeed along the heading above 10 m/s, ground speed up to 10 m/s; `vs` is up positive. Without `n=` and `e=` the place is the origin, or the airport's [start spot](#start-spot) when the origin is an airport's reference point (then also its heading, unless `hdg=` is given) |
| `obs ...` | Obstacles of the simulated world: add, move, delete, clear, list, save, load, tell the planner or not, hide one from the lanes; see [Obstacles](#obstacles) |
| `cam on\|off` / `cam fault ...` / `cam noise <0..10>` / `cam watch on\|off` | The forward cameras: switch them, inject a failure, scale the noise, receive the live picture; see [Camera](#camera) |
| `scn run <id>` / `scn stop` / `scn list` | Run a scenario from `scenarios/`; cancel its timed commands; resend the list |
| `sim reset <ground\|hover\|cruise>` | Restart in a given condition, at the origin or on the airport's [start spot](#start-spot) |
| `sim pause` / `sim resume` / `sim speed <0.25..4>` | Time control |
| `geo origin <lat_deg> <lon_deg> <elev_m> [name ...]` | Move the origin of the flat world to a point on the Earth (see [Real world](#real-world-geo-reference)). The simulator resets on the ground at the origin, sets the field elevation (`env elev`) to `elev_m`, and loads a terrain grid made for this origin from its terrain folder, if there is one. The IG's origin follows (`docs/icd/cigi-ig.md`). In a scenario file a `geo origin` line is applied before the start, in order with the `env` lines. Refused outside lat -89..89, lon -180..180, elev -500..9000 m |
| `ig connect <host:port> [local port]` / `ig off` / `ig status` / `ig view\|fov\|light\|search\|origin\|geoid\|tower\|date ...` / `hot [<n> <e>]` | Image generator link (Unreal Engine IG over CIGI 3.3) and the IG's terrain height; see `docs/icd/cigi-ig.md` |
| `ig view next` | The next of cockpit, chase, orbit, tower after the view the IG shows (the controller's R1) |
| `ig menu` | Open or close the IG's menu (the controller's OPTIONS when the IG has one: `status.ig.menu.avail`); the simulation pauses while it is open |
| `ig menu <up\|down\|select\|back\|left\|right\|toggle>` | One press of a key of the IG's menu or crash screen, as the controller's buttons give them |
| `ig glance` | The IG's cockpit view: glance at the panel, or back (the ground station's P key sends it while the IG shows the cockpit) |
| `ig camera` | Show or hide the IG's vision camera picture (the controller's R3 sends it from the ground station; `status.ig.drawn.camera`); see `docs/icd/cigi-ig.md`, "Vision camera" |
| `ig ground on\|off` | Ground contact on the terrain the IG draws (default) or on the simulator's own terrain |
| `ig collide on\|off` | A contact of the helicopter with a building or the terrain the IG draws ends the flight as a collision (default), or is ignored; see `docs/icd/cigi-ig.md`, "Solid scenery" |
| `ig spot on\|off` | After every start the simulation waits until the IG has loaded the scenery and checked the start spot, and moves a start that is in or against a building to the nearest clear spot (default), or starts at once; see `docs/icd/cigi-ig.md`, "Start check" |
| `geo terrain <file>` / `geo terrain off` | Load a terrain grid file made for the present origin (refused when it was made for another origin), or go back to flat ground. On the ground, the aircraft is reset onto the new ground |
| `maint <A\|B\|C> <command>` | Maintenance port command: `status`, `faultlog`, `clearlog`, `ibit`, `rig <fwd\|left\|right\|tail> <-1..1>`, `rig off`, `params` |
| `pad list` | List the game controllers in the event log |
| `pad select <n>` | Use controller `n` of the list (remembered by name) |
| `pad on` / `pad off` | The simulator reads the controller natively (needs an SDL3 build) / leaves it to the ground station |
| `pad test` | 1.5 s demonstration: rumble pattern, trigger resistance, caution then warning colour (through the browser when there is no native controller) |
| `pad pulse` | One mild rumble pulse (300 ms at 25 %) |
| `pad set <key> <value>` | Feedback settings, saved in `controller.cfg`: `intensity <0..1>`, `native <0\|1>`, `coll <stick\|r2>`, `pedal_feel <0..8>`, `calm <r,g,b>`, `select <name>`, `fx.<seat\|rotor\|drive\|etl\|vrs\|stall\|turb\|engine\|ground\|failures\|soft_stop\|detent\|shaker> <0\|1>`, `out.<triggers\|lightbar\|player_leds\|mute_led> <0\|1>` |
| `pad save` | Save the settings now |
| `ui open <launcher\|telemetry\|groundstation\|mission\|scenarios>` | Open an AZOS app window, or bring it to the front when it is open; see [AZOS app](#azos-app). Used by the launcher and the Unreal IG's Esc menu |
| `ui help <on\|off\|toggle>` | Show or hide the controls and help card in every window (the overlay of the flying view, the ground station, the telemetry window): `app.ui.help` in the status. Not kept: hidden at every start. F1 or ? in a browser window sends `toggle`, Esc `off`; the image generator's menu sends it too |
| `ui advice <on\|off>` | Show or hide the advice card of the newest alert (the overlay, the CAS panel's card): `app.ui.advice` in the status. Kept in `groundstation/app_settings.json`. The alerts and their advice in the status are not affected |
| `ig start [<monitor 0-8>] [<udp port>]` / `ig stop` | Start the Unreal IG on a monitor (0: the app setting) and connect to it on that CIGI port (47100 by default); stop the IG the simulator started; see [AZOS app](#azos-app) |
| `app set <unreal_monitor\|telemetry_monitor> <0-8>` / `app set sound <on\|off>` / `app set scenery <cesium\|google>` | AZOS app settings, kept in `groundstation/app_settings.json` |
| `app quit` | Stop the IG the simulator started, close the AZOS app windows, and stop the simulator when the AZOS app started it (`--app`) |

## Display page (external renderers)

One live cockpit display, full window, for a renderer that shows web pages on a surface (the
Unreal image generator's web-browser widget on the panel screens of the glTF model):

```
http://<simulator host:port>/display.html?d=<pfd|nd|eng|cas>[&w=<px>&h=<px>][&ws=<host:port>]
```

| Parameter | Meaning |
|---|---|
| `d` | `pfd` primary flight display with its mode annunciator (engaged autopilot modes in green, `AP OFF`, the law when it is not NORMAL), `nd` navigation display, `eng` engine and rotor page (each engine's switch and its state in words: OFF, STARTING, IDLE, FLY), `cas` crew alerting (master warning and caution, warning / caution / advisory messages, and under them why the newest alert is on and what to do) |
| `w`, `h` | picture size in pixels, whole numbers 64 to 4096; default 640 x 480 for `pfd`, 512 x 384 for the others (`DISPLAYS.PX` in `groundstation/js/visual_config.js`) |
| `ws` | simulator WebSocket, as on the main page; default the page's own host (`ws://<host>/ws`) |

- The picture is drawn at exactly `w` x `h` and scaled to fill the window with its aspect ratio
  kept (black bars if the window's differs); a widget of `w` x `h` pixels shows it 1:1.
- Opaque black background, no other element, no scroll bars. Page title `AZOS PFD` (`ND`, `ENG`,
  `CAS`); the file itself has `<title>AZOS display</title>`, which the image generator checks
  before it shows the page (`docs/icd/cigi-ig.md`, web server component), so keep it.
- The drawing code is the one of the main page's displays and of the 3D cockpit's screens
  (`groundstation/js/displays.js`), so all three show the same picture. It redraws when data
  arrives and at least every 500 ms; new CAS messages flash with a 0.8 s period.
- It reads `schema`, `frame` and `status` like the main page and sends nothing. Each page is one
  WebSocket client; the simulator takes 32 connections in all (`SERVER_MAX_CLIENTS`), so the main
  page, the four displays and the AZOS app windows fit.
- While the link is down it shows an amber `NO LINK <url>` box over the last picture and
  reconnects every 2 s. A bad parameter shows a red message naming it instead of a display; a
  script error is shown on the page too.
- glTF screens (docs/design/heli-model.md, Cockpit): `SCREEN_PFD` and `SCREEN_STBY` show `d=pfd`,
  `SCREEN_ND` `d=nd`, `SCREEN_ENG` `d=eng`, `SCREEN_CAS` `d=cas`; their texture coordinate (0, 0)
  is the top-left of the page.

## Start spot

The reference point of an airport is no place to stand: at a large airport it is in the middle of
the terminal area (KLAX: among the terminal buildings). The simulator therefore keeps a table of
start spots, `groundstation/data/airport_spots.txt` (`tools/gen_airport_spots.py` writes it from
`airports.json.gz`; 13,597 airports): for each airport a helipad that has coordinates, else the low
end of its longest runway, with the runway's heading.

When the geo origin is within 30 m (`GEO_SPOT_ARP_M`) of the reference point of an airport in the
table, every start that names no place is on that spot, heading along the runway: the simulator's
own start with the kept location, the start after a `geo origin` command, `sim reset
ground|hover|cruise`, `start ...` without `n=` and `e=` (a `hdg=` given is kept), and the IG's "fly
again from the start location". The event log says where the spot is (`Start spot KLAX RWY 7L:
1512 m south-west of the airport reference point, heading 083`). The **origin stays** where it was
set: routes, obstacles, terrain grids and the MISSION page measure from it. An origin that is not
an airport's reference point (a runway end chosen in the launcher, a map point), an airport
without a spot in the table, and scenario files (they start where they say) are as before. With
the Unreal IG a start is checked on the scenery as well, and moved when it is not clear
(`docs/icd/cigi-ig.md`, "Start check").

## Overlay page (external renderers)

The pilot guidance of the flying view, to be composited over the outside view by a renderer that
shows web pages (the Unreal image generator), and openable in a browser for tests:

```
http://<simulator host:port>/overlay.html[?ig=1][&ws=<host:port>][&bg=<sky|ground|split|css colour>]
```

| Parameter | Meaning |
|---|---|
| `ig` | `1`: the image generator shows the page. The page then never draws what the image generator draws itself: a crash (its crash screen) and the loading of the scenery. It draws no crash card without the parameter either |
| `ws` | simulator WebSocket, as on the display page; default the page's own host (`ws://<host>/ws`) |
| `bg` | tests and screenshots only: a background behind the page (`sky` bright, `ground` dark, `split` both, or a CSS colour). Without it the page is transparent |

- The file has `<title>AZOS overlay</title>` (check it before showing the page, as for the display
  page) and a **transparent background** (`html`, `body`: `background: transparent`); the widget
  must be created with transparency.
- **It draws nothing while there is nothing to say**: no frame, no title, no link state. A page
  without an alert, a note or the help card is fully transparent. While the link is down it draws
  nothing either, and reconnects every 2 s; a script error shows as a red line at the bottom.
- What it draws (`js/overlay_layer.js`, styles in `overlay.css`):
  - **the advice card**, top left, at most half the width: the message of `advice.current` in its
    alert colour (red warning, amber caution), `Why:`, `Do:` with one to three steps, the live
    values with their limits, and which button acknowledges (`Square button or M`, `X button or M`
    with an Xbox controller). It stays 6 s after the acknowledge (marked ACKNOWLEDGED) or after the
    alert went out (CLEARED), then leaves. `ui advice off` hides it;
  - **state notes**, top right, each for about 3 s: events of level `NOTE` (green bar) and
    `REFUSED` (amber): `ENGINES: FLY`, `AUTOPILOT: HOVER`, `HOVER not available: on the ground`;
  - **the controls and help card**, centred, while `app.ui.help` is true (`ui help on`): every
    control of the controller and the keyboard on one screen. It hides the card and the notes.
- Sizes are multiples of 1 % of the page height: the body type is 23 px at 1080p and 31 px at
  1440p. Every text sits on a dark plate of 86 % opacity (92 % for the help card), so it reads
  over a bright sky and over dark ground.
- It reads `status`, `event` and (for the live values) `schema` and `frame`, and sends nothing
  unless it has the keyboard: F1 or ? sends `ui help toggle`, Esc and a click on the help card
  `ui help off`.
- It does not draw a crash: the image generator has its own crash screen, from `crash` in the
  status ([Pilot guidance](#pilot-guidance)).
- It is quiet while the image generator checks the start spot and shows its "Loading scenery":
  while `ig.solid.spot.pending` in the status is true the page draws nothing (no card, no note, no
  help card), and the notes of that time are dropped. A status without the field counts as not
  loading.
- Without `ig=1` it shows a lasting note, in the style of the state notes, while the image
  generator's scenery has not loaded where the aircraft is (`ig.no_scenery` in the status is true;
  `docs/icd/cigi-ig.md`, "Simulator commands and status"): "SCENERY NOT LOADED here (network): flat
  ground at the simulator's height". The image generator draws that note itself, so with `ig=1`
  the page leaves it out. A status without the field counts as loaded.

## Pilot guidance

What the simulator tells the pilot beyond the displays (`sim/advice.c`): the advice of the crew
alerts, the state notes, and the crash record. The advice comes from the alert advice database
`advice/cas.ini` ([docs/design/alert-advice.md](../design/alert-advice.md)).

**Advice of an alert.** Every element of `cas` carries, besides `level`, `text` and `new`:

| Field | Meaning |
|---|---|
| `why` | What the aircraft has detected, one sentence. When the simulator knows the direct cause it is named: an injected failure (`Engine 1 flamed out and cannot relight (injected failure 'eng 1 flameout').`), else the fault record that raised the alert (`... (fault HYD PRESS LOW, detail 0).`) |
| `do` | What the pilot does now: one to three steps, in order |
| `source` | Where the procedure comes from, for a window that has room for it |
| `cause` | The injected failure that is the direct cause, as in `injected`, or `null` |
| `fault` | The fault record that raised it: `{"code":55,"detail":0,"name":"HYD PRESS LOW"}` (FCS fault code, its detail, its maintenance message), or `null`. Given only when no injected failure explains the alert |
| `values` | Live values worth showing: `[{"label":"HYD 1","signal":"sim.hyd1","unit":"bar","limit":100,"kind":"min"}]`. `signal` is a signal of the schema (read its value from the frames); `kind` is `min` (bad below the limit), `max` (bad above) or empty with `limit` `null` |

**`advice` in `status`.** `current`: the alert the pilot should read now, with `msg` (its number
in the CAS table), `text`, `level` and the fields above; `null` when there is none. It is the
newest unacknowledged warning, else the newest unacknowledged caution; advisories never. An alert
the database marks as the consequence of another (`follows`, `docs/design/alert-advice.md`)
waits while that one is unacknowledged: BATT ONLY does not replace DUAL ENG OUT. It ends
when the alert is acknowledged (`btn mw_ack`, `btn mc_ack`) or goes out. `unack`: how many
warnings and cautions are unacknowledged.

**State notes** are `event` messages of level `NOTE` and `REFUSED`, made when something the pilot
did takes effect or fails to (never for the state a reset, a start or a scenario sets up):

| Note | When |
|---|---|
| `ENGINES: STARTING`, `ENGINES: IDLE`, `ENGINES: FLY`, `ENGINES: SHUTTING DOWN`, `ENGINES: OFF`; `ENGINE 1: IDLE` | An engine's control state changes. Both engines changing within 1.5 s give one note; a relight, an abort or a failure is left to the crew alerts |
| `ROTOR AT FLIGHT SPEED: READY TO LIFT OFF` | On the ground, the flight phase becomes GROUND_RUN after a start |
| `AUTOPILOT: ALT HDG HOVER` | The engaged modes changed (stable for 0.4 s): the modes now engaged |
| `AUTOPILOT OFF`, `AUTOPILOT OFF: a control was moved`, `: control law DEGRADED`, `: landed` | No mode is engaged any more; the reason unless the pilot pressed an autopilot button in the last 3 s |
| `MISSION ENGAGED`, `MISSION OFF: collective out of the hold detent. AUTOPILOT: HOVER` | The FMS mode came on or went off (with the flight computers' reason, `mission.why_text`) |
| `REFUSED` `HOVER not available: on the ground` | A mode button was pressed and its mode is not engaged 0.8 s later. The reason is the first condition of the mode logic that is not met (LLR-FCS-MOD-010, -011), from the same telemetry: on the ground, control law, no valid ground speed, attitude or altitude, the rotor not at flight speed, ground speed above 5 m/s (AUTO LAND), the lever out of its detent or a control out of its centre |
| `REFUSED` `MISSION not engaged: no route uploaded (MISSION tab)` | The FMS button, with the flight computers' own reason |
| `REFUSED` `ENGINE 1 did not start: its start was aborted. Switch OFF, then start again` | An engine switch was moved up and the engine is still OFF, ABORT or FAILED 2 s later (also: it has failed; maintenance mode is on) |
| `REFUSED` `AUTOPILOT step not used: the MISSION is flying (autopilot off takes over)` | `ap next` while the mission flies or AUTO T/O climbs |

**`crash` in `status`**: what a crash screen needs. `{"crashed":false}` in flight; after a crash:

```json
"crash":{"crashed":true,"reason":"Hard landing (4.2 m/s)","kind":"ground",
         "hit":"the ground or a building of the Unreal scenery","obstacle":0,
         "pos":{"n":120.0,"e":-35.5,"hdg":87,"agl":0.4},
         "again":[{"id":"here","label":"FLY AGAIN FROM HERE","hint":"in a hover 30 m above this place",
                   "cmd":"start air n=120.0 e=-35.5 hdg=87 height=30 speed=0"},
                  {"id":"start","label":"FLY AGAIN FROM THE START LOCATION","hint":"on the ground, engines off",
                   "cmd":"sim reset ground"}],
         "reset":["sim reset ground","sim reset hover","sim reset cruise"]}
```

| Field | Meaning |
|---|---|
| `crashed` | The aircraft has crashed and the model is frozen (also `crashed` at the top level, with `crash_reason`) |
| `reason` | The model's reason in words: `Hard landing (4.2 m/s)`, `Touchdown too fast (12 m/s)`, `Touchdown attitude`, `Dynamic rollover`, `Fuselage or tail strike`, `Main rotor strike`, `Ground impact`, `Structural overspeed`, `Overstress`, `Rotor overspeed`, `Collision: main rotor with obstacle 3` |
| `kind` | `obstacle`: it hit an obstacle of the MISSION map (`obstacles.collided`); `ground`: a contact with the ground (no obstacle hit, at most 8 m above the ground); `in_flight`: a failure in flight |
| `hit` | What was hit, in words. `obstacle`: `main rotor hit obstacle 3 (cyl)` (the part of the aircraft, the obstacle's id and shape; `obstacle` is its id). `ground`: `the ground or a building of the Unreal scenery` while the image generator's scenery sets the simulator's ground (the simulator cannot tell a roof from the ground), `the terrain` with a terrain grid, else `the ground`. `in_flight`: empty |
| `pos` | Where: metres north and east of the origin, heading in degrees, height above the ground |
| `again` | The ways to fly again, each a simulator command to send as it is: `here` (a trimmed hover 30 m above the crash position, same heading; left out when the position is outside what `start` takes) and `start` (what RESET GROUND sends) |
| `reset` | The commands of the ground station's crash buttons RESET GROUND, RESET HOVER and RESET CRUISE |

The launcher shows a crash card with the `again` choices and CHANGE LOCATION; the telemetry window
a CRASHED banner (it only shows); the ground station its banner with the three RESET buttons.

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
- Heading: `sim.psi` is the heading on the simulator's flat frame (grid north). The true heading
  (the IG's, the mission map's) is `sim.psi` + the grid convergence at the aircraft, the true
  bearing of the frame's north there (`geo.gridConvergence(n, e)`, `ig_geo_grid_convergence`;
  3.5 deg at 450 km from an origin at 44 N).
- Vertical: `sim.alt` is height above the origin's elevation; height above mean sea level =
  `elev` + `sim.alt`; height above the WGS84 ellipsoid = that + the EGM96 geoid height N.
- Terrain: heights in a grid are above the origin's elevation, on the same north/east frame;
  water below mean sea level is held at 0 m above MSL (unless the origin is below sea level).
  `sim.agl` is the skids' height above that ground (truth).
- Terrain grid file (`terrain_cache/<lat>_<lon>.azt`, made by `tools/build_terrain.py`; patches
  along routes `<lat>_<lon>_n<i>_e<j>.azt`, `--route`),
  little endian: 8 bytes `AZOSTER1`; 6 float64: origin lat, lon (deg), elevation the heights are
  relative to (m above MSL), spacing (m), north and east of point (0, 0) (m); 2 uint32: columns
  (east) `nx`, rows (north) `ny`; then `ny` x `nx` float32 heights, row 0 south. The simulator
  takes every grid whose origin is within 1e-4 deg of its own (at most 256 grids, 32 M heights in
  all), in file name order; the heights are moved to the elevation given in `geo origin`. The
  first grid holding a point gives its height; outside them all the nearest grid's edge height is
  held (an event says so). Without a grid the ground is flat at the origin's elevation.
- `azos_sitl --terrain <dir>` sets the folder searched after `geo origin` (default
  `terrain_cache`).
- Every outcome is in the event log: grid loaded (size, height range), further grids (count,
  heights in all), no grid for the origin, folder missing, corrupt files skipped, grid refused
  (wrong origin, bad file, over the limits), aircraft off the grids and back.

The ground station also serves `local_config.json` (optional, gitignored, never committed):
`{"googleMapTilesKey": "<key>"}`, with the caps of the next section. When the file is absent the
simulator answers `{}`.

## Google 3D Tiles budget

Google bills the Photorealistic 3D Tiles per request (1,000 free a month, then about $6 per
1,000). The ground station and the Unreal IG keep one count, so together they stay under the
caps. Design and the IG's side: [docs/design/google-tiles-budget.md](../design/google-tiles-budget.md).

- Count file: `%LOCALAPPDATA%\AzosIG\google_tiles_usage.json` on Windows;
  `$XDG_STATE_HOME/azos/google_tiles_usage.json`, or `~/.local/state/azos/google_tiles_usage.json`,
  elsewhere. `azos_sitl --tile-usage <file>` uses another file (tests); the simulator prints the
  path at start-up. Format `{"version":1,"days":{"2026-12-01":41},"months":{"2026-12":312}}`:
  UTC days and months, the newest 62 days and 24 months kept. Written to a temporary file and
  renamed, retried while another program holds the file; a file that cannot be read as this
  format is never overwritten.
- Caps, in `local_config.json`: `googleTilesMonthlyCap` (requests per UTC month, 900 when absent,
  0 turns Google 3D off) and `googleTilesDailyCap` (requests per UTC day, no daily limit when
  absent, 0 turns Google 3D off). Whichever is reached first stops the tiles.
- `GET /api/google-tiles` answers `200` and
  `{"utcDay":"2026-12-01","utcMonth":"2026-12","day":41,"month":312,"dailyCap":null,"monthlyCap":900,"capNote":"","stored":true,"error":""}`.
  `dailyCap` is `null` without a daily limit; `capNote` says why a cap in the file was ignored;
  on an error `stored` is false and `error` says why.
- `POST /api/google-tiles` with the body `{"delta":n}` (a whole number, 0 to 100000) adds `n` to
  today and this month and answers the new totals as GET does. `400` for another body, `413`
  for a body over 1 KiB, `503` when the file cannot be read or written, `405` for other methods.
- Both answer `403` unless the request comes from this computer: a `Host` header, when there is
  one, must start with `localhost:` or `127.0.0.1:`, and an `Origin` header with
  `http://localhost:` or `http://127.0.0.1:`.
- The ground station counts every request it makes to `tile.googleapis.com`. Before each one it
  checks the last totals plus what it has not posted yet against both caps; it posts its count
  at most every 2 s, and with `navigator.sendBeacon` when the page is hidden. At a cap it stops the
  requests, switches to SATELLITE and names the limit in the World card and the 3D view. When the
  endpoint does not answer it counts in the browser's local storage
  (`azos.world.googleTilesUsage`, same caps), says so in the World card, and posts that count when
  the endpoint answers again.

## AZOS app

The AZOS app is the simulator with a launcher window, started from the Start menu
(`tools/app/install.ps1` makes the shortcut, `tools/app/azos_app.pyw` is what it runs). The
simulator's app host (`sim/app_host.c`) opens the app windows, starts and stops the Unreal IG,
and keeps the app settings. Constants in `params/sim_app.ini`.

**Pages.** Each page is an ordinary ground station page; `app=1` in the address marks an app
window. The window title is the page title, exactly, and is how the app host finds an open window
to bring it to the front instead of opening a second one.

| `ui open` page | Address | Window title | Window |
|---|---|---|---|
| `launcher` | `/launcher.html?app=1` | `AZOS` | 820 x 860, centred on the primary monitor (on another when the IG it started is there) |
| `telemetry` | `/telemetry.html?app=1` (also `/telemetry.html`, `/?layout=telemetry`) | `AZOS Telemetry` | maximised on the windows monitor |
| `groundstation` | `/?app=1` | `AZOS Ground Station` | maximised on the windows monitor |
| `mission` | `/?tab=mis&view=off&app=1` | `AZOS Mission & Obstacles` | maximised on the windows monitor |
| `scenarios` | `/?tab=scn&view=off&app=1` | `AZOS Scenarios` | maximised on the windows monitor |

- `view=off`: the ground station without its 3D view (none is loaded), opened on the tab of `tab`.
  These pages and the telemetry page read the data and never fly: no `in` commands (the input
  source reads `VIEW ONLY`), no aural alerts. The telemetry page sends no command at all; on the
  mission page the map is pan and zoom only.
- App windows open in Edge, else Chrome (`AZOS_BROWSER` names another executable), with
  `--app=<address>` on their own profile, `%LOCALAPPDATA%\AZOS\browser` (`AZOS_BROWSER_PROFILE`
  gives another folder). The app host gives each new window the Application User Model ID
  `Azouz2K21.AZOS` of the Start-menu shortcut, so they group under the AZOS taskbar button.
  Without Edge or Chrome the page opens in the default browser.
- On `app quit` every client receives `{"type":"app","event":"quit"}`. A page opened with `app=1`
  then shows `AZOS has quit` and closes its window after 1.5 s; other pages only show it.

**Monitors.** Numbered from 1 in the order of their Windows device names (`\\.\DISPLAY1`,
`\\.\DISPLAY2`, ...); at most 8. Monitor 0 means automatic: the Unreal IG goes on the primary
monitor, the other windows on another monitor than the IG's (the primary when there is only one).
A number for a monitor that is not there is taken as 0. The IG gets the same number in
`-AzosMonitor=n`.

**Unreal IG process.** `ig start [<monitor>] [<udp port>]`:

- When the IG it started is still running, or an IG is already connected, it only connects; when
  the UDP port is in use on this computer (an IG started by hand), it connects to it instead of
  starting a second one.
- Otherwise it starts the packaged IG `%AZOS_IG_PACKAGE%\Windows\AzosIG.exe` (default folder
  `D:\AzosIG\package`, `-userdir=<package>\user`), else the editor's game mode
  `%AZOS_UE_DIR%\Engine\Binaries\Win64\UnrealEditor.exe ig\unreal\AzosIG\AzosIG.uproject -game`
  (default `D:\Epic Games\UE_5.8`; `-userdir=%AZOS_WORK_DIR%\project` when that folder exists),
  with the engine caches in `%AZOS_WORK_DIR%\DDC` and `\Zen` (default `D:\AzosIG`), as
  `ig/unreal/run_ig.bat`. Arguments:
  `-AzosConfig="<groundstation>\local_config.json" -AzosMonitor=<n> -windowed -WinX=<x> -WinY=<y> -ResX=<w> -ResY=<h> -AzosWorld=<cesium|google> -CigiPort=<port>`,
  and `-nosound` when the sound setting is off. Then it connects the CIGI link to
  `127.0.0.1:<port>` (`ig connect`).
- `ig stop`, `app quit` and the simulator's exit end that process, by its own process handle, and
  close the link. An IG started by hand is never stopped. The IG exiting by itself is reported in
  the event log and closes the link.

**Settings.** `groundstation/app_settings.json` (gitignored), written on each `app set` and
`ui advice`: `{"unreal_monitor":0,"telemetry_monitor":0,"sound":true,"scenery":"cesium","advice":true}`.
`advice`: the advice card of the newest alert is shown (`ui advice on|off`). `scenery` is the
IG's world (`-AzosWorld`): `cesium` (free; default) or `google` (billed per tile, see
[Google 3D Tiles budget](#google-3d-tiles-budget)). A missing or unreadable file gives these
defaults.

**`app` in `status`:**

```json
"app":{"port":8080,"pid":1234,"by_app":true,"browser":true,
       "monitors":[{"n":1,"x":0,"y":0,"w":1920,"h":1080,"primary":true},{"n":2,"x":1920,"y":0,"w":1920,"h":1080,"primary":false}],
       "unreal_monitor":1,"windows_monitor":2,
       "settings":{"unreal_monitor":0,"telemetry_monitor":0,"sound":true,"scenery":"cesium","advice":true},
       "ui":{"help":false,"advice":true},
       "ig_proc":{"running":true,"pid":5678,"monitor":1,"world":"cesium","cigi_port":47100,"editor":false},
       "msg":"Unreal IG starting on monitor 1 (cesium world, packaged build, PID 5678); the picture comes in about 20 s"}
```

`port` and `pid`: the simulator's (the top bar's SIM item; the IG shows the same). `by_app`:
started with `--app` (`app quit` stops it; with no window, no ground station and no IG for
`APP_ORPHAN_QUIT_S`, 120 s, it quits by itself).
`browser`: Edge or Chrome found. `monitors`: rectangles in virtual-screen pixels.
`unreal_monitor`, `windows_monitor`: the monitors chosen now (settings resolved). `ui`: what
every window shows of the pilot guidance: `help` (the controls and help card, `ui help`) and
`advice` (the advice card of the newest alert, `ui advice`). `ig_proc`: the
IG process the simulator started (`editor`: the editor's game mode). `msg`: the app host's last
event log message.

**Instance file.** Once listening, the simulator writes `sitl_instance.json` next to its NVM
folder (beside `geo_origin.cfg`; `build/sitl_instance.json` by default) and removes it when it
stops: `{"app":"azos_sitl","pid":1234,"port":8090,"by_app":true,"url":"http://localhost:8090/"}`.
The starter reads it to find a running simulator.

**`/api/app`.** `GET` answers `200` and the instance object. `POST` with the body
`open <page>` opens the page as `ui open` does and answers `{"ok":true,"page":"telemetry"}`;
`400` for another body or an unknown page, `405` for other methods, `403` unless the request comes
from this computer (the rule of `/api/google-tiles`). The Unreal IG learns the simulator's HTTP
port from the CIGI web server component (`docs/icd/cigi-ig.md`) and can open a page from its menu
with `POST http://127.0.0.1:<port>/api/app` and `open telemetry` (or `ui open telemetry` on a
WebSocket). Windows brings a window to the front only for the program in the foreground, so the
IG calls `AllowSetForegroundWindow(ASFW_ANY)` first.

**Command line.** `--app`: started by the AZOS app. Without `--port` it listens on the first free
port from 8090 (Transport). It refuses to start, printing
`azos_sitl: another AZOS simulator runs with this NVM folder (PID n, http://localhost:p/, instance file f): not starting a second one`
and exiting with status 1, when the instance file names a running `azos_sitl` process other than
itself; a file left by a simulator that has ended, or naming a process of another program, does
not count. `--ui <page>`: open that page once listening. A second `ui open` of a page whose new
window is not up yet (within 30 s) opens no second window: the first comes to the front.

**Starter** (`tools/app/azos_app.pyw`, run by the shortcut with `pythonw`): starters of the same
NVM folder take turns: each holds the named mutex `Local\Azouz2K21.AZOS.starter.<crc32 of the NVM
folder>` (an exclusive lock file elsewhere) from its search to its simulator answering, so two
clicks at once start one simulator and the second brings up its launcher. When a simulator
answers (instance file, then `/api/app` on ports 8080 to 8099), it asks it to open the launcher
(`POST /api/app`). Otherwise it builds the simulator with `make sitl`, the `make` (or
`mingw32-make`) on the PATH Windows gives it (the user's and the system's PATH, not a shell's),
quietly in `logs/build.log`, starts `build/azos_sitl.exe --app --ui launcher` with no console
window, its output in `logs/azos_sitl-<date>-<time>.log` (the 10 newest kept), and waits for it to
listen. Both logs start with `starter:` lines that say which build runs: `make sitl with <make>`,
`make not found on the PATH: using the existing build <exe> (built <date>)`, or `make sitl with
<make> failed (<status>; logs/build.log): using the existing build ...`; the simulator log then
gives its command line. Options: `--ports A-B`, `--nvm`, `--logs`, `--exe`, `--no-build`,
`--sim-args "..."`, `--page`.

## Obstacles

The simulated world holds up to 32 obstacles (`HAL_OBST_MAX`): blocks, vertical cylinders, walls,
and channels (two walls a gap apart, with an optional roof), each counted part by part. They are
kept by latitude, longitude and heights above mean sea level, and stay in place when the origin
moves. Every route upload sends them to the lanes with the route (heights above the route
origin's elevation; [avionics-buses.md](avionics-buses.md), obstacle list), where the
flight management's planner flies round, over or through them
([obstacle-avoidance.md](../design/obstacle-avoidance.md)). The helicopter is checked against
them: a contact is a crash. Design and requirements: [obstacles.md](../design/obstacles.md).

### Commands

Positions are `n= e=` (m north and east of the origin) or `lat= lon=` (deg); heights are
`height=` (bottom to top, m; default 60, a channel 100) and `base=` (bottom above the lowest
ground under it, m; default 0), or `bottom_msl= top_msl=` (m above mean sea level). Lengths in m,
headings in deg true. A refused command changes nothing and is logged (`Rejected command`).

`hidden=1` on any shape, when it is added or with `obs move`, makes it a **hidden obstacle**
(`hidden=0` an ordinary one again): it stands in the world, is drawn, can be hit and is seen by
the forward cameras ([Camera](#camera)), but the route upload leaves it out, so the lanes know of
it only when they see it. A channel's walls and roof are hidden together. A saved set keeps the
key.

| Command | Effect |
|---|---|
| `obs add block n= e= len= wid= [hdg=] [height=] [base=]` (or `box`) | A box: length along the heading, width across it |
| `obs add cyl n= e= r= [height=] [base=]` (or `cylinder`) | A vertical cylinder |
| `obs add wall n1= e1= n2= e2= [thick=] [height=] [base=]` | A wall from point 1 to point 2, `thick` 3 m by default |
| `obs add wire n1= e1= n2= e2= [dia=] [height=] [top_msl=]` | A wire (power line, cable) from point 1 to point 2: `dia` its diameter (25 mm by default, 3 mm to 0.2 m), `height` its top above the highest ground under it (25 m by default) or `top_msl`. It floats: nothing holds it up. Usually `hidden=1`: the cameras hardly see it, the obstacle lidar does ([night-sensing.md](../design/night-sensing.md)) |
| `obs add channel n1= e1= n2= e2= [gap=] [thick=] [roof=0\|1] [height=] [base=]` | Two walls either side of the centreline from point 1 to point 2, `gap` between them (90 m), `thick` each (5 m); `roof=1` adds a roof 3 m thick over both (a tunnel). The walls and the roof share a group number `g` |
| `obs move <id>\|g<k> key=value ...` | Change an obstacle or a channel: the keys of its shape, `dn= de=` to shift it; a wall also takes `n= e= len= hdg=` (about its middle), a channel `n= e=` (its middle). A channel's wall or roof number moves the whole channel |
| `obs del <id>\|g<k>` / `obs clear` | Delete one (a channel's part deletes the channel) / every obstacle |
| `obs list` | One event per obstacle and channel |
| `obs know on\|off` | Whether the lanes are told: `off` sends an empty obstacle list with the next upload (the route is flown as drawn). Default `on`. A hidden obstacle is never sent |
| `obs save <name>` / `obs load <name>` / `obs sets` | Save the set as `<name>.obs` in the obstacle folder (`obstacles/`, or `--obstacles DIR`) / replace the set with a saved one / list the saved sets. Names: letters, digits, `-`, `_` |

In a scenario file, `obs` lines run before the start on an emptied set, and
`check no_collision [pending]` and `check landed <m> [pending]` set the checks reported below.

### `obstacles` in `status`

```json
"obstacles":{"rev":12,"up_rev":12,"know":true,"max":32,"margin":25.0,
  "list":[{"id":1,"shape":"block","g":0,"n":610.00,"e":750.00,"lat":45.5941780,"lon":-122.5883722,
           "hl":90.00,"hw":100.00,"hdg":90.00,"bot":0.00,"top":140.00,"gnd":0.00,"hid":false},
          {"id":5,"shape":"wall","g":1,"n":47.50,"e":2450.00,"lat":45.5891264,"lon":-122.5665000,
           "hl":450.00,"hw":2.50,"hdg":90.00,"bot":0.00,"top":150.00,"gnd":0.00,"hid":false}],
  "ch":[{"g":1,"roof":false,"n1":0.00,"e1":2000.00,"n2":0.00,"e2":2900.00,"gap":90.00,"thick":5.00,
         "bot":0.00,"top":150.00,"gnd":0.00,"hid":false}],
  "up_ids":[1,5,6],"sets":["demo_course"],"dir":"obstacles",
  "closest":412.3,"closest_id":1,"collided":false,"crashed":false,"hit_id":0,"hit":"",
  "dest":{"n":0.00,"e":3600.00},
  "checks":[{"kind":"no_collision","r":0.0,"pending":false,"res":"WAIT","text":""},
            {"kind":"landed","r":30.0,"pending":true,"res":"WAIT","text":""}]}
```

- `rev`: changes to the set; `up_rev`: the `rev` sent with the last upload (they differ when the
  obstacles changed after it). `know`: the lanes are told. `max`: obstacles the set holds.
  `margin`: the planner's lateral margin the ground station draws when the lanes do not report
  theirs (`mission.fms.plan_cfg.margin_m`).
- `list[]`: every obstacle. `shape`: `block`, `cyl`, `wall`, `roof` (a channel's). `g`: the
  channel group, 0 for none. `n`, `e`: centre (m from the origin); `lat`, `lon`: the same, deg.
  `hl`, `hw`: half length (along `hdg`) and half width, m; a cylinder's radius is `hl`. `hdg`:
  deg true. `bot`, `top`: bottom and top, m above the origin elevation; `gnd`: the lowest ground
  under it, same reference (height above the ground = `top - gnd`). `hid`: a hidden obstacle,
  not sent to the lanes.
- `ch[]`: every channel: the ends of its centreline, `gap`, wall `thick`ness, `roof`, heights,
  `hid`.
- `up_ids`: the obstacle numbers in the order of the last upload (the hidden ones are not in
  it); the lanes' `mission.fms.prox` (index + 1 in that list) names the obstacle the aircraft is
  too close to.
- `sets`: saved sets in `dir`.
- `closest`: clearance of the closest part of the helicopter to the closest obstacle, m (`null`
  without obstacles; 0 in contact); `closest_id` that obstacle.
- `collided`: the aircraft hit an obstacle since the start; `crashed`: it crashed (an obstacle or
  anything else); `hit_id`, `hit`: which part hit which obstacle.
- `dest`: the destination of the checks, the last landing waypoint uploaded, or `null`.
- `checks[]`: the running scenario's checks. `kind`: `no_collision` or `landed` (within `r` m of
  `dest`). `res`: `WAIT`, `PASS`, `FAIL`. `pending`: the behaviour it checks is not built yet (it
  does not have to pass). `text`: why it passed or failed.

The crash banner is titled COLLISION when `collided` is true.

## Camera

The aircraft's forward stereo cameras, drawn by the simulator's own software renderer from its
terrain grid, obstacles and weather (no map imagery; design and requirements:
[camera.md](../design/camera.md)). `azos_sitl` starts with the cameras on (`--no-camera`: off)
and with the vision computer and the obstacle lidar on (`--no-vision`: off); a scenario switches
the vision computer off unless one of its lines says `vision on`, and it is on again when the
scenario is stopped or another start is taken ([night-sensing.md](../design/night-sensing.md)
section 9).

### Commands

| Command | Effect |
|---|---|
| `cam on` / `cam off` | Switch the cameras. The frame counter starts again |
| `cam fault <left\|right\|both> <none\|fail\|freeze\|blind\|shift>` | Inject or remove a camera failure. `fail`: no picture; `freeze`: the last picture again and again, the frame counter running; `blind`: flooded with stray light, next to no contrast; `shift`: turned 0.5° about two axes, so that the calibration no longer fits. `fault clear` removes them too |
| `cam noise <0..10>` | Scale of the sensor noise (1 nominal, 0 none) |
| `cam watch on` / `cam watch off` | Send this client the picture messages below, or stop. Up to 8 clients watch at a time; the command is refused for a ninth |

A refused command changes nothing and is logged (`Rejected command`). In a scenario file a `cam`
line runs when the aircraft is released, like any command without a time.

### `camera` in `status`

```json
"camera":{"on":true,"w":480,"h":270,"hz":10.00,"latency_ms":60.0,"baseline_m":2.00,"f_px":500.0,
          "seq":123,"t":12.300,"exp_ms":0.427,"gain":1.00,"mean":[94.0,93.8],"valid":[true,true],
          "fault":["none","none"],"noise":1.00,"frame_ms":9.50,"slice_ms":0.180}
```

- `on`: the cameras are switched on. `w`, `h`: the picture, pixels. `hz`: frames a second of
  simulation time. `latency_ms`: from the exposure to the delivery of a frame. `baseline_m`,
  `f_px`: distance between the cameras and nominal focal length.
- `seq`: counter of the latest delivered frame (0: none since the cameras were switched on or
  the simulation started); `t`: simulation time of its exposure, s. `exp_ms`, `gain`: its
  exposure time and analogue gain. `mean`: mean grey level of the left and of the right
  picture. `valid`: each camera delivered a picture.
- `fault`: the injected failure of the left and of the right camera (`none`, `fail`, `freeze`,
  `blind`, `shift`). `noise`: the noise scale.
- `frame_ms`: processor time the simulator spent drawing that stereo frame; `slice_ms`: the
  longest piece of it done in one simulation step.

### Picture message (binary, 10 a second, only to clients that sent `cam watch on`)

One binary WebSocket frame per delivered camera frame: the **left** picture. 32 bytes, then
`width` × `height` grey levels (0 black to 255 white), row by row from the top. Multi-byte fields
are little-endian.

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | `AZCM` |
| 4 | 1 | Layout version, 1 |
| 5 | 1 | Camera: 0 left, 1 right |
| 6 | 1 | Flags: bit 0 the camera delivered a picture, bit 1 the cameras are on |
| 7 | 1 | Injected failure of that camera: 0 none, 1 fail, 2 freeze, 3 blind, 4 shift |
| 8 | 4 | Frame counter |
| 12 | 4 | Simulation time of the exposure, ms |
| 16 | 2 | Width, pixels |
| 18 | 2 | Height, pixels |
| 20 | 4 | Exposure time, µs |
| 24 | 2 | Analogue gain × 100 |
| 26 | 1 | Mean grey level |
| 27 | 5 | 0 |

A message is left out for a client that has more than 2 MB unsent: a page that draws slower than
the cameras skips pictures instead of falling behind. A client that did not ask gets none, so the
other pages carry no extra load. `camera.html` on the simulator's port shows the picture in a
window of its own; the ground station's CAMERA button shows it over the page.

## Vision computer

The simulated vision computer (`sim/vision_unit.c`): the AZOS unit that runs `apps/vision` on the
camera pictures and the obstacle lidar's scans and sends the sensed-obstacle report to the three
lanes (design and requirements: [vision.md](../design/vision.md),
[night-sensing.md](../design/night-sensing.md), report layout:
[avionics-buses.md](avionics-buses.md) section 12). It is powered with the cameras and the lidar:
`vision on` switches them on (the lidar unless it was switched off with `lidar off`).

### Commands

| Command | Effect |
|---|---|
| `vision on` / `vision off` | Power the unit (and the cameras) on or off. A unit switched on boots at once; its obstacle map starts empty |
| `vision reset` | Stop the unit and boot it again 200 ms later |
| `vision calib <fail\|ok>` | Make the calibration memory unreadable (or readable again) at the next boot |
| `vision nav <1\|2> <ok\|fail>` | Take away (or give back) the validity of a navigation source's attitude, position and height |
| `vision nav <1\|2> hdg <deg>` | Add a heading error to a navigation source (-180 to 180) |
| `vision link <a\|b\|c\|all> <ok\|off\|corrupt>` | Cut a link to a lane, or flip a bit of every 13th byte on it |
| `lidar on` / `lidar off` | The obstacle lidar's switch (crew or maintenance): on by default; off, it is not powered and sends no scans (the unit records LID_LOST and the lanes show LIDAR FAIL) |
| `lidar fault <none\|fail\|freeze\|bloom\|blind\|bit>` | Inject a lidar failure: no scans, the same scan again, every echo saturated, the window obscured, its built-in test failed. `fault clear` removes it and switches the lidar on |

`fault clear` removes the injected failures too. A refused command changes nothing and is
logged.

### `vision` in `status`

```json
"vision":{"on":true,"running":true,"boots":1,"report":true,"status":63,"valid":true,"cam_l":true,
          "cam_r":true,"align":true,"nav":true,"pace":true,"more":false,"count":2210,"seq":548,
          "age_ms":96,"rpt_age_ms":12,"n":1,"frame":549,
          "obst":[{"id":3,"conf":71,"age":12,"new":false,"open":false,"n":1180.4,"e":-22.0,
                   "len":28.0,"wid":24.0,"hdg":4.0,"top":131.5,"range":182.3,"brg":2.1,
                   "box":[221.0,96.5,262.4,140.0]}],
          "pictures":548,"dropped":3,"units":115,"outcome":"mapped","cpu_ms":13.40,
          "sensing":{"cams_used":true,"lidar_used":true,"lidar_ready":true,"lidar_check":true,"scan":548,
                     "reach":389,"reach_short":false,"light":"day","exp_gain":0.4,"echoes":6873,
                     "ground":6873,"kept":0,"isolated":0},"faults":[],
          "links":[{"good":2210,"bad":0,"err":0,"fault":"ok"},{"good":2210,"bad":0,"err":0,"fault":"ok"},
                   {"good":2210,"bad":0,"err":0,"fault":"ok"}]}
```

- `on`: the unit is powered; `running`: AZOS runs on it; `boots`: times it started.
- `report`: a lane's monitor accepted a report (the fields up to `n` come from the newest one).
  `status`: its status byte; `valid`, `lidar`, `cam_l`, `cam_r`, `align`, `nav`, `pace`, `more`: its bits.
  `count`: message counter; `seq`: frame counter of the pictures its obstacles come from;
  `age_ms`: from that exposure to the report; `rpt_age_ms`: since the monitor received it;
  `n`: obstacles in it.
- `frame`: the camera's latest frame counter.
- `obst`: the reported obstacles. `id`, `conf` (percent), `age` (pictures), `new`, `open` (top not
  seen) as reported; `n`, `e`: centre in the simulator's frame, m; `len`, `wid`: full length and
  width, m; `hdg`: direction of the length, deg true; `top`: m above mean sea level; `range`,
  `brg`: from the aircraft to the centre, m and deg; `box`: extent of the obstacle's box in the
  left camera's latest picture, pixels (x0, y0, x1, y1), `null` when it is not in front of the
  camera.
- `pictures`, `dropped`: picture pairs worked and left out by the sensing partition; `units`:
  releases the last pair took (at most 128); `outcome`: what came of the last pair (`none`,
  `mapped`, `camera`: a picture check failed, `align`: out of alignment, `nofix`: no navigation
  for its exposure, `place`: the map was moved or started again, `lidar`: the lidar's scan
  alone and it was not used); `cpu_ms`: this computer's processor time for the last pair.
- `sensing`: the sensors and the choice between them (HLR-VIS-051 to HLR-VIS-058): `cams_used`,
  `lidar_used`: whose sightings went into the map at the last exposure; `lidar_ready`: its
  calibration was read and accepted; `lidar_check`: its scans pass their own check (held over
  bad and good scans); `scan`: the newest scan's counter; `reach`: the reach for the reference
  wire, m; `reach_short`: shorter than VIS_REACH_SHORT_M (the lidar bit is cleared); `light`:
  `low` once the exposure has been long for VIS_LIGHT_LOW_US (the cameras are not matched while
  the lidar is good), else `day`; `exp_gain`: exposure (ms) times gain of the last pair;
  `echoes`, `ground`, `kept`, `isolated`: counts of the last scan (beams with an echo, ground,
  obstacle echoes kept, near ones left out as rain).
- `faults`: maintenance names of the faults the unit holds detected (`faults/vision.ini`).
- `links`: per lane A, B, C: reports the monitor accepted and refused, the reason of the last
  refusal (`vis_icd_result_t`, 0 for a frame refused by its FCS) and the injected fault.

The ground station's camera window shows the report: a VISION bar (state, why it is not valid,
the unit's processor time), each obstacle's box over the picture (solid when the report is
valid, dashed when not, amber when new) with its identity and range, and a list of the
obstacles.

## Signals

Units: SI, angles in degrees, rates in deg/s, engine values in percent or deg C.

Aircraft truth, group `Aircraft (truth)`:

Obstacles (truth), group `Obstacles (truth)`: `obs.closest` m (clearance of the closest obstacle,
as in `status.obstacles.closest`), `obs.closest_id`, `obs.collision` (0/1).

`sim.pos_n` m, `sim.pos_e` m, `sim.alt` m, `sim.vn` `sim.ve` `sim.vd` m/s, `sim.u` `sim.v` `sim.w`
m/s, `sim.tas` m/s, `sim.gs` m/s, `sim.phi` `sim.theta` `sim.psi` deg, `sim.p` `sim.q` `sim.r`
deg/s, `sim.nz` g, `sim.wow` (0/1), `sim.wind_n` `sim.wind_e` m/s, `sim.agl` m (skids above the
ground: the terrain grid, or flat ground at the origin's elevation, plus the IG's correction),
`sim.ground` m (that ground under the aircraft, above the origin's elevation: the 3D view draws the
aircraft at `sim.alt - sim.ground` above its own ground, the IG's height above its terrain).

Rotor and engines (truth), group `Rotor and engines (truth)`:

`sim.nr` %, `sim.thrust_kn` kN, `sim.power_kw` kW, `sim.tr_thrust_kn` kN, `sim.tr_speed` %
(tail gearbox output speed, in % of its speed at 100 % NR; it runs down after a drive failure),
`sim.flap_fwd_deg` `sim.flap_right_deg` deg (main rotor tip-path-plane tilt forward and right
relative to the shaft), `sim.coning_deg` deg, `sim.inflow` m/s (induced velocity through the
disc), `sim.eng1_n1` %, `sim.eng1_tot` degC, `sim.eng1_tq` %, `sim.eng1_running` (0/1),
`sim.eng1_starter` (0/1, starter motor engaged), and the same for `eng2`.

Drive train and fuel (truth), group `Drive train and fuel (truth)`:

`sim.eng1_n2` % (power turbine, referred to the rotor), `sim.eng1_ff` kg/h, `sim.eng1_fuel_press`
bar, `sim.eng1_oil_press` bar, `sim.eng1_oil_temp` degC, `sim.eng1_oil_qty` l, and the same for
`eng2`; `sim.fuel_main` `sim.fuel_supply1` `sim.fuel_supply2` `sim.fuel_total` `sim.fuel_used`
kg, `sim.mass` kg, `sim.mgb_oil_press` bar, `sim.mgb_oil_temp` `sim.tgb_oil_temp` degC,
`sim.mgb_tq` % (main gearbox torque, 100 % = twice the 432 kW engine MCP at 100 % NR), `sim.vib_1r` `sim.vib_nr`
`sim.vib_tr` in/s (main rotor once and N per rev, tail drive shaft). Rotor brake:
`sim.rbrk_lever` (0/1), `sim.rbrk_apply` (pads, 0..1), `sim.rbrk_torque` N m (on the main rotor
shaft), `sim.rbrk_disc_temp` degC, `sim.rbrk_energy` J (taken since the start),
`sim.rbrk_damaged` `sim.rbrk_failed` (0/1).

Actuators and blade pitch (truth), group `Actuators (truth)`:

`sim.act_fwd`, `sim.act_left`, `sim.act_right`, `sim.act_tail` (servo position, -1 to 1),
`sim.coll_deg`, `sim.lon_deg`, `sim.lat_deg`, `sim.tr_deg` deg, `sim.hyd1`, `sim.hyd2` bar.

Actuators and Motor Control Electronics, group `Actuators (MCE)` (written below for `fwd`;
also `left`, `right` and `tail`):

- Actuator: `act.fwd.cmd` (voted servo command, -1 to 1), `act.fwd.pos` (ram position, -1 to
  1), `act.fwd.rate` 1/s, `act.fwd.load_kn` kN (aerodynamic load on the ram), `act.fwd.ff` %
  (force fight: half the spread of the driving channels' currents, percent of one
  channel's rated current, simulation truth), `act.fwd.inner` (main-rotor servos: valve slide
  position as a fraction of its stroke; tail: motor speed in rad/s), `act.fwd.dp1`
  `act.fwd.dp2` bar (load pressure across each ram half; main-rotor servos only),
  `act.fwd.bypass` (bit 0 and bit 1: bypass valve of half 1 and half 2 open; main-rotor servos
  only), and from the flight software `act.fwd.eq` (equalisation added to this lane's
  command), `act.fwd.fcs_ff` % (force fight as the lane sees it) and `act.fwd.flags`
  (actuator findings: 1 ram jammed, 2 valve slide jammed, 4 bypass 1, 8 bypass 2, 16 no
  channel left, 32 no hydraulic power).
- Channel, written for channel `A` (also `B` and `C`): `act.fwd.A.state` (enum `TEST`,
  `STANDBY`, `ENGAGED`, `FAILED`, `OFF`, `HALTED`; simulation truth), `act.fwd.A.cmd` (the
  position command the MCE is following), `act.fwd.A.cur` A (coil current: the MCE's filtered
  reading while its power stage drives, otherwise the true coil current),
  `act.fwd.A.tcoil` `act.fwd.A.telec` degC (coil and electronics temperatures),
  `act.fwd.A.bits` (the MCE's findings, HAL_MCE_BIT_* in hal/include/hal.h: 1 command
  timeout, 2 command invalid, 4 LVDT, 8 coil open, 16 coil short, 32 power stage, 64 current
  sensor, 128 over-temperature, 256 temperature high, 512 undervoltage, 1024 ram jam, 2048
  secondary slide, 4096 self-test), and from the flight software `act.fwd.A.fcs` (enum `NO
  DATA`, `TEST`, `STANDBY`, `ENGAGED`, `FAILED`, `LOST`) and `act.fwd.A.fflags` (1 status
  lost, 2 MCE halted, 4 bus loss, 8 status invalid, 16 force fight, 32 command withheld).

Flight control computer, group `FCS` (from the first engaged lane):

`fcs.phase` (enum), `fcs.law` (enum), `fcs.hover` (enum `NONE`, `DECEL`, `HOLD`),
`fcs.autorot_landing` (enum `OFF`, `GLIDE`, `FLARE`, `LEVEL`: stage of the automatic autorotative
landing), `fcs.tr_fail` `fcs.tr_speed_low` `fcs.tr_yaw_evidence` `fcs.tr_idle` (0 or 1: tail
rotor drive failure latched, tail gearbox speed low, yaw not answering the tail rotor command,
engines commanded to idle), `fcs.phi` `fcs.theta` `fcs.psi` deg, `fcs.p` `fcs.q` `fcs.r`
deg/s, `fcs.ias` m/s, `fcs.gs` m/s, `fcs.alt` m, `fcs.agl` m (height above ground: radar, flight-plan aerodrome elevation or held ground elevation; absent when unknown or declared invalid), `fcs.ra` m (radar height, absent above the radar's 400 m range), `fcs.agl_src` (enum `NONE`, `RADAR`, `PLAN`, `HELD`, `INVALID`: declared invalid, no radar track and the height without the radar below 600 m or missing, HLR-FCS-351), `fcs.gnd_elev` m (ground elevation learned from the radar), `fcs.hdot` m/s, `fcs.vx` `fcs.vy`
m/s (forward and right ground speed in the heading frame), `fcs.nr` %,
`fcs.pilot_lon` `fcs.pilot_lat` `fcs.pilot_coll` `fcs.pilot_ped`,
`fcs.cmd_theta` `fcs.cmd_phi` `fcs.cmd_psi` deg, `fcs.cmd_hdot` m/s, `fcs.cmd_vx` `fcs.cmd_vy`
m/s, `fcs.cmd_alt` m, `fcs.out_coll` `fcs.out_lon` `fcs.out_lat` `fcs.out_ped`,
`fcs.servo_fwd` `fcs.servo_left` `fcs.servo_right` `fcs.servo_tail` (voted),
`fcs.eng1_state` (enum), `fcs.eng1_wf`, `fcs.eng1_abort` (enum), `fcs.eng1_relights`, `fcs.eng2_state`
(enum), `fcs.eng2_wf`, `fcs.eng2_abort` (enum), `fcs.eng2_relights`,
`fcs.cas_warn` `fcs.cas_caut` `fcs.cas_adv` (counts).

Drive train and fuel as the flight computer reads them, group `Drive train and fuel (FCS)` (from
the P1 engine telemetry of the first engaged lane; NaN without a lane):

`fcs.eng1_n2` %, `fcs.eng1_ff` kg/h, `fcs.eng1_fuel_press` bar, `fcs.eng1_oil_press` bar,
`fcs.eng1_oil_temp` degC, and the same for `eng2`; `fcs.mgb_oil_press` bar, `fcs.mgb_oil_temp`
`fcs.tgb_oil_temp` degC, `fcs.mgb_tq` %, `fcs.vib_1r` `fcs.vib_nr` `fcs.vib_tr` in/s,
`fcs.fuel_main` `fcs.fuel_supply1` `fcs.fuel_supply2` kg (tank gauges), `fcs.fuel_qty` kg and
`fcs.fuel_burn` kg/h (filtered), `fcs.fuel_endurance` min (NaN when not computed, as
`status.fuel`), `fcs.fuel_low` (0/1). Discretes (0/1): `fcs.chip_eng1` `fcs.chip_eng2`
`fcs.chip_mgb` `fcs.chip_tgb` (chip detector bridged), `fcs.fuel1_bypass` `fcs.fuel2_bypass`
(filter impending bypass), `fcs.fuel1_boost` `fcs.fuel2_boost` (boost pump pressure present),
`fcs.fuel1_xfer` `fcs.fuel2_xfer` (transfer pump delivering), `fcs.fuel1_low` `fcs.fuel2_low`
(supply-tank low-level switch), `fcs.rotor_brake` (rotor brake lever applied, as the lanes vote it).

Lanes, groups `Lane A`, `Lane B`, `Lane C` (shown for A):

`laneA.engaged` (0/1), `laneA.health` (enum OK/DEGRADED/FAILED), `laneA.servo_fwd`
`laneA.servo_left` `laneA.servo_right` `laneA.servo_tail` (the lane's own command before
voting), `laneA.miscompare` (largest difference from the voted command), `laneA.cpu` % of the
minor frame, `laneA.claw_us` (control-law task time, microseconds), `laneA.overruns`.

Flight management, group `FMS` (from the first engaged lane):

`fms.phase` (enum), `fms.leg`, `fms.engaged` (0/1), `fms.dtg` m, `fms.eta` s, `fms.xte` m,
`fms.alt_tgt` m, `fms.alt_dev` m, `fms.spd_tgt` m/s, `fms.wpt_dist` m, `fms.go_arounds`.

Electrical power, group `Electrical power` ([electrical-power.md](../design/electrical-power.md)).
The simulator's truth: `elec.bus1_v` `elec.bus2_v` `elec.batt_v` `elec.ess_v` V (DC BUS 1, DC BUS 2,
battery bus, essential bus), `elec.<bus>_load` A, `elec.<bus>_fault` (NONE, SHORT, INTERRUPT);
`elec.gen1` `elec.gen2` (OFF, ON LINE, FAILED, TRIPPED), `elec.gen1_a` `elec.gen2_a` A,
`elec.tie1_a` `elec.tie2_a` A (from the DC bus to the battery bus), `elec.feed1_a` `elec.feed2_a`
`elec.feed3_a` A (essential bus feeders from DC BUS 1, DC BUS 2, battery bus), `elec.batt_a` A
(positive: discharging), `elec.batt_soc` %, `elec.batt_fail` (0/1), `elec.epu_a` A,
`elec.endurance` min (no value unless the battery is the only source); the switches `elec.sw_bat`
`elec.sw_gen1` `elec.sw_gen2` `elec.sw_tie1` `elec.sw_tie2` `elec.sw_shed` (1: EMERG) `elec.sw_epu`
(0/1); the contactors `elec.k_gc1` `elec.k_gc2` `elec.k_btc1` `elec.k_btc2` `elec.k_bc` `elec.k_ef1`
`elec.k_ef2` `elec.k_ebc` `elec.k_sbc1` `elec.k_sbc2` `elec.k_epu` (OPEN, CLOSED, TRIPPED); and
the power of each consumer `elec.c_lane_a` `elec.c_lane_b` `elec.c_lane_c` `elec.c_bcu` (the backup control unit) `elec.c_pfd` `elec.c_nd`
`elec.c_eng` `elec.c_cas` `elec.c_stby` `elec.c_ess` `elec.c_main1` `elec.c_main2` `elec.c_shed1`
`elec.c_shed2` (0/1). A display page shows NO POWER while its `elec.c_<display>` is 0.

What the source lane reads from the electrical power monitor: `fcs.elec_ok` (0/1),
`fcs.elec_bus1_v` `fcs.elec_bus2_v` `fcs.elec_ess_v` `fcs.elec_batt_v` V, `fcs.elec_gen1_a`
`fcs.elec_gen2_a` `fcs.elec_batt_a` A, `fcs.elec_batt_soc` %, `fcs.elec_status` (`HAL_ELEC_ST_*`
bits), `fcs.elec_det` (bit m: monitor m of `fcs_elec_mon_t` confirmed: 0 data, 1 and 2 generators,
3 to 5 DC BUS 1, DC BUS 2, ESS BUS off, 6 battery only, 7 battery low, 8 battery off line, 9 battery
discharging, 10 and 11 bus ties), `fcs.elec_endurance` min (no value unless on battery only).

Backup control unit, group `Backup control unit` (the unit's own data, not a lane's):
`bcu.state` (OFF, STANDBY, ARMED, ENGAGED, HALTED), `bcu.powered`, `bcu.armed`, `bcu.engaged`,
`bcu.by_pilot` (1: by the guarded switch), `bcu.sw` (guarded switch), `bcu.wow` (its own
weight-on-wheels discrete), `bcu.fault_out` (its "fault" discrete), `bcu.faults` (bit c: fault code
c of `faults/bcu.ini` active), `bcu.records` (fault records written), `bcu.gyro_ok`, `bcu.heard`
(MCE channels it hears, of 12), `bcu.channels` (MCE channels in backup mode, of 12),
`bcu.lane_driven` (actuators it sees driven by a lane, of 4), `bcu.gyro_p` `bcu.gyro_q`
`bcu.gyro_r` deg/s, `bcu.stick_coll` `bcu.stick_lon` `bcu.stick_lat` `bcu.stick_ped` (inceptor
positions it uses), `bcu.trim_coll` `bcu.trim_lon` `bcu.trim_lat` `bcu.trim_ped` (axis trims),
`bcu.cmd_fwd` `bcu.cmd_left` `bcu.cmd_right` `bcu.cmd_tail` (its servo commands, half strokes);
`sim.common_fault` (none, halt, freeze, ramp); from the source lane `fcs.backup_active` and
`fcs.backup_link` (0/1: an own MCE channel is in backup mode; the backup is available). With the
backup engaged and no lane listing it, the status `cas` list carries the unit's own BACKUP FCS
warning, and `annunc` the MASTER WARNING it lights.

Per lane, in group `Lane A` (B, C): `laneA.powered` (0/1, truth), `laneA.supply_v` V (the voltage
the lane measures at its supply input), `laneA.pwr` (OK, INTERRUPT, DOWN), `laneA.pwr_interrupts`
(supply interrupts ridden through), `laneA.away` (0/1: the source lane holds this lane as away
after its announced power-down).
