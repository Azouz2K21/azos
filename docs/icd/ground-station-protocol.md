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
 "pad":{"backend":"sdl","enabled":true,"connected":true,"active":true,
        "name":"DualSense Wireless Controller","kind":"PS5","conn":"usb","count":1,"error":""}}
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
- `pad`: the game controller the simulator reads itself (see `pad` below). `backend`: `sdl`
  (built with SDL3) or `none`. `enabled`: native input allowed (not `--no-pad`) and switched on
  (`pad on`). `connected`: a controller is open. `active`: it has control of the cockpit
  inceptors (it takes control when a stick moves; an `in` command from the ground station takes
  it back). While `enabled` and `connected` are true the ground station does not read the
  gamepad itself, and sends `in` only while the keyboard flies. `kind`: `PS5`, `PS4`, `XBOX`, ...;
  `conn`: `usb` or `bluetooth`; `count`: controllers found; `error`: why there is none.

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
 "pattern":null,"cam":3,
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
  native controller (the ground station changes the camera when it changes).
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
| `btn <name>` | Momentary button: `ap_alt`, `ap_hdg`, `ap_spd`, `ap_nav`, `hover`, `auto_to`, `auto_land`, `ap_off`, `fcc_reset`, `ibit`, `mw_ack` (MASTER WARNING lamp), `mc_ack` (MASTER CAUTION lamp) |
| `sw eng1 <OFF\|IDLE\|FLY>` | Engine 1 control switch (same for `eng2`) |
| `sw maint <ON\|OFF>` | Ground maintenance switch |
| `sw law <AUTO\|DIRECT>` | Pilot selection of direct law |
| `sw lane <A\|B\|C> <ON\|OFF>` | Lane power |
| `sel hdg <deg>` / `sel alt <m>` / `sel spd <m/s>` | Autopilot references |
| `sel wp <north_m> <east_m>` | Navigation waypoint |
| `fault <sensor> <lane> <mode> [value]` | Sensor fault. `sensor`: `imu`, `ahrs`, `air`, `radalt`, `gnss`, `incept`, `lvdt`, `nr`. `lane`: `A`, `B`, `C`. `mode`: `none`, `freeze`, `bias`, `noise`, `hardover`, `invalid`, `drift`. |
| `fault lane <A\|B\|C> <none\|halt\|hardover\|babble>` | Lane processor fault |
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
| `maint <A\|B\|C> <command>` | Maintenance port command: `status`, `faultlog`, `clearlog`, `ibit`, `rig <fwd\|left\|right\|tail> <-1..1>`, `rig off`, `params` |
| `pad list` | List the game controllers in the event log |
| `pad select <n>` | Use controller `n` of the list (remembered by name) |
| `pad on` / `pad off` | The simulator reads the controller natively (needs an SDL3 build) / leaves it to the ground station |
| `pad test` | 1.5 s demonstration: rumble pattern, trigger resistance, caution then warning colour (through the browser when there is no native controller) |
| `pad pulse` | One mild rumble pulse (300 ms at 25 %) |
| `pad set <key> <value>` | Feedback settings, saved in `controller.cfg`: `intensity <0..1>`, `native <0\|1>`, `coll <stick\|r2>`, `pedal_feel <0..8>`, `calm <r,g,b>`, `select <name>`, `fx.<seat\|rotor\|drive\|etl\|vrs\|stall\|turb\|engine\|ground\|failures\|soft_stop\|detent\|shaker> <0\|1>`, `out.<triggers\|lightbar\|player_leds\|mute_led> <0\|1>` |
| `pad save` | Save the settings now |

## Signals

Units: SI, angles in degrees, rates in deg/s, engine values in percent or deg C.

Aircraft truth, group `Aircraft (truth)`:

`sim.pos_n` m, `sim.pos_e` m, `sim.alt` m, `sim.vn` `sim.ve` `sim.vd` m/s, `sim.u` `sim.v` `sim.w`
m/s, `sim.tas` m/s, `sim.gs` m/s, `sim.phi` `sim.theta` `sim.psi` deg, `sim.p` `sim.q` `sim.r`
deg/s, `sim.nz` g, `sim.wow` (0/1), `sim.wind_n` `sim.wind_e` m/s.

Rotor and engines (truth), group `Rotor and engines (truth)`:

`sim.nr` %, `sim.thrust_kn` kN, `sim.power_kw` kW, `sim.tr_thrust_kn` kN,
`sim.eng1_n1` %, `sim.eng1_tot` degC, `sim.eng1_tq` %, `sim.eng1_running` (0/1), and the same
for `eng2`.

Actuators and blade pitch (truth), group `Actuators (truth)`:

`sim.act_fwd`, `sim.act_left`, `sim.act_right`, `sim.act_tail` (servo position, -1 to 1),
`sim.coll_deg`, `sim.lon_deg`, `sim.lat_deg`, `sim.tr_deg` deg, `sim.hyd1`, `sim.hyd2` bar.

Flight control computer, group `FCS` (from the first engaged lane):

`fcs.phase` (enum), `fcs.law` (enum), `fcs.hover` (enum `NONE`, `DECEL`, `HOLD`), `fcs.phi` `fcs.theta` `fcs.psi` deg, `fcs.p` `fcs.q` `fcs.r`
deg/s, `fcs.ias` m/s, `fcs.gs` m/s, `fcs.alt` m, `fcs.agl` m, `fcs.hdot` m/s, `fcs.vx` `fcs.vy`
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
