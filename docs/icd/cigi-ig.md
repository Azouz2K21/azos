# ICD: simulator to image generator (CIGI 3.3)

Interface between the software-in-the-loop simulator (`azos_sitl`, host) and an external
image generator (IG), such as the Unreal Engine IG in `ig/unreal/` or the mock in
`tools/mock_cigi_ig.py`. Test equipment, not airborne software.

The link uses a subset of the Common Image Generator Interface, version 3.3 (SISO-STD-013-2002,
CIGI ICD 3.3). Packet layouts, field order, units and bit positions are those of that ICD;
this document lists the packets used and what the simulator puts in them.

Host side: `sim/cigi.c` (encoder and decoder), `sim/ig_host.c` (frames, commands, status),
`sim/ig_geo.c` (geodesy), constants in `sim/cigi_params.h` and `sim/ig_params.h`.
Golden bytes for every packet: `tools/cigi_golden.py`.

## Transport

| Item | Value |
|---|---|
| Protocol | UDP/IPv4, one CIGI message per datagram |
| IG address | `--ig HOST:PORT` on the simulator command line, or the `ig connect` command. Default port of the Unreal IG: 47100 |
| Host port | Any free port (or the one given to `ig connect`); shown in the status (`local_port`) |
| IG answers | To the source address and port of the host's datagrams |
| Largest message | 1400 bytes (worst case of the subset: 1256 bytes) |
| Byte order | The host sends big-endian (magic number 8000h in bytes 6..7 of IG Control). Both ends accept a little-endian peer (magic read as 0080h) |
| Versions | Major 3, minor 3 |
| First packet | IG Control (host to IG), Start of Frame (IG to host). Anything else is a malformed message |
| Unknown packets | Skipped by their Packet Size field |

## Timing

The host sends one message per frame at 60 Hz of wall-clock time from the simulator's main
loop, independent of the 1.6 kHz model step. The IG renders at its own rate and extrapolates
the ownship between host frames from Rate Control. Slow packets are spread over the frames
(frame number `f`):

| Packets | When |
|---|---|
| IG Control, Entity Control, Rate Control (ownship), 17 Articulated Part Control, 2 Rate Control (rotor hubs) | every frame |
| Component Control (lights, engines, rotor, system origin, system state, view mode) | `f % 6 == 1` (10 Hz) |
| Celestial Sphere, Atmosphere, 2 Weather Control | `f % 60 == 2` (1 Hz), and at once after connect |
| View Definition, View Control, Component Control (view glance) | `f % 60 == 3` (1 Hz), and at once after `ig view`, `ig fov`, a glance press or connect |
| HAT/HOT Request (ownship, then open point queries) | `f % 6 == 4` (10 Hz) |
| Component Control (system web server) | `f % 60 == 5` (1 Hz) |
| Component Control (menu input, aural alert and its text) | `f % 6 == 1` (10 Hz), and at once on a controller press or a new alert |
| Component Control (view look) | every frame while the controller looks round, once more at rest |

The IG answers every host message with one message that starts with Start of Frame and
carries the IG state (Event Notification) and the HAT/HOT responses that are ready. The host counts the link as connected while a
Start of Frame arrived within the last 1.0 s.

## Coordinate conventions

- **Simulator world**: flat Earth, north and east (m) from a geodetic origin, altitude up
  from the origin's elevation. Mapping to latitude and longitude: azimuthal-equidistant
  projection about the origin on a sphere of the Gaussian radius of curvature there, exactly as
  `groundstation/js/geo.js` (`toGeo`). Default origin: 52.0 N, 5.0 E, 0 m (geo.js
  `DEFAULT_ORIGIN`). The IG's origin follows the simulator's geo-reference: every `geo origin`
  (from the ground station, a scenario's `geo` line or the command line) that changes the place
  moves it there too. `ig origin` sets another one, kept until the geo origin changes again.
- **Altitude**: metres above mean sea level = origin elevation + simulator altitude.
- **Heading**: true heading = simulator heading + grid convergence, where the grid convergence
  is the true bearing of the simulator's north axis at the aircraft (zero at the origin, about
  sin(lat) x longitude difference away from it).
- **Reference point** of the ownship: the model's centre of gravity, 1.6 m above the bottom of
  the skids, 1.5 m below the rotor hub. Body axes x forward, y right, z down.
- **Velocities** (Rate Control): north, east, down in m/s, rotated by the grid convergence.
  Rates are per wall-clock second (model rate x simulation speed) and zero while the simulator
  is paused or the aircraft has crashed, so the IG holds the picture still.
- **Heights from the IG** (HOT) are above mean sea level. Google Photorealistic 3D Tiles give
  heights above the WGS84 ellipsoid; the IG converts them (see Datum).

## Host to IG

### IG Control (1, 24 bytes), every frame

| Field | Value |
|---|---|
| Database Number | 0 (one global round-earth database, no loads) |
| IG Mode | 1 Operate |
| Timestamp Valid | 1 |
| Extrapolation/Interpolation Enable | 1 |
| Host Frame Number | counts from 0 at connect |
| Timestamp | simulation time in 10 us ticks (wraps after 11.9 h) |
| Last IG Frame Number | from the last Start of Frame |

### Entity Control (2, 48 bytes), every frame: the ownship

| Field | Value |
|---|---|
| Entity ID | 0 |
| Entity State | 1 Active |
| Attach State, Collision Detection, Inherit Alpha, Ground Clamp | 0 (no clamping: the simulator owns ground contact) |
| Animation fields | 0 |
| Extrapolation/Interpolation Enable | 1 |
| Alpha | 255 |
| Entity Type | 135 (light twin-engine helicopter in the IG's model table) |
| Roll, Pitch | simulator bank and pitch, deg |
| Yaw | true heading, deg 0..360 |
| Latitude, Longitude | deg, double |
| Altitude | m above mean sea level, double |

### Rate Control (8, 32 bytes), every frame

1. **Ownship** (Entity 0, Apply to Articulated Part 0, Coordinate System 0 = world/NED):
   X/Y/Z Linear Rate = north, east, down velocity (m/s); Roll/Pitch/Yaw Angular Rate = Euler
   angle rates (deg/s).
2. **Main rotor hub** (Part 1, Apply to Articulated Part 1): Yaw Rate = rotor speed (deg/s,
   positive in the direction of rotation). 2378 deg/s at 100 %.
3. **Fenestron** (Part 11): Yaw Rate = 9.07 x rotor speed (`IG_TR_GEAR_RATIO`).

The IG turns the rotors with these rates and resets the azimuth from the part's Yaw at each
host frame, so the rotor shows its true speed without depending on the 60 Hz sampling.

### Articulated Part Control (6, 32 bytes), every frame: 17 parts of the ownship

Angles in deg, offsets in m, in the part's parent axes (x forward, y right, z down). Only the
fields listed are enabled.

| Part ID | Part | Fields |
|---|---|---|
| 1 | Main rotor hub | Yaw = azimuth of blade 1 from over the tail, in the direction of rotation (the rotor turns counter-clockwise seen from above) |
| 2..5 | Main rotor blades 1..4 (90 deg apart in the direction of rotation) | Roll = feathering pitch, Pitch = flap (up positive), Yaw = lead-lag (lag negative) |
| 6 | Swashplate | Z = -rise of the non-rotating ring (m), Roll = right side down, Pitch = front up |
| 7, 8, 9 | Servo rams forward, left, right | X = extension (m), 0.045 m at full command |
| 10 | Tail rotor servo | X = extension (m), 0.030 m at full command |
| 11 | Fenestron hub | Yaw = fan azimuth |
| 12 | Fenestron blades | Roll = blade pitch |
| 13 | Cyclic stick | Pitch = forward (12 deg at full), Roll = right |
| 14 | Collective lever | Pitch = up (20 deg from bottom to top) |
| 15 | Pedals | X = right pedal forward (m, 0.08 at full); left pedal opposite |
| 16 | Skids | Z = gear travel relative to the fuselage (negative = compressed, up to 0.15 m) |
| 17 | Searchlight | Yaw = pan right, Pitch = tilt up |

Blade angles at azimuth psi_k = hub azimuth + k x 90 deg:

- feathering = collective - lon x sin(psi_k) - lat x cos(psi_k) (the model's blade pitch
  angles; psi = 90 deg is the advancing, right side, where forward cyclic lowers the pitch, so
  the blade flaps lowest over the nose and the disc tilts forward);
- flap = coning + s x (beta_f x cos(psi_k) - beta_r x sin(psi_k)), with beta_f/beta_r the
  model's disc tilt forward/right, coning = 2.5 deg x thrust/weight - 1.5 deg x (1 - s) (droop
  of a stopped rotor), s = (Nr/100 %)^2 limited to 1 (a stopped rotor rests on its droop stops);
- lead-lag = -1.2 deg x power/432 kW (`HELI_P_MCP`).

Swashplate: the plane through the three servo attachment points (forward servo 0.25 m ahead of
the mast, left and right servos 0.125 m behind it and 0.2165 m to each side).

### Component Control (4, 32 bytes), 10 Hz

Floats in the data words are IEEE-754 single precision; a double occupies two words, high word
first (the bit pattern split in two).

| Class | Instance | Component ID | State | Data words |
|---|---|---|---|---|
| 0 Entity | 0 | 1 Navigation lights | 0 off, 1 on | - |
| 0 Entity | 0 | 2 Anti-collision strobes | 0/1 | - |
| 0 Entity | 0 | 3 Landing light | 0/1 | - |
| 0 Entity | 0 | 4 Searchlight | 0/1 | - |
| 0 Entity | 0 | 5, 6 Engine 1, 2 | 0 stopped, 1 running | 1: N1 %, 2: turbine outlet temperature degC, 3: torque % (floats) |
| 0 Entity | 0 | 7 Main rotor | 1 when turning (Nr > 5 %) | 1: Nr %, 2: thrust N, 3: power W, 4: induced velocity m/s, 5: coning deg, 6: engine rating W (`HELI_P_MCP`, 432 kW: the IG's scale of the power for the blade slap) (floats) |
| 13 System | 0 | 1 Geodetic origin | 1 when the geoid separation is given (`ig geoid`) | 1-2: latitude deg (double), 3-4: longitude deg (double), 5: elevation m MSL (float), 6: geoid separation m (float) |
| 13 System | 0 | 2 Simulation state | 0 running, 1 paused, 2 crashed | 1: simulation speed (float) |
| 13 System | 0 | 3 Web server (1 Hz, `f % 60 == 5`) | 1 | 1: the simulator's HTTP port (unsigned integer, its `--port`) |
| 13 System | 0 | 4 Aural alert | 0 none, 1 warning, 2 caution | 1: alert serial (a new one is a new alert to play), 2: CAS message number, 3: 1 while a warning is unacknowledged, 4: 1 when the IG is the player (unsigned integers) |
| 13 System | 0 | 5 Menu input | 1 | presses of the controller, counted since the start (unsigned integers): 1 menu (OPTIONS [Menu], and `ig menu`), 2 up, 3 down, 4 select (cross [A]), 5 back (circle [B]), 6: left (low 16 bits) and right (high 16 bits) |
| 13 System | 0 | 6 Aural text | 1 | the alert's CAS text, 4 ASCII characters a word, the first in the high byte, ending at a zero (at most 24) |
| 1 View | 0 | 1 View mode | 0 cockpit, 1 chase, 2 orbit, 3 tower, 4 free | 1-2: tower eye latitude (double), 3-4: longitude (double), 5: tower eye height m MSL (float), 6: view serial (unsigned integer: each view command of the host, the same view again included, has a new one) |
| 1 View | 0 | 3 Look | 1 while the controller looks round (R1 held + right stick) | 1: x right, 2: y up (-1..1), 3: rate deg/s at full deflection (floats) |
| 1 View | 0 | 2 Glance (with View Definition, 1 Hz, and at once on a press) | 1 | 1: glance presses (unsigned integer), 2: glance yaw deg right of the nose, 3: pitch deg, 4: horizontal FOV deg, 5: ease time s, 6: key hold time s (floats) |

The web server component tells the IG where the cockpit display pages are
(`http://<CIGI host address>:<port>/display.html?d=...`, `docs/icd/ground-station-protocol.md`
"Display page"), so the IG needs no port setting; the Unreal IG's `-AzosDisplayPort=<n>` or
`DisplayPort` overrides it. Before showing a page the IG fetches it over HTTP and checks that it
is the AZOS display page (`<title>AZOS display</title>`); anything else on that port (another
local web server, a WSL port forward) leaves the screens dark.

Lights in automatic mode (`ig light <name> auto`, the default): navigation lights always on;
strobes on with an engine running or the rotor turning; landing light on below 150 m above the
IG's terrain (or the simulator's height when no HOT answer) with Nr above 50 %; searchlight
off. `on`/`off` force a light.

### Celestial Sphere Control (9, 16 bytes), 1 Hz

Hour and Minute are UTC: the weather model's local mean solar time (`env hour`) minus origin
longitude / 15 deg per hour. Date (MMDDYYYY) is today (the host's local date) or the one set
with `ig date`, moved by one day when the UTC conversion crosses midnight. Ephemeris, Sun,
Moon, Star Field and Date Valid enabled; star intensity 100 %.

### Atmosphere Control (10, 32 bytes), 1 Hz

Atmospheric Model Enable 1; Global Humidity 50 % rising to 95 % with rain or visibility below
1000 m; Global Air Temperature = sea-level outside air temperature (degC); Global Visibility
(m); Horizontal Wind Speed (m/s); Vertical Wind 0; Wind Direction = direction the wind blows
FROM (deg true); Barometric Pressure 1013.25 hPa.

### Weather Control (12, 56 bytes), 1 Hz, Scope 0 Global

| Layer ID | Use | Fields |
|---|---|---|
| 1 Cloud layer 1 | Cloud deck | Enable when cover > 0; Cloud Type: 0 none, 1 cumulus (cover < 4/8), 9 stratocumulus (4/8..7/8), 5 cumulonimbus (4/8..7/8 with rain > 0.7, Random Lightning on), 10 stratus (7/8 and more, dry), 7 nimbostratus (7/8 and more with rain); Scud Enable from 4/8; Coverage %; Base Elevation m MSL; Thickness 300 + 1500 x cover m; Transition Band 150 m; Visibility inside 60 m; Severity = rain x 5 |
| 4 Rain | Precipitation | Enable when rain > 0; Coverage = rain x 100 %; Severity = rain x 5; Base Elevation = origin elevation; Thickness = cloud base height above the origin; Visibility m |

Both carry humidity, air temperature, horizontal wind, wind direction and pressure as the
Atmosphere Control.

### View Definition (21, 32 bytes) and View Control (16, 32 bytes), 1 Hz and on change

View 0, group 0. View Definition: near 0.05 m, far 300 km, left = -FOV/2, right = +FOV/2 (FOV
96.01 deg by default, `ig fov` 20..150); top and bottom are left to the IG (from its window's
aspect ratio). View Control: Entity 0, eye at x 1.42 m, y 0.38 m, z -0.18 m (right-hand seat,
the pilot's design eye, the ground station's `AIRCRAFT.EYE`, so the eye sits in the glTF model's
cockpit), yaw 0, pitch -12 deg, roll 0: the cockpit view's resting look. The IG uses it in
cockpit view, adds the user's head look, and places the other views itself from the View Mode
component.

The cockpit view is the ground station's: it rests straight ahead and 12 deg down
(`CAMERA.COCKPIT.BASE_YAW`, `BASE_PITCH`) with 64 deg vertical (`CAMERA.FOV.COCKPIT`), which is
the default 96.01 deg horizontal at 16:9 (the IG's FOV is horizontal). The Glance component
carries the glance at the panel, 15 deg left (yaw -15) and 24 deg down at the same field of view,
eased in and out over 0.6 s (`CAMERA.COCKPIT.GLANCE`), and counts the presses that ask for it:
the controller's D-pad left (the same count as the `glance` field of the ground station's
`controller` message) and `ig glance`. The IG turns its cockpit view to the panel, or back, each
time the count changes; it also has its own P key, which works as the ground station's (a tap
toggles; held 0.35 s or longer, the glance ends on release). `tools/check_rules.py --check`
compares all of these (`IG_EYE_*`, `IG_VIEW_*`, `IG_FOV_DEFAULT_DEG`, `IG_GLANCE_*` in
`sim/ig_params.h`) with `groundstation/js/visual_config.js`.

The IG takes a View mode with a new serial as a command (the controller's camera button, `ig view`,
the ground station); the user's own choice in the IG (keys 1-5, its menu) holds until the next
one. The IG reports the view it shows in its state (Event Notification); a view chosen in the IG
becomes the host's (`status.ig.view`) once the host's last command is shown (`IG_VIEW_ACK_MSGS`).

Menu input: the IG keeps the last counters it saw and acts on the differences (the first ones it
sees, and those of a new host, are not presses). While its menu is closed only the menu counter
matters (it opens the menu); the simulator sends the other presses only while the IG says its menu
is open, and then the controller does not fly (`sim/pad_map.c`).

Aural alert: the simulator's sequencer (`sim/aural.c`) decides what is said and when: a warning
at once and then every 5 s while unacknowledged, a caution once (again only after it was
acknowledged or went away and came back), an advisory never, 2.5 s between alerts, nothing while
paused. Each sounding has a new serial. Word 4 says who plays it: the IG when it is connected,
has sent its state and has its sound on; else the ground station (`groundstation/js/aural.js`,
`status.aural.player`), so each alert is heard once. The IG plays the attention tone (warning)
or the chime (caution), then the voice, from the ground station's clips
(`http://<host>:<port>/aural/<clip>.wav`, `tools/gen_aural.py`).

### HAT/HOT Request (24, 32 bytes), 10 Hz

| HAT/HOT ID | Request | Coordinates |
|---|---|---|
| 0 | Terrain under the ownship | Request Type 1 HOT, Coordinate System 0 geodetic, latitude/longitude of the ownship, altitude its MSL altitude |
| 1..8 | `hot <n> <e>` point queries, repeated in every HOT frame until answered | geodetic, altitude = origin elevation |

## IG to host

### Start of Frame (101, 24 bytes), one per host message

| Field | Use by the host |
|---|---|
| IG Frame Number | status, and Last IG Frame Number of the next IG Control |
| Last Host Frame Number | round-trip latency (host frame sent to this answer) |
| IG Status, IG Mode, Database Number | reported in the event log on the first Start of Frame |
| Timestamp | not used |

### Event Notification (116, 16 bytes), in every IG message: the IG state

Event ID 1. Three data words (unsigned integers unless noted):

| Word | Content |
|---|---|
| 1 | bit 0 menu open, bit 1 sound on, bit 2 the IG has a menu, bits 8-11 the view it shows (0 cockpit .. 4 free) |
| 2 | sound volume 0..1 (float) |
| 3 | request: serial (low 16 bits; a new serial is a new request) and code (bits 16-23): 1 open the telemetry window, 2 open the ground station, 3 open the mission page, 4 open the launcher (`ui open telemetry\|groundstation\|mission\|launcher`), 5 acknowledge MASTER WARNING and MASTER CAUTION (`btn mw_ack`, `btn mc_ack`), 6 the IG quits from its menu |

The first state the host sees is a baseline (its request is not acted on). While the menu is open
the host pauses the simulation (`sim pause`) and resumes it when the menu closes, unless it was
paused already or resumed by hand meanwhile; after a quit request it stays paused. With the menu
available, the controller's OPTIONS opens and closes it instead of pausing.

### HAT/HOT Response (102, 16 bytes) or Extended Response (103, 40 bytes)

Valid = 1 and Height = terrain height of the request point, m above mean sea level (for an
Extended Response the HOT field is used). Valid = 0: the IG has no terrain there (reported once
as an event). Host Frame Number LSN = the 4 low bits of the host frame that carried the request
answered. The answer for ID 0 is used for 2 s.

## Ground contact on the IG's terrain

What is seen is what is hit. The Unreal IG answers HOT with a line trace against the terrain it
draws (Cesium World Terrain with its physics meshes; the OSM buildings and the ownship are left
out); where a tile has no physics mesh yet, with the most detailed tile height (later, with its
request's frame, and dropped if the host has used that frame number again meanwhile). The IG
answers only once its datum is known (below), and after the ownship jumps more than 1 km (a start
elsewhere) only once the tiles there are loaded (at least 1 s, at most 25 s): a coarse tile can be
hundreds of metres off in the mountains. The host keeps the point of each ownship request (16, by
the frame's 4 low bits) and the start it belongs to, and, with an answer for the frame that asked,
takes

    correction = IG terrain (m MSL) - (origin elevation + the simulator's own terrain at that point)

as long as the IG's origin is the simulator's geo origin. The simulator's ground (`terrain_sample`)
is its own terrain plus the correction, slewed at 0.5 m/s on the skids and 60 m/s in the air
(`WORLD_GROUND_CORR_*`), so contact, crash detection, the radar altimeter and the FMS all use the
drawn ground, also beyond the simulator's 40 km terrain grid and where it has none. Each start (a
reset, START AT, `start air`) sets the correction to 0; the first answer for that start, within
`WORLD_GROUND_SNAP_S` (30 s), is taken at once and the aircraft moves with the ground (same height
above it); answers asked before the start are dropped. Without an IG (or `ig ground off`, or
answers out of -500..9000 m) the correction slews back to 0: the simulator alone stays
deterministic. Status: `ig.ground` (`source`, `corr`, `target`, `answers`).

The IG also never draws the ownship into the ground (the skids up to 5 m above the trace while
the correction settles) and keeps its cameras clear: chase and orbit sweep a 0.5 m sphere from
the aircraft to the camera, and every camera stays 1.5 m above the terrain or a building under it.
The OSM buildings are no ground contact (the simulator does not know them): they only stop the
cameras (`BuildingCollision`).

## Datum

Simulator altitudes are above mean sea level; Google Photorealistic 3D Tiles are above the WGS84
ellipsoid. When the System Origin component has State 1 the IG uses its geoid separation
(N, m): ellipsoid height = MSL + N. With State 0 (the default) the IG fits the datum itself: it
samples the tileset's terrain height at the origin and maps it to the origin elevation, so the
simulator's ground (altitude 0) sits on the tiles there, and converts HOT answers back to MSL
with the same offset.

## Simulator commands and status

```
ig connect <host:port> [local port]   open the link (also --ig HOST:PORT at start-up)
ig off | ig status
ig view cockpit|chase|orbit|tower|free|next
ig fov <deg>
ig glance            the IG's cockpit view: glance at the panel, or back
ig menu              open or close the IG's menu (the controller's OPTIONS does it)
ig ground on|off     ground contact on the IG's terrain (default on) or the simulator's own
ig light nav|strobe|landing|search on|off|auto
ig search <pan deg> <tilt deg>
ig origin <lat> <lon> <elev m MSL>     override, until the geo origin changes again
ig geoid <m>|auto
ig tower <north m> <east m> <height m above the origin>
ig date <yyyy-mm-dd>|today
hot                 terrain under the aircraft (event)
hot <n> <e>         terrain at a point, answered as an event
```

The status message to the ground station carries an `ig` object:

```json
"ig":{"enabled":true,"addr":"127.0.0.1:47100","local_port":53211,"connected":true,"fps":60.0,
      "ig_frame":1234,"host_frame":1240,"latency_ms":2.1,"tx":1240,"rx":1234,"errors":0,
      "view":"chase","fov":96,
      "hot":{"valid":true,"msl":12.99,"local":15.99,"agl":14.15,"age":0.05},
      "origin":{"lat":52.3105000,"lon":4.7683000,"elev":-3.00},
      "ground":{"source":"ig","corr":-18.40,"target":-18.40,"answers":312},
      "menu":{"avail":true,"open":false},"sound":true,"volume":0.80,"ig_view":"chase"}
```

and the aural alert as `aural` at the top level:
`{"seq":7,"kind":"warning","text":"ENG 1 FAIL","clip":"eng-1-fail","warning":true,"player":"ig"}`.

## Attribution

The Cesium world's providers are credited in the smallest form their terms allow, on Cesium for
Unreal's own credit line at the bottom of the picture: the Cesium ion logo (required for Cesium
ion content), Bing Maps' logo and imagery copyrights (on screen, as Bing's terms want),
"OpenStreetMap contributors" for the OSM buildings, and a "Data attribution" link that lists the
rest (Cesium World Terrain's sources). Nothing else is drawn in the cockpit view by default: the
status text comes with H or the menu, the Google world's tile counter only with that world.

## Failure reports

Every failure is an event with its own text; a repeated failure is reported the first time and
then every 600th time (per kind, counted afresh at each connect):

| Failure | Event (prefix "IG link: ") |
|---|---|
| bad address text | bad IG address (want host:port, ...) |
| no host | no host before the port in ... |
| bad port | bad IG port in ... |
| Winsock | Winsock start-up failed |
| name lookup | cannot resolve the IG host ... |
| socket | cannot create a UDP socket (socket error N) |
| bind | cannot bind UDP port N for the IG's answers (socket error N) |
| non-blocking | cannot make the UDP socket non-blocking (socket error N) |
| send | send to ... failed (socket error N) |
| nobody listening | nothing listening at ... (port unreachable) |
| datagram too large | message from the IG larger than 2048 bytes dropped |
| receive | receive failed (socket error N) |
| wrong sender | message from an address other than the IG's ignored |
| bad message | malformed message from the IG (reason, N bytes): short, bad size, wrong version, bad magic |
| wrong first packet | message from the IG does not start with Start of Frame |
| bad packet | malformed packet in a message from the IG (reason) |
| unknown HOT | HOT response for unknown request N |
| no terrain | the IG has no terrain under the aircraft (HOT not valid) |
| IG silent | no Start of Frame from the IG for 1.0 s |
| frame too large | frame N too large, packets left out |

## Verification

- `tests/unit/test_cigi.c`: every packet against golden bytes made with Python `struct` from
  the ICD layouts, decode of a little-endian peer, each malformed case, `ig_geo` against
  geo.js reference points (1e-11 deg), frame content and size, Start of Frame, HOT and
  failure handling, commands.
- `tools/mock_cigi_ig.py --check`: closed loop against a running simulator.
- `ig/unreal/AzosIG/Source/AzosIG/Private/Cigi/`: the IG's decoder, also tested against the
  golden bytes with a stand-alone C++ build (`ig/unreal/tests`).

## Obstacles (planned)

The simulator's obstacles ([obstacles.md](../design/obstacles.md)) are drawn by the ground
station's 3D view only; the Unreal IG does not draw them yet. What it needs:

- **Geometry.** For each obstacle: a number, its shape (box or vertical cylinder; walls and a
  channel's parts are boxes), centre latitude and longitude, half length, half width (a
  cylinder's radius), heading, and bottom and top above mean sea level; up to 32. One CIGI 3.3
  Entity Control packet per obstacle (entity numbers from a reserved block, for example 1000
  up), its type naming the shape, and a user-defined component control (or a CIGI 4 Symbol
  Surface) carrying the sizes, since CIGI 3.3 has no packet for a box's dimensions. The set is
  sent when it changes (`status.obstacles.rev`), not every frame; a deleted obstacle's entity is
  destroyed.
- **Look.** Light concrete with visible edges, like the ground station's 3D view, lit by the
  scene; optionally the planner's danger margin as a translucent shell.
- **Collision cue.** On `COLLISION` the simulator freezes the aircraft; the IG could show the hit
  (a flash or a red tint) through a component control of the ownship entity.
- **Highlight.** The obstacle the planner says the aircraft is too close to
  (`mission.fms.prox`) tinted red.

Until then a scenario with obstacles is flown in the IG without them; the ground station shows
them.
