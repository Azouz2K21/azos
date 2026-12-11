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
| One host at a time | The Unreal IG takes another host only after the current one has been silent for 1 s; messages from another host meanwhile are ignored, reported in its log and named on the picture ("ANOTHER SIMULATOR ... IS IGNORED"). On one computer the simulators also keep to one per IG themselves: [One simulator per IG](#one-simulator-per-ig) |
| Largest message | 1400 bytes (worst case of the subset: 1384 bytes; the hull's segment definitions go only into the room a frame has left) |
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
| HAT/HOT Request (ownship, then open point queries) | `f % 2 == 0` (30 Hz) |
| Collision Detection Segment Definition (the hull) | one segment a frame in turn (all 33 in half a second), all at once when an IG starts answering, as the frames have room |
| Component Control (crash text, 3 packets) | `f % 6 == 3` (10 Hz), only while the aircraft is crashed |
| Component Control (system web server) | `f % 60 == 5` (1 Hz) |
| Component Control (menu input, aural alert and its text) | `f % 6 == 1` (10 Hz), and at once on a controller press or a new alert |
| Component Control (view look) | every frame while the controller looks round, once more at rest |
| Component Control (route, vision report, vision camera and its presses) | `f % 6 == 5` (10 Hz) |
| Component Control (route points), Entity Control and Component Control (sensed boxes) | as the frames have room: all at once on a new path or report, else one a frame in turn |

The IG answers every host message with one message that starts with Start of Frame and
carries the IG state and its start check answer (two Event Notifications), a contact of the hull
with the scenery when there is one (Collision Detection Segment Notification) and the HAT/HOT
responses that are ready. The host counts the link as connected while a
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
| Timestamp | simulation time since the last reset in 10 us ticks, the ground station's SIM T (frame `t`; wraps after 11.9 h) |
| Last IG Frame Number | from the last Start of Frame |

### Entity Control (2, 48 bytes), every frame: the ownship

| Field | Value |
|---|---|
| Entity ID | 0 |
| Entity State | 1 Active |
| Collision Detection Enable | 1: the IG tests the hull's segments against its scenery (0 after `ig collide off`) |
| Attach State, Inherit Alpha, Ground Clamp | 0 (no clamping: the simulator owns ground contact) |
| Animation fields | 0 |
| Extrapolation/Interpolation Enable | 1 |
| Alpha | 255 |
| Entity Type | 135 (light twin-engine helicopter in the IG's model table) |
| Roll, Pitch | simulator bank and pitch, deg |
| Yaw | true heading, deg 0..360 |
| Latitude, Longitude | deg, double |
| Altitude | m above mean sea level, double |

### Entity Control (2, 48 bytes) and Component Control: obstacles and the destination, in turn

One Entity Control per obstacle of the simulator's set (entities 1000 to 1031, slot k = 1000 + k)
and one for the mission destination (entity 1100); see [Obstacles](#obstacles).

### Entity Control (2, 48 bytes) and Component Control: the vision computer's boxes

One Entity Control per obstacle of the vision computer's newest report (entities 1200 to 1207,
slot k = 1200 + k, Entity Type 220) with its Sensed box component; see [Vision camera](#vision-camera).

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

### Collision Detection Segment Definition (22, 40 bytes): the hull of the ownship

The simulator's collision model of the helicopter (docs/design/obstacles.md section 4: capsules for
the fuselage, the tail boom, the fin and the skids, discs for the two rotors) as 33 line segments
in the ownship's body axes (x forward, y right, z down, m from the reference point). The IG has no
sizes of its own: what it tests is what the simulator's obstacle check uses.

| Field | Value |
|---|---|
| Entity ID | 0 |
| Segment ID | 0..32 |
| Segment Enable | 1 |
| X1, Y1, Z1, X2, Y2, Z2 | the two ends, m |
| Material Mask | scenery the segment is tested against: bit 0 (1) the terrain, bit 1 (2) buildings |

| Segments | Part | How | Material Mask |
|---|---|---|---|
| 0..3 | main rotor | 4 diameters of the disc (radius 5.1 m, 1.5 m above the reference point) | 3 |
| 4..15 | main rotor | 12 chords round its edge, a closed ring | 3 |
| 16 | fuselage | the capsule's axis, longer by its radius (1.0 m) at each end: nose tip to behind the cabin | 2 |
| 17..22 | fuselage | 6 lines along the capsule, on its surface | 2 |
| 23, 24..27 | tail boom | the axis (radius 0.4 m), and 4 lines on its surface | 2 |
| 28 | fin | the axis, longer by its radius at each end | 2 |
| 29, 30 | left, right skid | the axis | 2 |
| 31, 32 | tail rotor | 2 diameters of the disc (radius 0.6 m) | 2 |

Every part is tested against buildings. Only the main rotor is tested against the terrain: the
skids and the fuselage on the ground are the simulator's own ground contact, and the tail's and the
nose's are its own strike checks.

### Component Control (4, 32 bytes), 10 Hz

Floats in the data words are IEEE-754 single precision; a double occupies two words, high word
first (the bit pattern split in two).

| Class | Instance | Component ID | State | Data words |
|---|---|---|---|---|
| 0 Entity | 0 | 1 Navigation lights | 0 off, 1 on | - |
| 0 Entity | 0 | 2 Anti-collision strobes | 0/1 | - |
| 0 Entity | 0 | 3 Landing light | 0/1 | - |
| 0 Entity | 0 | 4 Searchlight | 0/1 | - |
| 0 Entity | 0 | 5, 6 Engine 1, 2 | 0 stopped, 1 running | 1: N1 %, 2: turbine outlet temperature degC, 3: torque % (floats), 4: the engine control switch + 1: 1 OFF, 2 IDLE, 3 FLY (unsigned integer; 0 from a simulator older than this, and the IG leaves its switch knobs where they are) |
| 0 Entity | 0 | 7 Main rotor | 1 when turning (Nr > 5 %) | 1: Nr %, 2: thrust N, 3: power W, 4: induced velocity m/s, 5: coning deg, 6: engine rating W (`HELI_P_MCP`, 432 kW: the IG's scale of the power for the blade slap) (floats) |
| 13 System | 0 | 1 Geodetic origin | 1 when the geoid separation is given (`ig geoid`) | 1-2: latitude deg (double), 3-4: longitude deg (double), 5: elevation m MSL (float), 6: geoid separation m (float) |
| 13 System | 0 | 2 Simulation state | 0 running, 1 paused, 2 crashed | 1: simulation speed (float), 2: start check serial (unsigned integer: a new one asks the IG for a new check), 3: flags: bit 0 the aircraft is on the ground, bit 1 the simulator waits for the start check (the IG covers the picture), bit 2 this start was moved to a clear spot, bit 3 word 4 is given, 4: the simulator's ground under the aircraft, m above mean sea level (float), 5: how far the start was moved, m (float) |
| 13 System | part 0..2 | 7 Crash text (`f % 6 == 3`, while crashed) | 1 something was hit (COLLISION), 2 another crash (CRASHED) | the simulator's reason in words, 24 ASCII characters a part (4 a word, the first in the high byte), the text ending at a zero: "Collision: main rotor with a building", "Touchdown too fast (17 m/s)" |
| 13 System | 0 | 3 Web server (1 Hz, `f % 60 == 5`) | 1 | 1: the simulator's HTTP port (unsigned integer, its `--port`), 2: the simulator's process ID (unsigned integer; 0 from an older simulator): the IG shows both, as the ground station's top bar does |
| 13 System | 0 | 4 Aural alert | 0 none, 1 warning, 2 caution | 1: alert serial (a new one is a new alert to play), 2: CAS message number, 3: 1 while a warning is unacknowledged, 4: 1 when the IG is the player (unsigned integers) |
| 13 System | 0 | 5 Menu input | 1 | presses of the controller, counted since the start (unsigned integers): 1 menu (OPTIONS [Menu], and `ig menu`), 2 up, 3 down, 4 select (cross [A]), 5 back (circle [B]), 6: left (low 16 bits) and right (high 16 bits) |
| 13 System | 0 | 6 Aural text | 1 | the alert's CAS text, 4 ASCII characters a word, the first in the high byte, ending at a zero (at most 24) |
| 0 Entity | obstacle entity 1000 + k | 20 Obstacle shape (with its entity) | shape: 0 block, 1 cylinder, 2 wall, 3 a channel's roof, 4 wire | 1: half length m (a cylinder's radius), 2: half width m (a wire's radius), 3: height m from the entity's altitude to the top (floats); 4: flags: bit 0 it stands on the ground, bit 1 hidden from the flight computers; 5: the obstacle's number (bits 0-15) and its channel group (bits 16-31) |
| 13 System | 0 | 9 Obstacle set (`f % 6 == 3`) | 1 | 1: the set's revision (`status.obstacles.rev`), 2: obstacles in the set (slots 0 .. n-1 are used, the rest not), 3: the obstacle of the flight computers' proximity alert (its number, 0: none), 4: the obstacle hit (0: none), 5: flags: bit 0 the destination is marked (unsigned integers) |
| 13 System | 0 | 10 Route (`f % 6 == 5`) | 1 when a route is sent (the FMS has a path), 0 none | 1-2: latitude of the reference point deg (double), 3-4: its longitude deg (double), the IG origin's frame; 5: the points' serial (unsigned integer: a new one is a new set of points); 6: points n (bits 0-7), the active point (bits 8-15: the point the FMS flies to, from the one before; to point 0 straight from where the aircraft is, as after a new path), the path state (bits 16-23: 0 off, 1 planning, 2 ready, 3 failed, 4 hold), flags (bits 24-31): bit 0 the FMS is engaged, bit 1 the mission is under way, bit 2 flying the fly-by turn at the point before the active one, bit 3 the points are the last path while a new one is planned (a replan) |
| 13 System | point k (0 .. n-1) | 11 Route point (as the frames have room) | 1 | 1: latitude deg from the reference point, 2: longitude deg from it (floats), 3: altitude m MSL (float, the IG origin's frame as the ownship's), 4: radius m of the fly-by turn the FMS flies at the point (float, 0: none: an end, another type or a turn it does not round), 5: the waypoint type (bits 0-7: 0 fly-by, 1 fly-over, 2 hover, 3 land), the planner's flags (bits 8-15, `PLN_F_*` of `apps/fcs/include/fcs_plan.h`: bit 0 the start of the path (after a replan, the lead-in point the FMS flies to first), bit 1 a point round an obstacle, bit 2 a point over obstacles (their raised altitude)) and the route waypoint it is or leads to (bits 16-23), 6: the serial of the set |
| 13 System | 0 | 12 Vision report (`f % 6 == 5`) | 1 when the vision computer has a report | 1: flags: bit 0 the vision computer is on, bit 1 words 2-6 are its newest report's, bit 2 the cameras are on; 2: the report's status (bit 0 left camera, 1 right camera, 2 aligned, 3 navigation, 4 on pace, 5 valid, 6 more obstacles than reported); 3: obstacles reported; 4: report counter; 5: the camera pair's frame of its pictures; 6: age ms from the exposure to the report (unsigned integers) |
| 1 View | 1 | 4 Vision camera (`f % 6 == 5`) | 1 when the cameras are on | the left camera of the forward stereo pair: 1: x m forward, 2: y m right, 3: z m down from the reference point, 4: pitch deg (up positive), 5: focal length px (floats); 6: picture width px (bits 0-11), height px (bits 12-23), pictures a second (bits 24-31) |
| 1 View | 1 | 5 Vision camera presses (`f % 6 == 5`) | 1 | 1: presses that show or hide the IG's vision camera picture (the controller's R3 and `ig camera`, counted since the start; unsigned integer) |
| 0 Entity | sensed box entity 1200 + k | 21 Sensed box (with its entity) | bit 0 open (its top was not seen), bit 1 new (first reported in this picture) | 1: half length m, 2: half width m, 3: height m from the entity's altitude to the top (floats); 4: the vision computer's obstacle number (bits 0-7), its confidence % (bits 8-15) and the pictures it has been reported in (bits 16-23), 5: the camera pair's frame of the report |
| 13 System | 0 | 8 Pilot aids (`f % 6 == 5`) | 1 | 1: the engaged autopilot modes, the flight computers' bits: 0 ALT, 1 HDG, 2 SPD, 3 NAV, 4 HOVER, 5 AUTO T/O, 6 AUTO LAND, 7 FMS; 2: flags: bit 0 the simulator takes the menu's requests 9-21, bit 1 word 1 is the flight computers' (their telemetry is there), bit 2 the pilot guidance is there (advice and the help card), bit 3 its advice is on, bit 4 the help card is shown, bit 5 the MASTER WARNING lamp is lit (the IG flashes it, 0.7 s period), bit 6 the MASTER CAUTION lamp is lit (unsigned integers) |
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

### HAT/HOT Request (24, 32 bytes), 30 Hz

| HAT/HOT ID | Request | Coordinates |
|---|---|---|
| 0 | Terrain under the ownship | Request Type 1 HOT, Coordinate System 0 geodetic, latitude/longitude of the point the ownship reaches in the lead time (below), altitude its MSL altitude |
| 1..8 | `hot <n> <e>` point queries, repeated in every HOT frame until answered | geodetic, altitude = origin elevation |

The ownship's request leads the aircraft: the point asked is its position plus its velocity times
(the measured round trip + half the request period, at most 0.2 s), in simulation time (no lead
while paused or crashed), so that the answer is the ground where the aircraft is while the answer
is in use. At 70 m/s this takes the ground's lag from 7 m (10 Hz, no lead) to under 1 m.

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
| 1 | bit 0 menu open (also its crash screen), bit 1 sound on, bit 2 the IG has a menu, bit 5 the IG has solid scenery (it reports contacts of the hull and checks start spots), bit 6 its scenery has not loaded where the aircraft is (it draws flat ground at the simulator's height there and shows a note; `status.ig.no_scenery`), bit 4 it draws the destination marker, bits 8-11 the view it shows (0 cockpit .. 4 free), bits 16-23 the obstacles it draws (`status.ig.drawn`), bit 3 its Show route is on, bits 24-31 the route points it draws, bit 7 it shows the vision camera picture (`status.ig.drawn.route`, `route_on`, `camera`) |
| 2 | sound volume 0..1 (float) |
| 3 | request: serial (low 16 bits; a new serial is a new request) and code (bits 16-23): 1 open the telemetry window, 2 open the ground station, 3 open the mission page, 4 open the launcher (`ui open telemetry\|groundstation\|mission\|launcher`), 5 acknowledge MASTER WARNING and MASTER CAUTION (`btn mw_ack`, `btn mc_ack`), 6 the IG quits from its menu, 7 fly again from here (`start ground_run n=.. e=.. hdg=..` where the aircraft is), 8 fly again from the start location (`start ground_run hdg=..` at the origin, with the heading of the last ground start there); the pilot aids (below): 9 engines one step up, 10 one step down, 11 HOVER, 12 ALT, 13 HDG, 14 SPD, 15 AUTO T/O, 16 AUTO LAND, 17 autopilot off, 18 the mission (FMS) engaged or disengaged, 19 the help card shown or hidden, 20 advice on, 21 advice off |

The first state the host sees is a baseline (its request is not acted on). While the menu is open
the host pauses the simulation (`sim pause`) and resumes it when the menu closes, unless it was
paused already or resumed by hand meanwhile. The menu's pause is also given back when the IG
quits from its menu (request 6), when the link is closed (`ig off`, the IG's process ends, another
simulator takes the IG) and when the IG has been silent for `IG_MENU_RELEASE_S` (10 s) with its menu
open: the simulation never stays paused by an IG that is gone. `status.pause.by` says who paused
(`ig_menu`, `ig_start_check`, `ground_station`, `controller`, `command`); the ground station shows
a PAUSED banner with the reason and a RESUME button, and the IG shows "SIMULATION PAUSED" on the
picture whenever the simulation is paused outside its menu. With the menu available, the
controller's OPTIONS opens and closes it instead of pausing.

A request is sent in at least three IG messages before the next one takes its place.

### Event Notification (116, 16 bytes), in every IG message: the start check answer

Event ID 2. See [Start check](#start-check).

| Word | Content |
|---|---|
| 1 | bits 0-15 the start check serial answered (Simulation state, word 2), bits 16-23 the result: 0 checking (the scenery is loading), 1 clear, 2 not clear and a clear spot is at the offsets, 3 not clear and no clear spot within 360 m, 4 not checked (the scenery did not load in 40 s); bits 24-31 why it is not clear: 1 in or under a building, 2 a building within the rotor disc and its margin, 3 steep or uneven ground, 4 under the terrain (a start in the air) |
| 2 | the clear spot, m true north of the spot checked (float) |
| 3 | m true east (float) |

### Collision Detection Segment Notification (113, 16 bytes), while the hull touches the scenery

| Field | Value |
|---|---|
| Entity ID | 0 |
| Segment ID | the segment touched (a building's before the terrain's when several are) |
| Collision Type | 0 non-entity (the scenery) |
| Contacted Entity ID | 0 |
| Material Code | 1 the terrain, 2 a building |
| Intersection Distance | m from the segment's first end |

One in every IG message while a contact lasts, from the second IG frame in a row that sees it. See
[Solid scenery](#solid-scenery).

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
answers only once its datum is known (below), and for the first place it is asked about (an IG
that comes to an aircraft already flying) and after the ownship jumps more than 1 km (a start
elsewhere) only once the tiles there are loaded (at least 1 s, at most 25 s of the IG's frames, a
frame counting at most 0.1 s: an IG that has just started stalls for a minute): a coarse tile can be
hundreds of metres off near mountains (an IG that came to an aircraft hovering at 66 m MSL at KPDX
answered 527 m from its first tiles). Hull contacts are not reported meanwhile either. The host keeps the point of each ownship request (16, by
the frame's 4 low bits) and the start it belongs to, and, with an answer for the frame that asked,
takes

    correction = IG terrain (m MSL) - (origin elevation + the simulator's own terrain at that point)

as long as the IG's origin is the simulator's geo origin. The simulator's ground (`terrain_sample`)
is its own terrain plus the correction, slewed at 0.5 m/s on the skids and 60 m/s in the air
(`WORLD_GROUND_CORR_*`), so contact, crash detection, the radar altimeter and the FMS all use the
drawn ground, also beyond the simulator's 40 km terrain grid and where it has none. Each start (a
reset, START AT, `start air`) sets the correction to 0; the first answer for that start, within
`WORLD_GROUND_SNAP_S` (30 s), is taken at once and the aircraft moves with the ground (same height
above it); answers asked before the start are dropped. While the IG is silent (a stall while it
loads, no Start of Frame for 1 s or more) the last correction is held: the ground does not move
under the aircraft because the IG paused. Without an IG (`ig off`, or `ig ground off`, or answers
out of -500..9000 m) the correction slews back to 0: the simulator alone stays deterministic.
Status: `ig.ground` (`source`, `corr`, `target`, `answers`). The ground station gets the ground
under the aircraft as the signal `sim.ground` (m above the origin elevation) and draws the
aircraft at `sim.alt - sim.ground` above the ground it draws, the IG's height above its terrain.

The IG also never draws the ownship into the ground: when the simulator's position would put the
skids under the terrain of the picture, the ownship is drawn standing on it, by as much as it
takes (the correction settling; a steep wall met at speed, where the simulator's position is
inside the wall for the frames until it ends the flight: 4 m at 60 m/s, some 50 m at 4 x
simulation speed). With a simulator that does not fly on the IG's ground (it does not set the
"ground height given" flag of the Simulation state) the raise is at most 5 m. The IG keeps its
cameras clear as well: chase and orbit sweep a 0.5 m sphere from
the aircraft to the camera, and every camera stays 1.5 m above the terrain or a building under it.
The OSM buildings are no ground to land on (the height of terrain is the terrain's, under a
building too): a building is solid and touching it ends the flight, see below.

Cesium shows, and gives a physics mesh to, only the tiles its cameras select. The IG therefore keeps
five more Cesium cameras at the ownship (four level ones round the compass and one straight down,
each 90 deg wide and `CollisionViewPixels` = 384 pixels square), so that the terrain under the
aircraft and the buildings beside and behind it are loaded and solid in every view: the cockpit
view looks ahead only, the tower view from far away.

**Where the scenery has not loaded.** A tile that fails to load (a network fault) leaves a hole in
the world: no terrain is drawn there, the height queries have no answer (Valid = 0) and the
simulator keeps its last correction. When the IG has had no terrain under the ownship for 1 s it
draws a flat ground at the height the simulator gives (Simulation state, word 4: its own terrain
plus the correction held), with a note on the picture, until the terrain is back for 0.5 s: what is
seen is still what is hit.

## Solid scenery

Nothing that is drawn can be flown through. The simulator stays the authority: the IG reports, the
simulator decides.

- **What the IG tests.** Every frame the IG traces the hull's segments (Collision Detection Segment
  Definition), placed where the simulator has the aircraft, against the physics meshes of the
  Cesium OSM Buildings and of the terrain, each segment in both directions and at every metre of
  the way since the last frame (at most four steps). A contact seen in two frames in a row is
  reported (Collision Detection Segment Notification), in every message while it lasts. Nothing is
  tested while the simulation is paused or crashed.
- **A building.** The simulator ends the flight at once, as an obstacle hit does: the ALERT event
  `COLLISION: main rotor hit a building`, the crash reason `Collision: main rotor with a building`,
  the COLLISION banner of the ground station and the IG's crash screen, the same resets. Every part
  counts: fuselage, tail boom, fin, both skids, both rotors.
- **A roof is no landing place.** The height of terrain under a building is the ground it stands
  on, so a descent onto a roof is a contact of the skids with the building: a collision. Landing
  on roofs would need the roofs in the height queries and a contact rule for the skids on them;
  it is left out on purpose.
- **The terrain.** The skids and the fuselage meet the ground in the simulator's own model, on the
  IG's ground height. The main rotor against the terrain the IG draws (a slope beside the aircraft,
  a cliff ahead) is a collision when the contact lasts 0.3 s (`IG_COLL_TERRAIN_S`): for a moment a
  coarser terrain tile may cross the disc while the finer one loads.
- **No crash from the start.** A contact counts only once the hull has been clear of the scenery
  for 2 s (`IG_COLL_ARM_S`) since the start, since the IG began to answer and since the start check
  ended: a start against a wall, or buildings that load round a standing aircraft, are no crash
  (the event log says once that the aircraft touches the scenery). The start check below moves such
  a start to a clear spot. After a start check that found the spot clear the 2 s are not waited
  for: a contact counts as soon as the aircraft is 3 m (`IG_COLL_ARM_MOVE_M`, the margin of the
  check) from the checked spot, so an air start at speed has no stretch of flight through walls;
  a contact inside those 3 m is scenery that loaded in on the aircraft, and puts the 2 s rule back.
- **Reports of the place before a start.** The IG's message says which host frame it had read
  (Start of Frame, last host frame number); a report made before the IG had read a frame of the
  present start is ignored.
- **Under the drawn terrain.** The last line of defence: when three terrain answers in a row (0.1 s)
  put the bottom of the skids, at the point and height the answer was asked for, more than 3 m
  (`IG_BELOW_TOL_M`) under the terrain the IG draws, with the aircraft in the air, the flight ends
  with the reason `Ground impact: under the terrain of the picture`. On the ground the correction
  lifts the aircraft instead. The simulator's ground follows the IG's at 60 m/s; this is for what
  is steeper or later than that.
- **Latency.** From the contact to the report: two IG frames (33 ms at 60 frames per second, 16 ms
  at 125) and the message of the second one; the simulator applies it when it reads the message
  (its loop runs every millisecond). Measured with the mock IG: 17 ms from the report sent to the
  collision in the simulator's 30 Hz telemetry. At 70 m/s the aircraft is 3 to 4 m into the wall
  when it stops.
- **Without an IG**, with the flat or the Google world (no physics meshes), with an IG that does
  not set bit 5 of its state, or after `ig collide off`, nothing of this happens: the simulator
  alone is as before, and its tests are deterministic.

## Start check

The pilot never sees the inside of a wall, and never falls through a tile that has not loaded.

1. **The simulator asks.** After every start (a reset, `start ...`, a new geo origin, a scenario),
   and when an IG with solid scenery begins to answer while the aircraft stands on the ground, the
   simulator takes a new start check serial, sets the "waits" flag (Simulation state) and pauses
   the simulation (unless it was paused: then it stays paused afterwards). A resume by hand while
   the check goes on is undone at once: nothing moves behind the covered picture, and the
   simulation runs when the check is over.
2. **The IG covers the picture** ("Loading scenery", with the percentage loaded) and waits until
   its datum is known and the terrain and the buildings are loaded where the ownship is (at least
   1 s, loaded for 0.5 s; the height answers start then, and the simulator stands the aircraft on
   the IG's ground at once). Loaded means: every tile the views ask for; or 90 % of them after
   8 s; or, after 25 s, what there is (the tiles nearest the aircraft load first; at a place never
   visited the far ones can take a minute). At a place visited before this takes a second or two.
3. **The IG checks the spot** on its own scenery: no building surface straight above it (a roof
   overhead, or the spot inside a building); nothing of a building in a box of the rotor radius
   plus 3 m each way, from 0.4 m to 6 m above the bottom of the skids; the terrain at eight points
   under the edge of the rotor disc within 1.2 m of the spot's (a start on the ground), or 3 m
   under the skids (a start in the air).
4. **Clear:** the IG answers 1, the simulator resumes, the IG uncovers the picture.
5. **Not clear:** the IG looks for the nearest clear spot on rings 12 m apart, a place every 12 m,
   out to 360 m, and answers 2 with its offset. The simulator makes the same start there (heading,
   rotor state, height and speed kept), says so in the event log (`Start spot in or under a
   building: aircraft moved 62 m (...)`), and the new place is checked in turn (at most 3 moves).
   The picture stays covered meanwhile; afterwards the IG shows a note with the distance.
6. **No answer in time:** the IG answers 4 when it has no terrain under the spot after 40 s; the
   simulator gives up after 45 s (`IG_SPOT_WAIT_S`) or when the link is lost, with a warning, and
   goes on where the aircraft is.

An IG that begins to answer with the aircraft in flight is not asked (the aircraft is not moved in
flight); it covers the picture on its own until the scenery there has loaded (at most 26 s).
`ig spot off` turns the check off.

Starting at an airport is a separate matter in the simulator (`sim/geo_start.c`): when the geo
origin is an airport's reference point, a start that names no place is on the airport's start spot
(a helipad, else the low end of its longest runway), never on the reference point; see
[ground-station-protocol.md](ground-station-protocol.md).

## Crash screen

A crash is unmistakable in the IG. When the Simulation state goes to crashed the IG plays an impact
sound, shakes the picture for half a second with a flash that fades, and after 0.7 s shows its
crash screen over the frozen view: **COLLISION** (Crash text State 1) or **CRASHED** (State 2), the
simulator's reason in words, and four choices that the controller, the keyboard and the mouse work
like its menu (the simulator sees "menu open"):

| Choice | Request | The simulator runs |
|---|---|---|
| Fly again from here | 7 | `start ground_run n=<n> e=<e> hdg=<heading>` at the place of the crash; the start check moves it when the place is not clear |
| Fly again from the start location | 8 | `start ground_run hdg=<heading>` (the origin; on the airport's start spot when the origin is an airport's reference point) |
| Change location | 4 | `ui open launcher` (its CHANGE LOCATION) |
| Menu | - | the IG's menu; Esc or Resume comes back to the crash screen |

The screen closes when the simulator leaves the crash by any route: these requests, the ground
station's RESET buttons, a scenario, the launcher. The reason is drawn by the IG; a page composited
over the IG's picture must not draw it again. The simulator's `ig menu up|down|select|back` press
the choices as the controller does (a ground station without a controller, a test). With a
simulator older than these requests (it does not set the "ground height given" flag of the
Simulation state) the two "fly again" rows are left out and the reason reads "The simulator gave
no reason".

## Pilot aids

The IG's menu (Esc, OPTIONS [Menu]) has the pilot's everyday aids, so nobody needs the ground
station to start the engines, engage the autopilot or find the controls. Each row is a request
(above) that the simulator turns into its own command, the one its panels and the controller use:

| Row | Request | The simulator runs |
|---|---|---|
| Engines: start (one step up) | 9 | `sw eng1 <next>`, `sw eng2 <next>`: OFF to IDLE, IDLE to FLY; a switch at FLY stays |
| Engines: shut down (one step down) | 10 | one step down, on the ground only (the controller's D-pad rule); in the air an event says so and nothing moves |
| Autopilot: HOVER, ALT, HDG, SPD, AUTO T/O, AUTO LAND | 11-16 | `btn hover`, `btn ap_alt`, `btn ap_hdg`, `btn ap_spd`, `btn auto_to`, `btn auto_land`: each toggles its mode as the panel's button does; the row shows ON while the mode is engaged (Pilot aids word 1) |
| Autopilot: all off | 17 | `btn ap_off` |
| Autopilot: mission | 18 | `route engage` (the loaded route, the collective in its detent), or `btn fms` when the FMS is engaged |
| Controls and help | 19 | `ui help toggle`: the ground station's help card in the overlay over the IG's picture |
| Advice on / off | 20, 21 | `ui advice on\|off`: the advice under the alerts in the overlay |

The Engines row shows both switches (OFF, IDLE, FLY) and the cockpit's rotary switches turn to
them (the engine components' Data 4; the glTF nodes `ck_eng_switch_1`, `_2`,
`docs/design/heli-model.md`). The rows the simulator cannot serve are left out: with a simulator
older than this (no Pilot aids component, or flag bit 0 clear) the menu is as before; without the
flight computers' telemetry (flag bit 1) the Autopilot rows show no ON; without the pilot guidance
(flag bit 2) there is no Controls and help row and no Advice row. On its first start the IG shows
"OPTIONS / Esc: menu and help" for 8 s.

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
ig camera            show or hide the IG's vision camera picture (as the controller's R3)
ig menu              open or close the IG's menu (the controller's OPTIONS does it)
ig menu <key>        one press of up|down|select|back|left|right|toggle in the IG's menu or crash
                     screen, as the controller's buttons give them
ig ground on|off     ground contact on the IG's terrain (default on) or the simulator's own
ig collide on|off    contacts with the IG's buildings and terrain end the flight (default on)
ig spot on|off       start spots are checked on the IG's scenery (default on)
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
"ig":{"enabled":true,"owner":true,"taken_by":null,"addr":"127.0.0.1:47100","local_port":53211,"connected":true,"fps":60.0,
      "ig_frame":1234,"host_frame":1240,"latency_ms":2.1,"tx":1240,"rx":1234,"errors":0,
      "view":"chase","fov":96,
      "hot":{"valid":true,"msl":12.99,"local":15.99,"agl":14.15,"age":0.05},
      "origin":{"lat":52.3105000,"lon":4.7683000,"elev":-3.00},
      "ground":{"source":"ig","corr":-18.40,"target":-18.40,"answers":312},
      "menu":{"avail":true,"open":false},"sound":true,"volume":0.80,"ig_view":"chase","no_scenery":false,
      "drawn":{"obstacles":5,"dest":true,"route":6,"route_on":true,"camera":false},
      "solid":{"ig":true,"collide":true,"armed":true,"segments":33,"contacts":0,"crashes":0,
               "spot":{"check":true,"pending":false,"result":"clear","moved":0.0}}}
```

`owner`: this simulator holds the IG on this computer; `taken_by`: `{"port","pid","addr"}` of the
simulator that took the IG from this one (its link is then closed), else null.
`drawn`: what the IG draws of the simulator's obstacles and destination (IG state, see
[Obstacles](#obstacles)), the route points it draws and whether its Show route is on
([Route](#route)), and whether it shows the vision camera picture ([Vision camera](#vision-camera));
0 and false for an IG that does not draw them.
`no_scenery`: the IG's scenery has not loaded where the aircraft is (IG state bit 6): it draws
flat ground at the simulator's height there; the overlay page without `ig=1` then shows a note.
`solid.ig`: the IG has solid scenery; `armed`: the hull has been clear since the start, a contact
counts; `contacts`: reports received; `crashes`: flights ended by the scenery; `spot.result`:
`checking`, `clear`, `moved`, `none found` or `not checked`; `spot.moved`: m.

and the aural alert as `aural` at the top level:
`{"seq":7,"kind":"warning","text":"ENG 1 FAIL","clip":"eng-1-fail","warning":true,"player":"ig"}`.

## One simulator per IG

Two simulators sending to one IG interleave in its picture (the aircraft jumps between two flights)
while each ground station shows its own. So on one computer the simulator that opens a link to an
IG takes the IG's owner port: UDP `127.0.0.1:<IG port + 1000>` (48100 for 47100;
`IG_OWNER_PORT_OFFSET`), bound exclusively. When another simulator holds it, the newcomer sends it
`AZOS-IG-RELEASE <its HTTP port> <its PID> <IG address> <IG port>` (the address as a 32-bit number;
a holder fed another IG on the same port number ignores it) and sends no frames until the port is free (at most
`IG_OWNER_WAIT_S`, 1 s; a holder that does not answer, hung, is then overridden). The holder closes
its link (its menu pause given back, its ground back to its own), records `status.ig.taken_by`,
and its ground station shows "IG NOT FED BY THIS SIMULATOR" with OPEN THAT ONE (the other
simulator's ground station) and TAKE IT BACK (`ig connect` again). The last simulator pointed at
the IG has it. A simulator started by the AZOS app quits by itself after `APP_ORPHAN_QUIT_S` (120 s)
with no window, no ground station and no IG: no frozen simulator is left behind.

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
| IG taken | the simulator on port N (PID N) took the IG at ...; this one no longer feeds it |
| holder hung | the simulator holding the IG at ... did not let go in 1 s: sending anyway |

## Verification

- `tests/unit/test_cigi.c`: every packet against golden bytes made with Python `struct` from
  the ICD layouts, decode of a little-endian peer, each malformed case, `ig_geo` against
  geo.js reference points (1e-11 deg), frame content and size, Start of Frame, HOT and
  failure handling, commands.
- `tests/unit/test_cigi.c`, solid scenery: the segment, report and start check packets against
  the golden bytes; the hull's 33 segments; contacts (arming, building, rotor on the terrain,
  switched off, paused); the skids under the terrain; the lead of the terrain request; the start
  check (clear, moved, moves used up, no answer, paused by the user, link lost); the crash text and
  the crash screen's requests.
- `tools/mock_cigi_ig.py --check`: closed loop against a running simulator (56 checks), the mock
  also as an IG with solid scenery: segments received, start check answered and a start moved, a
  contact with a building and with the terrain, the crash reason, the crash screen's requests, the
  drawn terrain above the skids.
- `tests/unit/test_cigi.c`, route and vision camera: the route, route point, vision camera,
  vision report and sensed box packets against the golden bytes; no route without a path; the
  points against the FMS's path (1e-7 deg, the altitude in the IG's frame, the turn radius as the
  FMS plans it); a replan (the flag, then the new points with a new serial round an obstacle);
  `ig origin` (a new serial); telemetry lost (no route); the presses of R3 and `ig camera`; a
  sensed box placed and destroyed; the IG state's bits in `status.ig.drawn`. The worst-case frames
  stay within one datagram.
- `tests/unit/test_cigi.c`: a silent IG keeps its ground and gives the menu's pause back; one
  simulator per IG (take-over, take back, a hung holder); the timestamp on the ground station's clock.
- `tools/gs_ig_compare.py`: what the ground station receives against what goes out to the IG over a
  scripted flight, the IG's silences, its menu, its quit and a second simulator, the ground
  station page in a headless browser and the packaged IG with a second host
  ([gs-ig-sync.md](../design/gs-ig-sync.md)).
- `ig/unreal/AzosIG/Source/AzosIG/Private/Cigi/`: the IG's decoder and what the AZOS packets mean
  (`AzosScene`: simulation state, crash text, hull segments, start check answer, contact filter,
  the search for a clear spot, the route and the vision camera), also tested against the golden
  bytes with a stand-alone C++ build (`ig/unreal/tests`).

## Obstacles

The simulator's obstacles ([obstacles.md](../design/obstacles.md)) are drawn by the IG as well as
by the ground station's 3D view.

**Entities.** Obstacle k of the set (0 to 31, the order of `status.obstacles.list`) is entity
1000 + k: Entity Control, State 1 Active, no collision detection, no clamping, Entity Type 200 +
its shape (200 block, 201 cylinder, 202 wall, 203 a channel's roof, 204 wire; a channel's walls are walls),
Latitude and Longitude of its centre, Altitude of its bottom (m above mean sea level, in the IG
origin's frame as the ownship: `ig origin` moves both), Yaw its heading (true, deg; the long side
of a block or wall). With it, an entity component Obstacle shape (class 0, component 20, Instance
ID = the entity) gives the sizes, whether it stands on the ground (its bottom less than 5 m above
the simulator's ground there) and its number. The destination is entity 1100, Entity Type 210,
Ground/Ocean Clamp 1 (non-conformal: on the IG's terrain), at the last waypoint of the uploaded
route when that is a landing, as the obstacle scenarios have it (`status.obstacles.dest`).

**Wires.** A wire (power line, cable: [obstacles.md](../design/obstacles.md), TE-OBS-017) is sent
as the other obstacles: Entity Type 204, shape 4, its half length along the span, its radius as
the half width (OBS_WIRE_DIA_M / 2, 12.5 mm by default), the height from its bottom (the top less
the diameter) to its top, usually not grounded and hidden from the flight computers. **Open:** the
Unreal image generator does not draw shape 4 yet (it refuses a shape it does not know and draws
nothing for it); in the simulator the lidar sees it as a wire and the camera pictures as a box as
thin as the wire, which a pixel seldom hits beyond 50 m ([night-sensing.md](../design/night-sensing.md)).

**Kept in step.** The simulator sends one slot in every frame (the 32 obstacle slots and the
destination: all within 0.55 s), and every slot at once, as the frames have room, when the set's
revision changes (add, move, resize, delete, load, clear), when the destination moves, and when an
IG connects: an IG that starts late has everything within a second. A slot no longer used is
sent as Destroyed three times, then left alone. The System component Obstacle set (13/9, 10 Hz)
says how many slots are used; the IG draws only those, so a lost Destroyed or a simulator that
restarted leaves nothing behind, and an older simulator (no set component for 2 s) has no
obstacles drawn.

**Look.** Grey concrete boxes and cylinders (darker than the white OSM buildings), lit by the scene, with a red light on top
(obstruction light; seen at dusk and at night). An obstacle on the ground is drawn down to the
IG's own terrain under its centre (traced as the tiles load, again every 5 s), its top where the
simulator has it. The obstacle of the flight computers' proximity alert (`mission.fms.prox`, the
obstacle list uploaded with the route), and the one hit, turn red. The destination is a small
yellow disc on the ground (3 m radius) with a 6 m pole. The obstacles have no collision in the IG: the simulator
decides about obstacle collisions (its own geometry), and the IG's traces of terrain and buildings
never see them.

**Cameras.** The chase and orbit cameras stop where the line from the aircraft to them would enter
an obstacle (with the camera's 0.5 m margin), as they do at a building; the tower and the free
camera go over the top of one they would be inside. The cockpit view is the aircraft's.

**Back to the host.** The IG state (Event 1, word 1) says how many obstacles the IG draws (bits
16-23) and whether it draws the destination (bit 4): `status.ig.drawn` = `{"obstacles":n,"dest":
true}`.

Not drawn: the planner's danger margin (the ground station's 3D view shows it). The planned route
is: see [Route](#route).

## Route

The IG draws the path the flight computers' FMS flies, as the ground station's 3D view and
navigation display show it: the uploaded route, or the planner's way round or over the obstacles it
was told of or the vision computer found (a replan).

**What is sent.** The points are those of the path in the FMS's telemetry (`sim/fms_path.c`: the
pages reassembled, the newest complete path of the route; the planner's frame is the route's
reference point, [mission-planning.md](../design/mission-planning.md)). The simulator turns each into the IG origin's frame as it
does the ownship (latitude and longitude from the route's reference, the altitude from the route's
elevation and the IG origin's), and sends them relative to a reference point near the IG origin, so
that floats keep them to centimetres. With each point goes the radius of the fly-by turn the FMS
flies there (`fcs_fms_turn_plan`: at the point's speed, 20 deg of bank) and what the
planner made of it. A set of points has a serial; a new path, a replan, `ig origin` and an IG that
connects give a new one and all points at once; then one point a frame keeps the IG in step. While
the FMS plans again the last path is sent with the replan flag; without the FMS's telemetry, or
with no path, the route component's State is 0 and the IG draws nothing.

**Look.** Legs are lines along the Earth at the points' altitudes; a fly-by turn is drawn as the
arc of the FMS's radius from where the turn leaves the leg before to where it joins the next (no
arc where the change of track is under 1 deg or over 120 deg; the turn starts at most halfway into
either leg). Each point is a small diamond; a point that is not the planner's own (start, round, over) has a
thin line down to the IG's terrain under it (traced as the tiles load, again and again). White
legs; the active leg (to the point the FMS flies to, with the turn it starts with; to point 0 the
line from the aircraft) and its point magenta, as on the navigation display; the planner's points
round or over an obstacle amber. A replan dims the route
until the new set is complete. The IG draws a set only when all its points have come; until then
the last complete one stays. The lines keep about 3 px (the active leg 5 px) on the screen near
and far, unlit, the same by day and by night (`M_AzosOverlay`: the colour divided by the eye
adaptation); no collision and no shadow (the IG's traces never see them), and the vision camera
does not see them.

**Toggle.** Show route in the IG's menu (default on; `ShowRoute` in `Config/DefaultGame.ini`,
`-AzosShowRoute=0`). The IG state says whether it is on (bit 3) and how many points it draws
(bits 24-31): `status.ig.drawn.route`, `route_on`.

## Vision camera

The IG shows what the aircraft's vision camera sees ([vision.md](../design/vision.md)): a picture
in the picture at the bottom right of the window, with the boxes of the obstacles the vision
computer reports.

**The camera.** The View 1 component Vision camera gives the left camera of the forward stereo pair
as the simulator models it (`params/sim_camera.ini`: 2.0 m ahead of the reference point, 1.0 m left of
the centre line (half the 2.0 m baseline), 0.9 m down, 3 deg down; focal length 500 px, 480 x 270
px, 10 pictures a second: 51.3 deg wide). The IG takes a monochrome picture of its own scenery from
there at that rate and size (a scene capture without the aircraft, the route or the destination
marker), with a Cesium camera of that view so that the tiles it sees load whatever the main view
looks at. With the cameras off the last picture is dimmed and says CAMERAS OFF.

**The boxes.** For each obstacle of the newest report the simulator sends a sensed box entity
(1200 + k): Latitude and Longitude of the centre of its footprint, Altitude of the simulator's
ground there (m MSL, the IG origin's frame), Yaw the heading of its length (true, deg), and the
Sensed box component with its sizes, height to the reported top, number, confidence and age. A
slot no longer used is sent as Destroyed three times. The IG projects each box's eight corners
with the camera's pinhole model and frames them in the picture: cyan with a valid report, amber
when the report says it is not valid, a thicker line for one first seen in this picture, its
number and range above it ("top?" when its top was not seen). The title line says what is missing
instead of the count: NO VISION CAMERA (an older simulator), CAMERAS OFF, VISION COMPUTER OFF, NO
REPORT (none for 1 s), NOT VALID: CAMERA FAULT, NOT ALIGNED, NO NAVIGATION, SLOW.

**Place.** The inset is a quarter of the window's height (270 px at 1080: the camera's own size;
at most a third of its width), at the bottom right above the status text's bottom line and the
providers' credits, and above the IG's note when that note is wide enough to reach it. The pilot
guidance (advice, notes) is drawn over it. It is not drawn while the menu, the crash screen, the
loading cover or the help card is up.

**Toggle.** The IG's I key, the controller's R3 (`ig camera`: View 1 component 5 counts the presses;
a new or silent simulator's count is not a press) and Vision camera in the IG's menu; off by
default (`VisionCamera` in `Config/DefaultGame.ini`, `-AzosVisionCamera=1`). The IG state says
whether it is shown (bit 7): `status.ig.drawn.camera`.

**More sensors.** The picture has layers drawn with the camera's projection
(`AAzosVisionCamera::SetLayer`, `FAzosVisionView::Project`); the boxes are one. A lidar's returns
can be another, with the points sent the same way as the boxes.
