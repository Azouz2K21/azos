# Obstacles in the simulated world

This note explains the obstacles of the simulator and the ground station: the blocks, cylinders,
walls and channels a user puts on the MISSION map, how they are stored, saved and sent to the
flight computers, how the helicopter is checked against them, and how scenario files use them.
The flight computers' side, the planner that flies round them, is
[obstacle-avoidance.md](obstacle-avoidance.md); the uplink between the two is the obstacle list
of HLR-HAL-068 and HLR-HAL-069 ([SRS-HLR.md](../do178c/SRS-HLR.md),
[avionics-buses.md](../icd/avionics-buses.md)).

The simulator and the ground station are **test equipment**, not airborne software: they have no
HLRs. Their requirements are the TE-OBS items of section 2, the low-level ones TE-OBS-Lnn of
section 9, each named in the comment of the function that meets it. The code is
`sim/obstacles.c` (world, collision model, checks), `groundstation/js/obstacle_editor.js` (map
editor), `groundstation/js/obstacles3d.js` (3D view); every constant of the simulator is in
`params/sim_obstacles.ini` ([parameters.md](parameters.md)).

## 1 What it does

- **Shapes.** A *block* is a box of a length, a width and a heading; a *cylinder* is vertical; a
  *wall* is a thin box between two points; a *channel* is two parallel walls either side of a
  centreline, a gap apart, with an optional *roof* over the gap and the walls (a tunnel). Each
  stands from a bottom height to a top height. The set holds 32 obstacles (`HAL_OBST_MAX`, what
  the uplink carries), a channel's walls and roof counting one each.
- **Where they are.** Obstacles are kept by latitude, longitude and heights above mean sea level,
  so they stay in place when the simulator's origin moves (START AT an airport, `geo origin`).
  North and east from the origin and heights above the origin elevation are worked out from them
  when the origin changes. A new obstacle stands on the lowest ground under its footprint.
- **To the flight computers.** Every route upload (`route activate`, `route load`, UPLOAD on the
  MISSION tab) sends the obstacle list with the route, under the route's number, heights above
  the route origin's elevation. With the planner switch off (`obs know off`) an empty list is
  sent: the route is flown as drawn, which is how a collision is shown.
- **Collision.** The helicopter is a set of capsules and discs (section 4) checked against every
  obstacle and, as before, the ground. A contact raises a COLLISION alert, crashes the aircraft
  (frozen, red banner titled COLLISION) until a reset.
- **Scenarios.** Scenario files set up obstacles and check that the aircraft landed near the
  destination without a collision (section 6).
- **Hidden obstacles.** An obstacle or a channel marked *hidden* (`hidden=1`, the HIDDEN tick of
  the editor) is in the world like any other: it is drawn, the helicopter can hit it and the
  forward cameras see it ([camera.md](camera.md)). But no route upload sends it: the flight
  computers know of it only when they see it. It is how something is put in the aircraft's way
  that nobody told it about.

## 2 Requirements (test equipment)

| ID | Requirement | Verified by |
|---|---|---|
| TE-OBS-001 | The simulator shall hold up to `HAL_OBST_MAX` (32) obstacles of the shapes block, cylinder and wall, and channels of two walls and an optional roof, each between a bottom and a top height above mean sea level. | unit `obs commands` |
| TE-OBS-002 | Obstacles shall be stored by latitude and longitude and keep their place on the ground when the simulator origin moves; positions in the simulator frame shall agree with the stored ones to 1 mm. | unit `obs commands`, `saved sets` |
| TE-OBS-003 | An obstacle added without heights shall stand on the lowest ground under its footprint with the default height (`OBS_HEIGHT_DEFAULT_M`); `base=` shall keep its height, `height=` its bottom. | unit `obs commands` |
| TE-OBS-004 | The `obs` commands of the ground-station protocol shall add, move, resize, turn and delete obstacles and channels, clear the set and list it; a command with an unknown, repeated or out-of-range key, or a key the shape does not take, shall be refused and change nothing. | unit `obs commands` |
| TE-OBS-005 | A channel shall be two walls whose middles are (gap + thickness) / 2 either side of its centreline and, when roofed, a roof `OBS_ROOF_THICK_M` thick over the gap and the walls; it shall be moved and deleted as a whole, by its group or by any of its parts. | unit `obs commands` |
| TE-OBS-006 | `obs save <name>` shall write the set to `<folder>/<name>.obs` in the format of section 5 and `obs load <name>` shall replace the set with it, every position within 2 cm and every size and height within 1 cm; names other than letters, digits, `-` and `_` shall be refused. | unit `saved sets`, browser check |
| TE-OBS-007 | Every route upload shall send the obstacle list with the route's number, heights relative to the route origin's elevation and its CRC-32; an empty list when the planner is not told (`obs know off`); obstacles the uplink cannot carry shall be left out with a warning. The order sent shall be reported (`up_ids`). | unit `upload`, scenario `obstacle scenarios` |
| TE-OBS-008 | The helicopter shall be checked against every obstacle with the parts of section 4 at `OBS_CHECK_STEPS` simulation steps (200 Hz) when an obstacle is within `OBS_BROAD_M` of the parts, else every `OBS_FAR_STEPS` steps (40 Hz). | unit `collision model` |
| TE-OBS-009 | On a contact the simulator shall raise an ALERT event naming the part and the obstacle and crash the aircraft with the reason `Collision: <part> with obstacle <n>`; a new start shall clear it. | unit `collision`, scenario `planner not told` |
| TE-OBS-010 | The simulator shall publish the clearance of the closest obstacle (`obs.closest`, `obs.closest_id`) and the collision (`obs.collision`) as signals, and the `obstacles` object of the status at 4 Hz. | unit `upload ... status JSON`, browser check |
| TE-OBS-011 | Scenario files shall take `obs` lines, run before the start on an emptied set, and the checks `no_collision` and `landed <m>`, with `pending` for behaviour not yet built; a check shall wait until decided, pass or fail as in section 6, and every check shall fail when the aircraft crashes. | unit `scenario lines`, scenario `example scenarios`, `landing check` |
| TE-OBS-012 | The MISSION map shall draw blocks, cylinders, walls and channels with the mouse, select, move, turn, resize and delete them, edit their sizes and heights, save, load and clear named sets, and switch whether the planner is told; every edit shall be an `obs` command. | browser check |
| TE-OBS-013 | The MISSION map shall take a departure and a destination picked on the map: the route ends with a landing waypoint on the ground under the destination point (`gnd`); START AT a departure point shall start on the ground there without moving the origin. | browser check |
| TE-OBS-014 | The map shall draw the obstacles under the routes with their heights, a channel's verdict against the planner's margin, the planner's path over them, the danger margin when switched on, and the obstacle the aircraft is too close to. | browser check |
| TE-OBS-015 | The 3D view shall draw the obstacles as solid concrete with visible edges and a height label readable in every camera, the cockpit included, and the danger margin as a translucent shell when switched on; the crash banner shall be titled COLLISION after an obstacle hit. | browser check |
| TE-OBS-016 | A contact of the helicopter with scenery the image generator reports (a building, the terrain it draws: `docs/icd/cigi-ig.md`, "Solid scenery") shall end the flight as an obstacle hit does: an ALERT event `COLLISION: <part> hit a building`, the crash reason `Collision: <part> with a building`, the crash banner titled COLLISION, the scenario checks failed; a new start shall clear it. Without an image generator nothing changes. | unit `solid scenery` (test_cigi.c), IG check |

| TE-OBS-017 | The simulator shall hold wires (power lines, cables: `obs add wire n1= e1= n2= e2= [dia=] [height=] [top_msl=]`): a conductor between two points, 25 mm thick and 25 m up by default, floating (nothing holds it up), hit within `OBS_HALF_MIN_M` of its axis, sent to the image generator as shape 4 ([cigi-ig.md](../icd/cigi-ig.md)), seen by the obstacle lidar ([night-sensing.md](night-sensing.md)). | unit `lidar: a block and a wire`, `vision lidar: a block and a wire in the map`; scenarios `a wire across the route` |
| TE-OBS-016 | An obstacle or a channel shall take the key `hidden=0\|1` when it is added and with `obs move` (any other value refused); a hidden one shall be left out of every route upload and of `up_ids`, and be kept in every other respect: the collision check, the status (`hid`), the saved sets (`hidden=1` on its line) and the pictures of the forward cameras; a channel's walls and roof shall be hidden together. The MISSION map shall have a HIDDEN tick for new shapes and for the selected one, and draw a hidden obstacle with a dashed edge and the word HIDDEN. | unit `hidden from the flight computers, seen by the cameras` (`tests/unit/test_camera.c`), browser check of the camera window ([camera.md](camera.md)) |

The browser check drives headless Chrome with real mouse events: draw a block, a wall, a channel
and a cylinder; select, move 50 m, turn to 90°, edit a height; delete with the Delete key and with
a right click; pick a departure and a destination on the map; upload; save, clear and load a set;
the 3D view in every camera; a collision; reset. It reports every console error.

## 3 Frame and heights

The simulator frame is north and east in metres from the origin on the azimuthal-equidistant
projection of `sim/ig_geo.c`, heights above the origin's elevation (`geo_elev`). An obstacle's
local values are worked out from its latitude and longitude with the exact inverse of that
projection (the haversine for the angle: the arc cosine of `ig_geo_to_local` loses 0.2 mm at
20 m). The uplink's heights are above the route origin's elevation (`env elev`), which START AT
sets to the same value.

Its ground (`gnd` in the status) is the lowest terrain under the four corners of its footprint
(the centre for a cylinder); `base=` is above that ground.

## 4 Collision model

The helicopter is described in body axes (x forward, y right, z down) from its reference point
(the centre of gravity, `heli.pos`), with the dimensions of the 3D model and the rotor data of
`params/sim_heli.ini`:

| Part | Shape | Where | Radius |
|---|---|---|---|
| fuselage | capsule | x from the nose less the cabin radius (1.4 m) to the aft skid cross tube (−1.6 m), z +0.2 m | 1.0 m |
| tail boom | capsule | x −1.6 m to the tail rotor (−6.0 m), z −0.2 m | 0.4 m |
| fin | capsule | from the stinger (x −6.6 m, z +0.3 m) up to the fin top (x −6.0 m, z −1.8 m) | 0.4 m |
| left and right skids | capsules | x +1.4 m to −1.6 m, y ±1.1 m, z +1.6 m | 0.1 m |
| tail rotor | disc in the x–z plane | x −6.0 m, z −1.0 m | 0.6 m |
| main rotor | disc in the x–y plane | the hub, z −1.5 m | 5.1 m |

An obstacle is a vertical prism (a box with a heading, or a cylinder) between its bottom and top.
The distance from a point to it is exact: the horizontal distance outside the footprint and the
vertical distance outside the height band, combined. Along a segment that distance is a convex
function of the position, so its minimum over a capsule's axis is found by a golden-section
search (`OBS_GOLDEN_ITER` steps, well under 1 mm on the longest axis), less the radius. A disc is
searched as a family of chords: the minimum over each chord is a golden-section search, and the
minimum of those over the chord's offset is another (the distance to a convex set is convex on a
disc too). The clearance is the smallest over the parts; it is 0 or less in contact.

**Rate.** A first test against the reference point bounds every part by the farthest reach of
the helicopter (the stinger under the fin, about 7 m aft). Only obstacles that can be closer than
the closest so far are searched part by part. The check runs every `OBS_CHECK_STEPS` simulation
steps (200 Hz) while the closest clearance is below `OBS_BROAD_M` (12 m), else every
`OBS_FAR_STEPS` (40 Hz): at the structural limit speed of 95 m/s the aircraft covers 2.4 m
between far checks and 0.5 m between near ones, so no obstacle is crossed unseen (the thinnest
wall, 1 m, and the 12 m band are wider).

**Contact.** The first part found within 0 m of an obstacle raises the ALERT event
`COLLISION: <part> hit obstacle <n> (<shape>)` and crashes the aircraft through the same path as a
ground impact (`heli_crash`): the model freezes and the status reports `crashed` with the reason
`Collision: <part> with obstacle <n>`. The ground station's banner is titled COLLISION; RESET
starts again.

## 5 Saved sets

`obs save <name>` writes `<name>.obs` in the obstacle folder (`obstacles/` beside the simulator,
`--obstacles DIR` to change it). One obstacle per line, the words of `obs add` in latitude,
longitude and heights above mean sea level, so a set is independent of the origin; `#` starts a
comment. A channel is one line (its walls and roof are rebuilt). A hidden obstacle's line ends
with `hidden=1`.

```
# AZOS obstacle set "demo_course": one obstacle per line, the words of "obs add" in latitude,
# longitude and heights above mean sea level (docs/design/obstacles.md).
cyl lat=45.5884292 lon=-122.5896567 r=40.00 bottom_msl=9.40 top_msl=189.40
block lat=45.5916627 lon=-122.5864471 len=160.00 wid=120.00 hdg=20.00 bottom_msl=9.40 top_msl=129.40
wall lat1=45.5861826 lon1=-122.5806724 lat2=45.5904941 lon2=-122.5800292 thick=4.00 bottom_msl=9.40 top_msl=89.40
channel lat1=45.5886965 lon1=-122.5742537 lat2=45.5886941 lon2=-122.5646268 gap=90.00 thick=5.00 roof=0 bottom_msl=9.40 top_msl=159.40
```

`obstacles/demo_course.obs` in the repository is this example: a tower on the route, a block
beside it, a wall across it and a channel along it, at KPDX (picture in
[flying.md](../flying.md#obstacles-and-point-destinations)).

`obs load <name>` empties the set and adds each line; lines that are refused are counted in the
event. `obs sets` lists the files found (the ground station's SETS list).

## 6 Scenario files

Scenario files ([scenario.h](../../sim/scenario.h)) take two kinds of line for obstacles:

- `obs ...` lines are set-up lines, like `env` and `geo`: they run before the start, on a set
  that is emptied first when the file has any (`obs clear`, then each line).
- `check no_collision [pending]` and `check landed <radius m> [pending]` lines (at most
  `OBS_CHECKS_MAX`).

A check is `WAIT` until decided:

| Check | PASS | FAIL |
|---|---|---|
| `no_collision` | the aircraft landed (on the ground, slower than `OBS_STOPPED_MPS`, after being airborne above `OBS_AIRBORNE_M`) without touching an obstacle | it touched one, or crashed |
| `landed <r>` | it landed within *r* metres of the destination, the last landing waypoint of the uploaded route | it landed farther, or crashed |

**Pending.** `pending` marks a check whose behaviour is not built yet (the planner, when these
files were written). It is evaluated and reported the same way, but does not have to pass: the
closed-loop test (`tests/scenarios/test_obstacle_flights.c`) flies every example to the end with
the FMS engaged, prints each check's result and requires every check *without* `pending` to
pass; the ground station shows a failed pending check in amber with "(pending)". When the
behaviour is on `develop` and the example passes, the word is removed from the file and the
check becomes binding.

The examples (category **Obstacles**) all start at KPDX 40 m up heading east, with the route
`0,400,40,25,flyby 0,2000,gnd,25,land` (a fly-by, then a landing point 2 km east on the ground):

| File | Obstacle | What the planner should do | Flown as drawn (no planner) |
|---|---|---|---|
| `obstacles_wall.scn` | wall 300 m long, 80 m high across the route at 800 m | climb over (80 + 15 m) or go round its end, whichever is cheaper | main rotor hits the wall |
| `obstacles_tall_block.scn` | block 120 × 80 m, 400 m high | go round (above the 300 m climb ceiling) | hits the block |
| `obstacles_low_block.scn` | block 1000 × 100 m, 50 m high | climb over | hits the block |
| `obstacles_channel.scn` | channel 800 m long, gap 90 m, walls 350 m high | fly through (gap > 2 × 25 m) | flies through, lands 1 m from the point |
| `obstacles_narrow_channel.scn` | the same with a 40 m gap | go round the channel (too narrow for the margin) | flies through on the centreline, lands |

## 7 Ground station

**MISSION map tools.** WPT (click: waypoint), DEP and DEST (click: a departure or destination
point on the map), SELECT, BLOCK (drag a rectangle), CYL (drag from the centre out), WALL (drag,
or click the two ends), CHANNEL (drag, or click the two ends of the centreline). With SELECT a
click selects, a drag moves (`obs move <id> dn= de=`), the round handle at the end of the length
axis turns (`hdg=`, a channel's new ends), Delete or a right click deletes, Esc cancels.

**Obstacles card** (under Mission): PLANNER ON/OFF (`obs know`), MARGIN (draw the planner's
margin, from `status.mission.fms.plan_cfg.margin_m`, else 25 m), the heights and sizes of new
shapes, the selected obstacle's fields (each change is an `obs move`), a channel's verdict (flown
through when the gap is wider than twice the margin, around otherwise, solid when roofed), the
sets (SAVE, LOAD, CLEAR), the planner's state and why it failed, the closest obstacle, and the
scenario checks. HIDDEN beside NEW makes the shapes drawn next hidden obstacles; HIDDEN among the
selected obstacle's fields hides or shows it (`obs move <id> hidden=0|1`). The card's title counts
them (`3 / 32 (2 hidden)`), and the map draws them with a dashed magenta edge and the word HIDDEN.

**Map points.** A destination point ends the route with a landing waypoint at `gnd` (the ground
under it, worked out by the simulator) without a final approach fix: the FMS's own approach
profile is flown from the last waypoint (at least `FMS_FINAL_MIN`, 500 m, away). A departure point
keeps the origin: START AT sends `start ground_run n= e= hdg=`.

**Drawing order** on the map: tiles, obstacles (and margins), airports and map points, the
planned route, the uploaded route, the planner's path (cyan, avoidance points as amber diamonds,
climbs labelled with their altitude, the active leg white), the track, the aircraft. The obstacle
the planner says the aircraft is too close to (`status.mission.fms.prox`, named through
`obstacles.up_ids`) is outlined red and glows red in the 3D view.

**3D view.** Light concrete, a texture repeated every 8 m, dark edges, the label `#<n>  <top> m`
(or `<base>–<top> m`) drawn at a fixed screen size above each obstacle, readable from the tower
camera to the cockpit. The danger margin is a translucent red shell `margin` wider and
`vclear` higher.

## 8 Image generator

The Unreal image generator draws the obstacles too: one CIGI entity each with its shape and
sizes, kept in step with the set (add, move, resize, delete, load; an IG that connects late gets
them all), on the IG's own terrain, red while the flight computers' proximity alert names one or
when one was hit, and the mission destination as a small marker on the ground. The chase and
orbit cameras stay out of them. Details in [cigi-ig.md](../icd/cigi-ig.md), section "Obstacles".

## 9 Low-level requirements

Each function of `sim/obstacles.c`, and `heli_crash` in `sim/heli.c`, names its requirement in
its comment. The ground station's code (`obstacle_editor.js`, `obstacles3d.js`, the map tools of
`mission.js`) meets TE-OBS-012 to TE-OBS-015 as a whole and is verified by the browser check.

| ID | Function | Requirement | Parent |
|---|---|---|---|
| TE-OBS-L01 | `parse_args` | parse_args shall read `key=value` words into the keys of `obs`, and return false on an unknown or repeated key or a value that is not a finite number. | TE-OBS-004 |
| TE-OBS-L02 | `any` | any shall return true when one of the given keys is set. | TE-OBS-004 |
| TE-OBS-L03 | `wrap360` | wrap360 shall return the angle in degrees wrapped into [0, 360). | TE-OBS-004 |
| TE-OBS-L04 | `origin_of` | origin_of shall return the projection origin: the simulator's geo origin and its elevation. | TE-OBS-002 |
| TE-OBS-L05 | `to_geo` | to_geo shall convert north and east of the origin to latitude and longitude on the simulator's azimuthal-equidistant projection. | TE-OBS-002 |
| TE-OBS-L06 | `to_local` | to_local shall convert latitude and longitude to north and east of the origin, the exact inverse of to_geo, with the haversine for the angle. | TE-OBS-002 |
| TE-OBS-L07 | `ground_msl` | ground_msl shall return the lowest ground, above mean sea level, under the centre and the four corners of a footprint. | TE-OBS-003 |
| TE-OBS-L08 | `localise_one` | localise_one shall work out an obstacle's north, east, bottom, top and ground above the origin elevation, and its heading's cosine and sine, for the present origin and terrain. | TE-OBS-002 |
| TE-OBS-L09 | `localise` | localise shall work the local values of every obstacle out again when the origin has moved (or when asked to), and count it as a change of the set. | TE-OBS-002 |
| TE-OBS-L10 | `point` | point shall take a point from its north and east keys or its latitude and longitude keys, and return false when neither pair is complete or the point is farther than `OBS_POS_MAX_M` from the origin. | TE-OBS-004 |
| TE-OBS-L11 | `size_ok` | size_ok shall accept a half size from `OBS_HALF_MIN_M` to `OBS_HALF_MAX_M`. | TE-OBS-004 |
| TE-OBS-L12 | `heights` | heights shall give the bottom and top above mean sea level from `height=`, `base=`, `bottom_msl=` and `top_msl=` over the ground (a new obstacle without them on the ground with the default height; `base=` keeping the height), and return false when the top is not above the bottom, the bottom is below the ground or the height above `OBS_HEIGHT_MAX_M`. | TE-OBS-003 |
| TE-OBS-L13 | `append` | append shall add an obstacle of a shape and group at the end of the set with the next number, and return NULL when the set is full. | TE-OBS-001 |
| TE-OBS-L14 | `remove_at` | remove_at shall remove the obstacle at an index, keeping the order of the others. | TE-OBS-004 |
| TE-OBS-L15 | `remove_group` | remove_group shall remove the walls and roof of a channel's group. | TE-OBS-005 |
| TE-OBS-L16 | `members` | members shall count the obstacles of a group. | TE-OBS-005 |
| TE-OBS-L17 | `free_group` | free_group shall return the smallest group number not in use (0 when none is free). | TE-OBS-005 |
| TE-OBS-L18 | `find_channel` | find_channel shall return the index of a group's channel, or -1. | TE-OBS-005 |
| TE-OBS-L19 | `channel_parts` | channel_parts shall return the obstacles a channel is made of: two walls, and one roof when roofed. | TE-OBS-005 |
| TE-OBS-L20 | `build_channel` | build_channel shall make a channel's walls, their middles (gap + thickness) / 2 either side of the centreline, and its roof over the gap and the walls, `OBS_ROOF_THICK_M` thick under the top, as new obstacles of its group, hidden when the channel is. | TE-OBS-005, TE-OBS-016 |
| TE-OBS-L21 | `obst_apply` | obst_apply shall apply `key=value` arguments to a block, cylinder or wall, all or nothing: false, the obstacle unchanged, when a key is not one its shape takes, a size or position is out of range, `hidden=` is neither 0 nor 1 or a needed key is missing. | TE-OBS-004, TE-OBS-016 |
| TE-OBS-L22 | `channel_apply` | channel_apply shall apply `key=value` arguments to a channel, all or nothing: false, the channel unchanged, when a key is not one a channel takes, the gap is below `OBS_CHANNEL_GAP_MIN_M`, `hidden=` is neither 0 nor 1 or a size or height is out of range. | TE-OBS-004, TE-OBS-005, TE-OBS-016 |
| TE-OBS-L23 | `shape_of` | shape_of shall return the shape of a word of `obs add` (block or box, cyl or cylinder, wall), or -1. | TE-OBS-004 |
| TE-OBS-L24 | `add` | add shall add an obstacle or a channel (`obs add`, a line of a saved set) when its arguments are valid and the set has room, with an event unless quiet, and return false otherwise. | TE-OBS-001, TE-OBS-004 |
| TE-OBS-L25 | `target` | target shall find the obstacle of a number or the channel of `g<group>`, a channel's wall or roof giving its channel, and return false when there is none. | TE-OBS-004, TE-OBS-005 |
| TE-OBS-L26 | `name_ok` | name_ok shall accept a set name of 1 to `OBS_NAME_TEXT` - 1 letters, digits, `-` and `_` only. | TE-OBS-006 |
| TE-OBS-L27 | `cmp_names` | cmp_names shall order two set names as strcmp does. | TE-OBS-006 |
| TE-OBS-L28 | `scan_sets` | scan_sets shall list the `.obs` files of the obstacle folder, sorted, at most `OBS_SETS_MAX`. | TE-OBS-006 |
| TE-OBS-L29 | `def_line` | def_line shall write the `obs add` arguments of an obstacle or a channel in latitude, longitude and heights above mean sea level, with `hidden=1` at the end for a hidden one. | TE-OBS-006, TE-OBS-016 |
| TE-OBS-L30 | `make_dir` | make_dir shall create the obstacle folder when it does not exist. | TE-OBS-006 |
| TE-OBS-L31 | `save_set` | save_set shall write a set file (a comment header, one line per obstacle not in a channel and per channel), list the sets again and report it in an event, and return false on a bad name or a failed write. | TE-OBS-006 |
| TE-OBS-L32 | `load_set` | load_set shall empty the set and add every line of a set file, `#` starting a comment, report the obstacles added and the lines refused, and return false when the file cannot be read or the name is bad. | TE-OBS-006 |
| TE-OBS-L33 | `sim_obstacles_set_dir` | sim_obstacles_set_dir shall set the obstacle folder and list its sets. | TE-OBS-006 |
| TE-OBS-L34 | `sim_obstacles_init` | sim_obstacles_init shall start with an empty set, the planner told, the default folder and no closest obstacle. | TE-OBS-001 |
| TE-OBS-L35 | `list` | list shall report every obstacle and channel in an event. | TE-OBS-004 |
| TE-OBS-L36 | `sim_obstacles_command` | sim_obstacles_command shall run the `obs` commands add, move, del, clear, list, sets, save, load and know, and return false for a refused or unknown one. | TE-OBS-004 |
| TE-OBS-L37 | `sim_obstacles_upload` | sim_obstacles_upload shall fill the obstacle list of a route upload with the route's number, every obstacle that is not hidden (none when the planner is not told) with its heights above the route origin's elevation, leave out with a warning those the uplink cannot carry, record their order (`up_ids`) and compute the CRC-32. | TE-OBS-007, TE-OBS-016 |
| TE-OBS-L38 | `norm3` | norm3 shall return the length of a 3-vector. | TE-OBS-008 |
| TE-OBS-L39 | `reach` | reach shall return the largest distance of any part of the helicopter from its reference point. | TE-OBS-008 |
| TE-OBS-L40 | `prism_dist` | prism_dist shall return the distance from a point to an obstacle's prism (0 inside): the horizontal distance outside its footprint combined with the vertical distance outside its height band. | TE-OBS-008 |
| TE-OBS-L41 | `golden` | golden shall return the smallest value of a convex function on an interval by golden-section search over `OBS_GOLDEN_ITER` steps, the ends included. | TE-OBS-008 |
| TE-OBS-L42 | `on_segment` | on_segment shall return the distance to the obstacle of the point at a fraction of a capsule's axis. | TE-OBS-008 |
| TE-OBS-L43 | `on_chord` | on_chord shall return the distance to the obstacle of the point at a fraction along a chord of a disc. | TE-OBS-008 |
| TE-OBS-L44 | `chord_min` | chord_min shall return the smallest distance to the obstacle along the chord of a disc at an offset from its centre. | TE-OBS-008 |
| TE-OBS-L45 | `body_to_neu` | body_to_neu shall return the rotation from body axes to north, east and up for the aircraft's attitude. | TE-OBS-008 |
| TE-OBS-L46 | `neu` | neu shall turn a body vector, or a body point from the reference point, into north, east and up. | TE-OBS-008 |
| TE-OBS-L47 | `sim_obstacles_clearance` | sim_obstacles_clearance shall return the smallest clearance of the helicopter's parts to an obstacle (0 or less in contact) and name that part, skipping the parts that cannot come closer than the best so far. | TE-OBS-008 |
| TE-OBS-L48 | `collision` | collision shall record a contact (part, obstacle), raise the ALERT event `COLLISION: <part> hit obstacle <n> (<shape>)` and crash the aircraft with the reason `Collision: <part> with obstacle <n>`. | TE-OBS-009 |
| TE-OBS-L49 | `check` | check shall find the clearance of the closest obstacle, searching only those whose bound is below the closest so far, report it with its number (NaN without obstacles), choose the next check's period and call collision at 0 or less. | TE-OBS-008, TE-OBS-010 |
| TE-OBS-L50 | `result` | result shall set a check's result and its text. | TE-OBS-011 |
| TE-OBS-L51 | `destination` | destination shall return the last landing waypoint of the uploaded route, and false when there is none. | TE-OBS-011 |
| TE-OBS-L52 | `update_checks` | update_checks shall note when the aircraft has been airborne above `OBS_AIRBORNE_M`, and when it has landed after that (on the ground, slower than `OBS_STOPPED_MPS`) pass `no_collision` and pass or fail `landed <r>` by its distance from the destination. | TE-OBS-011 |
| TE-OBS-L53 | `sim_obstacles_check_parse` | sim_obstacles_check_parse shall read `no_collision [pending]` or `landed <m> [pending]` (0 < m <= `OBS_LANDED_R_MAX_M`), and return false otherwise. | TE-OBS-011 |
| TE-OBS-L54 | `sim_obstacles_set_checks` | sim_obstacles_set_checks shall set the running scenario's checks (at most `OBS_CHECKS_MAX`), each waiting. | TE-OBS-011 |
| TE-OBS-L55 | `sim_obstacles_restart` | sim_obstacles_restart shall clear the collision, the crash, the closest obstacle and the airborne flag at a start, set every check waiting and check at the next step. | TE-OBS-009, TE-OBS-011 |
| TE-OBS-L56 | `sim_obstacles_step` | sim_obstacles_step shall run the collision check when its period has passed and update the checks, every simulation step. | TE-OBS-008, TE-OBS-011 |
| TE-OBS-L57 | `sim_obstacles_crashed` | sim_obstacles_crashed shall record a crash and fail every check still waiting, with the crash's reason. | TE-OBS-011 |
| TE-OBS-L58 | `jo` | jo shall append formatted text to the JSON buffer and note an overflow. | TE-OBS-010 |
| TE-OBS-L59 | `jo_str` | jo_str shall append a JSON string, quotes and backslashes escaped, control characters dropped. | TE-OBS-010 |
| TE-OBS-L60 | `jo_num` | jo_num shall append a number, or null when it is not finite. | TE-OBS-010 |
| TE-OBS-L61 | `sim_obstacles_json` | sim_obstacles_json shall write the `obstacles` object of the status (ground-station protocol), and a short object with the overflow when it does not fit. | TE-OBS-010 |
| TE-OBS-L62 | `heli_crash` | heli_crash shall crash the model as a ground impact does (frozen, crashed, the reason kept), for a crash found outside the model such as an obstacle hit. | TE-OBS-009 |
| TE-OBS-L63 | `set_path` | set_path shall write the file of a set, `<folder>/<name>.obs`, and return false, with a warning event, when it does not fit. | TE-OBS-006 |
| TE-OBS-L64 | `sim_obstacles_scenery_hit` | sim_obstacles_scenery_hit shall record a contact with scenery that is no obstacle of the set (a building or the terrain the image generator draws), raise the ALERT event `COLLISION: <part> hit <what>` and crash the aircraft with the reason `Collision: <part> with <what>`. | TE-OBS-016 |
| TE-OBS-L65 | `by_ends` | by_ends shall tell whether an obstacle is given by its two ends (a wall or a wire). | TE-OBS-017 |
| TE-OBS-L66 | `wire_heights` | The wire's diameter and top shall come from `dia=`, `height=` (above the highest ground under it) and `top_msl=`, a new wire OBS_WIRE_DIA_M thick at OBS_WIRE_HEIGHT_M, a moved one keeping its own; refused when the diameter is outside OBS_WIRE_DIA_MIN_M to OBS_WIRE_DIA_MAX_M or the top is not above the ground by more than the diameter or is more than OBS_HEIGHT_MAX_M above it. | TE-OBS-017 |
