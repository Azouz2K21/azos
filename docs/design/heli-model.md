# Helicopter 3D model and glTF export

The ground station draws the simulated aircraft, a light twin of the H135 / EC135 class, from
procedural code: `groundstation/js/heli_model.js` (airframe, rotor head, fenestron, skids, doors,
lights, cabin) and `groundstation/js/cockpit.js` (cockpit interior, live displays, flight
controls). Dimensions,
colours and limits are in `groundstation/js/visual_config.js`; the geometry follows `sim/heli.c`.
The same code writes the model as binary glTF for other image generators:

```
python tools/export_heli_glb.py            # writes assets/models/azos_heli.glb
python tools/export_heli_glb.py --list     # also prints every named node, its parent and position
```

The script serves `groundstation/`, opens `groundstation/tools/export_heli.html` in headless Chrome
(`--chrome PATH` or the `CHROME` variable if it is not in the usual place), checks the file and the
node names below, and writes it. Regenerate it after any change to the model code or its constants.
The exporter adds embedded images in the order their encoding finishes; the script puts them back
in image order, so the same code always writes the same bytes (4.5 MB).

The Unreal image generator (`ig/unreal/`) reads this file when it starts, with its own small
reader (`AzosGltf.cpp`: nodes, meshes, materials with their alpha modes, `KHR_materials_unlit`,
embedded PNG/JPEG images; no third-party code), and builds one component per node so that every
pivot below is kept; `AzosHelicopter.cpp` drives the joints from the CIGI articulated parts
(`docs/icd/cigi-ig.md`) with the rules of this page. Importing the file into the Unreal project
as assets instead would bake a copy that goes stale whenever the model changes.

## Units and axes

- Metres, radians in the file (degrees in this text), Y up.
- The root node `azos_heli` turns the model 180 deg about Y so the nose faces +Z, the glTF front.
  In the file's world frame the aircraft's left is +X.
- Every node below the root uses the model frame: **x right, y up, z aft (the nose points to -z)**,
  origin at the centre of gravity. A body point (X forward, Y up, Z right) is at (Z, Y, -X).
  The skid contact points are 1.6 m below the CG; the main rotor hub is 1.5 m above it.
- Every articulated node has its origin on its hinge and its joint at zero in the file (the rest
  pose). Angles below are rotations of that node about its own local axis, positive by the
  right-hand rule. The simulator truth signals (ground-station protocol, `sim.*`, `fcs.*`) that
  drive each joint are named; the ground station smooths them between 30 Hz frames.

## Articulated nodes

Main rotor (`i` = blade 0..3, `Psi` = rotor azimuth, `psi_i` = Psi + i x 90 deg, measured from
the tail toward the right side; the rotor turns anticlockwise seen from above, Omega =
41.5 rad/s x `sim.nr`/100):

| Node | Parent | Joint |
|---|---|---|
| `mr_head` | `heli` | fixed, on the shaft axis at the hub (0, 1.5, 0) |
| `mr_servo_{fwd,left,right}_body` | `mr_head` | fixed actuator cylinders (at 0.27 m forward, left, right) |
| `mr_servo_{fwd,left,right}_rod` | `mr_head` | origin at the rod's upper eye; translate Y by 0.064 m x `sim.act_fwd` / `_left` / `_right` (-1..1) |
| `mr_swash_stationary` | `mr_head` | the plane through the three rod eyes: Y = mean of the left and right eye heights; orientation turns +Y onto the plane normal (-sR, 1, sF), sF = (yFwd - Y)/0.27, sR = (yRight - yLeft)/0.54 |
| `mr_swash_rotating` | `mr_swash_stationary` | rotation Y = Psi |
| `mr_pitchlink{i}` | `mr_swash_rotating` | origin at the lower ball, rod along local +Y with length = scale Y; aim +Y at `mr_blade{i}_horn_tip` and set scale Y to the distance (stays about 0.2 m) |
| `mr_hub` | `mr_head` | rotation Y = Psi |
| `mr_blade{i}_azimuth` | `mr_hub` | fixed rotation Y = i x 90 deg; blade along local +z |
| `mr_blade{i}_flexbeam` | `mr_blade{i}_azimuth` | rotation X = -beta/2 (cosmetic bending) |
| `mr_blade{i}_flap` | `mr_blade{i}_azimuth` | flap hinge, 0.45 m out; rotation X = -beta, beta = `sim.coning_deg` + `sim.flap_fwd_deg` cos psi_i - `sim.flap_right_deg` sin psi_i (blade up positive) |
| `mr_blade{i}_lag` | `mr_blade{i}_flap` | lead-lag hinge; rotation Y = lead angle (no simulator signal, kept at 0) |
| `mr_blade{i}_pitch` | `mr_blade{i}_lag` | feathering bearing; rotation Z (span axis) = theta, nose up positive: theta = `sim.coll_deg` - `sim.lat_deg` cos psi_i - `sim.lon_deg` sin psi_i |
| `mr_blade{i}`, `_cuff`, `_horn` | `mr_blade{i}_pitch` | blade (quarter chord on the pitch axis, leading edge +x), cuff, pitch horn |
| `mr_blade{i}_horn_tip` | `mr_blade{i}_pitch` | empty at the horn's ball joint (leads the blade by 90 deg) |

The ground station also droops the blades 1.6 deg below 45 % rotor speed (blade weight).

Fenestron (fan axis = model x; `Phi` = fan azimuth, turning at 9.07 x Omega):

| Node | Parent | Joint |
|---|---|---|
| `tr_fan` | `heli` | fixed, at the fan centre |
| `tr_gearbox` | `tr_fan` | fixed |
| `tr_servo_body` | `tr_fan` | fixed |
| `tr_servo_rod` | `tr_fan` | origin at the rod end; translate X by 0.02 m x `sim.act_tail` (-1..1) |
| `tr_hub` | `tr_fan` | rotation X = -Phi |
| `tr_blade{k}_azimuth` | `tr_hub` | fixed (10 blades, unevenly spaced), blade along local +y |
| `tr_blade{k}` | `tr_blade{k}_azimuth` | rotation Y (blade axis) = `sim.tr_deg` |

Airframe:

| Node | Parent | Joint |
|---|---|---|
| `fuselage` | `heli` | static parts (`cabin_skin`, `cabin_lining`, `cabin_glass`, `cabin_glass_inner`, `cabin_edges`, `cowling`, `tail_boom`, `fin`, `fin_shroud`, `stabiliser`, `engine_{left,right}_{intake,exhaust}`, ...) |
| `door_front_{left,right}` | `heli` | origin on the hinge line (front edge); local X out of the cabin, Z aft, Y = hinge axis (up on the right, down on the left); rotation Y > 0 opens the door |
| `door_slide_{left,right}` | `heli` | origin at the forward upper rail; translate local +Z (aft) to open |
| `door_*_{panel,lining,glass,glass_inner,edges}` | the door | door skin, inner lining, window (outer and inner face), window and door edges |
| `skid_{left,right}` | `heli` | translate Y by the skid compression (up to 0.14 m where the skid touches the ground) and pitch about X so both contact points follow it |
| `skid_crosstube_{front,rear}_{left,right}` | `heli` | origin at the belly attachment; scale Y to follow the skid |
| `light_nav_{left,right,tail}`, `light_beacon_{top,bottom}`, `light_strobe_{left,right}` | `heli` | lamp position; child `*_bulb` (red left, green right, white tail; red beacons; white strobes) |
| `light_landing` | `heli` | landing light; beam along local +Z; child `light_landing_lens` |
| `cabin_interior`, `pilot` | `heli` | floor, rear benches, pilot figure in the right seat (an image generator hides `pilot` in the cockpit view) |

Cockpit controls (`cockpit` under `heli`; seats `left` = copilot, `right` = pilot):

| Node | Joint |
|---|---|
| `ck_cyclic_{left,right}` | pivot at the stick base: rotation X = -11 deg x `fcs.pilot_lon`, rotation Z = -11 deg x `fcs.pilot_lat` (forward and right positive, -1..1) |
| `ck_collective_{left,right}` | pivot at the lever's aft end, lever along -z: rotation X = 6 deg + 17 deg x `fcs.pilot_coll` (0..1) |
| `ck_pedal_{seat}_{l,r}` | pivot 0.17 m below the pad: rotation X = -s x `fcs.pilot_ped` x atan(0.06/0.17), s = -1 for the left pedal, +1 for the right (right pedal positive) |

## Cockpit

An H135-class cockpit without branding, built by `cockpit.js` from `COCKPIT` in
`visual_config.js` (every size below is there). Static parts are merged into one mesh per
material, so the node count stays low; every material has a name (`ck_*`).

| Node | Parent | Content |
|---|---|---|
| `ck_panel` | `cockpit` | instrument panel frame: origin at the panel centre, body (2.10, -0.22, 0), tilted 18 deg top forward; local x right, y up the face, z toward the crew. `ck_panel_body` (shaped to the cabin, 0.07 m deep, centre stack down to the console), `ck_bezels` (three display bezels, the alerting display's, the standby's and the lamp housing), `ck_softkeys` (five keys under each display, four under the alerting display), `ck_panel_knobs`, the engine control strip `ck_eng_control` (printed legends) with `ck_panel_switches`, `_switch_bats`, `_switch_guards` (two guarded toggles) and the two rotary engine control switches below |
| `ck_eng_switch_{1,2}` | `ck_panel` | rotary engine control switch, engine 1 left, engine 2 right: origin at the knob's centre on the face, children `_knob` and `_pointer`; rotation Z (the face normal) = +60 deg OFF, 0 IDLE, -60 deg FLY (the printed OFF left, IDLE up, FLT right), from `status.engines[i].switch` (the image generator: the engine component's Data 4, docs/icd/cigi-ig.md) |
| `SCREEN_PFD`, `SCREEN_ND`, `SCREEN_ENG`, `SCREEN_CAS`, `SCREEN_STBY` | `ck_panel` | live display surfaces, below |
| `ck_lamp_master_{warning,caution}` | `ck_panel` | lit lenses above the pilot's PFD, unlit material; texture white with the legend, base colour = the lamp state: warning off `#3a0806`, on `#ff2a1a` flashing 420 ms in 700 ms; caution off `#3a2804`, on `#ffb020` (`status.annunc.master_warning`, `master_caution`; the IG has them from the Pilot aids component, flags bits 5 and 6, [cigi-ig.md](../icd/cigi-ig.md)) |
| `ck_glareshield`, `ck_compass` | `cockpit` | glareshield over the panel with a rolled brow; standby compass on the windscreen post |
| `ck_console`, `ck_console_face`, `ck_console_knobs`, `ck_console_keys` | `cockpit` | centre console between the seats: radio control panel (two frequency windows, two dual knobs), FMS control and display unit (screen, line select keys, 6 x 4 key grid), audio panel (five volume knobs, four transmit keys); legends printed on the face |
| `ck_overhead`, `ck_overhead_face`, `ck_overhead_switches`, `_switch_bats`, `ck_overhead_cb`, `ck_overhead_cb_collars` | `cockpit` | overhead console under the roof: three rows of five toggle switches (electrical, fuel / anti-ice, external lights) and six rows of eight circuit breakers, legends printed |
| `ck_seat_{left,right}` | `cockpit` | seat frame at the seat reference point, body (1.30, -0.58, -+0.38): `_cushions` (pan, back, headrest, bolsters), `_shell`, `_frame` (headrest posts, floor rails), `_harness` (five-point, lying on the empty seat), `_buckle` |

The panel, glareshield, consoles and seat cushions are matte dark grey (roughness about 0.8)
with a seeded grain: a colour map (brightness 0.84..1) and a matching normal map, one tile across
each part, so texture coordinates stay within 0..1 for renderers that clamp them. A renderer
without normal maps (the Unreal IG's reader) still gets the variation from the colour map. Bezels, keys and knobs are plain materials.

### Screens

Each screen is its own node and its own material of the same name, a flat rectangle (two
triangles) with its origin at the centre and its face along local +z. Texture coordinates span
0..1: (0, 0) is the top-left of the picture, (1, 1) the bottom-right (the glTF image convention),
so a live texture goes on as it is. The materials are unlit (`KHR_materials_unlit`); the file
carries the pictures drawn with no data. The canvas sizes are `DISPLAYS.PX`.

| Node | Page (`display.html?d=`) | Size w x h (m) | Pixels | Centre, model frame (m) |
|---|---|---|---|---|
| `SCREEN_ND` | `nd` | 0.20 x 0.15 | 512 x 384 | (-0.360, -0.215, -2.084) |
| `SCREEN_ENG` | `eng` | 0.20 x 0.15 | 512 x 384 | (0.000, -0.215, -2.084) |
| `SCREEN_PFD` | `pfd` | 0.20 x 0.15 | 640 x 480 | (0.360, -0.215, -2.084) |
| `SCREEN_CAS` | `cas` | 0.13 x 0.0975 | 512 x 384 | (0.000, -0.410, -2.020) |
| `SCREEN_STBY` | `pfd` (standby) | 0.066 x 0.0495 | 640 x 480 | (0.180, -0.236, -2.077) |

All five face (0, 0.309, 0.951) in the model frame (aft, 18 deg up). The pages are served by the
simulator for renderers that show web pages (`docs/icd/ground-station-protocol.md`, Display page);
the ground station draws the same code into canvas textures.

### Eye point and glass

The pilot's design eye is `AIRCRAFT.EYE` = (1.42, 0.18, 0.38) in the ground station's aircraft
frame (x forward, y up, z right), that is body (1.42, 0.38, -0.18) (x forward, y right, z down)
and model (0.38, 0.18, -1.42): 0.76 m above the seat pan, 0.77 m from the displays. Looking level, the windscreen centre post is
to the left and the glareshield edge 15 deg down; the display centres are 31 deg down, so a
cockpit view cannot show all of them and much of the outside at once. The ground station's
cockpit camera rests straight ahead and 12 deg down with a 64 deg vertical field of view
(`CAMERA.COCKPIT.BASE_YAW`, `BASE_PITCH`, `CAMERA.FOV.COCKPIT`): the horizon in the upper third
of the view, the PFD and the engine display whole, the rest of the panel in part. P (or D-pad
left) eases to a glance at the panel, 15 deg left and 24 deg down at the same field of view
(`CAMERA.COCKPIT.GLANCE`), with all five displays in view, and back.
The simulator sends the same point, the resting look and the glance to the image generator
(`IG_EYE_*`, `IG_VIEW_*`, `IG_FOV_DEFAULT_DEG`, `IG_GLANCE_*` in `sim/ig_params.h`, CIGI View
Control and Glance component, `docs/icd/cigi-ig.md`); `tools/check_rules.py --check` fails when
they differ.

The windscreen, roof, chin and door windows have an outer face (`cabin_glass`, `door_*_glass`,
4 mm outside the skin) and an inner face 8 mm inside it (`*_glass_inner`, facing the cabin),
each cut to the window areas. `cabin_edges` and `door_*_edges` close every window and door
opening from the skin to the lining (dark seal colour) with a 14 mm trim on the lining.

## Not in the file

Renderer-only parts are left out: the rotor and fenestron motion-blur discs, the light glow
sprites and the beacon's dynamic light. An image generator draws rotor blur, light flashes
(beacons about 1.1 Hz, strobes a double flash every 1.3 s; `LIGHTS` in `visual_config.js`) and the landing-light beam itself. Paint is plain
metallic-roughness (`EXPORT.PHYSICAL_PAINT` in `visual_config.js` adds clear coat). Windows and
door cut-outs are texture alpha (glass blended, skin and lining alpha-masked); the cabin lining
faces inward. The cockpit's printed legends are textures, not geometry.
