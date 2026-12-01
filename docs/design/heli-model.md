# Helicopter 3D model and glTF export

The ground station draws the simulated aircraft, a light twin of the H135 / EC135 class, from
procedural code: `groundstation/js/heli_model.js` (airframe, rotor head, fenestron, skids, doors,
lights, cabin) and `groundstation/js/cockpit.js` (panel, displays, flight controls). Dimensions,
colours and limits are in `groundstation/js/visual_config.js`; the geometry follows `sim/heli.c`.
The same code writes the model as binary glTF for other image generators:

```
python tools/export_heli_glb.py            # writes assets/models/azos_heli.glb
python tools/export_heli_glb.py --list     # also prints every named node, its parent and position
```

The script serves `groundstation/`, opens `groundstation/tools/export_heli.html` in headless Chrome
(`--chrome PATH` or the `CHROME` variable if it is not in the usual place), checks the file and the
node names below, and writes it. Regenerate it after any change to the model code or its constants.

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
| `fuselage` | `heli` | static parts (`cabin_skin`, `cabin_lining`, `cabin_glass`, `cowling`, `tail_boom`, `fin`, `fin_shroud`, `stabiliser`, `engine_{left,right}_{intake,exhaust}`, ...) |
| `door_front_{left,right}` | `heli` | origin on the hinge line (front edge); local X out of the cabin, Z aft, Y = hinge axis (up on the right, down on the left); rotation Y > 0 opens the door |
| `door_slide_{left,right}` | `heli` | origin at the forward upper rail; translate local +Z (aft) to open |
| `door_*_{panel,lining,glass}` | the door | door skin, inner lining, window |
| `skid_{left,right}` | `heli` | translate Y by the skid compression (up to 0.14 m where the skid touches the ground) and pitch about X so both contact points follow it |
| `skid_crosstube_{front,rear}_{left,right}` | `heli` | origin at the belly attachment; scale Y to follow the skid |
| `light_nav_{left,right,tail}`, `light_beacon_{top,bottom}`, `light_strobe_{left,right}` | `heli` | lamp position; child `*_bulb` (red left, green right, white tail; red beacons; white strobes) |
| `light_landing` | `heli` | landing light; beam along local +Z; child `light_landing_lens` |
| `cabin_interior`, `pilot` | `heli` | floor, rear benches, pilot figure in the right seat |

Cockpit (`cockpit` under `heli`; seats `left` = copilot, `right` = pilot):

| Node | Joint |
|---|---|
| `ck_cyclic_{left,right}` | pivot at the stick base: rotation X = -11 deg x `fcs.pilot_lon`, rotation Z = -11 deg x `fcs.pilot_lat` (forward and right positive, -1..1) |
| `ck_collective_{left,right}` | pivot at the lever's aft end, lever along -z: rotation X = 6 deg + 17 deg x `fcs.pilot_coll` (0..1) |
| `ck_pedal_{seat}_{l,r}` | pivot 0.17 m below the pad: rotation X = -s x `fcs.pilot_ped` x atan(0.06/0.17), s = -1 for the left pedal, +1 for the right (right pedal positive) |
| `ck_panel`, `ck_display_{nd,engine,pfd}`, `ck_lamp_master_{warning,caution}` | instrument panel; the displays are textures drawn with no data (an image generator draws its own) |

## Not in the file

Renderer-only parts are left out: the rotor and fenestron motion-blur discs, the light glow
sprites and the beacon's dynamic light. An image generator draws rotor blur, light flashes
(beacons about 1.1 Hz, strobes a double flash every 1.3 s; `LIGHTS` in `visual_config.js`) and the landing-light beam itself. Paint is plain
metallic-roughness (`EXPORT.PHYSICAL_PAINT` in `visual_config.js` adds clear coat). Windows and
door cut-outs are texture alpha (glass blended, skin and lining alpha-masked); the cabin lining
faces inward.
