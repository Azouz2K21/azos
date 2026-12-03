# Obstacle avoidance of the flight management

This note explains how the flight computers plan a path round the obstacles placed on the
MISSION map, how they fly it, and why the numbers are what they are. The requirements are
HLR-FCS-140 to HLR-FCS-149 in [SRS-HLR.md](../do178c/SRS-HLR.md); the code is
`apps/fcs/src/fcs_obst.c` (geometry), `apps/fcs/src/fcs_plan.c` (planner) and
`apps/fcs/src/fcs_fms_path.c` (the obstacle list, the path flown, the holds, the proximity
monitor); every constant is in `params/fcs_plan.ini` ([parameters.md](parameters.md)).

## 1 What the planner does

The crew places obstacles on the map: boxes (a wall is a thin box) and vertical cylinders, each
standing on the ground up to a top altitude. A "channel" is two walls side by side. The planner
turns the route (the crew's waypoints, ending at the destination) into a **path**: the same
waypoints in the same order with avoidance points added so that no leg comes closer to an
obstacle than the safety margin. For each leg it chooses between

- going **round** the obstacles, through any gap that is wide enough (a channel), and
- **climbing over** them when that is shorter, up to a ceiling,

and it gives the landing point an approach that is clear of obstacles: a straight final, or a
steep approach (hover high above the point, then a vertical descent) when no straight final
fits, for example in a courtyard. Without an obstacle in the way the path is the route.

The planner never flies **under** anything: an obstacle's bottom altitude (a bridge, an overhang,
a tunnel roof) is ignored and the obstacle counts as solid down to the ground.

## 2 Margin and inflated obstacles

| Parameter | Value | Why |
|---|---|---|
| `PLN_MARGIN` | 25 m | Main rotor radius 5.1 m (10.2 m rotor, H135 class) + 5 m GNSS error (95 %) + 10 m path-tracking error in turbulence and wind + 5 m kept free |
| `PLN_V_CLR` | 15 m | The FMS's own floor above the ground (`FMS_FLOOR_HGT`): altitude-hold error, skids below the reference point |
| `PLN_ALT_MAX` | 300 m | Highest climb over obstacles above the route origin (about 1000 ft): a taller obstacle is flown round |

Each obstacle becomes a convex **octagon** (`fcs_obst_inflate`):

- a box of half length *a* and half width *b* gets the vertices (±(*a*+M), ±(*b*+kM)) and
  (±(*a*+kM), ±(*b*+M)) in its own axes, with k = tan 22.5° = √2 − 1: the box widened by M with
  its corners cut by a 45° side tangent to the margin circle of each corner;
- a cylinder of radius *r* gets the regular octagon of vertex radius (*r*+M)/cos 22.5°,
  circumscribed to its widened circle.

Both octagons contain the obstacle widened by M on every side, so a path outside the octagon
keeps at least the margin (at most 8 % more area than the exact rounded shape). The top is raised
by `PLN_V_CLR`; "raised top" below means top + 15 m.

A **channel** of two walls is flown through when the gap between the walls is wider than twice
the margin (50 m): the octagons then leave a corridor between them. The search nodes sit
`PLN_NODE_OFS` (2 m) outside the octagon vertices, so a corridor a little wider than 2 m is used.

The geometry tests count their work in **operations**: one bounding-circle test (an obstacle far
from a segment costs one), one polygon edge.

| Test | Function | Method |
|---|---|---|
| point inside | `fcs_obst_inside` | inside every edge by more than `PLN_TOUCH` (5 cm) |
| segment crosses | `fcs_obst_seg_hits`, `fcs_obst_clip` | Cyrus-Beck clipping; the part inside longer than `PLN_TOUCH` (a segment along an edge only touches) |
| triangle overlaps | `fcs_obst_tri_hits` | an edge crosses, or the octagon's centre is inside the triangle |
| distance | `fcs_obst_dist` | 0 inside, else the nearest edge |

## 3 Search

**Which obstacles matter on a leg.** The planner keeps a lower bound of the aircraft's altitude:
at the start (the present altitude, or the ground at the departure), and along the route the
smaller of the leg level, the start altitude plus a climb at `PLN_CLIMB_K` (75 %) of the FMS
climb rate over the leg's path length, and the FMS's descent ceilings toward later waypoints
computed over straight distances (shorter than the path, so lower). An obstacle whose raised top
is below that bound is under the whole leg and ignored.

**Round: a visibility graph searched with A\*.** The nodes are the leg's start and end and the
octagon vertices moved 2 m outward; an edge joins two nodes that see each other (the segment
crosses no octagon). A\* with the straight-line distance to the end as heuristic gives the
shortest path. To keep the graph small, obstacles enter the search only when needed
(*iterative inclusion*): first those the straight leg crosses; when the path found crosses
another obstacle, that one is added and the search runs again. The shortest path round a subset
of the obstacles that crosses none of the others is the shortest path round all of them, so
the result is the same as with every obstacle, usually with a handful of them.

**Over: a climb.** A second search is run at a higher altitude: the highest raised top of the
obstacles the straight leg crosses that are not above `PLN_ALT_MAX` (or the leg level when
higher). Obstacles above that altitude are flown round, the others are flown over, and the climb
is checked: at each point where the path enters an obstacle it flies over, the altitude bound
(start altitude + climb gradient × path length) must reach that obstacle's raised top. The point
where the path leaves the last obstacle it flies over is added with `PLN_F_HOLD`: the FMS does
not start a descent toward later points before it.

**Choice.** The cheaper path wins: its length, plus `PLN_CLIMB_W` (2 m) per metre climbed above
the leg level (the climb and the descent). A climb is chosen when the way round is longer than
twice the height to climb.

**Turns.** Every avoidance point starts as fly-by. It becomes fly-over when the triangle formed by
the point and the points half the shorter leg back along the leg in and on along the leg out
(`FMS_TURN_LEAD_FRAC`, where every fly-by turn of the FMS lies) overlaps an obstacle that matters
on either leg. The crew's fly-by waypoints get the same check. A fly-over turn overshoots on the
outside of the turn, away from the obstacle it goes round.

## 4 The path

The path (`fcs_plan_t.path`, at most `PLN_PATH_MAX` = 48 points) starts with the present position
or the departure (`PLN_F_START`), then holds every route waypoint unchanged and the avoidance
points, each with its altitude, speed, type, flags and the route waypoint it leads to.

| Flag | Meaning |
|---|---|
| `PLN_F_AVOID` | point added round an obstacle (or the end of a climb) |
| `PLN_F_CLIMB` | at the raised altitude of a climb |
| `PLN_F_HOLD` | end of a climb: no descent before it |
| `PLN_F_SLOW` | `PLN_SLOW_D` (600 m) before the first avoidance point of a long leg: the speed falls there |
| `PLN_F_FINAL` | start of a straight final chosen by the planner |
| `PLN_F_STEEP` | hover above the landing point, then a vertical descent |

Legs to avoidance points are flown at `PLN_AVOID_SPD` (20 m/s) at most: above the 15 m/s change
to forward flight, so that the L1 guidance flies them, and slow enough for a 45° corner. The
slow-down point lets the aircraft decelerate from the route speed (40 to 20 m/s at 1.5 m/s² takes
400 m, 600 m with the speed loop's lag).

## 5 Landing point

1. **Descent column.** The landing point must be outside every octagon, whatever the obstacle's
   height: the column of radius 25 m round it is clear down to the ground. Otherwise the plan is
   refused.
2. **Straight leg kept** when no obstacle rises above the approach path over it: an obstacle at
   distance *d* from the landing point matters only above the landing altitude +
   `fcs_fms_app_height(d)` (15 m hover height + 7° glide path).
3. **Straight final of 500 m** (`PLN_FINAL_LEN`, the shortest final of a route) clear of
   obstacles above the approach path. The directions tried are: along the last leg; into the
   wind when stronger than 3 m/s; then the last leg's direction turned by +30°, −30°, +60°, −60°
   ... 180° (`PLN_FINAL_DIRS`, `PLN_FINAL_STEP`). The first whose final approach point is outside
   every octagon, whose final is clear and to which a path exists is used; the final approach
   point gets `PLN_F_FINAL`.
4. **Steep approach** when no final is clear: the aircraft flies to a hover point above the
   landing point at the highest raised top of the obstacles within `PLN_LAND_RING` (100 m), at
   least `PLN_STEEP_HGT` (30 m) above the point, then descends vertically in the clear column.
   Above 300 m the plan is refused.

## 6 Work and memory

The planner is a job (`fcs_plan_start`, then `fcs_plan_step` once per FMS step). Every unit of
work (one obstacle test, one node scan, one candidate of an expansion, one segment check) moves
a state machine on; the step runs units while the operations of the step plus `PLN_UNIT_OPS`
(516, the most one unit does) stay within the budget `PLN_OPS_STEP` (3000), so a step never does
more than the budget. The whole state is in `fcs_plan_t` (about 7 KB); nothing is allocated and
nothing is recursive. The job gives the same path at any budget (unit test "bounded work per
step").

| Quantity | Bound |
|---|---|
| obstacles | 32 (`PLN_OBST_MAX`, sets are 32-bit words) |
| search nodes | 258 (`PLN_NODES` = 32 × 8 + 2) |
| one unit | ≤ 516 operations |
| one step | ≤ 3000 operations; 6 to 10 ns each on the host: about 20 to 30 µs of the 300 µs FMS budget |
| one plan | ≤ 6 000 000 operations (`PLN_OPS_MAX`), then refused |

Measured on the host: 32 towers crossed by three legs, 26 000 operations in 11 FMS steps
(0.3 s). A* over a visibility graph costs at most nodes² candidate tests per search, each up to
32 × 9 operations; the iterative inclusion keeps the node count to the obstacles that are in the
way.

## 7 Limits

- The planner of this note knows the uplinked list. Obstacles the forward cameras find are added
  by the vision computer's reports since pull request #91 ([sensed-obstacles.md](sensed-obstacles.md));
  without the vision computer, or at night, only the uplinked obstacles are known.
- Two altitudes per leg: the leg's own, and one climb over the obstacles the straight leg crosses.
  A path that would need a different climb altitude, or a climb and a descent in between, is not
  found; the planner goes round instead or refuses.
- Never under a bridge or a roof.
- The octagon is up to 8 % larger than the exact margin shape near corners.
- The outside of a fly-over turn (overshoot) is not part of the planned path. The go-around's
  racetrack is checked whole, its turns included, when the go-around starts and again at each
  change of the sensed obstacles (section 8); its turns are checked as 12 chord-and-tangent
  triangles per half circle (`PLN_GA_ARC_N`), which cover the arc and reach at most 5 m beyond
  it (at the 534 m radius of a 20 m/s wind): a racetrack is refused up to 5 m early, never late.
- A crosswind pushes the racetrack's turns out by up to a third of its radius (section 8, table):
  the radius is set from the wind so that the bank stays under 30 deg, not from the ground track
  the wind makes.
- At most 32 obstacles and 48 path points.
- When the FMS stops in a hover (no path, an obstacle too close), the aircraft decelerates in the
  hover mode at 1.5 m/s²: from 30 m/s it stops about 300 m on.

## 8 Flying the path

**The obstacle list.** The mission data loader sends the obstacle list with every route, under
the route's upload number, on CAN-B; it arrives up to 1.94 s after the route
([avionics-buses.md](../icd/avionics-buses.md) section 3). Each lane checks the list it reads
(count, CRC-32 with `obst_icd_crc`, then shape, position, size, heading and height with
`obst_icd_check`). A refused list is a fault (FMS OBST CRC 310, FMS OBST VALUE 311) and changes
nothing: the list in use stays. A list is used only when it carries the loaded route's number and
every other operating lane reports the same number and CRC with a valid check (else, after 1 s,
FMS OBST MISMATCH 312). The list is then inflated into the map (section 2).

**Path states.** From the route's loading the FMS is `PLANNING`: it cannot be engaged until the
route's list is in use and its path is planned. No agreed list within `PLN_OBST_WAIT_MS` (3 s)
is FMS OBST MISSING (313) and the state `FAILED`. With an empty list the path is the route
itself, flown exactly as without obstacle support; otherwise the planner job runs
`PLN_OPS_STEP` operations per FMS step (section 6) and its path becomes the path flown
(`READY`). A failed plan is `FAILED` with FMS PLAN WPT BLOCKED (314, a waypoint or the landing
column inside a margin) or FMS NO PATH (315); the caution FMS NO PATH is shown.

**Same path in every lane.** The planner is deterministic; its inputs are rounded before it runs:
the start position and altitude to `PLN_START_Q` (1 m), the wind to `PLN_WIND_Q` (1 m/s); the
climb rate is that of the engine state. The lanes exchange the path's CRC on the CCDL with
their route, path point and phase (CCDL layout 2), and the FMS disagreement monitor (HLR-FCS-213)
reports a lane flying another path.

**What the FMS flies.** The path replaces the route in the FMS: legs, turns, speeds, the
vertical path and the approach are computed over the path points as they were over the
waypoints. Two additions:

- a point flagged `PLN_F_HOLD` (the end of a climb over obstacles) stops the descent ceilings and
  the top of descent: no descent toward later points before the obstacles flown over are passed;
- on the vertical descent of a steep approach the sink rate is limited to `PLN_STEEP_VS`
  (1.5 m/s, 300 ft/min) instead of 4 m/s: at no airspeed the vortex-ring risk grows from about a
  third of the hover induced velocity (about 4 m/s here).

**New plans.**

| Event | Plan from | Meanwhile |
|---|---|---|
| Route uploaded on the ground | the departure, waypoint 0 | FMS not available |
| Route uploaded in flight | during a mission the lead-in point, else the present position; waypoint 0 | the path flown is kept |
| New list for the loaded route during a mission | the lead-in point, the active waypoint | the path flown is kept |
| One engine becomes inoperative en route (climb rate 1 m/s) | the lead-in point, the active waypoint | the path flown is kept |
| The path flown crosses a sensed obstacle ([sensed-obstacles.md](sensed-obstacles.md) section 6) | the lead-in point, the active waypoint | the path flown is kept (a hover inside the stopping distance) |
| First engagement more than `PLN_JOIN_D` (10 m) from the path's start | the present position, waypoint 0 | hover |
| Engagement after the crew ended a hold of the FMS | the present position, the active waypoint | hover |

A new plan that fails in flight stops the FMS in a hover (no-path hold).

**The lead-in point.** A plan made while the aircraft flies on starts at the lead-in point, not
where the aircraft is: the point it reaches in `PLN_LEAD_S` (2.5 s) straight ahead at its ground
velocity (rounded to `PLN_VEL_Q`, 1 m/s, then to 1 m). The path flown goes to it first, as a
fly-by point at the speed of the next point, then turns onto the plan's first leg with a planned
fly-by turn. The aircraft cannot leave its track at once: rolling to the planning bank
(`FMS_PHI_TURN`, 20 deg, at `FMS_PHI_RATE`, 10 deg/s) takes 2 s, and the attitude loop follows
about 0.35 s behind. A first leg at 20 to 30 deg to the track, started where the aircraft is, was
flown up to 20 m off, on the side the aircraft turns from, beyond the 10 m tracking allowance of
the margin; that is how the aircraft came within 15 m of a sensed block and stopped in the
proximity hover in 8 to 9 of 27 placements of it (tools/obstacle_sweep.py). While still flying
to a lead-in point, a new plan starts from the same point. It is not used, and the plan starts
where the aircraft is, out of forward flight, when it is inside a margin or the way there crosses
one, or when it is not nearer than the waypoint the plan goes to; it is left out of the path
flown when, by the time the plan is done, the aircraft has passed it or slowed out of forward
flight. The plans made with a hover held (the engagements above) start where the aircraft is:
from a hover it turns onto the first leg before it moves. So does a route uploaded in flight
outside a mission, which the engagement plans again anyway from more than 10 m off. The
go-around is not a plan: it flies a racetrack fixed when it starts (below).

**Holds.** The FMS's own hold engages the hover mode (the aircraft decelerates and holds where it
stops), keeps the altitude where the hold began, and gives no lateral command. Three kinds, the
more severe kept: planning (ends with the new path), no path, and proximity (both kept until the
crew takes the FMS off; engaging it again plans again from the present position).

**Proximity monitor.** In flight with navigation valid, an obstacle is too close when the
aircraft is less than `PLN_PROX_D` (15 m) from it horizontally (inside the octagon by more than
the margin less 15 m) and below its top plus `PLN_PROX_V` (10 m). 15 m is the margin less its
10 m path-tracking allowance: closer, the tracking error has used up its share. While an
obstacle is too close: the caution OBSTACLE, the fault FMS OBST PROXIMITY (316, detail the
obstacle), and a shaker cue rising from `PLN_PROX_CUE` (half) at 15 m to full at the obstacle
(source `HAL_CUE_SRC_OBST`). When it starts with the FMS engaged in a mission, the FMS stops in a
proximity hold. The telemetry gives the obstacle as its index in the uploaded list plus 1.

**Go-around (HLR-FCS-340 to 344).** A go-around flies a racetrack fixed when it starts:

1. A climb-out straight ahead on the final track for the climb to 20 m below the missed-approach
   altitude at `PLN_CLIMB_K` (75 %) of the climb rate over `FMS_MA_SPD` (a gradient of 0.1; one
   engine inoperative, of its rate), at least 75 m and at most `PLN_GA_LEN` (1500 m).
2. A half circle to one side, of radius r: the larger of the turn at 35 m/s and 20 deg of bank
   (343 m) and the turn at 35 m/s plus the wind (rounded to `PLN_WIND_Q`) and 30 deg (534 m in
   20 m/s), so that the ground speed downwind still turns within 30 deg.
3. An outbound leg parallel to the final, 2r beside it, to abeam the re-entry fix.
4. A second half circle onto the final at the fix (3 km before the landing point), then the
   final from the fix as on the first approach.

The turns are flown on the L1 point of their circle (as a leg), at `FMS_FIX_SPD` and at the
missed-approach altitude (or the go-around's, below), and their start is held in WGS-84, so a
change of frame does not move them. The status gives the distance to go round the racetrack and
the cross-track error and course on its circle.

Each racetrack is checked whole against the uploaded and the sensed obstacles with the planner's
margins (`PLN_MARGIN` beside, `PLN_V_CLR` above): the climb-out against those above the
aircraft, the turns, the outbound leg and the second turn against those above the climb-out's
end, and the final from the fix against those above the approach path. They are tried in a fixed
order: right with the fix 3 km out, left 3 km, right with the fix `PLN_GA_FIX_NEAR` (2 km) out,
left 2 km; the first clear is flown, and any but the first gives the advisory FMS GA OTHER SIDE
(fault 381). A route may later name a preferred side: the FMS keeps it in `ga_pref` (now always
the right), which swaps the sides of the order.

- **Climb-out blocked:** no racetrack helps. The FMS hovers, climbing to the missed-approach
  altitude, with the fault FMS GA BLOCKED (317) and the caution FMS NO PATH.
- **No racetrack clear:** straight ahead. The FMS climbs out and hovers at its end, climbing to
  the highest of the missed-approach altitude, the go-around terrain minimum and the tops (with
  `PLN_V_CLR`) of the obstacles that blocked the racetracks, at most `PLN_ALT_MAX` (300 m) above
  the origin; caution FMS GA STRAIGHT (fault 380, detail the first obstacle, or 255: the terrain).
  The crew decides what next; FMS NO PATH stays for a blocked climb-out.
- **Terrain:** the flight computers hold no terrain. The landing point's minimum safe altitude in
  the route is the go-around terrain minimum (HLR-FCS-343, ICD
  [avionics-buses.md](../icd/avionics-buses.md) section 3): the highest terrain under any
  racetrack in a 20 m/s wind plus 50 m (`RPL_GA_CLR_M`), which the simulator's planner computes
  from its grids ([mission-planning.md](mission-planning.md)). A racetrack is clear only when the
  altitude at the climb-out's end is at or above it. A route without it (manual routes, mission
  files, the terrain check off) is flown with the obstacles checked only, and the status says the
  terrain was not checked (advisory FMS GA TERRAIN NOT CHECKED, fault 382; the ground station
  shows `terrain not checked` after the phase); there is no crew alert.
- **Sensed obstacles:** each change of the kept set while the racetrack is flown checks the rest
  of it again; when one is in the way the FMS hovers, climbing, with FMS GA BLOCKED. A new path
  to the same landing point (a plan for a sensed obstacle) does not restart the go-around flown.
- **The last go-around** (`FMS_GA_MAX`, 2) flies only the climb-out and hovers at its end, or on
  reaching the missed-approach altitude.

**Before and after (scenario tests, `tests/scenarios/test_obstacle_missions.c`).** The mission of
the unstable approach: east to a landing point at e = 7000 m, a 60 m jump of the satellite
position as the gates arm, the go-around from 146 m about 1030 m before the landing point. The
obstacles are 250 m high boxes 60 m by 320 m across the old reversal and the racetrack's first
turn, 351 m to either side. Before: the code of develop at 887e02f (an unchecked reversal toward
the fix at 3 km); after: the racetrack.

| Go-around | Before: lateral, to touchdown, flown | After: way, lateral, to touchdown, flown | Back on the final, from the fix (before, after) |
|---|---|---|---|
| Calm, nothing near | right by chance, 623 m, 292 s, 7126 m | right, 680 m, 294 s, 7419 m | 1421 m past it, 99 m before it |
| Obstacle in the right turn | right, through the obstacle at 6180 m east; no landing | left (FMS GA OTHER SIDE), 760 m, 296 s, 7439 m | never, 115 m before it |
| Obstacle in the left turn | right, 623 m, 292 s, 7126 m | right, 680 m, 294 s, 7419 m | 1421 m past it, 99 m before it |
| Obstacles in both turns | right, through the obstacle; no landing | straight, 63 m (the 60 m jump), hover at 268 m, FMS GA STRAIGHT | never, never (crew) |
| Crosswind 10 m/s from the north | 846 m, 301 s, 7648 m | right, 709 m, 293 s, 7596 m | 1324 m past it, 103 m before it |
| Crosswind 10 m/s from the south | 840 m, 289 s, 7650 m | right, 709 m, 280 s, 7505 m | 603 m past it, 90 m before it |
| Crosswind 20 m/s from the north | 881 m, 281 s, 7670 m | right, 1062 m, 300 s, 8698 m | 660 m past it, 123 m before it |
| Crosswind 20 m/s from the south | 785 m, 287 s, 8112 m | right, 1062 m, 295 s, 8633 m | 1280 m past it, 88 m before it |

Lateral is the greatest distance from the final; to touchdown and flown count from the go-around.
In every wind the second turn rolls out on the final 88 to 123 m before the fix (the L1 point
leads the turn's end); before, the reversal overshot the final and joined it 0.6 to 1.4 km past
the fix, nearer the landing point than the approach was planned. The racetrack in 20 m/s is
wider (534 m radius) and about 1.2 km longer. On Linux (gcc 13) the same but the 20 m/s
crosswind from the north: 1101 m, 304 s, 8817 m, back on the final 125 m before the fix.

**Telemetry.** The FMS status gives the path state (`OFF`, `PLANNING`, `READY`, `FAILED`, `HOLD`),
the last plan's failure, the obstacles in use, the obstacle too close, the active path point, the
path's point count and CRC, and one page of `PLN_TLM_PAGE` (8) points, each page shown for
`PLN_TLM_HOLD_MS` (500 ms) so that the simulator's 4 Hz status sees every page. The simulator
gathers the pages (`sim/fms_path.c`) and sends the whole path to the ground station's MISSION map
([ground-station-protocol.md](../icd/ground-station-protocol.md), `mission.fms`).

| Parameter | Value | Why |
|---|---|---|
| `PLN_START_Q` | 1 m | Rounding of the plan's start: the lanes' navigation differs by centimetres |
| `PLN_WIND_Q` | 1 m/s | Rounding of the wind used for the final approach direction |
| `PLN_LEAD_S` | 2.5 s | The roll to the planning bank (2 s) and the attitude loop's lag (0.35 s) |
| `PLN_VEL_Q` | 1 m/s | Rounding of the ground velocity giving the lead-in point |
| `PLN_OBST_WAIT_MS` | 3000 ms | The list follows the route by up to 1.94 s on CAN-B, plus margin |
| `PLN_JOIN_D` | 10 m | A first leg from farther than this off the planned start may cut a margin |
| `PLN_PROX_D` | 15 m | Margin less the path-tracking allowance |
| `PLN_PROX_V` | 10 m | Vertical clearance less 5 m of altitude-hold error over the obstacle |
| `PLN_PROX_CUE` | 0.5 | Shaker level at the proximity limit, rising to 1 at the obstacle |
| `PLN_STEEP_VS` | 1.5 m/s | Well below the vortex-ring onset of about 4 m/s in a vertical descent |
| `PLN_GA_LEN` | 1200 m | The 150 m missed-approach climb at 4 m/s and 30 m/s takes 1125 m |
| `PLN_TLM_PAGE` | 8 | Path points per telemetry frame |
| `PLN_TLM_HOLD_MS` | 500 ms | Two samples of the 4 Hz simulator status per page |
