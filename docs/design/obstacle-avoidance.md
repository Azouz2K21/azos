# Obstacle avoidance of the flight management

This note explains how the flight computers plan a path round the obstacles placed on the
MISSION map and why the numbers are what they are. The requirements are HLR-FCS-141 to
HLR-FCS-145 in [SRS-HLR.md](../do178c/SRS-HLR.md); the code is `apps/fcs/src/fcs_obst.c`
(geometry) and `apps/fcs/src/fcs_plan.c` (planner); every constant is in
`params/fcs_plan.ini` ([parameters.md](parameters.md)).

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

- Obstacles are known in advance (the uplinked list); nothing is sensed in flight.
- Two altitudes per leg: the leg's own, and one climb over the obstacles the straight leg crosses.
  A path that would need a different climb altitude, or a climb and a descent in between, is not
  found; the planner goes round instead or refuses.
- Never under a bridge or a roof.
- The octagon is up to 8 % larger than the exact margin shape near corners.
- The outside of a fly-over turn (overshoot) and the go-around climb-out are not part of the
  planned path.
- At most 32 obstacles and 48 path points.
