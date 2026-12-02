# Mission planning: terrain-safe routes, performance, fuel and terrain data

How a route is made safe against the ground before it is flown, and kept safe on board. The
navigation that lets a route be of any length is in
[long-range-navigation.md](long-range-navigation.md); the route uplink is in
[avionics-buses.md](../icd/avionics-buses.md) section 3; the commands and the status are in
[ground-station-protocol.md](../icd/ground-station-protocol.md).

## 1 Who does what

| Part | Does | Does not |
|---|---|---|
| Simulator, mission data loader (`sim/route_plan.c`, `sim/mission.c`) | Computes the minimum safe altitude of every en-route leg from its terrain grids, checks the climb-out and the descent against the terrain, trims the helicopter model for the performance and the fuel, sends the minima with the route under the route's CRC | Does not decide whether the route is flown |
| Flight computers (`apps/fcs/src/fcs_fms.c`, every lane) | Refuse a route with a leg flown or entered below the minimum it declares (`ROUTE_E_TERRAIN`, fault 260); keep the vertical path at or above the minimum of the active leg; raise the BELOW MSA caution in flight (fault 261); predict the fuel at the destination and raise DEST FUEL LOW when it is below the final reserve (fault 262) | Hold no terrain data: the minima come with the route, as they would from a ground flight-planning system. Do not refuse a route for its fuel: the fuel on board at the take-off is the crew's |
| MISSION tab (`groundstation/js/mission.js`) | Shows the plan, offers the fixes (RAISE CRUISE, STEP CLIMBS, SET SPEED, BUILD TERRAIN), uploads | Computes nothing about the terrain, the performance or the fuel itself |

The terrain the plan is made from is the terrain the simulator flies over (the same grids), so
what the plan says is what the aircraft meets.

## 2 Minimum safe altitude of a leg

**Rule.** ICAO Annex 2 (Rules of the Air), 5.1.2: except when necessary for take-off or landing,
an IFR flight is flown at a level at least 300 m (1000 ft) above the highest obstacle within 8 km
of the estimated position of the aircraft, and at least 600 m (2000 ft) over high terrain or in
mountainous areas. (14 CFR 91.177 is the same rule with 4 NM and 1000 / 2000 ft.) A mountainous
area is taken as in ICAO Doc 8168 (PANS-OPS): terrain whose elevation changes by more than 900 m
within 18.5 km.

**Computation** (`leg_msa`):

- The corridor of a leg is every point within `RPL_CORRIDOR_M` (8 km) of the leg, with the round
  of the corridor at an end that is a waypoint between two en-route legs. There is no round at
  the departure (the take-off is excepted) and none at the end of the last en-route leg (the
  approach begins there).
- The corridor is looked at on a lattice of `RPL_STEP_M` (60 m, the spacing of the route grids)
  along and across the leg (`terrain_corridor`), in pieces of at most `RPL_CHUNK_M` (9.25 km).
- A piece is mountainous when the terrain of the piece and of its two neighbours (18.5 km and
  more of corridor) spans more than `RPL_RELIEF_M` (900 m). Its requirement is its highest
  terrain plus 600 m when mountainous, plus 300 m otherwise.
- The minimum safe altitude of the leg is the highest requirement of its pieces, rounded up to
  `RPL_MSA_ROUND_M` (10 m), in metres above mean sea level.
- A leg has a minimum only when the terrain grids hold at least `RPL_COVER_MIN` (99.5 %) of the
  lattice points of its corridor. A leg without one makes the plan "not covered", and with the
  terrain check on the route is not uploaded: a minimum is never guessed.
- The first leg starts where the aircraft stands (a helipad or a runway end after a start at an
  airport, not the simulator's origin), and so does its corridor.
- The leg to the landing point is the approach: it has no en-route minimum (section 3 checks it).

**Legs below.** A leg is below its minimum when the altitude it is flown at (its end waypoint's)
or, after the first leg, the altitude it is entered at (the waypoint before) is under the
minimum. A step climb therefore has to be made on the leg before the high ground, which is what
the flight computers check too (HLR-FCS-255).

## 3 Climb-out and descent

The two stretches the rule excepts are checked against the terrain within `RPL_TERM_CORRIDOR_M`
(1 km) of the track, in steps of `RPL_PROFILE_STEP_M` (250 m):

- **Climb-out**: from `RPL_DEP_SKIP_M` (1 km) after the departure until the first leg's minimum
  (or its level) is reached, at the flight management's climb (4 m/s at its climb speed of
  50 m/s, or the leg's speed when that is lower: 8 % at 50 m/s). The
  terrain must stay under the climb by 0.8 % of the distance flown (PANS-OPS departure: obstacle
  identification surface 2.5 % under a procedure design gradient of 3.3 %), at most 150 m.
- **Descent**: from the landing point back along the route while the flight management's
  approach path (`fcs_fms_app_height`: 7 deg over the last 2 km, 4 deg before) is below the
  altitude it is joined from; the terrain must stay under the path by half the path's height
  above the landing point, at most 150 m (PANS-OPS intermediate segment), from `RPL_APP_SKIP_M`
  (300 m) before the landing point.

The plan gives the least margin of each, where, and the terrain there. A negative margin is
terrain in the way; the MISSION tab shows it in red. These two are not sent to the flight
computers.

## 4 Performance

The helicopter model is trimmed (`heli_start`) at the mass on board, in the simulator's
atmosphere at each altitude (field temperature and lapse rate, `world_atmosphere`), with the
forecast wind giving the true airspeed for the planned ground speed:

| Condition | Where |
|---|---|
| Hover out of ground effect (`RPL_HOVER_HEIGHT_M`, 30 m) | departure, landing point |
| Cruise at the leg's level and speed | every en-route leg |
| Climb at the flight management's rate (4 m/s) and climb speed (50 m/s, `FMS_V_CLIMB`) | leaving the departure, and arriving at the highest level |

Each gives the shaft power required, the power available at the engine limits the flight
computers apply with all engines operating (the transmission's take-off torque, 2 x 78 %, or the
N1 limit where the air is thin), the margin in per cent of the power available, and the fuel
flow. A plan is "performance ok" when every condition trims with at least `RPL_MARGIN_MIN` (5 %)
in hand. When a cruise does not, the plan also gives the fastest ground speed, in steps of
`RPL_SPD_STEP` (5 m/s) down to `RPL_SPD_MIN` (30 m/s), at which the cruise at the lowest and at
the highest level does (`spd_ok`).

The climb gradient planned (4 m/s over the climb speed) is shown against the 3.3 % of the
flight computers' climb-out line (section 6).

**Why a climb speed.** The power a fast cruise takes leaves little for a climb, and the least
where the air is densest. The model at 2700 kg, 15 deg C at sea level, against the 674 kW the
transmission allows:

| Ground speed | Level flight near sea level | Left for the climb | Climb |
|---|---|---|---|
| 50 m/s | 375 kW | 299 kW | 4 m/s (the FMS's limit), 8 % |
| 60 m/s | 470 kW | 204 kW | 4 m/s, 6.7 % |
| 70 m/s | 618 kW | 56 kW | 1 m/s, 1.5 % (measured) |
| 75 m/s | 715 kW | none | cannot hold the level |

The first trial of the flight from Los Angeles to San Francisco, planned at 70 m/s with the
climb at the cruise speed, climbed at 1.5 % and flew into the Santa Monica mountains 21 km
after the take-off, the BELOW MSA caution on: the plan had taken the climb's power at the top,
where it is easy. Since then the flight management climbs at 50 m/s whatever the cruise speed
(HLR-FCS-259), grants the speed above it at 0.25 m/s2 once the level is held and takes it back
when the altitude sags, and the plan checks the climb at the departure as well as at the top.
Measured (scenario "climb at the climb speed"): 841 m gained in the first 10 km (8.4 %,
take-off included), 4.0 m/s at 50 m/s.

## 5 Terrain data without the command line

`terrain build` (the MISSION tab's BUILD TERRAIN) has the simulator run
`tools/build_terrain.py --route=<origin>/<aircraft>/<waypoints> --out <terrain folder> --progress
--log <terrain folder>/build_terrain.log` in the background (`sim/terrain_job.c`): without a
window, without any of the simulator's handles, and only that process is ever stopped
(`terrain cancel`). The tool writes `PROGRESS <done> <total> <what>` lines, then `DONE <text>` or
`FAILED <reason>`, to the log; the simulator reads them every `TJ_POLL_S` (0.5 s) and reports the
job in `status.mission.terrain_job`. When the tool has finished, the grids of the origin are
loaded again and the aircraft, if on the ground, is put back on its skids on the new ground.

- **Source**: only the free AWS Terrain Tiles open data set (Mapzen terrarium tiles; no key, no
  account). Nothing else is fetched, and never by the simulator itself.
- **Cache**: the tiles and the grids are kept in the terrain folder (`azos_sitl --terrain`).
  A second build of the same route fetches nothing, and flying the route needs no network.
- **Size**: patches of 20 km at 60 m, 9 km either side of every leg (the 8 km corridor and a
  margin): 63 patches and 512 tiles, about 105 MB in all, for Los Angeles to San Francisco.
- **Interpreter**: `python` (Windows) or `python3` on the PATH, or the one `AZOS_PYTHON` names;
  `AZOS_TERRAIN_TOOL` names another tool (the tests put a stand-in there: no network in a test).

## 6 On board

- **Route check** (HLR-FCS-255, `fcs_fms_route_check`): a route with a leg flown, or entered,
  below the minimum it declares is refused with `ROUTE_E_TERRAIN` and fault 260 with the
  waypoint; the status says the leg, its altitude, the minimum and the terrain.
- **Vertical path** (HLR-FCS-256): on a leg that declares a minimum the altitude target never
  goes below the lower of the minimum and the approach path to the landing point, so an early
  descent toward a lower waypoint waits for the leg to end, and the descent for the landing is
  the one way below. Past the waypoint the target comes down the 4 deg descent gradient from
  where it was, not in a step (a step of 1800 m after the mountain of the 250 km flight had the
  aircraft "off its path" for seven minutes, with the path-limit fault).
- **Climb speed** (HLR-FCS-259): while the altitude target is more than `FMS_CLIMB_BAND` (50 m)
  above the aircraft, until it is less than `FMS_CLIMB_BAND_OFF` (15 m) above, the speed target
  is not above `FMS_V_CLIMB` (50 m/s): the climb rate commanded is then available at any cruise
  speed (section 4). The speed above it is granted at `FMS_ACCEL_CRZ` (0.25 m/s2) while the
  aircraft is within `FMS_ACCEL_UP_LO` (5 m) under its altitude target, and taken back at the
  same rate while it is more than `FMS_ACCEL_UP_HI` (15 m) under: altitude before speed. An
  aircraft asked for a cruise the power does not allow flies the fastest speed at which it holds
  its level.
- **Descent speed** (HLR-FCS-259): in DESCENT and APPROACH the speed target is not above
  `FMS_V_DESC` (50 m/s): the 4 deg descent path then takes 3.5 m/s of the 4 m/s the flight
  management descends at. At 65 m/s it takes 4.5 m/s and the aircraft falls behind the path.
- **Monitor** (HLR-FCS-257): in a mission, airborne, whoever flies, an altitude more than
  `FMS_MSA_TOL` (30 m: the altitude-keeping error of the flight management plus the altimetry
  error of the model) under the minimum that applies for `FMS_MSA_MS` (3 s) raises the BELOW MSA
  caution with its voice alert. The minimum that applies is the lowest of the leg's minimum; the
  climb-out line (the altitude at which the mission started plus `FMS_MSA_CLIMB_GRAD`, 3.3 %, of
  the distance from where it started, wherever the aircraft stood); and the approach path. A
  lane that took a mission under way from the other lanes has no start of its own and takes the
  line from the route's reference point and elevation.

## 7 MISSION tab

After START AT the departure the tab sends the route being entered to the simulator
(`route clear`, `route addgeo ...`, `route plan <number>`) whenever it changes, and shows the
plan that comes back with that number. It does not ask for a plan while a mission is being
flown (a plan pauses the simulation for up to a second): the route in flight was planned at its
upload, and a plan entered meanwhile is checked when the aircraft has landed, or at UPLOAD:

- **TERRAIN (red)**: the leg farthest below its minimum, its altitude, the minimum, the terrain
  that sets it (height, place, clearance, mountainous or not); the leg is drawn in red on the
  map with the terrain marked. Two fixes: **RAISE CRUISE** sets the cruise to the highest
  minimum of the route; **STEP CLIMBS** adds waypoints so that no leg is longer than 40 km (as
  far as the 14 waypoints go), has that route planned, and gives each waypoint the higher of its
  leg's minimum and the next leg's, raising the level before a climb until the climb fits in its
  leg (80 % of it at the planned gradient).
- **TERRAIN: not checked (amber)**: the grids do not hold a corridor. **BUILD TERRAIN** makes
  them (section 5) and the route is planned again when they are there.
- **Terrain (green)**: every leg at or above its minimum, with the margins of the climb-out and
  the descent.
- **Performance**: the margins of section 4; in red with **SET SPEED** when the power does not
  allow the plan.
- **TERRAIN CHECK ON/OFF**: on (the default), UPLOAD sends `route terrain on` and the minima go
  up with the route. Off is for low flights between obstacles: no minima, nothing checked.

In flight the Mission card shows the active leg's minimum, the one that applies now, and BELOW.

## 8 Fuel

**Reserve rule.** 14 CFR 91.167(a)(3): an IFR flight in a helicopter carries the fuel to fly to
the first airport of intended landing and after that for 30 minutes at normal cruising speed
(ICAO Annex 6 Part III has the same 30 minutes for IFR). The routes of the flight management
are flown at IFR minimum levels (section 2), so the IFR reserve is the one used:
`FMS_FUEL_RESERVE_S`, 1800 s, one parameter for the planner and the flight computers. (A VFR
flight in a rotorcraft needs 20 minutes, 14 CFR 91.151(b); no alternate is planned.)

**Before the flight** (`sim/route_plan.c fuel()`, in the plan of section 7):

| Part | Computed as |
|---|---|
| Take-off | `RPL_FUEL_TO_S` (3 min) at the fuel flow of the hover at the departure |
| Route | every en-route leg: its length over its ground speed, at the fuel flow of its cruise trimmed at its level and at the airspeed the forecast wind makes of the ground speed (the simulator's mean wind aloft). Where it climbs: the climb at the flight management's 4 m/s and climb speed (50 m/s), for the time it takes and at the fuel flow trimmed halfway up, and the rest of the leg at the cruise's. A descent (to a lower level, and down the approach path before the landing leg) is taken at the descent speed (50 m/s) down the 4 deg path, at the cruise's fuel flow (more than it burns) |
| Approach and landing | the leg to the landing point at the last cruise's fuel flow, and `RPL_FUEL_LAND_S` (2 min) at the fuel flow of the hover at the destination |
| Final reserve | 30 minutes at the fuel flow of the last cruise |

The fuel on board is the simulator's tanks (`drivetrain_fuel`) less the unusable fuel
(`FCS_DRV_UNUSABLE_KG`, 3 kg). The plan gives each part, the sum, the fuel on board, the margin
(negative: short), the fuel at the landing and the flight time; the MISSION tab shows them in
green, or in red with the shortfall. A short plan is a warning: the route can still be uploaded.

**In flight** (HLR-FCS-258, `fcs_fms.c fuel_monitor()`): in cruise, descent and approach the
flight management predicts the usable fuel at the destination as the fuel on board less the
present fuel flow of both engines (filtered, 10 s) over its time estimate to touchdown, and
takes the final reserve as 30 minutes of the cruise's fuel flow (the present one in the cruise,
kept in the descent and the approach, whose own fuel flows are not a cruise's). Below the reserve for
`FMS_FUEL_MS` (30 s) every lane raises the DEST FUEL LOW caution with its voice alert; it clears
`FMS_FUEL_HYST` (5 kg) above. In the climb, and in the acceleration to the cruise speed after
it, the last prediction stands: the fuel flow of a climb, or the time to go at a speed still
rising, over the whole distance would understate the range. The mission goes on: what to do is the
crew's decision.

**Los Angeles to San Francisco** (542 km, 2700 kg, 15 deg C, calm, 557 kg usable on board), from
the plan:

| Cruise | Fuel flow | Route | Needed with the reserve | Margin | Landing with |
|---|---|---|---|---|---|
| 338 m, 75 m/s (as first entered) | 292 kg/h | 584 kg | 758 kg | 202 kg short | empty 50 km short |
| 3218 m, 65 m/s (the minimum safe altitude, the speed the power allows) | 194 kg/h | 460 kg | 584 kg | 27 kg short | 70 kg (22 min) |
| 4000 m, 70 m/s | 183 kg/h | 411 kg | 529 kg | 28 kg spare | 120 kg (39 min) |

The air is thinner higher up, and at these speeds most of the power goes into drag: the
kilometre costs less fuel at 4000 m than at 3200 m, and far less than at low level.

## 9 Test equipment requirements

| Id | Requirement | Test |
|---|---|---|
| TE-PLAN-001 | The corridor of a leg gives the highest and lowest ground within the half width, with the rounds of the ends on request, and how many of its points the grids hold | `test_route_plan.c` corridor |
| TE-PLAN-002 | The minimum safe altitude of an en-route leg is the highest terrain of its corridor plus 300 m, or 600 m where the relief exceeds 900 m, rounded up to 10 m; none for the landing leg or a corridor the grids do not hold | plan: minimum safe altitudes |
| TE-PLAN-003 | A leg flown or entered below its minimum is reported with the shortfall; the first leg starts where the aircraft stands | plan: minimum safe altitudes; first leg |
| TE-PLAN-004 | The climb-out and the descent are checked against the terrain within 1 km, with the least margin and its place | plan: climb-out and descent |
| TE-PLAN-005 | Hover, cruise and climb are trimmed on the helicopter model at the mass on board and the atmosphere of the altitude; the plan gives the margins and the speed the power allows | plan: performance |
| TE-PLAN-006 | With the terrain check on, the upload carries the minimum of every en-route leg and is refused when a corridor is not held by the grids; off, no minima | upload with minimum safe altitudes |
| TE-PLAN-007 | `terrain build` runs the terrain tool in the background for the route from the origin through the aircraft's place, reports its progress, its result or its failure, and stops only that process | terrain built by the simulator (stand-in tool) |
| TE-PLAN-008 | The fuel of a route is the take-off allowance, each en-route leg at its cruise's fuel flow in the forecast wind with the extra of its climb, the landing leg and hover, and the final reserve of 30 minutes; it is compared with the usable fuel on board | plan: fuel required |

End to end (scenario tests, `tests/scenarios/test_missions.c`): a route across a ridge is refused
by every lane below its minimum and flown at it, 300 m over the ridge; the BELOW MSA caution in
flight and its recovery; the DEST FUEL LOW caution with too little fuel on board and its recovery.

## 10 Limits

- The minima are as good as the grids: 60 m samples of a 30 m class elevation model, bilinear
  between them; the lattice may miss a summit narrower than 60 m by a few metres. Obstacles
  (masts, buildings) are not in the grids; the rule's clearances are for them too.
- The corridor is the leg's, not the path flown round obstacles or a turn; the path planner keeps
  within a few hundred metres of the legs, far inside 8 km.
- The climb-out and descent checks are advisory (shown, not enforced on board).
- The performance is the model's at the planned conditions, in steady flight; gusts and
  manoeuvres take from the margin.
- The fuel plan takes the wind as it is set when the plan is made, the same along the whole
  route, and no alternate. The prediction in flight follows the wind met, through the ground
  speed.
- A plan takes the simulator up to half a second for a route of 16 waypoints over 540 km (the
  corridor is 2.4 million terrain samples): the simulation pauses for that long and catches up.
