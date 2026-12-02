# Sensed obstacles: the vision computer's reports in the lanes

The vision computer ([vision.md](vision.md)) reports the obstacles its cameras find. This note
is about what the three lanes of the flight control computer do with those reports: how each
lane checks them, how the lanes agree on what they use, when a sensed obstacle is believed, how
it is kept, how the flight management flies round it or stops short of it, what the crew is told,
and why none of it can make the aircraft less safe than it is without the vision computer. It
ends with what was measured in closed-loop missions and with the limits.

| Part | Files |
|---|---|
| Reports in the lanes: checks, exchange, vote, kept obstacles, alerts | `apps/fcs/src/fcs_vis.c`, `apps/fcs/include/fcs_vis.h` |
| The lane's side: link, CCDL channel 2, inputs | `apps/fcs/src/fcs_vis_lane.c` (called by `fcs_proc_fms`, `apps/fcs/src/fcs_fms.c`) |
| Sensed obstacles in the obstacle map, the plan and the hold | `apps/fcs/src/fcs_fms_path.c` (`sensed_add`, `sensed_cross`, `sensed_step`) |
| CAS, faults, advice | `apps/fcs/src/fcs_health.c`, `faults/fcs.ini` (codes 280 to 286), `advice/cas.ini` |
| Constants | `params/fcs_vis.ini` ([parameters.md](parameters.md)) |
| HAL: the vision link in the lanes | `hal/sitl/hal_sitl_bus.c` (`hal_sitl_vis_recv`), HLR-HAL-102 |
| Message on CCDL channel 2 | [avionics-buses.md](../icd/avionics-buses.md) section 4; the report itself: section 12 |
| Ground station: sensed boxes on the MISSION map | `groundstation/js/obstacle_editor.js` (`drawSensed`), `sim/vision_unit.c` (`sim_vision_sensed_json`) |
| Requirements | HLR-FCS-300 to HLR-FCS-310 in [SRS-HLR.md](../do178c/SRS-HLR.md) section 24, HLR-HAL-102 |
| Tests | `tests/unit/test_fcs_vis.c`, `tests/unit/test_fms_path.c` (sensed cases), `tests/scenarios/test_vision_missions.c`, `tests/eval/vis_eval.c` (section 5: the lanes' code on the evaluation's reports) |

## 1 The idea

The vision computer is a single unit at DAL C; the flight management that acts on its reports runs
in each lane's DAL A partition (P0 FCS, [FHA.md](../do178c/FHA.md) section 4). So the lanes treat
it as one more sensor they do not trust:

- **Each report is checked on arrival** (section 2): CRC and values, a message counter that moves
  on, pictures that are not too old.
- **The lanes vote** on what they use (section 3), so all three keep the same obstacles and plan
  the same path, and a lane whose link or decoding went wrong is outvoted.
- **An obstacle is believed only once it has been seen long enough** in a plausible place and size
  (section 4): a false detection of a picture or two never reaches the planner. One first reported
  much nearer than the unit should have seen it needs more: longer, at the same place, with the
  unit's confidence above that of a map cell just confirmed.
- **What is believed is kept and only ever grows** (section 5): a later, smaller estimate cannot
  let a path closer, and a failure of the vision computer cannot remove anything.
- **Sensed obstacles are a second source** next to the uploaded list (section 6): they are added
  to the obstacle map after the uploaded obstacles, which nothing here can change.
- **The crew is told** (section 7): OBSTACLE AHEAD when the aircraft is about to turn or stop
  for a sensed obstacle, VISION FAIL when obstacles not on the map are no longer looked for.

## 2 The link and the checks of each lane (HLR-HAL-102, HLR-FCS-300)

Each lane has its own RS-422 receiver on the vision computer's line. The lane HAL deframes it
(HDLC, address 0xB0, channel 0) and keeps the last good report and a count of the reports
received (`vis_recv`). Every major frame (40 Hz) the flight-management process
(`fcs_vis_lane_in`) reads it; when the count has moved since the last step there is a new report,
and `fcs_vis_link` checks it:

| Check | Refusal (detail of FLT_VIS_REPORT) |
|---|---|
| The report check of the ICD (`vis_icd_decode`): length, CRC, version, identities, place, sizes, heading, top, confidence | the decoder's result, 1 to 10 |
| The message counter is ahead of the last accepted one (modulo 2^32): not a repeat, not an old one | 11 |
| A report that says VALID has pictures at most 400 ms old (`FVS_AGE_MAX_MS`) | 12 |
| The HAL gave the report (not longer than the buffer) | 13 |

A report that passes becomes the lane's own report. A report that does not say VALID is accepted
with any age (the unit may have no picture at all, for example in the dark); its obstacles are
never used, but it shows that the unit is there and talking (section 7). A refusal is held 2 s as
FLT_VIS_REPORT (advisory); a link without an accepted report for 0.5 s, once one was heard, is
FLT_VIS_LINK (advisory). Neither alerts the crew: the other lanes' copies cover one bad link.

## 3 Exchange and vote (HLR-FCS-301)

After its flight-management step, each lane sends its own report on **CCDL channel 2** (the vision
message, 255 bytes, every major frame: [avionics-buses.md](../icd/avionics-buses.md) section 4),
when it accepted it within the last 150 ms (`FVS_FRESH_MS`), with the CRC of the sensed obstacles
it keeps. The sender keeps the message as it sent it.

In the next step every lane votes on **the same three messages**: its own message of the last
step and the two others' messages of that step, received now. The simulator delivers the CCDL
messages one tick after they are sent, in the same order to every lane, so every lane sees the
same inputs and picks the same report in the same step. The rule (`vote`):

1. Only messages that offer a report count; another lane's only when it is fresh (a new sequence
   number) and the lane is operating (LS_OPERATE).
2. The report offered by the most lanes wins (identical counter, frame, exposure, status and
   obstacles, byte for byte).
3. On a tie the newest message counter wins, then the lowest lane.

Lanes that offer a different report with the winner's counter, or keep a different set of sensed
obstacles, are recorded; after 1 s of disagreement in every step the fault FLT_VIS_VOTE
(advisory) names them. A lane that keeps a different set would also plan a different path, which
the lanes already compare (FMS DISAGREE, HLR-FCS-212).

Why vote on the reports and not on the obstacles kept: the reports are the inputs; voting on them
keeps all the later logic deterministic and the same in every lane, with nothing to equalise.

## 4 When a sensed obstacle is believed (HLR-FCS-302)

Only a new voted report whose status says VALID is used, and each picture once (the unit repeats
the latest picture's list in every report, 40 a second, while pictures come 10 a second).

**Plausibility.** An obstacle is refused, and FLT_VIS_IMPLAUSIBLE (advisory) held 2 s with its
identity, when its centre is more than 700 m from the aircraft (the unit reports to 400 m), a half
size is under 0.5 m or over 600 m, or its top is more than 1500 m above or more than 50 m below
the ground under the aircraft. These catch a unit that has gone wrong, not a poor estimate.

**Persistence.** The lanes follow each identity the unit gives (16 at most) and believe it once it
has been in at least **3 pictures over at least 300 ms** (`FVS_CONFIRM_N`, `FVS_CONFIRM_MS`). An
identity not seen for 1 s before then is forgotten. The unit itself reports an obstacle only after
3 pictures, so a sensed obstacle reaches the planner about 0.7 s after its first sighting (the
unit's 3 pictures, the lanes' 300 ms, 0.2 s of link and vote): about 20 m at 30 m/s. The evaluation shows why it is worth it: in rain the unit reports false obstacles in about
18 % of its pictures, mostly for one or two pictures ([vision.md](vision.md) section 9).

### 4.1 A first sighting much nearer than expected (HLR-FCS-310)

Persistence alone does not stop rain's worst false obstacles. Low over the ground in rain the
unit can report a small obstacle (one 4 m map cell) 40 to 60 m ahead, standing on the ground
below the picture so its floating check cannot refuse it, and keep reporting it for minutes from
its map. Kept, it is inside the proximity distance at once and the FMS holds a hover that only
the crew ends (section 6): on the Linux build the rain mission ended that way, 490 m short of its
landing point (section 9).

What gives such an obstacle away is where it was first seen. The unit reports a real obstacle in
view from 235 m or more in every weather and light it calls valid (vision.md section 9.1: 380 to
550 m in clear air, 235 to 414 m in rain). So the lanes ask, at an identity's first report,
whether the unit should have seen it already:

- **The way.** Every 250 ms (`FVS_WAY_MS`) each lane records the aircraft's position and heading
  (voted navigation, the same in every lane). The last 1.5 s (`FVS_SEE_LATE_MS`) are kept: seven
  records.
- **In view.** From a record, the obstacle was in view when its centre was within 20 deg of the
  heading (`FVS_SEE_HALF_DEG`; the picture reaches 25.6 deg) and its near side within 200 m
  (`FVS_SEE_M`).
- **Much nearer than expected** means in view from every record: for 1.5 s the unit, which
  needs 0.4 s to report, should have reported it. Flying straight at it that is a first report
  at least 1.5 s of flight inside 200 m (170 m at 20 m/s, 155 m at 30 m/s); in the hover, an
  obstacle in view for 1.5 s and not reported before. Out of a turn it was not in view, so it is
  expected: a real obstacle that comes into the picture as the aircraft turns is not held back.

The lanes have no measure of the visibility, so `FVS_SEE_M` is the worst weather the unit still
calls valid (rain, where its shortest first report was 235 m); in clear air it sees much farther,
so the test errs on the side of believing. Speed and heading enter through the records.

A sighting much nearer than expected is **not refused**: an obstacle can appear close for real,
from behind another obstacle or over a crest, and the lanes cannot see either. It is believed on
more evidence:

| Evidence | Asked | Why |
|---|---|---|
| The unit keeps seeing it | its confidence at least 60 % (`FVS_CLOSE_CONF`) | The confidence is the evidence of the obstacle's map cells, built from the disparities of each picture: 50 % when a cell is just confirmed (3 sightings), 17 % more for each later picture whose disparities put a sighting in it, less for each that sees through or past it. Above 60 % the later pictures' disparities agreed with the first ones. Rain's false obstacles came at 45 to 50 % and stayed there or fell, to 25 % (the missions and the evaluation's rain flight); the real ones were at 57 to 89 % by their second picture and 61 % or more by their third |
| It stays where it was while the aircraft moves | each report still meets the box first reported (within 3 m), else the count starts again | A real obstacle is fixed in the world and its box only grows over its first one; what moves with the aircraft (a drop or streak at a fixed distance from the camera) leaves its first box |
| Longer persistence | not asked: the usual 3 pictures over 300 ms | Tried and measured: rain's false obstacles last minutes, so time does not tell them, the confidence does. And it costs a real one room: with five pictures over 0.5 s (0.2 s more) or eight over 0.8 s, a block appearing 150 m ahead at 20 m/s was kept 4 to 10 m later and ended in the proximity hover instead of being flown round (clearance 19.8 m with the usual persistence, 18.9 m with five pictures) |

So a real obstacle that appears close is believed when it would have been, as soon as its
confidence shows that the unit keeps seeing it; a false one that the unit does not keep seeing
is not believed however long it lasts.

A close sighting that meets an obstacle already kept is a part of it, not a new obstacle: it
grows that box after the usual persistence. The rule is in `fcs_vis.c` (`way_step`, `in_view`,
`unexpected`, `believed`); a slot remembers whether its identity was close and its first box.

## 5 Kept obstacles (HLR-FCS-303)

A believed obstacle is kept as a box: centre, half length, half width, heading, top (above mean
sea level), identity and whether its top was ever seen.

- **It joins a kept box it meets** (within 3 m), and grows that box, along the kept box's own
  axes, to the smallest box holding both; otherwise it is a new kept box.
- **Every later report of its identity grows the box** when it passes it by more than 3 m
  (`FVS_GROW_TOL_M`) or reaches more than 3 m higher. **A kept box never shrinks** and its top
  never comes down.
- **A top not seen** (the obstacle reaches above the picture: the OPEN flag) is raised by 300 m
  (`FVS_OPEN_TOP_M`): the planner goes round it, never over.
- **At most 8 are kept** (`FVS_BOX_MAX`); a new one replaces the one farthest from the aircraft.
- **A kept box is forgotten only when its centre is more than 2 km from the aircraft**
  (`FVS_KEEP_M`), far behind or far to the side.

Nothing the vision computer reports or fails to report removes or shrinks a kept box. A report
that stops (VISION FAIL), a blinded camera, a smaller estimate, an identity that disappears: the
box stays where it is until the aircraft is 2 km away. The set's CRC goes into the lane message
so the lanes can see that they keep the same.

## 6 What the flight management does with them (HLR-FCS-304 to HLR-FCS-306)

**The map.** The FMS's obstacle map holds the agreed uploaded list first (`map_up` entries), then
the kept sensed boxes, inflated by the same 25 m margin into the same octagons
([obstacle-avoidance.md](obstacle-avoidance.md) section 2). Everything the planner, the proximity
monitor and the go-around check do for an uploaded obstacle they do for a sensed one. The sensed
part is rebuilt when the kept set changes (its version), but only while no plan is running, so a
growing box cannot restart a plan again and again. The uploaded part is never touched by it.

**A new plan.** In a mission with a path, en route, on the approach or in a go-around, when the
path flown now crosses a sensed obstacle's margin (by more than 1 m, within the next 3 km), the
FMS starts a plan from the present position (rounded to 1 m, as every lane does) to the waypoint
the active point leads to, keeps flying the old path while it plans, and then flies the new one.
The FMS is then "avoiding" and OBSTACLE AHEAD is on. If the planner finds no path, the aircraft
holds a hover with FMS NO PATH, as for an uploaded obstacle.

**Stopping short.** While that plan runs, the FMS holds a hover as soon as the distance along the
path flown to the crossing is within the stopping distance:

    stop = v * 1 s + v^2 / (2 * 1.5 m/s^2) + 30 m

(the reaction time `FVS_STOP_REACT_S`, the automatic hover's deceleration `GUI_AH_DECEL`, which
`FVS_STOP_DECEL` must equal, a unit test checks it, and a 30 m buffer). That is 360 m at 30 m/s
and 913 m at 50 m/s. The hold ends by itself when the new path is ready, and the aircraft flies it
from where it is. In the missions the plan took 0.1 s (4 steps), so the hold was brief: a
slowing, not a stop. When no plan can be found the hold stays and the crew sees FMS NO PATH.

**No room.** The map holds 32 obstacles (`PLN_OBST_MAX`). A kept box that does not fit is left
out, and the FMS, engaged in a mission and airborne, holds a hover with OBSTACLE AHEAD
(FLT_VIS_FULL): an obstacle the aircraft knows of but cannot plan round is never ignored.

**The proximity hover stays the crew's to end, for a sensed obstacle too.** When the aircraft
comes closer than 15 m (`PLN_PROX_D`) to any obstacle of the map, below its top, the proximity
monitor (HLR-FCS-148) holds a hover that only the crew ends (disengaging the FMS; the next
engagement plans from where the aircraft is, the planner leaving out, for the first leg, the
margin the aircraft is in). Ending it by itself, with a new plan round the box, when the box is a
sensed one the unit no longer confirms, was looked at and not done:

- **The silence says nothing there.** 15 m from an obstacle it is mostly below or beside the
  picture (25.6 by 15 deg either side of the camera's axis), so the unit stops seeing a real
  obstacle as surely as a false one. And it goes on reporting what its map holds out of view:
  the rain mission's false obstacle was reported for 330 s, so the release would not even have
  come in the case that asked for it.
- **It would make the aircraft less careful on the unit's word (C3).** The release would start
  an automatic manoeuvre 15 m from what may be a real obstacle, whose unseen sides the box may
  not cover, because a DAL C unit fell silent: an omission of the unit (FC24, Major) would end a
  protection the aircraft has without the vision computer, the crew's decision when it is that
  close. The kept box itself would stay (C2).
- **What is left is the crew's case.** With section 4.1 a close first sighting is believed only
  when the unit keeps seeing it at the same place, so a hover it causes is one where the
  obstacle is most likely real: holding and waiting for the crew is FC23 at worst, a mission
  finished by hand.

A release that holds would need positive evidence that the place is free (in view and seen
through), which the report does not carry (section 10). So the cause is removed instead (section
4.1).

**Flying by hand.** Outside a mission nothing is flown for the crew; OBSTACLE AHEAD (below) is
their cue.

## 7 What the crew is told (HLR-FCS-307 to HLR-FCS-309)

| Alert | Level | When | Advice |
|---|---|---|---|
| OBSTACLE AHEAD (aural "obstacle ahead") | caution | a kept sensed obstacle lies on the ground track within the next 15 s (closer than 15 m beside its footprint, the aircraft lower than 15 m above its top, ground speed above 3 m/s); or the FMS is avoiding one (planning round it or holding short); or one was left out of the map; and for 3 s after | `advice/cas.ini` [OBSTACLE_AHEAD] |
| VISION FAIL (aural "vision fail") | caution | no valid voted report for 1 s, once one has been seen, or once the unit's first report is 10 s old (`FVS_START_MS`): a unit that cannot see from its start is announced before take-off | `advice/cas.ini` [VISION_FAIL] |

A unit that never talks (not fitted) gives no caution. VISION FAIL keeps everything kept and
every uploaded obstacle; the advice says that obstacles not on the map are no longer looked for.

The lane telemetry gives the number kept and followed, the flags (seen, VISION FAIL, OBSTACLE
AHEAD, last report valid) and one kept box every 0.5 s in turn; the simulator gathers them into
the mission status (`mission.sensed`, [ground-station-protocol.md](../icd/ground-station-protocol.md))
and the MISSION map draws them as dashed orange boxes labelled `SENSED <id>` with their top, or
`OPEN` when the top was never seen. The camera window keeps showing what the unit itself reports
([vision.md](vision.md) section 8): the window is what the camera sees, the map is what the
flight computers act on.

![The MISSION map in cruise at 30 m/s: the hidden block (HIDDEN, 160 m) kept by the lanes as SENSED
3 OPEN (its top above the picture) and the lanes' new path round it to the north (cyan); the
uploaded block to the south-east is off the picture](../images/sensed-mission-map.png)

![The camera window at the same moment: the unit's report of the block, 228 m ahead, top not
seen (TOP?, OPEN)](../images/sensed-camera.png)

**Try it.** In the simulator: `start air n=0 e=1000 height=100 hdg=90 speed=30`, `vision on`,
`obs add block n=0 e=1800 len=40 wid=40 height=160 hidden=1`,
`route load 0,3000,100,30,flyby 0,4500,0,20,land`, then `route engage` (or ENGAGE on the MISSION
tab). About 20 s later the block is kept, OBSTACLE AHEAD sounds and the path turns round it.
`vision ghost 380 20` puts a false obstacle ahead for 20 s; `cam fault left fail` blinds the unit
(VISION FAIL, nothing kept is lost).

## 8 Safety argument

The vision computer adds a protection; the argument is that it cannot take one away. The
failure conditions are FHA FC23 (loss of obstacle sensing, detected: Minor) and FC24 (erroneous
sensing not detected: Major) ([FHA.md](../do178c/FHA.md)).

| Claim | Why it holds | Evidence |
|---|---|---|
| **C1** A vision failure never removes or changes an uploaded obstacle. | The uploaded part of the map is built from the agreed list only (`map_build`); `sensed_add` writes only after `map_up`; nothing in `fcs_vis.c` reads or writes the uploaded list. | Unit test "sensed obstacles: in the map after the uploaded ones, a plan round them" (the uploaded polygon byte for byte the same); scenario "camera failure in flight" (`map_up` the same in every lane after VISION FAIL). |
| **C2** A vision failure never removes a sensed obstacle already kept. | Kept boxes are removed only when 2 km away or when replaced as the farthest of 8; neither depends on the reports or the unit's health. | Unit test "VISION FAIL keeps what is kept" (no valid report, then a silent link for a minute: the set's CRC unchanged); scenario "camera failure in flight" (6 kept, CRC the same 5 s after the failure, the hidden block still flown round). |
| **C3** Nothing the vision computer reports can make the aircraft less careful. | Kept boxes only grow; tops only rise, an unseen top by 300 m; a false obstacle that persists is kept and flown round (more careful); the persistence filter only delays a real one, by a bounded 0.3 s. A first sighting much nearer than expected is not refused: it is believed when its confidence shows that the unit keeps seeing it (section 4.1); one the unit does not keep seeing is not believed, which leaves the aircraft as it is without the vision computer (the residual below), never less careful. No report or silence removes a kept box or ends a proximity hover (section 6). The planner, margins and climb limits are the same as for uploaded obstacles. | Unit tests "kept boxes only grow", "a first sighting much nearer than expected"; scenarios "a lasting false detection, flown round", "a brief false detection, ignored", "rain on the descent, a weak false obstacle close ahead", "an obstacle appearing close ahead on the descent, believed"; vis_eval section 5. |
| **C4** A corrupted, repeated, stale or implausible report never reaches the planner. | The link checks (section 2), the vote across three lanes (section 3), the plausibility checks (section 4). | Unit tests "link checks", "implausible ones refused", "vote of the lanes' messages". |
| **C5** The lanes use the same sensed obstacles and plan the same path. | Every lane votes on the same messages in the same step; the kept set's CRC is exchanged (FLT_VIS_VOTE) and the path CRC compared (FMS DISAGREE). | Every mission scenario checks the kept sets equal and the paths equal in all three lanes. |
| **C6** The crew knows when the protection is lost and when the aircraft turns or stops for a sensed obstacle. | VISION FAIL (also for a unit that never sees), OBSTACLE AHEAD while avoiding, holding or with an obstacle on the track. | Scenarios "too dark to see" (VISION FAIL 10.1 s after switching on, on the ground), "camera failure in flight" (1.3 s), every avoidance (OBSTACLE AHEAD within 0.1 s of the plan). |
| **C7** Avoiding a sensed obstacle creates no new hazard. | The same planner, margin and checks as for uploaded obstacles; the old path is flown while planning, and the aircraft holds short when the plan would not be ready in time; a failed plan holds a hover with FMS NO PATH. | Unit test "stop short while planning; no room in the map"; scenario "an obstacle appearing inside the stopping distance". |

What it does not claim: that every obstacle is found in time. The detection range falls in rain
and at low light, and in darkness the unit cannot see at all (vision.md section 9); a real
obstacle that appears much nearer than expected is not believed if the unit does not keep seeing
it; a missed obstacle leaves the aircraft as it is without the vision computer, with the pilot's
lookout.
That residual is FC24 (Major), the reason the unit is DAL C; the lanes' handling of its reports
is DAL A with the rest of P0.

## 9 Measured in closed-loop missions

`tests/scenarios/test_vision_missions.c`: three lanes, the simulated vision unit running the
real vision application on rendered pictures, the obstacles in the world but hidden from the
flight computers (not uploaded). The route: take off, climb to 100 m, cruise east at 30 m/s, land
4.5 km away. Each case has numeric pass criteria; the numbers below are one run (the simulation
is deterministic).

| Case | Pass criteria | Measured |
|---|---|---|
| Hidden block (40 m square, 160 m high) on the route, clear noon | kept ≥ 250 m before it; clearance ≥ 20 m; OBSTACLE AHEAD; no VISION FAIL; lanes agree; landed < 3 m | kept 398 m from its near side; plan ready 0.1 s later; least speed 18.8 m/s; clearance 50.6 m; touchdown 2.1 m; no false box |
| The same in rain (cloud 600 m, 4 km visibility) | kept ≥ 200 m; the rest as above, judged 600 m past the block; then no collision or disagreement to the end, the landing reported, not required | Windows build: kept 254 m; clearance 42.0 m; landed, touchdown 1.7 m; one false box kept. Linux build: kept 260 m; clearance 32.4 m; then 8 false boxes kept on the descent, and one 22 m ahead put the FMS in its proximity hover 490 m short of the landing point, where it stayed (section 10) |
| The same at dusk (19:18) | kept ≥ 200 m; the rest as above | kept 365 m; clearance 33.3 m; touchdown 1.9 m; one false box kept |
| Too dark (19:36), on the ground | VISION FAIL 10 to 14 s after switching the unit on; nothing kept | VISION FAIL at 10.1 s; nothing kept |
| Hidden wall, 160 m high, with a 160 m gap from 10 m south of the route to 150 m north | a plan round a sensed obstacle; through the gap, ≥ 15 m from either end; clearance ≥ 15 m; landed | the southern half kept 468 m before it; a plan at once, ready 0.1 s later, no hold; through the gap 26 m north of the route (36 m from the southern end); clearance 30.6 m; touchdown 2.0 m |
| Block appearing 250 m ahead at 30 m/s (inside the 360 m stopping distance) | OBSTACLE AHEAD and a plan within 3 s; clearance ≥ 10 m; landed | kept, planned and OBSTACLE AHEAD 1.0 s after it appeared (217 m from it); held, least speed 23.5 m/s; clearance 27.2 m; touchdown 1.6 m |
| Left camera fails in cruise after a hidden block has been kept; an uploaded block beside the route | VISION FAIL within 2 s; kept and uploaded obstacles the same 5 s later in every lane; clearance ≥ 20 m; landed | VISION FAIL 1.3 s after the failure; 6 kept (the hidden block, the uploaded block seen too, and other boxes seen on the way), the same set 5 s later; the uploaded one unchanged; clearance 35.8 m; touchdown 1.9 m |
| False obstacle 350 m ahead for 0.25 s (`vision ghost`) | nothing kept; no plan; no OBSTACLE AHEAD; path unchanged; landed | in 30 reports (2 to 3 pictures); nothing kept; path unchanged; touchdown 2.0 m |
| False obstacle 380 m ahead for 20 s | kept; plan round it; OBSTACLE AHEAD; ≥ 20 m from its footprint; lanes agree; landed | kept, and a plan started, 0.3 s after it appeared; path ready 0.1 s later; 29.6 m from it; touchdown 1.8 m |

**Time.** The lanes' vision work per step (link check, two messages decoded, the vote, up to 8
obstacles followed and 8 kept, the check ahead, the message encoded) took a median 8 us, 99 %
under 15 us on this desktop (wall clock, 200 000 steps of a scratch measurement; the rare longer
ones were the shared computer's operating system), against the 300 us budget of the
flight-management process. The plans round sensed obstacles took 4 steps (0.1 s) in every
mission.

**The vision computer's own numbers** (detection range by size, speed, weather and light;
position and size errors; false detections per flight hour; processing time) are in
[vision.md](vision.md) section 9.

## 10 Limits and open items

- **False obstacles in rain are kept when they last.** The evaluation counts 52 false obstacles
  per flight hour over hills in rain; those that last 3 pictures are kept and flown round, which
  costs detours and holds, not safety. A higher confirmation count in poor visibility, or a
  confidence threshold, would trade them against later detection.
- **Rain close ahead on the descent.** Low over the ground in rain the unit can report a small
  obstacle 20 to 30 m ahead whose foot is below the picture, so its floating check cannot refuse
  it. Kept, it is inside the FMS's proximity distance at once, and the FMS holds a hover
  (FMS_PH_PROX) until the crew disengages, as for an uploaded obstacle. The rain mission shows it
  on the Linux build, not on the Windows build: which false obstacles appear depends on the
  platform's rounding, so that mission is judged 600 m past the block. A minimum range for a
  first sighting, or the unit's own check of what it first sees close in, would remove it; until
  then the crew finishes such a mission by hand.
- **Darkness.** From about 19:36 in the simulator's light the pictures fail the unit's check and
  VISION FAIL comes on; there is no night capability (no infrared camera).
- **Late obstacles at speed.** The hold alone cannot stop within the stopping distance (360 m at
  30 m/s, 913 m at 50 m/s); an obstacle found later is avoided by the new path's turn, which the
  planner finds in 0.1 s here. At 50 m/s the detection range (vision.md: about 500 m in clear
  air, 330 m in rain) is shorter than the stopping distance: the escape is the turn, not the stop.
- **Eight kept boxes, 32 in the map.** A dense scene can fill them: the farthest box is dropped,
  and a box that does not fit in the map holds the aircraft (FLT_VIS_FULL).
- **Forgotten behind.** Boxes 2 km away are forgotten; flying back along the route they are found
  again.
- **The ground station** shows one kept box every 0.5 s in turn, so a new box appears on the map
  within 4 s.
- **By hand** the aircraft is not steered round a sensed obstacle; OBSTACLE AHEAD is the cue.
- **Lanes out of step.** The vote relies on every lane seeing the same three messages in a step,
  which the simulator's backplane gives. Lanes on separate clocks could see a message a step
  apart; they would then use a report a step apart, and FLT_VIS_VOTE and FMS DISAGREE would show
  a lasting difference. A vote on the report counter (the newest one all lanes hold) would remove
  that dependence.
- **Vision-guided landing** (the landing point checked by the cameras) is not done.
