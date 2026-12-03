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
| Requirements | HLR-FCS-300 to HLR-FCS-311 in [SRS-HLR.md](../do178c/SRS-HLR.md) section 24, HLR-HAL-102 |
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
  much nearer than the unit should have seen it needs more: a persistence that grows the nearer
  it is, to stay at the same place, and the unit's confidence above that of a map cell just
  confirmed, with two thresholds so that a confidence about them does not decide one way and
  then the other. Section 4.2 gives the whole belief logic in one place.
- **What is believed is kept and only ever grows** (section 5): a later, smaller estimate cannot
  let a path closer, and a failure of the vision computer cannot remove anything.
- **Sensed obstacles are a second source** next to the uploaded list (section 6): they are added
  to the obstacle map after the uploaded obstacles, which nothing here can change.
- **The crew is told** (section 7): OBSTACLE AHEAD when the aircraft is about to turn or stop
  for a sensed obstacle, VISION FAIL when obstacles not on the map are no longer looked for. Both
  are latched with a release time, a minimum on-time and a minimum off-time, and the test behind
  OBSTACLE AHEAD has hysteresis, so an input about a threshold sounds a caution once, not in turn
  (section 7.1).

## 2 The link and the checks of each lane (HLR-HAL-102, HLR-FCS-300)

Each lane has its own RS-422 receiver on the vision computer's line. The lane HAL deframes it
(HDLC, address 0xB0, channel 0) and keeps the last good report, a count of the reports received
and a count of the frame ends it refused (`vis_recv`). Every major frame (40 Hz) the flight-management process
(`fcs_vis_lane_in`) reads it; when the count has moved since the last step there is a new report,
and `fcs_vis_link` checks it:

| Check | Refusal (detail of FLT_VIS_REPORT) |
|---|---|
| The report check of the ICD (`vis_icd_decode`): length, CRC, version, identities, place, sizes, heading, top, confidence | the decoder's result, 1 to 10 |
| The message counter is ahead of the last accepted one (modulo 2^32): not a repeat, not an old one. A unit that started again counts from 1: once the lane has accepted nothing for 0.5 s, 3 good reports in a row with counters rising by 1 (`FVS_RESYNC_N`) are taken up as a new sequence (`FLT_VIS_RESTART`, 392; HLR-FCS-364, [night-sensing.md](night-sensing.md) section 9) | 11 |
| A report that says VALID has pictures at most 400 ms old (`FVS_AGE_MAX_MS`) | 12 |
| The HAL gave the report (not longer than the buffer) | 13 |

A report that passes becomes the lane's own report. A report that does not say VALID is accepted
with any age (the unit may have no picture at all, for example in the dark); its obstacles are
never used, but it shows that the unit is there and talking (section 7). A refusal is held 2 s as
FLT_VIS_REPORT (advisory); a link without an accepted report for 0.5 s, once one was heard, is
FLT_VIS_LINK (advisory), which ends 2 s after the link is good again (`FVS_HOLD_MS`, so a link
failing and recovering makes one fault-log entry, not one every few steps). Neither alerts the
crew: the other lanes' copies cover one bad link. A frame on the link, accepted or refused (also
one the HAL refused for its frame check), marks the unit as fitted and talking: VISION FAIL's
start time runs from it (section 7).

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
the latest picture's list in every report, 40 a second, while pictures come 10 a second). Only a
new picture counts as fresh data: a unit stuck on one picture that still says VALID is stale
(section 7.1).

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
more evidence, the more the nearer it is:

| Evidence | Asked | Why |
|---|---|---|
| Seen longer, the nearer it is | one more picture and 100 ms more than the usual 3 pictures over 300 ms for each 70 m its centre is inside 200 m (`FVS_CLOSE_STEP_M`, `FVS_PIC_MS`), at most two (`FVS_CLOSE_EXTRA_N`): a centre 130 to 200 m away, as usual; 60 to 130 m, one more; nearer, two | The confirmation scales with how unexpected the sighting is. Rain's false obstacles came 40 to 70 m ahead: they wait the longest. A 30 m block appearing 150 m ahead at 20 m/s (section 9) is first reported about 150 m from its centre and has no picture to spare: with the steps counted on its near side (50 m or 70 m) it was asked one more picture (0.1 s, 2 m) and ended in the proximity hover instead of being flown round; with five pictures over 0.5 s (8 over 0.8 s) for every close sighting, likewise. In the evaluation (section 9), the 16 obstacles appearing 100 m ahead were each believed one picture later than without section 4.1 (2 m at 20 m/s, 3 m at 30 m/s); of the 16 appearing 150 m ahead, one was (3 m), the others at the same range. The centre, not the near side: the unit's first box of a large obstacle seen in part is uncertain, and a large obstacle is the less likely to be rain. Waiting longer would not tell rain's false obstacles anyway: they last minutes |
| The unit keeps seeing it | believed only on a report whose confidence is at least 60 % (`FVS_CLOSE_CONF_ON`); a report below 50 % (`FVS_CLOSE_CONF_OFF`) starts the count again; between the two the count goes on | The confidence is the evidence of the obstacle's map cells, built from the disparities of each picture: 50 % when a cell is just confirmed (3 sightings), 17 % more for each later picture whose disparities put a sighting in it, less for each that sees through or past it. Above 60 % the later pictures' disparities agreed with the first ones; below 50 % the evidence is falling. Rain's false obstacles came at 45 to 50 % and stayed there or fell, to 25 % (the missions and the evaluation's rain flight); real ones appearing 100 to 150 m ahead were at 59 to 70 % in their first report and 60 to 85 % in their fourth (vis_eval `--appear`). The two thresholds are the hysteresis: a confidence about 60 % neither restarts the count nor believes the obstacle on one picture and not the next |
| It stays where it was while the aircraft moves | each report still meets the box first reported (within 3 m), else the count starts again | A real obstacle is fixed in the world and its box only grows over its first one; what moves with the aircraft (a drop or streak at a fixed distance from the camera) leaves its first box |

So a real obstacle that appears close is believed at most two pictures later than one seen from
afar, on its first report at 60 % or more; a false one that the unit does not keep seeing is not
believed however long it lasts.

A close sighting that meets an obstacle already kept is a part of it, not a new obstacle: it
grows that box after the usual persistence. The rule is in `fcs_vis.c` (`way_step`, `in_view`,
`unexpected`, `ask`, `believed`, `sense`); a slot remembers whether its identity was close, the
pictures and time asked of it and its first box.

### 4.2 The belief logic in one place

Each identity the unit reports goes through these states in each lane (`fcs_vis_trk_t`):

| State | Enters | Leaves |
|---|---|---|
| Not followed | | at its first plausible report: its slot is taken (16 at most; when all are taken, the one not reported for the longest, one not yet believed first), it is judged expected or much nearer than expected (section 4.1) and the pictures and time asked of it are set |
| Counting | its first plausible report | to Believed when counted in the pictures asked over the time asked (and, if much nearer than expected and meeting no kept obstacle, on a report at 60 % or more); back to its first picture when, much nearer than expected, a report is below 50 % or off its first box; to Not followed when not reported for 1 s |
| Believed | as above: its report is kept (grows the kept box it meets, else a new box: the kept set changes, the flight management plans again) | never by a report: a kept box only grows and stays (section 5); it goes only when the aircraft is 2 km away or when it is the farthest of 8 and a ninth is believed |

| Threshold | Value | Role |
|---|---|---|
| `FVS_CONFIRM_N`, `FVS_CONFIRM_MS` | 3 pictures, 300 ms | the usual persistence |
| `FVS_DROP_MS` | 1 s | not reported this long while counting: forgotten |
| `FVS_PLACE_MAX_M`, `FVS_HALF_MIN_M`, `FVS_HALF_MAX_M`, `FVS_TOP_LOW_M`, `FVS_TOP_HIGH_M` | 700 m; 0.5, 600 m; 50, 1500 m | plausibility: a report outside is refused (`FLT_VIS_IMPLAUSIBLE`, `FVS_HOLD_MS` 2 s) |
| `FVS_SEE_M`, `FVS_SEE_HALF_DEG`, `FVS_SEE_LATE_MS`, `FVS_WAY_MS` | 200 m, 20 deg, 1.5 s, 250 ms | much nearer than expected: in view within 200 m for the 1.5 s before its first report |
| `FVS_CLOSE_STEP_M`, `FVS_CLOSE_EXTRA_N`, `FVS_PIC_MS` | 70 m, 2, 100 ms | the persistence that grows with how much nearer |
| `FVS_CLOSE_CONF_ON`, `FVS_CLOSE_CONF_OFF` | 60 %, 50 % | the confidence's hysteresis: believed at 60 %, restarted below 50 % |
| `FVS_GROW_TOL_M` | 3 m | a report meets a box (its first, or a kept one) within this; a kept box grows only past it |
| `FVS_KEEP_M`, `FVS_BOX_MAX` | 2 km, 8 | a kept box goes only this far away, or as the farthest of a full set |

There is no hysteresis from believed back to not believed because there is no way back: what is
believed is kept (C2, C3 in section 8). That is what keeps a detection about a threshold from
changing the kept set, and the plan, again and again: it is believed once.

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
FMS starts a plan to the waypoint the active point leads to, keeps flying the old path while it
plans, and then flies the new one. The FMS is then "avoiding" and OBSTACLE AHEAD is on. If the
planner finds no path, the aircraft holds a hover with FMS NO PATH, as for an uploaded obstacle.

**Where the plan starts.** In forward flight the plan starts at the *lead-in point*: where the
aircraft gets in `PLN_LEAD_S` (2.5 s) straight ahead at its ground velocity (rounded to 1 m/s,
`PLN_VEL_Q`, then to 1 m, as every lane does). The path flown goes there first, as a fly-by
point, then onto the first leg of the plan with a planned fly-by turn. While the aircraft is
still flying to a lead-in point, a new plan starts from that same point. The lead-in point is not
used (the plan starting from the present position, rounded to 1 m) out of forward flight, on the
ground, when it is inside a margin or the way there crosses one, or when it is not nearer than
the waypoint the plan goes to; and it is left out of the path flown when, by the time the plan is
done, the aircraft has passed it or slowed out of forward flight in the stopping hold below.

Why: a box kept close ahead (150 m at 20 m/s in the close-obstacle mission) is planned round
with a first leg 20-30 deg off the track. Planned from the present position, that leg starts
where the aircraft is, but the aircraft needs 2 s to roll to the planning bank (and the attitude
loop follows 0.35 s behind): it was flown up to 20 m off the leg, on the obstacle's side, beyond
the 10 m tracking allowance of the margin, and in 8 of 27 placements of the block it came within
15 m and stopped in the proximity hover (section 9). A second cause, in the lateral guidance,
added to it: before a small fly-by turn the L1 point was carried on round the turn's circle past
the turn's end (up to 90 deg), pulling the aircraft inside the turn; it now goes onto the next
leg (LLR-FCS-FMS-058), as HLR-FCS-125 says.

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
| OBSTACLE AHEAD (aural "obstacle ahead") | caution | a kept sensed obstacle lies on the ground track within the next 15 s (closer than 15 m beside its footprint, the aircraft lower than 15 m above its top, ground speed above 3 m/s); or the FMS is avoiding one (planning round it or holding short); or one was left out of the map; and for 3 s after, latched (section 7.1) | `advice/cas.ini` [OBSTACLE_AHEAD] |
| VISION FAIL (aural "vision fail") | caution | no valid voted report of a new picture for 1 s, once one has been seen, or 10 s (`FVS_START_MS`) after the first frame a lane's link received from the unit, accepted or refused: a unit that cannot see from its start, or whose every report is refused (another layout version, a corrupt link), is announced before take-off; latched (section 7.1) | `advice/cas.ini` [VISION_FAIL] |

| LIDAR FAIL (aural "lidar fail") | caution | no valid voted report of a new picture with the lidar bit for 1 s, once one has been seen, or once the unit's first report is 10 s old: the obstacle lidar failed, was switched off, or its reach for a 25 mm wire is short in the weather (HLR-FCS-361, [night-sensing.md](night-sensing.md)); latched as VISION FAIL. Not shown while no report at all is voted (`FLT_VIS_NO_REPORT`, 391: the unit silent, restarted or every report refused), when VISION FAIL alone tells the crew (HLR-FCS-363) | `advice/cas.ini` [LIDAR_FAIL] |

A unit that never sends a frame (not fitted, or fitted and dead from power-up: no configuration
tells the lanes which) gives no caution. VISION FAIL keeps everything kept and
every uploaded obstacle; the advice says that obstacles not on the map are no longer looked for.

**Once per obstacle (HLR-FCS-345).** OBSTACLE AHEAD comes on for an obstacle the crew has not
been told of: each kept obstacle carries a mark, set while the caution is on for it (it is ahead,
or it is the one the flight management avoids: the first the path crosses, `sen_box`). The mark
stays with the obstacle as its box grows, also into a new box for the same identity, and moves
with it when another is forgotten; a new obstacle starts without it, and one forgotten (2 km
away) and seen again is new. So a box that grows across the new path and the plan round it
again do not bring the caution back; a second obstacle does, even while the first is still in
view. More obstacles left out of the map than when the caution was last on bring it back too.
Once on, the caution stays on for any obstacle ahead, avoided or left out, and ends 3 s after
none is, as before. The CAS off-delay of HLR-FCS-336 (1 s) does not hide a repeat: the latch
keeps the caution off for at least 2 s, so any repeat comes at least 1 s after the caution has
left the list and is a new caution with its voice (section 9 measured one 11.7 s after the
first).

### 7.1 Debounce of the alerts and the stale-data timeouts (HLR-FCS-311)

A caution that comes on is heard: the aural sequencer sounds a caution's voice message once each
time it comes on unacknowledged ([sim/aural.h](../../sim/aural.h)). So each alert is a latch
(`latch_step`): it comes on when its condition comes, goes off only when its release condition
has held without a break for the release time, and stays on at least a minimum on-time and off at
least a minimum off-time.

| Alert | Comes on | Goes off | Minimum on | Minimum off | Hysteresis of the condition |
|---|---|---|---|---|---|
| OBSTACLE AHEAD | at once when an obstacle is ahead, the FMS avoids one, or one is left out of the map (`FVS_FLT_AHEAD`; the caution follows it alone) | 3 s after none of these holds (`FVS_AHEAD_HOLD_MS`) | 5 s (`FVS_AHEAD_MIN_ON_MS`) | 2 s (`FVS_AHEAD_MIN_OFF_MS`) | once ahead, the test goes on with the distance beside the footprint and the height above the top 5 m larger (`FVS_AHEAD_HYST_M`), the look 2 s longer (`FVS_AHEAD_HYST_S`) and the ground speed 1 m/s lower (`FVS_AHEAD_V_HYST`) |
| VISION FAIL | when the stale-data timeout below has run, 1 s (`FVS_FAIL_MS`) | once valid reports of new pictures have come at most 0.3 s apart (`FVS_FAIL_OK_MS`) for 2 s (`FVS_FAIL_CLEAR_MS`) | 5 s (`FVS_FAIL_MIN_ON_MS`) | 2 s (`FVS_FAIL_MIN_OFF_MS`) | set at a 1 s gap, cleared only by gaps of 0.3 s or less |
| LIDAR FAIL | as VISION FAIL, counting only reports with the lidar bit (`FVS_FLT_LIDAR`) | as VISION FAIL | 5 s | 2 s | as VISION FAIL |
| FLT_VIS_LINK, FLT_VIS_VOTE (maintenance) | after 0.5 s without an accepted report; after 1 s of disagreement | 2 s after (`FVS_HOLD_MS`) | none | none | |

However its input toggles, a caution sounds at most once in 7 s, and an input that toggles faster
than its release time sounds it once. The minimum off-time delays a new caution whose condition
lasts (by at most 1 s beyond the timeout for VISION FAIL, at most 2 s for OBSTACLE AHEAD); one
whose condition ends inside it is not announced (section 10). It acts on the caution only: the
flight management plans round a kept obstacle and holds short of it from the kept set, not from
the caution.

**Stale data.** Each layer has its own timeout, and none of them removes anything kept:

| Data | Stale when | Then |
|---|---|---|
| A report on a lane's link | its pictures more than 400 ms old (`FVS_AGE_MAX_MS`) | refused (FLT_VIS_REPORT) |
| A lane's link | no accepted report for 0.5 s (`FVS_LINK_MS`) | FLT_VIS_LINK; the lane offers no report after 150 ms (`FVS_FRESH_MS`); the other lanes' copies are voted |
| The voted reports | no valid report of a new picture for 1 s (`FVS_FAIL_MS`): silent, not valid, or stuck on one picture | VISION FAIL |
| The voted reports with the lidar bit | none for 1 s (`FVS_FAIL_MS`) | LIDAR FAIL |
| An identity being counted | not reported for 1 s (`FVS_DROP_MS`) | forgotten (a believed one: its slot freed, its box kept) |
| A kept box | never: it is not data that ages but an obstacle that was seen | kept until 2 km away (C2) |

The lane telemetry gives the number kept and followed, the flags (seen, VISION FAIL, OBSTACLE
AHEAD, last report valid, the cameras available, the lidar available, LIDAR FAIL: HLR-FCS-362)
and one kept box every 0.5 s in turn; the simulator gathers them into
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
`vision ghost 380 20` puts a false obstacle ahead for 20 s, and `vision blink 0.3 0.4` makes it
come and go at the persistence threshold (kept once, flown round once, one OBSTACLE AHEAD);
`cam fault left fail` blinds the unit (VISION FAIL, nothing kept is lost); `vision link all off`
and `vision link all ok` in turn every second sound VISION FAIL once.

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
| **C6** The crew knows when the protection is lost and when the aircraft turns or stops for a sensed obstacle. | VISION FAIL (also for a unit that never sees, and for one stuck on a picture), OBSTACLE AHEAD while avoiding, holding or with an obstacle on the track. The minimum off-times act only just after the same caution has ended: they delay it by at most 1 s (VISION FAIL) or 2 s (OBSTACLE AHEAD), or leave out a condition that ends inside them (section 7.1). | Scenarios "too dark to see" (VISION FAIL 10.1 s after switching on, on the ground), "camera failure in flight" (1.3 s), every avoidance (OBSTACLE AHEAD within 0.1 s of the plan); unit test "VISION FAIL keeps what is kept" (a picture frozen). |
| **C8** An input about a threshold neither makes a caution chatter nor changes the plan again and again. | The latches and hysteresis of section 7.1; belief has two confidence thresholds and is never taken back (section 4.2), so the kept set changes once. | Unit tests "a detection toggling at the thresholds" (a track in and out of the test 30 times: OBSTACLE AHEAD once; the reports failing at the timeout 18 times: VISION FAIL once; a close detection at the confidence threshold, coming and going for 40 s: the kept set changes once), "OBSTACLE AHEAD", "a first sighting much nearer than expected"; scenario "a detection and the unit toggling at the thresholds". |
| **C7** Avoiding a sensed obstacle creates no new hazard. | The same planner, margin and checks as for uploaded obstacles; the old path is flown while planning, and the aircraft holds short when the plan would not be ready in time; a failed plan holds a hover with FMS NO PATH. | Unit test "stop short while planning; no room in the map"; scenario "an obstacle appearing inside the stopping distance". |

What it does not claim: that every obstacle is found in time. The detection range falls in rain
and at low light, and in darkness the cameras cannot see at all (vision.md section 9): there the
obstacle lidar looks alone, and in fog with the lidar short or failed nothing looks
(night-sensing.md section 12); a real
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
| Hidden block (40 m square, 160 m high) on the route, clear noon | kept ≥ 250 m before it; clearance ≥ 20 m; OBSTACLE AHEAD; no VISION FAIL; lanes agree; landed < 3 m | kept 398 m from its near side; plan ready 0.1 s later; least speed 18.8 m/s; clearance 45.6 m (Linux 49.3 m); touchdown 2.1 m; no false box |
| The same in rain (cloud 600 m, 4 km visibility) | kept ≥ 200 m; the rest as above; no proximity hover | Windows build: kept 254 m; clearance 39.1 m; touchdown 1.7 m; one false box kept. Linux build: kept 260 m; clearance 39.1 m; touchdown 1.7 m; two false boxes kept, one at a time (before section 4.1: a false obstacle first reported 40 m ahead on the descent was kept and held the aircraft in the proximity hover 490 m short of the landing point; 15 false boxes kept, 8 at once) |
| The same at dusk (19:18) | kept ≥ 200 m; the rest as above | kept 365 m; clearance 38.4 m (Linux 36.7 m); touchdown 1.9 m; one false box kept |
| Too dark (19:36), on the ground | VISION FAIL 10 to 14 s after switching the unit on; nothing kept | VISION FAIL at 10.1 s; nothing kept |
| Hidden wall, 160 m high, with a 160 m gap from 10 m south of the route to 150 m north | a plan round a sensed obstacle; through the gap, ≥ 15 m from either end; clearance ≥ 15 m; landed | the southern half kept 468 m before it; a plan at once, ready 0.1 s later, no hold; through the gap 26 m north of the route (36 m from the southern end); clearance 30.9 m (Linux 25.7 m); touchdown 2.0 m |
| Block appearing 250 m ahead at 30 m/s (inside the 360 m stopping distance) | OBSTACLE AHEAD and a plan within 3 s; clearance ≥ 10 m; landed | kept, planned and OBSTACLE AHEAD 1.0 s after it appeared (217 m from it); held, least speed 27.1 m/s (Linux 23.9 m/s); clearance 41.3 m (Linux 29.4 m); touchdown 1.7 m |
| Left camera fails in cruise after a hidden block has been kept; an uploaded block beside the route | VISION FAIL within 2 s; kept and uploaded obstacles the same 5 s later in every lane; clearance ≥ 20 m; landed | VISION FAIL 1.3 s after the failure; 6 kept (the hidden block, the uploaded block seen too, and other boxes seen on the way), the same set 5 s later; the uploaded one unchanged; clearance 35.3 m (Linux 35.4 m); touchdown 1.9 m |
| False obstacle 350 m ahead for 0.25 s (`vision ghost`) | nothing kept; no plan; no OBSTACLE AHEAD; path unchanged; landed | in 30 reports (2 to 3 pictures); nothing kept; path unchanged; touchdown 2.0 m |
| False obstacle 380 m ahead for 20 s | kept; plan round it; OBSTACLE AHEAD; ≥ 20 m from its footprint; lanes agree; landed | kept, and a plan started, 0.3 s after it appeared; path ready 0.1 s later; 29.6 m from it; touchdown 1.8 m |
| Rain on the descent: a false obstacle (`vision ghost 40 300 50`) 40 m ahead at 20 m/s, at 50 % confidence, for the rest of the flight (the rain finding as a regression mission, the same on every platform) | found much nearer than expected; never kept; no proximity hover; landed | found much nearer than expected and held back (in 11 043 reports); touchdown 2.0 m; one other false box kept, 0.4 s into the run. Before section 4.1: kept, the proximity hover, no landing; 25 (Windows) and 29 (Linux) false boxes kept while hovering |
| A 30 m block 160 m high appearing with its near side 150 m ahead at 20 m/s on the descent, clear air (as from behind another obstacle) | found much nearer than expected and kept within 2 s; plan round it; clearance ≥ 15 m (`PLN_PROX_D`, no proximity hover); landed | found much nearer than expected; its centre about 150 m away, so no more pictures asked; its confidence above 60 %: kept and planned 1.0 s, OBSTACLE AHEAD 1.1 s after it appeared, as before section 4.1; clearance 28.0 m (Linux 23.2 m; 19.8 and 18.5 m before the lead-in point of section 6); touchdown 1.8 m (Linux 2.1 m) |
| The same, the block 8 m nearer along the route: the placement that stopped in the proximity hover on both builds before the lead-in point (below) | as above | kept 1.0 s after it appeared; clearance 26.2 m on both builds; touchdown 1.8 m (before: 10.7 m, the proximity hover, no landing) |
| A false obstacle 380 m ahead (`vision ghost 380 25 70`) blinking 0.3 s on, 0.4 s off (`vision blink 0.3 0.4`), about the persistence threshold; later the vision link of all three lanes off 1.2 s, on 0.6 s, six times, about the VISION FAIL timeout | kept; one plan; ≥ 20 m from its footprint; OBSTACLE AHEAD once; VISION FAIL once; two voice messages in all; no proximity hover; landed | kept; one planner job; 29.5 m from it; OBSTACLE AHEAD once, VISION FAIL once (the rule before HLR-FCS-311, on while no report for 1 s, would have come at each of the six gaps); two voice messages; touchdown 1.7 m |

**Placements of the close block** (`python tools/obstacle_sweep.py --exe <scenario binary>`):
the block appearing 150 m ahead on the descent, moved -8 to 8 m along the route by 2 m and -3,
0 and 3 m across it, 27 runs a build. A move of a few metres changes the pictures, the box the
lanes keep and the path planned round it, so the grid shows the clearance over boxes as they
really come out. "Before" is develop at 62b0af3; "after" adds the lead-in point and the
guidance correction of section 6:

| | Windows before | Windows after | Linux before | Linux after |
|---|---|---|---|---|
| Proximity hovers, no landing | 8 of 27 | 0 | 9 of 27 | 0 |
| Least clearance | 9.2 m | 22.2 m | 10.7 m | 22.8 m |
| 10th percentile | 10.7 m | 22.8 m | 11.2 m | 23.0 m |
| Median | 18.7 m | 23.8 m | 18.7 m | 23.6 m |

Every run that hovered had flown 13 to 20 m inside its planned path, against the margin's 10 m
tracking allowance. The changes of the other missions in the table above with the lead-in point,
Windows and Linux: clear noon -5.0 and -0.6 m, rain -2.9 and +6.7 m, dusk +5.1 and +4.2 m,
wall +0.3 and 0.0 m, block appearing 250 m ahead +14.1 and +2.2 m, camera failure -0.5 and
-0.4 m; the uploaded-obstacle missions of [obstacle-avoidance.md](obstacle-avoidance.md) are
unchanged to 0.1 m.

**With the NORMAL law of PR #95** (the numbers above were measured before it): the 27
placements give no proximity hover, least clearance 22.7 m (Linux 22.0 m), median 23.6 m (Linux
23.5 m). The missions' clearances, Windows (Linux): clear noon 46.3 m (50.6 m), rain 42.2 m
(36.4 m), dusk 34.8 m (40.5 m), wall 26.3 m (26.3 m), block appearing 250 m ahead 29.3 m (29.3 m),
camera failure 35.8 m (33.8 m), block appearing 150 m ahead 23.2 m (25.9 m), 8 m nearer 26.1 m
(23.4 m); every mission lands within 2.1 m and none stops in the proximity hover.

**Before and after section 4.1** (HLR-FCS-310) and the debounce (HLR-FCS-311), the eleven missions
that existed before on both builds, the same binaries but for the lanes' vision code (develop at
e4bb05e for "before"). The twelfth, the toggling one, passes on both builds after:

| | Windows before | Windows after | Linux before | Linux after |
|---|---|---|---|---|
| Missions passed | 10 of 11 | 11 of 11 | 9 of 11 | 11 of 11 |
| False boxes kept, all missions (the injected lasting one included) | 30 | 5 | 46 | 5 |
| Most false boxes kept at once | 8 | 1 | 8 | 1 |
| Proximity hovers, no landing | 1 (rain descent) | 0 | 2 (rain block, rain descent) | 0 |
| Real obstacles missed | 0 | 0 | 0 | 0 |
| Real obstacles kept later, or passed closer, than before | | none | | none |

False alarms fell from 30 to 5 and from 46 to 5, all the difference in rain; no real obstacle was
kept later or passed closer, including the block appearing 150 m ahead, which the rule found
much nearer than expected and believed after the usual persistence on its confidence. What a
longer persistence would have cost is in section 4.1. The debounce changed none of the eleven
missions' ranges, clearances or touchdowns (checked number by number on both builds).

**Alerts and plans.** How often each caution came, the voice messages the aural sequencer
(`sim/aural.c`) would have played, and the planner jobs lane A started, in each mission (Windows;
Linux the same but where noted):

| Mission | OBSTACLE AHEAD | VISION FAIL | Voice messages | Planner jobs |
|---|---|---|---|---|
| Hidden block, clear noon | 1 (Linux 2: 63.9 s, 75.6 s, before HLR-FCS-345) | 0 | 1 (Linux 2) | 4 (Linux 5) |
| Hidden block, rain | 1 | 0 | 1 | 5 (Linux 3) |
| Hidden block, dusk | 1 | 0 | 1 | 3 (Linux 5) |
| Hidden wall with a gap | 1 (Linux 2, before HLR-FCS-345) | 0 | 1 (Linux 2) | 5 (Linux 4) |
| Block appearing 250 m ahead | 1 | 0 | 1 | 2 |
| Camera failure | 1 | 1 | 2 | 4 |
| Brief false obstacle; rain descent | 0 | 0 | 0 | 0 |
| Lasting false obstacle | 1 | 0 | 1 | 1 |
| Block appearing 150 m ahead | 1 | 0 | 1 | 2 (Linux 1) |
| The same, 8 m nearer | 1 | 0 | 1 | 2 |
| Toggling | 1 | 1 | 2 | 1 |

A real obstacle's box grows as more of it is seen (the clear-noon block: 13 versions of the kept
set in 9 s), and the flight management plans again only when a grown box crosses the path: 2 to
5 jobs, none of them for a box that came and went. The second OBSTACLE AHEAD of the clear-noon
and wall missions on Linux was such a plan: the caution had ended, the box grew across the new
path and the flight management planned again; the caution came again, 11.7 s after the first.
The crew alert off-delay of HLR-FCS-336 (1 s, pull request #98) could not have hidden it: the
latch keeps the caution off for at least 2 s, so a repeat comes after the caution has left the
list (unit test "OBSTACLE AHEAD" checks the two times). Measured again on Linux (gcc 13) at
4223b90 (just before #98) and 887e02f (with it), counting the latch's own edges as well as the
caution's: both missions come on once in both, the latch itself once (clear noon on at 63.9 s,
off at 75.8 s; the wall 61.2 s to 77.9 s), so the later code no longer meets the repeat in these
missions, and the off-delay is not why. HLR-FCS-345 removes it where it is met: the caution is
tied to the obstacle (section 7), so the plan round a grown box no longer brings it back; the
unit test "OBSTACLE AHEAD" plays the sequence (the same obstacle ahead and avoided again after
the caution ended, then grown: no caution; a second obstacle: the caution). With it, both
missions on Linux and every mission on Windows still come on once.

**The lanes' code on the evaluation's reports** (`vis_eval` section 5: the evaluation of
[vision.md](vision.md) section 9 with `fcs_vis.c` run on every report as one lane alone would,
the rule before counted alongside):

- **Approaches** (section 1 of the evaluation: four targets, three speeds, five weathers and
  lights, the pictures at dusk not valid): of the 48 with a report, the target believed at the same range as before in all 48.
- **False detections** (section 3: 52 min of flight without obstacles):

| Ground and light | Flight time | Identities reported | Believed before | Believed now | Of them much nearer than expected |
|---|---|---|---|---|---|
| flat ground, clear noon | 12 min | 3 | 2 | 2 | 0 |
| hills: clear noon, sunset, dusk, haze | 32 min | 0 | 0 | 0 | 0 |
| hills, rain | 8 min | 7 | 7 | 5 | 2 |

- **Obstacles appearing ahead** (as from behind another, 30 m above flat ground: mast, tower,
  building and wall, at 20 and 30 m/s, their near side 150 or 100 m ahead when they appear, clear
  and rain: 32 cases): every one believed. Appearing 150 m ahead, at the same range as before in
  15 of 16 (the building in rain at 30 m/s, 126 m instead of 129 m); appearing 100 m ahead, one
  picture later in all 16 (at 20 m/s 84 m instead of 86 m, at 30 m/s 76 m instead of 79 m; the
  wall in rain at 20 m/s 86 m instead of 88 m).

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

- **The lead-in point is straight ahead.** It is taken along the ground velocity: a plan started
  in a turn puts it on the tangent, and the aircraft rolls out toward it (at 30 m/s and 20 deg of
  bank it is some 11 m off the turn's arc). The way there is checked against the margins, as is
  the point itself.
- **False obstacles in rain are still kept when they are first seen far enough off.** Of the
  evaluation's rain flight (7 false obstacles in 8 minutes), the two first seen much nearer than
  expected are held back; the others, first seen beside the heading, beyond 200 m or behind, are
  kept after the usual persistence and flown round, which costs detours and holds, not safety.
  Rain's false obstacles all came at 45 to 50 % confidence, so asking 60 % of every sighting
  would remove them too. It is not asked: far off, the usual persistence costs no room, and a
  thin obstacle's confidence stays about 60 % (the mast in clear air: 60, 70, 66, 60, 59 %; a
  second identity the unit gave the mast in rain, 41 and 37 %), so a far one could be kept late.
- **What the close-sighting test does not know.** It has no measure of the visibility: in clear
  air the unit sees to 380 m and more, but only a first sighting inside 200 m (`FVS_SEE_M`, the
  worst valid weather) is asked for more. It does not know what hides what: an obstacle that
  comes from behind another or over a crest is asked for the confidence and, inside 130 m, one
  or two more pictures; one that the unit sees only now and then (thin, in rain) may stay below
  60 % and not be believed, as without the vision computer. It does not model the picture's height: an obstacle below the picture
  counts as in view. A lane restarted less than 1.5 s ago has no record of its way and asks
  nothing more; its kept set may differ from the others' for a while (FLT_VIS_VOTE).
- **Reports of what is out of view.** The unit's map holds what it has seen and can give an old
  sighting a new identity out of view, even behind the aircraft; not in view, it is not much
  nearer than expected and is kept after the usual persistence.
- **The proximity hover is the crew's to end** (section 6), also for a sensed box the unit no
  longer reports: releasing it would need the unit to report places seen free, which the report
  does not carry.
- **OBSTACLE AHEAD is once per obstacle** (section 7). What it does not tie to an obstacle: an
  obstacle forgotten and seen again is new; the obstacle the flight management avoids is taken
  from its map, made from the kept set of the last version it read, so while a plan runs a set
  that has since dropped an obstacle (2 km away, or the farthest when full) can name another for
  a few steps; an obstacle beyond the map's room counts as not told. A condition that comes and
  goes inside a minimum off-time is still not announced at all (a plan done in one step just
  after the caution ended; a link that fails for 1 to 2 s just after VISION FAIL ended), and
  VISION FAIL can come again for the same unit after its minimum off-time.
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
