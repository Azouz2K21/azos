# The vision computer: obstacles seen by the forward cameras

The aircraft flies routes planned round the obstacles it was told of (the MISSION map). The
vision computer looks for the ones nobody told it about. It takes the pictures of the forward
stereo camera pair ([camera.md](camera.md)), finds what stands up out of the ground ahead,
follows it from picture to picture, and sends the three lanes of the flight control computer a
report of the obstacles it is sure of, many times a second, with everything they need to check
it. The lanes decide themselves what to do with it.

This note explains where the vision computer runs and why, each step from the two pictures to
the report and the reasons for its numbers, how it checks itself, what it measured on rendered
pictures with known truth, its limits, and how to try it.

**The rules.** The vision computer works only on the simulator's own rendered pictures (sim/
cam_render.c: terrain grid, obstacles, weather, time of day). No map, satellite or aerial imagery
is ever used, and the Unreal image generator is not involved. Every algorithm is classic,
explainable geometry and counting, with bounded work; there is no learned model (section 11).

| Part | Files |
|---|---|
| Application (airborne, DAL C) | `apps/vision/src/*.c`, `apps/vision/include/*.h` |
| Its constants | `params/vision.ini` ([parameters.md](parameters.md)) |
| Its faults | `faults/vision.ini` ([fault-catalogue.md](fault-catalogue.md)) |
| Hardware interface | `hal/include/hal_vision.h`, `params/hal_vision.ini` |
| Report: layout, CRC, checks | `hal/include/hal_vis_report.h`, `hal/drivers/vis_icd.c`, [avionics-buses.md](../icd/avionics-buses.md) section 12 |
| Simulated unit (test equipment) | `sim/vision_unit.c`, `sim/vision_unit.h`, `params/sim_vision.ini` |
| Camera window: boxes and list | `groundstation/js/camera_view.js`, `groundstation/camera.css` |
| Requirements | HLR-VIS-001 to HLR-VIS-043, HLR-HAL-100 and HLR-HAL-101 in [SRS-HLR.md](../do178c/SRS-HLR.md); the obstacle lidar and the choice of sensors: HLR-VIS-050 to HLR-VIS-059 ([night-sensing.md](night-sensing.md)) |
| Tests | `tests/unit/test_vision.c`, `tests/scenarios/test_vision_flights.c` |
| Evaluation | `tests/eval/vis_eval.c` (`make vision-eval`), section 9 |

![The camera window with the vision computer's report: a hidden tower and a hidden block in
front of an uploaded wall, each with its box, identity and range, and the list of reported
obstacles under the picture](../images/vision-camera-window.png)

## 1 Where it runs, and why there

The vision computer is **a unit of its own**: a processor module running AZOS with the
application `apps/vision`, two camera inputs with a frame grabber, the calibration memory of the
camera pair, receivers on the navigation data of two sensor installations, and one RS-422
transmitter to each lane. It is not part of the three lanes.

Why not in the lanes:

- **The work.** One picture pair is about 12 ms of a desktop processor's time, ten times a
  second. The lanes' frame (P0 to P3, 80 Hz) has no room for that beside the control laws, and
  three copies of it would buy nothing: there is one camera pair.
- **The level.** A missed obstacle or a false one is at worst Major (FHA F12, FC23 and FC24):
  DAL C. The lanes are DAL A. Mixing the two on one processor would need the partitioning to
  carry the argument (FHA open item 5); a unit of its own keeps the vision software's faults out
  of the lanes by construction.
- **Distrust.** The lanes treat the vision computer as a sensor: they check every report (CRC,
  counter, age, plausibility, persistence) and vote what they accepted over the CCDL. The vision
  computer cannot command anything; the worst it can do is report wrongly, and the lanes are
  built to survive that ([sensed-obstacles.md](sensed-obstacles.md)).

The simulator runs it as **a fourth AZOS instance** (`sim/vision_unit.c`), on the same
backplane tick as the lanes, with its own HAL (cameras, navigation, links), its own watchdog and
its own fault log. Its configuration (HLR-VIS-001):

| Partition | DAL | Ticks of every minor frame | Processes |
|---|---|---|---|
| P0 SENSE | C | 0-8 | input (tick 0); step 1 to 8 (ticks 1-8), one release of picture work each |
| P1 REPORT | C | 9 | report (tick 9 of the first minor frame of every major frame: 40 Hz) |

The tick is 625 us, a minor frame 6.25 ms, a major frame 25 ms. A sampling port carries the
sensing partition's result to the report partition. The report partition runs whatever the
sensing partition does: if the sensing stops, hangs or falls behind, the report says so within
two reports (the PACE bit, section 8), and the lanes learn it at once.

## 2 Inputs

- **Cameras** ([camera.md](camera.md)): two monochrome 480 x 270 cameras 2.0 m apart, 51 deg
  wide (focal length 500 px), exposed together ten times a second; each picture arrives 60 ms
  after its exposure with its frame counter and exposure time. Their calibration (pinhole
  model, two radial and two tangential distortion terms, place and turn of each camera on the
  aircraft) is read from the camera pair's memory at start.
- **Navigation, installations 1 and 2.** Attitude (roll, pitch, true heading), position
  (WGS-84), altitude and velocity, and radar height, each with validity, read every minor
  frame. The vision computer uses source 1 when both have everything and agree (roll and pitch
  within 2 deg, heading 3 deg, position 30 m, height the larger of 10 m and 10 %), the one that
  has everything when only one has, and none when they disagree (HLR-VIS-004): two sources that
  disagree cannot be told apart, and a wrong attitude or height puts the ground where it is not.
  The simulated sources carry their own errors (roll 0.10 and -0.08 deg, pitch -0.06 and
  0.09 deg, heading 0.25 and -0.30 deg, position 1.8 and 2.2 m).
- **Navigation at the exposure** (HLR-VIS-003): a picture is 60 ms or more old when it arrives,
  and the aircraft has moved and turned. The input process keeps the last 64 readings of each
  source and interpolates the attitude, position and height at the exposure.

## 3 Rectification

Matching works along picture rows, so the two pictures must be made to look as if taken by two
ideal cameras side by side: the same focal length (500 px), rows parallel to the line between
the optical centres, no distortion (HLR-VIS-010). From the two calibrations the vision computer
builds, once, a table of where each rectified pixel comes from in each camera's picture; each
picture is then resampled with bilinear interpolation, 30 rows a release. Rectified axes: x
along the baseline, z the mean of the two optical axes made square to x, y down. The lens model
is the simulator's own, so the table agrees with the renderer to 0.0000 px (unit test); a real
pair would bring its calibration error here, and the alignment check (section 8) is there for
when the cameras move.

## 4 Stereo: from the two pictures to distances

For each pixel of the left picture the matcher finds the shift (disparity, d) at which a 9 x 9
window round it best matches the right picture on the same row (HLR-VIS-020). Distance is
Z = f B / d = 1000 px m / d: 2 px is 500 m, 10 px is 100 m.

- **Prefilter.** Both pictures go through a horizontal Sobel filter, limited to +-31 grey
  levels. Matching on gradients instead of brightness takes away the difference in exposure
  between the cameras and the slow shading of the sky and the ground.
- **Cost.** Sum of absolute differences over the 9 x 9 window, computed a row at a time with
  running sums, so the work of a row is fixed: window x width x disparities additions, whatever
  the pictures show.
- **Three sizes.** Near things have large disparities and far things small ones; searching all
  of them at full size would cost 68 disparities on every pixel. Instead the quarter-size
  pictures (120 x 68) search 18 disparities (full-size 0-68 px, kept for 24-68 px: 42 m to
  15 m), the half size (240 x 135) 14 (kept for 6-26 px: 167 m to 38 m) and the full size 8
  (0-7 px: beyond 125 m), the coarser first and kept. The full size, where every tenth of a
  pixel counts, is where the far obstacles are.
- **Sub-pixel.** A parabola through the costs round the best gives the disparity to a
  sixteenth of a pixel. Measured on the rendered pictures against the renderer's truth: on
  obstacles 94 % of the pixels within 0.5 px, 99 % within 1 px, median error 0.16 px; on the
  ground up to 200 m 84 % within 1 px, median 0.18 px (unit test "stereo disparity against the
  rendered truth").
  The distance error is Z^2 / 1000 x the disparity error: with 0.17 px, 1.7 m at 100 m, 27 m at
  400 m, 110 m at 800 m.
- **Refusals.** An unreliable disparity is worse than none, because it makes a false
  obstacle. A pixel gets none when its window has too little texture (`VIS_TEX_MIN`), the best
  cost is too large for that texture (`VIS_SNR_*`), the best is at the end of the search (the
  match may lie beyond it; at the picture's left border the search is cut short and the pixel
  is refused unless the match lies inside it), a second best more than one pixel away is nearly
  as good (`VIS_UNIQ_*`, repeated texture), or the right picture's own best match points back
  more than one pixel away (left-right check, occlusions).
- **Near-horizontal edges (the aperture problem).** On an edge slanted by an angle a from the
  horizontal, a vertical misalignment dy of the two pictures moves the match along the row by
  dy / tan a: a tenth of a pixel gives 0.6 px on an edge at 10 deg, 3 px at a distance of
  400 m. The slanted horizon in a turn and the far ground (whose texture the perspective
  squeezes into streaks along the rows) did exactly that in the first evaluation: small false
  obstacles 250 to 450 m ahead at about the aircraft's height. The left picture therefore has a
  third picture, the edge direction: per pixel |vertical Sobel| - 2 x |horizontal Sobel|,
  limited to +-31 (`VIS_HZ_K`). It is summed over the window like the texture, and a window
  whose sum is above 0 (`VIS_HZ_MAX`: edges within 27 deg of the horizontal outweigh the rest)
  gets no disparity. Isotropic texture and vertical edges sum well below 0. The cost: about a
  third of the ground pixels within 200 m are no longer matched (their foreshortened texture is
  mostly such edges), and the roof line of a building is not matched, its walls are. The unit
  case "windows on near-horizontal edges refused" shows a 10 deg edge with half a pixel of
  misalignment: without the check every match on it is 2 px or more off (the truth is 0), with
  it none is given.

## 5 Ground removal and sightings

Most of every picture is ground. With the roll, pitch and height of the fix, each matched
pixel's ray is turned into level axes and its point placed in space (HLR-VIS-021): forward
distance, place to the right, and height above the flat ground under the aircraft. It stands
above the ground when it is higher than 3 m + 3 % of its distance + the height that 0.35 px of
disparity error makes at its distance; the 3 % lets the ground rise and fall ahead, the last
term keeps the far ground (where 0.35 px is many metres) from rising out of the tolerance. Pixels
more than 60 m above the camera are left out (cloud edges, mismatches in the sky; the planner
climbs over anything that high anyway).

The pixels above the ground are gathered into a table of 640 level directions by 72 bins of
disparity (HLR-VIS-022). A run of at least 6 pixels at about the same distance in one direction
is a **sighting**: its distance (the mean of its pixels), the sigma of that distance (the
matcher's error at that disparity), its top and bottom, and whether its top was in the picture
(an obstacle that reaches out of the top of the picture has an unknown top: OPEN). One
mismatched window spreads over a few pixels; a real obstacle shows many at one distance.

**Floating sightings.** Obstacles stand on the ground: a real one reaches down to its foot, or
out of the bottom of the picture when the aircraft is high and close. The nearest sighting of a
direction is dropped when its lowest pixel is more than 10 m + 3 % of its distance above both
the ground and the ray of the picture's lower border in that direction (the border reaches the
ground when the aircraft is low or the ground is near, and stays above it when the aircraft is
high and close to a tall thing). These were the false detections of the first evaluation: the
far, faint ground just below the horizon, given a disparity of several pixels, seen as small
boxes 250 to 400 m away a few metres below the aircraft's own height. Judging against the
picture's border rather than the lowest matched pixel matters where the near ground is smooth
and matches nothing. The 3 % is the ground tolerance's own slope (a crest up to that hides an
obstacle's foot); 10 % let the phantoms of a flight 30 to 50 m above the ground through, and a
smaller fixed part (5 m) refused real obstacles.

## 6 The obstacle map, obstacles and their identity

One picture's distances at long range are uncertain; a map gathers the evidence of many pictures
taken from different places (HLR-VIS-030).

- **The map.** 512 x 512 cells of 4 m (2 km square) fixed to the ground, the window moving
  with the aircraft (a ring: rows and columns it leaves are emptied and reused). Each cell has
  evidence (0 to 240), a top above mean sea level, and an open flag.
- **Sightings add.** Each sighting adds 40 to the cells along its line of sight, from sigma
  before to sigma after it (at most 40 m): the near face of an obstacle far away is spread
  towards the aircraft as well as away, and is found early rather than late. The top of a cell
  follows its sightings.
- **What is seen through is cleared.** A cell in view that the camera saw through (more than
  the sighting's error nearer than the nearest sighting in its direction) loses 40; a cell in
  view in a direction with nothing in it loses 10 up to 300 m; a cell hidden behind a sighting,
  or out of view, loses 8 a picture. So a mismatch is forgotten in one or two pictures, while an
  obstacle that goes out of view (in a turn, or below the picture as the aircraft comes close) is
  kept for about 2 s.
- **Obstacles.** Cells with evidence of at least 120 (or 60 when they were part of an obstacle
  last time) are joined into groups when within two cells of each other, and each group becomes
  a box on the ground: of 12 directions the one with the smallest area, widened by a cell's
  reach (HLR-VIS-031). At most 8, the nearest first. The box's near side is the safe side of the
  truth (section 9).
- **Identity.** Each obstacle takes the identity of the nearest obstacle of the picture before
  whose centre is within its size plus 12 m, the largest obstacles first (a fragment that splits
  off an obstacle does not take its identity), or a new one.
- **Stable only** (HLR-VIS-032). An obstacle is reported after 3 pictures with the same
  identity (0.3 s), and only when its near side is within 400 m: beyond, 0.17 px is more than
  27 m and the edges of near obstacles give phantoms; 400 m is enough to stop from 41 m/s.
  Farther obstacles stay in the map and are reported when they come within 400 m.

## 7 Work in bounded releases

The picture work is cut into releases of fixed work (HLR-VIS-002), each done by one step
process in its tick, whatever the pictures show; the time of a release and the number a picture
needs are therefore known beforehand, not hoped for:

| Stage | Work of one release | Releases a picture |
|---|---|---|
| RECT | rectify 30 rows of both pictures, check the pictures | 9 |
| PRE | prefilter 68 rows | 4 |
| ALIGN | 4 alignment patches | 6 |
| PYR | one step of the smaller pictures | 5 |
| MATCH | 6 rows (full and half size) or 17 rows (quarter size) | 70 |
| CELLS | place 68 rows of disparities in the table | 4 |
| PLACE | move the map with the aircraft | 1 |
| SIGHT | 160 directions of sightings into the map | 4 |
| FADE, LABEL, GROUP | 128 map rows each | 12 |
| | | **115 of the 128** in 100 ms |

Eight step releases a minor frame give 128 in the 100 ms between pictures: a picture is always
finished before the next one comes. The input process takes the newest pair when the pipeline is
idle; a pair that arrives while one is in work is skipped (counted as dropped). The time of each
release is measured in section 9.

## 8 Checks and the report status

The vision computer says when it cannot see, rather than reporting an empty sky:

| Check | How | Status bit |
|---|---|---|
| Camera lost | no new picture for 300 ms | CAM_L, CAM_R |
| Frozen picture | every 7th pixel the same as in the camera's last picture | CAM_L, CAM_R |
| Blinded | the spread of those pixels below 3 grey levels | CAM_L, CAM_R |
| Pair | the two pictures' frame counters differ: not worked | CAM_L, CAM_R |
| Alignment | 24 textured 9 x 9 patches of the left picture searched in the right picture 6 rows up and down: more than half of at least 6 tested match best 2 or more rows away | ALIGN |
| Calibration | not read, other picture size, focal length not positive, centres closer than 0.1 m | ALIGN |
| Navigation | the source choice of section 2; no reading round the exposure | NAV |
| Pace | the sensing partition's message fresh and its pictures at most 400 ms old | PACE |

A camera check and the alignment check fail after 2 bad pictures in a row and pass again after
3 good ones (HLR-VIS-013). VALID is set when all five are; the lanes use the obstacles only then.
A picture that fails a check is not worked further: no picture that cannot be trusted reaches
the map. Every fault is recorded in the unit's AZOS fault log when it is first detected
(`faults/vision.ini`). The alignment check catches a camera turned about the two axes that move
the rows; a turn about the vertical axis shifts every disparity alike and is not caught
(section 12).

## 9 Evaluation

`tests/eval/vis_eval.c` (`make vision-eval`, about 20 minutes on this desktop; `--quick` for a
short run) runs the vision pipeline alone, picture by picture, on the simulator's rendered pictures
with the renderer's truth: no lane, no planner. It flies the camera along set paths through set
scenes and compares every report with where the obstacles really are. What follows is its output
of one full run (52 250 picture pairs), then what it says. The conditions: clear (noon, cloud
at 1500 m), rain (cloud at 600 m, 90 % cover, 4 km visibility), haze (1.5 km visibility), sunset
(19:00) and dusk (19:36), as `env` commands of the simulator. Its section 5 runs the lanes' own
code on the same reports (what they believe, and obstacles appearing close ahead); those numbers
are in [sensed-obstacles.md](sensed-obstacles.md) section 9.

Rendered pictures (sim/camera.c: 480 x 270, 2 m baseline, 10 frames/s, sensor noise as built); navigation of source 1 with its errors (roll 0.1, pitch 0.06, heading 0.25 deg, position 1.8 m).

### 9.1. Detection range

Range (m, to the obstacle's true near side) at the exposure of the first picture whose report holds the obstacle, and in brackets at which the map first held it for 3 pictures (what the report would give without its range limit): approaches from 700 m, 30 m above flat ground, heading wandering by 0.4 deg and pitch by 0.5 deg. Reports are limited to obstacles whose reported near side is within 400 m (VIS_RPT_RANGE_MAX_M); the reported near side is nearer than the true one (section 2), so the first report comes beyond 400 m. At the lanes the report arrives about 0.19 s after the exposure: subtract the speed times that. "-": not reported before 30 m; "not valid": most pictures failed the picture check (no contrast), so the reports said the vision computer could not see (VISION FAIL at the lanes). Values near 700 m mean found from the start.

| Obstacle | Speed | clear | rain | haze | sunset | dusk |
|---|---|---|---|---|---|---|
| mast 1 m, 40 m high | 10 m/s | 379 (691) | 355 (355) | 443 (583) | 357 (357) | not valid |
| mast 1 m, 40 m high | 30 m/s | 505 (652) | 334 (334) | 457 (574) | 364 (364) | not valid |
| mast 1 m, 40 m high | 50 m/s | 520 (615) | 330 (330) | 425 (580) | 350 (350) | not valid |
| tower 6 m, 50 m high | 10 m/s | 463 (678) | 414 (477) | 453 (694) | 426 (587) | not valid |
| tower 6 m, 50 m high | 30 m/s | 481 (679) | 403 (466) | 451 (673) | 415 (568) | not valid |
| tower 6 m, 50 m high | 50 m/s | 470 (650) | 405 (410) | 495 (675) | 430 (570) | not valid |
| building 20 m, 30 m high | 10 m/s | 495 (659) | 349 (349) | 511 (592) | 449 (590) | not valid |
| building 20 m, 30 m high | 30 m/s | 526 (625) | 346 (346) | 493 (577) | 451 (523) | not valid |
| building 20 m, 30 m high | 50 m/s | 490 (605) | 325 (325) | 495 (555) | 445 (470) | not valid |
| wall 100 m, 40 m high | 10 m/s | 509 (696) | 357 (357) | 477 (691) | 470 (690) | not valid |
| wall 100 m, 40 m high | 30 m/s | 550 (688) | 319 (319) | 493 (667) | 451 (667) | not valid |
| wall 100 m, 40 m high | 50 m/s | 535 (675) | 235 (235) | 485 (650) | 495 (675) | not valid |

Approaches with a report: 48; pictures in which none of the identities on the target went on from the picture before: 4; pictures in which the target, once reported, was not: 19; pictures in which it was reported as more than one box: 1620.

### 9.2. Position and size errors

Every picture of the approaches above whose report holds the target, by obstacle and range, all speeds and conditions together. The target's boxes (it may be reported as more than one) are taken together. Near side: reported minus true (negative: reported nearer, the safe side). Centre across: of the boxes' extent across the line of sight. Width: reported minus true across the line of sight. Top: reported minus true. "Contained": the boxes cover the obstacle's width and do not start beyond its near side.

| Obstacle | Range | Pictures | Near side median / 5 % / 95 % | Centre across median / 95 % abs | Width median / 95 % | Top median / 95 % abs | Contained |
|---|---|---|---|---|---|---|---|
| mast 1 m, 40 m high | 0-100 m | 420 | -9 / -21 / -5 m | +1.6 / 1.6 m | +7 / +7 m | +1.0 / 6.0 m | 100 % |
| mast 1 m, 40 m high | 100-200 m | 616 | -21 / -41 / -9 m | +1.6 / 1.6 m | +7 / +11 m | +1.0 / 12.2 m | 100 % |
| mast 1 m, 40 m high | 200-300 m | 612 | -17 / -45 / -9 m | +1.6 / 1.6 m | +7 / +11 m | +0.5 / 14.5 m | 100 % |
| mast 1 m, 40 m high | 300-400 m | 387 | -29 / -93 / -5 m | -0.4 / 1.6 m | +7 / +11 m | +1.0 / 15.2 m | 95 % |
| tower 6 m, 50 m high | 0-100 m | 420 | -5 / -13 / -5 m | +1.6 / 3.6 m | +10 / +10 m | +2.0 / 2.8 m | 88 % |
| tower 6 m, 50 m high | 100-200 m | 616 | -13 / -21 / -9 m | +1.6 / 1.6 m | +10 / +10 m | +1.5 / 16.8 m | 100 % |
| tower 6 m, 50 m high | 200-300 m | 612 | -21 / -45 / -13 m | -0.4 / 1.6 m | +6 / +14 m | +1.5 / 6.2 m | 100 % |
| tower 6 m, 50 m high | 300-400 m | 612 | -37 / -73 / -17 m | -0.4 / 1.6 m | +6 / +14 m | +2.5 / 6.0 m | 88 % |
| building 20 m, 30 m high | 0-100 m | 420 | -25 / -41 / -9 m | -0.4 / 1.6 m | +8 / +12 m | +0.2 / 8.0 m | 100 % |
| building 20 m, 30 m high | 100-200 m | 616 | -25 / -45 / -9 m | -0.4 / 1.6 m | +8 / +12 m | +0.2 / 6.5 m | 99 % |
| building 20 m, 30 m high | 200-300 m | 612 | -29 / -65 / -9 m | -0.4 / 10.4 m | +8 / +16 m | -0.2 / 39.8 m | 85 % |
| building 20 m, 30 m high | 300-400 m | 531 | -49 / -101 / -21 m | -0.4 / 8.5 m | +8 / +16 m | +0.2 / 6.0 m | 88 % |
| wall 100 m, 40 m high | 0-100 m | 420 | -25 / -89 / -9 m | +1.6 / 2.4 m | +16 / +20 m | +1.0 / 2.2 m | 100 % |
| wall 100 m, 40 m high | 100-200 m | 616 | -25 / -97 / -13 m | +1.6 / 3.5 m | +16 / +31 m | +0.8 / 13.0 m | 98 % |
| wall 100 m, 40 m high | 200-300 m | 600 | -45 / -101 / -13 m | +1.6 / 3.6 m | +20 / +34 m | +0.5 / 5.8 m | 96 % |
| wall 100 m, 40 m high | 300-400 m | 524 | -97 / -141 / -37 m | -0.4 / 49.5 m | +28 / +53 m | +0.8 / 7.0 m | 91 % |

### 9.3. False detections

Flights without obstacles, 25 m/s, 30 to 90 m above the ground (following it), turning at up to 3 deg/s, climbing and descending, rolling up to 12 deg. A false detection is an obstacle reported (any identity, counted once); its time is the pictures in which one was reported. Pictures worked: those that passed the picture checks and went into the map (the others make the reports not valid).

| Ground and light | Flight time | Pictures worked | False obstacles | Per flight hour | Pictures with one |
|---|---|---|---|---|---|
| flat ground, clear noon | 12 min | 100 % | 3 | 15.0 | 3.71 % |
| hills, clear noon | 12 min | 100 % | 0 | 0.0 | 0.00 % |
| hills, sunset | 8 min | 100 % | 0 | 0.0 | 0.00 % |
| hills, dusk | 4 min | 0 % | 0 | 0.0 | 0.00 % |
| hills, rain | 8 min | 100 % | 7 | 52.5 | 17.73 % |
| hills, haze | 8 min | 100 % | 0 | 0.0 | 0.00 % |
| all | 52 min | | 10 | 11.5 | |

### 9.4. Processing time

This computer's processor time (the thread's own, without the time the operating system gave to other programs) for the whole work on one picture pair (52250 pairs): median 11.7 ms, 95 % 14.8 ms, largest 20.5 ms (wall clock: median 11.8 ms, 95 % 25.3 ms, largest 305.6 ms); pictures come every 100 ms. Releases of the step processes per pair: at most 115 of the 128 the schedule has in 100 ms (8 a minor frame). One release: mean 102 us, largest 630 us against the 500 us budget of a step process (VIS_BUDGET_STEP_US); releases over 300 us: 7511, over 400 us: 178, over 500 us: 20 of 5310316 (by the wall clock: largest 285985 us, 41260 over 500 us).

Processor time of one release, by stage:

| Stage | Releases | Mean | Largest | Over budget |
|---|---|---|---|---|
| rect | 470250 | 97 us | 230 us | 0 |
| pre | 182900 | 225 us | 443 us | 0 |
| align | 274350 | 27 us | 254 us | 0 |
| pyr | 228625 | 76 us | 453 us | 0 |
| match | 3200750 | 130 us | 422 us | 0 |
| cells | 182900 | 44 us | 630 us | 20 |
| place | 45725 | 7 us | 241 us | 0 |
| sight | 181204 | 34 us | 139 us | 0 |
| fade | 181204 | 7 us | 135 us | 0 |
| label | 181204 | 7 us | 150 us | 0 |
| group | 181204 | 6 us | 134 us | 0 |

### 9.5. What it says

- **Range.** In clear air an obstacle is first reported 380 to 550 m before its near side (the
  report limit is 400 m to the reported near side, which comes early: section 2 of the table).
  Rain cuts that to 235 to 415 m, haze hardly changes it, sunset light little. A 1 m mast is found
  as far as a building. The lanes need a few pictures of their own before they act on it, and
  the report reaches them about 0.2 s after the exposure.
- **Too dark.** At 19:36 every picture fails the picture check (no contrast): the reports say
  NOT VALID and the lanes show VISION FAIL. There is no night capability.
- **Errors.** The near side is reported early (negative: the safe side): a median of 5 to 50 m,
  up to 140 m for the 100 m wall at 300 to 400 m. The box is 6 to 28 m wider than the obstacle
  (median), the top within a few metres (95 %: 2 to 40 m). The boxes hold the obstacle in 85 to
  100 % of the pictures; where they do not, it is mostly the near side of a wall seen obliquely
  at long range. A long wall is often reported as several boxes side by side (1620 pictures).
- **False detections.** None over hills at noon, at sunset or in haze in 28 minutes; 3 over flat
  ground at noon in 12 minutes (15 per flight hour), 7 over hills in rain in 8 minutes (52.5 per
  flight hour, in 18 % of the pictures): 11.5 per flight hour over all 52 minutes. Most last one
  or two pictures, which the lanes' persistence removes; those that last are flown round.
- **Time.** A picture pair costs a median 11.7 ms of processor time (95 %: 14.8 ms, largest
  20.5 ms) against the 100 ms between pictures. No step process went over its 500 us budget in
  processor time except 20 releases of the map's cell update (largest 630 us) in 5.3 million.
  The wall-clock figures in brackets include the time the shared desktop gave to other programs.

## 10 The simulated unit (test equipment)

`sim/vision_unit.c` is test equipment, not airborne software: it has no HLRs. Its requirements
are these (TE-VIS); the low-level ones are named in the comment of the function that meets each.

| ID | Requirement | Verified by |
|---|---|---|
| TE-VIS-001 | The simulator shall run the vision computer as an AZOS unit of its own on the backplane tick, with its own HAL, watchdog and fault log, powered with the cameras; a unit that does not start shall be reported and stay off. | scenario `calibration memory and power` |
| TE-VIS-002 | Its HAL shall give the calibration of each camera as built, the frame grabber's newest picture with its exposure on the unit's clock, the navigation of two installations with their own errors, and frame each report onto an RS-422 line to each lane at 1 Mbit/s. | unit `lens model and rectification`, scenario `hover, a hidden block ahead reported on every link` |
| TE-VIS-003 | A monitor on each line shall decode every frame with the report decoder and keep the last accepted report, counting the refused ones. | scenario `links to the lanes` |
| TE-VIS-004 | The `vision` commands shall switch and reset the unit and inject a calibration failure, a navigation source failure or heading error, and a cut or corrupting link; `fault clear` shall remove them; any other shall be refused. | scenarios `camera failures`, `navigation sources and alignment`, `links to the lanes` |
| TE-VIS-005 | The status shall carry the `vision` object of the ground-station protocol, with each obstacle's box in the left camera's picture. | scenario `hover, ...`, browser check |
| TE-VIS-006 | The camera window shall show the report's state, each obstacle's box with its identity and range (solid when valid, dashed when not, amber when new) and a list of the obstacles, and switch the unit. | browser check (screenshots above and in section 13) |
| TE-VIS-007 | `vision ghost <ahead m> <s> [<confidence %>]` shall add a false obstacle that far ahead on the heading to every lane's reports for that long, with that confidence (70 % when none is given) (0 s ends it); `vision blink <on s> <off s>` shall make it come and go, in the reports for on and out for off in turn (0 0: always in); `fault clear` shall remove it. | scenarios `a brief false detection, ignored`, `a lasting false detection, flown round`, `rain on the descent, a weak false obstacle close ahead`, `a detection and the unit toggling at the thresholds` |
| TE-VIS-008 | The mission status shall carry the sensed obstacles the lanes keep (`mission.sensed`), and the MISSION map shall draw them. | scenario `a hidden block on the route, clear noon` (telemetry), browser check ([sensed-obstacles.md](sensed-obstacles.md)) |

| ID | Function | Requirement | Meets |
|---|---|---|---|
| TE-VIS-L01 | `find` | find shall return the index of a word in a table, -1 when it is not there. | TE-VIS-004 |
| TE-VIS-L02 | `calib_read` | calib_read shall give the calibration of a camera from its lens and mounting as built (sim_camera_lens), the picture size and the nominal tilt; HAL_E_INVALID when a failure of the calibration memory is injected or the camera does not exist. | TE-VIS-002 |
| TE-VIS-L03 | `frame_read` | frame_read shall give the frame grabber's newest picture of a camera, copying in a newer delivered one first; its exposure on the unit's clock; HAL_E_INVALID when the cameras are off, the camera gave no picture or the picture was exposed before the unit started. | TE-VIS-002 |
| TE-VIS-L04 | `nav_read` | nav_read shall give what the source's words carry now. | TE-VIS-002 |
| TE-VIS-L05 | `link_send` | link_send shall frame the message (HDLC, HAL_VIS_LINK_ADDR, HAL_VIS_LINK_CH) and queue it in the lane's transmitter; HAL_E_HW when it cannot. | TE-VIS-002 |
| TE-VIS-L06 | `nav_step` | nav_step shall set each source's attitude with its biases (and the injected heading bias), its position with its error, altitude and velocities, sampled every SVU_GNSS_PERIOD_STEPS steps (source 2 SVU_GNSS_PHASE_STEPS later), and the radar height up to SVU_RADALT_MAX_M; an injected failure leaves no validity bit. | TE-VIS-002 |
| TE-VIS-L07 | `wire_byte` | wire_byte shall pass a byte through the line's monitor, decode each frame for the unit and keep an accepted report with its time; count the others refused. | TE-VIS-003 |
| TE-VIS-L08 | `wire_step` | wire_step shall move at most SVU_LINK_BYTES_STEP bytes of each transmitter onto its line; none on a cut line, the lowest bit of every SVU_CORRUPT_EVERY-th byte flipped on a corrupting one. | TE-VIS-002, TE-VIS-003 |
| TE-VIS-L09 | `boot` | boot shall start the processor port, the HAL, the application's configuration and AZOS; a unit that does not start is reported and stays off. | TE-VIS-001 |
| TE-VIS-L10 | `reboot` | reboot shall stop the unit and start it again SVU_REBOOT_DELAY_MS later. | TE-VIS-001 |
| TE-VIS-L11 | `sim_vision_restart` | sim_vision_restart shall start a powered unit again at once. | TE-VIS-001 |
| TE-VIS-L12 | `sim_vision_step` | sim_vision_step shall set the navigation sources and, for a powered unit, start it when due, run one AZOS tick, add the processor time to the picture in work, reset it when AZOS asks or its watchdog is not served within WORLD_WDG_TIMEOUT_MS, and move the lines' bytes. | TE-VIS-001 |
| TE-VIS-L13 | `power` | power shall switch the unit and the cameras on or off. | TE-VIS-001, TE-VIS-004 |
| TE-VIS-L14 | `sim_vision_command` | sim_vision_command shall execute the `vision` commands and refuse anything else. | TE-VIS-004 |
| TE-VIS-L15 | `sim_vision_fault_clear` | sim_vision_fault_clear shall remove every injected failure of the unit. | TE-VIS-004 |
| TE-VIS-L16 | `sim_vision_fault_text` | sim_vision_fault_text shall write the command of an injected failure item. | TE-VIS-004 |
| TE-VIS-L17 | `sim_vision_box` | sim_vision_box shall give the extent in a camera's picture of the corners of a reported obstacle's box in front of the camera. | TE-VIS-005 |
| TE-VIS-L18 | `newest` | newest shall return the line whose last report is the newest. | TE-VIS-005 |
| TE-VIS-L19 | `sim_vision_json` | sim_vision_json shall write the `vision` object of the status message. | TE-VIS-005 |
| TE-VIS-L20 | `ghost_add` | ghost_add shall, while an injected false detection lasts and is not in the off part of its coming and going, add the false obstacle (its confidence as commanded; the same in every lane's report) to a valid report with room for it, with its CRC made right. | TE-VIS-007 |
| TE-VIS-L21 | `sim_vision_sensed_json` | sim_vision_sensed_json shall gather the kept obstacles of a lane's telemetry and write the `sensed` object of the mission status, with the sensors the lane says are available and LIDAR FAIL. | TE-VIS-008 |
| TE-VIS-L22 | `lid_calib_read` | lid_calib_read shall give the calibration record of the obstacle lidar as built (sim_lidar_calib); HAL_E_INVALID when a failure of the calibration memory is injected. | TE-VIS-002 |
| TE-VIS-L23 | `lid_read` | lid_read shall give the newest scan of the obstacle lidar, copying in a delivered scan the unit does not hold yet, its time on the unit's clock; HAL_E_INVALID when the lidar is off, has delivered no scan, did not deliver the last one, or the scan was taken before the unit started. | TE-VIS-002 |
| TE-VIS-L24 | `sim_vision_newest` | sim_vision_newest shall return the newest report a link carried and the time it ended on the wire, NULL when none (the image generator's vision camera inset, [cigi-ig.md](../icd/cigi-ig.md#vision-camera)). | TE-VIS-005 |

## 11 Why no learned model, and where one would go

A learned detector (a neural network trained on labelled pictures) can find things this
pipeline cannot: a wire, a thin mast against a busy background, a parked crane. It is left out
on purpose:

- **Requirements and verification.** Every step here has a requirement that says what it does
  in numbers, and a test that shows it on rendered pictures with known truth; its errors can be
  explained and bounded (a disparity error of 0.17 px is so many metres at so many metres). A
  network's behaviour is its training data; DO-178C has no accepted way to state and verify it,
  and the guidance that is coming (EASA's AI concept paper, SAE G-34) asks for a data and
  learning assurance process this project does not have.
- **Data.** The only pictures allowed are our own renderer's. A network trained on them learns
  the renderer: one texture, two obstacle shapes, no shadows. It would score well here and say
  nothing about the world.
- **Bounded time.** The pipeline's work is fixed per release; a network on this processor would
  need an accelerator and a different schedule.
- **What is needed.** The obstacles the lanes must avoid are large and solid: geometry finds
  them by their distance, whatever they look like, and says how far away they are, which a
  detector in one picture cannot.

**Where one would go.** Behind the same interfaces, without touching the lanes:

1. As another source of **sightings** (section 5): a detector marks the pixels of a thin or
   untextured object in the left picture, the stereo distance (or the ground under its foot)
   gives their range, and they enter the map through `vis_map_sight` with a sigma like any
   other. The map, the persistence, the report and every lane check stay as they are.
2. Or as a **check** of the report: a detector that confirms or vetoes a reported box raises or
   lowers its confidence (the `conf` field already in the report).

Either way the report's layout (avionics-buses.md section 12) does not change, and the lanes go
on distrusting it the same way.

## 12 Limits

- **What the simulator draws.** Ground, blocks, cylinders, walls and roofs as textured concrete,
  sky ([camera.md](camera.md) section 12). Nothing here says how the pipeline copes with trees,
  wires, water, moving things or real lighting. Wires and masts thinner than a pixel are not
  found by the cameras; the obstacle lidar finds wires ([night-sensing.md](night-sensing.md)).
- **Forward only.** 51 deg wide: nothing beside or behind the aircraft, little in a tight turn.
- **Range.** Reports stop at 400 m; beyond about 600 m a 20 m building is a few pixels and not
  found at all. In rain and haze the far contrast falls and obstacles are found later
  (section 9).
- **Boxes, not shapes.** An obstacle is a box from the ground up to its top: a bridge, a roof
  or anything that overhangs is reported as solid down to the ground (the safe side), and a
  sighting hanging free in a direction with nothing under it is dropped as floating (section 5).
- **Near face early.** The box's near side is reported 15 to 50 m before the truth (more at
  long range), and the box wider than the obstacle: safe, but the planner keeps more room than
  needed.
- **Yaw misalignment.** A camera turned about the vertical axis shifts every disparity alike:
  every distance is wrong and the alignment check does not see it. A real unit would watch the
  disparity of the far ground (the histogram is already kept, `vis_cells_t.resid`) against the
  height the navigation gives.
- **Map warm-up.** After start or a jump of the map (more than 256 m between pictures) the map
  is emptied over 8 pictures (0.8 s) and nothing is reported meanwhile.
- **Flat ground under the aircraft.** Ground removal uses the height under the aircraft and a
  tolerance that grows with distance; steep terrain rising ahead faster than 3 % is taken for an
  obstacle (the safe side). A terrain grid on the unit would remove that.
- **Darkness and rain.** From about 19:36 the pictures have too little contrast; the obstacle
  lidar then looks alone ([night-sensing.md](night-sensing.md)), and without it the reports are
  NOT VALID (VISION FAIL in the lanes). In rain the range falls to 235 to 415 m and false
  obstacles appear in about 18 % of the pictures, mostly for a picture or two (section 9.5).
- **Walls in pieces.** A long wall seen obliquely is often reported as several boxes, and its
  near side at long range up to 140 m early; whoever uses the report has to join them.
- **One processor's figures.** The times of section 9 are of a shared desktop processor, not of
  a target board.

## 13 Using it

- **See it.** **CAMERA** on the ground station's top bar opens the camera window. Its VISION
  line says whether the report is VALID (or NOT VALID and why: a camera, ALIGNMENT, NAV, PACE),
  switches the unit, and gives the unit's processor time for the last picture and what came of
  it. Each reported obstacle has a box over the picture (solid cyan when valid, dashed when not,
  amber in its first report) with its identity, its range and `TOP?` when its top was not seen;
  the list under the picture gives range, bearing, size, top, confidence and age.
- **Try it.** Start a scenario (for example `obstacles_wall` on the SCENARIOS tab), tick
  **HIDDEN** in the MISSION tab's Obstacles card and draw a block or a tower ahead of the
  aircraft, open the camera window and press **VISION ON** (or type `vision on`). Within a second
  of it coming inside 400 m the box appears.
- **Break it.** FAIL LEFT / RIGHT `shift` knocks a camera out of alignment: the report goes NOT
  VALID (ALIGNMENT) and the boxes go dashed. `vision nav 1 fail`, `vision nav 2 hdg 10`,
  `vision link a off`, `vision calib fail` with `vision reset`: see
  [ground-station-protocol.md](../icd/ground-station-protocol.md#vision-computer).
- **Measure it.** `make vision-eval` (about 20 minutes; `--quick` for 2) prints section 9.

![The same with the right camera turned 0.5 deg on its mounting: NOT VALID (ALIGNMENT), the boxes
dashed](../images/vision-not-valid.png)

## 14 Verification

`tests/unit/test_vision.c` (18 cases) runs the pipeline on rendered pictures with the
renderer's truth:

| Case | What it shows |
|---|---|
| vision report: layout, CRC and round trip | Every field at its offset, the CRC, encode then decode gives the report back |
| vision report: every bit error and implausible field refused | Each single bit error of a report refused; each implausible field refused with its reason |
| vision: position codes | Metres from the map anchor to WGS-84 position codes and back: 1000 m north and east within 0.3 m |
| vision: lens model and rectification | The rectification table against the simulator's lens: 0.0000 px; the common rectangle |
| vision: stereo disparity against the rendered truth | Obstacles: 94 % within 0.5 px, 99 % within 1 px, median 0.16 px; ground to 200 m: 84 % within 1 px, median 0.18 px |
| vision: windows on near-horizontal edges refused (aperture problem) | A 10 deg edge, the right picture half a pixel lower, truth 0: without the check 477 matches, all 2 px or more off; with it none (550 windows refused as edge); a random texture shifted 3 px: 1960 matches, all at 3 px, none refused |
| vision: ground removed over the example terrain, no obstacle | Over the hills: 22 278 pixels placed, 29 above the ground, no obstacle |
| vision: block approach, place, size, identity and time | A block 20 m deep, 30 m wide and 50 m high approached at 10 m/s from 190 m, 30 m up: one identity, reported after 3 pictures, the box holding the block, near face at most 22 m early, 10 m wider, top within 1 m, 115 releases of 128 |
| vision: map window and a picture without a fix | The map follows the aircraft; no fix, no mapping |
| vision: a sighting hanging above the ground refused, a standing one kept | 85 m up: a patch 244 m ahead hanging 74-82 m above the ground refused in all 20 of its directions; the same patch down to the ground kept in 20; 150 m up, a tall thing 150 m ahead whose foot is below the picture kept in 20 (1 edge direction refused in each) |
| vision: identities given to the largest obstacle first | A block held for 4 pictures, then a one-cell fragment 12 m in front of it: the block keeps its identity and age, the fragment gets a new identity |
| vision: frozen and flat pictures | Frozen and blinded cameras found |
| vision: alignment check with a shifted camera | Calibrated: 0 of 9 patches offset; shifted 0.5 deg: 8 of 8 |
| vision: choice of the navigation source | Every combination of HLR-VIS-004 |
| vision: navigation at the exposure | Interpolation, the newest reading, no fix outside the history |
| vision: persistence of the camera checks | 2 bad to fail, 3 good to pass |
| vision: obstacles taken and the report built | Age and range limits, the status bits, MORE |
| vision: fault catalogue | Every fault has its code, text and maintenance name |

`tests/scenarios/test_vision_flights.c` (6 cases) flies the simulated unit in the loop:

| Case | What it shows |
|---|---|
| hover, a hidden block ahead reported on every link | Hovering 40 m up, a hidden block 300 m ahead: after 3 s every link has taken 110 or more reports, none refused, VALID; the block reported within 15 m of its centre; no reset |
| camera failures | A frozen left camera: FROZEN held and the reports not valid within 0.5 s, valid again within 1 s of the failure's end; a failed right camera: LOST, not valid |
| navigation sources and alignment | Source 1 failed: source 2 used, still valid; the sources 10 deg apart: DISAGREE, NAV and VALID clear; a camera turned 0.5 deg: ALIGN, not valid; each valid again after |
| links to the lanes | A corrupting link: every frame refused by its FCS; a cut one: nothing; the third goes on clean; all flow again after `fault clear` |
| calibration memory and power | A calibration memory that fails: CALIB held, reports coming but never valid; good again at the next start; power off: no report |
| no false detection in the wall scenario | The `obstacles_wall` hover with three hidden obstacles 230 to 520 m ahead and the wall at 800 m: over 10 s every reported box within 10 m and 10 % of its range of a real obstacle, none beyond 400 m |
