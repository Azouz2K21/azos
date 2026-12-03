# Night sensing: the obstacle lidar

The vision computer ([vision.md](vision.md)) finds obstacles that were not uploaded with the two
forward cameras. Cameras need light: from about 19:36 in the simulator's light the pictures fail
their check and, before this change, VISION FAIL came on and only the uploaded obstacles were
known. This note gives the vision computer a night capability: why a lidar, how it is simulated,
how the vision computer uses its scans with the cameras, how it chooses between them, what the
crew is told, what was measured, and what it does not do.

| Part | Files |
|---|---|
| Simulated lidar (test equipment) | `sim/lidar.c`, `sim/lidar.h`, `params/sim_lidar.ini` |
| Its hardware interface | `hal/include/hal_vision.h` (`hal_vis_lid_cal_t`, `hal_vis_beam_t`, `lid_calib_read`, `lid_read`), `params/hal_vision.ini` |
| The lidar path in the vision computer | `apps/vision/src/vis_lidar.c`, `apps/vision/include/vis_lidar.h`; its stages in `vis_pipe.c`; the choice of sensors in `vis_app.c` |
| Its constants and faults | `params/vision.ini` (group "Obstacle lidar and the choice of sensors"), `faults/vision.ini` (codes 14 to 20) |
| Report layout version 2 | `hal/include/hal_vis_report.h`, [avionics-buses.md](../icd/avionics-buses.md) section 12 |
| LIDAR FAIL in the lanes | `apps/fcs/src/fcs_vis.c` (`FVS_FLT_LIDAR`, `FVS_FLT_NOREP`, `FVS_FLT_RESTART`), `fcs_health.c`, `faults/fcs.ini` (390 to 392), `advice/cas.ini` [LIDAR_FAIL], `groundstation/aural/lidar-fail.wav` |
| Wires (a new obstacle shape) | `sim/obstacles.c`, [obstacles.md](obstacles.md) TE-OBS-017, [cigi-ig.md](../icd/cigi-ig.md) |
| Requirements | HLR-VIS-050 to HLR-VIS-059, HLR-FCS-360 to HLR-FCS-364 ([SRS-HLR.md](../do178c/SRS-HLR.md)); TE-LID (section 3) |
| Tests | `tests/unit/test_lidar.c` (the simulated lidar), `tests/unit/test_vis_lidar.c` (the vision computer's lidar path and choice), `tests/unit/test_fcs_vis.c` (LIDAR FAIL), `tests/scenarios/test_vision_missions.c` and `test_vision_flights.c` |

## 1 What changed, in one paragraph

An eye-safe 1.55 µm scanning lidar under the nose, synced with the camera frames, gives the
vision computer a first and a last echo for each of 160 × 96 beams ten times a second. The
vision computer follows the ground up each column of the scan and takes it away, keeps the
echoes that stand above it when their neighbours agree, and adds them to the same obstacle map
the cameras feed, with the space hidden behind each echo taken as occupied. Each scan checks
itself (frozen, bloomed, blinded), and the reach for a 25 mm wire is worked out from the
measured extinction and background light. While both are valid both look, so an obstacle's box
is the union of what each sees; the cameras are left out only once their pictures fail their
check in the dark while the lidar is good, the lidar when its reach is short; both with
hysteresis. The report keeps its size and
gains a LIDAR status bit (layout version 2); it is VALID with the cameras or with the lidar. The
lanes refuse version 1 and raise LIDAR FAIL, a caution with advice and a voice message, when no
valid report with the lidar bit has come for 1 s while reports are still accepted; a unit that is
silent, restarted or refused shows VISION FAIL alone. The lidar is fitted and on with the vision
computer: in the interactive simulator both run from the start (section 9); the crew or
maintenance can switch it off (`lidar off`).

## 2 Trade study: which sensor at night

| Option | For | Against | Verdict |
|---|---|---|---|
| **1.55 µm scanning lidar** (as HELLAS/SferiSense: wires of 5 to 10 mm at 600 m and more, Pd 99.5 % in 1 s; LOAM: 40° × 30°, a 5 mm wire at about 500 to 620 m) | Range measured directly, independent of ambient light: day and night alike. Sees wires, the main unseen hazard for low-flying helicopters. Eye-safe at 1.55 µm (IEC 60825-1 class 1) at useful power. Its returns are sightings for the existing map: the report and the lanes do not change | Weaker in fog and heavy rain (the reach is worked out and the lidar left out when short); rain drops give echoes; a laser to certify (class 1, DO-160) | **Chosen**, fused with the stereo cameras |
| LWIR thermal camera pair | Sees at night, passive | A pilot-vision (EVS) sensor, not an obstacle sensor: wires have almost no thermal contrast against the ground; thermal crossover at dawn and dusk removes contrast exactly when the visible cameras fade; stereo depth at LWIR resolution is poor beyond 200 m | Not chosen |
| Radar (35 or 94 GHz, as OASys) | Best in rain, fog and dust | Sees wires only near normal incidence; coarse angular resolution; a second new sensor and a spectrum licence | Recorded as the **weather complement**, left out of this change (section 12) |
| Illumination (NIR or searchlight) for the cameras | Uses the cameras as they are | Short range; back-scatter in rain and fog; NVG compatibility and covertness | Not chosen |
| Cameras alone, longer exposure | Nothing new | The simulator's cameras already reach their exposure and gain limits at about 19:36; noise and motion blur grow | Not enough |

Certification: the lidar is a hardware item (class 1 laser, DO-160 environment). The software
stays DAL C on the vision computer: it can only add obstacles, and the lanes keep distrusting
it as before ([sensed-obstacles.md](sensed-obstacles.md) section 8; section 11 here).

## 3 The simulated lidar (test equipment)

`sim/lidar.c` draws each scan from the simulator's own world (terrain grid, obstacles, wires,
weather, sun), as the cameras do; no file, network or image generator is used.

- **Scan.** 160 columns × 96 rows of 0.25° beams: 40° × 24°, tilted 3° down, under the nose at
  2.0 m forward and 0.7 m below the reference point, with a small mounting error (its calibration
  record carries the error as built; the vision computer turns the beams with it).
- **Timing.** A scan starts at each camera frame sync (10 Hz), is drawn a few columns per
  simulation step, and is delivered 60 ms after the sync with the sync's time, so a scan and the
  picture pair of the same instant carry the same exposure time.
- **Echoes.** For each beam, the ground on its central ray (exact on flat ground, a march with
  bisection over a terrain grid), every obstacle face with 3 × 3 sub-rays (the beam's footprint
  split between the nearest face and what is behind), every wire in it (its fill of the beam),
  and, in rain, a drop between 4 and 50 m with a 3 % chance at the heaviest rain. The first echo
  is the nearest above the detection threshold, the last the farthest. Range noise 5 cm; range
  code 5 cm; strength in dB above the threshold, saturated 50 dB above it.
- **Link budget.** Return = reflectance × fill × cos(incidence) / range², through the air both
  ways, against a 10 % surface at 2000 m; the threshold rises with the background light (50 % at
  noon). Reflectances: ground 0.25, concrete 0.3, wire 0.4. Extinction at 1.55 µm by the Kim
  model from the visibility, plus the rain's (wavelength-independent) and a cloud's when inside it.
  A beam within 1° of the sun gives no echo unless a surface fills it.
- **Failures.** `lidar fault fail` (no scans), `freeze` (the last scan again, the counter
  running), `bloom` (every echo saturated and spread sideways), `blind` (the window's echo first in
  every beam, most beams seeing nothing else), `bit` (its built-in test says failed); `lidar off`.
- **Status.** The `lidar` object of the status message: scan counter, time, validity, failure,
  BIT, extinction, background, echo counts, and the time it took to draw
  ([ground-station-protocol.md](../icd/ground-station-protocol.md)).

Reach of the reference wire (25 mm, reflectance 0.4) the vision computer works out from the
scan's extinction and background (unit test "vision lidar: reach of the reference wire"):

| Condition | Reach |
|---|---|
| Night, clear air (20 km) | 444 m |
| Noon, clear air | 389 m |
| Heavy rain, 4 km visibility, night | 242 m |
| Fog, 300 m visibility | 137 m (the lidar is left out: below 200 m) |

### Test-equipment requirements

| Id | Requirement | Verified by |
|---|---|---|
| TE-LID-001 | The simulator shall model a forward scanning lidar of `LID_COLS` × `LID_ROWS` beams of `LID_STEP_DEG`, mounted with its own error, and give its calibration record as built. | unit `lidar: beams over flat ground` |
| TE-LID-002 | Each beam shall carry the first and last echo above the detection threshold from the ground, the obstacles (with the share of the beam each covers), wires and rain drops, with the range noise and coding of `hal_vis_echo_t`; the range to flat ground within 0.1 m. | unit `lidar: beams over flat ground`, `lidar: a block and a wire` |
| TE-LID-003 | The return shall fall with the range squared and the extinction of the air at 1.55 µm (visibility, rain, cloud), the threshold rise with the background light, and a beam looking at the sun give no echo unless a surface fills it. | unit `lidar: haze, fog and rain at 1.55 um`, `lidar: day, night and a low sun` |
| TE-LID-004 | A scan shall start at every camera frame sync and be delivered `LID_LATENCY_STEPS` later with the sync's time, its drawing spread over the steps between. | unit `lidar: scan rate and latency with the cameras`, `lidar: time of a scan` |
| TE-LID-005 | The lidar shall take the failures fail, freeze, bloom, blind and bit and the switch on/off; `fault clear` shall remove them and switch it on. | unit `lidar: failed, frozen, bloomed, blinded, BIT` |
| TE-LID-006 | The `lidar` commands shall be refused when unknown, changing nothing, and each be reported in an event; the status shall carry the `lidar` object. | unit `lidar: commands and status` |
| TE-LID-007 | A rain drop behind surfaces that leave nothing of the beam shall give no echo. | unit `vision lidar: rain left out` (on the pad in heavy rain) |
| TE-LID-010 | The interactive simulator shall power the vision computer, with the cameras and the lidar, at its start and whenever no scenario runs, unless started with `--no-vision` or `--no-camera`; a scenario shall run without it unless one of its lines switches it on; the tests' world shall switch nothing by itself. | unit `lidar: on with the vision computer in free flying, a scenario says itself` |

| Id | Function | Requirement | Parent |
|---|---|---|---|
| TE-LID-L01 | `find` | find shall return the index of a word in a table, -1 when it is not there. | TE-LID-006 |
| TE-LID-L02 | `sim_lidar_calib` | sim_lidar_calib shall give the calibration record of the lidar as built: its scan, beam step, place, mounting errors, tilt and link budget (LID_*). | TE-LID-001 |
| TE-LID-L03 | `sim_lidar_sigma` | sim_lidar_sigma shall return the extinction of the air at 1.55 µm: the haze of the visibility scaled by the wavelength ratio to the power -q of the Kim model, plus the rain's extinction and a cloud's when in it. | TE-LID-003 |
| TE-LID-L04 | `beam_dir` | beam_dir shall give the direction, in the lidar's axes, of a place (row, column) of the scan. | TE-LID-001 |
| TE-LID-L05 | `to_ned` | to_ned shall turn a direction from the lidar's axes to north, east and down. | TE-LID-001 |
| TE-LID-L06 | `ground_gap` | ground_gap shall return how far a point is above the ground. | TE-LID-002 |
| TE-LID-L07 | `ground_hit` | ground_hit shall find where a ray from the lidar meets the ground (exactly on flat ground, else by bounded steps and bisection) with the cosine of incidence. | TE-LID-002 |
| TE-LID-L08 | `obst_hit` | obst_hit shall find where a ray enters a box or vertical cylinder obstacle and the cosine of incidence on the face it enters by. | TE-LID-002 |
| TE-LID-L09 | `wire_hit` | wire_hit shall find whether a wire is in a beam along a ray, its range and the share of the beam it fills. | TE-LID-002 |
| TE-LID-L10 | `echo_db` | echo_db shall return how far above the detection threshold a surface's return is, in dB. | TE-LID-003 |
| TE-LID-L11 | `encode` | encode shall write an echo's range code with the range noise and its strength code, saturated from LID_SAT_DB. | TE-LID-002 |
| TE-LID-L12 | `scene_latch` | scene_latch shall latch the scene of a scan at its sync: place and axes, obstacles, sun, background, extinction, rain, farthest range and the beams each obstacle can be in. | TE-LID-003, TE-LID-004 |
| TE-LID-L13 | `sun_in` | sun_in shall tell whether a beam looks within LID_SUN_DEG of the sun above the horizon. | TE-LID-003 |
| TE-LID-L14 | `beam_draw` | beam_draw shall work out one beam: ground, obstacles with sub-rays, wires and a rain drop, each covering what the nearer ones leave; a drop behind surfaces that leave nothing gives no echo; the first and last echo above the threshold. | TE-LID-002, TE-LID-007 |
| TE-LID-L15 | `draw_cols` | draw_cols shall draw n columns of the scan in work, each from its bottom row up, reusing the ground range of the row below over a terrain grid. | TE-LID-004 |
| TE-LID-L16 | `sync` | sync shall start a scan at a frame sync: count it, latch its scene and time, and for a frozen lidar take the last scan's echoes. | TE-LID-004, TE-LID-005 |
| TE-LID-L17 | `spoil` | spoil shall apply bloom or blind to the finished scan. | TE-LID-005 |
| TE-LID-L18 | `deliver` | deliver shall end the scan in work and make it the delivered one with its counter, time, measured extinction, background, test result and counts. | TE-LID-004, TE-LID-005 |
| TE-LID-L19 | `sim_lidar_init` | sim_lidar_init shall leave the lidar switched on, unpowered, without a failure. | TE-LID-005 |
| TE-LID-L20 | `sim_lidar_restart` | sim_lidar_restart shall end any scan in work and forget the delivered one. | TE-LID-004 |
| TE-LID-L21 | `sim_lidar_step` | sim_lidar_step shall power the lidar with the vision computer while switched on, start a scan every LID_PERIOD_STEPS on the camera syncs, draw LID_COLS_PER_STEP columns a step and deliver it LID_LATENCY_STEPS after its sync. | TE-LID-004 |
| TE-LID-L22 | `sim_lidar_capture` | sim_lidar_capture shall take a whole scan now and deliver it. | TE-LID-004 |
| TE-LID-L23 | `sim_lidar_command` | sim_lidar_command shall run `lidar on\|off` and `lidar fault none\|fail\|freeze\|bloom\|blind\|bit`, report each in an event and refuse anything else. | TE-LID-005, TE-LID-006 |
| TE-LID-L24 | `sim_lidar_fault_clear` | sim_lidar_fault_clear shall remove the injected failure and switch the lidar on. | TE-LID-005 |
| TE-LID-L25 | `sim_lidar_fault_text` | sim_lidar_fault_text shall write the command of the injected failure, or `lidar off`. | TE-LID-005 |
| TE-LID-L26 | `sim_lidar_json` | sim_lidar_json shall write the lidar object of the status message. | TE-LID-006 |
| TE-LID-L27 | `slab` | slab shall narrow the range of a ray to where it is between a pair of faces, keeping the cosine of incidence on the face it enters by. | TE-LID-002 |

## 4 One exposure, both sensors (HLR-VIS-050, HLR-VIS-051)

At start the vision computer reads the lidar's calibration record next to the cameras' and
accepts it when its scan has the HAL's beams, its beam step is within 0.1° to 0.5°, and its link
budget is positive (`VIS_FLT_LID_CALIB`, detail 0 not read, 1 refused). A refused lidar is not
used; a refused camera calibration no longer stops the unit when the lidar is good.

Every frame sync exposes the pair and starts a scan; the scan comes 60 ms later with the same
exposure time. The input process starts the pipeline on the pair and the scan together when both
are new with the same time; on a pair alone once its scan cannot come (lidar not usable, or 30 ms
gone, `VIS_SYNC_WAIT_US`); on a scan alone once its pair cannot come. The navigation at the
exposure is found as before (the scan's time without a pair).

## 5 A scan in the vision computer (HLR-VIS-052, HLR-VIS-053)

Each echo is placed in level axes (forward along the heading, right, down) with the attitude at
the exposure and the lidar's as-built mounting.

**Ground, column by column.** Going up a column from its lowest beam, the ground goes away from
the lidar. A last echo is ground when it is farther than the column's ground so far and not
steeper above it than 0.7 (35°) plus 1 m, or, for the first ground of the column, within 0.15 of
its distance of the ground under the aircraft; or when the next beam up the column hits at least
0.2 m farther, rising no steeper than 0.7 (`VIS_LID_GND_RUN_M`): the surface recedes, so it is
terrain, not a face. The last rule finds a hillside rising ahead and the far slope behind a crest:
without it, a 25 % slope seen from 80 m was taken for obstacles in 2685 beams of a scan; with it,
none (unit test "ground followed over flat ground and hills": four headings over 40 m hills and
a 25 % rise, no echo kept). For an echo at least 50 m away the rule looks past up to 3 beams
that returned nothing (`VIS_LID_RUN_GAP`: a dark or wet patch), so a dropout on a hillside does
not make its lowest echo an obstacle (the same unit test: the ridge with three rows returning
nothing). Not nearer than 50 m (`VIS_LID_RAIN_M`): there rain's drops give lone echoes, and
looking past the empty beams above one found a farther drop for one drop in ten, took the drop
for ground and, with the column's ground now in mid-air, whatever stood above it for ground too.

**Obstacle echoes.** A last echo that is not ground and stands more than 2 m plus 3 % of its range
above the column's ground is an obstacle echo; so is a first echo more than 1 m nearer than the
last (a wire or an edge in front of the ground). Echoes within 1 m are the window's.

**Kept when the neighbours agree.** An obstacle echo goes into the map only when 2 of its 8
neighbours (1 beyond 60 m) have an obstacle echo within 2 m plus 1 % of its range: a face, a mast
or a wire spans neighbouring beams, a rain drop does not. Echoes left out nearer than 50 m are
counted as rain. In heavy rain at 60 m up, 495 beams of a scan had a drop first: none was kept, 484
were counted. On the pad in the rain mission's weather: 1 echo kept in 60 scans, no obstacle.

**Into the map.** A kept echo is a sighting like the cameras' (HLR-VIS-030), with its top above
mean sea level and open in the top row. The lidar sees only the near face of an obstacle: each
echo marks the map from 1 m before it to 61 m behind it (`VIS_LID_SHADOW_HALF_M`, 30 m), the
hidden space taken as occupied until a later look sees through it. Without that, the box of a
block was as thin as its face, the planner's 25 m were measured from it, and the path round passed
the block's unseen back at 24.8 m (38.5 m with the cameras' deeper boxes; section 10). A first
depth of 21 m, the cameras' range error at 300 to 400 m, was not enough for a 40 m block (24.7 m
at dusk): the box must never be smaller than what has not yet been seen, so the depth is the
deepest obstacle the missions cross (60 m blocks). It shrinks only as it is observed: while hidden
behind the face its cells fade only slowly; a level column that sees past them (its nearest
sighting farther) clears them, and one that sees ground alone fades them within 300 m
(`VIS_FREE_RANGE_M`), as for the cameras (vis_map.c, fade_of). The fade of the map uses both sensors' seen marks and
nearest sightings.

## 6 Its own checks and its reach (HLR-VIS-054, HLR-VIS-055)

| Check | Rule | Fault |
|---|---|---|
| Frozen | the same signature of the echoes as the scan before, with at least 64 echoes | `VIS_FLT_LID_FROZEN` |
| Bloomed | more than 80 % of the beams with an echo saturated | `VIS_FLT_LID_BLOOM` |
| Blinded | more than half of the beams see the window | `VIS_FLT_LID_BLIND` |
| Built-in test | the scan's BIT word not 0 | `VIS_FLT_LID_BIT` |
| Lost | no new scan for 300 ms | `VIS_FLT_LID_LOST` |
| Reach short | the reach of the reference wire below 200 m for 1 s (long again at 250 m for 3 s) | `VIS_FLT_LID_REACH` (advisory) |

A scan that fails its own check or whose BIT failed adds nothing to the map; the lidar's check is
held over bad and good scans as the cameras' are. On the pad the near ground saturates a quarter
of the beams (2693 of 9397), well below the bloom threshold.

The reach is the range at which the reference wire (25 mm, reflectance 0.4) would return just
the threshold, through the scan's measured extinction and background: a bisection over the
calibration's link budget (section 3 gives the values).

## 7 Work in bounded releases (HLR-VIS-059)

The pipeline gains two stages: LGND (the ground of 54 columns a release) after the cameras'
cells, and LSIGHT (54 columns of sightings) after theirs. An exposure with both sensors takes at
most 121 of the 128 releases of a frame period (unit test "exposures with one sensor or both":
121 at noon); a lidar-only exposure at night 28. The scan is copied once into the pipeline.

## 8 The choice of sensors (HLR-VIS-056, HLR-VIS-057)

| State | Set | Cleared | Effect |
|---|---|---|---|
| Cameras valid | both pictures pass their check 3 times running | a picture fails 2 times running | while the lidar is usable and a camera is not valid, its pictures are checked but not matched |
| Light low | the left camera's exposure × gain at least 120 for 1 s | at most 64 for 3 s | shown in the vision status (the cameras are near their limit); it does not choose |
| Reach short | below 200 m for 1 s | 250 m or more for 3 s | the lidar bit is cleared; LIDAR FAIL after 1 s in the lanes |

The cameras are used unless a camera's picture check is bad and the lidar is usable
(calibration accepted, checks good, a scan within 300 ms); the lidar's echoes go into the map
when its check is good, its BIT passed and its scan passed its own check. So in daylight and at
dusk both look, at night the lidar alone, and the cameras are tried again as soon as the lidar
fails. A first version dropped the cameras on the light alone: at dusk (19:18) the light is low
while the pictures still pass, the lidar looked alone and the hidden block was passed at 24.7 m
instead of the cameras' 38.5 m. Measured in the whole simulated unit (unit test "the
choice of sensors in the unit"): at dusk the product was at its limit (128) and the light low,
the pictures passed and both sensors were used; at night the exposure product reached 128 after
0.5 s and the light was low 1.0 s later, the pictures failed and the lidar was used alone; back at noon it fell to 0.38 after 0.4 s and the light was day 3.0 s
later; in fog the reach fell to 132 m and was short 1.0 s later; in clear air again it was long
3.0 s after reaching 390 m. The noon exposure product is about 0.4, at 19:00 about 58, at its
limit 128: the 64 to 120 band keeps the indication steady.

## 9 The report and the lanes (HLR-VIS-058, HLR-FCS-360 to HLR-FCS-364)

**Report version 2.** The same layout; status bit 7 is LIDAR (lidar usable and its reach not
short); VALID = NAV and PACE and (both cameras and ALIGN, or LIDAR). The lanes refuse any version
other than 2, so a unit of version 1, whose VALID meant both cameras, is not taken for one
([avionics-buses.md](../icd/avionics-buses.md) section 12, vector verified by the unit test).

**LIDAR FAIL** (caution, aural "lidar fail", fault `FLT_VIS_LIDAR` 390): no valid voted report of
a new picture with the lidar bit for 1 s once one has been seen, or once the unit has talked for
10 s; the latch of VISION FAIL (released after 2 s of reports at most 0.3 s apart, on at least
5 s, off at least 2 s). It comes for a failed lidar, a lidar switched off, and a reach short in
fog. It keeps everything kept. Advice ([alert-advice.md](alert-advice.md)): by day carry on, the
cameras still look but wires are seen later; at night or with VISION FAIL, keep clear of
anything not on the map by eye, climb above known obstacles, land as soon as practicable if low
flight is needed.

**One caution per cause (HLR-FCS-363).** LIDAR FAIL is the caution for a lidar lost while the
unit's reports are still accepted. When no report is accepted at all the lanes cannot know the
lidar's state: they record `FLT_VIS_NO_REPORT` (391, maintenance: no new report voted for 1 s
once the unit has sent a frame; its detail the reason of the refusal, 14 for frames that fail
the link's frame check, 0 for a silent link), held with VISION FAIL's times, and while it is
active LIDAR FAIL is inhibited in the crew alerts and in the telemetry. So a unit that stops, a
cut or corrupt link and another layout version show VISION FAIL alone.

| What happens | VISION FAIL | LIDAR FAIL |
|---|---|---|
| Lidar failed, switched off or short in fog, by day (reports valid by the cameras) | - | after 1 s |
| The same at night (reports accepted, not valid) | after 1 s | after 1 s |
| The unit stops sending, or every link is cut, after it was heard | after 1 s | - |
| Every report refused from the unit's first frame: version 1, a corrupt link, a wrong CRC | 10 s after the first frame | - |
| The unit restarts (below) | after 1 s without a valid report | - |
| A fitted unit that never sends a frame | - | - |

**The unit is fitted once a frame comes (HLR-FCS-308).** VISION FAIL's 10 s start time runs
from the first frame a lane's link receives, accepted or refused. It ran from the first voted
report, so a unit whose every report was refused from power-up gave only a maintenance record.
A corrupt line fails the frame check in the lane's HAL and never reached the lane: `vis_recv`
now also gives the HAL's count of refused frame ends (HLR-HAL-102). Measured (scenario "vision:
no report accepted, VISION FAIL alone"): every link corrupt before the unit is switched on,
VISION FAIL 10.03 s after the first frame, LIDAR FAIL never; the lidar switched off with the
reports accepted, LIDAR FAIL alone after 1.28 s; every link then cut, VISION FAIL after 1.05 s
and LIDAR FAIL gone in the same fault-management run. A fitted unit that sends nothing at all
gives no caution (15 s measured): no configuration tells the lanes that it is fitted
(section 12).

**A unit that starts again (HLR-FCS-364).** After a watchdog reset or a power interruption the
unit counts its reports from 1. The lanes refused each one as "counter not ahead" until the
count passed the old one: blind for as long as the unit had been up. Now a lane that has
accepted nothing for 0.5 s takes up a new sequence when 3 good reports in a row have counters
rising by exactly 1 (`FVS_RESYNC_N`), and records `FLT_VIS_RESTART` (392, maintenance). One
report repeated (a frozen unit), one old report played again, two in turn: never a rising run,
refused as before. The first voted report of the new sequence starts a new session in every
lane at the same step: the identities followed are forgotten, so a number of before the restart
confirms nothing; the kept obstacles stay, and the unit's obstacles grow them by position once
they have been confirmed again. The lidar gets its 10 s start time again, so the restart is one
cause with one caution. Measured (scenario "vision: the unit starts again, sensing back", a
block kept 300 m ahead): reset after 60 s up, the unit back after 0.2 s: taken up 525 ms after
the last accepted report, a valid report used 1.00 s after the unit's first frame; off for 3 s:
taken up 50 ms after its first frame, a valid report used 1.10 s after it. Each time VISION FAIL
came 1.06 s after the last valid report and stayed its minimum 5 s (then the alert's 1 s
off-delay), LIDAR FAIL never, the block kept once, the lanes agreed.

**A caution that would not end.** The fault-management process tracks a fault by its code and
its detail. The details of the vision and flight-management fault words change while a fault is
on (VISION FAIL's is the last status byte), so the fault tracked with the first detail was never
cleared and its caution stayed on the alert list after the vision use had ended it: VISION FAIL
after any recovery that came with another status byte. One detail of such a code is now active
at a time (`word_fault`, LLR-FCS-HLT-206).

**What the crew sees.** The lane telemetry carries "cameras available" (both camera bits and
ALIGN), "lidar available" (LIDAR bit) and LIDAR FAIL next to VISION FAIL; the mission status
gives them as `sensed.cams`, `sensed.lidar`, `sensed.lidar_fail`, and the vision status the
`sensing` object (which sensor was used, light, reach)
([ground-station-protocol.md](../icd/ground-station-protocol.md)). At night with the lidar good:
VALID, cameras not available, no alert. Lidar lost at night: LIDAR FAIL and VISION FAIL.

**On from the start.** The interactive simulator (`azos_sitl`, the AZOS app) powers the vision
computer, and the cameras and the lidar with it, when it starts and whenever no scenario runs
(`--no-vision` starts without it; `vision off`, `lidar off` switch them). A scenario file says
itself whether it wants the vision computer (a `vision on` line) and runs without it otherwise,
as the scenario tests run it. Cost, 60 s of hover on one core of the development PC while other
builds ran: 15.5 s with the cameras alone (as before), 25.0 s with the vision computer and the
lidar, 17.9 s at night: 0.26 s, 0.42 s and 0.30 s of one core per simulated second, so real
time holds with a factor of 2.4 to spare.

## 10 Measured

The closed-loop missions of `tests/scenarios/test_vision_missions.c`, each flown twice with the
same build: with the lidar switched off (the cameras alone, as before this change) and with it on
(as fitted; `AZOS_VIS_LIDAR=off|on` overrides what each mission asks for). "Closest" is the least
distance of any part of the helicopter from an obstacle; "kept at" the distance to the hidden
obstacle's near side when the lanes first kept a box over it; "outside the box at first" how far
the obstacle's real footprint reached outside the kept boxes at that moment (0: all of it, the
unseen back too, was inside); "false obstacles" the boxes kept over no obstacle of the world
(the two false-detection missions and the toggling one inject theirs). "Result" is the mission's
own pass criteria in that configuration; the missions that need the lidar fail without it.

<!-- missions:begin -->
| Mission | Closest, m (off / on) | Kept at, m before it (off / on) | Outside the box at first, m (off / on) | False obstacles (off / on) | Result (off / on) |
|---|---|---|---|---|---|
| a hidden block on the route, clear noon | 49.8 / 35.4 | 403 / 394 | 6.2 / 0.0 | 0 / 1 | pass / pass |
| a hidden block on the route, clear noon, cameras alone | 49.8 / 49.8 | 403 / 403 | 6.2 / 6.2 | 0 / 0 | pass / pass |
| a hidden block on the route, dusk | 38.5 / 35.5 | 364 / 388 | 65.1 / 0.0 | 1 / 1 | pass / pass |
| a hidden block on the route, dusk, cameras alone | 38.5 / 38.5 | 364 / 364 | 65.1 / 65.1 | 1 / 1 | pass / pass |
| a hidden block on the route, rain | 26.8 / 32.1 | 250 / 388 | 44.5 / 0.0 | 1 / 1 | pass / pass |
| a hidden block on the route, rain, cameras alone | 26.8 / 26.8 | 250 / 250 | 44.5 / 44.5 | 1 / 1 | pass / pass |
| a hidden block on the route, night | hit / 32.2 | never / 390 | never / 0.0 | 0 / 0 | fail / pass |
| a hidden block on the route, rain at night | hit / 32.2 | never / 390 | never / 0.0 | 0 / 0 | fail / pass |
| a hidden wall with a gap | 26.4 / 25.5 | - / - | - / - | 0 / 0 | pass / pass |
| an obstacle appearing inside the stopping distance | 28.1 / 30.5 | - / - | - / - | 0 / 0 | pass / pass |
| an obstacle appearing close ahead on the descent, believed | 23.3 / 31.9 | 130 / 130 | 18.0 / 0.0 | 0 / 0 | pass / pass |
| an obstacle appearing close ahead on the descent, 8 m nearer | 23.4 / 31.9 | 130 / 130 | 18.0 / 0.0 | 0 / 0 | pass / pass |
| an obstacle appearing close ahead on the descent, at night | hit / 28.1 | never / 132 | never / 0.0 | 0 / 0 | fail / pass |
| rain on the descent, a weak false obstacle close ahead | - / - | - / - | - / - | 3 / 1 | pass / pass |
| a brief false detection, ignored | - / - | - / - | - / - | 0 / 0 | pass / pass |
| a lasting false detection, flown round | - / - | - / - | - / - | 1 / 1 | pass / pass |
| a detection and the unit toggling at the thresholds | - / - | - / - | - / - | 1 / 1 | pass / pass |
| camera failure in flight, the obstacles kept | 35.6 / 35.6 | - / - | - / - | 0 / 0 | pass / pass |
| camera failure in flight, the lidar on | 35.6 / 34.5 | - / - | - / - | 0 / 0 | fail / pass |
| lidar failure at night | hit / 32.0 | - / - | - / - | 0 / 0 | fail / pass |
| a wire across the route, clear noon | 0.1 / 14.3 | never / 212 | never / 16.1 | 0 / 1 | fail / pass |
| a wire across the route, night | 0.1 / 15.0 | never / 268 | never / 8.1 | 0 / 0 | fail / pass |
| a hilly route at noon | - / - | - / - | - / - | 28 / 31 | pass / pass |
| a hilly route at night | - / - | - / - | - / - | 0 / 0 | fail / pass |
| too dark to see, VISION FAIL before take-off | - / - | - / - | - / - | - / - | pass / pass |
| too dark for the cameras, the lidar sees | - / - | - / - | - / - | - / - | pass / pass |
<!-- missions:end -->

What the table says:

- **Night.** Without the lidar the aircraft flies into the hidden block, the wire and the
  obstacle on the descent; with it they are kept 390 m, 268 m and 132 m before them and passed
  at 32.2 m, 15.0 m (over the wire) and 28.1 m.
- **The unseen back is in the box.** With the lidar the hidden block's whole footprint is inside
  the kept box from the first report in every condition (0.0 m outside). The cameras alone
  first keep a box that leaves 6 m (noon), 65 m (dusk) and 45 m (rain) of it outside and grow
  it as they come closer.
- **Rain.** Kept 388 m before the block instead of 250 m, passed at 32.1 m instead of 26.8 m,
  and one false obstacle on the rain descent instead of three.
- **Clear noon and dusk: passed closer, not less safely.** 35.4 m and 35.5 m with the lidar,
  49.8 m and 38.5 m with the cameras alone. The planner keeps 25 m from the box (`PLN_MARGIN`);
  with the lidar the box is right at once and the path is planned once (one planner job at
  noon); the cameras alone grow their box and replan four times, turn later and harder and
  swing wider. In every condition the lidar's pass is 32 to 35 m: the margin and the detour's
  shape. A first version, with the cameras dropped on the light alone and 21 m of hidden depth,
  passed the dusk block at 24.7 m, inside the margin: that is what sections 5 and 8 fixed. At
  noon the block is kept 9 m (0.3 s) later with the lidar: the lidar's deeper box joins the
  cameras' cells under a new identity, whose pictures the lanes count again.
- **The wire** is seen only by the lidar: kept 268 m (night) and 212 m (noon, the sunlight
  raises the threshold) before its nearest point, and flown over 15 m above its top, the
  planner's vertical clearance (section 12).
- **Hills.** The lidar keeps none of the ridges. The cameras do, with the lidar or without
  (28 and 31 boxes, none higher than the ridges): their flat-ground limit (section 12).

## 11 Safety

- **It can only add.** The lidar's sightings enter the same map and report as the cameras'; the
  lanes' checks (CRC, counter, age, plausibility, persistence, vote) and their rule that a
  sensed obstacle never removes an uploaded one are unchanged
  ([sensed-obstacles.md](sensed-obstacles.md) section 8, C1 to C8). DAL C holds.
- **New failure condition FC25** ([FHA.md](../do178c/FHA.md)): loss of the lidar, detected (LIDAR
  FAIL), Minor; at night it is FC23 (VISION FAIL comes too). An undetected erroneous lidar is
  FC24, as for the cameras: frozen, bloomed and blinded scans are found by the scan's own check,
  a failed lidar by its BIT and the 300 ms timeout, a short reach by the extinction it measures.
- **The hidden space behind a face** is taken as occupied (section 5): the margin the planner
  keeps is not eaten by the back of an obstacle the lidar cannot see.
- **Rain.** Drops are left out by the neighbour rule (section 5); the rain missions keep no more
  false obstacles with the lidar than without (section 10). A drop taken for ground would hide
  what stands above it in its column: the run rule does not look past empty beams in the range
  where drops echo (section 5; 484 of 495 drops of a scan in heavy rain are counted as rain, the
  others have a farther drop in the very next beam).
- **Common cause.** The cameras and the lidar share the vision computer and its navigation input;
  a failure of the unit is VISION FAIL as before. They do not share the light: that is the point.
- **Eye safety** is a property of the hardware (class 1 at 1.55 µm), not of this software.
- **Switching it off** is a crew or maintenance action (`lidar off`) and is announced: LIDAR FAIL.
- **One caution per cause, and none that stays.** A unit that is silent, restarted or refused
  shows VISION FAIL alone; a lidar lost while reports come shows LIDAR FAIL (section 9). A
  restarted unit is heard again after 3 reports, and nothing it numbered before the restart
  confirms an obstacle.

## 12 Known limits

- **One wavelength, one weather.** In fog of 300 m the reach of a 25 mm wire is 137 m and the
  lidar is left out (LIDAR FAIL); at night in such fog nothing looks (VISION FAIL). A radar would
  be the weather complement; it is not part of this change.
- **The ground model is the scan's own.** A column's ground is followed from the lowest beam up;
  a slope steeper than 35° facing the aircraft is an obstacle (the safe side), a cliff edge can hide
  what is below it. Over the simulator's hills (slopes to 31 %) no false obstacle was kept.
- **Near face, then the hidden 61 m.** The box behind a face is a fixed depth, not the
  obstacle's: an obstacle deeper than 61 m is learned as the aircraft goes round it and its sides
  come into view, and a thin wall or a wire gets a box 61 m deep (the safe side: a wider berth,
  a planner that may find no way round in a narrow gap sooner).
- **Wires.** Found as long thin boxes whose top was seen, so the planner treats one as any
  obstacle with a known top: it climbs over it, 15 m above the top for the aircraft's reference
  point (`PLN_V_CLR`), when that is cheaper than going round its seen ends
  ([obstacle-avoidance.md](obstacle-avoidance.md)). The wire across the route was flown over at
  15.0 m (night) and 14.3 m (noon) from the nearest part of the helicopter. **Open:** a real
  power line has thinner earth wires above its conductors, which the lidar may not see, and its
  seen ends are not its ends; whether a wire should be reported with an open top (never flown
  over) and what the planner should then do is not decided. A wire seen end-on or parallel to
  the track returns little; nothing was measured below a 25 mm conductor. The Unreal image
  generator does not draw wires yet (shape 4 is sent, [cigi-ig.md](../icd/cigi-ig.md)).
- **Hills by day.** The cameras take ground that rises faster than 3 % for an obstacle
  ([vision.md](vision.md) section 12): over the simulator's ridges at noon they keep 28 boxes
  alone and 31 with the lidar, none higher than the ridges (the flight 50 m above them is not
  disturbed, but the 8 kept boxes are all terrain). The lidar follows the ground and keeps none
  of it; it does not yet give its ground to the cameras' ground removal.
- **A fitted unit that never sends a frame gives no caution.** The lanes take the unit as
  fitted from its first frame; nothing tells them of a unit that is fitted and dead from
  power-up. It would take a configuration item "vision computer fitted" in the lanes (the same
  in all three, in the configuration CRC), the start time then running from the lanes' own
  start, and the unit powered by default everywhere: today the scenario tests and the scenario
  files leave it off unless they ask, and each would show VISION FAIL 10 s after its start.
- **0.25° beams, not 0.2°.** The scan is 160 × 96 beams (15 360) for the same 40° × 24°: with
  both sensors an exposure takes 121 of the 128 releases of a frame period (section 7), which
  200 × 120 beams would not fit.
- **Rain drops** are modelled between 4 and 50 m only, with a single echo each; snow, dust and
  smoke are not modelled.
- **The simulated lidar is a class, not a product** (assumed values: [assumed-data.md](assumed-data.md)
  section 2); its scan is a raster at 10 Hz, not a real scan pattern with motion during the scan.
- **No moving obstacles**, as for the cameras.
- **Not flown in Unreal or with a pilot**: the measurements are the simulator's closed-loop
  missions and unit tests only.

## 13 Requirements and verification

| Requirement | Verified by |
|---|---|
| HLR-VIS-050 calibration | unit `vision lidar: exposures with one sensor or both` (refused calibrations); scenario `the unit started without calibration` |
| HLR-VIS-051 one exposure | unit `exposures with one sensor or both`, `the choice of sensors in the unit` |
| HLR-VIS-052 ground and obstacle echoes | unit `ground followed over flat ground and hills`, `a block and a wire in the map`; scenarios `a hilly route at night`, `at noon` |
| HLR-VIS-053 sightings | unit `a block and a wire in the map`, `rain left out`; scenarios `rain at night`, `a wire across the route` |
| HLR-VIS-054 checks | unit `the scan's own check`; scenario `lidar failure at night` |
| HLR-VIS-055 reach | unit `reach of the reference wire`, `the choice of sensors in the unit` |
| HLR-VIS-056, HLR-VIS-057 light and choice | unit `hysteresis of the choice`, `the choice of sensors in the unit`; scenarios `too dark for the cameras, the lidar sees`, `camera failure in flight, the lidar on` |
| HLR-VIS-058 lidar bit, version 2 | unit `vision report: layout, CRC and round trip`, `vision report: checks of a received report`; scenario flights `camera failures` |
| HLR-VIS-059 work in time | unit `exposures with one sensor or both` (121 releases) |
| HLR-FCS-360 version | unit `vision report: checks of a received report` (versions 1 and 3 refused by the decoder), `sensed obstacles: a version 1 report refused` (by the lane: nothing of it used, VISION FAIL) |
| HLR-FCS-361 LIDAR FAIL | unit `sensed obstacles: LIDAR FAIL`; scenarios `lidar failure at night`, `vision: no report accepted, VISION FAIL alone` |
| HLR-FCS-362 sensing state | unit `sensed obstacles: telemetry`, `sensed obstacles: LIDAR FAIL`; scenario `too dark for the cameras, the lidar sees` |
| HLR-FCS-363 one caution without a report | unit `sensed obstacles: a version 1 report refused`; scenarios `vision: no report accepted, VISION FAIL alone`, `vision: the unit starts again, sensing back` |
| HLR-FCS-364 a unit that starts again | unit `sensed obstacles: a unit that starts again` (5 million reports up, a fast return, a broken run, frozen, replayed); scenario `vision: the unit starts again, sensing back` |
| HLR-FCS-308 fitted from the first frame | unit `sensed obstacles: a version 1 report refused`, `sensed obstacles: VISION FAIL keeps what is kept`; scenario `vision: no report accepted, VISION FAIL alone` |
