/* GENERATED from params/fcs_vis.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_vis_params.h
 * @brief Sensed obstacles in the lanes: checks of the vision computer's reports, their vote across
 *        the lanes, the persistence and plausibility a sensed obstacle needs before the flight
 *        management acts on it (fcs_vis.c).
 *
 * Times in ms (counted in FMS steps of 25 ms, FMS_STEPS), distances and heights in m. The
 * reasons and the measurements are in docs/design/sensed-obstacles.md.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_vis.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-FVS-001 fcs_vis_params.h shall define each parameter of params/fcs_vis.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_VIS_PARAMS_H
#define FCS_VIS_PARAMS_H

#include "fcs_ccdl_params.h"
#include "hal_vision_params.h"
#include "azos/azos_types.h"

/* ---- Sizes ----------------------------------------------------------------------------------- */

/**
 * Vision identities followed at once, count.
 *
 * Twice the obstacles of one report (HAL_VIS_OBST_MAX, 8): the nearest eight change as the aircraft
 * flies, and an identity must keep its persistence count while it is out of the report. Valid range
 * 8 .. 64 count. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_TRK_MAX 16u

/**
 * Sensed obstacles the lanes keep and put in the obstacle map, count.
 *
 * As many as one report holds. The planner's map holds PLN_OBST_MAX (32) obstacles; the uploaded
 * ones always go in first, the sensed ones take the room left. Valid range 1 .. 32 count. Source:
 * design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_BOX_MAX 8u

/* ---- Reports and vote ------------------------------------------------------------------------ */

/**
 * Time a lane offers its last accepted report to the vote after it arrived, ms.
 *
 * Reports come at 40 Hz: six FMS steps ride over a few lost or refused reports without offering one
 * older than the vision computer's own pace check allows. Valid range 25 .. 1000 ms. Source:
 * design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_FRESH_MS 150u

/**
 * Report refused when its pictures were exposed longer ago than this when it was sent, ms.
 *
 * The vision computer clears its PACE bit at the same age (HLR-VIS-033); the lanes check it
 * themselves rather than trust the bit. Valid range 100 .. 2000 ms. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_AGE_MAX_MS 400u

/**
 * Own link without an accepted new report this long, once the vision computer has been heard: VIS
 * LINK, ms.
 *
 * Twenty reports: longer than any gap of a healthy link; the other lanes' copies keep the function
 * meanwhile (the vote). Valid range 50 .. 5000 ms. Source: design: sensed-obstacles.md. Status:
 * assumed.
 */
#define FVS_LINK_MS 500u

/**
 * The stale-data timeout: no valid voted report of a new picture this long, once one has been seen
 * (or the unit has talked for FVS_START_MS), sets VISION FAIL, ms.
 *
 * Ten pictures. Shorter would flash the caution on a single bad picture; longer leaves the crew
 * unaware while the aircraft covers 50 m a second. Only a new picture counts: the unit sends a
 * report every 25 ms whether or not it has worked a new picture (avionics-buses.md section 12), so
 * a unit stuck on one picture that still says VALID is stale too. Valid range 100 .. 10000 ms.
 * Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_FAIL_MS 1000u

/**
 * VISION FAIL ends only while valid reports of new pictures come at most this far apart, ms.
 *
 * The hysteresis of the timeout: set at 1 s without a new valid picture, cleared only by pictures
 * at most three apart (the unit's own pace check allows no more), so a unit whose gaps hover about
 * 1 s does not set and clear the caution in turn. Valid range 25 .. 1000 ms. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_FAIL_OK_MS 300u

/**
 * and has done so for this long, ms.
 *
 * Twenty pictures in a row: the unit is back, not passing through a good moment. The obstacles of
 * its reports are used meanwhile: only the caution waits. Valid range 0 .. 30000 ms. Source:
 * design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_FAIL_CLEAR_MS 2000u

/**
 * VISION FAIL, once set, stays at least this long, ms.
 *
 * Long enough for the crew to read it and for its voice message to end; a caution that comes and
 * goes faster is noise. Valid range 0 .. 60000 ms. Source: design: sensed-obstacles.md. Status:
 * assumed.
 */
#define FVS_FAIL_MIN_ON_MS 5000u

/**
 * VISION FAIL, once ended, is not set again for at least this long, ms.
 *
 * With the minimum on-time, a unit failing and recovering over and over sounds the caution at most
 * once in 7 s. It delays a new caution by at most 1 s beyond the timeout, and nothing else: the
 * kept obstacles and the flight management do not depend on the caution. Valid range 0 .. 60000 ms.
 * Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_FAIL_MIN_OFF_MS 2000u

/**
 * A unit whose reports have never been valid this long after its first one has failed (VISION
 * FAIL), ms.
 *
 * The simulated unit gives valid reports about 2 s after its first one (calibration, first maps);
 * 10 s covers a slow start without a caution, and a unit that cannot see from the start (too dark,
 * a failed camera) is still announced before take-off. Valid range 1000 .. 15000 ms. Source:
 * design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_START_MS 10000u

/**
 * Lanes offering reports without a majority this long: VIS VOTE, ms.
 *
 * A lane a report behind the others makes a step without a majority now and then; a second of it is
 * a fault. Valid range 100 .. 10000 ms. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_VOTE_MS 1000u

/* ---- Persistence and plausibility ------------------------------------------------------------ */

/**
 * An identity must have been in the voted reports for this long before the lanes act on it, ms.
 *
 * With FVS_CONFIRM_N, three pictures: the vision computer already needs three before it reports
 * (HLR-VIS-032); 0.3 s more costs 15 m at 50 m/s and drops the identities that flicker for a
 * picture or two (the false detection scenario). Valid range 0 .. 5000 ms. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_CONFIRM_MS 300u

/**
 * and in at least this many of its pictures, count.
 *
 * See FVS_CONFIRM_MS. Valid range 1 .. 255 count. Source: design: sensed-obstacles.md. Status:
 * assumed.
 */
#define FVS_CONFIRM_N 3u

/**
 * An identity not yet acted on is forgotten when not seen for this long, ms.
 *
 * Ten pictures: an identity that comes back after that starts its persistence again. Valid range
 * 100 .. 10000 ms. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_DROP_MS 1000u

/**
 * Good reports in a row, their message counters rising by exactly 1, that make a lane take up a new
 * sequence of counters once it has accepted none for FVS_LINK_MS: the unit started again, frames.
 *
 * A unit that starts again counts from 1, behind the last counter the lane accepted, and every
 * report was refused for as long as the unit had been up before. One old report played again, or
 * the same report sent over and over, never makes a rising run; three frames (75 ms at 40 Hz) are
 * the least that tell a run from a repeat and from two reports swapped, and cost less than a tenth
 * of the second VISION FAIL waits. Valid range 2 .. 20 frames. Source: design: sensed-obstacles.md.
 * Status: assumed.
 */
#define FVS_RESYNC_N 3u

/**
 * A refused report or obstacle keeps its maintenance fault this long; VIS LINK and VIS VOTE end
 * only when their condition has been false this long, ms.
 *
 * Long enough for the fault log and the maintenance page to show a single refusal; a link or a vote
 * that fails and recovers over and over makes one entry every 2 s at most, not one every few steps.
 * Valid range 0 .. 60000 ms. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_HOLD_MS 2000u

/**
 * A sensed obstacle whose centre is farther from the aircraft is refused as implausible, m.
 *
 * The vision computer reports obstacles whose near side is within 400 m (HLR-VIS-032); the largest
 * box it builds reaches 300 m beyond. More is a wrong position. Valid range 100 .. 5000 m. Source:
 * design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_PLACE_MAX_M 700.0f

/**
 * Smallest half length or half width of a plausible sensed obstacle, m.
 *
 * The map's cells are 4 m: the smallest box it builds has half sizes of 2 m. Valid range 0 .. 10 m.
 * Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_HALF_MIN_M 0.5f

/**
 * Largest half length or half width of a plausible sensed obstacle, m.
 *
 * A wall 1 km long seen whole gives 500 m; the map window (2 km) bounds any box. Valid range 10 ..
 * 1500 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_HALF_MAX_M 600.0f

/**
 * A sensed obstacle whose top is more than this below the ground under the aircraft is refused as
 * implausible, m.
 *
 * The ground ahead may fall below the ground under the aircraft; 50 m within 700 m is steeper than
 * the terrain the aircraft follows. Valid range 0 .. 1000 m. Source: design: sensed-obstacles.md.
 * Status: assumed.
 */
#define FVS_TOP_LOW_M 50.0f

/**
 * and whose top is more than this above it, m.
 *
 * Higher than any structure; an open top is reported as what was seen, not as this. Valid range 100
 * .. 10000 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_TOP_HIGH_M 1500.0f

/* ---- First sightings much nearer than expected ----------------------------------------------- */

/**
 * Range within which the vision computer reports an obstacle in view in any weather and light it
 * calls valid, m.
 *
 * The evaluation's shortest first report of an approach is 235 m (a 100 m wall in rain at 50 m/s;
 * the others 319 m and more, 380 to 550 m in clear air: vision.md section 9.1); 200 m leaves a
 * margin. The lanes have no measure of the visibility, so they take the worst weather the unit
 * still calls valid: in better weather it sees farther, so a nearer first sighting is even less
 * expected, and the test errs on the side of believing. Valid range 50 .. 700 m. Source: analysis:
 * tests/eval/vis_eval.c (vision.md section 9.1). Status: assumed.
 */
#define FVS_SEE_M 200.0f

/**
 * An obstacle counts as in view when its centre is within this angle of the heading, deg.
 *
 * The pictures are 480 pixels wide at a focal length of 500 pixels: 25.6 deg either side. The
 * matcher's window and the left-right check lose the edge columns and the heading is known to a
 * fraction of a degree; 20 deg is surely in the picture. Valid range 1 .. 25 deg. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_SEE_HALF_DEG 20.0f

/**
 * A first sighting is much nearer than expected when the obstacle had been in view within FVS_SEE_M
 * for this long before it, ms.
 *
 * The unit reports a new obstacle three pictures (0.3 s) after it first sees it, the report
 * reaching the lanes 0.1 s later; 1.5 s is three times that. Flying straight at it, the first
 * sighting is then at least 1.5 s of flight nearer than FVS_SEE_M: at most 170 m at 20 m/s, 155 m
 * at 30 m/s; in the hover, an obstacle in view for 1.5 s not reported before. Out of a turn it was
 * not in view, so it is not held back. Valid range 500 .. 10000 ms. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_SEE_LATE_MS 1500u

/**
 * The aircraft's position and heading are recorded this often for the test, ms.
 *
 * Ten FMS steps: at 50 m/s the aircraft moves 12.5 m between records, at 3 deg/s it turns 0.75 deg.
 * Valid range 25 .. 1000 ms. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_WAY_MS 250u

/**
 * Records kept: the present one and those of the last FVS_SEE_LATE_MS, count.
 *
 * Derived. Valid range 2 .. 64 count. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_WAY_N ((FVS_SEE_LATE_MS / FVS_WAY_MS) + 1u)

/**
 * The vision computer's picture period: each more picture asked of an identity is this much more
 * time, ms.
 *
 * Ten picture pairs a second (vision.md); the lanes ask pictures and the time they take together,
 * so a picture the unit leaves out is not made up by a shorter wait. Valid range 25 .. 1000 ms.
 * Source: design: docs/design/vision.md. Status: assumed.
 */
#define FVS_PIC_MS 100u

/**
 * A first sighting much nearer than expected must be counted in one more picture, and wait
 * FVS_PIC_MS more, for each this much its centre is inside FVS_SEE_M, m.
 *
 * The confirmation scales with how unexpected the sighting is: a centre 130 to 200 m away, no more
 * than usual; 60 to 130 m, one more picture; nearer (where rain's false obstacles came, 40 to 70 m
 * ahead), two. The centre, not the near side: the unit's first box of a large obstacle seen in part
 * is uncertain, and a large obstacle is the less likely to be rain. Waiting only delays credit,
 * which leaves the aircraft as it is without the vision computer (sensed-obstacles.md section 8,
 * C3), but it costs a real obstacle room: a 30 m block appearing 150 m ahead at 20 m/s has no
 * picture to spare (one more picture, 2 m, and it ended in the proximity hover instead of being
 * flown round: section 9). Valid range 1 .. 700 m. Source: analysis:
 * tests/scenarios/test_vision_missions.c, tests/eval/vis_eval.c (sensed-obstacles.md section 4.1).
 * Status: assumed.
 */
#define FVS_CLOSE_STEP_M 70.0f

/**
 * Most pictures asked beyond FVS_CONFIRM_N, count.
 *
 * Two pictures, 0.2 s, 4 to 6 m at 20 to 30 m/s. A longer wait does not tell rain's false
 * obstacles, which last minutes (the confidence does), and costs a real one appearing close the
 * room it has left. Valid range 0 .. 10 count. Source: design: sensed-obstacles.md. Status:
 * assumed.
 */
#define FVS_CLOSE_EXTRA_N 2u

/**
 * An identity first sighted much nearer than expected is believed only on a report whose confidence
 * is at least this, %.
 *
 * The confidence is the evidence of the obstacle's map cells: a cell is confirmed at 50 %
 * (VIS_EV_CONF of VIS_EV_MAX, three sightings); each later picture whose disparities put a sighting
 * in it adds 17 % (VIS_EV_HIT) and each picture that sees through it or past it takes some away.
 * Above 60 % the cells have been sighted again since they were confirmed, at the same place: the
 * disparities of later pictures agree with the first. Rain's false obstacles came at 45 to 50 % and
 * stayed there or fell (to 25 %) in the missions and the evaluation; real obstacles appearing 100
 * to 150 m ahead (mast, tower, building, wall, clear air and rain, vis_eval --appear) were at 59 to
 * 70 % in their first report and 60 to 85 % in their fourth. Valid range 0 .. 100 %. Source:
 * analysis: tests/scenarios/test_vision_missions.c, tests/eval/vis_eval.c (sensed-obstacles.md
 * section 4.1). Status: assumed.
 */
#define FVS_CLOSE_CONF_ON 60u

/**
 * and its count starts again on a report whose confidence is below this; in between, the picture
 * counts but does not make it believed, %.
 *
 * The hysteresis of the confidence: a cell just confirmed is at 50 %, so below it the unit's
 * evidence is falling and the count starts again; between 50 and 60 % the count goes on (real
 * obstacles' first reports came at 59 % and a thin mast's went 60, 70, 66, 60, 59 %) but the
 * identity is believed only on a report at 60 % or more. Once believed it is kept (HLR-FCS-303): a
 * confidence about the thresholds makes it believed once, never believed and disbelieved in turn.
 * Valid range 0 .. 100 %. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_CLOSE_CONF_OFF 50u

/* ---- Sensed obstacles kept ------------------------------------------------------------------- */

/**
 * A kept obstacle's box grows to hold the newly reported box when that passes it by more than this,
 * m.
 *
 * The box only grows (the careful side): it never shrinks, so a later, smaller estimate cannot let
 * a path closer. The tolerance keeps the map (and the plan) from changing at every picture for the
 * box's metre-scale wander. Valid range 0 .. 50 m. Source: design: sensed-obstacles.md. Status:
 * assumed.
 */
#define FVS_GROW_TOL_M 3.0f

/**
 * Added to the top of an obstacle whose top was not seen (above the picture), m.
 *
 * Its top is at least what was seen; 300 m makes the planner go round it, never over it. Valid
 * range 0 .. 2000 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_OPEN_TOP_M 300.0f

/**
 * A kept sensed obstacle is forgotten once its centre is this far from the aircraft, m.
 *
 * Behind the aircraft or far beside the route: no longer in the way. Until then it stays, whether
 * or not the vision computer still reports it (it may have failed). Valid range 500 .. 20000 m.
 * Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_KEEP_M 2000.0f

/* ---- Obstacle ahead and the stop ------------------------------------------------------------- */

/**
 * OBSTACLE AHEAD: a kept obstacle within this time along the ground track, s.
 *
 * At 30 m/s, 450 m: the range at which the vision computer reports (400 m) is within it, so the
 * caution comes with the first kept obstacle on the track; at 50 m/s (750 m) it still leaves the
 * crew 15 s. Valid range 1 .. 120 s. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_S 15.0f

/**
 * and passing closer than this beside its footprint, m.
 *
 * The proximity distance (PLN_PROX_D): a path planned round the obstacle passes at the planner's
 * margin (25 m) and does not raise it. Valid range 0 .. 200 m. Source: design: sensed-obstacles.md.
 * Status: assumed.
 */
#define FVS_AHEAD_D_M 15.0f

/**
 * and with the aircraft lower than this above its top, m.
 *
 * The planner's vertical clearance (PLN_V_CLR). Valid range 0 .. 200 m. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_H_M 15.0f

/**
 * Ground speed below which no obstacle counts as ahead, m/s.
 *
 * In the hover the track has no direction worth projecting. Valid range 0 .. 20 m/s. Source:
 * design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_V 3.0f

/**
 * Once an obstacle is ahead, the test goes on with FVS_AHEAD_D_M and FVS_AHEAD_H_M this much
 * larger, m.
 *
 * The hysteresis of the test: a track passing 15 m beside a box, or a height 15 m above its top,
 * moves by a few metres with wind and the controller; 5 m keeps OBSTACLE AHEAD from following
 * those. Valid range 0 .. 100 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_HYST_M 5.0f

/**
 * and with FVS_AHEAD_S this much longer, s.
 *
 * A box at the end of the 15 s look moves in and out of it as the ground speed changes by a few
 * metres a second; 2 s is 13 % of the look. Valid range 0 .. 60 s. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_HYST_S 2.0f

/**
 * and with FVS_AHEAD_V this much lower, m/s.
 *
 * Slowing to the hover the ground speed passes 3 m/s with gusts of about 1 m/s. Valid range 0 .. 10
 * m/s. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_V_HYST 1.0f

/**
 * OBSTACLE AHEAD ends only when its condition has been false this long, ms.
 *
 * A caution that comes and goes within a turn is noise to the crew. Valid range 0 .. 30000 ms.
 * Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_HOLD_MS 3000u

/**
 * OBSTACLE AHEAD, once set, stays at least this long, ms.
 *
 * Long enough for the crew to read it and for its voice message to end. Valid range 0 .. 60000 ms.
 * Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_MIN_ON_MS 5000u

/**
 * OBSTACLE AHEAD, once ended, is not set again for at least this long, ms.
 *
 * With the minimum on-time and the hold, the caution sounds at most once in 7 s. It delays only the
 * caution: the flight management plans round a kept obstacle and holds before it whatever the
 * caution shows. Valid range 0 .. 60000 ms. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_AHEAD_MIN_OFF_MS 2000u

/**
 * Deceleration counted on to stop: that of the automatic hover the hold engages, m/s^2.
 *
 * The FMS hold engages HOVER, which winds the speed down at GUI_AH_DECEL (1.5 m/s^2; the unit tests
 * check that the two are equal). Valid range 0.1 .. 5 m/s^2. Source: design: sensed-obstacles.md.
 * Status: assumed.
 */
#define FVS_STOP_DECEL 1.5f

/**
 * Time from the hold to the deceleration counted on to stop, s.
 *
 * The speed reference starts to wind down at once; the aircraft follows it within about a second
 * (control-law-design.md 5.3). Valid range 0 .. 10 s. Source: design: sensed-obstacles.md. Status:
 * assumed.
 */
#define FVS_STOP_REACT_S 1.0f

/**
 * Added to the stopping distance: the hold starts while the obstacle's margin is farther than the
 * stop plus this, m.
 *
 * The planner's margin (25 m) is the edge counted; 30 m more covers the error of the box's near
 * side at 300 m (median -5 to -33 m, on the near side: docs/design/vision.md section 9). Valid
 * range 0 .. 500 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_STOP_BUF_M 30.0f

/**
 * Distance along the path flown checked against the kept obstacles, m.
 *
 * Beyond any stopping distance (833 m at 50 m/s) and the farthest reported obstacle. Valid range
 * 100 .. 20000 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_LOOK_M 3000.0f

/**
 * A path leg crosses an obstacle's margin when more than this of it lies inside, m.
 *
 * The planner's paths touch the margins at their corners; a touch is not a crossing. Valid range 0
 * .. 20 m. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_CLIP_MIN_M 1.0f

/* ---- Message on CCDL channel 2 (docs/icd/avionics-buses.md section 4) ------------------------ */

/**
 * Message type in byte 1: lane vision message (channel 2), ASCII 'V'.
 *
 * ICD. Valid range 0 .. 255. Source: icd. Status: assumed.
 */
#define FVS_MSG_TYPE 0x56u

/**
 * One obstacle in the message: identity, confidence, flags, age (one byte each), latitude and
 * longitude codes, half length, half width, heading and top, bytes.
 *
 * The record of the report (docs/icd/vision-report.md section 3). Valid range 28 .. 28 bytes.
 * Source: icd. Status: assumed.
 */
#define FVS_MSG_OBST_BYTES 28u

/**
 * Payload before and after the obstacles: offered (1), message counter (4), frame counter (4),
 * exposure (4), status (1), obstacle count (1), kept set CRC (4), bytes.
 *
 * ICD. Valid range 19 .. 19 bytes. Source: icd. Status: assumed.
 */
#define FVS_MSG_FIXED 19u

/**
 * Payload of the vision message, bytes.
 *
 * ICD. Source: icd. Status: assumed.
 */
#define FVS_MSG_PAYLOAD (FVS_MSG_FIXED + (HAL_VIS_OBST_MAX * FVS_MSG_OBST_BYTES))

/**
 * Whole vision message, bytes.
 *
 * HAL_CCDL_MAX at most. ICD. Source: icd. Status: assumed.
 */
#define FVS_MSG_BYTES (FCS_CCDL_HDR_BYTES + FVS_MSG_PAYLOAD + FCS_CCDL_CRC_BYTES)

/**
 * One kept obstacle serialised for the set CRC: latitude and longitude codes, half length, half
 * width, heading, top, identity, open, bytes.
 *
 * Byte by byte, so the CRC is the same in every lane whatever the memory layout. Valid range 26 ..
 * 26 bytes. Source: design: sensed-obstacles.md. Status: assumed.
 */
#define FVS_BOX_BYTES 26u

/* ---- Telemetry ------------------------------------------------------------------------------- */

/**
 * Each kept obstacle is given in the telemetry for this long, in turn, ms.
 *
 * The ground station reads the status a few times a second (PLN_TLM_HOLD_MS for the path's pages);
 * eight obstacles come round in 4 s. Valid range 25 .. 5000 ms. Source: design:
 * sensed-obstacles.md. Status: assumed.
 */
#define FVS_TLM_HOLD_MS 500u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FVS_TRK_MAX) >= 8u) && ((FVS_TRK_MAX) <= 64u), prm_FVS_TRK_MAX);
AZOS_STATIC_ASSERT(((FVS_BOX_MAX) >= 1u) && ((FVS_BOX_MAX) <= 32u), prm_FVS_BOX_MAX);
AZOS_STATIC_ASSERT(((FVS_FRESH_MS) >= 25u) && ((FVS_FRESH_MS) <= 1000u), prm_FVS_FRESH_MS);
AZOS_STATIC_ASSERT(((FVS_AGE_MAX_MS) >= 100u) && ((FVS_AGE_MAX_MS) <= 2000u), prm_FVS_AGE_MAX_MS);
AZOS_STATIC_ASSERT(((FVS_LINK_MS) >= 50u) && ((FVS_LINK_MS) <= 5000u), prm_FVS_LINK_MS);
AZOS_STATIC_ASSERT(((FVS_FAIL_MS) >= 100u) && ((FVS_FAIL_MS) <= 10000u), prm_FVS_FAIL_MS);
AZOS_STATIC_ASSERT(((FVS_FAIL_OK_MS) >= 25u) && ((FVS_FAIL_OK_MS) <= 1000u), prm_FVS_FAIL_OK_MS);
AZOS_STATIC_ASSERT((FVS_FAIL_CLEAR_MS) <= 30000u, prm_FVS_FAIL_CLEAR_MS);
AZOS_STATIC_ASSERT((FVS_FAIL_MIN_ON_MS) <= 60000u, prm_FVS_FAIL_MIN_ON_MS);
AZOS_STATIC_ASSERT((FVS_FAIL_MIN_OFF_MS) <= 60000u, prm_FVS_FAIL_MIN_OFF_MS);
AZOS_STATIC_ASSERT(((FVS_START_MS) >= 1000u) && ((FVS_START_MS) <= 15000u), prm_FVS_START_MS);
AZOS_STATIC_ASSERT(((FVS_VOTE_MS) >= 100u) && ((FVS_VOTE_MS) <= 10000u), prm_FVS_VOTE_MS);
AZOS_STATIC_ASSERT((FVS_CONFIRM_MS) <= 5000u, prm_FVS_CONFIRM_MS);
AZOS_STATIC_ASSERT(((FVS_CONFIRM_N) >= 1u) && ((FVS_CONFIRM_N) <= 255u), prm_FVS_CONFIRM_N);
AZOS_STATIC_ASSERT(((FVS_DROP_MS) >= 100u) && ((FVS_DROP_MS) <= 10000u), prm_FVS_DROP_MS);
AZOS_STATIC_ASSERT(((FVS_RESYNC_N) >= 2u) && ((FVS_RESYNC_N) <= 20u), prm_FVS_RESYNC_N);
AZOS_STATIC_ASSERT((FVS_HOLD_MS) <= 60000u, prm_FVS_HOLD_MS);
AZOS_STATIC_ASSERT(((FVS_SEE_LATE_MS) >= 500u) && ((FVS_SEE_LATE_MS) <= 10000u), prm_FVS_SEE_LATE_MS);
AZOS_STATIC_ASSERT(((FVS_WAY_MS) >= 25u) && ((FVS_WAY_MS) <= 1000u), prm_FVS_WAY_MS);
AZOS_STATIC_ASSERT(((FVS_WAY_N) >= 2u) && ((FVS_WAY_N) <= 64u), prm_FVS_WAY_N);
AZOS_STATIC_ASSERT(((FVS_PIC_MS) >= 25u) && ((FVS_PIC_MS) <= 1000u), prm_FVS_PIC_MS);
AZOS_STATIC_ASSERT((FVS_CLOSE_EXTRA_N) <= 10u, prm_FVS_CLOSE_EXTRA_N);
AZOS_STATIC_ASSERT((FVS_CLOSE_CONF_ON) <= 100u, prm_FVS_CLOSE_CONF_ON);
AZOS_STATIC_ASSERT((FVS_CLOSE_CONF_OFF) <= 100u, prm_FVS_CLOSE_CONF_OFF);
AZOS_STATIC_ASSERT((FVS_AHEAD_HOLD_MS) <= 30000u, prm_FVS_AHEAD_HOLD_MS);
AZOS_STATIC_ASSERT((FVS_AHEAD_MIN_ON_MS) <= 60000u, prm_FVS_AHEAD_MIN_ON_MS);
AZOS_STATIC_ASSERT((FVS_AHEAD_MIN_OFF_MS) <= 60000u, prm_FVS_AHEAD_MIN_OFF_MS);
AZOS_STATIC_ASSERT((FVS_MSG_TYPE) <= 255u, prm_FVS_MSG_TYPE);
AZOS_STATIC_ASSERT(((FVS_MSG_OBST_BYTES) >= 28u) && ((FVS_MSG_OBST_BYTES) <= 28u), prm_FVS_MSG_OBST_BYTES);
AZOS_STATIC_ASSERT(((FVS_MSG_FIXED) >= 19u) && ((FVS_MSG_FIXED) <= 19u), prm_FVS_MSG_FIXED);
AZOS_STATIC_ASSERT(((FVS_BOX_BYTES) >= 26u) && ((FVS_BOX_BYTES) <= 26u), prm_FVS_BOX_BYTES);
AZOS_STATIC_ASSERT(((FVS_TLM_HOLD_MS) >= 25u) && ((FVS_TLM_HOLD_MS) <= 5000u), prm_FVS_TLM_HOLD_MS);

#endif /* FCS_VIS_PARAMS_H */
