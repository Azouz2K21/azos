/* GENERATED from params/sim_ig.ini by tools/gen_params.py - do not edit. */
/**
 * @file ig_params.h
 * @brief Parameters of the image generator link (sim/ig_host.c, sim/ig_geo.c): network, rates,
 *        identifiers of the parts and components defined in docs/icd/cigi-ig.md, the geometry that
 *        turns the model's state into part angles, and the weather mapping. Units in the names or
 *        comments. Test equipment: not airborne software.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_ig.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_IG_PARAMS_H
#define SIM_IG_PARAMS_H

/* ---- Units and mathematics ------------------------------------------------------------------- */

/**
 * (Units and mathematics).
 *
 * Source: definition. Status: assumed.
 */
#define IG_PI 3.14159265358979323846

/**
 * (Units and mathematics).
 *
 * Source: definition. Status: assumed.
 */
#define IG_DEG_PER_RAD (180.0 / IG_PI)

/**
 * (Units and mathematics).
 *
 * Source: definition. Status: assumed.
 */
#define IG_RAD_PER_DEG (IG_PI / 180.0)

/**
 * (Units and mathematics).
 *
 * Source: definition. Status: assumed.
 */
#define IG_TWO_PI (2.0 * IG_PI)

/**
 * (Units and mathematics), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FULL_CIRCLE_DEG 360.0

/**
 * (Units and mathematics), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HALF_CIRCLE_DEG 180.0

/**
 * geo.js: ((lon + 540) % 360) - 180, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_LON_WRAP_OFFSET_DEG 540.0

/**
 * (Units and mathematics).
 *
 * Source: definition. Status: assumed.
 */
#define IG_S_PER_US 1.0e-6

/**
 * (Units and mathematics).
 *
 * Source: definition. Status: assumed.
 */
#define IG_MS_PER_S 1000.0

/**
 * (Units and mathematics).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_PERCENT 100.0

/**
 * (Units and mathematics).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HALF 0.5

/**
 * (Units and mathematics).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_G_MPS2 9.80665

/* ---- Geodesy (groundstation/js/geo.js) ------------------------------------------------------- */

/**
 * (Geodesy).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WGS84_A_M 6378137.0

/**
 * (Geodesy).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WGS84_F (1.0 / 298.257223563)

/**
 * First eccentricity squared.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WGS84_E2 (IG_WGS84_F * (2.0 - IG_WGS84_F))

/**
 * Below this the point is the origin, rad.
 *
 * toLocal. Source: assumed. Status: assumed.
 */
#define IG_GEO_TINY_ANGLE_RAD 1.0e-12

/**
 * Below this the point is the origin.
 *
 * toGeo. Source: assumed. Status: assumed.
 */
#define IG_GEO_TINY_DIST_M 1.0e-6

/**
 * Step north used to find the grid convergence.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_GEO_CONVERGENCE_STEP_M 100.0

/**
 * geo.js DEFAULT_ORIGIN, deg.
 *
 * "AZOS pad". Source: assumed. Status: assumed.
 */
#define IG_DEFAULT_ORIGIN_LAT_DEG 52.0

/**
 * (Geodesy), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_DEFAULT_ORIGIN_LON_DEG 5.0

/**
 * (Geodesy).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_DEFAULT_ORIGIN_ELEV_M 0.0

/**
 * (Geodesy), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_LAT_LIMIT_DEG 90.0

/**
 * (Geodesy).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ELEV_MIN_M (-500.0)

/**
 * (Geodesy).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ELEV_MAX_M 9000.0

/* ---- Network --------------------------------------------------------------------------------- */

/**
 * UDP port the IG listens on.
 *
 * CIGI defines none. Source: standard: CIGI defines none. Status: assumed.
 */
#define IG_DEFAULT_PORT 47100u

/**
 * (Network).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_PORT_MAX 65535L

/**
 * Number base of ports in the command text.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_DECIMAL 10

/**
 * Largest message: one Ethernet frame less IP and UDP headers, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_MSG_MAX_BYTES 1400u

/**
 * Receive buffer, bytes.
 *
 * an IG message is small. Source: assumed. Status: assumed.
 */
#define IG_RX_BUF_BYTES 2048u

/**
 * Messages read per poll at most.
 *
 * Source: definition. Status: assumed.
 */
#define IG_RX_MAX_PER_POLL 64u

/**
 * "host:port" text.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ADDR_TEXT_MAX 96u

/**
 * Host name or address.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HOST_TEXT_MAX 80u

/**
 * Winsock version requested.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WINSOCK_MAJOR 2u

/**
 * (Network).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WINSOCK_MINOR 2u

/**
 * Repeated link failures: event for the first and then every 600th.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_REPORT_EVERY 600u

/* ---- Rates (frames at IG_FRAME_HZ; phases spread the slow packets over the frames) ----------- */

/**
 * Entity, rates and articulated parts every frame, Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FRAME_HZ 60.0

/**
 * Components (lights, engines, rotor, system, view mode): 10 Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_COMPONENT_EVERY 6u

/**
 * (Rates).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_COMPONENT_PHASE 1u

/**
 * HOT requests: 10 Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HOT_EVERY 6u

/**
 * (Rates).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HOT_PHASE 4u

/**
 * Celestial, atmosphere, weather: 1 Hz.
 *
 * and at once on change. Source: assumed. Status: assumed.
 */
#define IG_ENV_EVERY 60u

/**
 * (Rates).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ENV_PHASE 2u

/**
 * View definition and control: 1 Hz.
 *
 * and at once on change. Source: assumed. Status: assumed.
 */
#define IG_VIEW_EVERY 60u

/**
 * (Rates).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_VIEW_PHASE 3u

/**
 * System web server component (the simulator's HTTP port): 1 Hz.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WEB_EVERY 60u

/**
 * (Rates).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_WEB_PHASE 5u

/**
 * No Start of Frame for this long: IG disconnected.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_LINK_TIMEOUT_S 1.0

/**
 * IG frame-rate averaging window.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FPS_WINDOW_S 1.0

/**
 * Send times kept for the round-trip latency.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TX_HISTORY 64u

/**
 * A HOT answer older than this is no longer used.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HOT_STALE_S 2.0

/* ---- Identifiers (docs/icd/cigi-ig.md) ------------------------------------------------------- */

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_OWNSHIP_ID 0u

/**
 * Entity type of the light twin in the IG's model table.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_OWNSHIP_TYPE 135u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_VIEW_ID 0u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_VIEW_GROUP 0u

/**
 * Global (round-earth) database: no load requests.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_DATABASE 0

/**
 * Yaw = rotor azimuth (blade 1 over the tail = 0), deg.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_MR_HUB 1u

/**
 * Blades 1..4: roll = pitch, pitch = flap, yaw = lead-lag, deg.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_MR_BLADE1 2u

/**
 * z = -rise (m), roll = right side down, pitch = front up, deg.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_SWASHPLATE 6u

/**
 * Servo rams fwd, left, right, tail: x = extension, m.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_SERVO_FWD 7u

/**
 * Yaw = fan azimuth, deg.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_TR_HUB 11u

/**
 * Roll = fan blade pitch, deg.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_TR_BLADES 12u

/**
 * Pitch = stick forward, roll = stick right, deg.
 *
 * Source: definition. Status: imported.
 */
#define IG_PART_CYCLIC 13u

/**
 * Pitch = lever up, deg.
 *
 * Source: definition. Status: imported.
 */
#define IG_PART_COLLECTIVE 14u

/**
 * x = right pedal forward, m.
 *
 * left pedal opposite. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_PEDALS 15u

/**
 * z = gear travel relative to the fuselage (down positive), m.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_SKIDS 16u

/**
 * Yaw = pan right, pitch = tilt up, deg.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_PART_SEARCHLIGHT 17u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status:
 * assumed.
 */
#define IG_COMP_NAV_LIGHTS 1u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status:
 * assumed.
 */
#define IG_COMP_STROBE 2u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status:
 * assumed.
 */
#define IG_COMP_LANDING_LIGHT 3u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status:
 * assumed.
 */
#define IG_COMP_SEARCHLIGHT 4u

/**
 * Engine 2 is IG_COMP_ENGINE1 + 1.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_COMP_ENGINE1 5u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_COMP_ROTOR 7u

/**
 * Components of the system (class System) and of the view.
 *
 * class View. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_COMP_SYS_ORIGIN 1u

/**
 * Components of the system (class System) and of the view.
 *
 * class View. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_COMP_SYS_STATE 2u

/**
 * System component: the simulator's web server (State 1, Component Data 1 = its HTTP port), so the
 * IG finds the display pages.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_COMP_SYS_WEB 3u

/**
 * Components of the system (class System) and of the view.
 *
 * class View. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_COMP_VIEW_MODE 1u

/**
 * View component: the cockpit view's glance at the panel (Component Data 1 = the glance presses,
 * 2-6 = the glance look).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_COMP_VIEW_GLANCE 2u

/**
 * Component Data 1.
 *
 * index into the data array. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_WORD_A 0u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_WORD_B 1u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_WORD_C 2u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_WORD_D 3u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_WORD_E 4u

/**
 * (Identifiers).
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_WORD_F 5u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_ACT_FWD 0u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_ACT_LEFT 1u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_ACT_RIGHT 2u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_ACT_TAIL 3u

/**
 * Entity alpha.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_ALPHA_OPAQUE 255u

/**
 * Euler rates: cos(pitch) kept above this.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_COS_MIN 1.0e-3

/**
 * One number in the status text.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_NUM_TEXT_MAX 32u

/**
 * HOT requests.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: imported.
 */
#define IG_HOT_ID_OWNSHIP 0u

/**
 * Point queries kept ("hot <n> <e>"); identifiers 1..8.
 *
 * Source: icd: Identifiers (docs/icd/cigi-ig.md). Status: assumed.
 */
#define IG_HOT_QUERIES 8u

/* ---- Rotor and drive geometry (sim/heli.c: R_MR 5.1 m, OMEGA0 41.5 rad/s, 4 blades) ---------- */

/**
 * (Rotor and drive geometry).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_MR_BLADES 4u

/**
 * 100 % rotor speed.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_OMEGA_NOMINAL_RAD_S 41.5

/**
 * Fenestron to main rotor speed.
 *
 * about 3,530 / 395 rpm. Source: analysis: about 3,530 / 395 rpm. Status: assumed.
 */
#define IG_TR_GEAR_RATIO 8.95

/**
 * Rotor component "turning" above this rotor speed, %.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_NR_TURNING_PCT 5.0

/**
 * Coning with thrust = weight at 100 %, deg.
 *
 * precone of a bearingless hub. Source: assumed. Status: assumed.
 */
#define IG_CONING_AT_1G_DEG 2.5

/**
 * (Rotor and drive geometry), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CONING_MIN_DEG (-2.0)

/**
 * (Rotor and drive geometry), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CONING_MAX_DEG 8.0

/**
 * Static droop of a stopped blade, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_DROOP_DEG 1.5

/**
 * Blade lag behind the hub at maximum continuous power, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_LAG_AT_MCP_DEG 1.2

/**
 * Maximum continuous power.
 *
 * heli.c P_MCP. Source: assumed. Status: assumed.
 */
#define IG_MCP_W 450000.0

/**
 * Mass of the model, kg.
 *
 * heli.c MASS. Source: assumed. Status: assumed.
 */
#define IG_MASS_KG 2700.0

/**
 * Main servo extension at command +1.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SERVO_STROKE_M 0.045

/**
 * Tail servo extension at command +1.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TAIL_SERVO_STROKE_M 0.030

/**
 * Forward servo ahead of the mast.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SWASH_FWD_ARM_M 0.25

/**
 * Left and right servos behind the mast.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SWASH_AFT_ARM_M 0.125

/**
 * Left and right servos either side of the centre line.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SWASH_SIDE_ARM_M 0.2165

/**
 * Stick angle at full deflection, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CYCLIC_TRAVEL_DEG 12.0

/**
 * Lever angle from bottom to top, deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_COLLECTIVE_TRAVEL_DEG 20.0

/**
 * Pedal travel at full deflection.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_PEDAL_TRAVEL_M 0.08

/**
 * Four contact points of 100 kN/m.
 *
 * heli.c SKID_K. Source: definition. Status: assumed.
 */
#define IG_SKID_STIFFNESS_N_PER_M 400000.0

/**
 * (Rotor and drive geometry).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SKID_TRAVEL_MAX_M 0.15

/* ---- Views ----------------------------------------------------------------------------------- */

/**
 * Pilot's design eye (right-hand seat) ahead of the reference point, m.
 *
 * the ground station's AIRCRAFT.EYE[0], so the IG's cockpit view matches the glTF model's cockpit;
 * tools/check_rules.py --check compares them. Source: design: docs/design/heli-model.md (Eye point
 * and glass). Status: assumed.
 */
#define IG_EYE_X_M 1.42

/**
 * Pilot's eye right of the centre line (right-hand seat), m.
 *
 * AIRCRAFT.EYE[2]. Source: design: docs/design/heli-model.md (Eye point and glass). Status:
 * assumed.
 */
#define IG_EYE_Y_M 0.38

/**
 * Pilot's eye above the reference point (body z is down), m.
 *
 * -AIRCRAFT.EYE[1]: 0.76 m above the seat pan. Source: design: docs/design/heli-model.md (Eye point
 * and glass). Status: assumed.
 */
#define IG_EYE_Z_M (-0.18)

/**
 * Horizontal field of view: the cockpit view's resting look, deg.
 *
 * the ground station's CAMERA.FOV.COCKPIT, 64 deg vertical, at 16:9 (2 atan(16/9 tan 32 deg));
 * tools/check_rules.py --check compares them. Source: design: docs/design/heli-model.md (Eye point
 * and glass). Status: assumed.
 */
#define IG_FOV_DEFAULT_DEG 96.01

/**
 * Cockpit view's resting look: yaw right of the nose (View Control), deg.
 *
 * -CAMERA.COCKPIT.BASE_YAW (the ground station counts yaw to the left). Valid range -180.0 .. 180.0
 * deg. Source: design: docs/design/heli-model.md (Eye point and glass). Status: assumed.
 */
#define IG_VIEW_YAW_DEG 0.0

/**
 * Cockpit view's resting look: pitch above the aircraft's nose (View Control), deg.
 *
 * CAMERA.COCKPIT.BASE_PITCH: straight ahead, the horizon in the upper third, the PFD and the engine
 * display whole. Valid range -90.0 .. 90.0 deg. Source: design: docs/design/heli-model.md (Eye
 * point and glass). Status: assumed.
 */
#define IG_VIEW_PITCH_DEG (-12.0)

/**
 * Glance at the panel: yaw right of the nose (15 deg left, toward the panel centre), deg.
 *
 * -CAMERA.COCKPIT.GLANCE.YAW. Valid range -180.0 .. 180.0 deg. Source: design:
 * docs/design/heli-model.md (Eye point and glass). Status: assumed.
 */
#define IG_GLANCE_YAW_DEG (-15.0)

/**
 * Glance at the panel: pitch above the nose (all five displays in view), deg.
 *
 * CAMERA.COCKPIT.GLANCE.PITCH. Valid range -90.0 .. 90.0 deg. Source: design:
 * docs/design/heli-model.md (Eye point and glass). Status: assumed.
 */
#define IG_GLANCE_PITCH_DEG (-24.0)

/**
 * Glance at the panel: horizontal field of view, deg.
 *
 * CAMERA.COCKPIT.GLANCE.FOV, 64 deg vertical, at 16:9. Valid range 1.0 .. 170.0 deg. Source:
 * design: docs/design/heli-model.md (Eye point and glass). Status: assumed.
 */
#define IG_GLANCE_FOV_DEG 96.01

/**
 * Glance at the panel: eased in and out over this time (smoothstep), s.
 *
 * CAMERA.COCKPIT.GLANCE.TIME_S. Valid range 0.0 .. 10.0 s. Source: design:
 * docs/design/heli-model.md (Eye point and glass). Status: assumed.
 */
#define IG_GLANCE_TIME_S 0.6

/**
 * Glance key (the IG's P) held this long or longer: the glance ends on release, s.
 *
 * CAMERA.COCKPIT.GLANCE.HOLD_S. Valid range 0.0 .. 10.0 s. Source: design:
 * docs/design/heli-model.md (Eye point and glass). Status: assumed.
 */
#define IG_GLANCE_HOLD_S 0.35

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FOV_MIN_DEG 20.0

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FOV_MAX_DEG 150.0

/**
 * (Views).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_NEAR_M 0.05

/**
 * (Views).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FAR_M 300000.0

/**
 * Default tower eye about the origin.
 *
 * Source: analysis: Default tower eye about the origin. Status: assumed.
 */
#define IG_TOWER_N_M (-250.0)

/**
 * (Views).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOWER_E_M 180.0

/**
 * Above the origin's elevation.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOWER_HEIGHT_M 25.0

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SEARCH_PAN_DEFAULT_DEG 0.0

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SEARCH_TILT_DEFAULT_DEG (-20.0)

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SEARCH_PAN_LIMIT_DEG 120.0

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SEARCH_TILT_MIN_DEG (-90.0)

/**
 * (Views), deg.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_SEARCH_TILT_MAX_DEG 10.0

/* ---- Lights (automatic mode) ----------------------------------------------------------------- */

/**
 * Landing light on below this height with the rotor turning.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_LANDING_LIGHT_HEIGHT_M 150.0

/**
 * (Lights), %.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_LANDING_LIGHT_NR_PCT 50.0

/* ---- Weather and time ------------------------------------------------------------------------ */

/**
 * (Weather and time).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_QNH_HPA 1013.25

/**
 * Humidity with no rain and good visibility, %.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HUMIDITY_DRY_PCT 50.0

/**
 * Humidity in rain or fog, %.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_HUMIDITY_WET_PCT 95.0

/**
 * Visibility below which the air counts as fog.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_FOG_VIS_M 1000.0

/**
 * Cloud layer thickness at no cover.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CLOUD_THICK_MIN_M 300.0

/**
 * ... plus this times the cover.
 *
 * Source: definition. Status: assumed.
 */
#define IG_CLOUD_THICK_PER_COVER_M 1500.0

/**
 * (Weather and time).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CLOUD_TRANSITION_M 150.0

/**
 * Visibility inside the cloud.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CLOUD_VIS_M 60.0

/**
 * 7 oktas and more: stratus.
 *
 * nimbostratus in rain. Source: assumed. Status: assumed.
 */
#define IG_COVER_OVERCAST 0.875

/**
 * 4 oktas and more: stratocumulus; less: cumulus.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_COVER_BROKEN 0.5

/**
 * Rain above this under broken cloud: cumulonimbus.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_RAIN_HEAVY 0.7

/**
 * (Weather and time).
 *
 * Source: definition. Status: assumed.
 */
#define IG_HOURS_PER_DAY 24.0

/**
 * (Weather and time).
 *
 * Source: definition. Status: assumed.
 */
#define IG_MINUTES_PER_HOUR 60.0

/**
 * Earth rotation: local mean solar time = UTC + lon / 15.
 *
 * Source: definition. Status: assumed.
 */
#define IG_DEG_PER_HOUR 15.0

/**
 * struct tm years.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TM_YEAR_BASE 1900

/**
 * struct tm months start at 0.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TM_MONTH_BASE 1

/**
 * Hour used when normalising a date.
 *
 * away from DST changes. Source: assumed. Status: assumed.
 */
#define IG_NOON_H 12

/**
 * (Weather and time).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_YEAR_MIN 1900

/**
 * (Weather and time).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_YEAR_MAX 2200

/**
 * (Weather and time).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_MONTHS 12

/**
 * (Weather and time).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_DAYS_MAX 31

/**
 * yyyy-mm-dd.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_DATE_FIELDS 3

/* ---- Text ------------------------------------------------------------------------------------ */

/**
 * Command line copy.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CMD_MAX 256u

/**
 * (Text).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_CMD_TOKENS 8u

/**
 * Status object for the ground station.
 *
 * Source: icd: Status object for the ground station. Status: imported.
 */
#define IG_STATUS_JSON_MAX 768u

/**
 * "ig <sub>", "hot" + 1.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB 2

/**
 * "ig <sub> <a>".
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB1 3

/**
 * "ig <sub> <a> <b>", "hot <n> <e>" is IG_ARGS_SUB1.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB2 4

/**
 * "ig <sub> <a> <b> <c>".
 *
 * Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB3 5

/**
 * Token of the first argument of "ig <sub>".
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOK_A 2

/**
 * (Text).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOK_B 3

/**
 * (Text).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOK_C 4

/**
 * "hot <n> <e>".
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOK_HOT_N 1

/**
 * (Text).
 *
 * Source: assumed. Status: assumed.
 */
#define IG_TOK_HOT_E 2

/**
 * Down component of a north-east-down vector.
 *
 * Source: assumed. Status: assumed.
 */
#define IG_NED_DOWN 2u

#endif /* SIM_IG_PARAMS_H */
