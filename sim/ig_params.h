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

#include "heli_params.h"
#include "azos/azos_types.h"

/* ---- Units and mathematics ------------------------------------------------------------------- */

/**
 * (Units and mathematics).
 *
 * Source: definition: pi.
 */
#define IG_PI 3.14159265358979323846

/**
 * (Units and mathematics), deg/rad.
 *
 * Source: definition: 180 / pi degrees per radian.
 */
#define IG_DEG_PER_RAD (180.0 / IG_PI)

/**
 * (Units and mathematics), rad/deg.
 *
 * Source: definition: pi / 180 radians per degree.
 */
#define IG_RAD_PER_DEG (IG_PI / 180.0)

/**
 * (Units and mathematics), rad.
 *
 * Source: definition: 2 pi, a full turn in radians.
 */
#define IG_TWO_PI (2.0 * IG_PI)

/**
 * (Units and mathematics), deg.
 *
 * Source: definition: a full turn.
 */
#define IG_FULL_CIRCLE_DEG 360.0

/**
 * (Units and mathematics), deg.
 *
 * Source: definition: half a turn.
 */
#define IG_HALF_CIRCLE_DEG 180.0

/**
 * geo.js: ((lon + 540) % 360) - 180, deg.
 *
 * Source: definition: 360 + 180, so ((lon + 540) % 360) - 180 is in -180..180.
 */
#define IG_LON_WRAP_OFFSET_DEG 540.0

/**
 * (Units and mathematics), s/us.
 *
 * Source: definition: 1 us = 10^-6 s.
 */
#define IG_S_PER_US 1.0e-6

/**
 * (Units and mathematics), ms/s.
 *
 * Source: definition: 1 s = 1000 ms.
 */
#define IG_MS_PER_S 1000.0

/**
 * (Units and mathematics).
 *
 * Source: definition: 100 % per unit.
 */
#define IG_PERCENT 100.0

/**
 * (Units and mathematics).
 *
 * Source: definition: one half.
 */
#define IG_HALF 0.5

/**
 * (Units and mathematics), m/s^2.
 *
 * Source: standard: standard acceleration of gravity, 3rd CGPM (1901).
 */
#define IG_G_MPS2 9.80665

/* ---- Geodesy (groundstation/js/geo.js) ------------------------------------------------------- */

/**
 * (Geodesy), m.
 *
 * Source: standard: NIMA TR8350.2, WGS 84 semi-major axis 6378137 m.
 */
#define IG_WGS84_A_M 6378137.0

/**
 * (Geodesy).
 *
 * Source: standard: NIMA TR8350.2, WGS 84 flattening 1 / 298.257223563.
 */
#define IG_WGS84_F (1.0 / 298.257223563)

/**
 * First eccentricity squared.
 *
 * Source: definition: first eccentricity squared f (2 - f) of the WGS 84 ellipsoid.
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
 * Numerical setting of the geodesy shared with the ground station. Source: assumed. Status:
 * assumed.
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
 * Numerical setting of the geodesy shared with the ground station. Source: assumed. Status:
 * assumed.
 */
#define IG_DEFAULT_ORIGIN_LON_DEG 5.0

/**
 * (Geodesy).
 *
 * Numerical setting of the geodesy shared with the ground station. Source: assumed. Status:
 * assumed.
 */
#define IG_DEFAULT_ORIGIN_ELEV_M 0.0

/**
 * (Geodesy), deg.
 *
 * Source: definition: latitude of the poles.
 */
#define IG_LAT_LIMIT_DEG 90.0

/**
 * (Geodesy).
 *
 * Numerical setting of the geodesy shared with the ground station. Source: assumed. Status:
 * assumed.
 */
#define IG_ELEV_MIN_M (-500.0)

/**
 * (Geodesy).
 *
 * Numerical setting of the geodesy shared with the ground station. Source: assumed. Status:
 * assumed.
 */
#define IG_ELEV_MAX_M 9000.0

/* ---- Network --------------------------------------------------------------------------------- */

/**
 * (Network).
 *
 * Source: standard: RFC 768, 16-bit UDP port number.
 */
#define IG_PORT_MAX 65535L

/**
 * Number base of ports in the command text.
 *
 * Source: definition: decimal number base.
 */
#define IG_DECIMAL 10

/**
 * Largest message: one Ethernet frame less IP and UDP headers, bytes.
 *
 * Source: icd: cigi-ig.md Transport (largest message 1400 bytes; below the 1472-byte UDP payload of
 * a 1500-byte Ethernet frame).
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
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_RX_MAX_PER_POLL 64u

/**
 * "host:port" text.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_ADDR_TEXT_MAX 96u

/**
 * Host name or address.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_HOST_TEXT_MAX 80u

/**
 * Winsock version requested.
 *
 * Source: standard: Windows Sockets 2.2 (WSAStartup version 2.2).
 */
#define IG_WINSOCK_MAJOR 2u

/**
 * (Network).
 *
 * Source: standard: Windows Sockets 2.2 (WSAStartup version 2.2).
 */
#define IG_WINSOCK_MINOR 2u

/**
 * Repeated link failures: event for the first and then every 600th.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_REPORT_EVERY 600u

/* ---- Rates (frames at IG_FRAME_HZ; phases spread the slow packets over the frames) ----------- */

/**
 * Entity, rates and articulated parts every frame, Hz.
 *
 * Source: icd: cigi-ig.md Timing (one message per frame at 60 Hz).
 */
#define IG_FRAME_HZ 60.0

/**
 * Components (lights, engines, rotor, system, view mode): 10 Hz, frames.
 *
 * Source: icd: cigi-ig.md Timing (Component Control at f % 6 == 1, 10 Hz).
 */
#define IG_COMPONENT_EVERY 6u

/**
 * (Rates), frames.
 *
 * Source: icd: cigi-ig.md Timing (Component Control at f % 6 == 1, 10 Hz).
 */
#define IG_COMPONENT_PHASE 1u

/**
 * HOT requests: 10 Hz, frames.
 *
 * Source: icd: cigi-ig.md Timing (HAT/HOT Request at f % 6 == 4, 10 Hz).
 */
#define IG_HOT_EVERY 6u

/**
 * (Rates), frames.
 *
 * Source: icd: cigi-ig.md Timing (HAT/HOT Request at f % 6 == 4, 10 Hz).
 */
#define IG_HOT_PHASE 4u

/**
 * Celestial, atmosphere, weather: 1 Hz, frames.
 *
 * and at once on change. Source: icd: cigi-ig.md Timing (Celestial Sphere, Atmosphere, Weather at f
 * % 60 == 2, 1 Hz).
 */
#define IG_ENV_EVERY 60u

/**
 * (Rates), frames.
 *
 * Source: icd: cigi-ig.md Timing (Celestial Sphere, Atmosphere, Weather at f % 60 == 2, 1 Hz).
 */
#define IG_ENV_PHASE 2u

/**
 * View definition and control: 1 Hz, frames.
 *
 * and at once on change. Source: icd: cigi-ig.md Timing (View Definition and View Control at f % 60
 * == 3, 1 Hz).
 */
#define IG_VIEW_EVERY 60u

/**
 * (Rates), frames.
 *
 * Source: icd: cigi-ig.md Timing (View Definition and View Control at f % 60 == 3, 1 Hz).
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
 * No Start of Frame for this long: IG disconnected, s.
 *
 * Source: icd: cigi-ig.md Timing (connected while a Start of Frame arrived within the last 1.0 s).
 */
#define IG_LINK_TIMEOUT_S 1.0

/**
 * IG frame-rate averaging window.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_FPS_WINDOW_S 1.0

/**
 * Send times kept for the round-trip latency.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_TX_HISTORY 64u

/**
 * A HOT answer older than this is no longer used.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
 */
#define IG_HOT_STALE_S 2.0

/* ---- Identifiers (docs/icd/cigi-ig.md) ------------------------------------------------------- */

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md Entity Control (Entity ID 0).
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
 * Source: icd: cigi-ig.md View Definition (view 0, group 0).
 */
#define IG_VIEW_ID 0u

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md View Definition (view 0, group 0).
 */
#define IG_VIEW_GROUP 0u

/**
 * Global (round-earth) database: no load requests.
 *
 * Source: icd: cigi-ig.md IG Control (Database Number 0).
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
 * class Entity, instance = ownship. Source: icd: cigi-ig.md Component Control (Entity component 1,
 * navigation lights).
 */
#define IG_COMP_NAV_LIGHTS 1u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: cigi-ig.md Component Control (Entity component 2,
 * anti-collision strobes).
 */
#define IG_COMP_STROBE 2u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: cigi-ig.md Component Control (Entity component 3,
 * landing light).
 */
#define IG_COMP_LANDING_LIGHT 3u

/**
 * Components of the ownship.
 *
 * class Entity, instance = ownship. Source: icd: cigi-ig.md Component Control (Entity component 4,
 * searchlight).
 */
#define IG_COMP_SEARCHLIGHT 4u

/**
 * Engine 2 is IG_COMP_ENGINE1 + 1.
 *
 * Source: icd: cigi-ig.md Component Control (Entity components 5, 6, engines 1 and 2).
 */
#define IG_COMP_ENGINE1 5u

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md Component Control (Entity component 7, main rotor).
 */
#define IG_COMP_ROTOR 7u

/**
 * Components of the system (class System) and of the view.
 *
 * class View. Source: icd: cigi-ig.md Component Control (System component 1, geodetic origin).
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
 * Source: icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5).
 */
#define IG_WORD_B 1u

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5).
 */
#define IG_WORD_C 2u

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5).
 */
#define IG_WORD_D 3u

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5).
 */
#define IG_WORD_E 4u

/**
 * (Identifiers).
 *
 * Source: icd: cigi-ig.md Component Control (data words 1 to 6, at indices 0 to 5).
 */
#define IG_WORD_F 5u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: definition: order of the servos in the model (forward, left, right,
 * tail).
 */
#define IG_ACT_FWD 0u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: definition: order of the servos in the model (forward, left, right,
 * tail).
 */
#define IG_ACT_LEFT 1u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: definition: order of the servos in the model (forward, left, right,
 * tail).
 */
#define IG_ACT_RIGHT 2u

/**
 * Servo order in the model.
 *
 * sim/heli.c act[]. Source: definition: order of the servos in the model (forward, left, right,
 * tail).
 */
#define IG_ACT_TAIL 3u

/**
 * Entity alpha.
 *
 * Source: icd: cigi-ig.md Entity Control (Alpha 255).
 */
#define IG_ALPHA_OPAQUE 255u

/**
 * Euler rates: cos(pitch) kept above this.
 *
 * Implementation setting of the IG link. Source: assumed. Status: assumed.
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
 * Point queries kept ("hot <n> <e>"); identifiers 1..8, count.
 *
 * Source: icd: cigi-ig.md HAT/HOT Request (identifiers 1..8 for the point queries).
 */
#define IG_HOT_QUERIES 8u

/* ---- Rotor and drive geometry (sim/heli.c: R_MR 5.1 m, OMEGA0 41.5 rad/s, 4 blades) ---------- */

/**
 * (Rotor and drive geometry).
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_MR_BLADES 4u

/**
 * 100 % rotor speed.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_OMEGA_NOMINAL_RAD_S 41.5

/**
 * Fenestron to main rotor speed: the one value of the simulator, the ground station
 * (visual_config.js TR_RATIO), the Unreal IG (AzosIG.h TrGearRatio) and the mock IG
 * (tools/mock_cigi_ig.py TR_GEAR); tools/check_rules.py --check keeps them equal.
 *
 * About 3 584 rpm of the Fenestron over 395 rpm of the main rotor in the EC135 class. Neither speed
 * is in the type-certificate data sheet, so the value stays assumed; it was 8.95 here and 9.07 in
 * the ground station. Source: assumed. Status: assumed.
 */
#define IG_TR_GEAR_RATIO 9.07

/**
 * Rotor component "turning" above this rotor speed, %.
 *
 * Source: icd: cigi-ig.md Component Control (main rotor state 1 when Nr > 5 %).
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
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_CONING_MIN_DEG (-2.0)

/**
 * (Rotor and drive geometry), deg.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_CONING_MAX_DEG 8.0

/**
 * Static droop of a stopped blade, deg.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_DROOP_DEG 1.5

/**
 * Blade lag behind the hub at maximum continuous power, deg.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_LAG_AT_MCP_DEG 1.2

/**
 * Maximum continuous power of one engine, the scale of the blade lead-lag animation, W.
 *
 * Valid range HELI_P_MCP .. HELI_P_MCP W. Source: analysis: equal to HELI_P_MCP by construction.
 */
#define IG_MCP_W HELI_P_MCP

/**
 * Mass of the model, kg.
 *
 * heli.c MASS. Source: assumed. Status: assumed.
 */
#define IG_MASS_KG 2700.0

/**
 * Main servo extension at command +1.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_SERVO_STROKE_M 0.045

/**
 * Tail servo extension at command +1.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_TAIL_SERVO_STROKE_M 0.030

/**
 * Forward servo ahead of the mast.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_SWASH_FWD_ARM_M 0.25

/**
 * Left and right servos behind the mast.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_SWASH_AFT_ARM_M 0.125

/**
 * Left and right servos either side of the centre line.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_SWASH_SIDE_ARM_M 0.2165

/**
 * Stick angle at full deflection, deg.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_CYCLIC_TRAVEL_DEG 12.0

/**
 * Lever angle from bottom to top, deg.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_COLLECTIVE_TRAVEL_DEG 20.0

/**
 * Pedal travel at full deflection.
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_PEDAL_TRAVEL_M 0.08

/**
 * Four contact points of 100 kN/m.
 *
 * heli.c SKID_K. Source: assumed. Status: assumed.
 */
#define IG_SKID_STIFFNESS_N_PER_M 400000.0

/**
 * (Rotor and drive geometry).
 *
 * Visual animation of the IG model; copied from the model or set by eye. Source: assumed. Status:
 * assumed.
 */
#define IG_SKID_TRAVEL_MAX_M 0.15

/* ---- Views ----------------------------------------------------------------------------------- */

/**
 * Pilot's design eye (right-hand seat) ahead of the reference point, m.
 *
 * the ground station's AIRCRAFT.EYE[0], so the IG's cockpit view matches the glTF model's cockpit;
 * tools/check_rules.py --check compares them. Source: design: heli-model.md (Eye point and glass)
 * and cigi-ig.md View Control (eye at x 1.42 m).
 */
#define IG_EYE_X_M 1.42

/**
 * Pilot's eye right of the centre line (right-hand seat), m.
 *
 * AIRCRAFT.EYE[2]. Source: design: heli-model.md (Eye point and glass) and cigi-ig.md View Control
 * (y 0.38 m).
 */
#define IG_EYE_Y_M 0.38

/**
 * Pilot's eye above the reference point (body z is down), m.
 *
 * -AIRCRAFT.EYE[1]: 0.76 m above the seat pan. Source: design: heli-model.md (Eye point and glass)
 * and cigi-ig.md View Control (z -0.18 m).
 */
#define IG_EYE_Z_M (-0.18)

/**
 * Horizontal field of view: the cockpit view's resting look, deg.
 *
 * the ground station's CAMERA.FOV.COCKPIT, 64 deg vertical, at 16:9 (2 atan(16/9 tan 32 deg));
 * tools/check_rules.py --check compares them. Source: icd: cigi-ig.md View Definition (FOV 96.01
 * deg by default, ig fov 20..150).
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
 * Source: icd: cigi-ig.md View Definition (FOV 90 deg by default, ig fov 20..150).
 */
#define IG_FOV_MIN_DEG 20.0

/**
 * (Views), deg.
 *
 * Source: icd: cigi-ig.md View Definition (FOV 90 deg by default, ig fov 20..150).
 */
#define IG_FOV_MAX_DEG 150.0

/**
 * (Views), m.
 *
 * Source: icd: cigi-ig.md View Definition (near 0.05 m, far 300 km).
 */
#define IG_NEAR_M 0.05

/**
 * (Views), m.
 *
 * Source: icd: cigi-ig.md View Definition (near 0.05 m, far 300 km).
 */
#define IG_FAR_M 300000.0

/**
 * Default tower eye about the origin.
 *
 * Default of the IG views; no data needed. Source: analysis: Default tower eye about the origin.
 * Status: assumed.
 */
#define IG_TOWER_N_M (-250.0)

/**
 * (Views).
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_TOWER_E_M 180.0

/**
 * Above the origin's elevation.
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_TOWER_HEIGHT_M 25.0

/**
 * (Views), deg.
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_SEARCH_PAN_DEFAULT_DEG 0.0

/**
 * (Views), deg.
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_SEARCH_TILT_DEFAULT_DEG (-20.0)

/**
 * (Views), deg.
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_SEARCH_PAN_LIMIT_DEG 120.0

/**
 * (Views), deg.
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_SEARCH_TILT_MIN_DEG (-90.0)

/**
 * (Views), deg.
 *
 * Default of the IG views; no data needed. Source: assumed. Status: assumed.
 */
#define IG_SEARCH_TILT_MAX_DEG 10.0

/* ---- Lights (automatic mode) ----------------------------------------------------------------- */

/**
 * Landing light on below this height with the rotor turning, m.
 *
 * Source: icd: cigi-ig.md Component Control (landing light below 150 m with Nr above 50 %).
 */
#define IG_LANDING_LIGHT_HEIGHT_M 150.0

/**
 * (Lights), %.
 *
 * Source: icd: cigi-ig.md Component Control (landing light below 150 m with Nr above 50 %).
 */
#define IG_LANDING_LIGHT_NR_PCT 50.0

/* ---- Weather and time ------------------------------------------------------------------------ */

/**
 * (Weather and time), hPa.
 *
 * Source: icd: cigi-ig.md Atmosphere Control (Barometric Pressure 1013.25 hPa, the ISA sea-level
 * pressure of ICAO Doc 7488).
 */
#define IG_QNH_HPA 1013.25

/**
 * Humidity with no rain and good visibility, %.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_HUMIDITY_DRY_PCT 50.0

/**
 * Humidity in rain or fog, %.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_HUMIDITY_WET_PCT 95.0

/**
 * Visibility below which the air counts as fog.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_FOG_VIS_M 1000.0

/**
 * Cloud layer thickness at no cover.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_CLOUD_THICK_MIN_M 300.0

/**
 * ... plus this times the cover.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_CLOUD_THICK_PER_COVER_M 1500.0

/**
 * (Weather and time).
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_CLOUD_TRANSITION_M 150.0

/**
 * Visibility inside the cloud.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_CLOUD_VIS_M 60.0

/**
 * 7 oktas and more: stratus.
 *
 * nimbostratus in rain. Source: definition: 7 oktas of 8 (WMO cloud amount in eighths).
 */
#define IG_COVER_OVERCAST 0.875

/**
 * 4 oktas and more: stratocumulus; less: cumulus.
 *
 * Source: definition: 4 oktas of 8 (WMO cloud amount in eighths).
 */
#define IG_COVER_BROKEN 0.5

/**
 * Rain above this under broken cloud: cumulonimbus.
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_RAIN_HEAVY 0.7

/**
 * (Weather and time), h/day.
 *
 * Source: definition: 24 h per day.
 */
#define IG_HOURS_PER_DAY 24.0

/**
 * (Weather and time), min/h.
 *
 * Source: definition: 60 min per hour.
 */
#define IG_MINUTES_PER_HOUR 60.0

/**
 * Earth rotation: local mean solar time = UTC + lon / 15, deg/h.
 *
 * Source: definition: 360 deg in 24 h of mean solar time.
 */
#define IG_DEG_PER_HOUR 15.0

/**
 * struct tm years.
 *
 * Source: standard: ISO/IEC 9899 (C) struct tm, tm_year counts from 1900.
 */
#define IG_TM_YEAR_BASE 1900

/**
 * struct tm months start at 0.
 *
 * Source: standard: ISO/IEC 9899 (C) struct tm, tm_mon counts from 0.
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
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_YEAR_MIN 1900

/**
 * (Weather and time).
 *
 * Visual weather setting of the IG. Source: assumed. Status: assumed.
 */
#define IG_YEAR_MAX 2200

/**
 * (Weather and time), count.
 *
 * Source: definition: 12 months per year.
 */
#define IG_MONTHS 12

/**
 * (Weather and time), count.
 *
 * Source: definition: longest month, 31 days.
 */
#define IG_DAYS_MAX 31

/**
 * yyyy-mm-dd, count.
 *
 * Source: definition: year, month and day of yyyy-mm-dd.
 */
#define IG_DATE_FIELDS 3

/* ---- Text ------------------------------------------------------------------------------------ */

/**
 * Command line copy.
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_CMD_MAX 256u

/**
 * (Text).
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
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
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB 2

/**
 * "ig <sub> <a>".
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB1 3

/**
 * "ig <sub> <a> <b>", "hot <n> <e>" is IG_ARGS_SUB1.
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB2 4

/**
 * "ig <sub> <a> <b> <c>".
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_ARGS_SUB3 5

/**
 * Token of the first argument of "ig <sub>".
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_TOK_A 2

/**
 * (Text).
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_TOK_B 3

/**
 * (Text).
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_TOK_C 4

/**
 * "hot <n> <e>".
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_TOK_HOT_N 1

/**
 * (Text).
 *
 * Command parsing of the simulator console. Source: assumed. Status: assumed.
 */
#define IG_TOK_HOT_E 2

/**
 * Down component of a north-east-down vector.
 *
 * Source: definition: index of the down component of a north-east-down vector.
 */
#define IG_NED_DOWN 2u

/* ---- IG state, menu, look, aural alerts and ground (docs/icd/cigi-ig.md) --------------------- */

/**
 * System component: the aural alert to play (State: 0 none, 1 warning, 2 caution; Data 1 = alerts
 * so far, 2 = message number, 3 = 1 while an unacknowledged warning repeats, 4 = 1 when the IG
 * plays the alerts).
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_COMP_SYS_AURAL 4u

/**
 * System component: the controller's presses for the IG menu (Data 1 = open or close, 2 = up, 3 =
 * down, 4 = select, 5 = back, 6 = left in the low 16 bits and right in the high 16 bits).
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_COMP_SYS_MENU 5u

/**
 * System component: the text of the aural alert (Data 1 to 6: up to 24 ASCII characters, 4 a word,
 * first character in the high byte).
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_COMP_SYS_AURAL_TEXT 6u

/**
 * View component: the controller's look (State 1 while turning; Data 1 = right stick x, 2 = right
 * stick y, -1..1, 3 = full-deflection rate deg/s).
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_COMP_VIEW_LOOK 3u

/**
 * Event Notification identifier of the IG state event (IG to host, in every IG message).
 *
 * Valid range 0 .. 65535. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the
 * host). Status: assumed.
 */
#define IG_EVENT_STATE 1u

/**
 * IG state event: Event Data 1 holds the flags and the view.
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_EVT_WORD_FLAGS 0u

/**
 * IG state event: Event Data 2 holds the volume (float 0..1).
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_EVT_WORD_VOLUME 1u

/**
 * IG state event: Event Data 3 holds the latest request (serial in the low 16 bits, code in bits
 * 16..23).
 *
 * Valid range 0 .. 2. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_EVT_WORD_REQUEST 2u

/**
 * IG state flag: the menu is open.
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_EVT_MENU_OPEN 1u

/**
 * IG state flag: the IG plays sound (and the aural alerts).
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_EVT_SOUND_ON 2u

/**
 * IG state flag: the IG has a menu (OPTIONS opens it).
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_EVT_MENU_AVAIL 4u

/**
 * IG state flags: the IG's view (0..4) in bits 8..11, bits.
 *
 * Valid range 0 .. 31 bits. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the
 * host). Status: assumed.
 */
#define IG_EVT_VIEW_SHIFT 8u

/**
 * IG state flags: mask of the view after the shift.
 *
 * Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host). Status: assumed.
 */
#define IG_EVT_VIEW_MASK 15u

/**
 * Menu counters: open or close, up, down, select, back, left, right (the order of PAD_MENU_*),
 * count.
 *
 * Valid range 7 .. 7 count. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the
 * host). Status: assumed.
 */
#define IG_MENU_KEYS 7u

/**
 * Menu counter of open or close (OPTIONS).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_TOGGLE 0u

/**
 * Menu counter of up (D-pad up).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_UP 1u

/**
 * Menu counter of down (D-pad down).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_DOWN 2u

/**
 * Menu counter of select (cross).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_SELECT 3u

/**
 * Menu counter of back (circle).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_BACK 4u

/**
 * Menu counter of left (D-pad left).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_LEFT 5u

/**
 * Menu counter of right (D-pad right).
 *
 * Valid range 0 .. 6. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the host).
 * Status: assumed.
 */
#define IG_MENU_KEY_RIGHT 6u

/**
 * Low 16 bits of a data word.
 *
 * Source: definition.
 */
#define IG_U16_MASK 65535u

/**
 * Bits of a half word, bits.
 *
 * Valid range 0 .. 32 bits. Source: definition.
 */
#define IG_U16_BITS 16u

/**
 * Low 8 bits.
 *
 * Source: definition.
 */
#define IG_U8_MASK 255u

/**
 * ASCII characters in a component data word, count.
 *
 * Valid range 4 .. 4 count. Source: definition.
 */
#define IG_CHARS_PER_WORD 4u

/**
 * Bits of a character, bits.
 *
 * Valid range 8 .. 8 bits. Source: definition.
 */
#define IG_BITS_PER_CHAR 8u

/**
 * Aural alert text with its terminating zero (24 characters fit the six data words), bytes.
 *
 * Valid range 1 .. 25 bytes. Source: icd: docs/icd/cigi-ig.md (IG state event, components of the
 * host). Status: assumed.
 */
#define IG_AURAL_TEXT_MAX 25u

/**
 * Commands the IG can have waiting for the simulator (ig_host_pop_command), count.
 *
 * An acknowledgement queues two; the loop takes them every pass. Valid range 1 .. 64 count. Source:
 * design. Status: assumed.
 */
#define IG_CMD_QUEUE 8u

/**
 * Ownship terrain requests kept to match their answers: one per value of the 4-bit Host Frame
 * Number LSN of the HOT response, count.
 *
 * Valid range 16 .. 16 count. Source: standard: CIGI ICD version 3.3, HAT/HOT Response (Host Frame
 * Number LSN, 4 bits).
 */
#define IG_HOT_ASKS 16u

/**
 * IG messages after a view command of the host in which an older view of the IG's is not followed
 * (about 0.5 s at 60 Hz), count.
 *
 * The IG reports its view in every message; those sent before it had the host's command would
 * otherwise turn the host back to the old view. Valid range 1 .. 600 count. Source: design. Status:
 * assumed.
 */
#define IG_VIEW_ACK_MSGS 30u

/**
 * Camera turn rate of the controller's look at full right-stick deflection, deg/s.
 *
 * A quarter turn in a second, as the orbit keys of the IG. Valid range 10.0 .. 360.0 deg/s. Source:
 * design. Status: assumed.
 */
#define IG_LOOK_RATE_DEG_S 90.0

/**
 * Lowest IG terrain answer used as the ground (below: no terrain, the last answer holds), m.
 *
 * The Dead Sea shore is at -430 m. Valid range -1000.0 .. 0.0 m. Source: design. Status: assumed.
 */
#define IG_GROUND_MSL_MIN_M (-500.0)

/**
 * Highest IG terrain answer used as the ground, m.
 *
 * Above Mount Everest (8849 m). Valid range 1000.0 .. 10000.0 m. Source: design. Status: assumed.
 */
#define IG_GROUND_MSL_MAX_M 9000.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((IG_EVENT_STATE) <= 65535u, prm_IG_EVENT_STATE);
AZOS_STATIC_ASSERT((IG_EVT_WORD_FLAGS) <= 2u, prm_IG_EVT_WORD_FLAGS);
AZOS_STATIC_ASSERT((IG_EVT_WORD_VOLUME) <= 2u, prm_IG_EVT_WORD_VOLUME);
AZOS_STATIC_ASSERT((IG_EVT_WORD_REQUEST) <= 2u, prm_IG_EVT_WORD_REQUEST);
AZOS_STATIC_ASSERT((IG_EVT_VIEW_SHIFT) <= 31u, prm_IG_EVT_VIEW_SHIFT);
AZOS_STATIC_ASSERT(((IG_MENU_KEYS) >= 7u) && ((IG_MENU_KEYS) <= 7u), prm_IG_MENU_KEYS);
AZOS_STATIC_ASSERT((IG_MENU_KEY_TOGGLE) <= 6u, prm_IG_MENU_KEY_TOGGLE);
AZOS_STATIC_ASSERT((IG_MENU_KEY_UP) <= 6u, prm_IG_MENU_KEY_UP);
AZOS_STATIC_ASSERT((IG_MENU_KEY_DOWN) <= 6u, prm_IG_MENU_KEY_DOWN);
AZOS_STATIC_ASSERT((IG_MENU_KEY_SELECT) <= 6u, prm_IG_MENU_KEY_SELECT);
AZOS_STATIC_ASSERT((IG_MENU_KEY_BACK) <= 6u, prm_IG_MENU_KEY_BACK);
AZOS_STATIC_ASSERT((IG_MENU_KEY_LEFT) <= 6u, prm_IG_MENU_KEY_LEFT);
AZOS_STATIC_ASSERT((IG_MENU_KEY_RIGHT) <= 6u, prm_IG_MENU_KEY_RIGHT);
AZOS_STATIC_ASSERT((IG_U16_BITS) <= 32u, prm_IG_U16_BITS);
AZOS_STATIC_ASSERT(((IG_CHARS_PER_WORD) >= 4u) && ((IG_CHARS_PER_WORD) <= 4u), prm_IG_CHARS_PER_WORD);
AZOS_STATIC_ASSERT(((IG_BITS_PER_CHAR) >= 8u) && ((IG_BITS_PER_CHAR) <= 8u), prm_IG_BITS_PER_CHAR);
AZOS_STATIC_ASSERT(((IG_AURAL_TEXT_MAX) >= 1u) && ((IG_AURAL_TEXT_MAX) <= 25u), prm_IG_AURAL_TEXT_MAX);
AZOS_STATIC_ASSERT(((IG_CMD_QUEUE) >= 1u) && ((IG_CMD_QUEUE) <= 64u), prm_IG_CMD_QUEUE);
AZOS_STATIC_ASSERT(((IG_HOT_ASKS) >= 16u) && ((IG_HOT_ASKS) <= 16u), prm_IG_HOT_ASKS);
AZOS_STATIC_ASSERT(((IG_VIEW_ACK_MSGS) >= 1u) && ((IG_VIEW_ACK_MSGS) <= 600u), prm_IG_VIEW_ACK_MSGS);

#endif /* SIM_IG_PARAMS_H */
