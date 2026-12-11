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
 * Microseconds per millisecond (the start of the simulation time in the IG Control timestamp),
 * us/ms.
 *
 * Valid range 1000 .. 1000 us/ms. Source: definition.
 */
#define IG_US_PER_MS 1000uLL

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
 * HOT requests: 30 Hz, frames.
 *
 * The simulator's ground follows the IG's terrain under the aircraft: at 70 m/s a 10 Hz answer was
 * up to 7 m behind, at 30 Hz with the lead of IG_HOT_LEAD_MAX_S it is under 1 m. Valid range 1 .. 8
 * frames. Source: icd: cigi-ig.md Timing (HAT/HOT Request at f % 2 == 0, 30 Hz).
 */
#define IG_HOT_EVERY 2u

/**
 * (Rates), frames.
 *
 * Valid range 0 .. 7 frames. Source: icd: cigi-ig.md Timing (HAT/HOT Request at f % 2 == 0, 30 Hz).
 */
#define IG_HOT_PHASE 0u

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
#define IG_STATUS_JSON_MAX 1536u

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

/* ---- Solid scenery, start check and crash screen (docs/icd/cigi-ig.md) ----------------------- */

/**
 * Longest lead of the terrain request ahead of the aircraft (its velocity times the round trip and
 * half the request period), s.
 *
 * The answer is the ground where the aircraft is when it is used; a stalled link must not ask far
 * ahead. Valid range 0.0 .. 1.0 s. Source: design. Status: assumed.
 */
#define IG_HOT_LEAD_MAX_S 0.2

/**
 * Collision detection segments of the hull at most (Segment ID is 8 bits), count.
 *
 * Valid range 33 .. 255 count. Source: design. Status: assumed.
 */
#define IG_HULL_SEG_MAX 40u

/**
 * Lines along the fuselage capsule, on its surface, count.
 *
 * 1 m apart on a capsule of 1 m radius: a wall touches a line within 0.13 m of the capsule. Valid
 * range 3 .. 16 count. Source: design. Status: assumed.
 */
#define IG_HULL_SIDES_CABIN 6u

/**
 * Lines along the tail boom capsule, on its surface, count.
 *
 * Valid range 3 .. 16 count. Source: design. Status: assumed.
 */
#define IG_HULL_SIDES_BOOM 4u

/**
 * Diameters of the main rotor disc, count.
 *
 * Valid range 1 .. 16 count. Source: design. Status: assumed.
 */
#define IG_HULL_SPOKES_MR 4u

/**
 * Chords round the edge of the main rotor disc, count.
 *
 * 2.6 m apart: a wall corner entering the disc meets one within half a metre. Valid range 3 .. 32
 * count. Source: design. Status: assumed.
 */
#define IG_HULL_RIM_MR 12u

/**
 * Diameters of the tail rotor disc, count.
 *
 * Valid range 1 .. 16 count. Source: design. Status: assumed.
 */
#define IG_HULL_SPOKES_TR 2u

/**
 * Material Mask bit and Material Code of the terrain.
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_MAT_TERRAIN 1u

/**
 * Material Mask bit and Material Code of a building.
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_MAT_BUILDING 2u

/**
 * After a start, and after an IG connects, a contact with the scenery counts once the hull has been
 * clear of it for this long, s.
 *
 * A start against a wall, or scenery that loads round the aircraft, is no crash. Valid range 0.0 ..
 * 60.0 s. Source: design. Status: assumed.
 */
#define IG_COLL_ARM_S 2.0

/**
 * After a start check that found the spot clear, a contact with the scenery counts as soon as the
 * aircraft has moved this far from the checked spot, m.
 *
 * The check clears the rotor disc and 3 m round it: nothing can be touched within the first 3 m, so
 * a contact there is scenery loading in, and one beyond it is a collision; without this an air
 * start at speed would fly IG_COLL_ARM_S seconds (120 m at 60 m/s) with no collision. Valid range
 * 0.0 .. 50.0 m. Source: design. Status: assumed.
 */
#define IG_COLL_ARM_MOVE_M 3.0

/**
 * A rotor contact with the terrain counts when it lasts this long, s.
 *
 * The terrain is redrawn in finer tiles as the aircraft comes near; a coarse tile may cross the
 * disc for a moment. Valid range 0.0 .. 5.0 s. Source: design. Status: assumed.
 */
#define IG_COLL_TERRAIN_S 0.3

/**
 * A terrain contact that stops for this long starts afresh, s.
 *
 * Valid range 0.0 .. 5.0 s. Source: design. Status: assumed.
 */
#define IG_COLL_GAP_S 0.2

/**
 * Skids this far under the terrain the IG draws, in the air: the aircraft is in the picture's
 * ground, m.
 *
 * More than the difference a finer terrain tile makes under a low hover. Valid range 0.5 .. 50.0 m.
 * Source: design. Status: assumed.
 */
#define IG_BELOW_TOL_M 3.0

/**
 * Terrain answers in a row with the skids under the drawn terrain before the flight ends as a crash
 * (0.1 s at 30 Hz), count.
 *
 * Valid range 1 .. 30 count. Source: design. Status: assumed.
 */
#define IG_BELOW_COUNT 3u

/**
 * The simulator waits this long for the IG to check a start spot, then starts where it is, s.
 *
 * The IG gives up loading the scenery after 40 s. Valid range 1.0 .. 600.0 s. Source: design.
 * Status: assumed.
 */
#define IG_SPOT_WAIT_S 45.0

/**
 * Moves to a clear spot for one start at most, count.
 *
 * Valid range 1 .. 10 count. Source: design. Status: assumed.
 */
#define IG_SPOT_MOVES_MAX 3u

/**
 * A start counts as new for the start check for this long (simulation time); later only an aircraft
 * on the ground is checked when an IG connects, ms.
 *
 * Source: design. Status: assumed.
 */
#define IG_SPOT_NEW_MS 2000u

/**
 * A ground start this near the origin is at the start location: its heading is kept for "fly again
 * from the start location", m.
 *
 * Valid range 0.0 .. 100.0 m. Source: design. Status: assumed.
 */
#define IG_SPOT_ORIGIN_M 1.0

/**
 * Event Notification identifier of the start check answer (IG to host).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_EVENT_SPOT 2u

/**
 * Start check answer, Event Data 1: the result above the 16-bit serial, bit.
 *
 * Valid range 16 .. 16 bit. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash
 * screen). Status: assumed.
 */
#define IG_SPOT_RESULT_SHIFT 16u

/**
 * Start check answer, Event Data 1: the reason above the result, bit.
 *
 * Valid range 24 .. 24 bit. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash
 * screen). Status: assumed.
 */
#define IG_SPOT_REASON_SHIFT 24u

/**
 * System component: why the aircraft crashed (State 1 = it hit something, 2 = another crash;
 * Instance ID = part 0 to 2 of the text; Data 1 to 6 = 24 ASCII characters, 4 a word, first
 * character in the high byte).
 *
 * Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen). Status: assumed.
 */
#define IG_COMP_SYS_CRASH_TEXT 7u

/**
 * Crash text State: the aircraft hit an obstacle, a building or the terrain (COLLISION).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_CRASH_HIT 1u

/**
 * Crash text State: any other crash (CRASHED).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_CRASH_OTHER 2u

/**
 * Crash text components sent together (24 characters each), count.
 *
 * "Collision: main rotor with the wall of channel g12 (obstacle 123)" is cut at 72 characters.
 * Valid range 1 .. 8 count. Source: design. Status: assumed.
 */
#define IG_CRASH_TEXT_PARTS 3u

/**
 * Characters in the six data words of a text component, bytes.
 *
 * Valid range 24 .. 24 bytes. Source: standard: CIGI ICD version 3.3, Component Control (six 32-bit
 * data words).
 */
#define IG_TEXT_CHARS 24u

/**
 * Frame phase of the 10 Hz crash text: f % IG_COMPONENT_EVERY == IG_SCENE_PHASE, frames.
 *
 * A phase without other 10 Hz packets: the component frame (phase 1) keeps its size. Valid range 0
 * .. 5 frames. Source: icd: cigi-ig.md Timing. Status: assumed.
 */
#define IG_SCENE_PHASE 3u

/**
 * Simulation state component, Data 3 bit 0: the aircraft is on the ground (skids loaded).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_STATE_FLAG_GROUND 1u

/**
 * Simulation state component, Data 3 bit 1: the simulator waits for the start check (the IG hides
 * the picture).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_STATE_FLAG_CHECK 2u

/**
 * Simulation state component, Data 3 bit 2: this start was moved to a clear spot (Data 5: how far).
 *
 * Valid range 4 .. 4. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_STATE_FLAG_MOVED 4u

/**
 * Simulation state component, Data 3 bit 3: Data 4 holds the simulator's ground under the aircraft
 * (the IG draws it where it has no terrain).
 *
 * Valid range 8 .. 8. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash screen).
 * Status: assumed.
 */
#define IG_STATE_FLAG_SIM_GROUND 8u

/**
 * IG state flags, bit 5: the IG reports contacts of the hull with its scenery and checks start
 * spots.
 *
 * Valid range 32 .. 32. Source: icd: docs/icd/cigi-ig.md (Solid scenery, start check, crash
 * screen). Status: assumed.
 */
#define IG_EVT_SOLID 32u

/**
 * IG state flags, bit 6: the IG's scenery did not load where the aircraft is (network): it draws
 * flat ground at the simulator's height (status ig.no_scenery, the overlay page's note).
 *
 * Valid range 64 .. 64. Source: icd: docs/icd/cigi-ig.md (Solid scenery). Status: assumed.
 */
#define IG_EVT_NO_SCENERY 64u

/**
 * Skids higher than this above the ground: the aircraft is in the air for the start check, m.
 *
 * Valid range 0.1 .. 10.0 m. Source: design. Status: assumed.
 */
#define IG_SPOT_AIR_M 1.0

/* ---- Pilot aids: engine switches, autopilot and help from the IG's menu (docs/icd/cigi-ig.md) ---- */

/**
 * System component: pilot aids (State 1; Data 1 = engaged autopilot modes, the flight computers'
 * AP_* bits; Data 2 = IG_AIDS_FLAG_* bits).
 *
 * Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_COMP_SYS_AIDS 8u

/**
 * Frame phase of the 10 Hz pilot aids component: f % IG_COMPONENT_EVERY == IG_AIDS_PHASE, frames.
 *
 * The lightest phase (only the 1 Hz web server component): the component frame (phase 1) has no
 * room left. Valid range 0 .. 5 frames. Source: icd: cigi-ig.md Timing. Status: assumed.
 */
#define IG_AIDS_PHASE 5u

/**
 * Pilot aids, Data 2 bit 0: the simulator takes the engine switch and autopilot requests of the
 * IG's menu (an older one does not: the IG leaves those rows out).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_REQUESTS 1u

/**
 * Pilot aids, Data 2 bit 1: Data 1 holds the autopilot modes of the flight computers (their
 * telemetry is coming).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_FCS 2u

/**
 * Pilot aids, Data 2 bit 2: the simulator has the pilot guidance (overlay page, ui help and ui
 * advice): the IG offers its help and advice rows.
 *
 * Valid range 4 .. 4. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_GUIDE 4u

/**
 * Pilot aids, Data 2 bit 3: alert advice is shown on the overlay (ui advice on).
 *
 * Valid range 8 .. 8. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_ADVICE 8u

/**
 * Pilot aids, Data 2 bit 4: the controls and help card is shown on the overlay (ui help on).
 *
 * Valid range 16 .. 16. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_HELP 16u

/**
 * Pilot aids, Data 2 bit 5: the cockpit's MASTER WARNING lamp is lit (the IG flashes it).
 *
 * Valid range 32 .. 32. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_MASTER_WARNING 32u

/**
 * Pilot aids, Data 2 bit 6: the cockpit's MASTER CAUTION lamp is lit.
 *
 * Valid range 64 .. 64. Source: icd: docs/icd/cigi-ig.md (Pilot aids). Status: assumed.
 */
#define IG_AIDS_FLAG_MASTER_CAUTION 64u

/**
 * Engine components, Data 4 = the engine control switch position (HAL_ENG_SW_*: 0 OFF, 1 IDLE, 2
 * FLY) + this; 0: not given (an older simulator).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md Component Control (Entity components 5, 6).
 * Status: assumed.
 */
#define IG_ENG_SW_GIVEN 1u

/**
 * Engine components, Data 5 = the engine control state of the flight computers (fcs_eng_state_t: 0
 * OFF, 1 CRANK, 2 LIGHTOFF, 3 ACCEL, 4 IDLE, 5 FLY, 6 OEI, 7 RELIGHT, 8 SHUTDOWN, 9 MOTOR, 10
 * ABORT, 11 FAILED) + this; 0: not known (no flight computer telemetry, or an older simulator).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md Component Control (Entity components 5, 6).
 * Status: assumed.
 */
#define IG_ENG_STATE_GIVEN 1u

/* ---- Obstacles and the mission destination (docs/icd/cigi-ig.md) ----------------------------- */

/**
 * Entity ID of the first obstacle: obstacle k of the set (0 to HAL_OBST_MAX - 1) is entity
 * IG_OBST_ENTITY_BASE + k.
 *
 * Valid range 1 .. 65503. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_ENTITY_BASE 1000u

/**
 * Entity Type of a block; cylinder, wall and roof follow (the type is this plus the shape,
 * obs_shape_t).
 *
 * Valid range 1 .. 65531. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_TYPE_BASE 200u

/**
 * Entity ID of the mission destination marker.
 *
 * Valid range 1 .. 65535. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_DEST_ENTITY_ID 1100u

/**
 * Entity Type of the mission destination marker.
 *
 * Valid range 1 .. 65535. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_DEST_TYPE 210u

/**
 * Entity component of an obstacle entity (Instance ID = its Entity ID): its shape (State) and sizes
 * (Data 1 = half length m, 2 = half width m, 3 = height m, floats; 4 = flags; 5 = obstacle number
 * and channel group; 6 = radius of the simulator's Earth sphere m, float).
 *
 * Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_COMP_OBST_SHAPE 20u

/**
 * Obstacle shape, Data 4 bit 0: the obstacle stands on the ground (the IG draws it down to its
 * terrain).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_FLAG_GROUNDED 1u

/**
 * Obstacle shape, Data 4 bit 1: the obstacle is hidden from the flight computers (the IG draws it
 * all the same).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_FLAG_HIDDEN 2u

/**
 * Obstacle shape, Data 5: the channel group above the 16-bit obstacle number, bit.
 *
 * Valid range 16 .. 16 bit. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_GROUP_SHIFT 16u

/**
 * An obstacle whose bottom is less than this above the simulator's ground under its centre stands
 * on the ground, m.
 *
 * The simulator's ground follows the IG's under the aircraft only, so the ground under an obstacle
 * drawn on it can be a few metres off; a roof or a raised obstacle is higher than this. Valid range
 * 0.0 .. 100.0 m. Source: design. Status: assumed.
 */
#define IG_OBST_GROUNDED_M 5.0

/**
 * System component: the obstacle set (Data 1 = revision, 2 = obstacles, 3 = obstacle number of the
 * proximity alert, 4 = obstacle number hit, 5 = flags: bit 0 a destination is marked).
 *
 * Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_COMP_SYS_OBST 9u

/**
 * Obstacle set, Data 5 bit 0: the destination marker entity is active.
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_SET_FLAG_DEST 1u

/**
 * Entity slots the obstacles take turns in: one per obstacle of the set (HAL_OBST_MAX, 32), and the
 * destination marker.
 *
 * Valid range 2 .. 256. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_SLOTS 33u

/**
 * Obstacle slots sent in every frame when nothing changed (all 33 in 0.55 s: a late IG has them
 * within a second), count.
 *
 * Valid range 1 .. 32 count. Source: design. Status: assumed.
 */
#define IG_FILL_STEADY 1u

/**
 * An obstacle slot no longer used is sent as destroyed this many times (each pass of the slots),
 * then left alone.
 *
 * A lost datagram does not leave an obstacle drawn; an IG that connects later never had it. Valid
 * range 1 .. 60. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_OBST_GONE_SENDS 3u

/**
 * IG state flags, bit 4: the IG draws the destination marker.
 *
 * Valid range 16 .. 16. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_EVT_DEST_DRAWN 16u

/**
 * IG state flags, bits 16-23: obstacles the IG draws, bit.
 *
 * Valid range 16 .. 16 bit. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_EVT_OBST_SHIFT 16u

/**
 * IG state flags: mask of the obstacle count after the shift.
 *
 * Valid range 255 .. 255. Source: icd: docs/icd/cigi-ig.md (Obstacles). Status: assumed.
 */
#define IG_EVT_OBST_MASK 255u

/* ---- FMS route, vision camera and sensed boxes (docs/icd/cigi-ig.md) ------------------------- */

/**
 * System component: the FMS route (State 1: a route is sent; Data 1-2 = latitude and 3-4 =
 * longitude of its reference point, deg, doubles; 5 = route serial; 6 = points, active point, path
 * state and flags).
 *
 * Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_COMP_SYS_ROUTE 10u

/**
 * System component, Instance ID = the point (0 .. PLN_PATH_MAX - 1): one point of the route (Data 1
 * = latitude and 2 = longitude from the reference point, deg, floats; 3 = altitude m MSL; 4 =
 * fly-by turn radius m, 0 none; 5 = type, flags and route waypoint; 6 = route serial).
 *
 * Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_COMP_SYS_ROUTE_PT 11u

/**
 * Route, Data 6: the active point (the point the FMS flies to; point 0 straight from the aircraft)
 * in bits 8-15, above the point count in bits 0-7, bit.
 *
 * Valid range 8 .. 8 bit. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_ACTIVE_SHIFT 8u

/**
 * Route, Data 6: the path state (fcs_path_state_t: 0 OFF, 1 PLANNING, 2 READY, 3 FAILED, 4 HOLD) in
 * bits 16-23, bit.
 *
 * Valid range 16 .. 16 bit. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_STATE_SHIFT 16u

/**
 * Route, Data 6: the flags (IG_ROUTE_FLAG_*) in bits 24-31, bit.
 *
 * Valid range 24 .. 24 bit. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_FLAGS_SHIFT 24u

/**
 * Route flags, bit 0: the FMS mode is engaged.
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_FLAG_ENGAGED 1u

/**
 * Route flags, bit 1: the mission is under way (take-off to landing): the active point is the one
 * flown to.
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_FLAG_UNDERWAY 2u

/**
 * Route flags, bit 2: the aircraft flies the fly-by turn at the point before the active one.
 *
 * Valid range 4 .. 4. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_FLAG_TURN 4u

/**
 * Route flags, bit 3: the points sent are the last complete path while a new one is planned or
 * arrives.
 *
 * Valid range 8 .. 8. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_ROUTE_FLAG_REPLAN 8u

/**
 * Route point, Data 5: the planner's flags (PLN_F_*) in bits 8-15, above the waypoint type
 * (HAL_WPT_*) in bits 0-7, bit.
 *
 * Valid range 8 .. 8 bit. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_RPT_FLAGS_SHIFT 8u

/**
 * Route point, Data 5: the route waypoint the point is, or leads to, in bits 16-23, bit.
 *
 * Valid range 16 .. 16 bit. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_RPT_WPT_SHIFT 16u

/**
 * Route points sent in every frame when nothing changed (all 48 in 0.8 s: an IG that missed one has
 * it within a second), count.
 *
 * Valid range 1 .. 48 count. Source: design. Status: assumed.
 */
#define IG_ROUTE_FILL_STEADY 1u

/**
 * Degrees of one position code of a WGS-84 position (hal_geo_t): 180 / 2^31, deg.
 *
 * Valid range 8.381903171539307e-8 .. 8.381903171539307e-8 deg. Source: definition:
 * hal/include/hal.h hal_geo_t (pi / 2^31 rad a code).
 */
#define IG_DEG_PER_GEO_CODE 8.381903171539307e-8

/**
 * Centimetres in a metre (the route's reference elevation is in cm), cm/m.
 *
 * Valid range 100.0 .. 100.0 cm/m. Source: definition.
 */
#define IG_CM_PER_M 100.0

/**
 * System component: the vision computer's latest report (Data 1 = flags, 2 = report status bits
 * HAL_VIS_ST_*, 3 = obstacles reported, 4 = report counter, 5 = picture frame counter, 6 = age of
 * the picture ms).
 *
 * Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_COMP_SYS_VISION 12u

/**
 * Vision report, Data 1 bit 0: the vision computer is powered.
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VIS_FLAG_ON 1u

/**
 * Vision report, Data 1 bit 1: a report has arrived on a link to the lanes (Data 2 to 6 are its).
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VIS_FLAG_REPORT 2u

/**
 * Vision report, Data 1 bit 2: the cameras are powered.
 *
 * Valid range 4 .. 4. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VIS_FLAG_CAMERAS 4u

/**
 * Entity ID of the first sensed box: obstacle k of the vision computer's report (0 to
 * HAL_VIS_OBST_MAX - 1) is entity IG_SENSED_ENTITY_BASE + k.
 *
 * Valid range 1 .. 65527. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_SENSED_ENTITY_BASE 1200u

/**
 * Entity Type of a sensed box (the IG draws it over the vision camera's picture, not in the world).
 *
 * Valid range 1 .. 65535. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_SENSED_TYPE 220u

/**
 * Entity component of a sensed box (Instance ID = its Entity ID): State = flags; Data 1 = half
 * length m, 2 = half width m, 3 = height m (floats); 4 = identity, confidence % and age; 5 =
 * picture frame counter of the report.
 *
 * Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_COMP_SENSED_BOX 21u

/**
 * Sensed box State bit 0: its top was not seen (it is at least the height given).
 *
 * Valid range 1 .. 1. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_SENSED_FLAG_OPEN 1u

/**
 * Sensed box State bit 1: first reported with this picture.
 *
 * Valid range 2 .. 2. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_SENSED_FLAG_NEW 2u

/**
 * Sensed box, Data 4: the confidence % in bits 8-15, above the identity in bits 0-7, bit.
 *
 * Valid range 8 .. 8 bit. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_SENSED_CONF_SHIFT 8u

/**
 * Sensed box, Data 4: the pictures it has been reported in, bits 16-23, bit.
 *
 * Valid range 16 .. 16 bit. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_SENSED_AGE_SHIFT 16u

/**
 * Least height of a sensed box sent (its top below the ground under it, where the IG's terrain and
 * the simulator's differ), m.
 *
 * Valid range 0.1 .. 10.0 m. Source: design. Status: assumed.
 */
#define IG_SENSED_MIN_HEIGHT_M 1.0

/**
 * View ID (component Instance ID) of the vision camera: the left camera of the forward stereo pair
 * (view 0 is the pilot's).
 *
 * Valid range 1 .. 65535. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VISCAM_VIEW_ID 1u

/**
 * View component of the vision camera: State 1 the cameras are powered; Data 1-3 = place x forward,
 * y right, z down m from the reference point, 4 = pitch deg (up positive), 5 = focal length px
 * (floats), 6 = width px (bits 0-11), height px (bits 12-23), frames per second (bits 24-31).
 *
 * Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_COMP_VIEW_VISCAM 4u

/**
 * View component of the vision camera: Data 1 = presses that show or hide the IG's vision camera
 * inset (controller R3 and "ig camera"), counted since the start.
 *
 * Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_COMP_VIEW_VISCAM_PRESS 5u

/**
 * Vision camera, Data 6: mask of the width and of the height (12 bits each).
 *
 * Valid range 4095 .. 4095. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VISCAM_SIZE_MASK 4095u

/**
 * Vision camera, Data 6: the height in pixels in bits 12-23, bit.
 *
 * Valid range 12 .. 12 bit. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VISCAM_H_SHIFT 12u

/**
 * Vision camera, Data 6: the frames per second in bits 24-31, bit.
 *
 * Valid range 24 .. 24 bit. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_VISCAM_FPS_SHIFT 24u

/**
 * IG state flags, bit 3: the IG's "Show route" is on (it draws the route the host sends).
 *
 * Valid range 8 .. 8. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_EVT_ROUTE_ON 8u

/**
 * IG state flags, bit 7: the IG shows the vision camera inset.
 *
 * Valid range 128 .. 128. Source: icd: docs/icd/cigi-ig.md (Vision camera). Status: assumed.
 */
#define IG_EVT_VISCAM_ON 128u

/**
 * IG state flags, bits 24-31: route points the IG draws, bit.
 *
 * Valid range 24 .. 24 bit. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_EVT_ROUTE_SHIFT 24u

/**
 * IG state flags: mask of the route point count after the shift.
 *
 * Valid range 255 .. 255. Source: icd: docs/icd/cigi-ig.md (Route). Status: assumed.
 */
#define IG_EVT_ROUTE_MASK 255u

/* ---- One simulator per IG, the menu's pause and the IG's ground (docs/design/gs-ig-sync.md) ---- */

/**
 * The owner port of an IG on this computer: the IG's UDP port plus this (minus when that passes
 * 65535).
 *
 * 47100 gives 48100, clear of the IG's own port and of the simulators' ports 8080-8099. Valid range
 * 1 .. 32767. Source: design.
 */
#define IG_OWNER_PORT_OFFSET 1000u

/**
 * How long a simulator taking the IG waits for the one that has it to let go before it sends
 * anyway, s.
 *
 * the other simulator answers within one pass of its main loop (about 1 ms); 1 s covers a busy
 * computer. Valid range 0.1 .. 10.0 s. Source: design.
 */
#define IG_OWNER_WAIT_S 1.0

/**
 * Interval of the attempts to take the owner port while another simulator holds it, s.
 *
 * Valid range 0.01 .. 1.0 s. Source: design.
 */
#define IG_OWNER_RETRY_S 0.1

/**
 * Largest owner message read or written ("AZOS-IG-RELEASE <port> <pid> <IG address> <IG port>"),
 * bytes.
 *
 * Valid range 32 .. 256 bytes. Source: design.
 */
#define IG_OWNER_MSG_MAX 64u

/**
 * First word of the message that asks the simulator holding an IG to let go of it.
 *
 * Source: design.
 */
#define IG_OWNER_RELEASE "AZOS-IG-RELEASE"

/**
 * The IG silent this long with its menu open (killed, hung): the menu's pause is given back, s.
 *
 * longer than the IG's stalls while it loads scenery (a few seconds), short enough that nobody
 * waits on a frozen simulation. Valid range 2.0 .. 600.0 s. Source: design.
 */
#define IG_MENU_RELEASE_S 10.0

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((IG_US_PER_MS) >= 1000uLL) && ((IG_US_PER_MS) <= 1000uLL), prm_IG_US_PER_MS);
AZOS_STATIC_ASSERT(((IG_HOT_EVERY) >= 1u) && ((IG_HOT_EVERY) <= 8u), prm_IG_HOT_EVERY);
AZOS_STATIC_ASSERT((IG_HOT_PHASE) <= 7u, prm_IG_HOT_PHASE);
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
AZOS_STATIC_ASSERT(((IG_HULL_SEG_MAX) >= 33u) && ((IG_HULL_SEG_MAX) <= 255u), prm_IG_HULL_SEG_MAX);
AZOS_STATIC_ASSERT(((IG_HULL_SIDES_CABIN) >= 3u) && ((IG_HULL_SIDES_CABIN) <= 16u), prm_IG_HULL_SIDES_CABIN);
AZOS_STATIC_ASSERT(((IG_HULL_SIDES_BOOM) >= 3u) && ((IG_HULL_SIDES_BOOM) <= 16u), prm_IG_HULL_SIDES_BOOM);
AZOS_STATIC_ASSERT(((IG_HULL_SPOKES_MR) >= 1u) && ((IG_HULL_SPOKES_MR) <= 16u), prm_IG_HULL_SPOKES_MR);
AZOS_STATIC_ASSERT(((IG_HULL_RIM_MR) >= 3u) && ((IG_HULL_RIM_MR) <= 32u), prm_IG_HULL_RIM_MR);
AZOS_STATIC_ASSERT(((IG_HULL_SPOKES_TR) >= 1u) && ((IG_HULL_SPOKES_TR) <= 16u), prm_IG_HULL_SPOKES_TR);
AZOS_STATIC_ASSERT(((IG_MAT_TERRAIN) >= 1u) && ((IG_MAT_TERRAIN) <= 1u), prm_IG_MAT_TERRAIN);
AZOS_STATIC_ASSERT(((IG_MAT_BUILDING) >= 2u) && ((IG_MAT_BUILDING) <= 2u), prm_IG_MAT_BUILDING);
AZOS_STATIC_ASSERT(((IG_BELOW_COUNT) >= 1u) && ((IG_BELOW_COUNT) <= 30u), prm_IG_BELOW_COUNT);
AZOS_STATIC_ASSERT(((IG_SPOT_MOVES_MAX) >= 1u) && ((IG_SPOT_MOVES_MAX) <= 10u), prm_IG_SPOT_MOVES_MAX);
AZOS_STATIC_ASSERT(((IG_EVENT_SPOT) >= 2u) && ((IG_EVENT_SPOT) <= 2u), prm_IG_EVENT_SPOT);
AZOS_STATIC_ASSERT(((IG_SPOT_RESULT_SHIFT) >= 16u) && ((IG_SPOT_RESULT_SHIFT) <= 16u), prm_IG_SPOT_RESULT_SHIFT);
AZOS_STATIC_ASSERT(((IG_SPOT_REASON_SHIFT) >= 24u) && ((IG_SPOT_REASON_SHIFT) <= 24u), prm_IG_SPOT_REASON_SHIFT);
AZOS_STATIC_ASSERT(((IG_CRASH_HIT) >= 1u) && ((IG_CRASH_HIT) <= 1u), prm_IG_CRASH_HIT);
AZOS_STATIC_ASSERT(((IG_CRASH_OTHER) >= 2u) && ((IG_CRASH_OTHER) <= 2u), prm_IG_CRASH_OTHER);
AZOS_STATIC_ASSERT(((IG_CRASH_TEXT_PARTS) >= 1u) && ((IG_CRASH_TEXT_PARTS) <= 8u), prm_IG_CRASH_TEXT_PARTS);
AZOS_STATIC_ASSERT(((IG_TEXT_CHARS) >= 24u) && ((IG_TEXT_CHARS) <= 24u), prm_IG_TEXT_CHARS);
AZOS_STATIC_ASSERT((IG_SCENE_PHASE) <= 5u, prm_IG_SCENE_PHASE);
AZOS_STATIC_ASSERT(((IG_STATE_FLAG_GROUND) >= 1u) && ((IG_STATE_FLAG_GROUND) <= 1u), prm_IG_STATE_FLAG_GROUND);
AZOS_STATIC_ASSERT(((IG_STATE_FLAG_CHECK) >= 2u) && ((IG_STATE_FLAG_CHECK) <= 2u), prm_IG_STATE_FLAG_CHECK);
AZOS_STATIC_ASSERT(((IG_STATE_FLAG_MOVED) >= 4u) && ((IG_STATE_FLAG_MOVED) <= 4u), prm_IG_STATE_FLAG_MOVED);
AZOS_STATIC_ASSERT(((IG_STATE_FLAG_SIM_GROUND) >= 8u) && ((IG_STATE_FLAG_SIM_GROUND) <= 8u), prm_IG_STATE_FLAG_SIM_GROUND);
AZOS_STATIC_ASSERT(((IG_EVT_SOLID) >= 32u) && ((IG_EVT_SOLID) <= 32u), prm_IG_EVT_SOLID);
AZOS_STATIC_ASSERT(((IG_EVT_NO_SCENERY) >= 64u) && ((IG_EVT_NO_SCENERY) <= 64u), prm_IG_EVT_NO_SCENERY);
AZOS_STATIC_ASSERT((IG_AIDS_PHASE) <= 5u, prm_IG_AIDS_PHASE);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_REQUESTS) >= 1u) && ((IG_AIDS_FLAG_REQUESTS) <= 1u), prm_IG_AIDS_FLAG_REQUESTS);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_FCS) >= 2u) && ((IG_AIDS_FLAG_FCS) <= 2u), prm_IG_AIDS_FLAG_FCS);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_GUIDE) >= 4u) && ((IG_AIDS_FLAG_GUIDE) <= 4u), prm_IG_AIDS_FLAG_GUIDE);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_ADVICE) >= 8u) && ((IG_AIDS_FLAG_ADVICE) <= 8u), prm_IG_AIDS_FLAG_ADVICE);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_HELP) >= 16u) && ((IG_AIDS_FLAG_HELP) <= 16u), prm_IG_AIDS_FLAG_HELP);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_MASTER_WARNING) >= 32u) && ((IG_AIDS_FLAG_MASTER_WARNING) <= 32u), prm_IG_AIDS_FLAG_MASTER_WARNING);
AZOS_STATIC_ASSERT(((IG_AIDS_FLAG_MASTER_CAUTION) >= 64u) && ((IG_AIDS_FLAG_MASTER_CAUTION) <= 64u), prm_IG_AIDS_FLAG_MASTER_CAUTION);
AZOS_STATIC_ASSERT(((IG_ENG_SW_GIVEN) >= 1u) && ((IG_ENG_SW_GIVEN) <= 1u), prm_IG_ENG_SW_GIVEN);
AZOS_STATIC_ASSERT(((IG_ENG_STATE_GIVEN) >= 1u) && ((IG_ENG_STATE_GIVEN) <= 1u), prm_IG_ENG_STATE_GIVEN);
AZOS_STATIC_ASSERT(((IG_OBST_ENTITY_BASE) >= 1u) && ((IG_OBST_ENTITY_BASE) <= 65503u), prm_IG_OBST_ENTITY_BASE);
AZOS_STATIC_ASSERT(((IG_OBST_TYPE_BASE) >= 1u) && ((IG_OBST_TYPE_BASE) <= 65531u), prm_IG_OBST_TYPE_BASE);
AZOS_STATIC_ASSERT(((IG_DEST_ENTITY_ID) >= 1u) && ((IG_DEST_ENTITY_ID) <= 65535u), prm_IG_DEST_ENTITY_ID);
AZOS_STATIC_ASSERT(((IG_DEST_TYPE) >= 1u) && ((IG_DEST_TYPE) <= 65535u), prm_IG_DEST_TYPE);
AZOS_STATIC_ASSERT(((IG_OBST_FLAG_GROUNDED) >= 1u) && ((IG_OBST_FLAG_GROUNDED) <= 1u), prm_IG_OBST_FLAG_GROUNDED);
AZOS_STATIC_ASSERT(((IG_OBST_FLAG_HIDDEN) >= 2u) && ((IG_OBST_FLAG_HIDDEN) <= 2u), prm_IG_OBST_FLAG_HIDDEN);
AZOS_STATIC_ASSERT(((IG_OBST_GROUP_SHIFT) >= 16u) && ((IG_OBST_GROUP_SHIFT) <= 16u), prm_IG_OBST_GROUP_SHIFT);
AZOS_STATIC_ASSERT(((IG_SET_FLAG_DEST) >= 1u) && ((IG_SET_FLAG_DEST) <= 1u), prm_IG_SET_FLAG_DEST);
AZOS_STATIC_ASSERT(((IG_OBST_SLOTS) >= 2u) && ((IG_OBST_SLOTS) <= 256u), prm_IG_OBST_SLOTS);
AZOS_STATIC_ASSERT(((IG_FILL_STEADY) >= 1u) && ((IG_FILL_STEADY) <= 32u), prm_IG_FILL_STEADY);
AZOS_STATIC_ASSERT(((IG_OBST_GONE_SENDS) >= 1u) && ((IG_OBST_GONE_SENDS) <= 60u), prm_IG_OBST_GONE_SENDS);
AZOS_STATIC_ASSERT(((IG_EVT_DEST_DRAWN) >= 16u) && ((IG_EVT_DEST_DRAWN) <= 16u), prm_IG_EVT_DEST_DRAWN);
AZOS_STATIC_ASSERT(((IG_EVT_OBST_SHIFT) >= 16u) && ((IG_EVT_OBST_SHIFT) <= 16u), prm_IG_EVT_OBST_SHIFT);
AZOS_STATIC_ASSERT(((IG_EVT_OBST_MASK) >= 255u) && ((IG_EVT_OBST_MASK) <= 255u), prm_IG_EVT_OBST_MASK);
AZOS_STATIC_ASSERT(((IG_ROUTE_ACTIVE_SHIFT) >= 8u) && ((IG_ROUTE_ACTIVE_SHIFT) <= 8u), prm_IG_ROUTE_ACTIVE_SHIFT);
AZOS_STATIC_ASSERT(((IG_ROUTE_STATE_SHIFT) >= 16u) && ((IG_ROUTE_STATE_SHIFT) <= 16u), prm_IG_ROUTE_STATE_SHIFT);
AZOS_STATIC_ASSERT(((IG_ROUTE_FLAGS_SHIFT) >= 24u) && ((IG_ROUTE_FLAGS_SHIFT) <= 24u), prm_IG_ROUTE_FLAGS_SHIFT);
AZOS_STATIC_ASSERT(((IG_ROUTE_FLAG_ENGAGED) >= 1u) && ((IG_ROUTE_FLAG_ENGAGED) <= 1u), prm_IG_ROUTE_FLAG_ENGAGED);
AZOS_STATIC_ASSERT(((IG_ROUTE_FLAG_UNDERWAY) >= 2u) && ((IG_ROUTE_FLAG_UNDERWAY) <= 2u), prm_IG_ROUTE_FLAG_UNDERWAY);
AZOS_STATIC_ASSERT(((IG_ROUTE_FLAG_TURN) >= 4u) && ((IG_ROUTE_FLAG_TURN) <= 4u), prm_IG_ROUTE_FLAG_TURN);
AZOS_STATIC_ASSERT(((IG_ROUTE_FLAG_REPLAN) >= 8u) && ((IG_ROUTE_FLAG_REPLAN) <= 8u), prm_IG_ROUTE_FLAG_REPLAN);
AZOS_STATIC_ASSERT(((IG_RPT_FLAGS_SHIFT) >= 8u) && ((IG_RPT_FLAGS_SHIFT) <= 8u), prm_IG_RPT_FLAGS_SHIFT);
AZOS_STATIC_ASSERT(((IG_RPT_WPT_SHIFT) >= 16u) && ((IG_RPT_WPT_SHIFT) <= 16u), prm_IG_RPT_WPT_SHIFT);
AZOS_STATIC_ASSERT(((IG_ROUTE_FILL_STEADY) >= 1u) && ((IG_ROUTE_FILL_STEADY) <= 48u), prm_IG_ROUTE_FILL_STEADY);
AZOS_STATIC_ASSERT(((IG_VIS_FLAG_ON) >= 1u) && ((IG_VIS_FLAG_ON) <= 1u), prm_IG_VIS_FLAG_ON);
AZOS_STATIC_ASSERT(((IG_VIS_FLAG_REPORT) >= 2u) && ((IG_VIS_FLAG_REPORT) <= 2u), prm_IG_VIS_FLAG_REPORT);
AZOS_STATIC_ASSERT(((IG_VIS_FLAG_CAMERAS) >= 4u) && ((IG_VIS_FLAG_CAMERAS) <= 4u), prm_IG_VIS_FLAG_CAMERAS);
AZOS_STATIC_ASSERT(((IG_SENSED_ENTITY_BASE) >= 1u) && ((IG_SENSED_ENTITY_BASE) <= 65527u), prm_IG_SENSED_ENTITY_BASE);
AZOS_STATIC_ASSERT(((IG_SENSED_TYPE) >= 1u) && ((IG_SENSED_TYPE) <= 65535u), prm_IG_SENSED_TYPE);
AZOS_STATIC_ASSERT(((IG_SENSED_FLAG_OPEN) >= 1u) && ((IG_SENSED_FLAG_OPEN) <= 1u), prm_IG_SENSED_FLAG_OPEN);
AZOS_STATIC_ASSERT(((IG_SENSED_FLAG_NEW) >= 2u) && ((IG_SENSED_FLAG_NEW) <= 2u), prm_IG_SENSED_FLAG_NEW);
AZOS_STATIC_ASSERT(((IG_SENSED_CONF_SHIFT) >= 8u) && ((IG_SENSED_CONF_SHIFT) <= 8u), prm_IG_SENSED_CONF_SHIFT);
AZOS_STATIC_ASSERT(((IG_SENSED_AGE_SHIFT) >= 16u) && ((IG_SENSED_AGE_SHIFT) <= 16u), prm_IG_SENSED_AGE_SHIFT);
AZOS_STATIC_ASSERT(((IG_VISCAM_VIEW_ID) >= 1u) && ((IG_VISCAM_VIEW_ID) <= 65535u), prm_IG_VISCAM_VIEW_ID);
AZOS_STATIC_ASSERT(((IG_VISCAM_SIZE_MASK) >= 4095u) && ((IG_VISCAM_SIZE_MASK) <= 4095u), prm_IG_VISCAM_SIZE_MASK);
AZOS_STATIC_ASSERT(((IG_VISCAM_H_SHIFT) >= 12u) && ((IG_VISCAM_H_SHIFT) <= 12u), prm_IG_VISCAM_H_SHIFT);
AZOS_STATIC_ASSERT(((IG_VISCAM_FPS_SHIFT) >= 24u) && ((IG_VISCAM_FPS_SHIFT) <= 24u), prm_IG_VISCAM_FPS_SHIFT);
AZOS_STATIC_ASSERT(((IG_EVT_ROUTE_ON) >= 8u) && ((IG_EVT_ROUTE_ON) <= 8u), prm_IG_EVT_ROUTE_ON);
AZOS_STATIC_ASSERT(((IG_EVT_VISCAM_ON) >= 128u) && ((IG_EVT_VISCAM_ON) <= 128u), prm_IG_EVT_VISCAM_ON);
AZOS_STATIC_ASSERT(((IG_EVT_ROUTE_SHIFT) >= 24u) && ((IG_EVT_ROUTE_SHIFT) <= 24u), prm_IG_EVT_ROUTE_SHIFT);
AZOS_STATIC_ASSERT(((IG_EVT_ROUTE_MASK) >= 255u) && ((IG_EVT_ROUTE_MASK) <= 255u), prm_IG_EVT_ROUTE_MASK);
AZOS_STATIC_ASSERT(((IG_OWNER_PORT_OFFSET) >= 1u) && ((IG_OWNER_PORT_OFFSET) <= 32767u), prm_IG_OWNER_PORT_OFFSET);
AZOS_STATIC_ASSERT(((IG_OWNER_MSG_MAX) >= 32u) && ((IG_OWNER_MSG_MAX) <= 256u), prm_IG_OWNER_MSG_MAX);

#endif /* SIM_IG_PARAMS_H */
