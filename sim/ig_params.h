/**
 * @file ig_params.h
 * @brief Parameters of the image generator link (sim/ig_host.c, sim/ig_geo.c): network, rates,
 *        identifiers of the parts and components defined in docs/icd/cigi-ig.md, the geometry
 *        that turns the model's state into part angles, and the weather mapping. Units in the
 *        names or comments. Test equipment: not airborne software.
 */
#ifndef SIM_IG_PARAMS_H
#define SIM_IG_PARAMS_H

/* ---- Units and mathematics ------------------------------------------------------------------ */
#define IG_PI 3.14159265358979323846
#define IG_DEG_PER_RAD (180.0 / IG_PI)
#define IG_RAD_PER_DEG (IG_PI / 180.0)
#define IG_TWO_PI (2.0 * IG_PI)
#define IG_FULL_CIRCLE_DEG 360.0
#define IG_HALF_CIRCLE_DEG 180.0
#define IG_LON_WRAP_OFFSET_DEG 540.0   /**< geo.js: ((lon + 540) % 360) - 180. */
#define IG_S_PER_US 1.0e-6
#define IG_MS_PER_S 1000.0
#define IG_PERCENT 100.0
#define IG_HALF 0.5
#define IG_G_MPS2 9.80665

/* ---- Geodesy (groundstation/js/geo.js) ------------------------------------------------------ */
#define IG_WGS84_A_M 6378137.0
#define IG_WGS84_F (1.0 / 298.257223563)
#define IG_WGS84_E2 (IG_WGS84_F * (2.0 - IG_WGS84_F)) /**< First eccentricity squared. */
#define IG_GEO_TINY_ANGLE_RAD 1.0e-12  /**< Below this the point is the origin (toLocal). */
#define IG_GEO_TINY_DIST_M 1.0e-6      /**< Below this the point is the origin (toGeo). */
#define IG_GEO_CONVERGENCE_STEP_M 100.0 /**< Step north used to find the grid convergence. */
#define IG_DEFAULT_ORIGIN_LAT_DEG 52.0  /**< geo.js DEFAULT_ORIGIN ("AZOS pad"). */
#define IG_DEFAULT_ORIGIN_LON_DEG 5.0
#define IG_DEFAULT_ORIGIN_ELEV_M 0.0
#define IG_ORIGIN_SAME_DEG 1.0e-9       /**< "geo origin" unchanged below this (lat, lon). */
#define IG_ORIGIN_SAME_M 1.0e-3         /**< and this (elevation). */
#define IG_LAT_LIMIT_DEG 90.0
#define IG_ELEV_MIN_M (-500.0)
#define IG_ELEV_MAX_M 9000.0

/* ---- Network -------------------------------------------------------------------------------- */
#define IG_DEFAULT_PORT 47100u         /**< UDP port the IG listens on (CIGI defines none). */
#define IG_PORT_MAX 65535L
#define IG_DECIMAL 10                  /**< Number base of ports in the command text. */
#define IG_MSG_MAX_BYTES 1400u         /**< Largest message: one Ethernet frame less IP and UDP headers. */
#define IG_RX_BUF_BYTES 2048u          /**< Receive buffer (an IG message is small). */
#define IG_RX_MAX_PER_POLL 64u         /**< Messages read per poll at most. */
#define IG_ADDR_TEXT_MAX 96u           /**< "host:port" text. */
#define IG_HOST_TEXT_MAX 80u           /**< Host name or address. */
#define IG_WINSOCK_MAJOR 2u            /**< Winsock version requested. */
#define IG_WINSOCK_MINOR 2u
#define IG_REPORT_EVERY 600u           /**< Repeated link failures: event for the first and then every 600th. */

/* ---- Rates (frames at IG_FRAME_HZ; phases spread the slow packets over the frames) --------- */
#define IG_FRAME_HZ 60.0               /**< Entity, rates and articulated parts every frame. */
#define IG_COMPONENT_EVERY 6u          /**< Components (lights, engines, rotor, system, view mode): 10 Hz. */
#define IG_COMPONENT_PHASE 1u
#define IG_HOT_EVERY 6u                /**< HOT requests: 10 Hz. */
#define IG_HOT_PHASE 4u
#define IG_ENV_EVERY 60u               /**< Celestial, atmosphere, weather: 1 Hz (and at once on change). */
#define IG_ENV_PHASE 2u
#define IG_VIEW_EVERY 60u              /**< View definition and control: 1 Hz (and at once on change). */
#define IG_VIEW_PHASE 3u
#define IG_LINK_TIMEOUT_S 1.0          /**< No Start of Frame for this long: IG disconnected. */
#define IG_FPS_WINDOW_S 1.0            /**< IG frame-rate averaging window. */
#define IG_TX_HISTORY 64u              /**< Send times kept for the round-trip latency. */
#define IG_HOT_STALE_S 2.0             /**< A HOT answer older than this is no longer used. */

/* ---- Identifiers (docs/icd/cigi-ig.md) ------------------------------------------------------ */
#define IG_OWNSHIP_ID 0u
#define IG_OWNSHIP_TYPE 135u           /**< Entity type of the light twin in the IG's model table. */
#define IG_VIEW_ID 0u
#define IG_VIEW_GROUP 0u
#define IG_DATABASE 0                  /**< Global (round-earth) database: no load requests. */
/* Articulated parts of the ownship */
#define IG_PART_MR_HUB 1u              /**< Yaw = rotor azimuth (blade 1 over the tail = 0), deg. */
#define IG_PART_MR_BLADE1 2u           /**< Blades 1..4: roll = pitch, pitch = flap, yaw = lead-lag, deg. */
#define IG_PART_SWASHPLATE 6u          /**< z = -rise (m), roll = right side down, pitch = front up, deg. */
#define IG_PART_SERVO_FWD 7u           /**< Servo rams fwd, left, right, tail: x = extension, m. */
#define IG_PART_TR_HUB 11u             /**< Yaw = fan azimuth, deg. */
#define IG_PART_TR_BLADES 12u          /**< Roll = fan blade pitch, deg. */
#define IG_PART_CYCLIC 13u             /**< Pitch = stick forward, roll = stick right, deg. */
#define IG_PART_COLLECTIVE 14u         /**< Pitch = lever up, deg. */
#define IG_PART_PEDALS 15u             /**< x = right pedal forward, m (left pedal opposite). */
#define IG_PART_SKIDS 16u              /**< z = gear travel relative to the fuselage (down positive), m. */
#define IG_PART_SEARCHLIGHT 17u        /**< Yaw = pan right, pitch = tilt up, deg. */
/* Components of the ownship (class Entity, instance = ownship) */
#define IG_COMP_NAV_LIGHTS 1u
#define IG_COMP_STROBE 2u
#define IG_COMP_LANDING_LIGHT 3u
#define IG_COMP_SEARCHLIGHT 4u
#define IG_COMP_ENGINE1 5u             /**< Engine 2 is IG_COMP_ENGINE1 + 1. */
#define IG_COMP_ROTOR 7u
/* Components of the system (class System) and of the view (class View) */
#define IG_COMP_SYS_ORIGIN 1u
#define IG_COMP_SYS_STATE 2u
#define IG_COMP_VIEW_MODE 1u
/* Component data words */
#define IG_WORD_A 0u                   /**< Component Data 1 (index into the data array). */
#define IG_WORD_B 1u
#define IG_WORD_C 2u
#define IG_WORD_D 3u
#define IG_WORD_E 4u
#define IG_WORD_F 5u
/* Servo order in the model (sim/heli.c act[]) */
#define IG_ACT_FWD 0u
#define IG_ACT_LEFT 1u
#define IG_ACT_RIGHT 2u
#define IG_ACT_TAIL 3u
#define IG_ALPHA_OPAQUE 255u           /**< Entity alpha. */
#define IG_COS_MIN 1.0e-3              /**< Euler rates: cos(pitch) kept above this. */
#define IG_NUM_TEXT_MAX 32u            /**< One number in the status text. */
/* HOT requests */
#define IG_HOT_ID_OWNSHIP 0u
#define IG_HOT_QUERIES 8u              /**< Point queries kept ("hot <n> <e>"); identifiers 1..8. */

/* ---- Rotor and drive geometry (sim/heli.c: R_MR 5.1 m, OMEGA0 41.5 rad/s, 4 blades) ------- */
#define IG_MR_BLADES 4u
#define IG_OMEGA_NOMINAL_RAD_S 41.5    /**< 100 % rotor speed. */
#define IG_TR_GEAR_RATIO 8.95          /**< Fenestron to main rotor speed (about 3,530 / 395 rpm). */
#define IG_NR_TURNING_PCT 5.0          /**< Rotor component "turning" above this rotor speed. */
#define IG_CONING_AT_1G_DEG 2.5        /**< Coning with thrust = weight at 100 % (precone of a bearingless hub). */
#define IG_CONING_MIN_DEG (-2.0)
#define IG_CONING_MAX_DEG 8.0
#define IG_DROOP_DEG 1.5               /**< Static droop of a stopped blade. */
#define IG_LAG_AT_MCP_DEG 1.2          /**< Blade lag behind the hub at maximum continuous power. */
#define IG_MCP_W 450000.0              /**< Maximum continuous power (heli.c P_MCP). */
#define IG_MASS_KG 2700.0              /**< Mass of the model (heli.c MASS). */
/* Swashplate: three servo attachment points (x forward, y right) */
#define IG_SERVO_STROKE_M 0.045        /**< Main servo extension at command +1. */
#define IG_TAIL_SERVO_STROKE_M 0.030   /**< Tail servo extension at command +1. */
#define IG_SWASH_FWD_ARM_M 0.25        /**< Forward servo ahead of the mast. */
#define IG_SWASH_AFT_ARM_M 0.125       /**< Left and right servos behind the mast. */
#define IG_SWASH_SIDE_ARM_M 0.2165     /**< Left and right servos either side of the centre line. */
/* Cockpit controls */
#define IG_CYCLIC_TRAVEL_DEG 12.0      /**< Stick angle at full deflection. */
#define IG_COLLECTIVE_TRAVEL_DEG 20.0  /**< Lever angle from bottom to top. */
#define IG_PEDAL_TRAVEL_M 0.08         /**< Pedal travel at full deflection. */
/* Skid gear */
#define IG_SKID_STIFFNESS_N_PER_M 400000.0 /**< Four contact points of 100 kN/m (heli.c SKID_K). */
#define IG_SKID_TRAVEL_MAX_M 0.15

/* ---- Views ---------------------------------------------------------------------------------- */
/* Pilot's eye in the right-hand seat, as the ground station's model (visual_config.js AIRCRAFT.EYE, the
 * glTF node "pilot" sits 0.05 m behind it). */
#define IG_EYE_X_M 1.32                /**< Ahead of the reference point. */
#define IG_EYE_Y_M 0.38                /**< Right of the centre line. */
#define IG_EYE_Z_M (-0.12)             /**< Above the reference point (body z is down). */
#define IG_FOV_DEFAULT_DEG 90.0        /**< Horizontal field of view. */
#define IG_FOV_MIN_DEG 20.0
#define IG_FOV_MAX_DEG 150.0
#define IG_NEAR_M 0.05
#define IG_FAR_M 300000.0
#define IG_TOWER_N_M (-250.0)          /**< Default tower eye about the origin. */
#define IG_TOWER_E_M 180.0
#define IG_TOWER_HEIGHT_M 25.0         /**< Above the origin's elevation. */
#define IG_SEARCH_PAN_DEFAULT_DEG 0.0
#define IG_SEARCH_TILT_DEFAULT_DEG (-20.0)
#define IG_SEARCH_PAN_LIMIT_DEG 120.0
#define IG_SEARCH_TILT_MIN_DEG (-90.0)
#define IG_SEARCH_TILT_MAX_DEG 10.0

/* ---- Lights (automatic mode) ---------------------------------------------------------------- */
#define IG_LANDING_LIGHT_HEIGHT_M 150.0 /**< Landing light on below this height with the rotor turning. */
#define IG_LANDING_LIGHT_NR_PCT 50.0

/* ---- Weather and time ----------------------------------------------------------------------- */
#define IG_QNH_HPA 1013.25
#define IG_HUMIDITY_DRY_PCT 50.0       /**< Humidity with no rain and good visibility. */
#define IG_HUMIDITY_WET_PCT 95.0       /**< Humidity in rain or fog. */
#define IG_FOG_VIS_M 1000.0            /**< Visibility below which the air counts as fog. */
#define IG_CLOUD_THICK_MIN_M 300.0     /**< Cloud layer thickness at no cover ... */
#define IG_CLOUD_THICK_PER_COVER_M 1500.0 /**< ... plus this times the cover. */
#define IG_CLOUD_TRANSITION_M 150.0
#define IG_CLOUD_VIS_M 60.0            /**< Visibility inside the cloud. */
#define IG_COVER_OVERCAST 0.875        /**< 7 oktas and more: stratus (nimbostratus in rain). */
#define IG_COVER_BROKEN 0.5            /**< 4 oktas and more: stratocumulus; less: cumulus. */
#define IG_RAIN_HEAVY 0.7              /**< Rain above this under broken cloud: cumulonimbus. */
#define IG_HOURS_PER_DAY 24.0
#define IG_MINUTES_PER_HOUR 60.0
#define IG_DEG_PER_HOUR 15.0           /**< Earth rotation: local mean solar time = UTC + lon / 15. */
#define IG_TM_YEAR_BASE 1900           /**< struct tm years. */
#define IG_TM_MONTH_BASE 1             /**< struct tm months start at 0. */
#define IG_NOON_H 12                   /**< Hour used when normalising a date (away from DST changes). */
#define IG_YEAR_MIN 1900
#define IG_YEAR_MAX 2200
#define IG_MONTHS 12
#define IG_DAYS_MAX 31
#define IG_DATE_FIELDS 3               /**< yyyy-mm-dd. */

/* ---- Text ----------------------------------------------------------------------------------- */
#define IG_CMD_MAX 256u                /**< Command line copy. */
#define IG_CMD_TOKENS 8u
#define IG_STATUS_JSON_MAX 768u        /**< Status object for the ground station. */
#define IG_ARGS_SUB 2                  /**< "ig <sub>", "hot" + 1 */
#define IG_ARGS_SUB1 3                 /**< "ig <sub> <a>" */
#define IG_ARGS_SUB2 4                 /**< "ig <sub> <a> <b>", "hot <n> <e>" is IG_ARGS_SUB1 */
#define IG_ARGS_SUB3 5                 /**< "ig <sub> <a> <b> <c>" */
#define IG_TOK_A 2                     /**< Token of the first argument of "ig <sub>". */
#define IG_TOK_B 3
#define IG_TOK_C 4
#define IG_TOK_HOT_N 1                 /**< "hot <n> <e>". */
#define IG_TOK_HOT_E 2
#define IG_NED_DOWN 2u                 /**< Down component of a north-east-down vector. */

#endif /* SIM_IG_PARAMS_H */
