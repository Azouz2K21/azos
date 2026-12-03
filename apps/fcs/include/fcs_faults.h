/* GENERATED from faults/fcs.ini by tools/gen_faults.py - do not edit. */
/**
 * @file fcs_faults.h
 * @brief Fault codes of the flight software (fault log of partition P2).
 *
 * Code space: FCS fault table and NVM fault log of partition P2 (fcs_fault_log.h): 16-bit codes
 * 1-24575, written to the AZOS fault log as 0x2000 + code (application range). Every code, its
 * severity, text, detection, crew alert and maintenance message is defined in faults/fcs.ini;
 * change it there and run python tools/gen_faults.py (docs/design/fault-catalogue.md).
 */
#ifndef FCS_FAULTS_H
#define FCS_FAULTS_H

#include "azos/azos_types.h"

/** Fault codes recorded in the fault log. */
typedef enum {
    FLT_NONE = 0,                 /**< No fault. */
    FLT_PBIT_CPU = 1,             /**< PBIT: processor test failed. */
    FLT_PBIT_RAM = 2,             /**< PBIT: RAM test failed. */
    FLT_PBIT_ROM = 3,             /**< PBIT: program CRC wrong. */
    FLT_PBIT_NVM = 4,             /**< PBIT: NVM test failed. */
    FLT_PBIT_WDG = 5,             /**< PBIT: watchdog test failed. */
    FLT_PBIT_CONFIG = 6,          /**< PBIT: AZOS configuration CRC wrong. */
    FLT_PBIT_IO = 7,              /**< PBIT: input/output wrap-around test failed. */
    /** PBIT: a CCDL partner did not answer within 3 s (recorded, not a failure). */
    FLT_PBIT_CCDL = 8,
    /**
     * PBIT: one of this lane's own IMU, AHRS, inceptor, rotor-speed or servo-position sensors was
     * not valid within 3 s.
     */
    FLT_PBIT_SENSORS = 9,
    /**
     * A fault written to the fault log since power-up is no longer detected. Detail: occurrences of
     * the fault since P2 started (saturated at 255) * 8388608 + its code * 256 + its detail
     * (FLR_OCC_SCALE, FLR_DETAIL_SCALE).
     */
    FLT_FAULT_CLEARED = 10,
    FLT_SENSOR = 20,              /**< Sensor. Detail: group * 16 + lane. */
    FLT_INPUT = 21,               /**< Input. Detail: input * 16 + lane. */
    FLT_CCDL_LINK = 30,           /**< CCDL link. Detail: lane. */
    FLT_LANE_VOTED_OUT = 31,      /**< Lane voted out. Detail: lane. */
    FLT_LANE_WRAP = 32,           /**< Output wrap. Detail: actuator. */
    FLT_LANE_MISCOMPARE = 33,     /**< This lane's command miscompared with the vote. */
    FLT_OS_BUDGET = 40,           /**< OS budget. Detail: process. */
    FLT_OS_OVERRUN = 41,          /**< AZOS frame overrun. */
    /** AZOS sequence error (a critical process missed its release). */
    FLT_OS_SEQUENCE = 42,
    FLT_OS_OTHER = 43,            /**< Other AZOS health-monitor error (detail: error class). */
    FLT_ACT_TRACK = 50,           /**< Servo tracking. Detail: actuator. */
    FLT_HYD_LOW = 55,             /**< Hyd press low. Detail: system. */
    FLT_POWER_LOW = 56,           /**< Lane supply voltage below 22 V. Detail: lane. */
    FLT_ENG_FAIL = 60,            /**< Engine fail. Detail: engine. */
    FLT_ENG_START_ABORT = 61,     /**< Engine start aborted (detail: engine). */
    FLT_ENG_OVERTEMP = 62,        /**< TOT above its limit (detail: engine). */
    FLT_ENG_OVERTORQUE = 63,      /**< Torque above its limit plus 2 % (detail: engine). */
    FLT_ENG_N1_HIGH = 64,         /**< N1 above its limit (detail: engine). */
    FLT_ENG_FLAMEOUT = 65,        /**< Engine flameout. Detail: engine. */
    /** Rotor speed below 97 % in flight (85 % with no engine delivering power). */
    FLT_NR_LOW = 70,
    FLT_NR_HIGH = 71,             /**< Rotor speed above 106 %. */
    FLT_LAW_DEGRADED = 80,        /**< Control law DEGRADED. */
    FLT_LAW_DIRECT = 81,          /**< Control law DIRECT. */
    FLT_IBIT_FAIL = 90,           /**< IBIT fail. Detail: step. */
    FLT_CUE_WRITE = 91,           /**< Inceptor cue output rejected by the HAL. Detail: lane. */
    /** Collective soft stop without valid engine data. Detail: lane. */
    FLT_CUE_ENG_DATA = 92,
    FLT_CUE_NAV_DATA = 93,        /**< Envelope shaker without valid attitude. Detail: lane. */
    /* Actuators and their MCE channels (fcs_act.c, fcs_act_health.c); channel detail: actuator *
       16 + lane */
    FLT_MCE_CMD_TIMEOUT = 100,    /**< MCE channel lost its commands (latched by the MCE). */
    FLT_MCE_CMD_INVALID = 101,    /**< MCE channel received invalid commands. */
    FLT_MCE_LVDT = 102,           /**< MCE channel ram LVDT failed. */
    FLT_MCE_COIL_OPEN = 103,      /**< Coil or winding open. */
    FLT_MCE_COIL_SHORT = 104,     /**< Coil or winding shorted. */
    FLT_MCE_PWR_STAGE = 105,      /**< Power stage failed (stuck on, over-current). */
    FLT_MCE_ISENSE = 106,         /**< Current sensors disagree. */
    FLT_MCE_OVERTEMP = 107,       /**< Coil or electronics over temperature. */
    FLT_MCE_UNDERVOLT = 108,      /**< Channel supply low. */
    /** MCE processor halted (silent on the bus and the cross-channel link). */
    FLT_MCE_HALT = 109,
    /** Actuator bus to the MCE channel lost (channel alive on the link). */
    FLT_MCE_BUS_LOSS = 110,
    FLT_MCE_STATUS_INVALID = 111, /**< MCE status words fail their check word. */
    FLT_MCE_NO_STATUS = 112,      /**< No MCE status, cause unknown (no other lane's view). */
    FLT_MCE_PBIT = 113,           /**< MCE self-test failed at power-up or reset. */
    FLT_MCE_TEMP_WARN = 114,      /**< Coil or electronics temperature high. */
    FLT_ACT_RAM_JAM = 120,        /**< Ram jammed. Detail: actuator. */
    FLT_ACT_SPOOL_JAM = 121,      /**< Main control valve primary slide jammed. Detail: actuator. */
    /** Bypass valve of ram half 1 open with system 1 pressure. Detail: actuator. */
    FLT_ACT_BYPASS1 = 122,
    /** Bypass valve of ram half 2 open with system 2 pressure. Detail: actuator. */
    FLT_ACT_BYPASS2 = 123,
    FLT_ACT_FORCE_FIGHT = 124,    /**< Own channel fights the others: disengaged by the FCC. */
    /** No engaged channel while the lanes are engaged. Detail: actuator. */
    FLT_ACT_NO_CHANNEL = 125,
    /** IBIT: an actuator does not follow one lane's channel alone. */
    FLT_ACT_IBIT_CHANNEL = 126,
    /* Flight management, one code per detection point (fcs_fms_flt_t, same order), 130 to 149. */
    FLT_FMS_ROUTE_CRC = 130,      /**< Route upload: CRC mismatch. */
    FLT_FMS_ROUTE_COUNT = 131,    /**< Route upload: waypoint count. Detail: count. */
    FLT_FMS_ROUTE_VALUE = 132,    /**< Route upload: value out of range. Detail: waypoint. */
    FLT_FMS_ROUTE_TYPE = 133,     /**< Route upload: unknown waypoint type. Detail: waypoint. */
    /** Route upload: landing point missing or not last. Detail: waypoint. */
    FLT_FMS_ROUTE_LAND = 134,
    FLT_FMS_ROUTE_LEG = 135,      /**< Route upload: leg too short. Detail: waypoint. */
    FLT_FMS_ROUTE_FINAL = 136,    /**< Route upload: final leg too short. Detail: waypoint. */
    FLT_FMS_ROUTE_MISMATCH = 137, /**< Lanes disagree on the route. Detail: lane bits. */
    FLT_FMS_SEQUENCE = 138,       /**< Leg sequencing error. Detail: waypoint. */
    FLT_FMS_UNSTABLE = 139,       /**< Unstable approach, go-around. Detail: gate bits. */
    FLT_FMS_GA_LIMIT = 140,       /**< Go-around limit reached. Detail: go-arounds. */
    FLT_FMS_BANK_LIMIT = 141,     /**< Bank command at its limit. Detail: waypoint. */
    FLT_FMS_PATH_LIMIT = 142,     /**< Vertical path not held. Detail: waypoint. */
    FLT_FMS_NAV_LOST = 143,       /**< Navigation invalid in a mission. */
    FLT_FMS_NAV_RANGE = 144,      /**< Navigation data not finite. */
    /**
     * Radar ground elevation differs from the flight-plan aerodrome elevation. Detail: 1 departure,
     * 2 destination.
     */
    FLT_FMS_ELEV = 145,
    /* Drive train, engine oil and fuel (fcs_drivetrain.c), one code per detection; detail:
       engine (or the supply tank and transfer pump of its side) for 150 to 162, 0 otherwise. */
    FLT_ENG_OIL_PRESS = 150,      /**< Engine oil pressure low while running. */
    FLT_ENG_OIL_TEMP = 151,       /**< Engine oil temperature high. */
    FLT_ENG_CHIP = 152,           /**< Engine chip detector bridged. */
    FLT_ENG_N2_HIGH = 153,        /**< N2 above the overspeed alert limit. */
    FLT_ENG_OSP_TRIP = 154,       /**< N2 overspeed trip: the engine was shut down. */
    /** N2 above the rotor speed while running: freewheel slipping. */
    FLT_ENG_FREEWHEEL = 155,
    FLT_FUEL_PRESS = 156,         /**< Engine-inlet fuel pressure low while running. */
    FLT_FUEL_FILTER = 157,        /**< Fuel filter impending bypass. */
    FLT_FUEL_PUMP = 158,          /**< Supply-tank boost pump of this side not delivering. */
    /** Transfer pump of this side not delivering with fuel in the main tank. */
    FLT_FUEL_XFER = 159,
    FLT_FUEL_LOW_LEVEL = 160,     /**< Supply-tank low-level switch of this side closed. */
    FLT_ENG_MON_INVALID = 161,    /**< Engine monitoring sensors reported invalid. */
    FLT_ENG_MON_RANGE = 162,      /**< Engine monitoring reading out of range. */
    FLT_MGB_OIL_PRESS = 170,      /**< Main gearbox oil pressure low with the rotor driven. */
    FLT_MGB_OIL_TEMP = 171,       /**< Main gearbox oil temperature high. */
    FLT_MGB_CHIP = 172,           /**< Main gearbox chip detector bridged. */
    FLT_TGB_CHIP = 173,           /**< Tail gearbox chip detector bridged. */
    FLT_TGB_OIL_TEMP = 174,       /**< Tail gearbox oil temperature high. */
    FLT_VIB_MR_1R = 175,          /**< Main rotor once-per-revolution vibration high. */
    FLT_VIB_MR_NR = 176,          /**< Main rotor blade-passage vibration high. */
    FLT_VIB_TR_SHAFT = 177,       /**< Tail drive shaft vibration high. */
    FLT_FUEL_LOW_QTY = 178,       /**< Fuel on board below the low-fuel quantity. */
    FLT_FUEL_LEAK = 179,          /**< Fuel on board falling faster than the engines burn it. */
    FLT_DT_SENS_INVALID = 180,    /**< Transmission sensors reported invalid. */
    FLT_DT_SENS_RANGE = 181,      /**< Transmission reading out of range. */
    FLT_FUEL_SENS_INVALID = 182,  /**< Fuel system sensors reported invalid. */
    FLT_FUEL_SENS_RANGE = 183,    /**< Fuel quantity reading out of range. */
    /* Input conditioning, raw sensors and navigation monitors (HLR-FCS-100..119). */
    /** Sensor invalid indication persisted. Detail: group * 16 + lane. */
    FLT_SENSOR_INVALID = 200,
    /** IMU status word reports a failure or saturation. Detail: lane. */
    FLT_IMU_STATUS = 201,
    FLT_IMU_TEMP = 202,           /**< IMU temperature outside its operating range. Detail: lane. */
    /** IMU output frozen while the other IMUs change. Detail: lane. */
    FLT_IMU_STUCK = 203,
    FLT_IMU_SELFTEST = 204,       /**< IMU self-test failed. Detail: lane. */
    FLT_PRESS_RANGE = 205,        /**< Raw static or impact pressure out of range. Detail: lane. */
    FLT_PITOT_HEAT = 206,         /**< Pitot heater current low. Detail: lane. */
    FLT_TAT_HEAT = 207,           /**< Air temperature probe heater current low. Detail: lane. */
    FLT_TAT_RANGE = 208,          /**< Air temperature probe reading out of range. Detail: lane. */
    /** Air temperature probe disagrees with the others. Detail: lane. */
    FLT_TAT_MISCOMPARE = 209,
    FLT_MAG_RANGE = 210,          /**< Magnetometer field strength out of range. Detail: lane. */
    /** Magnetometer output frozen while the others change. Detail: lane. */
    FLT_MAG_STUCK = 211,
    /** A conditioning filter produced a non-finite output and was reset. Detail: lane. */
    FLT_COND_FILTER = 212,
    /** Rotor speed invalid: rotor notch filters not scheduled. Detail: lane. */
    FLT_NOTCH_SCHED = 213,
    FLT_INCEPT_SPIKE = 214,       /**< Inceptor spikes above the allowed rate. Detail: lane. */
    FLT_BTN_STUCK = 215,          /**< A push button reported pressed continuously. Detail: 0. */
    /** Airspeed disagrees with GNSS ground speed and estimated wind. Detail: 0. */
    FLT_AIRSPEED_UNREL = 216,
    FLT_BARO_ALT_UNREL = 217,     /**< Pressure altitude disagrees with GNSS altitude. Detail: 0. */
    /** Pressure vertical speed disagrees with GNSS vertical speed. Detail: 0. */
    FLT_BARO_VS_UNREL = 218,
    /** Magnetic heading disagrees with the AHRS heading. Detail: 0. */
    FLT_HDG_DISAGREE = 219,
    /** GNSS rejected by the navigation innovation gate. Detail: 0. */
    FLT_NAV_GNSS_REJECT = 220,
    FLT_NAV_RESET = 221,          /**< Navigation filter diverged and was reset. Detail: 0. */
    /** AZOS frame deadline missed in real time. Detail: error class. */
    FLT_OS_DEADLINE = 230,
    /* Cross-channel data link messages (fcs_ccdl.c); detail: channel * 16 + sending lane */
    FLT_CCDL_LENGTH = 300,        /**< CCDL message of the wrong length for its channel. */
    FLT_CCDL_CRC = 301,           /**< CCDL message CRC-32 wrong. */
    FLT_CCDL_VERSION = 302,       /**< CCDL message layout version unknown. */
    FLT_CCDL_TYPE = 303,          /**< CCDL message type not that of its channel. */
    FLT_CCDL_LANE = 304,          /**< CCDL message lane field not the sending lane. */
    /** Lanes' FMS state (active route, leg, phase) disagree. Detail: lane bits. */
    FLT_FMS_DISAGREE = 305,
    /* The obstacle list uploaded with the route, the path planned round the obstacles and the
       obstacle proximity monitor (docs/design/obstacle-avoidance.md section 8). */
    FLT_FMS_OBST_CRC = 310,       /**< Obstacle list refused by the FMS: CRC mismatch. */
    /**
     * Obstacle list refused by the FMS: count, shape, position, size, heading or height. Detail:
     * obstacle.
     */
    FLT_FMS_OBST_VALUE = 311,
    FLT_FMS_OBST_MISMATCH = 312,  /**< Lanes disagree on the obstacle list. Detail: lane bits. */
    FLT_FMS_OBST_MISSING = 313,   /**< No agreed obstacle list for the loaded route. */
    /**
     * No path: a waypoint or the landing column is inside an obstacle's margin. Detail: waypoint.
     */
    FLT_FMS_PLAN_GOAL = 314,
    FLT_FMS_NO_PATH = 315,        /**< No path round or over the obstacles. Detail: waypoint. */
    /** Aircraft closer to an obstacle than the proximity limit. Detail: obstacle. */
    FLT_FMS_PROXIMITY = 316,
    FLT_FMS_GA_BLOCKED = 317,     /**< Go-around blocked by an obstacle: hover. Detail: obstacle. */
    /* Flight safety: law selection, tail rotor, coordinated flight (codes 240-259) */
    /**
     * Forward-flight mode selected on ground speed less the last wind: no usable airspeed. Detail:
     * 0.
     */
    FLT_LAW_GND_SPEED = 240,
    /**
     * Tail rotor drive failure: gearbox speed below the rotor speed and the yaw not answering, in
     * two lanes. Detail: 0.
     */
    FLT_TR_DRIVE_FAIL = 241,
    /** Tail gearbox output speed below the rotor speed. Detail: 0. */
    FLT_TR_SPEED_LOW = 242,
    /**
     * Engines commanded to idle by the flight computers: automatic autorotative landing. Detail: 0.
     */
    FLT_TR_AUTOROT = 243,
    /** Hover modes not available: tail rotor drive failed in flight. Detail: 0. */
    FLT_TR_NO_HOVER = 244,
    /**
     * Tail gearbox speed low for 3 s without a yaw disturbance: speed sensing suspected. Detail: 0.
     */
    FLT_TR_SPD_UNCONFIRMED = 245,
    /* Long-range missions: terrain and fuel (codes 260-279) */
    /** Route upload: a leg below its minimum safe altitude. Detail: waypoint. */
    FLT_FMS_ROUTE_TERRAIN = 260,
    /** Below the minimum safe altitude of the active leg. Detail: waypoint. */
    FLT_FMS_BELOW_MSA = 261,
    /** Fuel predicted at the destination below the final reserve. Detail: none. */
    FLT_FMS_FUEL_DEST = 262,
    /* Electrical power system (fcs_elec.c); detail: the generator, bus or bus tie, 0 otherwise */
    /** Electrical power monitor data missing or invalid for 1 s. Detail: 0. */
    FLT_ELEC_DATA = 340,
    /** Generator off line with its engine running for 1 s. Detail: generator (0, 1). */
    FLT_ELEC_GEN_OFF = 341,
    /** Bus voltage below 16 V for 0.5 s. Detail: bus (0 DC BUS 1, 1 DC BUS 2, 2 ESS BUS). */
    FLT_ELEC_BUS_OFF = 342,
    /**
     * No generator on line and the battery discharging, in flight or with an engine running, for 1
     * s. Detail: 0.
     */
    FLT_ELEC_BATT_ONLY = 343,
    /** On battery only with less than 5 min of endurance for 1 s. Detail: 0. */
    FLT_ELEC_BATT_LOW = 344,
    /** Battery not connected to the battery bus for 1 s. Detail: 0. */
    FLT_ELEC_BATT_OFF = 345,
    /** Battery discharging with a generator or external power on line for 10 s. Detail: 0. */
    FLT_ELEC_BATT_DISCH = 346,
    FLT_ELEC_TIE_OPEN = 347,      /**< Bus tie open for 1 s. Detail: bus tie (0, 1). */
    /* Lane power supply (fcs_power.c); detail: the lane, or the length of the interrupt in
       frames */
    /**
     * Lane supply interrupted and back within the hold-up time: ridden through. Detail: length of
     * the interrupt, frames of 6.25 ms (saturated at 255).
     */
    FLT_PWR_INTERRUPT = 350,
    /**
     * Lane supply lost for 150 ms: the lane disengaged and announced its power-down. Detail: lane.
     */
    FLT_PWR_SHUTDOWN = 351,
    /** Another lane announced its power-down and has not rejoined. Detail: lane. */
    FLT_PWR_LANE_AWAY = 352,
    /** A lane re-engaged by itself after a power loss. Detail: lane. */
    FLT_PWR_REJOIN = 353,
    /**
     * A lane lost its power PWR_REJOIN_MAX times: its next power-down is a lane failure. Detail:
     * lane.
     */
    FLT_PWR_REJOIN_LIMIT = 354,
    /* Backup control unit as the lanes see it (fcs_health.c); detail: the lane that reports */
    /**
     * The backup control unit flies the aircraft: an MCE channel of the lane is in backup mode.
     * Detail: lane.
     */
    FLT_BACKUP_ACTIVE = 360,
    /**
     * The backup control unit is not heard by the MCE channels of the lane for 1 s. Detail: lane.
     */
    FLT_BACKUP_UNAVAIL = 361,
    /* Lane monitors as the lanes see them, through the status of the MCE channels
       (fcs_health.c); detail: the lane whose monitor it is */
    /**
     * A lane monitor has tripped: the lane's command stayed outside its band and the lane is cut
     * off. Detail: lane whose monitor tripped.
     */
    FLT_MON_TRIP = 370,
    /**
     * A lane monitor is not able to check for 1 s: the lane has no protection against a common
     * wrong command. Detail: lane whose monitor it is.
     */
    FLT_MON_FAIL = 371,
    /* The lane's engage relay, read back through the engage discrete its MCE channels see
       (fcs_health.c) */
    /**
     * The engage relay of this lane reads other than the lane commands it: failed open, welded, or
     * opened by a cause the lane does not know. Detail: lane.
     */
    FLT_ENGAGE_RB = 372,
    /* Sensed obstacles: the vision computer's reports in the lanes (fcs_vis.c, fcs_health.c) */
    /**
     * No valid sensed-obstacle report agreed by the lanes for 1 s, once one has been seen or 10 s
     * after the unit's first report: the vision computer, its cameras or its links have failed, or
     * it cannot see. Detail: status bits of the last report voted (HAL_VIS_ST_*).
     */
    FLT_VIS_FAIL = 280,
    /**
     * This lane's link from the vision computer has carried no accepted report for 0.5 s, once one
     * has been heard. Detail: none.
     */
    FLT_VIS_LINK = 281,
    /**
     * A report on this lane's link from the vision computer was refused (held 2 s). Detail: reason:
     * 1-10 the report check (vis_icd_result_t), 11 counter not advancing, 12 pictures too old in a
     * report that says valid, 13 not given by the HAL.
     */
    FLT_VIS_REPORT = 282,
    /**
     * The lanes have offered different sensed-obstacle reports with the same counter, or kept
     * different sensed obstacles, for 1 s. Detail: disagreeing lanes, bit per lane.
     */
    FLT_VIS_VOTE = 283,
    /**
     * A sensed obstacle was refused as implausible: too far from the aircraft, too small or too
     * large, or its top too far from the ground (held 2 s). Detail: its identity.
     */
    FLT_VIS_IMPLAUSIBLE = 284,
    /**
     * A sensed obstacle is ahead within 15 s on the ground track, or the FMS is avoiding one (and
     * for 3 s after). Detail: kept sensed obstacle.
     */
    FLT_VIS_AHEAD = 285,
    /**
     * A sensed obstacle kept by the lanes did not fit in the obstacle map: the FMS holds a hover.
     * Detail: sensed obstacles left out.
     */
    FLT_VIS_FULL = 286,
    /* The go-around flown as a checked racetrack (fcs_fms_path.c fcs_fms_ga_plan); detail: the
       obstacle of the FMS map or the way flown */
    /**
     * No go-around racetrack is clear of the obstacles or the terrain: the FMS climbs straight
     * ahead to a safe altitude and hovers there. Detail: first obstacle in the way of a racetrack
     * (255: the terrain).
     */
    FLT_FMS_GA_STRAIGHT = 380,
    /**
     * The first go-around racetrack (to the right, the re-entry fix 3 km out) is not clear: another
     * is flown. Detail: way flown (2 left, 3 right with the nearer fix, 4 left with the nearer
     * fix).
     */
    FLT_FMS_GA_OTHER = 381,
    /**
     * Go-around flown without a terrain check: the route declares no go-around terrain minimum
     * (manual route, or terrain check off). Detail: none.
     */
    FLT_FMS_GA_NO_TERRAIN = 382,
    /**
     * Height above ground declared invalid: no radar altimeter tracks and the height without the
     * radar does not confirm them out of range. Detail: 1: no height without the radar (no flight
     * plan, no ground learned); 2: the height without the radar below FNP_RA_OOR_MIN
     * (HGT_WHY_NOREF, HGT_WHY_LOW).
     */
    FLT_HGT_INVALID = 385,
    /**
     * Radar altimeter without a track where the height without the radar is within its range
     * (logged for maintenance; the crew sees HEIGHT INVALID). Detail: lane whose radar altimeter
     * sends no computed data.
     */
    FLT_RA_NO_TRACK = 386,
    /* The engine control units as the lanes see them, from the engine bus and the engine
       interface unit (fcs_engine.c, fcs_health.c) */
    /**
     * A fuel metering unit is on its hydromechanical reversion governor: no channel of the engine
     * control unit drives it. Detail: engine (0 ENG 1, 1 ENG 2).
     */
    FLT_ECU_FUEL_REV = 400,
    /**
     * The pre-flight test of a fuel metering unit's reversion failed. Detail: engine (0 ENG 1, 1
     * ENG 2).
     */
    FLT_ECU_REV_FAIL = 401,
    /**
     * A channel of an engine control unit is not healthy or not heard: the unit has no standby.
     * Detail: engine (0 ENG 1, 1 ENG 2).
     */
    FLT_ECU_CHANNEL = 402,
    /**
     * An engine control unit hears no lane and governs alone, while this lane hears it. Detail:
     * engine (0 ENG 1, 1 ENG 2).
     */
    FLT_ECU_NO_LANE = 403,
    /**
     * FLY selected on the ground and the reversion of the fuel metering unit has not been tested
     * since the unit's power-up. Detail: engine (0 ENG 1, 1 ENG 2).
     */
    FLT_ECU_REV_UNTESTED = 404,
    /**
     * No valid sensed-obstacle report with the lidar agreed by the lanes for 1 s, once one has been
     * seen or 10 s after the unit's first report: the obstacle lidar is lost, failed, switched off
     * or sees too short in the weather. Detail: status bits of the last report voted
     * (HAL_VIS_ST_*).
     */
    FLT_VIS_LIDAR = 390,
    /**
     * The vision computer started again: after no accepted report for 0.5 s this lane's link
     * carried 3 good reports in a row with message counters rising by 1 behind the last one
     * accepted, and the lane took up the new sequence (held 2 s). Detail: new sequences taken up
     * since the lane started (at most 255).
     */
    FLT_VIS_RESTART = 392,
    /**
     * No report of the vision computer agreed by the lanes for 1 s, once a frame of it has come:
     * the unit is silent or every report is refused (layout version, CRC, length); held as VISION
     * FAIL is. Detail: reason of the last refusal on this lane's link while one is held (as
     * FLT_VIS_REPORT), 0 when the link is silent.
     */
    FLT_VIS_NO_REPORT = 391,
    /* Lane votes: a command message or a control-law input that is not a number, and a lane's
       single ballot (fcs_p0_io.c, fcs_control.c, fcs_health.c; review R1-007 and R1-010) */
    /**
     * A lane's command message held a servo command, integrator or guidance state that is not a
     * number; that lane was left out of the votes in the same frame. Detail: lane whose message it
     * was.
     */
    FLT_LANE_CMD_NAN = 420,
    /**
     * This lane votes another lane failed, for its command or for its link: one ballot, which votes
     * nobody out by itself. Detail: lane voted failed.
     */
    FLT_LANE_BALLOT = 421,
    /**
     * An input of this lane's control law was not a number; the law was given the value of the
     * frame before in its place. Detail: 1 + the input (fcs_claw_input_t: 0 pitch, 1 roll, 2 to 4
     * rates p q r, 5 vertical speed, 6 rotor speed, 7 to 12 guidance commands, 13 to 16 inceptors,
     * 17 collective limit, 18 collective bias, 19 rigging).
     */
    FLT_CLAW_INPUT_NAN = 422
} fcs_fault_t;

/**
 * A code of fcs_fault_t as it is stored (fault log entries, NVM fault records): 16 bits, so codes
 * up to 24575 (code_type in faults/fcs.ini).
 */
typedef azos_u16 fcs_fault_code_t;

/**
 * The codes above as X(name, code, severity, text), for tables of names and severities (severity on
 * the AZOS scale of azos_faults.h).
 *
 * @llr LLR-FCS-CAT-001 fcs_fault_t and FCS_FAULTS shall define every fault of faults/fcs.ini with
 *      the code written there, and FCS_FAULTS shall list them in its order with their severity and
 *      text. FCS_FAULTS_MAINT shall list the same faults in the same order with their maintenance
 *      message.
 * @trace HLR-AZOS-061
 */
#define FCS_FAULTS(X)                                                                              \
    X(FLT_PBIT_CPU, 1u, AZOS_SEV_CAUTION, "PBIT: processor test failed")                           \
    X(FLT_PBIT_RAM, 2u, AZOS_SEV_CAUTION, "PBIT: RAM test failed")                                 \
    X(FLT_PBIT_ROM, 3u, AZOS_SEV_CAUTION, "PBIT: program CRC wrong")                               \
    X(FLT_PBIT_NVM, 4u, AZOS_SEV_CAUTION, "PBIT: NVM test failed")                                 \
    X(FLT_PBIT_WDG, 5u, AZOS_SEV_CAUTION, "PBIT: watchdog test failed")                            \
    X(FLT_PBIT_CONFIG, 6u, AZOS_SEV_CAUTION, "PBIT: AZOS configuration CRC wrong")                 \
    X(FLT_PBIT_IO, 7u, AZOS_SEV_CAUTION, "PBIT: input/output wrap-around test failed")             \
    X(FLT_PBIT_CCDL, 8u, AZOS_SEV_CAUTION,                                                         \
      "PBIT: a CCDL partner did not answer within 3 s (recorded, not a failure)")                  \
    X(FLT_PBIT_SENSORS, 9u, AZOS_SEV_CAUTION,                                                      \
      "PBIT: one of this lane's own IMU, AHRS, inceptor, rotor-speed or servo-position sensors "   \
      "was not valid within 3 s")                                                                  \
    X(FLT_FAULT_CLEARED, 10u, AZOS_SEV_INFO,                                                       \
      "A fault written to the fault log since power-up is no longer detected")                     \
    X(FLT_SENSOR, 20u, AZOS_SEV_ADVISORY, "Sensor")                                                \
    X(FLT_INPUT, 21u, AZOS_SEV_CAUTION, "Input")                                                   \
    X(FLT_CCDL_LINK, 30u, AZOS_SEV_CAUTION, "CCDL link")                                           \
    X(FLT_LANE_VOTED_OUT, 31u, AZOS_SEV_CAUTION, "Lane voted out")                                 \
    X(FLT_LANE_WRAP, 32u, AZOS_SEV_CAUTION, "Output wrap")                                         \
    X(FLT_LANE_MISCOMPARE, 33u, AZOS_SEV_CAUTION,                                                  \
      "This lane's command miscompared with the vote")                                             \
    X(FLT_OS_BUDGET, 40u, AZOS_SEV_CAUTION, "OS budget")                                           \
    X(FLT_OS_OVERRUN, 41u, AZOS_SEV_CAUTION, "AZOS frame overrun")                                 \
    X(FLT_OS_SEQUENCE, 42u, AZOS_SEV_CAUTION,                                                      \
      "AZOS sequence error (a critical process missed its release)")                               \
    X(FLT_OS_OTHER, 43u, AZOS_SEV_CAUTION,                                                         \
      "Other AZOS health-monitor error (detail: error class)")                                     \
    X(FLT_ACT_TRACK, 50u, AZOS_SEV_CAUTION, "Servo tracking")                                      \
    X(FLT_HYD_LOW, 55u, AZOS_SEV_CAUTION, "Hyd press low")                                         \
    X(FLT_POWER_LOW, 56u, AZOS_SEV_CAUTION, "Lane supply voltage below 22 V")                      \
    X(FLT_ENG_FAIL, 60u, AZOS_SEV_WARNING, "Engine fail")                                          \
    X(FLT_ENG_START_ABORT, 61u, AZOS_SEV_CAUTION, "Engine start aborted (detail: engine)")         \
    X(FLT_ENG_OVERTEMP, 62u, AZOS_SEV_CAUTION, "TOT above its limit (detail: engine)")             \
    X(FLT_ENG_OVERTORQUE, 63u, AZOS_SEV_CAUTION,                                                   \
      "Torque above its limit plus 2 % (detail: engine)")                                          \
    X(FLT_ENG_N1_HIGH, 64u, AZOS_SEV_CAUTION, "N1 above its limit (detail: engine)")               \
    X(FLT_ENG_FLAMEOUT, 65u, AZOS_SEV_WARNING, "Engine flameout")                                  \
    X(FLT_NR_LOW, 70u, AZOS_SEV_WARNING,                                                           \
      "Rotor speed below 97 % in flight (85 % with no engine delivering power)")                   \
    X(FLT_NR_HIGH, 71u, AZOS_SEV_WARNING, "Rotor speed above 106 %")                               \
    X(FLT_LAW_DEGRADED, 80u, AZOS_SEV_CAUTION, "Control law DEGRADED")                             \
    X(FLT_LAW_DIRECT, 81u, AZOS_SEV_WARNING, "Control law DIRECT")                                 \
    X(FLT_IBIT_FAIL, 90u, AZOS_SEV_ADVISORY, "IBIT fail")                                          \
    X(FLT_CUE_WRITE, 91u, AZOS_SEV_CAUTION, "Inceptor cue output rejected by the HAL")             \
    X(FLT_CUE_ENG_DATA, 92u, AZOS_SEV_CAUTION, "Collective soft stop without valid engine data")   \
    X(FLT_CUE_NAV_DATA, 93u, AZOS_SEV_CAUTION, "Envelope shaker without valid attitude")           \
    X(FLT_MCE_CMD_TIMEOUT, 100u, AZOS_SEV_CAUTION,                                                 \
      "MCE channel lost its commands (latched by the MCE)")                                        \
    X(FLT_MCE_CMD_INVALID, 101u, AZOS_SEV_CAUTION, "MCE channel received invalid commands")        \
    X(FLT_MCE_LVDT, 102u, AZOS_SEV_CAUTION, "MCE channel ram LVDT failed")                         \
    X(FLT_MCE_COIL_OPEN, 103u, AZOS_SEV_CAUTION, "Coil or winding open")                           \
    X(FLT_MCE_COIL_SHORT, 104u, AZOS_SEV_CAUTION, "Coil or winding shorted")                       \
    X(FLT_MCE_PWR_STAGE, 105u, AZOS_SEV_CAUTION, "Power stage failed (stuck on, over-current)")    \
    X(FLT_MCE_ISENSE, 106u, AZOS_SEV_CAUTION, "Current sensors disagree")                          \
    X(FLT_MCE_OVERTEMP, 107u, AZOS_SEV_CAUTION, "Coil or electronics over temperature")            \
    X(FLT_MCE_UNDERVOLT, 108u, AZOS_SEV_CAUTION, "Channel supply low")                             \
    X(FLT_MCE_HALT, 109u, AZOS_SEV_CAUTION,                                                        \
      "MCE processor halted (silent on the bus and the cross-channel link)")                       \
    X(FLT_MCE_BUS_LOSS, 110u, AZOS_SEV_CAUTION,                                                    \
      "Actuator bus to the MCE channel lost (channel alive on the link)")                          \
    X(FLT_MCE_STATUS_INVALID, 111u, AZOS_SEV_CAUTION, "MCE status words fail their check word")    \
    X(FLT_MCE_NO_STATUS, 112u, AZOS_SEV_CAUTION,                                                   \
      "No MCE status, cause unknown (no other lane's view)")                                       \
    X(FLT_MCE_PBIT, 113u, AZOS_SEV_CAUTION, "MCE self-test failed at power-up or reset")           \
    X(FLT_MCE_TEMP_WARN, 114u, AZOS_SEV_CAUTION, "Coil or electronics temperature high")           \
    X(FLT_ACT_RAM_JAM, 120u, AZOS_SEV_WARNING, "Ram jammed")                                       \
    X(FLT_ACT_SPOOL_JAM, 121u, AZOS_SEV_WARNING, "Main control valve primary slide jammed")        \
    X(FLT_ACT_BYPASS1, 122u, AZOS_SEV_CAUTION,                                                     \
      "Bypass valve of ram half 1 open with system 1 pressure")                                    \
    X(FLT_ACT_BYPASS2, 123u, AZOS_SEV_CAUTION,                                                     \
      "Bypass valve of ram half 2 open with system 2 pressure")                                    \
    X(FLT_ACT_FORCE_FIGHT, 124u, AZOS_SEV_CAUTION,                                                 \
      "Own channel fights the others: disengaged by the FCC")                                      \
    X(FLT_ACT_NO_CHANNEL, 125u, AZOS_SEV_WARNING,                                                  \
      "No engaged channel while the lanes are engaged")                                            \
    X(FLT_ACT_IBIT_CHANNEL, 126u, AZOS_SEV_CAUTION,                                                \
      "IBIT: an actuator does not follow one lane's channel alone")                                \
    X(FLT_FMS_ROUTE_CRC, 130u, AZOS_SEV_CAUTION, "Route upload: CRC mismatch")                     \
    X(FLT_FMS_ROUTE_COUNT, 131u, AZOS_SEV_CAUTION, "Route upload: waypoint count")                 \
    X(FLT_FMS_ROUTE_VALUE, 132u, AZOS_SEV_CAUTION, "Route upload: value out of range")             \
    X(FLT_FMS_ROUTE_TYPE, 133u, AZOS_SEV_CAUTION, "Route upload: unknown waypoint type")           \
    X(FLT_FMS_ROUTE_LAND, 134u, AZOS_SEV_CAUTION,                                                  \
      "Route upload: landing point missing or not last")                                           \
    X(FLT_FMS_ROUTE_LEG, 135u, AZOS_SEV_CAUTION, "Route upload: leg too short")                    \
    X(FLT_FMS_ROUTE_FINAL, 136u, AZOS_SEV_CAUTION, "Route upload: final leg too short")            \
    X(FLT_FMS_ROUTE_MISMATCH, 137u, AZOS_SEV_CAUTION, "Lanes disagree on the route")               \
    X(FLT_FMS_SEQUENCE, 138u, AZOS_SEV_CAUTION, "Leg sequencing error")                            \
    X(FLT_FMS_UNSTABLE, 139u, AZOS_SEV_CAUTION, "Unstable approach, go-around")                    \
    X(FLT_FMS_GA_LIMIT, 140u, AZOS_SEV_CAUTION, "Go-around limit reached")                         \
    X(FLT_FMS_BANK_LIMIT, 141u, AZOS_SEV_CAUTION, "Bank command at its limit")                     \
    X(FLT_FMS_PATH_LIMIT, 142u, AZOS_SEV_CAUTION, "Vertical path not held")                        \
    X(FLT_FMS_NAV_LOST, 143u, AZOS_SEV_CAUTION, "Navigation invalid in a mission")                 \
    X(FLT_FMS_NAV_RANGE, 144u, AZOS_SEV_CAUTION, "Navigation data not finite")                     \
    X(FLT_FMS_ELEV, 145u, AZOS_SEV_CAUTION,                                                        \
      "Radar ground elevation differs from the flight-plan aerodrome elevation")                   \
    X(FLT_ENG_OIL_PRESS, 150u, AZOS_SEV_WARNING, "Engine oil pressure low while running")          \
    X(FLT_ENG_OIL_TEMP, 151u, AZOS_SEV_CAUTION, "Engine oil temperature high")                     \
    X(FLT_ENG_CHIP, 152u, AZOS_SEV_CAUTION, "Engine chip detector bridged")                        \
    X(FLT_ENG_N2_HIGH, 153u, AZOS_SEV_WARNING, "N2 above the overspeed alert limit")               \
    X(FLT_ENG_OSP_TRIP, 154u, AZOS_SEV_WARNING, "N2 overspeed trip: the engine was shut down")     \
    X(FLT_ENG_FREEWHEEL, 155u, AZOS_SEV_CAUTION,                                                   \
      "N2 above the rotor speed while running: freewheel slipping")                                \
    X(FLT_FUEL_PRESS, 156u, AZOS_SEV_CAUTION, "Engine-inlet fuel pressure low while running")      \
    X(FLT_FUEL_FILTER, 157u, AZOS_SEV_CAUTION, "Fuel filter impending bypass")                     \
    X(FLT_FUEL_PUMP, 158u, AZOS_SEV_CAUTION,                                                       \
      "Supply-tank boost pump of this side not delivering")                                        \
    X(FLT_FUEL_XFER, 159u, AZOS_SEV_CAUTION,                                                       \
      "Transfer pump of this side not delivering with fuel in the main tank")                      \
    X(FLT_FUEL_LOW_LEVEL, 160u, AZOS_SEV_CAUTION,                                                  \
      "Supply-tank low-level switch of this side closed")                                          \
    X(FLT_ENG_MON_INVALID, 161u, AZOS_SEV_CAUTION, "Engine monitoring sensors reported invalid")   \
    X(FLT_ENG_MON_RANGE, 162u, AZOS_SEV_CAUTION, "Engine monitoring reading out of range")         \
    X(FLT_MGB_OIL_PRESS, 170u, AZOS_SEV_WARNING,                                                   \
      "Main gearbox oil pressure low with the rotor driven")                                       \
    X(FLT_MGB_OIL_TEMP, 171u, AZOS_SEV_WARNING, "Main gearbox oil temperature high")               \
    X(FLT_MGB_CHIP, 172u, AZOS_SEV_CAUTION, "Main gearbox chip detector bridged")                  \
    X(FLT_TGB_CHIP, 173u, AZOS_SEV_CAUTION, "Tail gearbox chip detector bridged")                  \
    X(FLT_TGB_OIL_TEMP, 174u, AZOS_SEV_CAUTION, "Tail gearbox oil temperature high")               \
    X(FLT_VIB_MR_1R, 175u, AZOS_SEV_CAUTION, "Main rotor once-per-revolution vibration high")      \
    X(FLT_VIB_MR_NR, 176u, AZOS_SEV_CAUTION, "Main rotor blade-passage vibration high")            \
    X(FLT_VIB_TR_SHAFT, 177u, AZOS_SEV_CAUTION, "Tail drive shaft vibration high")                 \
    X(FLT_FUEL_LOW_QTY, 178u, AZOS_SEV_CAUTION, "Fuel on board below the low-fuel quantity")       \
    X(FLT_FUEL_LEAK, 179u, AZOS_SEV_CAUTION,                                                       \
      "Fuel on board falling faster than the engines burn it")                                     \
    X(FLT_DT_SENS_INVALID, 180u, AZOS_SEV_CAUTION, "Transmission sensors reported invalid")        \
    X(FLT_DT_SENS_RANGE, 181u, AZOS_SEV_CAUTION, "Transmission reading out of range")              \
    X(FLT_FUEL_SENS_INVALID, 182u, AZOS_SEV_CAUTION, "Fuel system sensors reported invalid")       \
    X(FLT_FUEL_SENS_RANGE, 183u, AZOS_SEV_CAUTION, "Fuel quantity reading out of range")           \
    X(FLT_SENSOR_INVALID, 200u, AZOS_SEV_ADVISORY, "Sensor invalid indication persisted")          \
    X(FLT_IMU_STATUS, 201u, AZOS_SEV_CAUTION, "IMU status word reports a failure or saturation")   \
    X(FLT_IMU_TEMP, 202u, AZOS_SEV_CAUTION, "IMU temperature outside its operating range")         \
    X(FLT_IMU_STUCK, 203u, AZOS_SEV_CAUTION, "IMU output frozen while the other IMUs change")      \
    X(FLT_IMU_SELFTEST, 204u, AZOS_SEV_CAUTION, "IMU self-test failed")                            \
    X(FLT_PRESS_RANGE, 205u, AZOS_SEV_CAUTION, "Raw static or impact pressure out of range")       \
    X(FLT_PITOT_HEAT, 206u, AZOS_SEV_CAUTION, "Pitot heater current low")                          \
    X(FLT_TAT_HEAT, 207u, AZOS_SEV_CAUTION, "Air temperature probe heater current low")            \
    X(FLT_TAT_RANGE, 208u, AZOS_SEV_CAUTION, "Air temperature probe reading out of range")         \
    X(FLT_TAT_MISCOMPARE, 209u, AZOS_SEV_CAUTION,                                                  \
      "Air temperature probe disagrees with the others")                                           \
    X(FLT_MAG_RANGE, 210u, AZOS_SEV_CAUTION, "Magnetometer field strength out of range")           \
    X(FLT_MAG_STUCK, 211u, AZOS_SEV_CAUTION,                                                       \
      "Magnetometer output frozen while the others change")                                        \
    X(FLT_COND_FILTER, 212u, AZOS_SEV_CAUTION,                                                     \
      "A conditioning filter produced a non-finite output and was reset")                          \
    X(FLT_NOTCH_SCHED, 213u, AZOS_SEV_CAUTION,                                                     \
      "Rotor speed invalid: rotor notch filters not scheduled")                                    \
    X(FLT_INCEPT_SPIKE, 214u, AZOS_SEV_CAUTION, "Inceptor spikes above the allowed rate")          \
    X(FLT_BTN_STUCK, 215u, AZOS_SEV_CAUTION, "A push button reported pressed continuously")        \
    X(FLT_AIRSPEED_UNREL, 216u, AZOS_SEV_ADVISORY,                                                 \
      "Airspeed disagrees with GNSS ground speed and estimated wind")                              \
    X(FLT_BARO_ALT_UNREL, 217u, AZOS_SEV_ADVISORY,                                                 \
      "Pressure altitude disagrees with GNSS altitude")                                            \
    X(FLT_BARO_VS_UNREL, 218u, AZOS_SEV_ADVISORY,                                                  \
      "Pressure vertical speed disagrees with GNSS vertical speed")                                \
    X(FLT_HDG_DISAGREE, 219u, AZOS_SEV_CAUTION,                                                    \
      "Magnetic heading disagrees with the AHRS heading")                                          \
    X(FLT_NAV_GNSS_REJECT, 220u, AZOS_SEV_ADVISORY,                                                \
      "GNSS rejected by the navigation innovation gate")                                           \
    X(FLT_NAV_RESET, 221u, AZOS_SEV_CAUTION, "Navigation filter diverged and was reset")           \
    X(FLT_OS_DEADLINE, 230u, AZOS_SEV_CAUTION, "AZOS frame deadline missed in real time")          \
    X(FLT_CCDL_LENGTH, 300u, AZOS_SEV_CAUTION,                                                     \
      "CCDL message of the wrong length for its channel")                                          \
    X(FLT_CCDL_CRC, 301u, AZOS_SEV_CAUTION, "CCDL message CRC-32 wrong")                           \
    X(FLT_CCDL_VERSION, 302u, AZOS_SEV_CAUTION, "CCDL message layout version unknown")             \
    X(FLT_CCDL_TYPE, 303u, AZOS_SEV_CAUTION, "CCDL message type not that of its channel")          \
    X(FLT_CCDL_LANE, 304u, AZOS_SEV_CAUTION, "CCDL message lane field not the sending lane")       \
    X(FLT_FMS_DISAGREE, 305u, AZOS_SEV_CAUTION,                                                    \
      "Lanes' FMS state (active route, leg, phase) disagree")                                      \
    X(FLT_FMS_OBST_CRC, 310u, AZOS_SEV_CAUTION, "Obstacle list refused by the FMS: CRC mismatch")  \
    X(FLT_FMS_OBST_VALUE, 311u, AZOS_SEV_CAUTION,                                                  \
      "Obstacle list refused by the FMS: count, shape, position, size, heading or height")         \
    X(FLT_FMS_OBST_MISMATCH, 312u, AZOS_SEV_CAUTION, "Lanes disagree on the obstacle list")        \
    X(FLT_FMS_OBST_MISSING, 313u, AZOS_SEV_CAUTION,                                                \
      "No agreed obstacle list for the loaded route")                                              \
    X(FLT_FMS_PLAN_GOAL, 314u, AZOS_SEV_CAUTION,                                                   \
      "No path: a waypoint or the landing column is inside an obstacle's margin")                  \
    X(FLT_FMS_NO_PATH, 315u, AZOS_SEV_CAUTION, "No path round or over the obstacles")              \
    X(FLT_FMS_PROXIMITY, 316u, AZOS_SEV_CAUTION,                                                   \
      "Aircraft closer to an obstacle than the proximity limit")                                   \
    X(FLT_FMS_GA_BLOCKED, 317u, AZOS_SEV_CAUTION, "Go-around blocked by an obstacle: hover")       \
    X(FLT_LAW_GND_SPEED, 240u, AZOS_SEV_ADVISORY,                                                  \
      "Forward-flight mode selected on ground speed less the last wind: no usable airspeed")       \
    X(FLT_TR_DRIVE_FAIL, 241u, AZOS_SEV_WARNING,                                                   \
      "Tail rotor drive failure: gearbox speed below the rotor speed and the yaw not "             \
      "answering, in two lanes")                                                                   \
    X(FLT_TR_SPEED_LOW, 242u, AZOS_SEV_WARNING,                                                    \
      "Tail gearbox output speed below the rotor speed")                                           \
    X(FLT_TR_AUTOROT, 243u, AZOS_SEV_CAUTION,                                                      \
      "Engines commanded to idle by the flight computers: automatic autorotative landing")         \
    X(FLT_TR_NO_HOVER, 244u, AZOS_SEV_ADVISORY,                                                    \
      "Hover modes not available: tail rotor drive failed in flight")                              \
    X(FLT_TR_SPD_UNCONFIRMED, 245u, AZOS_SEV_ADVISORY,                                             \
      "Tail gearbox speed low for 3 s without a yaw disturbance: speed sensing suspected")         \
    X(FLT_FMS_ROUTE_TERRAIN, 260u, AZOS_SEV_CAUTION,                                               \
      "Route upload: a leg below its minimum safe altitude")                                       \
    X(FLT_FMS_BELOW_MSA, 261u, AZOS_SEV_CAUTION,                                                   \
      "Below the minimum safe altitude of the active leg")                                         \
    X(FLT_FMS_FUEL_DEST, 262u, AZOS_SEV_CAUTION,                                                   \
      "Fuel predicted at the destination below the final reserve")                                 \
    X(FLT_ELEC_DATA, 340u, AZOS_SEV_CAUTION,                                                       \
      "Electrical power monitor data missing or invalid for 1 s")                                  \
    X(FLT_ELEC_GEN_OFF, 341u, AZOS_SEV_CAUTION,                                                    \
      "Generator off line with its engine running for 1 s")                                        \
    X(FLT_ELEC_BUS_OFF, 342u, AZOS_SEV_CAUTION, "Bus voltage below 16 V for 0.5 s")                \
    X(FLT_ELEC_BATT_ONLY, 343u, AZOS_SEV_WARNING,                                                  \
      "No generator on line and the battery discharging, in flight or with an engine running, "    \
      "for 1 s")                                                                                   \
    X(FLT_ELEC_BATT_LOW, 344u, AZOS_SEV_WARNING,                                                   \
      "On battery only with less than 5 min of endurance for 1 s")                                 \
    X(FLT_ELEC_BATT_OFF, 345u, AZOS_SEV_CAUTION,                                                   \
      "Battery not connected to the battery bus for 1 s")                                          \
    X(FLT_ELEC_BATT_DISCH, 346u, AZOS_SEV_CAUTION,                                                 \
      "Battery discharging with a generator or external power on line for 10 s")                   \
    X(FLT_ELEC_TIE_OPEN, 347u, AZOS_SEV_ADVISORY, "Bus tie open for 1 s")                          \
    X(FLT_PWR_INTERRUPT, 350u, AZOS_SEV_CAUTION,                                                   \
      "Lane supply interrupted and back within the hold-up time: ridden through")                  \
    X(FLT_PWR_SHUTDOWN, 351u, AZOS_SEV_CAUTION,                                                    \
      "Lane supply lost for 150 ms: the lane disengaged and announced its power-down")             \
    X(FLT_PWR_LANE_AWAY, 352u, AZOS_SEV_CAUTION,                                                   \
      "Another lane announced its power-down and has not rejoined")                                \
    X(FLT_PWR_REJOIN, 353u, AZOS_SEV_CAUTION, "A lane re-engaged by itself after a power loss")    \
    X(FLT_PWR_REJOIN_LIMIT, 354u, AZOS_SEV_CAUTION,                                                \
      "A lane lost its power PWR_REJOIN_MAX times: its next power-down is a lane failure")         \
    X(FLT_BACKUP_ACTIVE, 360u, AZOS_SEV_WARNING,                                                   \
      "The backup control unit flies the aircraft: an MCE channel of the lane is in backup "       \
      "mode")                                                                                      \
    X(FLT_BACKUP_UNAVAIL, 361u, AZOS_SEV_CAUTION,                                                  \
      "The backup control unit is not heard by the MCE channels of the lane for 1 s")              \
    X(FLT_MON_TRIP, 370u, AZOS_SEV_CAUTION,                                                        \
      "A lane monitor has tripped: the lane's command stayed outside its band and the lane is "    \
      "cut off")                                                                                   \
    X(FLT_MON_FAIL, 371u, AZOS_SEV_CAUTION,                                                        \
      "A lane monitor is not able to check for 1 s: the lane has no protection against a "         \
      "common wrong command")                                                                      \
    X(FLT_ENGAGE_RB, 372u, AZOS_SEV_ADVISORY,                                                      \
      "The engage relay of this lane reads other than the lane commands it: failed open, "         \
      "welded, or opened by a cause the lane does not know")                                       \
    X(FLT_VIS_FAIL, 280u, AZOS_SEV_CAUTION,                                                        \
      "No valid sensed-obstacle report agreed by the lanes for 1 s, once one has been seen or "    \
      "10 s after the unit's first report: the vision computer, its cameras or its links have "    \
      "failed, or it cannot see")                                                                  \
    X(FLT_VIS_LINK, 281u, AZOS_SEV_ADVISORY,                                                       \
      "This lane's link from the vision computer has carried no accepted report for 0.5 s, "       \
      "once one has been heard")                                                                   \
    X(FLT_VIS_REPORT, 282u, AZOS_SEV_ADVISORY,                                                     \
      "A report on this lane's link from the vision computer was refused (held 2 s)")              \
    X(FLT_VIS_VOTE, 283u, AZOS_SEV_ADVISORY,                                                       \
      "The lanes have offered different sensed-obstacle reports with the same counter, or kept "   \
      "different sensed obstacles, for 1 s")                                                       \
    X(FLT_VIS_IMPLAUSIBLE, 284u, AZOS_SEV_ADVISORY,                                                \
      "A sensed obstacle was refused as implausible: too far from the aircraft, too small or "     \
      "too large, or its top too far from the ground (held 2 s)")                                  \
    X(FLT_VIS_AHEAD, 285u, AZOS_SEV_CAUTION,                                                       \
      "A sensed obstacle is ahead within 15 s on the ground track, or the FMS is avoiding one "    \
      "(and for 3 s after)")                                                                       \
    X(FLT_VIS_FULL, 286u, AZOS_SEV_CAUTION,                                                        \
      "A sensed obstacle kept by the lanes did not fit in the obstacle map: the FMS holds a "      \
      "hover")                                                                                     \
    X(FLT_FMS_GA_STRAIGHT, 380u, AZOS_SEV_CAUTION,                                                 \
      "No go-around racetrack is clear of the obstacles or the terrain: the FMS climbs "           \
      "straight ahead to a safe altitude and hovers there")                                        \
    X(FLT_FMS_GA_OTHER, 381u, AZOS_SEV_ADVISORY,                                                   \
      "The first go-around racetrack (to the right, the re-entry fix 3 km out) is not clear: "     \
      "another is flown")                                                                          \
    X(FLT_FMS_GA_NO_TERRAIN, 382u, AZOS_SEV_ADVISORY,                                              \
      "Go-around flown without a terrain check: the route declares no go-around terrain "          \
      "minimum (manual route, or terrain check off)")                                              \
    X(FLT_HGT_INVALID, 385u, AZOS_SEV_CAUTION,                                                     \
      "Height above ground declared invalid: no radar altimeter tracks and the height without "    \
      "the radar does not confirm them out of range")                                              \
    X(FLT_RA_NO_TRACK, 386u, AZOS_SEV_ADVISORY,                                                    \
      "Radar altimeter without a track where the height without the radar is within its range "    \
      "(logged for maintenance; the crew sees HEIGHT INVALID)")                                    \
    X(FLT_ECU_FUEL_REV, 400u, AZOS_SEV_CAUTION,                                                    \
      "A fuel metering unit is on its hydromechanical reversion governor: no channel of the "      \
      "engine control unit drives it")                                                             \
    X(FLT_ECU_REV_FAIL, 401u, AZOS_SEV_CAUTION,                                                    \
      "The pre-flight test of a fuel metering unit's reversion failed")                            \
    X(FLT_ECU_CHANNEL, 402u, AZOS_SEV_CAUTION,                                                     \
      "A channel of an engine control unit is not healthy or not heard: the unit has no "          \
      "standby")                                                                                   \
    X(FLT_ECU_NO_LANE, 403u, AZOS_SEV_CAUTION,                                                     \
      "An engine control unit hears no lane and governs alone, while this lane hears it")          \
    X(FLT_ECU_REV_UNTESTED, 404u, AZOS_SEV_ADVISORY,                                               \
      "FLY selected on the ground and the reversion of the fuel metering unit has not been "       \
      "tested since the unit's power-up")                                                          \
    X(FLT_VIS_LIDAR, 390u, AZOS_SEV_CAUTION,                                                       \
      "No valid sensed-obstacle report with the lidar agreed by the lanes for 1 s, once one "      \
      "has been seen or 10 s after the unit's first report: the obstacle lidar is lost, "          \
      "failed, switched off or sees too short in the weather")                                     \
    X(FLT_VIS_RESTART, 392u, AZOS_SEV_ADVISORY,                                                    \
      "The vision computer started again: after no accepted report for 0.5 s this lane's link "    \
      "carried 3 good reports in a row with message counters rising by 1 behind the last one "     \
      "accepted, and the lane took up the new sequence (held 2 s)")                                \
    X(FLT_VIS_NO_REPORT, 391u, AZOS_SEV_ADVISORY,                                                  \
      "No report of the vision computer agreed by the lanes for 1 s, once a frame of it has "      \
      "come: the unit is silent or every report is refused (layout version, CRC, length); held "   \
      "as VISION FAIL is")                                                                         \
    X(FLT_LANE_CMD_NAN, 420u, AZOS_SEV_CAUTION,                                                    \
      "A lane's command message held a servo command, integrator or guidance state that is not "   \
      "a number; that lane was left out of the votes in the same frame")                           \
    X(FLT_LANE_BALLOT, 421u, AZOS_SEV_ADVISORY,                                                    \
      "This lane votes another lane failed, for its command or for its link: one ballot, which "   \
      "votes nobody out by itself")                                                                \
    X(FLT_CLAW_INPUT_NAN, 422u, AZOS_SEV_CAUTION,                                                  \
      "An input of this lane's control law was not a number; the law was given the value of "      \
      "the frame before in its place")

/**
 * The codes above as X(name, code, maintenance message): the name the maintenance port, the
 * maintenance page and the bus monitor show (maint in faults/fcs.ini).
 */
#define FCS_FAULTS_MAINT(X)                                                                        \
    X(FLT_PBIT_CPU, 1u, "PBIT CPU")                                                                \
    X(FLT_PBIT_RAM, 2u, "PBIT RAM")                                                                \
    X(FLT_PBIT_ROM, 3u, "PBIT ROM CRC")                                                            \
    X(FLT_PBIT_NVM, 4u, "PBIT NVM")                                                                \
    X(FLT_PBIT_WDG, 5u, "PBIT WATCHDOG")                                                           \
    X(FLT_PBIT_CONFIG, 6u, "PBIT CONFIG CRC")                                                      \
    X(FLT_PBIT_IO, 7u, "PBIT IO WRAP")                                                             \
    X(FLT_PBIT_CCDL, 8u, "PBIT CCDL")                                                              \
    X(FLT_PBIT_SENSORS, 9u, "PBIT SENSORS")                                                        \
    X(FLT_FAULT_CLEARED, 10u, "FAULT CLEARED")                                                     \
    X(FLT_SENSOR, 20u, "SENSOR")                                                                   \
    X(FLT_INPUT, 21u, "INPUT")                                                                     \
    X(FLT_CCDL_LINK, 30u, "CCDL LINK")                                                             \
    X(FLT_LANE_VOTED_OUT, 31u, "LANE VOTED OUT")                                                   \
    X(FLT_LANE_WRAP, 32u, "OUTPUT WRAP")                                                           \
    X(FLT_LANE_MISCOMPARE, 33u, "LANE MISCOMPARE")                                                 \
    X(FLT_OS_BUDGET, 40u, "OS BUDGET")                                                             \
    X(FLT_OS_OVERRUN, 41u, "OS FRAME OVERRUN")                                                     \
    X(FLT_OS_SEQUENCE, 42u, "OS SEQUENCE")                                                         \
    X(FLT_OS_OTHER, 43u, "OS ERROR")                                                               \
    X(FLT_ACT_TRACK, 50u, "SERVO TRACKING")                                                        \
    X(FLT_HYD_LOW, 55u, "HYD PRESS LOW")                                                           \
    X(FLT_POWER_LOW, 56u, "POWER LOW")                                                             \
    X(FLT_ENG_FAIL, 60u, "ENGINE FAIL")                                                            \
    X(FLT_ENG_START_ABORT, 61u, "START ABORT")                                                     \
    X(FLT_ENG_OVERTEMP, 62u, "ENGINE TOT")                                                         \
    X(FLT_ENG_OVERTORQUE, 63u, "ENGINE TORQUE")                                                    \
    X(FLT_ENG_N1_HIGH, 64u, "ENGINE N1")                                                           \
    X(FLT_ENG_FLAMEOUT, 65u, "ENGINE FLAMEOUT")                                                    \
    X(FLT_NR_LOW, 70u, "ROTOR LOW")                                                                \
    X(FLT_NR_HIGH, 71u, "ROTOR HIGH")                                                              \
    X(FLT_LAW_DEGRADED, 80u, "LAW DEGRADED")                                                       \
    X(FLT_LAW_DIRECT, 81u, "LAW DIRECT")                                                           \
    X(FLT_IBIT_FAIL, 90u, "IBIT FAIL")                                                             \
    X(FLT_CUE_WRITE, 91u, "INCEPTOR CUE OUTPUT")                                                   \
    X(FLT_CUE_ENG_DATA, 92u, "CUE ENGINE DATA")                                                    \
    X(FLT_CUE_NAV_DATA, 93u, "CUE NAV DATA")                                                       \
    X(FLT_MCE_CMD_TIMEOUT, 100u, "MCE CMD TIMEOUT")                                                \
    X(FLT_MCE_CMD_INVALID, 101u, "MCE CMD INVALID")                                                \
    X(FLT_MCE_LVDT, 102u, "MCE LVDT")                                                              \
    X(FLT_MCE_COIL_OPEN, 103u, "MCE COIL OPEN")                                                    \
    X(FLT_MCE_COIL_SHORT, 104u, "MCE COIL SHORT")                                                  \
    X(FLT_MCE_PWR_STAGE, 105u, "MCE POWER STAGE")                                                  \
    X(FLT_MCE_ISENSE, 106u, "MCE CURRENT SENSOR")                                                  \
    X(FLT_MCE_OVERTEMP, 107u, "MCE OVERTEMP")                                                      \
    X(FLT_MCE_UNDERVOLT, 108u, "MCE UNDERVOLT")                                                    \
    X(FLT_MCE_HALT, 109u, "MCE HALT")                                                              \
    X(FLT_MCE_BUS_LOSS, 110u, "MCE BUS LOSS")                                                      \
    X(FLT_MCE_STATUS_INVALID, 111u, "MCE STATUS INVALID")                                          \
    X(FLT_MCE_NO_STATUS, 112u, "MCE NO STATUS")                                                    \
    X(FLT_MCE_PBIT, 113u, "MCE SELF-TEST")                                                         \
    X(FLT_MCE_TEMP_WARN, 114u, "MCE TEMP HIGH")                                                    \
    X(FLT_ACT_RAM_JAM, 120u, "ACT RAM JAM")                                                        \
    X(FLT_ACT_SPOOL_JAM, 121u, "ACT SPOOL JAM")                                                    \
    X(FLT_ACT_BYPASS1, 122u, "ACT BYPASS 1 OPEN")                                                  \
    X(FLT_ACT_BYPASS2, 123u, "ACT BYPASS 2 OPEN")                                                  \
    X(FLT_ACT_FORCE_FIGHT, 124u, "ACT FORCE FIGHT")                                                \
    X(FLT_ACT_NO_CHANNEL, 125u, "ACT NO CHANNEL")                                                  \
    X(FLT_ACT_IBIT_CHANNEL, 126u, "ACT IBIT CHANNEL")                                              \
    X(FLT_FMS_ROUTE_CRC, 130u, "FMS ROUTE CRC")                                                    \
    X(FLT_FMS_ROUTE_COUNT, 131u, "FMS ROUTE COUNT")                                                \
    X(FLT_FMS_ROUTE_VALUE, 132u, "FMS ROUTE VALUE")                                                \
    X(FLT_FMS_ROUTE_TYPE, 133u, "FMS ROUTE TYPE")                                                  \
    X(FLT_FMS_ROUTE_LAND, 134u, "FMS ROUTE LANDING")                                               \
    X(FLT_FMS_ROUTE_LEG, 135u, "FMS ROUTE LEG")                                                    \
    X(FLT_FMS_ROUTE_FINAL, 136u, "FMS ROUTE FINAL")                                                \
    X(FLT_FMS_ROUTE_MISMATCH, 137u, "FMS ROUTE MISMATCH")                                          \
    X(FLT_FMS_SEQUENCE, 138u, "FMS SEQUENCING")                                                    \
    X(FLT_FMS_UNSTABLE, 139u, "FMS UNSTABLE APPROACH")                                             \
    X(FLT_FMS_GA_LIMIT, 140u, "FMS GO-AROUND LIMIT")                                               \
    X(FLT_FMS_BANK_LIMIT, 141u, "FMS BANK LIMIT")                                                  \
    X(FLT_FMS_PATH_LIMIT, 142u, "FMS PATH LIMIT")                                                  \
    X(FLT_FMS_NAV_LOST, 143u, "FMS NAV INVALID")                                                   \
    X(FLT_FMS_NAV_RANGE, 144u, "FMS NAV RANGE")                                                    \
    X(FLT_FMS_ELEV, 145u, "FMS FIELD ELEVATION")                                                   \
    X(FLT_ENG_OIL_PRESS, 150u, "ENG OIL PRESS")                                                    \
    X(FLT_ENG_OIL_TEMP, 151u, "ENG OIL TEMP")                                                      \
    X(FLT_ENG_CHIP, 152u, "ENG CHIP")                                                              \
    X(FLT_ENG_N2_HIGH, 153u, "ENG N2 OVERSPEED")                                                   \
    X(FLT_ENG_OSP_TRIP, 154u, "ENG OVERSPEED TRIP")                                                \
    X(FLT_ENG_FREEWHEEL, 155u, "FREEWHEEL SLIP")                                                   \
    X(FLT_FUEL_PRESS, 156u, "FUEL PRESS")                                                          \
    X(FLT_FUEL_FILTER, 157u, "FUEL FILTER")                                                        \
    X(FLT_FUEL_PUMP, 158u, "FUEL BOOST PUMP")                                                      \
    X(FLT_FUEL_XFER, 159u, "FUEL XFER PUMP")                                                       \
    X(FLT_FUEL_LOW_LEVEL, 160u, "FUEL LOW LEVEL")                                                  \
    X(FLT_ENG_MON_INVALID, 161u, "ENG MON SENSOR INVALID")                                         \
    X(FLT_ENG_MON_RANGE, 162u, "ENG MON RANGE")                                                    \
    X(FLT_MGB_OIL_PRESS, 170u, "MGB OIL PRESS")                                                    \
    X(FLT_MGB_OIL_TEMP, 171u, "MGB OIL TEMP")                                                      \
    X(FLT_MGB_CHIP, 172u, "MGB CHIP")                                                              \
    X(FLT_TGB_CHIP, 173u, "TGB CHIP")                                                              \
    X(FLT_TGB_OIL_TEMP, 174u, "TGB OIL TEMP")                                                      \
    X(FLT_VIB_MR_1R, 175u, "VIB MR 1/REV")                                                         \
    X(FLT_VIB_MR_NR, 176u, "VIB MR N/REV")                                                         \
    X(FLT_VIB_TR_SHAFT, 177u, "VIB TR SHAFT")                                                      \
    X(FLT_FUEL_LOW_QTY, 178u, "FUEL LOW QTY")                                                      \
    X(FLT_FUEL_LEAK, 179u, "FUEL LEAK")                                                            \
    X(FLT_DT_SENS_INVALID, 180u, "DT SENSOR INVALID")                                              \
    X(FLT_DT_SENS_RANGE, 181u, "DT SENSOR RANGE")                                                  \
    X(FLT_FUEL_SENS_INVALID, 182u, "FUEL SENSOR INVALID")                                          \
    X(FLT_FUEL_SENS_RANGE, 183u, "FUEL QTY RANGE")                                                 \
    X(FLT_SENSOR_INVALID, 200u, "SENSOR INVALID")                                                  \
    X(FLT_IMU_STATUS, 201u, "IMU STATUS")                                                          \
    X(FLT_IMU_TEMP, 202u, "IMU TEMP")                                                              \
    X(FLT_IMU_STUCK, 203u, "IMU FROZEN")                                                           \
    X(FLT_IMU_SELFTEST, 204u, "IMU SELF-TEST")                                                     \
    X(FLT_PRESS_RANGE, 205u, "PITOT-STATIC RANGE")                                                 \
    X(FLT_PITOT_HEAT, 206u, "PITOT HEAT")                                                          \
    X(FLT_TAT_HEAT, 207u, "TAT PROBE HEAT")                                                        \
    X(FLT_TAT_RANGE, 208u, "TAT PROBE RANGE")                                                      \
    X(FLT_TAT_MISCOMPARE, 209u, "TAT PROBE MISCOMPARE")                                            \
    X(FLT_MAG_RANGE, 210u, "MAG FIELD RANGE")                                                      \
    X(FLT_MAG_STUCK, 211u, "MAG FROZEN")                                                           \
    X(FLT_COND_FILTER, 212u, "INPUT FILTER RESET")                                                 \
    X(FLT_NOTCH_SCHED, 213u, "ROTOR NOTCH UNSCHEDULED")                                            \
    X(FLT_INCEPT_SPIKE, 214u, "INCEPTOR SPIKES")                                                   \
    X(FLT_BTN_STUCK, 215u, "BUTTON STUCK")                                                         \
    X(FLT_AIRSPEED_UNREL, 216u, "AIRSPEED UNRELIABLE")                                             \
    X(FLT_BARO_ALT_UNREL, 217u, "BARO ALT UNRELIABLE")                                             \
    X(FLT_BARO_VS_UNREL, 218u, "BARO VS UNRELIABLE")                                               \
    X(FLT_HDG_DISAGREE, 219u, "HEADING DISAGREE")                                                  \
    X(FLT_NAV_GNSS_REJECT, 220u, "NAV GNSS REJECTED")                                              \
    X(FLT_NAV_RESET, 221u, "NAV FILTER RESET")                                                     \
    X(FLT_OS_DEADLINE, 230u, "OS DEADLINE")                                                        \
    X(FLT_CCDL_LENGTH, 300u, "CCDL MSG LENGTH")                                                    \
    X(FLT_CCDL_CRC, 301u, "CCDL MSG CRC")                                                          \
    X(FLT_CCDL_VERSION, 302u, "CCDL MSG VERSION")                                                  \
    X(FLT_CCDL_TYPE, 303u, "CCDL MSG TYPE")                                                        \
    X(FLT_CCDL_LANE, 304u, "CCDL MSG LANE")                                                        \
    X(FLT_FMS_DISAGREE, 305u, "FMS LANE DISAGREE")                                                 \
    X(FLT_FMS_OBST_CRC, 310u, "FMS OBST CRC")                                                      \
    X(FLT_FMS_OBST_VALUE, 311u, "FMS OBST VALUE")                                                  \
    X(FLT_FMS_OBST_MISMATCH, 312u, "FMS OBST MISMATCH")                                            \
    X(FLT_FMS_OBST_MISSING, 313u, "FMS OBST MISSING")                                              \
    X(FLT_FMS_PLAN_GOAL, 314u, "FMS PLAN WPT BLOCKED")                                             \
    X(FLT_FMS_NO_PATH, 315u, "FMS NO PATH")                                                        \
    X(FLT_FMS_PROXIMITY, 316u, "FMS OBST PROXIMITY")                                               \
    X(FLT_FMS_GA_BLOCKED, 317u, "FMS GA BLOCKED")                                                  \
    X(FLT_LAW_GND_SPEED, 240u, "LAW ON GND SPEED")                                                 \
    X(FLT_TR_DRIVE_FAIL, 241u, "TR DRIVE FAIL")                                                    \
    X(FLT_TR_SPEED_LOW, 242u, "TR SPEED LOW")                                                      \
    X(FLT_TR_AUTOROT, 243u, "TR AUTOROTATION")                                                     \
    X(FLT_TR_NO_HOVER, 244u, "TR NO HOVER")                                                        \
    X(FLT_TR_SPD_UNCONFIRMED, 245u, "TR SPEED UNCONFIRMED")                                        \
    X(FLT_FMS_ROUTE_TERRAIN, 260u, "FMS ROUTE TERRAIN")                                            \
    X(FLT_FMS_BELOW_MSA, 261u, "FMS BELOW MSA")                                                    \
    X(FLT_FMS_FUEL_DEST, 262u, "FMS FUEL DEST")                                                    \
    X(FLT_ELEC_DATA, 340u, "ELEC DATA")                                                            \
    X(FLT_ELEC_GEN_OFF, 341u, "ELEC GEN OFF")                                                      \
    X(FLT_ELEC_BUS_OFF, 342u, "ELEC BUS OFF")                                                      \
    X(FLT_ELEC_BATT_ONLY, 343u, "ELEC BATT ONLY")                                                  \
    X(FLT_ELEC_BATT_LOW, 344u, "ELEC BATT LOW")                                                    \
    X(FLT_ELEC_BATT_OFF, 345u, "ELEC BATT OFF")                                                    \
    X(FLT_ELEC_BATT_DISCH, 346u, "ELEC BATT DISCH")                                                \
    X(FLT_ELEC_TIE_OPEN, 347u, "ELEC TIE OPEN")                                                    \
    X(FLT_PWR_INTERRUPT, 350u, "PWR INTERRUPT")                                                    \
    X(FLT_PWR_SHUTDOWN, 351u, "PWR SHUTDOWN")                                                      \
    X(FLT_PWR_LANE_AWAY, 352u, "PWR LANE AWAY")                                                    \
    X(FLT_PWR_REJOIN, 353u, "PWR REJOIN")                                                          \
    X(FLT_PWR_REJOIN_LIMIT, 354u, "PWR REJOIN LIMIT")                                              \
    X(FLT_BACKUP_ACTIVE, 360u, "BACKUP ACTIVE")                                                    \
    X(FLT_BACKUP_UNAVAIL, 361u, "BACKUP UNAVAILABLE")                                              \
    X(FLT_MON_TRIP, 370u, "MON TRIP")                                                              \
    X(FLT_MON_FAIL, 371u, "MON FAIL")                                                              \
    X(FLT_ENGAGE_RB, 372u, "ENGAGE RELAY")                                                         \
    X(FLT_VIS_FAIL, 280u, "VISION FAIL")                                                           \
    X(FLT_VIS_LINK, 281u, "VISION LINK")                                                           \
    X(FLT_VIS_REPORT, 282u, "VISION REPORT")                                                       \
    X(FLT_VIS_VOTE, 283u, "VISION VOTE")                                                           \
    X(FLT_VIS_IMPLAUSIBLE, 284u, "VISION IMPLAUSIBLE")                                             \
    X(FLT_VIS_AHEAD, 285u, "OBSTACLE AHEAD")                                                       \
    X(FLT_VIS_FULL, 286u, "VISION MAP FULL")                                                       \
    X(FLT_FMS_GA_STRAIGHT, 380u, "FMS GA STRAIGHT")                                                \
    X(FLT_FMS_GA_OTHER, 381u, "FMS GA OTHER SIDE")                                                 \
    X(FLT_FMS_GA_NO_TERRAIN, 382u, "FMS GA TERRAIN NOT CHECKED")                                   \
    X(FLT_HGT_INVALID, 385u, "HEIGHT INVALID")                                                     \
    X(FLT_RA_NO_TRACK, 386u, "RADALT NO TRACK")                                                    \
    X(FLT_ECU_FUEL_REV, 400u, "ENG FUEL REV")                                                      \
    X(FLT_ECU_REV_FAIL, 401u, "ENG REV FAIL")                                                      \
    X(FLT_ECU_CHANNEL, 402u, "ENG ECU CHANNEL")                                                    \
    X(FLT_ECU_NO_LANE, 403u, "ENG ECU NO LANE")                                                    \
    X(FLT_ECU_REV_UNTESTED, 404u, "ENG REV UNTESTED")                                              \
    X(FLT_VIS_LIDAR, 390u, "LIDAR FAIL")                                                           \
    X(FLT_VIS_RESTART, 392u, "VISION RESTART")                                                     \
    X(FLT_VIS_NO_REPORT, 391u, "VISION NO REPORT")                                                 \
    X(FLT_LANE_CMD_NAN, 420u, "LANE CMD NAN")                                                      \
    X(FLT_LANE_BALLOT, 421u, "LANE BALLOT")                                                        \
    X(FLT_CLAW_INPUT_NAN, 422u, "LAW INPUT NAN")

#endif /* FCS_FAULTS_H */
