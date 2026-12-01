/**
 * @file fcs_types.h
 * @brief Flight control software: enumerations, constants and inter-partition messages.
 *
 * The flight control software (FCS) runs on AZOS in four partitions:
 *
 * | Partition | DAL | Ticks | Contents |
 * | --- | --- | --- | --- |
 * | P0 FCS    | A | 0-4 | Input, cross-lane voting, navigation, modes, guidance, control law, output voting |
 * | P1 ENGINE | A | 5-6 | Engine sequencing, rotor-speed governing and limiting |
 * | P2 HEALTH | B | 7-8 | Built-in test, fault management, crew alerting, maintenance mode |
 * | P3 IO     | D | 9   | Display data bus, maintenance port |
 *
 * Partitions exchange the message types below through AZOS sampling and queuing ports.
 */
#ifndef FCS_TYPES_H
#define FCS_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "azos/azos_limits.h"
#include "fcs_dt_types.h"
#include "fcs_fms.h"
#include "hal.h"

/** FCS software part number and version. */
#define FCS_VERSION "AZOS-FCS 1.1.0"

/** Rate of the full-rate processes, which run every minor frame, Hz (160). */
#define FCS_RATE_HZ (1000000u / AZOS_MINOR_US)
/** Period of the full-rate processes, s (6.25 ms). */
#define FCS_DT ((float)AZOS_MINOR_US * 1.0e-6f)
/** Period of the half-rate processes, which run in alternate minor frames, s (12.5 ms). */
#define FCS_DT_HALF (2.0f * FCS_DT)
/** Full-rate frames in a time given in milliseconds, to the nearest frame. */
#define FCS_FRAMES(ms) ((((uint32_t)(ms) * 1000u) + (AZOS_MINOR_US / 2u)) / AZOS_MINOR_US)
/** Half-rate frames in a time given in milliseconds, to the nearest frame. */
#define FCS_HALF_FRAMES(ms) ((((uint32_t)(ms) * 1000u) + AZOS_MINOR_US) / (2u * AZOS_MINOR_US))
/** Rotor speed below which maintenance mode and rigging are allowed, %. */
#define FCS_MAINT_NR_MAX 5.0f
/** Gravity, m/s^2. */
#define FCS_G 9.80665f
/** Pi. */
#define FCS_PI 3.14159265f
/** Degrees to radians. */
#define FCS_D2R (FCS_PI / 180.0f)
/** Radians to degrees. */
#define FCS_R2D (180.0f / FCS_PI)

/* ---- Enumerations ---------------------------------------------------------------------- */

/** Flight phase. */
typedef enum {
    PH_POWER_UP = 0, PH_PBIT, PH_GROUND_OFF, PH_MAINTENANCE, PH_ENGINE_START, PH_GROUND_IDLE,
    PH_GROUND_RUN, PH_TAKEOFF, PH_HOVER, PH_FORWARD_FLIGHT, PH_LANDING, PH_AUTOROTATION,
    PH_SHUTDOWN, PH_PBIT_FAIL, PH_COUNT
} fcs_phase_t;

/** Control law. */
typedef enum { LAW_NORMAL = 0, LAW_DEGRADED, LAW_DIRECT, LAW_COUNT } fcs_law_t;

/** Pitch and roll axis modes. */
typedef enum {
    AX_GROUND = 0, AX_TRC, AX_ACAH, AX_SPEED, AX_ATTITUDE, AX_RATE, AX_DIRECT, AX_MAINT,
    AX_FLARE, AX_COUNT
} fcs_axis_mode_t;

/** Yaw axis modes. */
typedef enum { YAW_GROUND = 0, YAW_HDG_HOLD, YAW_RATE, YAW_COORD, YAW_DIRECT, YAW_COUNT } fcs_yaw_mode_t;

/** Heave (collective) axis modes. */
typedef enum { HV_GROUND = 0, HV_ALT_HOLD, HV_VSPEED, HV_NR_GOV, HV_DIRECT, HV_COUNT } fcs_heave_mode_t;

/** Autopilot modes (bits). */
enum {
    AP_ALT = 1u << 0, AP_HDG = 1u << 1, AP_SPD = 1u << 2, AP_NAV = 1u << 3, AP_HOVER = 1u << 4,
    AP_AUTO_TO = 1u << 5, AP_AUTO_LAND = 1u << 6,
    AP_FMS = AP_AUTO_LAND << 1u /**< Flight management: automatic mission along the loaded route. */
};

/** Automatic hover phase, for the flight-mode annunciator. */
typedef enum {
    HOVER_NONE = 0, /**< HOVER not engaged, or on the ground. */
    HOVER_DECEL,    /**< Slowing down to a hover. */
    HOVER_HOLD      /**< Holding the hover position. */
} fcs_hover_phase_t;

/** Engine control state. CRANK, LIGHTOFF and ACCEL are the phases of a start. */
typedef enum {
    ENG_OFF = 0,      /**< Fuel off, engine stopped. */
    ENG_CRANK,        /**< Starter turns the engine; no fuel yet. */
    ENG_LIGHTOFF,     /**< Starter, ignition and start fuel; waiting for combustion. */
    ENG_ACCEL,        /**< Lit; accelerating to ground idle. */
    ENG_IDLE,         /**< Ground idle, N1 governed. */
    ENG_FLY,          /**< Rotor speed governed, sharing the load. */
    ENG_OEI,          /**< Flying with the other engine out: higher limits. */
    ENG_RELIGHT,      /**< Automatic relight after a flame-out in flight. */
    ENG_SHUTDOWN,     /**< Fuel off, running down. */
    ENG_MOTOR,        /**< Dry motoring after an aborted start: starter only, purges fuel. */
    ENG_ABORT,        /**< Start aborted; waits for the switch to OFF. */
    ENG_FAILED,       /**< Failure latched; waits for the switch to OFF. */
    ENG_STATE_COUNT
} fcs_eng_state_t;

/** Reason of the last start abort. */
typedef enum {
    ABORT_NONE = 0,   /**< No abort. */
    ABORT_SWITCH,     /**< Switch returned to OFF during the start. */
    ABORT_CRANK,      /**< Starter did not reach light-off speed. */
    ABORT_NO_LIGHT,   /**< No light-off after fuel on. */
    ABORT_HOT,        /**< Temperature limit exceeded (hot start). */
    ABORT_HUNG,       /**< N1 stopped rising before idle (hung start). */
    ABORT_TIMEOUT,    /**< Start took too long. */
    ABORT_COUNT
} fcs_abort_t;

/** Lane state. */
typedef enum { LS_OFF = 0, LS_BOOT, LS_PBIT, LS_OPERATE, LS_FAILED, LS_HALTED, LS_COUNT } fcs_lane_state_t;

/** Health summary. */
typedef enum { HEALTH_OK = 0, HEALTH_DEGRADED, HEALTH_FAILED } fcs_health_t;

/** Built-in test status. */
typedef enum { BIT_IDLE = 0, BIT_RUNNING, BIT_PASS, BIT_FAIL } fcs_bit_status_t;

/** Sensor groups voted across lanes. */
typedef enum {
    SG_IMU = 0, SG_AHRS, SG_AIR, SG_RADALT, SG_GNSS, SG_INCEPT, SG_NR, SG_ENG1, SG_ENG2, SG_LVDT,
    SG_MAG,
    SG_COUNT
} fcs_sensor_group_t;

/** Cross-lane inputs outside the sensor groups: values, cockpit selections and discretes. */
typedef enum {
    IN_HYD1 = 0, IN_HYD2, IN_BUS, IN_SEL_HDG, IN_SEL_ALT, IN_SEL_SPD, IN_SEL_WPN, IN_SEL_WPE,
    IN_WOW, IN_MAINT_SW, IN_DIRECT_SW, IN_ENG_SW1, IN_ENG_SW2, IN_BUTTONS, IN_COUNT
} fcs_input_t;

/** Crew-alerting levels. */
typedef enum { CAS_NONE = 0, CAS_ADVISORY, CAS_CAUTION, CAS_WARNING } fcs_cas_level_t;

/** Crew-alerting messages. Text and level are in fcs_cas_table(). */
typedef enum {
    CAS_ENG1_FAIL = 0, CAS_ENG2_FAIL, CAS_ROTOR_LOW, CAS_ROTOR_HIGH, CAS_FCS_DIRECT, CAS_DUAL_ENG_OUT,
    CAS_FCS_DEGRADED, CAS_LANE_A, CAS_LANE_B, CAS_LANE_C, CAS_HYD1, CAS_HYD2, CAS_OEI,
    CAS_ENG1_OVERTEMP, CAS_ENG2_OVERTEMP, CAS_ENG1_OVERTQ, CAS_ENG2_OVERTQ, CAS_ACT_FAIL,
    CAS_AHRS_FAIL, CAS_IMU_FAIL, CAS_ENG1_START_ABORT, CAS_ENG2_START_ABORT, CAS_POWER,
    CAS_GNSS_FAIL, CAS_RADALT_FAIL, CAS_AIR_FAIL, CAS_SENSOR_DEGRADED, CAS_MAINT_MODE, CAS_IBIT,
    CAS_ENG1_START, CAS_ENG2_START, CAS_AP_DISC, CAS_FCC_FAULT_LOGGED, CAS_ENG1_RELIGHT,
    CAS_ENG2_RELIGHT,
    /* Drive train, engine oil and fuel (fcs_drivetrain.c) */
    CAS_ENG1_OIL_PRESS, CAS_ENG2_OIL_PRESS, CAS_MGB_OIL_PRESS, CAS_MGB_OIL_TEMP, CAS_ENG1_OVSPD,
    CAS_ENG2_OVSPD, CAS_ENG1_OIL_TEMP, CAS_ENG2_OIL_TEMP, CAS_ENG1_CHIP, CAS_ENG2_CHIP, CAS_MGB_CHIP,
    CAS_TGB_CHIP, CAS_TGB_OIL_TEMP, CAS_FUEL_LOW, CAS_FUEL1_PRESS, CAS_FUEL2_PRESS, CAS_FUEL1_FILTER,
    CAS_FUEL2_FILTER, CAS_FUEL1_PUMP, CAS_FUEL2_PUMP, CAS_XFER_PUMP, CAS_FUEL_LEAK, CAS_VIBRATION,
    CAS_ACT_FWD_FAIL, CAS_ACT_LEFT_FAIL, CAS_ACT_RIGHT_FAIL, CAS_ACT_TAIL_FAIL, /* by HAL_ACT_* */
    CAS_ACT_FWD_DEG, CAS_ACT_LEFT_DEG, CAS_ACT_RIGHT_DEG, CAS_ACT_TAIL_DEG,     /* by HAL_ACT_* */
    CAS_FMS_DISAGREE,  /**< The lanes' flight-management states disagree (FLT_FMS_DISAGREE). */
    CAS_COUNT
} fcs_cas_t;

/** Fault codes recorded in the fault log. */
typedef enum {
    FLT_NONE = 0,
    FLT_PBIT_CPU = 1, FLT_PBIT_RAM, FLT_PBIT_ROM, FLT_PBIT_NVM, FLT_PBIT_WDG, FLT_PBIT_CONFIG,
    FLT_PBIT_IO, FLT_PBIT_CCDL, FLT_PBIT_SENSORS,
    FLT_SENSOR = 20,          /**< detail: group * 16 + lane */
    FLT_INPUT = 21,           /**< detail: input * 16 + lane */
    FLT_CCDL_LINK = 30,       /**< detail: lane */
    FLT_LANE_VOTED_OUT = 31,  /**< detail: lane */
    FLT_LANE_WRAP = 32,       /**< detail: actuator */
    FLT_LANE_MISCOMPARE = 33,
    FLT_OS_BUDGET = 40,       /**< detail: process */
    FLT_OS_OVERRUN = 41, FLT_OS_SEQUENCE = 42, FLT_OS_OTHER = 43,
    FLT_ACT_TRACK = 50,       /**< detail: actuator */
    FLT_HYD_LOW = 55,         /**< detail: system */
    FLT_POWER_LOW = 56,
    FLT_ENG_FAIL = 60,        /**< detail: engine */
    FLT_ENG_START_ABORT = 61, FLT_ENG_OVERTEMP = 62, FLT_ENG_OVERTORQUE = 63, FLT_ENG_N1_HIGH = 64,
    FLT_ENG_FLAMEOUT = 65,    /**< detail: engine */
    FLT_NR_LOW = 70, FLT_NR_HIGH = 71,
    FLT_LAW_DEGRADED = 80, FLT_LAW_DIRECT = 81,
    FLT_IBIT_FAIL = 90,       /**< detail: step */
    FLT_CUE_WRITE,            /**< (91) Inceptor cue output rejected by the HAL; detail: lane */
    FLT_CUE_ENG_DATA,         /**< (92) Collective soft stop without valid engine data; detail: lane */
    FLT_CUE_NAV_DATA,         /**< (93) Envelope shaker without valid attitude; detail: lane */
    /* Actuators and their MCE channels (fcs_act.c, fcs_act_health.c); channel detail: actuator * 16 + lane */
    FLT_MCE_CMD_TIMEOUT = 100,   /**< MCE channel lost its commands (latched by the MCE). */
    FLT_MCE_CMD_INVALID = 101,   /**< MCE channel received invalid commands. */
    FLT_MCE_LVDT = 102,          /**< MCE channel ram LVDT failed. */
    FLT_MCE_COIL_OPEN = 103,     /**< Coil or winding open. */
    FLT_MCE_COIL_SHORT = 104,    /**< Coil or winding shorted. */
    FLT_MCE_PWR_STAGE = 105,     /**< Power stage failed (stuck on, over-current). */
    FLT_MCE_ISENSE = 106,        /**< Current sensors disagree. */
    FLT_MCE_OVERTEMP = 107,      /**< Coil or electronics over temperature. */
    FLT_MCE_UNDERVOLT = 108,     /**< Channel supply low. */
    FLT_MCE_HALT = 109,          /**< MCE processor halted (silent on the bus and the cross-channel link). */
    FLT_MCE_BUS_LOSS = 110,      /**< Actuator bus to the MCE channel lost (channel alive on the link). */
    FLT_MCE_STATUS_INVALID = 111, /**< MCE status words fail their check word. */
    FLT_MCE_NO_STATUS = 112,     /**< No MCE status, cause unknown (no other lane's view). */
    FLT_MCE_PBIT = 113,          /**< MCE self-test failed at power-up or reset. */
    FLT_MCE_TEMP_WARN = 114,     /**< Coil or electronics temperature high. */
    FLT_ACT_RAM_JAM = 120,       /**< Ram jammed. detail: actuator */
    FLT_ACT_SPOOL_JAM = 121,     /**< Main control valve primary slide jammed. detail: actuator */
    FLT_ACT_BYPASS1 = 122,       /**< Bypass valve of ram half 1 open with system 1 pressure. detail: actuator */
    FLT_ACT_BYPASS2 = 123,       /**< Bypass valve of ram half 2 open with system 2 pressure. detail: actuator */
    FLT_ACT_FORCE_FIGHT = 124,   /**< Own channel fights the others: disengaged by the FCC. */
    FLT_ACT_NO_CHANNEL = 125,    /**< No engaged channel while the lanes are engaged. detail: actuator */
    FLT_ACT_IBIT_CHANNEL = 126,  /**< IBIT: an actuator does not follow one lane's channel alone. */
    /* Flight management, one code per detection point (fcs_fms_flt_t, same order), 130 to 149. */
    FLT_FMS_ROUTE_CRC = 130,  /**< Route upload: CRC mismatch. */ /* rules: allow MAGIC -- first FMS fault code */
    FLT_FMS_ROUTE_COUNT, /**< Route upload: waypoint count. detail: count */
    FLT_FMS_ROUTE_VALUE, /**< Route upload: value out of range. detail: waypoint */
    FLT_FMS_ROUTE_TYPE, /**< Route upload: unknown waypoint type. detail: waypoint */
    FLT_FMS_ROUTE_LAND, /**< Route upload: landing point missing or not last. detail: waypoint */
    FLT_FMS_ROUTE_LEG,  /**< Route upload: leg too short. detail: waypoint */
    FLT_FMS_ROUTE_FINAL, /**< Route upload: final leg too short. detail: waypoint */
    FLT_FMS_ROUTE_MISMATCH, /**< Lanes disagree on the route. detail: lane bits */
    FLT_FMS_SEQUENCE,   /**< Leg sequencing error. detail: waypoint */
    FLT_FMS_UNSTABLE,   /**< Unstable approach, go-around. detail: gate bits */
    FLT_FMS_GA_LIMIT,   /**< Go-around limit reached. detail: go-arounds */
    FLT_FMS_BANK_LIMIT, /**< Bank command at its limit. detail: waypoint */
    FLT_FMS_PATH_LIMIT, /**< Vertical path not held. detail: waypoint */
    FLT_FMS_NAV_LOST,   /**< Navigation invalid in a mission. */
    FLT_FMS_NAV_RANGE,  /**< Navigation data not finite. */
    FLT_FMS_ELEV,       /**< Radar ground elevation differs from the flight-plan aerodrome elevation. detail: 1 departure, 2 destination */
    /* Drive train, engine oil and fuel (fcs_drivetrain.c), one code per detection; detail:
       engine (or the supply tank and transfer pump of its side) for 150 to 162, 0 otherwise. */
    FLT_ENG_OIL_PRESS = 150, FLT_ENG_OIL_TEMP = 151, FLT_ENG_CHIP = 152, FLT_ENG_N2_HIGH = 153,
    FLT_ENG_OSP_TRIP = 154, FLT_ENG_FREEWHEEL = 155, FLT_FUEL_PRESS = 156, FLT_FUEL_FILTER = 157,
    FLT_FUEL_PUMP = 158, FLT_FUEL_XFER = 159, FLT_FUEL_LOW_LEVEL = 160, FLT_ENG_MON_INVALID = 161,
    FLT_ENG_MON_RANGE = 162,
    FLT_MGB_OIL_PRESS = 170, FLT_MGB_OIL_TEMP = 171, FLT_MGB_CHIP = 172, FLT_TGB_CHIP = 173,
    FLT_TGB_OIL_TEMP = 174, FLT_VIB_MR_1R = 175, FLT_VIB_MR_NR = 176, FLT_VIB_TR_SHAFT = 177,
    FLT_FUEL_LOW_QTY = 178, FLT_FUEL_LEAK = 179, FLT_DT_SENS_INVALID = 180, FLT_DT_SENS_RANGE = 181,
    FLT_FUEL_SENS_INVALID = 182, FLT_FUEL_SENS_RANGE = 183,
    /* Input conditioning, raw sensors and navigation monitors (HLR-FCS-100..119). */
    FLT_SENSOR_INVALID = 200, /**< Sensor invalid indication persisted; detail: group * 16 + lane */
    FLT_IMU_STATUS = 201,     /**< IMU status word reports a failure or saturation; detail: lane */
    FLT_IMU_TEMP = 202,       /**< IMU temperature outside its operating range; detail: lane */
    FLT_IMU_STUCK = 203,      /**< IMU output frozen while the other IMUs change; detail: lane */
    FLT_IMU_SELFTEST = 204,   /**< IMU self-test failed; detail: lane */
    FLT_PRESS_RANGE = 205,    /**< Raw static or impact pressure out of range; detail: lane */
    FLT_PITOT_HEAT = 206,     /**< Pitot heater current low; detail: lane */
    FLT_TAT_HEAT = 207,       /**< Air temperature probe heater current low; detail: lane */
    FLT_TAT_RANGE = 208,      /**< Air temperature probe reading out of range; detail: lane */
    FLT_TAT_MISCOMPARE = 209, /**< Air temperature probe disagrees with the others; detail: lane */
    FLT_MAG_RANGE = 210,      /**< Magnetometer field strength out of range; detail: lane */
    FLT_MAG_STUCK = 211,      /**< Magnetometer output frozen while the others change; detail: lane */
    FLT_COND_FILTER = 212,    /**< A conditioning filter produced a non-finite output and was reset; detail: lane */
    FLT_NOTCH_SCHED = 213,    /**< Rotor speed invalid: rotor notch filters not scheduled; detail: lane */
    FLT_INCEPT_SPIKE = 214,   /**< Inceptor spikes above the allowed rate; detail: lane */
    FLT_BTN_STUCK = 215,      /**< A push button reported pressed continuously; detail: 0 */
    FLT_AIRSPEED_UNREL = 216, /**< Airspeed disagrees with GNSS ground speed and estimated wind; detail: 0 */
    FLT_BARO_ALT_UNREL = 217, /**< Pressure altitude disagrees with GNSS altitude; detail: 0 */
    FLT_BARO_VS_UNREL = 218,  /**< Pressure vertical speed disagrees with GNSS vertical speed; detail: 0 */
    FLT_HDG_DISAGREE = 219,   /**< Magnetic heading disagrees with the AHRS heading; detail: 0 */
    FLT_NAV_GNSS_REJECT = 220, /**< GNSS rejected by the navigation innovation gate; detail: 0 */
    FLT_NAV_RESET = 221,      /**< Navigation filter diverged and was reset; detail: 0 */
    FLT_OS_DEADLINE = 230,    /**< AZOS frame deadline missed in real time; detail: error class */ /* rules: allow MAGIC -- first code of the 230..239 block */
    /* Cross-channel data link messages (fcs_ccdl.c); detail: channel * 16 + sending lane */
    FLT_CCDL_LENGTH = 300,    /**< CCDL message of the wrong length for its channel */ /* rules: allow MAGIC -- fault code */
    FLT_CCDL_CRC = 301,       /**< CCDL message CRC-32 wrong */ /* rules: allow MAGIC -- fault code */
    FLT_CCDL_VERSION = 302,   /**< CCDL message layout version unknown */ /* rules: allow MAGIC -- fault code */
    FLT_CCDL_TYPE = 303,      /**< CCDL message type not that of its channel */ /* rules: allow MAGIC -- fault code */
    FLT_CCDL_LANE = 304,      /**< CCDL message lane field not the sending lane */ /* rules: allow MAGIC -- fault code */
    FLT_FMS_DISAGREE = 305    /**< Lanes' FMS state (active route, leg, phase) disagree; detail: lane bits */ /* rules: allow MAGIC -- fault code */
} fcs_fault_t;

/** Lane-local conditioning detections (msg_fcs_status_t::cond_faults bits). */
enum {
    CF_IMU_STATUS = 1u << 0, CF_IMU_TEMP = 1u << 1, CF_IMU_STUCK = 1u << 2, CF_IMU_SELFTEST = 1u << 3,
    CF_PRESS_RANGE = 1u << 4, CF_PITOT_HEAT = 1u << 5, CF_TAT_HEAT = 1u << 6, CF_TAT_RANGE = 1u << 7,
    CF_MAG_RANGE = 1u << 8, CF_MAG_STUCK = 1u << 9, CF_FILTER = 1u << 10, CF_NOTCH_SCHED = 1u << 11,
    CF_INCEPT_SPIKE = 1u << 12
};

/** Navigation and cross-lane detections (msg_fcs_status_t::nav_faults bits). */
enum {
    NF_AIRSPEED = 1u << 0, NF_BARO_ALT = 1u << 1, NF_BARO_VS = 1u << 2, NF_HDG = 1u << 3,
    NF_GNSS_REJECT = 1u << 4, NF_RESET = 1u << 5, NF_BTN_STUCK = 1u << 6
};

/** Raw-sensor flags of a lane sensor message (ccdl_sensor_msg_t::raw_ok). */
enum { RAW_TAT_OK = 1u << 0 };

/* Serialised actuator data (fcs_act.c): one 8-byte record per MCE channel, a 4-byte record per
   actuator. Byte layouts in docs/design/actuators-mce.md. */
#define FCS_ACT_REC_BYTES 8u
#define FCS_ACT_UNIT_BYTES 4u
/** CCDL: this lane's channel of each actuator. */
#define FCS_ACT_CCDL_BYTES (HAL_ACTS * FCS_ACT_REC_BYTES)
/** Status and telemetry: every channel and actuator as this lane sees them. */
#define FCS_ACT_VIEW_BYTES (HAL_ACTS * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES))

/* ---- Cross-channel data link messages -------------------------------------------------- */

/** CCDL channels. */
enum { CCDL_CH_SENSORS = 0, CCDL_CH_COMMANDS = 1, CCDL_CHANNELS = CCDL_CH_COMMANDS + 1 };

/** Lane sensor message, broadcast at tick 0 of every minor frame (channel 0). In memory only:
    on the link it is serialised byte by byte by fcs_ccdl.c (docs/icd/avionics-buses.md). */
typedef struct {
    uint32_t seq;                       /**< Sender's minor-frame counter. */
    uint8_t lane;                       /**< Sender. */
    uint8_t state;                      /**< Sender's fcs_lane_state_t. */
    uint16_t valid;                     /**< Bit g set: group g read valid. */
    hal_imu_t imu;                      /**< IMU. */
    hal_ahrs_t ahrs;                    /**< AHRS. */
    hal_air_t air;                      /**< Air data. */
    hal_radalt_t radalt;                /**< Radar altimeter. */
    hal_gnss_t gnss;                    /**< GNSS. */
    hal_inceptors_t inc;                /**< Inceptors. */
    hal_rotor_t rotor;                  /**< Rotor speed. */
    hal_engine_sens_t eng[HAL_ENGINES]; /**< Engines. */
    hal_mag_t mag;                      /**< Magnetometer. */
    float act_pos[HAL_ACTS];            /**< Servo LVDTs. */
    float hyd[HAL_HYD];                 /**< Hydraulic pressure. */
    float bus_volts;                    /**< Power bus. */
    float sel[5];                       /**< Selected heading, altitude, speed, waypoint n, e. */
    uint32_t buttons;                   /**< Buttons pressed this frame. */
    uint8_t wow;                        /**< Weight on wheels. */
    uint8_t eng_sw[HAL_ENGINES];        /**< Engine switches. */
    uint8_t maint_sw;                   /**< Maintenance switch. */
    uint8_t direct_sw;                  /**< Direct-law switch. */
    uint8_t raw_ok;                     /**< RAW_* flags of raw values outside the sensor groups. */
    uint8_t route_stat;                 /**< Sender's route validation (fcs_route_stat_t). */
    uint32_t route_id;                  /**< Sender's latest route upload number. */
    uint32_t route_crc;                 /**< Its CRC. */
} ccdl_sensor_msg_t;

/** Guidance states carried in the command message for equalisation (ccdl_cmd_msg_t::guid). */
enum {
    GEQ_VX_INT = 0, /**< Forward velocity-loop integrator. */
    GEQ_VY_INT,     /**< Lateral velocity-loop integrator. */
    GEQ_VX_CMD,     /**< Forward velocity command. */
    GEQ_VY_CMD,     /**< Lateral velocity command. */
    GEQ_POS_N,      /**< Position-hold reference north. */
    GEQ_POS_E,      /**< Position-hold reference east. */
    GEQ_ALT_REF,    /**< Altitude reference. */
    GEQ_PSI_REF,    /**< Heading reference (an angle). */
    GEQ_SPD_REF,    /**< Forward speed reference. */
    GEQ_RA_GROUND,  /**< Navigation: ground elevation under the aircraft, m (slow state). */
    GEQ_BARO_BIAS,  /**< Navigation: barometric bias, m (slow state). */
    GEQ_WIND_N,     /**< Navigation: wind toward north, m/s (slow state). */
    GEQ_WIND_E,     /**< Navigation: wind toward east, m/s (slow state). */
    GEQ_COUNT
};

/** Tactile cue values carried in the command message for the vote (ccdl_cmd_msg_t::cue). */
enum {
    CUE_V_STOP = 0, /**< Collective soft-stop lever position. */
    CUE_V_DETENT,   /**< Collective detent lever position (negative: none). */
    CUE_V_SHAKER,   /**< Shaker level. */
    CUE_V_COUNT
};

/** Lane command message, broadcast after the control law (channel 1). In memory only: on the
    link it is serialised byte by byte by fcs_ccdl.c (docs/icd/avionics-buses.md). */
typedef struct {
    uint32_t seq;                /**< Sender's minor-frame counter. */
    uint8_t lane;                /**< Sender. */
    uint8_t state;               /**< Sender's fcs_lane_state_t. */
    uint8_t engaged;             /**< Sender's servo outputs engaged. */
    uint8_t vote_out;            /**< Bit l set: sender votes lane l failed. */
    uint8_t phase;               /**< Sender's flight phase. */
    uint8_t law;                 /**< Sender's control law. */
    uint16_t ap;                 /**< Sender's autopilot modes. */
    float servo[HAL_ACTS];       /**< Sender's own servo commands before voting. */
    float integ[4];              /**< Sender's control-law integrators. */
    float guid[GEQ_COUNT];       /**< Sender's guidance states (GEQ_*). */
    uint8_t cue_src;             /**< Sender's shaker sources (HAL_CUE_SRC_*). */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t cue_flags;           /**< Sender's cue flags (CUE_FLAG_*, fcs_cue.h). */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t cue_stop;            /**< Sender's soft-stop limit (HAL_CUE_STOP_*). */ /* rules: allow TYPES -- until azos_types.h */
    float cue[CUE_V_COUNT];      /**< Sender's tactile cues before voting (CUE_V_*). */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t act[FCS_ACT_CCDL_BYTES]; /**< Sender's MCE channels, serialised (fcs_act_pack_ccdl). */
    azos_u32 fms_route_id;       /**< Sender's active (loaded) route upload number, 0 for none. */
    azos_u32 fms_route_crc;      /**< Its CRC. */
    azos_u8 fms_leg;             /**< Sender's active waypoint. */
    azos_u8 fms_phase;           /**< Sender's mission phase (fcs_fms_phase_t). */
} ccdl_cmd_msg_t;

/* ---- Voted data inside partition P0 ------------------------------------------------------- */

/** Sensor values after cross-lane voting. */
typedef struct {
    hal_imu_t imu;                       /**< IMU. */
    hal_ahrs_t ahrs;                     /**< AHRS. */
    hal_air_t air;                       /**< Air data. */
    hal_radalt_t radalt;                 /**< Radar altimeter. */
    hal_gnss_t gnss;                     /**< GNSS. */
    hal_inceptors_t inc;                 /**< Inceptors. */
    float nr;                            /**< Rotor speed, %. */
    hal_engine_sens_t eng[HAL_ENGINES];  /**< Engines. */
    hal_mag_t mag;                       /**< Magnetometer, nT. */
    float act_pos[HAL_ACTS];             /**< Servo positions. */
    float hyd[HAL_HYD];                  /**< Hydraulics, bar. */
    float bus_volts;                     /**< Lowest valid power bus, V. */
    float sel[5];                        /**< Autopilot selections. */
    uint32_t buttons;                    /**< Buttons pressed (majority). */
    bool ok[SG_COUNT];                   /**< At least one valid source. */
    uint8_t n_src[SG_COUNT];             /**< Number of sources used. */
    bool wow;                            /**< Weight on wheels (majority). */
    uint8_t eng_sw[HAL_ENGINES];         /**< Engine switches (majority). */
    bool maint_sw;                       /**< Maintenance switch (majority). */
    bool direct_sw;                      /**< Direct-law switch (majority). */
} fcs_voted_t;

/** Source of the height above ground. */
typedef enum {
    AGL_NONE = 0, /**< No estimate: radar out of range, no flight plan, nothing learned. */
    AGL_RADAR,    /**< Radar altimeter. */
    AGL_PLAN,     /**< Altitude minus the flight-plan aerodrome elevation. */
    AGL_HELD,     /**< Altitude minus the last ground elevation learned from the radar. */
    AGL_SRC_COUNT
} fcs_agl_src_t;

/** Navigation solution. */
typedef struct {
    float phi, theta, psi;   /**< Attitude, rad. */
    float p, q, r;           /**< Body rates, rad/s. */
    float vn, ve, vd;        /**< Ground velocity, m/s. */
    float vx, vy;            /**< Ground velocity in the heading frame (forward, right), m/s. */
    float gs;                /**< Ground speed, m/s. */
    float pos_n, pos_e;      /**< Position, m. */
    float alt;               /**< Altitude, m. */
    float hdot;              /**< Vertical speed, m/s up. */
    float agl;               /**< Height above ground, m (0 when agl_ok is false). */
    float ra;                /**< Radar height, m (0 when ra_ok is false). */
    float gnd_elev;          /**< Ground elevation learned from the radar altimeter, m MSL. */
    uint8_t agl_src;         /**< Source of the height above ground (fcs_agl_src_t). */
    float ias;               /**< Airspeed, m/s. */
    float nz;                /**< Normal load factor, g. */
    float ay;                /**< Lateral specific force, body y (right), m/s^2. */
    float tas;               /**< True airspeed from the air data, m/s. */
    float oat;               /**< Outside (static) air temperature, deg C. */
    float dens_alt;          /**< Density altitude, m. */
    float wind_n, wind_e;    /**< Estimated wind (air mass velocity), m/s. */
    float mag_hdg;           /**< True heading from the magnetometers (tilt-compensated), rad. */
    bool tas_ok;             /**< True airspeed, temperature and density altitude valid. */
    bool mag_ok;             /**< Magnetic heading valid. */
    bool ias_unrel;          /**< Airspeed declared unreliable (synthetic airspeed in ias). */
    bool baro_unrel;         /**< Pressure altitude declared unreliable. */
    bool att_ok;             /**< Attitude and rates valid. */
    bool rate_ok;            /**< Rates valid. */
    bool vel_ok;             /**< Velocity and position valid. */
    bool alt_ok;             /**< Altitude and vertical speed valid. */
    bool agl_ok;             /**< Height valid. */
    bool ra_ok;              /**< Radar height valid and within the radar's range. */
    bool gnd_ok;             /**< Ground elevation learned since power-up. */
} fcs_nav_t;

/** Outer-loop commands to the control law. */
typedef struct {
    fcs_law_t law;                  /**< Active law. */
    fcs_axis_mode_t pitch_mode;     /**< Pitch mode. */
    fcs_axis_mode_t roll_mode;      /**< Roll mode. */
    fcs_yaw_mode_t yaw_mode;        /**< Yaw mode. */
    fcs_heave_mode_t heave_mode;    /**< Heave mode. */
    float theta_cmd, phi_cmd;       /**< Attitude commands, rad. */
    float p_cmd, q_cmd;             /**< Rate commands (degraded law), rad/s. */
    float r_cmd;                    /**< Yaw-rate command, rad/s. */
    float hdot_cmd;                 /**< Vertical-speed command, m/s up. */
    float coll_max;                 /**< Collective limit from protections, 0..1. */
    float coll_bias;                /**< Pilot cushion collective in autorotation, 0..1. */
    float vx_cmd, vy_cmd;           /**< Velocity commands, m/s. */
    float psi_ref;                  /**< Heading reference, rad. */
    float alt_ref;                  /**< Altitude reference, m. */
} fcs_guid_t;

/** Input of the dissimilar control-law implementations. */
typedef struct {
    fcs_law_t law;                  /**< Active law. */
    fcs_heave_mode_t heave_mode;    /**< Heave mode. */
    bool on_ground;                 /**< Weight on wheels. */
    bool rates_ok;                  /**< Body rates valid (direct-law damping). */
    bool rig_active;                /**< Maintenance rigging drives the servos. */
    float theta, phi;               /**< Measured attitude, rad. */
    float p, q, r;                  /**< Measured rates, rad/s. */
    float hdot;                     /**< Measured vertical speed, m/s up. */
    float nr;                       /**< Rotor speed, %. */
    float theta_cmd, phi_cmd;       /**< Attitude commands, rad. */
    float p_cmd, q_cmd, r_cmd;      /**< Rate commands, rad/s. */
    float hdot_cmd;                 /**< Vertical-speed command, m/s. */
    float stick_lon, stick_lat;     /**< Pilot cyclic, -1..1. */
    float pedal;                    /**< Pilot pedals, -1..1. */
    float lever;                    /**< Pilot collective lever, 0..1. */
    float coll_max;                 /**< Collective limit, 0..1. */
    float coll_bias;                /**< Collective added in NR governing, 0..1. */
    float rig[HAL_ACTS];            /**< Rigging servo commands. */
} fcs_claw_in_t;

/** Output of a control-law implementation. */
typedef struct {
    float axis[4];          /**< Collective 0..1, longitudinal, lateral, pedal -1..1. */
    float servo[HAL_ACTS];  /**< Mixed servo commands, -1..1. */
    float integ[4];         /**< Integrators: pitch, roll, yaw, heave. */
} fcs_claw_out_t;

/** Axis indices of fcs_claw_out_t::axis and integ. */
enum { AXIS_COLL = 0, AXIS_LON = 1, AXIS_LAT = 2, AXIS_PED = 3 };
/** Integrator indices. */
enum { INT_PITCH = 0, INT_ROLL = 1, INT_YAW = 2, INT_HEAVE = 3 };

/** Size of a control-law state, bytes (largest implementation). */
#define FCS_CLAW_STATE_BYTES 256u

/** A control-law implementation. */
typedef struct {
    const char *name;                                                       /**< Description. */
    void (*init)(void *state);                                              /**< Reset all states. */
    void (*step)(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out); /**< One step. */
    void (*equalize)(void *state, const float integ[4]);                    /**< Set integrators. */
} fcs_claw_ops_t;

/* ---- Inter-partition port messages ------------------------------------------------------- */

/** P0 to P1: data for engine control. */
typedef struct {
    hal_engine_sens_t eng[HAL_ENGINES]; /**< Voted engine sensors. */
    bool eng_ok[HAL_ENGINES];           /**< Engine sensors valid. */
    uint8_t eng_sw[HAL_ENGINES];        /**< Engine switches. */
    float nr;                           /**< Rotor speed, %. */
    bool nr_ok;                         /**< Rotor speed valid. */
    float coll;                         /**< Collective output, 0..1 (anticipation). */
    bool on_ground;                     /**< Weight on wheels. */
    uint8_t phase;                      /**< Flight phase. */
} msg_fcs_to_eng_t;

/** P1 to P0: engine state for the flight phase and protections. */
typedef struct {
    uint8_t state[HAL_ENGINES];  /**< fcs_eng_state_t per engine. */
    bool all_out;                /**< No engine is delivering power. */
    bool oei;                    /**< One engine inoperative in flight. */
    float tq_margin;             /**< Smallest torque margin to the active limit, %. */
    bool any_running;            /**< At least one engine starting, relighting or running. */
    bool any_starting;           /**< At least one engine in CRANK, LIGHTOFF or ACCEL. */
    fcs_fuel_state_t fuel;       /**< Fuel on board, burn and endurance (flight management). */
    float tot_margin;            /**< Smallest TOT margin to the active limit, deg C (0: none delivers). */ /* rules: allow TYPES -- until azos_types.h */
    float n1_margin;             /**< Smallest N1 margin to the active limit, % (0: none delivers). */ /* rules: allow TYPES -- until azos_types.h */
} msg_eng_to_fcs_t;

/** P0 to P2: monitor results for fault management. */
typedef struct {
    uint32_t seq;                     /**< Minor-frame counter. */
    uint8_t lane;                     /**< This lane. */
    uint8_t phase;                    /**< Flight phase. */
    uint8_t law;                      /**< Control law from the sensor state (latched). */
    uint8_t law_active;               /**< Control law in use (pilot direct-law selection included). */
    uint16_t ap;                      /**< Autopilot modes. */
    bool ap_disc;                     /**< Autopilot disconnect annunciation. */
    uint8_t sens_failed[SG_COUNT];    /**< Bit l: lane l's sensor in this group failed (latched). */
    uint8_t sens_invalid[SG_COUNT];   /**< Bit l: lane l has reported this group invalid for its persistence time. */
    uint8_t sens_invalid_now[SG_COUNT]; /**< Bit l: lane l reports this group invalid now. */
    uint8_t in_failed[IN_COUNT];      /**< Bit l: lane l's input (fcs_input_t) failed (latched). */
    bool group_ok[SG_COUNT];          /**< Group has a valid voted value. */
    uint8_t ccdl_ok;                  /**< Bit l: messages from lane l fresh and intact. */
    uint8_t engaged;                  /**< Bit l: lane l engaged. */
    uint8_t voted_out;                /**< Bit l: lane l voted out. */
    uint8_t lane_states[HAL_LANES];   /**< Lane states as reported. */
    bool own_wrap_fault;              /**< This lane's output stage failed its wrap-around. */
    bool own_miscompare;              /**< This lane's command differed from the vote. */
    float act_err[HAL_ACTS];          /**< Servo position minus voted command. */
    float hyd[HAL_HYD];               /**< Hydraulics, bar. */
    float bus_volts;                  /**< Power, V. */
    float nr;                         /**< Rotor speed, %. */
    bool on_ground;                   /**< Weight on wheels. */
    bool maint_sw;                    /**< Maintenance switch. */
    uint8_t eng_sw[HAL_ENGINES];      /**< Engine switches. */
    uint32_t buttons;                 /**< Buttons pressed. */
    hal_inceptors_t inc;              /**< Voted inceptors. */
    bool inc_ok;                      /**< Inceptors valid. */
    float act_pos[HAL_ACTS];          /**< Voted servo positions. */
    bool lvdt_ok;                     /**< Servo positions valid. */
    uint32_t cond_faults;             /**< This lane's conditioning detections (CF_*). */
    uint16_t nav_faults;              /**< Navigation and cross-lane detections (NF_*). */
    uint8_t tat_miscompare;           /**< Bit l: lane l's air temperature probe disagrees. */
    uint8_t cue_fault;                /**< Tactile cue faults (CUE_FLT_*, fcs_cue.h). */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t act[FCS_ACT_VIEW_BYTES];  /**< Actuators and MCE channels, serialised (fcs_act_pack_view). */
    fcs_fms_faults_t fms;             /**< Flight-management faults. */
    azos_u8 ccdl_rej[HAL_LANES][CCDL_CHANNELS]; /**< CCDL messages rejected recently, bit (1 << fcs_ccdl_result_t) per check, by sending lane and channel. */
} msg_fcs_status_t;

/** P1 to P2: engine monitoring. */
typedef struct {
    uint8_t state[HAL_ENGINES];       /**< fcs_eng_state_t. */
    bool overtemp[HAL_ENGINES];       /**< TOT above limit. */
    bool overtorque[HAL_ENGINES];     /**< Torque above limit. */
    bool n1_high[HAL_ENGINES];        /**< N1 above limit. */
    bool abort[HAL_ENGINES];          /**< Start aborted (MOTOR or ABORT). */
    uint8_t abort_reason[HAL_ENGINES]; /**< fcs_abort_t of the last start. */
    bool relight[HAL_ENGINES];        /**< Automatic relight in progress. */
    bool failed[HAL_ENGINES];         /**< Engine failure detected. */
    bool oei;                         /**< One engine inoperative. */
    float nr;                         /**< Rotor speed, %. */
    bool in_flight;                   /**< Airborne. */
    fcs_dt_status_t dt;               /**< Drive-train, oil and fuel detections and fuel state. */
} msg_eng_status_t;

/** P2 to P0: built-in-test and maintenance commands. */
typedef struct {
    uint8_t pbit;                  /**< fcs_bit_status_t of power-up BIT. */
    bool maint_active;             /**< Maintenance mode active. */
    bool rig_active;               /**< Rigging or IBIT drives the servos. */
    float rig[HAL_ACTS];           /**< Servo commands for rigging or IBIT. */
    bool aux_pump;                 /**< Run the electric hydraulic pump. */
    uint32_t reset_count;          /**< Increments on each accepted FCC reset. */
    bool force_disengage;          /**< IBIT engage test: open the relay. */
    uint8_t act_solo;              /**< IBIT channel test: only this lane's MCE channels engaged (0xFF: all). */
} msg_health_to_fcs_t;

/** P2 to P1: maintenance interlocks. */
typedef struct {
    bool inhibit_start;            /**< Maintenance mode: engine start inhibited. */
} msg_health_to_eng_t;

/** Telemetry from P0. */
typedef struct {
    uint8_t phase, law, pitch_mode, roll_mode, yaw_mode, heave_mode;  /**< Modes. */
    uint16_t ap;                       /**< Autopilot modes. */
    uint8_t lane_state;                /**< This lane's state. */
    uint8_t engaged;                   /**< Engaged lanes, bits. */
    uint8_t voted_out;                 /**< Voted-out lanes, bits. */
    uint8_t ccdl_ok;                   /**< Fresh CCDL links, bits. */
    uint8_t hover_phase;               /**< Automatic hover phase (fcs_hover_phase_t). */
    uint8_t pad;                       /**< Alignment. */
    fcs_nav_t nav;                     /**< Navigation solution. */
    hal_inceptors_t pilot;             /**< Voted inceptors. */
    float theta_cmd, phi_cmd, psi_ref, hdot_cmd, vx_cmd, vy_cmd, alt_ref; /**< Commands. */
    float axis[4];                     /**< Control-law axis outputs. */
    float servo_voted[HAL_ACTS];       /**< Voted servo commands. */
    float servo_lane[HAL_LANES][HAL_ACTS]; /**< Each lane's command before voting. */
    float miscompare[HAL_LANES];       /**< Largest difference from the vote per lane. */
    float sel[5];                      /**< Autopilot selections. */
    uint8_t sens_failed[SG_COUNT];     /**< Failed sensors per group, lane bits. */
    uint8_t act[FCS_ACT_VIEW_BYTES];   /**< Actuators and MCE channels, serialised (fcs_act_pack_view). */
    fcs_fms_tlm_t fms;                 /**< Flight management. */
} msg_tlm_fcs_t;

/** Telemetry from P1. */
typedef struct {
    uint8_t state[HAL_ENGINES];        /**< Engine states. */
    uint8_t sw[HAL_ENGINES];           /**< Switch positions. */
    float wf[HAL_ENGINES];             /**< Fuel demand. */
    float n1[HAL_ENGINES], tot[HAL_ENGINES], tq[HAL_ENGINES]; /**< Voted engine data. */
    float nr;                          /**< Rotor speed. */
    uint8_t abort_reason[HAL_ENGINES]; /**< fcs_abort_t of the last start. */
    uint8_t relights[HAL_ENGINES];     /**< Automatic relight attempts since power-up. */
    fcs_dt_tlm_t dt;                   /**< Drive train, engine oil and fuel. */
} msg_tlm_eng_t;

/** Largest number of crew-alerting messages shown at once. */
#define FCS_CAS_MAX 16u

/** Telemetry from P2. */
typedef struct {
    uint8_t n_cas;                  /**< Active messages. */
    uint8_t cas[FCS_CAS_MAX];       /**< Active messages, most severe first. */
    uint8_t pbit;                   /**< Power-up BIT status. */
    uint8_t ibit;                   /**< Initiated BIT status. */
    uint8_t ibit_progress;          /**< Initiated BIT progress, %. */
    uint8_t maint_active;           /**< Maintenance mode. */
    uint8_t rig_act;                /**< Actuator being rigged, or 0xFF. */
    uint8_t health;                 /**< fcs_health_t of this lane. */
    uint16_t faults_logged;         /**< Fault-log entries. */
    uint16_t faults_active;         /**< Faults currently active. */
    float rig_pos;                  /**< Rigging command. */
    uint16_t cas_unack;             /**< Bit i: cas[i] not yet acknowledged. */
    uint8_t master_warning;         /**< MASTER WARNING lamp on. */
    uint8_t master_caution;         /**< MASTER CAUTION lamp on. */
    uint8_t aural;                  /**< Aural alert: message number + 1, 0 for none. */
} msg_tlm_health_t;

/** Telemetry frame sent on the display data bus by P3. */
typedef struct {
    uint32_t magic;               /**< FCS_BUS_MAGIC. */
    uint32_t seq;                 /**< Frame counter. */
    uint8_t lane;                 /**< Sending lane. */
    uint8_t pad[3];               /**< Alignment. */
    msg_tlm_fcs_t fcs;            /**< From P0. */
    msg_tlm_eng_t eng;            /**< From P1. */
    msg_tlm_health_t health;      /**< From P2. */
    uint16_t cpu_pct10;           /**< Last minor-frame load, 0.1 %. */
    uint16_t cpu_max_pct10;       /**< Largest minor-frame load, 0.1 %. */
    uint16_t claw_us;             /**< Control-law process execution time, us. */
    uint16_t claw_max_us;         /**< Largest control-law execution time, us. */
    uint32_t overruns;            /**< Budget overruns, all processes. */
    uint32_t os_events;           /**< AZOS event-log entries. */
} fcs_bus_msg_t;

/** Marker of a telemetry frame. */
#define FCS_BUS_MAGIC 0x415A4F53u

/** Maintenance request or reply line. */
typedef struct {
    char text[HAL_MAINT_MAX]; /**< NUL-terminated text. */
} msg_maint_line_t;

/** Crew-alerting message definition. */
typedef struct {
    const char *text;       /**< Message text. */
    fcs_cas_level_t level;  /**< Level. */
} fcs_cas_def_t;

const fcs_cas_def_t *fcs_cas_table(void);

#endif /* FCS_TYPES_H */
