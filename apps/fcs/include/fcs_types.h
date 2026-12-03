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

#include "azos/azos_limits.h"
#include "azos/azos_types.h"
#include "fcs_core_params.h"
#include "fcs_dt_types.h"
#include "fcs_faults.h"
#include "fcs_fms.h"
#include "hal.h"

/** FCS software part number and version. */
#define FCS_VERSION "AZOS-FCS 1.1.0"

/* Frame timing (FCS_RATE_HZ, FCS_DT, FCS_FRAMES(), ...), physical constants and the sizes below
   are parameters: params/fcs_core.ini, generated into fcs_core_params.h. */

/* ---- Enumerations ---------------------------------------------------------------------- */

/** Flight phase. */
typedef enum {
    PH_POWER_UP = 0, PH_PBIT, PH_GROUND_OFF, PH_MAINTENANCE, PH_ENGINE_START, PH_GROUND_IDLE,
    PH_GROUND_RUN, PH_TAKEOFF, PH_HOVER, PH_FORWARD_FLIGHT, PH_LANDING, PH_AUTOROTATION,
    PH_SHUTDOWN, PH_PBIT_FAIL, PH_COUNT
} fcs_phase_t;

/** Control law. */
typedef enum { LAW_NORMAL = 0, LAW_DEGRADED, LAW_DIRECT, LAW_COUNT } fcs_law_t;

/** Pitch and roll axis modes. The autorotation flare is not a mode of its own: it keeps the
 *  pitch mode and bounds the pitch command (LLR-FCS-GUI-019). */
typedef enum {
    AX_GROUND = 0, AX_TRC, AX_ACAH, AX_SPEED, AX_ATTITUDE, AX_RATE, AX_DIRECT, AX_MAINT, AX_COUNT
} fcs_axis_mode_t;

/** Yaw axis modes. */
typedef enum { YAW_GROUND = 0, YAW_HDG_HOLD, YAW_RATE, YAW_COORD, YAW_DIRECT, YAW_COUNT } fcs_yaw_mode_t;

/** Heave (collective) axis modes. */
typedef enum { HV_GROUND = 0, HV_ALT_HOLD, HV_VSPEED, HV_NR_GOV, HV_DIRECT, HV_COUNT } fcs_heave_mode_t;

/** Autopilot modes (bits, in order). */
enum {
    AP_ALT = 1u, AP_HDG = AP_ALT << 1u, AP_SPD = AP_HDG << 1u, AP_NAV = AP_SPD << 1u,
    AP_HOVER = AP_NAV << 1u, AP_AUTO_TO = AP_HOVER << 1u, AP_AUTO_LAND = AP_AUTO_TO << 1u,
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
    CAS_OBSTACLE,      /**< Closer to an obstacle than PLN_PROX_D (FLT_FMS_PROXIMITY). */
    CAS_FMS_NO_PATH,   /**< No path round the obstacles for the loaded route. */
    CAS_FCS_GND_SPEED, /**< Forward-flight mode selected without air data (FLT_LAW_GND_SPEED). */
    /* Electrical power system (fcs_elec.c) */
    CAS_GEN1_DISCON, CAS_GEN2_DISCON, CAS_BUS1_OFF, CAS_BUS2_OFF, CAS_ESS_OFF, CAS_BATT_ONLY,
    CAS_BATT_LOW, CAS_BATT_DISCON, CAS_BATT_DISCH, CAS_BUS_TIE_OPEN,
    CAS_BELOW_MSA,     /**< In a mission, below the minimum safe altitude of the leg (FLT_FMS_BELOW_MSA). */
    CAS_TAIL_ROTOR,    /**< Tail rotor drive failure (FLT_TR_DRIVE_FAIL, FLT_TR_SPEED_LOW). */
    CAS_HOVER_UNAVAIL, /**< Tail rotor drive failed in flight: no hover modes. */
    CAS_AUTOROT_LAND,  /**< Engines at idle by the flight computers: automatic autorotative landing. */
    /* Backup control unit (docs/design/backup-fcs.md) */
    CAS_BACKUP_FCS,    /**< The backup control unit flies the aircraft (FLT_BACKUP_ACTIVE). */
    CAS_BACKUP_FAIL,   /**< The backup control unit is not heard: no backup (FLT_BACKUP_UNAVAIL). */
    CAS_DEST_FUEL,     /**< Fuel predicted at the destination below the final reserve (FLT_FMS_FUEL_DEST). */
    CAS_OBST_AHEAD,    /**< A sensed obstacle ahead, the FMS avoiding one or one left out of its map (FLT_VIS_AHEAD, latched). */
    CAS_VISION_FAIL,   /**< No valid sensed-obstacle report (FLT_VIS_FAIL). */
    /* Lane monitors (docs/design/lane-monitor.md) */
    CAS_MON_TRIP,      /**< A lane monitor has tripped: that lane is cut off (FLT_MON_TRIP). */
    CAS_MON_FAIL,      /**< A lane monitor is not able to check (FLT_MON_FAIL). */
    CAS_FMS_GA_STRAIGHT, /**< No go-around racetrack clear: straight ahead to a safe altitude, then hover (FLT_FMS_GA_STRAIGHT). */
    CAS_HGT_INVALID,   /**< Height above ground declared invalid: no radar tracks (FLT_HGT_INVALID). */
    CAS_LIDAR_FAIL,    /**< No valid sensed-obstacle report with the lidar (FLT_VIS_LIDAR). */
    /* Engine control units (docs/design/engine-control-units.md section 8.1) */
    CAS_ENG1_FUEL_REV, CAS_ENG2_FUEL_REV,         /**< The fuel metering unit is on its reversion governor (FLT_ECU_FUEL_REV). */
    CAS_ENG1_REV_FAIL, CAS_ENG2_REV_FAIL,         /**< The pre-flight test of the reversion failed (FLT_ECU_REV_FAIL). */
    CAS_ENG1_ECU, CAS_ENG2_ECU,                   /**< A channel of the unit lost, or the unit hears no lane (FLT_ECU_CHANNEL, FLT_ECU_NO_LANE). */
    CAS_ENG1_REV_UNTESTED, CAS_ENG2_REV_UNTESTED, /**< FLY selected on the ground without a tested reversion (FLT_ECU_REV_UNTESTED). */
    CAS_COUNT
} fcs_cas_t;

/** Lane-local conditioning detections (msg_fcs_status_t::cond_faults bits, in order). */
enum {
    CF_IMU_STATUS = 1u, CF_IMU_TEMP = CF_IMU_STATUS << 1u, CF_IMU_STUCK = CF_IMU_TEMP << 1u,
    CF_IMU_SELFTEST = CF_IMU_STUCK << 1u, CF_PRESS_RANGE = CF_IMU_SELFTEST << 1u,
    CF_PITOT_HEAT = CF_PRESS_RANGE << 1u, CF_TAT_HEAT = CF_PITOT_HEAT << 1u,
    CF_TAT_RANGE = CF_TAT_HEAT << 1u, CF_MAG_RANGE = CF_TAT_RANGE << 1u,
    CF_MAG_STUCK = CF_MAG_RANGE << 1u, CF_FILTER = CF_MAG_STUCK << 1u,
    CF_NOTCH_SCHED = CF_FILTER << 1u, CF_INCEPT_SPIKE = CF_NOTCH_SCHED << 1u
};

/** Navigation and cross-lane detections (msg_fcs_status_t::nav_faults bits, in order). */
enum {
    NF_AIRSPEED = 1u, NF_BARO_ALT = NF_AIRSPEED << 1u, NF_BARO_VS = NF_BARO_ALT << 1u,
    NF_HDG = NF_BARO_VS << 1u, NF_GNSS_REJECT = NF_HDG << 1u, NF_RESET = NF_GNSS_REJECT << 1u,
    NF_BTN_STUCK = NF_RESET << 1u,
    NF_LAW_GS = NF_BTN_STUCK << 1u, /**< Forward-flight mode selected without air data (ground speed less the last wind). */
    NF_HGT_NOREF = NF_LAW_GS << 1u, /**< Height above ground declared invalid: no radar tracks, no height without the radar. */
    NF_HGT_LOW = NF_HGT_NOREF << 1u /**< Height above ground declared invalid: no radar tracks, the height without the radar below FNP_RA_OOR_MIN. */
};

/** Detail of FLT_HGT_INVALID: why the height above ground is declared invalid. */
enum {
    HGT_WHY_NOREF = 1u, /**< No height without the radar (no flight plan, no ground learned). */
    HGT_WHY_LOW = HGT_WHY_NOREF + 1u /**< The height without the radar is below FNP_RA_OOR_MIN. */
};

/** Tail rotor drive monitor and response (ccdl_cmd_msg_t::tail, msg_fcs_status_t::tail,
 *  msg_tlm_fcs_t::tail bits, in order). */
enum {
    TLB_EV_SPD = 1u,                  /**< This lane: tail gearbox speed below the rotor speed (P1). */
    TLB_EV_YAW = TLB_EV_SPD << 1u,    /**< This lane: the yaw does not answer the tail rotor command. */
    TLB_DET = TLB_EV_YAW << 1u,       /**< This lane detects the drive failure. */
    TLB_FAIL = TLB_DET << 1u,         /**< Drive failure latched (voted across the lanes). */
    TLB_IDLE = TLB_FAIL << 1u,        /**< Engines commanded to idle: automatic autorotative landing. */
    TLB_NO_HOVER = TLB_IDLE << 1u,    /**< Airborne with the failure: HOVER, AUTO T/O and AUTO LAND to a hover not available. */
    TLB_SPD_ONLY = TLB_NO_HOVER << 1u /**< Speed evidence not confirmed by the yaw response (sensor suspected). */
};

/** Raw-sensor flags of a lane sensor message (ccdl_sensor_msg_t::raw_ok). */
enum { RAW_TAT_OK = 1u << 0 };

/* Serialised actuator data (fcs_act.c): one record of FCS_ACT_REC_BYTES per MCE channel, one of
   FCS_ACT_UNIT_BYTES per actuator (fcs_core_params.h). Byte layouts in
   docs/design/actuators-mce.md. */
/** CCDL: this lane's channel of each actuator. */
#define FCS_ACT_CCDL_BYTES (HAL_ACTS * FCS_ACT_REC_BYTES)
/** Status and telemetry: every channel and actuator as this lane sees them. */
#define FCS_ACT_VIEW_BYTES (HAL_ACTS * ((HAL_LANES * FCS_ACT_REC_BYTES) + FCS_ACT_UNIT_BYTES))

/* ---- Cross-channel data link messages -------------------------------------------------- */

/** CCDL channels. */
enum { CCDL_CH_SENSORS = 0, CCDL_CH_COMMANDS = 1, CCDL_CH_VISION = CCDL_CH_COMMANDS + 1, CCDL_CHANNELS = CCDL_CH_VISION + 1 };

/** Axis indices of fcs_claw_out_t::axis. */
enum { AXIS_COLL = 0, AXIS_LON, AXIS_LAT, AXIS_PED, AXIS_COUNT };
/** Integrator indices of fcs_claw_out_t::integ and ccdl_cmd_msg_t::integ. */
enum { INT_PITCH = 0, INT_ROLL, INT_YAW, INT_HEAVE, INT_COUNT };

/** Autopilot selections (ccdl_sensor_msg_t::sel, fcs_voted_t::sel, msg_tlm_fcs_t::sel). */
enum {
    SEL_HDG = 0, /**< Selected heading, rad. */
    SEL_ALT,     /**< Selected altitude, m. */
    SEL_SPD,     /**< Selected speed, m/s. */
    SEL_COUNT
};

/** Lane sensor message, broadcast at tick 0 of every minor frame (channel 0). In memory only:
    on the link it is serialised byte by byte by fcs_ccdl.c (docs/icd/avionics-buses.md). */
typedef struct {
    azos_u32 seq;                       /**< Sender's minor-frame counter. */
    azos_u8 lane;                       /**< Sender. */
    azos_u8 state;                      /**< Sender's fcs_lane_state_t. */
    azos_u16 valid;                     /**< Bit g set: group g read valid. */
    hal_imu_t imu;                      /**< IMU. */
    hal_ahrs_t ahrs;                    /**< AHRS. */
    hal_air_t air;                      /**< Air data. */
    hal_radalt_t radalt;                /**< Radar altimeter. */
    hal_gnss_t gnss;                    /**< GNSS. */
    hal_inceptors_t inc;                /**< Inceptors. */
    hal_rotor_t rotor;                  /**< Rotor speed. */
    hal_engine_sens_t eng[HAL_ENGINES]; /**< Engines. */
    hal_mag_t mag;                      /**< Magnetometer. */
    azos_f32 act_pos[HAL_ACTS];         /**< Servo LVDTs. */
    azos_f32 hyd[HAL_HYD];              /**< Hydraulic pressure. */
    azos_f32 bus_volts;                 /**< Sender's own supply voltage (the bus that feeds it), V. */
    azos_f32 sel[SEL_COUNT];            /**< Selected heading, altitude, speed. */
    hal_geo_t wp;                       /**< Selected waypoint, WGS-84. */
    azos_u32 buttons;                   /**< Buttons pressed this frame. */
    azos_u8 wow;                        /**< Weight on wheels. */
    azos_u8 eng_sw[HAL_ENGINES];        /**< Engine switches. */
    azos_u8 maint_sw;                   /**< Maintenance switch. */
    azos_u8 direct_sw;                  /**< Direct-law switch. */
    azos_u8 raw_ok;                     /**< RAW_* flags of raw values outside the sensor groups. */
    azos_u8 route_stat;                 /**< Sender's route validation (fcs_route_stat_t). */
    azos_u32 route_id;                  /**< Sender's latest route upload number. */
    azos_u32 route_crc;                 /**< Its CRC. */
} ccdl_sensor_msg_t;

/** Guidance states carried in the command message for equalisation (ccdl_cmd_msg_t::guid). */
enum {
    GEQ_VX_INT = 0, /**< Forward velocity-loop integrator. */
    GEQ_VY_INT,     /**< Lateral velocity-loop integrator. */
    GEQ_VX_CMD,     /**< Forward velocity command. */
    GEQ_VY_CMD,     /**< Lateral velocity command. */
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
    azos_u32 seq;                /**< Sender's minor-frame counter. */
    azos_u8 lane;                /**< Sender. */
    azos_u8 state;               /**< Sender's fcs_lane_state_t. */
    azos_u8 engaged;             /**< Sender's servo outputs engaged. */
    azos_u8 vote_out;            /**< Bit l set: sender votes lane l failed. */
    azos_u8 phase;               /**< Sender's flight phase. */
    azos_u8 law;                 /**< Sender's control law. */
    azos_u16 ap;                 /**< Sender's autopilot modes. */
    azos_f32 servo[HAL_ACTS];    /**< Sender's own servo commands before voting. */
    azos_f32 integ[INT_COUNT];   /**< Sender's control-law integrators (INT_*). */
    azos_f32 guid[GEQ_COUNT];    /**< Sender's guidance states (GEQ_*). */
    hal_geo_t pos_ref;           /**< Sender's position-hold reference, WGS-84. */
    azos_u8 cue_src;             /**< Sender's shaker sources (HAL_CUE_SRC_*). */
    azos_u8 cue_flags;           /**< Sender's cue flags (CUE_FLAG_*, fcs_cue.h). */
    azos_u8 cue_stop;            /**< Sender's soft-stop limit (HAL_CUE_STOP_*). */
    azos_f32 cue[CUE_V_COUNT];   /**< Sender's tactile cues before voting (CUE_V_*). */
    azos_u8 act[FCS_ACT_CCDL_BYTES]; /**< Sender's MCE channels, serialised (fcs_act_pack_ccdl). */
    azos_u32 fms_route_id;       /**< Sender's active (loaded) route upload number, 0 for none. */
    azos_u32 fms_route_crc;      /**< Its CRC. */
    azos_u8 fms_leg;             /**< Sender's active waypoint. */
    azos_u8 fms_phase;           /**< Sender's mission phase (fcs_fms_phase_t). */
    azos_u32 fms_obst_id;        /**< Sender's latest obstacle list upload number, 0 for none. */
    azos_u32 fms_obst_crc;       /**< Its CRC. */
    azos_u8 fms_obst_stat;       /**< Its check by the sender (obst_icd_result_t, 0: valid). */
    azos_u32 fms_path_crc;       /**< CRC of the sender's path flown, 0 for none. */
    azos_u8 tail;                /**< Sender's tail rotor drive monitor and response (TLB_*). */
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
    azos_f32 nr;                         /**< Rotor speed, %. */
    hal_engine_sens_t eng[HAL_ENGINES];  /**< Engines. */
    hal_mag_t mag;                       /**< Magnetometer, nT. */
    azos_f32 act_pos[HAL_ACTS];          /**< Servo positions. */
    azos_f32 hyd[HAL_HYD];               /**< Hydraulics, bar. */
    azos_f32 bus_volts;                  /**< This lane's own supply voltage, V (not voted: each lane has its own bus). */
    azos_f32 sel[SEL_COUNT];             /**< Autopilot selections (SEL_*). */
    hal_geo_t wp;                        /**< Selected waypoint, WGS-84 (voted). */
    azos_f32 gnss_n, gnss_e;             /**< Voted GNSS position north and east of the navigation
                                              anchor (fcs_navf_t::anchor), m. */
    azos_u32 buttons;                    /**< Buttons pressed (majority). */
    azos_bool ok[SG_COUNT];              /**< At least one valid source. */
    azos_u8 n_src[SG_COUNT];             /**< Number of sources used. */
    azos_bool wow;                       /**< Weight on wheels (majority). */
    azos_u8 eng_sw[HAL_ENGINES];         /**< Engine switches (majority). */
    azos_bool maint_sw;                  /**< Maintenance switch (majority). */
    azos_bool direct_sw;                 /**< Direct-law switch (majority). */
} fcs_voted_t;

/** Voted switches taken only when steady (fcs_vote.c settle, docs/design/robustness.md). */
typedef enum {
    SET_WOW = 0,  /**< Weight on wheels. */
    SET_MAINT,    /**< Maintenance switch. */
    SET_DIRECT,   /**< DIRECT LAW switch. */
    SET_ENG1,     /**< Engine 1 switch. */
    SET_ENG2,     /**< Engine 2 switch. */
    SET_COUNT
} fcs_settle_id_t;

/** Debounce of one voted switch: a new value is taken once it has been steady. */
typedef struct {
    azos_u8 out;     /**< Value taken. */
    azos_u8 cand;    /**< New value being confirmed. */
    azos_u8 n;       /**< Frames it has been steady. */
    azos_u8 started; /**< 1 once the first vote has been taken as it is. */
} fcs_settle_t;

/** Stage of the automatic autorotative landing (fcs_arl_t::stage). */
typedef enum {
    ARL_OFF = 0, /**< Not in autorotation (or not in NORMAL law). */
    ARL_GLIDE,   /**< Glide at the glide airspeed, the collective governing rotor speed. */
    ARL_FLARE,   /**< Flare: nose up to lose ground speed and rate of descent. */
    ARL_LEVEL,   /**< Landing attitude, the cushion profile to touchdown. */
    ARL_STAGE_COUNT
} fcs_arl_stage_t;

/** Automatic autorotative landing (guidance state, partition P0). */
typedef struct {
    azos_u8 stage;      /**< fcs_arl_stage_t. */
    azos_bool cushion;  /**< The collective follows the cushion profile. */
    azos_bool flared;   /**< A flare was flown (forward-flight landing). */
    azos_f32 floor;     /**< Height at which the cushion profile ends for now (the flare is flown above it), m. */
    azos_f32 c0;        /**< Collective when the cushion began. */
    azos_f32 integ;     /**< Cushion integral, collective. */
    azos_f32 theta;     /**< Pitch command of the flare and the landing attitude, rad. */
    azos_f32 v_glide;   /**< Airspeed target of the glide, m/s. */
    azos_bool slide;    /**< On the skids after the landing and still sliding: attitude held level. */
    azos_u16 slide_n;   /**< Frames of the slide. */
} fcs_arl_t;

/** Source of the height above ground. */
typedef enum {
    AGL_NONE = 0, /**< No estimate: radar out of range, no flight plan, nothing learned. */
    AGL_RADAR,    /**< Radar altimeter. */
    AGL_PLAN,     /**< Altitude minus the flight-plan aerodrome elevation. */
    AGL_HELD,     /**< Altitude minus the last ground elevation learned from the radar. */
    AGL_INVALID,  /**< Declared invalid (LLR-FCS-NAV-351): no radar tracks and the height without
                       the radar does not confirm the radars out of range. */
    AGL_SRC_COUNT
} fcs_agl_src_t;

/** Navigation solution. */
typedef struct {
    azos_f32 phi, theta, psi; /**< Attitude, rad. */
    azos_f32 p, q, r;        /**< Body rates, rad/s. */
    azos_f32 vn, ve, vd;     /**< Ground velocity along true north, east and down, m/s. */
    azos_f32 vx, vy;         /**< Ground velocity in the heading frame (forward, right), m/s. */
    azos_f32 gs;             /**< Ground speed, m/s. */
    hal_geo_t pos;           /**< Position, WGS-84 (position codes). */
    azos_f32 pos_n, pos_e;   /**< Position north and east of the navigation anchor, m (the anchor
                                  follows the aircraft: use pos). */
    azos_f32 alt;            /**< Altitude, m. */
    azos_f32 hdot;           /**< Vertical speed, m/s up. */
    azos_f32 agl;            /**< Height above ground, m (0 when agl_ok is false). */
    azos_f32 ra;             /**< Radar height, m (0 when ra_ok is false). */
    azos_f32 gnd_elev;       /**< Ground elevation learned from the radar altimeter, m MSL. */
    azos_u8 agl_src;         /**< Source of the height above ground (fcs_agl_src_t). */
    azos_f32 ias;            /**< Airspeed, m/s. */
    azos_f32 nz;             /**< Normal load factor, g. */
    azos_f32 ay;             /**< Lateral specific force, body y (right), m/s^2. */
    azos_f32 tas;            /**< True airspeed from the air data, m/s. */
    azos_f32 oat;            /**< Outside (static) air temperature, deg C. */
    azos_f32 dens_alt;       /**< Density altitude, m. */
    azos_f32 wind_n, wind_e; /**< Estimated wind (air mass velocity), m/s. */
    azos_f32 beta;           /**< Estimated sideslip, rad: positive with the relative wind from the right (0 when beta_ok is false). */
    azos_f32 beta_ay;        /**< Sideslip measured from the side-force balance, rad (0 without confidence). */
    azos_f32 mag_hdg;        /**< True heading from the magnetometers (tilt-compensated), rad. */
    azos_bool tas_ok;        /**< True airspeed, temperature and density altitude valid. */
    azos_bool beta_ok;       /**< Sideslip estimate valid. */
    azos_bool mag_ok;        /**< Magnetic heading valid. */
    azos_bool ias_unrel;     /**< Airspeed declared unreliable (synthetic airspeed in ias). */
    azos_bool baro_unrel;    /**< Pressure altitude declared unreliable. */
    azos_bool att_ok;        /**< Attitude and rates valid. */
    azos_bool rate_ok;       /**< Rates valid. */
    azos_bool vel_ok;        /**< Velocity and position valid. */
    azos_bool alt_ok;        /**< Altitude and vertical speed valid. */
    azos_bool agl_ok;        /**< Height valid. */
    azos_bool ra_ok;         /**< Radar height valid and within the radar's range. */
    azos_bool gnd_ok;        /**< Ground elevation learned since power-up. */
    azos_bool ra_oor;        /**< A radar altimeter without computed data is not failed
                                  (LLR-FCS-NAV-136): in flight, with no other radar tracking
                                  below FNP_RA_OOR_MIN. */
    azos_bool hgt_inv;       /**< Height above ground declared invalid (LLR-FCS-NAV-351). */
    azos_u8 ra_nt;           /**< Bit per lane: its radar altimeter has no track while the height
                                  without the radar is valid and below FNP_RA_OOR_MIN, the height
                                  declared invalid (LLR-FCS-NAV-352): for the fault log. */
} fcs_nav_t;

/** Outer-loop commands to the control law. */
typedef struct {
    fcs_law_t law;                  /**< Active law. */
    fcs_axis_mode_t pitch_mode;     /**< Pitch mode. */
    fcs_axis_mode_t roll_mode;      /**< Roll mode. */
    fcs_yaw_mode_t yaw_mode;        /**< Yaw mode. */
    fcs_heave_mode_t heave_mode;    /**< Heave mode. */
    azos_f32 theta_cmd, phi_cmd;    /**< Attitude commands, rad. */
    azos_f32 p_cmd, q_cmd;          /**< Rate commands (degraded law), rad/s. */
    azos_f32 r_cmd;                 /**< Yaw-rate command, rad/s. */
    azos_f32 hdot_cmd;              /**< Vertical-speed command, m/s up. */
    azos_f32 coll_max;              /**< Collective limit from protections, 0..1. */
    azos_f32 coll_bias;             /**< Pilot cushion collective in autorotation, 0..1. */
    azos_f32 vx_cmd, vy_cmd;        /**< Velocity commands, m/s. */
    azos_f32 psi_ref;               /**< Heading reference, rad. */
    azos_f32 alt_ref;               /**< Altitude reference, m. */
} fcs_guid_t;

/** Input of the dissimilar control-law implementations. */
typedef struct {
    fcs_law_t law;                  /**< Active law. */
    fcs_heave_mode_t heave_mode;    /**< Heave mode. */
    azos_bool on_ground;            /**< Weight on wheels. */
    azos_bool rates_ok;             /**< Body rates valid (direct-law damping). */
    azos_bool rig_active;           /**< Maintenance rigging drives the servos. */
    azos_f32 theta, phi;            /**< Measured attitude, rad. */
    azos_f32 p, q, r;               /**< Measured rates, rad/s. */
    azos_f32 hdot;                  /**< Measured vertical speed, m/s up. */
    azos_f32 nr;                    /**< Rotor speed, %. */
    azos_f32 theta_cmd, phi_cmd;    /**< Attitude commands, rad. */
    azos_f32 p_cmd, q_cmd, r_cmd;   /**< Rate commands, rad/s. */
    azos_f32 hdot_cmd;              /**< Vertical-speed command, m/s. */
    azos_f32 stick_lon, stick_lat;  /**< Pilot cyclic, -1..1. */
    azos_f32 pedal;                 /**< Pilot pedals, -1..1. */
    azos_f32 lever;                 /**< Pilot collective lever, 0..1. */
    azos_f32 coll_max;              /**< Collective limit, 0..1. */
    azos_f32 coll_bias;             /**< Collective added in NR governing, 0..1. */
    azos_f32 rig[HAL_ACTS];         /**< Rigging servo commands. */
    azos_bool yaw_off;              /**< Tail rotor drive failed: no yaw loop, tail servo at mid-travel. */
} fcs_claw_in_t;

/** Real inputs of the control law, in the order they are checked for a finite value
    (fcs_control.c; detail of FLT_CLAW_INPUT_NAN, msg_fcs_status_t::in_nan less one). */
typedef enum {
    CLI_THETA = 0,  /**< Measured pitch attitude. */
    CLI_PHI,        /**< Measured roll attitude. */
    CLI_P,          /**< Measured roll rate. */
    CLI_Q,          /**< Measured pitch rate. */
    CLI_R,          /**< Measured yaw rate. */
    CLI_HDOT,       /**< Measured vertical speed. */
    CLI_NR,         /**< Rotor speed. */
    CLI_THETA_CMD,  /**< Pitch attitude command of the guidance. */
    CLI_PHI_CMD,    /**< Roll attitude command of the guidance. */
    CLI_P_CMD,      /**< Roll-rate command. */
    CLI_Q_CMD,      /**< Pitch-rate command. */
    CLI_R_CMD,      /**< Yaw-rate command. */
    CLI_HDOT_CMD,   /**< Vertical-speed command. */
    CLI_STICK_LON,  /**< Longitudinal cyclic. */
    CLI_STICK_LAT,  /**< Lateral cyclic. */
    CLI_PEDAL,      /**< Pedals. */
    CLI_LEVER,      /**< Collective lever. */
    CLI_COLL_MAX,   /**< Collective limit of the protections. */
    CLI_COLL_BIAS,  /**< Collective bias of the autorotation. */
    CLI_RIG,        /**< A rigging servo command. */
    CLI_COUNT
} fcs_claw_input_t;

/** Output of a control-law implementation. */
typedef struct {
    azos_f32 axis[AXIS_COUNT];  /**< Collective 0..1, longitudinal, lateral, pedal -1..1. */
    azos_f32 servo[HAL_ACTS];   /**< Mixed servo commands, -1..1. */
    azos_f32 integ[INT_COUNT];  /**< Integrators: pitch, roll, yaw, heave. */
} fcs_claw_out_t;

/** A control-law implementation. */
typedef struct {
    const azos_char *name;                                                  /**< Description. */
    void (*init)(void *state);                                              /**< Reset all states. */
    void (*step)(void *state, const fcs_claw_in_t *in, fcs_claw_out_t *out); /**< One step. */
    void (*equalize)(void *state, const azos_f32 integ[INT_COUNT]);         /**< Set integrators. */
} fcs_claw_ops_t;

/* ---- Inter-partition port messages ------------------------------------------------------- */

/** P0 to P1: data for engine control. */
typedef struct {
    hal_engine_sens_t eng[HAL_ENGINES]; /**< Voted engine sensors. */
    azos_bool eng_ok[HAL_ENGINES];      /**< Engine sensors valid. */
    azos_u8 eng_sw[HAL_ENGINES];        /**< Engine switches. */
    azos_f32 nr;                        /**< Rotor speed, %. */
    azos_bool nr_ok;                    /**< Rotor speed valid. */
    azos_f32 coll;                      /**< Collective output, 0..1 (anticipation). */
    azos_bool on_ground;                /**< Weight on wheels. */
    azos_u8 phase;                      /**< Flight phase. */
    azos_bool idle_req;                 /**< Automatic autorotative landing: engines at FLY to IDLE. */
} msg_fcs_to_eng_t;

/** P1 to P0: engine state for the flight phase and protections. */
typedef struct {
    azos_u8 state[HAL_ENGINES];  /**< fcs_eng_state_t per engine. */
    azos_bool all_out;           /**< No engine is delivering power. */
    azos_bool oei;               /**< One engine inoperative in flight. */
    azos_f32 tq_margin;          /**< Smallest torque margin to the active limit, %. */
    azos_bool any_running;       /**< At least one engine starting, relighting or running. */
    azos_bool any_starting;      /**< At least one engine in CRANK, LIGHTOFF or ACCEL. */
    fcs_fuel_state_t fuel;       /**< Fuel on board, burn and endurance (flight management). */
    azos_f32 tot_margin;         /**< Smallest TOT margin to the active limit, deg C (0: none delivers). */
    azos_f32 n1_margin;          /**< Smallest N1 margin to the active limit, % (0: none delivers). */
    azos_bool tr_spd_ok;         /**< Tail gearbox speed monitored: transmission sensors valid and in range, rotor driven. */
    azos_bool tr_spd_low;        /**< Tail gearbox speed below the rotor speed, confirmed (DTS_TR_SPEED). */
    azos_bool unit_limits;       /**< Every engine delivering power is controlled by its engine control unit (its limits are the unit's topping loops). */
} msg_eng_to_fcs_t;

/** P0 to P2: monitor results for fault management. */
typedef struct {
    azos_u32 seq;                     /**< Minor-frame counter. */
    azos_u8 lane;                     /**< This lane. */
    azos_u8 phase;                    /**< Flight phase. */
    azos_u8 law;                      /**< Control law from the sensor state (latched). */
    azos_u8 law_active;               /**< Control law in use (pilot direct-law selection included). */
    azos_u16 ap;                      /**< Autopilot modes. */
    azos_bool ap_disc;                /**< Autopilot disconnect annunciation. */
    azos_u8 sens_failed[SG_COUNT];    /**< Bit l: lane l's sensor in this group failed (latched). */
    azos_u8 sens_invalid[SG_COUNT];   /**< Bit l: lane l has reported this group invalid for its persistence time. */
    azos_u8 sens_invalid_now[SG_COUNT]; /**< Bit l: lane l reports this group invalid now. */
    azos_u8 in_failed[IN_COUNT];      /**< Bit l: lane l's input (fcs_input_t) failed (latched). */
    azos_bool group_ok[SG_COUNT];     /**< Group has a valid voted value. */
    azos_u8 ccdl_ok;                  /**< Bit l: messages from lane l fresh and intact. */
    azos_u8 engaged;                  /**< Bit l: lane l engaged. */
    azos_u8 voted_out;                /**< Bit l: lane l voted out. */
    azos_u8 lane_states[HAL_LANES];   /**< Lane states as reported. */
    azos_bool own_wrap_fault;         /**< This lane's output stage failed its wrap-around. */
    azos_bool own_miscompare;         /**< This lane's command differed from the vote. */
    azos_u8 ballot;                   /**< Bit l: this lane votes lane l failed now (one ballot; two vote a lane out). */
    azos_u8 cmd_nan;                  /**< Bit l: lane l's command message held a value that is not finite (since the last FCC reset). */
    azos_u8 in_nan;                   /**< 1 + fcs_claw_input_t of the first control-law input of this lane found not finite since the last FCC reset, 0 for none. */
    azos_f32 act_err[HAL_ACTS];       /**< Servo position minus voted command. */
    azos_f32 hyd[HAL_HYD];            /**< Hydraulics, bar. */
    azos_f32 bus_volts;               /**< This lane's supply voltage, V. */
    azos_f32 bus_lane[HAL_LANES];     /**< Supply voltage of each lane, V (0 for a lane without a fresh message). */
    azos_u8 bus_fresh;                /**< Bit l: bus_lane[l] is from a fresh message. */
    azos_u8 pwr_state;                /**< This lane's supply state (fcs_pwr_state_t). */
    azos_u8 pwr_away;                 /**< Bit l: lane l announced its power-down and has not rejoined. */
    azos_u8 pwr_rejoins[HAL_LANES];   /**< Rejoins of each lane after an announced power-down. */
    azos_bool backup_active;          /**< An own MCE channel is in backup mode: the backup control unit flies. */
    azos_bool backup_link;            /**< An own MCE channel hears the backup control unit. */
    azos_bool backup_known;           /**< A fresh status of an own MCE channel says so. */
    azos_u16 pwr_interrupts;          /**< Supply interrupts this lane rode through since start. */
    azos_u16 pwr_last_frames;         /**< Length of the last one, frames. */
    azos_f32 nr;                      /**< Rotor speed, %. */
    azos_bool on_ground;              /**< Weight on wheels. */
    azos_bool maint_sw;               /**< Maintenance switch. */
    azos_u8 eng_sw[HAL_ENGINES];      /**< Engine switches. */
    azos_u32 buttons;                 /**< Buttons pressed. */
    hal_inceptors_t inc;              /**< Voted inceptors. */
    azos_bool inc_ok;                 /**< Inceptors valid. */
    azos_f32 act_pos[HAL_ACTS];       /**< Voted servo positions. */
    azos_bool lvdt_ok;                /**< Servo positions valid. */
    azos_u32 cond_faults;             /**< This lane's conditioning detections (CF_*). */
    azos_u16 nav_faults;              /**< Navigation and cross-lane detections (NF_*). */
    azos_u8 ra_notrack;               /**< Bit l: lane l's radar altimeter has no track low down (fcs_nav_t::ra_nt). */
    azos_u8 tat_miscompare;          /**< Bit l: lane l's air temperature probe disagrees. */
    azos_u8 cue_fault;                /**< Tactile cue faults (CUE_FLT_*, fcs_cue.h). */
    azos_u8 act[FCS_ACT_VIEW_BYTES];  /**< Actuators and MCE channels, serialised (fcs_act_pack_view). */
    fcs_fms_faults_t fms;             /**< Flight-management faults. */
    azos_u8 ccdl_rej[HAL_LANES][CCDL_CHANNELS]; /**< CCDL messages rejected recently, bit (1 << fcs_ccdl_result_t) per check, by sending lane and channel. */
    azos_u8 tail;                     /**< Tail rotor drive monitor and response (TLB_*). */
    fcs_vis_faults_t vis;             /**< Faults of the vision use (fcs_vis.c). */
} msg_fcs_status_t;

/** An engine control unit as partition P1 sees it (msg_eng_status_t::ecu bits, in order). */
enum {
    EUB_HEARD = 1u,                    /**< A channel of the unit sends a valid status. */
    EUB_FUEL_REV = EUB_HEARD << 1u,    /**< The fuel metering unit is on its reversion governor. */
    EUB_REV_FAIL = EUB_FUEL_REV << 1u, /**< The pre-flight test of the reversion failed (on the ground). */
    EUB_CHANNEL = EUB_REV_FAIL << 1u,  /**< A channel of the unit is not healthy or not heard. */
    EUB_NO_LANE = EUB_CHANNEL << 1u,   /**< The channel in control hears no lane. */
    EUB_UNTESTED = EUB_NO_LANE << 1u,  /**< FLY selected on the ground and no test passed since the unit's power-up. */
    EUB_TEST = EUB_UNTESTED << 1u      /**< The reversion test runs and its hold-off is in use. */
};

/** P1 to P2: engine monitoring. */
typedef struct {
    azos_u8 state[HAL_ENGINES];       /**< fcs_eng_state_t. */
    azos_bool overtemp[HAL_ENGINES];  /**< TOT above limit. */
    azos_bool overtorque[HAL_ENGINES]; /**< Torque above limit. */
    azos_bool n1_high[HAL_ENGINES];   /**< N1 above limit. */
    azos_bool abort[HAL_ENGINES];     /**< Start aborted (MOTOR or ABORT). */
    azos_u8 abort_reason[HAL_ENGINES]; /**< fcs_abort_t of the last start. */
    azos_bool relight[HAL_ENGINES];   /**< Automatic relight in progress. */
    azos_bool failed[HAL_ENGINES];    /**< Engine failure detected. */
    azos_bool oei;                    /**< One engine inoperative. */
    azos_f32 nr;                      /**< Rotor speed, %. */
    azos_bool in_flight;              /**< Airborne. */
    azos_u8 ecu[HAL_ENGINES];         /**< The engine control units (EUB_*). */
    fcs_dt_status_t dt;               /**< Drive-train, oil and fuel detections and fuel state. */
} msg_eng_status_t;

/** P2 to P0: built-in-test and maintenance commands. */
typedef struct {
    azos_u8 pbit;                  /**< fcs_bit_status_t of power-up BIT. */
    azos_bool maint_active;        /**< Maintenance mode active. */
    azos_bool rig_active;          /**< Rigging or IBIT drives the servos. */
    azos_f32 rig[HAL_ACTS];        /**< Servo commands for rigging or IBIT. */
    azos_bool aux_pump;            /**< Run the electric hydraulic pump. */
    azos_u32 reset_count;          /**< Increments on each accepted FCC reset. */
    azos_bool force_disengage;     /**< IBIT engage test: open the relay. */
    azos_u8 act_solo;              /**< IBIT channel test: only this lane's MCE channels engaged (0xFF: all). */
} msg_health_to_fcs_t;

/** P2 to P1: maintenance interlocks. */
typedef struct {
    azos_bool inhibit_start;       /**< Maintenance mode: engine start inhibited. */
} msg_health_to_eng_t;

/** Telemetry from P0. */
typedef struct {
    azos_u8 phase, law, pitch_mode, roll_mode, yaw_mode, heave_mode;  /**< Modes. */
    azos_u16 ap;                       /**< Autopilot modes. */
    azos_u8 lane_state;                /**< This lane's state. */
    azos_u8 engaged;                   /**< Engaged lanes, bits. */
    azos_u8 voted_out;                 /**< Voted-out lanes, bits. */
    azos_u8 ccdl_ok;                   /**< Fresh CCDL links, bits. */
    azos_u8 hover_phase;               /**< Automatic hover phase (fcs_hover_phase_t). */
    azos_u8 tail;                      /**< Tail rotor drive monitor and response (TLB_*). */
    fcs_nav_t nav;                     /**< Navigation solution. */
    hal_inceptors_t pilot;             /**< Voted inceptors. */
    azos_f32 theta_cmd, phi_cmd, psi_ref, hdot_cmd, vx_cmd, vy_cmd, alt_ref; /**< Commands. */
    azos_f32 axis[AXIS_COUNT];         /**< Control-law axis outputs. */
    azos_f32 servo_voted[HAL_ACTS];    /**< Voted servo commands. */
    azos_f32 servo_lane[HAL_LANES][HAL_ACTS]; /**< Each lane's command before voting. */
    azos_f32 miscompare[HAL_LANES];    /**< Largest difference from the vote per lane. */
    azos_f32 sel[SEL_COUNT];           /**< Autopilot selections. */
    azos_u8 sens_failed[SG_COUNT];     /**< Failed sensors per group, lane bits. */
    azos_u8 act[FCS_ACT_VIEW_BYTES];   /**< Actuators and MCE channels, serialised (fcs_act_pack_view). */
    fcs_fms_tlm_t fms;                 /**< Flight management. */
    azos_f32 bus_lane[HAL_LANES];      /**< Supply voltage of each lane, V (0 without a fresh message). */
    azos_u8 pwr_state;                 /**< This lane's supply state (fcs_pwr_state_t). */
    azos_u8 pwr_away;                  /**< Lanes away after announcing their power-down, bits. */
    azos_u16 pwr_interrupts;           /**< Supply interrupts this lane rode through since start. */
    azos_u8 arl_stage;                 /**< Automatic autorotative landing stage (fcs_arl_stage_t). */
    azos_u8 backup;                    /**< Bit 0: backup mode seen on an own MCE channel; bit 1: backup link heard. */
    fcs_vis_tlm_t vis;                 /**< Sensed obstacles kept: summary and one of them per frame (fcs_vis_tlm). */
} msg_tlm_fcs_t;

/** Telemetry from P1. */
typedef struct {
    azos_u8 state[HAL_ENGINES];        /**< Engine states. */
    azos_u8 sw[HAL_ENGINES];           /**< Switch positions. */
    azos_f32 wf[HAL_ENGINES];          /**< Fuel demand. */
    azos_f32 n1[HAL_ENGINES], tot[HAL_ENGINES], tq[HAL_ENGINES]; /**< Voted engine data. */
    azos_f32 nr;                       /**< Rotor speed. */
    azos_u8 abort_reason[HAL_ENGINES]; /**< fcs_abort_t of the last start. */
    azos_u8 relights[HAL_ENGINES];     /**< Automatic relight attempts since power-up. */
    fcs_dt_tlm_t dt;                   /**< Drive train, engine oil and fuel. */
} msg_tlm_eng_t;

/** Electrical power system as P2 monitors it (msg_tlm_health_t::elec, fcs_elec.c). */
typedef struct {
    hal_elec_t d;             /**< Last valid data of the electrical power monitor. */
    azos_f32 endurance_min;   /**< Battery endurance, min (negative: the battery is not the only source). */
    azos_u16 det;             /**< Bit m: monitor m (fcs_elec_mon_t, fcs_elec.h) confirmed. */
    azos_u8 ok;               /**< The data are valid. */
    azos_u8 pad;              /**< Alignment (zero). */
} fcs_elec_tlm_t;

/* Largest number of crew-alerting messages shown at once: FCS_CAS_MAX (fcs_core_params.h). */

/** Telemetry from P2. */
typedef struct {
    azos_u8 n_cas;                  /**< Active messages. */
    azos_u8 cas[FCS_CAS_MAX];       /**< Active messages, most severe first. */
    azos_u8 pbit;                   /**< Power-up BIT status. */
    azos_u8 ibit;                   /**< Initiated BIT status. */
    azos_u8 ibit_progress;          /**< Initiated BIT progress, %. */
    azos_u8 maint_active;           /**< Maintenance mode. */
    azos_u8 rig_act;                /**< Actuator being rigged, or 0xFF. */
    azos_u8 health;                 /**< fcs_health_t of this lane. */
    azos_u16 faults_logged;         /**< Fault-log entries. */
    azos_u16 faults_active;         /**< Faults currently active. */
    azos_f32 rig_pos;               /**< Rigging command. */
    azos_u16 cas_unack;             /**< Bit i: cas[i] not yet acknowledged. */
    azos_u8 master_warning;         /**< MASTER WARNING lamp on. */
    azos_u8 master_caution;         /**< MASTER CAUTION lamp on. */
    azos_u8 aural;                  /**< Aural alert: message number + 1, 0 for none. */
    fcs_elec_tlm_t elec;            /**< Electrical power system. */
} msg_tlm_health_t;

/** Telemetry frame sent on the display data bus by P3. */
typedef struct {
    azos_u32 magic;               /**< FCS_BUS_MAGIC (fcs_core_params.h). */
    azos_u32 seq;                 /**< Frame counter. */
    azos_u8 lane;                 /**< Sending lane. */
    azos_u8 pad[FCS_BUS_PAD_BYTES]; /**< Alignment. */
    msg_tlm_fcs_t fcs;            /**< From P0. */
    msg_tlm_eng_t eng;            /**< From P1. */
    msg_tlm_health_t health;      /**< From P2. */
    azos_u16 cpu_pct10;           /**< Last minor-frame load, 0.1 %. */
    azos_u16 cpu_max_pct10;       /**< Largest minor-frame load, 0.1 %. */
    azos_u16 claw_us;             /**< Control-law process execution time, us. */
    azos_u16 claw_max_us;         /**< Largest control-law execution time, us. */
    azos_u32 overruns;            /**< Budget overruns, all processes. */
    azos_u32 os_events;           /**< AZOS event-log entries. */
} fcs_bus_msg_t;

/** Maintenance request or reply line. */
typedef struct {
    azos_char text[HAL_MAINT_MAX]; /**< NUL-terminated text. */
} msg_maint_line_t;

/** Crew-alerting message definition. */
typedef struct {
    const azos_char *text;  /**< Message text. */
    fcs_cas_level_t level;  /**< Level. */
} fcs_cas_def_t;

const fcs_cas_def_t *fcs_cas_table(void);

#endif /* FCS_TYPES_H */
