/**
 * @file hal.h
 * @brief Hardware abstraction layer of the flight control computer.
 *
 * The application reaches every device through one table of operations (::hal_ops_t) and
 * a context pointer, bundled in ::hal_t. Nothing in the application includes a board,
 * processor or simulator header, so the same application runs on any platform that
 * provides a hal_ops_t:
 *
 * - hal/sitl  : the software-in-the-loop simulator (three lanes in one process).
 * - hal/bench : a stand-alone bench HAL with fixed stimuli, used on the Cortex-M4 target.
 *
 * Units: SI, angles in radians, rates in rad/s, accelerations in m/s^2, heights in metres
 * up, engine values in percent and degrees Celsius. Pilot inceptors and servo positions are
 * normalised (stick, pedal and servo -1..1; collective lever 0..1). Requirements:
 * HLR-HAL-* in docs/do178c/SRS-HLR.md.
 */
#ifndef HAL_H
#define HAL_H

#include "azos/azos_types.h"
#include "hal_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The dimensions of the interface (HAL_LANES, HAL_ACTS, HAL_ENGINES, HAL_HYD, HAL_FUEL_TANKS,
   HAL_NVM_SIZE, HAL_CCDL_MAX, HAL_CCDL_CHANNELS, HAL_BUS_MAX, HAL_MAINT_MAX, HAL_ROUTE_MAX,
   HAL_OBST_MAX) are parameters: hal_params.h, generated from params/hal.ini. */

/** Actuator indices. */
enum {
    HAL_ACT_FWD = 0, /**< Swashplate forward servo. */
    HAL_ACT_LEFT,    /**< Swashplate left servo. */
    HAL_ACT_RIGHT,   /**< Swashplate right servo. */
    HAL_ACT_TAIL     /**< Tail-rotor pitch servo. */
};

/** Fuel tank indices of hal_fuel_t::qty. Supply tank 1 feeds engine 1, supply tank 2 engine 2. */
enum {
    HAL_TANK_MAIN = 0, /**< Main tank: transfer pumps feed the supply tanks from it. */
    HAL_TANK_SUPPLY1,  /**< Supply tank of engine 1. */
    HAL_TANK_SUPPLY2   /**< Supply tank of engine 2. */
};

AZOS_STATIC_ASSERT((azos_u32)HAL_ACT_TAIL == (HAL_ACTS - 1u), hal_act_indices);
AZOS_STATIC_ASSERT((azos_u32)HAL_TANK_SUPPLY2 == (HAL_FUEL_TANKS - 1u), hal_tank_indices);

/** Engine control switch positions. */
enum {
    HAL_ENG_SW_OFF = 0, /**< Engine off. */
    HAL_ENG_SW_IDLE,    /**< Start and run at ground idle. */
    HAL_ENG_SW_FLY      /**< Governed flight. */
};

/** Cockpit pushbuttons, latched until read: each the next bit up from the one before. */
enum {
    HAL_BTN_AP_ALT = 1u,                       /**< Altitude hold. */
    HAL_BTN_AP_HDG = HAL_BTN_AP_ALT << 1u,     /**< Heading select. */
    HAL_BTN_AP_SPD = HAL_BTN_AP_HDG << 1u,     /**< Speed select. */
    HAL_BTN_AP_NAV = HAL_BTN_AP_SPD << 1u,     /**< Waypoint navigation. */
    HAL_BTN_HOVER = HAL_BTN_AP_NAV << 1u,      /**< Hover hold. */
    HAL_BTN_AUTO_TO = HAL_BTN_HOVER << 1u,     /**< Automatic take-off. */
    HAL_BTN_AUTO_LAND = HAL_BTN_AUTO_TO << 1u, /**< Automatic landing. */
    HAL_BTN_AP_OFF = HAL_BTN_AUTO_LAND << 1u,  /**< Cancel autopilot modes. */
    HAL_BTN_FCC_RESET = HAL_BTN_AP_OFF << 1u,  /**< Re-engage lanes after a fault. */
    HAL_BTN_IBIT = HAL_BTN_FCC_RESET << 1u,    /**< Start initiated built-in test. */
    HAL_BTN_MW_ACK = HAL_BTN_IBIT << 1u,       /**< MASTER WARNING lamp pressed: acknowledge warnings. */
    HAL_BTN_MC_ACK = HAL_BTN_MW_ACK << 1u,     /**< MASTER CAUTION lamp pressed: acknowledge cautions. */
    HAL_BTN_FMS = HAL_BTN_MC_ACK << 1u         /**< Flight management: engage or disengage the FMS mode. */
};

/** Flight-management waypoint types. */
enum {
    HAL_WPT_FLYBY = 0, /**< Turn onto the next leg before the waypoint (turn anticipation). */
    HAL_WPT_FLYOVER,   /**< Overfly the waypoint, then turn onto the next leg. */
    HAL_WPT_HOVER,     /**< Stop and hover over the waypoint, then go on. */
    HAL_WPT_LAND,      /**< Landing point: approach, hover above it and land (last waypoint). */
    HAL_WPT_COUNT      /**< Number of waypoint types. */
};

/**
 * A WGS-84 position as two position codes of pi / 2^31 rad (9.3 mm of latitude): the 32-bit
 * two's-complement code of the GNSS position labels (docs/icd/avionics-buses.md section 2).
 * North and east positive; the longitude wraps at +-180 deg by itself.
 */
typedef struct {
    azos_s32 lat; /**< Latitude code. */
    azos_s32 lon; /**< Longitude code. */
} hal_geo_t;

/** One flight-management waypoint: scaled integers, as they are sent (route segments). */
typedef struct {
    hal_geo_t pos;    /**< Position, WGS-84. */
    azos_s32 alt_cm;  /**< Altitude above mean sea level, cm. */
    azos_s32 msa_cm;  /**< Minimum safe altitude of the leg to this waypoint above mean sea level,
                           cm; at the landing point the go-around terrain minimum (HLR-FCS-343);
                           HAL_ROUTE_MSA_NONE when the loader declares none. */
    azos_u16 spd_cms; /**< Ground speed on the leg to this waypoint, cm/s. */
    azos_u8 type;     /**< HAL_WPT_*. */
    azos_u8 pad;      /**< Alignment (zero): the waypoint is 20 bytes. */
} hal_wpt_t;

/** A flight-management route as uploaded by the mission data loader. */
typedef struct {
    azos_u32 id;                    /**< Upload number; changes with every upload, 0 = none. */
    azos_u8 n;                      /**< Waypoints used. */
    azos_u8 pad[HAL_WORD_PAD_BYTES]; /**< Alignment (zero). */
    hal_geo_t ref;                  /**< Reference point: the centre of the frame of the route's
                                         obstacle list (the departure). */
    azos_s32 ref_elev_cm;           /**< Its elevation above mean sea level, cm: the departure
                                         aerodrome's, and the datum of the obstacle heights. */
    hal_wpt_t wpt[HAL_ROUTE_MAX];   /**< Waypoints in flying order. */
    azos_u32 crc;                   /**< CRC-32 of the serialised fields (fcs_fms_route_crc). */
} hal_route_t;

/** Obstacle shapes (hal_obst_t::kind). */
enum {
    HAL_OBST_BOX = 0,  /**< Box: a vertical prism on a rectangle (a wall is a thin box). */
    HAL_OBST_CYLINDER, /**< Vertical cylinder of radius half_len. */
    HAL_OBST_KIND_COUNT /**< Number of shapes. */
};

/**
 * One obstacle: a vertical prism from bottom to top, in the frame of the reference point of the
 * route it was uploaded with (north and east of it, m: the azimuthal-equidistant projection about
 * it) and above that point's elevation (docs/icd/avionics-buses.md section 3, obstacle segments). A bottom above 0 leaves a gap under it (a bridge, an overhang or the roof
 * of a tunnel).
 */
typedef struct {
    azos_u8 kind;                    /**< HAL_OBST_*. */
    azos_u8 group;                   /**< Editor group (0 = none): the walls and roof of one channel share it. The flight software does not use it. */
    azos_u8 pad[HAL_OBST_PAD_BYTES]; /**< Alignment (zero): the obstacle is 32 bytes. */
    azos_f32 n, e;                   /**< Centre, m north and east of the route's reference point. */
    azos_f32 half_len;               /**< Half length along the heading (cylinder: the radius), m. */
    azos_f32 half_wid;               /**< Half width across the heading (cylinder: equal to half_len, which alone sets the shape), m. */
    azos_f32 hdg_deg;                /**< Heading of the length axis from true north (0 to below 360), deg. */
    azos_f32 bottom;                 /**< Bottom above the route's reference elevation, m. */
    azos_f32 top;                    /**< Top above the route's reference elevation, m (above the bottom). */
} hal_obst_t;

/** The obstacle list uploaded by the mission data loader with a route. */
typedef struct {
    azos_u32 id;                     /**< Upload number: that of the route it was uploaded with; 0 = none. */
    azos_u8 n;                       /**< Obstacles used (0: an empty list was uploaded). */
    azos_u8 pad[HAL_WORD_PAD_BYTES]; /**< Alignment (zero). */
    hal_obst_t obst[HAL_OBST_MAX];   /**< Obstacles; unused entries zero. */
    azos_u32 crc;                    /**< CRC-32 of the serialised fields (obst_icd_crc, hal/drivers/obst_icd.h). */
} hal_obstacles_t;

/** Status of a HAL service. */
typedef enum {
    HAL_OK = 0,      /**< Data valid / request done. */
    HAL_E_INVALID,   /**< Device reports invalid data or is not present. */
    HAL_E_PARAM,     /**< Bad argument. */
    HAL_E_HW,        /**< Hardware failure. */
    HAL_E_NCD        /**< The device works but has no measurement: no computed data (a radar
                          altimeter out of track, above its range). */
} hal_status_t;

/** IMU status word bits (hal_imu_t.status): each the next bit up from the one before. */
enum {
    HAL_IMU_ST_GYRO_SAT = 1u,                       /**< A gyro is outside its input range. */
    HAL_IMU_ST_ACC_SAT = HAL_IMU_ST_GYRO_SAT << 1u, /**< An accelerometer is outside its input range. */
    HAL_IMU_ST_TEMP = HAL_IMU_ST_ACC_SAT << 1u,     /**< Sensor temperature outside the operating range. */
    HAL_IMU_ST_BIT_FAIL = HAL_IMU_ST_TEMP << 1u     /**< Internal continuous BIT failed. */
};

/** IMU self-test result (hal_imu_t.self_test). */
enum { HAL_IMU_ST_NOT_RUN = 0, HAL_IMU_ST_PASS, HAL_IMU_ST_FAIL };

/** Inertial measurement unit (body axes x forward, y right, z down). */
typedef struct {
    azos_f32 p, q, r;    /**< Angular rates, rad/s. */
    azos_f32 ax, ay, az; /**< Specific force, m/s^2. */
    azos_f32 temp;       /**< Sensor temperature, deg C. */
    azos_u16 status;     /**< HAL_IMU_ST_* bits, 0 when healthy. */
    azos_u8 self_test;   /**< Power-on self-test result, HAL_IMU_ST_NOT_RUN/PASS/FAIL. */
} hal_imu_t;

/** Attitude and heading reference. */
typedef struct {
    azos_f32 phi, theta, psi; /**< Roll, pitch, heading, rad (heading 0..2 pi). */
} hal_ahrs_t;

/** Air data: raw probe measurements of this lane (pitot-static, air temperature, probe
 *  heaters) and the air data computed from them by the flight computer. */
typedef struct {
    azos_f32 ias;          /**< Computed (indicated) airspeed, m/s (unreliable below about 15 m/s). */
    azos_f32 baro_alt;     /**< Pressure altitude, m. */
    azos_f32 baro_rate;    /**< Pressure altitude rate, m/s up. */
    azos_f32 p_total;      /**< Raw: pitot (total) pressure, Pa. */
    azos_f32 p_static;     /**< Raw: static pressure, Pa. */
    azos_f32 tat;          /**< Raw: total air temperature probe, deg C. */
    azos_f32 pitot_heat_a; /**< Raw: pitot heater current, A. */
    azos_f32 tat_heat_a;   /**< Raw: air temperature probe heater current, A. */
} hal_air_t;

/** Three-axis magnetometer (body axes x forward, y right, z down). */
typedef struct {
    azos_f32 bx, by, bz; /**< Magnetic flux density, nT. */
} hal_mag_t;

/** Radar altimeter. */
typedef struct {
    azos_f32 height; /**< Height above ground, m. */
} hal_radalt_t;

/** Satellite navigation receiver. */
typedef struct {
    hal_geo_t pos;                /**< Position, WGS-84 (labels 110/120 and 111/121). */
    azos_f32 alt;                 /**< Altitude above mean sea level, m. */
    azos_f32 vel_n, vel_e, vel_d; /**< Velocity along true north, east and down at the position, m/s. */
    azos_f32 mag_var;             /**< Magnetic variation at the position, rad (east positive). */
} hal_gnss_t;

/** Pilot inceptor position sensors. */
typedef struct {
    azos_f32 lon;  /**< Cyclic, forward positive, -1..1. */
    azos_f32 lat;  /**< Cyclic, right positive, -1..1. */
    azos_f32 coll; /**< Collective lever, 0..1. */
    azos_f32 ped;  /**< Pedals, right positive, -1..1. */
} hal_inceptors_t;

/** Rotor speed sensor. */
typedef struct {
    azos_f32 nr; /**< Main rotor speed, percent of nominal. */
} hal_rotor_t;

/** Engine sensors. */
typedef struct {
    azos_f32 n1;        /**< Gas-generator speed, percent. */
    azos_f32 tot;       /**< Turbine outlet temperature, deg C. */
    azos_f32 torque;    /**< Output torque, percent of maximum continuous. */
    azos_f32 oil_press; /**< Oil pressure, bar. */
} hal_engine_sens_t;

/**
 * Engine monitoring sensors (power turbine, fuel feed and oil), one set per engine. Read by
 * each lane for monitoring only; not exchanged on the cross-channel data link.
 */
typedef struct {
    azos_f32 n2;             /**< Power-turbine speed, percent of nominal (100 % drives the rotor at 100 %). */
    azos_f32 fuel_flow;      /**< Fuel mass flow to the engine (flowmeter), kg/h. */
    azos_f32 fuel_press;     /**< Fuel pressure at the engine inlet, downstream of the filter, bar gauge. */
    azos_f32 oil_temp;       /**< Engine oil temperature, deg C. */
    azos_bool chip;          /**< Engine magnetic chip detector bridged by debris. */
    azos_bool filter_bypass; /**< Fuel filter impending-bypass switch (differential pressure high). */
    azos_bool fuel_rev;      /**< Transfer valve of the fuel metering unit on its reversion governor (position switch). */
} hal_engine_mon_t;

/** Transmission sensors: gearbox oil systems, chip detectors, torque and vibration. */
typedef struct {
    azos_f32 mgb_oil_press; /**< Main gearbox oil pressure, bar gauge. */
    azos_f32 mgb_oil_temp;  /**< Main gearbox oil temperature, deg C. */
    azos_f32 tgb_oil_temp;  /**< Tail gearbox oil temperature, deg C. */
    azos_f32 mgb_torque;    /**< Main gearbox input torque, percent of the twin-engine limit. */
    azos_f32 vib_1r;        /**< Main rotor once-per-revolution vibration (cabin vertical), in/s. */
    azos_f32 vib_nr;        /**< Main rotor blade-passage (4 per revolution) vibration, in/s. */
    azos_f32 vib_tr_shaft;  /**< Tail drive shaft hanger-bearing vibration, in/s. */
    azos_f32 tr_speed;      /**< Tail gearbox output speed, percent of its speed at 100 % rotor speed. */
    azos_bool mgb_chip;     /**< Main gearbox chip detector bridged. */
    azos_bool tgb_chip;     /**< Tail gearbox chip detector bridged. */
} hal_drivetrain_t;

/** Fuel system sensors. */
typedef struct {
    azos_f32 qty[HAL_FUEL_TANKS];       /**< Fuel mass per tank (HAL_TANK_*), capacitance probes, kg. */
    azos_bool low_level[HAL_ENGINES];   /**< Supply-tank low-level switch: fuel below the switch. */
    azos_bool boost_press[HAL_ENGINES]; /**< Supply-tank boost pump pressure switch: pump delivering. */
    azos_bool xfer_press[HAL_ENGINES];  /**< Transfer pump pressure switch: pump delivering. */
} hal_fuel_t;

/* ---- Actuator bus: one Motor Control Electronics (MCE) channel per lane in each actuator ---- */

/** MCE channel states (hal_mce_status_t::state). */
enum {
    HAL_MCE_ST_TEST = 0, /**< Power-up or reset self-test running; power stage off. */
    HAL_MCE_ST_STANDBY,  /**< Healthy, power stage off (engage discrete open or not requested). */
    HAL_MCE_ST_ENGAGED,  /**< Closing the position loop on the actuator. */
    HAL_MCE_ST_FAILED    /**< A latched fault: power stage isolated until a reset. */
};

/** Bit numbers of the MCE built-in-test word, in the order of the monitor table
    (docs/design/actuators-mce.md section 4). */
enum {
    HAL_MCE_BITNO_CMD_TIMEOUT = 0, /**< HAL_MCE_BIT_CMD_TIMEOUT. */
    HAL_MCE_BITNO_CMD_INVALID,     /**< HAL_MCE_BIT_CMD_INVALID. */
    HAL_MCE_BITNO_LVDT,            /**< HAL_MCE_BIT_LVDT. */
    HAL_MCE_BITNO_COIL_OPEN,       /**< HAL_MCE_BIT_COIL_OPEN. */
    HAL_MCE_BITNO_COIL_SHORT,      /**< HAL_MCE_BIT_COIL_SHORT. */
    HAL_MCE_BITNO_PWR_STAGE,       /**< HAL_MCE_BIT_PWR_STAGE. */
    HAL_MCE_BITNO_ISENSE,          /**< HAL_MCE_BIT_ISENSE. */
    HAL_MCE_BITNO_OVERTEMP,        /**< HAL_MCE_BIT_OVERTEMP. */
    HAL_MCE_BITNO_TEMP_WARN,       /**< HAL_MCE_BIT_TEMP_WARN. */
    HAL_MCE_BITNO_UNDERVOLT,       /**< HAL_MCE_BIT_UNDERVOLT. */
    HAL_MCE_BITNO_JAM,             /**< HAL_MCE_BIT_JAM. */
    HAL_MCE_BITNO_SEC_SLIDE,       /**< HAL_MCE_BIT_SEC_SLIDE. */
    HAL_MCE_BITNO_PBIT             /**< HAL_MCE_BIT_PBIT. */
};

/* MCE built-in-test word (hal_mce_status_t::bit). Faults are latched by the MCE until a reset
   request; HAL_MCE_BIT_TEMP_WARN and HAL_MCE_BIT_UNDERVOLT follow the condition. */
#define HAL_MCE_BIT_CMD_TIMEOUT (1u << HAL_MCE_BITNO_CMD_TIMEOUT) /**< Engaged with no fresh, intact command for 25 ms. */
#define HAL_MCE_BIT_CMD_INVALID (1u << HAL_MCE_BITNO_CMD_INVALID) /**< Consecutive commands failing the check word or range. */
#define HAL_MCE_BIT_LVDT        (1u << HAL_MCE_BITNO_LVDT)        /**< Ram LVDT sum (demodulation) check failed. */
#define HAL_MCE_BIT_COIL_OPEN   (1u << HAL_MCE_BITNO_COIL_OPEN)   /**< Coil or winding open: the current does not follow its demand. */
#define HAL_MCE_BIT_COIL_SHORT  (1u << HAL_MCE_BITNO_COIL_SHORT)  /**< Coil or winding short: resistance estimate too low. */
#define HAL_MCE_BIT_PWR_STAGE   (1u << HAL_MCE_BITNO_PWR_STAGE)   /**< Power stage output disagrees with demand, or over-current. */
#define HAL_MCE_BIT_ISENSE      (1u << HAL_MCE_BITNO_ISENSE)      /**< Control and monitor current sensors disagree. */
#define HAL_MCE_BIT_OVERTEMP    (1u << HAL_MCE_BITNO_OVERTEMP)    /**< Coil or electronics above its limit: shut down. */
#define HAL_MCE_BIT_TEMP_WARN   (1u << HAL_MCE_BITNO_TEMP_WARN)   /**< Coil or electronics temperature high (warning). */
#define HAL_MCE_BIT_UNDERVOLT   (1u << HAL_MCE_BITNO_UNDERVOLT)   /**< Supply below its minimum: power stage inhibited. */
#define HAL_MCE_BIT_JAM         (1u << HAL_MCE_BITNO_JAM)         /**< Ram does not move with every engaged channel saturated the same way. */
#define HAL_MCE_BIT_SEC_SLIDE   (1u << HAL_MCE_BITNO_SEC_SLIDE)   /**< Secondary slide displaced: primary spool jammed (DDV). */
#define HAL_MCE_BIT_PBIT        (1u << HAL_MCE_BITNO_PBIT)        /**< The self-test failed (with the failing monitor's bit). */
/** Bits that put the channel in HAL_MCE_ST_FAILED (the others are reported only). */
#define HAL_MCE_BIT_FAILING (HAL_MCE_BIT_CMD_TIMEOUT | HAL_MCE_BIT_CMD_INVALID | HAL_MCE_BIT_LVDT | \
                             HAL_MCE_BIT_COIL_OPEN | HAL_MCE_BIT_COIL_SHORT | HAL_MCE_BIT_PWR_STAGE | \
                             HAL_MCE_BIT_ISENSE | HAL_MCE_BIT_OVERTEMP | HAL_MCE_BIT_PBIT)

/* MCE discretes (hal_mce_status_t::disc): each the next bit up from the one before, in the order
   of the MCE status 2 frame (docs/icd/avionics-buses.md section 3, message catalogue). */
#define HAL_MCE_DISC_BYPASS1   1u                             /**< Bypass valve of ram half 1 (hydraulic system 1) open. */
#define HAL_MCE_DISC_BYPASS2   (HAL_MCE_DISC_BYPASS1 << 1u)   /**< Bypass valve of ram half 2 (hydraulic system 2) open. */
#define HAL_MCE_DISC_ENGAGE_IN (HAL_MCE_DISC_BYPASS2 << 1u)   /**< The lane's engage discrete is seen closed. */
#define HAL_MCE_DISC_EMA       (HAL_MCE_DISC_ENGAGE_IN << 1u) /**< Electromechanical actuator (no hydraulics, no spool). */
/* Backup control unit (docs/design/backup-fcs.md): these two travel in the link word of the MCE
   status 2 frame, not in its flag nibble. */
#define HAL_MCE_DISC_BACKUP    (HAL_MCE_DISC_EMA << 1u)       /**< Backup mode: the channel follows the backup control unit, not its lane. */
#define HAL_MCE_DISC_BK_LINK   (HAL_MCE_DISC_BACKUP << 1u)    /**< Backup available: the channel receives valid command frames from the backup
                                                                    control unit, which reports no fault and does not claim the actuator from a
                                                                    driving lane. */
/* Lane monitor (docs/design/lane-monitor.md): these two also travel in the link word. */
#define HAL_MCE_DISC_MON_OK    (HAL_MCE_DISC_BK_LINK << 1u)   /**< The lane's monitor is heard, is able to check and hears this channel's
                                                                    read-back. */
#define HAL_MCE_DISC_MON_TRIP  (HAL_MCE_DISC_MON_OK << 1u)    /**< The lane's monitor reports that it has tripped (its relay is open). */

/**
 * Command from this lane to its channel of one actuator's MCE, sent every FCC frame (160 Hz) as
 * the actuator-bus servo command frame (CAN-A, docs/icd/avionics-buses.md, encoded and decoded by
 * hal/drivers/mce_icd.c on both sides). Freshness and integrity are the frame's end-to-end
 * protection (alive counter and CRC-8 over the data ID); the MCE accepts a command only when that
 * check passes and |pos| <= BP_MCE_CMD_RANGE.
 */
typedef struct {
    azos_f32 pos;    /**< Ram position demand, normalised -1..1 (force-fight equalisation included). */
    azos_u8 engage;  /**< 1: engage this channel (needs the lane's engage discrete closed too). */
    azos_u8 reset;   /**< 1: clear the channel's latched faults and repeat its self-test. */
} hal_mce_cmd_t;

/**
 * Status of this lane's channel of one actuator's MCE, decoded by the HAL from the channel's two
 * status frames (CAN-A, 160 Hz each, docs/icd/avionics-buses.md, mce_icd.c). seq counts the
 * status 2 frames accepted (state, BIT, discretes, link); rejects counts the status frames
 * rejected by the end-to-end check in a row.
 */
typedef struct {
    azos_u16 seq;        /**< Status 2 frames accepted since start (+1 each; 0: none yet). */
    azos_u8 state;       /**< HAL_MCE_ST_*. */
    azos_u8 disc;        /**< HAL_MCE_DISC_* discretes. */
    azos_u8 xalive;      /**< Bit k: channel k of this actuator is heard on the intra-actuator link. */
    azos_u8 rejects;     /**< Status frames rejected by the end-to-end check in a row (saturating). */
    azos_u32 bit;        /**< HAL_MCE_BIT_* built-in-test word. */
    azos_f32 pos;        /**< Ram position from this channel's LVDT, normalised -1..1 (status 1). */
    azos_f32 cmd;        /**< Position command the channel received, -1..1 (status 1). */
    azos_f32 current;    /**< Coil (DDV) or q-axis winding (EMA) current, A (status 1). */
} hal_mce_status_t;

/** Actuator and hydraulic feedback. */
typedef struct {
    azos_f32 pos[HAL_ACTS];   /**< Servo position (LVDT), -1..1. */
    azos_f32 wrap[HAL_ACTS];  /**< This lane's servo drive read back, -1..1. */
    azos_f32 hyd[HAL_HYD];    /**< Hydraulic pressure, bar. */
    azos_bool engaged;        /**< This lane's servo engage relay closed (read back). */
    hal_mce_status_t mce[HAL_ACTS]; /**< Latest status of this lane's MCE channel of each actuator. */
} hal_act_fb_t;

/** Electrical power monitor of the lane: the voltage at the input of its own power supply. */
typedef struct {
    azos_f32 bus_volts; /**< Lane power input (the bus that feeds this lane), V. */
} hal_power_t;

/** Buses reported by the aircraft's electrical power monitor (hal_elec_t::bus_volts). */
enum {
    HAL_ELEC_BUS1 = 0,  /**< DC BUS 1 (generator 1). */
    HAL_ELEC_BUS2,      /**< DC BUS 2 (generator 2). */
    HAL_ELEC_ESS,       /**< Essential bus. */
    HAL_ELEC_BUS_COUNT  /**< Number of buses reported. */
};

/** Electrical power status bits (hal_elec_t::status): each the next bit up from the one before,
    in the order of the electrical status message (docs/icd/avionics-buses.md). */
enum {
    HAL_ELEC_ST_GEN1 = 1u,                           /**< Generator 1 on line. */
    HAL_ELEC_ST_GEN2 = HAL_ELEC_ST_GEN1 << 1u,       /**< Generator 2 on line. */
    HAL_ELEC_ST_BAT = HAL_ELEC_ST_GEN2 << 1u,        /**< Battery connected to the battery bus. */
    HAL_ELEC_ST_TIE1 = HAL_ELEC_ST_BAT << 1u,        /**< Bus tie 1 closed (DC BUS 1 to the battery bus). */
    HAL_ELEC_ST_TIE2 = HAL_ELEC_ST_TIE1 << 1u,       /**< Bus tie 2 closed (DC BUS 2 to the battery bus). */
    HAL_ELEC_ST_SHED1 = HAL_ELEC_ST_TIE2 << 1u,      /**< Shed bus 1 connected. */
    HAL_ELEC_ST_SHED2 = HAL_ELEC_ST_SHED1 << 1u,     /**< Shed bus 2 connected. */
    HAL_ELEC_ST_EPU = HAL_ELEC_ST_SHED2 << 1u,       /**< External power connected. */
    HAL_ELEC_ST_TRIP = HAL_ELEC_ST_EPU << 1u         /**< A contactor is held open by its protection. */
};

/**
 * Aircraft electrical power system as its monitor reports it (electrical voltage, current, battery
 * charge and status messages on CAN-B, docs/icd/avionics-buses.md). Read by each lane for monitoring and crew alerting only; not
 * exchanged on the cross-channel data link.
 */
typedef struct {
    azos_f32 bus_volts[HAL_ELEC_BUS_COUNT]; /**< Bus voltages (HAL_ELEC_BUS*), V. */
    azos_f32 gen_amps[HAL_ENGINES];         /**< Generator load currents, A. */
    azos_f32 bat_amps;                      /**< Battery current, A (positive: discharging). */
    azos_f32 bat_volts;                     /**< Battery bus voltage, V. */
    azos_f32 bat_soc;                       /**< Battery state of charge, percent. */
    azos_u16 status;                        /**< HAL_ELEC_ST_* bits. */
} hal_elec_t;

/** Cockpit discretes and autopilot panel. */
typedef struct {
    azos_bool wow;                        /**< Weight on wheels (this lane's switch). */
    azos_u8 eng_switch[HAL_ENGINES];      /**< HAL_ENG_SW_* per engine. */
    azos_bool maint_switch;               /**< Ground maintenance switch. */
    azos_bool rotor_brake;                /**< Rotor brake lever away from released. */
    azos_bool direct_law;                 /**< Pilot-selected direct law. */
    azos_u32 buttons;                     /**< HAL_BTN_* pressed since the last read. */
    azos_f32 sel_hdg;                     /**< Selected heading, rad. */
    azos_f32 sel_alt;                     /**< Selected altitude, m. */
    azos_f32 sel_spd;                     /**< Selected ground speed, m/s. */
    hal_geo_t wp;                         /**< Selected waypoint, WGS-84. */
} hal_cockpit_t;

/** Servo commands of this lane. */
typedef struct {
    azos_f32 pos[HAL_ACTS]; /**< Commanded servo position, -1..1. */
    azos_bool engage;       /**< Close this lane's servo engage relay (engage discrete to its MCE channels). */
    azos_bool aux_pump;     /**< Run the electric hydraulic pump (ground only). */
    hal_mce_cmd_t mce[HAL_ACTS]; /**< Actuator-bus command to this lane's MCE channel of each actuator. */
} hal_act_cmd_t;

/** Engine commands of this lane. */
typedef struct {
    azos_f32 wf[HAL_ENGINES];          /**< Fuel flow demand, 0..1 of maximum. */
    azos_bool starter[HAL_ENGINES];    /**< Starter motor. */
    azos_bool ignition[HAL_ENGINES];   /**< Igniters. */
    azos_bool fuel_valve[HAL_ENGINES]; /**< Fuel shut-off valve open. */
} hal_engine_cmd_t;

/** Supervision of the engine control units by this lane (docs/icd/engine-bus.md section 1.2):
    the same for both engines. */
typedef struct {
    azos_bool valid;         /**< The lane's inputs are valid. */
    azos_bool on_ground;     /**< On ground. */
    azos_bool idle_req;      /**< Idle request (a switch at FLY taken as IDLE). */
    azos_bool inhibit_start; /**< Start inhibit. */
    azos_f32 coll;           /**< Collective output, 0..1. */
    azos_f32 nr_ref;         /**< NR reference, %. */
    azos_u8 oei_train;       /**< OEI training: 0 none, 1 engine 1, 2 engine 2. */
} hal_ecu_sup_t;

/** Status of one engine control unit channel as this lane receives it (docs/icd/engine-bus.md
    section 1.2). */
typedef struct {
    azos_bool control;    /**< The channel is in control. */
    azos_bool healthy;    /**< The channel is healthy. */
    azos_bool autonomous; /**< The channel governs alone (no lane heard). */
    azos_bool limiting;   /**< A topping limit acts. */
    azos_bool failed;     /**< Engine failure latched (state word). */
    azos_bool rev_pass;   /**< The reversion test has passed since power-up. */
    azos_bool rev_fail;   /**< The reversion test failed. */
    azos_bool rev;        /**< The transfer valve reports the reversion to this channel. */
    azos_bool rev_test;   /**< The reversion test runs. */
    azos_u8 state;        /**< Engine state (fcs_eng_state_t order). */
    azos_u8 abort_reason; /**< Last start abort reason. */
    azos_u8 relights;     /**< Relight attempts (saturating at 15). */
    azos_u16 state_word;  /**< State word of status 1. */
    azos_u16 faults;      /**< Fault word of status 2. */
    azos_u16 info;        /**< Information word of status 2. */
    azos_f32 wf;          /**< Fuel demand, 0..1. */
    azos_f32 nr_ref;      /**< N2 reference in use, %. */
    azos_f32 tq_margin;   /**< Torque margin to the limit in use, %. */
} hal_ecu_status_t;

/** Crew annunciator outputs: master lamps and aural alert generator. */
typedef struct {
    azos_bool master_warning; /**< MASTER WARNING lamp (flashing red). */
    azos_bool master_caution; /**< MASTER CAUTION lamp (amber). */
    azos_u8 aural;            /**< Aural alert to sound: crew-alert message number + 1, 0 for none. */
} hal_annunc_t;

/** Conditions that drive the inceptor shaker (hal_inceptor_cue_t::shaker_src bits). */
enum {
    HAL_CUE_SRC_BANK = 1u << 0,                    /**< Bank angle at the envelope limit. */
    HAL_CUE_SRC_PITCH = 1u << 1,                   /**< Pitch attitude at the envelope limit. */
    HAL_CUE_SRC_SPEED = HAL_CUE_SRC_PITCH << 1u,   /**< Airspeed at the never-exceed speed. */
    HAL_CUE_SRC_NR_LOW = HAL_CUE_SRC_SPEED << 1u,  /**< Rotor speed low. */
    HAL_CUE_SRC_VRS = HAL_CUE_SRC_NR_LOW << 1u,    /**< Vortex-ring state risk. */
    HAL_CUE_SRC_OBST = HAL_CUE_SRC_VRS << 1u       /**< Obstacle proximity. */
};

/** Engine limit that places the collective soft stop (hal_inceptor_cue_t::stop_src). */
enum {
    HAL_CUE_STOP_NONE = 0, /**< No soft stop (no engine delivers power, or on the ground). */
    HAL_CUE_STOP_TORQUE,   /**< Torque limit. */
    HAL_CUE_STOP_TOT,      /**< Turbine outlet temperature limit. */
    HAL_CUE_STOP_N1        /**< Gas-generator speed limit. */
};

/**
 * Tactile cues for active (force-feel) inceptors. Lever positions use the collective lever
 * scale 0..1 of hal_inceptors_t.
 */
typedef struct {
    azos_f32 coll_stop;   /**< Lever position of the power-limit soft stop, 0..1 (1: no stop). */
    azos_f32 coll_detent; /**< Lever position of the detent, 0..1; negative: no detent. */
    azos_f32 shaker;      /**< Cyclic and pedal shaker level, 0..1. */
    azos_u8 shaker_src;   /**< HAL_CUE_SRC_* bits of the conditions driving the shaker. */
    azos_u8 stop_src;     /**< HAL_CUE_STOP_* limit that places the soft stop. */
    azos_bool oei;        /**< The soft stop is at the one-engine-inoperative limits. */
    azos_bool valid;      /**< Cues computed from valid data; false: inceptor feel at rest. */
} hal_inceptor_cue_t;

/** Operations a platform provides. Each returns HAL_OK when the data are valid. */
typedef struct {
    azos_u8 (*lane_id)(void *ctx);                                         /**< Lane strapping, 0..2. */
    hal_status_t (*imu_read)(void *ctx, hal_imu_t *out);                   /**< Read the IMU. */
    hal_status_t (*ahrs_read)(void *ctx, hal_ahrs_t *out);                 /**< Read the AHRS. */
    hal_status_t (*air_read)(void *ctx, hal_air_t *out);                   /**< Read air data. */
    hal_status_t (*radalt_read)(void *ctx, hal_radalt_t *out);             /**< Read the radar altimeter. */
    hal_status_t (*gnss_read)(void *ctx, hal_gnss_t *out);                 /**< Read the GNSS receiver. */
    hal_status_t (*inceptors_read)(void *ctx, hal_inceptors_t *out);       /**< Read the inceptors. */
    hal_status_t (*rotor_read)(void *ctx, hal_rotor_t *out);               /**< Read rotor speed. */
    hal_status_t (*engine_read)(void *ctx, azos_u8 eng, hal_engine_sens_t *out); /**< Read an engine. */
    hal_status_t (*act_fb_read)(void *ctx, hal_act_fb_t *out);             /**< Read actuator feedback. */
    hal_status_t (*power_read)(void *ctx, hal_power_t *out);               /**< Read the power bus. */
    hal_status_t (*cockpit_read)(void *ctx, hal_cockpit_t *out);           /**< Read cockpit discretes. */
    hal_status_t (*act_write)(void *ctx, const hal_act_cmd_t *cmd);        /**< Drive the servos. */
    hal_status_t (*engine_write)(void *ctx, const hal_engine_cmd_t *cmd);  /**< Drive the engines. */
    hal_status_t (*ccdl_send)(void *ctx, azos_u8 ch, const void *msg, azos_u16 len); /**< Broadcast on the CCDL. */
    hal_status_t (*ccdl_recv)(void *ctx, azos_u8 from, azos_u8 ch, void *buf, azos_u16 size,
                              azos_u16 *len);                              /**< Latest CCDL message from a lane. */
    hal_status_t (*bus_send)(void *ctx, const void *msg, azos_u16 len);    /**< Send on the display data bus. */
    azos_u16 (*maint_recv)(void *ctx, void *buf, azos_u16 size);           /**< Maintenance port input; bytes read. */
    hal_status_t (*maint_send)(void *ctx, const void *msg, azos_u16 len);  /**< Maintenance port output. */
    hal_status_t (*nvm_read)(void *ctx, azos_u32 addr, void *buf, azos_u32 len);        /**< Read NVM. */
    hal_status_t (*nvm_write)(void *ctx, azos_u32 addr, const void *buf, azos_u32 len); /**< Write NVM. */
    hal_status_t (*bit_ram)(void *ctx);                                    /**< RAM test of the test region. */
    hal_status_t (*bit_rom)(void *ctx, azos_u32 *computed, azos_u32 *expected); /**< Program CRC. */
    hal_status_t (*bit_wdg)(void *ctx);                                    /**< Watchdog circuit test. */
    hal_status_t (*bit_io)(void *ctx);                                     /**< Analog and discrete wrap-around test. */
    /** Drive the crew annunciators (master lamps and aural alert generator). */
    hal_status_t (*annunc_write)(void *ctx, const hal_annunc_t *a);
    /** Read an engine's monitoring sensors (N2, fuel flow and pressure, oil temperature, chip). */
    hal_status_t (*engine_mon_read)(void *ctx, azos_u8 eng, hal_engine_mon_t *out);
    /** Read the transmission sensors. */
    hal_status_t (*drivetrain_read)(void *ctx, hal_drivetrain_t *out);
    /** Read the fuel system sensors. */
    hal_status_t (*fuel_read)(void *ctx, hal_fuel_t *out);
    /** Drive the active-inceptor tactile cues (collective soft stop and detent, shaker). */
    hal_status_t (*inceptor_cue_write)(void *ctx, const hal_inceptor_cue_t *cue);
    /** Read the magnetometer (may be NULL on a platform without one). */
    hal_status_t (*mag_read)(void *ctx, hal_mag_t *out);
    /** Latest flight-management route from the mission data loader (HAL_E_INVALID: none). */
    hal_status_t (*route_read)(void *ctx, hal_route_t *out);
    /** Latest obstacle list from the mission data loader, checked (HAL_E_INVALID: none uploaded,
        or the last upload was refused). */
    hal_status_t (*obstacles_read)(void *ctx, hal_obstacles_t *out);
    /** Read the aircraft's electrical power system (may be NULL on a platform without a monitor). */
    hal_status_t (*elec_read)(void *ctx, hal_elec_t *out);
    /** Latest sensed-obstacle report received from the vision computer (may be NULL on a platform
        without its link): the information field of the last good frame of its RS-422 link
        (avionics-buses.md section 12) and the number of such frames since start (HAL_E_INVALID:
        none yet); and the number of frame ends of that link refused since start (a wrong frame
        check, an abort, another address, control or channel, too long): a line that carries
        only those is a unit that talks, not a silent one. */
    hal_status_t (*vis_recv)(void *ctx, azos_u8 *buf, azos_u16 size, azos_u16 *len, azos_u32 *count, azos_u32 *refused);
    /** Send the supervision of both engine control units on the lane's engine bus (may be NULL on
        a platform without one). */
    hal_status_t (*ecu_write)(void *ctx, const hal_ecu_sup_t *sup);
    /** Status of one engine control unit channel (eng 0..1, ch 0 A, 1 B; may be NULL):
        HAL_E_INVALID when status 1 or status 2 is not fresh or not valid. */
    hal_status_t (*ecu_read)(void *ctx, azos_u8 eng, azos_u8 ch, hal_ecu_status_t *out);
} hal_ops_t;

/** A HAL instance: operations and their context. */
typedef struct {
    const hal_ops_t *ops; /**< Operations. */
    void *ctx;            /**< Platform context. */
} hal_t;

#ifdef __cplusplus
}
#endif

#endif /* HAL_H */
