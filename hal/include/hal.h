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

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Number of lanes of the flight control computer. */
#define HAL_LANES 3u
/** Number of flight-control servo actuators. */
#define HAL_ACTS 4u
/** Number of engines. */
#define HAL_ENGINES 2u
/** Number of hydraulic systems. */
#define HAL_HYD 2u
/** Bytes of non-volatile memory available to the application. */
#define HAL_NVM_SIZE 8192u
/** Largest cross-channel data link message, in bytes. */
#define HAL_CCDL_MAX 256u
/** Number of cross-channel data link channels. */
#define HAL_CCDL_CHANNELS 2u
/** Largest data-bus (telemetry) message, in bytes. */
#define HAL_BUS_MAX 1024u
/** Largest maintenance-port message, in bytes. */
#define HAL_MAINT_MAX 96u

/** Actuator indices. */
enum {
    HAL_ACT_FWD = 0,   /**< Swashplate forward servo. */
    HAL_ACT_LEFT = 1,  /**< Swashplate left servo. */
    HAL_ACT_RIGHT = 2, /**< Swashplate right servo. */
    HAL_ACT_TAIL = 3   /**< Tail-rotor pitch servo. */
};

/** Engine control switch positions. */
enum {
    HAL_ENG_SW_OFF = 0,  /**< Engine off. */
    HAL_ENG_SW_IDLE = 1, /**< Start and run at ground idle. */
    HAL_ENG_SW_FLY = 2   /**< Governed flight. */
};

/** Cockpit pushbuttons, latched until read. */
enum {
    HAL_BTN_AP_ALT = 1u << 0,    /**< Altitude hold. */
    HAL_BTN_AP_HDG = 1u << 1,    /**< Heading select. */
    HAL_BTN_AP_SPD = 1u << 2,    /**< Speed select. */
    HAL_BTN_AP_NAV = 1u << 3,    /**< Waypoint navigation. */
    HAL_BTN_HOVER = 1u << 4,     /**< Hover hold. */
    HAL_BTN_AUTO_TO = 1u << 5,   /**< Automatic take-off. */
    HAL_BTN_AUTO_LAND = 1u << 6, /**< Automatic landing. */
    HAL_BTN_AP_OFF = 1u << 7,    /**< Cancel autopilot modes. */
    HAL_BTN_FCC_RESET = 1u << 8, /**< Re-engage lanes after a fault. */
    HAL_BTN_IBIT = 1u << 9,      /**< Start initiated built-in test. */
    HAL_BTN_MW_ACK = 1u << 10,   /**< MASTER WARNING lamp pressed: acknowledge warnings. */
    HAL_BTN_MC_ACK = 1u << 11,   /**< MASTER CAUTION lamp pressed: acknowledge cautions. */
    HAL_BTN_FMS = HAL_BTN_MC_ACK << 1u       /**< Flight management: engage or disengage the FMS mode. */
};

/** Largest number of waypoints in a flight-management route. */
#define HAL_ROUTE_MAX 16u /* rules: allow MAGIC -- size of the route register, fixed by the HAL interface */

/** Flight-management waypoint types. */
enum {
    HAL_WPT_FLYBY = 0, /**< Turn onto the next leg before the waypoint (turn anticipation). */
    HAL_WPT_FLYOVER,   /**< Overfly the waypoint, then turn onto the next leg. */
    HAL_WPT_HOVER,     /**< Stop and hover over the waypoint, then go on. */
    HAL_WPT_LAND,      /**< Landing point: approach, hover above it and land (last waypoint). */
    HAL_WPT_COUNT      /**< Number of waypoint types. */
};

/** One flight-management waypoint (local north-east frame of the GNSS). */
typedef struct {
    float n, e;       /**< Position, m. */
    float alt;        /**< Altitude above the route's origin elevation, m. */
    float spd;        /**< Ground speed on the leg to this waypoint, m/s. */
    uint8_t type;     /**< HAL_WPT_*. */
    uint8_t pad[3];   /**< Alignment (zero). */ /* rules: allow MAGIC -- pads the waypoint to 20 bytes */
} hal_wpt_t;

/** A flight-management route as uploaded by the mission data loader. */
typedef struct {
    uint32_t id;                    /**< Upload number; changes with every upload, 0 = none. */
    uint8_t n;                      /**< Waypoints used. */
    uint8_t pad[3];                 /**< Alignment (zero). */ /* rules: allow MAGIC -- pads n to 4 bytes */
    float elev;                     /**< Origin elevation above mean sea level, m. */
    hal_wpt_t wpt[HAL_ROUTE_MAX];   /**< Waypoints in flying order. */
    uint32_t crc;                   /**< CRC-32 of the serialised fields (fcs_fms_route_crc). */
} hal_route_t;

/** Status of a HAL service. */
typedef enum {
    HAL_OK = 0,      /**< Data valid / request done. */
    HAL_E_INVALID,   /**< Device reports invalid data or is not present. */
    HAL_E_PARAM,     /**< Bad argument. */
    HAL_E_HW         /**< Hardware failure. */
} hal_status_t;

/** Inertial measurement unit (body axes x forward, y right, z down). */
typedef struct {
    float p, q, r;     /**< Angular rates, rad/s. */
    float ax, ay, az;  /**< Specific force, m/s^2. */
} hal_imu_t;

/** Attitude and heading reference. */
typedef struct {
    float phi, theta, psi; /**< Roll, pitch, heading, rad (heading 0..2 pi). */
} hal_ahrs_t;

/** Air data. */
typedef struct {
    float ias;       /**< Indicated airspeed, m/s (unreliable below about 15 m/s). */
    float baro_alt;  /**< Pressure altitude, m. */
    float baro_rate; /**< Pressure altitude rate, m/s up. */
} hal_air_t;

/** Radar altimeter. */
typedef struct {
    float height; /**< Height above ground, m. */
} hal_radalt_t;

/** Satellite navigation receiver (local north-east frame). */
typedef struct {
    float pos_n, pos_e, alt;     /**< Position, m. */
    float vel_n, vel_e, vel_d;   /**< Velocity, m/s (down positive). */
} hal_gnss_t;

/** Pilot inceptor position sensors. */
typedef struct {
    float lon;  /**< Cyclic, forward positive, -1..1. */
    float lat;  /**< Cyclic, right positive, -1..1. */
    float coll; /**< Collective lever, 0..1. */
    float ped;  /**< Pedals, right positive, -1..1. */
} hal_inceptors_t;

/** Rotor speed sensor. */
typedef struct {
    float nr; /**< Main rotor speed, percent of nominal. */
} hal_rotor_t;

/** Engine sensors. */
typedef struct {
    float n1;        /**< Gas-generator speed, percent. */
    float tot;       /**< Turbine outlet temperature, deg C. */
    float torque;    /**< Output torque, percent of maximum continuous. */
    float oil_press; /**< Oil pressure, bar. */
} hal_engine_sens_t;

/** Actuator and hydraulic feedback. */
typedef struct {
    float pos[HAL_ACTS];      /**< Servo position (LVDT), -1..1. */
    float wrap[HAL_ACTS];     /**< This lane's servo drive read back, -1..1. */
    float hyd[HAL_HYD];       /**< Hydraulic pressure, bar. */
    bool engaged;             /**< This lane's servo engage relay closed (read back). */
} hal_act_fb_t;

/** Electrical power monitor. */
typedef struct {
    float bus_volts; /**< Lane power bus, V. */
} hal_power_t;

/** Cockpit discretes and autopilot panel. */
typedef struct {
    bool wow;                             /**< Weight on wheels (this lane's switch). */
    uint8_t eng_switch[HAL_ENGINES];      /**< HAL_ENG_SW_* per engine. */
    bool maint_switch;                    /**< Ground maintenance switch. */
    bool direct_law;                      /**< Pilot-selected direct law. */
    uint32_t buttons;                     /**< HAL_BTN_* pressed since the last read. */
    float sel_hdg;                        /**< Selected heading, rad. */
    float sel_alt;                        /**< Selected altitude, m. */
    float sel_spd;                        /**< Selected ground speed, m/s. */
    float wp_n, wp_e;                     /**< Waypoint, m. */
} hal_cockpit_t;

/** Servo commands of this lane. */
typedef struct {
    float pos[HAL_ACTS]; /**< Commanded servo position, -1..1. */
    bool engage;         /**< Close this lane's servo engage relay. */
    bool aux_pump;       /**< Run the electric hydraulic pump (ground only). */
} hal_act_cmd_t;

/** Engine commands of this lane. */
typedef struct {
    float wf[HAL_ENGINES];          /**< Fuel flow demand, 0..1 of maximum. */
    bool starter[HAL_ENGINES];      /**< Starter motor. */
    bool ignition[HAL_ENGINES];     /**< Igniters. */
    bool fuel_valve[HAL_ENGINES];   /**< Fuel shut-off valve open. */
} hal_engine_cmd_t;

/** Crew annunciator outputs: master lamps and aural alert generator. */
typedef struct {
    bool master_warning;  /**< MASTER WARNING lamp (flashing red). */
    bool master_caution;  /**< MASTER CAUTION lamp (amber). */
    uint8_t aural;        /**< Aural alert to sound: crew-alert message number + 1, 0 for none. */
} hal_annunc_t;

/** Operations a platform provides. Each returns HAL_OK when the data are valid. */
typedef struct {
    uint8_t (*lane_id)(void *ctx);                                         /**< Lane strapping, 0..2. */
    hal_status_t (*imu_read)(void *ctx, hal_imu_t *out);                   /**< Read the IMU. */
    hal_status_t (*ahrs_read)(void *ctx, hal_ahrs_t *out);                 /**< Read the AHRS. */
    hal_status_t (*air_read)(void *ctx, hal_air_t *out);                   /**< Read air data. */
    hal_status_t (*radalt_read)(void *ctx, hal_radalt_t *out);             /**< Read the radar altimeter. */
    hal_status_t (*gnss_read)(void *ctx, hal_gnss_t *out);                 /**< Read the GNSS receiver. */
    hal_status_t (*inceptors_read)(void *ctx, hal_inceptors_t *out);       /**< Read the inceptors. */
    hal_status_t (*rotor_read)(void *ctx, hal_rotor_t *out);               /**< Read rotor speed. */
    hal_status_t (*engine_read)(void *ctx, uint8_t eng, hal_engine_sens_t *out); /**< Read an engine. */
    hal_status_t (*act_fb_read)(void *ctx, hal_act_fb_t *out);             /**< Read actuator feedback. */
    hal_status_t (*power_read)(void *ctx, hal_power_t *out);               /**< Read the power bus. */
    hal_status_t (*cockpit_read)(void *ctx, hal_cockpit_t *out);           /**< Read cockpit discretes. */
    hal_status_t (*act_write)(void *ctx, const hal_act_cmd_t *cmd);        /**< Drive the servos. */
    hal_status_t (*engine_write)(void *ctx, const hal_engine_cmd_t *cmd);  /**< Drive the engines. */
    hal_status_t (*ccdl_send)(void *ctx, uint8_t ch, const void *msg, uint16_t len); /**< Broadcast on the CCDL. */
    hal_status_t (*ccdl_recv)(void *ctx, uint8_t from, uint8_t ch, void *buf, uint16_t size,
                              uint16_t *len);                              /**< Latest CCDL message from a lane. */
    hal_status_t (*bus_send)(void *ctx, const void *msg, uint16_t len);    /**< Send on the display data bus. */
    uint16_t (*maint_recv)(void *ctx, void *buf, uint16_t size);           /**< Maintenance port input; bytes read. */
    hal_status_t (*maint_send)(void *ctx, const void *msg, uint16_t len);  /**< Maintenance port output. */
    hal_status_t (*nvm_read)(void *ctx, uint32_t addr, void *buf, uint32_t len);        /**< Read NVM. */
    hal_status_t (*nvm_write)(void *ctx, uint32_t addr, const void *buf, uint32_t len); /**< Write NVM. */
    hal_status_t (*bit_ram)(void *ctx);                                    /**< RAM test of the test region. */
    hal_status_t (*bit_rom)(void *ctx, uint32_t *computed, uint32_t *expected); /**< Program CRC. */
    hal_status_t (*bit_wdg)(void *ctx);                                    /**< Watchdog circuit test. */
    hal_status_t (*bit_io)(void *ctx);                                     /**< Analog and discrete wrap-around test. */
    /** Drive the crew annunciators (master lamps and aural alert generator). */
    hal_status_t (*annunc_write)(void *ctx, const hal_annunc_t *a);
    /** Latest flight-management route from the mission data loader (HAL_E_INVALID: none). */
    hal_status_t (*route_read)(void *ctx, hal_route_t *out);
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
