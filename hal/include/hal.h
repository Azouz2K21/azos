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
/** Number of fuel tanks: the main tank and one supply tank per engine (HAL_TANK_*). */
#define HAL_FUEL_TANKS 3u

/** Actuator indices. */
enum {
    HAL_ACT_FWD = 0,   /**< Swashplate forward servo. */
    HAL_ACT_LEFT = 1,  /**< Swashplate left servo. */
    HAL_ACT_RIGHT = 2, /**< Swashplate right servo. */
    HAL_ACT_TAIL = 3   /**< Tail-rotor pitch servo. */
};

/** Fuel tank indices of hal_fuel_t::qty. Supply tank 1 feeds engine 1, supply tank 2 engine 2. */
enum {
    HAL_TANK_MAIN = 0,    /**< Main tank: transfer pumps feed the supply tanks from it. */
    HAL_TANK_SUPPLY1 = 1, /**< Supply tank of engine 1. */
    HAL_TANK_SUPPLY2 = 2  /**< Supply tank of engine 2. */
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

/** IMU status word bits (hal_imu_t.status). */
enum {
    HAL_IMU_ST_GYRO_SAT = 1u << 0,  /**< A gyro is outside its input range. */
    HAL_IMU_ST_ACC_SAT = 1u << 1,   /**< An accelerometer is outside its input range. */
    HAL_IMU_ST_TEMP = 1u << 2,      /**< Sensor temperature outside the operating range. */
    HAL_IMU_ST_BIT_FAIL = 1u << 3   /**< Internal continuous BIT failed. */
};

/** IMU self-test result (hal_imu_t.self_test). */
enum { HAL_IMU_ST_NOT_RUN = 0u, HAL_IMU_ST_PASS = 1u, HAL_IMU_ST_FAIL = 2u };

/** Inertial measurement unit (body axes x forward, y right, z down). */
typedef struct {
    float p, q, r;     /**< Angular rates, rad/s. */
    float ax, ay, az;  /**< Specific force, m/s^2. */
    float temp;        /**< Sensor temperature, deg C. */
    uint16_t status;   /**< HAL_IMU_ST_* bits, 0 when healthy. */
    uint8_t self_test; /**< Power-on self-test result, HAL_IMU_ST_NOT_RUN/PASS/FAIL. */
} hal_imu_t;

/** Attitude and heading reference. */
typedef struct {
    float phi, theta, psi; /**< Roll, pitch, heading, rad (heading 0..2 pi). */
} hal_ahrs_t;

/** Air data: raw probe measurements of this lane (pitot-static, air temperature, probe
 *  heaters) and the air data computed from them by the flight computer. */
typedef struct {
    float ias;          /**< Computed (indicated) airspeed, m/s (unreliable below about 15 m/s). */
    float baro_alt;     /**< Pressure altitude, m. */
    float baro_rate;    /**< Pressure altitude rate, m/s up. */
    float p_total;      /**< Raw: pitot (total) pressure, Pa. */
    float p_static;     /**< Raw: static pressure, Pa. */
    float tat;          /**< Raw: total air temperature probe, deg C. */
    float pitot_heat_a; /**< Raw: pitot heater current, A. */
    float tat_heat_a;   /**< Raw: air temperature probe heater current, A. */
} hal_air_t;

/** Three-axis magnetometer (body axes x forward, y right, z down). */
typedef struct {
    float bx, by, bz;   /**< Magnetic flux density, nT. */
} hal_mag_t;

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

/**
 * Engine monitoring sensors (power turbine, fuel feed and oil), one set per engine. Read by
 * each lane for monitoring only; not exchanged on the cross-channel data link.
 */
typedef struct {
    float n2;            /**< Power-turbine speed, percent of nominal (100 % drives the rotor at 100 %). */
    float fuel_flow;     /**< Fuel mass flow to the engine (flowmeter), kg/h. */
    float fuel_press;    /**< Fuel pressure at the engine inlet, downstream of the filter, bar gauge. */
    float oil_temp;      /**< Engine oil temperature, deg C. */
    bool chip;           /**< Engine magnetic chip detector bridged by debris. */
    bool filter_bypass;  /**< Fuel filter impending-bypass switch (differential pressure high). */
} hal_engine_mon_t;

/** Transmission sensors: gearbox oil systems, chip detectors, torque and vibration. */
typedef struct {
    float mgb_oil_press;  /**< Main gearbox oil pressure, bar gauge. */
    float mgb_oil_temp;   /**< Main gearbox oil temperature, deg C. */
    float tgb_oil_temp;   /**< Tail gearbox oil temperature, deg C. */
    float mgb_torque;     /**< Main gearbox input torque, percent of the twin-engine limit. */
    float vib_1r;         /**< Main rotor once-per-revolution vibration (cabin vertical), in/s. */
    float vib_nr;         /**< Main rotor blade-passage (4 per revolution) vibration, in/s. */
    float vib_tr_shaft;   /**< Tail drive shaft hanger-bearing vibration, in/s. */
    bool mgb_chip;        /**< Main gearbox chip detector bridged. */
    bool tgb_chip;        /**< Tail gearbox chip detector bridged. */
} hal_drivetrain_t;

/** Fuel system sensors. */
typedef struct {
    float qty[HAL_FUEL_TANKS];      /**< Fuel mass per tank (HAL_TANK_*), capacitance probes, kg. */
    bool low_level[HAL_ENGINES];    /**< Supply-tank low-level switch: fuel below the switch. */
    bool boost_press[HAL_ENGINES];  /**< Supply-tank boost pump pressure switch: pump delivering. */
    bool xfer_press[HAL_ENGINES];   /**< Transfer pump pressure switch: pump delivering. */
} hal_fuel_t;

/* ---- Actuator bus: one Motor Control Electronics (MCE) channel per lane in each actuator ---- */

/** MCE channel states (hal_mce_status_t::state). */
enum {
    HAL_MCE_ST_TEST = 0,    /**< Power-up or reset self-test running; power stage off. */
    HAL_MCE_ST_STANDBY = 1, /**< Healthy, power stage off (engage discrete open or not requested). */
    HAL_MCE_ST_ENGAGED = 2, /**< Closing the position loop on the actuator. */
    HAL_MCE_ST_FAILED = 3   /**< A latched fault: power stage isolated until a reset. */
};

/* MCE built-in-test word (hal_mce_status_t::bit). Faults are latched by the MCE until a reset
   request; HAL_MCE_BIT_TEMP_WARN and HAL_MCE_BIT_UNDERVOLT follow the condition. */
#define HAL_MCE_BIT_CMD_TIMEOUT 0x00000001u  /**< Engaged with no fresh, intact command for 25 ms. */
#define HAL_MCE_BIT_CMD_INVALID 0x00000002u  /**< Consecutive commands failing the check word or range. */
#define HAL_MCE_BIT_LVDT        0x00000004u  /**< Ram LVDT sum (demodulation) check failed. */
#define HAL_MCE_BIT_COIL_OPEN   0x00000008u  /**< Coil or winding open: the current does not follow its demand. */
#define HAL_MCE_BIT_COIL_SHORT  0x00000010u  /**< Coil or winding short: resistance estimate too low. */
#define HAL_MCE_BIT_PWR_STAGE   0x00000020u  /**< Power stage output disagrees with demand, or over-current. */
#define HAL_MCE_BIT_ISENSE      0x00000040u  /**< Control and monitor current sensors disagree. */
#define HAL_MCE_BIT_OVERTEMP    0x00000080u  /**< Coil or electronics above its limit: shut down. */
#define HAL_MCE_BIT_TEMP_WARN   0x00000100u  /**< Coil or electronics temperature high (warning). */
#define HAL_MCE_BIT_UNDERVOLT   0x00000200u  /**< Supply below its minimum: power stage inhibited. */
#define HAL_MCE_BIT_JAM         0x00000400u  /**< Ram does not move with every engaged channel saturated the same way. */
#define HAL_MCE_BIT_SEC_SLIDE   0x00000800u  /**< Secondary slide displaced: primary spool jammed (DDV). */
#define HAL_MCE_BIT_PBIT        0x00001000u  /**< The self-test failed (with the failing monitor's bit). */
/** Bits that put the channel in HAL_MCE_ST_FAILED (the others are reported only). */
#define HAL_MCE_BIT_FAILING (HAL_MCE_BIT_CMD_TIMEOUT | HAL_MCE_BIT_CMD_INVALID | HAL_MCE_BIT_LVDT | \
                             HAL_MCE_BIT_COIL_OPEN | HAL_MCE_BIT_COIL_SHORT | HAL_MCE_BIT_PWR_STAGE | \
                             HAL_MCE_BIT_ISENSE | HAL_MCE_BIT_OVERTEMP | HAL_MCE_BIT_PBIT)

/* MCE discretes (hal_mce_status_t::disc). */
#define HAL_MCE_DISC_BYPASS1   0x01u  /**< Bypass valve of ram half 1 (hydraulic system 1) open. */
#define HAL_MCE_DISC_BYPASS2   0x02u  /**< Bypass valve of ram half 2 (hydraulic system 2) open. */
#define HAL_MCE_DISC_ENGAGE_IN 0x04u  /**< The lane's engage discrete is seen closed. */
#define HAL_MCE_DISC_EMA       0x08u  /**< Electromechanical actuator (no hydraulics, no spool). */

/** Bytes of the canonical serialisation of an MCE command (hal_mce_cmd_t::check). */
#define HAL_MCE_CMD_BYTES 10u
/** Bytes of the canonical serialisation of an MCE status (hal_mce_status_t::check). */
#define HAL_MCE_STATUS_BYTES 48u

/**
 * Command from this lane to its channel of one actuator's MCE, sent every FCC frame (160 Hz).
 * check is the CRC-32 (azos_crc32) of the canonical little-endian serialisation: actuator
 * index, lane, seq, flags (bit 0 engage, bit 1 reset), the IEEE-754 bits of pos, two zero
 * bytes (HAL_MCE_CMD_BYTES in all). The MCE accepts a command only with a new seq, a matching
 * check word and |pos| <= 1.05.
 */
typedef struct {
    float pos;       /**< Ram position demand, normalised -1..1 (force-fight equalisation included). */
    uint8_t engage;  /**< 1: engage this channel (needs the lane's engage discrete closed too). */
    uint8_t reset;   /**< 1: clear the channel's latched faults and repeat its self-test. */
    uint8_t seq;     /**< Frame counter, +1 every FCC frame (freshness). */
    uint8_t spare;   /**< Zero. */
    uint32_t check;  /**< End-to-end check word, see above. */
} hal_mce_cmd_t;

/**
 * Status of this lane's channel of one actuator's MCE, refreshed by the MCE at 1.6 kHz. check is
 * the CRC-32 of the canonical little-endian serialisation: actuator index, lane, seq (2 bytes),
 * state, disc, xalive, spare, bit (4 bytes), then the IEEE-754 bits of pos, inner, cmd, current,
 * temp_coil, temp_elec, supply, dp[0], dp[1] (HAL_MCE_STATUS_BYTES in all).
 */
typedef struct {
    uint16_t seq;        /**< Status counter, +1 every MCE cycle (freshness). */
    uint8_t state;       /**< HAL_MCE_ST_*. */
    uint8_t disc;        /**< HAL_MCE_DISC_* discretes. */
    uint8_t xalive;      /**< Bit k: channel k of this actuator is heard on the intra-actuator link. */
    uint8_t spare;       /**< Zero. */
    uint32_t bit;        /**< HAL_MCE_BIT_* built-in-test word. */
    float pos;           /**< Ram position from this channel's LVDT, normalised -1..1. */
    float inner;         /**< DDV spool position, -1..1 of rated opening; EMA motor speed, rad/s. */
    float cmd;           /**< Position command the channel is tracking, -1..1. */
    float current;       /**< Coil (DDV) or q-axis winding (EMA) current, A (control sensor). */
    float temp_coil;     /**< Coil or winding temperature, deg C. */
    float temp_elec;     /**< Electronics (power stage) temperature, deg C. */
    float supply;        /**< Channel supply voltage, V. */
    float dp[HAL_HYD];   /**< Load pressure of each ram half, bar (0 for an EMA). */
    uint32_t check;      /**< End-to-end check word, see above. */
} hal_mce_status_t;

/** Actuator and hydraulic feedback. */
typedef struct {
    float pos[HAL_ACTS];      /**< Servo position (LVDT), -1..1. */
    float wrap[HAL_ACTS];     /**< This lane's servo drive read back, -1..1. */
    float hyd[HAL_HYD];       /**< Hydraulic pressure, bar. */
    bool engaged;             /**< This lane's servo engage relay closed (read back). */
    hal_mce_status_t mce[HAL_ACTS]; /**< Latest status of this lane's MCE channel of each actuator. */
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
    bool engage;         /**< Close this lane's servo engage relay (engage discrete to its MCE channels). */
    bool aux_pump;       /**< Run the electric hydraulic pump (ground only). */
    hal_mce_cmd_t mce[HAL_ACTS]; /**< Actuator-bus command to this lane's MCE channel of each actuator. */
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

/** Conditions that drive the inceptor shaker (hal_inceptor_cue_t::shaker_src bits). */
enum {
    HAL_CUE_SRC_BANK = 1u << 0,                    /**< Bank angle at the envelope limit. */
    HAL_CUE_SRC_PITCH = 1u << 1,                   /**< Pitch attitude at the envelope limit. */
    HAL_CUE_SRC_SPEED = HAL_CUE_SRC_PITCH << 1u,   /**< Airspeed at the never-exceed speed. */
    HAL_CUE_SRC_NR_LOW = HAL_CUE_SRC_SPEED << 1u,  /**< Rotor speed low. */
    HAL_CUE_SRC_VRS = HAL_CUE_SRC_NR_LOW << 1u     /**< Vortex-ring state risk. */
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
    float coll_stop;    /**< Lever position of the power-limit soft stop, 0..1 (1: no stop). */ /* rules: allow TYPES -- until azos_types.h */
    float coll_detent;  /**< Lever position of the detent, 0..1; negative: no detent. */ /* rules: allow TYPES -- until azos_types.h */
    float shaker;       /**< Cyclic and pedal shaker level, 0..1. */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t shaker_src; /**< HAL_CUE_SRC_* bits of the conditions driving the shaker. */ /* rules: allow TYPES -- until azos_types.h */
    uint8_t stop_src;   /**< HAL_CUE_STOP_* limit that places the soft stop. */ /* rules: allow TYPES -- until azos_types.h */
    bool oei;           /**< The soft stop is at the one-engine-inoperative limits. */ /* rules: allow TYPES -- until azos_types.h */
    bool valid;         /**< Cues computed from valid data; false: inceptor feel at rest. */ /* rules: allow TYPES -- until azos_types.h */
} hal_inceptor_cue_t;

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
    /** Read an engine's monitoring sensors (N2, fuel flow and pressure, oil temperature, chip). */
    hal_status_t (*engine_mon_read)(void *ctx, uint8_t eng, hal_engine_mon_t *out);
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
