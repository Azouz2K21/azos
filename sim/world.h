/**
 * @file world.h
 * @brief Simulation backplane: three flight-control lanes on AZOS, their hardware (sensors,
 *        cross-channel data link, servo engage relays, watchdogs, NVM), the aircraft model,
 *        the cockpit and fault injection. Steps in lockstep once per AZOS tick (625 us, 1.6 kHz).
 */
#ifndef WORLD_H
#define WORLD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "azos/azos.h"
#include "azos_port_host.h"
#include "bus_types.h"
#include "camera.h"
#include "lidar.h"
#include "drivetrain.h"
#include "ecu_host.h"
#include "elec.h"
#include "fcs_lane.h"
#include "hal_sitl.h"
#include "heli.h"
#include "actuator.h"
#include "bcu_host.h"
#include "mon_host.h"
#include "obstacles.h"
#include "route_plan_types.h"
#include "sensors.h"
#include "terrain_job.h"
#include "vision_unit.h"
#include "world_params.h"

/** Sensor groups that can be faulted. */
enum { SF_IMU = 0, SF_AHRS, SF_AIR, SF_RADALT, SF_GNSS, SF_INCEPT, SF_LVDT, SF_NR, SF_COUNT };

/** Sensor fault modes. */
enum { FM_NONE = 0, FM_FREEZE, FM_BIAS, FM_NOISE, FM_HARDOVER, FM_INVALID, FM_DRIFT, FM_COUNT };

/** Lane processor faults. */
enum { LF_NONE = 0, LF_HALT, LF_HARDOVER, LF_BABBLE };

/** Common software fault of the three primary lanes (fault injection, "fault common ..."). */
enum {
    CF_NONE = 0,
    CF_HALT,   /**< All three halt in the same step. */
    CF_FREEZE, /**< All three keep sending the command they sent when the fault began. */
    CF_RAMP,   /**< As FREEZE, and the forward servo command runs away at common_rate. */
    CF_COUNT
};

/** Lane power and run state (backplane view). */
enum { LP_OFF = 0, LP_WAIT_BOOT, LP_RUNNING, LP_HALTED };

/** One sensor fault. */
typedef struct {
    uint8_t mode;       /**< FM_*. */
    double value;       /**< Bias, noise level, drift rate. */
    double t0;          /**< Injection time. */
    bool frozen;        /**< Freeze captured. */
} sensor_fault_t;

/** One lane on the backplane. */
typedef struct {
    bool powered;                 /**< Lane powered: its power switch on and its power supply delivering. */
    bool sw;                      /**< Lane power switch (after the hold-up reservoir: OFF cuts the lane at once). */
    uint8_t run;                  /**< LP_*. */
    uint64_t boot_at_ms;          /**< Backplane time of the next boot. */
    uint32_t boots;               /**< Boots since simulator start. */
    azos_t os;                    /**< AZOS instance. */
    azos_port_host_t host;        /**< Host port. */
    azos_port_t port;             /**< Port table. */
    hal_sitl_io_t io;             /**< Device registers. */
    hal_t hal;                    /**< HAL bound to the registers. */
    fcs_lane_t fcs;               /**< Flight control software. */
    uint32_t kicks_seen;          /**< Watchdog services seen. */
    uint64_t last_kick_ms;        /**< Time of the last service. */
    bool relay;                   /**< Servo engage relay closed (hardware). */
    bool forced_open;             /**< Relay opened by the other lanes' 2oo3 disconnect. */
    uint8_t lane_fault;           /**< LF_*. */
    sensor_fault_t sf[SF_COUNT];  /**< Sensor faults. */
    hal_sitl_io_t frozen;         /**< Values captured for freeze faults. */
    fcs_bus_msg_t tlm;            /**< Latest telemetry frame. */
    bool tlm_ok;                  /**< Telemetry received since boot. */
    uint32_t tlm_count;           /**< Telemetry frames seen. */
    double drive[HELI_ACTS];      /**< Servo drive actually applied by this lane. */
    uint64_t nvm_saved_ms;        /**< Last NVM save. */
    double bias_seed[WORLD_BIAS_SEEDS]; /**< Per-lane sensor calibration offsets. */
    bool engaged_prev;            /**< Engagement in the previous step (events). */
    uint8_t state_prev;           /**< Lane state in the previous step (events). */
    uint32_t ccdl_sent[HAL_CCDL_CHANNELS]; /**< Messages already delivered, by channel. */
    uint64_t boot_ms;             /**< Time of the last boot. */
    bool nan_seen;                /**< The lane holds a record of a value that is not a number (event sent). */
} sim_lane_t;

/** Cockpit as set by the pilot. */
typedef struct {
    double lon, lat, coll, ped;   /**< Inceptors. */
    uint8_t eng_sw[HELI_ENGINES]; /**< Engine switches. */
    bool maint_sw;                /**< Maintenance switch. */
    bool direct_sw;               /**< Direct law. */
    uint32_t buttons;             /**< Buttons waiting to be latched in each lane. */
    double sel_hdg_deg, sel_alt, sel_spd, wp_n, wp_e; /**< Selections. */
} cockpit_t;

/** An event for the ground station (ring of WORLD_EVENTS in world_t). */
typedef struct {
    double t;
    char level[WORLD_EVENT_LEVEL_LEN];
    char text[WORLD_EVENT_TEXT_LEN];
} world_event_t;

/** A maintenance reply line for the ground station (ring of WORLD_REPLIES in world_t). */
typedef struct {
    uint8_t lane;
    char text[HAL_MAINT_MAX];
} world_reply_t;

/** Weather beyond the mean wind (world_t wind_from, wind_speed, turb). */
typedef struct {
    double shear;        /**< Wind profile exponent: wind at height h is the wind x (h / 10 m)^shear. */
    double gust_amp;     /**< Discrete gusts: largest peak, m/s (0 = none). */
    double gust_period;  /**< Mean time between gusts, s. */
    double oat;          /**< Outside air temperature at the field, deg C. */
    double elev;         /**< Field elevation, m. */
    double vis;          /**< Visibility, m (display and camera). */
    double cloud_base;   /**< Cloud base above the field, m (display and camera). */
    double cloud_cover;  /**< Cloud cover 0..1 (display and camera). */
    double rain;         /**< Rain 0..1 (display and camera). */
    double hour;         /**< Local time of day, h (display and camera). */
    bool mb_on;          /**< A microburst is present. */
    double mb_n, mb_e;   /**< Microburst centre, m. */
    double mb_radius;    /**< Downdraft core radius, m. */
    double mb_speed;     /**< Peak downdraft, m/s. */
    double gust_t;       /**< Time into the present gust, s (< 0: between gusts). */
    double gust_len, gust_peak, gust_to, gust_vert, gust_next; /**< Present gust and the next. */
    double sigma, delta, theta; /**< Atmosphere at the aircraft (ratios to ISA sea level). */
} world_env_t;

/** A command waiting for its time (scenario events and the "at" command). */
typedef struct {
    double t;            /**< Due time: simulation s, or s after release while not armed. */
    bool armed;          /**< t is absolute (false: relative to the aircraft release). */
    char cmd[WORLD_CMD_LEN]; /**< Simulator command. */
} world_sched_t;

/** A waypoint of the mission data loader, as entered or as uploaded (sim/mission.c). */
typedef struct {
    double lat, lon;     /**< Position, deg WGS-84. */
    double n, e;         /**< The same in the simulator's frame (north and east of the origin), m. */
    double alt;          /**< Altitude, m: above the origin elevation, or above mean sea level (msl). */
    bool msl;            /**< alt is above mean sea level. */
    double spd;          /**< Ground speed on the leg to it, m/s. */
    double msa;          /**< Minimum safe altitude of the leg to it, m above mean sea level; NAN:
                              none declared. */
    uint8_t type;        /**< HAL_WPT_*. */
} sim_wpt_t;

/** A route of the mission data loader in the simulator's frame and units. */
typedef struct {
    uint8_t n;                      /**< Waypoints. */
    double elev;                    /**< Reference (origin) elevation the uploaded route carries, m above MSL. */
    sim_wpt_t wpt[HAL_ROUTE_MAX];   /**< Waypoints; uploaded: alt above elev (msl false). */
} sim_route_t;

/** Mission data loader: the flight-management route sent to the lanes (sim/mission.c). */
typedef struct {
    sim_route_t draft;   /**< Route being entered (route add, route addgeo). */
    hal_route_t up;      /**< Route uploaded to the lanes (WGS-84, scaled integers). */
    sim_route_t loc;     /**< The uploaded route in the simulator's frame and units. */
    bool uploaded;       /**< A route has been uploaded. */
    uint32_t next_id;    /**< Last upload number used. */
    uint8_t corrupt;     /**< Lane bits whose copy carries a corrupted CRC (fault injection). */
    hal_obstacles_t obst_up; /**< Obstacle list uploaded with the route (same upload number; empty
                                  when the flight computers are not told of the obstacles). */
    uint8_t obst_corrupt;    /**< Lane bits whose copy of the obstacle list carries a corrupted CRC
                                  (fault injection). */
    bool msa_on;             /**< `route terrain on`: the upload carries the minimum safe altitude of
                                  every leg (sim/route_plan.h) and is refused without terrain data. */
    route_plan_t plan;       /**< The last plan made: of the draft (`route plan`) or of the upload. */
    route_plan_t up_plan;    /**< The plan of the uploaded route, made at its upload. */
    double terrain_km;       /**< Length of the uploaded route from the aircraft, km. */
    double terrain_off_km;   /**< Of it, off the simulator's terrain grids (sim/terrain.h), km. */
} world_mission_t;

/** Simulation step: one AZOS tick of every lane, us. */
#define WORLD_STEP_US AZOS_TICK_US
/** Simulation steps per second (1600). */
#define WORLD_STEPS_PER_S (PHYS_US_PER_S / WORLD_STEP_US)

/** Whole simulation. */
typedef struct world_s {
    uint64_t steps;                /**< Steps since start (backplane ticks). */
    uint64_t us;                   /**< Backplane time, us. */
    uint64_t ms;                   /**< Backplane time, whole ms (us / 1000). */
    /** The backplane runs in real time (azos_sitl): each lane's tick is released at a host
        time (azos_port_host_t release_us) and its frame deadline is watched. Off in the tests,
        which run as fast as they can. */
    bool realtime;
    sim_lane_t lane[HAL_LANES];    /**< Lanes. */
    heli_t heli;                   /**< Aircraft. */
    heli_in_t hin;                 /**< Aircraft inputs and faults. */
    cockpit_t ck;                  /**< Cockpit. */
    bool hold;                     /**< Aircraft frozen until the lanes engage (air resets). */
    uint64_t hold_until_ms;        /**< Latest release of the hold. */
    uint32_t rng;                  /**< Sensor noise. */
    bool hyd_fail[HELI_HYD_SYSTEMS]; /**< Hydraulic faults. */
    bool eng_flameout[HELI_ENGINES], eng_hotstart[HELI_ENGINES]; /**< Engine faults. */
    bool eng_hungstart[HELI_ENGINES];      /**< Engine fault: hung start. */
    int eng_blowout[HELI_ENGINES];         /**< Transient flame-out: steps left with no combustion. */
    hal_annunc_t annunc;                   /**< Cockpit annunciators as lit by the lanes. */
    uint8_t act_fault[HELI_ACTS];  /**< Injected servo failure of each actuator: heli_act_fault_t
                                        (HELI_ACTF_NONE, HELI_ACTF_JAM, HELI_ACTF_SLOW; heli.h). */
    act_sys_t acts;                /**< Actuators and their MCE channels (sim/actuator.c). */
    double wind_from, wind_speed, turb; /**< Environment: mean wind at 10 m and turbulence. */
    world_env_t env;               /**< Weather and atmosphere. */
    bool tr_drive_fail;            /**< Fault: tail rotor drive. */
    drivetrain_t dt;               /**< Drive train, engine oil and fuel system (drivetrain.h). */
    elec_t elec;                   /**< Electrical power system (elec.h). */
    bcu_host_t bcu;                /**< Backup control unit and its computer (bcu_host.h). */
    mon_unit_t mon[HAL_LANES];     /**< Lane monitors and their computers, one per lane (mon_host.h). */
    ecu_host_t ecu;                /**< Engine control units and their computers (ecu_host.h). */
    double mon_reset_left;         /**< Time MON RESET stays pressed, s. */
    double fmu_hold[HELI_ENGINES]; /**< Last fuel demand a lane gave each fuel metering unit. */
    bool fmu_reversion;            /**< A fuel metering unit gets no fuel demand: it governs by itself. */
    uint32_t sw_off_us[HELI_ENGINES]; /**< Time each engine switch has been out of IDLE and FLY, us (saturating at the valve's hold time). */
    uint8_t common_fault;          /**< CF_*: common software fault of the three lanes. */
    double common_cmd[HELI_ACTS];  /**< Servo commands frozen when it began. */
    double common_t0;              /**< When it began, simulation s. */
    double common_rate;            /**< CF_RAMP: runaway of the forward servo command, 1/s. */
    world_sched_t sched[WORLD_SCHED]; /**< Timed commands. */
    uint32_t n_sched;              /**< Timed commands waiting. */
    bool vis_auto;                /**< The vision computer (with the cameras and the lidar) is powered from the start and
                                       whenever no scenario runs: the interactive simulator's default (sitl_main.c).
                                       A scenario switches it itself. False in the tests. */
    bool scn_active;               /**< A scenario is running. */
    char scn_id[WORLD_SCN_ID_LEN]; /**< Its identifier. */
    char scn_name[WORLD_SCN_NAME_LEN]; /**< Its name. */
    double scn_t0;                 /**< Its time zero (aircraft release), simulation s; < 0 before. */
    char nvm_dir[WORLD_DIR_LEN];   /**< Where lane NVM files are kept ("" for none). */
    world_event_t ev[WORLD_EVENTS];/**< Event ring. */
    uint32_t ev_head, ev_count;    /**< Ring state (count = total written). */
    world_reply_t rep[WORLD_REPLIES]; /**< Reply ring. */
    uint32_t rep_head, rep_count;  /**< Ring state (count = total written). */
    double gnss_hold_t;            /**< Last GNSS update. */
    hal_gnss_t gnss_truth;         /**< GNSS sample (10 Hz). */
    bool crash_reported;           /**< Crash event sent. */
    uint8_t fcs_src;               /**< Lane used for FCS telemetry. */
    uint64_t epoch_ms;             /**< Start of frame 0 of the lanes (frame alignment). */
    uint32_t resets;               /**< Simulator resets (schema resend). */
    uint32_t btn_seen;             /**< Cockpit buttons pressed (HAL_BTN_*) since the pilot guidance last
                                        looked (sim/sitl_main.c, sim/advice.h). */
    world_mission_t mis;           /**< Mission data loader. */
    /* Geo-reference ("geo origin"): where the flat world sits on the Earth. North and east are
       the azimuthal-equidistant projection about the origin (groundstation/js/geo.js); heights
       are above the origin's elevation. */
    double geo_lat, geo_lon;       /**< Origin, deg WGS84. */
    double geo_elev;               /**< Origin elevation, m above MSL; "env reset" restores the field elevation to it. */
    char geo_name[WORLD_GEO_NAME_LEN]; /**< Origin name ("" when none was given). */
    double mag_ned[AX_N];          /**< Earth's magnetic field at the aircraft (WMM2025) along the
                                        simulator's north, east and down axes, nT. */
    double mag_var;                /**< Magnetic variation (declination) at the aircraft, rad east of true north. */
    double geo_conv;               /**< True bearing of the simulator's north axis at the aircraft, rad
                                        (grid convergence: 0 at the origin). A true heading is the
                                        simulator's heading plus it. */
    terrain_t terrain;             /**< Terrain about the origin; flat ground at height 0 when not loaded. */
    char terrain_dir[WORLD_DIR_LEN]; /**< Folder searched for a grid after "geo origin" ("" for none). */
    terrain_job_t tj;              /**< Terrain grids being built along a route (sim/terrain_job.h). */
    double tj_next;                /**< Clock time of the next look at that job, s. */
    char www_root[WORLD_DIR_LEN];  /**< The ground-station folder: the terrain tool is next to it ("" when not known). */
    bool off_grid;                 /**< The aircraft is outside the terrain grid (reported once). */
    bool ground_ig;                /**< The image generator's terrain sets the ground (sim/ig_host.c):
                                        terrain.corr is slewed to ground_ig_corr; otherwise to 0. */
    double ground_ig_corr;         /**< IG terrain minus the simulator's terrain under the aircraft, m. */
    uint32_t start_serial;         /**< Counts world_start: a ground answer names the start it belongs to. */
    uint64_t start_ms;             /**< Backplane time of the last start, ms. */
    bool ground_snap;              /**< No ground answer since the start yet: the first is taken at once. */
    sim_buses_t bus;               /**< Avionics buses and their devices (sim/devices). */
    sens_world_t sens;             /**< Sensor error models and their settings (sim/sensors.h). */
    sim_obstacles_t obs;           /**< Obstacles, collisions and scenario checks (sim/obstacles.h). */
    sim_camera_t cam;              /**< Forward stereo camera pair and its renderer (sim/camera.h). */
    sim_vision_t vis;              /**< Vision computer: obstacle detection with the cameras (sim/vision_unit.h). */
    sim_lidar_t lid;               /**< Obstacle lidar, read by the vision computer (sim/lidar.h). */
} world_t;



void world_init(world_t *w, const char *nvm_dir);
void world_reset(world_t *w, heli_reset_t mode);
/** Start anywhere: the aircraft trimmed in the present weather; false when no trim was found. */
bool world_start(world_t *w, const heli_start_t *s);
/** Default weather: ISA, calm, clear, noon. */
void world_env_defaults(world_t *w);
/** Density, pressure and temperature ratios to ISA sea level at height h (m) above the field
    of the weather e (its elevation and temperature; lapse rate 6.5 K/km). */
void world_atmosphere(const world_env_t *e, double h, double *sigma, double *delta, double *theta);

/** The mean wind at a height above the ground as a factor of the wind set (`env wind`, at 10 m):
    1 without shear, else the power law of the surface layer, constant above its top. */
double world_wind_factor(const world_env_t *e, double agl);
/** The grid convergence at the aircraft (geo_conv) and the Earth's magnetic field and variation
    there at today's date (WMM2025, sim/wmm.h), into mag_ned (the simulator's axes) and mag_var;
    called whenever the origin is set and at every GNSS epoch, so both follow the aircraft along a
    route. */
void world_mag_update(world_t *w);
/** WGS-84 position of a point of the simulator's frame, as position codes (hal_geo_t). */
hal_geo_t world_geo(const world_t *w, double n, double e);
/** Latitude and longitude (deg) of a point of the simulator's frame. */
void world_geo_deg(const world_t *w, double n, double e, double *lat, double *lon);
/** Point of the simulator's frame at a latitude and longitude (deg). */
void world_geo_local(const world_t *w, double lat, double lon, double *n, double *e);
/** A position moved north and east by metres (for sensor fault injection). */
hal_geo_t world_geo_shift(hal_geo_t p, double dn, double de);
/** Position code of an angle in degrees (pi / 2^31 rad a code, wrapping at +-180 deg). */
int32_t world_geo_code(double deg);
/** Simulation time, s. */
double world_time(const world_t *w);
/** Queue a command: at simulation time t (armed) or t s after the aircraft release (not armed). */
bool world_schedule(world_t *w, double t, bool armed, const char *cmd);
/** Remove every timed command. */
void world_schedule_clear(world_t *w);
/** Seconds to the next due timed command, or a negative number when none is armed. */
double world_schedule_next(const world_t *w);
/** Pop one due timed command into out; false when none is due. */
bool world_schedule_pop(world_t *w, char *out, size_t size);
/** Uniform random number in [0, 1) from the world generator. */
double world_random(world_t *w);
void world_step(world_t *w);
void world_lane_power(world_t *w, uint8_t lane, bool on);
/** Inject or remove (CF_NONE) the common software fault of the three lanes; rate is for CF_RAMP. */
void world_common_fault(world_t *w, uint8_t kind, double rate);
/** The servo command every lane sends for an actuator while a common fault of kind CF_FREEZE or
    CF_RAMP is present. */
double world_common_cmd(const world_t *w, uint8_t act);
void world_button(world_t *w, uint32_t button);
void world_maint(world_t *w, uint8_t lane, const char *text);
void world_event(world_t *w, const char *level, const char *fmt, ...);

/** Values that are not numbers recorded by the lanes of every world of this process (test
    equipment, tests/nan_watch.c): a control-law input or a command message, as the lanes record
    them until the FCC reset (fcs_p0_t::in_nan_seen, cmd_nan_seen). */
typedef struct {
    unsigned count;              /**< Times a lane began to hold such a record. */
    char first[WORLD_EVENT_TEXT_LEN]; /**< The first: lane, time, what. */
} world_nan_stats_t;
/** The records since the last call, which are then forgotten. */
world_nan_stats_t world_nan_take(void);
void world_save_nvm(world_t *w);
uint8_t world_fcs_lane(const world_t *w);
const char *world_sensor_name(uint8_t s);
const char *world_mode_name(uint8_t m);
/** Ground height above the origin's elevation at (north, east), m: the terrain, or 0 without one. */
double world_ground(const world_t *w, double n, double e);
/** One step of the image generator's ground correction (terrain.corr towards ground_ig_corr, or
    back to 0), dt s; world_step calls it. */
void world_ground_corr_step(world_t *w, double dt);
/** The image generator's first ground answer after a start (within WORLD_GROUND_SNAP_S): the
    correction is taken at once and the aircraft moves with the ground (same height above it). */
void world_ground_snap(world_t *w);
/** Height of the skids above the ground below the aircraft (truth), m. */
double world_agl(const world_t *w);

#endif /* WORLD_H */
