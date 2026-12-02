/**
 * @file ig_host.h
 * @brief Host side of the image generator link: sends the simulated aircraft, its moving parts,
 *        lights, weather, time of day and view to an image generator over CIGI 3.3 / UDP, and
 *        reads back the IG's Start of Frame and Height Of Terrain answers. ICD:
 *        docs/icd/cigi-ig.md.
 *
 * The link runs from the simulator's main loop at IG_FRAME_HZ (wall clock), decoupled from the
 * 1.6 kHz model step.
 *
 * Ground: while the IG answers, its terrain under the aircraft is the simulator's ground (what is
 * seen is what is hit): each answer is compared with the simulator's own terrain at the point
 * asked, and world_t::ground_ig_corr carries the difference (terrain.corr follows it in
 * world_step). Without an IG the correction goes back to 0 and the simulator keeps its own terrain
 * ("ig ground off" keeps it with an IG too).
 *
 * The IG reports its state in an Event Notification (menu open, sound, its view) and asks for
 * things (open a window, acknowledge the alerts, quit): ig_host_pop_command gives the simulator
 * commands to run. The menu pauses the simulation while it is open. The controller's camera button
 * (R1), its look (R1 + right stick), its menu buttons and the aural alerts go the other way, in
 * components (docs/icd/cigi-ig.md).
 *
 * The IG's origin follows the simulator's geo origin ("geo origin", also from a scenario or the
 * ground station's WORLD card): each new geo origin is adopted, with the geoid back to automatic.
 * "ig origin" sets another one, kept until the next geo origin.
 *
 * Commands (also from the ground station):
 *   ig connect <host:port> [local port] | ig off | ig status
 *   ig view cockpit|chase|orbit|tower|free | ig fov <deg>
 *   ig light nav|strobe|landing|search on|off|auto | ig search <pan deg> <tilt deg>
 *   ig origin <lat> <lon> <elev m> | ig geoid <m>|auto | ig tower <n> <e> <height m>
 *   ig date <yyyy-mm-dd>|today | ig menu (open or close the IG's menu) | ig ground on|off
 *   hot                 terrain under the aircraft from the IG (event)
 *   hot <n> <e>         ask the IG for the terrain height at a point (answer as an event)
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_IG_HOST_H
#define SIM_IG_HOST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ig_geo.h"
#include "ig_params.h"
#include "world.h"

/** Camera views of the IG (wire values 0..4, View Mode component state). */
typedef enum { IG_VIEW_COCKPIT, IG_VIEW_CHASE, IG_VIEW_ORBIT, IG_VIEW_TOWER, IG_VIEW_FREE, IG_VIEW_COUNT } ig_view_mode_t;

/** Aircraft lights. */
typedef enum { IG_LIGHT_NAV, IG_LIGHT_STROBE, IG_LIGHT_LANDING, IG_LIGHT_SEARCH, IG_LIGHT_COUNT } ig_light_t;

/** Light switch: automatic, forced on or forced off. */
typedef enum { IG_LIGHT_AUTO, IG_LIGHT_ON, IG_LIGHT_OFF } ig_light_mode_t;

/** Simulation state sent to the IG (wire values 0..2, System State component state). */
typedef enum { IG_SYS_RUNNING, IG_SYS_PAUSED, IG_SYS_CRASHED } ig_sys_state_t;

/** Failure kinds, each reported with its own text and throttled on its own. */
typedef enum {
    IG_FAIL_BAD_MSG, IG_FAIL_NOT_SOF, IG_FAIL_BAD_PACKET, IG_FAIL_UNKNOWN_HOT, IG_FAIL_REFUSED, IG_FAIL_TOO_BIG,
    IG_FAIL_RECV, IG_FAIL_FOREIGN, IG_FAIL_SEND, IG_FAIL_OVERFLOW, IG_FAIL_COUNT
} ig_fail_t;

/** Requests of the IG (IG request in the IG state event, docs/icd/cigi-ig.md). */
typedef enum {
    IG_REQ_NONE, IG_REQ_OPEN_TELEMETRY, IG_REQ_OPEN_GROUNDSTATION, IG_REQ_OPEN_MISSION, IG_REQ_OPEN_LAUNCHER,
    IG_REQ_ACK, IG_REQ_QUIT, IG_REQ_COUNT
} ig_req_t;

/** One ownship terrain request, kept to match its answer (frame number's 4 low bits). */
typedef struct {
    bool used;        /**< Sent and not answered. */
    uint32_t frame;   /**< Host frame it went in. */
    double n, e;      /**< Point, m about the origin. */
    uint32_t start;   /**< world_t start_serial when it was asked. */
} ig_hot_ask_t;

/** One aural alert for the image generator (sim/aural.c chooses it). */
typedef struct {
    uint32_t seq;     /**< Alerts so far (a new number: play it). */
    uint8_t kind;     /**< 0 none, 1 warning, 2 caution. */
    uint8_t msg;      /**< Crew-alert message number. */
    char text[IG_AURAL_TEXT_MAX]; /**< Its text (the clip's name comes from it). */
    bool warning_on;  /**< An unacknowledged warning repeats. */
} ig_aural_t;

/** One terrain query ("hot <n> <e>"). */
typedef struct {
    bool used;        /**< Slot holds a query. */
    bool answered;    /**< The IG answered. */
    bool valid;       /**< The answer has a height. */
    double n, e;      /**< Point, m. */
    double msl;       /**< Terrain height, m above mean sea level. */
} ig_hot_query_t;

/** Link state. */
typedef struct {
    /* link */
    bool enabled;                       /**< A socket is open and frames are sent. */
    uintptr_t sock;                     /**< UDP socket (platform handle). */
    uint32_t peer_ip;                   /**< IG address (network byte order). */
    uint16_t peer_port;                 /**< IG port. */
    uint16_t local_port;                /**< Port the host receives on. */
    char addr_text[IG_ADDR_TEXT_MAX];   /**< "host:port" as given. */
    /* frames */
    uint32_t host_frame;                /**< Next Host Frame Number. */
    double next_frame_t;                /**< Wall time of the next frame, s. */
    bool have_last_us;                  /**< last_us is valid. */
    uint64_t last_us;                   /**< Simulation time of the previous frame, us. */
    double mr_azimuth_rad;              /**< Main rotor azimuth (blade 1), direction of rotation. */
    double tr_azimuth_rad;              /**< Fenestron azimuth. */
    double tx_time[IG_TX_HISTORY];      /**< Wall time each recent frame was sent. */
    bool frame_overflow;                /**< The last frame did not fit (packets left out). */
    bool env_dirty, view_dirty;         /**< Send weather / view in the next frame. */
    /* IG as seen through Start of Frame */
    bool sof_seen;                      /**< A Start of Frame arrived since connect. */
    bool connected;                     /**< Start of Frame within IG_LINK_TIMEOUT_S. */
    uint32_t ig_frame;                  /**< Last IG Frame Number. */
    uint8_t ig_mode, ig_status;         /**< From the last Start of Frame. */
    double last_sof_t;                  /**< Wall time of the last Start of Frame. */
    double fps;                         /**< IG frame rate, Hz. */
    double fps_t0;                      /**< Start of the averaging window. */
    uint32_t fps_count;                 /**< Frames in the window. */
    double latency_s;                   /**< Host frame sent to its Start of Frame answer, s. */
    bool latency_valid;
    /* counters */
    uint32_t tx_msgs, rx_msgs;
    uint32_t tx_errors, rx_errors, malformed, unknown_hot, foreign, overflows;
    uint32_t fail_seen[IG_FAIL_COUNT];  /**< Occurrences of each failure kind (report throttling). */
    /* settings */
    ig_geo_origin_t origin;             /**< Geodetic origin of north and east. */
    bool geo_followed;                  /**< geo_lat/lon/elev hold the world's geo origin last adopted. */
    double geo_lat;                     /**< Latitude of the world geo origin last adopted, deg. */
    double geo_lon;                     /**< Longitude of the world geo origin last adopted, deg. */
    double geo_elev;                    /**< Elevation of the world geo origin last adopted, m MSL. */
    bool geoid_known;                   /**< geoid_m holds the geoid separation at the origin. */
    double geoid_m;                     /**< Geoid above the ellipsoid at the origin, m. */
    ig_view_mode_t view;
    double fov_deg;                     /**< Horizontal field of view. */
    double tower_n, tower_e, tower_h;   /**< Tower eye, m about the origin. */
    ig_light_mode_t light[IG_LIGHT_COUNT];
    double search_pan_deg, search_tilt_deg;
    bool date_set;                      /**< Date given ("ig date"); otherwise today. */
    int date_year, date_month, date_day;
    unsigned glance_pad;                /**< Glance-at-the-panel presses on the controller (D-pad left), set by
                                             the simulator loop. */
    unsigned glance_cmd;                /**< "ig glance" commands. */
    unsigned glance_sent;               /**< Glance count in the last Glance component sent. */
    uint16_t http_port;                 /**< The simulator's web server (display pages), 0 = none: sent
                                             to the IG in the System web server component. */
    uint32_t view_serial;               /**< Views chosen by the host (View Mode word F): the IG takes each. */
    unsigned view_pad;                  /**< Camera taps on the controller (R1), set by the simulator loop. */
    unsigned view_pad_seen;             /**< Taps already turned into a view. */
    uint32_t view_wait;                 /**< IG states still to ignore after a host view command (IG_VIEW_ACK_MSGS). */
    double look_x, look_y;              /**< R1 + right stick, -1..1, set by the simulator loop. */
    bool look_sent;                     /**< The last Look component sent was not at rest. */
    uint32_t menu_count[IG_MENU_KEYS]; /**< Controller menu presses (pad_sim_menu_counts), set by the loop. */
    uint32_t menu_toggle;               /**< Menu open or close requests of the host (OPTIONS, "ig menu"). */
    uint32_t menu_sent[IG_MENU_KEYS]; /**< Counters in the last Menu Input component sent. */
    ig_aural_t aural;                   /**< Aural alert to play (set by the simulator loop). */
    uint32_t aural_sent;                /**< seq in the last Aural component sent. */
    /* the IG's own state (IG state event) */
    bool ig_state_seen;                 /**< An IG state event arrived since connect. */
    bool ig_menu_open;                  /**< The IG's menu is open (kept when the link is lost). */
    bool ig_menu_avail;                 /**< The IG has a menu. */
    bool ig_sound_on;                   /**< The IG plays sound: it plays the aural alerts. */
    double ig_volume;                   /**< Its volume, 0..1. */
    int ig_view;                        /**< Its view, -1 unknown. */
    uint32_t ig_req_serial;             /**< Serial of the last IG request seen. */
    bool menu_was_open;                 /**< ig_menu_open at the last poll. */
    bool menu_paused;                   /**< The menu paused the simulation (resume on close). */
    char cmd[IG_CMD_QUEUE][IG_CMD_MAX]; /**< Commands for the simulator (ig_host_pop_command). */
    uint32_t cmd_head, cmd_count;
    /* ground from the IG */
    bool ground_off;                    /**< "ig ground off": the simulator keeps its own terrain. */
    ig_hot_ask_t ask[IG_HOT_ASKS];      /**< Ownship requests by frame number (4 low bits). */
    bool ground_valid;                  /**< ground_corr holds an answer of this connection and start. */
    uint32_t ground_start;              /**< world_t start_serial ground_valid belongs to. */
    double ground_corr;                 /**< IG terrain minus the simulator's at the last answer, m. */
    uint32_t ground_answers;            /**< Answers used for the ground. */
    /* terrain answers */
    bool hot_valid;                     /**< hot_msl holds a recent answer. */
    double hot_msl;                     /**< Terrain under the aircraft, m above mean sea level. */
    double hot_t;                       /**< Wall time of the answer. */
    uint32_t hot_answers;               /**< Answers received. */
    bool hot_invalid_reported;          /**< "No terrain" reported (once until a valid answer). */
    ig_hot_query_t query[IG_HOT_QUERIES];
    uint32_t next_query;                /**< Slot of the next query. */
    /* simulation state given to ig_host_poll */
    bool paused;
    double speed;
} ig_host_t;

/** Defaults: not connected, origin as geo.js, chase view, lights automatic. */
void ig_host_init(ig_host_t *ig);
/** Open the link to "host:port" (receiving on local_port, 0 = any). Failures are events. */
bool ig_host_connect(ig_host_t *ig, world_t *w, const char *hostport, uint16_t local_port);
/** Close the link. */
void ig_host_disconnect(ig_host_t *ig, world_t *w);
/** Call from the main loop: follows the geo origin, reads the IG's messages and sends a frame
    when one is due. */
void ig_host_poll(ig_host_t *ig, world_t *w, double now_s, bool paused, double speed);
/**
 * Build the next host message (one frame) into buf. Returns its length; frame_overflow is set
 * when packets were left out for lack of room. Advances the frame number and rotor azimuths.
 */
size_t ig_host_build_frame(ig_host_t *ig, const world_t *w, double now_s, uint8_t *buf, size_t cap);
/** After the IG's messages were read (ig_host_poll calls it): the menu's pause and resume, the
    controller's camera taps and the ground from the IG's answers. */
void ig_host_service(ig_host_t *ig, world_t *w);
/** Handle one message from the IG (Start of Frame, HAT/HOT responses, IG state event). */
void ig_host_receive(ig_host_t *ig, world_t *w, const uint8_t *msg, size_t len, double now_s);
/** True when the line is an "ig" or "hot" command. */
bool ig_host_is_command(const char *line);
/** Execute an "ig" or "hot" command; false when it is not understood (nothing changed). */
bool ig_host_command(ig_host_t *ig, world_t *w, const char *line);
/** The link's state as one JSON object (for the status message). */
void ig_host_status_json(const ig_host_t *ig, const world_t *w, double now_s, char *buf, size_t size);
/** Name of a view ("cockpit", ...). */
const char *ig_host_view_name(ig_view_mode_t v);
/** Light on now (automatic rules or the switch). */
bool ig_host_light_on(const ig_host_t *ig, const world_t *w, ig_light_t l);
/** Next command the IG asks the simulator to run (pause, resume, ui open, btn ...); false when none. */
bool ig_host_pop_command(ig_host_t *ig, char *out, size_t size);
/** The IG answers and has a menu: OPTIONS opens it (ig_host_menu_toggle) instead of pausing. */
bool ig_host_menu_available(const ig_host_t *ig);
/** Open or close the IG's menu. */
void ig_host_menu_toggle(ig_host_t *ig);
/** The IG plays the aural alerts now (it answers with its sound on); otherwise the ground station. */
bool ig_host_plays_aural(const ig_host_t *ig);

#endif /* SIM_IG_HOST_H */
