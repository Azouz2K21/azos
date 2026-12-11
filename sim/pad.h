/**
 * @file pad.h
 * @brief Native game controller of the simulator: inceptor mapping (pad_map.c), feedback model
 *        (pad_haptics.c), settings (pad_settings.c), controller backend (pad_native.c, SDL3 when
 *        built with it) and the link to the simulation (pad_sim.c).
 *
 * The controller is read without a window and in the background, so it keeps working while
 * another program (an image generator) has the focus. The mapping is the one of the ground
 * station (groundstation/js/input.js); docs/controller.md describes both. Not airborne software.
 */
#ifndef SIM_PAD_H
#define SIM_PAD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pad_params.h"

/* ---- Controller state ----------------------------------------------------------------------- */

/** Buttons: W3C Gamepad standard-mapping indices (the same numbers as input.js PAD). */
enum {
    PAD_BTN_CROSS = 0, PAD_BTN_CIRCLE, PAD_BTN_SQUARE, PAD_BTN_TRIANGLE, PAD_BTN_L1, PAD_BTN_R1,
    PAD_BTN_L2, PAD_BTN_R2, PAD_BTN_SHARE, PAD_BTN_OPTIONS, PAD_BTN_L3, PAD_BTN_R3, PAD_BTN_UP,
    PAD_BTN_DOWN, PAD_BTN_LEFT, PAD_BTN_RIGHT, PAD_BTN_PS, PAD_BTN_TOUCHPAD, PAD_BTN_COUNT
};

/** Axes in pad_raw_t::ax (Gamepad API order; triggers last). */
enum { PAD_AX_LX = 0, PAD_AX_LY, PAD_AX_RX, PAD_AX_RY, PAD_AX_STICKS, PAD_AX_L2 = PAD_AX_STICKS, PAD_AX_R2,
       PAD_AX_COUNT };

/** Raw controller state, normalised like the Gamepad API. */
typedef struct {
    double ax[PAD_AX_COUNT]; /**< Sticks -1..1 (y positive down), triggers 0..1. */
    uint32_t buttons;        /**< Bit i: button i (PAD_BTN_*) pressed. */
} pad_raw_t;

/** Controller actions (one step). */
enum {
    PAD_ACT_HOVER = 0, /**< cross: btn hover. */
    PAD_ACT_AP_OFF,    /**< circle: btn ap_off. */
    PAD_ACT_ACK,       /**< square: btn mw_ack and mc_ack. */
    PAD_ACT_CAMERA,    /**< R1 tapped (released without looking): next camera (ground station and
                            image generator). */
    PAD_ACT_PAUSE,     /**< OPTIONS: the image generator's menu (it pauses), or pause or resume. */
    PAD_ACT_ENG_UP,    /**< D-pad up: each engine switch one step up. */
    PAD_ACT_ENG_DOWN,  /**< D-pad down held on the ground: each engine switch one step down. */
    PAD_ACT_GLANCE,    /**< D-pad left: glance at the panel and back (ground station cockpit view). */
    PAD_ACT_AP_NEXT,   /**< D-pad right: the next autopilot mode ("ap next", sim/commands.c). */
    PAD_ACT_BACKUP,    /**< Create [View] held: close the guarded BACKUP FCS switch (the hold is the guard). */
    PAD_ACT_VISCAM,    /**< R3 (right stick click): show or hide the image generator's vision camera inset. */
    PAD_ACT_RBRK,      /**< L3 (left stick click) held: move the rotor brake lever. */
    PAD_ACT_COUNT
};

/** How the collective lever is flown. */
enum {
    PAD_COLL_STICK = 0, /**< Right stick Y = lever rate (input.js); triggers = pedals. */
    PAD_COLL_R2,        /**< R2 = lever position; right stick X = pedals. */
    PAD_COLL_COUNT
};

/* ---- Mapping (pad_map.c) -------------------------------------------------------------------- */

/** Voted tactile cue as seen by the inceptor (from the lanes' HAL cue output). */
typedef struct {
    bool valid;      /**< Cue valid. */
    double stop;     /**< Collective soft stop, 0..1 (1 none). */
    double detent;   /**< Collective detent, 0..1 (negative none). */
    double shaker;   /**< Shaker level, 0..1. */
    uint8_t src;     /**< Shaker sources (HAL_CUE_SRC_*). */
    uint8_t stop_src;/**< Soft-stop limit (HAL_CUE_STOP_*). */
    bool oei;        /**< Soft stop at the OEI limits. */
} pad_cue_t;

/** Mapping state. */
typedef struct {
    double lon, lat, coll, ped;  /**< Inceptors (cyclic -1..1, lever 0..1, pedals -1..1). */
    bool active;                 /**< The controller has control. */
    bool have_ref;               /**< ref holds the resting axes. */
    double ref[PAD_AX_STICKS];   /**< Stick axes when another source took control. */
    uint32_t prev;               /**< Buttons in the last step. */
    bool fresh;                  /**< Next step is the first with this controller. */
    double down_t;               /**< Time D-pad down has been held, s. */
    bool down_done;              /**< The hold acted (or the button was held at connect). */
    double backup_t;             /**< Time Create [View] has been held, s. */
    bool backup_done;            /**< That hold acted (or the button was held at connect). */
    double rbrk_t;               /**< Time L3 has been held, s. */
    bool rbrk_done;              /**< That hold acted (or the button was held at connect). */
    bool in_detent;              /**< Lever in the detent band in the last step. */
    bool r1_look;                /**< R1 is held and the right stick has moved: a look, not a tap. */
    double rx_hold;              /**< Right stick x when R1 went down (held for the pedals). */
} pad_map_t;

/** Mapping result of one step. */
typedef struct {
    bool act[PAD_ACT_COUNT];  /**< Actions. */
    bool took_control;        /**< The controller took control in this step. */
    bool detent_click;        /**< The lever entered the detent band. */
    double stop_push;         /**< How far the lever is pushed into the soft stop, 0..1. */
    double look_x, look_y;    /**< R1 held: right stick after the dead zone, -1..1 (y up positive): the
                                   image generator's camera turns; 0 otherwise. */
} pad_map_out_t;

/** Menu keys of the image generator's menu, in the order of the counters sent to it. */
enum {
    PAD_MENU_TOGGLE = 0, /**< OPTIONS: open or close the menu. */
    PAD_MENU_UP,         /**< D-pad up. */
    PAD_MENU_DOWN,       /**< D-pad down. */
    PAD_MENU_SELECT,     /**< Cross. */
    PAD_MENU_BACK,       /**< Circle. */
    PAD_MENU_LEFT,       /**< D-pad left. */
    PAD_MENU_RIGHT,      /**< D-pad right. */
    PAD_MENU_KEYS
};

/**
 * The menu step: while the image generator's menu is open the controller does not fly; new presses
 * of the menu buttons count in count[PAD_MENU_*]. Afterwards the mapping starts again as with a new
 * controller (buttons still held are not presses; the lever stays where it is).
 */
void pad_map_menu_step(pad_map_t *m, const pad_raw_t *r, uint32_t count[PAD_MENU_KEYS]);

/** Dead zone of a stick axis (input.js deadzone). */
double pad_deadzone(double x);
/** Trigger travel after its dead zone, 0..1 (input.js trig). */
double pad_trigger(double v);
/** Start with a new controller: lever at coll, no control until moved, held buttons ignored. */
void pad_map_reset(pad_map_t *m, double coll);
/** Another source (keyboard or browser) took control: remember where the sticks rest. */
void pad_map_yield(pad_map_t *m);
/**
 * One mapping step: inceptors and actions from the raw state (input.js tick), with the lever
 * slowed in the detent band and beyond the soft stop when the cue is valid (stick lever).
 * coll_now is the lever position of the cockpit, taken when the controller takes control.
 */
void pad_map_step(pad_map_t *m, const pad_raw_t *r, int coll_mode, const pad_cue_t *cue, double dt,
                  bool on_ground, double coll_now, pad_map_out_t *out);

/* ---- Feedback (pad_haptics.c) --------------------------------------------------------------- */

/** Feedback effects with their own switch (settings key in pad_fx_names). */
enum {
    PAD_FX_SEAT = 0, /**< Seat vibration: high-passed vertical and lateral acceleration. */
    PAD_FX_ROTOR,    /**< Rotor 1/rev and N/rev. */
    PAD_FX_DRIVE,    /**< Drive train (tail drive). */
    PAD_FX_ETL,      /**< Translational lift shudder. */
    PAD_FX_VRS,      /**< Vortex ring buffet. */
    PAD_FX_STALL,    /**< Retreating blade stall buffet. */
    PAD_FX_TURB,     /**< Turbulence and gusts. */
    PAD_FX_ENGINE,   /**< Engine start and rotor run-up. */
    PAD_FX_GROUND,   /**< Touchdown, hard landing, ground slide. */
    PAD_FX_FAIL,     /**< Failure patterns. */
    PAD_FX_STOP,     /**< Collective soft stop. */
    PAD_FX_DETENT,   /**< Collective detent. */
    PAD_FX_SHAKER,   /**< Cyclic and pedal shaker. */
    PAD_FX_COUNT
};

/** Output switches (settings keys in pad_out_names). */
enum { PAD_OUT_TRIGGERS = 0, PAD_OUT_LIGHTBAR, PAD_OUT_PLAYER, PAD_OUT_MUTE, PAD_OUT_COUNT };

/** Rumble patterns (pad_patterns). */
enum {
    PAD_PAT_FLAMEOUT = 0, PAD_PAT_TR_DRIVE, PAD_PAT_HYD, PAD_PAT_JAM, PAD_PAT_LIGHTOFF,
    PAD_PAT_HARD_LANDING, PAD_PAT_CRASH, PAD_PAT_TEST, PAD_PAT_COUNT
};

/** Lightbar colours (pad_colours). */
enum { PAD_COL_CALM = 0, PAD_COL_CAUTION, PAD_COL_WARNING, PAD_COL_WARNING_DIM, PAD_COL_EXIT, PAD_COL_COUNT };

/** Inputs of the feedback model (from the simulation). */
typedef struct {
    double acc[PAD_VEC];        /**< Specific force, body axes, m/s^2. */
    double nr;            /**< Rotor speed, fraction of 100 %. */
    double tas;           /**< True airspeed, m/s. */
    double gs;            /**< Ground speed, m/s. */
    double hdot;          /**< Vertical speed, m/s up. */
    double ct_sigma;      /**< Blade loading CT / solidity. */
    double mu;            /**< Advance ratio. */
    double turb_vel[PAD_VEC];   /**< Turbulence and gust velocity, m/s. */
    bool wow;             /**< Skids loaded. */
    bool crashed;         /**< Crash. */
    double n1[PAD_ENGINES];         /**< Gas generator speed, %. */
    bool lit[PAD_ENGINES];          /**< Combustion. */
    bool eng_on[PAD_ENGINES];       /**< Engine switch not OFF. */
    double vib_1r, vib_nr, vib_tr; /**< Drive-train vibration, in/s (HUMS signals or own estimate). */
    bool tr_drive_fail;   /**< Tail rotor drive failed. */
    bool hyd_fail[PAD_HYD];     /**< Hydraulic systems failed. */
    bool act_jam;         /**< A servo jammed. */
    pad_cue_t cue;        /**< Voted tactile cue. */
    double stop_push;     /**< Lever pushed into the soft stop, 0..1 (mapping). */
    bool detent_click;    /**< Lever entered the detent (mapping). */
    bool master_warning;  /**< MASTER WARNING lit. */
    bool master_caution;  /**< MASTER CAUTION lit. */
    bool lane_engaged[PAD_LANES]; /**< Servo engage relays of lanes A, B, C. */
    bool ap_engaged;      /**< An autopilot mode is engaged. */
    bool test;            /**< Play the test pattern now. */
} pad_hin_t;

/** A trigger effect. */
typedef struct {
    uint8_t data[PAD_TRIG_BYTES]; /**< DualSense effect block (mode first). */
    char desc[PAD_TEXT_LEN];      /**< Description (ground station). */
} pad_trig_t;

/** Feedback output. */
typedef struct {
    double lo, hi;                /**< Rumble levels after the intensity, 0..1. */
    double fx[PAD_FX_COUNT];      /**< Level of each effect before the intensity (ground station). */
    pad_trig_t trig[PAD_TRIGGERS];           /**< Left and right trigger effects. */
    double trig_rumble[PAD_TRIGGERS];        /**< Trigger rumble for controllers without adaptive triggers, 0..1. */
    uint8_t rgb[PAD_RGB];         /**< Lightbar. */
    uint8_t player;               /**< Player LEDs (bits 0..4). */
    bool mute;                    /**< Mute LED. */
    int pattern;                  /**< Pattern playing (PAD_PAT_*), -1 none. */
} pad_hout_t;

/** A playing pattern. */
typedef struct {
    int id;       /**< PAD_PAT_*, -1 free. */
    double t;     /**< Time into it, s. */
    double gain;  /**< Level factor. */
} pad_play_t;

/** Feedback settings. */
typedef struct {
    double intensity;              /**< Master intensity, 0..1. */
    bool fx[PAD_FX_COUNT];         /**< Effect switches. */
    bool out[PAD_OUT_COUNT];       /**< Output switches. */
    int coll_mode;                 /**< PAD_COLL_*. */
    int pedal_feel;                /**< Pedal trigger resistance, 0 off, 1..8. */
    uint8_t calm[PAD_RGB];         /**< Lightbar colour without alerts. */
    bool native;                   /**< Use the native controller. */
    char select[PAD_NAME_LEN];     /**< Preferred controller name ("" first found). */
} pad_settings_t;

/** Feedback model state. */
typedef struct {
    double az_prev, ay_prev;      /**< Accelerations in the last step. */
    double az_hp, ay_hp;          /**< High-passed accelerations. */
    double seat_lo, seat_hi;      /**< Seat envelopes. */
    double psi;                   /**< Rotor azimuth, rad. */
    double noise[PAD_NOISES];              /**< Filtered noise (buffet). */
    uint32_t rng;                 /**< Noise generator. */
    double turb_prev[PAD_VEC];          /**< Turbulence velocity in the last step. */
    double turb_env;              /**< Turbulence envelope. */
    double t;                     /**< Time, s. */
    double click_t;               /**< Time left of the detent click, s. */
    double td;                    /**< Touchdown bump envelope. */
    bool init;                    /**< Previous values held. */
    bool wow_prev, crashed_prev, tr_prev, jam_prev, test_prev;
    bool hyd_prev[PAD_HYD], lit_prev[PAD_ENGINES];
    double hdot_prev;             /**< Vertical speed in the last airborne step. */
    pad_play_t play[PAD_PAT_SLOTS];
} pad_haptics_t;

/** Names of the effects and outputs (settings keys). */
extern const char *const pad_fx_names[PAD_FX_COUNT];
/** Button names of the virtual controller ("pad press <name>"), PAD_BTN_* order. */
extern const char *const pad_button_names[PAD_BTN_COUNT];
/** Axis names of the virtual controller ("pad axis <name> <value>"), PAD_AX_* order. */
extern const char *const pad_axis_names[PAD_AX_COUNT];
/** Index of a button or axis name, -1 when unknown. */
int pad_button_index(const char *name);
int pad_axis_index(const char *name);
extern const char *const pad_out_names[PAD_OUT_COUNT];
extern const char *const pad_coll_names[PAD_COLL_COUNT];

void pad_haptics_reset(pad_haptics_t *h);
/** One step of the feedback model. */
void pad_haptics_step(pad_haptics_t *h, const pad_settings_t *s, const pad_hin_t *in, double dt, pad_hout_t *out);
/** Start a pattern (gain 0..1); false when every slot is busy. */
bool pad_haptics_play(pad_haptics_t *h, int id, double gain);

/* Trigger effect blocks (DualSense). */
void pad_trig_off(pad_trig_t *t);
/** Resistance: strength (0 none, 1..8) for each of the PAD_TRIG_ZONES zones. */
void pad_trig_zones(pad_trig_t *t, const int strength[PAD_TRIG_ZONES]);
/** Resistance from a zone to the end of the travel. */
void pad_trig_feedback(pad_trig_t *t, int from_zone, int strength);
/** Vibration from a zone to the end of the travel: amplitude 1..8, frequency, Hz. */
void pad_trig_vibration(pad_trig_t *t, int from_zone, int amplitude, uint8_t hz);
/** Build the DualSense effects packet (both triggers, player LEDs, mute LED) for SDL_SendGamepadEffect. */
void pad_ds5_packet(uint8_t pkt[PAD_DS5_SIZE], const pad_trig_t trig[PAD_TRIGGERS], uint8_t player, bool mute);

/* ---- Settings (pad_settings.c) -------------------------------------------------------------- */

void pad_settings_default(pad_settings_t *s);
/** Set one setting from its key and text value; false when unknown or out of range. */
bool pad_settings_set(pad_settings_t *s, const char *key, const char *value);
/** Load from the file; false when it does not exist or cannot be read (defaults kept). */
bool pad_settings_load(pad_settings_t *s, const char *path);
/** Save to the file; false when it cannot be written. */
bool pad_settings_save(const pad_settings_t *s, const char *path);
/** JSON object of the settings; returns the length written. */
int pad_settings_json(const pad_settings_t *s, char *out, size_t n);
/** Append formatted text to out at *len, never past n (truncates). */
void pad_put(char *out, size_t n, int *len, const char *fmt, ...);
/** Append a JSON string (quotes and backslashes escaped, control characters as spaces). */
void pad_put_str(char *out, size_t n, int *len, const char *v);

/* ---- Backend (pad_native.c) ----------------------------------------------------------------- */

/** A controller found by the backend. */
typedef struct {
    uint32_t id;               /**< Backend identifier. */
    char name[PAD_NAME_LEN];   /**< Name. */
    char type[PAD_TEXT_LEN];   /**< Type (PS5, PS4, XBOX, ...). */
} pad_dev_t;

/** Capabilities and connection of the open controller. */
typedef struct {
    bool open;                 /**< A controller is open. */
    pad_dev_t dev;             /**< Which. */
    char conn[PAD_TEXT_LEN];   /**< Connection (usb, bluetooth). */
    bool rumble, rgb, player, trig_rumble, ds5; /**< Capabilities (ds5: adaptive triggers, mute LED). */
} pad_open_t;

/** Backend events. */
enum { PAD_EV_NONE = 0, PAD_EV_ADDED, PAD_EV_REMOVED, PAD_EV_LOST };

/** Name of the backend: "sdl" or "none". */
const char *pad_native_backend(void);
/** Start the backend; false with a reason when it is not built in or cannot start. */
bool pad_native_init(char *err, size_t n);
/** Stop the backend (resets and closes the open controller). */
void pad_native_shutdown(void);
/** List the controllers (no output is sent to them); returns how many. */
int pad_native_list(pad_dev_t *out, int max);
/** Open a controller by its identifier; false with a reason. */
bool pad_native_open(uint32_t id, pad_open_t *info, char *err, size_t n);
/** Reset the effects and lights of the open controller and close it. */
void pad_native_close(void);
/** Read the open controller; returns PAD_EV_* (one event per call) and fills raw when open. */
int pad_native_poll(pad_raw_t *raw);
/** Rumble for ms; false when rejected. */
bool pad_native_rumble(double lo, double hi, uint32_t ms);
/** Trigger rumble (controllers with trigger motors) for ms; false when rejected. */
bool pad_native_trigger_rumble(double l, double r, uint32_t ms);
/** Lightbar colour; false when rejected. */
bool pad_native_lightbar(const uint8_t rgb[PAD_RGB]);
/** DualSense effects packet; false when rejected. */
bool pad_native_effect(const uint8_t pkt[PAD_DS5_SIZE]);
/** Reason of the last rejection. */
const char *pad_native_error(void);
/** Keep the backend's events flowing for ms milliseconds (start-up and the probe only). */
void pad_native_settle(uint32_t ms);

#endif /* SIM_PAD_H */
