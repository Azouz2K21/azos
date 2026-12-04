/**
 * @file advice.h
 * @brief Pilot guidance of the simulator: the advice of the crew alerts (why an alert is on and what
 *        to do), the alert to read now, the state notes of what the pilot's actions did, and the
 *        crash record. Test equipment: not airborne software.
 *
 * - Advice: one entry per crew-alerting message in advice_table (generated from advice/cas.ini by
 *   tools/gen_advice.py; docs/design/alert-advice.md). advice_why adds the direct cause when the
 *   simulator knows it: an injected failure that matches a cause pattern of the entry, else an
 *   active fault record the entry names.
 * - Current advice: the newest unacknowledged warning, else the newest unacknowledged caution
 *   (advice_step, advice_current). An alert that is the consequence of another (its "follows")
 *   waits while that one is unacknowledged.
 * - State notes: short lines when something the pilot did takes effect or fails to ("ENGINES:
 *   FLY", "ROTOR AT FLIGHT SPEED: READY TO LIFT OFF", "AUTOPILOT: HOVER", "HOVER not available: on
 *   the ground"). advice_step gives them;
 *   the simulator sends each as an event of level NOTE or REFUSED.
 * - Crash record: what a crash screen needs (advice_crash_json).
 *
 * The functions work on plain inputs (advice_in_t), filled from the simulation by sim/sitl_main.c,
 * so they are tested without a simulation. Interface: docs/icd/ground-station-protocol.md,
 * "Pilot guidance".
 */
#ifndef SIM_ADVICE_H
#define SIM_ADVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "advice_params.h"
#include "advice_table.h"
#include "hal.h"

/* ---- The table (advice_table.c) -------------------------------------------------------------- */

/** An injected failure that is the direct cause of an alert. */
typedef struct {
    const char *pattern; /**< Words of the failure as the status lists it; "*" is any word. */
    const char *why;     /**< The why to use with it ("" : the entry's own). */
} advice_cause_t;

/** A fault code whose record raises an alert. */
typedef struct {
    uint16_t code;       /**< FCS fault code (fcs_fault_t). */
    int detail_lo;       /**< First detail that counts (ADVICE_FAULT_ANY: every detail). */
    int detail_hi;       /**< Last detail that counts. */
} advice_fault_ref_t;

/** Kinds of limit of a live value. */
enum { ADVICE_LIMIT_NONE = 0, ADVICE_LIMIT_MIN, ADVICE_LIMIT_MAX };

/** A live value worth showing with an alert. */
typedef struct {
    const char *label;   /**< Short name. */
    const char *signal;  /**< Signal of the simulator's schema. */
    const char *unit;    /**< Unit. */
    uint8_t kind;        /**< ADVICE_LIMIT_*. */
    double limit;        /**< The limit (a parameter of the database). */
} advice_value_t;

/** The advice of one crew-alerting message. */
typedef struct {
    const char *message;                  /**< Text of the message, as the CAS table has it. */
    const char *why;                      /**< What the aircraft has detected. */
    const char *step[ADVICE_STEPS_MAX];   /**< What the pilot does, in order. */
    uint8_t n_steps;
    const char *source;                   /**< Where the procedure comes from. */
    const advice_cause_t *cause;          /**< Injected failures that name the cause. */
    uint8_t n_cause;
    const advice_fault_ref_t *fault;      /**< Fault records that raise it. */
    uint8_t n_fault;
    const advice_value_t *value;          /**< Live values. */
    uint8_t n_value;
    const uint8_t *follows;               /**< Messages this alert is a consequence of (fcs_cas_t). */
    uint8_t n_follows;
} advice_entry_t;

/** The advice of every message, indexed by its number in the CAS table (fcs_cas_t). */
extern const advice_entry_t advice_table[ADVICE_ENTRIES];

/* ---- Inputs ---------------------------------------------------------------------------------- */

/** One active crew alert. */
typedef struct {
    uint8_t msg;     /**< Message number (fcs_cas_t). */
    uint8_t level;   /**< fcs_cas_level_t. */
    bool unack;      /**< Not yet acknowledged. */
} advice_cas_t;

/** One active fault record of the source lane. */
typedef struct {
    uint16_t code;   /**< FCS fault code. */
    uint8_t detail;  /**< Its detail. */
} advice_fault_t;

/** What the guidance looks at, each step. */
typedef struct {
    bool ok;                           /**< The source lane's telemetry is valid. */
    const advice_cas_t *cas;           /**< Active crew alerts. */
    int n_cas;
    const char *const *injected;       /**< Texts of the injected failures (status "injected"). */
    int n_injected;
    const advice_fault_t *faults;      /**< Active fault records. */
    int n_faults;
    uint8_t eng_sw[HAL_ENGINES];       /**< Engine switches (HAL_ENG_SW_*). */
    uint8_t eng_state[HAL_ENGINES];    /**< Engine states (fcs_eng_state_t). */
    bool maint;                        /**< Maintenance mode is active. */
    uint16_t ap;                       /**< Engaged autopilot modes (AP_*). */
    uint8_t law;                       /**< Active control law (fcs_law_t). */
    uint8_t phase;                     /**< Flight phase (fcs_phase_t). */
    bool wow;                          /**< On the ground. */
    bool vel_ok;                       /**< Velocity valid. */
    bool att_ok;                       /**< Attitude valid. */
    bool alt_ok;                       /**< Altitude valid. */
    double gs;                         /**< Ground speed, m/s. */
    const char *fms_why;               /**< Why the mission is not engaged ("" or NULL: no reason). */
    uint32_t buttons;                  /**< Cockpit buttons pressed since the last step (HAL_BTN_*). */
} advice_in_t;

/* ---- State and outputs ----------------------------------------------------------------------- */

/** A state note. */
typedef struct {
    const char *level;                 /**< Event level: "NOTE" or "REFUSED". */
    char text[ADVICE_NOTE_TEXT];
} advice_note_t;

/** The notes of one step. */
typedef struct {
    advice_note_t note[ADVICE_NOTES_MAX];
    int n;
} advice_out_t;

/** A mode button waiting for its result. */
typedef struct {
    uint32_t btn;                      /**< HAL_BTN_*. */
    double due;                        /**< When the mode must be engaged, s. */
} advice_pending_t;

/** State of the guidance. */
typedef struct {
    bool init;                             /**< A baseline of the aircraft state was taken. */
    uint32_t born[ADVICE_MSG_MAX];         /**< Order in which each active message came on (0: off). */
    uint32_t count;                        /**< Messages that came on so far. */
    int current;                           /**< Message to read now, -1 none. */
    int unack;                             /**< Unacknowledged warnings and cautions. */
    uint8_t eng_sw[HAL_ENGINES];           /**< Switches in the last step. */
    uint8_t phase;                         /**< Flight phase in the last step. */
    int eng_word[HAL_ENGINES];             /**< State word of each engine as last seen. */
    int eng_pend[HAL_ENGINES];             /**< Word waiting to be noted, -1 none. */
    double eng_pend_t[HAL_ENGINES];        /**< Since when, s. */
    bool sw_check[HAL_ENGINES];            /**< A switch was moved up: check that the engine starts. */
    double sw_t[HAL_ENGINES];              /**< When, s. */
    uint16_t ap_noted;                     /**< Autopilot modes of the last note. */
    uint16_t ap_last;                      /**< Modes in the last step. */
    double ap_t;                           /**< Since when they are the same, s. */
    double btn_t;                          /**< Last autopilot button press, s. */
    advice_pending_t pend[ADVICE_PENDING_MAX];
    int n_pend;
} advice_t;

void advice_init(advice_t *a);

/** The simulator was reset or restarted: the next step takes a new baseline and notes nothing. */
void advice_reset(advice_t *a);

/**
 * One step at time now (s): which alert to read now, and the notes of what changed since the
 * last step. out may be NULL.
 */
void advice_step(advice_t *a, const advice_in_t *in, double now, advice_out_t *out);

/** The message to read now (fcs_cas_t), or -1. */
int advice_current(const advice_t *a);

/** Whether the words of an injected failure match a cause pattern ("*" any word; the failure may
    have more words). */
bool advice_match(const char *pattern, const char *injected);

/**
 * The why of a message with its direct cause: an injected failure that matches a cause line, else
 * an active fault record the entry names, else the entry's own sentence. cause gets the injected
 * failure's text or NULL, fault the record or NULL (both may be NULL pointers). False for a message
 * that has no entry.
 */
bool advice_why(const advice_in_t *in, uint8_t msg, char *why, size_t size, const char **cause,
                const advice_fault_t **fault);

/** Maintenance message of an FCS fault code (faults/fcs.ini maint), "" when it has none. */
const char *advice_fault_name(uint16_t code);

/**
 * The advice of a message as the members of a JSON object, without braces:
 * "why":..,"do":[..],"source":..,"cause":..,"fault":..,"values":[..]. Returns the length (0 when it
 * does not fit or the message has no entry).
 */
size_t advice_item_json(const advice_in_t *in, uint8_t msg, char *buf, size_t size);

/** The "advice" object of the status: {"current":{..}|null,"unack":n}. Returns its length. */
size_t advice_status_json(const advice_t *a, const advice_in_t *in, char *buf, size_t size);

/* ---- Crash record ---------------------------------------------------------------------------- */

/** What is known about a crash. */
typedef struct {
    bool crashed;            /**< The aircraft has crashed. */
    const char *reason;      /**< The model's reason ("Hard landing (4.2 m/s)"). */
    bool collided;           /**< It hit an obstacle. */
    unsigned obstacle;       /**< Which one (its id). */
    const char *hit_text;    /**< The obstacle hit in words ("main rotor hit obstacle 1 (cyl)"). */
    double agl;              /**< Height above the ground, m. */
    double n, e;             /**< Position, m north and east of the origin. */
    double hdg_deg;          /**< Heading, deg. */
    double pos_max;          /**< Largest |n| and |e| the start command takes, m. */
    bool ig_ground;          /**< The image generator's scenery sets the ground. */
    bool terrain;            /**< A terrain grid is loaded. */
} advice_crash_t;

/**
 * The "crash" object of the status: the flag, the reason, what was hit and the commands that fly
 * again. Returns its length (0 when it does not fit).
 */
size_t advice_crash_json(const advice_crash_t *c, char *buf, size_t size);

#endif /* SIM_ADVICE_H */
