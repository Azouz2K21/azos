/**
 * @file pad_sim.h
 * @brief Native game controller linked to the simulation: inceptors and actions into the cockpit,
 *        feedback from the aircraft, the lanes' tactile cues and the annunciators, arbitration with
 *        the ground station, events, the `pad` command and the ground station messages.
 */
#ifndef SIM_PAD_SIM_H
#define SIM_PAD_SIM_H

#include <stdbool.h>
#include <stddef.h>

#include "pad.h"
#include "world.h"

/** Requests to the simulator main loop. */
typedef struct {
    bool pause_toggle;   /**< OPTIONS pressed. */
} pad_req_t;

/** Start: settings from nvm_dir ("" none), native controller when native and the settings allow. */
void pad_sim_init(world_t *w, const char *nvm_dir, bool native);
/** Poll at the loop rate; now is wall-clock time, s. */
void pad_sim_poll(world_t *w, double now, bool paused, pad_req_t *req);
/** The ground station sent `in` (keyboard or browser gamepad): it takes control. */
void pad_sim_browser_input(void);
/** `pad list|select <n>|on|off|test|pulse|set <key> <value>|save` command; false when not understood. */
bool pad_sim_command(world_t *w, const char *line);
/** JSON object for the status message; returns the length. */
int pad_sim_status_json(char *out, size_t n);
/** JSON "pad" message; returns the length, 0 when none is due. */
int pad_sim_message(char *out, size_t n, double now);
/** Reset the controller's effects and lights and stop. */
void pad_sim_shutdown(world_t *w);
/**
 * List the controllers on stdout without opening them; with pulse, open the preferred one (settings
 * in nvm_dir) and send one mild test pulse (PAD_PULSE_MS), then reset it. Returns 0 when a
 * controller was found (and pulsed).
 */
int pad_sim_probe(const char *nvm_dir, bool pulse);
/** The voted tactile cue of the lanes (median of the lanes' HAL cue outputs). */
void pad_sim_cue(const world_t *w, pad_cue_t *cue);
/** The feedback inputs from the simulation (cue, stop push and click left as they are). */
void pad_sim_inputs(const world_t *w, pad_hin_t *in);
/** Camera button presses since start (the ground station follows the count). */
unsigned pad_sim_camera_count(void);
/** Glance-at-the-panel presses (D-pad left) since start (the ground station follows the count). */
unsigned pad_sim_glance_count(void);
/** Vision camera inset presses (R3) since start: the image generator shows or hides its inset. */
unsigned pad_sim_viscam_count(void);
/** The image generator's menu is open (or closed): the controller's buttons go to the menu and it
    does not fly. */
void pad_sim_set_menu(bool open);
/** Menu button presses since start (PAD_MENU_*), for the image generator. */
void pad_sim_menu_counts(uint32_t count[PAD_MENU_KEYS]);
/** R1 held with the right stick: the image generator's camera turn, -1..1 (x right, y up). */
void pad_sim_look(double *x, double *y);
/** The controller (native or virtual) has the cockpit's inceptors. */
bool pad_sim_active(void);
/** Put the controller's collective lever at coll (0..1) when it has the inceptors, as triangle does;
    the lever stays there. */
void pad_sim_lever(world_t *w, double coll);

#endif /* SIM_PAD_SIM_H */
