/**
 * @file scenario.h
 * @brief Scenario files: a start condition, the weather, and commands at set times.
 *
 * A scenario is a text file (`scenarios/<name>.scn`), one directive per line, `#` starts a
 * comment:
 *
 *     name Engine 1 failure in cruise
 *     category Emergencies
 *     order 10
 *     desc Cruise at 300 m. Engine 1 flames out after 15 s: fly on and land.
 *     start air height=300 speed=50 hdg=90
 *     env wind 270 8 0.2
 *     at 15 fault eng 1 flameout
 *     at 20..90 fault random
 *
 * `start` is `ground` (engines off), `ground_run` (rotor turning) or `air`, with any of n=, e=,
 * height=, hdg=, speed= (along the heading: airspeed above 10 m/s, ground speed up to 10 m/s) and
 * vs= (vertical speed, up positive). `env`, `geo` and `obs` lines are applied before the start, so
 * the aircraft is trimmed in that wind and air, at that place (`geo origin <lat> <lon> <elev> <name>`
 * moves the geo-reference, and with it the ground station's map and 3D world and the IG's origin,
 * and loads the terrain grid made for it), among those obstacles (`obs add ...`, `obs load
 * <set>`; a scenario with obstacle lines starts from an empty set). `check no_collision` and
 * `check landed <m>` state the outcome expected: no collision (with an obstacle or the ground)
 * until the landing, and a landing within that distance of the destination, the landing point
 * that ends the uploaded route; a last word `pending` marks a check whose behaviour is not built
 * yet (its result is shown, but does not count). Other lines without a
 * time run when the aircraft is released to the flight control system; `at T` and `at T1..T2`
 * (a random time in the window) run that many seconds after the release. Any simulator command
 * can be used (see commands.h).
 */
#ifndef SIM_SCENARIO_H
#define SIM_SCENARIO_H

#include <stdbool.h>
#include <stddef.h>

#include "heli.h"
#include "obstacles.h"       /* obs_check_t */
#include "scenario_params.h" /* SCN_MAX, SCN_LINES, SCN_CMD and the text sizes */

/** A command at a time after the release (t2 > t: a random time in t..t2). */
typedef struct {
    double t, t2;
    char cmd[SCN_CMD];
} scn_event_t;

/** One scenario. */
typedef struct {
    char id[SCN_ID_TEXT];             /**< File name without the extension. */
    char name[SCN_NAME_TEXT];         /**< Title. */
    char category[SCN_CATEGORY_TEXT]; /**< Group in the ground station. */
    char desc[SCN_DESC_TEXT];         /**< What happens and what to do. */
    int order;             /**< Position in its category (default 50). */
    heli_start_t start;    /**< Start condition. */
    int n_env;             /**< env, geo and obs lines (before the start). */
    char env[SCN_LINES][SCN_CMD];
    int n_checks;          /**< Checks of the outcome. */
    obs_check_t checks[OBS_CHECKS_MAX];
    int n_ev;              /**< Commands after the release. */
    scn_event_t ev[SCN_LINES];
} scenario_t;

/** Parse a start condition from tokens ("air", "height=300", ...); false on a bad token. */
bool scn_parse_start(char **tok, int n, heli_start_t *s);
/** Parse scenario text; on failure err holds the line and the reason. */
bool scn_parse(const char *text, const char *id, scenario_t *s, char *err, size_t errlen);
/** Load every *.scn file of a directory into the library (sorted by category, then file name);
    returns the number loaded and reports bad files on stderr. */
int scn_load_dir(const char *dir);
int scn_count(void);
const scenario_t *scn_get(int i);
const scenario_t *scn_find(const char *id);
/** Split a line into whitespace-separated tokens in place; returns the number of tokens. */
int scn_split(char *line, char **tok, int max);

#endif
