/**
 * @file terrain_job.h
 * @brief The simulator builds terrain grids itself: it runs tools/build_terrain.py --route in the
 *        background for the MISSION tab's BUILD TERRAIN, follows its progress and says when the
 *        grids are there (test equipment, not airborne software).
 *
 * The tool is the one a person would run (docs/flying.md, Real world): elevation tiles of the free AWS
 * Terrain Tiles open data set, kept in the terrain folder, resampled into grid patches along the
 * route. Tiles and patches already there are reused, so a second build of the same route fetches
 * nothing, and the simulator itself never downloads anything: what it flies over is what is in
 * the folder, and runs repeat.
 *
 * The simulator starts the tool without a window and without handing it any of its own handles;
 * the tool writes its progress to a log file in the terrain folder (TJ_LOG_NAME), which the
 * simulator reads: lines "PROGRESS <done> <total> <what>", then "DONE <text>" or
 * "FAILED <reason>". Only the process this job started is ever stopped.
 *
 * Environment: AZOS_PYTHON names the Python 3 interpreter (default TJ_PYTHON), AZOS_TERRAIN_TOOL
 * the tool (default tools/build_terrain.py next to the ground-station folder).
 */
#ifndef SIM_TERRAIN_JOB_H
#define SIM_TERRAIN_JOB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "terrain_params.h"

/** State of the job. */
typedef enum {
    TJ_IDLE = 0, /**< None started. */
    TJ_RUNNING,  /**< The tool runs. */
    TJ_DONE,     /**< It finished: the grids are in the folder. */
    TJ_FAILED    /**< It could not be started, or stopped without finishing (text says why). */
} tj_state_t;

/** The job. */
typedef struct {
    tj_state_t state;
    int done, total;            /**< Steps finished and in all (patches). */
    char text[TJ_TEXT_LEN];     /**< The last line of progress, the result or the reason of a failure. */
    char log[TJ_PATH_LEN];      /**< The tool's log file. */
    char cmd[TJ_CMD_LEN];       /**< The command it was started with. */
    long pos;                   /**< Bytes of the log read. */
    char line[TJ_LINE_LEN];     /**< A line of the log being read. */
    size_t line_n;              /**< Its length so far. */
    uintptr_t handle;           /**< The process (a handle on Windows, the process number elsewhere). */
    bool saw_done;              /**< The log holds the DONE line. */
    uint32_t runs;              /**< Jobs started. */
    double lat, lon;            /**< Origin the grids are for, deg. */
} terrain_job_t;

void terrain_job_init(terrain_job_t *j);

/**
 * The command that builds the grids along a route: the interpreter, the tool (from the
 * environment, or tools/build_terrain.py next to the ground-station folder www_root), the
 * route (points "lat,lon" separated by "/", the origin first), the folder and the log file.
 * Returns the length, 0 when it does not fit.
 */
size_t terrain_job_cmdline(char *buf, size_t size, const char *www_root, const char *out_dir, const char *route,
                           const char *log);

/**
 * Start the tool for a route from the origin (lat, lon). false, with the job FAILED and its text
 * saying why, when one is already running, the folder is not set or the tool cannot be started.
 */
bool terrain_job_start(terrain_job_t *j, const char *www_root, const char *out_dir, const char *route, double lat,
                       double lon);

/** Take one line of the tool's log (PROGRESS, DONE, FAILED; anything else is not ours). */
void terrain_job_line(terrain_job_t *j, const char *line);

/** Read the tool's progress and see whether it has ended. true once, when it has just finished
    with its grids written: they can be loaded. */
bool terrain_job_poll(terrain_job_t *j);

/** Stop the tool this job started (a job that is not running is left as it is). */
void terrain_job_cancel(terrain_job_t *j);

/** The job as a JSON object (without a leading comma); returns the length written. */
size_t terrain_job_json(const terrain_job_t *j, char *out, size_t size);

#endif /* SIM_TERRAIN_JOB_H */
