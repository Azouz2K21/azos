/**
 * @file lidar.h
 * @brief The obstacle lidar of the simulated aircraft: an eye-safe 1.55 um scanning lidar under
 *        the nose, beside the forward cameras, that the vision computer reads through its HAL
 *        (hal_vision.h lid_read). Test equipment, host only.
 *
 * At every frame sync of the cameras (LID_PERIOD_STEPS) the lidar takes a scan of LID_COLS x
 * LID_ROWS beams of LID_STEP_DEG tiling a field 40 deg wide and 24 deg high. Each beam gives its
 * first and last echo: range and strength above the detection threshold. What a beam sees is
 * worked out from the scene latched at the sync: the terrain (ray marched), the obstacles of the
 * world, hidden ones included (LID_SUB x LID_SUB sub-rays give the share of the beam an obstacle
 * covers), the wires (their share of the beam worked out exactly), the air's extinction at
 * 1.55 um (the Kim model of haze, rain and cloud), the background light of the day, the sun
 * straight ahead and the echoes of rain drops. The scan is drawn LID_COLS_PER_STEP columns a step
 * and delivered LID_LATENCY_STEPS after the sync, as the cameras deliver their frames.
 *
 * Failures, injected as the cameras' are: `lidar fault fail` (no scan), `freeze` (the same echoes
 * again under new counters), `bloom` (every echo saturated and smeared over its neighbours),
 * `blind` (the window obscured: its own echo in every beam), `bit` (the lidar's own test says
 * failed; scans still come), `none`. `lidar off|on` switches it (it is on with the vision
 * computer otherwise: a fitted sensor). Design and test-equipment requirements TE-LID-*:
 * docs/design/night-sensing.md.
 */
#ifndef SIM_LIDAR_H
#define SIM_LIDAR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "camera.h"
#include "hal_vision.h"
#include "lidar_params.h"
#include "obstacles.h"

struct world_s;

/** Injected failures of the lidar. */
typedef enum {
    LID_FAULT_NONE = 0, /**< Working. */
    LID_FAULT_FAIL,     /**< No scan delivered. */
    LID_FAULT_FREEZE,   /**< The last scan's echoes delivered again with new counters. */
    LID_FAULT_BLOOM,    /**< Every echo saturated and spread to the empty beams beside it. */
    LID_FAULT_BLIND,    /**< Window obscured: its echo first in every beam, a few beams see past it. */
    LID_FAULT_BIT,      /**< The lidar's own test reports a failure; its scans still come. */
    LID_FAULT_COUNT
} lid_fault_t;

/** The scene of one scan, latched at its frame sync. */
typedef struct {
    cam_view_t view;                  /**< Where the lidar is and how it is turned (as built). */
    sim_obst_t obst[HAL_OBST_MAX];    /**< Obstacles of the world, the hidden ones included. */
    uint8_t n_obst;                   /**< Obstacles used. */
    int ob_c0[HAL_OBST_MAX], ob_c1[HAL_OBST_MAX]; /**< Columns that may show each obstacle (c1 < c0: none). */
    int ob_r0[HAL_OBST_MAX], ob_r1[HAL_OBST_MAX]; /**< Rows that may show it. */
    double sun[AX_N];                 /**< Unit vector to the sun: north, east, down. */
    double sun_el;                    /**< Sun elevation, rad. */
    double sigma;                     /**< Extinction at 1.55 um, 1/m. */
    double bg;                        /**< Background light, 1: a clear noon. */
    double rain;                      /**< Rain 0..1. */
    double r_max;                     /**< Range beyond which nothing can give an echo, m. */
} lid_scene_t;

/** The obstacle lidar. */
typedef struct {
    bool enabled;                     /**< Switched on (`lidar on`, the default): powered with the vision computer. */
    bool on;                          /**< Powered now. */
    uint8_t fault;                    /**< lid_fault_t. */
    bool busy;                        /**< A scan is being drawn. */
    uint32_t phase;                   /**< Steps since its sync. */
    int col;                          /**< Next column to draw. */
    lid_scene_t scene;                /**< Its latched scene. */
    hal_vis_beam_t beam[2][LID_ROWS * LID_COLS]; /**< Delivered scan and scan in work. */ /* rules: allow MAGIC -- double buffer */
    uint8_t cur;                      /**< Index of the delivered scan. */
    uint32_t seq;                     /**< Scans taken since power-on. */
    uint64_t t_us;                    /**< Sync of the scan in work, simulation time, us. */
    uint32_t rng;                     /**< Noise generator of the scan in work. */
    /* The delivered scan */
    uint32_t d_seq;                   /**< Its counter (0: none yet). */
    uint64_t d_t_us;                  /**< Its sync, simulation time, us. */
    double d_sigma;                   /**< Extinction the lidar measured, 1/m. */
    double d_bg;                      /**< Background it measured. */
    uint8_t d_bit;                    /**< Its built-in test result (0: passed). */
    bool d_valid;                     /**< It was delivered (not failed). */
    uint32_t d_echoes;                /**< Beams with an echo. */
    uint32_t d_obst;                  /**< Beams whose first echo is an obstacle of the world. */
    uint32_t d_wire;                  /**< Beams whose first echo is a wire. */
    uint32_t d_rain;                  /**< Beams whose first echo is a rain drop. */
    uint32_t n_echoes, n_obst, n_wire, n_rain; /**< The same, being counted for the scan in work. */
    double work_ms;                   /**< Processor time of the scan in work, ms (status). */
    double scan_ms;                   /**< Processor time the last scan took, ms (status). */
} sim_lidar_t;

/** Switched on, not powered, no failure. */
void sim_lidar_init(sim_lidar_t *l);
/** A new start of the world: no scan in work, none delivered. */
void sim_lidar_restart(struct world_s *w);
/** Every simulation step, after the cameras: power with the vision computer, sync, draw, deliver. */
void sim_lidar_step(struct world_s *w);
/** Execute a `lidar` command (tok[0] is "lidar"); false when it is refused (nothing changed). */
bool sim_lidar_command(struct world_s *w, char **tok, int n);
/** Remove the injected failure (`fault clear`); a lidar switched off is switched on again. */
void sim_lidar_fault_clear(struct world_s *w);
/** Text of the injected failure or of the lidar switched off for the status message; false when none. */
bool sim_lidar_fault_text(const struct world_s *w, char *out, size_t size);
/** Write the "lidar" JSON object of the status message; returns its length. */
size_t sim_lidar_json(const struct world_s *w, char *out, size_t size);
/** The calibration record of the lidar as built. */
void sim_lidar_calib(hal_vis_lid_cal_t *out);
/** Extinction of the air at 1.55 um for a visibility (m), rain (0..1) and whether the lidar is
    in cloud, 1/m. */
double sim_lidar_sigma(double vis_m, double rain, bool in_cloud);
/** Take one scan now, whole, whatever the power (tests). */
void sim_lidar_capture(struct world_s *w);

#endif /* SIM_LIDAR_H */
