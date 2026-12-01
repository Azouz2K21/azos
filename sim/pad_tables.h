/**
 * @file pad_tables.h
 * @brief Tables of the native game controller (pad_params.c): rumble patterns and lightbar
 *        colours. The sizes and indices are parameters (pad_params.h, generated from
 *        params/sim_pad.ini); this header holds the table types and declarations, which are not
 *        parameters. pad_params.h includes it at its end.
 */
#ifndef SIM_PAD_TABLES_H
#define SIM_PAD_TABLES_H

#include <stdint.h>

#include "pad_params.h"

/** One step of a rumble pattern. */
typedef struct {
    double s;   /**< Duration, s. */
    double lo;  /**< Low-frequency motor level, 0..1. */
    double hi;  /**< High-frequency motor level, 0..1. */
} pad_step_t;

/** A rumble pattern. */
typedef struct {
    const char *name;        /**< Name (ground station). */
    const pad_step_t *steps; /**< Steps. */
    int n;                   /**< Number of steps. */
} pad_pattern_def_t;

/** Rumble patterns (index PAD_PAT_*). */
extern const pad_pattern_def_t pad_patterns[];
/** Lightbar colours (index PAD_COL_*), RGB. */
extern const uint8_t pad_colours[][PAD_RGB];

#endif /* SIM_PAD_TABLES_H */
