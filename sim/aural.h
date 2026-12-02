/**
 * @file aural.h
 * @brief Aural alerts of the crew-alerting system, as the H135 Helionix sounds them: a warning is an
 *        attention tone and its voice message, repeated until the crew acknowledges it; a caution
 *        is one chime and its voice message, once; an advisory is silent.
 *
 * The sequencer only decides what to sound and when: each alert gets a new number (seq), and one
 * player sounds it, the image generator when it answers with its sound on, otherwise the ground
 * station (groundstation/js/aural.js), so that every alert is heard exactly once whatever windows
 * are open. The clips are groundstation/aural/<name>.wav (tools/gen_aural.py), named from the text.
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_AURAL_H
#define SIM_AURAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "aural_params.h"

/** Kinds of alert (wire values of the IG Aural component state). */
typedef enum { AURAL_NONE, AURAL_WARNING, AURAL_CAUTION } aural_kind_t;

/** One active crew-alert message as the sequencer sees it. */
typedef struct {
    uint8_t msg;     /**< Message number (fcs_cas_t). */
    uint8_t level;   /**< fcs_cas_level_t: CAS_WARNING, CAS_CAUTION or CAS_ADVISORY. */
    bool unack;      /**< Not yet acknowledged. */
} aural_cas_t;

/** Sequencer state. */
typedef struct {
    uint32_t seq;                    /**< Alerts so far; the last one is kind, msg. */
    aural_kind_t kind;               /**< Kind of the last alert. */
    uint8_t msg;                     /**< Its message number. */
    double last_t;                   /**< When it was sounded, s (negative: never). */
    double warn_t;                   /**< When the repeating warning was last sounded, s. */
    int warn_msg;                    /**< The repeating warning's message number, -1 none. */
    uint32_t said[AURAL_MSG_WORDS];  /**< Cautions sounded while they stay active and unacknowledged. */
} aural_t;

void aural_init(aural_t *a);

/**
 * One step at time now (s). warning is the annunciator's aural output (message number + 1 of the
 * first unacknowledged warning, 0 none); cas the n active messages. Nothing is sounded while
 * paused. Returns true when a new alert was chosen (seq advanced).
 */
bool aural_step(aural_t *a, double now, bool paused, uint8_t warning, const aural_cas_t *cas, int n);

/** File name of an alert's clip from its text: lower case, words joined by '-' ("eng-1-fail"). */
void aural_clip_name(const char *text, char *out, size_t size);

/** Name of a kind ("warning", "caution", "" for none). */
const char *aural_kind_name(aural_kind_t k);

#endif /* SIM_AURAL_H */
