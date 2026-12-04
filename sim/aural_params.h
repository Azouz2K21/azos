/* GENERATED from params/sim_aural.ini by tools/gen_params.py - do not edit. */
/**
 * @file aural_params.h
 * @brief Parameters of the aural alert sequencer (sim/aural.c): when a warning repeats, the spacing
 *        of the alerts and the size of the message set. Test equipment: not airborne software.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_aural.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_AURAL_PARAMS_H
#define SIM_AURAL_PARAMS_H

#include <stdint.h>
#include "azos/azos_types.h"

/* ---- Timing (H135 Helionix style: a warning repeats until acknowledged, a caution sounds once) ---- */

/**
 * A warning not yet acknowledged sounds again after this time, s.
 *
 * Long enough for the tone and the message (about 2.5 s) and a breath, short enough to press the
 * crew to acknowledge. Valid range 2.0 .. 30.0 s. Source: design. Status: assumed.
 */
#define AURAL_REPEAT_S 5.0

/**
 * Shortest time from one alert to the next, so that they do not talk over each other, s.
 *
 * Attention tone (0.6 s) or chime (0.4 s) and a voice message of up to 1.8 s. Valid range 0.5 ..
 * 10.0 s. Source: design. Status: assumed.
 */
#define AURAL_GAP_S 2.5

/* ---- Message set ----------------------------------------------------------------------------- */

/**
 * Message numbers the sequencer tracks (the flight computers' CAS_COUNT must be below), count.
 *
 * Valid range 64 .. 128 count. Source: design: covers fcs_cas_t with room. Status: assumed.
 */
#define AURAL_MSG_MAX 128u

/**
 * Bits in one word of the sounded-caution set, bits.
 *
 * Valid range 32 .. 32 bits. Source: definition.
 */
#define AURAL_BITS_PER_WORD 32u

/**
 * Words of the sounded-caution set, count.
 *
 * Valid range 2 .. 4 count. Source: definition.
 */
#define AURAL_MSG_WORDS (AURAL_MSG_MAX / AURAL_BITS_PER_WORD)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((AURAL_MSG_MAX) >= 64u) && ((AURAL_MSG_MAX) <= 128u), prm_AURAL_MSG_MAX);
AZOS_STATIC_ASSERT(((AURAL_BITS_PER_WORD) >= 32u) && ((AURAL_BITS_PER_WORD) <= 32u), prm_AURAL_BITS_PER_WORD);
AZOS_STATIC_ASSERT(((AURAL_MSG_WORDS) >= 2u) && ((AURAL_MSG_WORDS) <= 4u), prm_AURAL_MSG_WORDS);

#endif /* SIM_AURAL_PARAMS_H */
