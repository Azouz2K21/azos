/**
 * @file aural.c
 * @brief Aural alert sequencer (see aural.h).
 *
 * Rules, in order, at every step:
 * - nothing while the simulation is paused, nor within AURAL_GAP_S of the last alert;
 * - the annunciator's warning (unacknowledged) sounds at once when it is new, then every
 *   AURAL_REPEAT_S until it is acknowledged; it has priority over the cautions;
 * - each unacknowledged caution sounds once; it may sound again only after it was acknowledged or
 *   went away;
 * - advisories are silent.
 */
#include <string.h>

#include "aural.h"
#include "fcs_types.h"

/** The level of a caution as the flight computers number it (fcs_cas_level_t). */
#define LEVEL_CAUTION ((uint8_t)CAS_CAUTION)

static bool said(const aural_t *a, uint8_t msg)
{
    return (a->said[msg / AURAL_BITS_PER_WORD] & (1u << (msg % AURAL_BITS_PER_WORD))) != 0u;
}

static void set_said(aural_t *a, uint8_t msg, bool on)
{
    uint32_t bit = 1u << (msg % AURAL_BITS_PER_WORD);
    if (on) {
        a->said[msg / AURAL_BITS_PER_WORD] |= bit;
    } else {
        a->said[msg / AURAL_BITS_PER_WORD] &= ~bit;
    }
}

void aural_init(aural_t *a)
{
    memset(a, 0, sizeof(*a));
    a->last_t = -AURAL_REPEAT_S;
    a->warn_t = -AURAL_REPEAT_S;
    a->warn_msg = -1;
}

static void sound(aural_t *a, aural_kind_t k, uint8_t msg, double now)
{
    a->seq++;
    a->kind = k;
    a->msg = msg;
    a->last_t = now;
}

bool aural_step(aural_t *a, double now, bool paused, uint8_t warning, const aural_cas_t *cas, int n)
{
    uint32_t keep[AURAL_MSG_WORDS];
    int i;
    /* cautions no longer active and unacknowledged may sound again later */
    memset(keep, 0, sizeof(keep));
    for (i = 0; i < n; i++) {
        if (cas[i].unack && cas[i].level == LEVEL_CAUTION && cas[i].msg < AURAL_MSG_MAX) {
            keep[cas[i].msg / AURAL_BITS_PER_WORD] |= 1u << (cas[i].msg % AURAL_BITS_PER_WORD);
        }
    }
    for (i = 0; i < (int)AURAL_MSG_WORDS; i++) {
        a->said[i] &= keep[i];
    }
    if (warning == 0u) {
        a->warn_msg = -1;
    }
    if (paused || (now - a->last_t < AURAL_GAP_S)) {
        return false;
    }
    if (warning != 0u) {
        int m = (int)warning - 1;
        if ((m != a->warn_msg) || (now - a->warn_t >= AURAL_REPEAT_S)) {
            a->warn_msg = m;
            a->warn_t = now;
            sound(a, AURAL_WARNING, (uint8_t)m, now);
            return true;
        }
    }
    for (i = 0; i < n; i++) {
        const aural_cas_t *c = &cas[i];
        if (c->unack && c->level == LEVEL_CAUTION && c->msg < AURAL_MSG_MAX && !said(a, c->msg)) {
            set_said(a, c->msg, true);
            sound(a, AURAL_CAUTION, c->msg, now);
            return true;
        }
    }
    return false;
}

void aural_clip_name(const char *text, char *out, size_t size)
{
    size_t k = 0u;
    bool dash = false;
    if (size == 0u) {
        return;
    }
    for (; *text != '\0' && k + 1u < size; text++) {
        char c = *text;
        if (c >= 'A' && c <= 'Z') {
            c = (char)(c - 'A' + 'a');
        }
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
            if (dash && (k > 0u) && ((k + 1u) < (size - 1u))) {
                out[k++] = '-';
            }
            out[k++] = c;
            dash = false;
        } else {
            dash = true;
        }
    }
    out[k] = '\0';
}

const char *aural_kind_name(aural_kind_t k)
{
    return (k == AURAL_WARNING) ? "warning" : ((k == AURAL_CAUTION) ? "caution" : "");
}
