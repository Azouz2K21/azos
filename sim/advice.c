/**
 * @file advice.c
 * @brief Pilot guidance of the simulator (advice.h). Test equipment, not airborne software.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "advice.h"
#include "fcs_faults.h"
#include "fcs_modes_params.h"
#include "fcs_types.h"

AZOS_STATIC_ASSERT(ADVICE_ENTRIES == (unsigned)CAS_COUNT, advice_entry_per_cas_message);
AZOS_STATIC_ASSERT((unsigned)CAS_COUNT <= ADVICE_MSG_MAX, advice_tracks_every_message);

/** Words of the engine state notes. */
enum { W_NONE = -1, W_OFF = 0, W_STARTING, W_IDLE, W_FLY, W_SHUTDOWN, W_COUNT };
static const char *const k_word[W_COUNT] = { "OFF", "STARTING", "IDLE", "FLY", "SHUTTING DOWN" };

static const char k_note[] = "NOTE";
static const char k_refused[] = "REFUSED";

static const char *const k_law[LAW_COUNT] = { "NORMAL", "DEGRADED", "DIRECT" };

/** Autopilot modes in the order of their bits, as the notes name them. */
static const struct {
    uint16_t bit;
    uint32_t btn;
    const char *name;
} k_modes[] = {
    { AP_ALT, HAL_BTN_AP_ALT, "ALT" },          { AP_HDG, HAL_BTN_AP_HDG, "HDG" },
    { AP_SPD, HAL_BTN_AP_SPD, "SPD" },          { AP_NAV, HAL_BTN_AP_NAV, "NAV" },
    { AP_HOVER, HAL_BTN_HOVER, "HOVER" },       { AP_AUTO_TO, HAL_BTN_AUTO_TO, "AUTO T/O" },
    { AP_AUTO_LAND, HAL_BTN_AUTO_LAND, "AUTO LAND" }, { AP_FMS, HAL_BTN_FMS, "MISSION" },
};
#define N_MODES ((int)(sizeof(k_modes) / sizeof(k_modes[0])))

/** Maintenance message of every FCS fault code (faults/fcs.ini). */
#define ADVICE_FAULT_NAME(name, code, maint) { (uint16_t)(code), (maint) },
static const struct {
    uint16_t code;
    const char *maint;
} k_fault_names[] = { FCS_FAULTS_MAINT(ADVICE_FAULT_NAME) };
#define N_FAULT_NAMES ((int)(sizeof(k_fault_names) / sizeof(k_fault_names[0])))

/* ---- Text buffer ------------------------------------------------------------------------------ */

typedef struct {
    char *p;
    size_t n, cap;
    bool full;
} text_t;

static void put(text_t *t, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (t->full) return;
    va_start(ap, fmt);
    k = vsnprintf(t->p + t->n, t->cap - t->n, fmt, ap);
    va_end(ap);
    if (k < 0 || t->n + (size_t)k >= t->cap) {
        t->full = true;
        return;
    }
    t->n += (size_t)k;
}

/** A JSON string with its quotes. */
static void put_str(text_t *t, const char *s)
{
    put(t, "\"");
    for (; s != NULL && *s != '\0'; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') put(t, "\\%c", c);
        else if (c < (unsigned char)' ') put(t, " ");
        else put(t, "%c", c);
    }
    put(t, "\"");
}

static size_t done(text_t *t)
{
    if (t->full) {
        if (t->cap > 0u) t->p[0] = '\0';
        return 0u;
    }
    return t->n;
}

static void start(text_t *t, char *buf, size_t size)
{
    t->p = buf;
    t->n = 0u;
    t->cap = size;
    t->full = (size == 0u);
    if (size > 0u) buf[0] = '\0';
}

/* ---- Cause of an alert ------------------------------------------------------------------------ */

/** The next word of a text: its start and length; false at the end. */
static bool next_word(const char **s, const char **word, size_t *len)
{
    const char *p = *s;
    while (*p == ' ') p++;
    if (*p == '\0') return false;
    *word = p;
    while (*p != ' ' && *p != '\0') p++;
    *len = (size_t)(p - *word);
    *s = p;
    return true;
}

bool advice_match(const char *pattern, const char *injected)
{
    const char *pw, *iw;
    size_t pl, il;
    bool any = false;
    if (pattern == NULL || injected == NULL) return false;
    while (next_word(&pattern, &pw, &pl)) {
        if (!next_word(&injected, &iw, &il)) return false;
        if (!(pl == 1u && pw[0] == '*') && !(pl == il && strncmp(pw, iw, pl) == 0)) return false;
        any = true;
    }
    return any;
}

const char *advice_fault_name(uint16_t code)
{
    int i;
    for (i = 0; i < N_FAULT_NAMES; i++) {
        if (k_fault_names[i].code == code) return k_fault_names[i].maint;
    }
    return "";
}

/** The sentence without its full stop, into the buffer. */
static void put_sentence(text_t *t, const char *s)
{
    size_t n = strlen(s);
    if (n > 0u && s[n - 1u] == '.') n--;
    put(t, "%.*s", (int)n, s);
}

bool advice_why(const advice_in_t *in, uint8_t msg, char *why, size_t size, const char **cause,
                const advice_fault_t **fault)
{
    const advice_entry_t *e;
    text_t t;
    int i, k;
    if (cause != NULL) *cause = NULL;
    if (fault != NULL) *fault = NULL;
    start(&t, why, size);
    if (msg >= ADVICE_ENTRIES) return false;
    e = &advice_table[msg];
    /* an injected failure that the entry names, in the entry's order */
    for (k = 0; in != NULL && k < (int)e->n_cause; k++) {
        for (i = 0; i < in->n_injected; i++) {
            if (advice_match(e->cause[k].pattern, in->injected[i])) {
                put_sentence(&t, (e->cause[k].why[0] != '\0') ? e->cause[k].why : e->why);
                put(&t, " (injected failure '%s').", in->injected[i]);
                if (cause != NULL) *cause = in->injected[i];
                return done(&t) > 0u;
            }
        }
    }
    /* the fault record that raised it */
    for (k = 0; in != NULL && k < (int)e->n_fault; k++) {
        const advice_fault_ref_t *r = &e->fault[k];
        for (i = 0; i < in->n_faults; i++) {
            const advice_fault_t *f = &in->faults[i];
            if (f->code == r->code &&
                (r->detail_lo == ADVICE_FAULT_ANY || ((int)f->detail >= r->detail_lo && (int)f->detail <= r->detail_hi))) {
                const char *name = advice_fault_name(f->code);
                put_sentence(&t, e->why);
                if (name[0] != '\0') put(&t, " (fault %s, detail %u).", name, (unsigned)f->detail);
                else put(&t, " (fault code %u, detail %u).", (unsigned)f->code, (unsigned)f->detail);
                if (fault != NULL) *fault = f;
                return done(&t) > 0u;
            }
        }
    }
    put(&t, "%s", e->why);
    return done(&t) > 0u;
}

static void put_item(text_t *t, const advice_in_t *in, uint8_t msg)
{
    const advice_entry_t *e = &advice_table[msg];
    char why[ADVICE_WHY_TEXT];
    const char *cause = NULL;
    const advice_fault_t *fault = NULL;
    int i;
    if (!advice_why(in, msg, why, sizeof(why), &cause, &fault)) {
        snprintf(why, sizeof(why), "%s", e->why);
    }
    put(t, "\"why\":");
    put_str(t, why);
    put(t, ",\"do\":[");
    for (i = 0; i < (int)e->n_steps; i++) {
        put(t, i ? "," : "");
        put_str(t, e->step[i]);
    }
    put(t, "],\"source\":");
    put_str(t, e->source);
    put(t, ",\"cause\":");
    if (cause != NULL) put_str(t, cause);
    else put(t, "null");
    put(t, ",\"fault\":");
    if (fault != NULL) {
        put(t, "{\"code\":%u,\"detail\":%u,\"name\":", (unsigned)fault->code, (unsigned)fault->detail);
        put_str(t, advice_fault_name(fault->code));
        put(t, "}");
    } else {
        put(t, "null");
    }
    put(t, ",\"values\":[");
    for (i = 0; i < (int)e->n_value; i++) {
        const advice_value_t *v = &e->value[i];
        put(t, "%s{\"label\":", i ? "," : "");
        put_str(t, v->label);
        put(t, ",\"signal\":");
        put_str(t, v->signal);
        put(t, ",\"unit\":");
        put_str(t, v->unit);
        if (v->kind == (uint8_t)ADVICE_LIMIT_NONE) {
            put(t, ",\"limit\":null,\"kind\":\"\"}");
        } else {
            put(t, ",\"limit\":%g,\"kind\":\"%s\"}", v->limit, (v->kind == (uint8_t)ADVICE_LIMIT_MIN) ? "min" : "max");
        }
    }
    put(t, "]");
}

size_t advice_item_json(const advice_in_t *in, uint8_t msg, char *buf, size_t size)
{
    text_t t;
    start(&t, buf, size);
    if (msg >= ADVICE_ENTRIES) return 0u;
    put_item(&t, in, msg);
    return done(&t);
}

static const char *level_name(uint8_t level)
{
    return (level == (uint8_t)CAS_WARNING) ? "WARNING" : ((level == (uint8_t)CAS_CAUTION) ? "CAUTION" : "ADVISORY");
}

size_t advice_status_json(const advice_t *a, const advice_in_t *in, char *buf, size_t size)
{
    text_t t;
    int i;
    start(&t, buf, size);
    put(&t, "{\"current\":");
    if (a->current >= 0 && a->current < (int)ADVICE_ENTRIES) {
        uint8_t level = (uint8_t)CAS_ADVISORY;
        for (i = 0; in != NULL && i < in->n_cas; i++) {
            if ((int)in->cas[i].msg == a->current) level = in->cas[i].level;
        }
        put(&t, "{\"msg\":%d,\"text\":", a->current);
        put_str(&t, advice_table[a->current].message);
        put(&t, ",\"level\":\"%s\",", level_name(level));
        put_item(&t, in, (uint8_t)a->current);
        put(&t, "}");
    } else {
        put(&t, "null");
    }
    put(&t, ",\"unack\":%d}", a->unack);
    return done(&t);
}

/* ---- Current advice --------------------------------------------------------------------------- */

void advice_init(advice_t *a)
{
    memset(a, 0, sizeof(*a));
    a->current = -1;
    advice_reset(a);
}

void advice_reset(advice_t *a)
{
    int i;
    a->init = false;
    a->n_pend = 0;
    for (i = 0; i < (int)HAL_ENGINES; i++) {
        a->eng_pend[i] = W_NONE;
        a->sw_check[i] = false;
    }
}

int advice_current(const advice_t *a)
{
    return a->current;
}

/** True while an alert this one is a consequence of (its "follows") is on and not acknowledged:
    the card stays with that one. */
static bool waits(const advice_in_t *in, uint8_t msg)
{
    const advice_entry_t *e = &advice_table[msg];
    uint8_t k;
    int i;
    for (k = 0; k < e->n_follows; k++) {
        for (i = 0; i < in->n_cas; i++) {
            if (in->cas[i].msg == e->follows[k] && in->cas[i].unack) return true;
        }
    }
    return false;
}

/** Which alert to read now: the newest unacknowledged warning, else the newest unacknowledged
    caution. An alert that follows another waits while that one is unacknowledged. */
static void choose(advice_t *a, const advice_in_t *in)
{
    bool on[ADVICE_MSG_MAX];
    uint32_t best = 0u;
    uint8_t best_level = (uint8_t)CAS_NONE;
    int i;
    memset(on, 0, sizeof(on));
    a->current = -1;
    a->unack = 0;
    for (i = 0; in->ok && i < in->n_cas; i++) {
        const advice_cas_t *c = &in->cas[i];
        if (c->msg >= ADVICE_ENTRIES) continue;
        on[c->msg] = true;
        if (a->born[c->msg] == 0u) a->born[c->msg] = ++a->count;
        if (!c->unack || c->level < (uint8_t)CAS_CAUTION) continue;
        a->unack++;
        if (waits(in, c->msg)) continue;
        if (c->level > best_level || (c->level == best_level && a->born[c->msg] > best)) {
            best_level = c->level;
            best = a->born[c->msg];
            a->current = (int)c->msg;
        }
    }
    for (i = 0; i < (int)ADVICE_ENTRIES; i++) {
        if (!on[i]) a->born[i] = 0u;
    }
}

/* ---- State notes ------------------------------------------------------------------------------ */

static void note(advice_out_t *out, const char *level, const char *fmt, ...)
{
    va_list ap;
    if (out == NULL || out->n >= (int)ADVICE_NOTES_MAX) return;
    out->note[out->n].level = level;
    va_start(ap, fmt);
    vsnprintf(out->note[out->n].text, sizeof(out->note[out->n].text), fmt, ap);
    va_end(ap);
    out->n++;
}

/** The word of an engine state, W_NONE for the states the crew alerts announce themselves. */
static int word_of(uint8_t state)
{
    switch ((fcs_eng_state_t)state) {
    case ENG_OFF: return W_OFF;
    case ENG_CRANK:
    case ENG_LIGHTOFF:
    case ENG_ACCEL: return W_STARTING;
    case ENG_IDLE: return W_IDLE;
    case ENG_FLY:
    case ENG_OEI: return W_FLY;
    case ENG_SHUTDOWN: return W_SHUTDOWN;
    default: return W_NONE; /* RELIGHT, MOTOR, ABORT, FAILED: a crew alert says it */
    }
}

static void engine_notes(advice_t *a, const advice_in_t *in, double now, advice_out_t *out)
{
    int e, k;
    for (e = 0; e < (int)HAL_ENGINES; e++) {
        int w = word_of(in->eng_state[e]);
        if (w != W_NONE && w != a->eng_word[e]) {
            a->eng_word[e] = w;
            a->eng_pend[e] = w;
            a->eng_pend_t[e] = now;
        }
        /* a switch moved up must start its engine */
        if (in->eng_sw[e] > a->eng_sw[e]) {
            a->sw_check[e] = true;
            a->sw_t[e] = now;
        } else if (in->eng_sw[e] < a->eng_sw[e]) {
            a->sw_check[e] = false;
        }
        a->eng_sw[e] = in->eng_sw[e];
        if (a->sw_check[e] && now - a->sw_t[e] >= ADVICE_ENG_REFUSE_S) {
            fcs_eng_state_t st = (fcs_eng_state_t)in->eng_state[e];
            a->sw_check[e] = false;
            if (in->eng_sw[e] != (uint8_t)HAL_ENG_SW_OFF) {
                if (st == ENG_ABORT || st == ENG_MOTOR) {
                    note(out, k_refused, "ENGINE %d did not start: its start was aborted. Switch OFF, then start again", e + 1);
                } else if (st == ENG_FAILED) {
                    note(out, k_refused, "ENGINE %d did not start: it has failed. Switch OFF, then start again", e + 1);
                } else if (st == ENG_OFF) {
                    note(out, k_refused, "ENGINE %d did not start: %s", e + 1,
                         in->maint ? "maintenance mode is on" : "the flight computers are not ready");
                }
            }
        }
    }
    /* the rotor has run up on the ground (the phase GROUND_RUN after a start, not after a landing) */
    if (in->wow && in->phase == (uint8_t)PH_GROUND_RUN &&
        (a->phase == (uint8_t)PH_GROUND_IDLE || a->phase == (uint8_t)PH_ENGINE_START ||
         a->phase == (uint8_t)PH_GROUND_OFF || a->phase == (uint8_t)PH_SHUTDOWN)) {
        note(out, k_note, "ROTOR AT FLIGHT SPEED: READY TO LIFT OFF");
    }
    a->phase = in->phase;
    for (e = 0; e < (int)HAL_ENGINES; e++) {
        bool all = true;
        int w = a->eng_pend[e];
        if (w == W_NONE) continue;
        for (k = 0; k < (int)HAL_ENGINES; k++) {
            if (a->eng_word[k] != w) all = false;
        }
        if (all) {
            note(out, k_note, "ENGINES: %s", k_word[w]);
            for (k = 0; k < (int)HAL_ENGINES; k++) {
                if (a->eng_pend[k] == w) a->eng_pend[k] = W_NONE;
            }
        } else if (now - a->eng_pend_t[e] >= ADVICE_ENG_MERGE_S) {
            note(out, k_note, "ENGINE %d: %s", e + 1, k_word[w]);
            a->eng_pend[e] = W_NONE;
        }
    }
}

/** Names of the engaged modes other than the mission, separated by spaces. */
static void mode_names(uint16_t ap, char *buf, size_t size)
{
    size_t n = 0u;
    int i;
    buf[0] = '\0';
    for (i = 0; i < N_MODES; i++) {
        if ((ap & k_modes[i].bit) != 0u && k_modes[i].bit != (uint16_t)AP_FMS) {
            int k = snprintf(buf + n, size - n, "%s%s", n ? " " : "", k_modes[i].name);
            if (k < 0 || n + (size_t)k >= size) break;
            n += (size_t)k;
        }
    }
}

static bool ap_disconnect_shown(const advice_in_t *in)
{
    int i;
    for (i = 0; i < in->n_cas; i++) {
        if (in->cas[i].msg == (uint8_t)CAS_AP_DISC) return true;
    }
    return false;
}

static const char *law_name(uint8_t law)
{
    return (law < (uint8_t)LAW_COUNT) ? k_law[law] : "?";
}

static void autopilot_notes(advice_t *a, const advice_in_t *in, double now, advice_out_t *out)
{
    char names[ADVICE_NOTE_TEXT];
    uint16_t was, is;
    bool by_pilot;
    const char *why = (in->fms_why != NULL) ? in->fms_why : "";
    if (in->ap != a->ap_last) {
        a->ap_last = in->ap;
        a->ap_t = now;
    }
    if (a->ap_last == a->ap_noted || now - a->ap_t < ADVICE_AP_SETTLE_S) return;
    was = a->ap_noted;
    is = a->ap_last;
    a->ap_noted = is;
    by_pilot = (now - a->btn_t) <= ADVICE_BTN_AGAIN_S;
    mode_names(is, names, sizeof(names));
    if ((is & (uint16_t)AP_FMS) != 0u && (was & (uint16_t)AP_FMS) == 0u) {
        note(out, k_note, "MISSION ENGAGED");
    } else if ((was & (uint16_t)AP_FMS) != 0u && (is & (uint16_t)AP_FMS) == 0u) {
        if (by_pilot || why[0] == '\0') note(out, k_note, "MISSION OFF%s%s", names[0] ? ". AUTOPILOT: " : "", names);
        else note(out, k_note, "MISSION OFF: %s%s%s", why, names[0] ? ". AUTOPILOT: " : "", names);
    } else if (is != 0u) {
        note(out, k_note, "AUTOPILOT: %s", names);
    } else if (by_pilot) {
        note(out, k_note, "AUTOPILOT OFF");
    } else if (in->law != (uint8_t)LAW_NORMAL) {
        note(out, k_note, "AUTOPILOT OFF: control law %s", law_name(in->law));
    } else if ((was & (uint16_t)AP_AUTO_LAND) != 0u && in->wow) {
        note(out, k_note, "AUTOPILOT OFF: landed");
    } else if (ap_disconnect_shown(in)) {
        note(out, k_note, "AUTOPILOT OFF: a control was moved");
    } else {
        note(out, k_note, "AUTOPILOT OFF");
    }
}

/** Why a mode that needs NORMAL law, valid velocity and attitude is not there; NULL when all is met. */
static const char *lateral_reason(const advice_in_t *in, char *buf, size_t size)
{
    if (in->law != (uint8_t)LAW_NORMAL) {
        snprintf(buf, size, "control law is %s", law_name(in->law));
        return buf;
    }
    if (!in->vel_ok) return "no valid ground speed (GNSS)";
    if (!in->att_ok) return "no valid attitude";
    return NULL;
}

/** Why the mode of a button is not engaged: the conditions of the mode logic (LLR-FCS-MOD-010, -011). */
static const char *refusal(const advice_in_t *in, uint32_t btn, char *buf, size_t size)
{
    const char *r = lateral_reason(in, buf, size);
    if (btn == HAL_BTN_FMS) {
        return (in->fms_why != NULL && in->fms_why[0] != '\0') ? in->fms_why : "no reason reported";
    }
    if (btn == HAL_BTN_AP_ALT) {
        if (!in->alt_ok) return "no valid altitude";
        if (in->law != (uint8_t)LAW_NORMAL) return r;
        return "the lever is out of the hold detent";
    }
    if (btn == HAL_BTN_AUTO_TO) {
        if (!in->wow) return "already in flight";
        if (in->phase != (uint8_t)PH_GROUND_RUN) return "the rotor is not at flight speed (engines to FLY)";
        if (r != NULL) return r;
        return "the lever is out of the hold detent, or the stick is not centred";
    }
    if (in->wow) return "on the ground";
    if (r != NULL) return r;
    if (btn == HAL_BTN_AUTO_LAND) {
        if (in->gs >= (double)MOD_AUTOLAND_GS_MAX) {
            snprintf(buf, size, "ground speed above %.0f m/s (HOVER first)", (double)MOD_AUTOLAND_GS_MAX);
            return buf;
        }
        return "the lever is out of the hold detent, or the stick is not centred";
    }
    return "a control is out of its centre (centre the stick and pedals)";
}

static void button_notes(advice_t *a, const advice_in_t *in, double now, advice_out_t *out)
{
    char buf[ADVICE_NOTE_TEXT];
    int i, k;
    if ((in->buttons & (HAL_BTN_AP_OFF | HAL_BTN_AP_ALT | HAL_BTN_AP_HDG | HAL_BTN_AP_SPD | HAL_BTN_AP_NAV |
                        HAL_BTN_HOVER | HAL_BTN_AUTO_TO | HAL_BTN_AUTO_LAND | HAL_BTN_FMS)) != 0u) {
        a->btn_t = now;
    }
    for (i = 0; i < N_MODES; i++) {
        /* a button of a mode that is off must engage it (one that is on switches it off) */
        if ((in->buttons & k_modes[i].btn) != 0u && (a->ap_last & k_modes[i].bit) == 0u &&
            (in->ap & k_modes[i].bit) == 0u && a->n_pend < (int)ADVICE_PENDING_MAX) {
            a->pend[a->n_pend].btn = k_modes[i].btn;
            a->pend[a->n_pend].due = now + ADVICE_REFUSE_S;
            a->n_pend++;
        }
    }
    for (k = 0; k < a->n_pend;) {
        const advice_pending_t *p = &a->pend[k];
        bool engaged = false;
        const char *name = "";
        for (i = 0; i < N_MODES; i++) {
            if (k_modes[i].btn == p->btn) {
                engaged = (in->ap & k_modes[i].bit) != 0u;
                name = k_modes[i].name;
            }
        }
        if (!engaged && now < p->due) {
            k++;
            continue;
        }
        if (!engaged) {
            if (p->btn == HAL_BTN_FMS) note(out, k_refused, "MISSION not engaged: %s", refusal(in, p->btn, buf, sizeof(buf)));
            else note(out, k_refused, "%s not available: %s", name, refusal(in, p->btn, buf, sizeof(buf)));
        }
        a->n_pend--;
        a->pend[k] = a->pend[a->n_pend];
    }
}

void advice_step(advice_t *a, const advice_in_t *in, double now, advice_out_t *out)
{
    int e;
    if (out != NULL) out->n = 0;
    choose(a, in);
    if (!in->ok) return; /* no telemetry (the lanes boot): nothing is known, nothing is noted */
    if (!a->init) {
        /* the state the pilot finds: not something the pilot did */
        a->init = true;
        for (e = 0; e < (int)HAL_ENGINES; e++) {
            a->eng_sw[e] = in->eng_sw[e];
            a->eng_word[e] = word_of(in->eng_state[e]);
            a->eng_pend[e] = W_NONE;
            a->sw_check[e] = false;
        }
        a->phase = in->phase;
        a->ap_noted = in->ap;
        a->ap_last = in->ap;
        a->ap_t = now;
        a->btn_t = now - ADVICE_BTN_AGAIN_S - 1.0;
        a->n_pend = 0;
        return;
    }
    engine_notes(a, in, now, out);
    button_notes(a, in, now, out);
    autopilot_notes(a, in, now, out);
}

/* ---- Crash record ----------------------------------------------------------------------------- */

size_t advice_crash_json(const advice_crash_t *c, char *buf, size_t size)
{
    text_t t;
    char cmd[ADVICE_CMD_TEXT];
    const char *kind, *hit;
    start(&t, buf, size);
    if (!c->crashed) {
        put(&t, "{\"crashed\":false}");
        return done(&t);
    }
    if (c->collided) {
        kind = "obstacle";
        hit = (c->hit_text != NULL) ? c->hit_text : "an obstacle";
    } else if (c->agl <= ADVICE_CRASH_GROUND_AGL_M) {
        kind = "ground";
        hit = c->ig_ground ? "the ground or a building of the Unreal scenery" : (c->terrain ? "the terrain" : "the ground");
    } else {
        kind = "in_flight";
        hit = "";
    }
    put(&t, "{\"crashed\":true,\"reason\":");
    put_str(&t, (c->reason != NULL) ? c->reason : "");
    put(&t, ",\"kind\":\"%s\",\"hit\":", kind);
    put_str(&t, hit);
    put(&t, ",\"obstacle\":%u,\"pos\":{\"n\":%.1f,\"e\":%.1f,\"hdg\":%.0f,\"agl\":%.1f},\"again\":[", c->collided ? c->obstacle : 0u,
        c->n, c->e, c->hdg_deg, c->agl);
    if (c->n <= c->pos_max && c->n >= -c->pos_max && c->e <= c->pos_max && c->e >= -c->pos_max) {
        snprintf(cmd, sizeof(cmd), "start air n=%.1f e=%.1f hdg=%.0f height=%.0f speed=0", c->n, c->e, c->hdg_deg,
                 ADVICE_AGAIN_HEIGHT_M);
        put(&t, "{\"id\":\"here\",\"label\":\"FLY AGAIN FROM HERE\",\"hint\":\"in a hover %.0f m above this place\",\"cmd\":",
            ADVICE_AGAIN_HEIGHT_M);
        put_str(&t, cmd);
        put(&t, "},");
    }
    put(&t, "{\"id\":\"start\",\"label\":\"FLY AGAIN FROM THE START LOCATION\",\"hint\":\"on the ground, engines off\","
            "\"cmd\":\"sim reset ground\"}]");
    put(&t, ",\"reset\":[\"sim reset ground\",\"sim reset hover\",\"sim reset cruise\"]}");
    return done(&t);
}
