/**
 * @file test_advice.c
 * @brief Unit tests of the pilot guidance of the simulator (sim/advice.c): the advice table against
 *        the compiled CAS table, the cause of an alert (injected failure, fault record), the alert
 *        to read now, the state notes (engines, autopilot, refusals) and the crash record; and of
 *        the autopilot step of the command language (sim/commands.c "ap next", "ap hold").
 *        The simulator is test equipment: no requirement IDs.
 */
#include <stdio.h>
#include <string.h>

#include "advice.h"
#include "commands.h"
#include "fcs_faults.h"
#include "fcs_lane.h"
#include "fcs_modes_params.h"
#include "fcs_types.h"
#include "status_params.h"
#include "ut.h"
#include "world.h"

static world_t W;

/** An input with valid telemetry, on the ground, engines off, nothing engaged. */
static advice_in_t in_ground(void)
{
    advice_in_t in;
    memset(&in, 0, sizeof(in));
    in.ok = true;
    in.wow = true;
    in.vel_ok = true;
    in.att_ok = true;
    in.alt_ok = true;
    in.law = (uint8_t)LAW_NORMAL;
    in.phase = (uint8_t)PH_GROUND_OFF;
    in.fms_why = "";
    return in;
}

/** An input in a hover with both engines in FLY. */
static advice_in_t in_hover(void)
{
    advice_in_t in = in_ground();
    in.wow = false;
    in.phase = (uint8_t)PH_HOVER;
    in.eng_sw[0] = in.eng_sw[1] = (uint8_t)HAL_ENG_SW_FLY;
    in.eng_state[0] = in.eng_state[1] = (uint8_t)ENG_FLY;
    return in;
}

/** Step from t0 to t1 in steps of 0.05 s and collect the notes; returns how many. The buttons of
    the input are pressed in the first step only, and cleared in the input. */
static int run(advice_t *a, advice_in_t *in, double t0, double t1, advice_note_t *notes, int max)
{
    advice_out_t out;
    double t;
    int n = 0, i;
    for (t = t0; t <= t1 + 1e-9; t += 0.05) {
        advice_step(a, in, t, &out);
        in->buttons = 0u; /* a press is seen once */
        for (i = 0; i < out.n && n < max; i++) notes[n++] = out.note[i];
    }
    return n;
}

/* The generated table has one entry per message of the compiled CAS table, in its order, with a
   why, one to three steps and a source; fault codes are catalogue codes; values name a signal. */
static void t_table_matches_cas(void)
{
    const fcs_cas_def_t *cas = fcs_cas_table();
    unsigned i, k;
    UT_EQ(ADVICE_ENTRIES, (unsigned)CAS_COUNT);
    for (i = 0; i < (unsigned)CAS_COUNT; i++) {
        const advice_entry_t *e = &advice_table[i];
        UT_ASSERT(strcmp(e->message, cas[i].text) == 0);
        UT_ASSERT(e->why != NULL && strlen(e->why) > 10u && e->why[strlen(e->why) - 1u] == '.');
        UT_ASSERT(e->n_steps >= 1u && e->n_steps <= ADVICE_STEPS_MAX);
        for (k = 0; k < e->n_steps; k++) UT_ASSERT(e->step[k] != NULL && e->step[k][0] != '\0');
        UT_ASSERT(e->source != NULL && e->source[0] != '\0');
        for (k = 0; k < e->n_fault; k++) {
            UT_ASSERT(advice_fault_name(e->fault[k].code)[0] != '\0'); /* a code of the catalogue */
            UT_ASSERT(e->fault[k].detail_lo <= e->fault[k].detail_hi);
        }
        for (k = 0; k < e->n_value; k++) {
            UT_ASSERT(strchr(e->value[k].signal, '.') != NULL);
            UT_ASSERT(e->value[k].kind <= (uint8_t)ADVICE_LIMIT_MAX);
        }
        for (k = 0; k < e->n_cause; k++) UT_ASSERT(e->cause[k].pattern[0] != '\0');
    }
}

/* Every entry fits the buffers it is served from, with the longest cause the simulator can name:
   an entry that did not fit would be served without its advice. */
static void t_every_entry_fits(void)
{
    static char long_inj[ST_INJECTED_TEXT];
    static char js[ADVICE_ITEM_JSON];
    static char st[ADVICE_STATUS_JSON];
    static const char *inj[1];
    advice_in_t in = in_hover();
    advice_t a;
    advice_cas_t cas;
    char why[ADVICE_WHY_TEXT];
    unsigned i, k;
    advice_init(&a);
    for (i = 0; i < ADVICE_ENTRIES; i++) {
        const advice_entry_t *e = &advice_table[i];
        in.injected = NULL;
        in.n_injected = 0;
        UT_ASSERT(advice_item_json(&in, (uint8_t)i, js, sizeof(js)) > 0u);
        for (k = 0; k < e->n_cause; k++) {
            /* an injected failure that matches this cause line, as long as its text can be */
            size_t n = strlen(e->cause[k].pattern);
            size_t j;
            memset(long_inj, 'x', sizeof(long_inj) - 1u);
            long_inj[sizeof(long_inj) - 1u] = '\0';
            memcpy(long_inj, e->cause[k].pattern, n);
            long_inj[n] = ' ';
            for (j = 0; j < n; j++) {
                if (long_inj[j] == '*') long_inj[j] = 'A';
            }
            inj[0] = long_inj;
            in.injected = inj;
            in.n_injected = 1;
            UT_ASSERT(advice_match(e->cause[k].pattern, long_inj));
            UT_ASSERT(advice_why(&in, (uint8_t)i, why, sizeof(why), NULL, NULL));
            UT_ASSERT(advice_item_json(&in, (uint8_t)i, js, sizeof(js)) > 0u);
        }
        /* as the alert to read now */
        cas.msg = (uint8_t)i;
        cas.level = (uint8_t)CAS_WARNING;
        cas.unack = true;
        in.cas = &cas;
        in.n_cas = 1;
        advice_step(&a, &in, (double)i, NULL);
        UT_EQ(advice_current(&a), (int)i);
        UT_ASSERT(advice_status_json(&a, &in, st, sizeof(st)) > 0u);
        in.n_cas = 0;
        advice_step(&a, &in, (double)i + 0.5, NULL);
    }
}

static void t_match(void)
{
    UT_ASSERT(advice_match("eng 1 flameout", "eng 1 flameout"));
    UT_ASSERT(!advice_match("eng 1 flameout", "eng 2 flameout"));
    UT_ASSERT(!advice_match("eng 1 flameout", "eng 1"));           /* the failure is shorter */
    UT_ASSERT(advice_match("ahrs * *", "ahrs B drift 10"));         /* any lane, any mode, a value after */
    UT_ASSERT(advice_match("fuel main leak", "fuel main leak 600"));
    UT_ASSERT(!advice_match("chip eng1 on", "chip eng10 on"));      /* whole words */
    UT_ASSERT(advice_match("mce fwd * *", "mce fwd A coil_open"));
    UT_ASSERT(!advice_match("mce fwd * *", "mce left A coil_open"));
    UT_ASSERT(!advice_match("", "eng 1 flameout"));
    UT_ASSERT(!advice_match(NULL, "eng 1 flameout"));
    UT_ASSERT(!advice_match("eng 1 flameout", NULL));
}

/* The why names the direct cause: an injected failure first (with the entry's wording for it),
   else the fault record with its detail, else the sentence of the database. */
static void t_why_names_the_cause(void)
{
    static const char *const inj[] = { "hyd 2 fail", "eng 1 flameout" };
    advice_in_t in = in_hover();
    advice_fault_t faults[2];
    char why[ADVICE_WHY_TEXT];
    const char *cause;
    const advice_fault_t *fault;

    /* nothing known */
    UT_ASSERT(advice_why(&in, (uint8_t)CAS_ENG1_FAIL, why, sizeof(why), &cause, &fault));
    UT_ASSERT(strcmp(why, advice_table[CAS_ENG1_FAIL].why) == 0);
    UT_ASSERT(cause == NULL && fault == NULL);

    /* an injected failure the entry names */
    in.injected = inj;
    in.n_injected = 2;
    UT_ASSERT(advice_why(&in, (uint8_t)CAS_ENG1_FAIL, why, sizeof(why), &cause, &fault));
    UT_ASSERT(strcmp(why, "Engine 1 flamed out and cannot relight (injected failure 'eng 1 flameout').") == 0);
    UT_ASSERT(cause == inj[1] && fault == NULL);
    UT_ASSERT(advice_why(&in, (uint8_t)CAS_HYD2, why, sizeof(why), &cause, NULL));
    UT_ASSERT(strstr(why, "(injected failure 'hyd 2 fail').") != NULL);
    /* an injection of the other engine is not this alert's cause */
    UT_ASSERT(advice_why(&in, (uint8_t)CAS_ENG2_FAIL, why, sizeof(why), &cause, &fault));
    UT_ASSERT(cause == NULL);
    UT_ASSERT(strcmp(why, advice_table[CAS_ENG2_FAIL].why) == 0);

    /* a fault record with the detail of this alert (engine 2 is detail 1) */
    faults[0].code = (uint16_t)FLT_HYD_LOW;
    faults[0].detail = 0u;
    faults[1].code = (uint16_t)FLT_ENG_FAIL;
    faults[1].detail = 1u;
    in.faults = faults;
    in.n_faults = 2;
    UT_ASSERT(advice_why(&in, (uint8_t)CAS_ENG2_FAIL, why, sizeof(why), &cause, &fault));
    UT_ASSERT(fault == &faults[1]);
    UT_ASSERT(strstr(why, "(fault ENGINE FAIL, detail 1).") != NULL);
    UT_ASSERT(strstr(why, "..") == NULL); /* the sentence's own full stop is not doubled */
    /* HYD 1 PRESS: the record of system 1 (detail 0); the injected failure is system 2's */
    UT_ASSERT(advice_why(&in, (uint8_t)CAS_HYD1, why, sizeof(why), &cause, &fault));
    UT_ASSERT(cause == NULL && fault == &faults[0]);
    UT_ASSERT(strstr(why, "(fault HYD PRESS LOW, detail 0).") != NULL);

    /* a message without an entry; a buffer that is too small */
    UT_ASSERT(!advice_why(&in, (uint8_t)CAS_COUNT, why, sizeof(why), NULL, NULL));
    UT_ASSERT(!advice_why(&in, (uint8_t)CAS_ENG1_FAIL, why, 8u, NULL, NULL));
    UT_ASSERT(strcmp(advice_fault_name(0xFFFFu), "") == 0);
}

/* The alert to read now: the newest unacknowledged warning, else the newest unacknowledged
   caution; advisories and acknowledged alerts never; nothing without telemetry. */
static void t_current_is_newest_unacknowledged(void)
{
    advice_t a;
    advice_in_t in = in_hover();
    advice_cas_t cas[4];
    char js[ADVICE_STATUS_JSON];
    advice_init(&a);
    advice_step(&a, &in, 0.0, NULL);
    UT_EQ(advice_current(&a), -1);

    cas[0].msg = (uint8_t)CAS_HYD1;
    cas[0].level = (uint8_t)CAS_CAUTION;
    cas[0].unack = true;
    cas[1].msg = (uint8_t)CAS_GNSS_FAIL;
    cas[1].level = (uint8_t)CAS_ADVISORY;
    cas[1].unack = false;
    in.cas = cas;
    in.n_cas = 2;
    advice_step(&a, &in, 1.0, NULL);
    UT_EQ(advice_current(&a), CAS_HYD1);
    UT_EQ(a.unack, 1);

    /* a second caution, later: the newest, whatever its place in the list */
    cas[2] = cas[0];
    cas[0].msg = (uint8_t)CAS_OEI; /* listed first, came on later */
    in.n_cas = 3;
    advice_step(&a, &in, 2.0, NULL);
    UT_EQ(advice_current(&a), CAS_OEI);

    /* a warning goes before any caution, even an older one */
    cas[3].msg = (uint8_t)CAS_ENG1_FAIL;
    cas[3].level = (uint8_t)CAS_WARNING;
    cas[3].unack = true;
    in.n_cas = 4;
    advice_step(&a, &in, 3.0, NULL);
    UT_EQ(advice_current(&a), CAS_ENG1_FAIL);
    cas[0].msg = (uint8_t)CAS_FUEL_LOW; /* OEI went out, FUEL LOW came on after the warning */
    advice_step(&a, &in, 4.0, NULL);
    UT_EQ(advice_current(&a), CAS_ENG1_FAIL);
    UT_EQ(a.unack, 3);
    UT_ASSERT(advice_status_json(&a, &in, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"current\":{\"msg\":0,\"text\":\"ENG 1 FAIL\",\"level\":\"WARNING\",\"why\":\"") != NULL);
    UT_ASSERT(strstr(js, "\"do\":[\"Keep flying on engine 2") != NULL);
    UT_ASSERT(strstr(js, "\"unack\":3}") != NULL);

    /* the warning acknowledged: the newest caution; all acknowledged: none */
    cas[3].unack = false;
    advice_step(&a, &in, 5.0, NULL);
    UT_EQ(advice_current(&a), CAS_FUEL_LOW);
    cas[0].unack = false;
    cas[2].unack = false;
    advice_step(&a, &in, 6.0, NULL);
    UT_EQ(advice_current(&a), -1);
    UT_ASSERT(advice_status_json(&a, &in, js, sizeof(js)) > 0u);
    UT_ASSERT(strcmp(js, "{\"current\":null,\"unack\":0}") == 0);
    UT_EQ(advice_status_json(&a, &in, js, 8u), 0u);

    /* an alert that went out and comes back is new again */
    in.n_cas = 0;
    advice_step(&a, &in, 7.0, NULL);
    cas[0].msg = (uint8_t)CAS_HYD1;
    cas[0].unack = true;
    cas[1].msg = (uint8_t)CAS_FUEL_LOW;
    cas[1].level = (uint8_t)CAS_CAUTION;
    cas[1].unack = true;
    in.n_cas = 1;
    advice_step(&a, &in, 8.0, NULL);
    in.n_cas = 2;
    advice_step(&a, &in, 9.0, NULL);
    UT_EQ(advice_current(&a), CAS_FUEL_LOW);

    /* no telemetry: nothing to read */
    in.ok = false;
    advice_step(&a, &in, 10.0, NULL);
    UT_EQ(advice_current(&a), -1);
}

/* One alert's advice as JSON: why, do, source, cause, fault and the live values with their limit. */
/* A consequence does not take the card from the alert it follows: after a double engine failure
   the battery is the only source, and the pilot still reads the autorotation. */
static void t_consequence_waits(void)
{
    advice_t a;
    advice_in_t in = in_hover();
    advice_cas_t cas[3];
    unsigned i, k;
    advice_init(&a);
    UT_ASSERT(advice_table[CAS_BATT_ONLY].n_follows >= 1u);
    UT_EQ(advice_table[CAS_BATT_ONLY].follows[0], CAS_DUAL_ENG_OUT);
    /* no chains, and never itself: a card would wait for ever */
    for (i = 0; i < ADVICE_ENTRIES; i++) {
        for (k = 0; k < advice_table[i].n_follows; k++) {
            uint8_t f = advice_table[i].follows[k];
            UT_ASSERT(f < ADVICE_ENTRIES && f != i);
            UT_EQ(advice_table[f].n_follows, 0);
        }
    }

    cas[0].msg = (uint8_t)CAS_DUAL_ENG_OUT;
    cas[0].level = (uint8_t)CAS_WARNING;
    cas[0].unack = true;
    in.cas = cas;
    in.n_cas = 1;
    advice_step(&a, &in, 1.0, NULL);
    UT_EQ(advice_current(&a), CAS_DUAL_ENG_OUT);

    /* the generators stop with the engines: BATT ONLY is newer, the card stays */
    cas[1].msg = (uint8_t)CAS_BATT_ONLY;
    cas[1].level = (uint8_t)CAS_WARNING;
    cas[1].unack = true;
    in.n_cas = 2;
    advice_step(&a, &in, 3.0, NULL);
    UT_EQ(advice_current(&a), CAS_DUAL_ENG_OUT);
    UT_EQ(a.unack, 2); /* it still counts as not acknowledged */

    /* a caution does not get the card while a warning waits */
    cas[2].msg = (uint8_t)CAS_HYD1;
    cas[2].level = (uint8_t)CAS_CAUTION;
    cas[2].unack = true;
    in.n_cas = 3;
    advice_step(&a, &in, 4.0, NULL);
    UT_EQ(advice_current(&a), CAS_DUAL_ENG_OUT);
    in.n_cas = 2;

    /* once the first one is acknowledged the consequence is read */
    cas[0].unack = false;
    advice_step(&a, &in, 5.0, NULL);
    UT_EQ(advice_current(&a), CAS_BATT_ONLY);

    /* and alone (both generators failed, the engines run) it is read at once */
    advice_reset(&a);
    cas[0] = cas[1];
    in.n_cas = 1;
    advice_step(&a, &in, 6.0, NULL);
    UT_EQ(advice_current(&a), CAS_BATT_ONLY);
}

static void t_item_json(void)
{
    static const char *const inj[] = { "hyd 1 fail" };
    advice_in_t in = in_hover();
    char js[ADVICE_ITEM_JSON];
    in.injected = inj;
    in.n_injected = 1;
    UT_ASSERT(advice_item_json(&in, (uint8_t)CAS_HYD1, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"why\":\"Hydraulic system 1 has failed") != NULL);
    UT_ASSERT(strstr(js, "\"do\":[\"") != NULL);
    UT_ASSERT(strstr(js, "\"cause\":\"hyd 1 fail\"") != NULL);
    UT_ASSERT(strstr(js, "\"fault\":null") != NULL);
    UT_ASSERT(strstr(js, "{\"label\":\"HYD 1\",\"signal\":\"sim.hyd1\",\"unit\":\"bar\",\"limit\":100,\"kind\":\"min\"}") != NULL);
    UT_ASSERT(strstr(js, "\"source\":\"FAA Helicopter Flying Handbook ch. 11: Hydraulic Failure;") != NULL);
    /* an alert without live values or cause */
    UT_ASSERT(advice_item_json(&in, (uint8_t)CAS_MAINT_MODE, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"cause\":null,\"fault\":null,\"values\":[]") != NULL);
    UT_EQ(advice_item_json(&in, (uint8_t)CAS_COUNT, js, sizeof(js)), 0u);
    UT_EQ(advice_item_json(&in, (uint8_t)CAS_HYD1, js, 16u), 0u);
}

/* Engine notes: both engines together give one note; one engine alone its own after the wait;
   the state found at the start, or after a reset, gives none. */
static void t_engine_notes(void)
{
    advice_t a;
    advice_in_t in = in_ground();
    advice_note_t n[8];
    int k;
    advice_init(&a);
    UT_EQ(run(&a, &in, 0.0, 1.0, n, 8), 0);

    /* both switches to IDLE: the engines start */
    in.eng_sw[0] = in.eng_sw[1] = (uint8_t)HAL_ENG_SW_IDLE;
    in.eng_state[0] = in.eng_state[1] = (uint8_t)ENG_CRANK;
    k = run(&a, &in, 1.05, 2.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINES: STARTING") == 0 && strcmp(n[0].level, "NOTE") == 0);
    in.eng_state[0] = in.eng_state[1] = (uint8_t)ENG_ACCEL; /* still starting: no new note */
    UT_EQ(run(&a, &in, 2.05, 3.0, n, 8), 0);

    /* engine 1 reaches IDLE, engine 2 half a second later: one note for both */
    in.eng_state[0] = (uint8_t)ENG_IDLE;
    UT_EQ(run(&a, &in, 3.05, 3.5, n, 8), 0);
    in.eng_state[1] = (uint8_t)ENG_IDLE;
    k = run(&a, &in, 3.55, 6.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINES: IDLE") == 0);

    /* engine 1 to FLY alone: its own note after the wait; then engine 2: both */
    in.eng_state[0] = (uint8_t)ENG_FLY;
    UT_EQ(run(&a, &in, 6.05, 6.05 + ADVICE_ENG_MERGE_S - 0.1, n, 8), 0);
    k = run(&a, &in, 6.05 + ADVICE_ENG_MERGE_S, 9.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINE 1: FLY") == 0);
    in.eng_state[1] = (uint8_t)ENG_FLY;
    k = run(&a, &in, 9.05, 10.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINES: FLY") == 0);

    /* the rotor runs up: one note when the flight computers see flight speed on the ground */
    in.phase = (uint8_t)PH_GROUND_IDLE;
    UT_EQ(run(&a, &in, 10.05, 10.5, n, 8), 0);
    in.phase = (uint8_t)PH_GROUND_RUN;
    k = run(&a, &in, 10.55, 12.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ROTOR AT FLIGHT SPEED: READY TO LIFT OFF") == 0);
    in.wow = false; /* lift-off and a landing later: the rotor never ran down, no note */
    in.phase = (uint8_t)PH_TAKEOFF;
    UT_EQ(run(&a, &in, 12.05, 12.5, n, 8), 0);
    in.phase = (uint8_t)PH_HOVER;
    UT_EQ(run(&a, &in, 12.55, 13.0, n, 8), 0);
    in.wow = true;
    in.phase = (uint8_t)PH_GROUND_RUN;
    UT_EQ(run(&a, &in, 13.05, 13.5, n, 8), 0);

    /* OEI is still FLY for the notes; a relight or a failure is the crew alerts' to say */
    in.eng_state[0] = (uint8_t)ENG_RELIGHT;
    in.eng_state[1] = (uint8_t)ENG_OEI;
    UT_EQ(run(&a, &in, 14.05, 17.0, n, 8), 0);
    in.eng_state[0] = (uint8_t)ENG_FAILED;
    UT_EQ(run(&a, &in, 17.05, 20.0, n, 8), 0);

    /* a reset to a hover: engines in FLY, nothing noted */
    advice_reset(&a);
    in = in_hover();
    UT_EQ(run(&a, &in, 0.0, 3.0, n, 8), 0);
    /* shut down on the ground */
    in.wow = true;
    in.eng_sw[0] = in.eng_sw[1] = (uint8_t)HAL_ENG_SW_OFF;
    in.eng_state[0] = in.eng_state[1] = (uint8_t)ENG_SHUTDOWN;
    k = run(&a, &in, 3.05, 4.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINES: SHUTTING DOWN") == 0);
    in.eng_state[0] = in.eng_state[1] = (uint8_t)ENG_OFF;
    k = run(&a, &in, 4.05, 5.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINES: OFF") == 0);
}

/* A switch moved up that does not start its engine is refused with the reason. */
static void t_engine_refusals(void)
{
    advice_t a;
    advice_in_t in = in_ground();
    advice_note_t n[8];
    int k;
    advice_init(&a);
    in.eng_state[0] = (uint8_t)ENG_ABORT; /* engine 1 aborted its start earlier; its switch is at OFF again */
    UT_EQ(run(&a, &in, 0.0, 1.0, n, 8), 0);
    in.eng_sw[0] = (uint8_t)HAL_ENG_SW_IDLE; /* IDLE again without... the FADEC wants OFF first: here it stays in ABORT */
    k = run(&a, &in, 1.05, 1.05 + ADVICE_ENG_REFUSE_S + 0.5, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].level, "REFUSED") == 0);
    UT_ASSERT(strcmp(n[0].text, "ENGINE 1 did not start: its start was aborted. Switch OFF, then start again") == 0);
    UT_EQ(run(&a, &in, 4.0, 8.0, n, 8), 0); /* said once */

    /* maintenance mode: the start is inhibited */
    in.maint = true;
    in.eng_sw[1] = (uint8_t)HAL_ENG_SW_IDLE;
    k = run(&a, &in, 8.05, 8.05 + ADVICE_ENG_REFUSE_S + 0.5, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINE 2 did not start: maintenance mode is on") == 0);

    /* a failed engine */
    in.maint = false;
    in.eng_sw[1] = (uint8_t)HAL_ENG_SW_OFF;
    in.eng_state[1] = (uint8_t)ENG_FAILED;
    (void)run(&a, &in, 11.0, 12.0, n, 8);
    in.eng_sw[1] = (uint8_t)HAL_ENG_SW_FLY;
    k = run(&a, &in, 12.05, 12.05 + ADVICE_ENG_REFUSE_S + 0.5, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strstr(n[0].text, "ENGINE 2 did not start: it has failed") != NULL);

    /* an engine that starts: no refusal */
    advice_init(&a);
    in = in_ground();
    (void)run(&a, &in, 0.0, 1.0, n, 8);
    in.eng_sw[0] = (uint8_t)HAL_ENG_SW_IDLE;
    in.eng_state[0] = (uint8_t)ENG_CRANK;
    k = run(&a, &in, 1.05, 6.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ENGINE 1: STARTING") == 0);
}

/* Autopilot notes: what is engaged after a change; off with its reason unless the pilot chose it. */
static void t_autopilot_notes(void)
{
    advice_t a;
    advice_in_t in = in_hover();
    advice_note_t n[8];
    advice_cas_t cas[1];
    int k;
    advice_init(&a);
    UT_EQ(run(&a, &in, 0.0, 1.0, n, 8), 0);

    /* HOVER pressed and engaged */
    in.buttons = HAL_BTN_HOVER;
    in.ap = (uint16_t)AP_HOVER;
    k = run(&a, &in, 1.05, 3.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT: HOVER") == 0 && strcmp(n[0].level, "NOTE") == 0);
    /* ALT added */
    in.buttons = HAL_BTN_AP_ALT;
    in.ap = (uint16_t)(AP_HOVER | AP_ALT);
    k = run(&a, &in, 3.05, 5.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT: ALT HOVER") == 0);

    /* the pilot moves the stick, later: the modes drop and AP DISCONNECT shows */
    cas[0].msg = (uint8_t)CAS_AP_DISC;
    cas[0].level = (uint8_t)CAS_ADVISORY;
    cas[0].unack = false;
    in.cas = cas;
    in.n_cas = 1;
    in.ap = 0u;
    k = run(&a, &in, 5.0 + ADVICE_BTN_AGAIN_S + 1.0, 5.0 + ADVICE_BTN_AGAIN_S + 3.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT OFF: a control was moved") == 0);
    in.n_cas = 0;

    /* AP OFF pressed: the pilot's own choice, no reason */
    in.ap = (uint16_t)AP_ALT;
    in.buttons = HAL_BTN_AP_ALT;
    (void)run(&a, &in, 20.0, 22.0, n, 8);
    in.buttons = HAL_BTN_AP_OFF;
    in.ap = 0u;
    k = run(&a, &in, 22.05, 24.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT OFF") == 0);

    /* the law degrades with a mode engaged */
    in.ap = (uint16_t)AP_HOVER;
    in.buttons = HAL_BTN_HOVER;
    (void)run(&a, &in, 30.0, 32.0, n, 8);
    in.ap = 0u;
    in.law = (uint8_t)LAW_DEGRADED;
    k = run(&a, &in, 40.0, 42.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT OFF: control law DEGRADED") == 0);
    in.law = (uint8_t)LAW_NORMAL;

    /* AUTO LAND ends on the ground */
    in.ap = (uint16_t)(AP_HOVER | AP_AUTO_LAND);
    in.buttons = HAL_BTN_AUTO_LAND;
    k = run(&a, &in, 50.0, 52.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT: HOVER AUTO LAND") == 0);
    in.ap = 0u;
    in.wow = true;
    k = run(&a, &in, 60.0, 62.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT OFF: landed") == 0);

    /* the mission: engaged with AUTO T/O and HOVER on the ground, then dropped by the lever */
    in.buttons = HAL_BTN_FMS;
    in.ap = (uint16_t)(AP_FMS | AP_AUTO_TO | AP_HOVER);
    k = run(&a, &in, 70.0, 72.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "MISSION ENGAGED") == 0);
    in.ap = (uint16_t)AP_HOVER;
    in.fms_why = "collective out of the hold detent";
    k = run(&a, &in, 80.0, 82.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "MISSION OFF: collective out of the hold detent. AUTOPILOT: HOVER") == 0);

    /* a mode that flickers within the settling time (engaged and dropped at once) gives no note */
    in.ap = (uint16_t)(AP_HOVER | AP_ALT);
    advice_step(&a, &in, 90.0, NULL);
    in.ap = (uint16_t)AP_HOVER;
    UT_EQ(run(&a, &in, 90.05, 92.0, n, 8), 0);

    /* a scenario that starts with modes engaged: a reset, no note */
    advice_reset(&a);
    in = in_hover();
    in.ap = (uint16_t)(AP_ALT | AP_HDG | AP_SPD);
    UT_EQ(run(&a, &in, 0.0, 3.0, n, 8), 0);
}

/* A mode button that does not engage its mode is refused with the reason of the mode logic. */
static void t_refusals(void)
{
    advice_t a;
    advice_in_t in = in_ground();
    advice_note_t n[8];
    char want[ADVICE_NOTE_TEXT];
    int k;
    advice_init(&a);
    in.eng_sw[0] = in.eng_sw[1] = (uint8_t)HAL_ENG_SW_FLY;
    in.eng_state[0] = in.eng_state[1] = (uint8_t)ENG_FLY;
    in.phase = (uint8_t)PH_GROUND_RUN;
    UT_EQ(run(&a, &in, 0.0, 1.0, n, 8), 0);

    in.buttons = HAL_BTN_HOVER; /* on the ground */
    k = run(&a, &in, 1.05, 3.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].level, "REFUSED") == 0);
    UT_ASSERT(strcmp(n[0].text, "HOVER not available: on the ground") == 0);

    in.buttons = HAL_BTN_AUTO_TO; /* the lever is down: engaged and dropped at once */
    k = run(&a, &in, 3.05, 5.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTO T/O not available: the lever is out of the hold detent, or the stick is not centred") == 0);
    in.phase = (uint8_t)PH_GROUND_IDLE;
    in.buttons = HAL_BTN_AUTO_TO;
    k = run(&a, &in, 5.05, 7.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTO T/O not available: the rotor is not at flight speed (engines to FLY)") == 0);

    in.buttons = HAL_BTN_FMS; /* the mission, with the flight computers' own reason */
    in.fms_why = "no route uploaded (MISSION tab)";
    k = run(&a, &in, 7.05, 9.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "MISSION not engaged: no route uploaded (MISSION tab)") == 0);

    /* in flight */
    in = in_hover();
    advice_reset(&a);
    (void)run(&a, &in, 0.0, 1.0, n, 8);
    in.gs = (double)MOD_AUTOLAND_GS_MAX + 20.0;
    in.buttons = HAL_BTN_AUTO_LAND;
    k = run(&a, &in, 1.05, 3.0, n, 8);
    UT_EQ(k, 1);
    snprintf(want, sizeof(want), "AUTO LAND not available: ground speed above %.0f m/s (HOVER first)", (double)MOD_AUTOLAND_GS_MAX);
    UT_ASSERT(strcmp(n[0].text, want) == 0);
    in.law = (uint8_t)LAW_DIRECT;
    in.buttons = HAL_BTN_HOVER | HAL_BTN_AP_ALT;
    k = run(&a, &in, 3.05, 5.0, n, 8);
    UT_EQ(k, 2);
    UT_ASSERT(strcmp(n[0].text, "ALT not available: control law is DIRECT") == 0);
    UT_ASSERT(strcmp(n[1].text, "HOVER not available: control law is DIRECT") == 0);
    in.law = (uint8_t)LAW_NORMAL;
    in.vel_ok = false;
    in.buttons = HAL_BTN_AP_NAV;
    k = run(&a, &in, 5.05, 7.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "NAV not available: no valid ground speed (GNSS)") == 0);
    in.vel_ok = true;
    in.alt_ok = false;
    in.buttons = HAL_BTN_AP_ALT;
    k = run(&a, &in, 7.05, 9.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "ALT not available: no valid altitude") == 0);
    in.alt_ok = true;
    in.buttons = HAL_BTN_AP_HDG; /* everything is there, yet it drops: a control is off centre */
    k = run(&a, &in, 9.05, 11.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "HDG not available: a control is out of its centre (centre the stick and pedals)") == 0);

    /* a mode that engages late, within the time: no refusal; a second press switches it off: none */
    in.buttons = HAL_BTN_HOVER;
    advice_step(&a, &in, 20.0, NULL);
    in.buttons = 0u;
    in.ap = (uint16_t)AP_HOVER;
    k = run(&a, &in, 20.0 + ADVICE_REFUSE_S / 2.0, 23.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT: HOVER") == 0);
    in.ap = (uint16_t)(AP_HOVER | AP_ALT);
    (void)run(&a, &in, 23.05, 25.0, n, 8);
    in.buttons = HAL_BTN_AP_ALT; /* ALT was on: this press switches it off */
    in.ap = (uint16_t)AP_HOVER;
    k = run(&a, &in, 25.05, 28.0, n, 8);
    UT_EQ(k, 1);
    UT_ASSERT(strcmp(n[0].text, "AUTOPILOT: HOVER") == 0);

    /* no telemetry: presses are not judged */
    in.ok = false;
    in.buttons = HAL_BTN_AP_NAV;
    UT_EQ(run(&a, &in, 30.0, 33.0, n, 8), 0);
}

/* The crash record: what was hit and the commands that fly again. */
static void t_crash_record(void)
{
    advice_crash_t c;
    char js[ADVICE_CRASH_JSON];
    memset(&c, 0, sizeof(c));
    c.pos_max = 2000000.0;
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strcmp(js, "{\"crashed\":false}") == 0);

    c.crashed = true;
    c.reason = "Hard landing (4.2 m/s)";
    c.n = 120.0;
    c.e = -35.5;
    c.hdg_deg = 87.0;
    c.agl = 0.4;
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"reason\":\"Hard landing (4.2 m/s)\",\"kind\":\"ground\",\"hit\":\"the ground\",\"obstacle\":0") != NULL);
    UT_ASSERT(strstr(js, "\"pos\":{\"n\":120.0,\"e\":-35.5,\"hdg\":87,\"agl\":0.4}") != NULL);
    UT_ASSERT(strstr(js, "{\"id\":\"here\",\"label\":\"FLY AGAIN FROM HERE\"") != NULL);
    UT_ASSERT(strstr(js, "\"cmd\":\"start air n=120.0 e=-35.5 hdg=87 height=30 speed=0\"") != NULL);
    UT_ASSERT(strstr(js, "{\"id\":\"start\",\"label\":\"FLY AGAIN FROM THE START LOCATION\"") != NULL);
    UT_ASSERT(strstr(js, "\"reset\":[\"sim reset ground\",\"sim reset hover\",\"sim reset cruise\"]}") != NULL);

    c.terrain = true; /* a terrain grid */
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"hit\":\"the terrain\"") != NULL);
    c.ig_ground = true; /* the image generator's scenery: ground or a building, the simulator cannot tell */
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"hit\":\"the ground or a building of the Unreal scenery\"") != NULL);

    c.collided = true; /* an obstacle of the MISSION map */
    c.obstacle = 3u;
    c.hit_text = "main rotor hit obstacle 3 (cyl)";
    c.reason = "Collision: main rotor with obstacle 3";
    c.agl = 60.0;
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"kind\":\"obstacle\",\"hit\":\"main rotor hit obstacle 3 (cyl)\",\"obstacle\":3") != NULL);

    c.collided = false; /* a failure in flight */
    c.reason = "Rotor overspeed";
    c.agl = 200.0;
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"kind\":\"in_flight\",\"hit\":\"\"") != NULL);

    c.n = 3.0e6; /* outside what the start command takes: no "from here" */
    UT_ASSERT(advice_crash_json(&c, js, sizeof(js)) > 0u);
    UT_ASSERT(strstr(js, "\"id\":\"here\"") == NULL);
    UT_ASSERT(strstr(js, "\"id\":\"start\"") != NULL);
    UT_EQ(advice_crash_json(&c, js, 32u), 0u);
}

/** The newest event of the world. */
static const world_event_t *last_event(void)
{
    return &W.ev[(W.ev_head + WORLD_EVENTS - 1u) % WORLD_EVENTS];
}

/** "ap next" with these modes engaged: the buttons it pressed. */
static uint32_t step_with(uint16_t ap)
{
    W.lane[0].tlm.fcs.ap = ap;
    W.btn_seen = 0u;
    UT_ASSERT(sim_command(&W, "ap next"));
    return W.btn_seen;
}

/* "ap next": the next mode of ALT, HDG, SPD, HOVER, AUTO LAND, off, with the selections set to what
   the aircraft has now; AUTO T/O on the ground; nothing while the mission flies. "ap hold". */
static void t_ap_step(void)
{
    sim_lane_t *L = &W.lane[0];
    msg_tlm_fcs_t *f = &L->tlm.fcs;
    uint32_t ev;
    memset(&W, 0, sizeof(W));
    /* the flight computers do not answer: refused, nothing pressed */
    UT_ASSERT(sim_command(&W, "ap next"));
    UT_EQ(W.btn_seen, 0u);
    UT_ASSERT(strcmp(last_event()->level, "REFUSED") == 0);
    L->tlm_ok = true;
    L->relay = true;
    L->run = LP_RUNNING;
    f->nav.alt = 312.4f;
    f->nav.psi = 1.0f; /* rad: 57.3 deg */
    f->nav.vx = 38.2f;
    f->phase = (uint8_t)PH_FORWARD_FLIGHT;
    /* in flight, nothing engaged: ALT at the present altitude */
    UT_EQ(step_with(0u), HAL_BTN_AP_ALT);
    UT_NEAR(W.ck.sel_alt, 312.4, 0.06);
    /* then HDG at the present heading, then SPD at the present speed */
    UT_EQ(step_with((uint16_t)AP_ALT), HAL_BTN_AP_HDG);
    UT_NEAR(W.ck.sel_hdg_deg, 57.3, 0.06);
    UT_EQ(step_with((uint16_t)(AP_ALT | AP_HDG)), HAL_BTN_AP_SPD);
    UT_NEAR(W.ck.sel_spd, 38.2, 0.06);
    /* then HOVER, AUTO LAND, and off */
    UT_EQ(step_with((uint16_t)(AP_ALT | AP_HDG | AP_SPD)), HAL_BTN_HOVER);
    UT_EQ(step_with((uint16_t)(AP_ALT | AP_HDG | AP_HOVER)), HAL_BTN_AUTO_LAND);
    UT_EQ(step_with((uint16_t)(AP_HDG | AP_HOVER | AP_AUTO_LAND)), HAL_BTN_AP_OFF);
    /* the hover law flies: no speed to hold, HOVER comes after HDG */
    f->phase = (uint8_t)PH_HOVER;
    UT_EQ(step_with((uint16_t)(AP_ALT | AP_HDG)), HAL_BTN_HOVER);
    /* the mission flies, or AUTO T/O climbs: the step is not used and says so */
    ev = W.ev_count;
    UT_EQ(step_with((uint16_t)(AP_FMS | AP_HOVER)), 0u);
    UT_EQ(W.ev_count, ev + 1u);
    UT_ASSERT(strcmp(last_event()->level, "REFUSED") == 0 && strstr(last_event()->text, "MISSION") != NULL);
    UT_EQ(step_with((uint16_t)(AP_AUTO_TO | AP_HOVER)), 0u);
    UT_ASSERT(strstr(last_event()->text, "AUTO T/O") != NULL);
    /* on the ground: AUTO T/O (the flight computers decide whether it engages) */
    W.heli.wow = true;
    UT_EQ(step_with(0u), HAL_BTN_AUTO_TO);
    W.heli.wow = false;

    /* ap hold: the selection follows the aircraft; the mode is engaged only when it is not */
    f->ap = (uint16_t)AP_SPD;
    f->nav.vx = 22.0f;
    W.btn_seen = 0u;
    UT_ASSERT(sim_command(&W, "ap hold spd"));
    UT_NEAR(W.ck.sel_spd, 22.0, 0.06);
    UT_EQ(W.btn_seen, 0u);
    UT_ASSERT(sim_command(&W, "ap hold alt"));
    UT_EQ(W.btn_seen, HAL_BTN_AP_ALT);
    f->nav.vx = -3.0f; /* backwards: the speed reference is not negative */
    UT_ASSERT(sim_command(&W, "ap hold spd"));
    UT_NEAR(W.ck.sel_spd, 0.0, 1e-9);
    UT_ASSERT(!sim_command(&W, "ap hold nav"));
    UT_ASSERT(!sim_command(&W, "ap"));
    UT_ASSERT(!sim_command(&W, "ap next now"));
    UT_ASSERT(!sim_command(&W, "ap prev"));
}

void suite_advice(void);
void suite_advice(void)
{
    static const ut_case_t cases[] = {
        { "advice table: one entry per CAS message", t_table_matches_cas },
        { "advice table: every entry fits its buffers", t_every_entry_fits },
        { "current advice: a consequence waits for the alert it follows", t_consequence_waits },
        { "cause pattern matching", t_match },
        { "why names the injected failure or the fault record", t_why_names_the_cause },
        { "current advice: newest unacknowledged warning, else caution", t_current_is_newest_unacknowledged },
        { "advice of one alert as JSON", t_item_json },
        { "notes: engines", t_engine_notes },
        { "notes: an engine that does not start", t_engine_refusals },
        { "notes: autopilot", t_autopilot_notes },
        { "notes: refused mode buttons", t_refusals },
        { "crash record", t_crash_record },
        { "ap next and ap hold", t_ap_step },
    };
    (void)ut_run("pilot guidance", cases, UT_COUNT(cases));
}
