/**
 * @file test_bit.c
 * @brief Unit tests of the BIT view of the lanes (sim/bit_json.c): power-up and initiated BIT
 *        results, FCS fault activations, MCE BIT bits and the messages for the ground station.
 *        The lanes are not booted: the test sets the fields the tracker reads. The simulator is
 *        test equipment: no requirement IDs.
 */
#include <string.h>

#include "bit_json.h"
#include "ut.h"

static world_t W;
static bit_track_t B;
static char text[BIT_STATUS_MAX];

static void setup(void)
{
    memset(&W, 0, sizeof(W));
    bit_track_init(&B);
    W.lane[0].powered = true;
    W.lane[0].run = LP_RUNNING;
    W.lane[0].boots = 1u;
}

static void at(double s)
{
    W.us = (uint64_t)(s * 1.0e6);
    bit_track_step(&B, &W);
}

static void t_bit_runs(void)
{
    fcs_p2_t *p2 = &W.lane[0].fcs.p2;
    setup();
    p2->pbit = BIT_RUNNING;
    at(0.5);
    UT_EQ(B.lane[0].pbit.runs, 0);
    UT_ASSERT(B.lane[0].pbit.t < 0.0);
    p2->pbit = BIT_PASS;
    at(2.0);
    at(3.0); /* still PASS: the same run */
    UT_EQ(B.lane[0].pbit.runs, 1);
    UT_EQ(B.lane[0].pbit.fails, 0);
    UT_NEAR(B.lane[0].pbit.t, 2.0, 1e-9);
    /* the lane boots again and the BIT fails */
    W.lane[0].boots = 2u;
    p2->pbit = BIT_RUNNING;
    at(4.0);
    p2->pbit = BIT_FAIL;
    at(5.0);
    UT_EQ(B.lane[0].pbit.runs, 2);
    UT_EQ(B.lane[0].pbit.fails, 1);
    /* initiated BIT: PASS then a second run that fails */
    p2->ibit = BIT_RUNNING;
    at(6.0);
    p2->ibit = BIT_PASS;
    at(7.0);
    p2->ibit = BIT_RUNNING;
    at(8.0);
    p2->ibit = BIT_FAIL;
    at(9.0);
    UT_EQ(B.lane[0].ibit.runs, 2);
    UT_EQ(B.lane[0].ibit.fails, 1);
    UT_NEAR(B.lane[0].ibit.t, 9.0, 1e-9);
}

static void t_fault_activations(void)
{
    fcs_p2_t *p2 = &W.lane[0].fcs.p2;
    setup();
    p2->n_faults = 2u;
    p2->faults[0].code = (azos_u16)FLT_SENSOR;
    p2->faults[0].detail = 0x13u;
    p2->faults[0].active = true;
    p2->faults[0].logged = true;
    /* set and cleared within one frame: seen only as newly logged */
    p2->faults[1].code = (azos_u16)FLT_PBIT_CCDL;
    p2->faults[1].detail = 2u;
    p2->faults[1].logged = true;
    at(1.0);
    UT_EQ(B.lane[0].n, 2);
    UT_EQ(B.lane[0].f[0].n, 1);
    UT_EQ(B.lane[0].f[1].n, 1);
    UT_ASSERT(B.lane[0].f[0].active && !B.lane[0].f[1].active);
    p2->faults[0].active = false;
    at(2.0);
    p2->faults[0].active = true;
    at(3.0);
    at(4.0);
    UT_EQ(B.lane[0].f[0].n, 2);
    UT_NEAR(B.lane[0].f[0].t, 3.0, 1e-9);
    UT_EQ(B.lane[0].f[1].n, 1);
    /* the lane stops: nothing active, the counts stay */
    W.lane[0].run = LP_HALTED;
    at(5.0);
    UT_ASSERT(!B.lane[0].f[0].active);
    UT_EQ(B.lane[0].f[0].n, 2);
}

static void t_mce_bits(void)
{
    mce_chan_t *c = &W.acts.u[1].ch[2];
    setup();
    c->powered = true;
    c->state = HAL_MCE_ST_FAILED;
    c->bit = HAL_MCE_BIT_LVDT | HAL_MCE_BIT_TEMP_WARN;
    c->seq = 7u;
    at(1.0);
    at(2.0); /* the same bits: not counted again */
    UT_EQ(B.mce[1][2].fails, 2);
    UT_NEAR(B.mce[1][2].t_fail, 1.0, 1e-9);
    UT_NEAR(B.mce[1][2].t_run, 1.0, 1e-9);
    c->seq = 8u;
    c->bit = HAL_MCE_BIT_LVDT;
    at(3.0);
    c->bit = HAL_MCE_BIT_LVDT | HAL_MCE_BIT_TEMP_WARN;
    at(4.0);
    UT_EQ(B.mce[1][2].fails, 3);
    UT_NEAR(B.mce[1][2].t_run, 3.0, 1e-9);
    UT_EQ(B.mce[0][0].fails, 0);
    UT_ASSERT(B.mce[0][0].t_run < 0.0);
}

static void t_messages(void)
{
    fcs_p2_t *p2 = &W.lane[0].fcs.p2;
    char want[160];
    size_t n;
    setup();
    p2->pbit = BIT_FAIL;
    p2->pbit_step = 1u;
    p2->pbit_fault = (azos_u16)FLT_PBIT_RAM;
    p2->n_faults = 1u;
    p2->faults[0].code = (azos_u16)FLT_PBIT_RAM;
    p2->faults[0].active = true;
    p2->faults[0].occurrences = 3u;
    p2->faults[0].last_frame = (azos_u32)(FCS_RATE_HZ * 5u / 2u); /* 2.5 s after P2 started */
    W.acts.u[3].ch[0].powered = true;
    W.acts.u[3].ch[0].state = HAL_MCE_ST_ENGAGED;
    at(1.5);
    n = bit_json_status(&B, &W, text, sizeof(text));
    UT_ASSERT(n > 0u && n == strlen(text));
    UT_ASSERT(strstr(text, "\"pbit\":{\"v\":\"FAIL\",\"step\":\"RAM\",\"fault\":2,\"runs\":1,\"fails\":1,\"t\":1.500}") != NULL);
    /* the simulator's view (n, t) and the flight software's own count and time (occ, last_s) */
    snprintf(want, sizeof(want),
             "{\"code\":2,\"detail\":0,\"active\":true,\"logged\":false,\"n\":1,\"t\":1.500,"
             "\"occ\":3,\"last_frame\":%u,\"last_s\":2.500}", (unsigned)(FCS_RATE_HZ * 5u / 2u));
    UT_ASSERT(strstr(text, want) != NULL);
    UT_ASSERT(strstr(text, "{\"id\":\"B\",\"run\":false") != NULL);
    UT_ASSERT(strstr(text, "\"bus\":[],\"kernel\":[]}") != NULL); /* no OS tables: no kernel records */
    UT_ASSERT(strstr(text, "{\"act\":\"tail\",\"ch\":[{\"state\":\"ENGAGED\",\"powered\":true") != NULL);
    UT_ASSERT(strstr(text, "{\"state\":\"OFF\",\"powered\":false") != NULL);
    /* a fault no longer in the flight software's table: its count and time are not known */
    p2->n_faults = 0u;
    (void)bit_json_status(&B, &W, text, sizeof(text));
    UT_ASSERT(strstr(text, "\"n\":1,\"t\":1.500,\"occ\":null,\"last_frame\":null,\"last_s\":null}") != NULL);
    p2->n_faults = 1u;
    /* too small: null, length 0 */
    UT_EQ(bit_json_status(&B, &W, text, 16u), 0);
    UT_ASSERT(strcmp(text, "null") == 0);

    n = bit_json_config(text, sizeof(text));
    UT_ASSERT(n > 0u);
    UT_ASSERT(strncmp(text, "{\"type\":\"bit_config\",\"fcs_faults\":[[1,\"PBIT CPU\"],[2,\"PBIT RAM\"]", 60u) == 0);
    UT_ASSERT(strstr(text, "[100,\"MCE CMD TIMEOUT\"]") != NULL);
    UT_ASSERT(strstr(text, "\"bus_tests\":[\"A429 parity rate\"") != NULL);
    UT_ASSERT(strstr(text, "\"FAULT\"") == NULL);
}

void suite_bit(void);
void suite_bit(void)
{
    static const ut_case_t cases[] = {
        { "power-up and initiated BIT runs", t_bit_runs },
        { "FCS fault activations", t_fault_activations },
        { "MCE BIT bits that come on", t_mce_bits },
        { "status and catalogue messages", t_messages },
    };
    (void)ut_run("BIT view", cases, UT_COUNT(cases));
}
