/**
 * @file bit_json.c
 * @brief Built-in-test view of the lanes for the ground station (see bit_json.h). Test
 *        equipment, host only: reads the simulated lanes and MCE channels, changes nothing.
 */
#include "bit_json.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "bus_params.h"
#include "busmon.h"
#include "commands.h"
#include "fcs_internal.h"

/** Number of elements of an array. */
#define N_OF(a) (sizeof(a) / sizeof((a)[0]))

/** Power-up BIT steps, in the order of fcs_bit.c (PB_*). */
static const char *const k_pbit_step[] = { "CPU", "RAM", "ROM", "CONFIG", "NVM", "WDG", "IO", "CCDL", "SENSORS", "DONE" };
/** Initiated BIT steps, in the order of fcs_bit.c (IB_*). */
static const char *const k_ibit_step[] = { "PRESSURE", "STROKE", "CHANNELS", "ENGAGE", "MEMORY", "DONE" };
/** fcs_bit_status_t names. */
static const char *const k_bit[] = { "IDLE", "RUNNING", "PASS", "FAIL" };

/** Bus CBIT fault codes and the test that reports each. */
static const struct {
    uint16_t code; /**< BP_FLT_CB_*. */
    uint8_t test;  /**< BP_CB_*. */
} k_bus_code[] = {
    { BP_FLT_CB_A429_PARITY, BP_CB_A429_PARITY }, { BP_FLT_CB_A429_SSM, BP_CB_A429_SSM },
    { BP_FLT_CB_A429_REFRESH, BP_CB_A429_REFRESH }, { BP_FLT_CB_A429_WRAP, BP_CB_A429_WRAP },
    { BP_FLT_CB_CAN_PASSIVE, BP_CB_CAN_STATE }, { BP_FLT_CB_CAN_BUSOFF, BP_CB_CAN_STATE },
    { BP_FLT_CB_CAN_E2E, BP_CB_CAN_E2E }, { BP_FLT_CB_CAN_REFRESH, BP_CB_CAN_REFRESH },
    { BP_FLT_CB_CAN_LOAD, BP_CB_CAN_LOAD }, { BP_FLT_CB_CAN_WRAP, BP_CB_CAN_WRAP },
    { BP_FLT_CB_CCDL, BP_CB_CCDL }, { BP_FLT_CB_IMU, BP_CB_SPI_IMU }, { BP_FLT_CB_AIN, BP_CB_SPI_AIN },
    { BP_FLT_CB_MAG, BP_CB_SPI_MAG }, { BP_FLT_CB_I2C, BP_CB_I2C },
    { BP_FLT_CB_TEMP_WARN, BP_CB_BRD_TEMP }, { BP_FLT_CB_TEMP_FAIL, BP_CB_BRD_TEMP },
    { BP_FLT_CB_VOLT_WARN, BP_CB_BRD_POWER }, { BP_FLT_CB_VOLT_FAIL, BP_CB_BRD_POWER },
    { BP_FLT_CB_CUR_WARN, BP_CB_BRD_POWER }, { BP_FLT_CB_CUR_FAIL, BP_CB_BRD_POWER },
    { BP_FLT_CB_NVM, BP_CB_NVM_CRC },
};

/** Bounded text writer. */
typedef struct {
    char *buf;  /**< Text. */
    size_t n;   /**< Length so far. */
    size_t cap; /**< Size of buf. */
    bool full;  /**< Something did not fit. */
} bw_t;

static void bw(bw_t *w, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (w->full) return;
    va_start(ap, fmt);
    k = vsnprintf(w->buf + w->n, w->cap - w->n, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= w->cap - w->n) {
        w->full = true;
        return;
    }
    w->n += (size_t)k;
}

/** A JSON string (quotes and backslashes escaped, control characters dropped). */
static void bw_str(bw_t *w, const char *s)
{
    bw(w, "\"");
    for (; s != NULL && *s != '\0'; s++) {
        if (*s == '"' || *s == '\\') {
            bw(w, "\\%c", *s);
        } else if ((unsigned char)*s >= (unsigned char)' ') {
            bw(w, "%c", *s);
        }
    }
    bw(w, "\"");
}

/** A time in seconds, or null when negative (not yet). */
static void bw_time(bw_t *w, double t)
{
    if (t < 0.0) {
        bw(w, "null");
    } else {
        bw(w, "%.3f", t);
    }
}

static const char *pick(const char *const *names, size_t n, unsigned i)
{
    return (i < n) ? names[i] : "?";
}

static bool lane_running(const sim_lane_t *L)
{
    return L->powered && (L->run == LP_RUNNING);
}

void bit_track_init(bit_track_t *b)
{
    unsigned i, k;
    memset(b, 0, sizeof(*b));
    for (i = 0; i < HAL_LANES; i++) {
        b->lane[i].pbit.t = -1.0;
        b->lane[i].ibit.t = -1.0;
        b->lane[i].cbit_t = -1.0;
    }
    for (i = 0; i < ACT_N; i++) {
        for (k = 0; k < ACT_CH; k++) {
            b->mce[i][k].t_fail = -1.0;
            b->mce[i][k].t_run = -1.0;
        }
    }
}

/** A BIT status seen: a change to PASS or FAIL is a completed run. */
static void run_seen(bit_run_t *r, uint8_t now, double t)
{
    if ((now != r->last) && ((now == (uint8_t)BIT_PASS) || (now == (uint8_t)BIT_FAIL))) {
        r->runs++;
        if (now == (uint8_t)BIT_FAIL) r->fails++;
        r->t = t;
    }
    r->last = now;
}

/** The tracked fault with this code and detail; added when absent and there is room (else NULL). */
static bit_fault_t *fault_of(bit_lane_t *T, uint16_t code, uint8_t detail)
{
    unsigned i;
    bit_fault_t *f;
    for (i = 0; i < T->n; i++) {
        if (T->f[i].code == code && T->f[i].detail == detail) return &T->f[i];
    }
    if (T->n >= BIT_FAULTS_MAX) return NULL;
    f = &T->f[T->n++];
    memset(f, 0, sizeof(*f));
    f->code = code;
    f->detail = detail;
    return f;
}

static void lane_step(bit_lane_t *T, const sim_lane_t *L, double t)
{
    const fcs_p2_t *p2 = &L->fcs.p2;
    azos_process_stats_t ps;
    unsigned i;
    if (!lane_running(L)) {
        for (i = 0; i < T->n; i++) T->f[i].active = false;
        return;
    }
    if (L->boots != T->boots) {
        /* a new boot: a new fault table, and the BITs start again */
        T->boots = L->boots;
        T->pbit.last = (uint8_t)BIT_IDLE;
        T->ibit.last = (uint8_t)BIT_IDLE;
        for (i = 0; i < T->n; i++) {
            T->f[i].active = false;
            T->f[i].logged = false;
        }
    }
    run_seen(&T->pbit, (uint8_t)p2->pbit, t);
    run_seen(&T->ibit, (uint8_t)p2->ibit, t);
    memset(&ps, 0, sizeof(ps));
    if (azos_process_stats(&L->os, (azos_u8)PROC_CBIT, &ps) == AZOS_OK && ps.releases != T->cbit_runs) {
        T->cbit_runs = ps.releases;
        T->cbit_t = t;
    }
    for (i = 0; i < p2->n_faults && i < FCS_FAULTS_MAX; i++) {
        const fcs_fault_entry_t *e = &p2->faults[i];
        bit_fault_t *f = (e->active || e->logged) ? fault_of(T, e->code, e->detail) : NULL;
        if (f == NULL) continue;
        /* an activation; a fault set and cleared within one frame shows only as newly logged */
        if ((e->active && !f->active) || (e->logged && !f->logged && !e->active)) {
            f->n++;
            f->t = t;
        }
        f->active = e->active;
        f->logged = e->logged;
    }
}

void bit_track_step(bit_track_t *b, const world_t *w)
{
    double t = world_time(w);
    unsigned i, k;
    for (i = 0; i < HAL_LANES; i++) lane_step(&b->lane[i], &w->lane[i], t);
    for (i = 0; i < ACT_N; i++) {
        for (k = 0; k < ACT_CH; k++) {
            const mce_chan_t *c = &w->acts.u[i].ch[k];
            bit_chan_t *m = &b->mce[i][k];
            uint32_t on = c->bit & ~m->bit;
            if (on != 0u) {
                for (; on != 0u; on &= on - 1u) m->fails++;
                m->t_fail = t;
            }
            m->bit = c->bit;
            if (c->powered && c->seq != m->seq) {
                m->seq = c->seq;
                m->t_run = t;
            }
        }
    }
}

/** BIT test (BP_CB_*) that reports a bus fault code, or BP_CB_N for none. */
static uint8_t bus_test(uint16_t code)
{
    size_t i;
    for (i = 0; i < N_OF(k_bus_code); i++) {
        if (k_bus_code[i].code == code) return k_bus_code[i].test;
    }
    return (uint8_t)BP_CB_N;
}

/** Records of the kernel CBIT faults (AZOS_FLT_CBIT_RAM onwards, one per test, in test order) in
    the lane's RAM and NVM fault logs: how many, and the newest. */
static void kernel_json(bw_t *j, const sim_lane_t *L)
{
    const azos_t *os = &L->os;
    azos_fault_status_t fs;
    unsigned k, n = 0;
    bw(j, ",\"kernel\":[");
    if (!L->powered || L->run == LP_OFF || os->cfg == NULL || azos_state(os) == AZOS_STATE_UNINIT) {
        bw(j, "]");
        return;
    }
    memset(&fs, 0, sizeof(fs));
    (void)azos_fault_status(os, &fs);
    for (k = 0; k < (unsigned)AZOS_CBIT_COUNT; k++) {
        azos_u16 code = (azos_u16)((unsigned)AZOS_FLT_CBIT_RAM + k);
        azos_fault_record_t r, last;
        unsigned ram = 0, nvm = 0;
        azos_u32 i;
        bool have = false;
        memset(&last, 0, sizeof(last));
        for (i = 0; i < fs.held; i++) {
            if (azos_fault_read(os, i, &r) == AZOS_OK && r.code == code) {
                if (!have) last = r; /* age 0 is the newest */
                have = true;
                ram++;
            }
        }
        for (i = 0; i < azos_fault_nvm_count(os); i++) {
            if (azos_fault_nvm_read(os, i, &r) == AZOS_OK && r.code == code) {
                if (!have) last = r;
                have = true;
                nvm++;
            }
        }
        if (!have) continue;
        bw(j, "%s{\"test\":%u,\"code\":%u,\"ram\":%u,\"nvm\":%u,\"t_us\":%llu,\"detail\":%ld}", n++ ? "," : "", k,
           (unsigned)code, ram, nvm, (unsigned long long)last.time_us, (long)last.detail);
    }
    bw(j, "]");
}

/** The flight software's own entry of an FCS fault in the P2 fault table, or NULL (not tracked
    in this boot, or dropped from the table). */
static const fcs_fault_entry_t *p2_entry(const fcs_p2_t *p2, uint16_t code, uint8_t detail)
{
    unsigned i;
    for (i = 0; i < p2->n_faults && i < FCS_FAULTS_MAX; i++) {
        if (p2->faults[i].code == code && p2->faults[i].detail == detail) return &p2->faults[i];
    }
    return NULL;
}

static void lane_json(bw_t *j, const bit_lane_t *T, const sim_lane_t *L, int lane)
{
    const fcs_p2_t *p2 = &L->fcs.p2;
    bool run = lane_running(L);
    const hal_sitl_drv_t *d = &L->io.drv;
    uint32_t held = (d->log_count < BP_FLT_LOG) ? d->log_count : BP_FLT_LOG;
    uint32_t k;
    unsigned i, n;
    const fcs_fault_entry_t *e;
    bw(j, "%s{\"id\":\"%c\",\"run\":%s,\"boots\":%u", lane ? "," : "", 'A' + lane, run ? "true" : "false",
       (unsigned)L->boots);
    bw(j, ",\"pbit\":{\"v\":\"%s\",\"step\":\"%s\",\"fault\":%u,\"runs\":%u,\"fails\":%u,\"t\":",
       run ? pick(k_bit, N_OF(k_bit), p2->pbit) : "---", pick(k_pbit_step, N_OF(k_pbit_step), p2->pbit_step),
       run ? (unsigned)p2->pbit_fault : 0u, (unsigned)T->pbit.runs, (unsigned)T->pbit.fails);
    bw_time(j, T->pbit.t);
    bw(j, "},\"ibit\":{\"v\":\"%s\",\"step\":\"%s\",\"progress\":%u,\"runs\":%u,\"fails\":%u,\"t\":",
       run ? pick(k_bit, N_OF(k_bit), p2->ibit) : "---", pick(k_ibit_step, N_OF(k_ibit_step), p2->ibit_step),
       run ? (unsigned)p2->ibit_progress : 0u, (unsigned)T->ibit.runs, (unsigned)T->ibit.fails);
    bw_time(j, T->ibit.t);
    bw(j, "},\"cbit\":{\"runs\":%u,\"t\":", (unsigned)T->cbit_runs);
    bw_time(j, T->cbit_t);
    bw(j, "},\"faults\":[");
    for (i = 0; i < T->n; i++) {
        const bit_fault_t *f = &T->f[i];
        bw(j, "%s{\"code\":%u,\"detail\":%u,\"active\":%s,\"logged\":%s,\"n\":%u,\"t\":", i ? "," : "",
           (unsigned)f->code, (unsigned)f->detail, f->active ? "true" : "false", f->logged ? "true" : "false",
           (unsigned)f->n);
        bw_time(j, (f->n > 0u) ? f->t : -1.0);
        /* the flight software's count and time (fcs_fault_entry_t), as in `maint <lane> status` */
        e = run ? p2_entry(p2, f->code, f->detail) : NULL;
        if (e != NULL) {
            bw(j, ",\"occ\":%u,\"last_frame\":%lu,\"last_s\":%.3f", (unsigned)e->occurrences,
               (unsigned long)e->last_frame, (double)e->last_frame / (double)FCS_RATE_HZ);
        } else {
            bw(j, ",\"occ\":null,\"last_frame\":null,\"last_s\":null");
        }
        bw(j, "}");
    }
    bw(j, "],\"bus\":[");
    /* the latest bus CBIT fault records, newest first */
    for (k = 0, n = 0; k < held && n < BIT_BUS_RECS; k++) {
        const hal_sitl_fault_t *f = &d->log[(d->log_head + BP_FLT_LOG - 1u - k) % BP_FLT_LOG];
        uint8_t test = bus_test(f->code);
        if (test >= BP_CB_N) continue;
        bw(j, "%s{\"test\":%u,\"code\":\"0x%04X\",\"name\":", n ? "," : "", (unsigned)test, (unsigned)f->code);
        bw_str(j, busmon_fault_name(f->code));
        bw(j, ",\"t_us\":%u,\"detail\":%u}", (unsigned)f->t_us, (unsigned)f->detail);
        n++;
    }
    bw(j, "]");
    kernel_json(j, L);
    bw(j, "}");
}

size_t bit_json_status(const bit_track_t *b, const world_t *w, char *buf, size_t cap)
{
    bw_t j = { buf, 0, cap, false };
    unsigned i, k;
    if (cap == 0u) return 0u;
    buf[0] = '\0';
    bw(&j, "{\"t\":%.3f,\"hw_us\":%u,\"lanes\":[", world_time(w), (unsigned)(uint32_t)w->us);
    for (i = 0; i < HAL_LANES; i++) lane_json(&j, &b->lane[i], &w->lane[i], (int)i);
    bw(&j, "],\"mce\":[");
    for (i = 0; i < ACT_N; i++) {
        bw(&j, "%s{\"act\":", i ? "," : "");
        bw_str(&j, sim_act_names[i]);
        bw(&j, ",\"ch\":[");
        for (k = 0; k < ACT_CH; k++) {
            const mce_chan_t *c = &w->acts.u[i].ch[k];
            const bit_chan_t *m = &b->mce[i][k];
            bw(&j, "%s{\"state\":\"%s\",\"powered\":%s,\"bits\":%u,\"fails\":%u,\"t_fail\":", k ? "," : "",
               c->powered ? pick(act_mce_state_names, N_OF(act_mce_state_names), c->state) : "OFF",
               c->powered ? "true" : "false", (unsigned)c->bit, (unsigned)m->fails);
            bw_time(&j, m->t_fail);
            bw(&j, ",\"t_run\":");
            bw_time(&j, m->t_run);
            bw(&j, "}");
        }
        bw(&j, "]}");
    }
    bw(&j, "]}");
    if (j.full) {
        (void)snprintf(buf, cap, "null");
        return 0u;
    }
    return j.n;
}

size_t bit_json_config(char *buf, size_t cap)
{
    bw_t j = { buf, 0, cap, false };
    unsigned c, n = 0;
    if (cap == 0u) return 0u;
    buf[0] = '\0';
    bw(&j, "{\"type\":\"bit_config\",\"fcs_faults\":[");
    for (c = 1; c < BIT_FCS_CODES; c++) {
        const char *name = fcs_fault_name((azos_u16)c);
        if (strcmp(name, "FAULT") == 0) continue; /* not a code */
        bw(&j, "%s[%u,", n++ ? "," : "", c);
        bw_str(&j, name);
        bw(&j, "]");
    }
    bw(&j, "],\"pbit_steps\":[");
    for (c = 0; c < N_OF(k_pbit_step); c++) {
        bw(&j, "%s", c ? "," : "");
        bw_str(&j, k_pbit_step[c]);
    }
    bw(&j, "],\"ibit_steps\":[");
    for (c = 0; c < N_OF(k_ibit_step); c++) {
        bw(&j, "%s", c ? "," : "");
        bw_str(&j, k_ibit_step[c]);
    }
    bw(&j, "],\"bus_tests\":[");
    for (c = 0; c < BP_CB_N; c++) {
        bw(&j, "%s", c ? "," : "");
        bw_str(&j, hal_sitl_cbit_name((uint8_t)c));
    }
    bw(&j, "]}");
    return j.full ? 0u : j.n;
}
