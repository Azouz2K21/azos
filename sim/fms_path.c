/**
 * @file fms_path.c
 * @brief The flight management's planned path in the simulator status.
 *
 * The flight computers send their path PLN_TLM_PAGE points at a time, each page for
 * PLN_TLM_HOLD_MS (fcs_fms_path.c). This file keeps the pages of the present path (known by its
 * CRC and point count) and, once it has seen all of them, writes the whole path in the mission
 * status, with the plan state and the planner's settings for the ground station's MISSION map.
 */
#include "fms_path.h"

#include <stdio.h>
#include <string.h>

#include "mission.h"

const char *const sim_path_state_names[PATH_STATE_COUNT] = { "OFF", "PLANNING", "READY", "FAILED", "HOLD" };
const char *const sim_plan_err_names[PLN_E_COUNT] = { "NONE", "GOAL", "NO_PATH", "FULL", "WORK" };

/** Path flags in the order of their bits (PLN_F_*), as written in the status. */
static const char *const k_flag_names[] = { "start", "avoid", "climb", "hold", "final", "steep", "slow" };

/** Pages of the path being gathered, and the last complete path. */
static struct {
    uint32_t crc;                  /**< CRC of the path being gathered. */
    uint32_t route;                /**< Upload number of its route. */
    uint8_t n;                     /**< Its points. */
    uint32_t seen;                 /**< Pages seen, bit per page. */
    fcs_plan_pt_t pt[PLN_PATH_MAX]; /**< Its points so far. */
    bool done;                     /**< done_pt holds a complete path. */
    uint32_t done_crc;             /**< Its CRC. */
    uint32_t done_route;           /**< Upload number of its route. */
    uint8_t done_n;                /**< Its points. */
    fcs_plan_pt_t done_pt[PLN_PATH_MAX]; /**< Its points. */
} g_fp;

/** Take the page of one telemetry frame. */
static void take_page(const fcs_fms_tlm_t *t)
{
    uint32_t pages = ((uint32_t)t->path_n + PLN_TLM_PAGE - 1u) / PLN_TLM_PAGE;
    uint32_t all;
    uint32_t i;
    if (t->path_crc != g_fp.crc || t->path_n != g_fp.n || t->route_id != g_fp.route) {
        g_fp.crc = t->path_crc;
        g_fp.route = t->route_id;
        g_fp.n = (t->path_n > PLN_PATH_MAX) ? (uint8_t)PLN_PATH_MAX : t->path_n;
        g_fp.seen = 0u;
    }
    if (g_fp.n == 0u || (uint32_t)t->page >= pages) return;
    for (i = 0u; i < PLN_TLM_PAGE; i++) {
        uint32_t k = (uint32_t)t->page * PLN_TLM_PAGE + i;
        if (k < g_fp.n) g_fp.pt[k] = t->pg[i];
    }
    g_fp.seen |= 1u << t->page;
    all = (pages >= 32u) ? 0xFFFFFFFFu : ((1u << pages) - 1u); /* rules: allow MAGIC -- bits of a 32-bit word */
    if ((g_fp.seen & all) == all) {
        g_fp.done = true;
        g_fp.done_crc = g_fp.crc;
        g_fp.done_route = g_fp.route;
        g_fp.done_n = g_fp.n;
        memcpy(g_fp.done_pt, g_fp.pt, sizeof(g_fp.pt));
    }
}

size_t sim_fms_path_json(const world_t *w, uint8_t lane, char *out, size_t size)
{
    const sim_lane_t *L = &w->lane[(lane < HAL_LANES) ? lane : 0u];
    bool ok = L->tlm_ok && L->run == LP_RUNNING;
    const fcs_fms_tlm_t *t = &L->tlm.fcs.fms;
    uint8_t st = ok ? t->path_state : (uint8_t)PATH_OFF;
    uint8_t er = ok ? t->plan_err : (uint8_t)PLN_E_NONE;
    size_t k = 0u;
    uint8_t i, b;

#define PUT(...)                                                                         \
    do {                                                                                 \
        int r_ = snprintf(out + k, (k < size) ? size - k : 0u, __VA_ARGS__);             \
        if (r_ > 0) k += (size_t)r_;                                                     \
    } while (0)

    if (size == 0u) return 0u;
    out[0] = '\0';
    if (ok) take_page(t);
    if (st >= PATH_STATE_COUNT) st = (uint8_t)PATH_OFF;
    if (er >= PLN_E_COUNT) er = (uint8_t)PLN_E_NONE;
    PUT("{\"plan\":\"%s\",\"plan_err\":\"%s\",\"path_leg\":%u,\"path_n\":%u,\"path_crc\":\"%08x\",\"obst_n\":%u,"
        "\"prox\":%u,\"path\":",
        sim_path_state_names[st], sim_plan_err_names[er], ok ? (unsigned)t->path_leg : 0u,
        ok ? (unsigned)t->path_n : 0u, ok ? (unsigned)t->path_crc : 0u, ok ? (unsigned)t->obst_n : 0u,
        ok ? (unsigned)t->prox : 0u);
    if (ok && g_fp.done && g_fp.done_crc == t->path_crc && g_fp.done_n == t->path_n && t->path_n > 0u) {
        PUT("[");
        for (i = 0u; i < g_fp.done_n; i++) {
            const fcs_plan_pt_t *p = &g_fp.done_pt[i];
            PUT("%s{\"n\":%.1f,\"e\":%.1f,\"alt\":%.1f,\"spd\":%.1f,\"type\":\"%s\",\"wpt\":%u,\"flags\":[", i ? "," : "",
                (double)p->n, (double)p->e, (double)p->alt, (double)p->spd,
                p->type < HAL_WPT_COUNT ? sim_wpt_type_names[p->type] : "?", (unsigned)p->wpt);
            for (b = 0u; b < (uint8_t)(sizeof(k_flag_names) / sizeof(k_flag_names[0])); b++) {
                if ((p->flags & (1u << b)) != 0u) PUT("%s\"%s\"", (p->flags & ((1u << b) - 1u)) ? "," : "", k_flag_names[b]);
            }
            PUT("]}");
        }
        PUT("]");
    } else {
        PUT("null");
    }
    PUT(",\"plan_cfg\":{\"margin_m\":%.1f,\"vclear_m\":%.1f,\"climb_max_m\":%.1f,\"avoid_spd\":%.1f,"
        "\"land_clear_m\":%.1f,\"prox_m\":%.1f,\"roof_solid\":true}}",
        (double)PLN_MARGIN, (double)PLN_V_CLR, (double)PLN_ALT_MAX, (double)PLN_AVOID_SPD, (double)PLN_MARGIN,
        (double)PLN_PROX_D);
#undef PUT
    if (k >= size) {
        k = size - 1u;
        out[k] = '\0';
    }
    return k;
}

bool sim_fms_path_points(const world_t *w, uint8_t lane, const fcs_plan_pt_t **pt, uint8_t *n, uint32_t *crc, bool *current)
{
    const sim_lane_t *L = &w->lane[(lane < HAL_LANES) ? lane : 0u];
    const fcs_fms_tlm_t *t = &L->tlm.fcs.fms;
    if (!L->tlm_ok || L->run != LP_RUNNING || t->path_state == (uint8_t)PATH_OFF || t->route_id == 0u) return false;
    take_page(t);
    if (!g_fp.done || g_fp.done_n == 0u || g_fp.done_route != t->route_id) return false; /* none yet of this route */
    *pt = g_fp.done_pt;
    *n = g_fp.done_n;
    *crc = g_fp.done_crc;
    *current = (g_fp.done_crc == t->path_crc) && (g_fp.done_n == t->path_n) && (t->path_state != (uint8_t)PATH_PLANNING);
    return true;
}
