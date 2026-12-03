/**
 * @file mission.c
 * @brief Mission data loader of the simulator (see mission.h).
 */
#include "mission.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "commands.h"
#include "fms_path.h"
#include "pad_params.h"
#include "pad_sim.h"
#include "route_plan.h"

const char *const sim_fms_phase_names[FMS_PHASE_COUNT] = {
    "PREFLIGHT", "TAKEOFF", "CLIMB", "CRUISE", "DESCENT", "APPROACH", "LANDING", "LANDED", "GO_AROUND"
};

const char *const sim_route_stat_names[ROUTE_STAT_COUNT] = {
    "NONE", "OK", "PENDING", "CRC", "COUNT", "VALUE", "TYPE", "LAND", "LEG", "FINAL", "MISMATCH", "TERRAIN"
};

const char *const sim_wpt_type_names[HAL_WPT_COUNT] = { "flyby", "flyover", "hover", "land" };

/** Altitude word of a waypoint on the ground under it (a landing point picked on the map). */
static const char k_ground[] = "gnd";

/** Altitude word of `route addgeo` for no minimum safe altitude declared. */
static const char k_none[] = "none";

/** Fields of a waypoint in `route add`, `route addgeo` and `route load`; `route addgeo` may add
    the minimum safe altitude of the leg to the waypoint. */
enum { WF_N, WF_E, WF_ALT, WF_SPD, WF_TYPE, WF_COUNT, WF_MSA = WF_COUNT, WF_GEO_COUNT };

/** Human-readable reason for each route status. */
static const char *const k_reason[ROUTE_STAT_COUNT] = {
    "no route uploaded",
    "route loaded in every lane",
    "waiting for the other lanes to agree",
    "rejected: CRC mismatch (corrupted upload)",
    "rejected: no waypoint or too many waypoints",
    "rejected: value not finite or out of range",
    "rejected: unknown waypoint type",
    "rejected: the landing point must be the last waypoint, and only the last",
    "rejected: two waypoints closer than the shortest leg",
    "rejected: final approach leg too short",
    "rejected: the lanes hold different routes",
    "rejected: a leg below its minimum safe altitude",
};

/** Why the FMS mode is not engaged (fcs_fms_why_t): a name for the ground station and a text. */
const char *const sim_fms_why_names[FMS_WHY_COUNT] = { "", "route", "law", "nav", "coll", "cyclic", "pedals" };
static const char *const k_why_text[FMS_WHY_COUNT] = {
    "",
    "FMS not available",
    "control law not NORMAL",
    "no valid velocity or attitude",
    "collective out of the hold detent",
    "cyclic out of centre",
    "pedals out of centre",
};

static bool parse_num(const char *s, double *v)
{
    char *end = NULL;
    double x = strtod(s, &end);
    if (end == s || *end != '\0' || !isfinite(x)) return false;
    *v = x;
    return true;
}

static int parse_type(const char *s)
{
    int i;
    for (i = 0; i < (int)HAL_WPT_COUNT; i++) {
        if (strcmp(s, sim_wpt_type_names[i]) == 0) return i;
    }
    return -1;
}

/** Append one waypoint to the draft: fields north and east of the origin (m), or with geo
 *  latitude and longitude (deg WGS-84); then the altitude (above the origin elevation, or with
 *  geo above mean sea level; `gnd`: the ground under the point), the speed, optionally the type
 *  and, with geo, the minimum safe altitude of the leg (m above mean sea level, or `none`).
 *  false when the draft is full, the field count is wrong or a value does not parse. */
static bool add_wpt(world_t *w, char *const *f, int nf, bool geo)
{
    sim_route_t *r = &w->mis.draft;
    double a, b, alt, spd;
    int type = HAL_WPT_FLYBY;
    sim_wpt_t *p;
    int max = geo ? WF_GEO_COUNT : WF_COUNT;
    if (r->n >= HAL_ROUTE_MAX || nf < WF_TYPE || nf > max) return false;
    if (!parse_num(f[WF_N], &a) || !parse_num(f[WF_E], &b) || !parse_num(f[WF_SPD], &spd)) {
        return false;
    }
    if (geo && (fabs(a) > GEO_MAX_LAT_DEG || fabs(b) > GEO_MAX_LON_DEG)) return false;
    p = &r->wpt[r->n];
    memset(p, 0, sizeof(*p));
    if (geo) {
        p->lat = a;
        p->lon = b;
        world_geo_local(w, a, b, &p->n, &p->e);
    } else {
        p->n = a;
        p->e = b;
        world_geo_deg(w, a, b, &p->lat, &p->lon);
    }
    if (strcmp(f[WF_ALT], k_ground) == 0) {
        alt = world_ground(w, p->n, p->e); /* a point on the map: the ground there */
    } else if (!parse_num(f[WF_ALT], &alt)) {
        return false;
    } else {
        p->msl = geo;
    }
    if (nf > WF_TYPE) {
        type = parse_type(f[WF_TYPE]);
        if (type < 0) return false;
    }
    p->msa = NAN;
    if (nf > WF_MSA && strcmp(f[WF_MSA], k_none) != 0 && !parse_num(f[WF_MSA], &p->msa)) return false;
    p->alt = alt;
    p->spd = spd;
    p->type = (uint8_t)type;
    r->n++;
    return true;
}

/** The route's length from the aircraft and the part of it off the terrain grids, km (sampled
    every SIM_MISSION_TERRAIN_STEP_M). */
static void route_terrain(const world_t *w, const sim_route_t *r, double *km, double *off_km)
{
    double pn = w->heli.pos[AX_X], pe = w->heli.pos[AX_Y];
    double len = 0.0, off = 0.0;
    uint8_t k;
    for (k = 0; k < r->n && k < HAL_ROUTE_MAX; k++) {
        double dn = r->wpt[k].n - pn, de = r->wpt[k].e - pe;
        double L = hypot(dn, de);
        int steps = (int)ceil(L / SIM_MISSION_TERRAIN_STEP_M), s;
        if (steps < 1) steps = 1;
        for (s = 0; s < steps; s++) {
            double f = ((double)s + SIM_MISSION_TERRAIN_MID) / (double)steps; /* middle of each piece */
            if (!terrain_inside(&w->terrain, pn + f * dn, pe + f * de)) off += L / (double)steps;
        }
        len += L;
        pn = r->wpt[k].n;
        pe = r->wpt[k].e;
    }
    *km = len / SIM_MISSION_M_PER_KM;
    *off_km = off / SIM_MISSION_M_PER_KM;
}

/** Centimetres (or cm/s) of a value in metres (m/s), limited to what the field holds. */
static double scaled(double v, double lo, double hi)
{
    double c = round(v * SIM_MISSION_CM_PER_M);
    return (c < lo) ? lo : ((c > hi) ? hi : c);
}

/** Upload the draft to the lanes, with a new upload number and CRC: positions as WGS-84
    position codes, altitudes above mean sea level in cm, speeds in cm/s, the simulator's origin
    and the present field elevation as the route's reference point
    (docs/icd/avionics-buses.md section 3, route segments). With the terrain check on
    (`route terrain on`) every en-route leg carries its minimum safe altitude from the terrain
    grids (sim/route_plan.h), the landing point the go-around terrain minimum (none when the grids
    do not hold its area: the flight computers then say the go-around's terrain is not checked),
    and the route is not uploaded when the grids do not hold a leg's corridor: false. With it off,
    each waypoint carries the minimum declared with it, or none. */
static bool upload(world_t *w, uint8_t corrupt)
{
    world_mission_t *m = &w->mis;
    uint8_t k;
    route_plan(w, &m->draft, &m->plan);
    if (m->msa_on && m->draft.n > 0u && !m->plan.covered) {
        for (k = 0; k < m->plan.n && (m->plan.leg[k].land || m->plan.leg[k].has_msa); k++) {
        }
        world_event(w, "WARN",
                    "Route not uploaded: the terrain grids hold %.0f %% of the corridor of leg %u (%.0f km either side): "
                    "build the terrain along the route (terrain build), or switch the terrain check off (route terrain off)",
                    (k < m->plan.n) ? m->plan.leg[k].cover * SIM_MISSION_PERCENT : 0.0, (unsigned)k + 1u,
                    RPL_CORRIDOR_M / SIM_MISSION_M_PER_KM);
        return false;
    }
    m->up_plan = m->plan;
    m->next_id++;
    if (m->next_id == 0u) m->next_id = 1u;
    memset(&m->up, 0, sizeof(m->up));
    memset(&m->loc, 0, sizeof(m->loc));
    m->up.id = m->next_id;
    m->up.n = m->draft.n;
    m->up.ref.lat = world_geo_code(w->geo_lat);
    m->up.ref.lon = world_geo_code(w->geo_lon);
    m->up.ref_elev_cm = (int32_t)scaled(w->env.elev, SIM_MISSION_S32_MIN, SIM_MISSION_S32_MAX);
    m->loc.n = m->draft.n;
    m->loc.elev = w->env.elev;
    for (k = 0; k < m->draft.n && k < HAL_ROUTE_MAX; k++) {
        const sim_wpt_t *d = &m->draft.wpt[k];
        hal_wpt_t *u = &m->up.wpt[k];
        sim_wpt_t *l = &m->loc.wpt[k];
        double msl = d->msl ? d->alt : w->env.elev + d->alt;
        u->pos.lat = world_geo_code(d->lat);
        u->pos.lon = world_geo_code(d->lon);
        u->alt_cm = (int32_t)scaled(msl, SIM_MISSION_S32_MIN, SIM_MISSION_S32_MAX);
        double msa = d->msa; /* declared with the waypoint (route addgeo), or from the terrain */
        if (m->msa_on) {
            /* the landing point's is the go-around terrain minimum (HLR-FCS-343) */
            if (m->plan.leg[k].land) {
                msa = m->plan.ga_done ? m->plan.ga_msa : NAN;
            } else {
                msa = m->plan.leg[k].has_msa ? m->plan.leg[k].msa : NAN;
            }
        }
        u->msa_cm = isnan(msa) ? HAL_ROUTE_MSA_NONE
                               : (int32_t)scaled(msa, SIM_MISSION_S32_MIN + 1.0, SIM_MISSION_S32_MAX);
        u->spd_cms = (uint16_t)scaled(d->spd, 0.0, SIM_MISSION_U16_MAX);
        u->type = d->type;
        *l = *d;
        l->alt = msl - w->env.elev;
        l->msl = false;
        l->msa = msa;
    }
    m->up.crc = fcs_fms_route_crc(&m->up);
    /* the obstacle list goes with the route, under the same upload number and origin elevation */
    sim_obstacles_upload(w, &m->obst_up, m->up.id, w->env.elev);
    m->uploaded = true;
    m->corrupt = corrupt;
    m->obst_corrupt = 0u;
    world_event(w, corrupt ? "WARN" : "INFO", "Route %u uploaded: %u waypoints, %u obstacles, origin elevation %.0f m%s",
                (unsigned)m->up.id, (unsigned)m->up.n, (unsigned)m->obst_up.n, w->env.elev,
                corrupt ? " (CRC corrupted)" : "");
    route_terrain(w, &m->loc, &m->terrain_km, &m->terrain_off_km);
    if (m->terrain_off_km * SIM_MISSION_M_PER_KM >= SIM_MISSION_TERRAIN_STEP_M) {
        world_event(w, "INFO",
                    "Route %u: %.0f of %.0f km off the simulator's terrain grids (there the nearest grid edge's height, "
                    "or the IG's ground while it is connected); tools/build_terrain.py --route makes grids along it "
                    "(the MISSION tab gives the command)",
                    (unsigned)m->up.id, m->terrain_off_km, m->terrain_km);
    }
    if (m->msa_on && m->plan.worst >= 0) {
        const plan_leg_t *L = &m->plan.leg[m->plan.worst];
        world_event(w, "WARN",
                    "Route %u: leg %d is %.0f m below its minimum safe altitude %.0f m (terrain %.0f m + %.0f m): "
                    "the flight computers will refuse it",
                    (unsigned)m->up.id, m->plan.worst + 1, m->plan.short_m, L->msa, L->terrain, L->clearance);
    }
    return true;
}

bool sim_mission_command(world_t *w, char **tok, int n)
{
    world_mission_t *m = &w->mis;
    const int arg = SIM_MISSION_ARG;
    if (n < arg) return false;
    if (strcmp(tok[1], "clear") == 0 && n == arg) {
        memset(&m->draft, 0, sizeof(m->draft));
        return true;
    }
    if (strcmp(tok[1], "add") == 0) {
        return add_wpt(w, &tok[arg], n - arg, false);
    }
    if (strcmp(tok[1], "addgeo") == 0) {
        return add_wpt(w, &tok[arg], n - arg, true);
    }
    if ((strcmp(tok[1], "activate") == 0 || strcmp(tok[1], "upload") == 0) && n == arg) {
        return upload(w, 0u);
    }
    if (strcmp(tok[1], "terrain") == 0 && n == arg + 1 &&
        (strcmp(tok[arg], "on") == 0 || strcmp(tok[arg], "off") == 0)) {
        m->msa_on = strcmp(tok[arg], "on") == 0;
        world_event(w, "INFO", m->msa_on ? "Routes are uploaded with the minimum safe altitude of every leg"
                                         : "Routes are uploaded without minimum safe altitudes (terrain check off)");
        return true;
    }
    if (strcmp(tok[1], "plan") == 0 && (n == arg || n == arg + 1)) {
        double token = 0.0;
        if (n == arg + 1 && (!parse_num(tok[arg], &token) || token < 0.0 || token > SIM_MISSION_U32_MAX)) return false;
        m->plan.token = (uint32_t)token;
        route_plan(w, &m->draft, &m->plan);
        return true;
    }
    if (strcmp(tok[1], "engage") == 0 && (n == arg || (n == arg + 1 && strcmp(tok[arg], "now") == 0))) {
        /* With the game controller in use, its lever goes to the hold detent first, as triangle
           does, and the FMS button follows once the flight computers' lever filter has settled
           ("route engage now"), so that one ENGAGE is enough; the lever stays there and the FMS
           takes the collective from there. */
        if (n == arg && pad_sim_active() && fabs(w->ck.coll - PAD_LEVER_DETENT) > SIM_MISSION_DETENT_TOL) {
            pad_sim_lever(w, PAD_LEVER_DETENT);
            return world_schedule(w, world_time(w) + SIM_MISSION_ENGAGE_DELAY_S, true, "route engage now");
        }
        world_button(w, HAL_BTN_FMS);
        return true;
    }
    if (strcmp(tok[1], "corrupt") == 0 && (n == arg || n == arg + 1)) {
        uint8_t bits = (uint8_t)((1u << HAL_LANES) - 1u);
        if (n == arg + 1) {
            const char *lane = tok[arg];
            if (strlen(lane) != 1u || lane[0] < 'A' || lane[0] >= (char)('A' + HAL_LANES)) return false;
            bits = (uint8_t)(1u << (lane[0] - 'A'));
        }
        return upload(w, bits);
    }
    if (strcmp(tok[1], "load") == 0 && n > arg) {
        sim_route_t keep = m->draft;
        int i;
        memset(&m->draft, 0, sizeof(m->draft));
        for (i = arg; i < n; i++) {
            char buf[SIM_MISSION_WPT_TEXT];
            char *f[WF_COUNT + 1];
            int k = 0;
            char *s;
            snprintf(buf, sizeof(buf), "%s", tok[i]);
            s = buf;
            f[k++] = s;
            for (; *s != '\0' && k <= WF_COUNT; s++) {
                if (*s == ',') {
                    *s = '\0';
                    f[k++] = s + 1;
                }
            }
            if (!add_wpt(w, f, k, false)) {
                m->draft = keep;
                return false;
            }
        }
        return upload(w, 0u);
    }
    return false;
}

size_t sim_mission_json(const world_t *w, char *out, size_t size)
{
    uint8_t src = world_fcs_lane(w);
    const sim_lane_t *SL = &w->lane[src];
    bool ok = SL->tlm_ok && SL->run == LP_RUNNING;
    const fcs_fms_tlm_t *t = &SL->tlm.fcs.fms;
    const world_mission_t *m = &w->mis;
    size_t k = 0;
    uint8_t i;
    uint8_t st = ok ? t->route_stat : 0u;
    char reason[SIM_MISSION_REASON_MAX];

#define PUT(...)                                                                         \
    do {                                                                                 \
        int r_ = snprintf(out + k, (k < size) ? size - k : 0u, __VA_ARGS__);             \
        if (r_ > 0) k += (size_t)r_;                                                     \
    } while (0)

    if (size == 0u) return 0u;
    out[0] = '\0';
    if (st >= ROUTE_STAT_COUNT) st = 0u;
    if (st == ROUTE_E_TERRAIN && m->uploaded && t->bad < m->loc.n) {
        /* the leg, what it is flown or entered at, the minimum, and the terrain when the plan has it */
        const sim_wpt_t *p = &m->loc.wpt[t->bad];
        const plan_leg_t *L = &m->up_plan.leg[t->bad];
        double level = p->alt + m->loc.elev;
        double entry = (t->bad > 0u) ? m->loc.wpt[t->bad - 1u].alt + m->loc.elev : level;
        int at = snprintf(reason, sizeof(reason), "rejected: leg %u at %.0f m is below its minimum safe altitude %.0f m",
                          (unsigned)t->bad + 1u, (entry < level) ? entry : level, p->msa);
        if (at > 0 && (size_t)at < sizeof(reason) && m->up_plan.valid && L->has_msa) {
            snprintf(reason + at, sizeof(reason) - (size_t)at, " (terrain %.0f m + %.0f m)", L->terrain, L->clearance);
        }
    } else if (st >= ROUTE_E_VALUE && st <= ROUTE_E_FINAL && st != ROUTE_E_MISMATCH) {
        snprintf(reason, sizeof(reason), "%s (waypoint %u)", k_reason[st], (unsigned)t->bad + 1u);
    } else {
        snprintf(reason, sizeof(reason), "%s", k_reason[st]);
    }
    PUT("{\"phase\":\"%s\",\"route\":\"%s\",\"reason\":\"%s\",\"route_id\":%u,\"leg\":%u,\"n\":%u,",
        ok && t->phase < FMS_PHASE_COUNT ? sim_fms_phase_names[t->phase] : "---", sim_route_stat_names[st], reason,
        ok ? (unsigned)t->route_id : 0u, ok ? (unsigned)t->leg : 0u, ok ? (unsigned)t->n_wpt : 0u);
    PUT("\"engaged\":%s,\"avail\":%s,\"oei\":%s,\"turn\":%s,\"gates\":%s,\"unstable\":%s,\"hold\":%s,\"fix\":%s,",
        (ok && (t->flags & FMS_F_ENGAGED)) ? "true" : "false", (ok && (t->flags & FMS_F_AVAIL)) ? "true" : "false",
        (ok && (t->flags & FMS_F_OEI)) ? "true" : "false", (ok && (t->flags & FMS_F_TURN)) ? "true" : "false",
        (ok && (t->flags & FMS_F_GATES)) ? "true" : "false", (ok && (t->flags & FMS_F_UNSTABLE)) ? "true" : "false",
        (ok && (t->flags & FMS_F_HOLD)) ? "true" : "false", (ok && (t->flags & FMS_F_FIX)) ? "true" : "false");
    {
        uint8_t why = (ok && t->why < FMS_WHY_COUNT) ? t->why : (uint8_t)FMS_WHY_NONE;
        char wtext[SIM_MISSION_REASON_MAX];
        if (why == FMS_WHY_ROUTE && st != ROUTE_OK) {
            snprintf(wtext, sizeof(wtext), "%s", reason); /* the route state in words */
        } else if (why == FMS_WHY_ROUTE) {
            snprintf(wtext, sizeof(wtext), "%s (on the ground: rotor not running, or the mission is over)",
                     k_why_text[why]);
        } else {
            snprintf(wtext, sizeof(wtext), "%s", k_why_text[why]);
        }
        PUT("\"why\":\"%s\",\"why_text\":\"%s\",", sim_fms_why_names[why], wtext);
    }
    PUT("\"go_arounds\":%u,\"dtg\":%.0f,\"eta\":%.0f,\"xte\":%.1f,\"alt_tgt\":%.1f,\"alt_dev\":%.1f,"
        "\"spd_tgt\":%.1f,\"wpt_dist\":%.0f,\"crs\":%.1f,\"tod\":%.0f,",
        ok ? (unsigned)t->go_arounds : 0u, ok ? t->dtg : 0.0, ok ? t->eta : 0.0, ok ? t->xte : 0.0,
        ok ? t->alt_tgt : 0.0, ok ? t->path_dev : 0.0, ok ? t->spd_tgt : 0.0, ok ? t->wpt_dist : 0.0,
        ok ? fmod((double)t->crs * SIM_MISSION_R2D + SIM_MISSION_DEG_TURN, SIM_MISSION_DEG_TURN) : 0.0, ok ? t->tod : 0.0);
    PUT("\"draft\":%u,\"uploaded\":", (unsigned)m->draft.n);
    if (m->uploaded) {
        PUT("{\"id\":%u,\"elev\":%.1f,\"crc\":\"%08x\",\"ref\":{\"lat\":%.7f,\"lon\":%.7f},"
            "\"obst\":{\"id\":%u,\"n\":%u,\"crc\":\"%08x\"},\"wpts\":[",
            (unsigned)m->up.id, m->loc.elev, (unsigned)m->up.crc, w->geo_lat, w->geo_lon, (unsigned)m->obst_up.id,
            (unsigned)m->obst_up.n, (unsigned)m->obst_up.crc);
        for (i = 0; i < m->loc.n && i < HAL_ROUTE_MAX; i++) {
            const sim_wpt_t *p = &m->loc.wpt[i];
            PUT("%s{\"n\":%.1f,\"e\":%.1f,\"alt\":%.1f,\"spd\":%.1f,\"type\":\"%s\",\"lat\":%.7f,\"lon\":%.7f,"
                "\"alt_msl\":%.1f,\"msa\":",
                i ? "," : "", p->n, p->e, p->alt, p->spd, p->type < HAL_WPT_COUNT ? sim_wpt_type_names[p->type] : "?",
                p->lat, p->lon, p->alt + m->loc.elev);
            if (isnan(p->msa)) {
                PUT("null}");
            } else {
                PUT("%.1f}", p->msa);
            }
        }
        PUT("],\"terrain\":{\"km\":%.1f,\"off_km\":%.1f}}", m->terrain_km, m->terrain_off_km);
    } else {
        PUT("null");
    }
    PUT(",\"terrain_check\":%s,\"msa\":", m->msa_on ? "true" : "false");
    if (ok && (t->flags2 & FMS_F2_MSA) != 0u) {
        PUT("{\"leg\":%.0f,\"min\":%.0f,\"below\":%s}", t->msa, t->min_alt,
            (t->flags2 & FMS_F2_BELOW_MSA) != 0u ? "true" : "false");
    } else {
        PUT("null");
    }
    /* the go-around flown: its racetrack, or straight ahead, and whether its terrain was checked */
    PUT(",\"go_around\":");
    if (ok && t->phase == (uint8_t)FMS_GO_AROUND) {
        bool straight = (t->flags2 & FMS_F2_GA_STRAIGHT) != 0u;
        PUT("{\"way\":\"%s\",\"near\":%s,\"terrain\":%s}",
            straight ? "straight" : ((t->flags2 & FMS_F2_GA_LEFT) != 0u ? "left" : "right"),
            (!straight && (t->flags2 & FMS_F2_GA_NEAR) != 0u) ? "true" : "false",
            (t->flags2 & FMS_F2_GA_NO_TERR) != 0u ? "false" : "true");
    } else {
        PUT("null");
    }
    PUT(",\"fuel\":");
    if (ok && (t->flags2 & FMS_F2_FUEL) != 0u) {
        PUT("{\"dest\":%.1f,\"reserve\":%.1f,\"low\":%s}", t->fuel_dest, t->fuel_res,
            (t->flags2 & FMS_F2_FUEL_LOW) != 0u ? "true" : "false");
    } else {
        PUT("null");
    }
    PUT(",\"plan\":");
    if (k < size) k += route_plan_json(&m->plan, out + k, size - k);
    PUT(",\"terrain_job\":");
    if (k < size) k += terrain_job_json(&w->tj, out + k, size - k);
    PUT(",\"fms\":");
    if (k < size) k += sim_fms_path_json(w, src, out + k, size - k); /* the planned path (fms_path.c) */
    PUT(",\"sensed\":");
    if (k < size) k += sim_vision_sensed_json(w, src, out + k, size - k); /* kept by the lanes (vision_unit.c) */
    PUT("}");
#undef PUT
    if (k >= size) {
        k = size - 1u;
        out[k] = '\0';
    }
    return k;
}

const char *sim_fms_why_text(uint8_t why)
{
    return (why < (uint8_t)FMS_WHY_COUNT) ? k_why_text[why] : "";
}
