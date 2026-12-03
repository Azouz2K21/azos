/**
 * @file obstacles.c
 * @brief Obstacles of the simulated world (see obstacles.h). Design and test-equipment
 *        requirements TE-OBS-*: docs/design/obstacles.md.
 */
#include "obstacles.h"

#include <ctype.h>
#include <dirent.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#endif

#include "heli_params.h"
#include "ig_geo.h"
#include "obst_icd.h"
#include "phys_params.h"
#include "scenario.h"
#include "terrain_params.h"
#include "world.h"

#define OBS_N_OF(a) (sizeof(a) / sizeof((a)[0]))

/** Names of the shapes in commands, saved sets and the status message. */
static const char *const k_shape[OBS_SHAPE_COUNT] = { "block", "cyl", "wall", "roof", "wire" };
/** Names of the scenario checks and of their results. */
static const char *const k_check[OBS_CHECK_KIND_COUNT] = { "no_collision", "landed" };
static const char *const k_res[OBS_RES_COUNT] = { "WAIT", "PASS", "FAIL" };
/** Last word of a check that is not required yet. */
static const char k_pending[] = "pending";
/** Shape word of a channel (not an obstacle shape: it makes two walls and a roof). */
static const char k_channel[] = "channel";

/** Words of an obs command. */
enum { OW_VERB = 1, OW_ARG, OW_KEYS };
/** Words of a check. */
enum { CW_KIND = 0, CW_RADIUS, CW_LANDED_WORDS };

/* ---- Command arguments ------------------------------------------------------------------------ */

/** Keys of the key=value words. */
enum {
    K_N, K_E, K_LAT, K_LON, K_N1, K_E1, K_N2, K_E2, K_LAT1, K_LON1, K_LAT2, K_LON2, K_LEN, K_WID, K_R, K_HDG,
    K_HEIGHT, K_BASE, K_BOTTOM_MSL, K_TOP_MSL, K_THICK, K_GAP, K_ROOF, K_DN, K_DE, K_HIDDEN, K_DIA, K_COUNT
};
static const char *const k_keys[K_COUNT] = {
    "n", "e", "lat", "lon", "n1", "e1", "n2", "e2", "lat1", "lon1", "lat2", "lon2", "len", "wid", "r", "hdg",
    "height", "base", "bottom_msl", "top_msl", "thick", "gap", "roof", "dn", "de", "hidden", "dia"
};

#define KB(k) ((uint32_t)1u << (uint32_t)(k))
/** Groups of keys. */
#define KS_POS (KB(K_N) | KB(K_E) | KB(K_LAT) | KB(K_LON))
#define KS_ENDS (KB(K_N1) | KB(K_E1) | KB(K_N2) | KB(K_E2) | KB(K_LAT1) | KB(K_LON1) | KB(K_LAT2) | KB(K_LON2))
#define KS_HEIGHTS (KB(K_HEIGHT) | KB(K_BASE) | KB(K_BOTTOM_MSL) | KB(K_TOP_MSL))
#define KS_SHIFT (KB(K_DN) | KB(K_DE))

/** Keys each shape takes when it is added (a move also takes KS_SHIFT; for a wall KS_POS, len=
    and hdg=, which stretch and turn it about its middle; for a channel KS_POS). The last entry is
    a channel's. hidden=0|1: in the world, but not sent to the flight computers. */
static const uint32_t k_allowed[OBS_SHAPE_COUNT + 1] = {
    KS_POS | KB(K_LEN) | KB(K_WID) | KB(K_HDG) | KS_HEIGHTS | KB(K_HIDDEN),
    KS_POS | KB(K_R) | KS_HEIGHTS | KB(K_HIDDEN),
    KS_ENDS | KB(K_THICK) | KS_HEIGHTS | KB(K_HIDDEN),
    0u,
    KS_ENDS | KB(K_DIA) | KB(K_HEIGHT) | KB(K_TOP_MSL) | KB(K_HIDDEN),
    KS_ENDS | KB(K_GAP) | KB(K_THICK) | KB(K_ROOF) | KS_HEIGHTS | KB(K_HIDDEN),
};
/** Index of a channel's entry in k_allowed. */
#define OBS_ALLOWED_CHANNEL OBS_SHAPE_COUNT

/** Parsed key=value words. */
typedef struct {
    double v[K_COUNT];
    bool set[K_COUNT];
    uint32_t mask;
} args_t;

/** Parse key=value words; false on an unknown or repeated key or a value that is not a number.
    (TE-OBS-L01) */
static bool parse_args(char **tok, int n, args_t *a)
{
    int i, k;
    memset(a, 0, sizeof(*a));
    for (i = 0; i < n; i++) {
        const char *eq = strchr(tok[i], '=');
        char *end = NULL;
        size_t len;
        double v;
        if (eq == NULL) return false;
        len = (size_t)(eq - tok[i]);
        for (k = 0; k < K_COUNT; k++) {
            if (strlen(k_keys[k]) == len && strncmp(tok[i], k_keys[k], len) == 0) break;
        }
        if (k == K_COUNT || a->set[k]) return false;
        v = strtod(eq + 1, &end);
        if (end == eq + 1 || *end != '\0' || !isfinite(v)) return false;
        a->v[k] = v;
        a->set[k] = true;
        a->mask |= KB(k);
    }
    return true;
}

/** Some of the keys are set. (TE-OBS-L02) */
static bool any(const args_t *a, uint32_t keys)
{
    return (a->mask & keys) != 0u;
}

/** wrap360 shall return the angle in degrees wrapped into [0, 360). (TE-OBS-L03) */
static double wrap360(double deg)
{
    double h = fmod(fmod(deg, PHYS_DEG_REV) + PHYS_DEG_REV, PHYS_DEG_REV);
    return (h >= PHYS_DEG_REV) ? 0.0 : h;
}

/* ---- Place: latitude and longitude, the simulator frame and the ground ------------------------ */

/**
 * origin_of shall return the projection origin: the simulator's geo origin and its elevation. (TE-OBS-L04)
 */
static void origin_of(const world_t *w, ig_geo_origin_t *g)
{
    ig_geo_set_origin(g, w->geo_lat, w->geo_lon, w->geo_elev);
}

/**
 * to_geo shall convert north and east of the origin to latitude and longitude on the simulator's
 * azimuthal-equidistant projection. (TE-OBS-L05)
 */
static void to_geo(const world_t *w, double n, double e, double *lat, double *lon)
{
    ig_geo_origin_t g;
    origin_of(w, &g);
    ig_geo_to_geo(&g, n, e, lat, lon);
}

/**
 * Latitude and longitude to the simulator frame: the inverse of ig_geo_to_geo, with the
 * haversine for the angle (ig_geo_to_local's arc cosine loses 0.2 mm at 20 m, too coarse for
 * the collision checks).
 * TE-OBS-L06
 */
static void to_local(const world_t *w, double lat, double lon, double *n, double *e)
{
    ig_geo_origin_t g;
    double p1, p2, dl, sp, sl, a, ang, brg;
    origin_of(w, &g);
    p1 = g.lat * PHYS_D2R;
    p2 = lat * PHYS_D2R;
    dl = remainder(lon - g.lon, PHYS_DEG_REV) * PHYS_D2R;
    sp = sin((p2 - p1) * OBS_HALF);
    sl = sin(dl * OBS_HALF);
    a = fmin(sp * sp + cos(p1) * cos(p2) * sl * sl, 1.0);
    ang = atan2(sqrt(a), sqrt(1.0 - a)) / OBS_HALF;
    brg = atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl));
    *n = ang * g.radius * cos(brg);
    *e = ang * g.radius * sin(brg);
}

/** Corners of a footprint, in half lengths and half widths. */
static const double k_corner[][AX_H] = { { 1.0, 1.0 }, { 1.0, -1.0 }, { -1.0, 1.0 }, { -1.0, -1.0 } };

/**
 * Lowest ground under a footprint (its centre and corners), m above mean sea level: an obstacle
 * standing on the ground reaches down to it, so it does not float over a slope.
 * TE-OBS-L07
 */
static double ground_msl(const world_t *w, double n, double e, double hl, double hw, double hdg)
{
    double c = cos(hdg * PHYS_D2R), s = sin(hdg * PHYS_D2R);
    double g = world_ground(w, n, e);
    size_t i;
    for (i = 0u; i < OBS_N_OF(k_corner); i++) {
        double u = hl * k_corner[i][AX_X], v = hw * k_corner[i][AX_Y];
        g = fmin(g, world_ground(w, n + u * c - v * s, e + u * s + v * c));
    }
    return w->geo_elev + g;
}

/** Local values of one obstacle for the present origin and terrain. (TE-OBS-L08) */
static void localise_one(const world_t *w, sim_obst_t *o)
{
    to_local(w, o->lat, o->lon, &o->n, &o->e);
    o->bottom = o->bottom_msl - w->geo_elev;
    o->top = o->top_msl - w->geo_elev;
    o->ground = world_ground(w, o->n, o->e);
    o->c = cos(o->hdg * PHYS_D2R);
    o->s = sin(o->hdg * PHYS_D2R);
}

/** Work the local values out again when the origin has moved (all: also for a new terrain). (TE-OBS-L09) */
static void localise(world_t *w, bool all)
{
    sim_obstacles_t *ob = &w->obs;
    bool moved = !ob->org_ok || (ob->org_lat != w->geo_lat) || (ob->org_lon != w->geo_lon) ||
                 (ob->org_elev != w->geo_elev);
    uint8_t i;
    if (moved || all) {
        for (i = 0u; i < ob->n; i++) localise_one(w, &ob->o[i]);
        ob->org_lat = w->geo_lat;
        ob->org_lon = w->geo_lon;
        ob->org_elev = w->geo_elev;
        ob->org_ok = true;
        if (moved && ob->n > 0u) ob->rev++;
    }
}

/** A point of the simulator frame from keys kn, ke (north, east) or klat, klon. (TE-OBS-L10) */
static bool point(const world_t *w, const args_t *a, int kn, int ke, int klat, int klon, double p[AX_H])
{
    if (a->set[kn] && a->set[ke] && !a->set[klat] && !a->set[klon]) {
        p[AX_X] = a->v[kn];
        p[AX_Y] = a->v[ke];
    } else if (a->set[klat] && a->set[klon] && !a->set[kn] && !a->set[ke] && fabs(a->v[klat]) <= GEO_MAX_LAT_DEG &&
               fabs(a->v[klon]) <= GEO_MAX_LON_DEG) {
        to_local(w, a->v[klat], a->v[klon], &p[AX_X], &p[AX_Y]);
    } else {
        return false;
    }
    return (fabs(p[AX_X]) <= OBS_POS_MAX_M) && (fabs(p[AX_Y]) <= OBS_POS_MAX_M);
}

/** size_ok shall accept a half size from OBS_HALF_MIN_M to OBS_HALF_MAX_M. (TE-OBS-L11) */
static bool size_ok(double half)
{
    return (half >= OBS_HALF_MIN_M) && (half <= OBS_HALF_MAX_M);
}

/**
 * Bottom and top, m above mean sea level, from the height keys over ground at gmsl. Without
 * them a new obstacle stands on the ground with the default height def and a moved one keeps
 * its own; base= keeps the height, bottom_msl= keeps the height unless top_msl= is given.
 * TE-OBS-L12
 */
static bool heights(const args_t *a, double gmsl, double def, bool create, double *bot, double *top)
{
    double b = *bot, h = *top - *bot;
    if (any(a, KB(K_BOTTOM_MSL) | KB(K_TOP_MSL)) && any(a, KB(K_BASE) | KB(K_HEIGHT))) return false;
    if (create) {
        b = gmsl;
        h = def;
    }
    if (a->set[K_BASE]) {
        if (a->v[K_BASE] < 0.0) return false;
        b = gmsl + a->v[K_BASE];
    }
    if (a->set[K_BOTTOM_MSL]) b = a->v[K_BOTTOM_MSL];
    if (a->set[K_HEIGHT]) h = a->v[K_HEIGHT];
    if (a->set[K_TOP_MSL]) h = a->v[K_TOP_MSL] - b;
    if (!(h > 0.0) || (b + h - gmsl > OBS_HEIGHT_MAX_M) || (b < gmsl - OBS_HEIGHT_MAX_M)) return false;
    *bot = b;
    *top = b + h;
    return true;
}

/* ---- The set ---------------------------------------------------------------------------------- */

/** A new obstacle at the end of the list; NULL when the list is full. (TE-OBS-L13) */
static sim_obst_t *append(sim_obstacles_t *ob, uint8_t shape, uint8_t group)
{
    sim_obst_t *o;
    if (ob->n >= HAL_OBST_MAX) return NULL;
    o = &ob->o[ob->n++];
    memset(o, 0, sizeof(*o));
    ob->next_id++;
    if (ob->next_id == 0u) ob->next_id = 1u;
    o->id = ob->next_id;
    o->shape = shape;
    o->group = group;
    return o;
}

/** remove_at shall remove the obstacle at an index, keeping the order of the others. (TE-OBS-L14) */
static void remove_at(sim_obstacles_t *ob, uint8_t i)
{
    memmove(&ob->o[i], &ob->o[i + 1u], (size_t)(ob->n - i - 1u) * sizeof(ob->o[0]));
    ob->n--;
}

/** Remove the walls and roof of a group (not group 0). (TE-OBS-L15) */
static void remove_group(sim_obstacles_t *ob, uint8_t g)
{
    uint8_t i = 0u;
    while (g != 0u && i < ob->n) {
        if (ob->o[i].group == g) {
            remove_at(ob, i);
        } else {
            i++;
        }
    }
}

/** members shall count the obstacles of a group. (TE-OBS-L16) */
static uint8_t members(const sim_obstacles_t *ob, uint8_t g)
{
    uint8_t i, k = 0u;
    for (i = 0u; i < ob->n; i++) k = (uint8_t)(k + ((ob->o[i].group == g) ? 1u : 0u));
    return k;
}

/** Smallest group number not in use (0 when none is free). (TE-OBS-L17) */
static uint8_t free_group(const sim_obstacles_t *ob)
{
    uint32_t g;
    uint8_t i;
    for (g = 1u; g <= UINT8_MAX; g++) {
        bool used = false;
        for (i = 0u; i < ob->n_ch; i++) used = used || (ob->ch[i].g == g);
        if (!used) return (uint8_t)g;
    }
    return 0u;
}

/** find_channel shall return the index of a group's channel, or -1. (TE-OBS-L18) */
static int find_channel(const sim_obstacles_t *ob, uint8_t g)
{
    int i;
    for (i = 0; i < (int)ob->n_ch; i++) {
        if (ob->ch[i].g == g) return i;
    }
    return -1;
}

/** Sides of a channel's centreline: a wall on each. */
static const double k_side[] = { -1.0, 1.0 };

/** Obstacles a channel is made of: its walls and its roof. (TE-OBS-L19) */
static uint8_t channel_parts(const sim_channel_t *ch)
{
    return (uint8_t)(OBS_N_OF(k_side) + (ch->roof ? 1u : 0u));
}

/** Make the walls and roof of a channel again (new numbers, at the end of the list); there must
    be room for them. (TE-OBS-L20) */
static void build_channel(world_t *w, const sim_channel_t *ch)
{
    sim_obstacles_t *ob = &w->obs;
    double n1, e1, n2, e2, dn, de, len, rn, re, off, mn, me, hdg;
    size_t k;
    sim_obst_t *o;
    to_local(w, ch->lat1, ch->lon1, &n1, &e1);
    to_local(w, ch->lat2, ch->lon2, &n2, &e2);
    dn = n2 - n1;
    de = e2 - e1;
    len = hypot(dn, de);
    rn = -de / len; /* right of the centreline */
    re = dn / len;
    off = (ch->gap + ch->thick) * OBS_HALF;
    mn = (n1 + n2) * OBS_HALF;
    me = (e1 + e2) * OBS_HALF;
    hdg = wrap360(atan2(de, dn) / PHYS_D2R);
    remove_group(ob, ch->g);
    for (k = 0u; k < OBS_N_OF(k_side); k++) {
        o = append(ob, OBS_SHAPE_WALL, ch->g);
        if (o == NULL) return;
        to_geo(w, mn + k_side[k] * off * rn, me + k_side[k] * off * re, &o->lat, &o->lon);
        o->half_len = len * OBS_HALF;
        o->half_wid = ch->thick * OBS_HALF;
        o->hdg = hdg;
        o->bottom_msl = ch->bottom_msl;
        o->top_msl = ch->top_msl;
        o->hidden = ch->hidden;
        localise_one(w, o);
    }
    if (ch->roof) {
        o = append(ob, OBS_SHAPE_ROOF, ch->g);
        if (o == NULL) return;
        to_geo(w, mn, me, &o->lat, &o->lon);
        o->half_len = len * OBS_HALF;
        o->half_wid = ch->gap * OBS_HALF + ch->thick;
        o->hdg = hdg;
        o->top_msl = ch->top_msl;
        o->bottom_msl = fmax(ch->bottom_msl, ch->top_msl - OBS_ROOF_THICK_M);
        o->hidden = ch->hidden;
        localise_one(w, o);
    }
}

/** A wall or a wire: an obstacle given by its two ends. (TE-OBS-L65) */
static bool by_ends(const sim_obst_t *o)
{
    return (o->shape == OBS_SHAPE_WALL) || (o->shape == OBS_SHAPE_WIRE);
}

/**
 * A wire's diameter and top (m above mean sea level) from dia=, height= (above the highest
 * ground under it, gmsl) and top_msl=; a new wire is OBS_WIRE_DIA_M thick at OBS_WIRE_HEIGHT_M,
 * a moved one keeps its own. False when the diameter is outside OBS_WIRE_DIA_MIN_M to
 * OBS_WIRE_DIA_MAX_M or the top is not above the ground by more than the diameter or is more
 * than OBS_HEIGHT_MAX_M above it. (TE-OBS-L66)
 */
static bool wire_heights(const args_t *a, double gmsl, bool create, sim_obst_t *t)
{
    double dia = create ? OBS_WIRE_DIA_M : (t->half_wid + t->half_wid);
    double top = create ? (gmsl + OBS_WIRE_HEIGHT_M) : t->top_msl;
    if (a->set[K_DIA]) dia = a->v[K_DIA];
    if (a->set[K_HEIGHT]) top = gmsl + a->v[K_HEIGHT];
    if (a->set[K_TOP_MSL]) top = a->v[K_TOP_MSL];
    if (!(dia >= OBS_WIRE_DIA_MIN_M) || !(dia <= OBS_WIRE_DIA_MAX_M) || !(top - gmsl > dia) || (top - gmsl > OBS_HEIGHT_MAX_M)) {
        return false;
    }
    t->half_wid = dia * OBS_HALF;
    t->top_msl = top;
    t->bottom_msl = top - dia;
    return true;
}

/**
 * Apply key=value arguments to an obstacle (a new one when create: its shape set, the rest
 * zero); false, and the obstacle unchanged, when they are incomplete or out of range.
 * TE-OBS-L21
 */
static bool obst_apply(const world_t *w, const args_t *a, sim_obst_t *o, bool create)
{
    sim_obst_t t = *o;
    double p[AX_H] = { o->n, o->e };
    double hl = o->half_len, hw = o->half_wid, hdg = o->hdg;
    uint32_t allowed = k_allowed[o->shape];
    if (!create) allowed |= KS_SHIFT | (by_ends(o) ? (KS_POS | KB(K_LEN) | KB(K_HDG)) : 0u);
    if ((a->mask & ~allowed) != 0u) return false;
    if (any(a, KS_ENDS)) {
        double p1[AX_H], p2[AX_H];
        if (!point(w, a, K_N1, K_E1, K_LAT1, K_LON1, p1) || !point(w, a, K_N2, K_E2, K_LAT2, K_LON2, p2)) return false;
        p[AX_X] = (p1[AX_X] + p2[AX_X]) * OBS_HALF;
        p[AX_Y] = (p1[AX_Y] + p2[AX_Y]) * OBS_HALF;
        hl = hypot(p2[AX_X] - p1[AX_X], p2[AX_Y] - p1[AX_Y]) * OBS_HALF;
        hdg = atan2(p2[AX_Y] - p1[AX_Y], p2[AX_X] - p1[AX_X]) / PHYS_D2R;
        if (create) hw = OBS_WALL_THICK_M * OBS_HALF;
    } else if (create && by_ends(o)) {
        return false;
    }
    if (!create && any(a, KB(K_N) | KB(K_E)) && !any(a, KB(K_LAT) | KB(K_LON))) {
        /* a move may set the north or the east alone */
        if (a->set[K_N]) p[AX_X] = a->v[K_N];
        if (a->set[K_E]) p[AX_Y] = a->v[K_E];
    } else if (any(a, KS_POS)) {
        if (!point(w, a, K_N, K_E, K_LAT, K_LON, p)) return false;
    } else if (create && !by_ends(o)) {
        return false;
    }
    if (a->set[K_DN]) p[AX_X] += a->v[K_DN];
    if (a->set[K_DE]) p[AX_Y] += a->v[K_DE];
    if (a->set[K_LEN]) hl = a->v[K_LEN] * OBS_HALF;
    if (a->set[K_WID]) hw = a->v[K_WID] * OBS_HALF;
    if (a->set[K_THICK]) hw = a->v[K_THICK] * OBS_HALF;
    if (a->set[K_R]) hl = hw = a->v[K_R];
    if (a->set[K_HDG]) hdg = a->v[K_HDG];
    if (a->set[K_HIDDEN]) {
        if ((a->v[K_HIDDEN] != 0.0) && (a->v[K_HIDDEN] != 1.0)) return false;
        t.hidden = a->v[K_HIDDEN] != 0.0;
    }
    if (create && (o->shape == OBS_SHAPE_BLOCK) && !(a->set[K_LEN] && a->set[K_WID])) return false;
    if (create && (o->shape == OBS_SHAPE_CYL) && !a->set[K_R]) return false;
    hdg = (o->shape == OBS_SHAPE_CYL) ? 0.0 : wrap360(hdg);
    if (o->shape == OBS_SHAPE_WIRE) {
        if (!size_ok(hl) || (fabs(p[AX_X]) > OBS_POS_MAX_M) || (fabs(p[AX_Y]) > OBS_POS_MAX_M) ||
            !wire_heights(a, ground_msl(w, p[AX_X], p[AX_Y], hl, OBS_HALF_MIN_M, hdg), create, &t)) {
            return false;
        }
        hw = t.half_wid;
    } else {
        if (!size_ok(hl) || !size_ok(hw) || (fabs(p[AX_X]) > OBS_POS_MAX_M) || (fabs(p[AX_Y]) > OBS_POS_MAX_M)) return false;
        if (!heights(a, ground_msl(w, p[AX_X], p[AX_Y], hl, hw, hdg), OBS_HEIGHT_DEFAULT_M, create, &t.bottom_msl,
                     &t.top_msl)) {
            return false;
        }
    }
    to_geo(w, p[AX_X], p[AX_Y], &t.lat, &t.lon);
    t.half_len = hl;
    t.half_wid = hw;
    t.hdg = hdg;
    localise_one(w, &t);
    *o = t;
    return true;
}

/** Apply key=value arguments to a channel (a new one when create); false, and the channel
    unchanged, when they are incomplete or out of range. (TE-OBS-L22) */
static bool channel_apply(const world_t *w, const args_t *a, sim_channel_t *ch, bool create)
{
    sim_channel_t t = *ch;
    double p1[AX_H], p2[AX_H], len;
    uint32_t allowed = k_allowed[OBS_ALLOWED_CHANNEL] | (create ? 0u : (KS_SHIFT | KS_POS));
    if ((a->mask & ~allowed) != 0u) return false;
    if (create) {
        t.gap = OBS_CHANNEL_GAP_M;
        t.thick = OBS_CHANNEL_THICK_M;
    } else {
        to_local(w, t.lat1, t.lon1, &p1[AX_X], &p1[AX_Y]);
        to_local(w, t.lat2, t.lon2, &p2[AX_X], &p2[AX_Y]);
    }
    if (any(a, KS_ENDS)) {
        if (!point(w, a, K_N1, K_E1, K_LAT1, K_LON1, p1) || !point(w, a, K_N2, K_E2, K_LAT2, K_LON2, p2)) return false;
    } else if (create) {
        return false;
    }
    if (any(a, KS_POS)) {
        double c[AX_H];
        int i;
        if (!point(w, a, K_N, K_E, K_LAT, K_LON, c)) return false;
        for (i = 0; i < AX_H; i++) {
            double d = c[i] - (p1[i] + p2[i]) * OBS_HALF;
            p1[i] += d;
            p2[i] += d;
        }
    }
    if (a->set[K_DN]) {
        p1[AX_X] += a->v[K_DN];
        p2[AX_X] += a->v[K_DN];
    }
    if (a->set[K_DE]) {
        p1[AX_Y] += a->v[K_DE];
        p2[AX_Y] += a->v[K_DE];
    }
    if (a->set[K_GAP]) t.gap = a->v[K_GAP];
    if (a->set[K_THICK]) t.thick = a->v[K_THICK];
    if (a->set[K_ROOF]) {
        if ((a->v[K_ROOF] != 0.0) && (a->v[K_ROOF] != 1.0)) return false;
        t.roof = a->v[K_ROOF] != 0.0;
    }
    if (a->set[K_HIDDEN]) {
        if ((a->v[K_HIDDEN] != 0.0) && (a->v[K_HIDDEN] != 1.0)) return false;
        t.hidden = a->v[K_HIDDEN] != 0.0;
    }
    len = hypot(p2[AX_X] - p1[AX_X], p2[AX_Y] - p1[AX_Y]);
    if (!size_ok(len * OBS_HALF) || !size_ok(t.thick * OBS_HALF) || (t.gap < OBS_CHANNEL_GAP_MIN_M) ||
        !size_ok(t.gap * OBS_HALF + t.thick)) {
        return false;
    }
    if (!heights(a,
                 ground_msl(w, (p1[AX_X] + p2[AX_X]) * OBS_HALF, (p1[AX_Y] + p2[AX_Y]) * OBS_HALF, len * OBS_HALF,
                            t.gap * OBS_HALF + t.thick, atan2(p2[AX_Y] - p1[AX_Y], p2[AX_X] - p1[AX_X]) / PHYS_D2R),
                 OBS_CHANNEL_HEIGHT_M, create, &t.bottom_msl, &t.top_msl)) {
        return false;
    }
    to_geo(w, p1[AX_X], p1[AX_Y], &t.lat1, &t.lon1);
    to_geo(w, p2[AX_X], p2[AX_Y], &t.lat2, &t.lon2);
    *ch = t;
    return true;
}

/** Shape number of a word of `obs add` (block or box, cyl or cylinder, wall, wire); -1 otherwise. (TE-OBS-L23) */
static int shape_of(const char *s)
{
    if (strcmp(s, "block") == 0 || strcmp(s, "box") == 0) return OBS_SHAPE_BLOCK;
    if (strcmp(s, "cyl") == 0 || strcmp(s, "cylinder") == 0) return OBS_SHAPE_CYL;
    if (strcmp(s, "wall") == 0) return OBS_SHAPE_WALL;
    if (strcmp(s, "wire") == 0) return OBS_SHAPE_WIRE;
    return -1;
}

/** `obs add <shape> key=value...` (also each line of a saved set); quiet: no event. (TE-OBS-L24) */
static bool add(world_t *w, const char *shape, char **tok, int n, bool quiet)
{
    sim_obstacles_t *ob = &w->obs;
    args_t a;
    int s = shape_of(shape);
    if (!parse_args(tok, n, &a)) return false;
    if (strcmp(shape, k_channel) == 0) {
        sim_channel_t ch;
        memset(&ch, 0, sizeof(ch));
        if (!channel_apply(w, &a, &ch, true)) return false;
        ch.g = free_group(ob);
        if ((ob->n_ch >= OBS_CHANNELS_MAX) || (ch.g == 0u) || (ob->n + channel_parts(&ch) > HAL_OBST_MAX)) {
            world_event(w, "WARN", "Channel not added: %u of %u obstacles and %u of %u channels in use", (unsigned)ob->n,
                        (unsigned)HAL_OBST_MAX, (unsigned)ob->n_ch, (unsigned)OBS_CHANNELS_MAX);
            return false;
        }
        ob->ch[ob->n_ch++] = ch;
        build_channel(w, &ch);
        ob->rev++;
        if (!quiet) {
            world_event(w, "INFO", "Channel g%u added: gap %.0f m, %.0f m high%s%s", (unsigned)ch.g, ch.gap,
                        ch.top_msl - ch.bottom_msl, ch.roof ? ", roofed" : "", ch.hidden ? ", hidden" : "");
        }
        return true;
    }
    if (s < 0) return false;
    {
        sim_obst_t t;
        sim_obst_t *o;
        memset(&t, 0, sizeof(t));
        t.shape = (uint8_t)s;
        if (!obst_apply(w, &a, &t, true)) return false;
        o = append(ob, t.shape, 0u);
        if (o == NULL) {
            world_event(w, "WARN", "Obstacle not added: the list is full (%u obstacles, channel walls and roofs included)",
                        (unsigned)HAL_OBST_MAX);
            return false;
        }
        t.id = o->id;
        *o = t;
        ob->rev++;
        if (!quiet) {
            world_event(w, "INFO", "Obstacle %u added: %s at N %.0f E %.0f, top %.0f m above the ground%s", (unsigned)o->id,
                        k_shape[o->shape], o->n, o->e, o->top - o->ground, o->hidden ? ", hidden" : "");
        }
    }
    return true;
}

/** Obstacle index (*oi) or channel index (*ci) of `<id>` or `g<group>`; a wall or roof of a
    channel gives its channel. (TE-OBS-L25) */
static bool target(const sim_obstacles_t *ob, const char *s, int *oi, int *ci)
{
    char *end = NULL;
    double v;
    uint8_t i;
    bool grp = (s[0] == 'g');
    *oi = *ci = -1;
    v = strtod(grp ? s + 1 : s, &end);
    if (end == (grp ? s + 1 : s) || *end != '\0' || v < 1.0 || v > (double)UINT16_MAX || v != floor(v)) return false;
    if (grp) {
        *ci = (v <= (double)UINT8_MAX) ? find_channel(ob, (uint8_t)v) : -1;
        return *ci >= 0;
    }
    for (i = 0u; i < ob->n; i++) {
        if (ob->o[i].id == (uint16_t)v) {
            if (ob->o[i].group != 0u) {
                *ci = find_channel(ob, ob->o[i].group);
                return *ci >= 0;
            }
            *oi = (int)i;
            return true;
        }
    }
    return false;
}

/* ---- Saved sets ------------------------------------------------------------------------------- */

/** A set name: letters, digits, '-' and '_' only (no path). (TE-OBS-L26) */
static bool name_ok(const char *s)
{
    size_t i, n = strlen(s);
    if (n == 0u || n >= OBS_NAME_TEXT) return false;
    for (i = 0u; i < n; i++) {
        if (!isalnum((unsigned char)s[i]) && s[i] != '-' && s[i] != '_') return false;
    }
    return true;
}

/** cmp_names shall order two set names as strcmp does. (TE-OBS-L27) */
static int cmp_names(const void *a, const void *b)
{
    return strcmp((const char *)a, (const char *)b);
}

/** List the saved sets of the folder. (TE-OBS-L28) */
static void scan_sets(sim_obstacles_t *ob)
{
    DIR *d = opendir(ob->dir);
    struct dirent *de;
    const size_t ext = strlen(OBS_EXT);
    ob->n_sets = 0u;
    if (d == NULL) return;
    while ((de = readdir(d)) != NULL && ob->n_sets < OBS_SETS_MAX) {
        char stem[OBS_NAME_TEXT];
        size_t len = strlen(de->d_name);
        if (len <= ext || len - ext >= sizeof(stem) || strcmp(de->d_name + len - ext, OBS_EXT) != 0) continue;
        memcpy(stem, de->d_name, len - ext);
        stem[len - ext] = '\0';
        if (name_ok(stem)) {
            memcpy(ob->sets[ob->n_sets++], stem, len - ext + 1u);
        }
    }
    closedir(d);
    qsort(ob->sets, ob->n_sets, sizeof(ob->sets[0]), cmp_names);
}

/** The `obs add` arguments of an obstacle (i >= 0) or of a channel (ci >= 0), in latitude,
    longitude and heights above mean sea level; a hidden one ends with hidden=1. (TE-OBS-L29) */
static void def_line(const world_t *w, int i, int ci, char *buf, size_t size)
{
    const sim_obstacles_t *ob = &w->obs;
    const bool hidden = (ci >= 0) ? ob->ch[ci].hidden : ob->o[i].hidden;
    size_t len;
    if (ci >= 0) {
        const sim_channel_t *c = &ob->ch[ci];
        snprintf(buf, size, "%s lat1=%.7f lon1=%.7f lat2=%.7f lon2=%.7f gap=%.2f thick=%.2f roof=%d bottom_msl=%.2f top_msl=%.2f",
                 k_channel, c->lat1, c->lon1, c->lat2, c->lon2, c->gap, c->thick, c->roof ? 1 : 0, c->bottom_msl,
                 c->top_msl);
    } else {
        const sim_obst_t *o = &ob->o[i];
        if (o->shape == OBS_SHAPE_CYL) {
            snprintf(buf, size, "%s lat=%.7f lon=%.7f r=%.2f bottom_msl=%.2f top_msl=%.2f", k_shape[o->shape], o->lat,
                     o->lon, o->half_len, o->bottom_msl, o->top_msl);
        } else if (o->shape == OBS_SHAPE_WALL) {
            double la1, lo1, la2, lo2;
            to_geo(w, o->n - o->half_len * o->c, o->e - o->half_len * o->s, &la1, &lo1);
            to_geo(w, o->n + o->half_len * o->c, o->e + o->half_len * o->s, &la2, &lo2);
            snprintf(buf, size, "%s lat1=%.7f lon1=%.7f lat2=%.7f lon2=%.7f thick=%.2f bottom_msl=%.2f top_msl=%.2f",
                     k_shape[o->shape], la1, lo1, la2, lo2, o->half_wid / OBS_HALF, o->bottom_msl, o->top_msl);
        } else if (o->shape == OBS_SHAPE_WIRE) {
            double la1, lo1, la2, lo2;
            to_geo(w, o->n - o->half_len * o->c, o->e - o->half_len * o->s, &la1, &lo1);
            to_geo(w, o->n + o->half_len * o->c, o->e + o->half_len * o->s, &la2, &lo2);
            snprintf(buf, size, "%s lat1=%.7f lon1=%.7f lat2=%.7f lon2=%.7f dia=%.3f top_msl=%.2f", k_shape[o->shape], la1, lo1,
                     la2, lo2, o->half_wid / OBS_HALF, o->top_msl);
        } else {
            snprintf(buf, size, "%s lat=%.7f lon=%.7f len=%.2f wid=%.2f hdg=%.2f bottom_msl=%.2f top_msl=%.2f",
                     k_shape[o->shape], o->lat, o->lon, o->half_len / OBS_HALF, o->half_wid / OBS_HALF, o->hdg,
                     o->bottom_msl, o->top_msl);
        }
    }
    len = strlen(buf);
    if (hidden && len < size) snprintf(buf + len, size - len, " %s=1", k_keys[K_HIDDEN]);
}

/**
 * set_path shall write the file of a set, <folder>/<name>.obs, and return false, with a warning
 * event, when it does not fit. (TE-OBS-L63)
 */
static bool set_path(world_t *w, const char *name, char *path, size_t size)
{
    int k = snprintf(path, size, "%s/%s%s", w->obs.dir, name, OBS_EXT);
    if ((k > 0) && ((size_t)k < size)) return true;
    world_event(w, "WARN", "Obstacle set %s: the folder's path is too long", name);
    return false;
}

/** make_dir shall create the obstacle folder when it does not exist. (TE-OBS-L30) */
static void make_dir(const char *dir)
{
#ifdef _WIN32
    (void)_mkdir(dir);
#else
    (void)mkdir(dir, S_IRWXU | S_IRWXG | S_IRWXO);
#endif
}

/**
 * save_set shall write a set file (a comment header, one line per obstacle not in a channel and per channel),
 * list the sets again and report it in an event, and return false on a bad name or a failed write.
 * (TE-OBS-L31)
 */
static bool save_set(world_t *w, const char *name)
{
    sim_obstacles_t *ob = &w->obs;
    char path[OBS_PATH_TEXT], line[OBS_LINE_TEXT];
    FILE *f;
    int i;
    bool ok;
    if (!name_ok(name) || !set_path(w, name, path, sizeof(path))) return false;
    make_dir(ob->dir);
    f = fopen(path, "w");
    if (f == NULL) {
        world_event(w, "WARN", "Obstacle set not saved: cannot write %s", path);
        return false;
    }
    ok = fprintf(f, "# AZOS obstacle set \"%s\": one obstacle per line, the words of \"obs add\" in latitude,\n"
                    "# longitude and heights above mean sea level (docs/design/obstacles.md).\n", name) > 0;
    for (i = 0; i < (int)ob->n; i++) {
        if (ob->o[i].group != 0u) continue;
        def_line(w, i, -1, line, sizeof(line));
        ok = ok && (fprintf(f, "%s\n", line) > 0);
    }
    for (i = 0; i < (int)ob->n_ch; i++) {
        def_line(w, -1, i, line, sizeof(line));
        ok = ok && (fprintf(f, "%s\n", line) > 0);
    }
    ok = (fclose(f) == 0) && ok;
    scan_sets(ob);
    world_event(w, ok ? "INFO" : "WARN", "Obstacle set %s %s: %u obstacles", name, ok ? "saved" : "not fully written",
                (unsigned)ob->n);
    return ok;
}

/**
 * load_set shall empty the set and add every line of a set file, # starting a comment, report the obstacles
 * added and the lines refused, and return false when the file cannot be read or the name is bad. (TE-OBS-L32)
 */
static bool load_set(world_t *w, const char *name)
{
    static char text[OBS_FILE_MAX];
    sim_obstacles_t *ob = &w->obs;
    char path[OBS_PATH_TEXT];
    FILE *f;
    size_t got;
    char *p, *next;
    unsigned bad = 0u;
    if (!name_ok(name) || !set_path(w, name, path, sizeof(path))) return false;
    f = fopen(path, "rb");
    if (f == NULL) {
        world_event(w, "WARN", "Obstacle set %s not found in %s", name, ob->dir);
        return false;
    }
    got = fread(text, 1u, sizeof(text) - 1u, f);
    fclose(f);
    text[got] = '\0';
    ob->n = 0u;
    ob->n_ch = 0u;
    ob->next_id = 0u;
    for (p = text; p != NULL; p = next) {
        char *tok[OBS_TOKENS];
        char *hash;
        int n;
        next = strchr(p, '\n');
        if (next != NULL) *next++ = '\0';
        hash = strchr(p, '#');
        if (hash != NULL) *hash = '\0';
        n = scn_split(p, tok, OBS_TOKENS);
        if (n > 0 && !add(w, tok[0], tok + 1, n - 1, true)) bad++;
    }
    ob->rev++;
    world_event(w, (bad > 0u) ? "WARN" : "INFO", "Obstacle set %s loaded: %u obstacles, %u channels%s", name,
                (unsigned)ob->n, (unsigned)ob->n_ch, (bad > 0u) ? " (some lines refused)" : "");
    return true;
}

/* ---- Commands --------------------------------------------------------------------------------- */

/** sim_obstacles_set_dir shall set the obstacle folder and list its sets. (TE-OBS-L33) */
void sim_obstacles_set_dir(sim_obstacles_t *o, const char *dir)
{
    snprintf(o->dir, sizeof(o->dir), "%s", (dir != NULL) ? dir : OBS_DIR_DEFAULT);
    scan_sets(o);
}

/**
 * sim_obstacles_init shall start with an empty set, the planner told, the default folder and no closest
 * obstacle. (TE-OBS-L34)
 */
void sim_obstacles_init(sim_obstacles_t *o, const char *dir)
{
    memset(o, 0, sizeof(*o));
    o->know = true;
    o->period = OBS_CHECK_STEPS;
    o->closest = NAN;
    sim_obstacles_set_dir(o, dir);
}

/** list shall report every obstacle and channel in an event. (TE-OBS-L35) */
static void list(world_t *w)
{
    const sim_obstacles_t *ob = &w->obs;
    char line[OBS_LINE_TEXT];
    int i;
    world_event(w, "INFO", "Obstacles: %u (%u channels); the flight computers are %s", (unsigned)ob->n,
                (unsigned)ob->n_ch, ob->know ? "told of them" : "not told of them");
    for (i = 0; i < (int)ob->n; i++) {
        const sim_obst_t *o = &ob->o[i];
        if (o->group != 0u) continue;
        world_event(w, "INFO", "%u: %s N %.0f E %.0f, %.0f x %.0f m, hdg %.0f, %.0f to %.0f m above the ground%s",
                    (unsigned)o->id, k_shape[o->shape], o->n, o->e, o->half_len / OBS_HALF, o->half_wid / OBS_HALF,
                    o->hdg, o->bottom - o->ground, o->top - o->ground, o->hidden ? ", hidden" : "");
    }
    for (i = 0; i < (int)ob->n_ch; i++) {
        def_line(w, -1, i, line, sizeof(line));
        world_event(w, "INFO", "g%u: %s", (unsigned)ob->ch[i].g, line);
    }
}

/**
 * sim_obstacles_command shall run the obs commands add, move, del, clear, list, sets, save, load and know,
 * and return false for a refused or unknown one. (TE-OBS-L36)
 */
bool sim_obstacles_command(world_t *w, char **tok, int n)
{
    sim_obstacles_t *ob = &w->obs;
    const char *verb;
    if (n < OW_ARG) return false;
    verb = tok[OW_VERB];
    localise(w, false);
    if (strcmp(verb, "add") == 0 && n > OW_KEYS) {
        return add(w, tok[OW_ARG], tok + OW_KEYS, n - OW_KEYS, false);
    }
    if (strcmp(verb, "move") == 0 && n > OW_KEYS) {
        args_t a;
        int oi, ci;
        if (!target(ob, tok[OW_ARG], &oi, &ci) || !parse_args(tok + OW_KEYS, n - OW_KEYS, &a)) return false;
        if (ci >= 0) {
            sim_channel_t t = ob->ch[ci];
            if (!channel_apply(w, &a, &t, false)) return false;
            if ((uint32_t)ob->n - members(ob, t.g) + channel_parts(&t) > HAL_OBST_MAX) return false;
            ob->ch[ci] = t;
            build_channel(w, &ob->ch[ci]);
        } else if (!obst_apply(w, &a, &ob->o[oi], false)) {
            return false;
        }
        ob->rev++;
        return true;
    }
    if (strcmp(verb, "del") == 0 && n == OW_KEYS) {
        int oi, ci;
        if (!target(ob, tok[OW_ARG], &oi, &ci)) return false;
        if (ci >= 0) {
            uint8_t g = ob->ch[ci].g;
            remove_group(ob, g);
            memmove(&ob->ch[ci], &ob->ch[ci + 1], (size_t)(ob->n_ch - (uint8_t)ci - 1u) * sizeof(ob->ch[0]));
            ob->n_ch--;
            world_event(w, "INFO", "Channel g%u deleted", (unsigned)g);
        } else {
            world_event(w, "INFO", "Obstacle %u deleted", (unsigned)ob->o[oi].id);
            remove_at(ob, (uint8_t)oi);
        }
        ob->rev++;
        return true;
    }
    if (strcmp(verb, "clear") == 0 && n == OW_ARG) {
        ob->n = 0u;
        ob->n_ch = 0u;
        ob->next_id = 0u;
        ob->rev++;
        world_event(w, "INFO", "Obstacles cleared");
        return true;
    }
    if (strcmp(verb, "list") == 0 && n == OW_ARG) {
        list(w);
        return true;
    }
    if (strcmp(verb, "sets") == 0 && n == OW_ARG) {
        scan_sets(ob);
        world_event(w, "INFO", "%u saved obstacle sets in %s", (unsigned)ob->n_sets, ob->dir);
        return true;
    }
    if (strcmp(verb, "save") == 0 && n == OW_KEYS) {
        return save_set(w, tok[OW_ARG]);
    }
    if (strcmp(verb, "load") == 0 && n == OW_KEYS) {
        return load_set(w, tok[OW_ARG]);
    }
    if (strcmp(verb, "know") == 0 && n == OW_KEYS) {
        if (strcmp(tok[OW_ARG], "on") != 0 && strcmp(tok[OW_ARG], "off") != 0) return false;
        ob->know = strcmp(tok[OW_ARG], "on") == 0;
        ob->rev++;
        world_event(w, "INFO", "The flight computers will %s told of the obstacles at the next route upload",
                    ob->know ? "be" : "not be");
        return true;
    }
    return false;
}

/* ---- Upload ----------------------------------------------------------------------------------- */

/**
 * sim_obstacles_upload shall fill the obstacle list of a route upload with the route's number, every obstacle
 * that is not hidden (none when the planner is not told) with its heights above the route origin's elevation,
 * leave out with a warning those the uplink cannot carry, record their order (up_ids) and compute the CRC-32.
 * (TE-OBS-L37)
 */
void sim_obstacles_upload(world_t *w, hal_obstacles_t *out, uint32_t id, double elev)
{
    sim_obstacles_t *ob = &w->obs;
    uint8_t i, bad = 0u, dropped = 0u;
    localise(w, false);
    memset(out, 0, sizeof(*out));
    out->id = id;
    for (i = 0u; ob->know && i < ob->n; i++) {
        const sim_obst_t *o = &ob->o[i];
        hal_obst_t *h = &out->obst[out->n];
        if (o->hidden) continue; /* in the world, but the flight computers are not told of it */
        ob->up_id[out->n++] = o->id;
        h->kind = (uint8_t)((o->shape == OBS_SHAPE_CYL) ? HAL_OBST_CYLINDER : HAL_OBST_BOX);
        h->group = o->group;
        h->n = (float)o->n;
        h->e = (float)o->e;
        h->half_len = (float)o->half_len;
        /* a wire goes as a box at least OBS_HALF_MIN_M wide (the planner's smallest) */
        h->half_wid = (float)((o->shape == OBS_SHAPE_WIRE) ? fmax(o->half_wid, OBS_HALF_MIN_M) : o->half_wid);
        h->hdg_deg = (float)o->hdg;
        if (h->hdg_deg >= (float)BP_OBST_HDG_MAX) h->hdg_deg = 0.0f;
        h->bottom = (float)fmax(o->bottom_msl - elev, BP_OBST_ALT_MIN);
        h->top = (float)(o->top_msl - elev);
    }
    /* drop what the interface cannot carry (beyond its range from the origin) */
    while (obst_icd_check(out, &bad) != OBST_ICD_OK && bad < out->n) {
        memmove(&out->obst[bad], &out->obst[bad + 1u], (size_t)(out->n - bad - 1u) * sizeof(out->obst[0]));
        memmove(&ob->up_id[bad], &ob->up_id[bad + 1u], (size_t)(out->n - bad - 1u) * sizeof(ob->up_id[0]));
        out->n--;
        out->obst[out->n] = (hal_obst_t){ 0 };
        dropped++;
    }
    out->crc = obst_icd_crc(out);
    ob->n_up = out->n;
    ob->up_rev = ob->rev;
    if (dropped > 0u) {
        world_event(w, "WARN", "%u obstacles not sent to the flight computers: out of the uplink's range", (unsigned)dropped);
    }
}

/* ---- Collision model -------------------------------------------------------------------------- */

/** A part of the helicopter: a capsule (axis a to b, radius r) or a disc (centre a, in-plane unit
    axes b and v, radius r), in body axes (x forward, y right, z down) from the reference point. */
typedef struct {
    const char *name;
    bool disc;
    double a[AX_N], b[AX_N], v[AX_N];
    double r;
} part_t;

/** The collision model (docs/design/obstacles.md section 4): sizes from the helicopter model. */
static const part_t k_parts[] = {
    { "fuselage", false, { HELI_NOSE_X - OBS_CABIN_R_M, 0.0, OBS_CABIN_Z_M }, { HELI_SKID_X_AFT, 0.0, OBS_CABIN_Z_M },
      { 0.0, 0.0, 0.0 }, OBS_CABIN_R_M },
    { "tail boom", false, { HELI_SKID_X_AFT, 0.0, OBS_BOOM_Z_M }, { -HELI_L_TR, 0.0, OBS_BOOM_Z_M }, { 0.0, 0.0, 0.0 },
      OBS_BOOM_R_M },
    { "fin", false, { HELI_STINGER_X + OBS_BOOM_R_M, 0.0, HELI_STINGER_Z - OBS_BOOM_R_M },
      { -HELI_L_TR, 0.0, OBS_FIN_TOP_Z_M + OBS_BOOM_R_M }, { 0.0, 0.0, 0.0 }, OBS_BOOM_R_M },
    { "left skid", false, { HELI_SKID_X_FWD, -HELI_SKID_Y, HELI_SKID_Z }, { HELI_SKID_X_AFT, -HELI_SKID_Y, HELI_SKID_Z },
      { 0.0, 0.0, 0.0 }, OBS_SKID_R_M },
    { "right skid", false, { HELI_SKID_X_FWD, HELI_SKID_Y, HELI_SKID_Z }, { HELI_SKID_X_AFT, HELI_SKID_Y, HELI_SKID_Z },
      { 0.0, 0.0, 0.0 }, OBS_SKID_R_M },
    { "tail rotor", true, { -HELI_L_TR, 0.0, HELI_Z_TR }, { 1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 }, OBS_TR_R_M },
    { "main rotor", true, { 0.0, 0.0, HELI_HUB_Z }, { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 }, HELI_R_MR },
};

/** norm3 shall return the length of a 3-vector. (TE-OBS-L38) */
static double norm3(const double v[AX_N])
{
    return sqrt(v[AX_X] * v[AX_X] + v[AX_Y] * v[AX_Y] + v[AX_Z] * v[AX_Z]);
}

/** Largest distance of any point of the helicopter from its reference point, m. (TE-OBS-L39) */
static double reach(void)
{
    double r = 0.0;
    size_t i;
    for (i = 0u; i < OBS_N_OF(k_parts); i++) {
        const part_t *p = &k_parts[i];
        r = fmax(r, norm3(p->a) + p->r);
        if (!p->disc) r = fmax(r, norm3(p->b) + p->r);
    }
    return r;
}

/** Distance from a point (north, east, up) to an obstacle, m (0 inside). (TE-OBS-L40) */
static double prism_dist(const sim_obst_t *o, const double p[AX_N])
{
    double dn = p[AX_X] - o->n, de = p[AX_Y] - o->e, dh, dz;
    dz = (p[AX_Z] < o->bottom) ? (o->bottom - p[AX_Z]) : ((p[AX_Z] > o->top) ? (p[AX_Z] - o->top) : 0.0);
    if (o->shape == OBS_SHAPE_CYL) {
        dh = fmax(sqrt(dn * dn + de * de) - o->half_len, 0.0);
    } else {
        double u = fmax(fabs(dn * o->c + de * o->s) - o->half_len, 0.0);
        double v = fmax(fabs(de * o->c - dn * o->s) - o->half_wid, 0.0);
        dh = sqrt(u * u + v * v);
    }
    if (o->shape == OBS_SHAPE_WIRE) {
        /* a wire is touched within OBS_HALF_MIN_M: thinner, it could pass between two checks */
        return fmax(sqrt(dh * dh + dz * dz) - (OBS_HALF_MIN_M - o->half_wid), 0.0);
    }
    return sqrt(dh * dh + dz * dz);
}

/** A distance search: along a segment (p + t d), or across a disc (p + a d + t v). */
typedef struct {
    const sim_obst_t *o;
    double p[AX_N], d[AX_N], v[AX_N];
    double r;  /**< Disc radius. */
    double a;  /**< Disc: offset of the chord along d. */
} search_t;

typedef double (*search_fn_t)(const search_t *s, double t);

/** Smallest value of a convex function on lo .. hi (golden-section search, ends included). (TE-OBS-L41) */
static double golden(search_fn_t f, const search_t *s, double lo, double hi)
{
    double a = lo, b = hi;
    double x1 = b - OBS_GOLDEN_INV * (b - a), x2 = a + OBS_GOLDEN_INV * (b - a);
    double f1 = f(s, x1), f2 = f(s, x2);
    unsigned k;
    for (k = 0u; k < OBS_GOLDEN_ITER; k++) {
        if (f1 <= f2) {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - OBS_GOLDEN_INV * (b - a);
            f1 = f(s, x1);
        } else {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + OBS_GOLDEN_INV * (b - a);
            f2 = f(s, x2);
        }
    }
    return fmin(fmin(f1, f2), fmin(f(s, lo), f(s, hi)));
}

/**
 * on_segment shall return the distance to the obstacle of the point at a fraction of a capsule's axis.
 * (TE-OBS-L42)
 */
static double on_segment(const search_t *s, double t)
{
    double q[AX_N];
    int i;
    for (i = 0; i < AX_N; i++) q[i] = s->p[i] + t * s->d[i];
    return prism_dist(s->o, q);
}

/**
 * on_chord shall return the distance to the obstacle of the point at a fraction along a chord of a disc.
 * (TE-OBS-L43)
 */
static double on_chord(const search_t *s, double t)
{
    double q[AX_N];
    int i;
    for (i = 0; i < AX_N; i++) q[i] = s->p[i] + s->a * s->d[i] + t * s->v[i];
    return prism_dist(s->o, q);
}

/** Closest approach of the chord of a disc at offset a. (TE-OBS-L44) */
static double chord_min(const search_t *s, double a)
{
    search_t c = *s;
    double half = sqrt(fmax(s->r * s->r - a * a, 0.0));
    c.a = a;
    return golden(on_chord, &c, -half, half);
}

/** Body axes to north, east and up. (TE-OBS-L45) */
static void body_to_neu(const heli_t *h, double m[AX_N][AX_N])
{
    double cf = cos(h->phi), sf = sin(h->phi), ct = cos(h->theta), st = sin(h->theta);
    double cp = cos(h->psi), sp = sin(h->psi);
    m[AX_X][AX_X] = ct * cp;
    m[AX_X][AX_Y] = sf * st * cp - cf * sp;
    m[AX_X][AX_Z] = cf * st * cp + sf * sp;
    m[AX_Y][AX_X] = ct * sp;
    m[AX_Y][AX_Y] = sf * st * sp + cf * cp;
    m[AX_Y][AX_Z] = cf * st * sp - sf * cp;
    m[AX_Z][AX_X] = st;
    m[AX_Z][AX_Y] = -sf * ct;
    m[AX_Z][AX_Z] = -cf * ct;
}

/** A body vector (or point, from the reference point) in north, east, up. (TE-OBS-L46) */
static void neu(const heli_t *h, const double m[AX_N][AX_N], const double b[AX_N], bool pt, double out[AX_N])
{
    int i;
    for (i = 0; i < AX_N; i++) out[i] = m[i][AX_X] * b[AX_X] + m[i][AX_Y] * b[AX_Y] + m[i][AX_Z] * b[AX_Z];
    if (pt) {
        out[AX_X] += h->pos[AX_X];
        out[AX_Y] += h->pos[AX_Y];
        out[AX_Z] -= h->pos[AX_Z];
    }
}

/**
 * sim_obstacles_clearance shall return the smallest clearance of the helicopter's parts to an obstacle (0 or
 * less in contact) and name that part, skipping the parts that cannot come closer than the best so far.
 * (TE-OBS-L47)
 */
double sim_obstacles_clearance(const world_t *w, const sim_obst_t *o, const char **part)
{
    const heli_t *h = &w->heli;
    double m[AX_N][AX_N], best = HUGE_VAL;
    size_t i;
    body_to_neu(h, m);
    if (part != NULL) *part = k_parts[0].name;
    for (i = 0u; i < OBS_N_OF(k_parts); i++) {
        const part_t *pt = &k_parts[i];
        search_t s;
        double d;
        int k;
        memset(&s, 0, sizeof(s));
        s.o = o;
        neu(h, m, pt->a, true, s.p);
        if (pt->disc) {
            neu(h, m, pt->b, false, s.d);
            neu(h, m, pt->v, false, s.v);
            s.r = pt->r;
            if (prism_dist(o, s.p) - pt->r >= best) continue; /* cannot be closer */
            d = golden(chord_min, &s, -pt->r, pt->r);
        } else {
            double e[AX_N], mid[AX_N];
            neu(h, m, pt->b, true, e);
            for (k = 0; k < AX_N; k++) {
                s.d[k] = e[k] - s.p[k];
                mid[k] = s.p[k] + s.d[k] * OBS_HALF;
            }
            if (prism_dist(o, mid) - norm3(s.d) * OBS_HALF - pt->r >= best) continue;
            d = golden(on_segment, &s, 0.0, 1.0) - pt->r;
        }
        if (d < best) {
            best = d;
            if (part != NULL) *part = pt->name;
        }
    }
    return best;
}

/** The aircraft touched an obstacle: COLLISION event, crash. (TE-OBS-L48) */
static void collision(world_t *w, const sim_obst_t *o, const char *part)
{
    sim_obstacles_t *ob = &w->obs;
    char why[HELI_CRASH_TEXT];
    ob->collided = true;
    ob->hit_id = o->id;
    if (o->group != 0u) {
        snprintf(ob->hit, sizeof(ob->hit), "%s hit the %s of channel g%u (obstacle %u)", part, k_shape[o->shape],
                 (unsigned)o->group, (unsigned)o->id);
    } else {
        snprintf(ob->hit, sizeof(ob->hit), "%s hit obstacle %u (%s)", part, (unsigned)o->id, k_shape[o->shape]);
    }
    world_event(w, "ALERT", "COLLISION: %s", ob->hit);
    snprintf(why, sizeof(why), "Collision: %s with obstacle %u", part, (unsigned)o->id);
    heli_crash(&w->heli, why);
}

/**
 * sim_obstacles_scenery_hit shall record a contact with scenery that is no obstacle of the set (a building or
 * the terrain the image generator draws), raise the ALERT event `COLLISION: <part> hit <what>` and crash the
 * aircraft with the reason `Collision: <part> with <what>`. (TE-OBS-L64)
 */
void sim_obstacles_scenery_hit(world_t *w, const char *part, const char *what)
{
    sim_obstacles_t *ob = &w->obs;
    char why[HELI_CRASH_TEXT];
    ob->collided = true;
    ob->hit_id = 0u;
    snprintf(ob->hit, sizeof(ob->hit), "%s hit %s", part, what);
    world_event(w, "ALERT", "COLLISION: %s", ob->hit);
    snprintf(why, sizeof(why), "Collision: %s with %s", part, what);
    heli_crash(&w->heli, why);
}

/** One collision check: clearance to every obstacle near enough to be the closest. (TE-OBS-L49) */
static void check(world_t *w)
{
    sim_obstacles_t *ob = &w->obs;
    const heli_t *h = &w->heli;
    double ref[AX_N], dref[HAL_OBST_MAX], dmin = HUGE_VAL, best = HUGE_VAL, rch = reach();
    const char *part = NULL;
    int hit = -1;
    uint8_t i;
    ref[AX_X] = h->pos[AX_X];
    ref[AX_Y] = h->pos[AX_Y];
    ref[AX_Z] = -h->pos[AX_Z];
    ob->closest = NAN;
    ob->closest_id = 0u;
    ob->period = OBS_FAR_STEPS;
    if (ob->n == 0u) return;
    for (i = 0u; i < ob->n; i++) {
        dref[i] = prism_dist(&ob->o[i], ref);
        dmin = fmin(dmin, dref[i]);
    }
    for (i = 0u; i < ob->n; i++) {
        const char *p = NULL;
        double c;
        if (dref[i] - rch > dmin) continue; /* another obstacle is nearer */
        c = sim_obstacles_clearance(w, &ob->o[i], &p);
        if (c < best) {
            best = c;
            ob->closest_id = ob->o[i].id;
            if (c <= 0.0) {
                hit = (int)i;
                part = p;
            }
        }
    }
    ob->closest = fmax(best, 0.0);
    ob->period = (dmin > OBS_BROAD_M) ? OBS_FAR_STEPS : OBS_CHECK_STEPS;
    if (hit >= 0 && !ob->collided && !h->crashed) {
        collision(w, &ob->o[hit], part);
    }
}

/* ---- Scenario checks -------------------------------------------------------------------------- */

/** result shall set a check's result and its text. (TE-OBS-L50) */
static void result(obs_check_t *c, uint8_t res, const char *fmt, ...)
{
    va_list ap;
    c->res = res;
    va_start(ap, fmt);
    vsnprintf(c->text, sizeof(c->text), fmt, ap);
    va_end(ap);
}

/** Destination: the landing point that ends the uploaded route. (TE-OBS-L51) */
static bool destination(const world_t *w, double *n, double *e)
{
    const sim_route_t *r = &w->mis.loc;
    if (!w->mis.uploaded || r->n == 0u || r->n > HAL_ROUTE_MAX || r->wpt[r->n - 1u].type != (uint8_t)HAL_WPT_LAND) {
        return false;
    }
    *n = r->wpt[r->n - 1u].n;
    *e = r->wpt[r->n - 1u].e;
    return true;
}

/**
 * update_checks shall note when the aircraft has been airborne above OBS_AIRBORNE_M, and when it has landed
 * after that (on the ground, slower than OBS_STOPPED_MPS) pass no_collision and pass or fail landed <r> by
 * its distance from the destination. (TE-OBS-L52)
 */
static void update_checks(world_t *w)
{
    sim_obstacles_t *ob = &w->obs;
    const heli_t *h = &w->heli;
    double gs = hypot(h->vel_ned[AX_X], h->vel_ned[AX_Y]), dn = 0.0, de = 0.0;
    bool landed, dest;
    uint8_t k;
    if (world_agl(w) > OBS_AIRBORNE_M) ob->airborne = true;
    landed = ob->airborne && h->wow && (gs < OBS_STOPPED_MPS);
    dest = destination(w, &dn, &de);
    for (k = 0u; k < ob->n_checks; k++) {
        obs_check_t *c = &ob->checks[k];
        if (ob->crashed) continue; /* failed for good */
        if (c->kind == OBS_CHECK_NO_COLLISION) {
            if (landed) {
                result(c, OBS_RES_PASS, "landed with no collision");
            } else if (c->res == OBS_RES_WAIT) {
                result(c, OBS_RES_WAIT, "no collision so far");
            }
        } else if (landed && dest) {
            double d = hypot(h->pos[AX_X] - dn, h->pos[AX_Y] - de);
            result(c, (d <= c->radius) ? OBS_RES_PASS : OBS_RES_FAIL, "landed %.1f m from the destination (within %.0f m)",
                   d, c->radius);
        } else if (landed) {
            result(c, OBS_RES_FAIL, "landed, but no route ending in a landing point was uploaded");
        } else if (c->res == OBS_RES_WAIT) {
            result(c, OBS_RES_WAIT, dest ? "not landed yet" : "no destination uploaded yet");
        } else {
            /* the last landing stands until the next one */
        }
    }
}

/**
 * sim_obstacles_check_parse shall read no_collision [pending] or landed <m> [pending] (0 < m <=
 * OBS_LANDED_R_MAX_M), and return false otherwise. (TE-OBS-L53)
 */
bool sim_obstacles_check_parse(char **tok, int n, obs_check_t *c)
{
    double r = 0.0;
    char *end = NULL;
    memset(c, 0, sizeof(*c));
    if (n > 0 && strcmp(tok[n - 1], k_pending) == 0) {
        c->pending = true;
        n--;
    }
    if (n == CW_RADIUS && strcmp(tok[CW_KIND], k_check[OBS_CHECK_NO_COLLISION]) == 0) {
        c->kind = OBS_CHECK_NO_COLLISION;
    } else if (n == CW_LANDED_WORDS && strcmp(tok[CW_KIND], k_check[OBS_CHECK_LANDED]) == 0) {
        r = strtod(tok[CW_RADIUS], &end);
        if (end == tok[CW_RADIUS] || *end != '\0' || !(r > 0.0) || r > OBS_LANDED_R_MAX_M) return false;
        c->kind = OBS_CHECK_LANDED;
        c->radius = r;
    } else {
        return false;
    }
    result(c, OBS_RES_WAIT, "waiting for the start");
    return true;
}

/**
 * sim_obstacles_set_checks shall set the running scenario's checks (at most OBS_CHECKS_MAX), each waiting.
 * (TE-OBS-L54)
 */
void sim_obstacles_set_checks(world_t *w, const obs_check_t *c, uint8_t n)
{
    sim_obstacles_t *ob = &w->obs;
    uint8_t k;
    ob->n_checks = (n > OBS_CHECKS_MAX) ? (uint8_t)OBS_CHECKS_MAX : n;
    for (k = 0u; k < ob->n_checks; k++) {
        ob->checks[k] = c[k];
        result(&ob->checks[k], OBS_RES_WAIT, "waiting");
    }
}

/* ---- Every step ------------------------------------------------------------------------------- */

/**
 * sim_obstacles_restart shall clear the collision, the crash, the closest obstacle and the airborne flag at a
 * start, set every check waiting and check at the next step. (TE-OBS-L55)
 */
void sim_obstacles_restart(world_t *w)
{
    sim_obstacles_t *ob = &w->obs;
    uint8_t k;
    ob->collided = false;
    ob->crashed = false;
    ob->airborne = false;
    ob->hit[0] = '\0';
    ob->hit_id = 0u;
    ob->step = 0u;
    ob->period = OBS_CHECK_STEPS;
    ob->closest = NAN;
    ob->closest_id = 0u;
    for (k = 0u; k < ob->n_checks; k++) result(&ob->checks[k], OBS_RES_WAIT, "waiting");
}

/**
 * sim_obstacles_step shall run the collision check when its period has passed and update the checks, every
 * simulation step. (TE-OBS-L56)
 */
void sim_obstacles_step(world_t *w)
{
    sim_obstacles_t *ob = &w->obs;
    ob->step++;
    if (ob->step < ob->period) return;
    ob->step = 0u;
    localise(w, false);
    check(w);
    update_checks(w);
}

/**
 * sim_obstacles_crashed shall record a crash and fail every check still waiting, with the crash's reason.
 * (TE-OBS-L57)
 */
void sim_obstacles_crashed(world_t *w)
{
    sim_obstacles_t *ob = &w->obs;
    uint8_t k;
    ob->crashed = true;
    if (!ob->collided) snprintf(ob->hit, sizeof(ob->hit), "crashed: %s", w->heli.crash_reason);
    for (k = 0u; k < ob->n_checks; k++) {
        obs_check_t *c = &ob->checks[k];
        if (c->kind == OBS_CHECK_NO_COLLISION) {
            result(c, OBS_RES_FAIL, "%s", ob->hit);
        } else {
            result(c, OBS_RES_FAIL, "%s before landing at the destination", ob->collided ? "collision" : "crash");
        }
    }
}

/* ---- Status ----------------------------------------------------------------------------------- */

/** Bounded JSON writer. */
typedef struct {
    char *p;
    size_t size, n;
    bool full;
} jout_t;

/** jo shall append formatted text to the JSON buffer and note an overflow. (TE-OBS-L58) */
static void jo(jout_t *j, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (j->full) return;
    va_start(ap, fmt);
    k = vsnprintf(j->p + j->n, j->size - j->n, fmt, ap);
    va_end(ap);
    if (k < 0 || (size_t)k >= j->size - j->n) {
        j->full = true;
        return;
    }
    j->n += (size_t)k;
}

/** A JSON string (quotes and backslashes escaped, control characters dropped). (TE-OBS-L59) */
static void jo_str(jout_t *j, const char *s)
{
    jo(j, "\"");
    for (; *s != '\0'; s++) {
        if (*s == '"' || *s == '\\') {
            jo(j, "\\%c", *s);
        } else if ((unsigned char)*s >= (unsigned char)' ') {
            jo(j, "%c", *s);
        } else {
            /* dropped */
        }
    }
    jo(j, "\"");
}

/** jo_num shall append a number, or null when it is not finite. (TE-OBS-L60) */
static void jo_num(jout_t *j, double v)
{
    if (isfinite(v)) {
        jo(j, "%.2f", v);
    } else {
        jo(j, "null");
    }
}

/**
 * sim_obstacles_json shall write the obstacles object of the status (ground-station protocol), and a short
 * object with the overflow when it does not fit. (TE-OBS-L61)
 */
size_t sim_obstacles_json(world_t *w, char *out, size_t size)
{
    sim_obstacles_t *ob = &w->obs;
    jout_t j = { out, size, 0u, false };
    double dn = 0.0, de = 0.0;
    int i;
    if (size == 0u) return 0u;
    out[0] = '\0';
    localise(w, true);
    jo(&j, "{\"rev\":%u,\"up_rev\":%u,\"know\":%s,\"max\":%u,\"margin\":%.1f,\"list\":[", (unsigned)ob->rev,
       (unsigned)ob->up_rev, ob->know ? "true" : "false", (unsigned)HAL_OBST_MAX, OBS_DANGER_MARGIN_M);
    for (i = 0; i < (int)ob->n; i++) {
        const sim_obst_t *o = &ob->o[i];
        jo(&j, "%s{\"id\":%u,\"shape\":\"%s\",\"g\":%u,\"n\":%.2f,\"e\":%.2f,\"lat\":%.7f,\"lon\":%.7f,\"hl\":%.2f,"
               "\"hw\":%.2f,\"hdg\":%.2f,\"bot\":%.2f,\"top\":%.2f,\"gnd\":%.2f,\"hid\":%s}",
           (i > 0) ? "," : "", (unsigned)o->id, k_shape[o->shape], (unsigned)o->group, o->n, o->e, o->lat, o->lon,
           o->half_len, o->half_wid, o->hdg, o->bottom, o->top, o->ground, o->hidden ? "true" : "false");
    }
    jo(&j, "],\"ch\":[");
    for (i = 0; i < (int)ob->n_ch; i++) {
        const sim_channel_t *c = &ob->ch[i];
        double n1, e1, n2, e2;
        to_local(w, c->lat1, c->lon1, &n1, &e1);
        to_local(w, c->lat2, c->lon2, &n2, &e2);
        jo(&j, "%s{\"g\":%u,\"roof\":%s,\"n1\":%.2f,\"e1\":%.2f,\"n2\":%.2f,\"e2\":%.2f,\"gap\":%.2f,\"thick\":%.2f,"
               "\"bot\":%.2f,\"top\":%.2f,\"gnd\":%.2f,\"hid\":%s}",
           (i > 0) ? "," : "", (unsigned)c->g, c->roof ? "true" : "false", n1, e1, n2, e2, c->gap, c->thick,
           c->bottom_msl - w->geo_elev, c->top_msl - w->geo_elev,
           world_ground(w, (n1 + n2) * OBS_HALF, (e1 + e2) * OBS_HALF), c->hidden ? "true" : "false");
    }
    jo(&j, "],\"up_ids\":[");
    for (i = 0; i < (int)ob->n_up; i++) jo(&j, "%s%u", (i > 0) ? "," : "", (unsigned)ob->up_id[i]);
    jo(&j, "],\"sets\":[");
    for (i = 0; i < (int)ob->n_sets; i++) {
        if (i > 0) jo(&j, ",");
        jo_str(&j, ob->sets[i]);
    }
    jo(&j, "],\"dir\":");
    jo_str(&j, ob->dir);
    jo(&j, ",\"closest\":");
    jo_num(&j, ob->closest);
    jo(&j, ",\"closest_id\":%u,\"collided\":%s,\"crashed\":%s,\"hit_id\":%u,\"hit\":", (unsigned)ob->closest_id,
       ob->collided ? "true" : "false", ob->crashed ? "true" : "false", (unsigned)ob->hit_id);
    jo_str(&j, ob->hit);
    jo(&j, ",\"dest\":");
    if (destination(w, &dn, &de)) {
        jo(&j, "{\"n\":%.2f,\"e\":%.2f}", dn, de);
    } else {
        jo(&j, "null");
    }
    jo(&j, ",\"checks\":[");
    for (i = 0; i < (int)ob->n_checks; i++) {
        const obs_check_t *c = &ob->checks[i];
        jo(&j, "%s{\"kind\":\"%s\",\"r\":%.1f,\"pending\":%s,\"res\":\"%s\",\"text\":", (i > 0) ? "," : "",
           k_check[c->kind], c->radius, c->pending ? "true" : "false", k_res[c->res]);
        jo_str(&j, c->text);
        jo(&j, "}");
    }
    jo(&j, "]}");
    if (j.full) {
        j.full = false;
        j.n = 0u;
        jo(&j, "{\"rev\":%u,\"know\":%s,\"overflow\":true,\"list\":[],\"ch\":[],\"sets\":[],\"checks\":[]}",
           (unsigned)ob->rev, ob->know ? "true" : "false");
    }
    return j.n;
}
