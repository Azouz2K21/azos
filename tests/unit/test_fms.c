/**
 * @file test_fms.c
 * @brief Unit tests of the flight-management system (apps/fcs/src/fcs_fms.c): route CRC and
 *        validation, cross-lane agreement, leg geometry, L1 guidance, turn planning, the
 *        approach profiles, leg sequencing, the stabilised-approach gates, OEI and navigation
 *        monitoring.
 */
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "fcs_internal.h"
#include "geo_ut.h"
#include "ut.h"

void suite_fms(void);

/* ---- Helpers --------------------------------------------------------------------------------- */

static hal_route_t g_r;
static float g_elev; /* reference elevation of g_r, m */
static fcs_fms_t g_f;
static fcs_fms_in_t g_in;
static fcs_fms_out_t g_out;

/** Start a route: upload number, reference elevation. The route is uploaded as WGS-84 positions;
    the tests give them as metres north and east of the reference point (geo_ut.h, KPDX). */
static void r_begin(uint32_t id, float elev)
{
    memset(&g_r, 0, sizeof(g_r));
    g_r.id = id;
    g_r.ref = ut_ref();
    g_r.ref_elev_cm = (int32_t)lround((double)elev * 100.0);
    g_elev = elev;
}

/** Waypoint k: north and east of the reference point, altitude above the reference elevation. */
static void r_set(uint8_t k, float n, float e, float alt, float spd, uint8_t type)
{
    ut_wpt(&g_r.wpt[k], n, e, (double)alt + (double)g_elev, spd, type);
}

static void r_add(float n, float e, float alt, float spd, uint8_t type)
{
    r_set(g_r.n, n, e, alt, spd, type);
    g_r.n++;
}

static void r_seal(void)
{
    g_r.crc = fcs_fms_route_crc(&g_r);
}

/** A clean FMS and input: route g_r readable, no peers, airborne at the origin, 300 m, still. */
static void fms_reset(void)
{
    memset(&g_f, 0, sizeof(g_f));
    memset(&g_in, 0, sizeof(g_in));
    g_in.pos = ut_ref();
    g_in.pos_ok = true;
    g_in.route = &g_r;
    g_in.route_rd = true;
    g_in.nav_ok = true;
    g_in.agl_ok = true;
    g_in.alt = 300.0f;
    g_in.agl = 300.0f;
}

/** The aircraft north and east of the reference point with a velocity in the axes of the
    reference frame there: given to the FMS as a WGS-84 position and a true velocity. */
static void put(float n, float e, float vn, float ve)
{
    g_in.pos = ut_geo(n, e);
    ut_true_vel(n, e, vn, ve, &g_in.vn, &g_in.ve);
    g_in.fwd = hypotf(vn, ve) > 15.0f;
}

static void steps(int n)
{
    int i;
    for (i = 0; i < n; i++) fcs_fms_step(&g_f, &g_in, &g_out);
}

/* Reference CRC-32 (IEEE 802.3, reflected) over a byte buffer. */
static uint32_t ref_crc(const uint8_t *b, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    size_t i;
    int k;
    for (i = 0; i < n; i++) {
        c ^= b[i];
        for (k = 0; k < 8; k++) c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
    }
    return c ^ 0xFFFFFFFFu;
}

static size_t put_u32(uint8_t *b, size_t k, uint32_t v)
{
    b[k] = (uint8_t)v;
    b[k + 1] = (uint8_t)(v >> 8);
    b[k + 2] = (uint8_t)(v >> 16);
    b[k + 3] = (uint8_t)(v >> 24);
    return k + 4;
}

static size_t put_u16(uint8_t *b, size_t k, uint16_t v)
{
    b[k] = (uint8_t)v;
    b[k + 1] = (uint8_t)(v >> 8);
    return k + 2;
}

/* ---- Route CRC and validation ------------------------------------------------------------------ */

/* @verifies LLR-FCS-FMS-003 LLR-FCS-FMS-055 LLR-FCS-FMS-056 LLR-FCS-FMS-057 HLR-FCS-121 HLR-FCS-252 */
static void t_fms_crc(void)
{
    uint8_t buf[512];
    size_t k = 0;
    uint8_t i;
    uint32_t c0;
    UT_EQ(ref_crc((const uint8_t *)"123456789", 9), 0xCBF43926u);
    r_begin(0x01020304u, 12.5f);
    r_add(100.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_FLYBY);
    r_add(-1500.0f, 6000.0f, 300.0f, 50.0f, HAL_WPT_HOVER);
    r_add(-4370.0f, 15287.0f, 3.0f, 30.0f, HAL_WPT_LAND);
    g_r.wpt[1].msa_cm = 25000; /* a declared minimum; the others declare none */
    /* the serialised route of the ICD (docs/icd/avionics-buses.md section 3, route segments) */
    k = put_u32(buf, k, g_r.id);
    buf[k++] = g_r.n;
    k = put_u32(buf, k, (uint32_t)g_r.ref.lat);
    k = put_u32(buf, k, (uint32_t)g_r.ref.lon);
    k = put_u32(buf, k, (uint32_t)g_r.ref_elev_cm);
    for (i = 0; i < g_r.n; i++) {
        k = put_u32(buf, k, (uint32_t)g_r.wpt[i].pos.lat);
        k = put_u32(buf, k, (uint32_t)g_r.wpt[i].pos.lon);
        k = put_u32(buf, k, (uint32_t)g_r.wpt[i].alt_cm);
        k = put_u32(buf, k, (uint32_t)g_r.wpt[i].msa_cm);
        k = put_u16(buf, k, g_r.wpt[i].spd_cms);
        buf[k++] = g_r.wpt[i].type;
    }
    UT_EQ(k, 17u + 3u * 19u);
    c0 = fcs_fms_route_crc(&g_r);
    UT_EQ(c0, ref_crc(buf, k));
    /* a negative longitude and the "no minimum" code are sent as their two's-complement bytes */
    UT_ASSERT(g_r.ref.lon < 0);
    UT_EQ(buf[9 + 3], 0xA8u);                          /* top byte of the reference longitude, 122.6 W */
    UT_EQ(buf[17 + 12 + 3], 0x80u);                    /* waypoint 0: HAL_ROUTE_MSA_NONE = 0x80000000 */
    /* padding and unused waypoints do not count; every used field does */
    g_r.pad[1] = 0x55u;
    g_r.wpt[0].pad = 0xAAu;
    g_r.wpt[5].alt_cm = 12300;
    UT_EQ(fcs_fms_route_crc(&g_r), c0);
    g_r.wpt[2].type = HAL_WPT_HOVER;
    UT_ASSERT(fcs_fms_route_crc(&g_r) != c0);
    g_r.wpt[2].type = HAL_WPT_LAND;
    g_r.wpt[1].spd_cms = 5050u;
    UT_ASSERT(fcs_fms_route_crc(&g_r) != c0);
    g_r.wpt[1].spd_cms = 5000u;
    g_r.wpt[0].pos.lon += 1;
    UT_ASSERT(fcs_fms_route_crc(&g_r) != c0);
    g_r.wpt[0].pos.lon -= 1;
    g_r.wpt[1].msa_cm += 1;
    UT_ASSERT(fcs_fms_route_crc(&g_r) != c0);
    g_r.wpt[1].msa_cm -= 1;
    g_r.ref_elev_cm += 1;
    UT_ASSERT(fcs_fms_route_crc(&g_r) != c0);
    g_r.ref_elev_cm -= 1;
    UT_EQ(fcs_fms_route_crc(&g_r), c0);
    g_r.id++;
    UT_ASSERT(fcs_fms_route_crc(&g_r) != c0);
}

/* @verifies LLR-FCS-FMS-004 HLR-FCS-121 */
static void t_fms_check(void)
{
    uint8_t bad = 99u;
    r_begin(7u, 10.0f);
    r_add(0.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_FLYOVER);
    r_add(2000.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_HOVER);
    r_add(2000.0f, 6000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_OK);
    UT_EQ(bad, 0);

    g_r.crc ^= 1u;
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_CRC);
    g_r.n = 0u;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_COUNT);
    g_r.n = (uint8_t)(HAL_ROUTE_MAX + 1u);
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_COUNT);
    UT_EQ(bad, HAL_ROUTE_MAX + 1u);
    g_r.n = 3u;

    /* a position beyond 89 deg of latitude */
    g_r.wpt[1].pos.lat = ut_code(89.5);
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    UT_EQ(bad, 1);
    r_set(1u, 2000.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_HOVER);
    g_r.wpt[2].spd_cms = 200u; /* 2 m/s: below FMS_SPD_MIN */
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    UT_EQ(bad, 2);
    g_r.wpt[2].spd_cms = 3000u;
    /* 200 km north of the reference point is no longer refused: 1500 km is fine, 4500 km is not */
    r_set(0u, 250000.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_FLYOVER);
    r_seal();
    UT_ASSERT(fcs_fms_route_check(&g_r, &bad) != ROUTE_E_VALUE);
    g_r.wpt[0].pos = ut_geo_deg(UT_REF_LAT - 13.5, UT_REF_LON);
    r_seal();
    UT_ASSERT(fcs_fms_route_check(&g_r, &bad) != ROUTE_E_VALUE);
    g_r.wpt[0].pos = ut_geo_deg(UT_REF_LAT - 40.5, UT_REF_LON);
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    UT_EQ(bad, 0);
    r_set(0u, 0.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_FLYOVER);
    g_r.wpt[1].alt_cm = 700000 + 1000; /* 7000 m above the reference: above FMS_ALT_MAX */
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    r_set(1u, 2000.0f, 2000.0f, 300.0f, 40.0f, HAL_WPT_HOVER);
    g_r.wpt[1].msa_cm = 700000; /* a declared minimum out of range */
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    g_r.wpt[1].msa_cm = HAL_ROUTE_MSA_NONE;
    g_r.ref.lat = ut_code(-89.5); /* the reference point itself */
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    g_r.ref = ut_ref();
    g_r.ref_elev_cm = -60000;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_VALUE);
    g_r.ref_elev_cm = 1000;

    g_r.wpt[1].type = 4u;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_TYPE);
    UT_EQ(bad, 1);
    g_r.wpt[1].type = HAL_WPT_LAND;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_LAND);
    UT_EQ(bad, 1);
    g_r.wpt[1].type = HAL_WPT_HOVER;
    g_r.wpt[2].type = HAL_WPT_FLYBY;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_LAND);
    UT_EQ(bad, 2);
    g_r.wpt[2].type = HAL_WPT_LAND;

    r_set(1u, 20.0f, 2020.0f, 300.0f, 40.0f, HAL_WPT_HOVER);
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_LEG);
    UT_EQ(bad, 1);
    r_set(1u, 2000.0f, 5600.0f, 300.0f, 40.0f, HAL_WPT_HOVER);
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_FINAL);
    UT_EQ(bad, 2);
}

/* @verifies LLR-FCS-FMS-252 LLR-FCS-FMS-004 HLR-FCS-255 */
static void t_fms_terrain(void)
{
    uint8_t bad = 99u;
    /* reference elevation 10 m; cruise 300 m above it (310 m MSL), landing at the reference elevation */
    r_begin(8u, 10.0f);
    r_add(0.0f, 20000.0f, 300.0f, 40.0f, HAL_WPT_FLYBY);
    r_add(20000.0f, 20000.0f, 300.0f, 40.0f, HAL_WPT_FLYBY);
    r_add(20000.0f, 40000.0f, 300.0f, 40.0f, HAL_WPT_FLYBY);
    r_add(20000.0f, 43000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    /* every leg at or above its minimum: accepted, the minimum itself included */
    g_r.wpt[0].msa_cm = 25000;
    g_r.wpt[1].msa_cm = 31000;
    g_r.wpt[2].msa_cm = 20000;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_OK);
    /* leg 1 flown 1 cm below its minimum */
    g_r.wpt[1].msa_cm = 31001;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_TERRAIN);
    UT_EQ(bad, 1);
    /* a step climb: leg 2 at 800 m over a 700 m minimum, but entered from leg 1 at 310 m */
    g_r.wpt[1].msa_cm = 31000;
    g_r.wpt[2].alt_cm = 80000;
    g_r.wpt[2].msa_cm = 70000;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_TERRAIN);
    UT_EQ(bad, 2);
    /* the climb made one leg earlier: accepted */
    g_r.wpt[1].alt_cm = 80000;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_OK);
    /* the first leg is checked at its own level (it is entered from the ground) */
    g_r.wpt[0].msa_cm = 40000;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_TERRAIN);
    UT_EQ(bad, 0);
    g_r.wpt[0].msa_cm = 25000;
    /* the leg to the landing point is the approach: a minimum on it is not a refusal */
    g_r.wpt[3].msa_cm = 50000;
    r_seal();
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_OK);
    /* the FMS reports it as its own fault, with the waypoint, and does not load the route */
    g_r.wpt[1].msa_cm = 90000;
    r_seal();
    fms_reset();
    steps(2);
    UT_EQ(g_f.stat, ROUTE_E_TERRAIN);
    UT_EQ(g_f.tlm.route_stat, ROUTE_E_TERRAIN);
    UT_EQ(g_f.tlm.bad, 1);
    UT_ASSERT(!g_f.loaded);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_ROUTE_TERRAIN)) != 0u);
    UT_EQ(g_f.flt.detail[FMS_FLT_ROUTE_TERRAIN], 1);
    /* a new upload that clears the terrain is loaded and the fault goes */
    g_r.wpt[1].msa_cm = 31000;
    g_r.id = 9u;
    r_seal();
    steps(2);
    UT_EQ(g_f.stat, ROUTE_OK);
    UT_ASSERT(g_f.loaded);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_ROUTE_TERRAIN)) == 0u);
}

/* @verifies LLR-FCS-FMS-005 HLR-FCS-121 */
static void t_fms_load(void)
{
    r_begin(3u, 9.0f);
    r_add(0.0f, 3000.0f, 300.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(4000.0f, 3000.0f, 300.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(4000.0f, 6000.0f, 3.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    memset(&g_f, 0, sizeof(g_f));
    g_f.to = 2u;
    g_f.ga = 2u;
    fcs_fms_load(&g_f, &g_r);
    UT_ASSERT(g_f.loaded);
    UT_EQ(g_f.to, 0);
    UT_EQ(g_f.ga, 0);
    UT_EQ(g_f.phase, FMS_PREFLIGHT);
    UT_NEAR(g_f.alt_msl[0], 309.0f, 1e-4);
    UT_NEAR(g_f.alt_msl[2], 12.0f, 1e-4);
    /* lengths on the Earth between positions rounded to a position code (9 mm) */
    UT_NEAR(g_f.len[1], 4000.0f, 0.03);
    UT_NEAR(g_f.len[2], 3000.0f, 0.03);
    UT_NEAR(g_f.rem[0], 7000.0f, 0.05);
    UT_NEAR(g_f.rem[1], 3000.0f, 0.03);
    UT_NEAR(g_f.rem[2], 0.0f, 0.0);
    UT_NEAR(g_f.ma_alt, 12.0f + FMS_MA_HGT, 1e-4);
}

/* ---- Guidance maths ---------------------------------------------------------------------------- */

/* @verifies LLR-FCS-FMS-006 LLR-FCS-FMS-007 LLR-FCS-FMS-008 HLR-FCS-125 */
static void t_fms_geometry(void)
{
    float along;
    float cross;
    float rn;
    float re;
    /* leg from (100, 0) due east */
    fcs_fms_leg_pos(100.0f, 0.0f, 0.0f, 1.0f, 130.0f, 500.0f, &along, &cross);
    UT_NEAR(along, 500.0f, 1e-3);
    UT_NEAR(cross, -30.0f, 1e-3); /* north of an eastbound leg is left */
    fcs_fms_leg_pos(100.0f, 0.0f, 0.0f, 1.0f, 70.0f, 200.0f, &along, &cross);
    UT_NEAR(cross, 30.0f, 1e-3);
    /* on the line: L1 straight ahead */
    fcs_fms_ref_line(0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 400.0f, 200.0f, &rn, &re);
    UT_NEAR(rn, 0.0f, 1e-3);
    UT_NEAR(re, 600.0f, 1e-3);
    /* 120 m off with L1 = 200: the circle of radius L1 cuts the line 160 m ahead */
    fcs_fms_ref_line(0.0f, 0.0f, 0.0f, 1.0f, 120.0f, 400.0f, 200.0f, &rn, &re);
    UT_NEAR(rn, 0.0f, 1e-3);
    UT_NEAR(re, 560.0f, 1e-2);
    /* 1000 m off: 45 deg intercept, the point as far ahead as the aircraft is off */
    fcs_fms_ref_line(0.0f, 0.0f, 0.0f, 1.0f, -1000.0f, 400.0f, 200.0f, &rn, &re);
    UT_NEAR(re, 1400.0f, 1e-2);
    /* arc: centre at the origin, radius 500, aircraft due north, turning right (clockwise) */
    fcs_fms_ref_arc(0.0f, 0.0f, 500.0f, 1.0f, 500.0f, 0.0f, 250.0f, &rn, &re);
    UT_NEAR(rn, 500.0f * cosf(0.5f), 1e-2);
    UT_NEAR(re, 500.0f * sinf(0.5f), 1e-2);
    fcs_fms_ref_arc(0.0f, 0.0f, 500.0f, -1.0f, 500.0f, 0.0f, 250.0f, &rn, &re);
    UT_NEAR(re, -500.0f * sinf(0.5f), 1e-2);
    /* L1 longer than the arc allows: at most a quarter turn ahead */
    fcs_fms_ref_arc(0.0f, 0.0f, 100.0f, 1.0f, 100.0f, 0.0f, 1000.0f, &rn, &re);
    UT_NEAR(rn, 0.0f, 1e-2);
    UT_NEAR(re, 100.0f, 1e-2);
}

/* @verifies LLR-FCS-FMS-009 HLR-FCS-125 */
static void t_fms_l1(void)
{
    /* heading north at 40 m/s, reference point 200 m ahead and 100 m right */
    float a = fcs_fms_l1_accel(40.0f, 0.0f, 200.0f, 100.0f);
    float d = hypotf(200.0f, 100.0f);
    UT_NEAR(a, 2.0f * 1600.0f * (100.0f / d) / d, 1e-3);
    UT_NEAR(fcs_fms_l1_accel(40.0f, 0.0f, 200.0f, -100.0f), -a, 1e-3);
    UT_NEAR(fcs_fms_l1_accel(40.0f, 0.0f, 300.0f, 0.0f), 0.0f, 1e-6);
    /* behind: full turn toward it */
    UT_NEAR(fcs_fms_l1_accel(40.0f, 0.0f, -300.0f, 10.0f), 2.0f * 1600.0f / hypotf(300.0f, 10.0f), 1e-3);
    UT_NEAR(fcs_fms_l1_accel(40.0f, 0.0f, -300.0f, -10.0f), -2.0f * 1600.0f / hypotf(300.0f, 10.0f), 1e-3);
    UT_ASSERT(fcs_fms_l1_accel(40.0f, 0.0f, -300.0f, 0.0f) > 0.0f);
    /* no speed or no line of sight: nothing */
    UT_NEAR(fcs_fms_l1_accel(0.0f, 0.0f, 100.0f, 100.0f), 0.0f, 0.0);
    UT_NEAR(fcs_fms_l1_accel(40.0f, 0.0f, 0.0f, 0.0f), 0.0f, 0.0);
}

/* @verifies LLR-FCS-FMS-010 HLR-FCS-124 */
static void t_fms_turn_plan(void)
{
    fcs_fms_turn_t t;
    float r0 = 900.0f / (FCS_G * tanf(FMS_PHI_TURN));
    /* east then north: 90 deg left */
    UT_ASSERT(fcs_fms_turn_plan(0.0f, 1.0f, 1.0f, 0.0f, 30.0f, 5000.0f, 5000.0f, &t));
    UT_NEAR(t.radius, r0, 0.1);
    UT_NEAR(t.lead, r0, 0.1);
    UT_NEAR(t.dir, -1.0f, 0.0);
    /* east then south-east: 45 deg right */
    UT_ASSERT(fcs_fms_turn_plan(0.0f, 1.0f, -0.70710678f, 0.70710678f, 30.0f, 5000.0f, 5000.0f, &t));
    UT_NEAR(t.dir, 1.0f, 0.0);
    UT_NEAR(t.lead, r0 * tanf(0.3926991f), 0.1);
    /* short legs: lead at most half the shorter leg, radius with it */
    UT_ASSERT(fcs_fms_turn_plan(0.0f, 1.0f, 1.0f, 0.0f, 30.0f, 5000.0f, 200.0f, &t));
    UT_NEAR(t.lead, 100.0f, 1e-3);
    UT_NEAR(t.radius, 100.0f, 1e-2);
    /* slow: planned at FMS_TURN_V_MIN */
    UT_ASSERT(fcs_fms_turn_plan(0.0f, 1.0f, 1.0f, 0.0f, 2.0f, 5000.0f, 5000.0f, &t));
    UT_NEAR(t.radius, (FMS_TURN_V_MIN * FMS_TURN_V_MIN) / (FCS_G * tanf(FMS_PHI_TURN)), 0.01);
    /* straight on, or a reversal beyond 120 deg: no fly-by turn */
    UT_ASSERT(!fcs_fms_turn_plan(0.0f, 1.0f, 0.0f, 1.0f, 30.0f, 5000.0f, 5000.0f, &t));
    UT_ASSERT(!fcs_fms_turn_plan(0.0f, 1.0f, -0.866f, -0.5f, 30.0f, 5000.0f, 5000.0f, &t));
    UT_NEAR(t.lead, 0.0f, 0.0);
}

/* @verifies LLR-FCS-FMS-011 LLR-FCS-FMS-012 LLR-FCS-FMS-013 HLR-FCS-127 HLR-FCS-128 */
static void t_fms_profiles(void)
{
    UT_NEAR(fcs_fms_app_height(0.0f), FMS_HOVER_HGT, 1e-5);
    UT_NEAR(fcs_fms_app_height(-50.0f), FMS_HOVER_HGT, 1e-5);
    UT_NEAR(fcs_fms_app_height(1000.0f), FMS_HOVER_HGT + 1000.0f * FMS_TAN_APP, 1e-3);
    UT_NEAR(fcs_fms_app_height(3000.0f), FMS_HOVER_HGT + 2000.0f * FMS_TAN_APP + 1000.0f * FMS_TAN_DESC, 1e-3);
    /* the glide path is 7 deg, inside the 6..9 deg helicopter approach band */
    UT_NEAR(atanf(FMS_TAN_APP) * 57.29578f, 7.0f, 0.01);
    UT_NEAR(fcs_fms_stop_speed(0.0f), 0.0f, 0.0);
    UT_NEAR(fcs_fms_stop_speed(2.0f), 0.7f, 1e-5);           /* position-capture gain near the point */
    UT_NEAR(fcs_fms_stop_speed(500.0f), sqrtf(400.0f), 1e-3); /* 0.4 m/s^2 deceleration */
    UT_NEAR(fcs_fms_app_speed(1000.0f), 25.0f, 1e-4);
    UT_NEAR(fcs_fms_app_speed(200.0f), sqrtf(160.0f), 1e-3);
    UT_NEAR(fcs_fms_app_speed(FMS_D_FAF), FMS_V_APP, 1e-4);
    UT_NEAR(fcs_fms_app_speed(FMS_D_FAF + 1000.0f), sqrtf(625.0f + 600.0f), 1e-3);
}

/* ---- Upload and agreement ---------------------------------------------------------------------- */

static void final_route(uint32_t id)
{
    r_begin(id, 0.0f);
    r_add(0.0f, 1000.0f, 100.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 3000.0f, 0.0f, 25.0f, HAL_WPT_LAND);
    r_seal();
}

/* @verifies LLR-FCS-FMS-042 LLR-FCS-FMS-043 LLR-FCS-FMS-044 LLR-FCS-FMS-048 HLR-FCS-121 HLR-FCS-122 HLR-FCS-132 */
static void t_fms_agreement(void)
{
    final_route(5u);
    fms_reset();
    g_in.n_peer = 2u;
    g_in.peer_lane[0] = 1u;
    g_in.peer_lane[1] = 2u;
    g_in.peer_id[0] = 5u;
    g_in.peer_crc[0] = g_r.crc;
    g_in.peer_stat[0] = ROUTE_OK;
    g_in.peer_id[1] = 4u; /* lane C still has the previous upload */
    g_in.peer_crc[1] = 0x1234u;
    g_in.peer_stat[1] = ROUTE_OK;
    steps(1);
    UT_EQ(g_f.stat, ROUTE_PENDING);
    UT_EQ(g_f.own_stat, ROUTE_OK);
    UT_EQ(g_f.own_id, 5u);
    UT_ASSERT(!g_f.loaded && !g_f.avail);
    steps((int)FMS_STEPS(FMS_AGREE_MS));
    UT_EQ(g_f.stat, ROUTE_E_MISMATCH);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_ROUTE_MISMATCH)) != 0u);
    UT_EQ(g_f.flt.detail[FMS_FLT_ROUTE_MISMATCH], 1u << 2);
    /* lane C catches up: loaded, fault cleared */
    g_in.peer_id[1] = 5u;
    g_in.peer_crc[1] = g_r.crc;
    steps(1);
    UT_EQ(g_f.stat, ROUTE_OK);
    UT_ASSERT(g_f.loaded && g_f.avail);
    UT_EQ(g_f.flt.active & (1u << FMS_FLT_ROUTE_MISMATCH), 0);
    UT_EQ(g_f.tlm.route_stat, ROUTE_OK);
    UT_EQ(g_f.tlm.n_wpt, 2);
    /* a corrupted upload is rejected with its own fault and the loaded route is kept */
    final_route(6u);
    g_r.crc ^= 0x10u;
    steps(1);
    UT_EQ(g_f.stat, ROUTE_E_CRC);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_ROUTE_CRC)) != 0u);
    UT_EQ(g_f.route.id, 5u);
    /* a short final */
    r_begin(7u, 0.0f);
    r_add(0.0f, 1000.0f, 100.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 1200.0f, 0.0f, 25.0f, HAL_WPT_LAND);
    r_seal();
    steps(1);
    UT_EQ(g_f.stat, ROUTE_E_FINAL);
    UT_EQ(g_f.tlm.bad, 1);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_ROUTE_FINAL)) != 0u);
    UT_EQ(g_f.flt.active & (1u << FMS_FLT_ROUTE_CRC), 0);
    /* on the ground the mode is available only with the rotor running */
    final_route(8u);
    g_in.n_peer = 0u;
    g_in.on_ground = true;
    steps(1);
    UT_ASSERT(g_f.loaded && !g_f.avail);
    g_in.gnd_run = true;
    steps(1);
    UT_ASSERT(g_f.avail);
}

/* ---- Mission logic ----------------------------------------------------------------------------- */

/* @verifies LLR-FCS-FMS-019 LLR-FCS-FMS-020 LLR-FCS-FMS-022 LLR-FCS-FMS-023 LLR-FCS-FMS-050 HLR-FCS-124 */
static void t_fms_sequence_flyby(void)
{
    fcs_fms_turn_t t;
    r_begin(1u, 0.0f);
    r_add(0.0f, 2000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(2000.0f, 2000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(2000.0f, 6000.0f, 0.0f, 25.0f, HAL_WPT_LAND);
    r_seal();
    UT_ASSERT(fcs_fms_turn_plan(0.0f, 1.0f, 1.0f, 0.0f, 30.0f, 2000.0f, 2000.0f, &t));
    fms_reset();
    put(0.0f, 0.0f, 0.0f, 30.0f);
    steps(1);
    g_in.engaged = true;
    steps(1);
    UT_ASSERT(g_f.started);
    UT_EQ(g_f.phase, FMS_CRUISE);
    UT_EQ(g_f.to, 0);
    put(0.0f, 2000.0f - t.lead - 20.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.to, 0);
    UT_ASSERT(!g_f.turn);
    UT_ASSERT(g_f.pl_ok); /* the turn ahead is planned */
    put(0.0f, 2000.0f - t.lead + 5.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.to, 1);
    UT_ASSERT(g_f.turn);
    UT_NEAR(g_f.t_r, t.radius, 1.0);
    UT_NEAR(g_f.tc_n, t.radius, 1.0); /* left turn from east to north: centre north of the leg */
    UT_NEAR(g_f.tc_e, 2000.0f - t.lead, 1.0);
    UT_ASSERT(g_f.cmd.phi_cmd <= 0.0f || fabsf(g_f.cmd.phi_cmd) < 0.2f);
    /* past the end of the turn on the new leg: back to the leg line */
    put(t.lead + 5.0f, 2000.0f, 30.0f, 0.0f);
    steps(1);
    UT_ASSERT(!g_f.turn);
    UT_EQ(g_f.to, 1);
    /* the leg to the landing point: no fly-by turn at a stop; overshoot past the end sequences
       nothing but is reported */
    put(2000.0f + t.lead + 5.0f, 2000.0f, 30.0f, 0.0f);
    steps(1);
    UT_EQ(g_f.to, 2);
}

/* Before a small fly-by turn, with the L1 distance reaching past the turn's end, the reference
   point lies on the next leg, not further round the turn's circle (which would pull the aircraft
   inside the turn).
 * @verifies LLR-FCS-FMS-058 LLR-FCS-FMS-028 HLR-FCS-125 */
static void t_fms_ref_turn_end(void)
{
    fcs_fms_turn_t t;
    float u2n = -200.0f / hypotf(200.0f, 2000.0f);
    float u2e = 2000.0f / hypotf(200.0f, 2000.0f);
    float l1 = fmaxf(FMS_L1_MIN, FMS_L1_PER_V * 30.0f);
    float x0, s, turn, round, ex, rn, re, want, old_th, on, oe, old;
    r_begin(2u, 0.0f);
    r_add(0.0f, 2000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(-200.0f, 4000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(-200.0f, 8000.0f, 0.0f, 25.0f, HAL_WPT_LAND);
    r_seal();
    UT_ASSERT(fcs_fms_turn_plan(0.0f, 1.0f, u2n, u2e, 30.0f, 2000.0f, hypotf(200.0f, 2000.0f), &t));
    UT_NEAR(t.dir, 1.0, 1e-6); /* a right turn of 5.7 deg */
    fms_reset();
    put(0.0f, 0.0f, 0.0f, 30.0f);
    steps(1);
    g_in.engaged = true;
    steps(1);
    x0 = 2000.0f - t.lead - 40.0f;
    put(0.0f, x0, 0.0f, 30.0f);
    steps((int)FMS_STEPS(4000u)); /* the bank command settles (10 deg/s) */
    UT_EQ(g_f.to, 0);
    UT_ASSERT(g_f.pl_ok && !g_f.turn);
    /* the reference point: past the turn's end, on the next leg */
    s = x0 + l1;
    turn = 2.0f * atanf(t.lead / t.radius);
    round = (s - (2000.0f - t.lead)) / t.radius;
    UT_ASSERT(round > turn);
    ex = t.lead + ((round - turn) * t.radius);
    rn = u2n * ex;
    re = 2000.0f + (u2e * ex);
    want = atanf(fcs_fms_l1_accel(0.0f, 30.0f, rn, re - x0) / FCS_G);
    /* the point the circle would have given, as before */
    old_th = fminf(round, FMS_ARC_AHEAD_MAX);
    on = -t.radius + (t.radius * cosf(old_th));
    oe = (2000.0f - t.lead) + (t.radius * sinf(old_th));
    old = atanf(fcs_fms_l1_accel(0.0f, 30.0f, on, oe - x0) / FCS_G);
    printf("    bank %.2f deg: next leg %.2f deg, round the circle %.2f deg\n", (double)(g_f.cmd.phi_cmd * 57.29578f),
           (double)(want * 57.29578f), (double)(old * 57.29578f));
    UT_NEAR(g_f.cmd.phi_cmd, want, 0.005);
    UT_ASSERT(old - want > 0.05f);
}

/* @verifies LLR-FCS-FMS-021 LLR-FCS-FMS-023 LLR-FCS-FMS-039 HLR-FCS-124 */
static void t_fms_sequence_flyover_hover(void)
{
    int n;
    r_begin(2u, 0.0f);
    r_add(0.0f, 2000.0f, 300.0f, 30.0f, HAL_WPT_FLYOVER);
    r_add(2000.0f, 2000.0f, 300.0f, 30.0f, HAL_WPT_HOVER);
    r_add(2000.0f, 6000.0f, 0.0f, 25.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 0.0f, 0.0f, 30.0f);
    steps(1);
    g_in.engaged = true;
    steps(1);
    put(0.0f, 1995.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.to, 0); /* a fly-over point is not anticipated */
    put(0.0f, 2001.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.to, 1);
    /* arriving over the hover point slowly: capture, hover with position hold, then go on */
    put(1999.0f, 2000.0f, 0.5f, 0.0f);
    steps(1);
    UT_ASSERT(g_f.dwell);
    UT_ASSERT(g_out.hold);
    UT_ASSERT(fcs_geo_same(g_out.hold_g, g_r.wpt[1].pos)); /* the hover point itself, as a position */
    UT_ASSERT((g_out.ap_set & AP_HOVER) != 0u);
    UT_ASSERT(!g_f.cmd.lat); /* position hold, no lateral command */
    for (n = 0; n < (int)FMS_STEPS(FMS_DWELL_MS) - 5 && g_f.to == 1u; n++) steps(1);
    UT_EQ(g_f.to, 1);
    steps(10);
    UT_EQ(g_f.to, 2);
    UT_ASSERT(!g_f.dwell);
    UT_ASSERT((g_out.ap_clr & AP_HOVER) != 0u);
}

/* @verifies LLR-FCS-FMS-024 LLR-FCS-FMS-025 LLR-FCS-FMS-026 LLR-FCS-FMS-033 HLR-FCS-129 HLR-FCS-132 */
static void t_fms_gates(void)
{
    int n;
    float h_path;
    final_route(9u);
    fms_reset();
    put(0.0f, 500.0f, 0.0f, 30.0f);
    g_in.alt = 100.0f;
    steps(1);
    g_in.engaged = true;
    steps(1);
    put(0.0f, 1001.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.to, 1);
    /* 600 m to go: on the glide path, at the target speed */
    h_path = fcs_fms_app_height(600.0f);
    put(0.0f, 2400.0f, 0.0f, fcs_fms_app_speed(600.0f));
    g_in.alt = h_path;
    g_in.agl = h_path;
    steps(2);
    UT_EQ(g_f.phase, FMS_APPROACH);
    UT_ASSERT((g_f.tlm.flags & FMS_F_GATES) != 0u);
    UT_EQ(g_f.gate_bits, 0);
    /* 40 m low: the glide-path gate; a go-around after FMS_GATE_MS */
    g_in.alt = h_path - 40.0f;
    g_in.agl = g_in.alt;
    for (n = 0; n < (int)FMS_STEPS(FMS_GATE_MS) - 2 && g_f.phase == FMS_APPROACH; n++) steps(1);
    UT_EQ(g_f.phase, FMS_APPROACH);
    UT_ASSERT((g_f.gate_bits & FMS_GATE_PATH) != 0u);
    steps(4);
    UT_EQ(g_f.phase, FMS_GO_AROUND);
    UT_EQ(g_f.ga, 1);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_UNSTABLE)) != 0u);
    UT_ASSERT((g_f.flt.detail[FMS_FLT_UNSTABLE] & FMS_GATE_PATH) != 0u);
    /* the climb-out goes to the missed-approach altitude */
    steps(1);
    UT_NEAR(g_f.cmd.alt_tgt, FMS_MA_HGT, 1e-3);
    UT_ASSERT(g_f.cmd.hdot_cmd > 0.0f);
    /* 20 m right of the final track at the right height and speed: cross-track is not a gate yet */
    UT_ASSERT(FMS_GATE_XT > 20.0f);
}

/** Go round once on final_route 9 (landing at 3000 m east): 600 m out, 40 m low. */
static void ga_start(void)
{
    int n;
    float h_path;
    final_route(9u);
    fms_reset();
    put(0.0f, 500.0f, 0.0f, 30.0f);
    g_in.alt = 100.0f;
    steps(1);
    g_in.engaged = true;
    steps(1);
    put(0.0f, 1001.0f, 0.0f, 30.0f);
    steps(1);
    h_path = fcs_fms_app_height(600.0f);
    put(0.0f, 2400.0f, 0.0f, fcs_fms_app_speed(600.0f));
    g_in.alt = h_path - 40.0f;
    g_in.agl = g_in.alt;
    for (n = 0; n < (int)FMS_STEPS(FMS_GATE_MS) + 4 && g_f.phase != FMS_GO_AROUND; n++) steps(1);
}

/** Fly one step at a point of the racetrack (heading given as a unit vector, 35 m/s). */
static void ga_put(float n, float e, float un, float ue)
{
    put(n, e, 35.0f * un, 35.0f * ue);
    steps(1);
}

/* The landing point's minimum safe altitude is the go-around terrain minimum. A route with a wrong
   one under a correct CRC is refused only where any declared minimum is: out of FMS_ALT_MIN to
   FMS_ALT_MAX. In range it is loaded whatever the approach's altitudes (the approach is not held
   to a minimum), and it only sets the go-around's terrain minimum. */
/* @verifies HLR-FCS-343 HLR-FCS-252 LLR-FCS-FMS-286 */
static void t_fms_ga_msa_values(void)
{
    static const struct {
        int32_t cm;
        bool ok;
    } v[] = {
        { HAL_ROUTE_MSA_NONE, true }, { -50000, true }, { -50001, false }, { 0, true },
        { 15000, true },              { 300000, true }, { 600000, true },  { 600001, false },
        { 700000, false },            { INT32_MAX, false }, { INT32_MIN + 1, false },
    };
    uint8_t bad;
    size_t k;
    for (k = 0u; k < sizeof(v) / sizeof(v[0]); k++) {
        fcs_route_stat_t st;
        final_route(5u);
        g_r.wpt[1].msa_cm = v[k].cm;
        r_seal();
        bad = 0xFFu;
        st = fcs_fms_route_check(&g_r, &bad);
        if (v[k].ok) {
            UT_EQ(st, ROUTE_OK);
            g_f.up = g_r;
            fcs_fms_route_msa(&g_f);
            UT_EQ(g_f.ga_tmin_ok, v[k].cm != HAL_ROUTE_MSA_NONE);
            UT_NEAR(g_f.ga_tmin, (v[k].cm != HAL_ROUTE_MSA_NONE) ? (double)v[k].cm * 0.01 : 0.0, 1e-3);
            UT_ASSERT(!g_f.msa_ok[1]); /* not an en-route minimum */
        } else {
            UT_EQ(st, ROUTE_E_VALUE);
            UT_EQ(bad, 1);
        }
        /* the same value on an en-route waypoint below it is refused or not alike */
        final_route(5u);
        g_r.wpt[0].alt_cm = 600000;
        g_r.wpt[0].msa_cm = v[k].cm;
        r_seal();
        st = fcs_fms_route_check(&g_r, &bad);
        UT_EQ(st == ROUTE_E_VALUE, !v[k].ok);
    }
    /* a corrupted minimum: the CRC refuses it before any value is looked at */
    final_route(5u);
    g_r.wpt[1].msa_cm = 15000;
    r_seal();
    g_r.wpt[1].msa_cm = 15100;
    UT_EQ(fcs_fms_route_check(&g_r, &bad), ROUTE_E_CRC);
}

/* @verifies HLR-FCS-129 HLR-FCS-340 LLR-FCS-FMS-024 LLR-FCS-FMS-035 LLR-FCS-FMS-287 LLR-FCS-FMS-288
 *           LLR-FCS-FMS-289 LLR-FCS-FMS-290 LLR-FCS-FMS-291 LLR-FCS-FMS-293 LLR-FCS-FMS-294 LLR-FCS-FMS-295
 *           LLR-FCS-FMS-296 LLR-FCS-FMS-027 LLR-FCS-FMS-031 LLR-FCS-FMS-019 LLR-FCS-FMS-045 LLR-FCS-FMS-046
 *           LLR-FCS-FMS-028 */
static void t_fms_ga_racetrack(void)
{
    float r = fcs_fms_ga_radius(0.0f);
    float be;
    float half = 3.14159265f * r;
    int n;
    ga_start();
    UT_EQ(g_f.phase, FMS_GO_AROUND);
    UT_EQ(g_f.ga_way, FMS_GA_RIGHT);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_CLIMB);
    UT_NEAR(g_f.ga_r, r, 0.01);
    be = 2400.0f + g_f.ga_len;
    UT_ASSERT(g_f.ga_len > 500.0f && g_f.ga_len < PLN_GA_LEN);
    steps(1);
    UT_NEAR(g_f.tlm.spd_tgt, FMS_MA_SPD, 1e-3);
    UT_NEAR(g_f.cmd.alt_tgt, FMS_MA_HGT, 1e-3);
    UT_ASSERT((g_f.tlm.flags & FMS_F_FIX) != 0u);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_GA_NO_TERR) != 0u); /* the route declares no minimum */
    UT_ASSERT((g_f.tlm.flags2 & (FMS_F2_GA_LEFT | FMS_F2_GA_STRAIGHT | FMS_F2_GA_NEAR)) == 0u);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_GA_NO_TERRAIN)) != 0u);
    /* the way left: the climb-out, two half circles, the outbound leg, then the fix's 3 km */
    UT_NEAR(g_f.tlm.dtg, (be - 2400.0f) + half + be + half + 3000.0f, 2.0);
    /* near the climb-out's end the reference point is round the first half circle: bank right */
    for (n = 0; n < 40; n++) ga_put(0.0f, be - 20.0f, 0.0f, 1.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_CLIMB);
    UT_ASSERT(g_f.cmd.phi_cmd > 0.05f);
    /* past it: the first half circle, at the fix speed */
    ga_put(0.0f, be + 1.0f, 0.0f, 1.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_TURN1);
    UT_NEAR(g_f.tlm.spd_tgt, FMS_FIX_SPD, 1e-3);
    ga_put(-r, be + r, -1.0f, 0.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_TURN1);
    UT_NEAR(g_f.tlm.xte, 0.0, 0.5);
    UT_NEAR(g_f.tlm.dtg, (half / 2.0f) + be + half + 3000.0f, 3.0);
    UT_NEAR(g_f.tlm.crs, 3.14159265, 0.01); /* south */
    /* round by pi: the outbound leg */
    ga_put(-2.0f * r, be - 1.0f, 0.0f, -1.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_OUT);
    ga_put(-2.0f * r, 2.0f, 0.0f, -1.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_OUT);
    ga_put(-2.0f * r, -1.0f, 0.0f, -1.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_TURN2);
    ga_put(-r, -r, 1.0f, 0.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_TURN2);
    UT_EQ(g_f.phase, FMS_GO_AROUND);
    /* round by pi onto the final at the fix (3 km before the landing point): a new approach */
    ga_put(0.0f, 5.0f, 0.0f, 1.0f);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_NONE);
    UT_ASSERT(g_f.phase != FMS_GO_AROUND); /* CRUISE, then the en-route phase of the leg (here CLIMB: low) */
    UT_ASSERT(g_f.reentry);
    UT_ASSERT(!g_f.fix);
    UT_NEAR(g_f.from_e, 0.0, 0.5);
    UT_ASSERT((g_f.flt.active & ((1u << FMS_FLT_UNSTABLE) | (1u << FMS_FLT_GA_NO_TERRAIN))) == 0u);
    UT_EQ(g_f.ga, 1);
}

/* @verifies HLR-FCS-129 HLR-FCS-342 LLR-FCS-FMS-034 LLR-FCS-FMS-035 LLR-FCS-FMS-292 LLR-FCS-FMS-039
 *           LLR-FCS-FMS-027 LLR-FCS-FMS-031 LLR-FCS-FMS-046 */
static void t_fms_ga_stops(void)
{
    float be;
    ga_start();
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_CLIMB);
    /* after an equalisation the go-around is planned again from here, not counted */
    g_f.ga_seg = FMS_GA_SEG_NONE;
    g_f.fin_un = 0.0f;
    g_f.fin_ue = 0.0f; /* none kept: the final track of the path */
    g_f.ga = 3u;
    put(0.0f, 2500.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.ga, 3);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_CLIMB);
    UT_NEAR(g_f.fin_ue, 1.0, 1e-4);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_GA_LIMIT)) != 0u);
    be = 2500.0f + g_f.ga_len;
    /* the last go-around stops at the climb-out's end */
    put(0.0f, be - 5.0f, 0.0f, 5.0f);
    steps(1);
    UT_ASSERT(g_f.tlm.spd_tgt < 10.0f);
    put(0.0f, be + 1.0f, 0.0f, 1.0f);
    steps(1);
    UT_ASSERT(g_f.ga_hold);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_NONE);
    UT_ASSERT((g_out.ap_set & AP_HOVER) != 0u);
    UT_ASSERT((g_f.tlm.flags & FMS_F_HOLD) != 0u);
    /* ... or at the missed-approach altitude when reached first */
    g_f.ga_hold = false;
    g_in.alt = FMS_MA_HGT - FMS_MA_CAPTURE + 1.0f;
    put(0.0f, 2500.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.ga_seg, FMS_GA_SEG_CLIMB);
    steps(1);
    UT_ASSERT(g_f.ga_hold);
    /* no racetrack clear of the terrain: straight ahead, climbing to its minimum (at most
       PLN_ALT_MAX above the origin), FMS GA STRAIGHT, and a hover at the climb-out's end */
    g_f.ga_hold = false;
    g_f.ga = 1u;
    g_f.ga_tmin_ok = true;
    g_f.ga_tmin = 250.0f;
    g_in.alt = 40.0f;
    put(0.0f, 2500.0f, 0.0f, 30.0f);
    steps(1);
    UT_EQ(g_f.ga_way, FMS_GA_STRAIGHT);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_GA_STRAIGHT)) != 0u);
    steps(1);
    UT_NEAR(g_f.cmd.alt_tgt, 250.0, 1e-3);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_GA_STRAIGHT) != 0u);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_GA_NO_TERR) == 0u);
    be = 2500.0f + g_f.ga_len;
    put(0.0f, be + 1.0f, 0.0f, 1.0f);
    steps(1);
    UT_ASSERT(g_f.ga_hold);
    steps(1);
    UT_NEAR(g_f.cmd.alt_tgt, 250.0, 1e-3);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_GA_STRAIGHT)) != 0u); /* until a new path or mission */
}

/* @verifies LLR-FCS-FMS-027 LLR-FCS-FMS-032 HLR-FCS-130 */
static void t_fms_oei(void)
{
    r_begin(10u, 0.0f);
    r_add(0.0f, 8000.0f, 300.0f, 60.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 16000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 0.0f, 0.0f, 60.0f);
    g_in.alt = 200.0f;
    steps(1);
    g_in.engaged = true;
    steps(2);
    UT_NEAR(g_f.cmd.spd_cmd, FMS_V_CLIMB, 1e-4); /* 100 m under its level: the climb speed (LLR-FCS-FMS-281) */
    UT_NEAR(g_f.cmd.hdot_cmd, FMS_CLIMB_MAX, 1e-4);
    g_in.oei = true;
    steps(1);
    UT_NEAR(g_f.cmd.spd_cmd, FMS_V_OEI, 1e-4);
    UT_NEAR(g_f.cmd.hdot_cmd, FMS_CLIMB_OEI, 1e-4);
    UT_ASSERT((g_f.tlm.flags & FMS_F_OEI) != 0u);
    UT_EQ(g_out.ap_clr & AP_FMS, 0); /* the mission continues */
}

/* @verifies LLR-FCS-FMS-047 LLR-FCS-FMS-049 LLR-FCS-FMS-051 HLR-FCS-123 HLR-FCS-132 */
static void t_fms_nav_monitor(void)
{
    final_route(11u);
    fms_reset();
    put(0.0f, 0.0f, 0.0f, 30.0f);
    g_in.alt = 100.0f;
    steps(1);
    g_in.engaged = true;
    steps(1);
    UT_ASSERT(g_f.started);
    UT_EQ(g_out.ap_clr & AP_FMS, 0);
    /* navigation invalid: report it and drop the mode with the disconnect annunciation */
    g_in.nav_ok = false;
    steps(1);
    UT_ASSERT((g_out.ap_clr & AP_FMS) != 0u);
    UT_ASSERT(g_out.disc);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_NAV_LOST)) != 0u);
    UT_ASSERT(!g_f.avail);
    /* not finite: report it and give no command */
    g_in.nav_ok = true;
    g_in.ve = NAN;
    steps(1);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_NAV_RANGE)) != 0u);
    UT_ASSERT((g_out.ap_clr & AP_FMS) != 0u);
    UT_ASSERT(!g_f.cmd.lat && !g_f.cmd.vert);
    /* a position beyond 89 deg of latitude cannot be used either */
    put(0.0f, 300.0f, 0.0f, 30.0f);
    g_in.pos.lat = ut_code(89.5);
    g_in.engaged = true;
    steps(1);
    UT_ASSERT((g_f.flt.active & (1u << FMS_FLT_NAV_RANGE)) != 0u);
    UT_ASSERT((g_out.ap_clr & AP_FMS) != 0u);
    UT_ASSERT(!g_f.cmd.lat && !g_f.cmd.vert);
    g_in.engaged = false;
    /* valid again: the mission resumes on the same leg when engaged again */
    put(0.0f, 300.0f, 0.0f, 30.0f);
    steps(1);
    UT_ASSERT(g_f.avail);
    UT_EQ(g_f.flt.active & (1u << FMS_FLT_NAV_RANGE), 0);
    UT_ASSERT(g_f.started);
    UT_EQ(g_f.to, 0);
    /* touchdown ends the mission and drops the FMS and HOVER modes */
    g_in.on_ground = true;
    steps(1);
    UT_EQ(g_f.phase, FMS_LANDED);
    UT_ASSERT(!g_f.started);
    UT_EQ(g_out.ap_clr, AP_FMS | AP_HOVER);
}

/* ---- Height above ground: flight-plan aerodrome elevation ------------------------------------- */

/* @verifies LLR-FCS-FMS-005 LLR-FCS-FMS-061 LLR-FCS-FMS-062 LLR-FCS-FMS-063 HLR-FCS-134 */
static void t_fms_field_elev(void)
{
    float e = -1.0f;
    uint32_t bit = 1u << FMS_FLT_ELEV;
    int n_trip = (int)FMS_STEPS(FMS_ELEV_MS);
    fms_reset();
    UT_ASSERT(!fcs_fms_field_elev(&g_f, &e)); /* no route */
    UT_NEAR(e, 0.0f, 0.0);
    r_begin(21u, 132.0f);
    r_add(0.0f, 3000.0f, 300.0f, 40.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 6000.0f, 20.0f, 30.0f, HAL_WPT_LAND); /* destination 20 m above the departure */
    r_seal();
    put(0.0f, 0.0f, 0.0f, 0.0f);
    g_in.on_ground = true;
    g_in.ra_ok = true;
    g_in.gnd_ok = true;
    g_in.gnd_elev = 140.0f; /* within FMS_ELEV_TOL */
    steps(2);
    UT_ASSERT(g_f.loaded);
    UT_ASSERT(g_f.elev_ok);
    UT_NEAR(g_f.elev, 132.0f, 1e-4); /* departure before the descent */
    g_f.phase = (uint8_t)FMS_DESCENT;
    UT_ASSERT(fcs_fms_field_elev(&g_f, &e));
    UT_NEAR(e, 152.0f, 1e-4); /* destination from the descent on */
    g_f.phase = (uint8_t)FMS_GO_AROUND;
    UT_ASSERT(fcs_fms_field_elev(&g_f, &e));
    UT_NEAR(e, 152.0f, 1e-4);
    g_f.phase = (uint8_t)FMS_PREFLIGHT;

    /* the radar sees the departure 50 m higher: trips after FMS_ELEV_MS, detail 1 */
    g_in.gnd_elev = 182.0f;
    steps(n_trip);
    UT_ASSERT(g_f.elev_ok);
    UT_EQ(g_f.flt.active & bit, 0);
    steps(2);
    UT_ASSERT(!g_f.elev_ok && g_f.elev_bad);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    UT_EQ(g_f.flt.detail[FMS_FLT_ELEV], 1);
    /* a new route clears it */
    fcs_fms_load(&g_f, &g_r);
    UT_ASSERT(!g_f.elev_bad && g_f.elev_timer == 0u);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_ASSERT(fcs_fms_field_elev(&g_f, &e));

    /* away from both aerodromes, or without the radar: no comparison */
    g_in.on_ground = false;
    put(0.0f, 1500.0f, 0.0f, 0.0f);
    steps(n_trip + 5);
    UT_ASSERT(g_f.elev_ok);
    put(0.0f, 0.0f, 0.0f, 0.0f);
    g_in.ra_ok = false;
    steps(n_trip + 5);
    UT_ASSERT(g_f.elev_ok);
    UT_EQ(g_f.elev_timer, 0);

    /* near the landing point: compared with the destination (152 m), detail 2 */
    g_in.ra_ok = true;
    put(100.0f, 6300.0f, 0.0f, 0.0f);
    g_in.gnd_elev = 160.0f;
    steps(n_trip + 5);
    UT_ASSERT(g_f.elev_ok);
    g_in.gnd_elev = 100.0f;
    steps(n_trip + 2);
    UT_ASSERT(!g_f.elev_ok);
    UT_EQ(g_f.flt.detail[FMS_FLT_ELEV], 2);
}

/* ---- Cross-lane equalisation ------------------------------------------------------------------- */

/** Lanes B and C report route g_r with these active waypoints and phases. */
static void peers_state(uint8_t leg_b, uint8_t ph_b, uint8_t leg_c, uint8_t ph_c)
{
    g_in.n_eq = 2u;
    g_in.eq_lane[0] = 1u;
    g_in.eq_lane[1] = 2u;
    g_in.eq_id[0] = g_r.id;
    g_in.eq_id[1] = g_r.id;
    g_in.eq_crc[0] = g_r.crc;
    g_in.eq_crc[1] = g_r.crc;
    g_in.eq_path_crc[0] = g_r.crc; /* the route flown as uploaded: its path CRC is the route's */
    g_in.eq_path_crc[1] = g_r.crc;
    g_in.eq_leg[0] = leg_b;
    g_in.eq_phase[0] = ph_b;
    g_in.eq_leg[1] = leg_c;
    g_in.eq_phase[1] = ph_c;
}

/* @verifies HLR-FCS-212 HLR-FCS-213 LLR-FCS-FMS-064 LLR-FCS-FMS-065 LLR-FCS-FMS-066 LLR-FCS-FMS-067
   LLR-FCS-FMS-068 LLR-FCS-FMS-069 LLR-FCS-FMS-070 */
static void t_fms_equalise(void)
{
    const int eq = (int)FMS_STEPS(FMS_EQ_MS);
    const int dis = (int)FMS_STEPS(FMS_DISAGREE_MS);
    const uint32_t bit = 1u << FMS_FLT_DISAGREE;
    uint8_t ph;
    r_begin(1u, 0.0f);
    r_add(0.0f, 20000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(20000.0f, 20000.0f, 300.0f, 30.0f, HAL_WPT_FLYBY);
    r_add(20000.0f, 60000.0f, 0.0f, 25.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 0.0f, 0.0f, 30.0f);
    steps(1);
    g_in.engaged = true;
    steps(1);
    ph = g_f.phase;
    UT_EQ(ph, FMS_CRUISE);
    UT_EQ(g_f.to, 0);
    /* the lanes agree: nothing to do */
    peers_state(0u, ph, 0u, ph);
    steps(2 * dis);
    UT_EQ(g_f.dis_lanes, 0);
    UT_EQ(g_f.eq_count, 0);
    UT_EQ(g_f.flt.active & bit, 0);
    /* B and C have sequenced to waypoint 1 and this lane has not: after FMS_EQ_MS it takes their
       leg, starting it at waypoint 0 */
    peers_state(1u, ph, 1u, ph);
    steps(eq - 1);
    UT_EQ(g_f.to, 0);
    UT_EQ(g_f.dis_lanes, (1u << 1) | (1u << 2));
    UT_EQ(g_f.eq_count, 0);
    steps(1);
    UT_EQ(g_f.to, 1);
    UT_EQ(g_f.eq_count, 1);
    UT_EQ(g_f.dis_lanes, 0);
    UT_ASSERT(fcs_geo_same(g_f.from_g, g_r.wpt[0].pos)); /* the leg starts at waypoint 0 */
    steps(1);
    /* in the flight frame: the frame of waypoint 1 in the coordinates of the route, which two
       tangent frames 28 km apart keep to about d^2 D / R^2 = 0.4 m at 20 km */
    UT_NEAR(g_f.from_e, 20000.0, 1.0);
    UT_NEAR(g_f.from_n, 0.0, 1.0);
    UT_EQ(g_f.phase, ph);
    UT_EQ(g_f.flt.active & bit, 0);
    /* C alone differs: this lane is in the majority and keeps its state; after FMS_DISAGREE_MS it
       reports lane C */
    peers_state(1u, ph, 2u, ph);
    steps(dis - 1);
    UT_EQ(g_f.to, 1);
    UT_EQ(g_f.dis_lanes, 1u << 2);
    UT_EQ(g_f.flt.active & bit, 0);
    steps(1);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    UT_EQ(g_f.flt.detail[FMS_FLT_DISAGREE], 1u << 2);
    UT_EQ(g_f.eq_count, 1);
    /* C agrees again: the fault clears in the next step */
    peers_state(1u, ph, 1u, ph);
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_EQ(g_f.dis_lanes, 0);
    /* a phase difference alone is a disagreement */
    peers_state(1u, ph, 1u, FMS_DESCENT);
    steps(1);
    UT_EQ(g_f.dis_lanes, 1u << 2);
    /* B and C agree on another route: never taken over (a route comes only from an upload), and
       reported after FMS_DISAGREE_MS */
    peers_state(1u, ph, 1u, ph);
    g_in.eq_id[0] = 9u;
    g_in.eq_id[1] = 9u;
    steps(dis);
    UT_EQ(g_f.eq_count, 1);
    UT_EQ(g_f.route.id, 1u);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    UT_EQ(g_f.flt.detail[FMS_FLT_DISAGREE], (1u << 1) | (1u << 2));
    /* one other lane only: no majority to take a state from */
    peers_state(2u, ph, 2u, ph);
    g_in.n_eq = 1u;
    steps(2 * eq);
    UT_EQ(g_f.to, 1);
    UT_EQ(g_f.eq_count, 1);
    UT_EQ(g_f.dis_lanes, 1u << 1);
    /* nothing to compare with: no disagreement */
    g_in.n_eq = 0u;
    steps(1);
    UT_EQ(g_f.dis_lanes, 0);
    UT_EQ(g_f.flt.active & bit, 0);
}

/* ---- Minimum safe altitude in flight ----------------------------------------------------------- */

/** A route over high ground then down to an aerodrome at the reference elevation (0 m):
    40 km at 1500 m (minimum 1300 m), a short 3 km leg at 600 m (minimum 500 m), a 12 km leg at
    600 m without a minimum, and the landing point. */
static void msa_route(uint32_t id)
{
    r_begin(id, 0.0f);
    r_add(0.0f, 40000.0f, 1500.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 43000.0f, 600.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 55000.0f, 600.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 58000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    g_r.wpt[0].msa_cm = 130000;
    g_r.wpt[1].msa_cm = 50000;
    g_r.wpt[3].msa_cm = 90000; /* the landing point's: the go-around terrain minimum, no en-route floor */
    r_seal();
}

/** Engage the mission in flight at an altitude on the first leg, e m east of the reference point. */
static void msa_join(float e, float alt)
{
    fms_reset();
    put(0.0f, e, 0.0f, 50.0f);
    g_in.alt = alt;
    g_in.agl = alt;
    steps(1);
    g_in.engaged = true;
    steps(2);
}

/* @verifies LLR-FCS-FMS-260 LLR-FCS-FMS-261 LLR-FCS-FMS-262 LLR-FCS-FMS-263 LLR-FCS-FMS-285 HLR-FCS-256
             HLR-FCS-259 */
static void t_fms_msa_floor(void)
{
    msa_route(31u);
    msa_join(30000.0f, 1500.0f);
    UT_EQ(g_f.stat, ROUTE_OK);
    UT_ASSERT(g_f.msa_ok[0] && g_f.msa_ok[1] && !g_f.msa_ok[2] && !g_f.msa_ok[3]); /* none on the landing leg */
    UT_ASSERT(g_f.ga_tmin_ok);
    UT_NEAR(g_f.ga_tmin, 900.0, 1e-3);
    UT_NEAR(g_f.msa[0], 1300.0, 1e-3);
    UT_NEAR(g_f.msa[1], 500.0, 1e-3);
    UT_EQ(g_f.to, 0);
    UT_NEAR(g_f.cmd.alt_tgt, 1500.0, 0.5); /* level */
    UT_NEAR(g_f.tlm.msa, 1300.0, 1e-3);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_MSA) != 0u);
    /* 1 km before the waypoint: the 4 deg path down to the next waypoint (600 m, 3 km on) is at
       600 + 4000 x tan(4 deg) = 880 m, far below the leg's minimum: the target stays at 1300 m */
    put(0.0f, 39000.0f, 0.0f, 50.0f);
    steps(1);
    UT_EQ(g_f.to, 0);
    UT_NEAR(g_f.cmd.alt_tgt, 1300.0, 0.5);
    UT_ASSERT(g_f.cmd.alt_tgt > 600.0f + 4000.0f * FMS_TAN_DESC + 300.0f);
    /* past the waypoint the leg allows the descent: down the 4 deg gradient from the 1300 m the
       target was at when the leg began (LLR-FCS-FMS-285), not in a step to the leg's 600 m */
    put(0.0f, 40100.0f, 0.0f, 50.0f);
    steps(1);
    UT_EQ(g_f.to, 1);
    UT_NEAR(g_f.tlm.msa, 500.0, 1e-3);
    UT_ASSERT(g_f.ramp_on);
    UT_NEAR(g_f.cmd.alt_tgt, 1300.0f - 100.0f * FMS_TAN_DESC, 2.0);
    put(0.0f, 41500.0f, 0.0f, 50.0f);
    steps(1);
    UT_NEAR(g_f.cmd.alt_tgt, 1300.0f - 1500.0f * FMS_TAN_DESC, 2.0);
    UT_EQ(g_f.phase, FMS_DESCENT);
    UT_ASSERT(g_f.cmd.hdot_cmd < -3.0f && g_f.cmd.hdot_cmd >= -FMS_DESC_MAX);
    /* the third leg declares none: the ramp goes on from where the target was, to the leg's
       level, and the telemetry says there is no minimum */
    put(0.0f, 42900.0f, 0.0f, 50.0f); /* 100 m before the waypoint: 2.9 km down the ramp */
    g_in.alt = 1100.0f;
    g_in.agl = 1100.0f;
    steps(1);
    UT_EQ(g_f.to, 1);
    UT_NEAR(g_f.cmd.alt_tgt, 1300.0f - 2900.0f * FMS_TAN_DESC, 2.0);
    put(0.0f, 43100.0f, 0.0f, 50.0f);
    steps(1);
    UT_EQ(g_f.to, 2);
    UT_NEAR(g_f.tlm.msa, 0.0, 0.0);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_MSA) == 0u);
    UT_ASSERT(g_f.ramp_on);
    UT_ASSERT(g_f.cmd.alt_tgt < 1300.0f - 2900.0f * FMS_TAN_DESC + 1.0f && g_f.cmd.alt_tgt > 1050.0f);
    put(0.0f, 50500.0f, 0.0f, 50.0f); /* 7.5 km on: the ramp has reached the level */
    g_in.alt = 600.0f;
    g_in.agl = 600.0f;
    steps(2);
    UT_ASSERT(!g_f.ramp_on);
    UT_NEAR(g_f.cmd.alt_tgt, 600.0, 0.5);
    /* the same route without minima: the early descent as before (the floor is the only change) */
    msa_route(32u);
    g_r.wpt[0].msa_cm = HAL_ROUTE_MSA_NONE;
    g_r.wpt[1].msa_cm = HAL_ROUTE_MSA_NONE;
    r_seal();
    msa_join(30000.0f, 1500.0f);
    put(0.0f, 39000.0f, 0.0f, 50.0f);
    steps(1);
    UT_NEAR(g_f.cmd.alt_tgt, 600.0f + 4000.0f * FMS_TAN_DESC, 2.0);
    /* a minimum above the approach path: the descent to land is the way below it. A route whose
       last en-route leg (to the fix 3 km out) has a minimum of 500 m */
    r_begin(33u, 0.0f);
    r_add(0.0f, 20000.0f, 600.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 23000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    g_r.wpt[0].msa_cm = 50000;
    r_seal();
    msa_join(10000.0f, 600.0f);
    UT_NEAR(g_f.cmd.alt_tgt, 600.0, 0.5);
    put(0.0f, 19000.0f, 0.0f, 50.0f); /* 4 km from the landing point: the path is at 15 + 245.6 + 139.9 */
    steps(1);
    UT_EQ(g_f.to, 0);
    UT_NEAR(g_f.cmd.alt_tgt, fcs_fms_app_height(4000.0f), 1.0);
    UT_ASSERT(g_f.cmd.alt_tgt < 500.0f);
}

/* @verifies LLR-FCS-FMS-264 LLR-FCS-FMS-265 LLR-FCS-FMS-266 LLR-FCS-FMS-046 LLR-FCS-FMS-050 HLR-FCS-257 */
static void t_fms_msa_monitor(void)
{
    const uint32_t bit = 1u << FMS_FLT_BELOW_MSA;
    const float grad = 0.033f;
    int n = (int)FMS_STEPS(FMS_MSA_MS);
    float line;
    /* The mission starts on the ground where the aircraft stands, which is not the route's
       reference point: a spot 2 km north and 1.5 km west of it, 12 m above its elevation (a
       helipad or a runway end after START AT an airport). The climb-out line starts there. */
    msa_route(34u);
    fms_reset();
    put(2000.0f, -1500.0f, 0.0f, 0.0f);
    g_in.on_ground = true;
    g_in.alt = 12.0f;
    g_in.agl = 0.0f;
    steps(1);
    g_in.engaged = true;
    steps(2);
    UT_ASSERT(g_f.started && g_f.dep_ok);
    UT_EQ(g_f.phase, FMS_TAKEOFF);
    UT_NEAR(g_f.dep_alt, 12.0, 1e-4);
    UT_NEAR(g_f.min_alt, 0.0, 0.0); /* on the ground: none applies */
    /* 30 km east of the reference point: 31.56 km from the start, the line is at 12 + 1041.6 m */
    line = 12.0f + grad * hypotf(2000.0f, 31500.0f);
    g_in.on_ground = false;
    put(0.0f, 30000.0f, 0.0f, 50.0f);
    g_in.alt = 1500.0f;
    g_in.agl = 1500.0f;
    steps(n + 5);
    UT_EQ(g_f.to, 0);
    UT_NEAR(g_f.min_alt, line, 2.0);
    UT_ASSERT(fabsf(g_f.min_alt - grad * 30000.0f) > 60.0f); /* not the line from the reference point */
    UT_EQ(g_f.flt.active & bit, 0); /* in cruise at 1500 m: nothing */
    /* the crew takes over and descends: 20 m under the minimum that applies is inside the tolerance */
    g_in.engaged = false;
    g_in.alt = line - 20.0f;
    steps(n + 5);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_ASSERT(g_f.started); /* the mission is under way: the monitor works whoever flies */
    /* 40 m under: reported after FMS_MSA_MS, with the leg, and in the telemetry */
    g_in.alt = line - 40.0f;
    steps(n - 1);
    UT_EQ(g_f.flt.active & bit, 0);
    steps(2);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    UT_EQ(g_f.flt.detail[FMS_FLT_BELOW_MSA], 0);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_BELOW_MSA) != 0u);
    UT_NEAR(g_f.tlm.min_alt, line, 2.0);
    /* back above: cleared at once, and the time starts again */
    g_in.alt = line + 10.0f;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    g_in.alt = line - 100.0f;
    steps(n - 1);
    UT_EQ(g_f.flt.active & bit, 0);
    /* a lane that took the mission from the other lanes has no start of its own: the line from
       the route's reference point and elevation (0.033 x 30 km) */
    g_f.dep_ok = false;
    g_in.alt = 1500.0f;
    steps(1);
    UT_NEAR(g_f.min_alt, grad * 30000.0f, 2.0);
    g_f.dep_ok = true;
    /* 39.8 km out the line is above the leg's minimum: the minimum itself applies (1300 m) */
    put(0.0f, 39800.0f, 0.0f, 50.0f);
    g_in.alt = 1280.0f;
    steps(n + 5);
    UT_NEAR(g_f.min_alt, 1300.0, 1e-3);
    UT_EQ(g_f.flt.active & bit, 0);
    g_in.alt = 1260.0f;
    steps(n + 5);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    /* on the ground the mission has ended: not below, and no start is kept */
    g_in.on_ground = true;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_ASSERT(!g_f.started && !g_f.dep_ok);
    /* a mission joined in flight under the minimum: the line starts at the altitude it is joined
       at, so it is not below at once, and is when it does not climb (165 m under 5 km on) */
    msa_route(35u);
    msa_join(30000.0f, 800.0f);
    steps(n + 5);
    UT_NEAR(g_f.dep_alt, 800.0, 1e-4);
    UT_NEAR(g_f.min_alt, 800.0, 1.0);
    UT_EQ(g_f.flt.active & bit, 0);
    put(0.0f, 35000.0f, 0.0f, 50.0f);
    steps(n - 1);
    UT_NEAR(g_f.min_alt, 800.0f + grad * 5000.0f, 2.0);
    UT_EQ(g_f.flt.active & bit, 0);
    steps(2);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    /* navigation data that is not finite: not below, none applies */
    g_in.ve = NAN;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_NEAR(g_f.min_alt, 0.0, 0.0);
    /* a leg without a minimum: no monitor */
    msa_route(36u);
    msa_join(39800.0f, 1500.0f);
    put(0.0f, 45000.0f, 0.0f, 50.0f);
    steps(2); /* sequences to the second and third legs */
    put(0.0f, 46000.0f, 0.0f, 50.0f);
    g_in.alt = 100.0f;
    steps(n + 5);
    UT_EQ(g_f.to, 2);
    UT_EQ(g_f.flt.active & bit, 0);
    /* the approach path is the way below the minimum: on the leg to the fix at 500 m minimum,
       4 km from the landing point the path is at 400 m and the aircraft on it is not below */
    r_begin(37u, 0.0f);
    r_add(0.0f, 20000.0f, 600.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 23000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    g_r.wpt[0].msa_cm = 50000;
    r_seal();
    msa_join(10000.0f, 600.0f);
    put(0.0f, 19000.0f, 0.0f, 40.0f);
    g_in.alt = fcs_fms_app_height(4000.0f);
    g_in.agl = g_in.alt;
    steps(n + 5);
    UT_NEAR(g_f.min_alt, fcs_fms_app_height(4000.0f), 1.0);
    UT_EQ(g_f.flt.active & bit, 0);
    g_in.alt -= 45.0f; /* 45 m under the path */
    steps(n + 5);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    /* before the mission starts: nothing, whatever the altitude */
    fms_reset();
    put(0.0f, 19000.0f, 0.0f, 40.0f);
    g_in.alt = 50.0f;
    steps(n + 5);
    UT_ASSERT(!g_f.started);
    UT_EQ(g_f.flt.active & bit, 0);
}

/* ---- Climb speed ------------------------------------------------------------------------------ */

/* @verifies LLR-FCS-FMS-280 LLR-FCS-FMS-281 LLR-FCS-FMS-282 LLR-FCS-FMS-283 LLR-FCS-FMS-284 LLR-FCS-FMS-027
             HLR-FCS-259 */
static void t_fms_climb_speed(void)
{
    const int k4s = (int)lroundf(4.0f / FMS_DT); /* steps in 4 s: 1 m/s of grant at 0.25 m/s2 */
    /* a 70 m/s leg at 1500 m, joined at 300 m: the mission climbs at the climb speed */
    r_begin(51u, 0.0f);
    r_add(0.0f, 100000.0f, 1500.0f, 70.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 103000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 5000.0f, 0.0f, 40.0f);
    g_in.alt = 300.0f;
    g_in.agl = 300.0f;
    steps(1);
    g_in.engaged = true;
    steps(3);
    UT_EQ(g_f.phase, FMS_CLIMB);
    UT_ASSERT(g_f.climb_spd);
    UT_NEAR(g_f.cmd.spd_cmd, 50.0, 1e-3);
    /* still 20 m under the target: between the two bands the state is kept */
    g_in.alt = 1480.0f;
    g_in.agl = 1480.0f;
    steps(3);
    UT_ASSERT(g_f.climb_spd);
    UT_NEAR(g_f.cmd.spd_cmd, 50.0, 1e-3);
    /* 10 m under: the climb has ended; the speed above the climb speed waits for the level */
    g_in.alt = 1490.0f;
    steps(3);
    UT_ASSERT(!g_f.climb_spd);
    UT_NEAR(g_f.cmd.spd_cmd, 50.0, 1e-3);
    UT_NEAR(g_f.spd_grant, 0.0, 0.0);
    /* 3 m under: granted at 0.25 m/s2 */
    g_in.alt = 1497.0f;
    steps(1);
    steps(k4s);
    UT_NEAR(g_f.spd_grant, 1.0, 0.02);
    UT_NEAR(g_f.cmd.spd_cmd, 51.0, 0.02);
    /* 10 m under: kept; 20 m under (the power does not hold the level): taken back */
    g_in.alt = 1490.0f;
    steps(k4s);
    UT_NEAR(g_f.spd_grant, 1.0, 0.03);
    g_in.alt = 1480.0f;
    steps(1);
    steps(k4s / 2);
    UT_NEAR(g_f.spd_grant, 0.5, 0.03);
    UT_ASSERT(!g_f.climb_spd);
    /* back at the level: up to the leg's speed, and no further */
    g_in.alt = 1500.0f;
    steps(1);
    steps(20 * k4s);
    UT_NEAR(g_f.spd_grant, 20.0, 1e-3);
    UT_NEAR(g_f.cmd.spd_cmd, 70.0, 1e-3);
    /* 30 m low in the cruise (a gust, a turn) is not a climb, but takes speed back */
    g_in.alt = 1470.0f;
    steps(1);
    steps(k4s);
    UT_ASSERT(!g_f.climb_spd);
    UT_NEAR(g_f.cmd.spd_cmd, 69.0, 0.03);
    /* 60 m low is a climb: the climb speed at once, until 15 m under */
    g_in.alt = 1440.0f;
    steps(3);
    UT_ASSERT(g_f.climb_spd);
    UT_NEAR(g_f.cmd.spd_cmd, 50.0, 1e-3);
    UT_NEAR(g_f.spd_grant, 0.0, 0.0);
    /* above the target the climb has ended, and the descent has its own speed (below) */
    g_in.alt = 1800.0f;
    steps(3);
    UT_ASSERT(!g_f.climb_spd);
    /* a mission joined at speed keeps it: the grant starts at the ground speed's excess */
    g_in.alt = 1500.0f;
    steps(3); /* level again: CRUISE */
    UT_EQ(g_f.phase, FMS_CRUISE);
    g_in.engaged = false;
    steps(2);
    put(0.0f, 6000.0f, 0.0f, 66.0f);
    g_in.alt = 1500.0f;
    g_in.engaged = true;
    steps(2);
    UT_NEAR(g_f.cmd.spd_cmd, 66.0, 0.1);
    /* down the descent path the speed is the descent speed: 4 deg at 50 m/s is 3.5 m/s of the
       4 m/s the FMS descends at */
    g_in.alt = 1500.0f;
    steps((int)lroundf(81.0f / FMS_DT));
    UT_NEAR(g_f.cmd.spd_cmd, 70.0, 1e-3);
    g_f.phase = (uint8_t)FMS_DESCENT;
    g_in.alt = 1700.0f; /* above the path: the descent goes on */
    steps(2);
    UT_EQ(g_f.phase, FMS_DESCENT);
    UT_NEAR(g_f.cmd.spd_cmd, FMS_V_DESC, 1e-3);
    UT_ASSERT(FMS_V_DESC * FMS_TAN_DESC < FMS_DESC_MAX - 0.4f);
    /* a leg slower than the climb speed climbs at its own speed */
    r_begin(52u, 0.0f);
    r_add(0.0f, 100000.0f, 1500.0f, 40.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 103000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 5000.0f, 0.0f, 40.0f);
    g_in.alt = 300.0f;
    steps(1);
    g_in.engaged = true;
    steps(3);
    UT_ASSERT(g_f.climb_spd);
    UT_NEAR(g_f.cmd.spd_cmd, 40.0, 1e-3);
    /* one engine inoperative: its own, lower, limit */
    g_in.oei = true;
    steps(2);
    UT_NEAR(g_f.cmd.spd_cmd, FMS_V_OEI, 1e-3);
}

/* ---- Fuel at the destination ------------------------------------------------------------------ */

/* @verifies LLR-FCS-FMS-270 LLR-FCS-FMS-271 LLR-FCS-FMS-272 HLR-FCS-258 */
static void t_fms_fuel(void)
{
    const uint32_t bit = 1u << FMS_FLT_FUEL_DEST;
    int n = (int)FMS_STEPS(FMS_FUEL_MS);
    float burnt, res;
    /* 100 km east at 50 m/s and 300 m, then the landing leg; joined 20 km out, in cruise */
    r_begin(41u, 0.0f);
    r_add(0.0f, 100000.0f, 300.0f, 50.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 103000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 20000.0f, 0.0f, 50.0f);
    g_in.fuel_ok = true;
    g_in.fuel_kg = 300.0f;
    g_in.burn_kgh = 200.0f;
    steps(n + 5);
    /* before the mission starts: no prediction */
    UT_ASSERT(!g_f.started && !g_f.fuel_pred);
    UT_EQ(g_f.tlm.flags2 & (FMS_F2_FUEL | FMS_F2_FUEL_LOW), 0);
    /* joined in flight under its level the mission climbs: none yet (the burn of a climb is not
       the cruise's) */
    g_in.alt = 100.0f;
    g_in.engaged = true;
    steps(2);
    UT_ASSERT(g_f.started);
    UT_EQ(g_f.phase, FMS_CLIMB);
    UT_ASSERT(!g_f.fuel_pred);
    g_in.alt = 300.0f;
    g_f.phase = (uint8_t)FMS_CRUISE;
    steps(1);
    /* 80 km to go at 50 m/s, 3 km at 30 m/s and the landing: about 1700 s and more, at 200 kg/h */
    UT_ASSERT(g_f.fuel_pred);
    UT_ASSERT(g_f.tlm.eta > 1700.0f && g_f.tlm.eta < 1900.0f);
    burnt = 200.0f * g_f.tlm.eta / 3600.0f;
    res = 200.0f * 1800.0f / 3600.0f; /* 30 minutes at the present burn: 100 kg */
    UT_NEAR(g_f.fuel_dest, 300.0f - burnt, 0.05);
    UT_NEAR(g_f.fuel_res, res, 1e-3);
    UT_NEAR(g_f.tlm.fuel_dest, 300.0f - burnt, 0.05);
    UT_NEAR(g_f.tlm.fuel_res, 100.0, 1e-3);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_FUEL) != 0u && (g_f.tlm.flags2 & FMS_F2_FUEL_LOW) == 0u);
    steps(n + 5);
    UT_EQ(g_f.flt.active & bit, 0);
    /* 5 kg under the reserve at the destination: reported after FMS_FUEL_MS, not before */
    g_in.fuel_kg = res + burnt - 5.0f;
    steps(n - 1);
    UT_EQ(g_f.flt.active & bit, 0);
    steps(3);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    UT_ASSERT((g_f.tlm.flags2 & FMS_F2_FUEL_LOW) != 0u);
    UT_NEAR(g_f.tlm.fuel_dest, res - 5.0f, 0.1);
    /* 2 kg above the reserve is inside the hysteresis: still reported; 6 kg above clears */
    g_in.fuel_kg = res + burnt + 2.0f;
    steps(5);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    g_in.fuel_kg = res + burnt + 6.0f;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_EQ(g_f.tlm.flags2 & FMS_F2_FUEL_LOW, 0);
    /* a short dip does not count: the time starts again */
    g_in.fuel_kg = res + burnt - 5.0f;
    steps(n / 2);
    g_in.fuel_kg = res + burnt + 1.0f;
    steps(1);
    g_in.fuel_kg = res + burnt - 5.0f;
    steps(n - 1);
    UT_EQ(g_f.flt.active & bit, 0);
    steps(3);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    /* slower over the ground (a headwind): more time, less fuel at the end */
    g_in.fuel_kg = 300.0f;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    {
        float calm = g_f.fuel_dest;
        put(0.0f, 20000.0f, 0.0f, 40.0f);
        steps(1);
        UT_ASSERT(g_f.fuel_dest < calm - 15.0f); /* 2000 s instead of 1600 s on the leg: 22 kg more */
        put(0.0f, 20000.0f, 0.0f, 50.0f);
        steps(1);
    }
    /* in a climb or a go-around, and without valid fuel data, the last prediction stands */
    {
        float kept = g_f.fuel_dest;
        g_f.phase = (uint8_t)FMS_CLIMB;
        g_in.alt = 100.0f; /* under the level: the climb goes on */
        g_in.burn_kgh = 400.0f;
        steps(3);
        UT_EQ(g_f.phase, FMS_CLIMB);
        UT_NEAR(g_f.fuel_dest, kept, 1e-4);
        UT_ASSERT(g_f.fuel_pred);
        g_in.alt = 300.0f;
        g_f.phase = (uint8_t)FMS_CRUISE;
        g_in.fuel_ok = false;
        steps(3);
        UT_NEAR(g_f.fuel_dest, kept, 1e-4);
        g_in.fuel_ok = true;
        g_in.burn_kgh = 200.0f;
    }
    /* the descent and the approach are predicted too, with their own burn; the reserve stays
       that of the cruise (30 minutes at cruising speed, not in the landing hover) */
    g_f.phase = (uint8_t)FMS_DESCENT;
    g_in.alt = 400.0f; /* above the path: the descent goes on */
    g_in.fuel_kg = 250.0f;
    g_in.burn_kgh = 120.0f;
    steps(1);
    UT_EQ(g_f.phase, FMS_DESCENT);
    UT_NEAR(g_f.fuel_dest, 250.0f - 120.0f * g_f.tlm.eta / 3600.0f, 0.05);
    UT_NEAR(g_f.fuel_res, 100.0, 1e-3);
    g_in.burn_kgh = 280.0f; /* the hover at the end */
    steps(1);
    UT_NEAR(g_f.fuel_res, 100.0, 1e-3);
    g_in.alt = 300.0f;
    g_in.burn_kgh = 200.0f;
    /* navigation data that is not finite, and the ground: no prediction, no fault */
    g_f.phase = (uint8_t)FMS_CRUISE;
    g_in.fuel_kg = res + burnt - 5.0f;
    steps(n + 5);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    g_in.ve = NAN;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_ASSERT(!g_f.fuel_pred);
    put(0.0f, 20000.0f, 0.0f, 50.0f);
    steps(n + 5);
    UT_ASSERT((g_f.flt.active & bit) != 0u);
    g_in.on_ground = true;
    steps(1);
    UT_EQ(g_f.flt.active & bit, 0);
    UT_EQ(g_f.tlm.flags2 & (FMS_F2_FUEL | FMS_F2_FUEL_LOW), 0);
    UT_NEAR(g_f.tlm.fuel_dest, 0.0, 0.0);
}

/* @verifies LLR-FCS-FMS-270 LLR-FCS-FMS-282 HLR-FCS-258 */
static void t_fms_fuel_accel(void)
{
    /* a 70 m/s leg joined level at 50 m/s: the speed is granted at 0.25 m/s2, and while it
       rises there is no prediction (the time to go at the present speed is too long) */
    r_begin(44u, 0.0f);
    r_add(0.0f, 100000.0f, 300.0f, 70.0f, HAL_WPT_FLYBY);
    r_add(0.0f, 103000.0f, 0.0f, 30.0f, HAL_WPT_LAND);
    r_seal();
    fms_reset();
    put(0.0f, 20000.0f, 0.0f, 50.0f);
    g_in.fuel_ok = true;
    g_in.fuel_kg = 300.0f;
    g_in.burn_kgh = 200.0f;
    steps(1);
    g_in.engaged = true;
    steps(2);
    g_f.phase = (uint8_t)FMS_CRUISE;
    steps(5);
    UT_ASSERT(!g_f.climb_spd && g_f.spd_rising);
    UT_ASSERT(g_f.cmd.spd_cmd > 50.0f && g_f.cmd.spd_cmd < 51.0f);
    UT_ASSERT(!g_f.fuel_pred);
    UT_EQ(g_f.tlm.flags2 & FMS_F2_FUEL, 0);
    /* at the leg's speed 81 s later: predicted */
    put(0.0f, 20000.0f, 0.0f, 70.0f);
    steps((int)lroundf(81.0f / FMS_DT));
    UT_ASSERT(!g_f.spd_rising);
    UT_NEAR(g_f.cmd.spd_cmd, 70.0, 1e-3);
    UT_ASSERT(g_f.fuel_pred);
    UT_NEAR(g_f.fuel_dest, 300.0f - 200.0f * g_f.tlm.eta / 3600.0f, 0.05);
    /* an aircraft that cannot hold its level at that speed is slowed (the grant falls): that is
       not an acceleration, and the prediction follows the speed it flies */
    g_in.alt = 300.0f - 20.0f;
    steps(40);
    UT_ASSERT(!g_f.spd_rising);
    UT_ASSERT(g_f.cmd.spd_cmd < 70.0f);
    UT_ASSERT(g_f.fuel_pred);
}

void suite_fms(void)
{
    static const ut_case_t cases[] = {
        { "route CRC over the serialised fields", t_fms_crc },
        { "route validation reasons", t_fms_check },
        { "route refused below a leg's minimum safe altitude", t_fms_terrain },
        { "route load: lengths, distances, altitudes", t_fms_load },
        { "leg position and L1 reference points", t_fms_geometry },
        { "L1 lateral acceleration", t_fms_l1 },
        { "fly-by turn planning", t_fms_turn_plan },
        { "approach height and speed profiles", t_fms_profiles },
        { "route agreement between lanes", t_fms_agreement },
        { "cross-lane equalisation of leg and phase, disagreement monitor", t_fms_equalise },
        { "sequencing: fly-by turn anticipation", t_fms_sequence_flyby },
        { "guidance: reference point past a small turn's end on the next leg", t_fms_ref_turn_end },
        { "sequencing: fly-over and hover points", t_fms_sequence_flyover_hover },
        { "stabilised-approach gates and go-around", t_fms_gates },
        { "go-around racetrack flown: climb-out, half circles, outbound, re-entry", t_fms_ga_racetrack },
        { "go-around: planned again, the last one and straight ahead stop at the climb-out's end", t_fms_ga_stops },
        { "go-around: the landing point's minimum refused only out of range, CRC or not", t_fms_ga_msa_values },
        { "one engine inoperative: speed and climb limits", t_fms_oei },
        { "navigation monitoring and touchdown", t_fms_nav_monitor },
        { "aerodrome elevation for the height above ground, and its monitor", t_fms_field_elev },
        { "minimum safe altitude: the vertical path does not go below it", t_fms_msa_floor },
        { "minimum safe altitude: below it in a mission, climb-out and approach excepted", t_fms_msa_monitor },
        { "climb speed: the leg's speed waits for the climb to end", t_fms_climb_speed },
        { "fuel at the destination: prediction, final reserve, caution with time and hysteresis", t_fms_fuel },
        { "fuel at the destination: no prediction while accelerating to the cruise speed", t_fms_fuel_accel },
    };
    (void)ut_run("Flight management", cases, UT_COUNT(cases));
}
