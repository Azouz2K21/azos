/**
 * @file test_cigi.c
 * @brief Image generator link: CIGI 3.3 encoder and decoder against golden byte vectors made from
 *        the ICD (tools/cigi_golden.py), the geodetic conversion against numbers computed with
 *        groundstation/js/geo.js under node, and the host's frames, commands and HOT answers.
 *        Test equipment (simulator), not airborne software: no requirement tags.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cigi.h"
#include "commands.h"
#include "ig_geo.h"
#include "ig_host.h"
#include "ut.h"
#include "world.h"

#include "cigi_golden.inc"

static world_t W;

/** Compare an encoded packet with its golden bytes; print the first difference. */
static int same_bytes(const uint8_t *a, size_t na, const unsigned char *b, size_t nb)
{
    size_t i;
    if (na != nb) {
        printf("    length %u, golden %u\n", (unsigned)na, (unsigned)nb);
        return 0;
    }
    for (i = 0; i < na; i++) {
        if (a[i] != b[i]) {
            printf("    byte %u: 0x%02X, golden 0x%02X\n", (unsigned)i, a[i], b[i]);
            return 0;
        }
    }
    return 1;
}

/* ---- values of the golden vectors ------------------------------------------------------------ */

static cigi_ig_ctrl_t v_ig_ctrl(void)
{
    cigi_ig_ctrl_t p;
    memset(&p, 0, sizeof(p));
    p.database = 5;
    p.ig_mode = CIGI_IG_MODE_OPERATE;
    p.timestamp_valid = true;
    p.extrapolation = true;
    p.host_frame = 0x01020304u;
    p.timestamp = 0x0A0B0C0Du;
    p.last_ig_frame = 0x11223344u;
    return p;
}

static cigi_entity_ctrl_t v_entity(void)
{
    cigi_entity_ctrl_t p;
    memset(&p, 0, sizeof(p));
    p.entity_id = 0x0102;
    p.state = 1;
    p.collision = true;
    p.clamp = 2;
    p.anim_dir = true;
    p.anim_state = 3;
    p.extrapolation = true;
    p.alpha = 200;
    p.entity_type = 135;
    p.parent_id = 7;
    p.roll = -12.5f;
    p.pitch = 3.25f;
    p.yaw = 271.75f;
    p.lat = 52.3105;
    p.lon = 4.7683;
    p.alt = 123.456;
    return p;
}

static cigi_component_ctrl_t v_component(void)
{
    cigi_component_ctrl_t p;
    memset(&p, 0, sizeof(p));
    p.component_id = 7;
    p.instance_id = 0;
    p.component_class = 13;
    p.component_state = 2;
    p.data[0] = 0x3F800000u;
    p.data[1] = 2;
    p.data[2] = 3;
    p.data[3] = 4;
    p.data[4] = 5;
    p.data[5] = 0xFFFFFFFFu;
    return p;
}

static cigi_hot_req_t v_hot_req(void)
{
    cigi_hot_req_t p;
    memset(&p, 0, sizeof(p));
    p.hot_id = 3;
    p.request_type = CIGI_HOT_TYPE_EXTENDED;
    p.coord = CIGI_HOT_COORD_ENTITY;
    p.update_period = 9;
    p.lat = 52.0;
    p.lon = 5.0;
    p.alt = 10.0;
    return p;
}

static cigi_sof_t v_sof(void)
{
    cigi_sof_t p;
    memset(&p, 0, sizeof(p));
    p.database = -3;
    p.ig_mode = CIGI_IG_MODE_OPERATE;
    p.timestamp_valid = true;
    p.ig_frame = 0x00ABCDEFu;
    p.timestamp = 12345678u;
    p.last_host_frame = 0x55u;
    return p;
}

/* ---- encoder --------------------------------------------------------------------------------- */

static void t_encode_golden(void)
{
    uint8_t buf[64];
    cigi_writer_t w;
#define ENCODE(fn, value, golden) do { cigi_writer_init(&w, buf, sizeof(buf)); UT_EQ(fn(&w, &value), CIGI_OK); \
        UT_ASSERT(same_bytes(buf, w.len, golden, sizeof(golden))); } while (0)
    {
        cigi_ig_ctrl_t p = v_ig_ctrl();
        ENCODE(cigi_put_ig_ctrl, p, g_ig_ctrl);
    }
    {
        cigi_entity_ctrl_t p = v_entity();
        ENCODE(cigi_put_entity_ctrl, p, g_entity);
    }
    {
        cigi_component_ctrl_t p = v_component();
        ENCODE(cigi_put_component_ctrl, p, g_component);
    }
    {
        cigi_artpart_ctrl_t p;
        memset(&p, 0, sizeof(p));
        p.part_id = 2;
        p.part_enable = p.roll_enable = p.pitch_enable = p.yaw_enable = true;
        p.x = 0.5f;
        p.y = -0.25f;
        p.z = 0.125f;
        p.roll = 8.5f;
        p.pitch = -1.75f;
        ENCODE(cigi_put_artpart_ctrl, p, g_artpart);
    }
    {
        cigi_rate_ctrl_t p;
        memset(&p, 0, sizeof(p));
        p.part_id = 1;
        p.apply_to_part = true;
        p.x_rate = 1.0f;
        p.y_rate = 2.0f;
        p.z_rate = -3.0f;
        p.yaw_rate = 2377.75f;
        ENCODE(cigi_put_rate_ctrl, p, g_rate);
    }
    {
        cigi_celestial_ctrl_t p;
        memset(&p, 0, sizeof(p));
        p.hour = 14;
        p.minute = 30;
        p.ephemeris = p.sun = p.moon = p.stars = p.date_valid = true;
        p.date = 6212026u;
        p.star_intensity = 100.0f;
        ENCODE(cigi_put_celestial_ctrl, p, g_celestial);
    }
    {
        cigi_atmos_ctrl_t p;
        memset(&p, 0, sizeof(p));
        p.model_enable = true;
        p.humidity = 80;
        p.air_temp = 15.0f;
        p.visibility = 9999.0f;
        p.wind_h = 5.5f;
        p.wind_v = -0.5f;
        p.wind_dir = 270.0f;
        p.pressure = 1013.25f;
        ENCODE(cigi_put_atmos_ctrl, p, g_atmos);
    }
    {
        cigi_weather_ctrl_t p;
        memset(&p, 0, sizeof(p));
        p.layer_id = 1;
        p.humidity = 90;
        p.enable = p.scud = p.lightning = true;
        p.cloud_type = 9;
        p.severity = 3;
        p.air_temp = 10.0f;
        p.visibility = 60.0f;
        p.coverage = 62.5f;
        p.base = 450.0f;
        p.thickness = 1237.5f;
        p.transition = 150.0f;
        p.wind_h = 7.0f;
        p.wind_dir = 225.0f;
        p.pressure = 1013.25f;
        ENCODE(cigi_put_weather_ctrl, p, g_weather);
    }
    {
        cigi_view_ctrl_t p;
        memset(&p, 0, sizeof(p));
        p.x_enable = p.y_enable = p.z_enable = p.roll_enable = p.pitch_enable = p.yaw_enable = true;
        p.x = 1.875f;
        p.y = 0.5f;
        p.z = -0.5f;
        p.pitch = -5.0f;
        p.yaw = 10.0f;
        ENCODE(cigi_put_view_ctrl, p, g_view_ctrl);
    }
    {
        cigi_view_def_t p;
        memset(&p, 0, sizeof(p));
        p.near_enable = p.far_enable = p.left_enable = p.right_enable = true;
        p.mirror = 1;
        p.pixel_replication = 2;
        p.orthographic = true;
        p.reorder = true;
        p.view_type = 5;
        p.near_m = 0.0625f;
        p.far_m = 300000.0f;
        p.left = -45.0f;
        p.right = 45.0f;
        ENCODE(cigi_put_view_def, p, g_view_def);
    }
    {
        cigi_hot_req_t p = v_hot_req();
        ENCODE(cigi_put_hot_req, p, g_hot_req);
    }
    {
        cigi_sof_t p = v_sof();
        ENCODE(cigi_put_sof, p, g_sof);
    }
    {
        cigi_hot_resp_t p;
        memset(&p, 0, sizeof(p));
        p.valid = true;
        p.response_type = CIGI_HOT_TYPE_HOT;
        p.host_frame_lsn = 0xA;
        p.height = -3.25;
        ENCODE(cigi_put_hot_resp, p, g_hot_resp);
    }
    {
        cigi_hot_xresp_t p;
        memset(&p, 0, sizeof(p));
        p.hot_id = 5;
        p.valid = true;
        p.host_frame_lsn = 2;
        p.hat = 12.5;
        p.hot = -1.5;
        p.material = 7;
        p.normal_az = 90.0f;
        p.normal_el = 80.0f;
        ENCODE(cigi_put_hot_xresp, p, g_hot_xresp);
    }
    {
        cigi_event_t p;
        memset(&p, 0, sizeof(p));
        p.event_id = 1;
        p.data[0] = 0x00000307u;
        p.data[1] = 0x3F000000u;
        p.data[2] = 0x00050002u;
        ENCODE(cigi_put_event, p, g_event);
    }
#undef ENCODE
}

static void t_encode_overflow(void)
{
    uint8_t buf[CIGI_SIZE_IG_CTRL + CIGI_SIZE_ENTITY_CTRL - 1u];
    cigi_writer_t w;
    cigi_ig_ctrl_t c = v_ig_ctrl();
    cigi_entity_ctrl_t e = v_entity();
    cigi_writer_init(&w, buf, sizeof(buf));
    UT_EQ(cigi_put_ig_ctrl(&w, &c), CIGI_OK);
    UT_EQ(cigi_put_entity_ctrl(&w, &e), CIGI_E_OVERFLOW);
    UT_EQ(w.len, CIGI_SIZE_IG_CTRL); /* nothing of the entity written */
    UT_ASSERT(w.overflow);
}

static void t_words(void)
{
    uint32_t hi, lo;
    cigi_words_from_double(52.3105, &hi, &lo);
    UT_EQ(hi, 0x404A27BEu); /* IEEE-754 double 52.3105 = 0x404A27BE76C8B439 */
    UT_EQ(lo, 0x76C8B439u);
    UT_NEAR(cigi_double_from_words(hi, lo), 52.3105, 0.0);
    UT_EQ(cigi_word_from_float(1.0f), 0x3F800000u);
    UT_NEAR(cigi_float_from_word(0xC1480000u), -12.5, 0.0);
}

/* ---- decoder --------------------------------------------------------------------------------- */

static size_t cat(uint8_t *dst, size_t at, const unsigned char *src, size_t n)
{
    memcpy(dst + at, src, n);
    return at + n;
}

static void t_decode_golden_host(void)
{
    uint8_t msg[512];
    size_t n = 0;
    cigi_reader_t r;
    cigi_packet_t p;
    n = cat(msg, n, g_ig_ctrl, sizeof(g_ig_ctrl));
    n = cat(msg, n, g_entity, sizeof(g_entity));
    n = cat(msg, n, g_component, sizeof(g_component));
    n = cat(msg, n, g_artpart, sizeof(g_artpart));
    n = cat(msg, n, g_rate, sizeof(g_rate));
    n = cat(msg, n, g_celestial, sizeof(g_celestial));
    n = cat(msg, n, g_atmos, sizeof(g_atmos));
    n = cat(msg, n, g_weather, sizeof(g_weather));
    n = cat(msg, n, g_view_ctrl, sizeof(g_view_ctrl));
    n = cat(msg, n, g_view_def, sizeof(g_view_def));
    n = cat(msg, n, g_hot_req, sizeof(g_hot_req));
    UT_EQ(cigi_reader_begin(&r, msg, n), CIGI_OK);
    UT_ASSERT(!r.little_endian);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_IG_CTRL);
    UT_EQ(p.u.ig_ctrl.database, 5);
    UT_EQ(p.u.ig_ctrl.ig_mode, CIGI_IG_MODE_OPERATE);
    UT_ASSERT(p.u.ig_ctrl.timestamp_valid && p.u.ig_ctrl.extrapolation);
    UT_EQ(p.u.ig_ctrl.minor_version, 3);
    UT_EQ(p.u.ig_ctrl.host_frame, 0x01020304u);
    UT_EQ(p.u.ig_ctrl.timestamp, 0x0A0B0C0Du);
    UT_EQ(p.u.ig_ctrl.last_ig_frame, 0x11223344u);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_ENTITY_CTRL);
    UT_EQ(p.u.entity.entity_id, 0x0102);
    UT_EQ(p.u.entity.state, 1);
    UT_ASSERT(!p.u.entity.attach && p.u.entity.collision && !p.u.entity.inherit_alpha);
    UT_EQ(p.u.entity.clamp, 2);
    UT_ASSERT(p.u.entity.anim_dir && !p.u.entity.anim_loop && p.u.entity.extrapolation);
    UT_EQ(p.u.entity.anim_state, 3);
    UT_EQ(p.u.entity.alpha, 200);
    UT_EQ(p.u.entity.entity_type, 135);
    UT_EQ(p.u.entity.parent_id, 7);
    UT_NEAR(p.u.entity.roll, -12.5, 0.0);
    UT_NEAR(p.u.entity.pitch, 3.25, 0.0);
    UT_NEAR(p.u.entity.yaw, 271.75, 0.0);
    UT_NEAR(p.u.entity.lat, 52.3105, 0.0);
    UT_NEAR(p.u.entity.lon, 4.7683, 0.0);
    UT_NEAR(p.u.entity.alt, 123.456, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_COMPONENT_CTRL);
    UT_EQ(p.u.component.component_id, 7);
    UT_EQ(p.u.component.component_class, 13);
    UT_EQ(p.u.component.component_state, 2);
    UT_EQ(p.u.component.data[0], 0x3F800000u);
    UT_EQ(p.u.component.data[5], 0xFFFFFFFFu);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_ARTPART_CTRL);
    UT_EQ(p.u.artpart.part_id, 2);
    UT_ASSERT(p.u.artpart.part_enable && p.u.artpart.roll_enable && p.u.artpart.pitch_enable && p.u.artpart.yaw_enable);
    UT_ASSERT(!p.u.artpart.x_enable && !p.u.artpart.y_enable && !p.u.artpart.z_enable);
    UT_NEAR(p.u.artpart.x, 0.5, 0.0);
    UT_NEAR(p.u.artpart.roll, 8.5, 0.0);
    UT_NEAR(p.u.artpart.pitch, -1.75, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_RATE_CTRL);
    UT_ASSERT(p.u.rate.apply_to_part && !p.u.rate.local);
    UT_NEAR(p.u.rate.z_rate, -3.0, 0.0);
    UT_NEAR(p.u.rate.yaw_rate, 2377.75, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_CELESTIAL_CTRL);
    UT_EQ(p.u.celestial.hour, 14);
    UT_EQ(p.u.celestial.minute, 30);
    UT_ASSERT(p.u.celestial.ephemeris && p.u.celestial.sun && p.u.celestial.moon && p.u.celestial.stars &&
              p.u.celestial.date_valid);
    UT_EQ(p.u.celestial.date, 6212026u);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_ATMOS_CTRL);
    UT_ASSERT(p.u.atmos.model_enable);
    UT_EQ(p.u.atmos.humidity, 80);
    UT_NEAR(p.u.atmos.visibility, 9999.0, 0.0);
    UT_NEAR(p.u.atmos.wind_dir, 270.0, 0.0);
    UT_NEAR(p.u.atmos.pressure, 1013.25, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_WEATHER_CTRL);
    UT_EQ(p.u.weather.layer_id, 1);
    UT_ASSERT(p.u.weather.enable && p.u.weather.scud && !p.u.weather.random_winds && p.u.weather.lightning);
    UT_EQ(p.u.weather.cloud_type, 9);
    UT_EQ(p.u.weather.scope, 0);
    UT_EQ(p.u.weather.severity, 3);
    UT_NEAR(p.u.weather.coverage, 62.5, 0.0);
    UT_NEAR(p.u.weather.base, 450.0, 0.0);
    UT_NEAR(p.u.weather.thickness, 1237.5, 0.0);
    UT_NEAR(p.u.weather.wind_dir, 225.0, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_VIEW_CTRL);
    UT_ASSERT(p.u.view_ctrl.x_enable && p.u.view_ctrl.yaw_enable);
    UT_NEAR(p.u.view_ctrl.x, 1.875, 0.0);
    UT_NEAR(p.u.view_ctrl.yaw, 10.0, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_VIEW_DEF);
    UT_ASSERT(p.u.view_def.near_enable && p.u.view_def.far_enable && p.u.view_def.left_enable && p.u.view_def.right_enable);
    UT_ASSERT(!p.u.view_def.top_enable && !p.u.view_def.bottom_enable);
    UT_EQ(p.u.view_def.mirror, 1);
    UT_EQ(p.u.view_def.pixel_replication, 2);
    UT_ASSERT(p.u.view_def.orthographic && p.u.view_def.reorder);
    UT_EQ(p.u.view_def.view_type, 5);
    UT_NEAR(p.u.view_def.left, -45.0, 0.0);
    UT_NEAR(p.u.view_def.far_m, 300000.0, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_HOT_REQ);
    UT_EQ(p.u.hot_req.hot_id, 3);
    UT_EQ(p.u.hot_req.request_type, CIGI_HOT_TYPE_EXTENDED);
    UT_EQ(p.u.hot_req.coord, CIGI_HOT_COORD_ENTITY);
    UT_EQ(p.u.hot_req.update_period, 9);
    UT_NEAR(p.u.hot_req.lat, 52.0, 0.0);
    UT_NEAR(p.u.hot_req.alt, 10.0, 0.0);

    UT_EQ(cigi_reader_next(&r, &p), CIGI_END);
}

static void t_decode_golden_ig(void)
{
    uint8_t msg[128];
    size_t n = 0;
    cigi_reader_t r;
    cigi_packet_t p;
    n = cat(msg, n, g_sof, sizeof(g_sof));
    n = cat(msg, n, g_hot_resp, sizeof(g_hot_resp));
    n = cat(msg, n, g_hot_xresp, sizeof(g_hot_xresp));
    n = cat(msg, n, g_event, sizeof(g_event));
    UT_EQ(cigi_reader_begin(&r, msg, n), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_SOF);
    UT_EQ(p.u.sof.database, -3);
    UT_EQ(p.u.sof.ig_mode, CIGI_IG_MODE_OPERATE);
    UT_ASSERT(p.u.sof.timestamp_valid && !p.u.sof.earth_model_host);
    UT_EQ(p.u.sof.minor_version, 3);
    UT_EQ(p.u.sof.ig_frame, 0x00ABCDEFu);
    UT_EQ(p.u.sof.timestamp, 12345678u);
    UT_EQ(p.u.sof.last_host_frame, 0x55u);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_HOT_RESP);
    UT_ASSERT(p.u.hot_resp.valid);
    UT_EQ(p.u.hot_resp.response_type, CIGI_HOT_TYPE_HOT);
    UT_EQ(p.u.hot_resp.host_frame_lsn, 0xA);
    UT_NEAR(p.u.hot_resp.height, -3.25, 0.0);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_HOT_XRESP);
    UT_EQ(p.u.hot_xresp.hot_id, 5);
    UT_EQ(p.u.hot_xresp.host_frame_lsn, 2);
    UT_NEAR(p.u.hot_xresp.hat, 12.5, 0.0);
    UT_NEAR(p.u.hot_xresp.hot, -1.5, 0.0);
    UT_EQ(p.u.hot_xresp.material, 7u);
    UT_NEAR(p.u.hot_xresp.normal_el, 80.0, 0.0);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_EVENT);
    UT_EQ(p.u.event.event_id, 1);
    UT_EQ(p.u.event.data[0], 0x00000307u);
    UT_NEAR(cigi_float_from_word(p.u.event.data[1]), 0.5, 0.0);
    UT_EQ(p.u.event.data[2], 0x00050002u);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_END);
}

/** A little-endian sender: magic 0080h on the wire, every multi-byte field swapped. */
static void t_decode_little_endian(void)
{
    cigi_reader_t r;
    cigi_packet_t p;
    UT_EQ(cigi_reader_begin(&r, g_le_host_msg, sizeof(g_le_host_msg)), CIGI_OK);
    UT_ASSERT(r.little_endian);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.u.ig_ctrl.host_frame, 0x01020304u);
    UT_EQ(p.u.ig_ctrl.timestamp, 0x0A0B0C0Du);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.u.entity.entity_id, 0x0102);
    UT_NEAR(p.u.entity.yaw, 271.75, 0.0);
    UT_NEAR(p.u.entity.lat, 52.3105, 0.0);
    UT_NEAR(p.u.entity.alt, 123.456, 0.0);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.u.component.data[0], 0x3F800000u);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.u.hot_req.hot_id, 3);
    UT_NEAR(p.u.hot_req.lon, 5.0, 0.0);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_END);

    UT_EQ(cigi_reader_begin(&r, g_le_ig_msg, sizeof(g_le_ig_msg)), CIGI_OK);
    UT_ASSERT(r.little_endian);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.u.sof.ig_frame, 0x00ABCDEFu);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_NEAR(p.u.hot_resp.height, -3.25, 0.0);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_NEAR(p.u.hot_xresp.hot, -1.5, 0.0);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.u.event.event_id, 1);
    UT_EQ(p.u.event.data[2], 0x00050002u);
}

static void t_decode_malformed(void)
{
    uint8_t m[128];
    cigi_reader_t r;
    cigi_packet_t p;
    size_t n;
    memset(m, 0, sizeof(m));
    UT_EQ(cigi_reader_begin(&r, m, 0), CIGI_E_SHORT);
    UT_EQ(cigi_reader_begin(&r, g_entity, sizeof(g_entity)), CIGI_E_FIRST);
    memcpy(m, g_ig_ctrl, sizeof(g_ig_ctrl));
    UT_EQ(cigi_reader_begin(&r, m, sizeof(g_ig_ctrl) - 1u), CIGI_E_SHORT);
    m[1] = 23;
    UT_EQ(cigi_reader_begin(&r, m, sizeof(g_ig_ctrl)), CIGI_E_SIZE);
    m[1] = 24;
    m[2] = 2;
    UT_EQ(cigi_reader_begin(&r, m, sizeof(g_ig_ctrl)), CIGI_E_VERSION);
    m[2] = 3;
    m[6] = 0x12;
    m[7] = 0x34;
    UT_EQ(cigi_reader_begin(&r, m, sizeof(g_ig_ctrl)), CIGI_E_MAGIC);
    m[6] = 0x80;
    m[7] = 0x00;
    /* a packet outside the subset is skipped by its size */
    n = sizeof(g_ig_ctrl);
    m[n] = 200;
    m[n + 1] = 8;
    memset(m + n + 2, 0xEE, 6);
    n += 8;
    n = cat(m, n, g_entity, sizeof(g_entity));
    UT_EQ(cigi_reader_begin(&r, m, n), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, 200);
    UT_ASSERT(!p.known);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(p.id, CIGI_ID_ENTITY_CTRL);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_END);
    /* truncated last packet */
    UT_EQ(cigi_reader_begin(&r, m, n - 1u), CIGI_OK);
    (void)cigi_reader_next(&r, &p);
    (void)cigi_reader_next(&r, &p);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_E_SHORT);
    /* size field below the header and wrong for a known packet */
    m[sizeof(g_ig_ctrl) + 1] = 1;
    UT_EQ(cigi_reader_begin(&r, m, n), CIGI_OK);
    (void)cigi_reader_next(&r, &p);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_E_SIZE);
    m[sizeof(g_ig_ctrl) + 1] = 8;
    m[sizeof(g_ig_ctrl) + 8 + 1] = 40; /* entity with size 40 */
    UT_EQ(cigi_reader_begin(&r, m, n), CIGI_OK);
    (void)cigi_reader_next(&r, &p);
    (void)cigi_reader_next(&r, &p);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_E_SIZE);
    /* one stray byte after the last packet */
    UT_EQ(cigi_reader_begin(&r, g_ig_ctrl, sizeof(g_ig_ctrl)), CIGI_OK);
    memcpy(m, g_ig_ctrl, sizeof(g_ig_ctrl));
    m[sizeof(g_ig_ctrl)] = CIGI_ID_ENTITY_CTRL;
    UT_EQ(cigi_reader_begin(&r, m, sizeof(g_ig_ctrl) + 1u), CIGI_OK);
    (void)cigi_reader_next(&r, &p);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_E_SHORT);
    UT_ASSERT(strcmp(cigi_status_text(CIGI_E_MAGIC), cigi_status_text(CIGI_E_SIZE)) != 0);
}

/* ---- geodetic conversion against groundstation/js/geo.js ------------------------------------- */

/* origin lat, lon, north, east, Gaussian radius, latitude, longitude: computed with geo.js under node */
static const double k_geo_ref[][7] = {
    { 52, 5, 0, 0, 6383287.311137, 52.000000000000, 5.000000000000 },
    { 52, 5, 1000, 0, 6383287.311137, 52.008975904847, 5.000000000000 },
    { 52, 5, 0, 1000, 6383287.311137, 51.999999100101, 5.014579285997 },
    { 52, 5, -2500, 3700, 6383287.311137, 51.977547925689, 5.053916324274 },
    { 52, 5, 12345.6, -9876.5, 6383287.311137, 52.110724887781, 4.855650355933 },
    { 52, 5, 80000, 60000, 6383287.311137, 52.714769162015, 5.889020620089 },
    { 52.3105, 4.7683, 150, -220, 6383512.645053, 52.311846294157, 4.765070121921 },
    { 52.3105, 4.7683, -5000, 5000, 6383512.645053, 52.265599338669, 4.841629734603 },
    { 52.3105, 4.7683, 30000, -45000, 6383512.645053, 52.577911487777, 4.103633857816 },
    { -33.9461, 151.1772, 2000, 1000, 6370049.625460, -33.928110409344, 151.188040231204 },
    { -33.9461, 151.1772, -15000, -8000, 6370049.625460, -34.080987867719, 151.090321975252 },
    { 0, 179.9, 100, 20000, 6356752.314245, 0.000901335810, -179.919732540500 },
    { 0, 179.9, -3000, -500, 6356752.314245, -0.027040118895, 179.895493313178 },
    { 64.13, -21.94, 40000, 25000, 6391392.857031, 64.487664257043, -21.419658067243 },
};

static void t_geo_against_geo_js(void)
{
    unsigned i;
    for (i = 0; i < UT_COUNT(k_geo_ref); i++) {
        const double *g = k_geo_ref[i];
        ig_geo_origin_t o;
        double lat, lon, n, e;
        ig_geo_set_origin(&o, g[0], g[1], 0.0);
        UT_NEAR(o.radius, g[4], 1e-5);
        ig_geo_to_geo(&o, g[2], g[3], &lat, &lon);
        UT_NEAR(lat, g[5], 1e-11); /* 1e-11 deg = 1 um */
        UT_NEAR(lon, g[6], 1e-11);
        ig_geo_to_local(&o, lat, lon, &n, &e);
        /* the inverse uses acos like geo.js: near the origin it is good to some micrometres */
        UT_NEAR(n, g[2], 1e-4);
        UT_NEAR(e, g[3], 1e-4);
    }
}

static void t_geo_convergence(void)
{
    ig_geo_origin_t o;
    ig_geo_set_origin(&o, 52.0, 5.0, 0.0);
    UT_NEAR(ig_geo_grid_convergence(&o, 0.0, 0.0), 0.0, 1e-9);
    UT_NEAR(ig_geo_grid_convergence(&o, 5000.0, 0.0), 0.0, 1e-9);
    /* 10 km east at 52 N: meridians converge by about dlon x sin(lat) = 0.146 x 0.788 deg */
    /* east of the origin grid north points east of true north: true heading = grid heading + 0.115 */
    UT_NEAR(ig_geo_grid_convergence(&o, 0.0, 10000.0), 0.115, 0.01);
    UT_NEAR(ig_geo_grid_convergence(&o, 0.0, -10000.0), -0.115, 0.01);
}

/* ---- host frames ----------------------------------------------------------------------------- */

static void set_state(void)
{
    heli_t *h = &W.heli;
    world_init(&W, "");
    h->pos[0] = 1200.0;
    h->pos[1] = -800.0;
    h->pos[2] = -75.0;
    h->phi = 10.0 * IG_RAD_PER_DEG;
    h->theta = -4.0 * IG_RAD_PER_DEG;
    h->psi = 135.0 * IG_RAD_PER_DEG;
    h->p = 0.05;
    h->q = -0.02;
    h->r = 0.1;
    h->vel_ned[0] = 20.0;
    h->vel_ned[1] = -5.0;
    h->vel_ned[2] = 1.5;
    h->omega = IG_OMEGA_NOMINAL_RAD_S;
    h->beta_f = 0.02;
    h->beta_r = -0.01;
    h->coll_deg = 9.0;
    h->lon_deg = 2.0;
    h->lat_deg = -1.0;
    h->tr_deg = 6.0;
    h->act[0] = 0.1;
    h->act[1] = 0.3;
    h->act[2] = 0.2;
    h->act[3] = -0.4;
    h->thrust = IG_MASS_KG * IG_G_MPS2;
    h->power_req = IG_MCP_W * 0.5;
    h->ground_force = 0.0;
    h->eng[0].lit = true;
    h->eng[0].n1 = 97.0;
    h->eng[1].lit = false;
    W.ck.lon = 0.25;
    W.ck.lat = -0.5;
    W.ck.coll = 0.6;
    W.ck.ped = 0.1;
    W.env.hour = 13.0;
    W.env.vis = 8000.0;
    W.env.cloud_base = 600.0;
    W.env.cloud_cover = 0.6;
    W.env.rain = 0.2;
    W.wind_from = 240.0;
    W.wind_speed = 8.0;
    W.us = 5000000u;
}

/** Decode a host frame into the packets of interest. */
typedef struct {
    int n_parts, n_comp, n_rates, n_hot, n_weather;
    cigi_ig_ctrl_t igc;
    cigi_entity_ctrl_t ent;          /* the ownship */
    cigi_entity_ctrl_t other[40];    /* the other entities: obstacles, the destination marker */
    int n_other;
    cigi_rate_ctrl_t rate_own;
    cigi_artpart_ctrl_t part[32];
    cigi_rate_ctrl_t rate_part[4];
    cigi_component_ctrl_t comp[64];
    cigi_hot_req_t hot[16];
    cigi_celestial_ctrl_t cel;
    bool has_cel, has_view_def, has_view_ctrl;
    cigi_view_def_t vdef;
    cigi_view_ctrl_t vctl;
    cigi_weather_ctrl_t wx[2];
} frame_t;

static void decode_frame(const uint8_t *buf, size_t len, frame_t *f)
{
    cigi_reader_t r;
    cigi_packet_t p;
    memset(f, 0, sizeof(*f));
    UT_EQ(cigi_reader_begin(&r, buf, len), CIGI_OK);
    while (cigi_reader_next(&r, &p) == CIGI_OK) {
        switch (p.id) {
        case CIGI_ID_IG_CTRL:
            f->igc = p.u.ig_ctrl;
            break;
        case CIGI_ID_ENTITY_CTRL:
            if (p.u.entity.entity_id == IG_OWNSHIP_ID) {
                f->ent = p.u.entity;
            } else if (f->n_other < 40) {
                f->other[f->n_other++] = p.u.entity;
            }
            break;
        case CIGI_ID_RATE_CTRL:
            if (p.u.rate.apply_to_part) {
                f->rate_part[f->n_rates++ % 4] = p.u.rate;
            } else {
                f->rate_own = p.u.rate;
            }
            break;
        case CIGI_ID_ARTPART_CTRL:
            if (p.u.artpart.part_id < 32) f->part[p.u.artpart.part_id] = p.u.artpart;
            f->n_parts++;
            break;
        case CIGI_ID_COMPONENT_CTRL:
            if (f->n_comp < 64) f->comp[f->n_comp] = p.u.component;
            f->n_comp++;
            break;
        case CIGI_ID_HOT_REQ:
            if (f->n_hot < 16) f->hot[f->n_hot] = p.u.hot_req;
            f->n_hot++;
            break;
        case CIGI_ID_CELESTIAL_CTRL:
            f->cel = p.u.celestial;
            f->has_cel = true;
            break;
        case CIGI_ID_WEATHER_CTRL:
            if (f->n_weather < 2) f->wx[f->n_weather] = p.u.weather;
            f->n_weather++;
            break;
        case CIGI_ID_VIEW_DEF:
            f->vdef = p.u.view_def;
            f->has_view_def = true;
            break;
        case CIGI_ID_VIEW_CTRL:
            f->vctl = p.u.view_ctrl;
            f->has_view_ctrl = true;
            break;
        default:
            break;
        }
    }
}

static const cigi_component_ctrl_t *find_comp(const frame_t *f, unsigned cls, unsigned id)
{
    int i;
    for (i = 0; i < f->n_comp && i < 64; i++) {
        if (f->comp[i].component_class == cls && f->comp[i].component_id == id) return &f->comp[i];
    }
    return NULL;
}

static void t_frame_content(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES];
    frame_t f;
    size_t n;
    double lat, lon, gam, psi, rise_expected;
    int k;
    set_state();
    ig_host_init(&ig);
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 52.3105 4.7683 -3"));
    UT_ASSERT(ig_host_command(&ig, &W, "ig date 2026-06-21"));
    W.epoch_ms = 2000u; /* the simulation (re)started 2 s after the process */

    /* frame 0: everything but the components and HOT (env and view are sent at once on start) */
    n = ig_host_build_frame(&ig, &W, 1.0, buf, sizeof(buf));
    UT_ASSERT(n > 0 && n <= IG_MSG_MAX_BYTES);
    UT_ASSERT(!ig.frame_overflow);
    decode_frame(buf, n, &f);
    UT_EQ(f.igc.host_frame, 0);
    UT_EQ(f.igc.timestamp, 300000u); /* sim time 3 s in 10 us ticks: the ground station's clock */
    UT_EQ(f.igc.ig_mode, CIGI_IG_MODE_OPERATE);
    UT_ASSERT(f.igc.timestamp_valid && f.igc.extrapolation);
    UT_EQ(f.ent.entity_id, IG_OWNSHIP_ID);
    UT_EQ(f.ent.state, CIGI_ENTITY_ACTIVE);
    UT_ASSERT(f.ent.extrapolation);
    ig_geo_to_geo(&ig.origin, 1200.0, -800.0, &lat, &lon);
    UT_NEAR(f.ent.lat, lat, 1e-12);
    UT_NEAR(f.ent.lon, lon, 1e-12);
    UT_NEAR(f.ent.alt, -3.0 + 75.0, 1e-9);
    gam = ig_geo_grid_convergence(&ig.origin, 1200.0, -800.0);
    UT_ASSERT(gam < -1e-4); /* west of the origin: a small negative correction */
    UT_NEAR(f.ent.yaw, 135.0 + gam, 1e-4);
    UT_NEAR(f.ent.pitch, -4.0, 1e-5);
    UT_NEAR(f.ent.roll, 10.0, 1e-5);
    UT_NEAR(f.rate_own.z_rate, 1.5, 1e-6);
    UT_NEAR(hypot(f.rate_own.x_rate, f.rate_own.y_rate), hypot(20.0, -5.0), 1e-4);
    UT_EQ(f.n_parts, 17);
    UT_EQ(f.n_rates, 2);
    UT_NEAR(f.rate_part[0].yaw_rate, IG_OMEGA_NOMINAL_RAD_S * IG_DEG_PER_RAD, 1e-2);
    UT_NEAR(f.rate_part[1].yaw_rate, IG_OMEGA_NOMINAL_RAD_S * IG_TR_GEAR_RATIO * IG_DEG_PER_RAD, 1e-1);
    UT_ASSERT(f.has_cel && f.n_weather == 2 && f.has_view_def && f.has_view_ctrl);
    UT_EQ(f.n_comp, 1); /* the view's Glance component */
    UT_EQ(f.n_hot, 1); /* the terrain under the ownship, 30 Hz */

    /* blades: pitch = coll - lon sin(psi) - lat cos(psi), flap = cone + bf cos(psi) - br sin(psi) */
    psi = ig.mr_azimuth_rad;
    UT_NEAR(f.part[IG_PART_MR_HUB].yaw, fmod(psi * IG_DEG_PER_RAD + 360.0, 360.0), 1e-3);
    for (k = 0; k < 4; k++) {
        const cigi_artpart_ctrl_t *b = &f.part[IG_PART_MR_BLADE1 + k];
        double pk = psi + k * IG_PI / 2.0;
        UT_ASSERT(b->part_enable && b->roll_enable && b->pitch_enable && b->yaw_enable);
        UT_NEAR(b->roll, 9.0 - 2.0 * sin(pk) + 1.0 * cos(pk), 1e-4);
        UT_NEAR(b->pitch, IG_CONING_AT_1G_DEG + (0.02 * cos(pk) + 0.01 * sin(pk)) * IG_DEG_PER_RAD, 1e-4);
        UT_NEAR(b->yaw, -IG_LAG_AT_MCP_DEG * 0.5, 1e-5);
    }
    /* swashplate through the servo points: front 0.1, left 0.3, right 0.2 of the stroke */
    {
        double zf = 0.1 * IG_SERVO_STROKE_M, zl = 0.3 * IG_SERVO_STROKE_M, zr = 0.2 * IG_SERVO_STROKE_M;
        double sx = (zf - 0.5 * (zl + zr)) / (IG_SWASH_FWD_ARM_M + IG_SWASH_AFT_ARM_M);
        rise_expected = 0.5 * (zl + zr) + sx * IG_SWASH_AFT_ARM_M;
        UT_NEAR(f.part[IG_PART_SWASHPLATE].z, -rise_expected, 1e-6);
        UT_NEAR(f.part[IG_PART_SWASHPLATE].pitch, atan(sx) * IG_DEG_PER_RAD, 1e-4);
        UT_ASSERT(f.part[IG_PART_SWASHPLATE].pitch < 0.0f); /* front servo lowest: tilted forward */
        UT_ASSERT(f.part[IG_PART_SWASHPLATE].roll > 0.0f);  /* right lower than left: right side down */
    }
    UT_NEAR(f.part[IG_PART_SERVO_FWD].x, 0.1 * IG_SERVO_STROKE_M, 1e-7);
    UT_NEAR(f.part[IG_PART_SERVO_FWD + 3].x, -0.4 * IG_TAIL_SERVO_STROKE_M, 1e-7);
    UT_NEAR(f.part[IG_PART_TR_BLADES].roll, 6.0, 1e-6);
    UT_NEAR(f.part[IG_PART_CYCLIC].pitch, 0.25 * IG_CYCLIC_TRAVEL_DEG, 1e-5);
    UT_NEAR(f.part[IG_PART_CYCLIC].roll, -0.5 * IG_CYCLIC_TRAVEL_DEG, 1e-5);
    UT_NEAR(f.part[IG_PART_COLLECTIVE].pitch, 0.6 * IG_COLLECTIVE_TRAVEL_DEG, 1e-5);
    UT_NEAR(f.part[IG_PART_PEDALS].x, 0.1 * IG_PEDAL_TRAVEL_M, 1e-7);
    UT_NEAR(f.part[IG_PART_SKIDS].z, 0.0, 1e-9);
    UT_NEAR(f.part[IG_PART_SEARCHLIGHT].pitch, IG_SEARCH_TILT_DEFAULT_DEG, 1e-6);

    /* celestial: 13 h local mean solar time at 4.7683 E = 12:40.9 UTC */
    UT_EQ(f.cel.hour, 12);
    UT_EQ(f.cel.minute, 40);
    UT_EQ(f.cel.date, 6212026u);
    UT_EQ(f.wx[0].layer_id, CIGI_LAYER_CLOUD1);
    UT_ASSERT(f.wx[0].enable);
    UT_EQ(f.wx[0].cloud_type, CIGI_CLOUD_STRATOCUMULUS);
    UT_NEAR(f.wx[0].base, -3.0 + 600.0, 1e-4);
    UT_NEAR(f.wx[0].coverage, 60.0, 1e-4);
    UT_EQ(f.wx[1].layer_id, CIGI_LAYER_RAIN);
    UT_ASSERT(f.wx[1].enable);
    UT_EQ(f.wx[1].severity, 1);
    UT_NEAR(f.vdef.right, IG_FOV_DEFAULT_DEG / 2.0, 1e-5);
    UT_NEAR(f.vctl.x, IG_EYE_X_M, 1e-6);

    /* frame 1: components; the rotor has turned by omega x dt in simulation time */
    W.us += 16667u;
    n = ig_host_build_frame(&ig, &W, 1.0 + 1.0 / 60.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_EQ(f.igc.host_frame, 1);
    UT_NEAR(ig.mr_azimuth_rad, fmod(psi + IG_OMEGA_NOMINAL_RAD_S * 0.016667, 2.0 * IG_PI), 1e-9);
    UT_EQ(f.n_comp, 13); /* and the menu input, the aural alert and its text */
    UT_ASSERT(!f.has_cel && !f.has_view_def);
    {
        const cigi_component_ctrl_t *c;
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_NAV_LIGHTS);
        UT_ASSERT(c != NULL && c->component_state == 1);
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_STROBE);
        UT_ASSERT(c != NULL && c->component_state == 1); /* engine 1 running */
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_LANDING_LIGHT);
        UT_ASSERT(c != NULL && c->component_state == 1); /* 75 m, rotor at 100 % */
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_SEARCHLIGHT);
        UT_ASSERT(c != NULL && c->component_state == 0);
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_ENGINE1);
        UT_ASSERT(c != NULL && c->component_state == 1);
        if (c != NULL) UT_NEAR(cigi_float_from_word(c->data[0]), 97.0, 1e-5);
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_ENGINE1 + 1);
        UT_ASSERT(c != NULL && c->component_state == 0);
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_ROTOR);
        UT_ASSERT(c != NULL && c->component_state == 1);
        if (c != NULL) UT_NEAR(cigi_float_from_word(c->data[0]), 100.0, 1e-4);
        c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_ORIGIN);
        UT_ASSERT(c != NULL);
        if (c != NULL) {
            UT_NEAR(cigi_double_from_words(c->data[0], c->data[1]), 52.3105, 0.0);
            UT_NEAR(cigi_double_from_words(c->data[2], c->data[3]), 4.7683, 0.0);
            UT_NEAR(cigi_float_from_word(c->data[4]), -3.0, 0.0);
            UT_EQ(c->component_state, 0); /* geoid unknown: the IG fits its own datum */
        }
        c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_STATE);
        UT_ASSERT(c != NULL && c->component_state == IG_SYS_RUNNING);
        c = find_comp(&f, CIGI_CLASS_VIEW, IG_COMP_VIEW_MODE);
        UT_ASSERT(c != NULL && c->component_state == IG_VIEW_CHASE);
    }
}

static void t_frames_fit(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES];
    char cmd[64];
    uint32_t i;
    size_t most = 0;
    set_state();
    ig_host_init(&ig);
    ig.http_port = 8090u; /* the web server component too */
    for (i = 0; i < IG_HOT_QUERIES; i++) {
        snprintf(cmd, sizeof(cmd), "hot %u %u", (unsigned)(i * 100u), (unsigned)(i * 50u));
        UT_ASSERT(ig_host_command(&ig, &W, cmd));
    }
    for (i = 0; i < 240; i++) {
        size_t n;
        ig.env_dirty = ig.view_dirty = true; /* worst case: weather and view in every frame */
        n = ig_host_build_frame(&ig, &W, (double)i / 60.0, buf, sizeof(buf));
        UT_ASSERT(!ig.frame_overflow);
        if (n > most) most = n;
    }
    UT_ASSERT(most <= IG_MSG_MAX_BYTES);
    printf("    largest frame %u bytes (limit %u)\n", (unsigned)most, (unsigned)IG_MSG_MAX_BYTES);
}

/** The System web server component: the simulator's HTTP port at 1 Hz, nothing without one. */
static void t_web_port(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES];
    frame_t f;
    uint32_t i, seen = 0;
    set_state();
    ig_host_init(&ig);
    for (i = 0; i < IG_WEB_EVERY; i++) {
        size_t n = ig_host_build_frame(&ig, &W, (double)i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        UT_ASSERT(find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_WEB) == NULL); /* no web server known */
    }
    ig.http_port = 8090u;
    ig.pid = 18456u;
    for (i = 0; i < 2u * IG_WEB_EVERY; i++) {
        const cigi_component_ctrl_t *c;
        size_t n = ig_host_build_frame(&ig, &W, 1.0 + (double)i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_WEB);
        if (c != NULL) {
            seen++;
            UT_EQ(f.igc.host_frame % IG_WEB_EVERY, IG_WEB_PHASE);
            UT_EQ(c->instance_id, 0);
            UT_EQ(c->component_state, 1);
            UT_EQ(c->data[IG_WORD_A], 8090u);
            UT_EQ(c->data[IG_WORD_B], 18456u); /* the simulator's PID */
        }
    }
    UT_EQ(seen, 2u);
}

/** Build host frame i; the Glance component in it, or NULL. */
static const cigi_component_ctrl_t *glance_in(ig_host_t *ig, uint32_t i, frame_t *f)
{
    static uint8_t buf[IG_MSG_MAX_BYTES];
    size_t n = ig_host_build_frame(ig, &W, (double)i / 60.0, buf, sizeof(buf));
    decode_frame(buf, n, f);
    return find_comp(f, CIGI_CLASS_VIEW, IG_COMP_VIEW_GLANCE);
}

static void t_glance(void)
{
    static ig_host_t ig;
    static frame_t f;
    const cigi_component_ctrl_t *c;
    uint32_t i;
    set_state();
    ig_host_init(&ig);
    /* first frame: the view, with the resting look in View Control and the glance look */
    c = glance_in(&ig, 0u, &f);
    UT_ASSERT(f.has_view_ctrl && (c != NULL));
    UT_NEAR(f.vctl.pitch, IG_VIEW_PITCH_DEG, 1e-6);
    UT_NEAR(f.vctl.yaw, IG_VIEW_YAW_DEG, 1e-6);
    UT_EQ(f.vctl.roll, 0.0f);
    UT_EQ(c->instance_id, IG_VIEW_ID);
    UT_EQ(c->component_state, 1);
    UT_EQ(c->data[IG_WORD_A], 0u);
    UT_EQ(c->data[IG_WORD_B], cigi_word_from_float((float)IG_GLANCE_YAW_DEG));
    UT_EQ(c->data[IG_WORD_C], cigi_word_from_float((float)IG_GLANCE_PITCH_DEG));
    UT_EQ(c->data[IG_WORD_D], cigi_word_from_float((float)IG_GLANCE_FOV_DEG));
    UT_EQ(c->data[IG_WORD_E], cigi_word_from_float((float)IG_GLANCE_TIME_S));
    UT_EQ(c->data[IG_WORD_F], cigi_word_from_float((float)IG_GLANCE_HOLD_S));
    for (i = 1u; i < 10u; i++) {
        c = glance_in(&ig, i, &f);
        UT_EQ(c != NULL, (i % IG_VIEW_EVERY) == IG_VIEW_PHASE); /* then with the view, 1 Hz */
    }
    /* a press is sent at once: "ig glance", then the controller's D-pad left */
    UT_ASSERT(ig_host_command(&ig, &W, "ig glance"));
    c = glance_in(&ig, 10u, &f);
    UT_ASSERT((c != NULL) && f.has_view_ctrl);
    UT_EQ(c->data[IG_WORD_A], 1u);
    UT_ASSERT(glance_in(&ig, 11u, &f) == NULL);
    ig.glance_pad = 3u;
    c = glance_in(&ig, 12u, &f);
    UT_ASSERT(c != NULL);
    UT_EQ(c->data[IG_WORD_A], 4u);
    UT_ASSERT(glance_in(&ig, 13u, &f) == NULL);
    UT_ASSERT(!ig_host_command(&ig, &W, "ig glance now"));
}

static const char *last_event(void)
{
    return (W.ev_count > 0u) ? W.ev[(W.ev_count - 1u) % WORLD_EVENTS].text : "";
}

/** Whether one of the last few events holds the text (a start writes events of its own). */
static bool recent_event(const char *text)
{
    uint32_t k;
    for (k = 1u; k <= 8u && k <= W.ev_count; k++) {
        if (strstr(W.ev[(W.ev_count - k) % WORLD_EVENTS].text, text) != NULL) return true;
    }
    return false;
}

static size_t ig_message(uint8_t *buf, size_t cap, uint32_t last_host, uint16_t hot_id, bool valid, double h)
{
    cigi_writer_t w;
    cigi_sof_t s;
    cigi_hot_resp_t r;
    memset(&s, 0, sizeof(s));
    s.ig_mode = CIGI_IG_MODE_OPERATE;
    s.ig_frame = 77;
    s.last_host_frame = last_host;
    memset(&r, 0, sizeof(r));
    r.hot_id = hot_id;
    r.valid = valid;
    r.response_type = CIGI_HOT_TYPE_HOT;
    r.height = h;
    cigi_writer_init(&w, buf, cap);
    (void)cigi_put_sof(&w, &s);
    (void)cigi_put_hot_resp(&w, &r);
    return w.len;
}

static void t_receive_hot(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    char json[IG_STATUS_JSON_MAX];
    frame_t f;
    size_t n;
    uint32_t i;
    set_state();
    ig_host_init(&ig);
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 52.0 5.0 10"));

    /* frames 0..4 sent, then the IG answers frame 4 with a Start of Frame and the HOT */
    for (i = 0; i < 5; i++) {
        n = ig_host_build_frame(&ig, &W, 10.0 + i / 60.0, buf, sizeof(buf));
    }
    decode_frame(buf, n, &f);
    UT_EQ(f.n_hot, 1); /* frame 4 is a HOT frame */
    UT_EQ(f.hot[0].hot_id, IG_HOT_ID_OWNSHIP);
    UT_EQ(f.hot[0].request_type, CIGI_HOT_TYPE_HOT);
    n = ig_message(in, sizeof(in), 4, IG_HOT_ID_OWNSHIP, true, 12.5);
    ig_host_receive(&ig, &W, in, n, 10.1);
    UT_ASSERT(ig.connected);
    UT_EQ(ig.ig_frame, 77);
    UT_ASSERT(ig.latency_valid);
    UT_NEAR(ig.latency_s, 10.1 - (10.0 + 4.0 / 60.0), 1e-9);
    UT_ASSERT(ig.hot_valid);
    UT_NEAR(ig.hot_msl, 12.5, 0.0);
    ig_host_status_json(&ig, &W, 10.2, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"connected\":true") != NULL);
    UT_ASSERT(strstr(json, "\"msl\":12.50") != NULL);
    UT_ASSERT(strstr(json, "\"local\":2.50") != NULL);  /* 12.5 m MSL - 10 m origin */
    UT_ASSERT(strstr(json, "\"agl\":72.50") != NULL);   /* 10 + 75 - 12.5 */
    ig_host_status_json(&ig, &W, 20.0, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"valid\":false") != NULL); /* stale after IG_HOT_STALE_S */

    /* point query: sent in the next HOT frame until answered */
    UT_ASSERT(ig_host_command(&ig, &W, "hot 500 -250"));
    for (i = 0; i < 6; i++) {
        n = ig_host_build_frame(&ig, &W, 11.0 + i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        if (f.n_hot > 0) break;
    }
    UT_EQ(f.n_hot, 2);
    UT_EQ(f.hot[1].hot_id, 1);
    {
        double lat, lon;
        ig_geo_to_geo(&ig.origin, 500.0, -250.0, &lat, &lon);
        UT_NEAR(f.hot[1].lat, lat, 1e-12);
        UT_NEAR(f.hot[1].lon, lon, 1e-12);
    }
    n = ig_message(in, sizeof(in), ig.host_frame - 1u, 1, true, 31.0);
    ig_host_receive(&ig, &W, in, n, 11.2);
    UT_ASSERT(ig.query[0].answered && ig.query[0].valid);
    UT_ASSERT(strstr(last_event(), "IG terrain at n 500 e -250: 21.0 m above the origin (31.0 m MSL)") != NULL);
    for (i = 0; i < 6; i++) {
        n = ig_host_build_frame(&ig, &W, 12.0 + i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        if (f.n_hot > 0) break;
    }
    UT_EQ(f.n_hot, 1); /* answered: no longer asked */

    /* failure paths: each counted and reported with its own text */
    n = ig_message(in, sizeof(in), 0, 9, true, 1.0);
    ig_host_receive(&ig, &W, in, n, 12.5);
    UT_EQ(ig.unknown_hot, 1);
    UT_ASSERT(strstr(last_event(), "HOT response for unknown request 9") != NULL);
    in[CIGI_MAGIC_OFFSET] = 0x12;
    ig_host_receive(&ig, &W, in, n, 12.6);
    UT_EQ(ig.malformed, 1);
    UT_ASSERT(strstr(last_event(), "malformed message from the IG (byte-swap magic") != NULL);
    n = ig_message(in, sizeof(in), 0, 0, true, 1.0);
    ig_host_receive(&ig, &W, in, n - 1u, 12.7);
    UT_EQ(ig.malformed, 2);
    UT_ASSERT(strstr(last_event(), "malformed packet in a message from the IG (message ends inside a packet)") != NULL);
    ig_host_receive(&ig, &W, g_ig_ctrl, sizeof(g_ig_ctrl), 12.8);
    UT_EQ(ig.malformed, 3);
    UT_ASSERT(strstr(last_event(), "does not start with Start of Frame") != NULL);
    n = ig_message(in, sizeof(in), 0, 0, false, 0.0);
    ig_host_receive(&ig, &W, in, n, 12.9);
    UT_ASSERT(!ig.hot_valid);
    UT_ASSERT(strstr(last_event(), "no terrain under the aircraft") != NULL);
}

/** An IG message: Start of Frame, the IG state event and optionally an ownship HOT answer. */
static size_t ig_state_message(uint8_t *buf, size_t cap, uint32_t last_host, uint32_t flags, uint32_t request, bool hot,
                               double msl)
{
    cigi_writer_t w;
    cigi_sof_t s;
    cigi_event_t e;
    memset(&s, 0, sizeof(s));
    s.ig_mode = CIGI_IG_MODE_OPERATE;
    s.ig_frame = 99;
    s.last_host_frame = last_host;
    memset(&e, 0, sizeof(e));
    e.event_id = IG_EVENT_STATE;
    e.data[IG_EVT_WORD_FLAGS] = flags;
    e.data[IG_EVT_WORD_VOLUME] = cigi_word_from_float(0.8f);
    e.data[IG_EVT_WORD_REQUEST] = request;
    cigi_writer_init(&w, buf, cap);
    (void)cigi_put_sof(&w, &s);
    (void)cigi_put_event(&w, &e);
    if (hot) {
        cigi_hot_resp_t r;
        memset(&r, 0, sizeof(r));
        r.hot_id = IG_HOT_ID_OWNSHIP;
        r.valid = true;
        r.response_type = CIGI_HOT_TYPE_HOT;
        r.host_frame_lsn = (uint8_t)(last_host & 0xFu);
        r.height = msl;
        (void)cigi_put_hot_resp(&w, &r);
    }
    return w.len;
}

static uint32_t req(uint32_t serial, ig_req_t code)
{
    return serial | ((uint32_t)code << 16);
}

/** The IG state event: the menu pauses and resumes, the IG's requests become simulator commands
    (ui open telemetry ...), views chosen in the IG are followed, camera taps go on from the IG's
    view, and the IG's terrain answers set the simulator's ground. */
static void t_ig_state(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    char cmd[IG_CMD_MAX];
    char json[IG_STATUS_JSON_MAX];
    const uint32_t avail = IG_EVT_MENU_AVAIL | IG_EVT_SOUND_ON | ((uint32_t)IG_VIEW_CHASE << IG_EVT_VIEW_SHIFT);
    frame_t f;
    size_t n;
    uint32_t i;
    set_state();
    W.geo_lat = 52.3105;
    W.geo_lon = 4.7683;
    W.geo_elev = -3.0;
    ig_host_init(&ig);
    ig.enabled = true; /* as connected (no socket in the test) */
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 52.3105 4.7683 -3")); /* the geo origin */
    for (i = 0; i < 5; i++) {
        n = ig_host_build_frame(&ig, &W, 1.0 + i / 60.0, buf, sizeof(buf));
    }
    /* first state: the baseline (the old request serial 3 is not acted on) */
    n = ig_state_message(in, sizeof(in), 4, avail, req(3, IG_REQ_OPEN_MISSION), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.1);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_menu_available(&ig));
    UT_ASSERT(ig_host_plays_aural(&ig));
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* the menu opens: pause; it closes: resume */
    ig.paused = false;
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(3, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.2);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    /* "Open telemetry window" in the menu */
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(4, IG_REQ_OPEN_TELEMETRY), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.3);
    ig_host_receive(&ig, &W, in, n, 1.31); /* repeated in every message: acted on once */
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "ui open telemetry") == 0);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    n = ig_state_message(in, sizeof(in), 4, avail, req(5, IG_REQ_ACK), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.4);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "btn mw_ack") == 0);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "btn mc_ack") == 0);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    /* already paused when the menu opens: no resume on close */
    ig.paused = true;
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(5, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.5);
    ig_host_service(&ig, &W);
    n = ig_state_message(in, sizeof(in), 4, avail, req(5, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.6);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* quitting from the menu gives the pause back */
    ig.paused = false;
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(5, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.7);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    UT_ASSERT((ig_host_pause_by(&ig) != NULL) && (strcmp(ig_host_pause_by(&ig), "ig_menu") == 0));
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(6, IG_REQ_QUIT), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.8);
    n = ig_state_message(in, sizeof(in), 4, avail, req(6, IG_REQ_QUIT), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.9);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    UT_ASSERT(strstr(last_event(), "goes on") != NULL);
    UT_ASSERT(ig_host_pause_by(&ig) == NULL);
    ig.paused = false;
    /* OPTIONS opens the menu: the Menu Input component counts it at once */
    ig_host_menu_toggle(&ig);
    ig.menu_count[IG_MENU_KEY_DOWN] = 2;
    n = ig_host_build_frame(&ig, &W, 2.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    {
        const cigi_component_ctrl_t *c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_MENU);
        UT_ASSERT(c != NULL);
        if (c != NULL) {
            UT_EQ(c->data[IG_MENU_KEY_TOGGLE], 1u);
            UT_EQ(c->data[IG_MENU_KEY_DOWN], 2u);
        }
    }
    /* views: the IG chose orbit with its keys; R1 taps go on to tower, then cockpit */
    n = ig_state_message(in, sizeof(in), 4, IG_EVT_MENU_AVAIL | ((uint32_t)IG_VIEW_ORBIT << IG_EVT_VIEW_SHIFT),
                         req(6, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 2.1);
    UT_EQ(ig.view, IG_VIEW_ORBIT);
    UT_ASSERT(!ig_host_plays_aural(&ig)); /* sound off in the IG: the ground station plays */
    ig.view_pad = 1;
    ig_host_service(&ig, &W);
    UT_EQ(ig.view, IG_VIEW_TOWER);
    ig.view_pad = 2;
    ig_host_service(&ig, &W);
    UT_EQ(ig.view, IG_VIEW_COCKPIT);
    {
        const cigi_component_ctrl_t *c = NULL;
        uint32_t serial = ig.view_serial;
        ig.view_dirty = false;
        for (i = 0; i < 6; i++) {
            n = ig_host_build_frame(&ig, &W, 2.2 + i / 60.0, buf, sizeof(buf));
            decode_frame(buf, n, &f);
            c = find_comp(&f, CIGI_CLASS_VIEW, IG_COMP_VIEW_MODE);
            if (c != NULL) break;
        }
        UT_ASSERT(c != NULL);
        if (c != NULL) {
            UT_EQ(c->component_state, IG_VIEW_COCKPIT);
            UT_EQ(c->data[IG_WORD_F], serial); /* the IG takes each host view by its serial */
        }
    }
    /* the ground station's gamepad R1: "ig view next", as a tap */
    UT_ASSERT(ig_host_command(&ig, &W, "ig view next"));
    UT_EQ(ig.view, IG_VIEW_CHASE);
    UT_ASSERT(ig_host_command(&ig, &W, "ig view orbit"));
    UT_ASSERT(ig_host_command(&ig, &W, "ig view next"));
    UT_EQ(ig.view, IG_VIEW_TOWER);
    UT_ASSERT(!ig_host_command(&ig, &W, "ig view sideways"));
    /* the rotor component carries the engine rating: the IG's power scale (blade slap) */
    {
        const cigi_component_ctrl_t *c = NULL;
        for (i = 0; i < 6 && c == NULL; i++) {
            n = ig_host_build_frame(&ig, &W, 2.5 + i / 60.0, buf, sizeof(buf));
            decode_frame(buf, n, &f);
            c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_ROTOR);
        }
        UT_ASSERT(c != NULL);
        if (c != NULL) UT_NEAR(cigi_float_from_word(c->data[IG_WORD_F]), HELI_P_MCP, 1.0);
    }
    /* the controller's look */
    ig.look_x = 0.5;
    n = ig_host_build_frame(&ig, &W, 3.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    {
        const cigi_component_ctrl_t *c = find_comp(&f, CIGI_CLASS_VIEW, IG_COMP_VIEW_LOOK);
        UT_ASSERT(c != NULL && c->component_state == 1);
        if (c != NULL) UT_NEAR(cigi_float_from_word(c->data[0]), 0.5, 0.0);
    }
    ig.look_x = 0.0;
    n = ig_host_build_frame(&ig, &W, 3.01, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_ASSERT(find_comp(&f, CIGI_CLASS_VIEW, IG_COMP_VIEW_LOOK) != NULL); /* once at rest */
    n = ig_host_build_frame(&ig, &W, 3.02, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_ASSERT(find_comp(&f, CIGI_CLASS_VIEW, IG_COMP_VIEW_LOOK) == NULL);
    /* the aural alert and its text */
    ig.aural.seq = 7;
    ig.aural.kind = 1;
    ig.aural.msg = 0;
    snprintf(ig.aural.text, sizeof(ig.aural.text), "ACT RIGHT DEGRADED");
    n = ig_host_build_frame(&ig, &W, 3.03, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    {
        const cigi_component_ctrl_t *c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_AURAL);
        const cigi_component_ctrl_t *t = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_AURAL_TEXT);
        UT_ASSERT(c != NULL && t != NULL);
        if (c != NULL && t != NULL) {
            UT_EQ(c->component_state, 1);
            UT_EQ(c->data[0], 7u);
            UT_EQ(t->data[0], 0x41435420u); /* "ACT " */
            UT_EQ(t->data[4], 0x45440000u); /* "ED" and the end */
        }
    }
    /* ground: the answer to the request of frame k (its 4 low bits) against the simulator's terrain
       at the point asked; flat simulator ground here, so the correction is the height above the
       origin */
    for (i = 0; i < 12; i++) {
        n = ig_host_build_frame(&ig, &W, 4.0 + i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        if (f.n_hot > 0) break;
    }
    UT_EQ(f.n_hot, 1);
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, IG_EVT_MENU_AVAIL, req(6, IG_REQ_NONE), true, 9.5);
    ig_host_receive(&ig, &W, in, n, 4.3);
    ig_host_service(&ig, &W);
    UT_ASSERT(W.ground_ig);
    UT_NEAR(W.ground_ig_corr, 9.5 - (-3.0), 1e-9);
    ig_host_status_json(&ig, &W, 4.3, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"source\":\"ig\"") != NULL);
    UT_ASSERT(strstr(json, "\"target\":12.50") != NULL);
    /* the first answer since the start was taken at once, the aircraft moving with the ground */
    UT_ASSERT(!W.ground_snap);
    UT_NEAR(W.terrain.corr, 12.5, 1e-9);
    UT_NEAR(W.heli.pos[2], -75.0 - 12.5, 1e-9);
    /* later answers are slewed (world_ground_corr_step), the aircraft stays */
    for (i = 0; i < 12; i++) {
        n = ig_host_build_frame(&ig, &W, 4.4 + i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        if (f.n_hot > 0) break;
    }
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, IG_EVT_MENU_AVAIL, req(6, IG_REQ_NONE), true, 20.0);
    ig_host_receive(&ig, &W, in, n, 4.7);
    ig_host_service(&ig, &W);
    UT_NEAR(W.ground_ig_corr, 23.0, 1e-9);
    UT_NEAR(W.terrain.corr, 12.5, 1e-9);
    UT_NEAR(W.heli.pos[2], -87.5, 1e-9);
    /* a new start: an answer to a request made before it is not taken at once; the next is */
    for (i = 0; i < 12; i++) {
        n = ig_host_build_frame(&ig, &W, 4.8 + i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        if (f.n_hot > 0) break;
    }
    world_reset(&W, HELI_RESET_HOVER);
    UT_ASSERT(W.ground_snap);
    {
        const double z0 = W.heli.pos[2];
        const double c0 = W.terrain.corr; /* the start's ground (its first model step slews a little) */
        n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, IG_EVT_MENU_AVAIL, req(6, IG_REQ_NONE), true, 40.0);
        ig_host_receive(&ig, &W, in, n, 5.1);
        ig_host_service(&ig, &W);
        UT_ASSERT(W.ground_snap);
        UT_ASSERT(!W.ground_ig); /* the last place's answer is not this one's: the simulator's own ground */
        UT_NEAR(W.heli.pos[2], z0, 1e-9);
        for (i = 0; i < 12; i++) {
            n = ig_host_build_frame(&ig, &W, 5.2 + i / 60.0, buf, sizeof(buf));
            decode_frame(buf, n, &f);
            if (f.n_hot > 0) break;
        }
        n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, IG_EVT_MENU_AVAIL, req(6, IG_REQ_NONE), true, 40.0);
        ig_host_receive(&ig, &W, in, n, 5.5);
        ig_host_service(&ig, &W);
        UT_ASSERT(!W.ground_snap);
        UT_NEAR(W.terrain.corr, 43.0, 1e-9);
        UT_NEAR(W.heli.pos[2], z0 - (43.0 - c0), 1e-9); /* the hover height above the ground kept */
        UT_NEAR(-W.heli.pos[2] - terrain_height(&W.terrain, W.heli.pos[0], W.heli.pos[1]), HELI_HOVER_HEIGHT, 1e-9);
    }
    /* "ig ground off": the simulator's own terrain */
    UT_ASSERT(ig_host_command(&ig, &W, "ig ground off"));
    UT_ASSERT(!W.ground_ig);
    UT_ASSERT(ig_host_command(&ig, &W, "ig menu"));
    UT_EQ(ig.menu_toggle, 2u);
    /* "ig menu <key>": one press of a key of the IG's menu, counted with the controller's */
    {
        uint32_t down0 = ig.menu_count[IG_MENU_KEY_DOWN];
        UT_ASSERT(ig_host_command(&ig, &W, "ig menu down"));
        UT_ASSERT(ig_host_command(&ig, &W, "ig menu select"));
        UT_ASSERT(ig_host_command(&ig, &W, "ig menu select"));
        UT_ASSERT(!ig_host_command(&ig, &W, "ig menu sideways"));
        n = ig_host_build_frame(&ig, &W, 9.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        {
            const cigi_component_ctrl_t *c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_MENU);
            UT_ASSERT(c != NULL);
            if (c != NULL) {
                UT_EQ(c->data[IG_MENU_KEY_DOWN], down0 + 1u);
                UT_EQ(c->data[IG_MENU_KEY_SELECT], ig.menu_count[IG_MENU_KEY_SELECT] + 2u);
            }
        }
    }
    W.ground_ig = false;
}

/** Connect ig to a UDP port nobody answers on (127.0.0.1). */
static bool connect_quiet(ig_host_t *ig, uint16_t port)
{
    char addr[32];
    snprintf(addr, sizeof(addr), "127.0.0.1:%u", (unsigned)port);
    return ig_host_connect(ig, &W, addr, 0u);
}

/** The IG falls silent: its ground is kept; with its menu open, the menu's pause is given back. */
static void t_silent_ig(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    char cmd[IG_CMD_MAX];
    const uint32_t avail = IG_EVT_MENU_AVAIL;
    frame_t f;
    size_t n;
    uint32_t i;
    set_state();
    W.geo_lat = 52.3105;
    W.geo_lon = 4.7683;
    W.geo_elev = -3.0;
    ig_host_init(&ig);
    UT_ASSERT(connect_quiet(&ig, 47191u));
    ig_host_poll(&ig, &W, 1.0, false, 1.0); /* the geo origin followed */
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, avail, req(1, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.0);
    for (i = 0; i < 12; i++) {
        n = ig_host_build_frame(&ig, &W, 1.0 + i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        if (f.n_hot > 0) break;
    }
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, avail, req(1, IG_REQ_NONE), true, 9.5);
    ig_host_receive(&ig, &W, in, n, 1.3);
    ig_host_poll(&ig, &W, 1.3, false, 1.0);
    UT_ASSERT(ig.connected && W.ground_ig);
    /* the menu opens: paused */
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, avail | IG_EVT_MENU_OPEN, req(1, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.4);
    ig_host_poll(&ig, &W, 1.4, false, 1.0);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    /* silent: disconnected, the IG's ground kept, still paused */
    ig_host_poll(&ig, &W, 1.4 + IG_LINK_TIMEOUT_S + 0.1, true, 1.0);
    UT_ASSERT(!ig.connected);
    UT_ASSERT(W.ground_ig);
    UT_NEAR(W.ground_ig_corr, 12.5, 1e-9);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* silent for IG_MENU_RELEASE_S: resumed, once */
    ig_host_poll(&ig, &W, 1.4 + IG_MENU_RELEASE_S + 0.1, true, 1.0);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    UT_ASSERT(strstr(last_event(), "silent with its menu open") != NULL);
    ig_host_poll(&ig, &W, 1.4 + IG_MENU_RELEASE_S + 0.2, false, 1.0);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* the link closed with the menu's pause held: resumed */
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, avail | IG_EVT_MENU_OPEN, req(1, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 20.0);
    ig_host_poll(&ig, &W, 20.0, false, 1.0);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig_host_disconnect(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    UT_ASSERT(!W.ground_ig || !ig.enabled);
    W.ground_ig = false;
}

/** One simulator per IG on this computer: the last one pointed at it takes it, the other lets go. */
static void t_one_host_per_ig(void)
{
    static ig_host_t a, b;
    char json[IG_STATUS_JSON_MAX];
    double t;
    set_state();
    ig_host_init(&a);
    ig_host_init(&b);
    a.http_port = 8150u;
    a.pid = 1111u;
    b.http_port = 8151u;
    b.pid = 2222u;
    UT_ASSERT(connect_quiet(&a, 47192u));
    UT_ASSERT(a.own);
    ig_host_status_json(&a, &W, 0.0, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"owner\":true,\"taken_by\":null") != NULL);
    UT_ASSERT(connect_quiet(&b, 47192u));
    UT_ASSERT(!b.own && b.own_wait); /* asked a to let go, sends nothing meanwhile */
    for (t = 0.0; t < 1.0 && !b.own; t += 0.05) {
        ig_host_poll(&a, &W, t, false, 1.0);
        ig_host_poll(&b, &W, t + 0.01, false, 1.0);
    }
    UT_ASSERT(b.own);
    UT_ASSERT(!a.enabled);
    UT_ASSERT(a.taken);
    UT_EQ(a.taken_port, 8151u);
    UT_EQ(a.taken_pid, 2222u);
    ig_host_status_json(&a, &W, t, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"taken_by\":{\"port\":8151,\"pid\":2222,\"addr\":\"127.0.0.1:47192\"}") != NULL);
    /* a takes it back */
    UT_ASSERT(connect_quiet(&a, 47192u));
    UT_ASSERT(!a.taken);
    for (t = 2.0; t < 3.0 && !a.own; t += 0.05) {
        ig_host_poll(&b, &W, t, false, 1.0);
        ig_host_poll(&a, &W, t + 0.01, false, 1.0);
    }
    UT_ASSERT(a.own && !b.enabled && b.taken);
    UT_EQ(b.taken_port, 8150u);
    /* a holder that does not answer (hung): sent anyway after IG_OWNER_WAIT_S */
    UT_ASSERT(connect_quiet(&b, 47192u));
    UT_ASSERT(b.own_wait);
    for (t = 4.0; (t < 4.0 + IG_OWNER_WAIT_S + 0.2) && b.own_wait; t += 0.05) {
        ig_host_poll(&b, &W, t, false, 1.0);
    }
    UT_ASSERT(!b.own_wait && !b.own);
    UT_ASSERT(strstr(last_event(), "sending anyway") != NULL);
    /* a closed link frees the IG at once */
    ig_host_disconnect(&a, &W);
    ig_host_poll(&b, &W, 6.0, false, 1.0);
    UT_ASSERT(b.own);
    /* another IG with the same port number (another address) is not taken from b */
    UT_ASSERT(ig_host_connect(&a, &W, "127.0.0.2:47192", 0u));
    for (t = 7.0; t < 7.5; t += 0.05) {
        ig_host_poll(&b, &W, t, false, 1.0);
        ig_host_poll(&a, &W, t + 0.01, false, 1.0);
    }
    UT_ASSERT(b.enabled && b.own && !b.taken);
    ig_host_disconnect(&a, &W);
    ig_host_disconnect(&b, &W);
}

static void t_commands(void)
{
    static ig_host_t ig;
    set_state();
    ig_host_init(&ig);
    UT_ASSERT(ig_host_is_command("ig view chase"));
    UT_ASSERT(ig_host_is_command("hot"));
    UT_ASSERT(ig_host_is_command("hot 1 2"));
    UT_ASSERT(!ig_host_is_command("igloo"));
    UT_ASSERT(!ig_host_is_command("hotel 1"));
    UT_ASSERT(!ig_host_is_command("env vis 100"));
    UT_ASSERT(ig_host_command(&ig, &W, "ig view cockpit"));
    UT_EQ(ig.view, IG_VIEW_COCKPIT);
    UT_ASSERT(ig_host_command(&ig, &W, "ig view tower"));
    UT_EQ(ig.view, IG_VIEW_TOWER);
    UT_ASSERT(!ig_host_command(&ig, &W, "ig view sideways"));
    UT_EQ(ig.view, IG_VIEW_TOWER);
    UT_ASSERT(ig_host_command(&ig, &W, "ig fov 500"));
    UT_NEAR(ig.fov_deg, IG_FOV_MAX_DEG, 0.0);
    UT_ASSERT(ig_host_command(&ig, &W, "ig light landing off"));
    UT_EQ(ig.light[IG_LIGHT_LANDING], IG_LIGHT_OFF);
    UT_ASSERT(!ig_host_light_on(&ig, &W, IG_LIGHT_LANDING));
    UT_ASSERT(ig_host_command(&ig, &W, "ig light search on"));
    UT_ASSERT(ig_host_light_on(&ig, &W, IG_LIGHT_SEARCH));
    UT_ASSERT(!ig_host_command(&ig, &W, "ig light beacon on"));
    UT_ASSERT(!ig_host_command(&ig, &W, "ig light nav dim"));
    UT_ASSERT(ig_host_command(&ig, &W, "ig search 30 -45"));
    UT_NEAR(ig.search_pan_deg, 30.0, 0.0);
    UT_NEAR(ig.search_tilt_deg, -45.0, 0.0);
    UT_ASSERT(!ig_host_command(&ig, &W, "ig origin 95 5 0"));
    UT_ASSERT(!ig_host_command(&ig, &W, "ig origin 52 x 0"));
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin -33.9461 151.1772 6"));
    UT_NEAR(ig.origin.lat, -33.9461, 0.0);
    UT_NEAR(ig.origin.radius, 6370049.625460, 1e-5);
    UT_ASSERT(ig_host_command(&ig, &W, "ig geoid 43.5"));
    UT_ASSERT(ig.geoid_known);
    UT_ASSERT(ig_host_command(&ig, &W, "ig geoid auto"));
    UT_ASSERT(!ig.geoid_known);
    UT_ASSERT(ig_host_command(&ig, &W, "ig tower -100 50 30"));
    UT_NEAR(ig.tower_h, 30.0, 0.0);
    UT_ASSERT(ig_host_command(&ig, &W, "ig date 2026-12-24"));
    UT_EQ(ig.date_month, 12);
    UT_ASSERT(!ig_host_command(&ig, &W, "ig date 2026-13-01"));
    UT_ASSERT(!ig_host_command(&ig, &W, "ig date tomorrow"));
    UT_ASSERT(ig_host_command(&ig, &W, "ig date today"));
    UT_ASSERT(!ig.date_set);
    UT_ASSERT(ig_host_command(&ig, &W, "ig status"));
    UT_ASSERT(strstr(last_event(), "IG link: off") != NULL);
    UT_ASSERT(ig_host_command(&ig, &W, "hot"));
    UT_ASSERT(strstr(last_event(), "no answer (IG link off)") != NULL);
    UT_ASSERT(!ig_host_command(&ig, &W, "hot 1"));
    UT_ASSERT(!ig_host_command(&ig, &W, "ig"
                                         " frobnicate"));
    /* bad addresses are rejected with their own messages, nothing opened */
    UT_ASSERT(ig_host_command(&ig, &W, "ig connect nohostport"));
    UT_ASSERT(strstr(last_event(), "no host before the port") != NULL);
    UT_ASSERT(ig_host_command(&ig, &W, "ig connect 127.0.0.1:99999"));
    UT_ASSERT(strstr(last_event(), "bad IG port") != NULL);
    UT_ASSERT(ig_host_command(&ig, &W, "ig connect bad\"name:1"));
    UT_ASSERT(strstr(last_event(), "bad IG address") != NULL);
    UT_ASSERT(!ig.enabled);
    UT_ASSERT(!ig_host_command(&ig, &W, "ig connect 127.0.0.1:47100 notaport"));
}

/* Night, overcast rain, a stopped rotor on the ground: lights and weather follow the state. */
static void t_lights_and_weather(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES];
    frame_t f;
    size_t n;
    set_state();
    ig_host_init(&ig);
    W.heli.omega = 0.0;
    W.heli.eng[0].lit = false;
    W.heli.thrust = 0.0;
    W.heli.pos[2] = -1.6;
    W.heli.ground_force = 26000.0;
    W.env.cloud_cover = 1.0;
    W.env.rain = 1.0;
    W.env.vis = 400.0;
    W.env.hour = 23.5; /* local: 23:30 at 5 E is 23:10 UTC */
    UT_ASSERT(ig_host_command(&ig, &W, "ig date 2026-12-31"));
    UT_ASSERT(!ig_host_light_on(&ig, &W, IG_LIGHT_STROBE));
    UT_ASSERT(!ig_host_light_on(&ig, &W, IG_LIGHT_LANDING));
    UT_ASSERT(ig_host_light_on(&ig, &W, IG_LIGHT_NAV));
    n = ig_host_build_frame(&ig, &W, 0.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_EQ(f.wx[0].cloud_type, CIGI_CLOUD_NIMBOSTRATUS);
    UT_EQ(f.wx[1].severity, CIGI_SEVERITY_MAX);
    UT_EQ(f.cel.hour, 23);
    UT_EQ(f.cel.minute, 10);
    UT_EQ(f.cel.date, 12312026u);
    UT_NEAR(f.part[IG_PART_SKIDS].z, -26000.0 / IG_SKID_STIFFNESS_N_PER_M, 1e-6);
    UT_NEAR(f.part[IG_PART_MR_BLADE1].pitch, -IG_DROOP_DEG, 1e-5); /* stopped: droop, no tilt */
    UT_NEAR(f.rate_part[0].yaw_rate, 0.0, 0.0);
    /* local 0:10 at 5 E is 23:50 UTC on the day before */
    W.env.hour = 0.1666667;
    UT_ASSERT(ig_host_command(&ig, &W, "ig date 2026-01-01"));
    n = ig_host_build_frame(&ig, &W, 0.1, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_EQ(f.cel.hour, 23);
    UT_EQ(f.cel.minute, 50);
    UT_EQ(f.cel.date, 12312025u);
    /* paused: no rates, so the IG holds the picture still */
    ig_host_poll(&ig, &W, 0.0, true, 1.0); /* not connected: only records nothing */
    ig.paused = true;
    n = ig_host_build_frame(&ig, &W, 0.2, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_NEAR(f.rate_own.x_rate, 0.0, 0.0);
}

/* The IG's origin follows the simulator's geo origin; "ig origin" overrides it until the next one. */
static void t_follow_geo(void)
{
    static ig_host_t ig;
    set_state();
    ig_host_init(&ig);
    UT_ASSERT(ig_host_command(&ig, &W, "ig geoid 43.5"));
    ig_host_poll(&ig, &W, 0.0, false, 1.0); /* the default geo origin is the IG's default: no change */
    UT_NEAR(ig.origin.lat, IG_DEFAULT_ORIGIN_LAT_DEG, 0.0);
    UT_ASSERT(ig.geoid_known);
    /* "geo origin 45.588699 -122.598 9.4 KPDX" (a scenario, the WORLD card) */
    W.geo_lat = 45.588699;
    W.geo_lon = -122.598;
    W.geo_elev = 9.4;
    snprintf(W.geo_name, sizeof(W.geo_name), "KPDX");
    ig.env_dirty = false;
    ig_host_poll(&ig, &W, 0.1, false, 1.0);
    UT_NEAR(ig.origin.lat, 45.588699, 0.0);
    UT_NEAR(ig.origin.lon, -122.598, 0.0);
    UT_NEAR(ig.origin.elev, 9.4, 0.0);
    UT_NEAR(ig.origin.radius, ig_geo_gaussian_radius(45.588699), 1e-6);
    UT_ASSERT(!ig.geoid_known); /* the geoid given was for the old origin */
    UT_ASSERT(ig.env_dirty);    /* sent with the next frame */
    /* "ig origin" overrides it, and is kept while the geo origin stays */
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin -33.9461 151.1772 6"));
    ig_host_poll(&ig, &W, 0.2, false, 1.0);
    UT_NEAR(ig.origin.lat, -33.9461, 0.0);
    /* the next geo origin wins again */
    W.geo_lat = 47.0;
    W.geo_lon = -121.0;
    W.geo_elev = 500.0;
    ig_host_poll(&ig, &W, 0.3, false, 1.0);
    UT_NEAR(ig.origin.lat, 47.0, 0.0);
    UT_NEAR(ig.origin.elev, 500.0, 0.0);
    /* an origin the IG cannot take is reported and the IG keeps its own */
    W.geo_elev = IG_ELEV_MAX_M + 1.0;
    ig_host_poll(&ig, &W, 0.4, false, 1.0);
    UT_NEAR(ig.origin.elev, 500.0, 0.0);
    UT_ASSERT(strstr(last_event(), "outside the IG's range") != NULL);
}

/* ---- solid scenery, start check, crash text --------------------------------------------------- */

/** The IG's state with extra packets after it: a writer left open at the end of ig_state_message. */
static void ig_more(cigi_writer_t *w, uint8_t *buf, size_t cap, size_t len)
{
    w->buf = buf;
    w->cap = cap;
    w->len = len;
    w->overflow = false;
}

/** A contact report of the IG for a hull segment. */
static size_t ig_contact_message(uint8_t *buf, size_t cap, uint32_t flags, uint8_t segment, uint32_t material)
{
    cigi_writer_t w;
    cigi_coll_seg_notif_t c;
    size_t n = ig_state_message(buf, cap, 4, flags, 0u, false, 0.0);
    ig_more(&w, buf, cap, n);
    memset(&c, 0, sizeof(c));
    c.entity_id = IG_OWNSHIP_ID;
    c.segment_id = segment;
    c.material = material;
    c.distance = 1.5f;
    (void)cigi_put_coll_seg_notif(&w, &c);
    return w.len;
}

/** A start check answer of the IG. */
static size_t ig_spot_message(uint8_t *buf, size_t cap, uint32_t flags, uint32_t serial, ig_spot_result_t result,
                              ig_spot_why_t why, float north, float east)
{
    cigi_writer_t w;
    cigi_event_t e;
    size_t n = ig_state_message(buf, cap, 4, flags, 0u, false, 0.0);
    ig_more(&w, buf, cap, n);
    memset(&e, 0, sizeof(e));
    e.event_id = IG_EVENT_SPOT;
    e.data[0] = (serial & 0xFFFFu) | ((uint32_t)result << IG_SPOT_RESULT_SHIFT) | ((uint32_t)why << IG_SPOT_REASON_SHIFT);
    e.data[1] = cigi_word_from_float(north);
    e.data[2] = cigi_word_from_float(east);
    (void)cigi_put_event(&w, &e);
    return w.len;
}

/** Bytes of a component as the encoder writes it, against golden bytes. */
static int same_component(const cigi_component_ctrl_t *c, const unsigned char *golden, size_t size)
{
    uint8_t buf[CIGI_SIZE_COMPONENT_CTRL];
    cigi_writer_t w;
    cigi_writer_init(&w, buf, sizeof(buf));
    (void)cigi_put_component_ctrl(&w, c);
    return same_bytes(buf, w.len, golden, size);
}

/** The first hull segment of a part with a material in its mask. */
static uint8_t hull_segment(const ig_host_t *ig, ig_hull_part_t part)
{
    uint8_t k;
    for (k = 0; k < ig->hull_n; k++) {
        if (ig->hull[k].part == (uint8_t)part) return k;
    }
    return 255u;
}

/** The new packets against the golden bytes of the ICD layouts, both ways. */
static void t_solid_golden(void)
{
    uint8_t buf[64];
    cigi_writer_t w;
    cigi_reader_t r;
    cigi_packet_t p;
    cigi_coll_seg_def_t d;
    cigi_coll_seg_notif_t c;
    cigi_event_t e;
    size_t n;
    memset(&d, 0, sizeof(d));
    d.entity_id = 0;
    d.segment_id = 7;
    d.enable = true;
    d.x1 = 5.125f;
    d.z1 = -1.5f;
    d.x2 = -5.125f;
    d.y2 = 0.25f;
    d.z2 = -1.5f;
    d.material_mask = IG_MAT_TERRAIN | IG_MAT_BUILDING;
    cigi_writer_init(&w, buf, sizeof(buf));
    UT_EQ(cigi_put_coll_seg_def(&w, &d), CIGI_OK);
    UT_ASSERT(same_bytes(buf, w.len, g_coll_seg_def, sizeof(g_coll_seg_def)));
    memset(&c, 0, sizeof(c));
    c.segment_id = 7;
    c.material = IG_MAT_BUILDING;
    c.distance = 3.25f;
    cigi_writer_init(&w, buf, sizeof(buf));
    UT_EQ(cigi_put_coll_seg_notif(&w, &c), CIGI_OK);
    UT_ASSERT(same_bytes(buf, w.len, g_coll_seg_notif, sizeof(g_coll_seg_notif)));
    memset(&e, 0, sizeof(e));
    e.event_id = IG_EVENT_SPOT;
    e.data[0] = 5u | ((uint32_t)IG_SPOT_MOVE << IG_SPOT_RESULT_SHIFT) | ((uint32_t)IG_SPOT_WHY_INSIDE << IG_SPOT_REASON_SHIFT);
    e.data[1] = cigi_word_from_float(12.5f);
    e.data[2] = cigi_word_from_float(-40.0f);
    cigi_writer_init(&w, buf, sizeof(buf));
    UT_EQ(cigi_put_event(&w, &e), CIGI_OK);
    UT_ASSERT(same_bytes(buf, w.len, g_event_spot, sizeof(g_event_spot)));
    UT_EQ(cigi_packet_size(CIGI_ID_COLL_SEG_DEF), 40);
    UT_EQ(cigi_packet_size(CIGI_ID_COLL_SEG_NOTIF), 16);

    /* decoded from the golden bytes: the definition in a host message, the report in an IG message */
    n = cat(buf, 0, g_ig_ctrl, sizeof(g_ig_ctrl));
    n = cat(buf, n, g_coll_seg_def, sizeof(g_coll_seg_def));
    UT_EQ(cigi_reader_begin(&r, buf, n), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_ASSERT(p.known && p.id == CIGI_ID_COLL_SEG_DEF);
    UT_EQ(p.u.coll_def.entity_id, 0);
    UT_EQ(p.u.coll_def.segment_id, 7);
    UT_ASSERT(p.u.coll_def.enable);
    UT_NEAR(p.u.coll_def.x1, 5.125, 0.0);
    UT_NEAR(p.u.coll_def.y1, 0.0, 0.0);
    UT_NEAR(p.u.coll_def.z1, -1.5, 0.0);
    UT_NEAR(p.u.coll_def.x2, -5.125, 0.0);
    UT_NEAR(p.u.coll_def.y2, 0.25, 0.0);
    UT_NEAR(p.u.coll_def.z2, -1.5, 0.0);
    UT_EQ(p.u.coll_def.material_mask, 3u);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_END);
    n = cat(buf, 0, g_sof, sizeof(g_sof));
    n = cat(buf, n, g_coll_seg_notif, sizeof(g_coll_seg_notif));
    UT_EQ(cigi_reader_begin(&r, buf, n), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_ASSERT(p.known && p.id == CIGI_ID_COLL_SEG_NOTIF);
    UT_EQ(p.u.coll_notif.entity_id, 0);
    UT_EQ(p.u.coll_notif.segment_id, 7);
    UT_ASSERT(!p.u.coll_notif.entity_hit);
    UT_EQ(p.u.coll_notif.contacted_id, 0);
    UT_EQ(p.u.coll_notif.material, 2u);
    UT_NEAR(p.u.coll_notif.distance, 3.25, 0.0);
    /* a report cut short is a malformed packet */
    UT_EQ(cigi_reader_begin(&r, buf, n - 3u), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_OK);
    UT_EQ(cigi_reader_next(&r, &p), CIGI_E_SHORT);
}

/** The hull goes to the IG as collision detection segments of the collision model: every part,
    the rotor against the terrain too; one definition a frame, all at once for a new IG. */
static void t_hull_segments(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    cigi_reader_t r;
    cigi_packet_t p;
    uint32_t seen[IG_HULL_SEG_MAX];
    uint32_t parts[IG_HULL_PARTS];
    uint32_t i, k, frames, defs;
    size_t n;
    set_state();
    ig_host_init(&ig);
    UT_EQ(ig.hull_n, 33u); /* rotor 4 + 12, fuselage 1 + 6, boom 1 + 4, fin, two skids, tail rotor 2 */
    memset(parts, 0, sizeof(parts));
    for (k = 0; k < ig.hull_n; k++) {
        const ig_hull_seg_t *s = &ig.hull[k];
        double reach_a = sqrt((double)s->a[0] * s->a[0] + (double)s->a[1] * s->a[1] + (double)s->a[2] * s->a[2]);
        double reach_b = sqrt((double)s->b[0] * s->b[0] + (double)s->b[1] * s->b[1] + (double)s->b[2] * s->b[2]);
        UT_ASSERT(s->part < IG_HULL_PARTS);
        parts[s->part]++;
        UT_ASSERT((s->mask & IG_MAT_BUILDING) != 0u); /* every part against the buildings */
        UT_EQ((s->mask & IG_MAT_TERRAIN) != 0u, s->part == IG_HULL_MAIN_ROTOR);
        UT_ASSERT(reach_a < 7.5 && reach_b < 7.5); /* within the helicopter: the fin's end is 7.0 m aft */
        UT_ASSERT(strcmp(ig_host_hull_name(s->part), "?") != 0);
    }
    UT_EQ(parts[IG_HULL_MAIN_ROTOR], 16u);
    UT_EQ(parts[IG_HULL_FUSELAGE], 7u);
    UT_EQ(parts[IG_HULL_BOOM], 5u);
    UT_EQ(parts[IG_HULL_FIN], 1u);
    UT_EQ(parts[IG_HULL_SKID_LEFT], 1u);
    UT_EQ(parts[IG_HULL_SKID_RIGHT], 1u);
    UT_EQ(parts[IG_HULL_TAIL_ROTOR], 2u);
    /* the rotor's first diameter lies along the body x axis at the hub height, tip to tip */
    UT_NEAR(ig.hull[0].a[0], -HELI_R_MR, 1e-6);
    UT_NEAR(ig.hull[0].b[0], HELI_R_MR, 1e-6);
    UT_NEAR(ig.hull[0].a[2], HELI_HUB_Z, 1e-6);
    /* the rim chords end on the disc edge */
    for (k = 4; k < 16; k++) {
        UT_NEAR(hypot(ig.hull[k].a[0], ig.hull[k].a[1]), HELI_R_MR, 1e-5);
        UT_NEAR(hypot(ig.hull[k].b[0], ig.hull[k].b[1]), HELI_R_MR, 1e-5);
        UT_NEAR(ig.hull[k].b[0], ig.hull[(k == 15u) ? 4u : k + 1u].a[0], 1e-5); /* a closed ring */
    }
    /* the fuselage axis runs from the nose to behind the cabin, its side lines 1 m off it */
    k = hull_segment(&ig, IG_HULL_FUSELAGE);
    UT_NEAR(ig.hull[k].a[0], HELI_NOSE_X, 1e-6);
    UT_NEAR(ig.hull[k].b[0], HELI_SKID_X_AFT - OBS_CABIN_R_M, 1e-6);
    UT_NEAR(hypot(ig.hull[k + 1u].a[1], ig.hull[k + 1u].a[2] - OBS_CABIN_Z_M), OBS_CABIN_R_M, 1e-6);
    UT_NEAR(ig.hull[hull_segment(&ig, IG_HULL_SKID_LEFT)].a[1], -HELI_SKID_Y, 1e-6);
    UT_NEAR(ig.hull[hull_segment(&ig, IG_HULL_SKID_RIGHT)].a[2], HELI_SKID_Z, 1e-6);

    /* in the frames: one definition a frame in turn; the ownship asks for collision detection */
    memset(seen, 0, sizeof(seen));
    for (i = 0; i < ig.hull_n; i++) {
        defs = 0;
        n = ig_host_build_frame(&ig, &W, (double)i / 60.0, buf, sizeof(buf));
        UT_ASSERT(!ig.frame_overflow && n <= IG_MSG_MAX_BYTES);
        UT_EQ(cigi_reader_begin(&r, buf, n), CIGI_OK);
        while (cigi_reader_next(&r, &p) == CIGI_OK) {
            if (p.id == CIGI_ID_ENTITY_CTRL) UT_ASSERT(p.u.entity.collision);
            if (p.id == CIGI_ID_COLL_SEG_DEF) {
                const cigi_coll_seg_def_t *d = &p.u.coll_def;
                defs++;
                UT_EQ(d->entity_id, IG_OWNSHIP_ID);
                UT_ASSERT(d->enable && d->segment_id < ig.hull_n);
                if (d->segment_id < ig.hull_n) {
                    seen[d->segment_id]++;
                    UT_EQ(d->material_mask, ig.hull[d->segment_id].mask);
                    UT_NEAR(d->x1, ig.hull[d->segment_id].a[0], 0.0);
                    UT_NEAR(d->y1, ig.hull[d->segment_id].a[1], 0.0);
                    UT_NEAR(d->z1, ig.hull[d->segment_id].a[2], 0.0);
                    UT_NEAR(d->x2, ig.hull[d->segment_id].b[0], 0.0);
                    UT_NEAR(d->y2, ig.hull[d->segment_id].b[1], 0.0);
                    UT_NEAR(d->z2, ig.hull[d->segment_id].b[2], 0.0);
                }
            }
        }
        UT_EQ(defs, 1u);
    }
    for (k = 0; k < ig.hull_n; k++) UT_EQ(seen[k], 1u);
    /* an IG answers: every definition again in the next frames, as they have room */
    n = ig_state_message(in, sizeof(in), 4, IG_EVT_SOLID, 0u, false, 0.0);
    ig_host_receive(&ig, &W, in, n, 2.0);
    memset(seen, 0, sizeof(seen));
    defs = 0;
    for (frames = 0; frames < 8u && defs < ig.hull_n; frames++) {
        n = ig_host_build_frame(&ig, &W, 2.0 + (double)frames / 60.0, buf, sizeof(buf));
        UT_ASSERT(!ig.frame_overflow && n <= IG_MSG_MAX_BYTES);
        UT_EQ(cigi_reader_begin(&r, buf, n), CIGI_OK);
        while (cigi_reader_next(&r, &p) == CIGI_OK) {
            if (p.id == CIGI_ID_COLL_SEG_DEF && p.u.coll_def.segment_id < ig.hull_n) {
                seen[p.u.coll_def.segment_id]++;
                defs++;
            }
        }
    }
    UT_ASSERT(frames <= 4u); /* 33 definitions of 40 bytes in the room of three or four frames */
    for (k = 0; k < ig.hull_n; k++) UT_ASSERT(seen[k] >= 1u);
    printf("    %u hull segments, all sent to a new IG within %u frames\n", (unsigned)ig.hull_n, (unsigned)frames);
    /* "ig collide off": no collision detection asked of the IG */
    UT_ASSERT(ig_host_command(&ig, &W, "ig collide off"));
    n = ig_host_build_frame(&ig, &W, 3.0, buf, sizeof(buf));
    UT_EQ(cigi_reader_begin(&r, buf, n), CIGI_OK);
    while (cigi_reader_next(&r, &p) == CIGI_OK) {
        if (p.id == CIGI_ID_ENTITY_CTRL) UT_ASSERT(!p.u.entity.collision);
    }
    UT_ASSERT(ig_host_command(&ig, &W, "ig collide on"));
    UT_ASSERT(!ig_host_command(&ig, &W, "ig collide maybe"));
}

/** Bring a link up against an IG that reports contacts and checks start spots, in flight. */
static void solid_link(ig_host_t *ig, uint8_t *in, size_t cap, double t)
{
    size_t n;
    set_state();
    W.ms = 100000u;      /* long after the start: an IG that comes now finds the aircraft in flight */
    W.start_ms = 0u;
    W.heli.wow = false;
    ig_host_init(ig);
    ig->enabled = true;
    n = ig_state_message(in, cap, 4, IG_EVT_SOLID | IG_EVT_MENU_AVAIL, 0u, false, 0.0);
    ig_host_receive(ig, &W, in, n, t);
    ig_host_service(ig, &W);
}

/** A contact of the hull with a building ends the flight as an obstacle hit does, once the hull
    has been clear since the start; the rotor on the terrain when it lasts; nothing while not armed,
    paused, switched off or for a segment that is not tested against that surface. */
static void t_solid_contact(void)
{
    static ig_host_t ig;
    uint8_t in[128];
    char json[IG_STATUS_JSON_MAX];
    size_t n;
    uint8_t rotor, skid;
    const uint32_t fl = IG_EVT_SOLID | IG_EVT_MENU_AVAIL;

    solid_link(&ig, in, sizeof(in), 10.0);
    rotor = hull_segment(&ig, IG_HULL_MAIN_ROTOR);
    skid = hull_segment(&ig, IG_HULL_SKID_LEFT);
    UT_ASSERT(ig.ig_solid && !ig.coll_armed && !ig.spot_pending); /* in flight: no start check */
    /* a contact before the hull has been clear for IG_COLL_ARM_S: told once, no crash */
    n = ig_contact_message(in, sizeof(in), fl, rotor, IG_MAT_BUILDING);
    ig_host_receive(&ig, &W, in, n, 10.5);
    ig_host_service(&ig, &W);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(strstr(last_event(), "touches a building at the start") != NULL);
    ig_host_receive(&ig, &W, in, n, 11.0); /* still touching: the time starts again */
    ig_host_service(&ig, &W);
    ig.now_s = 11.0 + IG_COLL_ARM_S - 0.1;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.coll_armed);
    ig.now_s = 11.0 + IG_COLL_ARM_S + 0.1;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.coll_armed);
    /* paused: no crash */
    ig.paused = true;
    ig_host_receive(&ig, &W, in, n, 14.0);
    UT_ASSERT(!W.heli.crashed);
    ig.paused = false;
    /* a skid on the terrain is the simulator's own ground contact: nothing */
    n = ig_contact_message(in, sizeof(in), fl, skid, IG_MAT_TERRAIN);
    ig_host_receive(&ig, &W, in, n, 14.1);
    UT_ASSERT(!W.heli.crashed);
    /* "ig collide off": nothing */
    UT_ASSERT(ig_host_command(&ig, &W, "ig collide off"));
    n = ig_contact_message(in, sizeof(in), fl, rotor, IG_MAT_BUILDING);
    ig_host_receive(&ig, &W, in, n, 14.2);
    UT_ASSERT(!W.heli.crashed);
    UT_ASSERT(ig_host_command(&ig, &W, "ig collide on"));
    /* armed, running: the main rotor on a building is a collision at once */
    ig_host_receive(&ig, &W, in, n, 14.3);
    UT_ASSERT(W.heli.crashed);
    UT_ASSERT(strcmp(W.heli.crash_reason, "Collision: main rotor with a building") == 0);
    UT_ASSERT(W.obs.collided && W.obs.hit_id == 0u);
    UT_ASSERT(strcmp(W.obs.hit, "main rotor hit a building") == 0);
    UT_ASSERT(strstr(last_event(), "COLLISION: main rotor hit a building") != NULL);
    ig_host_status_json(&ig, &W, 14.4, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"solid\":{\"ig\":true,\"collide\":true,\"armed\":true,\"segments\":33") != NULL);
    UT_ASSERT(strstr(json, "\"crashes\":1") != NULL);

    /* a skid against a building counts too; each part is named */
    solid_link(&ig, in, sizeof(in), 20.0);
    ig.now_s = 23.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.coll_armed);
    n = ig_contact_message(in, sizeof(in), fl, skid, IG_MAT_BUILDING);
    ig_host_receive(&ig, &W, in, n, 23.1);
    UT_ASSERT(W.heli.crashed && strcmp(W.heli.crash_reason, "Collision: left skid with a building") == 0);

    /* the rotor on the terrain: only when it lasts IG_COLL_TERRAIN_S without a gap */
    solid_link(&ig, in, sizeof(in), 30.0);
    ig.now_s = 33.0;
    ig_host_service(&ig, &W);
    n = ig_contact_message(in, sizeof(in), fl, rotor, IG_MAT_TERRAIN);
    ig_host_receive(&ig, &W, in, n, 33.00);
    ig_host_receive(&ig, &W, in, n, 33.10);
    UT_ASSERT(!W.heli.crashed);
    ig_host_receive(&ig, &W, in, n, 33.15 + IG_COLL_GAP_S); /* a gap: a new contact */
    ig_host_receive(&ig, &W, in, n, 33.30 + IG_COLL_GAP_S);
    UT_ASSERT(!W.heli.crashed);
    ig_host_receive(&ig, &W, in, n, 33.46 + IG_COLL_GAP_S);
    UT_ASSERT(W.heli.crashed && strcmp(W.heli.crash_reason, "Collision: main rotor with the terrain") == 0);

    /* a report the IG made before it had read a frame of this start is of the place before it */
    solid_link(&ig, in, sizeof(in), 40.0);
    ig.now_s = 43.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.coll_armed);
    n = ig_contact_message(in, sizeof(in), fl, rotor, IG_MAT_BUILDING); /* (the IG has read host frame 4) */
    ig.coll_frame0 = 4u; /* the start went out in host frame 4: not read yet when the report was made */
    ig_host_receive(&ig, &W, in, n, 43.1);
    UT_ASSERT(!W.heli.crashed);
    ig.coll_frame0 = 3u;
    ig_host_receive(&ig, &W, in, n, 43.2);
    UT_ASSERT(W.heli.crashed);

    /* a report that comes between a new start and the next service (the arming has not seen the
       start yet) is of the place before it: no second crash right after "Fly again" or a reset */
    world_reset(&W, HELI_RESET_HOVER);
    ig_host_receive(&ig, &W, in, n, 43.25);
    UT_ASSERT(!W.heli.crashed);

    /* a new start clears the collision and the count starts again */
    world_reset(&W, HELI_RESET_HOVER);
    UT_ASSERT(!W.heli.crashed && !W.obs.collided);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.coll_armed);

    /* an IG that does not report contacts (no flag): never armed; a report for an entity or an
       unknown segment: ignored */
    solid_link(&ig, in, sizeof(in), 40.0);
    n = ig_state_message(in, sizeof(in), 4, IG_EVT_MENU_AVAIL, 0u, false, 0.0);
    ig_host_receive(&ig, &W, in, n, 40.1);
    ig.now_s = 50.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.coll_armed);
    solid_link(&ig, in, sizeof(in), 60.0);
    ig.now_s = 63.0;
    ig_host_service(&ig, &W);
    n = ig_contact_message(in, sizeof(in), fl, 200u, IG_MAT_BUILDING);
    ig_host_receive(&ig, &W, in, n, 63.1);
    UT_ASSERT(!W.heli.crashed);
}

/** The last line of defence: terrain answers that put the skids IG_BELOW_TOL_M under the drawn
    terrain, in the air, IG_BELOW_COUNT times in a row, end the flight; not on the ground, not once. */
static void t_below_terrain(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    const uint32_t fl = IG_EVT_SOLID | IG_EVT_MENU_AVAIL;
    size_t n;
    uint32_t i;
    double t = 10.0;
    double skids_msl;
    solid_link(&ig, in, sizeof(in), t);
    W.geo_lat = ig.origin.lat; /* the IG's origin is the geo origin: its ground is used */
    W.geo_lon = ig.origin.lon;
    W.geo_elev = ig.origin.elev;
    W.heli.vel_ned[0] = W.heli.vel_ned[1] = W.heli.vel_ned[2] = 0.0;
    skids_msl = ig.origin.elev + 75.0 - HELI_SKID_Z;
    ig.now_s = 13.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.coll_armed);
    /* the drawn terrain 2 m above the skids: within the tolerance, however often */
    for (i = 0; i < 12u; i++) {
        n = ig_host_build_frame(&ig, &W, t, buf, sizeof(buf));
        n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, fl, 0u, true, skids_msl + 2.0);
        ig_host_receive(&ig, &W, in, n, 13.0 + 0.01 * i);
    }
    UT_ASSERT(!W.heli.crashed && ig.below == 0u);
    /* 4 m above the skids: one answer too few, then a good one, is no crash */
    for (i = 0; i < 2u * IG_BELOW_COUNT; i++) {
        bool hot;
        n = ig_host_build_frame(&ig, &W, t, buf, sizeof(buf));
        hot = ((ig.host_frame - 1u) % IG_HOT_EVERY) == IG_HOT_PHASE;
        n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, fl, 0u, hot, skids_msl + 4.0);
        ig_host_receive(&ig, &W, in, n, 14.0 + 0.01 * i);
        if (ig.below == IG_BELOW_COUNT - 1u) break;
    }
    UT_EQ(ig.below, IG_BELOW_COUNT - 1u);
    UT_ASSERT(!W.heli.crashed);
    do {
        n = ig_host_build_frame(&ig, &W, t, buf, sizeof(buf));
    } while (((ig.host_frame - 1u) % IG_HOT_EVERY) != IG_HOT_PHASE);
    n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, fl, 0u, true, skids_msl - 10.0);
    ig_host_receive(&ig, &W, in, n, 14.5);
    UT_EQ(ig.below, 0u);
    /* IG_BELOW_COUNT in a row: the flight ends */
    for (i = 0; i < 4u * IG_BELOW_COUNT && !W.heli.crashed; i++) {
        bool hot;
        n = ig_host_build_frame(&ig, &W, t, buf, sizeof(buf));
        hot = ((ig.host_frame - 1u) % IG_HOT_EVERY) == IG_HOT_PHASE;
        n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, fl, 0u, hot, skids_msl + 4.0);
        ig_host_receive(&ig, &W, in, n, 15.0 + 0.01 * i);
    }
    UT_ASSERT(W.heli.crashed);
    UT_ASSERT(strcmp(W.heli.crash_reason, "Ground impact: under the terrain of the picture") == 0);
    UT_ASSERT(!W.obs.collided); /* a crash, not a collision with an object */

    /* on the ground the skids may be under a new terrain answer (the correction slews): no crash */
    solid_link(&ig, in, sizeof(in), 20.0);
    W.geo_lat = ig.origin.lat;
    W.geo_lon = ig.origin.lon;
    W.geo_elev = ig.origin.elev;
    W.heli.wow = true;
    ig.now_s = 23.0;
    ig_host_service(&ig, &W);
    for (i = 0; i < 6u * IG_BELOW_COUNT; i++) {
        n = ig_host_build_frame(&ig, &W, t, buf, sizeof(buf));
        n = ig_state_message(in, sizeof(in), ig.host_frame - 1u, fl, 0u, true, skids_msl + 4.0);
        ig_host_receive(&ig, &W, in, n, 23.0 + 0.01 * i);
    }
    UT_ASSERT(!W.heli.crashed);
}

/** The terrain request leads the aircraft by its velocity times the round trip and half the
    request period; nothing while paused. */
static void t_hot_lead(void)
{
    static ig_host_t ig;
    uint8_t buf[IG_MSG_MAX_BYTES];
    frame_t f;
    size_t n;
    double lat, lon, lead;
    set_state(); /* 20 m/s north, 5 m/s west */
    W.heli.wow = false;
    ig_host_init(&ig);
    n = ig_host_build_frame(&ig, &W, 1.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_EQ(f.n_hot, 1); /* frame 0: a terrain request, 30 Hz */
    lead = 0.5 * (double)IG_HOT_EVERY / IG_FRAME_HZ; /* no round trip measured yet */
    ig_geo_to_geo(&ig.origin, 1200.0 + 20.0 * lead, -800.0 - 5.0 * lead, &lat, &lon);
    UT_NEAR(f.hot[0].lat, lat, 1e-12);
    UT_NEAR(f.hot[0].lon, lon, 1e-12);
    UT_NEAR(ig.ask[0].n, 1200.0 + 20.0 * lead, 1e-9);
    UT_NEAR(ig.ask[0].skids, 75.0 - 1.5 * lead - HELI_SKID_Z, 1e-9); /* sinking 1.5 m/s */
    UT_ASSERT(ig.ask[0].air);
    n = ig_host_build_frame(&ig, &W, 1.0 + 1.0 / 60.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    UT_EQ(f.n_hot, 0);
    /* a measured round trip of 50 ms adds to the lead; a long one is limited */
    ig.latency_valid = true;
    ig.latency_s = 0.05;
    n = ig_host_build_frame(&ig, &W, 1.0 + 2.0 / 60.0, buf, sizeof(buf));
    decode_frame(buf, n, &f);
    lead += 0.05;
    UT_NEAR(ig.ask[2].n, 1200.0 + 20.0 * lead, 1e-9);
    ig.latency_s = 3.0;
    (void)ig_host_build_frame(&ig, &W, 1.0 + 3.0 / 60.0, buf, sizeof(buf));
    (void)ig_host_build_frame(&ig, &W, 1.0 + 4.0 / 60.0, buf, sizeof(buf));
    UT_NEAR(ig.ask[4].n, 1200.0 + 20.0 * IG_HOT_LEAD_MAX_S, 1e-9);
    /* paused: the point is the aircraft's */
    ig.paused = true;
    (void)ig_host_build_frame(&ig, &W, 1.0 + 5.0 / 60.0, buf, sizeof(buf));
    (void)ig_host_build_frame(&ig, &W, 1.0 + 6.0 / 60.0, buf, sizeof(buf));
    UT_NEAR(ig.ask[6].n, 1200.0, 1e-9);
    UT_NEAR(ig.ask[6].skids, 75.0 - HELI_SKID_Z, 1e-9);
}

/** The Simulation state component of a frame at the 10 Hz component phase. */
static const cigi_component_ctrl_t *state_comp(ig_host_t *ig, frame_t *f, double t)
{
    static uint8_t buf[IG_MSG_MAX_BYTES];
    uint32_t i;
    for (i = 0; i < IG_COMPONENT_EVERY; i++) {
        size_t n = ig_host_build_frame(ig, &W, t, buf, sizeof(buf));
        const cigi_component_ctrl_t *c;
        decode_frame(buf, n, f);
        c = find_comp(f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_STATE);
        if (c != NULL) return c;
    }
    return NULL;
}

/** The start check: after a start the simulation pauses until the IG has checked the spot; a spot
    in a building is moved to the clear one the IG names; no answer, no IG or "ig spot off": the
    simulation goes on. */
static void t_start_check(void)
{
    static ig_host_t ig;
    static frame_t f;
    uint8_t in[128];
    char cmd[IG_CMD_MAX];
    const cigi_component_ctrl_t *c;
    const uint32_t fl = IG_EVT_SOLID | IG_EVT_MENU_AVAIL;
    size_t n;
    double n0, e0, gam;

    /* an IG comes while the aircraft stands on the ground: checked, the simulation paused */
    world_init(&W, "");
    ig_host_init(&ig);
    ig.enabled = true;
    W.ms = 60000u; /* a minute after the start */
    n = ig_state_message(in, sizeof(in), 4, fl, 0u, false, 0.0);
    ig_host_receive(&ig, &W, in, n, 5.0);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending);
    UT_EQ(ig.spot_serial, 1u);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    c = state_comp(&ig, &f, 5.1);
    UT_ASSERT(c != NULL);
    if (c != NULL) {
        UT_EQ(c->data[1], 1u);                                            /* the check's serial */
        UT_EQ(c->data[2], IG_STATE_FLAG_CHECK | IG_STATE_FLAG_SIM_GROUND | (W.heli.wow ? IG_STATE_FLAG_GROUND : 0u));
        UT_NEAR(cigi_float_from_word(c->data[3]), ig.origin.elev, 1e-6);   /* the simulator's ground, m MSL */
    }
    /* "checking" and an answer to another check change nothing */
    n = ig_spot_message(in, sizeof(in), fl, 1u, IG_SPOT_CHECKING, IG_SPOT_WHY_NONE, 0.0f, 0.0f);
    ig_host_receive(&ig, &W, in, n, 5.2);
    n = ig_spot_message(in, sizeof(in), fl, 7u, IG_SPOT_CLEAR, IG_SPOT_WHY_NONE, 0.0f, 0.0f);
    ig_host_receive(&ig, &W, in, n, 5.3);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending && !ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* resumed by hand during the check (the picture is covered): paused again, once */
    ig.paused = false;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* clear: resumed */
    n = ig_spot_message(in, sizeof(in), fl, 1u, IG_SPOT_CLEAR, IG_SPOT_WHY_NONE, 0.0f, 0.0f);
    ig_host_receive(&ig, &W, in, n, 5.4);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending);
    UT_ASSERT(strstr(last_event(), "start spot clear") != NULL);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    ig.paused = false;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending && !ig_host_pop_command(&ig, cmd, sizeof(cmd))); /* once per start */
    /* the checked spot is clear, but a building that loads in on the aircraft there is no crash:
       the hull must be clear for IG_COLL_ARM_S again before a contact counts */
    UT_ASSERT(ig.coll_checked && !ig.coll_armed);
    n = ig_contact_message(in, sizeof(in), fl, hull_segment(&ig, IG_HULL_MAIN_ROTOR), IG_MAT_BUILDING);
    ig_host_receive(&ig, &W, in, n, 5.5);
    UT_ASSERT(!W.heli.crashed && !ig.coll_checked);
    W.heli.pos[0] += IG_COLL_ARM_MOVE_M + 0.5;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.coll_armed);

    /* a start: checked again; in a building: the same start 30 m north-east, then clear */
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 47.4638 -122.308 132"));
    {
        heli_start_t s;
        memset(&s, 0, sizeof(s));
        s.n = 5000.0;
        s.e = -3000.0;
        s.hdg_deg = 120.0;
        s.rotor = true;
        (void)world_start(&W, &s);
    }
    ig.now_s = 6.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending);
    UT_EQ(ig.spot_serial, 2u);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    n0 = W.heli.pos[0];
    e0 = W.heli.pos[1];
    n = ig_spot_message(in, sizeof(in), fl, 2u, IG_SPOT_MOVE, IG_SPOT_WHY_INSIDE, 21.0f, 21.5f);
    ig_host_receive(&ig, &W, in, n, 6.5);
    gam = ig_geo_grid_convergence(&ig.origin, n0, e0) * IG_RAD_PER_DEG; /* true north to the simulator's */
    UT_NEAR(W.heli.pos[0], n0 + 21.0 * cos(gam) + 21.5 * sin(gam), 1e-6);
    UT_NEAR(W.heli.pos[1], e0 - 21.0 * sin(gam) + 21.5 * cos(gam), 1e-6);
    UT_NEAR(W.heli.psi * IG_DEG_PER_RAD, 120.0, 1e-6);         /* the same heading */
    UT_NEAR(W.heli.omega, IG_OMEGA_NOMINAL_RAD_S, 1.0);        /* and the rotor still turning */
    UT_ASSERT(recent_event("Start spot in or under a building: aircraft moved 30 m"));
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending && ig.spot_moved);
    UT_EQ(ig.spot_serial, 3u); /* the new place is checked too */
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd))); /* still paused: no second pause */
    c = state_comp(&ig, &f, 6.6);
    if (c != NULL) {
        UT_EQ(c->data[1], 3u);
        UT_ASSERT((c->data[2] & IG_STATE_FLAG_MOVED) != 0u && (c->data[2] & IG_STATE_FLAG_CHECK) != 0u);
        UT_NEAR(cigi_float_from_word(c->data[4]), hypot(21.0, 21.5), 1e-3);
    }
    n = ig_spot_message(in, sizeof(in), fl, 3u, IG_SPOT_CLEAR, IG_SPOT_WHY_NONE, 0.0f, 0.0f);
    ig_host_receive(&ig, &W, in, n, 6.8);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    ig.paused = false;
    /* checked clear: a contact counts as soon as the aircraft is IG_COLL_ARM_MOVE_M from the spot
       (an air start at speed has no IG_COLL_ARM_S of flight through walls) */
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.coll_checked && !ig.coll_armed);
    W.heli.pos[1] += IG_COLL_ARM_MOVE_M - 0.5;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.coll_armed);
    W.heli.pos[1] += 1.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.coll_armed);
    n = ig_contact_message(in, sizeof(in), fl, hull_segment(&ig, IG_HULL_FUSELAGE), IG_MAT_BUILDING);
    ig_host_receive(&ig, &W, in, n, 6.9);
    UT_ASSERT(W.heli.crashed && strcmp(W.heli.crash_reason, "Collision: fuselage with a building") == 0);

    /* at most IG_SPOT_MOVES_MAX moves, then the start stays where it is, with a warning */
    world_reset(&W, HELI_RESET_GROUND);
    ig.now_s = 7.0;
    ig_host_service(&ig, &W);
    {
        uint32_t k;
        for (k = 0; k < IG_SPOT_MOVES_MAX + 1u; k++) {
            n = ig_spot_message(in, sizeof(in), fl, ig.spot_serial, IG_SPOT_MOVE, IG_SPOT_WHY_NEAR, 40.0f, 0.0f);
            ig_host_receive(&ig, &W, in, n, 7.1 + 0.1 * k);
            ig_host_service(&ig, &W);
        }
    }
    UT_EQ(ig.spot_moves, IG_SPOT_MOVES_MAX);
    UT_ASSERT(!ig.spot_pending);
    UT_ASSERT(strstr(last_event(), "found no clear spot") != NULL);
    while (ig_host_pop_command(&ig, cmd, sizeof(cmd))) {
    }

    /* no answer: given up after IG_SPOT_WAIT_S, the simulation goes on */
    ig.paused = false;
    world_reset(&W, HELI_RESET_GROUND);
    ig.now_s = 100.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    ig.now_s = 100.0 + IG_SPOT_WAIT_S - 1.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending);
    ig.now_s = 100.0 + IG_SPOT_WAIT_S + 1.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending);
    UT_ASSERT(strstr(last_event(), "was not checked") != NULL);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim resume") == 0);
    ig.paused = false;

    /* paused by the user before the start: checked, but not resumed */
    ig.paused = true;
    world_reset(&W, HELI_RESET_GROUND);
    ig.now_s = 200.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending && !ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    n = ig_spot_message(in, sizeof(in), fl, ig.spot_serial, IG_SPOT_CLEAR, IG_SPOT_WHY_NONE, 0.0f, 0.0f);
    ig_host_receive(&ig, &W, in, n, 200.5);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending && !ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    ig.paused = false;

    /* "ig spot off", an IG that does not check, and an aircraft in flight when the IG comes: no check */
    UT_ASSERT(ig_host_command(&ig, &W, "ig spot off"));
    world_reset(&W, HELI_RESET_GROUND);
    ig.now_s = 300.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending && !ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    UT_ASSERT(ig_host_command(&ig, &W, "ig spot on"));
    n = ig_state_message(in, sizeof(in), 4, IG_EVT_MENU_AVAIL, 0u, false, 0.0);
    ig_host_receive(&ig, &W, in, n, 301.0);
    world_reset(&W, HELI_RESET_GROUND);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending);
    solid_link(&ig, in, sizeof(in), 400.0); /* in flight, long after the start */
    UT_ASSERT(!ig.spot_pending && !ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    /* but a start in the air is checked while it is new */
    world_reset(&W, HELI_RESET_HOVER);
    ig.now_s = 401.0;
    ig_host_service(&ig, &W);
    UT_ASSERT(ig.spot_pending);
    /* the link is lost during a check: the simulation goes on */
    ig.connected = false;
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig.spot_pending);
}

/** The crash reason goes to the IG for its crash screen, and the screen's choices come back as
    requests: fly again from here, from the start location, change location. */
static void t_crash_screen(void)
{
    static ig_host_t ig;
    static frame_t f;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    char cmd[IG_CMD_MAX], text[3 * 24 + 1];
    const cigi_component_ctrl_t *c;
    const uint32_t fl = IG_EVT_SOLID | IG_EVT_MENU_AVAIL;
    uint32_t i, k, parts = 0;
    size_t n;

    world_init(&W, "");
    ig_host_init(&ig);
    ig.enabled = true;
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 47.4638 -122.308 37.5"));
    ig.spot_serial = 5u;
    ig.spot_pending = true;
    ig.spot_need = false;
    W.heli.wow = true;
    /* not crashed: no crash text in any frame */
    for (i = 0; i < 12u; i++) {
        n = ig_host_build_frame(&ig, &W, (double)i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        UT_ASSERT(find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_CRASH_TEXT) == NULL);
    }
    /* a collision: the reason in three components at 10 Hz, with the state crashed */
    sim_obstacles_scenery_hit(&W, "main rotor", "a building");
    UT_ASSERT(W.heli.crashed);
    memset(text, 0, sizeof(text));
    for (i = 0; i < 6u; i++) {
        n = ig_host_build_frame(&ig, &W, 1.0 + (double)i / 60.0, buf, sizeof(buf));
        UT_ASSERT(!ig.frame_overflow);
        decode_frame(buf, n, &f);
        for (k = 0; (int)k < f.n_comp && k < 16u; k++) {
            c = &f.comp[k];
            if (c->component_class == CIGI_CLASS_SYSTEM && c->component_id == IG_COMP_SYS_CRASH_TEXT) {
                uint32_t j;
                UT_EQ(f.igc.host_frame % IG_COMPONENT_EVERY, IG_SCENE_PHASE);
                UT_EQ(c->component_state, IG_CRASH_HIT);
                UT_ASSERT(c->instance_id < 3u);
                for (j = 0; j < 24u && c->instance_id < 3u; j++) {
                    text[c->instance_id * 24u + j] = (char)((c->data[j / 4u] >> (8u * (3u - j % 4u))) & 0xFFu);
                }
                if (c->instance_id == 0u) UT_ASSERT(same_component(c, g_comp_crash_text, sizeof(g_comp_crash_text)));
                parts++;
            }
        }
        c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_STATE);
        if (c != NULL) {
            /* crashed, speed 1, start check 5 wanted, on the ground, the simulator's ground 37.5 m MSL */
            UT_ASSERT(same_component(c, g_comp_sim_state, sizeof(g_comp_sim_state)));
        }
    }
    UT_EQ(parts, 3u);
    UT_ASSERT(strcmp(text, "Collision: main rotor with a building") == 0);
    /* another crash: State 2, the model's reason; a long reason is cut at 72 characters */
    world_reset(&W, HELI_RESET_GROUND);
    heli_crash(&W.heli, "Touchdown too fast (17 m/s)");
    memset(text, 0, sizeof(text));
    for (i = 0; i < 6u; i++) {
        n = ig_host_build_frame(&ig, &W, 2.0 + (double)i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        for (k = 0; (int)k < f.n_comp && k < 16u; k++) {
            c = &f.comp[k];
            if (c->component_class == CIGI_CLASS_SYSTEM && c->component_id == IG_COMP_SYS_CRASH_TEXT && c->instance_id < 3u) {
                uint32_t j;
                UT_EQ(c->component_state, IG_CRASH_OTHER);
                for (j = 0; j < 24u; j++) {
                    text[c->instance_id * 24u + j] = (char)((c->data[j / 4u] >> (8u * (3u - j % 4u))) & 0xFFu);
                }
            }
        }
    }
    UT_ASSERT(strcmp(text, "Touchdown too fast (17 m/s)") == 0);

    /* the crash screen's choices: requests of the IG become start commands */
    ig.spot_pending = false;
    W.heli.pos[0] = 812.34;
    W.heli.pos[1] = -45.67;
    W.heli.psi = 200.0 * IG_RAD_PER_DEG;
    n = ig_state_message(in, sizeof(in), 4, fl | IG_EVT_MENU_OPEN, req(1, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 3.0); /* the baseline */
    while (ig_host_pop_command(&ig, cmd, sizeof(cmd))) {
    }
    n = ig_state_message(in, sizeof(in), 4, fl | IG_EVT_MENU_OPEN, req(2, IG_REQ_FLY_HERE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 3.1);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    UT_ASSERT(strcmp(cmd, "start ground_run n=812.3 e=-45.7 hdg=200.0") == 0);
    UT_ASSERT(sim_command(&W, cmd)); /* a command the simulator takes: on the ground there, rotor turning */
    UT_ASSERT(!W.heli.crashed);
    UT_NEAR(W.heli.pos[0], 812.3, 1e-9);
    /* from the start location: the origin, with the heading of the last start there */
    {
        heli_start_t s;
        memset(&s, 0, sizeof(s));
        s.hdg_deg = 83.0;
        (void)world_start(&W, &s);
        ig_host_service(&ig, &W);
        s.n = 2000.0;
        s.hdg_deg = 10.0;
        (void)world_start(&W, &s); /* a start elsewhere does not change it */
        ig_host_service(&ig, &W);
    }
    UT_NEAR(ig.home_hdg, 83.0, 1e-6);
    UT_ASSERT(ig.home_valid);
    while (ig_host_pop_command(&ig, cmd, sizeof(cmd))) {
    }
    n = ig_state_message(in, sizeof(in), 4, fl | IG_EVT_MENU_OPEN, req(3, IG_REQ_FLY_START), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 3.2);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    UT_ASSERT(strcmp(cmd, "start ground_run hdg=83.0") == 0);
    UT_ASSERT(sim_command(&W, cmd));
    UT_NEAR(hypot(W.heli.pos[0], W.heli.pos[1]), 0.0, 1e-9);
    n = ig_state_message(in, sizeof(in), 4, fl | IG_EVT_MENU_OPEN, req(4, IG_REQ_OPEN_LAUNCHER), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 3.3);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "ui open launcher") == 0);
    /* another origin, no start at it yet (an airport's reference point: the start is on its spot):
       no heading is given, the simulator's start takes the spot's */
    UT_ASSERT(sim_command(&W, "geo origin 33.9425010 -118.4079970 38.1 KLAX"));
    ig.enabled = false;
    ig_host_poll(&ig, &W, 3.4, false, 1.0); /* (no link: only the geo origin is followed) */
    UT_ASSERT(!ig.home_valid);
    ig.enabled = true;
    n = ig_state_message(in, sizeof(in), 4, fl | IG_EVT_MENU_OPEN, req(5, IG_REQ_FLY_START), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 3.5);
    while (ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strncmp(cmd, "start", 5) != 0) {
    }
    UT_ASSERT(strcmp(cmd, "start ground_run") == 0);
}

/** The next command the IG's requests gave ("" when none). */
static const char *next_cmd(ig_host_t *ig)
{
    static char cmd[IG_CMD_MAX];
    if (!ig_host_pop_command(ig, cmd, sizeof(cmd))) {
        cmd[0] = '\0';
    }
    return cmd;
}

/** Pilot aids: the engine switch positions and the engaged autopilot modes go to the IG; the menu's
    engine, autopilot, help and advice requests become the simulator's own commands. */
/** The entity of frame f with this ID, or NULL. */
static const cigi_entity_ctrl_t *find_entity(const frame_t *f, uint32_t id)
{
    int i;
    for (i = 0; i < f->n_other; i++) {
        if (f->other[i].entity_id == id) return &f->other[i];
    }
    return NULL;
}

/** The obstacle shape component of an obstacle entity in frame f, or NULL. */
static const cigi_component_ctrl_t *find_shape(const frame_t *f, uint32_t entity)
{
    int i;
    for (i = 0; i < f->n_comp && i < 64; i++) {
        if (f->comp[i].component_class == CIGI_CLASS_ENTITY && f->comp[i].component_id == IG_COMP_OBST_SHAPE &&
            f->comp[i].instance_id == entity) {
            return &f->comp[i];
        }
    }
    return NULL;
}

/** What the IG has of the obstacles after some frames: entity and shape per slot (id 0: none). */
typedef struct {
    cigi_entity_ctrl_t ent[IG_OBST_SLOTS];
    cigi_component_ctrl_t shape[IG_OBST_SLOTS];
    cigi_component_ctrl_t set;
    uint32_t frames_to_all;   /* frames until every used slot had been sent since the start */
} ig_obst_view_t;

static void run_frames(ig_host_t *ig, frame_t *f, double *t, uint32_t frames, ig_obst_view_t *v)
{
    uint8_t buf[IG_MSG_MAX_BYTES];
    uint32_t i, k;
    for (i = 0; i < frames; i++) {
        size_t n = ig_host_build_frame(ig, &W, *t, buf, sizeof(buf));
        *t += 1.0 / 60.0;
        UT_ASSERT(!ig->frame_overflow);
        UT_ASSERT(n <= IG_MSG_MAX_BYTES);
        decode_frame(buf, n, f);
        for (k = 0; k < IG_OBST_SLOTS; k++) {
            uint32_t id = (k < (uint32_t)HAL_OBST_MAX) ? IG_OBST_ENTITY_BASE + k : IG_DEST_ENTITY_ID;
            const cigi_entity_ctrl_t *e = find_entity(f, id);
            const cigi_component_ctrl_t *c = find_shape(f, id);
            if (e != NULL) v->ent[k] = *e;
            if (c != NULL) v->shape[k] = *c;
        }
        if (find_comp(f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_OBST) != NULL) v->set = *find_comp(f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_OBST);
    }
}

/** Obstacles and the destination marker to the IG (docs/icd/cigi-ig.md, "Obstacles"); a wire goes
    as the others, with shape 4. */
static void t_obstacles(void)
{
    static ig_host_t ig;
    static frame_t f;
    static ig_obst_view_t v;
    double t = 0.0, lat, lon;
    uint32_t k;
    const sim_obst_t *o;

    world_init(&W, "");
    ig_host_init(&ig);
    ig.enabled = true;
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 47.4638 -122.308 37.5"));
    UT_ASSERT(sim_command(&W, "obs clear"));
    UT_ASSERT(sim_command(&W, "obs add block n=100 e=50 len=20 wid=10 hdg=30 height=25"));
    UT_ASSERT(sim_command(&W, "obs add cyl n=-200 e=0 r=8 height=40 base=12"));
    UT_EQ(W.obs.n, 2u);
    memset(&v, 0, sizeof(v));
    /* a new set: every slot at once, as the frames have room (within 6 frames, one of them with the
       set component), never an overflow */
    run_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    o = &W.obs.o[0];
    UT_EQ(v.ent[0].entity_id, IG_OBST_ENTITY_BASE);
    UT_EQ(v.ent[0].state, CIGI_ENTITY_ACTIVE);
    UT_EQ(v.ent[0].entity_type, IG_OBST_TYPE_BASE + (uint32_t)OBS_SHAPE_BLOCK);
    UT_ASSERT(!v.ent[0].collision);
    ig_geo_to_geo(&ig.origin, o->n, o->e, &lat, &lon);
    UT_NEAR(v.ent[0].lat, lat, 1e-9);
    UT_NEAR(v.ent[0].lon, lon, 1e-9);
    UT_NEAR(v.ent[0].alt, ig.origin.elev + o->bottom, 1e-6);
    UT_NEAR(v.ent[0].yaw, 30.0 + ig_geo_grid_convergence(&ig.origin, o->n, o->e), 1e-3);
    /* its shape: the golden bytes (a block 20 x 10 m, 25 m high, on the ground, obstacle 1) */
    UT_EQ(o->id, 1u);
    UT_ASSERT(same_component(&v.shape[0], g_comp_obst_shape, sizeof(g_comp_obst_shape)));
    /* the cylinder, raised 12 m: not on the ground */
    UT_EQ(v.ent[1].entity_type, IG_OBST_TYPE_BASE + (uint32_t)OBS_SHAPE_CYL);
    UT_EQ(v.shape[1].component_state, (uint32_t)OBS_SHAPE_CYL);
    UT_EQ(v.shape[1].data[IG_WORD_D] & IG_OBST_FLAG_GROUNDED, 0u);
    UT_NEAR(cigi_float_from_word(v.shape[1].data[IG_WORD_A]), 8.0, 1e-6);
    UT_NEAR(cigi_float_from_word(v.shape[1].data[IG_WORD_C]), 40.0, 1e-4);
    for (k = 2; k < IG_OBST_SLOTS; k++) {
        UT_EQ(v.ent[k].entity_id, 0u); /* never used: never sent */
    }
    /* the set component: 10 Hz in the scene phase, revision and count */
    UT_EQ(v.set.component_state, 1u);
    UT_EQ(v.set.data[IG_WORD_A], W.obs.rev);
    UT_EQ(v.set.data[IG_WORD_B], 2u);
    UT_EQ(v.set.data[IG_WORD_E], 0u);
    /* moved: sent again at once */
    UT_ASSERT(sim_command(&W, "obs move 1 dn=30"));
    memset(&v, 0, sizeof(v));
    run_frames(&ig, &f, &t, 3u, &v);
    ig_geo_to_geo(&ig.origin, W.obs.o[0].n, W.obs.o[0].e, &lat, &lon);
    UT_NEAR(v.ent[0].lat, lat, 1e-9);
    /* deleted: the set shrinks, the slot no longer used is destroyed IG_OBST_GONE_SENDS times */
    UT_ASSERT(sim_command(&W, "obs del 1"));
    UT_EQ(W.obs.n, 1u);
    memset(&v, 0, sizeof(v));
    run_frames(&ig, &f, &t, 3u, &v);
    UT_EQ(v.ent[0].entity_type, IG_OBST_TYPE_BASE + (uint32_t)OBS_SHAPE_CYL);
    UT_EQ(v.ent[1].state, CIGI_ENTITY_DESTROYED);
    UT_EQ(ig.obst_gone[1], IG_OBST_GONE_SENDS - 1u);
    for (k = 0; k < 3u * IG_OBST_SLOTS; k++) {
        run_frames(&ig, &f, &t, 1u, &v);
    }
    UT_EQ(ig.obst_gone[1], 0u);
    memset(&v, 0, sizeof(v));
    run_frames(&ig, &f, &t, 2u * IG_OBST_SLOTS, &v);
    UT_EQ(v.ent[1].entity_id, 0u); /* left alone */
    UT_EQ(v.ent[0].state, CIGI_ENTITY_ACTIVE); /* the steady pass repeats the rest */
    /* the destination: the last waypoint of the uploaded route, a landing, on the IG's terrain */
    W.mis.uploaded = true;
    W.mis.loc.n = 2u;
    W.mis.loc.wpt[1].n = 1500.0;
    W.mis.loc.wpt[1].e = -700.0;
    W.mis.loc.wpt[1].type = (uint8_t)HAL_WPT_LAND;
    memset(&v, 0, sizeof(v));
    run_frames(&ig, &f, &t, 6u, &v);
    k = HAL_OBST_MAX;
    UT_EQ(v.ent[k].entity_id, IG_DEST_ENTITY_ID);
    UT_EQ(v.ent[k].entity_type, IG_DEST_TYPE);
    UT_EQ(v.ent[k].clamp, CIGI_CLAMP_NON_CONFORMAL);
    ig_geo_to_geo(&ig.origin, 1500.0, -700.0, &lat, &lon);
    UT_NEAR(v.ent[k].lat, lat, 1e-9);
    UT_NEAR(v.ent[k].lon, lon, 1e-9);
    UT_EQ(v.set.data[IG_WORD_E], IG_SET_FLAG_DEST);
    W.mis.uploaded = false;
    memset(&v, 0, sizeof(v));
    run_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.ent[k].state, CIGI_ENTITY_DESTROYED);
    UT_EQ(v.set.data[IG_WORD_E], 0u);
    /* the proximity alert: the planner's obstacle index + 1 names an obstacle of the uploaded list */
    for (k = 0; k < HAL_LANES; k++) {
        W.lane[k].tlm_ok = true;
        W.lane[k].run = LP_RUNNING;
        W.lane[k].tlm.fcs.fms.prox = 1u;
    }
    W.obs.n_up = 1u;
    W.obs.up_id[0] = W.obs.o[0].id;
    run_frames(&ig, &f, &t, 6u, &v);
    UT_EQ(v.set.data[IG_WORD_C], (uint32_t)W.obs.o[0].id);
    /* a wire (shape 4), for the image generator to draw: its half span, its radius as the half
       width, its diameter as the height, not on the ground, hidden from the flight computers */
    UT_ASSERT(sim_command(&W, "obs add wire n1=300 e1=-100 n2=300 e2=100 height=40 hidden=1"));
    UT_EQ(W.obs.n, 2u);
    memset(&v, 0, sizeof(v));
    run_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    o = &W.obs.o[1];
    UT_EQ(o->shape, (uint8_t)OBS_SHAPE_WIRE);
    UT_EQ(v.ent[1].state, CIGI_ENTITY_ACTIVE);
    UT_EQ(v.ent[1].entity_type, IG_OBST_TYPE_BASE + (uint32_t)OBS_SHAPE_WIRE);
    UT_NEAR(v.ent[1].alt, ig.origin.elev + o->bottom, 1e-6);
    UT_NEAR(o->top - o->bottom, OBS_WIRE_DIA_M, 1e-9);
    UT_EQ(v.shape[1].component_state, (uint32_t)OBS_SHAPE_WIRE);
    UT_NEAR(cigi_float_from_word(v.shape[1].data[IG_WORD_A]), 100.0, 1e-4);
    UT_NEAR(cigi_float_from_word(v.shape[1].data[IG_WORD_B]), 0.5 * OBS_WIRE_DIA_M, 1e-6);
    UT_NEAR(cigi_float_from_word(v.shape[1].data[IG_WORD_C]), OBS_WIRE_DIA_M, 1e-6);
    UT_EQ(v.shape[1].data[IG_WORD_D], IG_OBST_FLAG_HIDDEN);
    UT_EQ(v.set.data[IG_WORD_B], 2u);
}

/** What the IG has of the route, the vision camera and the sensed boxes after some frames. */
typedef struct {
    cigi_component_ctrl_t hdr, cam, press, vis;
    cigi_component_ctrl_t pt[PLN_PATH_MAX];
    cigi_entity_ctrl_t box[HAL_VIS_OBST_MAX];
    cigi_component_ctrl_t shape[HAL_VIS_OBST_MAX];
    uint32_t n_pt;   /* route point components seen */
} ig_route_view_t;

static void route_frames(ig_host_t *ig, frame_t *f, double *t, uint32_t frames, ig_route_view_t *v)
{
    uint8_t buf[IG_MSG_MAX_BYTES];
    uint32_t i, k;
    int j;
    for (i = 0; i < frames; i++) {
        size_t n = ig_host_build_frame(ig, &W, *t, buf, sizeof(buf));
        *t += 1.0 / 60.0;
        UT_ASSERT(!ig->frame_overflow);
        decode_frame(buf, n, f);
        UT_ASSERT(f->n_comp <= 64);
        for (j = 0; j < f->n_comp && j < 64; j++) {
            const cigi_component_ctrl_t *c = &f->comp[j];
            if (c->component_class == CIGI_CLASS_SYSTEM && c->component_id == IG_COMP_SYS_ROUTE) v->hdr = *c;
            if (c->component_class == CIGI_CLASS_SYSTEM && c->component_id == IG_COMP_SYS_VISION) v->vis = *c;
            if (c->component_class == CIGI_CLASS_SYSTEM && c->component_id == IG_COMP_SYS_ROUTE_PT && c->instance_id < PLN_PATH_MAX) {
                v->pt[c->instance_id] = *c;
                v->n_pt++;
            }
            if (c->component_class == CIGI_CLASS_VIEW && c->instance_id == IG_VISCAM_VIEW_ID) {
                if (c->component_id == IG_COMP_VIEW_VISCAM) v->cam = *c;
                if (c->component_id == IG_COMP_VIEW_VISCAM_PRESS) v->press = *c;
            }
            if (c->component_class == CIGI_CLASS_ENTITY && c->component_id == IG_COMP_SENSED_BOX &&
                c->instance_id >= IG_SENSED_ENTITY_BASE && c->instance_id < IG_SENSED_ENTITY_BASE + HAL_VIS_OBST_MAX) {
                v->shape[c->instance_id - IG_SENSED_ENTITY_BASE] = *c;
            }
        }
        for (k = 0; k < HAL_VIS_OBST_MAX; k++) {
            const cigi_entity_ctrl_t *e = find_entity(f, IG_SENSED_ENTITY_BASE + k);
            if (e != NULL) v->box[k] = *e;
        }
    }
}

/** The FMS's path in every lane's telemetry (one page). */
static void set_path(uint32_t crc, uint8_t state, uint8_t leg, uint8_t flags, const fcs_plan_pt_t *pts, uint8_t n)
{
    uint32_t k, i;
    for (k = 0; k < HAL_LANES; k++) {
        fcs_fms_tlm_t *t = &W.lane[k].tlm.fcs.fms;
        W.lane[k].tlm_ok = true;
        W.lane[k].run = LP_RUNNING;
        t->route_id = 7u;
        t->phase = (uint8_t)FMS_CRUISE;
        t->path_crc = crc;
        t->path_state = state;
        t->path_n = n;
        t->path_leg = leg;
        t->flags = flags;
        t->page = 0u;
        memset(t->pg, 0, sizeof(t->pg));
        for (i = 0; i < n && i < PLN_TLM_PAGE; i++) t->pg[i] = pts[i];
    }
}

/** Point k of the route as the IG has it, against the FMS's point p (frame of the route's reference
    point, which is the simulator's origin here), its route serial and altitude. */
static void check_route_point(const ig_host_t *ig, const ig_route_view_t *v, uint32_t k, const fcs_plan_pt_t *p, uint32_t serial)
{
    double rlat = cigi_double_from_words(v->hdr.data[IG_WORD_A], v->hdr.data[IG_WORD_B]);
    double rlon = cigi_double_from_words(v->hdr.data[IG_WORD_C], v->hdr.data[IG_WORD_D]);
    double lat, lon;
    ig_geo_to_geo(&ig->origin, p->n, p->e, &lat, &lon);
    UT_EQ(v->pt[k].instance_id, k);
    UT_EQ(v->pt[k].component_state, 1u);
    UT_EQ(v->pt[k].data[IG_WORD_F], serial);
    UT_NEAR(rlat + cigi_float_from_word(v->pt[k].data[IG_WORD_A]), lat, 1e-7); /* 1 cm */
    UT_NEAR(rlon + cigi_float_from_word(v->pt[k].data[IG_WORD_B]), lon, 1e-7);
    UT_NEAR(cigi_float_from_word(v->pt[k].data[IG_WORD_C]), ig->origin.elev + 120.0 + p->alt - 100.0, 1e-3);
    UT_EQ(v->pt[k].data[IG_WORD_E], (uint32_t)p->type | ((uint32_t)p->flags << IG_RPT_FLAGS_SHIFT) | ((uint32_t)p->wpt << IG_RPT_WPT_SHIFT));
}

/** The FMS route, the vision camera and its sensed obstacles to the IG (docs/icd/cigi-ig.md, "Route"
    and "Vision camera"). */
static void t_route_camera(void)
{
    static ig_host_t ig;
    static frame_t f;
    static ig_route_view_t v;
    static const fcs_plan_pt_t path[4] = {
        { 0.0f, 0.0f, 0.0f, 0.0f, (uint8_t)HAL_WPT_FLYBY, (uint8_t)PLN_F_START, 0u, 0u },
        { 1000.0f, 0.0f, 150.0f, 30.0f, (uint8_t)HAL_WPT_FLYBY, 0u, 1u, 0u },
        { 1000.0f, 1000.0f, 150.0f, 30.0f, (uint8_t)HAL_WPT_FLYBY, 0u, 2u, 0u },
        { 2000.0f, 1000.0f, 0.0f, 10.0f, (uint8_t)HAL_WPT_LAND, (uint8_t)PLN_F_FINAL, 3u, 0u },
    };
    fcs_plan_pt_t round[5];
    fcs_fms_turn_t turn;
    hal_vis_report_t *r;
    uint8_t in[128];
    char json[IG_STATUS_JSON_MAX];
    double t = 0.0, n, e, lat, lon, ground;
    uint32_t k, serial;
    size_t len;

    world_init(&W, "");
    W.geo_elev = 100.0; /* the simulator's zero 100 m above sea level, the route's field 120 m */
    W.mis.up.ref.lat = world_geo_code(W.geo_lat);
    W.mis.up.ref.lon = world_geo_code(W.geo_lon);
    W.mis.up.ref_elev_cm = 12000;
    ig_host_init(&ig);
    ig.enabled = true;
    /* no route: the route component, State 0, and no point */
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.hdr.component_id, IG_COMP_SYS_ROUTE);
    UT_EQ(v.hdr.component_state, 0u);
    UT_EQ(v.n_pt, 0u);
    UT_EQ(v.cam.component_state, 0u); /* the cameras are off */
    UT_EQ(v.press.data[IG_WORD_A], 0u);
    /* the vision camera: the left camera's place, pitch, focal length and picture, powered */
    W.cam.on = true;
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_ASSERT(same_component(&v.cam, g_comp_viscam, sizeof(g_comp_viscam)));
    /* R3 and "ig camera": one press each */
    ig.viscam_pad = 1u;
    UT_ASSERT(ig_host_command(&ig, &W, "ig camera"));
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.press.data[IG_WORD_A], 2u);
    /* a path of 4 points, the aircraft turning at point 1 towards point 2: every point at once */
    set_path(0x1234u, (uint8_t)PATH_READY, 2u, (uint8_t)(FMS_F_ENGAGED | FMS_F_TURN), path, 4u);
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.hdr.component_state, 1u);
    UT_EQ(v.hdr.data[IG_WORD_F], 4u | (2u << IG_ROUTE_ACTIVE_SHIFT) | ((uint32_t)PATH_READY << IG_ROUTE_STATE_SHIFT) |
                                    ((IG_ROUTE_FLAG_ENGAGED | IG_ROUTE_FLAG_UNDERWAY | IG_ROUTE_FLAG_TURN) << IG_ROUTE_FLAGS_SHIFT));
    serial = v.hdr.data[IG_WORD_E];
    UT_NEAR(cigi_double_from_words(v.hdr.data[IG_WORD_A], v.hdr.data[IG_WORD_B]), ig.origin.lat, 1e-7);
    UT_NEAR(cigi_double_from_words(v.hdr.data[IG_WORD_C], v.hdr.data[IG_WORD_D]), ig.origin.lon, 1e-7);
    UT_ASSERT(v.n_pt >= 4u);
    for (k = 0; k < 4u; k++) check_route_point(&ig, &v, k, &path[k], serial);
    /* the fly-by turns: the FMS's plan at the leg's speed; none at the ends */
    UT_ASSERT(fcs_fms_turn_plan(1.0f, 0.0f, 0.0f, 1.0f, 30.0f, 1000.0f, 1000.0f, &turn));
    UT_ASSERT(turn.radius > 200.0f);
    UT_NEAR(cigi_float_from_word(v.pt[1].data[IG_WORD_D]), turn.radius, 1e-3);
    UT_NEAR(cigi_float_from_word(v.pt[2].data[IG_WORD_D]), turn.radius, 1e-3);
    UT_EQ(v.pt[0].data[IG_WORD_D], 0u);
    UT_EQ(v.pt[3].data[IG_WORD_D], 0u);
    /* nothing changed: one point a frame in turn */
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.n_pt, IG_COMPONENT_EVERY * IG_ROUTE_FILL_STEADY);
    UT_EQ(v.hdr.data[IG_WORD_E], serial);
    /* a replan round a sensed obstacle: the last path, flagged, while the new one is planned; then
       the new one under a new serial, every point at once */
    set_path(0x1234u, (uint8_t)PATH_PLANNING, 2u, (uint8_t)FMS_F_ENGAGED, path, 4u);
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.hdr.data[IG_WORD_E], serial);
    UT_ASSERT(((v.hdr.data[IG_WORD_F] >> IG_ROUTE_FLAGS_SHIFT) & IG_ROUTE_FLAG_REPLAN) != 0u);
    round[0] = path[0];
    round[1] = path[1];
    round[2] = path[2];
    round[2].n = 1100.0f;
    round[2].e = 500.0f;
    round[2].flags = (uint8_t)PLN_F_AVOID;
    round[3] = path[2];
    round[4] = path[3];
    set_path(0x5678u, (uint8_t)PATH_READY, 2u, (uint8_t)FMS_F_ENGAGED, round, 5u);
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.hdr.data[IG_WORD_E], serial + 1u);
    UT_EQ(v.hdr.data[IG_WORD_F] & IG_U8_MASK, 5u);
    UT_EQ((v.hdr.data[IG_WORD_F] >> IG_ROUTE_FLAGS_SHIFT) & IG_ROUTE_FLAG_REPLAN, 0u);
    for (k = 0; k < 5u; k++) check_route_point(&ig, &v, k, &round[k], serial + 1u);
    /* a new IG origin: the points again, converted with it (they stay where the aircraft is drawn) */
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 47.4638 -122.308 37.5"));
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.hdr.data[IG_WORD_E], serial + 2u);
    for (k = 0; k < 5u; k++) check_route_point(&ig, &v, k, &round[k], serial + 2u);
    /* no telemetry: no route */
    for (k = 0; k < HAL_LANES; k++) W.lane[k].tlm_ok = false;
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_EQ(v.hdr.component_state, 0u);
    UT_EQ(v.n_pt, 0u);
    /* the vision computer's newest report: its status, and a sensed box per obstacle on the
       simulator's ground, its length axis from true north */
    W.vis.on = true;
    r = &W.vis.link[1].rpt;
    memset(r, 0, sizeof(*r));
    r->status = 63u;
    r->n = 1u;
    r->count = 9u;
    r->seq = 42u;
    r->age_ms = 85u;
    r->obst[0].id = 5u;
    r->obst[0].conf = 80u;
    r->obst[0].flags = (uint8_t)(HAL_VIS_OF_OPEN | HAL_VIS_OF_NEW);
    r->obst[0].age = 1u;
    r->obst[0].pos = world_geo(&W, 300.0, 200.0);
    r->obst[0].half_len = 6.0f;
    r->obst[0].half_wid = 4.0f;
    r->obst[0].hdg_deg = 30.0f;
    r->obst[0].top = (float)(W.geo_elev + world_ground(&W, 300.0, 200.0) + 30.0);
    W.vis.link[1].rpt_us = 1000u;
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, IG_COMPONENT_EVERY, &v);
    UT_ASSERT(same_component(&v.vis, g_comp_vision, sizeof(g_comp_vision)));
    UT_EQ(v.box[0].entity_id, IG_SENSED_ENTITY_BASE);
    UT_EQ(v.box[0].state, CIGI_ENTITY_ACTIVE);
    UT_EQ(v.box[0].entity_type, IG_SENSED_TYPE);
    world_geo_local(&W, (double)r->obst[0].pos.lat * IG_DEG_PER_GEO_CODE, (double)r->obst[0].pos.lon * IG_DEG_PER_GEO_CODE, &n, &e);
    ig_geo_to_geo(&ig.origin, n, e, &lat, &lon);
    ground = world_ground(&W, n, e);
    UT_NEAR(v.box[0].lat, lat, 1e-9);
    UT_NEAR(v.box[0].lon, lon, 1e-9);
    UT_NEAR(v.box[0].alt, ig.origin.elev + ground, 1e-6);
    UT_EQ(v.shape[0].component_state, IG_SENSED_FLAG_OPEN | IG_SENSED_FLAG_NEW);
    UT_NEAR(cigi_float_from_word(v.shape[0].data[IG_WORD_A]), 6.0, 1e-6);
    UT_NEAR(cigi_float_from_word(v.shape[0].data[IG_WORD_B]), 4.0, 1e-6);
    UT_NEAR(cigi_float_from_word(v.shape[0].data[IG_WORD_C]), 30.0, 1e-3);
    UT_EQ(v.shape[0].data[IG_WORD_D], 5u | (80u << IG_SENSED_CONF_SHIFT) | (1u << IG_SENSED_AGE_SHIFT));
    UT_EQ(v.shape[0].data[IG_WORD_E], 42u);
    UT_EQ(v.box[1].entity_id, 0u); /* never used: never sent */
    /* the next report has none: the box is destroyed */
    r->n = 0u;
    r->count = 10u;
    W.vis.link[1].rpt_us = 2000u;
    memset(&v, 0, sizeof(v));
    route_frames(&ig, &f, &t, 2u, &v);
    UT_EQ(v.box[0].state, CIGI_ENTITY_DESTROYED);
    /* the IG's state: "Show route" on, the inset shown, 5 route points drawn */
    ig.connected = true;
    len = ig_state_message(in, sizeof(in), 4, IG_EVT_ROUTE_ON | IG_EVT_VISCAM_ON | (5u << IG_EVT_ROUTE_SHIFT), 0u, false, 0.0);
    ig_host_receive(&ig, &W, in, len, t);
    UT_ASSERT(ig.ig_route_on);
    UT_ASSERT(ig.ig_viscam_on);
    UT_EQ(ig.ig_route_drawn, 5u);
    ig_host_status_json(&ig, &W, t, json, sizeof(json));
    UT_ASSERT(strstr(json, "\"route\":5,\"route_on\":true,\"camera\":true") != NULL);
}

static void t_pilot_aids(void)
{
    static ig_host_t ig;
    static frame_t f;
    uint8_t buf[IG_MSG_MAX_BYTES], in[128];
    const cigi_component_ctrl_t *c;
    const uint32_t fl = IG_EVT_SOLID | IG_EVT_MENU_AVAIL | IG_EVT_MENU_OPEN;
    uint32_t i, k, aids = 0, serial = 1;
    size_t n;

    world_init(&W, "");
    ig_host_init(&ig);
    ig.enabled = true;
    UT_ASSERT(ig_host_command(&ig, &W, "ig origin 47.4638 -122.308 37.5"));
    for (k = 0; k < HAL_LANES; k++) {
        W.lane[k].tlm_ok = true;
        W.lane[k].run = LP_RUNNING;
        W.lane[k].tlm.fcs.ap = (azos_u16)(AP_ALT | AP_HOVER);
        W.lane[k].tlm.eng.state[0] = (uint8_t)ENG_FLY;
        W.lane[k].tlm.eng.state[1] = (uint8_t)ENG_ACCEL;
    }
    ig.guide = true;
    ig.advice_on = true;
    W.annunc.master_warning = false;
    W.annunc.master_caution = true;
    W.ck.eng_sw[0] = HAL_ENG_SW_FLY;
    W.ck.eng_sw[1] = HAL_ENG_SW_IDLE;
    W.heli.eng[0].lit = true;
    W.heli.eng[0].n1 = 98.5;
    W.heli.eng[0].tot = 640.0;
    W.heli.eng[0].torque = 55.0;
    for (i = 0; i < 12u; i++) {
        n = ig_host_build_frame(&ig, &W, (double)i / 60.0, buf, sizeof(buf));
        UT_ASSERT(!ig.frame_overflow);
        decode_frame(buf, n, &f);
        c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_AIDS);
        if (c != NULL) {
            /* 10 Hz, in the light phase; ALT | HOVER engaged; takes the requests, modes valid, guidance,
               advice on, MASTER CAUTION lit */
            UT_EQ(f.igc.host_frame % IG_COMPONENT_EVERY, IG_AIDS_PHASE);
            UT_ASSERT(same_component(c, g_comp_pilot_aids, sizeof(g_comp_pilot_aids)));
            aids++;
        }
        for (k = 0; (int)k < f.n_comp && k < 16u; k++) {
            c = &f.comp[k];
            if (c->component_class == CIGI_CLASS_ENTITY && c->component_id == IG_COMP_ENGINE1) {
                /* running, N1, TOT, torque and the switch: FLY */
                UT_ASSERT(same_component(c, g_comp_engine, sizeof(g_comp_engine)));
            }
            if (c->component_class == CIGI_CLASS_ENTITY && c->component_id == IG_COMP_ENGINE1 + 1u) {
                UT_EQ(c->data[IG_WORD_D], (uint32_t)HAL_ENG_SW_IDLE + IG_ENG_SW_GIVEN);
                UT_EQ(c->data[IG_WORD_E], (uint32_t)ENG_ACCEL + IG_ENG_STATE_GIVEN);
            }
        }
    }
    UT_EQ(aids, 2u);
    /* no flight computer telemetry: no modes, and the flag says so */
    for (k = 0; k < HAL_LANES; k++) {
        W.lane[k].tlm_ok = false;
    }
    for (i = 0; i < 6u; i++) {
        n = ig_host_build_frame(&ig, &W, 1.0 + (double)i / 60.0, buf, sizeof(buf));
        decode_frame(buf, n, &f);
        c = find_comp(&f, CIGI_CLASS_SYSTEM, IG_COMP_SYS_AIDS);
        if (c != NULL) {
            UT_EQ(c->data[IG_WORD_A], 0u);
            UT_EQ(c->data[IG_WORD_B] & IG_AIDS_FLAG_FCS, 0u);
            UT_ASSERT((c->data[IG_WORD_B] & IG_AIDS_FLAG_REQUESTS) != 0u);
            /* the master lamps as the annunciators have them */
            UT_EQ(c->data[IG_WORD_B] & (IG_AIDS_FLAG_MASTER_WARNING | IG_AIDS_FLAG_MASTER_CAUTION), IG_AIDS_FLAG_MASTER_CAUTION);
        }
        c = find_comp(&f, CIGI_CLASS_ENTITY, IG_COMP_ENGINE1);
        if (c != NULL) {
            UT_EQ(c->data[IG_WORD_E], 0u); /* the engine state not known */
        }
    }
    W.annunc.master_caution = false;
    for (k = 0; k < HAL_LANES; k++) {
        W.lane[k].tlm_ok = true;
    }

    /* the requests: the baseline serial, then one at a time */
    n = ig_state_message(in, sizeof(in), 4, fl, req(serial++, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 2.0);
    while (next_cmd(&ig)[0] != '\0') {
    }
#define ASK(code)                                                                    \
    do {                                                                             \
        n = ig_state_message(in, sizeof(in), 4, fl, req(serial++, code), false, 0.0); \
        ig_host_receive(&ig, &W, in, n, 2.0 + 0.1 * (double)serial);                 \
    } while (0)
    /* Engines up from OFF / IDLE: one step each, the one at FLY stays */
    W.ck.eng_sw[0] = HAL_ENG_SW_OFF;
    W.ck.eng_sw[1] = HAL_ENG_SW_IDLE;
    W.heli.wow = true;
    ASK(IG_REQ_ENG_UP);
    UT_ASSERT(strcmp(next_cmd(&ig), "sw eng1 IDLE") == 0);
    UT_ASSERT(strcmp(next_cmd(&ig), "sw eng2 FLY") == 0);
    UT_ASSERT(next_cmd(&ig)[0] == '\0');
    UT_ASSERT(sim_command(&W, "sw eng1 IDLE") && sim_command(&W, "sw eng2 FLY"));
    ASK(IG_REQ_ENG_UP);
    UT_ASSERT(strcmp(next_cmd(&ig), "sw eng1 FLY") == 0);
    UT_ASSERT(next_cmd(&ig)[0] == '\0');
    /* down: in the air never (the D-pad's rule), on the ground one step */
    W.heli.wow = false;
    ASK(IG_REQ_ENG_DOWN);
    UT_ASSERT(next_cmd(&ig)[0] == '\0');
    UT_ASSERT(strstr(last_event(), "on the ground only") != NULL);
    W.heli.wow = true;
    ASK(IG_REQ_ENG_DOWN);
    UT_ASSERT(strcmp(next_cmd(&ig), "sw eng1 OFF") == 0);
    UT_ASSERT(strcmp(next_cmd(&ig), "sw eng2 IDLE") == 0);
    /* the autopilot page: each mode's button, which the simulator takes */
    {
        static const struct {
            ig_req_t code;
            const char *cmd;
        } k_ap[] = { { IG_REQ_AP_HOVER, "btn hover" },     { IG_REQ_AP_ALT, "btn ap_alt" },
                     { IG_REQ_AP_HDG, "btn ap_hdg" },      { IG_REQ_AP_SPD, "btn ap_spd" },
                     { IG_REQ_AUTO_TO, "btn auto_to" },    { IG_REQ_AUTO_LAND, "btn auto_land" },
                     { IG_REQ_AP_OFF, "btn ap_off" } };
        for (k = 0; k < sizeof(k_ap) / sizeof(k_ap[0]); k++) {
            const char *got;
            ASK(k_ap[k].code);
            got = next_cmd(&ig);
            UT_ASSERT(strcmp(got, k_ap[k].cmd) == 0);
            UT_ASSERT(sim_command(&W, got));
        }
    }
    /* the mission: engaged on the route, disengaged when the FMS is engaged */
    ASK(IG_REQ_MISSION);
    UT_ASSERT(strcmp(next_cmd(&ig), "route engage") == 0);
    for (k = 0; k < HAL_LANES; k++) {
        W.lane[k].tlm.fcs.ap = (azos_u16)AP_FMS;
    }
    ASK(IG_REQ_MISSION);
    UT_ASSERT(strcmp(next_cmd(&ig), "btn fms") == 0);
    /* the overlay's help card and advice */
    ASK(IG_REQ_HELP);
    UT_ASSERT(strcmp(next_cmd(&ig), "ui help toggle") == 0);
    ASK(IG_REQ_ADVICE_OFF);
    UT_ASSERT(strcmp(next_cmd(&ig), "ui advice off") == 0);
    ASK(IG_REQ_ADVICE_ON);
    UT_ASSERT(strcmp(next_cmd(&ig), "ui advice on") == 0);
    /* the same serial again is not a new request */
    serial--;
    ASK(IG_REQ_ADVICE_ON);
    UT_ASSERT(next_cmd(&ig)[0] == '\0');
#undef ASK
    /* the IG's scenery did not load where the aircraft is: the status says so (the overlay's note) */
    {
        static char json[IG_STATUS_JSON_MAX];
        n = ig_state_message(in, sizeof(in), 4, fl | IG_EVT_NO_SCENERY, req(serial - 1u, IG_REQ_ADVICE_ON), false, 0.0);
        ig_host_receive(&ig, &W, in, n, 9.0);
        ig_host_status_json(&ig, &W, 9.0, json, sizeof(json));
        UT_ASSERT(strstr(json, "\"no_scenery\":true") != NULL);
        n = ig_state_message(in, sizeof(in), 4, fl, req(serial - 1u, IG_REQ_ADVICE_ON), false, 0.0);
        ig_host_receive(&ig, &W, in, n, 9.1);
        ig_host_status_json(&ig, &W, 9.1, json, sizeof(json));
        UT_ASSERT(strstr(json, "\"no_scenery\":false") != NULL);
        UT_ASSERT(next_cmd(&ig)[0] == '\0');
    }
}

void suite_cigi(void);
void suite_cigi(void)
{
    static const ut_case_t cases[] = {
        { "CIGI: every packet encodes to the ICD golden bytes", t_encode_golden },
        { "CIGI: a packet that does not fit is not written", t_encode_overflow },
        { "CIGI: float and double component words", t_words },
        { "CIGI: host packets decode from the golden bytes", t_decode_golden_host },
        { "CIGI: IG packets decode from the golden bytes", t_decode_golden_ig },
        { "CIGI: little-endian sender (magic 0080h)", t_decode_little_endian },
        { "CIGI: malformed messages each have their own status", t_decode_malformed },
        { "geo: north/east to lat/lon agrees with geo.js", t_geo_against_geo_js },
        { "geo: grid convergence away from the origin", t_geo_convergence },
        { "IG host: frame content (entity, parts, weather, components)", t_frame_content },
        { "IG host: worst-case frames fit one datagram", t_frames_fit },
        { "IG host: the web server port, 1 Hz", t_web_port },
        { "IG host: the cockpit view's resting look and glance", t_glance },
        { "IG host: Start of Frame, HOT answers and failure reports", t_receive_hot },
        { "IG host: IG state, menu, requests, views, look, aural, ground", t_ig_state },
        { "IG host: a silent IG keeps its ground and gives the menu's pause back", t_silent_ig },
        { "IG host: one simulator per IG on this computer", t_one_host_per_ig },
        { "IG host: commands", t_commands },
        { "IG host: lights, weather, UTC date and pause", t_lights_and_weather },
        { "IG host: the origin follows the geo origin", t_follow_geo },
        { "solid scenery: segment and start check packets against the golden bytes", t_solid_golden },
        { "solid scenery: the hull as collision detection segments", t_hull_segments },
        { "solid scenery: a contact with a building or the terrain ends the flight", t_solid_contact },
        { "solid scenery: the skids under the drawn terrain end the flight", t_below_terrain },
        { "IG host: the terrain request leads the aircraft", t_hot_lead },
        { "start check: paused until the IG has checked the spot, moved when blocked", t_start_check },
        { "crash screen: the reason to the IG, its choices back", t_crash_screen },
        { "pilot aids: engine switches and autopilot modes to the IG, the menu's requests back", t_pilot_aids },
        { "obstacles: an entity and a shape per obstacle, kept in step; the destination marker; the proximity alert", t_obstacles },
        { "route and vision camera: the FMS's path, its replans; the camera; the sensed boxes", t_route_camera },
    };
    (void)ut_run("Image generator link (CIGI 3.3)", cases, UT_COUNT(cases));
}
