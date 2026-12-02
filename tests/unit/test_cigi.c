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
    cigi_entity_ctrl_t ent;
    cigi_rate_ctrl_t rate_own;
    cigi_artpart_ctrl_t part[32];
    cigi_rate_ctrl_t rate_part[4];
    cigi_component_ctrl_t comp[16];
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
            f->ent = p.u.entity;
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
            if (f->n_comp < 16) f->comp[f->n_comp] = p.u.component;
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
    for (i = 0; i < f->n_comp && i < 16; i++) {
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

    /* frame 0: everything but the components and HOT (env and view are sent at once on start) */
    n = ig_host_build_frame(&ig, &W, 1.0, buf, sizeof(buf));
    UT_ASSERT(n > 0 && n <= IG_MSG_MAX_BYTES);
    UT_ASSERT(!ig.frame_overflow);
    decode_frame(buf, n, &f);
    UT_EQ(f.igc.host_frame, 0);
    UT_EQ(f.igc.timestamp, 500000u); /* 5 s in 10 us ticks */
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
    UT_EQ(f.n_hot, 0);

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
    /* quitting from the menu keeps the pause */
    ig.paused = false;
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(5, IG_REQ_NONE), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.7);
    ig_host_service(&ig, &W);
    UT_ASSERT(ig_host_pop_command(&ig, cmd, sizeof(cmd)) && strcmp(cmd, "sim pause") == 0);
    ig.paused = true;
    n = ig_state_message(in, sizeof(in), 4, avail | IG_EVT_MENU_OPEN, req(6, IG_REQ_QUIT), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.8);
    n = ig_state_message(in, sizeof(in), 4, avail, req(6, IG_REQ_QUIT), false, 0.0);
    ig_host_receive(&ig, &W, in, n, 1.9);
    ig_host_service(&ig, &W);
    UT_ASSERT(!ig_host_pop_command(&ig, cmd, sizeof(cmd)));
    UT_ASSERT(strstr(last_event(), "stays paused") != NULL);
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
    W.ground_ig = false;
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
        { "IG host: commands", t_commands },
        { "IG host: lights, weather, UTC date and pause", t_lights_and_weather },
        { "IG host: the origin follows the geo origin", t_follow_geo },
    };
    (void)ut_run("Image generator link (CIGI 3.3)", cases, UT_COUNT(cases));
}
