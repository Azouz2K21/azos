/**
 * @file cigi.c
 * @brief CIGI 3.3 subset: packet encoder and decoder. See cigi.h and docs/icd/cigi-ig.md.
 *
 * Packets are written field by field in the order of the ICD figures; reserved fields are
 * written as zeros of their width, so the byte count of each packet follows from the fields
 * and is checked against the packet size.
 *
 * Test equipment: not airborne software.
 */
#include "cigi.h"

#include <string.h>

/* ---- Bit casts ------------------------------------------------------------------------------ */

uint32_t cigi_word_from_float(float v)
{
    union {
        float f;
        uint32_t u;
    } c;
    c.f = v;
    return c.u;
}

float cigi_float_from_word(uint32_t w)
{
    union {
        float f;
        uint32_t u;
    } c;
    c.u = w;
    return c.f;
}

static uint64_t bits_from_double(double v)
{
    union {
        double d;
        uint64_t u;
    } c;
    c.d = v;
    return c.u;
}

static double double_from_bits(uint64_t u)
{
    union {
        double d;
        uint64_t u;
    } c;
    c.u = u;
    return c.d;
}

void cigi_words_from_double(double v, uint32_t *hi, uint32_t *lo)
{
    uint64_t u = bits_from_double(v);
    *hi = (uint32_t)(u >> CIGI_U32_BITS);
    *lo = (uint32_t)u;
}

double cigi_double_from_words(uint32_t hi, uint32_t lo)
{
    return double_from_bits(((uint64_t)hi << CIGI_U32_BITS) | (uint64_t)lo);
}

/* ---- Status and sizes ----------------------------------------------------------------------- */

const char *cigi_status_text(cigi_status_t s)
{
    switch (s) {
    case CIGI_OK:
        return "ok";
    case CIGI_END:
        return "end of message";
    case CIGI_E_SHORT:
        return "message ends inside a packet";
    case CIGI_E_SIZE:
        return "packet size field wrong for its identifier";
    case CIGI_E_FIRST:
        return "first packet is neither IG Control nor Start of Frame";
    case CIGI_E_VERSION:
        return "CIGI major version is not 3";
    case CIGI_E_MAGIC:
        return "byte-swap magic number is neither 8000h nor 0080h";
    case CIGI_E_OVERFLOW:
        return "message buffer full";
    default:
        return "unknown status";
    }
}

uint8_t cigi_packet_size(uint8_t id)
{
    switch (id) {
    case CIGI_ID_IG_CTRL:
        return CIGI_SIZE_IG_CTRL;
    case CIGI_ID_ENTITY_CTRL:
        return CIGI_SIZE_ENTITY_CTRL;
    case CIGI_ID_COMPONENT_CTRL:
        return CIGI_SIZE_COMPONENT_CTRL;
    case CIGI_ID_ARTPART_CTRL:
        return CIGI_SIZE_ARTPART_CTRL;
    case CIGI_ID_RATE_CTRL:
        return CIGI_SIZE_RATE_CTRL;
    case CIGI_ID_CELESTIAL_CTRL:
        return CIGI_SIZE_CELESTIAL_CTRL;
    case CIGI_ID_ATMOS_CTRL:
        return CIGI_SIZE_ATMOS_CTRL;
    case CIGI_ID_WEATHER_CTRL:
        return CIGI_SIZE_WEATHER_CTRL;
    case CIGI_ID_VIEW_CTRL:
        return CIGI_SIZE_VIEW_CTRL;
    case CIGI_ID_VIEW_DEF:
        return CIGI_SIZE_VIEW_DEF;
    case CIGI_ID_HOT_REQ:
        return CIGI_SIZE_HOT_REQ;
    case CIGI_ID_SOF:
        return CIGI_SIZE_SOF;
    case CIGI_ID_HOT_RESP:
        return CIGI_SIZE_HOT_RESP;
    case CIGI_ID_HOT_XRESP:
        return CIGI_SIZE_HOT_XRESP;
    case CIGI_ID_EVENT:
        return CIGI_SIZE_EVENT;
    case CIGI_ID_COLL_SEG_DEF:
        return CIGI_SIZE_COLL_SEG_DEF;
    case CIGI_ID_COLL_SEG_NOTIF:
        return CIGI_SIZE_COLL_SEG_NOTIF;
    default:
        return 0u;
    }
}

/* ---- Writer --------------------------------------------------------------------------------- */

void cigi_writer_init(cigi_writer_t *w, uint8_t *buf, size_t cap)
{
    w->buf = buf;
    w->cap = cap;
    w->len = 0u;
    w->overflow = false;
}

/** Room for a packet of n bytes; marks the overflow when there is none. */
static bool room(cigi_writer_t *w, size_t n)
{
    if ((w->buf == NULL) || (w->cap - w->len < n) || (w->len > w->cap)) {
        w->overflow = true;
        return false;
    }
    return true;
}

/** Write the n least significant bytes of v, most significant first. */
static void w_bytes(cigi_writer_t *w, uint64_t v, uint32_t n)
{
    uint32_t i;
    for (i = 0u; i < n; i++) {
        uint32_t shift = CIGI_BITS_PER_BYTE * (n - 1u - i);
        w->buf[w->len] = (uint8_t)((v >> shift) & CIGI_BYTE_MASK);
        w->len++;
    }
}

static void w_u8(cigi_writer_t *w, uint32_t v)
{
    w_bytes(w, v, 1u);
}

static void w_u16(cigi_writer_t *w, uint32_t v)
{
    w_bytes(w, v, CIGI_U16_BYTES);
}

static void w_u32(cigi_writer_t *w, uint32_t v)
{
    w_bytes(w, v, CIGI_U32_BYTES);
}

static void w_f32(cigi_writer_t *w, float v)
{
    w_u32(w, cigi_word_from_float(v));
}

static void w_f64(cigi_writer_t *w, double v)
{
    w_bytes(w, bits_from_double(v), CIGI_U64_BYTES);
}

/** Three reserved bytes. */
static void w_reserved3(cigi_writer_t *w)
{
    w_u8(w, 0u);
    w_u16(w, 0u);
}

/** A field of the given mask placed at a bit position. */
static uint32_t fld(uint32_t v, uint32_t mask, uint32_t shift)
{
    return (v & mask) << shift;
}

/** A one-bit flag placed at a bit position. */
static uint32_t flag(bool b, uint32_t shift)
{
    return (b ? 1u : 0u) << shift;
}

/** Header of a packet: identifier and size. */
static void w_header(cigi_writer_t *w, uint32_t id, uint32_t size)
{
    w_u8(w, id);
    w_u8(w, size);
}

/** Check that a packet started at start has exactly size bytes. */
static cigi_status_t finish(const cigi_writer_t *w, size_t start, size_t size)
{
    return (w->len - start == size) ? CIGI_OK : CIGI_E_SIZE;
}

cigi_status_t cigi_put_ig_ctrl(cigi_writer_t *w, const cigi_ig_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_IG_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_IG_CTRL, CIGI_SIZE_IG_CTRL);
    w_u8(w, CIGI_MAJOR_VERSION);
    w_u8(w, (uint8_t)p->database);
    w_u8(w, fld(p->ig_mode, CIGI_2BIT_MASK, CIGI_MODE_SHIFT) | flag(p->timestamp_valid, CIGI_TSVALID_SHIFT) |
                flag(p->extrapolation, CIGI_IGC_EXTRAP_SHIFT) |
                fld(CIGI_MINOR_VERSION, CIGI_4BIT_MASK, CIGI_MINOR_SHIFT));
    w_u8(w, 0u);
    w_u16(w, CIGI_MAGIC);
    w_u32(w, p->host_frame);
    w_u32(w, p->timestamp);
    w_u32(w, p->last_ig_frame);
    w_u32(w, 0u);
    return finish(w, s, CIGI_SIZE_IG_CTRL);
}

cigi_status_t cigi_put_entity_ctrl(cigi_writer_t *w, const cigi_entity_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_ENTITY_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_ENTITY_CTRL, CIGI_SIZE_ENTITY_CTRL);
    w_u16(w, p->entity_id);
    w_u8(w, fld(p->state, CIGI_2BIT_MASK, CIGI_ENT_STATE_SHIFT) | flag(p->attach, CIGI_ENT_ATTACH_SHIFT) |
                flag(p->collision, CIGI_ENT_COLLISION_SHIFT) | flag(p->inherit_alpha, CIGI_ENT_INHERIT_SHIFT) |
                fld(p->clamp, CIGI_2BIT_MASK, CIGI_ENT_CLAMP_SHIFT));
    w_u8(w, flag(p->anim_dir, CIGI_ENT_ANIM_DIR_SHIFT) | flag(p->anim_loop, CIGI_ENT_ANIM_LOOP_SHIFT) |
                fld(p->anim_state, CIGI_2BIT_MASK, CIGI_ENT_ANIM_STATE_SHIFT) |
                flag(p->extrapolation, CIGI_ENT_EXTRAP_SHIFT));
    w_u8(w, p->alpha);
    w_u8(w, 0u);
    w_u16(w, p->entity_type);
    w_u16(w, p->parent_id);
    w_f32(w, p->roll);
    w_f32(w, p->pitch);
    w_f32(w, p->yaw);
    w_f64(w, p->lat);
    w_f64(w, p->lon);
    w_f64(w, p->alt);
    return finish(w, s, CIGI_SIZE_ENTITY_CTRL);
}

cigi_status_t cigi_put_component_ctrl(cigi_writer_t *w, const cigi_component_ctrl_t *p)
{
    size_t s = w->len;
    uint32_t i;
    if (!room(w, CIGI_SIZE_COMPONENT_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_COMPONENT_CTRL, CIGI_SIZE_COMPONENT_CTRL);
    w_u16(w, p->component_id);
    w_u16(w, p->instance_id);
    w_u8(w, fld(p->component_class, CIGI_6BIT_MASK, 0u));
    w_u8(w, p->component_state);
    for (i = 0u; i < CIGI_COMPONENT_WORDS; i++) {
        w_u32(w, p->data[i]);
    }
    return finish(w, s, CIGI_SIZE_COMPONENT_CTRL);
}

cigi_status_t cigi_put_artpart_ctrl(cigi_writer_t *w, const cigi_artpart_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_ARTPART_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_ARTPART_CTRL, CIGI_SIZE_ARTPART_CTRL);
    w_u16(w, p->entity_id);
    w_u8(w, p->part_id);
    w_u8(w, flag(p->part_enable, CIGI_ART_ENABLE_SHIFT) | flag(p->x_enable, CIGI_ART_X_SHIFT) |
                flag(p->y_enable, CIGI_ART_Y_SHIFT) | flag(p->z_enable, CIGI_ART_Z_SHIFT) |
                flag(p->roll_enable, CIGI_ART_ROLL_SHIFT) | flag(p->pitch_enable, CIGI_ART_PITCH_SHIFT) |
                flag(p->yaw_enable, CIGI_ART_YAW_SHIFT));
    w_u16(w, 0u);
    w_f32(w, p->x);
    w_f32(w, p->y);
    w_f32(w, p->z);
    w_f32(w, p->roll);
    w_f32(w, p->pitch);
    w_f32(w, p->yaw);
    return finish(w, s, CIGI_SIZE_ARTPART_CTRL);
}

cigi_status_t cigi_put_rate_ctrl(cigi_writer_t *w, const cigi_rate_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_RATE_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_RATE_CTRL, CIGI_SIZE_RATE_CTRL);
    w_u16(w, p->entity_id);
    w_u8(w, p->part_id);
    w_u8(w, flag(p->apply_to_part, CIGI_RATE_PART_SHIFT) | flag(p->local, CIGI_RATE_LOCAL_SHIFT));
    w_u16(w, 0u);
    w_f32(w, p->x_rate);
    w_f32(w, p->y_rate);
    w_f32(w, p->z_rate);
    w_f32(w, p->roll_rate);
    w_f32(w, p->pitch_rate);
    w_f32(w, p->yaw_rate);
    return finish(w, s, CIGI_SIZE_RATE_CTRL);
}

cigi_status_t cigi_put_celestial_ctrl(cigi_writer_t *w, const cigi_celestial_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_CELESTIAL_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_CELESTIAL_CTRL, CIGI_SIZE_CELESTIAL_CTRL);
    w_u8(w, p->hour);
    w_u8(w, p->minute);
    w_u8(w, flag(p->ephemeris, CIGI_CEL_EPHEMERIS_SHIFT) | flag(p->sun, CIGI_CEL_SUN_SHIFT) |
                flag(p->moon, CIGI_CEL_MOON_SHIFT) | flag(p->stars, CIGI_CEL_STARS_SHIFT) |
                flag(p->date_valid, CIGI_CEL_DATE_VALID_SHIFT));
    w_reserved3(w);
    w_u32(w, p->date);
    w_f32(w, p->star_intensity);
    return finish(w, s, CIGI_SIZE_CELESTIAL_CTRL);
}

cigi_status_t cigi_put_atmos_ctrl(cigi_writer_t *w, const cigi_atmos_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_ATMOS_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_ATMOS_CTRL, CIGI_SIZE_ATMOS_CTRL);
    w_u8(w, flag(p->model_enable, 0u));
    w_u8(w, p->humidity);
    w_f32(w, p->air_temp);
    w_f32(w, p->visibility);
    w_f32(w, p->wind_h);
    w_f32(w, p->wind_v);
    w_f32(w, p->wind_dir);
    w_f32(w, p->pressure);
    w_u32(w, 0u);
    return finish(w, s, CIGI_SIZE_ATMOS_CTRL);
}

cigi_status_t cigi_put_weather_ctrl(cigi_writer_t *w, const cigi_weather_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_WEATHER_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_WEATHER_CTRL, CIGI_SIZE_WEATHER_CTRL);
    w_u16(w, p->region_id);
    w_u8(w, p->layer_id);
    w_u8(w, p->humidity);
    w_u8(w, flag(p->enable, CIGI_WX_ENABLE_SHIFT) | flag(p->scud, CIGI_WX_SCUD_SHIFT) |
                flag(p->random_winds, CIGI_WX_RANDOM_WINDS_SHIFT) | flag(p->lightning, CIGI_WX_LIGHTNING_SHIFT) |
                fld(p->cloud_type, CIGI_4BIT_MASK, CIGI_WX_CLOUD_TYPE_SHIFT));
    w_u8(w, fld(p->scope, CIGI_2BIT_MASK, CIGI_WX_SCOPE_SHIFT) | fld(p->severity, CIGI_3BIT_MASK, CIGI_WX_SEVERITY_SHIFT));
    w_f32(w, p->air_temp);
    w_f32(w, p->visibility);
    w_f32(w, p->scud_freq);
    w_f32(w, p->coverage);
    w_f32(w, p->base);
    w_f32(w, p->thickness);
    w_f32(w, p->transition);
    w_f32(w, p->wind_h);
    w_f32(w, p->wind_v);
    w_f32(w, p->wind_dir);
    w_f32(w, p->pressure);
    w_f32(w, p->aerosol);
    return finish(w, s, CIGI_SIZE_WEATHER_CTRL);
}

cigi_status_t cigi_put_view_ctrl(cigi_writer_t *w, const cigi_view_ctrl_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_VIEW_CTRL)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_VIEW_CTRL, CIGI_SIZE_VIEW_CTRL);
    w_u16(w, p->view_id);
    w_u8(w, p->group_id);
    w_u8(w, flag(p->x_enable, CIGI_VIEW_X_SHIFT) | flag(p->y_enable, CIGI_VIEW_Y_SHIFT) |
                flag(p->z_enable, CIGI_VIEW_Z_SHIFT) | flag(p->roll_enable, CIGI_VIEW_ROLL_SHIFT) |
                flag(p->pitch_enable, CIGI_VIEW_PITCH_SHIFT) | flag(p->yaw_enable, CIGI_VIEW_YAW_SHIFT));
    w_u16(w, p->entity_id);
    w_f32(w, p->x);
    w_f32(w, p->y);
    w_f32(w, p->z);
    w_f32(w, p->roll);
    w_f32(w, p->pitch);
    w_f32(w, p->yaw);
    return finish(w, s, CIGI_SIZE_VIEW_CTRL);
}

cigi_status_t cigi_put_view_def(cigi_writer_t *w, const cigi_view_def_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_VIEW_DEF)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_VIEW_DEF, CIGI_SIZE_VIEW_DEF);
    w_u16(w, p->view_id);
    w_u8(w, p->group_id);
    w_u8(w, flag(p->near_enable, CIGI_VDEF_NEAR_SHIFT) | flag(p->far_enable, CIGI_VDEF_FAR_SHIFT) |
                flag(p->left_enable, CIGI_VDEF_LEFT_SHIFT) | flag(p->right_enable, CIGI_VDEF_RIGHT_SHIFT) |
                flag(p->top_enable, CIGI_VDEF_TOP_SHIFT) | flag(p->bottom_enable, CIGI_VDEF_BOTTOM_SHIFT) |
                fld(p->mirror, CIGI_2BIT_MASK, CIGI_VDEF_MIRROR_SHIFT));
    w_u8(w, fld(p->pixel_replication, CIGI_3BIT_MASK, CIGI_VDEF_PIXREP_SHIFT) |
                flag(p->orthographic, CIGI_VDEF_PROJ_SHIFT) | flag(p->reorder, CIGI_VDEF_REORDER_SHIFT) |
                fld(p->view_type, CIGI_3BIT_MASK, CIGI_VDEF_TYPE_SHIFT));
    w_u8(w, 0u);
    w_f32(w, p->near_m);
    w_f32(w, p->far_m);
    w_f32(w, p->left);
    w_f32(w, p->right);
    w_f32(w, p->top);
    w_f32(w, p->bottom);
    return finish(w, s, CIGI_SIZE_VIEW_DEF);
}

cigi_status_t cigi_put_hot_req(cigi_writer_t *w, const cigi_hot_req_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_HOT_REQ)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_HOT_REQ, CIGI_SIZE_HOT_REQ);
    w_u16(w, p->hot_id);
    w_u8(w, fld(p->request_type, CIGI_2BIT_MASK, CIGI_HOTQ_TYPE_SHIFT) |
                fld(p->coord, CIGI_FLAG_MASK, CIGI_HOTQ_COORD_SHIFT));
    w_u8(w, p->update_period);
    w_u16(w, p->entity_id);
    w_f64(w, p->lat);
    w_f64(w, p->lon);
    w_f64(w, p->alt);
    return finish(w, s, CIGI_SIZE_HOT_REQ);
}

cigi_status_t cigi_put_sof(cigi_writer_t *w, const cigi_sof_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_SOF)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_SOF, CIGI_SIZE_SOF);
    w_u8(w, CIGI_MAJOR_VERSION);
    w_u8(w, (uint8_t)p->database);
    w_u8(w, p->ig_status);
    w_u8(w, fld(p->ig_mode, CIGI_2BIT_MASK, CIGI_MODE_SHIFT) | flag(p->timestamp_valid, CIGI_TSVALID_SHIFT) |
                flag(p->earth_model_host, CIGI_SOF_ERM_SHIFT) |
                fld(CIGI_MINOR_VERSION, CIGI_4BIT_MASK, CIGI_MINOR_SHIFT));
    w_u16(w, CIGI_MAGIC);
    w_u32(w, p->ig_frame);
    w_u32(w, p->timestamp);
    w_u32(w, p->last_host_frame);
    w_u32(w, 0u);
    return finish(w, s, CIGI_SIZE_SOF);
}

cigi_status_t cigi_put_hot_resp(cigi_writer_t *w, const cigi_hot_resp_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_HOT_RESP)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_HOT_RESP, CIGI_SIZE_HOT_RESP);
    w_u16(w, p->hot_id);
    w_u8(w, flag(p->valid, CIGI_HOTR_VALID_SHIFT) | fld(p->response_type, CIGI_FLAG_MASK, CIGI_HOTR_TYPE_SHIFT) |
                fld(p->host_frame_lsn, CIGI_4BIT_MASK, CIGI_HOTR_LSN_SHIFT));
    w_reserved3(w);
    w_f64(w, p->height);
    return finish(w, s, CIGI_SIZE_HOT_RESP);
}

cigi_status_t cigi_put_hot_xresp(cigi_writer_t *w, const cigi_hot_xresp_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_HOT_XRESP)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_HOT_XRESP, CIGI_SIZE_HOT_XRESP);
    w_u16(w, p->hot_id);
    w_u8(w, flag(p->valid, CIGI_HOTR_VALID_SHIFT) | fld(p->host_frame_lsn, CIGI_4BIT_MASK, CIGI_HOTR_LSN_SHIFT));
    w_reserved3(w);
    w_f64(w, p->hat);
    w_f64(w, p->hot);
    w_u32(w, p->material);
    w_f32(w, p->normal_az);
    w_f32(w, p->normal_el);
    w_u32(w, 0u);
    return finish(w, s, CIGI_SIZE_HOT_XRESP);
}

cigi_status_t cigi_put_event(cigi_writer_t *w, const cigi_event_t *p)
{
    size_t s = w->len;
    uint32_t i;
    if (!room(w, CIGI_SIZE_EVENT)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_EVENT, CIGI_SIZE_EVENT);
    w_u16(w, p->event_id);
    for (i = 0u; i < CIGI_EVENT_WORDS; i++) {
        w_u32(w, p->data[i]);
    }
    return finish(w, s, CIGI_SIZE_EVENT);
}

cigi_status_t cigi_put_coll_seg_def(cigi_writer_t *w, const cigi_coll_seg_def_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_COLL_SEG_DEF)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_COLL_SEG_DEF, CIGI_SIZE_COLL_SEG_DEF);
    w_u16(w, p->entity_id);
    w_u8(w, p->segment_id);
    w_u8(w, flag(p->enable, 0u));
    w_u16(w, 0u);
    w_f32(w, p->x1);
    w_f32(w, p->y1);
    w_f32(w, p->z1);
    w_f32(w, p->x2);
    w_f32(w, p->y2);
    w_f32(w, p->z2);
    w_u32(w, p->material_mask);
    w_u32(w, 0u);
    return finish(w, s, CIGI_SIZE_COLL_SEG_DEF);
}

cigi_status_t cigi_put_coll_seg_notif(cigi_writer_t *w, const cigi_coll_seg_notif_t *p)
{
    size_t s = w->len;
    if (!room(w, CIGI_SIZE_COLL_SEG_NOTIF)) {
        return CIGI_E_OVERFLOW;
    }
    w_header(w, CIGI_ID_COLL_SEG_NOTIF, CIGI_SIZE_COLL_SEG_NOTIF);
    w_u16(w, p->entity_id);
    w_u8(w, p->segment_id);
    w_u8(w, flag(p->entity_hit, 0u));
    w_u16(w, p->contacted_id);
    w_u32(w, p->material);
    w_f32(w, p->distance);
    return finish(w, s, CIGI_SIZE_COLL_SEG_NOTIF);
}

/* ---- Reader --------------------------------------------------------------------------------- */

/** Read an n-byte unsigned field in the sender's byte order. */
static uint64_t r_bytes(cigi_reader_t *r, uint32_t n)
{
    uint64_t v = 0u;
    uint32_t i;
    for (i = 0u; i < n; i++) {
        uint32_t k = r->little_endian ? (n - 1u - i) : i;
        v = (v << CIGI_BITS_PER_BYTE) | (uint64_t)r->msg[r->pos + k];
    }
    r->pos += n;
    return v;
}

static uint8_t r_u8(cigi_reader_t *r)
{
    return (uint8_t)r_bytes(r, 1u);
}

static uint16_t r_u16(cigi_reader_t *r)
{
    return (uint16_t)r_bytes(r, CIGI_U16_BYTES);
}

static uint32_t r_u32(cigi_reader_t *r)
{
    return (uint32_t)r_bytes(r, CIGI_U32_BYTES);
}

static float r_f32(cigi_reader_t *r)
{
    return cigi_float_from_word(r_u32(r));
}

static double r_f64(cigi_reader_t *r)
{
    return double_from_bits(r_bytes(r, CIGI_U64_BYTES));
}

static void r_skip(cigi_reader_t *r, size_t n)
{
    r->pos += n;
}

/** Extract a field of the given mask at a bit position. */
static uint8_t get(uint32_t byte, uint32_t mask, uint32_t shift)
{
    return (uint8_t)((byte >> shift) & mask);
}

static bool get_flag(uint32_t byte, uint32_t shift)
{
    return ((byte >> shift) & CIGI_FLAG_MASK) != 0u;
}

cigi_status_t cigi_reader_begin(cigi_reader_t *r, const uint8_t *msg, size_t len)
{
    uint8_t id, size;
    uint32_t magic;
    r->msg = msg;
    r->len = len;
    r->pos = 0u;
    r->little_endian = false;
    if ((msg == NULL) || (len < CIGI_HEADER_BYTES)) {
        r->len = 0u;
        return CIGI_E_SHORT;
    }
    id = msg[0];
    size = msg[1];
    if ((id != CIGI_ID_IG_CTRL) && (id != CIGI_ID_SOF)) {
        r->len = 0u;
        return CIGI_E_FIRST;
    }
    if (size != cigi_packet_size(id)) {
        r->len = 0u;
        return CIGI_E_SIZE;
    }
    if (len < size) {
        r->len = 0u;
        return CIGI_E_SHORT;
    }
    if (msg[CIGI_VERSION_OFFSET] != CIGI_MAJOR_VERSION) {
        r->len = 0u;
        return CIGI_E_VERSION;
    }
    magic = ((uint32_t)msg[CIGI_MAGIC_OFFSET] << CIGI_BITS_PER_BYTE) | (uint32_t)msg[CIGI_MAGIC_OFFSET + 1u];
    if (magic == CIGI_MAGIC_SWAPPED) {
        r->little_endian = true;
    } else if (magic != CIGI_MAGIC) {
        r->len = 0u;
        return CIGI_E_MAGIC;
    }
    return CIGI_OK;
}

static void d_ig_ctrl(cigi_reader_t *r, cigi_ig_ctrl_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_VERSION_OFFSET + 1u);
    p->database = (int8_t)r_u8(r);
    b = r_u8(r);
    p->ig_mode = get(b, CIGI_2BIT_MASK, CIGI_MODE_SHIFT);
    p->timestamp_valid = get_flag(b, CIGI_TSVALID_SHIFT);
    p->extrapolation = get_flag(b, CIGI_IGC_EXTRAP_SHIFT);
    p->minor_version = get(b, CIGI_4BIT_MASK, CIGI_MINOR_SHIFT);
    r_skip(r, 1u);
    (void)r_u16(r);
    p->host_frame = r_u32(r);
    p->timestamp = r_u32(r);
    p->last_ig_frame = r_u32(r);
    r_skip(r, CIGI_U32_BYTES);
}

static void d_entity(cigi_reader_t *r, cigi_entity_ctrl_t *p)
{
    uint8_t a, b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->entity_id = r_u16(r);
    a = r_u8(r);
    b = r_u8(r);
    p->state = get(a, CIGI_2BIT_MASK, CIGI_ENT_STATE_SHIFT);
    p->attach = get_flag(a, CIGI_ENT_ATTACH_SHIFT);
    p->collision = get_flag(a, CIGI_ENT_COLLISION_SHIFT);
    p->inherit_alpha = get_flag(a, CIGI_ENT_INHERIT_SHIFT);
    p->clamp = get(a, CIGI_2BIT_MASK, CIGI_ENT_CLAMP_SHIFT);
    p->anim_dir = get_flag(b, CIGI_ENT_ANIM_DIR_SHIFT);
    p->anim_loop = get_flag(b, CIGI_ENT_ANIM_LOOP_SHIFT);
    p->anim_state = get(b, CIGI_2BIT_MASK, CIGI_ENT_ANIM_STATE_SHIFT);
    p->extrapolation = get_flag(b, CIGI_ENT_EXTRAP_SHIFT);
    p->alpha = r_u8(r);
    r_skip(r, 1u);
    p->entity_type = r_u16(r);
    p->parent_id = r_u16(r);
    p->roll = r_f32(r);
    p->pitch = r_f32(r);
    p->yaw = r_f32(r);
    p->lat = r_f64(r);
    p->lon = r_f64(r);
    p->alt = r_f64(r);
}

static void d_component(cigi_reader_t *r, cigi_component_ctrl_t *p)
{
    uint32_t i;
    r_skip(r, CIGI_HEADER_BYTES);
    p->component_id = r_u16(r);
    p->instance_id = r_u16(r);
    p->component_class = get(r_u8(r), CIGI_6BIT_MASK, 0u);
    p->component_state = r_u8(r);
    for (i = 0u; i < CIGI_COMPONENT_WORDS; i++) {
        p->data[i] = r_u32(r);
    }
}

static void d_artpart(cigi_reader_t *r, cigi_artpart_ctrl_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->entity_id = r_u16(r);
    p->part_id = r_u8(r);
    b = r_u8(r);
    p->part_enable = get_flag(b, CIGI_ART_ENABLE_SHIFT);
    p->x_enable = get_flag(b, CIGI_ART_X_SHIFT);
    p->y_enable = get_flag(b, CIGI_ART_Y_SHIFT);
    p->z_enable = get_flag(b, CIGI_ART_Z_SHIFT);
    p->roll_enable = get_flag(b, CIGI_ART_ROLL_SHIFT);
    p->pitch_enable = get_flag(b, CIGI_ART_PITCH_SHIFT);
    p->yaw_enable = get_flag(b, CIGI_ART_YAW_SHIFT);
    r_skip(r, CIGI_U16_BYTES);
    p->x = r_f32(r);
    p->y = r_f32(r);
    p->z = r_f32(r);
    p->roll = r_f32(r);
    p->pitch = r_f32(r);
    p->yaw = r_f32(r);
}

static void d_rate(cigi_reader_t *r, cigi_rate_ctrl_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->entity_id = r_u16(r);
    p->part_id = r_u8(r);
    b = r_u8(r);
    p->apply_to_part = get_flag(b, CIGI_RATE_PART_SHIFT);
    p->local = get_flag(b, CIGI_RATE_LOCAL_SHIFT);
    r_skip(r, CIGI_U16_BYTES);
    p->x_rate = r_f32(r);
    p->y_rate = r_f32(r);
    p->z_rate = r_f32(r);
    p->roll_rate = r_f32(r);
    p->pitch_rate = r_f32(r);
    p->yaw_rate = r_f32(r);
}

static void d_celestial(cigi_reader_t *r, cigi_celestial_ctrl_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->hour = r_u8(r);
    p->minute = r_u8(r);
    b = r_u8(r);
    p->ephemeris = get_flag(b, CIGI_CEL_EPHEMERIS_SHIFT);
    p->sun = get_flag(b, CIGI_CEL_SUN_SHIFT);
    p->moon = get_flag(b, CIGI_CEL_MOON_SHIFT);
    p->stars = get_flag(b, CIGI_CEL_STARS_SHIFT);
    p->date_valid = get_flag(b, CIGI_CEL_DATE_VALID_SHIFT);
    r_skip(r, 1u);
    r_skip(r, CIGI_U16_BYTES);
    p->date = r_u32(r);
    p->star_intensity = r_f32(r);
}

static void d_atmos(cigi_reader_t *r, cigi_atmos_ctrl_t *p)
{
    r_skip(r, CIGI_HEADER_BYTES);
    p->model_enable = get_flag(r_u8(r), 0u);
    p->humidity = r_u8(r);
    p->air_temp = r_f32(r);
    p->visibility = r_f32(r);
    p->wind_h = r_f32(r);
    p->wind_v = r_f32(r);
    p->wind_dir = r_f32(r);
    p->pressure = r_f32(r);
    r_skip(r, CIGI_U32_BYTES);
}

static void d_weather(cigi_reader_t *r, cigi_weather_ctrl_t *p)
{
    uint8_t a, b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->region_id = r_u16(r);
    p->layer_id = r_u8(r);
    p->humidity = r_u8(r);
    a = r_u8(r);
    b = r_u8(r);
    p->enable = get_flag(a, CIGI_WX_ENABLE_SHIFT);
    p->scud = get_flag(a, CIGI_WX_SCUD_SHIFT);
    p->random_winds = get_flag(a, CIGI_WX_RANDOM_WINDS_SHIFT);
    p->lightning = get_flag(a, CIGI_WX_LIGHTNING_SHIFT);
    p->cloud_type = get(a, CIGI_4BIT_MASK, CIGI_WX_CLOUD_TYPE_SHIFT);
    p->scope = get(b, CIGI_2BIT_MASK, CIGI_WX_SCOPE_SHIFT);
    p->severity = get(b, CIGI_3BIT_MASK, CIGI_WX_SEVERITY_SHIFT);
    p->air_temp = r_f32(r);
    p->visibility = r_f32(r);
    p->scud_freq = r_f32(r);
    p->coverage = r_f32(r);
    p->base = r_f32(r);
    p->thickness = r_f32(r);
    p->transition = r_f32(r);
    p->wind_h = r_f32(r);
    p->wind_v = r_f32(r);
    p->wind_dir = r_f32(r);
    p->pressure = r_f32(r);
    p->aerosol = r_f32(r);
}

static void d_view_ctrl(cigi_reader_t *r, cigi_view_ctrl_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->view_id = r_u16(r);
    p->group_id = r_u8(r);
    b = r_u8(r);
    p->x_enable = get_flag(b, CIGI_VIEW_X_SHIFT);
    p->y_enable = get_flag(b, CIGI_VIEW_Y_SHIFT);
    p->z_enable = get_flag(b, CIGI_VIEW_Z_SHIFT);
    p->roll_enable = get_flag(b, CIGI_VIEW_ROLL_SHIFT);
    p->pitch_enable = get_flag(b, CIGI_VIEW_PITCH_SHIFT);
    p->yaw_enable = get_flag(b, CIGI_VIEW_YAW_SHIFT);
    p->entity_id = r_u16(r);
    p->x = r_f32(r);
    p->y = r_f32(r);
    p->z = r_f32(r);
    p->roll = r_f32(r);
    p->pitch = r_f32(r);
    p->yaw = r_f32(r);
}

static void d_view_def(cigi_reader_t *r, cigi_view_def_t *p)
{
    uint8_t a, b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->view_id = r_u16(r);
    p->group_id = r_u8(r);
    a = r_u8(r);
    b = r_u8(r);
    p->near_enable = get_flag(a, CIGI_VDEF_NEAR_SHIFT);
    p->far_enable = get_flag(a, CIGI_VDEF_FAR_SHIFT);
    p->left_enable = get_flag(a, CIGI_VDEF_LEFT_SHIFT);
    p->right_enable = get_flag(a, CIGI_VDEF_RIGHT_SHIFT);
    p->top_enable = get_flag(a, CIGI_VDEF_TOP_SHIFT);
    p->bottom_enable = get_flag(a, CIGI_VDEF_BOTTOM_SHIFT);
    p->mirror = get(a, CIGI_2BIT_MASK, CIGI_VDEF_MIRROR_SHIFT);
    p->pixel_replication = get(b, CIGI_3BIT_MASK, CIGI_VDEF_PIXREP_SHIFT);
    p->orthographic = get_flag(b, CIGI_VDEF_PROJ_SHIFT);
    p->reorder = get_flag(b, CIGI_VDEF_REORDER_SHIFT);
    p->view_type = get(b, CIGI_3BIT_MASK, CIGI_VDEF_TYPE_SHIFT);
    r_skip(r, 1u);
    p->near_m = r_f32(r);
    p->far_m = r_f32(r);
    p->left = r_f32(r);
    p->right = r_f32(r);
    p->top = r_f32(r);
    p->bottom = r_f32(r);
}

static void d_hot_req(cigi_reader_t *r, cigi_hot_req_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->hot_id = r_u16(r);
    b = r_u8(r);
    p->request_type = get(b, CIGI_2BIT_MASK, CIGI_HOTQ_TYPE_SHIFT);
    p->coord = get(b, CIGI_FLAG_MASK, CIGI_HOTQ_COORD_SHIFT);
    p->update_period = r_u8(r);
    p->entity_id = r_u16(r);
    p->lat = r_f64(r);
    p->lon = r_f64(r);
    p->alt = r_f64(r);
}

static void d_sof(cigi_reader_t *r, cigi_sof_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_VERSION_OFFSET + 1u);
    p->database = (int8_t)r_u8(r);
    p->ig_status = r_u8(r);
    b = r_u8(r);
    p->ig_mode = get(b, CIGI_2BIT_MASK, CIGI_MODE_SHIFT);
    p->timestamp_valid = get_flag(b, CIGI_TSVALID_SHIFT);
    p->earth_model_host = get_flag(b, CIGI_SOF_ERM_SHIFT);
    p->minor_version = get(b, CIGI_4BIT_MASK, CIGI_MINOR_SHIFT);
    (void)r_u16(r);
    p->ig_frame = r_u32(r);
    p->timestamp = r_u32(r);
    p->last_host_frame = r_u32(r);
    r_skip(r, CIGI_U32_BYTES);
}

static void d_hot_resp(cigi_reader_t *r, cigi_hot_resp_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->hot_id = r_u16(r);
    b = r_u8(r);
    p->valid = get_flag(b, CIGI_HOTR_VALID_SHIFT);
    p->response_type = get(b, CIGI_FLAG_MASK, CIGI_HOTR_TYPE_SHIFT);
    p->host_frame_lsn = get(b, CIGI_4BIT_MASK, CIGI_HOTR_LSN_SHIFT);
    r_skip(r, 1u);
    r_skip(r, CIGI_U16_BYTES);
    p->height = r_f64(r);
}

static void d_hot_xresp(cigi_reader_t *r, cigi_hot_xresp_t *p)
{
    uint8_t b;
    r_skip(r, CIGI_HEADER_BYTES);
    p->hot_id = r_u16(r);
    b = r_u8(r);
    p->valid = get_flag(b, CIGI_HOTR_VALID_SHIFT);
    p->host_frame_lsn = get(b, CIGI_4BIT_MASK, CIGI_HOTR_LSN_SHIFT);
    r_skip(r, 1u);
    r_skip(r, CIGI_U16_BYTES);
    p->hat = r_f64(r);
    p->hot = r_f64(r);
    p->material = r_u32(r);
    p->normal_az = r_f32(r);
    p->normal_el = r_f32(r);
    r_skip(r, CIGI_U32_BYTES);
}

static void d_event(cigi_reader_t *r, cigi_event_t *p)
{
    uint32_t i;
    r_skip(r, CIGI_HEADER_BYTES);
    p->event_id = r_u16(r);
    for (i = 0u; i < CIGI_EVENT_WORDS; i++) {
        p->data[i] = r_u32(r);
    }
}

static void d_coll_seg_def(cigi_reader_t *r, cigi_coll_seg_def_t *p)
{
    r_skip(r, CIGI_HEADER_BYTES);
    p->entity_id = r_u16(r);
    p->segment_id = r_u8(r);
    p->enable = get_flag(r_u8(r), 0u);
    r_skip(r, CIGI_U16_BYTES);
    p->x1 = r_f32(r);
    p->y1 = r_f32(r);
    p->z1 = r_f32(r);
    p->x2 = r_f32(r);
    p->y2 = r_f32(r);
    p->z2 = r_f32(r);
    p->material_mask = r_u32(r);
    r_skip(r, CIGI_U32_BYTES);
}

static void d_coll_seg_notif(cigi_reader_t *r, cigi_coll_seg_notif_t *p)
{
    r_skip(r, CIGI_HEADER_BYTES);
    p->entity_id = r_u16(r);
    p->segment_id = r_u8(r);
    p->entity_hit = get_flag(r_u8(r), 0u);
    p->contacted_id = r_u16(r);
    p->material = r_u32(r);
    p->distance = r_f32(r);
}

cigi_status_t cigi_reader_next(cigi_reader_t *r, cigi_packet_t *p)
{
    size_t start = r->pos;
    uint8_t expected;
    memset(p, 0, sizeof(*p));
    if (r->pos >= r->len) {
        return CIGI_END;
    }
    if (r->len - r->pos < CIGI_HEADER_BYTES) {
        r->pos = r->len;
        return CIGI_E_SHORT;
    }
    p->id = r->msg[r->pos];
    p->size = r->msg[r->pos + 1u];
    expected = cigi_packet_size(p->id);
    if ((p->size < CIGI_HEADER_BYTES) || ((expected != 0u) && (p->size != expected))) {
        r->pos = r->len;
        return CIGI_E_SIZE;
    }
    if (r->len - r->pos < p->size) {
        r->pos = r->len;
        return CIGI_E_SHORT;
    }
    p->known = true;
    switch (p->id) {
    case CIGI_ID_IG_CTRL:
        d_ig_ctrl(r, &p->u.ig_ctrl);
        break;
    case CIGI_ID_ENTITY_CTRL:
        d_entity(r, &p->u.entity);
        break;
    case CIGI_ID_COMPONENT_CTRL:
        d_component(r, &p->u.component);
        break;
    case CIGI_ID_ARTPART_CTRL:
        d_artpart(r, &p->u.artpart);
        break;
    case CIGI_ID_RATE_CTRL:
        d_rate(r, &p->u.rate);
        break;
    case CIGI_ID_CELESTIAL_CTRL:
        d_celestial(r, &p->u.celestial);
        break;
    case CIGI_ID_ATMOS_CTRL:
        d_atmos(r, &p->u.atmos);
        break;
    case CIGI_ID_WEATHER_CTRL:
        d_weather(r, &p->u.weather);
        break;
    case CIGI_ID_VIEW_CTRL:
        d_view_ctrl(r, &p->u.view_ctrl);
        break;
    case CIGI_ID_VIEW_DEF:
        d_view_def(r, &p->u.view_def);
        break;
    case CIGI_ID_HOT_REQ:
        d_hot_req(r, &p->u.hot_req);
        break;
    case CIGI_ID_SOF:
        d_sof(r, &p->u.sof);
        break;
    case CIGI_ID_HOT_RESP:
        d_hot_resp(r, &p->u.hot_resp);
        break;
    case CIGI_ID_HOT_XRESP:
        d_hot_xresp(r, &p->u.hot_xresp);
        break;
    case CIGI_ID_EVENT:
        d_event(r, &p->u.event);
        break;
    case CIGI_ID_COLL_SEG_DEF:
        d_coll_seg_def(r, &p->u.coll_def);
        break;
    case CIGI_ID_COLL_SEG_NOTIF:
        d_coll_seg_notif(r, &p->u.coll_notif);
        break;
    default:
        p->known = false;
        break;
    }
    r->pos = start + p->size;
    return CIGI_OK;
}
