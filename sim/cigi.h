/**
 * @file cigi.h
 * @brief Encoder and decoder for the subset of CIGI 3.3 (Common Image Generator Interface,
 *        SISO) used between the simulator and the image generator. Clean-room implementation
 *        from the published ICD; the subset, units and rates are in docs/icd/cigi-ig.md.
 *
 * Every field is written byte by byte in big-endian (network) order, with the byte-swap magic
 * number 8000h in the first packet. The decoder reads either byte order: a message whose magic
 * number reads 0080h came from a little-endian sender and is decoded swapped.
 *
 * Test equipment: not airborne software.
 */
#ifndef SIM_CIGI_H
#define SIM_CIGI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cigi_params.h"

/** Result of an encoder or decoder call. Each failure has its own code and text. */
typedef enum {
    CIGI_OK = 0,      /**< Done. */
    CIGI_END,         /**< No more packets in the message. */
    CIGI_E_SHORT,     /**< The message ends inside a packet header or inside a packet. */
    CIGI_E_SIZE,      /**< A packet's size field is wrong for its identifier (or below 2). */
    CIGI_E_FIRST,     /**< The first packet is neither IG Control nor Start of Frame. */
    CIGI_E_VERSION,   /**< The major version is not 3. */
    CIGI_E_MAGIC,     /**< The byte-swap magic number is neither 8000h nor 0080h. */
    CIGI_E_OVERFLOW   /**< The encoder's buffer has no room for the packet. */
} cigi_status_t;

/** IG Control (host to IG, first packet of every host message). */
typedef struct {
    int8_t database;          /**< Database Number (0 = no load). */
    uint8_t ig_mode;          /**< CIGI_IG_MODE_*. */
    bool timestamp_valid;     /**< Timestamp holds a valid value. */
    bool extrapolation;       /**< Extrapolation/Interpolation Enable. */
    uint8_t minor_version;    /**< Minor version (decoded; the encoder writes CIGI_MINOR_VERSION). */
    uint32_t host_frame;      /**< Host Frame Number. */
    uint32_t timestamp;       /**< 10 us ticks. */
    uint32_t last_ig_frame;   /**< IG Frame Number of the last Start of Frame received. */
} cigi_ig_ctrl_t;

/** Entity Control. Top-level entity: geodetic position, attitude from local north-east-down. */
typedef struct {
    uint16_t entity_id;
    uint8_t state;            /**< CIGI_ENTITY_*. */
    bool attach, collision, inherit_alpha;
    uint8_t clamp;            /**< Ground/Ocean Clamp (0 none). */
    bool anim_dir, anim_loop;
    uint8_t anim_state;
    bool extrapolation;       /**< Linear Extrapolation/Interpolation Enable. */
    uint8_t alpha;            /**< 0 transparent .. 255 opaque. */
    uint16_t entity_type;
    uint16_t parent_id;
    float roll, pitch, yaw;   /**< deg. */
    double lat, lon, alt;     /**< deg, deg, m above mean sea level (or offsets, m, for children). */
} cigi_entity_ctrl_t;

/** Component Control. */
typedef struct {
    uint16_t component_id;
    uint16_t instance_id;
    uint8_t component_class;  /**< CIGI_CLASS_*. */
    uint8_t component_state;
    uint32_t data[CIGI_COMPONENT_WORDS];
} cigi_component_ctrl_t;

/** Articulated Part Control. */
typedef struct {
    uint16_t entity_id;
    uint8_t part_id;
    bool part_enable, x_enable, y_enable, z_enable, roll_enable, pitch_enable, yaw_enable;
    float x, y, z;            /**< m. */
    float roll, pitch, yaw;   /**< deg. */
} cigi_artpart_ctrl_t;

/** Rate Control. */
typedef struct {
    uint16_t entity_id;
    uint8_t part_id;
    bool apply_to_part;
    bool local;               /**< Coordinate System: false = world/parent, true = local. */
    float x_rate, y_rate, z_rate;            /**< m/s. */
    float roll_rate, pitch_rate, yaw_rate;   /**< deg/s. */
} cigi_rate_ctrl_t;

/** Celestial Sphere Control. Hour and Minute are UTC. */
typedef struct {
    uint8_t hour, minute;
    bool ephemeris, sun, moon, stars, date_valid;
    uint32_t date;            /**< MMDDYYYY as a number. */
    float star_intensity;     /**< %. */
} cigi_celestial_ctrl_t;

/** Atmosphere Control. */
typedef struct {
    bool model_enable;
    uint8_t humidity;         /**< %. */
    float air_temp;           /**< deg C. */
    float visibility;         /**< m. */
    float wind_h, wind_v;     /**< m/s (vertical positive up). */
    float wind_dir;           /**< deg true, the direction the wind blows from. */
    float pressure;           /**< hPa. */
} cigi_atmos_ctrl_t;

/** Weather Control. */
typedef struct {
    uint16_t region_id;       /**< Entity ID / Region ID. */
    uint8_t layer_id;         /**< CIGI_LAYER_*. */
    uint8_t humidity;         /**< %. */
    bool enable, scud, random_winds, lightning;
    uint8_t cloud_type;       /**< CIGI_CLOUD_*. */
    uint8_t scope;            /**< CIGI_SCOPE_*. */
    uint8_t severity;         /**< 0..5. */
    float air_temp;           /**< deg C. */
    float visibility;         /**< m. */
    float scud_freq;          /**< %. */
    float coverage;           /**< %. */
    float base;               /**< m above mean sea level. */
    float thickness;          /**< m. */
    float transition;         /**< m. */
    float wind_h, wind_v;     /**< m/s. */
    float wind_dir;           /**< deg, from. */
    float pressure;           /**< hPa. */
    float aerosol;            /**< g/m^3. */
} cigi_weather_ctrl_t;

/** View Control. */
typedef struct {
    uint16_t view_id;
    uint8_t group_id;
    bool x_enable, y_enable, z_enable, roll_enable, pitch_enable, yaw_enable;
    uint16_t entity_id;
    float x, y, z;            /**< m, entity body axes (x forward, y right, z down). */
    float roll, pitch, yaw;   /**< deg. */
} cigi_view_ctrl_t;

/** View Definition. */
typedef struct {
    uint16_t view_id;
    uint8_t group_id;
    bool near_enable, far_enable, left_enable, right_enable, top_enable, bottom_enable;
    uint8_t mirror;
    uint8_t pixel_replication;
    bool orthographic;        /**< Projection Type. */
    bool reorder;
    uint8_t view_type;
    float near_m, far_m;      /**< m. */
    float left, right, top, bottom; /**< deg (left and bottom negative). */
} cigi_view_def_t;

/** HAT/HOT Request. */
typedef struct {
    uint16_t hot_id;
    uint8_t request_type;     /**< CIGI_HOT_TYPE_*. */
    uint8_t coord;            /**< CIGI_HOT_COORD_*. */
    uint8_t update_period;    /**< 0 = one response. */
    uint16_t entity_id;
    double lat, lon, alt;     /**< deg, deg, m above mean sea level (or entity offsets, m). */
} cigi_hot_req_t;

/** Start of Frame (IG to host, first packet of every IG message). */
typedef struct {
    int8_t database;
    uint8_t ig_status;
    uint8_t ig_mode;
    bool timestamp_valid;
    bool earth_model_host;    /**< Earth Reference Model: false = WGS84. */
    uint8_t minor_version;
    uint32_t ig_frame;
    uint32_t timestamp;       /**< 10 us ticks. */
    uint32_t last_host_frame;
} cigi_sof_t;

/** HAT/HOT Response. */
typedef struct {
    uint16_t hot_id;
    bool valid;
    uint8_t response_type;    /**< 0 HAT or CIGI_HOT_TYPE_HOT. */
    uint8_t host_frame_lsn;
    double height;            /**< m (HOT: terrain above mean sea level). */
} cigi_hot_resp_t;

/** HAT/HOT Extended Response. */
typedef struct {
    uint16_t hot_id;
    bool valid;
    uint8_t host_frame_lsn;
    double hat, hot;          /**< m. */
    uint32_t material;
    float normal_az, normal_el; /**< deg. */
} cigi_hot_xresp_t;

/** Collision Detection Segment Definition (host to IG): a line on an entity the IG tests against
    its scenery. Body axes of the entity: x forward, y right, z down, m. */
typedef struct {
    uint16_t entity_id;
    uint8_t segment_id;
    bool enable;              /**< Segment Enable. */
    float x1, y1, z1;         /**< Start of the segment, m. */
    float x2, y2, z2;         /**< End of the segment, m. */
    uint32_t material_mask;   /**< Materials the segment is tested against (bit mask). */
} cigi_coll_seg_def_t;

/** Collision Detection Segment Notification (IG to host): a segment touches something. */
typedef struct {
    uint16_t entity_id;
    uint8_t segment_id;
    bool entity_hit;          /**< Collision Type: false = non-entity (the scenery), true = an entity. */
    uint16_t contacted_id;    /**< Contacted Entity ID (when entity_hit). */
    uint32_t material;        /**< Material Code of the surface touched. */
    float distance;           /**< Intersection Distance from the segment's start, m. */
} cigi_coll_seg_notif_t;

/** Event Notification (IG to host): an event of the IG with three data words. */
typedef struct {
    uint16_t event_id;
    uint32_t data[CIGI_EVENT_WORDS];
} cigi_event_t;

/** One decoded packet. known is false for packets outside the subset (skipped by size). */
typedef struct {
    uint8_t id;
    uint8_t size;
    bool known;
    union {
        cigi_ig_ctrl_t ig_ctrl;
        cigi_entity_ctrl_t entity;
        cigi_component_ctrl_t component;
        cigi_artpart_ctrl_t artpart;
        cigi_rate_ctrl_t rate;
        cigi_celestial_ctrl_t celestial;
        cigi_atmos_ctrl_t atmos;
        cigi_weather_ctrl_t weather;
        cigi_view_ctrl_t view_ctrl;
        cigi_view_def_t view_def;
        cigi_hot_req_t hot_req;
        cigi_coll_seg_def_t coll_def;
        cigi_coll_seg_notif_t coll_notif;
        cigi_sof_t sof;
        cigi_hot_resp_t hot_resp;
        cigi_hot_xresp_t hot_xresp;
        cigi_event_t event;
    } u;
} cigi_packet_t;

/** Message being written. */
typedef struct {
    uint8_t *buf;
    size_t cap;
    size_t len;
    bool overflow;            /**< A packet did not fit (it was not written). */
} cigi_writer_t;

/** Message being read. */
typedef struct {
    const uint8_t *msg;
    size_t len;
    size_t pos;
    bool little_endian;       /**< The sender wrote little-endian fields. */
} cigi_reader_t;

/** Text of a status code (for the event log). */
const char *cigi_status_text(cigi_status_t s);
/** Expected size of a packet of the subset, or 0 for an identifier outside the subset. */
uint8_t cigi_packet_size(uint8_t id);

void cigi_writer_init(cigi_writer_t *w, uint8_t *buf, size_t cap);
/* Each encoder writes one whole packet, or nothing and CIGI_E_OVERFLOW when it does not fit. */
cigi_status_t cigi_put_ig_ctrl(cigi_writer_t *w, const cigi_ig_ctrl_t *p);
cigi_status_t cigi_put_entity_ctrl(cigi_writer_t *w, const cigi_entity_ctrl_t *p);
cigi_status_t cigi_put_component_ctrl(cigi_writer_t *w, const cigi_component_ctrl_t *p);
cigi_status_t cigi_put_artpart_ctrl(cigi_writer_t *w, const cigi_artpart_ctrl_t *p);
cigi_status_t cigi_put_rate_ctrl(cigi_writer_t *w, const cigi_rate_ctrl_t *p);
cigi_status_t cigi_put_celestial_ctrl(cigi_writer_t *w, const cigi_celestial_ctrl_t *p);
cigi_status_t cigi_put_atmos_ctrl(cigi_writer_t *w, const cigi_atmos_ctrl_t *p);
cigi_status_t cigi_put_weather_ctrl(cigi_writer_t *w, const cigi_weather_ctrl_t *p);
cigi_status_t cigi_put_view_ctrl(cigi_writer_t *w, const cigi_view_ctrl_t *p);
cigi_status_t cigi_put_view_def(cigi_writer_t *w, const cigi_view_def_t *p);
cigi_status_t cigi_put_hot_req(cigi_writer_t *w, const cigi_hot_req_t *p);
cigi_status_t cigi_put_sof(cigi_writer_t *w, const cigi_sof_t *p);
cigi_status_t cigi_put_hot_resp(cigi_writer_t *w, const cigi_hot_resp_t *p);
cigi_status_t cigi_put_hot_xresp(cigi_writer_t *w, const cigi_hot_xresp_t *p);
cigi_status_t cigi_put_event(cigi_writer_t *w, const cigi_event_t *p);
cigi_status_t cigi_put_coll_seg_def(cigi_writer_t *w, const cigi_coll_seg_def_t *p);
cigi_status_t cigi_put_coll_seg_notif(cigi_writer_t *w, const cigi_coll_seg_notif_t *p);

/** Component data word holding an IEEE-754 single. */
uint32_t cigi_word_from_float(float v);
float cigi_float_from_word(uint32_t w);
/** Two component data words holding an IEEE-754 double (hi = most significant 32 bits). */
void cigi_words_from_double(double v, uint32_t *hi, uint32_t *lo);
double cigi_double_from_words(uint32_t hi, uint32_t lo);

/**
 * Start reading a message: checks that the first packet is IG Control or Start of Frame, its
 * size, the major version and the magic number, and finds the sender's byte order.
 */
cigi_status_t cigi_reader_begin(cigi_reader_t *r, const uint8_t *msg, size_t len);
/** Decode the next packet: CIGI_OK, CIGI_END after the last one, or a CIGI_E_* failure. */
cigi_status_t cigi_reader_next(cigi_reader_t *r, cigi_packet_t *p);

#endif /* SIM_CIGI_H */
