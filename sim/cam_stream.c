/**
 * @file cam_stream.c
 * @brief The live camera picture for the ground station (cam_stream.h). Test-equipment
 *        requirements TE-CAM-*: docs/design/camera.md.
 */
#include "cam_stream.h"

#include <limits.h>
#include <string.h>

#include "phys_params.h"
#include "server.h"

/** Offsets of the message fields (cam_stream.h). */
enum {
    CS_MAGIC = 0,
    CS_VERSION = CS_MAGIC + sizeof(uint32_t),
    CS_EYE,
    CS_FLAGS,
    CS_FAULT,
    CS_SEQ,
    CS_T_MS = CS_SEQ + sizeof(uint32_t),
    CS_W = CS_T_MS + sizeof(uint32_t),
    CS_H = CS_W + sizeof(uint16_t),
    CS_EXP_US = CS_H + sizeof(uint16_t),
    CS_GAIN = CS_EXP_US + sizeof(uint32_t),
    CS_MEAN = CS_GAIN + sizeof(uint16_t)
};

/** A client that watches the picture. */
typedef struct {
    int client;    /**< Its slot of the server. */
    uint32_t id;   /**< Its connection (server_client_id); 0: place free. */
} watcher_t;

static watcher_t g_watch[CAM_STREAM_WATCHERS]; /**< The watching clients. */
static uint32_t g_sent_seq;                    /**< Frame last sent. */
static uint8_t g_msg[CAM_STREAM_HEAD + CAM_W * CAM_H]; /**< The message in work. */

/** TE-CAM-L64: put_le shall write an unsigned number of n bytes, least significant byte first. */
static void put_le(uint8_t *p, uint32_t v, size_t n)
{
    size_t i;
    for (i = 0u; i < n; i++) p[i] = (uint8_t)(v >> (CHAR_BIT * i));
}

/** TE-CAM-L65: cam_stream_pack shall write the picture message of one camera of a frame (the
    layout of cam_stream.h), and return 0 when it does not fit. */
size_t cam_stream_pack(const world_t *w, const cam_frame_t *f, int eye, uint8_t *out, size_t size)
{
    const size_t len = (size_t)CAM_STREAM_HEAD + (size_t)(CAM_W * CAM_H);
    const double t_ms = (double)f->t_us / (double)PHYS_US_PER_MS - (double)w->epoch_ms;
    const double gain = (double)f->gain * PHYS_PERCENT;
    if (size < len || eye < 0 || eye >= CAM_EYES) return 0u;
    memset(out, 0, (size_t)CAM_STREAM_HEAD);
    memcpy(out + CS_MAGIC, CAM_STREAM_MAGIC, sizeof(uint32_t));
    out[CS_VERSION] = (uint8_t)CAM_STREAM_VERSION;
    out[CS_EYE] = (uint8_t)eye;
    out[CS_FLAGS] = (uint8_t)(((f->seq > 0u && f->valid[eye]) ? CAM_STREAM_F_VALID : 0) | (w->cam.on ? CAM_STREAM_F_ON : 0));
    out[CS_FAULT] = w->cam.fault[eye];
    put_le(out + CS_SEQ, f->seq, sizeof(uint32_t));
    put_le(out + CS_T_MS, (t_ms > 0.0) ? (uint32_t)t_ms : 0u, sizeof(uint32_t));
    put_le(out + CS_W, (uint32_t)CAM_W, sizeof(uint16_t));
    put_le(out + CS_H, (uint32_t)CAM_H, sizeof(uint16_t));
    put_le(out + CS_EXP_US, (uint32_t)((double)f->exp_ms * (double)PHYS_US_PER_MS), sizeof(uint32_t));
    put_le(out + CS_GAIN, (gain < (double)UINT16_MAX) ? (uint32_t)gain : (uint32_t)UINT16_MAX, sizeof(uint16_t));
    out[CS_MEAN] = (uint8_t)f->mean[eye];
    memcpy(out + CAM_STREAM_HEAD, f->px[eye], (size_t)(CAM_W * CAM_H));
    return len;
}

/** TE-CAM-L66: cam_stream_watch shall add the client's connection to the watchers for `on` (once)
    and remove it for `off`; false for another word or when CAM_STREAM_WATCHERS already watch. */
bool cam_stream_watch(int client, const char *arg)
{
    const uint32_t id = server_client_id(client);
    const bool on = strcmp(arg, "on") == 0;
    int i, free_at = -1;
    if (!on && strcmp(arg, "off") != 0) return false;
    for (i = 0; i < CAM_STREAM_WATCHERS; i++) {
        if (g_watch[i].id != 0u && g_watch[i].client == client && g_watch[i].id == id) {
            if (!on) g_watch[i].id = 0u;
            return true;
        }
        if (g_watch[i].id == 0u && free_at < 0) free_at = i;
    }
    if (!on) return true;
    if (id == 0u || free_at < 0) return false;
    g_watch[free_at].client = client;
    g_watch[free_at].id = id;
    g_sent_seq = 0u; /* the new watcher gets the present picture at once */
    return true;
}

/** TE-CAM-L67: cam_stream_watchers shall drop the watchers whose connection has closed and return
    how many are left. */
int cam_stream_watchers(void)
{
    int i, n = 0;
    for (i = 0; i < CAM_STREAM_WATCHERS; i++) {
        if (g_watch[i].id == 0u) continue;
        if (server_client_id(g_watch[i].client) != g_watch[i].id) g_watch[i].id = 0u;
        else n++;
    }
    return n;
}

/** TE-CAM-L68: cam_stream_poll shall send the left picture of a frame not sent yet to every
    watcher, leaving out a watcher with more than CAM_STREAM_BACKLOG unsent bytes (a page that
    draws slower than the cameras skips pictures instead of falling behind). */
void cam_stream_poll(const world_t *w)
{
    const cam_frame_t *f = sim_camera_frame(w);
    size_t len;
    int i;
    if (f->seq == g_sent_seq || cam_stream_watchers() == 0) return;
    g_sent_seq = f->seq;
    len = cam_stream_pack(w, f, CAM_LEFT, g_msg, sizeof(g_msg));
    for (i = 0; len > 0u && i < CAM_STREAM_WATCHERS; i++) {
        if (g_watch[i].id != 0u && server_backlog(g_watch[i].client) <= CAM_STREAM_BACKLOG) {
            (void)server_send_binary(g_watch[i].client, g_msg, len);
        }
    }
}
