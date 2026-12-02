/**
 * @file cam_stream.h
 * @brief The live camera picture for the ground station's camera window: binary WebSocket
 *        messages to the clients that asked for them with `cam watch on` (test equipment).
 *
 * Message (docs/icd/ground-station-protocol.md, section "Camera"): CAM_STREAM_HEAD bytes, then
 * width x height grey levels, row 0 at the top. Multi-byte fields are little-endian.
 *
 *     offset  size  field
 *          0     4  "AZCM"
 *          4     1  layout version (CAM_STREAM_VERSION)
 *          5     1  camera: 0 left, 1 right
 *          6     1  flags: CAM_STREAM_F_VALID (bit 0) the camera delivered a picture,
 *                   CAM_STREAM_F_ON (bit 1) the cameras are on
 *          7     1  injected failure of the camera: 0 none, 1 fail, 2 freeze, 3 blind, 4 shift
 *          8     4  frame counter
 *         12     4  simulation time of the exposure, ms
 *         16     2  width, px
 *         18     2  height, px
 *         20     4  exposure time, us
 *         24     2  analogue gain x 100
 *         26     1  mean grey level
 *         27     5  0
 */
#ifndef SIM_CAM_STREAM_H
#define SIM_CAM_STREAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "world.h"

/** `cam watch on|off` from a client; false when the word is neither or no place is left. */
bool cam_stream_watch(int client, const char *arg);
/** Send the left picture of a new frame to the watching clients; call from the main loop. */
void cam_stream_poll(const world_t *w);
/** Clients watching now. */
int cam_stream_watchers(void);
/** Write the message of one camera's picture of a frame into out (CAM_STREAM_HEAD + CAM_W x
    CAM_H bytes); returns its length, 0 when size is too small. */
size_t cam_stream_pack(const world_t *w, const cam_frame_t *f, int eye, uint8_t *out, size_t size);

#endif /* SIM_CAM_STREAM_H */
