/**
 * @file camera.h
 * @brief Forward-looking stereo camera pair of the aircraft and its software renderer: what the
 *        vision computer sees (docs/design/camera.md). Test equipment, not airborne software.
 *
 * Two monochrome global-shutter cameras, CAM_BASELINE_M apart under the nose, exposed together
 * every CAM_PERIOD_STEPS simulation steps. The picture is drawn from what the simulator knows and
 * nothing else: the terrain grid (or flat ground), the obstacles of sim/obstacles.h (the hidden
 * ones included), the sky with its cloud layer and the sun, seen through the weather (visibility,
 * rain, cloud, time of day) and through the lens and the sensor (distortion, vignetting, exposure,
 * noise, 8 bits). No map or satellite imagery is used and no graphics hardware: the renderer is
 * plain C and gives the same picture on every computer.
 *
 * The scene is latched at the exposure (cam_scene_t); the picture is then drawn over the following
 * steps, CAM_ROWS_PER_STEP rows at a time, and delivered CAM_LATENCY_STEPS after the exposure (the
 * read-out and transfer time of a real camera), so that no simulation step is stretched.
 *
 * Commands (docs/icd/ground-station-protocol.md, section "Camera"):
 *
 *     cam on|off
 *     cam fault left|right|both none|fail|freeze|blind|shift
 *     cam noise <scale 0..10>
 *     cam watch on|off      (ground station only: the live picture, sim/cam_stream.h)
 */
#ifndef SIM_CAMERA_H
#define SIM_CAMERA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "camera_params.h"
#include "heli.h"
#include "obstacles.h"

struct world_s;

/** The two cameras. */
enum { CAM_LEFT = 0, CAM_RIGHT, CAM_EYES };

/** Injected camera failures (`cam fault`). */
typedef enum {
    CAM_FAULT_NONE = 0, /**< Healthy. */
    CAM_FAULT_FAIL,     /**< No picture: the camera sends nothing (its valid flag is false). */
    CAM_FAULT_FREEZE,   /**< The last picture is sent again and again, the frame counter running. */
    CAM_FAULT_BLIND,    /**< Flooded with stray light (fouled or dazzled lens): almost no contrast. */
    CAM_FAULT_SHIFT,    /**< Knocked out of alignment by CAM_SHIFT_DEG: the calibration no longer fits. */
    CAM_FAULT_COUNT
} cam_fault_t;

/** Rows of rays the renderer holds: the row above the one in work, that row, the row below. */
enum { CAM_RAY_UP = 0, CAM_RAY_MID, CAM_RAY_DOWN, CAM_RAY_ROWS };

/** What a pixel shows (truth map of the renderer). */
enum {
    CAM_ID_SKY = 0,     /**< Sky or cloud. */
    CAM_ID_GROUND,      /**< Terrain. */
    CAM_ID_OBST         /**< CAM_ID_OBST + i: obstacle i of the latched scene. */
};

/** Lens and mounting of one camera as built: also the calibration record of the vision computer. */
typedef struct {
    double fx, fy;        /**< Focal lengths, px. */
    double cx, cy;        /**< Principal point, px (pixel centres at whole numbers). */
    double k1, k2;        /**< Radial distortion (Brown-Conrady), on the squared and fourth-power radius. */
    double p1, p2;        /**< Tangential distortion. */
    double pos[AX_N];     /**< Position in body axes from the reference point, m. */
    double rot[AX_N];     /**< Rotation vector from the nominal camera axes to the real ones, in camera
                               axes (x right, y down, z forward), rad. */
} cam_lens_t;

/** Where one camera is and how it is turned at an exposure. */
typedef struct {
    double pos[AX_N];        /**< North, east, down, m. */
    double r[AX_N][AX_N];    /**< r[i][j]: component i (north, east, down) of camera axis j (x right,
                                  y down, z forward). */
} cam_view_t;

/** The scene at one exposure: everything the picture depends on. */
typedef struct {
    cam_view_t view[CAM_EYES];        /**< The two cameras. */
    cam_lens_t lens[CAM_EYES];        /**< Their lenses. */
    sim_obst_t obst[HAL_OBST_MAX];    /**< Obstacles of the world, the hidden ones included. */
    uint8_t n_obst;                   /**< Obstacles used. */
    double sun[AX_N];                 /**< Unit vector to the sun: north, east, down. */
    double sun_el;                    /**< Sun elevation, rad. */
    double illum;                     /**< Light on the ground relative to a clear noon (1). */
    double direct;                    /**< Share of that light that comes straight from the sun. */
    double sigma;                     /**< Extinction of the air, 1/m (visibility, rain, cloud). */
    double cover;                     /**< Cloud cover 0..1. */
    double cloud_h;                   /**< Cloud base above the origin's elevation, m. */
    bool deck;                        /**< The cloud layer is above the cameras and drawn. */
    double rain;                      /**< Rain 0..1. */
    double sky_hor, sky_zen;          /**< Sky radiance at the horizon and overhead (1: a white
                                           surface lying in the light on the ground). */
    double cloud_l;                   /**< Radiance of the cloud base. */
} cam_scene_t;

/** One surface in front of a pixel. */
typedef struct {
    float t;        /**< Distance along the optical axis, m. */
    float cov;      /**< Share of the pixel it covers, 0..1. */
    float a, b;     /**< Where on the surface, m (texture coordinates). */
    float lit;      /**< Light falling on it (1: as on the ground). */
    float inc;      /**< Cosine of the angle between the line of sight and its normal, 0..1. */
    uint8_t ob;     /**< Obstacle index + 1 (0: none). */
    uint8_t face;   /**< Face of the obstacle (texture offset). */
} cam_hit_t;

/** One obstacle surface in a pixel, ready to be laid over what is behind it. */
typedef struct {
    float t;        /**< Distance along the optical axis, m. */
    float cov;      /**< Share of the pixel it covers, 0..1. */
    float rad;      /**< Its radiance, seen through the air. */
    uint8_t ob;     /**< Obstacle index + 1 (0: none). */
} cam_layer_t;

/** One obstacle as one camera sees it in one frame. */
typedef struct {
    float o[AX_N];       /**< Camera position in the obstacle's axes: along, across, up from its centre
                              on the origin's level, m. */
    int x0, x1, y0, y1;  /**< Pixels that may show it (x1 < x0: not in the picture). */
    int c_row;           /**< Row drawn last. */
    bool c_on;           /**< It was met at pixel centres of that row. */
    int c_first, c_last; /**< First and last of those pixels. */
    int p_row;           /**< Row whose lower border was searched last. */
    bool p_on;           /**< It was met on that row's lower border. */
    float pa, pb;        /**< Stretch of that border it was met on, px. */
    bool fine;           /**< It may be thinner than a pixel: searched at CAM_FINE_SUB positions per pixel. */
} cam_obst_view_t;

/** Working data of the renderer for one camera and one frame. */
typedef struct {
    int eye;                            /**< CAM_LEFT or CAM_RIGHT. */
    float x[AX_N], y[AX_N], z[AX_N];    /**< Camera axes: north, east, down components. */
    float alt;                          /**< Camera height above the origin's elevation, m. */
    float tex_n, tex_e;                 /**< Camera north and east inside the fine texture's period, m. */
    float mac_n, mac_e;                 /**< The same inside the coarse texture's period, m. */
    float cld_n, cld_e;                 /**< The same inside the cloud texture's period, m. */
    float inv_f;                        /**< 1 / focal length: the angle one pixel covers, rad. */
    float sigma;                        /**< Extinction of the air, 1/m. */
    float sky_hor, sky_zen, cloud_l;    /**< Sky and cloud radiances of the scene. */
    float cloud_thr;                    /**< Texture value above which the cloud layer is cloud. */
    float cloud_up;                     /**< Height of the cloud base above the camera, m. */
    bool deck;                          /**< The cloud layer is drawn. */
    float sun[AX_N];                    /**< Unit vector to the sun: north, east, down. */
    float sun_sin;                      /**< Sine of the sun's elevation, not below CAM_SUN_SIN_MIN. */
    float direct;                       /**< Share of the light that comes straight from the sun. */
    bool glare;                         /**< The sun shines into the lens. */
    bool terrain;                       /**< The ground is the terrain map below (false: flat at ground). */
    float ground;                       /**< Flat ground height above the origin's elevation, m. */
    float fwd[AX_H], right[AX_H];       /**< Level axes of the terrain map: forward and right (north, east). */
    float u0, v0;                       /**< Tangents of the map's first column and first row. */
    float inv_du, inv_dv;               /**< Columns and rows per unit tangent. */
    int nu, nv;                         /**< Columns and rows in use. */
    float q[CAM_LVL_NU * CAM_LVL_NV];   /**< 1 / forward distance to the terrain, 1/m (0: sky), row-major. */
    float vh[CAM_LVL_NU];               /**< Tangent of the skyline in each column. */
    float qh[CAM_LVL_NU];               /**< 1 / forward distance of the skyline in each column, 1/m. */
    cam_obst_view_t ob[HAL_OBST_MAX];   /**< The obstacles as this camera sees them. */
    float rn[CAM_RAY_ROWS][CAM_W + 1];  /**< Rows above, in work and below: north component of each pixel's ray. */
    float re[CAM_RAY_ROWS][CAM_W + 1];  /**< Their east components. */
    float rd[CAM_RAY_ROWS][CAM_W + 1];  /**< Their down components. */
    float tg[CAM_W];                    /**< Row in work: distance to the ground along the optical axis, m. */
    float cg[CAM_W];                    /**< Row in work: share of the pixel below the skyline. */
    cam_layer_t lay[CAM_LAYERS][CAM_W]; /**< Row in work: the nearest obstacle surfaces of each pixel. */
    cam_hit_t span[CAM_W];              /**< Row in work: one obstacle's surface at each pixel centre. */
} cam_ctx_t;

/** One stereo frame as the cameras deliver it. */
typedef struct {
    uint32_t seq;                       /**< Frame counter (1 and up; 0: no frame yet). */
    uint64_t t_us;                      /**< Simulation time of the exposure, us. */
    bool valid[CAM_EYES];               /**< The camera delivered a picture. */
    float exp_ms;                       /**< Exposure time, ms. */
    float gain;                         /**< Analogue gain. */
    float mean[CAM_EYES];               /**< Mean grey level of each picture, 0..255. */
    uint8_t px[CAM_EYES][CAM_W * CAM_H]; /**< Grey levels, row-major, row 0 at the top. */
    cam_view_t view[CAM_EYES];          /**< Truth: the cameras at the exposure (for evaluation only;
                                             the vision computer is not given it). */
} cam_frame_t;

/** The camera pair. */
typedef struct {
    bool on;                            /**< Powered. */
    uint8_t fault[CAM_EYES];            /**< cam_fault_t of each camera. */
    double noise;                       /**< Scale of the sensor noise (1: nominal, 0: none). */
    bool busy;                          /**< A frame is being drawn. */
    uint32_t phase;                     /**< Steps since its exposure. */
    uint32_t unit;                      /**< Next piece of work of the frame being drawn. */
    cam_scene_t scene;                  /**< Its latched scene. */
    cam_ctx_t ctx;                      /**< Renderer working data (one camera at a time). */
    cam_frame_t frame[CAM_BUFFERS];     /**< Delivered frame and frame in work. */
    uint8_t cur;                        /**< Index of the delivered frame. */
    uint32_t seq;                       /**< Frames exposed since power-on. */
    double ev;                          /**< Exposure setting: log2 of exposure time x gain relative to
                                             CAM_EXP_MIN_MS at gain 1. */
    bool ev_set;                        /**< ev holds a metered value. */
    uint32_t rng;                       /**< Pixel noise generator of the frame in work. */
    double sum_dn;                      /**< Sum of the grey levels of the picture in work. */
    float sig[CAM_DN_LEVELS];           /**< Noise of each grey level at the present exposure, grey levels. */
    float dn_gain;                      /**< Grey levels per unit radiance at the present exposure. */
    double work_ms;                     /**< Processor time spent on the frame in work, ms (status only). */
    double frame_ms;                    /**< Processor time the last frame took, ms (status only). */
    double slice_ms;                    /**< Longest piece of work of the last frame, ms (status only). */
    double slice_max;                   /**< Longest piece of work of the frame in work, ms. */
} sim_camera_t;

/** Camera off, no failure, nominal noise. */
void sim_camera_init(sim_camera_t *c);
/** A new start: the frame in work is dropped and the frame counter starts again. */
void sim_camera_restart(struct world_s *w);
/** Every simulation step: expose, draw a piece of the frame in work, deliver. */
void sim_camera_step(struct world_s *w);
/** Execute a `cam` command (tok[0] is "cam"); false when it is refused (nothing changed). */
bool sim_camera_command(struct world_s *w, char **tok, int n);
/** Remove the injected camera failures (`fault clear`). */
void sim_camera_fault_clear(struct world_s *w);
/** The latest delivered frame (seq 0: none yet). */
const cam_frame_t *sim_camera_frame(const struct world_s *w);
/** Expose and draw a whole frame now, and deliver it (tests and tools: no latency). depth and id,
    when not NULL, receive for each camera the distance along the optical axis (m, CAM_T_SKY for
    the sky) and what each pixel shows (CAM_ID_*), CAM_W x CAM_H each. */
void sim_camera_capture(struct world_s *w, float *depth[CAM_EYES], uint8_t *id[CAM_EYES]);
/** The lens and mounting of a camera as built (the calibration data). */
void sim_camera_lens(int eye, cam_lens_t *lens);
/** Write the "camera" JSON object of the status message; returns its length. */
size_t sim_camera_json(const struct world_s *w, char *out, size_t size);
/** Text of an injected camera failure for the status message; false when eye has none. */
bool sim_camera_fault_text(const struct world_s *w, int eye, char *out, size_t size);

/* ---- Renderer (sim/cam_render.c) --------------------------------------------------------------- */

/** Latch the scene of the world now: cameras, obstacles, light and weather. A camera with the
    failure CAM_FAULT_SHIFT is turned by CAM_SHIFT_DEG. */
void cam_scene_latch(const struct world_s *w, const uint8_t fault[CAM_EYES], cam_scene_t *sc);
/** Prepare a camera's frame: its ray table, the terrain map and each obstacle's place in the picture. */
void cam_render_begin(cam_ctx_t *c, const struct world_s *w, const cam_scene_t *sc, int eye);
/** Draw rows y0 .. y1 - 1 of the camera prepared in c: radiance (1: a white surface in the light
    on the ground), CAM_W values a row, into rad; depth and id (may be NULL) as sim_camera_capture. */
void cam_render_rows(cam_ctx_t *c, const cam_scene_t *sc, int y0, int y1, float *rad, float *depth, uint8_t *id);
/** Pixel (centres at whole numbers) where a camera shows a point given in its own axes (x right,
    y down, z forward, m); false when the point is not in front of it. */
bool cam_lens_project(const cam_lens_t *lens, const double pc[AX_N], double *px, double *py);
/** A point of the world (north, east, down, m) in a camera's own axes. */
void cam_view_point(const cam_view_t *v, const double ned[AX_N], double pc[AX_N]);
/** Where a sensor mounted at pos (body axes, m) with a nominal tilt (rad) below the body x axis
    and the rotation vector rot (rad) from its nominal axes is, and how it is turned, now. */
void cam_mount_view(const struct world_s *w, const double pos[AX_N], const double rot[AX_N], double tilt, cam_view_t *out);
/** Light on the ground relative to a clear noon for a sun elevation, deg. */
double cam_daylight(double el_deg);

#endif /* SIM_CAMERA_H */
