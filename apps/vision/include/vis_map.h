/**
 * @file vis_map.h
 * @brief Obstacle map: the sightings of every picture are gathered in a grid of cells fixed to
 *        the ground round the aircraft. A cell seen again and again gains evidence; a cell that
 *        is in view and is not seen loses it. Cells with enough evidence that touch are one
 *        obstacle: a box (place, size, direction, top) with an identity kept from picture to
 *        picture. This is how the vision computer follows obstacles over time.
 *
 * The grid is VIS_MAP_N x VIS_MAP_N cells of VIS_MAP_CELL_M, north up, in metres north and east
 * of an anchor position. It is a ring in both directions: the cell of a place is the place's cell
 * number modulo VIS_MAP_N, and the window of VIS_MAP_N cells centred on the aircraft moves over
 * the ring, the rows and columns that enter it being emptied. Design and reasons:
 * docs/design/vision.md section 6.
 */
#ifndef VIS_MAP_H
#define VIS_MAP_H

#include "hal_vision.h"
#include "vis_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Bits of a map cell's flags and of an obstacle's flags. */
enum {
    VIS_F_HIT = 1u,                  /**< Cell: seen in the present picture. */
    VIS_F_OPEN = VIS_F_HIT << 1u,    /**< The top was not in the picture: it is at least the value given. */
    VIS_F_NEW = VIS_F_OPEN << 1u     /**< Obstacle: first reported with this picture. */
};

/** An obstacle taken from the map. */
typedef struct {
    azos_u8 id;        /**< Identity kept from picture to picture (1 to VIS_ID_MAX; 0: none). */
    azos_u8 conf;      /**< Confidence: mean evidence of its cells, percent of VIS_EV_MAX. */
    azos_u8 flags;     /**< VIS_F_OPEN, VIS_F_NEW. */
    azos_u8 age;       /**< Pictures in a row it has been taken out of the map with this identity (saturates at VIS_AGE_MAX). */
    azos_u16 cells;    /**< Map cells. */
    azos_f32 n, e;     /**< Centre north and east of the map anchor, m. */
    azos_f32 half_len; /**< Half length along hdg, m. */
    azos_f32 half_wid; /**< Half width across hdg, m. */
    azos_f32 hdg;      /**< Direction of the length axis from true north, rad (0 to below pi). */
    azos_f32 top;      /**< Top above mean sea level, m. */
    azos_f32 range;    /**< From the aircraft to the centre less the half length, not below 0, m. */
    hal_geo_t pos;     /**< Centre, WGS-84. */
} vis_obj_t;

/** Running sums of one group of joined cells. */
typedef struct {
    azos_u32 cells;                /**< Cells. */
    azos_u32 ev;                   /**< Sum of their evidence. */
    azos_f32 a0[VIS_BOX_ANGLES];   /**< Per direction: smallest place of a cell along it, cells. */
    azos_f32 a1[VIS_BOX_ANGLES];   /**< Per direction: largest place along it. */
    azos_f32 b0[VIS_BOX_ANGLES];   /**< Per direction: smallest place across it. */
    azos_f32 b1[VIS_BOX_ANGLES];   /**< Per direction: largest place across it. */
    azos_s16 top;                  /**< Highest top of its cells, VIS_ALT_LSB_M. */
    azos_u8 flags;                 /**< VIS_F_OPEN when any cell has it. */
} vis_group_t;

/** The map. */
typedef struct {
    hal_geo_t anchor;                    /**< WGS-84 position of the origin of the map's metres. */
    azos_f32 kn, ke;                     /**< Metres of one position code north and east at the anchor. */
    azos_bool placed;                    /**< The anchor is set and the window is valid. */
    azos_u16 clear_row;                  /**< Rows still to empty after a reset (0: none). */
    azos_s32 gi, gj;                     /**< Cell numbers (north, east) of the window's first row and column. */
    azos_f32 ac_n, ac_e;                 /**< Aircraft north and east of the anchor, m. */
    azos_u8 ev[VIS_MAP_CELLS];           /**< Evidence, 0 to VIS_EV_MAX. */
    azos_u8 flag[VIS_MAP_CELLS];         /**< VIS_F_HIT, VIS_F_OPEN. */
    azos_s16 top[VIS_MAP_CELLS];         /**< Top above mean sea level, VIS_ALT_LSB_M. */
    azos_u16 label[VIS_MAP_CELLS];       /**< Group label of the cell at the last extraction (0: none). */
    azos_u16 rows[VIS_MAP_N];            /**< Per ring row: its cells with evidence. */
    azos_u16 parent[VIS_LABELS_MAX];     /**< Label joined to (itself: a group). */
    azos_u16 n_labels;                   /**< Labels given in this extraction. */
    vis_group_t group[VIS_LABELS_MAX];   /**< Sums per group label. */
    vis_obj_t obj[VIS_OBJ_MAX];          /**< Obstacles of the present picture, nearest first. */
    azos_u8 n_obj;                       /**< Their number. */
    vis_obj_t prev[VIS_OBJ_MAX];         /**< Obstacles of the picture before. */
    azos_u8 n_prev;                      /**< Their number. */
    azos_u8 next_id;                     /**< Identity given last. */
    azos_bool more;                      /**< There were more groups or labels than can be held. */
    azos_f32 dir_n[VIS_BOX_ANGLES];      /**< North part of the unit vector of each box direction. */
    azos_f32 dir_e[VIS_BOX_ANGLES];      /**< East part of it. */
} vis_map_t;

/** What the map needs to know about the present picture to let unseen cells fade. */
typedef struct {
    azos_f32 cpsi, spsi;       /**< Cosine and sine of the true heading. */
    const azos_u8 *seen;       /**< Per level column: a matched pixel fell in it (VIS_UW entries). */
    const azos_f32 *nearest;   /**< Per level column: forward distance of the nearest sighting, m (0: none). */
    const azos_f32 *sigma;     /**< Per level column: sigma of that sighting's distance, m. */
} vis_look_t;

void vis_map_reset(vis_map_t *m);
azos_bool vis_map_place(vis_map_t *m, hal_geo_t pos);
void vis_map_sight(vis_map_t *m, azos_f32 n, azos_f32 e, azos_f32 un, azos_f32 ue, azos_f32 sigma, azos_f32 top, azos_bool open);
void vis_map_fade_rows(vis_map_t *m, azos_u16 r0, azos_u16 n, const vis_look_t *look);
void vis_map_label_rows(vis_map_t *m, azos_u16 r0, azos_u16 n);
void vis_map_group_rows(vis_map_t *m, azos_u16 r0, azos_u16 n);
void vis_map_objects(vis_map_t *m);

#ifdef __cplusplus
}
#endif

#endif /* VIS_MAP_H */
