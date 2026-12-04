/**
 * @file obstacles.h
 * @brief Obstacles of the simulated world: blocks, cylinders, walls and channels the user draws
 *        in the ground station's MISSION tab or loads from a saved set or a scenario; their
 *        upload to the flight computers with the route; the helicopter's collision with them;
 *        the closest-obstacle distance; and the scenario checks (no collision, landed near the
 *        destination).
 *
 * The world holds each obstacle by its latitude and longitude and its bottom and top above mean
 * sea level, so a set stays where it was drawn when the geo origin moves; the north and east of
 * the simulator frame and the heights above the origin's elevation are worked out again when
 * the origin changes. Every obstacle is a vertical prism: a box (a block, or a wall: a thin box)
 * or a vertical cylinder. A channel is two parallel walls (and, with a roof, a third box over
 * the gap and the walls: a tunnel) that the editor treats as one object, its group.
 *
 * Commands (docs/icd/ground-station-protocol.md section "Obstacles"):
 *
 *     obs add block|box n= e= len= wid= [hdg=] [height=] [base=]
 *     obs add cyl n= e= r= [height=] [base=]
 *     obs add wall n1= e1= n2= e2= [thick=] [height=] [base=]
 *     obs add channel n1= e1= n2= e2= [gap=] [thick=] [height=] [base=] [roof=0|1]
 *     obs add wire n1= e1= n2= e2= [dia=] [height=|top_msl=]  (a wire of that diameter, its top
 *                        height= above the highest ground under it)
 *     obs move <id>|g<group> key=value...   (dn= de= shift it; the keys above set it; a wall
 *                        also takes n= e= len= hdg=, a channel n= e=, about their middle)
 *     obs del <id>|g<group>, obs clear, obs list, obs save <name>, obs load <name>, obs sets,
 *     obs know on|off   (the flight computers are sent the obstacles with the route, or an
 *                        empty list)
 *
 * Positions are n= e= (simulator frame, m) or lat= lon= (deg); heights are height= (from the
 * bottom to the top) and base= (bottom above the ground), or bottom_msl= top_msl= (m above
 * mean sea level); a wire's height is that of its top and it is dia= thick (the ground station and
 * the image generator draw it as a thin box). hidden=1 on any shape (add or move) makes it a hidden obstacle: it stands in
 * the world, is drawn, seen by the cameras (sim/camera.h) and can be hit, but the route upload
 * leaves it out, so the flight computers know of it only when they see it. A saved set (obstacles/<name>.obs) holds one `obs add` argument list per
 * line, in latitude, longitude and heights above mean sea level.
 *
 * Design and test-equipment requirements TE-OBS-*: docs/design/obstacles.md. Test equipment:
 * not airborne software.
 */
#ifndef SIM_OBSTACLES_H
#define SIM_OBSTACLES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hal.h"
#include "obstacles_params.h"

struct world_s;

/** What the user drew (the editor and the saved sets keep it; the HAL list has boxes and cylinders). */
typedef enum {
    OBS_SHAPE_BLOCK = 0, /**< Box. */
    OBS_SHAPE_CYL,       /**< Vertical cylinder. */
    OBS_SHAPE_WALL,      /**< Thin box between two points (also each wall of a channel). */
    OBS_SHAPE_ROOF,      /**< Roof of a channel. */
    OBS_SHAPE_WIRE,      /**< Wire (power line, cable) between two points: a box as thin as its
                              diameter, hanging at its height (top) above the ground. */
    OBS_SHAPE_COUNT
} obs_shape_t;

/** One obstacle of the world. */
typedef struct {
    uint16_t id;          /**< Number shown to the user (1 and up, not reused until a clear). */
    uint8_t shape;        /**< obs_shape_t. */
    uint8_t group;        /**< Channel number (0: not part of a channel). */
    double lat, lon;      /**< Centre, deg WGS84. */
    double half_len;      /**< Half length along the heading (cylinder: radius), m. */
    double half_wid;      /**< Half width across the heading (cylinder: radius), m. */
    double hdg;           /**< Heading of the length axis from the simulator's north, deg (0 to 360). */
    double bottom_msl;    /**< Bottom above mean sea level, m. */
    double top_msl;       /**< Top above mean sea level, m. */
    double n, e;          /**< Centre in the simulator frame for the present origin, m. */
    double bottom, top;   /**< Bottom and top above the origin's elevation, m. */
    double ground;        /**< Ground under the centre above the origin's elevation, m. */
    double c, s;          /**< Cosine and sine of the heading. */
    bool hidden;          /**< In the world (it is drawn, seen by the cameras and can be hit) but not
                               sent to the flight computers with the route: they have to see it. */
} sim_obst_t;

/** A channel: two walls along a centreline, with an optional roof. */
typedef struct {
    uint8_t g;            /**< Group number of its walls and roof (1 and up). */
    bool roof;            /**< A roof spans the gap and the walls (a tunnel). */
    double lat1, lon1;    /**< Start of the centreline, deg. */
    double lat2, lon2;    /**< End of the centreline, deg. */
    double gap;           /**< Clear width between the walls, m. */
    double thick;         /**< Thickness of each wall, m. */
    double bottom_msl;    /**< Bottom of the walls above mean sea level, m. */
    double top_msl;       /**< Top of the walls and of the roof above mean sea level, m. */
    bool hidden;          /**< Its walls and roof are hidden obstacles (sim_obst_t hidden). */
} sim_channel_t;

/** A scenario check (scenario files: `check no_collision [pending]`, `check landed <m> [pending]`). */
typedef enum { OBS_CHECK_NO_COLLISION = 0, OBS_CHECK_LANDED, OBS_CHECK_KIND_COUNT } obs_check_kind_t;

/** Result of a check. */
typedef enum { OBS_RES_WAIT = 0, OBS_RES_PASS, OBS_RES_FAIL, OBS_RES_COUNT } obs_check_res_t;

/** A scenario check and its result. */
typedef struct {
    uint8_t kind;         /**< obs_check_kind_t. */
    bool pending;         /**< Shown but not required: what it checks is not implemented yet. */
    double radius;        /**< Landing check: largest distance from the destination, m. */
    uint8_t res;          /**< obs_check_res_t. */
    char text[OBS_TEXT];  /**< The result in words. */
} obs_check_t;

/** The obstacles of the world and what the aircraft did near them. */
typedef struct {
    sim_obst_t o[HAL_OBST_MAX];          /**< Obstacles, the walls and roofs of channels included. */
    uint8_t n;                           /**< Obstacles used. */
    sim_channel_t ch[OBS_CHANNELS_MAX];  /**< Channels. */
    uint8_t n_ch;                        /**< Channels used. */
    uint16_t next_id;                    /**< Last obstacle number given. */
    bool know;                           /**< The flight computers are sent the obstacles. */
    uint32_t rev;                        /**< Changes to the set (the ground station redraws). */
    uint32_t up_rev;                     /**< rev of the set last uploaded with a route. */
    uint16_t up_id[HAL_OBST_MAX];        /**< Obstacle numbers in the order last uploaded (the
                                              planner's obstacle index + 1 names them). */
    uint8_t n_up;                        /**< Obstacles last uploaded. */
    double org_lat, org_lon, org_elev;   /**< Origin the local values were worked out for. */
    bool org_ok;                         /**< org_* are set. */
    char dir[OBS_PATH_TEXT];             /**< Folder of the saved sets. */
    char sets[OBS_SETS_MAX][OBS_NAME_TEXT]; /**< Saved sets found in it. */
    uint8_t n_sets;                      /**< Saved sets found. */
    uint32_t step;                       /**< Steps since the last collision check. */
    uint32_t period;                     /**< Steps between two checks now. */
    bool collided;                       /**< The aircraft hit an obstacle since the start. */
    bool crashed;                        /**< The aircraft crashed (an obstacle or anything else) since the start. */
    char hit[OBS_TEXT];                  /**< What happened. */
    uint16_t hit_id;                     /**< Obstacle hit (0: none). */
    double closest;                      /**< Clearance from the aircraft to the closest obstacle, m (NaN: none). */
    uint16_t closest_id;                 /**< That obstacle (0: none). */
    bool airborne;                       /**< The aircraft has been airborne since the start. */
    obs_check_t checks[OBS_CHECKS_MAX];  /**< Checks of the running scenario. */
    uint8_t n_checks;                    /**< Checks used. */
} sim_obstacles_t;

/** Empty set, the planner told of the obstacles, saved sets in dir (NULL: OBS_DIR_DEFAULT). */
void sim_obstacles_init(sim_obstacles_t *o, const char *dir);
/** Use another folder for the saved sets and list them. */
void sim_obstacles_set_dir(sim_obstacles_t *o, const char *dir);
/** Execute an `obs` command (tok[0] is "obs"); false when it is refused (nothing changed). */
bool sim_obstacles_command(struct world_s *w, char **tok, int n);
/** A new start: no collision, not airborne, every check waiting. */
void sim_obstacles_restart(struct world_s *w);
/** Every simulation step: collision checks, closest obstacle, scenario checks. */
void sim_obstacles_step(struct world_s *w);
/** The aircraft touched scenery outside the set (a building or the terrain the image generator
    draws, sim/ig_host.c): COLLISION alert and crash, as an obstacle hit; part and what name them. */
void sim_obstacles_scenery_hit(struct world_s *w, const char *part, const char *what);
/** The aircraft has crashed (called once per crash): the scenario checks fail. */
void sim_obstacles_crashed(struct world_s *w);
/** The obstacle list for a route upload: upload number id, heights above elev (m above MSL);
    empty when the flight computers are not told of the obstacles. */
void sim_obstacles_upload(struct world_s *w, hal_obstacles_t *out, uint32_t id, double elev);
/** Write the "obstacles" JSON object of the status message; returns its length. */
size_t sim_obstacles_json(struct world_s *w, char *out, size_t size);
/** Parse the words after `check` of a scenario line; false when they are not a check. */
bool sim_obstacles_check_parse(char **tok, int n, obs_check_t *c);
/** The checks of a scenario (at most OBS_CHECKS_MAX), all waiting. */
void sim_obstacles_set_checks(struct world_s *w, const obs_check_t *c, uint8_t n);
/** Clearance between the helicopter's collision model and one obstacle, m (<= 0: contact);
    part, when not NULL, receives the name of the closest part. */
double sim_obstacles_clearance(const struct world_s *w, const sim_obst_t *o, const char **part);

#endif /* SIM_OBSTACLES_H */
