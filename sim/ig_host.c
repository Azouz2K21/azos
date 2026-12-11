/**
 * @file ig_host.c
 * @brief Host side of the CIGI 3.3 image generator link. See ig_host.h and docs/icd/cigi-ig.md.
 *
 * Every failure of the link (address, name lookup, socket, bind, send, receive, malformed or
 * unexpected messages) is reported in the event log with its own text; repeated failures are
 * reported the first time and then every IG_REPORT_EVERY times.
 *
 * Test equipment: not airborne software.
 */
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#endif

#include "ig_host.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef _WIN32
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "cigi.h"
#include "commands.h"
#include "fms_path.h"

/* ---- Sockets -------------------------------------------------------------------------------- */

#ifdef _WIN32
typedef SOCKET ig_sock_t;
typedef int ig_socklen_t;
#define IG_SOCK_BAD INVALID_SOCKET
static int sock_error(void)
{
    return WSAGetLastError();
}
static bool sock_would_block(int e)
{
    return e == WSAEWOULDBLOCK;
}
static bool sock_refused(int e)
{
    return e == WSAECONNRESET; /* ICMP port unreachable after an earlier send */
}
static bool sock_too_big(int e)
{
    return e == WSAEMSGSIZE;
}
static void sock_close(ig_sock_t s)
{
    closesocket(s);
}
static bool sock_nonblocking(ig_sock_t s)
{
    u_long nb = 1u;
    return ioctlsocket(s, FIONBIO, &nb) == 0;
}
static bool net_start(void)
{
    WSADATA wd;
    return WSAStartup(MAKEWORD(IG_WINSOCK_MAJOR, IG_WINSOCK_MINOR), &wd) == 0;
}
static void net_stop(void)
{
    WSACleanup();
}
#else
typedef int ig_sock_t;
typedef socklen_t ig_socklen_t;
#define IG_SOCK_BAD (-1)
static int sock_error(void)
{
    return errno;
}
static bool sock_would_block(int e)
{
    return e == EAGAIN || e == EWOULDBLOCK || e == EINTR;
}
static bool sock_refused(int e)
{
    return e == ECONNREFUSED;
}
static bool sock_too_big(int e)
{
    return e == EMSGSIZE;
}
static void sock_close(ig_sock_t s)
{
    close(s);
}
static bool sock_nonblocking(ig_sock_t s)
{
    int f = fcntl(s, F_GETFL, 0);
    return (f >= 0) && (fcntl(s, F_SETFL, f | O_NONBLOCK) == 0);
}
static bool net_start(void)
{
    return true;
}
static void net_stop(void)
{
}
#endif

/* ---- Small helpers -------------------------------------------------------------------------- */

static const char *const k_view_names[IG_VIEW_COUNT] = { "cockpit", "chase", "orbit", "tower", "free" };
static const char *const k_light_names[IG_LIGHT_COUNT] = { "nav", "strobe", "landing", "search" };
static const char *const k_light_modes[] = { "auto", "on", "off" };
static const char *const k_hull_names[IG_HULL_PARTS] = { "fuselage", "tail boom", "fin",       "left skid",
                                                         "right skid", "tail rotor", "main rotor" };
static const char *const k_spot_results[IG_SPOT_RESULTS] = { "checking", "clear", "moved", "none found", "not checked" };
static const char *const k_spot_whys[IG_SPOT_WHYS] = { "not clear", "in or under a building", "a building within the rotor disc",
                                                       "steep or uneven ground", "under the terrain" };

static double clampd(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static double wrap360(double deg)
{
    double v = fmod(deg, IG_FULL_CIRCLE_DEG);
    return (v < 0.0) ? v + IG_FULL_CIRCLE_DEG : v;
}

/** Count one failure of a kind; true for its first occurrence and then every IG_REPORT_EVERY-th. */
static bool report_due(ig_host_t *ig, ig_fail_t kind)
{
    uint32_t count = ++ig->fail_seen[kind];
    return (count == 1u) || ((count % IG_REPORT_EVERY) == 0u);
}

static bool parse_num(const char *s, double *v)
{
    char *end;
    if (s == NULL) {
        return false;
    }
    *v = strtod(s, &end);
    return (end != s) && (*end == '\0') && isfinite(*v);
}

static int find_name(const char *const *t, int n, const char *s)
{
    int i;
    for (i = 0; i < n; i++) {
        if (strcmp(t[i], s) == 0) {
            return i;
        }
    }
    return -1;
}

static int split(char *s, char **tok, int max)
{
    int n = 0;
    while (*s != '\0' && n < max) {
        while (*s == ' ' || *s == '\t') {
            s++;
        }
        if (*s == '\0') {
            break;
        }
        tok[n++] = s;
        while (*s != '\0' && *s != ' ' && *s != '\t') {
            s++;
        }
        if (*s != '\0') {
            *s++ = '\0';
        }
    }
    return n;
}

/** Host names and IPv4 addresses with a port: letters, digits, '.', '-', '_' and ':'. */
static bool addr_text_ok(const char *s)
{
    size_t n = strlen(s);
    size_t i;
    if ((n == 0u) || (n >= IG_ADDR_TEXT_MAX)) {
        return false;
    }
    for (i = 0u; i < n; i++) {
        unsigned char c = (unsigned char)s[i];
        if (!isalnum(c) && (c != '.') && (c != '-') && (c != '_') && (c != ':')) {
            return false;
        }
    }
    return true;
}

static double nr_pct(const heli_t *h)
{
    return IG_PERCENT * h->omega / IG_OMEGA_NOMINAL_RAD_S;
}

static double alt_msl(const ig_host_t *ig, const world_t *w)
{
    return ig->origin.elev + heli_height(&w->heli);
}

/* ---- Hull: collision detection segments ----------------------------------------------------- */

const char *ig_host_hull_name(uint8_t part)
{
    return (part < (uint8_t)IG_HULL_PARTS) ? k_hull_names[part] : "?";
}

static void hull_add(ig_host_t *ig, ig_hull_part_t part, uint32_t mask, const double a[AX_N], const double b[AX_N])
{
    ig_hull_seg_t *s;
    uint32_t k;
    if (ig->hull_n >= IG_HULL_SEG_MAX) {
        return;
    }
    s = &ig->hull[ig->hull_n++];
    s->part = (uint8_t)part;
    s->mask = mask;
    for (k = 0u; k < (uint32_t)AX_N; k++) {
        s->a[k] = (float)a[k];
        s->b[k] = (float)b[k];
    }
}

/** A capsule of the collision model: its axis, longer by the radius at each end, and lines on its
    surface (none for sides = 0). */
static void hull_capsule(ig_host_t *ig, ig_hull_part_t part, uint32_t mask, const double a[AX_N], const double b[AX_N],
                         double r, uint32_t sides)
{
    double u[AX_N], p[AX_N], q[AX_N], a2[AX_N], b2[AX_N];
    double len = sqrt((b[AX_X] - a[AX_X]) * (b[AX_X] - a[AX_X]) + (b[AX_Y] - a[AX_Y]) * (b[AX_Y] - a[AX_Y]) +
                      (b[AX_Z] - a[AX_Z]) * (b[AX_Z] - a[AX_Z]));
    uint32_t k, i;
    if (len <= 0.0) {
        return;
    }
    for (i = 0u; i < (uint32_t)AX_N; i++) {
        u[i] = (b[i] - a[i]) / len;
        a2[i] = a[i] - r * u[i];
        b2[i] = b[i] + r * u[i];
    }
    hull_add(ig, part, mask, a2, b2);
    /* p: across the axis and level (the axes of the model lie in its plane of symmetry); q: the third */
    p[AX_X] = 0.0;
    p[AX_Y] = 1.0;
    p[AX_Z] = 0.0;
    q[AX_X] = u[AX_Y] * p[AX_Z] - u[AX_Z] * p[AX_Y];
    q[AX_Y] = u[AX_Z] * p[AX_X] - u[AX_X] * p[AX_Z];
    q[AX_Z] = u[AX_X] * p[AX_Y] - u[AX_Y] * p[AX_X];
    for (k = 0u; k < sides; k++) {
        double ang = IG_TWO_PI * ((double)k + IG_HALF) / (double)sides;
        for (i = 0u; i < (uint32_t)AX_N; i++) {
            double off = r * (cos(ang) * p[i] + sin(ang) * q[i]);
            a2[i] = a[i] + off;
            b2[i] = b[i] + off;
        }
        hull_add(ig, part, mask, a2, b2);
    }
}

/** A disc of the collision model (centre c, unit axes d1 and d2 in its plane): diameters, and
    chords round its edge (none for rim = 0). */
static void hull_disc(ig_host_t *ig, ig_hull_part_t part, uint32_t mask, const double c[AX_N], const double d1[AX_N],
                      const double d2[AX_N], double r, uint32_t spokes, uint32_t rim)
{
    double a[AX_N], b[AX_N];
    uint32_t k, i;
    for (k = 0u; k < spokes; k++) {
        double ang = IG_PI * (double)k / (double)spokes;
        for (i = 0u; i < (uint32_t)AX_N; i++) {
            double d = r * (cos(ang) * d1[i] + sin(ang) * d2[i]);
            a[i] = c[i] - d;
            b[i] = c[i] + d;
        }
        hull_add(ig, part, mask, a, b);
    }
    for (k = 0u; k < rim; k++) {
        double a0 = IG_TWO_PI * ((double)k + IG_HALF) / (double)rim;
        double a1 = IG_TWO_PI * ((double)k + 1.0 + IG_HALF) / (double)rim;
        for (i = 0u; i < (uint32_t)AX_N; i++) {
            a[i] = c[i] + r * (cos(a0) * d1[i] + sin(a0) * d2[i]);
            b[i] = c[i] + r * (cos(a1) * d1[i] + sin(a1) * d2[i]);
        }
        hull_add(ig, part, mask, a, b);
    }
}

/** The hull as segments: the parts and sizes of the collision model (sim/obstacles.c k_parts,
    docs/design/obstacles.md section 4). Every part is tested against buildings; the main rotor
    against the terrain too (the simulator's own ground contact takes the skids and the fuselage). */
static void hull_build(ig_host_t *ig)
{
    static const double k_x[AX_N] = { 1.0, 0.0, 0.0 }, k_y[AX_N] = { 0.0, 1.0, 0.0 }, k_z[AX_N] = { 0.0, 0.0, 1.0 };
    const double cabin_a[AX_N] = { HELI_NOSE_X - OBS_CABIN_R_M, 0.0, OBS_CABIN_Z_M };
    const double cabin_b[AX_N] = { HELI_SKID_X_AFT, 0.0, OBS_CABIN_Z_M };
    const double boom_a[AX_N] = { HELI_SKID_X_AFT, 0.0, OBS_BOOM_Z_M };
    const double boom_b[AX_N] = { -HELI_L_TR, 0.0, OBS_BOOM_Z_M };
    const double fin_a[AX_N] = { HELI_STINGER_X + OBS_BOOM_R_M, 0.0, HELI_STINGER_Z - OBS_BOOM_R_M };
    const double fin_b[AX_N] = { -HELI_L_TR, 0.0, OBS_FIN_TOP_Z_M + OBS_BOOM_R_M };
    const double skl_a[AX_N] = { HELI_SKID_X_FWD, -HELI_SKID_Y, HELI_SKID_Z };
    const double skl_b[AX_N] = { HELI_SKID_X_AFT, -HELI_SKID_Y, HELI_SKID_Z };
    const double skr_a[AX_N] = { HELI_SKID_X_FWD, HELI_SKID_Y, HELI_SKID_Z };
    const double skr_b[AX_N] = { HELI_SKID_X_AFT, HELI_SKID_Y, HELI_SKID_Z };
    const double tr_c[AX_N] = { -HELI_L_TR, 0.0, HELI_Z_TR };
    const double mr_c[AX_N] = { 0.0, 0.0, HELI_HUB_Z };
    ig->hull_n = 0u;
    hull_disc(ig, IG_HULL_MAIN_ROTOR, IG_MAT_BUILDING | IG_MAT_TERRAIN, mr_c, k_x, k_y, HELI_R_MR, IG_HULL_SPOKES_MR,
              IG_HULL_RIM_MR);
    hull_capsule(ig, IG_HULL_FUSELAGE, IG_MAT_BUILDING, cabin_a, cabin_b, OBS_CABIN_R_M, IG_HULL_SIDES_CABIN);
    hull_capsule(ig, IG_HULL_BOOM, IG_MAT_BUILDING, boom_a, boom_b, OBS_BOOM_R_M, IG_HULL_SIDES_BOOM);
    hull_capsule(ig, IG_HULL_FIN, IG_MAT_BUILDING, fin_a, fin_b, OBS_BOOM_R_M, 0u);
    hull_capsule(ig, IG_HULL_SKID_LEFT, IG_MAT_BUILDING, skl_a, skl_b, OBS_SKID_R_M, 0u);
    hull_capsule(ig, IG_HULL_SKID_RIGHT, IG_MAT_BUILDING, skr_a, skr_b, OBS_SKID_R_M, 0u);
    hull_disc(ig, IG_HULL_TAIL_ROTOR, IG_MAT_BUILDING, tr_c, k_x, k_z, OBS_TR_R_M, IG_HULL_SPOKES_TR, 0u);
}

/* ---- Set-up --------------------------------------------------------------------------------- */

void ig_host_init(ig_host_t *ig)
{
    int i;
    memset(ig, 0, sizeof(*ig));
    ig->sock = (uintptr_t)IG_SOCK_BAD;
    ig->own_sock = (uintptr_t)IG_SOCK_BAD;
    ig_geo_set_origin(&ig->origin, IG_DEFAULT_ORIGIN_LAT_DEG, IG_DEFAULT_ORIGIN_LON_DEG, IG_DEFAULT_ORIGIN_ELEV_M);
    ig->view = IG_VIEW_CHASE;
    ig->fov_deg = IG_FOV_DEFAULT_DEG;
    ig->tower_n = IG_TOWER_N_M;
    ig->tower_e = IG_TOWER_E_M;
    ig->tower_h = IG_TOWER_HEIGHT_M;
    for (i = 0; i < (int)IG_LIGHT_COUNT; i++) {
        ig->light[i] = IG_LIGHT_AUTO;
    }
    ig->search_pan_deg = IG_SEARCH_PAN_DEFAULT_DEG;
    ig->search_tilt_deg = IG_SEARCH_TILT_DEFAULT_DEG;
    ig->speed = 1.0;
    ig->env_dirty = true;
    ig->view_dirty = true;
    ig->ig_view = -1;
    ig->terrain_t = -1.0;
    ig->spot_need = true;
    hull_build(ig);
}

/** Queue a command for the simulator (ig_host_pop_command); the oldest is dropped when full. */
static void queue_cmd(ig_host_t *ig, const char *cmd)
{
    uint32_t slot;
    if (ig->cmd_count >= IG_CMD_QUEUE) {
        ig->cmd_head = (ig->cmd_head + 1u) % IG_CMD_QUEUE;
        ig->cmd_count--;
    }
    slot = (ig->cmd_head + ig->cmd_count) % IG_CMD_QUEUE;
    snprintf(ig->cmd[slot], sizeof(ig->cmd[slot]), "%s", cmd);
    ig->cmd_count++;
}

bool ig_host_pop_command(ig_host_t *ig, char *out, size_t size)
{
    if (ig->cmd_count == 0u) {
        return false;
    }
    snprintf(out, size, "%s", ig->cmd[ig->cmd_head]);
    ig->cmd_head = (ig->cmd_head + 1u) % IG_CMD_QUEUE;
    ig->cmd_count--;
    return true;
}

bool ig_host_menu_available(const ig_host_t *ig)
{
    return ig->enabled && ig->connected && ig->ig_state_seen && ig->ig_menu_avail;
}

void ig_host_menu_toggle(ig_host_t *ig)
{
    ig->menu_toggle++;
}

bool ig_host_plays_aural(const ig_host_t *ig)
{
    return ig->enabled && ig->connected && ig->ig_state_seen && ig->ig_sound_on;
}

/** Forget what the IG said about itself and its ground (a new link, or the link closed). */
static void forget_ig(ig_host_t *ig, world_t *w)
{
    ig->ig_state_seen = false;
    ig->ig_menu_avail = false;
    ig->ig_sound_on = false;
    ig->ig_view = -1;
    ig->ground_valid = false;
    memset(ig->ask, 0, sizeof(ig->ask));
    w->ground_ig = false;
    ig->ig_solid = false;
    ig->ig_no_scenery = false;
    ig->ig_obst_drawn = 0u;
    ig->ig_dest_drawn = false;
    ig->obst_burst = IG_OBST_SLOTS; /* a new IG has no obstacles */
    ig->route_burst = ig->route_n;  /* nor the route */
    ig->sens_burst = HAL_VIS_OBST_MAX;
    ig->ig_route_drawn = 0u;
    ig->ig_route_on = false;
    ig->ig_viscam_on = false;
    ig->coll_armed = false;
    ig->coll_clear_t = ig->now_s;
    ig->terrain_t = -1.0;
    ig->below = 0u;
    ig->hull_burst = ig->hull_n; /* a new IG has no segments */
    ig->spot_need = true;        /* nor has it checked where the aircraft stands */
    ig->spot_pending = false;
}

/** Adopt the world's geo origin when it is new ("ig origin" overrides it until the next one). */
static void follow_geo(ig_host_t *ig, world_t *w)
{
    if (ig->geo_followed && (w->geo_lat == ig->geo_lat) && (w->geo_lon == ig->geo_lon) && (w->geo_elev == ig->geo_elev)) {
        return;
    }
    ig->geo_followed = true;
    ig->geo_lat = w->geo_lat;
    ig->geo_lon = w->geo_lon;
    ig->geo_elev = w->geo_elev;
    ig->home_valid = false; /* another start location: its heading is not known yet */
    if ((fabs(w->geo_lat) >= IG_LAT_LIMIT_DEG) || (fabs(w->geo_lon) > IG_HALF_CIRCLE_DEG) || (w->geo_elev < IG_ELEV_MIN_M) ||
        (w->geo_elev > IG_ELEV_MAX_M)) {
        world_event(w, "WARN", "IG link: geo origin %.6f %.6f, %.1f m is outside the IG's range; IG origin kept", w->geo_lat,
                    w->geo_lon, w->geo_elev);
        return;
    }
    if ((ig->origin.lat == w->geo_lat) && (ig->origin.lon == w->geo_lon) && (ig->origin.elev == w->geo_elev)) {
        return;
    }
    ig_geo_set_origin(&ig->origin, w->geo_lat, w->geo_lon, w->geo_elev);
    ig->geoid_known = false; /* a geoid given with "ig geoid" was for the old origin */
    ig->env_dirty = true;
    if (ig->enabled) {
        world_event(w, "INFO", "IG link: origin follows the geo origin %s%s%.6f %.6f, %.1f m MSL", w->geo_name,
                    w->geo_name[0] ? ": " : "", w->geo_lat, w->geo_lon, w->geo_elev);
    }
}

/* ---- One simulator per IG on this computer (docs/design/gs-ig-sync.md) ------------------------ */

/** Take the IG's owner port on 127.0.0.1 (a lock the operating system frees with the process). */
static bool owner_bind(ig_host_t *ig)
{
    struct sockaddr_in a;
    ig_sock_t s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == IG_SOCK_BAD) {
        return false;
    }
#ifdef _WIN32
    {
        BOOL excl = TRUE; /* no other socket may share the port */
        (void)setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&excl, (int)sizeof(excl));
    }
#endif
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons(ig->own_port);
    if ((bind(s, (const struct sockaddr *)(const void *)&a, (ig_socklen_t)sizeof(a)) != 0) || !sock_nonblocking(s)) {
        sock_close(s);
        return false;
    }
    ig->own_sock = (uintptr_t)s;
    ig->own = true;
    ig->own_wait = false;
    return true;
}

static void owner_close(ig_host_t *ig)
{
    if (ig->own_sock != (uintptr_t)IG_SOCK_BAD) {
        sock_close((ig_sock_t)ig->own_sock);
    }
    ig->own_sock = (uintptr_t)IG_SOCK_BAD;
    ig->own = false;
    ig->own_wait = false;
}

/** A new link: hold the IG, or ask the simulator on this computer that holds it to let go. */
static void owner_claim(ig_host_t *ig, world_t *w)
{
    char msg[IG_OWNER_MSG_MAX];
    struct sockaddr_in to;
    int n;
    ig->own_port = (uint16_t)((ig->peer_port <= IG_PORT_MAX - IG_OWNER_PORT_OFFSET) ? ig->peer_port + IG_OWNER_PORT_OFFSET
                                                                                    : ig->peer_port - IG_OWNER_PORT_OFFSET);
    if (owner_bind(ig)) {
        return;
    }
    n = snprintf(msg, sizeof(msg), "%s %u %lu %lu %u", IG_OWNER_RELEASE, (unsigned)ig->http_port, (unsigned long)ig->pid,
                 (unsigned long)ntohl(ig->peer_ip), (unsigned)ig->peer_port);
    memset(&to, 0, sizeof(to));
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    to.sin_port = htons(ig->own_port);
    (void)sendto((ig_sock_t)ig->sock, msg, n, 0, (const struct sockaddr *)(const void *)&to, (ig_socklen_t)sizeof(to));
    ig->own_wait = true;
    ig->own_t0 = ig->now_s;
    ig->own_try_t = ig->now_s;
    world_event(w, "INFO", "IG link: another simulator on this computer feeds the IG at %s: asked it to let go", ig->addr_text);
}

/** A request to let go of this IG: "AZOS-IG-RELEASE <port> <pid> <IG address> <IG port>"; true when one came. */
static bool owner_released(ig_host_t *ig)
{
    char buf[IG_OWNER_MSG_MAX];
    size_t k = strlen(IG_OWNER_RELEASE);
    bool got = false;
    for (;;) {
        struct sockaddr_in from;
        ig_socklen_t fl = (ig_socklen_t)sizeof(from);
        long n = (long)recvfrom((ig_sock_t)ig->own_sock, buf, (int)sizeof(buf) - 1, 0, (struct sockaddr *)(void *)&from, &fl);
        char *end;
        unsigned long port, pid, ip, igp;
        if (n <= 0) {
            break;
        }
        buf[n] = '\0';
        if ((from.sin_addr.s_addr != htonl(INADDR_LOOPBACK)) || (strncmp(buf, IG_OWNER_RELEASE, k) != 0) || (buf[k] != ' ')) {
            continue;
        }
        port = strtoul(buf + k, &end, IG_DECIMAL);
        pid = strtoul(end, &end, IG_DECIMAL);
        ip = strtoul(end, &end, IG_DECIMAL);
        igp = strtoul(end, &end, IG_DECIMAL);
        if ((*end != '\0') || (port > IG_PORT_MAX) || (ip != (unsigned long)ntohl(ig->peer_ip)) || (igp != ig->peer_port)) {
            continue; /* malformed, or another IG on the same port number */
        }
        ig->taken_port = (uint16_t)port;
        ig->taken_pid = (uint32_t)pid;
        got = true;
    }
    return got;
}

/** Each poll: let go when asked; while waiting for the holder, take the port as soon as it is free. */
static bool owner_service(ig_host_t *ig, world_t *w)
{
    if (ig->own_port == 0u) {
        return true; /* no link opened by ig_host_connect */
    }
    if (ig->own && owner_released(ig)) {
        ig->taken = true;
        world_event(w, "WARN",
                    "IG link: the simulator on port %u (PID %lu) took the IG at %s; this one no longer feeds it (ig connect takes it back)",
                    (unsigned)ig->taken_port, (unsigned long)ig->taken_pid, ig->addr_text);
        ig_host_disconnect(ig, w);
        return false;
    }
    if (!ig->own && (ig->now_s >= ig->own_try_t)) {
        ig->own_try_t = ig->now_s + IG_OWNER_RETRY_S;
        if (owner_bind(ig)) {
            world_event(w, "INFO", "IG link: this simulator now feeds the IG at %s", ig->addr_text);
        } else if (ig->own_wait && (ig->now_s - ig->own_t0 > IG_OWNER_WAIT_S)) {
            ig->own_wait = false;
            world_event(w, "WARN", "IG link: the simulator holding the IG at %s did not let go in %.0f s: sending anyway",
                        ig->addr_text, IG_OWNER_WAIT_S);
        }
    }
    return true;
}

/** Give back the pause the IG's menu made (the IG quit, closed or went silent with it open). */
static void menu_release(ig_host_t *ig, world_t *w, const char *why)
{
    if (ig->menu_paused) {
        queue_cmd(ig, "sim resume");
        world_event(w, "INFO", "IG link: %s; the simulation goes on, as before the menu opened", why);
    } else if (ig->paused && (ig->ig_menu_open || ig->menu_was_open)) {
        world_event(w, "INFO", "IG link: %s; the simulation stays paused as before the menu opened (RESUME on the ground station)",
                    why);
    }
    ig->menu_paused = false;
    ig->ig_menu_open = false;
    ig->menu_was_open = false;
}

const char *ig_host_pause_by(const ig_host_t *ig)
{
    if (!ig->menu_paused) {
        return NULL;
    }
    return ig->spot_pending ? "ig_start_check" : "ig_menu";
}

const char *ig_host_view_name(ig_view_mode_t v)
{
    return ((int)v >= 0 && v < IG_VIEW_COUNT) ? k_view_names[v] : "?";
}

bool ig_host_connect(ig_host_t *ig, world_t *w, const char *hostport, uint16_t local_port)
{
    char host[IG_HOST_TEXT_MAX];
    const char *colon;
    char *end;
    long port;
    size_t hl;
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    struct sockaddr_in a;
    ig_socklen_t al;
    ig_sock_t s;

    if (ig->enabled) {
        ig_host_disconnect(ig, w);
    }
    if (!addr_text_ok(hostport)) {
        world_event(w, "WARN", "IG link: bad IG address (want host:port, letters, digits, '.', '-')");
        return false;
    }
    colon = strrchr(hostport, ':');
    hl = (colon != NULL) ? (size_t)(colon - hostport) : 0u;
    if ((colon == NULL) || (hl == 0u) || (hl >= sizeof(host))) {
        world_event(w, "WARN", "IG link: no host before the port in %s (want host:port)", hostport);
        return false;
    }
    port = strtol(colon + 1, &end, IG_DECIMAL);
    if ((end == colon + 1) || (*end != '\0') || (port < 1) || (port > IG_PORT_MAX)) {
        world_event(w, "WARN", "IG link: bad IG port in %s", hostport);
        return false;
    }
    memcpy(host, hostport, hl);
    host[hl] = '\0';
    if (!net_start()) {
        world_event(w, "WARN", "IG link: Winsock start-up failed");
        return false;
    }
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    if ((getaddrinfo(host, NULL, &hints, &res) != 0) || (res == NULL)) {
        world_event(w, "WARN", "IG link: cannot resolve the IG host %s", host);
        net_stop();
        return false;
    }
    ig->peer_ip = ((const struct sockaddr_in *)(const void *)res->ai_addr)->sin_addr.s_addr;
    freeaddrinfo(res);
    s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == IG_SOCK_BAD) {
        world_event(w, "WARN", "IG link: cannot create a UDP socket (socket error %d)", sock_error());
        net_stop();
        return false;
    }
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(local_port);
    if (bind(s, (const struct sockaddr *)(const void *)&a, (ig_socklen_t)sizeof(a)) != 0) {
        world_event(w, "WARN", "IG link: cannot bind UDP port %u for the IG's answers (socket error %d)",
                    (unsigned)local_port, sock_error());
        sock_close(s);
        net_stop();
        return false;
    }
    if (!sock_nonblocking(s)) {
        world_event(w, "WARN", "IG link: cannot make the UDP socket non-blocking (socket error %d)", sock_error());
        sock_close(s);
        net_stop();
        return false;
    }
    al = (ig_socklen_t)sizeof(a);
    ig->local_port = local_port;
    if (getsockname(s, (struct sockaddr *)(void *)&a, &al) == 0) {
        ig->local_port = ntohs(a.sin_port);
    }
    ig->sock = (uintptr_t)s;
    ig->peer_port = (uint16_t)port;
    ig->taken = false;
    ig->quitting = false;
    snprintf(ig->addr_text, sizeof(ig->addr_text), "%s", hostport);
    follow_geo(ig, w); /* the first frame carries the current geo origin */
    ig->enabled = true;
    ig->connected = false;
    ig->sof_seen = false;
    ig->latency_valid = false;
    ig->fps = 0.0;
    ig->fps_count = 0u;
    ig->fps_t0 = 0.0;
    memset(ig->fail_seen, 0, sizeof(ig->fail_seen)); /* a new link reports its failures afresh */
    ig->next_frame_t = 0.0;
    ig->env_dirty = true;
    ig->view_dirty = true;
    forget_ig(ig, w);
    world_event(w, "INFO", "IG link: CIGI 3.3 to %s at %.0f Hz, answers on UDP port %u", ig->addr_text, IG_FRAME_HZ,
                (unsigned)ig->local_port);
    owner_claim(ig, w);
    return true;
}

void ig_host_disconnect(ig_host_t *ig, world_t *w)
{
    if (!ig->enabled) {
        return;
    }
    if (ig->menu_paused) {
        menu_release(ig, w, "the link to the IG is closed");
    }
    ig->ig_menu_open = false;
    ig->menu_was_open = false;
    owner_close(ig);
    sock_close((ig_sock_t)ig->sock);
    net_stop();
    ig->sock = (uintptr_t)IG_SOCK_BAD;
    ig->enabled = false;
    ig->connected = false;
    ig->fps = 0.0;
    forget_ig(ig, w);
    world_event(w, "INFO", "IG link: closed (%u frames sent)", (unsigned)ig->tx_msgs);
}

/* ---- Lights --------------------------------------------------------------------------------- */

bool ig_host_light_on(const ig_host_t *ig, const world_t *w, ig_light_t l)
{
    const heli_t *h = &w->heli;
    double height;
    if (ig->light[l] == IG_LIGHT_ON) {
        return true;
    }
    if (ig->light[l] == IG_LIGHT_OFF) {
        return false;
    }
    switch (l) {
    case IG_LIGHT_NAV:
        return true;
    case IG_LIGHT_STROBE:
        return h->eng[0].lit || h->eng[1].lit || (nr_pct(h) > IG_NR_TURNING_PCT);
    case IG_LIGHT_LANDING:
        height = ig->hot_valid ? (alt_msl(ig, w) - ig->hot_msl) : heli_height(h);
        return (nr_pct(h) > IG_LANDING_LIGHT_NR_PCT) && (height < IG_LANDING_LIGHT_HEIGHT_M);
    default:
        return false;
    }
}

/* ---- Frame content -------------------------------------------------------------------------- */

static cigi_artpart_ctrl_t part(uint32_t id)
{
    cigi_artpart_ctrl_t a;
    memset(&a, 0, sizeof(a));
    a.entity_id = IG_OWNSHIP_ID;
    a.part_id = (uint8_t)id;
    a.part_enable = true;
    return a;
}

/** Square of the rotor speed ratio, limited to 1: the centrifugal stiffness of the blades. */
static double rotor_stiffness(const heli_t *h)
{
    double nr = h->omega / IG_OMEGA_NOMINAL_RAD_S;
    return clampd(nr * nr, 0.0, 1.0);
}

/** Coning of the main rotor, deg: thrust over weight at 100 %, droop when stopped. */
static double coning_deg(const heli_t *h)
{
    double tw = h->thrust / (IG_MASS_KG * IG_G_MPS2);
    double droop = IG_DROOP_DEG * (1.0 - rotor_stiffness(h));
    return clampd(IG_CONING_AT_1G_DEG * tw - droop, IG_CONING_MIN_DEG, IG_CONING_MAX_DEG);
}

/** Swashplate plane through the three servo attachment points: rise (m, up), tilts (deg). */
static void swashplate(const heli_t *h, double *rise, double *roll_deg, double *pitch_deg)
{
    double zf = IG_SERVO_STROKE_M * h->act[IG_ACT_FWD];
    double zl = IG_SERVO_STROKE_M * h->act[IG_ACT_LEFT];
    double zr = IG_SERVO_STROKE_M * h->act[IG_ACT_RIGHT];
    double zmid = IG_HALF * (zl + zr);
    double sx = (zf - zmid) / (IG_SWASH_FWD_ARM_M + IG_SWASH_AFT_ARM_M);
    double sy = (zr - zl) / (IG_SWASH_SIDE_ARM_M + IG_SWASH_SIDE_ARM_M);
    *rise = zmid + sx * IG_SWASH_AFT_ARM_M;
    *pitch_deg = atan(sx) * IG_DEG_PER_RAD;
    *roll_deg = -atan(sy) * IG_DEG_PER_RAD;
}

static void put_parts(ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const heli_t *h = &w->heli;
    cigi_artpart_ctrl_t a;
    double cone = coning_deg(h);
    double lag = -IG_LAG_AT_MCP_DEG * h->power_req / IG_MCP_W;
    double tilt = rotor_stiffness(h); /* a stopped rotor rests on its droop stops */
    double rise, sroll, spitch, comp;
    uint32_t k;

    a = part(IG_PART_MR_HUB);
    a.yaw_enable = true;
    a.yaw = (float)wrap360(ig->mr_azimuth_rad * IG_DEG_PER_RAD);
    (void)cigi_put_artpart_ctrl(wr, &a);
    for (k = 0u; k < IG_MR_BLADES; k++) {
        double psi = ig->mr_azimuth_rad + IG_TWO_PI * (double)k / (double)IG_MR_BLADES;
        a = part(IG_PART_MR_BLADE1 + k);
        a.roll_enable = a.pitch_enable = a.yaw_enable = true;
        a.roll = (float)(h->coll_deg - h->lon_deg * sin(psi) - h->lat_deg * cos(psi));
        a.pitch = (float)(cone + tilt * (h->beta_f * cos(psi) - h->beta_r * sin(psi)) * IG_DEG_PER_RAD);
        a.yaw = (float)lag;
        (void)cigi_put_artpart_ctrl(wr, &a);
    }
    swashplate(h, &rise, &sroll, &spitch);
    a = part(IG_PART_SWASHPLATE);
    a.z_enable = a.roll_enable = a.pitch_enable = true;
    a.z = (float)-rise;
    a.roll = (float)sroll;
    a.pitch = (float)spitch;
    (void)cigi_put_artpart_ctrl(wr, &a);
    for (k = 0u; k < (uint32_t)HELI_ACTS; k++) {
        double stroke = (k == IG_ACT_TAIL) ? IG_TAIL_SERVO_STROKE_M : IG_SERVO_STROKE_M;
        a = part(IG_PART_SERVO_FWD + k);
        a.x_enable = true;
        a.x = (float)(stroke * h->act[k]);
        (void)cigi_put_artpart_ctrl(wr, &a);
    }
    a = part(IG_PART_TR_HUB);
    a.yaw_enable = true;
    a.yaw = (float)wrap360(ig->tr_azimuth_rad * IG_DEG_PER_RAD);
    (void)cigi_put_artpart_ctrl(wr, &a);
    a = part(IG_PART_TR_BLADES);
    a.roll_enable = true;
    a.roll = (float)h->tr_deg;
    (void)cigi_put_artpart_ctrl(wr, &a);
    a = part(IG_PART_CYCLIC);
    a.roll_enable = a.pitch_enable = true;
    a.pitch = (float)(w->ck.lon * IG_CYCLIC_TRAVEL_DEG);
    a.roll = (float)(w->ck.lat * IG_CYCLIC_TRAVEL_DEG);
    (void)cigi_put_artpart_ctrl(wr, &a);
    a = part(IG_PART_COLLECTIVE);
    a.pitch_enable = true;
    a.pitch = (float)(w->ck.coll * IG_COLLECTIVE_TRAVEL_DEG);
    (void)cigi_put_artpart_ctrl(wr, &a);
    a = part(IG_PART_PEDALS);
    a.x_enable = true;
    a.x = (float)(w->ck.ped * IG_PEDAL_TRAVEL_M);
    (void)cigi_put_artpart_ctrl(wr, &a);
    comp = clampd(h->ground_force / IG_SKID_STIFFNESS_N_PER_M, 0.0, IG_SKID_TRAVEL_MAX_M);
    a = part(IG_PART_SKIDS);
    a.z_enable = true;
    a.z = (float)-comp;
    (void)cigi_put_artpart_ctrl(wr, &a);
    a = part(IG_PART_SEARCHLIGHT);
    a.yaw_enable = a.pitch_enable = true;
    a.yaw = (float)ig->search_pan_deg;
    a.pitch = (float)ig->search_tilt_deg;
    (void)cigi_put_artpart_ctrl(wr, &a);
}

/** Rates are per wall-clock second: the model's rates times the speed, zero when frozen. */
static double rate_scale(const ig_host_t *ig, const world_t *w)
{
    return (ig->paused || w->heli.crashed) ? 0.0 : ig->speed;
}

static void put_ownship(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const heli_t *h = &w->heli;
    cigi_entity_ctrl_t e;
    cigi_rate_ctrl_t r;
    double gam = ig_geo_grid_convergence(&ig->origin, h->pos[0], h->pos[1]);
    double cg = cos(gam * IG_RAD_PER_DEG), sg = sin(gam * IG_RAD_PER_DEG);
    double k = rate_scale(ig, w);
    double sp = sin(h->phi), cp = cos(h->phi);
    double ct = cos(h->theta);
    double qr = h->q * sp + h->r * cp;
    if (fabs(ct) < IG_COS_MIN) {
        ct = (ct < 0.0) ? -IG_COS_MIN : IG_COS_MIN;
    }

    memset(&e, 0, sizeof(e));
    e.entity_id = IG_OWNSHIP_ID;
    e.state = CIGI_ENTITY_ACTIVE;
    e.extrapolation = true;
    e.collision = !ig->collide_off; /* the IG tests the hull segments against its scenery */
    e.alpha = IG_ALPHA_OPAQUE;
    e.entity_type = IG_OWNSHIP_TYPE;
    e.roll = (float)(h->phi * IG_DEG_PER_RAD);
    e.pitch = (float)(h->theta * IG_DEG_PER_RAD);
    e.yaw = (float)wrap360(h->psi * IG_DEG_PER_RAD + gam);
    ig_geo_to_geo(&ig->origin, h->pos[0], h->pos[1], &e.lat, &e.lon);
    e.alt = alt_msl(ig, w);
    (void)cigi_put_entity_ctrl(wr, &e);

    memset(&r, 0, sizeof(r));
    r.entity_id = IG_OWNSHIP_ID;
    r.x_rate = (float)(k * (h->vel_ned[0] * cg - h->vel_ned[1] * sg));
    r.y_rate = (float)(k * (h->vel_ned[0] * sg + h->vel_ned[1] * cg));
    r.z_rate = (float)(k * h->vel_ned[IG_NED_DOWN]);
    r.roll_rate = (float)(k * (h->p + qr * sin(h->theta) / ct) * IG_DEG_PER_RAD);
    r.pitch_rate = (float)(k * (h->q * cp - h->r * sp) * IG_DEG_PER_RAD);
    r.yaw_rate = (float)(k * (qr / ct) * IG_DEG_PER_RAD);
    (void)cigi_put_rate_ctrl(wr, &r);
}

static void put_rotor_rates(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    cigi_rate_ctrl_t r;
    double k = rate_scale(ig, w);
    memset(&r, 0, sizeof(r));
    r.entity_id = IG_OWNSHIP_ID;
    r.apply_to_part = true;
    r.part_id = IG_PART_MR_HUB;
    r.yaw_rate = (float)(k * w->heli.omega * IG_DEG_PER_RAD);
    (void)cigi_put_rate_ctrl(wr, &r);
    r.part_id = IG_PART_TR_HUB;
    r.yaw_rate = (float)(k * w->heli.omega * IG_TR_GEAR_RATIO * IG_DEG_PER_RAD);
    (void)cigi_put_rate_ctrl(wr, &r);
}

static cigi_component_ctrl_t component(uint32_t cls, uint32_t inst, uint32_t id, uint32_t state)
{
    cigi_component_ctrl_t c;
    memset(&c, 0, sizeof(c));
    c.component_class = (uint8_t)cls;
    c.instance_id = (uint16_t)inst;
    c.component_id = (uint16_t)id;
    c.component_state = (uint8_t)state;
    return c;
}

static void put_components(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const heli_t *h = &w->heli;
    cigi_component_ctrl_t c;
    double lat, lon;
    uint32_t i;
    for (i = 0u; i < (uint32_t)IG_LIGHT_COUNT; i++) {
        c = component(CIGI_CLASS_ENTITY, IG_OWNSHIP_ID, IG_COMP_NAV_LIGHTS + i,
                      ig_host_light_on(ig, w, (ig_light_t)i) ? 1u : 0u);
        (void)cigi_put_component_ctrl(wr, &c);
    }
    const sim_lane_t *L = &w->lane[world_fcs_lane(w)];
    const bool fcs_ok = L->tlm_ok && (L->run == (uint8_t)LP_RUNNING);
    for (i = 0u; i < (uint32_t)HELI_ENGINES; i++) {
        c = component(CIGI_CLASS_ENTITY, IG_OWNSHIP_ID, IG_COMP_ENGINE1 + i, h->eng[i].lit ? 1u : 0u);
        c.data[IG_WORD_A] = cigi_word_from_float((float)h->eng[i].n1);
        c.data[IG_WORD_B] = cigi_word_from_float((float)h->eng[i].tot);
        c.data[IG_WORD_C] = cigi_word_from_float((float)h->eng[i].torque);
        c.data[IG_WORD_D] = (uint32_t)w->ck.eng_sw[i] + IG_ENG_SW_GIVEN; /* the switch on the centre stack */
        c.data[IG_WORD_E] = fcs_ok ? (uint32_t)L->tlm.eng.state[i] + IG_ENG_STATE_GIVEN : 0u; /* the FADEC's state */
        (void)cigi_put_component_ctrl(wr, &c);
    }
    c = component(CIGI_CLASS_ENTITY, IG_OWNSHIP_ID, IG_COMP_ROTOR, (nr_pct(h) > IG_NR_TURNING_PCT) ? 1u : 0u);
    c.data[IG_WORD_A] = cigi_word_from_float((float)nr_pct(h));
    c.data[IG_WORD_B] = cigi_word_from_float((float)h->thrust);
    c.data[IG_WORD_C] = cigi_word_from_float((float)h->power_req);
    c.data[IG_WORD_D] = cigi_word_from_float((float)h->vi);
    c.data[IG_WORD_E] = cigi_word_from_float((float)coning_deg(h));
    c.data[IG_WORD_F] = cigi_word_from_float((float)HELI_P_MCP); /* the IG's power scale (blade slap) */
    (void)cigi_put_component_ctrl(wr, &c);

    c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_ORIGIN, ig->geoid_known ? 1u : 0u);
    cigi_words_from_double(ig->origin.lat, &c.data[IG_WORD_A], &c.data[IG_WORD_B]);
    cigi_words_from_double(ig->origin.lon, &c.data[IG_WORD_C], &c.data[IG_WORD_D]);
    c.data[IG_WORD_E] = cigi_word_from_float((float)ig->origin.elev);
    c.data[IG_WORD_F] = cigi_word_from_float((float)(ig->geoid_known ? ig->geoid_m : 0.0));
    (void)cigi_put_component_ctrl(wr, &c);

    c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_STATE,
                  h->crashed ? (uint32_t)IG_SYS_CRASHED : (ig->paused ? (uint32_t)IG_SYS_PAUSED : (uint32_t)IG_SYS_RUNNING));
    c.data[IG_WORD_A] = cigi_word_from_float((float)ig->speed);
    c.data[IG_WORD_B] = ig->spot_serial;
    c.data[IG_WORD_C] = ((h->wow || (world_agl(w) < IG_SPOT_AIR_M)) ? IG_STATE_FLAG_GROUND : 0u) |
                        (ig->spot_pending ? IG_STATE_FLAG_CHECK : 0u) |
                        (ig->spot_moved ? IG_STATE_FLAG_MOVED : 0u) | IG_STATE_FLAG_SIM_GROUND;
    /* the simulator's ground under the aircraft: the IG draws it where it has no terrain */
    c.data[IG_WORD_D] = cigi_word_from_float((float)(ig->origin.elev + world_ground(w, h->pos[AX_X], h->pos[AX_Y])));
    c.data[IG_WORD_E] = cigi_word_from_float((float)ig->spot_dist);
    (void)cigi_put_component_ctrl(wr, &c);

    c = component(CIGI_CLASS_VIEW, IG_VIEW_ID, IG_COMP_VIEW_MODE, (uint32_t)ig->view);
    ig_geo_to_geo(&ig->origin, ig->tower_n, ig->tower_e, &lat, &lon);
    cigi_words_from_double(lat, &c.data[IG_WORD_A], &c.data[IG_WORD_B]);
    cigi_words_from_double(lon, &c.data[IG_WORD_C], &c.data[IG_WORD_D]);
    c.data[IG_WORD_E] = cigi_word_from_float((float)(ig->origin.elev + ig->tower_h));
    c.data[IG_WORD_F] = ig->view_serial;
    (void)cigi_put_component_ctrl(wr, &c);
}

/** Controller menu presses (and the host's open or close requests) for the IG's menu. */
static void put_menu(ig_host_t *ig, cigi_writer_t *wr)
{
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_MENU, 1u);
    uint32_t k[IG_MENU_KEYS];
    uint32_t i;
    memcpy(k, ig->menu_count, sizeof(k));
    for (i = 0u; i < IG_MENU_KEYS; i++) {
        k[i] += ig->menu_cmd[i];
    }
    k[IG_MENU_KEY_TOGGLE] += ig->menu_toggle;
    c.data[IG_WORD_A] = k[IG_MENU_KEY_TOGGLE];
    c.data[IG_WORD_B] = k[IG_MENU_KEY_UP];
    c.data[IG_WORD_C] = k[IG_MENU_KEY_DOWN];
    c.data[IG_WORD_D] = k[IG_MENU_KEY_SELECT];
    c.data[IG_WORD_E] = k[IG_MENU_KEY_BACK];
    c.data[IG_WORD_F] = (k[IG_MENU_KEY_LEFT] & IG_U16_MASK) | ((k[IG_MENU_KEY_RIGHT] & IG_U16_MASK) << IG_U16_BITS);
    memcpy(ig->menu_sent, k, sizeof(k));
    (void)cigi_put_component_ctrl(wr, &c);
}

/** The menu counters changed since the last Menu Input component. */
static bool menu_changed(const ig_host_t *ig)
{
    uint32_t i;
    for (i = 0u; i < IG_MENU_KEYS; i++) {
        uint32_t v = ig->menu_count[i] + ig->menu_cmd[i] + ((i == IG_MENU_KEY_TOGGLE) ? ig->menu_toggle : 0u);
        if (v != ig->menu_sent[i]) {
            return true;
        }
    }
    return false;
}

/** The aural alert to play (System Aural) and its text (System Aural Text, 4 characters a word). */
static void put_aural(ig_host_t *ig, cigi_writer_t *wr)
{
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_AURAL, ig->aural.kind);
    cigi_component_ctrl_t t = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_AURAL_TEXT, 1u);
    uint32_t i;
    c.data[IG_WORD_A] = ig->aural.seq;
    c.data[IG_WORD_B] = ig->aural.msg;
    c.data[IG_WORD_C] = ig->aural.warning_on ? 1u : 0u;
    c.data[IG_WORD_D] = ig_host_plays_aural(ig) ? 1u : 0u;
    for (i = 0u; i + 1u < IG_AURAL_TEXT_MAX; i++) {
        uint32_t ch = (uint32_t)(uint8_t)ig->aural.text[i];
        if (ch == 0u) {
            break;
        }
        t.data[i / IG_CHARS_PER_WORD] |= ch << (IG_BITS_PER_CHAR * (IG_CHARS_PER_WORD - 1u - (i % IG_CHARS_PER_WORD)));
    }
    ig->aural_sent = ig->aural.seq;
    (void)cigi_put_component_ctrl(wr, &c);
    (void)cigi_put_component_ctrl(wr, &t);
}

/** A text in a component's data words: 4 characters a word, the first in the high byte. */
static void text_words(cigi_component_ctrl_t *c, const char *text, size_t len)
{
    uint32_t i;
    for (i = 0u; i < IG_TEXT_CHARS && i < len; i++) {
        uint32_t ch = (uint32_t)(uint8_t)text[i];
        c->data[i / IG_CHARS_PER_WORD] |= ch << (IG_BITS_PER_CHAR * (IG_CHARS_PER_WORD - 1u - (i % IG_CHARS_PER_WORD)));
    }
}

/** Why the aircraft crashed, for the IG's crash screen: the model's reason in IG_CRASH_TEXT_PARTS
    components (while crashed). */
static void put_crash_text(const world_t *w, cigi_writer_t *wr)
{
    const char *why = w->heli.crash_reason;
    size_t len = strlen(why);
    uint32_t k;
    for (k = 0u; k < IG_CRASH_TEXT_PARTS; k++) {
        cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, k, IG_COMP_SYS_CRASH_TEXT,
                                            w->obs.collided ? IG_CRASH_HIT : IG_CRASH_OTHER);
        size_t at = (size_t)k * IG_TEXT_CHARS;
        if (at < len) {
            text_words(&c, why + at, len - at);
        }
        (void)cigi_put_component_ctrl(wr, &c);
    }
}

/** Room in the frame for a packet that can wait for the next one. */
static bool fits(const cigi_writer_t *wr, size_t bytes)
{
    return (wr->len <= wr->cap) && (wr->cap - wr->len >= bytes);
}

/** Hull segment definitions: one in every frame in turn, all at once for a new IG, as the frame
    has room (they never push another packet out). */
static void fill_hull(ig_host_t *ig, cigi_writer_t *wr)
{
    uint32_t todo = (ig->hull_burst > 0u) ? ig->hull_burst : 1u;
    while ((todo > 0u) && (ig->hull_n > 0u) && fits(wr, CIGI_SIZE_COLL_SEG_DEF)) {
        const ig_hull_seg_t *s;
        cigi_coll_seg_def_t d;
        if (ig->hull_next >= ig->hull_n) {
            ig->hull_next = 0u;
        }
        s = &ig->hull[ig->hull_next];
        memset(&d, 0, sizeof(d));
        d.entity_id = IG_OWNSHIP_ID;
        d.segment_id = ig->hull_next;
        d.enable = true;
        d.x1 = s->a[AX_X];
        d.y1 = s->a[AX_Y];
        d.z1 = s->a[AX_Z];
        d.x2 = s->b[AX_X];
        d.y2 = s->b[AX_Y];
        d.z2 = s->b[AX_Z];
        d.material_mask = s->mask;
        (void)cigi_put_coll_seg_def(wr, &d);
        ig->hull_next++;
        todo--;
        if (ig->hull_burst > 0u) {
            ig->hull_burst--;
        }
    }
}

/** The controller's look (R1 + right stick): the IG turns its chase or orbit camera. */
static void put_look(ig_host_t *ig, cigi_writer_t *wr)
{
    bool on = (ig->look_x != 0.0) || (ig->look_y != 0.0);
    cigi_component_ctrl_t c = component(CIGI_CLASS_VIEW, IG_VIEW_ID, IG_COMP_VIEW_LOOK, on ? 1u : 0u);
    c.data[IG_WORD_A] = cigi_word_from_float((float)ig->look_x);
    c.data[IG_WORD_B] = cigi_word_from_float((float)ig->look_y);
    c.data[IG_WORD_C] = cigi_word_from_float((float)IG_LOOK_RATE_DEG_S);
    ig->look_sent = on;
    (void)cigi_put_component_ctrl(wr, &c);
}

/** A view the host commands (sent at once, with a new serial). Until the IG shows it, or for
    IG_VIEW_ACK_MSGS of its messages, the IG's older view in its state is not followed. */
static void host_view(ig_host_t *ig, ig_view_mode_t v)
{
    ig->view = v;
    ig->view_serial++;
    ig->view_dirty = true;
    ig->view_wait = IG_VIEW_ACK_MSGS;
}

/** The next of cockpit, chase, orbit and tower from the view shown (the host follows the IG's). */
static void next_view(ig_host_t *ig)
{
    host_view(ig, (ig->view >= IG_VIEW_TOWER) ? IG_VIEW_COCKPIT : (ig_view_mode_t)((int)ig->view + 1));
}

/** Camera taps on the controller (R1): each one the next view. */
static void view_taps(ig_host_t *ig)
{
    while (ig->view_pad_seen != ig->view_pad) {
        ig->view_pad_seen++;
        next_view(ig);
    }
}

/** UTC date and time from the weather model's local mean solar time at the origin. */
static void put_celestial(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    cigi_celestial_ctrl_t c;
    struct tm t;
    double utc = w->env.hour - ig->origin.lon / IG_DEG_PER_HOUR;
    double shift = floor(utc / IG_HOURS_PER_DAY);
    int hour, minute;
    utc -= shift * IG_HOURS_PER_DAY;
    memset(&t, 0, sizeof(t));
    if (ig->date_set) {
        t.tm_year = ig->date_year - IG_TM_YEAR_BASE;
        t.tm_mon = ig->date_month - IG_TM_MONTH_BASE;
        t.tm_mday = ig->date_day;
    } else {
        time_t now = time(NULL);
        const struct tm *lt = localtime(&now);
        if (lt != NULL) {
            t = *lt;
        }
    }
    t.tm_mday += (int)shift;
    t.tm_hour = IG_NOON_H;
    t.tm_min = 0;
    t.tm_sec = 0;
    t.tm_isdst = -1;
    (void)mktime(&t);
    hour = (int)floor(utc);
    minute = (int)floor((utc - (double)hour) * IG_MINUTES_PER_HOUR);
    if (minute >= (int)IG_MINUTES_PER_HOUR) {
        minute = (int)IG_MINUTES_PER_HOUR - 1;
    }
    memset(&c, 0, sizeof(c));
    c.hour = (uint8_t)hour;
    c.minute = (uint8_t)minute;
    c.ephemeris = c.sun = c.moon = c.stars = c.date_valid = true;
    c.date = (uint32_t)(t.tm_mon + IG_TM_MONTH_BASE) * CIGI_DATE_MONTH_SCALE + (uint32_t)t.tm_mday * CIGI_DATE_DAY_SCALE +
             (uint32_t)(t.tm_year + IG_TM_YEAR_BASE);
    c.star_intensity = (float)IG_PERCENT;
    (void)cigi_put_celestial_ctrl(wr, &c);
}

static double humidity_pct(const world_t *w)
{
    double fog = clampd((IG_FOG_VIS_M - w->env.vis) / IG_FOG_VIS_M, 0.0, 1.0);
    double wet = (w->env.rain > fog) ? w->env.rain : fog;
    return IG_HUMIDITY_DRY_PCT + (IG_HUMIDITY_WET_PCT - IG_HUMIDITY_DRY_PCT) * clampd(wet, 0.0, 1.0);
}

static uint32_t cloud_type(const world_t *w)
{
    double cover = w->env.cloud_cover, rain = w->env.rain;
    if (cover <= 0.0) {
        return CIGI_CLOUD_NONE;
    }
    if (cover >= IG_COVER_OVERCAST) {
        return (rain > 0.0) ? CIGI_CLOUD_NIMBOSTRATUS : CIGI_CLOUD_STRATUS;
    }
    if (cover >= IG_COVER_BROKEN) {
        return (rain > IG_RAIN_HEAVY) ? CIGI_CLOUD_CUMULONIMBUS : CIGI_CLOUD_STRATOCUMULUS;
    }
    return CIGI_CLOUD_CUMULUS;
}

static void put_weather(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const world_env_t *env = &w->env;
    cigi_atmos_ctrl_t a;
    cigi_weather_ctrl_t c;
    double hum = humidity_pct(w);
    double rain = clampd(env->rain, 0.0, 1.0);
    double cover = clampd(env->cloud_cover, 0.0, 1.0);

    memset(&a, 0, sizeof(a));
    a.model_enable = true;
    a.humidity = (uint8_t)lround(hum);
    a.air_temp = (float)env->oat;
    a.visibility = (float)env->vis;
    a.wind_h = (float)w->wind_speed;
    a.wind_dir = (float)wrap360(w->wind_from);
    a.pressure = (float)IG_QNH_HPA;
    (void)cigi_put_atmos_ctrl(wr, &a);

    memset(&c, 0, sizeof(c));
    c.layer_id = CIGI_LAYER_CLOUD1;
    c.humidity = (uint8_t)lround(hum);
    c.enable = cover > 0.0;
    c.scud = cover >= IG_COVER_BROKEN;
    c.cloud_type = (uint8_t)cloud_type(w);
    c.lightning = c.cloud_type == CIGI_CLOUD_CUMULONIMBUS;
    c.scope = CIGI_SCOPE_GLOBAL;
    c.severity = (uint8_t)lround(rain * CIGI_SEVERITY_MAX);
    c.air_temp = (float)env->oat;
    c.visibility = (float)IG_CLOUD_VIS_M;
    c.coverage = (float)(cover * IG_PERCENT);
    c.base = (float)(ig->origin.elev + env->cloud_base);
    c.thickness = (float)(IG_CLOUD_THICK_MIN_M + IG_CLOUD_THICK_PER_COVER_M * cover);
    c.transition = (float)IG_CLOUD_TRANSITION_M;
    c.wind_h = (float)w->wind_speed;
    c.wind_dir = (float)wrap360(w->wind_from);
    c.pressure = (float)IG_QNH_HPA;
    (void)cigi_put_weather_ctrl(wr, &c);

    memset(&c, 0, sizeof(c));
    c.layer_id = CIGI_LAYER_RAIN;
    c.humidity = (uint8_t)lround(hum);
    c.enable = rain > 0.0;
    c.scope = CIGI_SCOPE_GLOBAL;
    c.severity = (uint8_t)lround(rain * CIGI_SEVERITY_MAX);
    c.air_temp = (float)env->oat;
    c.visibility = (float)env->vis;
    c.coverage = (float)(rain * IG_PERCENT);
    c.base = (float)ig->origin.elev;
    c.thickness = (float)env->cloud_base;
    c.wind_h = (float)w->wind_speed;
    c.wind_dir = (float)wrap360(w->wind_from);
    c.pressure = (float)IG_QNH_HPA;
    (void)cigi_put_weather_ctrl(wr, &c);
}

/** Where the IG finds the display pages: the simulator's web server port (1 Hz). */
static void put_web(const ig_host_t *ig, cigi_writer_t *wr)
{
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_WEB, 1u);
    c.data[IG_WORD_A] = ig->http_port;
    c.data[IG_WORD_B] = ig->pid; /* which simulator the IG shows */
    (void)cigi_put_component_ctrl(wr, &c);
}

/** Engaged autopilot modes of the flight computers (AP_* bits, from the lane whose telemetry the
    simulator shows); *valid: that telemetry is coming. */
static uint32_t ap_modes(const world_t *w, bool *valid)
{
    const sim_lane_t *L = &w->lane[world_fcs_lane(w)];
    bool ok = L->tlm_ok && (L->run == (uint8_t)LP_RUNNING);
    if (valid != NULL) {
        *valid = ok;
    }
    return ok ? (uint32_t)L->tlm.fcs.ap : 0u;
}

/** The pilot aids of the IG's menu (10 Hz): engaged autopilot modes, what the simulator takes; and
    the cockpit's master warning and caution lamps. */
static void put_aids(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_AIDS, 1u);
    bool fcs = false;
    c.data[IG_WORD_A] = ap_modes(w, &fcs);
    c.data[IG_WORD_B] = IG_AIDS_FLAG_REQUESTS | (fcs ? IG_AIDS_FLAG_FCS : 0u) | (ig->guide ? IG_AIDS_FLAG_GUIDE : 0u) |
                        (ig->advice_on ? IG_AIDS_FLAG_ADVICE : 0u) | (ig->help_on ? IG_AIDS_FLAG_HELP : 0u) |
                        (w->annunc.master_warning ? IG_AIDS_FLAG_MASTER_WARNING : 0u) |
                        (w->annunc.master_caution ? IG_AIDS_FLAG_MASTER_CAUTION : 0u);
    (void)cigi_put_component_ctrl(wr, &c);
}

/** Glance presses (controller D-pad left and "ig glance"): each one turns the IG's cockpit view to
    the panel or back. */
static unsigned glance_count(const ig_host_t *ig)
{
    return ig->glance_pad + ig->glance_cmd;
}

/** Vision camera inset presses (controller R3 and "ig camera"): each one shows or hides the IG's
    picture of the vision camera. */
static unsigned viscam_count(const ig_host_t *ig)
{
    return ig->viscam_pad + ig->viscam_cmd;
}

/** The vision camera (10 Hz; the left camera of the forward pair, sim/camera_params.h): its place,
    pitch, focal length, picture size and rate, whether it is powered; and the inset presses. */
static void put_viscam(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    cigi_component_ctrl_t c;
    c = component(CIGI_CLASS_VIEW, IG_VISCAM_VIEW_ID, IG_COMP_VIEW_VISCAM, w->cam.on ? 1u : 0u);
    c.data[IG_WORD_A] = cigi_word_from_float((float)CAM_POS_X_M);
    c.data[IG_WORD_B] = cigi_word_from_float((float)(-CAM_HALF * CAM_BASELINE_M));
    c.data[IG_WORD_C] = cigi_word_from_float((float)CAM_POS_Z_M);
    c.data[IG_WORD_D] = cigi_word_from_float((float)(-CAM_TILT_DEG));
    c.data[IG_WORD_E] = cigi_word_from_float((float)CAM_F_PX);
    c.data[IG_WORD_F] = ((uint32_t)CAM_W & IG_VISCAM_SIZE_MASK) | (((uint32_t)CAM_H & IG_VISCAM_SIZE_MASK) << IG_VISCAM_H_SHIFT) |
                        ((uint32_t)(WORLD_STEPS_PER_S / CAM_PERIOD_STEPS) << IG_VISCAM_FPS_SHIFT);
    (void)cigi_put_component_ctrl(wr, &c);
    c = component(CIGI_CLASS_VIEW, IG_VISCAM_VIEW_ID, IG_COMP_VIEW_VISCAM_PRESS, 1u);
    c.data[IG_WORD_A] = viscam_count(ig);
    (void)cigi_put_component_ctrl(wr, &c);
}

static void put_view(ig_host_t *ig, cigi_writer_t *wr)
{
    cigi_view_def_t d;
    cigi_view_ctrl_t v;
    cigi_component_ctrl_t g;
    memset(&d, 0, sizeof(d));
    d.view_id = IG_VIEW_ID;
    d.group_id = IG_VIEW_GROUP;
    d.near_enable = d.far_enable = d.left_enable = d.right_enable = true;
    d.near_m = (float)IG_NEAR_M;
    d.far_m = (float)IG_FAR_M;
    d.left = (float)(-IG_HALF * ig->fov_deg);
    d.right = (float)(IG_HALF * ig->fov_deg);
    (void)cigi_put_view_def(wr, &d);
    memset(&v, 0, sizeof(v));
    v.view_id = IG_VIEW_ID;
    v.group_id = IG_VIEW_GROUP;
    v.entity_id = IG_OWNSHIP_ID;
    v.x_enable = v.y_enable = v.z_enable = v.roll_enable = v.pitch_enable = v.yaw_enable = true;
    v.x = (float)IG_EYE_X_M;
    v.y = (float)IG_EYE_Y_M;
    v.z = (float)IG_EYE_Z_M;
    v.pitch = (float)IG_VIEW_PITCH_DEG; /* the resting look (the ground station's cockpit camera) */
    v.yaw = (float)IG_VIEW_YAW_DEG;
    (void)cigi_put_view_ctrl(wr, &v);
    g = component(CIGI_CLASS_VIEW, IG_VIEW_ID, IG_COMP_VIEW_GLANCE, 1u);
    ig->glance_sent = glance_count(ig);
    g.data[IG_WORD_A] = ig->glance_sent;
    g.data[IG_WORD_B] = cigi_word_from_float((float)IG_GLANCE_YAW_DEG);
    g.data[IG_WORD_C] = cigi_word_from_float((float)IG_GLANCE_PITCH_DEG);
    g.data[IG_WORD_D] = cigi_word_from_float((float)IG_GLANCE_FOV_DEG);
    g.data[IG_WORD_E] = cigi_word_from_float((float)IG_GLANCE_TIME_S);
    g.data[IG_WORD_F] = cigi_word_from_float((float)IG_GLANCE_HOLD_S);
    (void)cigi_put_component_ctrl(wr, &g);
}

/** Lead of the ownship's terrain request, s of wall time: the answer is used from its arrival to
    the next one, so the point asked is where the aircraft is in the middle of that time. */
static double hot_lead_s(const ig_host_t *ig)
{
    double trip = ig->latency_valid ? ig->latency_s : 0.0;
    return clampd(trip + IG_HALF * (double)IG_HOT_EVERY / IG_FRAME_HZ, 0.0, IG_HOT_LEAD_MAX_S);
}

static void put_hot(ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const heli_t *h = &w->heli;
    cigi_hot_req_t q;
    uint32_t i;
    ig_hot_ask_t *a = &ig->ask[ig->host_frame % IG_HOT_ASKS];
    double lead = rate_scale(ig, w) * hot_lead_s(ig); /* simulation time: nothing while frozen */
    double n = h->pos[AX_X] + h->vel_ned[AX_X] * lead;
    double e = h->pos[AX_Y] + h->vel_ned[AX_Y] * lead;
    memset(&q, 0, sizeof(q));
    q.hot_id = IG_HOT_ID_OWNSHIP;
    q.request_type = CIGI_HOT_TYPE_HOT;
    q.coord = CIGI_HOT_COORD_GEODETIC;
    ig_geo_to_geo(&ig->origin, n, e, &q.lat, &q.lon);
    q.alt = alt_msl(ig, w);
    if (cigi_put_hot_req(wr, &q) == CIGI_OK) {
        a->used = true;
        a->frame = ig->host_frame;
        a->n = n;
        a->e = e;
        a->start = w->start_serial;
        a->skids = heli_height(h) - h->vel_ned[IG_NED_DOWN] * lead - HELI_SKID_Z;
        a->air = !h->wow;
    }
    for (i = 0u; i < IG_HOT_QUERIES; i++) {
        const ig_hot_query_t *p = &ig->query[i];
        if (p->used && !p->answered) {
            q.hot_id = (uint16_t)(i + 1u);
            ig_geo_to_geo(&ig->origin, p->n, p->e, &q.lat, &q.lon);
            q.alt = ig->origin.elev;
            (void)cigi_put_hot_req(wr, &q);
        }
    }
}

/* ---- Obstacles and the mission destination -------------------------------------------------- */

/** The planner's proximity alert as an obstacle number (0: none): its index + 1 names the obstacle
    of the set last uploaded with the route. */
static uint16_t prox_obstacle(const world_t *w)
{
    const sim_lane_t *L = &w->lane[world_fcs_lane(w)];
    uint32_t k;
    if (!L->tlm_ok || (L->run != (uint8_t)LP_RUNNING) || (L->tlm.fcs.fms.prox == 0u)) {
        return 0u;
    }
    k = (uint32_t)L->tlm.fcs.fms.prox - 1u;
    return (k < (uint32_t)w->obs.n_up) ? w->obs.up_id[k] : 0u;
}

/** The mission destination: the last waypoint of the uploaded route when it is a landing (false: none),
    as the obstacle scenarios have it (sim/obstacles.c). */
static bool destination(const world_t *w, double *n, double *e)
{
    const sim_route_t *r = &w->mis.loc;
    if (!w->mis.uploaded || (r->n == 0u) || (r->n > (uint8_t)HAL_ROUTE_MAX) || (r->wpt[r->n - 1u].type != (uint8_t)HAL_WPT_LAND)) {
        return false;
    }
    *n = r->wpt[r->n - 1u].n;
    *e = r->wpt[r->n - 1u].e;
    return true;
}

static void put_entity_gone(cigi_writer_t *wr, uint32_t id)
{
    cigi_entity_ctrl_t e;
    memset(&e, 0, sizeof(e));
    e.entity_id = (uint16_t)id;
    e.state = CIGI_ENTITY_DESTROYED;
    e.alpha = IG_ALPHA_OPAQUE;
    (void)cigi_put_entity_ctrl(wr, &e);
}

/** Obstacle k of the set: its entity (the centre of its bottom, its heading from true north) and its
    shape component. */
static void put_obstacle(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr, uint32_t k)
{
    const sim_obst_t *o = &w->obs.o[k];
    cigi_entity_ctrl_t e;
    cigi_component_ctrl_t c;
    double ground = world_ground(w, o->n, o->e);
    memset(&e, 0, sizeof(e));
    e.entity_id = (uint16_t)(IG_OBST_ENTITY_BASE + k);
    e.state = CIGI_ENTITY_ACTIVE;
    e.alpha = IG_ALPHA_OPAQUE;
    e.entity_type = (uint16_t)(IG_OBST_TYPE_BASE + o->shape);
    e.yaw = (float)wrap360(o->hdg + ig_geo_grid_convergence(&ig->origin, o->n, o->e));
    ig_geo_to_geo(&ig->origin, o->n, o->e, &e.lat, &e.lon);
    e.alt = ig->origin.elev + o->bottom;
    (void)cigi_put_entity_ctrl(wr, &e);
    c = component(CIGI_CLASS_ENTITY, IG_OBST_ENTITY_BASE + k, IG_COMP_OBST_SHAPE, o->shape);
    c.data[IG_WORD_A] = cigi_word_from_float((float)o->half_len);
    c.data[IG_WORD_B] = cigi_word_from_float((float)o->half_wid);
    c.data[IG_WORD_C] = cigi_word_from_float((float)(o->top - o->bottom));
    c.data[IG_WORD_D] = ((o->bottom - ground < IG_OBST_GROUNDED_M) ? IG_OBST_FLAG_GROUNDED : 0u) | (o->hidden ? IG_OBST_FLAG_HIDDEN : 0u);
    c.data[IG_WORD_E] = (uint32_t)o->id | ((uint32_t)o->group << IG_OBST_GROUP_SHIFT);
    (void)cigi_put_component_ctrl(wr, &c);
}

/** The destination marker's entity: on the IG's terrain (Ground/Ocean Clamp). */
static void put_destination(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr, double n, double e)
{
    cigi_entity_ctrl_t d;
    memset(&d, 0, sizeof(d));
    d.entity_id = IG_DEST_ENTITY_ID;
    d.state = CIGI_ENTITY_ACTIVE;
    d.clamp = CIGI_CLAMP_NON_CONFORMAL;
    d.alpha = IG_ALPHA_OPAQUE;
    d.entity_type = IG_DEST_TYPE;
    ig_geo_to_geo(&ig->origin, n, e, &d.lat, &d.lon);
    d.alt = ig->origin.elev + world_ground(w, n, e);
    (void)cigi_put_entity_ctrl(wr, &d);
}

/** One slot: an obstacle (0 .. HAL_OBST_MAX - 1) or the destination (HAL_OBST_MAX); a slot no longer
    used is destroyed IG_OBST_GONE_SENDS times, then left alone. */
static void put_slot(ig_host_t *ig, const world_t *w, cigi_writer_t *wr, uint32_t k)
{
    double n, e;
    bool used = (k < (uint32_t)HAL_OBST_MAX) ? (k < (uint32_t)w->obs.n) : destination(w, &n, &e);
    uint32_t id = (k < (uint32_t)HAL_OBST_MAX) ? IG_OBST_ENTITY_BASE + k : IG_DEST_ENTITY_ID;
    if (used) {
        if (k < (uint32_t)HAL_OBST_MAX) {
            put_obstacle(ig, w, wr, k);
        } else {
            put_destination(ig, w, wr, n, e);
        }
        ig->obst_gone[k] = (uint8_t)IG_OBST_GONE_SENDS;
    } else if (ig->obst_gone[k] > 0u) {
        put_entity_gone(wr, id);
        ig->obst_gone[k]--;
    }
}

/** The obstacles and the destination marker: one slot in every frame in turn, every slot at once
    after a change of the set or for a new IG, as the frame has room (never pushing another packet
    out). */
static void fill_obstacles(ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    uint32_t todo;
    double n = 0.0, e = 0.0;
    bool dest = destination(w, &n, &e);
    if ((w->obs.rev != ig->obst_rev) || (dest != ig->dest_on) || (dest && ((n != ig->dest_n) || (e != ig->dest_e)))) {
        ig->obst_rev = w->obs.rev;
        ig->dest_on = dest;
        ig->dest_n = n;
        ig->dest_e = e;
        ig->obst_burst = IG_OBST_SLOTS;
    }
    todo = (ig->obst_burst > 0u) ? ig->obst_burst : IG_FILL_STEADY;
    while ((todo > 0u) && fits(wr, CIGI_SIZE_ENTITY_CTRL + CIGI_SIZE_COMPONENT_CTRL)) {
        uint32_t k = ig->obst_next;
        ig->obst_next = (k + 1u) % IG_OBST_SLOTS;
        put_slot(ig, w, wr, k);
        todo--;
        if (ig->obst_burst > 0u) {
            ig->obst_burst--;
        }
    }
}

/** The obstacle set: its revision and count, the obstacle of the proximity alert and the one hit,
    whether the destination is marked (10 Hz). */
static void put_obstacle_set(const world_t *w, cigi_writer_t *wr)
{
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_OBST, 1u);
    double n, e;
    c.data[IG_WORD_A] = w->obs.rev;
    c.data[IG_WORD_B] = w->obs.n;
    c.data[IG_WORD_C] = prox_obstacle(w);
    c.data[IG_WORD_D] = w->obs.collided ? w->obs.hit_id : 0u;
    c.data[IG_WORD_E] = destination(w, &n, &e) ? IG_SET_FLAG_DEST : 0u;
    (void)cigi_put_component_ctrl(wr, &c);
}

/* ---- The FMS route and the vision computer's sensed obstacles ------------------------------- */

/** The path the FMS flies, from the lane whose telemetry the ground station shows (sim/fms_path.c):
    false when there is none. */
static bool route_path(const world_t *w, const fcs_plan_pt_t **pt, uint8_t *n, uint32_t *crc, bool *current)
{
    return sim_fms_path_points(w, world_fcs_lane(w), pt, n, crc, current);
}

/** The FMS's frame: the route's reference point (fcs_fms_route_local) and elevation. */
static void route_frame(const world_t *w, ig_geo_origin_t *o)
{
    ig_geo_set_origin(o, (double)w->mis.up.ref.lat * IG_DEG_PER_GEO_CODE, (double)w->mis.up.ref.lon * IG_DEG_PER_GEO_CODE,
                      (double)w->mis.up.ref_elev_cm / IG_CM_PER_M);
}

/** A place of the FMS's frame (m from the route's reference point) in the IG's, deg: through the
    simulator's frame, as the aircraft and the obstacles are sent. */
static void route_geo(const ig_host_t *ig, const world_t *w, const ig_geo_origin_t *rf, double n, double e, double *lat,
                      double *lon)
{
    double wn, we;
    ig_geo_to_geo(rf, n, e, lat, lon);
    world_geo_local(w, *lat, *lon, &wn, &we);
    ig_geo_to_geo(&ig->origin, wn, we, lat, lon);
}

/** Longitude difference a - b, deg, -180 to 180. */
static double lon_diff(double a, double b)
{
    return wrap360(a - b + IG_HALF_CIRCLE_DEG) - IG_HALF_CIRCLE_DEG;
}

/** Follow the FMS's path: a new route serial and every point at once when it changed (a new path or
    route, a new IG origin), and when it ends. */
static void route_update(ig_host_t *ig, const world_t *w)
{
    const fcs_plan_pt_t *pt = NULL;
    uint8_t n = 0u;
    uint32_t crc = 0u;
    bool current = false;
    bool on = route_path(w, &pt, &n, &crc, &current);
    uint32_t id = on ? w->lane[world_fcs_lane(w)].tlm.fcs.fms.route_id : 0u;
    bool moved = (ig->route_origin.lat != ig->origin.lat) || (ig->route_origin.lon != ig->origin.lon) ||
                 (ig->route_origin.elev != ig->origin.elev);
    if ((on != ig->route_on) || (on && ((crc != ig->route_crc) || (n != ig->route_n) || (id != ig->route_id) || moved))) {
        ig_geo_origin_t rf;
        ig->route_on = on;
        ig->route_crc = crc;
        ig->route_n = n;
        ig->route_id = id;
        ig->route_origin = ig->origin;
        ig->route_serial++;
        ig->route_next = 0u;
        ig->route_burst = on ? n : 0u;
        if (on) {
            route_frame(w, &rf);
            route_geo(ig, w, &rf, 0.0, 0.0, &ig->route_ref_lat, &ig->route_ref_lon);
        }
    }
}

/** The fly-by turn radius at point k as the FMS plans it (fcs_fms_turn_plan) at the speed of the leg
    to it, m; 0 where the point is flown over, is an end or the track hardly changes. */
static double route_turn(const fcs_plan_pt_t *pt, uint8_t n, uint32_t k)
{
    fcs_fms_turn_t t = { 0.0f, 0.0f, 0.0f };
    double n1, e1, n2, e2, l1, l2;
    if ((k == 0u) || ((k + 1u) >= (uint32_t)n) || (pt[k].type != (uint8_t)HAL_WPT_FLYBY)) {
        return 0.0;
    }
    n1 = (double)pt[k].n - (double)pt[k - 1u].n;
    e1 = (double)pt[k].e - (double)pt[k - 1u].e;
    n2 = (double)pt[k + 1u].n - (double)pt[k].n;
    e2 = (double)pt[k + 1u].e - (double)pt[k].e;
    l1 = sqrt(n1 * n1 + e1 * e1);
    l2 = sqrt(n2 * n2 + e2 * e2);
    if ((l1 <= 0.0) || (l2 <= 0.0) ||
        !fcs_fms_turn_plan((azos_f32)(n1 / l1), (azos_f32)(e1 / l1), (azos_f32)(n2 / l2), (azos_f32)(e2 / l2), pt[k].spd,
                           (azos_f32)l1, (azos_f32)l2, &t)) {
        return 0.0;
    }
    return (double)t.radius;
}

/** The route (10 Hz): its reference point in the IG's frame, serial, points, active point, path state
    and flags; State 0 when there is none. */
static void put_route(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const sim_lane_t *L = &w->lane[world_fcs_lane(w)];
    const fcs_fms_tlm_t *t = &L->tlm.fcs.fms;
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_ROUTE, ig->route_on ? 1u : 0u);
    c.data[IG_WORD_E] = ig->route_serial;
    if (ig->route_on) {
        const fcs_plan_pt_t *pt = NULL;
        uint8_t n = 0u;
        uint32_t crc = 0u, flags;
        bool current = false;
        (void)route_path(w, &pt, &n, &crc, &current);
        flags = (((t->flags & (uint8_t)FMS_F_ENGAGED) != 0u) ? IG_ROUTE_FLAG_ENGAGED : 0u) |
                (((t->phase != (uint8_t)FMS_PREFLIGHT) && (t->phase != (uint8_t)FMS_LANDED)) ? IG_ROUTE_FLAG_UNDERWAY : 0u) |
                (((t->flags & (uint8_t)FMS_F_TURN) != 0u) ? IG_ROUTE_FLAG_TURN : 0u) | (current ? 0u : IG_ROUTE_FLAG_REPLAN);
        cigi_words_from_double(ig->route_ref_lat, &c.data[IG_WORD_A], &c.data[IG_WORD_B]);
        cigi_words_from_double(ig->route_ref_lon, &c.data[IG_WORD_C], &c.data[IG_WORD_D]);
        c.data[IG_WORD_F] = (uint32_t)ig->route_n | ((uint32_t)t->path_leg << IG_ROUTE_ACTIVE_SHIFT) |
                            ((uint32_t)t->path_state << IG_ROUTE_STATE_SHIFT) | (flags << IG_ROUTE_FLAGS_SHIFT);
    }
    (void)cigi_put_component_ctrl(wr, &c);
}

/** Point k of the route: from the reference point, deg; altitude above mean sea level in the IG's
    frame; fly-by turn radius; type, planner flags and route waypoint; the route serial. */
static void put_route_point(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr, const fcs_plan_pt_t *pt, uint8_t n,
                            uint32_t k)
{
    const fcs_plan_pt_t *p = &pt[k];
    ig_geo_origin_t rf;
    double lat, lon;
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, k, IG_COMP_SYS_ROUTE_PT, 1u);
    route_frame(w, &rf);
    route_geo(ig, w, &rf, (double)p->n, (double)p->e, &lat, &lon);
    c.data[IG_WORD_A] = cigi_word_from_float((float)(lat - ig->route_ref_lat));
    c.data[IG_WORD_B] = cigi_word_from_float((float)lon_diff(lon, ig->route_ref_lon));
    c.data[IG_WORD_C] = cigi_word_from_float((float)(ig->origin.elev + (rf.elev + (double)p->alt - w->geo_elev)));
    c.data[IG_WORD_D] = cigi_word_from_float((float)route_turn(pt, n, k));
    c.data[IG_WORD_E] = (uint32_t)p->type | ((uint32_t)p->flags << IG_RPT_FLAGS_SHIFT) | ((uint32_t)p->wpt << IG_RPT_WPT_SHIFT);
    c.data[IG_WORD_F] = ig->route_serial;
    (void)cigi_put_component_ctrl(wr, &c);
}

/** The route's points: one in every frame in turn, all at once after a change or for a new IG, as the
    frame has room. */
static void fill_route(ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const fcs_plan_pt_t *pt = NULL;
    uint8_t n = 0u;
    uint32_t crc = 0u, todo;
    bool current = false;
    if (!ig->route_on || !route_path(w, &pt, &n, &crc, &current) || (n != ig->route_n)) {
        return;
    }
    todo = (ig->route_burst > 0u) ? ig->route_burst : IG_ROUTE_FILL_STEADY;
    while ((todo > 0u) && fits(wr, CIGI_SIZE_COMPONENT_CTRL)) {
        uint32_t k = ig->route_next % (uint32_t)n;
        ig->route_next = (k + 1u) % (uint32_t)n;
        put_route_point(ig, w, wr, pt, n, k);
        todo--;
        if (ig->route_burst > 0u) {
            ig->route_burst--;
        }
    }
}

/** The vision computer (10 Hz): powered, cameras powered, its newest report's status, obstacles,
    counters and age; the IG's vision camera inset shows them. */
static void put_vision(const world_t *w, cigi_writer_t *wr)
{
    const hal_vis_report_t *r = sim_vision_newest(w, NULL);
    cigi_component_ctrl_t c = component(CIGI_CLASS_SYSTEM, 0u, IG_COMP_SYS_VISION, (r != NULL) ? 1u : 0u);
    c.data[IG_WORD_A] = (w->vis.on ? IG_VIS_FLAG_ON : 0u) | ((r != NULL) ? IG_VIS_FLAG_REPORT : 0u) |
                        (w->cam.on ? IG_VIS_FLAG_CAMERAS : 0u);
    if (r != NULL) {
        c.data[IG_WORD_B] = r->status;
        c.data[IG_WORD_C] = r->n;
        c.data[IG_WORD_D] = r->count;
        c.data[IG_WORD_E] = r->seq;
        c.data[IG_WORD_F] = r->age_ms;
    }
    (void)cigi_put_component_ctrl(wr, &c);
}

/** Sensed obstacle k of the vision computer's newest report: its entity (the centre of the bottom of
    its box, on the simulator's ground, its length axis from true north) and its box component. */
static void put_sensed(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr, const hal_vis_report_t *r, uint32_t k)
{
    const hal_vis_obst_t *o = &r->obst[k];
    ig_geo_origin_t wo;
    cigi_entity_ctrl_t e;
    cigi_component_ctrl_t c;
    double n, e_m, ground, top;
    world_geo_local(w, (double)o->pos.lat * IG_DEG_PER_GEO_CODE, (double)o->pos.lon * IG_DEG_PER_GEO_CODE, &n, &e_m);
    ig_geo_set_origin(&wo, w->geo_lat, w->geo_lon, w->geo_elev);
    ground = world_ground(w, n, e_m);
    top = (double)o->top - w->geo_elev; /* above the simulator's zero, as the ground */
    memset(&e, 0, sizeof(e));
    e.entity_id = (uint16_t)(IG_SENSED_ENTITY_BASE + k);
    e.state = CIGI_ENTITY_ACTIVE;
    e.alpha = IG_ALPHA_OPAQUE;
    e.entity_type = (uint16_t)IG_SENSED_TYPE;
    e.yaw = (float)wrap360((double)o->hdg_deg - ig_geo_grid_convergence(&wo, n, e_m) + ig_geo_grid_convergence(&ig->origin, n, e_m));
    ig_geo_to_geo(&ig->origin, n, e_m, &e.lat, &e.lon);
    e.alt = ig->origin.elev + ground;
    (void)cigi_put_entity_ctrl(wr, &e);
    c = component(CIGI_CLASS_ENTITY, IG_SENSED_ENTITY_BASE + k, IG_COMP_SENSED_BOX,
                  (((o->flags & (uint8_t)HAL_VIS_OF_OPEN) != 0u) ? IG_SENSED_FLAG_OPEN : 0u) |
                      (((o->flags & (uint8_t)HAL_VIS_OF_NEW) != 0u) ? IG_SENSED_FLAG_NEW : 0u));
    c.data[IG_WORD_A] = cigi_word_from_float(o->half_len);
    c.data[IG_WORD_B] = cigi_word_from_float(o->half_wid);
    c.data[IG_WORD_C] = cigi_word_from_float((float)((top - ground > IG_SENSED_MIN_HEIGHT_M) ? top - ground : IG_SENSED_MIN_HEIGHT_M));
    c.data[IG_WORD_D] = (uint32_t)o->id | ((uint32_t)o->conf << IG_SENSED_CONF_SHIFT) | ((uint32_t)o->age << IG_SENSED_AGE_SHIFT);
    c.data[IG_WORD_E] = r->seq;
    (void)cigi_put_component_ctrl(wr, &c);
}

/** The sensed boxes: every slot at once for each new report or a new IG, one in every frame in turn
    otherwise; a slot no longer used is destroyed IG_OBST_GONE_SENDS times, then left alone. */
static void fill_sensed(ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    const hal_vis_report_t *r = sim_vision_newest(w, NULL);
    uint32_t n = (r != NULL) ? (uint32_t)r->n : 0u;
    uint32_t seq = (r != NULL) ? r->count : 0u;
    uint32_t todo;
    if (n > (uint32_t)HAL_VIS_OBST_MAX) {
        n = HAL_VIS_OBST_MAX;
    }
    if (seq != ig->sens_seq) {
        ig->sens_seq = seq;
        ig->sens_burst = HAL_VIS_OBST_MAX;
    }
    todo = (ig->sens_burst > 0u) ? ig->sens_burst : IG_FILL_STEADY;
    while ((todo > 0u) && fits(wr, CIGI_SIZE_ENTITY_CTRL + CIGI_SIZE_COMPONENT_CTRL)) {
        uint32_t k = ig->sens_next;
        ig->sens_next = (k + 1u) % (uint32_t)HAL_VIS_OBST_MAX;
        if (k < n) {
            put_sensed(ig, w, wr, r, k);
            ig->sens_gone[k] = (uint8_t)IG_OBST_GONE_SENDS;
        } else if (ig->sens_gone[k] > 0u) {
            put_entity_gone(wr, IG_SENSED_ENTITY_BASE + k);
            ig->sens_gone[k]--;
        }
        todo--;
        if (ig->sens_burst > 0u) {
            ig->sens_burst--;
        }
    }
}

size_t ig_host_build_frame(ig_host_t *ig, const world_t *w, double now_s, uint8_t *buf, size_t cap)
{
    cigi_writer_t wr;
    cigi_ig_ctrl_t c;
    uint32_t f = ig->host_frame;
    double dt;

    /* rotor azimuths follow simulation time (they stand still while paused) */
    dt = ig->have_last_us ? (double)(w->us - ig->last_us) * IG_S_PER_US : 0.0;
    if (dt < 0.0) {
        dt = 0.0;
    }
    ig->mr_azimuth_rad = fmod(ig->mr_azimuth_rad + w->heli.omega * dt, IG_TWO_PI);
    ig->tr_azimuth_rad = fmod(ig->tr_azimuth_rad + w->heli.omega * IG_TR_GEAR_RATIO * dt, IG_TWO_PI);
    ig->last_us = w->us;
    ig->have_last_us = true;

    cigi_writer_init(&wr, buf, cap);
    memset(&c, 0, sizeof(c));
    c.database = IG_DATABASE;
    c.ig_mode = CIGI_IG_MODE_OPERATE;
    c.timestamp_valid = true;
    c.extrapolation = true;
    c.host_frame = f;
    c.timestamp = (uint32_t)((w->us - w->epoch_ms * IG_US_PER_MS) / CIGI_US_PER_TICK); /* the ground station's sim time */
    c.last_ig_frame = ig->ig_frame;
    (void)cigi_put_ig_ctrl(&wr, &c);
    put_ownship(ig, w, &wr);
    put_parts(ig, w, &wr);
    put_rotor_rates(ig, w, &wr);
    if ((f % IG_COMPONENT_EVERY) == IG_COMPONENT_PHASE) {
        put_components(ig, w, &wr);
    }
    if (ig->env_dirty || ((f % IG_ENV_EVERY) == IG_ENV_PHASE)) {
        put_celestial(ig, w, &wr);
        put_weather(ig, w, &wr);
        ig->env_dirty = false;
    }
    if (ig->view_dirty || (glance_count(ig) != ig->glance_sent) || ((f % IG_VIEW_EVERY) == IG_VIEW_PHASE)) {
        put_view(ig, &wr);
        ig->view_dirty = false;
    }
    if ((f % IG_HOT_EVERY) == IG_HOT_PHASE) {
        put_hot(ig, w, &wr);
    }
    if ((ig->http_port != 0u) && ((f % IG_WEB_EVERY) == IG_WEB_PHASE)) {
        put_web(ig, &wr);
    }
    if ((f % IG_COMPONENT_EVERY) == IG_AIDS_PHASE) {
        put_aids(ig, w, &wr);
        route_update(ig, w);
        put_route(ig, w, &wr);
        put_vision(w, &wr);
        put_viscam(ig, w, &wr);
    }
    if (((f % IG_COMPONENT_EVERY) == IG_COMPONENT_PHASE) || menu_changed(ig)) {
        put_menu(ig, &wr);
    }
    if (((f % IG_COMPONENT_EVERY) == IG_COMPONENT_PHASE) || (ig->aural.seq != ig->aural_sent)) {
        put_aural(ig, &wr);
    }
    if ((ig->look_x != 0.0) || (ig->look_y != 0.0) || ig->look_sent) {
        put_look(ig, &wr);
    }
    if (w->heli.crashed && ((f % IG_COMPONENT_EVERY) == IG_SCENE_PHASE)) {
        put_crash_text(w, &wr);
    }
    if ((f % IG_COMPONENT_EVERY) == IG_SCENE_PHASE) {
        put_obstacle_set(w, &wr);
    }
    ig->frame_overflow = wr.overflow;
    fill_hull(ig, &wr);      /* in the room left: never an overflow */
    fill_obstacles(ig, w, &wr);
    fill_route(ig, w, &wr);
    fill_sensed(ig, w, &wr);
    ig->tx_time[f % IG_TX_HISTORY] = now_s;
    ig->host_frame = f + 1u;
    return wr.len;
}

/* ---- Messages from the IG ------------------------------------------------------------------- */

static void on_sof(ig_host_t *ig, world_t *w, const cigi_sof_t *s, double now_s)
{
    uint32_t last = s->last_host_frame;
    ig->ig_frame = s->ig_frame;
    ig->ig_echo = last;
    ig->ig_mode = s->ig_mode;
    ig->ig_status = s->ig_status;
    ig->last_sof_t = now_s;
    if (!ig->connected) {
        ig->connected = true;
        ig->quitting = false; /* the IG that answers may be a new one */
        ig->fps_t0 = now_s;
        ig->fps_count = 0u;
        ig->hull_burst = ig->hull_n; /* the IG may be a new one: all the hull segments at once */
        world_event(w, "INFO", "IG link: IG answering (IG frame %u, mode %u, status %u)", (unsigned)s->ig_frame,
                    (unsigned)s->ig_mode, (unsigned)s->ig_status);
    }
    ig->sof_seen = true;
    ig->fps_count++;
    if (now_s - ig->fps_t0 >= IG_FPS_WINDOW_S) {
        ig->fps = (double)ig->fps_count / (now_s - ig->fps_t0);
        ig->fps_count = 0u;
        ig->fps_t0 = now_s;
    }
    if ((last < ig->host_frame) && (ig->host_frame - last <= IG_TX_HISTORY)) {
        ig->latency_s = now_s - ig->tx_time[last % IG_TX_HISTORY];
        ig->latency_valid = true;
    }
}

/** The request an ownship answer belongs to: the latest one sent up to the frame it names. */
static ig_hot_ask_t *find_ask(ig_host_t *ig, uint8_t lsn)
{
    uint32_t k;
    for (k = 0u; k < IG_HOT_ASKS; k++) {
        ig_hot_ask_t *a = &ig->ask[(lsn + IG_HOT_ASKS - k) % IG_HOT_ASKS];
        if (a->used) {
            return a;
        }
    }
    return NULL;
}

/** The IG's terrain at a point asked becomes the simulator's ground there (world_step slews it). */
static void ground_answer(ig_host_t *ig, world_t *w, uint8_t lsn, bool valid, double msl)
{
    ig_hot_ask_t *a = find_ask(ig, lsn);
    bool same_origin = (ig->origin.lat == w->geo_lat) && (ig->origin.lon == w->geo_lon) && (ig->origin.elev == w->geo_elev);
    if (a == NULL) {
        return;
    }
    a->used = false;
    if (a->start != w->start_serial) {
        return; /* asked before the last start: another place */
    }
    if (!valid || ig->ground_off || !same_origin || !(msl > IG_GROUND_MSL_MIN_M) || !(msl < IG_GROUND_MSL_MAX_M)) {
        return; /* no terrain there (yet): the last correction holds */
    }
    ig->ground_corr = msl - (w->geo_elev + terrain_height_raw(&w->terrain, a->n, a->e));
    ig->ground_valid = true;
    ig->ground_answers++;
    /* the last line of defence: in the air with the skids under the terrain the IG draws (the
       simulator's ground follows it, but late on a steep slope at speed): the flight ends there */
    if (a->air && ig->coll_armed && !ig->collide_off && !ig->paused && !w->heli.crashed &&
        (msl - (ig->origin.elev + a->skids) > IG_BELOW_TOL_M)) {
        ig->below++;
        if (ig->below >= IG_BELOW_COUNT) {
            ig->below = 0u;
            ig->scenery_crashes++;
            world_event(w, "WARN", "IG link: the skids are %.1f m under the terrain the IG draws: the flight ends",
                        msl - (ig->origin.elev + a->skids));
            heli_crash(&w->heli, "Ground impact: under the terrain of the picture");
        }
    } else {
        ig->below = 0u;
    }
    if (w->ground_snap && (a->start == w->start_serial)) {
        /* the first answer for this start's place: the ground is the IG's at once */
        w->ground_ig_corr = ig->ground_corr;
        world_ground_snap(w);
    }
}

static void on_hot(ig_host_t *ig, world_t *w, uint16_t id, bool valid, double msl, uint8_t lsn, double now_s)
{
    if (id == IG_HOT_ID_OWNSHIP) {
        ig->hot_answers++;
        ground_answer(ig, w, lsn, valid, msl);
        if (valid) {
            ig->hot_valid = true;
            ig->hot_msl = msl;
            ig->hot_t = now_s;
            ig->hot_invalid_reported = false;
        } else {
            ig->hot_valid = false;
            if (!ig->hot_invalid_reported) {
                ig->hot_invalid_reported = true;
                world_event(w, "INFO", "IG link: the IG has no terrain under the aircraft (HOT not valid)");
            }
        }
        return;
    }
    if ((id >= 1u) && (id <= IG_HOT_QUERIES) && ig->query[id - 1u].used) {
        ig_hot_query_t *q = &ig->query[id - 1u];
        q->answered = true;
        q->valid = valid;
        q->msl = msl;
        if (valid) {
            world_event(w, "INFO", "IG terrain at n %.0f e %.0f: %.1f m above the origin (%.1f m MSL)", q->n, q->e,
                        msl - ig->origin.elev, msl);
        } else {
            world_event(w, "INFO", "IG terrain at n %.0f e %.0f: the IG has no terrain there", q->n, q->e);
        }
        return;
    }
    ig->unknown_hot++;
    if (report_due(ig, IG_FAIL_UNKNOWN_HOT)) {
        world_event(w, "WARN", "IG link: HOT response for unknown request %u", (unsigned)id);
    }
}

/** The menu's Engines row: each engine control switch one step up (OFF, IDLE, FLY), or down on the
    ground only: the rule of the controller's D-pad (sim/pad_sim.c). */
static void engine_step(ig_host_t *ig, world_t *w, bool up)
{
    char cmd[IG_CMD_MAX];
    int i;
    if (!up && !w->heli.wow) {
        world_event(w, "INFO", "IG link: the engine switches step down on the ground only");
        return;
    }
    for (i = 0; i < HELI_ENGINES; i++) {
        int j = (int)w->ck.eng_sw[i] + (up ? 1 : -1);
        if ((j >= (int)HAL_ENG_SW_OFF) && (j <= (int)HAL_ENG_SW_FLY)) {
            snprintf(cmd, sizeof(cmd), "sw eng%d %s", i + 1, sim_sw_names[j]);
            queue_cmd(ig, cmd);
        }
    }
}

/** The menu's Autopilot page: the mode's button (each one toggles its mode, as on the panel), or the
    mission: the FMS engaged on the loaded route ("route engage" puts the lever in its detent first),
    or disengaged when it is. */
static void ap_request(ig_host_t *ig, const world_t *w, uint32_t code)
{
    static const char *const k_btn[] = { "btn hover", "btn ap_alt", "btn ap_hdg", "btn ap_spd",
                                         "btn auto_to", "btn auto_land", "btn ap_off" };
    if (code == (uint32_t)IG_REQ_MISSION) {
        queue_cmd(ig, ((ap_modes(w, NULL) & (uint32_t)AP_FMS) != 0u) ? "btn fms" : "route engage");
    } else {
        queue_cmd(ig, k_btn[code - (uint32_t)IG_REQ_AP_HOVER]);
    }
}

/** A request of the IG (acted on once: its serial changes). */
static void on_request(ig_host_t *ig, world_t *w, uint32_t code)
{
    static const char *const k_open[] = { "", "telemetry", "groundstation", "mission", "launcher" };
    char cmd[IG_CMD_MAX];
    if ((code >= (uint32_t)IG_REQ_OPEN_TELEMETRY) && (code <= (uint32_t)IG_REQ_OPEN_LAUNCHER)) {
        snprintf(cmd, sizeof(cmd), "ui open %s", k_open[code]);
        queue_cmd(ig, cmd);
    } else if (code == (uint32_t)IG_REQ_ACK) {
        queue_cmd(ig, "btn mw_ack");
        queue_cmd(ig, "btn mc_ack");
    } else if (code == (uint32_t)IG_REQ_QUIT) {
        ig->quitting = true; /* its last messages still show the menu open */
        menu_release(ig, w, "the IG was closed from its menu");
    } else if (code == (uint32_t)IG_REQ_FLY_HERE) {
        /* the crash screen: on the ground where the aircraft is, rotor turning (the start check
           moves it when the spot is not clear) */
        snprintf(cmd, sizeof(cmd), "start ground_run n=%.1f e=%.1f hdg=%.1f", w->heli.pos[AX_X], w->heli.pos[AX_Y],
                 wrap360(w->heli.psi * IG_DEG_PER_RAD));
        queue_cmd(ig, cmd);
    } else if (code == (uint32_t)IG_REQ_FLY_START) {
        /* at the origin with the heading of the last start there; where no start was at the origin
           (an airport's reference point: the simulator starts on the airport's spot) no heading is
           given and the start takes the spot's */
        if (ig->home_valid) {
            snprintf(cmd, sizeof(cmd), "start ground_run hdg=%.1f", ig->home_hdg);
        } else {
            snprintf(cmd, sizeof(cmd), "start ground_run");
        }
        queue_cmd(ig, cmd);
    } else if ((code == (uint32_t)IG_REQ_ENG_UP) || (code == (uint32_t)IG_REQ_ENG_DOWN)) {
        engine_step(ig, w, code == (uint32_t)IG_REQ_ENG_UP);
    } else if ((code >= (uint32_t)IG_REQ_AP_HOVER) && (code <= (uint32_t)IG_REQ_MISSION)) {
        ap_request(ig, w, code);
    } else if (code == (uint32_t)IG_REQ_HELP) {
        queue_cmd(ig, "ui help toggle");
    } else if ((code == (uint32_t)IG_REQ_ADVICE_ON) || (code == (uint32_t)IG_REQ_ADVICE_OFF)) {
        queue_cmd(ig, (code == (uint32_t)IG_REQ_ADVICE_ON) ? "ui advice on" : "ui advice off");
    } else {
        world_event(w, "WARN", "IG link: unknown request %u from the IG", (unsigned)code);
    }
}

/** The start check is over: the simulation goes on (link_pause). */
static void spot_done(ig_host_t *ig, world_t *w, ig_spot_result_t result, uint32_t why)
{
    ig->spot_pending = false;
    ig->spot_need = false;
    ig->spot_result = (uint8_t)result;
    if (result == IG_SPOT_CLEAR) {
        /* nothing is within the rotor disc and its margin: a contact after the first metres is one */
        ig->coll_checked = true;
        ig->coll_p0[AX_X] = w->heli.pos[AX_X];
        ig->coll_p0[AX_Y] = w->heli.pos[AX_Y];
        ig->coll_p0[AX_Z] = world_agl(w); /* (the height above the ground: the altitude follows the IG's ground) */
        world_event(w, "INFO", "IG link: start spot clear (checked on the IG's scenery)");
    } else if (result == IG_SPOT_NOT_CHECKED) {
        world_event(w, "WARN", "IG link: the start spot was not checked (the IG's scenery did not load in time): started where it is");
    } else {
        world_event(w, "WARN", "IG link: the start spot is %s and the IG found no clear spot near it: started where it is",
                    k_spot_whys[why]);
    }
}

/** The IG found the start spot blocked and a clear one dn_true north, de_true east (true): the
    same start again, there. */
static void spot_move(ig_host_t *ig, world_t *w, uint32_t why, double dn_true, double de_true)
{
    const heli_t *h = &w->heli;
    heli_start_t s;
    double gam = ig_geo_grid_convergence(&ig->origin, h->pos[AX_X], h->pos[AX_Y]) * IG_RAD_PER_DEG;
    double dn = dn_true * cos(gam) + de_true * sin(gam); /* true north and east to the simulator's */
    double de = -dn_true * sin(gam) + de_true * cos(gam);
    double dist = hypot(dn, de);
    memset(&s, 0, sizeof(s));
    s.n = h->pos[AX_X] + dn;
    s.e = h->pos[AX_Y] + de;
    s.hdg_deg = wrap360(h->psi * IG_DEG_PER_RAD);
    if (world_agl(w) > IG_SPOT_AIR_M) {
        s.height = heli_height(h) - world_ground(w, h->pos[AX_X], h->pos[AX_Y]);
        s.speed = hypot(h->vel_ned[AX_X], h->vel_ned[AX_Y]);
        s.vs = -h->vel_ned[IG_NED_DOWN];
        s.rotor = true;
    } else {
        s.rotor = nr_pct(h) > IG_NR_TURNING_PCT;
    }
    ig->spot_moves++;
    ig->spot_own = true;
    ig->spot_moved = true;
    ig->spot_dist += dist;
    ig->spot_result = (uint8_t)IG_SPOT_MOVE;
    world_event(w, "WARN", "Start spot %s: aircraft moved %.0f m (%.0f m north, %.0f m east) to the nearest clear spot",
                k_spot_whys[why], dist, dn, de);
    (void)world_start(w, &s);
}

/** The IG's answer to a start check (Event IG_EVENT_SPOT). */
static void on_spot(ig_host_t *ig, world_t *w, const cigi_event_t *e)
{
    uint32_t word = e->data[IG_WORD_A];
    uint32_t result = (word >> IG_SPOT_RESULT_SHIFT) & IG_U8_MASK;
    uint32_t why = (word >> IG_SPOT_REASON_SHIFT) & IG_U8_MASK;
    double dn = (double)cigi_float_from_word(e->data[IG_WORD_B]);
    double de = (double)cigi_float_from_word(e->data[IG_WORD_C]);
    if (!ig->spot_pending || ((word & IG_U16_MASK) != (ig->spot_serial & IG_U16_MASK)) ||
        (result == (uint32_t)IG_SPOT_CHECKING) || (result >= (uint32_t)IG_SPOT_RESULTS)) {
        return; /* no check asked, an answer to an older one, or the IG is still loading */
    }
    if (why >= (uint32_t)IG_SPOT_WHYS) {
        why = (uint32_t)IG_SPOT_WHY_NONE;
    }
    if (result == (uint32_t)IG_SPOT_MOVE) {
        if (isfinite(dn) && isfinite(de) && (ig->spot_moves < IG_SPOT_MOVES_MAX) && !w->heli.crashed) {
            spot_move(ig, w, why, dn, de);
            return;
        }
        result = (uint32_t)IG_SPOT_NONE_FOUND;
    }
    spot_done(ig, w, (ig_spot_result_t)result, why);
}

/** Start checks: asked after every start, and of an IG that connects with the aircraft on the
    ground; given up when the IG does not answer. */
static void spot_service(ig_host_t *ig, world_t *w)
{
    const heli_t *h = &w->heli;
    bool live = ig->enabled && ig->connected && ig->ig_state_seen && ig->ig_solid && !ig->spot_off;
    if (!ig->spot_start_seen || (ig->spot_start != w->start_serial)) {
        ig->spot_start_seen = true;
        ig->spot_start = w->start_serial;
        ig->spot_need = true;
        if (!ig->spot_own) {
            ig->spot_moves = 0u; /* a start of the user's (a move of the check keeps its count) */
            ig->spot_moved = false;
            ig->spot_dist = 0.0;
        }
        ig->spot_own = false;
        if ((hypot(h->pos[AX_X], h->pos[AX_Y]) < IG_SPOT_ORIGIN_M) && (world_agl(w) < IG_SPOT_AIR_M)) {
            ig->home_hdg = wrap360(h->psi * IG_DEG_PER_RAD); /* the start location and its heading */
            ig->home_valid = true;
        }
        if (ig->spot_pending) {
            ig->spot_serial++; /* the check running was for the last start */
            ig->spot_t0 = ig->now_s;
        }
    }
    if (!live) {
        ig->spot_pending = false; /* nobody to ask: the simulation goes on */
        return;
    }
    if (ig->spot_need && !ig->spot_pending) {
        bool fresh = (w->ms - w->start_ms) <= IG_SPOT_NEW_MS;
        if (!h->crashed && (fresh || (world_agl(w) < IG_SPOT_AIR_M))) {
            ig->spot_serial++;
            ig->spot_pending = true;
            ig->spot_t0 = ig->now_s;
            ig->spot_result = (uint8_t)IG_SPOT_CHECKING;
        } else {
            ig->spot_need = false; /* in flight (or crashed) when the IG came: nothing to check */
        }
    }
    if (ig->spot_pending && (ig->now_s - ig->spot_t0 > IG_SPOT_WAIT_S)) {
        spot_done(ig, w, IG_SPOT_NOT_CHECKED, (uint32_t)IG_SPOT_WHY_NONE);
    }
}

/** Contacts with the scenery count once the hull has been clear of it for IG_COLL_ARM_S since the
    start (and since the IG came, and since the start check). */
static void arm_service(ig_host_t *ig, const world_t *w)
{
    bool live = ig->enabled && ig->connected && ig->ig_state_seen && ig->ig_solid;
    const heli_t *h = &w->heli;
    if (ig->coll_start != w->start_serial) {
        ig->coll_start = w->start_serial;
        ig->coll_told = false;
        ig->coll_checked = false;
        ig->coll_frame0 = ig->host_frame; /* the next frame carries the new place */
        ig->coll_clear_t = ig->now_s;
    }
    if (!live || ig->spot_pending) {
        ig->coll_clear_t = ig->now_s;
    }
    if (!live) {
        ig->coll_checked = false;
    }
    /* clear for IG_COLL_ARM_S; or checked clear by the IG and out of the checked spot */
    ig->coll_armed = live && (((ig->now_s - ig->coll_clear_t) >= IG_COLL_ARM_S) ||
                              (ig->coll_checked && !ig->spot_pending &&
                               ((hypot(h->pos[AX_X] - ig->coll_p0[AX_X], h->pos[AX_Y] - ig->coll_p0[AX_Y]) >= IG_COLL_ARM_MOVE_M) ||
                                (fabs(world_agl(w) - ig->coll_p0[AX_Z]) >= IG_COLL_ARM_MOVE_M))));
    if (!ig->coll_armed) {
        ig->below = 0u;
        ig->terrain_t = -1.0;
    }
}

/** The IG reports a hull segment touching its scenery (Collision Detection Segment Notification). */
static void on_contact(ig_host_t *ig, world_t *w, const cigi_coll_seg_notif_t *c, double now_s)
{
    const ig_hull_seg_t *s;
    bool building;
    ig->contacts++;
    if ((c->entity_id != IG_OWNSHIP_ID) || (c->segment_id >= ig->hull_n) || c->entity_hit) {
        return; /* not a segment of the hull against the scenery */
    }
    if ((ig->coll_start != w->start_serial) || ((int32_t)(ig->ig_echo - ig->coll_frame0) <= 0)) {
        return; /* a start the arming has not seen yet, or the IG had not read a frame of this start:
                   a report of the place before it */
    }
    s = &ig->hull[c->segment_id];
    building = (c->material & IG_MAT_BUILDING) != 0u;
    if (!building && (((c->material & IG_MAT_TERRAIN) == 0u) || ((s->mask & IG_MAT_TERRAIN) == 0u))) {
        return; /* a surface this segment is not tested against */
    }
    if (!ig->coll_armed) {
        ig->coll_clear_t = now_s; /* not clear: the time starts again */
        ig->coll_checked = false; /* scenery that loaded in at the checked spot: clear for IG_COLL_ARM_S first */
        if (!ig->coll_told && !ig->collide_off && !w->heli.crashed) {
            ig->coll_told = true;
            world_event(w, "INFO", "IG link: the %s touches %s at the start: contacts count once the aircraft has been clear for %.0f s",
                        k_hull_names[s->part], building ? "a building" : "the terrain", IG_COLL_ARM_S);
        }
        return;
    }
    if (ig->collide_off || ig->paused || w->heli.crashed) {
        return;
    }
    if (!building) {
        if ((ig->terrain_t < 0.0) || (now_s - ig->terrain_t > IG_COLL_GAP_S)) {
            ig->terrain_t0 = now_s; /* a new contact with the terrain */
        }
        ig->terrain_t = now_s;
        if (now_s - ig->terrain_t0 < IG_COLL_TERRAIN_S) {
            return; /* a coarse terrain tile may cross the disc for a moment */
        }
    }
    ig->scenery_crashes++;
    sim_obstacles_scenery_hit(w, k_hull_names[s->part], building ? "a building" : "the terrain");
}

/** IG state event: menu, sound, view, and the latest request. */
static void on_event(ig_host_t *ig, world_t *w, const cigi_event_t *e)
{
    uint32_t f, serial, code;
    int view;
    if (e->event_id == IG_EVENT_SPOT) {
        on_spot(ig, w, e);
        return;
    }
    if (e->event_id != IG_EVENT_STATE) {
        return;
    }
    f = e->data[IG_EVT_WORD_FLAGS];
    if ((f & IG_EVT_MENU_OPEN) == 0u) {
        ig->quitting = false; /* the IG did not go after all */
    }
    ig->ig_menu_open = ((f & IG_EVT_MENU_OPEN) != 0u) && !ig->quitting;
    ig->ig_sound_on = (f & IG_EVT_SOUND_ON) != 0u;
    ig->ig_menu_avail = (f & IG_EVT_MENU_AVAIL) != 0u;
    ig->ig_solid = (f & IG_EVT_SOLID) != 0u;
    ig->ig_no_scenery = (f & IG_EVT_NO_SCENERY) != 0u;
    ig->ig_obst_drawn = (f >> IG_EVT_OBST_SHIFT) & IG_EVT_OBST_MASK;
    ig->ig_dest_drawn = (f & IG_EVT_DEST_DRAWN) != 0u;
    ig->ig_route_on = (f & IG_EVT_ROUTE_ON) != 0u;
    ig->ig_viscam_on = (f & IG_EVT_VISCAM_ON) != 0u;
    ig->ig_route_drawn = (f >> IG_EVT_ROUTE_SHIFT) & IG_EVT_ROUTE_MASK;
    view = (int)((f >> IG_EVT_VIEW_SHIFT) & IG_EVT_VIEW_MASK);
    if (view == (int)ig->view) {
        ig->view_wait = 0u; /* the IG shows the host's view */
    } else if (ig->view_wait > 0u) {
        ig->view_wait--; /* a state sent before the IG had the host's view */
    } else if ((view < (int)IG_VIEW_COUNT) && (view != ig->ig_view) && ig->ig_state_seen) {
        ig->view = (ig_view_mode_t)view; /* chosen in the IG (keys, menu): the host follows */
    }
    if (view < (int)IG_VIEW_COUNT) {
        ig->ig_view = view;
    }
    ig->ig_volume = clampd((double)cigi_float_from_word(e->data[IG_EVT_WORD_VOLUME]), 0.0, 1.0);
    serial = e->data[IG_EVT_WORD_REQUEST] & IG_U16_MASK;
    code = (e->data[IG_EVT_WORD_REQUEST] >> IG_U16_BITS) & IG_U8_MASK;
    if (ig->ig_state_seen && (serial != ig->ig_req_serial)) {
        on_request(ig, w, code);
    }
    ig->ig_req_serial = serial;
    ig->ig_state_seen = true;
}

/** The IG's menu pauses the simulation while it is open, and so does a start check while the IG
    loads the scenery (unless it was paused already). */
static void menu_pause(ig_host_t *ig)
{
    bool open = ig->ig_menu_open || ig->spot_pending;
    if (open && !ig->menu_was_open) {
        if (!ig->paused) {
            queue_cmd(ig, "sim pause");
            ig->menu_paused = true;
        }
    } else if (!open && ig->menu_was_open) {
        if (ig->menu_paused) {
            queue_cmd(ig, "sim resume");
        }
        ig->menu_paused = false;
    } else if (open && !ig->paused && (ig->cmd_count == 0u)) {
        if (ig->spot_pending) {
            /* resumed by hand during a start check: nothing moves until the spot is checked (the
               picture is covered meanwhile), and the simulation goes on after it */
            queue_cmd(ig, "sim pause");
            ig->menu_paused = true;
        } else if (ig->menu_paused) {
            ig->menu_paused = false; /* resumed by hand with the menu open */
        }
    }
    ig->menu_was_open = open;
}

/** The ground the simulator uses: the IG's while it answers (and "ig ground on"). */
static void ground_state(ig_host_t *ig, world_t *w)
{
    if (ig->ground_start != w->start_serial) {
        ig->ground_start = w->start_serial;
        ig->ground_valid = false; /* a start: the last place's answer is not this one's */
    }
    w->ground_ig = ig->enabled && ig->ground_valid && !ig->ground_off; /* held while the IG is silent */
    if (w->ground_ig) {
        w->ground_ig_corr = ig->ground_corr;
    }
}

void ig_host_service(ig_host_t *ig, world_t *w)
{
    spot_service(ig, w);
    menu_pause(ig);
    view_taps(ig);
    ground_state(ig, w);
    arm_service(ig, w);
}

void ig_host_receive(ig_host_t *ig, world_t *w, const uint8_t *msg, size_t len, double now_s)
{
    cigi_reader_t r;
    cigi_packet_t p;
    cigi_status_t st;
    ig->rx_msgs++;
    ig->now_s = now_s;
    st = cigi_reader_begin(&r, msg, len);
    if (st != CIGI_OK) {
        ig->malformed++;
        if (report_due(ig, IG_FAIL_BAD_MSG)) {
            world_event(w, "WARN", "IG link: malformed message from the IG (%s, %u bytes)", cigi_status_text(st),
                        (unsigned)len);
        }
        return;
    }
    if (msg[0] != CIGI_ID_SOF) {
        ig->malformed++;
        if (report_due(ig, IG_FAIL_NOT_SOF)) {
            world_event(w, "WARN", "IG link: message from the IG does not start with Start of Frame");
        }
        return;
    }
    while ((st = cigi_reader_next(&r, &p)) == CIGI_OK) {
        if (!p.known) {
            continue;
        }
        if (p.id == CIGI_ID_SOF) {
            on_sof(ig, w, &p.u.sof, now_s);
        } else if (p.id == CIGI_ID_HOT_RESP) {
            on_hot(ig, w, p.u.hot_resp.hot_id, p.u.hot_resp.valid, p.u.hot_resp.height, p.u.hot_resp.host_frame_lsn, now_s);
        } else if (p.id == CIGI_ID_HOT_XRESP) {
            on_hot(ig, w, p.u.hot_xresp.hot_id, p.u.hot_xresp.valid, p.u.hot_xresp.hot, p.u.hot_xresp.host_frame_lsn,
                   now_s);
        } else if (p.id == CIGI_ID_EVENT) {
            on_event(ig, w, &p.u.event);
        } else if (p.id == CIGI_ID_COLL_SEG_NOTIF) {
            on_contact(ig, w, &p.u.coll_notif, now_s);
        }
    }
    if (st != CIGI_END) {
        ig->malformed++;
        if (report_due(ig, IG_FAIL_BAD_PACKET)) {
            world_event(w, "WARN", "IG link: malformed packet in a message from the IG (%s)", cigi_status_text(st));
        }
    }
}

/* ---- Main-loop service ---------------------------------------------------------------------- */

static void receive_all(ig_host_t *ig, world_t *w, double now_s)
{
    uint8_t buf[IG_RX_BUF_BYTES];
    uint32_t i;
    for (i = 0u; i < IG_RX_MAX_PER_POLL; i++) {
        struct sockaddr_in from;
        ig_socklen_t fl = (ig_socklen_t)sizeof(from);
        long n = (long)recvfrom((ig_sock_t)ig->sock, (char *)buf, (int)sizeof(buf), 0,
                                (struct sockaddr *)(void *)&from, &fl);
        if (n < 0) {
            int e = sock_error();
            if (sock_would_block(e)) {
                break;
            }
            ig->rx_errors++;
            if (sock_refused(e)) {
                if (report_due(ig, IG_FAIL_REFUSED)) {
                    world_event(w, "WARN", "IG link: nothing listening at %s (port unreachable)", ig->addr_text);
                }
                continue;
            }
            if (sock_too_big(e)) {
                if (report_due(ig, IG_FAIL_TOO_BIG)) {
                    world_event(w, "WARN", "IG link: message from the IG larger than %u bytes dropped",
                                (unsigned)IG_RX_BUF_BYTES);
                }
                continue;
            }
            if (report_due(ig, IG_FAIL_RECV)) {
                world_event(w, "WARN", "IG link: receive failed (socket error %d)", e);
            }
            break;
        }
        if (from.sin_addr.s_addr != ig->peer_ip) {
            ig->foreign++;
            if (report_due(ig, IG_FAIL_FOREIGN)) {
                world_event(w, "WARN", "IG link: message from an address other than the IG's ignored");
            }
            continue;
        }
        ig_host_receive(ig, w, buf, (size_t)n, now_s);
    }
}

static void send_msg(ig_host_t *ig, world_t *w, const uint8_t *buf, size_t len)
{
    struct sockaddr_in to;
    long n;
    memset(&to, 0, sizeof(to));
    to.sin_family = AF_INET;
    to.sin_addr.s_addr = ig->peer_ip;
    to.sin_port = htons(ig->peer_port);
    n = (long)sendto((ig_sock_t)ig->sock, (const char *)buf, (int)len, 0, (const struct sockaddr *)(const void *)&to,
                     (ig_socklen_t)sizeof(to));
    if ((n < 0) || ((size_t)n != len)) {
        ig->tx_errors++;
        if (report_due(ig, IG_FAIL_SEND)) {
            world_event(w, "WARN", "IG link: send to %s failed (socket error %d)", ig->addr_text, sock_error());
        }
        return;
    }
    ig->tx_msgs++;
}

void ig_host_poll(ig_host_t *ig, world_t *w, double now_s, bool paused, double speed)
{
    uint8_t buf[IG_MSG_MAX_BYTES];
    follow_geo(ig, w);
    if (!ig->enabled) {
        return;
    }
    ig->paused = paused;
    ig->speed = speed;
    ig->now_s = now_s;
    receive_all(ig, w, now_s);
    if (ig->connected && (now_s - ig->last_sof_t > IG_LINK_TIMEOUT_S)) {
        ig->connected = false;
        ig->fps = 0.0;
        ig->ig_state_seen = false;
        ig->ig_solid = false;
        ig->spot_need = true; /* the IG that comes back may be a new one */
        world_event(w, "WARN", "IG link: no Start of Frame from the IG for %.1f s", IG_LINK_TIMEOUT_S);
    }
    if (!ig->connected && ig->menu_paused && !ig->spot_pending && (now_s - ig->last_sof_t > IG_MENU_RELEASE_S)) {
        menu_release(ig, w, "the IG has been silent with its menu open");
    }
    if (!owner_service(ig, w)) {
        return; /* another simulator took the IG */
    }
    ig_host_service(ig, w);
    if (!ig->own_wait && (now_s >= ig->next_frame_t)) {
        size_t n = ig_host_build_frame(ig, w, now_s, buf, sizeof(buf));
        if (ig->frame_overflow) {
            ig->overflows++;
            if (report_due(ig, IG_FAIL_OVERFLOW)) {
                world_event(w, "WARN", "IG link: frame %u too large, packets left out", (unsigned)(ig->host_frame - 1u));
            }
        }
        send_msg(ig, w, buf, n);
        ig->next_frame_t += 1.0 / IG_FRAME_HZ;
        if (ig->next_frame_t < now_s) {
            ig->next_frame_t = now_s + 1.0 / IG_FRAME_HZ;
        }
    }
}

/* ---- Commands ------------------------------------------------------------------------------- */

static bool first_word_is(const char *line, const char *word)
{
    size_t n = strlen(word);
    return (strncmp(line, word, n) == 0) && ((line[n] == '\0') || (line[n] == ' '));
}

bool ig_host_is_command(const char *line)
{
    return first_word_is(line, "ig") || first_word_is(line, "hot");
}

static bool parse_date(const char *s, ig_host_t *ig)
{
    int y, m, d;
    char tail;
    if (sscanf(s, "%d-%d-%d%c", &y, &m, &d, &tail) != IG_DATE_FIELDS) {
        return false;
    }
    if ((y < IG_YEAR_MIN) || (y > IG_YEAR_MAX) || (m < 1) || (m > IG_MONTHS) || (d < 1) || (d > IG_DAYS_MAX)) {
        return false;
    }
    ig->date_year = y;
    ig->date_month = m;
    ig->date_day = d;
    ig->date_set = true;
    return true;
}

static bool cmd_hot(ig_host_t *ig, world_t *w, char **tok, int n)
{
    double a, b;
    if (n == 1) {
        if (ig->hot_valid) {
            world_event(w, "INFO", "IG terrain under the aircraft: %.1f m MSL, %.1f m above the origin; aircraft %.1f m above it",
                        ig->hot_msl, ig->hot_msl - ig->origin.elev, alt_msl(ig, w) - ig->hot_msl);
        } else {
            world_event(w, "INFO", "IG terrain under the aircraft: no answer (IG link %s)",
                        ig->enabled ? (ig->connected ? "up, no terrain" : "waiting for the IG") : "off");
        }
        return true;
    }
    if ((n == IG_ARGS_SUB1) && parse_num(tok[IG_TOK_HOT_N], &a) && parse_num(tok[IG_TOK_HOT_E], &b)) {
        ig_hot_query_t *q = &ig->query[ig->next_query % IG_HOT_QUERIES];
        q->used = true;
        q->answered = false;
        q->valid = false;
        q->n = a;
        q->e = b;
        ig->next_query++;
        if (!ig->enabled) {
            world_event(w, "WARN", "IG link: off; the terrain query is sent once the link is connected");
        }
        return true;
    }
    return false;
}

static bool cmd_light(ig_host_t *ig, char **tok, int n)
{
    int l, m;
    if (n != IG_ARGS_SUB2) {
        return false;
    }
    l = find_name(k_light_names, (int)IG_LIGHT_COUNT, tok[IG_TOK_A]);
    m = find_name(k_light_modes, (int)(sizeof(k_light_modes) / sizeof(k_light_modes[0])), tok[IG_TOK_B]);
    if ((l < 0) || (m < 0)) {
        return false;
    }
    ig->light[l] = (ig_light_mode_t)m;
    return true;
}

static void cmd_status(const ig_host_t *ig, world_t *w)
{
    world_event(w, "INFO", "IG link: %s %s, IG %.1f Hz, IG frame %u, %u sent, %u errors, view %s",
                ig->enabled ? "to" : "off", ig->enabled ? ig->addr_text : "", ig->fps, (unsigned)ig->ig_frame,
                (unsigned)ig->tx_msgs, (unsigned)(ig->tx_errors + ig->rx_errors + ig->malformed + ig->unknown_hot),
                ig_host_view_name(ig->view));
}

bool ig_host_command(ig_host_t *ig, world_t *w, const char *line)
{
    char buf[IG_CMD_MAX];
    char *tok[IG_CMD_TOKENS];
    int n, v;
    double a, b, c;
    snprintf(buf, sizeof(buf), "%s", line);
    n = split(buf, tok, (int)IG_CMD_TOKENS);
    if (n == 0) {
        return false;
    }
    if (strcmp(tok[0], "hot") == 0) {
        return cmd_hot(ig, w, tok, n);
    }
    if (strcmp(tok[0], "ig") != 0) {
        return false;
    }
    if ((n == 1) || ((n == IG_ARGS_SUB) && (strcmp(tok[1], "status") == 0))) {
        cmd_status(ig, w);
        return true;
    }
    if (strcmp(tok[1], "connect") == 0 && (n == IG_ARGS_SUB1 || n == IG_ARGS_SUB2)) {
        long lp = 0;
        if (n == IG_ARGS_SUB2) {
            char *end;
            lp = strtol(tok[IG_TOK_B], &end, IG_DECIMAL);
            if ((*end != '\0') || (lp < 0) || (lp > IG_PORT_MAX)) {
                return false;
            }
        }
        (void)ig_host_connect(ig, w, tok[IG_TOK_A], (uint16_t)lp);
        return true;
    }
    if ((strcmp(tok[1], "off") == 0) && (n == IG_ARGS_SUB)) {
        ig_host_disconnect(ig, w);
        return true;
    }
    if ((strcmp(tok[1], "view") == 0) && (n == IG_ARGS_SUB1) && (strcmp(tok[IG_TOK_A], "next") == 0)) {
        next_view(ig); /* the ground station's gamepad R1, as the controller's */
        return true;
    }
    if ((strcmp(tok[1], "view") == 0) && (n == IG_ARGS_SUB1)) {
        v = find_name(k_view_names, (int)IG_VIEW_COUNT, tok[IG_TOK_A]);
        if (v < 0) {
            return false;
        }
        host_view(ig, (ig_view_mode_t)v);
        ig->view_dirty = true;
        return true;
    }
    if ((strcmp(tok[1], "menu") == 0) && (n == IG_ARGS_SUB)) {
        ig_host_menu_toggle(ig);
        return true;
    }
    if ((strcmp(tok[1], "menu") == 0) && (n == IG_ARGS_SUB1)) {
        /* one press of a key of the IG's menu, as the controller's buttons give them (a ground
           station without a controller, a test) */
        static const char *const key[IG_MENU_KEYS] = {
            [IG_MENU_KEY_TOGGLE] = "toggle", [IG_MENU_KEY_UP] = "up",     [IG_MENU_KEY_DOWN] = "down", [IG_MENU_KEY_SELECT] = "select",
            [IG_MENU_KEY_BACK] = "back",     [IG_MENU_KEY_LEFT] = "left", [IG_MENU_KEY_RIGHT] = "right"};
        uint32_t i;
        for (i = 0u; i < IG_MENU_KEYS; i++) {
            if (strcmp(tok[IG_TOK_A], key[i]) == 0) {
                ig->menu_cmd[i]++;
                return true;
            }
        }
        return false;
    }
    if ((strcmp(tok[1], "ground") == 0) && (n == IG_ARGS_SUB1) &&
        ((strcmp(tok[IG_TOK_A], "on") == 0) || (strcmp(tok[IG_TOK_A], "off") == 0))) {
        ig->ground_off = strcmp(tok[IG_TOK_A], "off") == 0;
        ig->ground_valid = false;
        ground_state(ig, w);
        world_event(w, "INFO", "IG link: ground contact on the %s terrain", ig->ground_off ? "simulator's own" : "IG's");
        return true;
    }
    if (((strcmp(tok[1], "collide") == 0) || (strcmp(tok[1], "spot") == 0)) && (n == IG_ARGS_SUB1) &&
        ((strcmp(tok[IG_TOK_A], "on") == 0) || (strcmp(tok[IG_TOK_A], "off") == 0))) {
        bool off = strcmp(tok[IG_TOK_A], "off") == 0;
        if (strcmp(tok[1], "collide") == 0) {
            ig->collide_off = off;
            world_event(w, "INFO", "IG link: contacts with the IG's buildings and terrain %s", off ? "ignored" : "end the flight");
        } else {
            ig->spot_off = off;
            world_event(w, "INFO", "IG link: start spots %s", off ? "not checked" : "checked on the IG's scenery");
        }
        return true;
    }
    if ((strcmp(tok[1], "glance") == 0) && (n == IG_ARGS_SUB)) {
        ig->glance_cmd++; /* sent at once (ig_host_build_frame) */
        return true;
    }
    if ((strcmp(tok[1], "camera") == 0) && (n == IG_ARGS_SUB)) {
        ig->viscam_cmd++; /* the IG shows or hides its vision camera inset; sent at once */
        return true;
    }
    if ((strcmp(tok[1], "fov") == 0) && (n == IG_ARGS_SUB1) && parse_num(tok[IG_TOK_A], &a)) {
        ig->fov_deg = clampd(a, IG_FOV_MIN_DEG, IG_FOV_MAX_DEG);
        ig->view_dirty = true;
        return true;
    }
    if (strcmp(tok[1], "light") == 0) {
        return cmd_light(ig, tok, n);
    }
    if ((strcmp(tok[1], "search") == 0) && (n == IG_ARGS_SUB2) && parse_num(tok[IG_TOK_A], &a) && parse_num(tok[IG_TOK_B], &b)) {
        ig->search_pan_deg = clampd(a, -IG_SEARCH_PAN_LIMIT_DEG, IG_SEARCH_PAN_LIMIT_DEG);
        ig->search_tilt_deg = clampd(b, IG_SEARCH_TILT_MIN_DEG, IG_SEARCH_TILT_MAX_DEG);
        return true;
    }
    if ((strcmp(tok[1], "origin") == 0) && (n == IG_ARGS_SUB3) && parse_num(tok[IG_TOK_A], &a) && parse_num(tok[IG_TOK_B], &b) &&
        parse_num(tok[IG_TOK_C], &c)) {
        if ((fabs(a) >= IG_LAT_LIMIT_DEG) || (fabs(b) > IG_HALF_CIRCLE_DEG) || (c < IG_ELEV_MIN_M) || (c > IG_ELEV_MAX_M)) {
            return false;
        }
        ig_geo_set_origin(&ig->origin, a, b, c);
        ig->env_dirty = true;
        world_event(w, "INFO", "IG link: origin %.6f %.6f, %.1f m MSL", a, b, c);
        return true;
    }
    if ((strcmp(tok[1], "geoid") == 0) && (n == IG_ARGS_SUB1)) {
        if (strcmp(tok[IG_TOK_A], "auto") == 0) {
            ig->geoid_known = false;
            return true;
        }
        if (!parse_num(tok[IG_TOK_A], &a)) {
            return false;
        }
        ig->geoid_known = true;
        ig->geoid_m = a;
        return true;
    }
    if ((strcmp(tok[1], "tower") == 0) && (n == IG_ARGS_SUB3) && parse_num(tok[IG_TOK_A], &a) && parse_num(tok[IG_TOK_B], &b) &&
        parse_num(tok[IG_TOK_C], &c)) {
        ig->tower_n = a;
        ig->tower_e = b;
        ig->tower_h = c;
        return true;
    }
    if ((strcmp(tok[1], "date") == 0) && (n == IG_ARGS_SUB1)) {
        if (strcmp(tok[IG_TOK_A], "today") == 0) {
            ig->date_set = false;
            ig->env_dirty = true;
            return true;
        }
        if (!parse_date(tok[IG_TOK_A], ig)) {
            return false;
        }
        ig->env_dirty = true;
        return true;
    }
    return false;
}

/* ---- Status --------------------------------------------------------------------------------- */

static const char *num_or_null(char *b, size_t n, bool ok, double v)
{
    if (ok && isfinite(v)) {
        snprintf(b, n, "%.2f", v);
    } else {
        snprintf(b, n, "null");
    }
    return b;
}

void ig_host_status_json(const ig_host_t *ig, const world_t *w, double now_s, char *buf, size_t size)
{
    char lat[IG_NUM_TEXT_MAX], msl[IG_NUM_TEXT_MAX], loc[IG_NUM_TEXT_MAX], agl[IG_NUM_TEXT_MAX], age[IG_NUM_TEXT_MAX];
    char taken[IG_OWNER_MSG_MAX + sizeof(ig->addr_text)];
    bool hv = ig->hot_valid && (now_s - ig->hot_t <= IG_HOT_STALE_S);
    if (ig->taken) {
        snprintf(taken, sizeof(taken), "{\"port\":%u,\"pid\":%lu,\"addr\":\"%s\"}", (unsigned)ig->taken_port,
                 (unsigned long)ig->taken_pid, ig->addr_text);
    } else {
        snprintf(taken, sizeof(taken), "null");
    }
    snprintf(buf, size,
             "{\"enabled\":%s,\"owner\":%s,\"taken_by\":%s,\"addr\":\"%s\",\"local_port\":%u,\"connected\":%s,\"fps\":%.1f,\"ig_frame\":%u,"
             "\"host_frame\":%u,\"latency_ms\":%s,\"tx\":%u,\"rx\":%u,\"errors\":%u,\"view\":\"%s\",\"fov\":%.0f,"
             "\"hot\":{\"valid\":%s,\"msl\":%s,\"local\":%s,\"agl\":%s,\"age\":%s},"
             "\"origin\":{\"lat\":%.7f,\"lon\":%.7f,\"elev\":%.2f},"
             "\"ground\":{\"source\":\"%s\",\"corr\":%.2f,\"target\":%.2f,\"answers\":%u},"
             "\"menu\":{\"avail\":%s,\"open\":%s},\"sound\":%s,\"volume\":%.2f,\"ig_view\":\"%s\",\"no_scenery\":%s,"
             "\"drawn\":{\"obstacles\":%u,\"dest\":%s,\"route\":%u,\"route_on\":%s,\"camera\":%s},"
             "\"solid\":{\"ig\":%s,\"collide\":%s,\"armed\":%s,\"segments\":%u,\"contacts\":%u,\"crashes\":%u,"
             "\"spot\":{\"check\":%s,\"pending\":%s,\"result\":\"%s\",\"moved\":%.1f}}}",
             ig->enabled ? "true" : "false", (ig->enabled && ig->own) ? "true" : "false", taken,
             ig->enabled ? ig->addr_text : "", (unsigned)ig->local_port,
             ig->connected ? "true" : "false", ig->fps, (unsigned)ig->ig_frame, (unsigned)ig->host_frame,
             num_or_null(lat, sizeof(lat), ig->latency_valid && ig->connected, ig->latency_s * IG_MS_PER_S),
             (unsigned)ig->tx_msgs, (unsigned)ig->rx_msgs,
             (unsigned)(ig->tx_errors + ig->rx_errors + ig->malformed + ig->unknown_hot + ig->foreign),
             ig_host_view_name(ig->view), ig->fov_deg, hv ? "true" : "false", num_or_null(msl, sizeof(msl), hv, ig->hot_msl),
             num_or_null(loc, sizeof(loc), hv, ig->hot_msl - ig->origin.elev),
             num_or_null(agl, sizeof(agl), hv, alt_msl(ig, w) - ig->hot_msl),
             num_or_null(age, sizeof(age), ig->hot_answers > 0u, now_s - ig->hot_t), ig->origin.lat, ig->origin.lon,
             ig->origin.elev, w->ground_ig ? "ig" : "sim", w->terrain.corr, w->ground_ig ? w->ground_ig_corr : 0.0,
             (unsigned)ig->ground_answers, ig_host_menu_available(ig) ? "true" : "false",
             (ig->connected && ig->ig_menu_open) ? "true" : "false", ig_host_plays_aural(ig) ? "true" : "false",
             ig->ig_volume, (ig->ig_view >= 0) ? ig_host_view_name((ig_view_mode_t)ig->ig_view) : "",
             (ig->connected && ig->ig_no_scenery) ? "true" : "false", ig->connected ? (unsigned)ig->ig_obst_drawn : 0u,
             (ig->connected && ig->ig_dest_drawn) ? "true" : "false", ig->connected ? (unsigned)ig->ig_route_drawn : 0u,
             (ig->connected && ig->ig_route_on) ? "true" : "false", (ig->connected && ig->ig_viscam_on) ? "true" : "false",
             (ig->connected && ig->ig_solid) ? "true" : "false", ig->collide_off ? "false" : "true",
             ig->coll_armed ? "true" : "false", (unsigned)ig->hull_n, (unsigned)ig->contacts, (unsigned)ig->scenery_crashes,
             ig->spot_off ? "false" : "true", ig->spot_pending ? "true" : "false",
             k_spot_results[(ig->spot_result < (uint8_t)IG_SPOT_RESULTS) ? ig->spot_result : 0u], ig->spot_dist);
}
