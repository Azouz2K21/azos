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

/* ---- Set-up --------------------------------------------------------------------------------- */

void ig_host_init(ig_host_t *ig)
{
    int i;
    memset(ig, 0, sizeof(*ig));
    ig->sock = (uintptr_t)IG_SOCK_BAD;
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
    world_event(w, "INFO", "IG link: CIGI 3.3 to %s at %.0f Hz, answers on UDP port %u", ig->addr_text, IG_FRAME_HZ,
                (unsigned)ig->local_port);
    return true;
}

void ig_host_disconnect(ig_host_t *ig, world_t *w)
{
    if (!ig->enabled) {
        return;
    }
    sock_close((ig_sock_t)ig->sock);
    net_stop();
    ig->sock = (uintptr_t)IG_SOCK_BAD;
    ig->enabled = false;
    ig->connected = false;
    ig->fps = 0.0;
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
    for (i = 0u; i < (uint32_t)HELI_ENGINES; i++) {
        c = component(CIGI_CLASS_ENTITY, IG_OWNSHIP_ID, IG_COMP_ENGINE1 + i, h->eng[i].lit ? 1u : 0u);
        c.data[IG_WORD_A] = cigi_word_from_float((float)h->eng[i].n1);
        c.data[IG_WORD_B] = cigi_word_from_float((float)h->eng[i].tot);
        c.data[IG_WORD_C] = cigi_word_from_float((float)h->eng[i].torque);
        (void)cigi_put_component_ctrl(wr, &c);
    }
    c = component(CIGI_CLASS_ENTITY, IG_OWNSHIP_ID, IG_COMP_ROTOR, (nr_pct(h) > IG_NR_TURNING_PCT) ? 1u : 0u);
    c.data[IG_WORD_A] = cigi_word_from_float((float)nr_pct(h));
    c.data[IG_WORD_B] = cigi_word_from_float((float)h->thrust);
    c.data[IG_WORD_C] = cigi_word_from_float((float)h->power_req);
    c.data[IG_WORD_D] = cigi_word_from_float((float)h->vi);
    c.data[IG_WORD_E] = cigi_word_from_float((float)coning_deg(h));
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
    (void)cigi_put_component_ctrl(wr, &c);

    c = component(CIGI_CLASS_VIEW, IG_VIEW_ID, IG_COMP_VIEW_MODE, (uint32_t)ig->view);
    ig_geo_to_geo(&ig->origin, ig->tower_n, ig->tower_e, &lat, &lon);
    cigi_words_from_double(lat, &c.data[IG_WORD_A], &c.data[IG_WORD_B]);
    cigi_words_from_double(lon, &c.data[IG_WORD_C], &c.data[IG_WORD_D]);
    c.data[IG_WORD_E] = cigi_word_from_float((float)(ig->origin.elev + ig->tower_h));
    (void)cigi_put_component_ctrl(wr, &c);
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
    (void)cigi_put_component_ctrl(wr, &c);
}

/** Glance presses (controller D-pad left and "ig glance"): each one turns the IG's cockpit view to
    the panel or back. */
static unsigned glance_count(const ig_host_t *ig)
{
    return ig->glance_pad + ig->glance_cmd;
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

static void put_hot(const ig_host_t *ig, const world_t *w, cigi_writer_t *wr)
{
    cigi_hot_req_t q;
    uint32_t i;
    memset(&q, 0, sizeof(q));
    q.hot_id = IG_HOT_ID_OWNSHIP;
    q.request_type = CIGI_HOT_TYPE_HOT;
    q.coord = CIGI_HOT_COORD_GEODETIC;
    ig_geo_to_geo(&ig->origin, w->heli.pos[0], w->heli.pos[1], &q.lat, &q.lon);
    q.alt = alt_msl(ig, w);
    (void)cigi_put_hot_req(wr, &q);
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
    c.timestamp = (uint32_t)(w->us / CIGI_US_PER_TICK);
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
    ig->frame_overflow = wr.overflow;
    ig->tx_time[f % IG_TX_HISTORY] = now_s;
    ig->host_frame = f + 1u;
    return wr.len;
}

/* ---- Messages from the IG ------------------------------------------------------------------- */

static void on_sof(ig_host_t *ig, world_t *w, const cigi_sof_t *s, double now_s)
{
    uint32_t last = s->last_host_frame;
    ig->ig_frame = s->ig_frame;
    ig->ig_mode = s->ig_mode;
    ig->ig_status = s->ig_status;
    ig->last_sof_t = now_s;
    if (!ig->connected) {
        ig->connected = true;
        ig->fps_t0 = now_s;
        ig->fps_count = 0u;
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

static void on_hot(ig_host_t *ig, world_t *w, uint16_t id, bool valid, double msl, double now_s)
{
    if (id == IG_HOT_ID_OWNSHIP) {
        ig->hot_answers++;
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

void ig_host_receive(ig_host_t *ig, world_t *w, const uint8_t *msg, size_t len, double now_s)
{
    cigi_reader_t r;
    cigi_packet_t p;
    cigi_status_t st;
    ig->rx_msgs++;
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
            on_hot(ig, w, p.u.hot_resp.hot_id, p.u.hot_resp.valid, p.u.hot_resp.height, now_s);
        } else if (p.id == CIGI_ID_HOT_XRESP) {
            on_hot(ig, w, p.u.hot_xresp.hot_id, p.u.hot_xresp.valid, p.u.hot_xresp.hot, now_s);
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
    receive_all(ig, w, now_s);
    if (ig->connected && (now_s - ig->last_sof_t > IG_LINK_TIMEOUT_S)) {
        ig->connected = false;
        ig->fps = 0.0;
        world_event(w, "WARN", "IG link: no Start of Frame from the IG for %.1f s", IG_LINK_TIMEOUT_S);
    }
    if (now_s >= ig->next_frame_t) {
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
    if ((strcmp(tok[1], "view") == 0) && (n == IG_ARGS_SUB1)) {
        v = find_name(k_view_names, (int)IG_VIEW_COUNT, tok[IG_TOK_A]);
        if (v < 0) {
            return false;
        }
        ig->view = (ig_view_mode_t)v;
        ig->view_dirty = true;
        return true;
    }
    if ((strcmp(tok[1], "glance") == 0) && (n == IG_ARGS_SUB)) {
        ig->glance_cmd++; /* sent at once (ig_host_build_frame) */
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
    bool hv = ig->hot_valid && (now_s - ig->hot_t <= IG_HOT_STALE_S);
    snprintf(buf, size,
             "{\"enabled\":%s,\"addr\":\"%s\",\"local_port\":%u,\"connected\":%s,\"fps\":%.1f,\"ig_frame\":%u,"
             "\"host_frame\":%u,\"latency_ms\":%s,\"tx\":%u,\"rx\":%u,\"errors\":%u,\"view\":\"%s\",\"fov\":%.0f,"
             "\"hot\":{\"valid\":%s,\"msl\":%s,\"local\":%s,\"agl\":%s,\"age\":%s},"
             "\"origin\":{\"lat\":%.7f,\"lon\":%.7f,\"elev\":%.2f}}",
             ig->enabled ? "true" : "false", ig->enabled ? ig->addr_text : "", (unsigned)ig->local_port,
             ig->connected ? "true" : "false", ig->fps, (unsigned)ig->ig_frame, (unsigned)ig->host_frame,
             num_or_null(lat, sizeof(lat), ig->latency_valid && ig->connected, ig->latency_s * IG_MS_PER_S),
             (unsigned)ig->tx_msgs, (unsigned)ig->rx_msgs,
             (unsigned)(ig->tx_errors + ig->rx_errors + ig->malformed + ig->unknown_hot + ig->foreign),
             ig_host_view_name(ig->view), ig->fov_deg, hv ? "true" : "false", num_or_null(msl, sizeof(msl), hv, ig->hot_msl),
             num_or_null(loc, sizeof(loc), hv, ig->hot_msl - ig->origin.elev),
             num_or_null(agl, sizeof(agl), hv, alt_msl(ig, w) - ig->hot_msl),
             num_or_null(age, sizeof(age), ig->hot_answers > 0u, now_s - ig->hot_t), ig->origin.lat, ig->origin.lon,
             ig->origin.elev);
}
