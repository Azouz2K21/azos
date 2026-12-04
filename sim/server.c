/**
 * @file server.c
 * @brief Minimal HTTP and WebSocket server. See server.h.
 */
#include "server.h"
#include "gtiles.h"
#include "terrain_params.h"

#include <ctype.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define SOCK_BAD INVALID_SOCKET
#define sock_close closesocket
static int sock_would_block(void)
{
    return WSAGetLastError() == WSAEWOULDBLOCK;
}
#else
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define SOCK_BAD (-1)
#define sock_close close
static int sock_would_block(void)
{
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
}
#endif

typedef enum { C_FREE = 0, C_HTTP, C_WS, C_CLOSING } cstate_t;

typedef struct {
    sock_t s;
    cstate_t st;
    unsigned char in[SRV_IN_MAX];
    size_t in_len;
    char msg[SRV_MSG_MAX + 1];
    size_t msg_len;
    unsigned char *out;
    size_t out_len, out_cap, out_pos;
    bool opened;
    uint32_t id; /* names this connection (server_client_id) */
} client_t;

static sock_t g_listen = SOCK_BAD;
static client_t g_c[SERVER_MAX_CLIENTS];
static uint32_t g_ids; /* connections accepted so far */
static char g_root[SRV_ROOT_TEXT];

/* ---- SHA-1 and base64 (WebSocket handshake) ------------------------------------------------- */

/** The working variables a to e of SHA-1, as indices of the hash value H0 to H4. */
enum { SHA_A = 0, SHA_B, SHA_C, SHA_D, SHA_E };

static uint32_t rol(uint32_t x, int n)
{
    return (x << n) | (x >> (SRV_SHA1_WORD_BITS - n));
}

/** SHA-1 of data (FIPS 180-4 section 6.1); words are big-endian. */
static void sha1(const unsigned char *data, size_t len, unsigned char out[SRV_SHA1_DIGEST])
{
    static const uint32_t k_round[] = SRV_SHA1_K;
    uint32_t h[SRV_SHA1_WORDS] = SRV_SHA1_H;
    size_t total = ((len + SRV_SHA1_LEN_BYTES) / SRV_SHA1_BLOCK + 1u) * SRV_SHA1_BLOCK;
    unsigned char *m = (unsigned char *)calloc(total, 1);
    uint64_t bits = (uint64_t)len * CHAR_BIT;
    size_t off, j;
    int i;
    if (m == NULL) {
        memset(out, 0, SRV_SHA1_DIGEST);
        return;
    }
    memcpy(m, data, len);
    m[len] = SRV_SHA1_PAD;
    for (j = 0; j < SRV_SHA1_LEN_BYTES; j++) {
        m[total - 1u - j] = (unsigned char)(bits >> (CHAR_BIT * j));
    }
    for (off = 0; off < total; off += SRV_SHA1_BLOCK) {
        uint32_t w[SRV_SHA1_ROUNDS], a, b, c, d, e;
        for (i = 0; i < SRV_SHA1_BLOCK_WORDS; i++) {
            const unsigned char *p = m + off + (size_t)i * SRV_SHA1_WORD_BYTES;
            w[i] = 0u;
            for (j = 0; j < SRV_SHA1_WORD_BYTES; j++) {
                w[i] = (w[i] << CHAR_BIT) | p[j];
            }
        }
        for (i = SRV_SHA1_BLOCK_WORDS; i < SRV_SHA1_ROUNDS; i++) {
            w[i] = rol(w[i - SRV_SHA1_TAP_A] ^ w[i - SRV_SHA1_TAP_B] ^ w[i - SRV_SHA1_TAP_C] ^ w[i - SRV_SHA1_TAP_D], 1);
        }
        a = h[SHA_A]; b = h[SHA_B]; c = h[SHA_C]; d = h[SHA_D]; e = h[SHA_E];
        for (i = 0; i < SRV_SHA1_ROUNDS; i++) {
            uint32_t f, t;
            if (i < SRV_SHA1_PARITY_FIRST) f = (b & c) | (~b & d);             /* Ch */
            else if (i < SRV_SHA1_MAJ_FIRST) f = b ^ c ^ d;                     /* Parity */
            else if (i < SRV_SHA1_MAJ_END) f = (b & c) | (b & d) | (c & d);     /* Maj */
            else f = b ^ c ^ d;                                                 /* Parity */
            t = rol(a, SRV_SHA1_ROT_A) + f + e + k_round[i / SRV_SHA1_STAGE_ROUNDS] + w[i];
            e = d; d = c; c = rol(b, SRV_SHA1_ROT_B); b = a; a = t;
        }
        h[SHA_A] += a; h[SHA_B] += b; h[SHA_C] += c; h[SHA_D] += d; h[SHA_E] += e;
    }
    free(m);
    for (i = 0; i < SRV_SHA1_WORDS; i++) {
        for (j = 0; j < SRV_SHA1_WORD_BYTES; j++) {
            out[(size_t)i * SRV_SHA1_WORD_BYTES + j] = (unsigned char)(h[i] >> (CHAR_BIT * (SRV_SHA1_WORD_BYTES - 1u - j)));
        }
    }
}

/** Base64 of n bytes (RFC 4648 section 4), padded with '=', NUL-terminated. */
static void base64(const unsigned char *in, size_t n, char *out)
{
    static const char t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t i, j, o = 0;
    for (i = 0; i < n; i += SRV_B64_IN_BYTES) {
        uint32_t v = 0u;
        for (j = 0; j < SRV_B64_IN_BYTES; j++) {
            v = (v << CHAR_BIT) | ((i + j < n) ? in[i + j] : 0u);
        }
        /* character j exists while it holds bits of input byte j - 1 (the first two always) */
        for (j = 0; j < SRV_B64_OUT_CHARS; j++) {
            out[o++] = (i + j <= n) ? t[(v >> (SRV_B64_BITS * (SRV_B64_OUT_CHARS - 1u - j))) & SRV_B64_MASK] : '=';
        }
    }
    out[o] = '\0';
}

/* ---- Output buffers --------------------------------------------------------------------------- */

static void out_put(client_t *c, const void *data, size_t n)
{
    if (c->out_pos > 0u && c->out_pos == c->out_len) {
        c->out_pos = c->out_len = 0u;
    }
    if (c->out_len + n > c->out_cap) {
        size_t cap = c->out_cap ? c->out_cap : SRV_OUT_INITIAL;
        unsigned char *p;
        if (c->out_pos > 0u) {
            memmove(c->out, c->out + c->out_pos, c->out_len - c->out_pos);
            c->out_len -= c->out_pos;
            c->out_pos = 0u;
        }
        while (c->out_len + n > cap) {
            cap *= SRV_OUT_GROWTH;
        }
        if (cap != c->out_cap) {
            p = (unsigned char *)realloc(c->out, cap);
            if (p == NULL) {
                c->st = C_CLOSING;
                return;
            }
            c->out = p;
            c->out_cap = cap;
        }
    }
    memcpy(c->out + c->out_len, data, n);
    c->out_len += n;
}

static void ws_frame(client_t *c, int opcode, const void *data, size_t n)
{
    unsigned char h[SRV_WS_HEAD64];
    size_t hl;
    h[0] = (unsigned char)(SRV_WS_FIN | opcode);
    if (n < SRV_WS_LEN16) {
        h[1] = (unsigned char)n;
        hl = SRV_WS_HEAD;
    } else if (n < SRV_WS_LEN16_LIMIT) {
        h[1] = SRV_WS_LEN16;
        h[SRV_WS_HEAD] = (unsigned char)(n >> CHAR_BIT);
        h[SRV_WS_HEAD + 1u] = (unsigned char)n;
        hl = SRV_WS_HEAD16;
    } else {
        size_t i;
        h[1] = SRV_WS_LEN64;
        for (i = 0; i < SRV_WS_EXT64_BYTES; i++) {
            h[SRV_WS_HEAD + i] = (unsigned char)((uint64_t)n >> (CHAR_BIT * (SRV_WS_EXT64_BYTES - 1u - i)));
        }
        hl = SRV_WS_HEAD64;
    }
    out_put(c, h, hl);
    out_put(c, data, n);
}

static void drop(client_t *c)
{
    if (c->s != SOCK_BAD) {
        sock_close(c->s);
    }
    free(c->out);
    memset(c, 0, sizeof(*c));
    c->s = SOCK_BAD;
    c->st = C_FREE;
}

/* ---- HTTP ------------------------------------------------------------------------------------ */

static const char *mime(const char *path)
{
    const char *dot = strrchr(path, '.');
    if (dot == NULL) return "application/octet-stream";
    if (strcmp(dot, ".html") == 0) return "text/html; charset=utf-8";
    if (strcmp(dot, ".js") == 0 || strcmp(dot, ".mjs") == 0) return "text/javascript; charset=utf-8";
    if (strcmp(dot, ".css") == 0) return "text/css; charset=utf-8";
    if (strcmp(dot, ".json") == 0) return "application/json";
    if (strcmp(dot, ".svg") == 0) return "image/svg+xml";
    if (strcmp(dot, ".png") == 0) return "image/png";
    if (strcmp(dot, ".ico") == 0) return "image/x-icon";
    if (strcmp(dot, ".wav") == 0) return "audio/wav"; /* aural alerts (groundstation/aural) */
    if (strcmp(dot, ".txt") == 0 || strcmp(dot, ".md") == 0 || strcmp(dot, ".LICENSE") == 0) return "text/plain; charset=utf-8";
    return "application/octet-stream";
}

static void http_status(client_t *c, int code, const char *text)
{
    char hdr[SRV_HEADER_TEXT];
    int n = snprintf(hdr, sizeof(hdr),
                     "HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
                     code, text, (unsigned)strlen(text));
    out_put(c, hdr, (size_t)n);
    out_put(c, text, strlen(text));
    c->st = C_CLOSING;
}

static const char *header(const char *req, const char *name, char *val, size_t vn)
{
    static const char crlf[] = "\r\n"; /* end of a header line (RFC 9112 section 2.1) */
    const char *p = req;
    size_t nl = strlen(name);
    while ((p = strstr(p, crlf)) != NULL) {
        p += strlen(crlf);
        if (strncmp(p, crlf, strlen(crlf)) == 0) break;
        {
            size_t i;
            bool match = true;
            for (i = 0; i < nl; i++) {
                if (tolower((unsigned char)p[i]) != tolower((unsigned char)name[i])) {
                    match = false;
                    break;
                }
            }
            if (match && p[nl] == ':') {
                const char *v = p + nl + 1;
                size_t k = 0;
                while (*v == ' ') v++;
                while (*v != '\r' && *v != '\0' && k + 1u < vn) val[k++] = *v++;
                val[k] = '\0';
                return val;
            }
        }
    }
    return NULL;
}

static void serve_file(client_t *c, const char *url)
{
    char path[SRV_FILE_PATH];
    char rel[SRV_URL_TEXT];
    size_t i, k = 0;
    FILE *f;
    long sz;
    char hdr[SRV_HEADER_TEXT];
    int n;
    for (i = 0; url[i] != '\0' && url[i] != '?' && url[i] != '#' && k + 1u < sizeof(rel); i++) {
        rel[k++] = url[i];
    }
    rel[k] = '\0';
    if (strcmp(rel, "/") == 0) {
        snprintf(rel, sizeof(rel), "/index.html");
    }
    if (strstr(rel, "..") != NULL || strchr(rel, '\\') != NULL || rel[0] != '/') {
        http_status(c, SRV_HTTP_FORBIDDEN, "Forbidden");
        return;
    }
    snprintf(path, sizeof(path), "%s%s", g_root, rel);
    f = fopen(path, "rb");
    if (f == NULL && strcmp(rel, GS_LOCAL_CONFIG_URL) == 0) {
        /* the optional local settings file is absent: an empty object, so the browser reads
           "no settings" instead of logging a failed request */
        static const char empty[] = "{}";
        n = snprintf(hdr, sizeof(hdr),
                     "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %u\r\n"
                     "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                     (unsigned)(sizeof(empty) - 1u));
        out_put(c, hdr, (size_t)n);
        out_put(c, empty, sizeof(empty) - 1u);
        c->st = C_CLOSING;
        return;
    }
    if (f == NULL) {
        http_status(c, SRV_HTTP_NOT_FOUND, "Not Found");
        return;
    }
    fseek(f, 0, SEEK_END);
    sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    n = snprintf(hdr, sizeof(hdr),
                 "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %ld\r\nCache-Control: no-cache\r\n"
                 "Connection: close\r\n\r\n",
                 mime(path), sz);
    out_put(c, hdr, (size_t)n);
    if (sz > 0) {
        unsigned char *buf = (unsigned char *)malloc((size_t)sz);
        if (buf != NULL) {
            size_t got = fread(buf, 1, (size_t)sz, f);
            out_put(c, buf, got);
            free(buf);
        }
    }
    fclose(f);
    c->st = C_CLOSING;
}

/** Content-Length of a request: 0 when absent, GTILES_BODY_MAX + 1 when it is not a number. */
static size_t body_length(const char *req)
{
    char v[GTILES_KEY_MAX + GTILES_KEY_MAX];
    unsigned long n;
    if (header(req, "Content-Length", v, sizeof(v)) == NULL) {
        return 0u;
    }
    if (sscanf(v, "%lu", &n) != 1) {
        return GTILES_BODY_MAX + 1u;
    }
    return (n > GTILES_BODY_MAX) ? (GTILES_BODY_MAX + 1u) : (size_t)n;
}

static bool starts(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

/** A request from a page of this computer's ground station: Host and Origin (when sent) on loopback. */
static bool loopback_request(const char *req)
{
    char v[GTILES_PATH_MAX];
    if ((header(req, "Host", v, sizeof(v)) != NULL) && !starts(v, GTILES_HOST_LOCALHOST) &&
        !starts(v, GTILES_HOST_LOOPBACK)) {
        return false; /* another name resolving to this computer (DNS rebinding) */
    }
    if ((header(req, "Origin", v, sizeof(v)) != NULL) && !starts(v, GTILES_ORIGIN_LOCALHOST) &&
        !starts(v, GTILES_ORIGIN_LOOPBACK)) {
        return false; /* a page of another site */
    }
    return true;
}

static void http_json(client_t *c, int code, const char *body)
{
    char hdr[GTILES_REPLY_MAX];
    int n = snprintf(hdr, sizeof(hdr),
                     "HTTP/1.1 %d %s\r\nContent-Type: application/json\r\nContent-Length: %u\r\n"
                     "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                     code, (code == GTILES_HTTP_OK) ? "OK" : "Error", (unsigned)strlen(body));
    out_put(c, hdr, (size_t)n);
    out_put(c, body, strlen(body));
    c->st = C_CLOSING;
}

/** The shared Google 3D Tiles counter (gtiles.h). */
static void api_google_tiles(client_t *c, const char *method, const char *req, const char *body)
{
    char out[GTILES_REPLY_MAX];
    char config[GTILES_PATH_MAX];
    int n;
    if (!loopback_request(req)) {
        http_json(c, GTILES_HTTP_FORBIDDEN, "{\"error\":\"only the ground station served by this simulator may use this\"}");
        return;
    }
    n = snprintf(config, sizeof(config), "%s%s", g_root, GS_LOCAL_CONFIG_URL);
    if ((n < 0) || ((size_t)n >= sizeof(config))) {
        http_json(c, GTILES_HTTP_UNAVAILABLE, "{\"error\":\"the ground station folder path is too long\"}");
        return;
    }
    http_json(c, gtiles_http(method, body, config, time(NULL), out, sizeof(out)), out);
}

/** The app endpoint (SRV_APP_URL): answered by the simulator's callback (server_cb_t.on_app). */
static void api_app(client_t *c, const char *method, const char *req, const char *body, const server_cb_t *cb)
{
    char out[SRV_APP_REPLY_MAX];
    int code;
    if (!loopback_request(req)) {
        http_json(c, GTILES_HTTP_FORBIDDEN, "{\"error\":\"only a program on this computer may use this\"}");
        return;
    }
    if (cb == NULL || cb->on_app == NULL) {
        http_json(c, GTILES_HTTP_UNAVAILABLE, "{\"error\":\"no app host\"}");
        return;
    }
    out[0] = '\0';
    code = cb->on_app(cb->ctx, method, body, out, sizeof(out));
    http_json(c, code, out[0] != '\0' ? out : "{}");
}

/** Whether a request's path is an API path (exactly, or followed by a query). */
static bool is_api(const char *url, const char *path)
{
    size_t n = strlen(path);
    return (strncmp(url, path, n) == 0) && ((url[n] == '\0') || (url[n] == '?'));
}

static void http_request(client_t *c, char *req, const char *body, const server_cb_t *cb, int idx)
{
    char method[SRV_METHOD_TEXT], url[SRV_URL_TEXT], key[SRV_WS_KEY_TEXT], upg[SRV_UPGRADE_TEXT];
    bool parsed = (sscanf(req, "%7s %511s", method, url) == SRV_REQUEST_FIELDS); /* widths: the sizes less 1 */
    if (parsed && is_api(url, GTILES_URL)) {
        api_google_tiles(c, method, req, body);
        return;
    }
    if (parsed && is_api(url, SRV_APP_URL)) {
        api_app(c, method, req, body, cb);
        return;
    }
    if (!parsed || strcmp(method, "GET") != 0) {
        http_status(c, SRV_HTTP_NOT_ALLOWED, "Method Not Allowed");
        return;
    }
    if (strcmp(url, "/ws") == 0 && header(req, "Upgrade", upg, sizeof(upg)) != NULL &&
        header(req, "Sec-WebSocket-Key", key, sizeof(key)) != NULL) {
        char cat[SRV_ACCEPT_INPUT], acc[SRV_ACCEPT_TEXT], resp[SRV_RESPONSE_TEXT];
        unsigned char dig[SRV_SHA1_DIGEST];
        int n;
        snprintf(cat, sizeof(cat), "%s%s", key, SRV_WS_GUID);
        sha1((const unsigned char *)cat, strlen(cat), dig);
        base64(dig, SRV_SHA1_DIGEST, acc);
        n = snprintf(resp, sizeof(resp),
                     "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                     "Sec-WebSocket-Accept: %s\r\n\r\n",
                     acc);
        out_put(c, resp, (size_t)n);
        c->st = C_WS;
        c->opened = true;
        if (cb != NULL && cb->on_open != NULL) {
            cb->on_open(cb->ctx, idx);
        }
        return;
    }
    serve_file(c, url);
}

/* ---- WebSocket input --------------------------------------------------------------------------- */

static void ws_input(client_t *c, const server_cb_t *cb, int idx)
{
    for (;;) {
        unsigned char *b = c->in;
        size_t avail = c->in_len, hl = SRV_WS_HEAD, n, i;
        int fin, op;
        bool masked;
        unsigned char mask[SRV_WS_MASK_BYTES] = { 0 };
        if (avail < SRV_WS_HEAD) return;
        fin = (b[0] & SRV_WS_FIN) != 0;
        op = b[0] & SRV_WS_OPCODE_MASK;
        masked = (b[1] & SRV_WS_MASKED) != 0;
        n = b[1] & SRV_WS_LEN_MASK;
        if (n == SRV_WS_LEN16) {
            if (avail < SRV_WS_HEAD16) return;
            n = ((size_t)b[SRV_WS_HEAD] << CHAR_BIT) | b[SRV_WS_HEAD + 1u];
            hl = SRV_WS_HEAD16;
        } else if (n == SRV_WS_LEN64) {
            uint64_t v = 0;
            if (avail < SRV_WS_HEAD64) return;
            for (i = 0; i < SRV_WS_EXT64_BYTES; i++) v = (v << CHAR_BIT) | b[SRV_WS_HEAD + i];
            if (v > SRV_IN_MAX) { c->st = C_CLOSING; return; }
            n = (size_t)v;
            hl = SRV_WS_HEAD64;
        }
        if (masked) {
            if (avail < hl + SRV_WS_MASK_BYTES) return;
            memcpy(mask, b + hl, SRV_WS_MASK_BYTES);
            hl += SRV_WS_MASK_BYTES;
        }
        if (hl + n > SRV_IN_MAX) { c->st = C_CLOSING; return; }
        if (avail < hl + n) return;
        for (i = 0; i < n; i++) b[hl + i] ^= mask[i % SRV_WS_MASK_BYTES];

        if (op == SRV_WS_OP_CLOSE) {
            ws_frame(c, SRV_WS_OP_CLOSE, b + hl, n < SRV_WS_CLOSE_ECHO ? n : SRV_WS_CLOSE_ECHO);
            c->st = C_CLOSING;
        } else if (op == SRV_WS_OP_PING) {
            ws_frame(c, SRV_WS_OP_PONG, b + hl, n);
        } else if (op == SRV_WS_OP_TEXT || op == SRV_WS_OP_BINARY || op == SRV_WS_OP_CONT) {
            if (op != SRV_WS_OP_CONT) c->msg_len = 0u;
            if (c->msg_len + n <= SRV_MSG_MAX) {
                memcpy(c->msg + c->msg_len, b + hl, n);
                c->msg_len += n;
            }
            if (fin) {
                c->msg[c->msg_len] = '\0';
                if (cb != NULL && cb->on_text != NULL) cb->on_text(cb->ctx, idx, c->msg);
                c->msg_len = 0u;
            }
        } else {
            /* pong or reserved: ignore */
        }
        memmove(c->in, c->in + hl + n, avail - hl - n);
        c->in_len = avail - hl - n;
        if (c->st == C_CLOSING) return;
    }
}

/* ---- Public API -------------------------------------------------------------------------------- */

/** Socket library and connection slots, and the folder files are served from. False when the
    socket library cannot be started. */
static bool server_init(const char *root)
{
    int i;
#ifdef _WIN32
    WSADATA wd;
    if (WSAStartup(MAKEWORD(SRV_WINSOCK_MAJOR, SRV_WINSOCK_MINOR), &wd) != 0) return false;
#endif
    snprintf(g_root, sizeof(g_root), "%s", root);
    for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
        memset(&g_c[i], 0, sizeof(g_c[i]));
        g_c[i].s = SOCK_BAD;
    }
    return true;
}

/** Listen on a loopback port; false when the port is in use (or no socket can be made). */
static bool listen_on(uint16_t port)
{
    struct sockaddr_in a;
    int one = 1;
#ifdef _WIN32
    u_long nb = 1;
#endif
    g_listen = socket(AF_INET, SOCK_STREAM, 0);
    if (g_listen == SOCK_BAD) return false;
#ifdef _WIN32
    /* another program on the port makes bind fail, whatever its options (no port sharing) */
    setsockopt(g_listen, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&one, sizeof(one));
    ioctlsocket(g_listen, FIONBIO, &nb);
#else
    setsockopt(g_listen, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
    fcntl(g_listen, F_SETFL, fcntl(g_listen, F_GETFL, 0) | O_NONBLOCK);
#endif
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(g_listen, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(g_listen, SRV_LISTEN_BACKLOG) != 0) {
        sock_close(g_listen);
        g_listen = SOCK_BAD;
        return false;
    }
    return true;
}

int server_open(uint16_t port, const char *root)
{
    if (!server_init(root)) return -1;
    if (!listen_on(port)) {
#ifdef _WIN32
        WSACleanup();
#endif
        return -1;
    }
    return 0;
}

/** Whether an exclusive bind of a test socket to the wildcard address of the family (0.0.0.0 or
    [::]) on the port fails because another socket holds the port. False when the family is not
    available. */
static bool held_in_family(int family, uint16_t port)
{
    struct sockaddr_in a4;
    struct sockaddr_in6 a6;
    sock_t s = socket(family, SOCK_STREAM, 0);
    bool busy;
    int one = 1, r;
    if (s == SOCK_BAD) return false;
#ifdef _WIN32
    setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&one, sizeof(one));
#else
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
#endif
    if (family == AF_INET) {
        memset(&a4, 0, sizeof(a4));
        a4.sin_family = AF_INET;
        a4.sin_port = htons(port);
        a4.sin_addr.s_addr = htonl(INADDR_ANY);
        r = bind(s, (struct sockaddr *)&a4, sizeof(a4));
    } else {
        memset(&a6, 0, sizeof(a6));
        a6.sin6_family = AF_INET6;
        a6.sin6_port = htons(port);
        a6.sin6_addr = in6addr_any;
        r = bind(s, (struct sockaddr *)&a6, sizeof(a6));
    }
#ifdef _WIN32
    busy = (r != 0) && ((WSAGetLastError() == WSAEADDRINUSE) || (WSAGetLastError() == WSAEACCES));
#else
    busy = (r != 0) && (errno == EADDRINUSE);
#endif
    sock_close(s);
    return busy;
}

/** Whether another program holds the port on any address of this computer: 127.0.0.1, [::1] or
    the wildcard of either family. The exclusive wildcard bind fails when any socket of the family
    holds the port, so a program on 127.0.0.1:<port> or [::1]:<port> that does not exclude others
    is seen too: it could bind beside the simulator, and a browser asked for
    http://localhost:<port>/ may connect to it (over IPv6 first). */
static bool port_busy(uint16_t port)
{
    return held_in_family(AF_INET, port) || held_in_family(AF_INET6, port);
}

int server_open_search(uint16_t first, int count, const char *root, uint16_t *chosen)
{
    int i;
    if (!server_init(root)) return -1;
    for (i = 0; i < count && (long)first + i <= (long)UINT16_MAX; i++) {
        if (port_busy((uint16_t)(first + i))) continue;
        if (listen_on((uint16_t)(first + i))) {
            if (chosen != NULL) *chosen = (uint16_t)(first + i);
            return 0;
        }
    }
#ifdef _WIN32
    WSACleanup();
#endif
    return -1;
}

static void accept_new(void)
{
    for (;;) {
        sock_t s = accept(g_listen, NULL, NULL);
        int i, one = 1;
        if (s == SOCK_BAD) return;
        for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
            if (g_c[i].st == C_FREE) break;
        }
        if (i == SERVER_MAX_CLIENTS) {
            sock_close(s);
            continue;
        }
#ifdef _WIN32
        {
            u_long nb = 1;
            ioctlsocket(s, FIONBIO, &nb);
        }
#else
        fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
#endif
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
        memset(&g_c[i], 0, sizeof(g_c[i]));
        g_c[i].s = s;
        g_c[i].st = C_HTTP;
        g_ids++;
        if (g_ids == 0u) g_ids = 1u; /* 0 stands for no connection */
        g_c[i].id = g_ids;
    }
}

void server_poll(int timeout_ms, const server_cb_t *cb)
{
    fd_set rd, wr;
    struct timeval tv;
    sock_t maxfd = g_listen;
    int i;
    if (g_listen == SOCK_BAD) return;
    FD_ZERO(&rd);
    FD_ZERO(&wr);
    FD_SET(g_listen, &rd);
    for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
        client_t *c = &g_c[i];
        if (c->st == C_FREE) continue;
        FD_SET(c->s, &rd);
        if (c->out_len > c->out_pos) FD_SET(c->s, &wr);
        if (c->s > maxfd) maxfd = c->s;
    }
    tv.tv_sec = timeout_ms / SRV_MS_PER_S;
    tv.tv_usec = (timeout_ms % SRV_MS_PER_S) * SRV_US_PER_MS;
    if (select((int)maxfd + 1, &rd, &wr, NULL, &tv) <= 0) return;
    if (FD_ISSET(g_listen, &rd)) accept_new();

    for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
        client_t *c = &g_c[i];
        if (c->st == C_FREE) continue;
        if (FD_ISSET(c->s, &rd) && c->st != C_CLOSING) {
            int r = (int)recv(c->s, (char *)c->in + c->in_len, (int)(SRV_IN_MAX - c->in_len), 0);
            if (r == 0 || (r < 0 && !sock_would_block())) {
                drop(c);
                continue;
            }
            if (r > 0) {
                c->in_len += (size_t)r;
                if (c->st == C_HTTP) {
                    char *end;
                    c->in[c->in_len < SRV_IN_MAX ? c->in_len : SRV_IN_MAX - 1u] = '\0';
                    end = strstr((char *)c->in, "\r\n\r\n");
                    if (end != NULL) {
                        /* the header, then Content-Length bytes of body (POST to the API) */
                        size_t head = (size_t)(end - (char *)c->in) + strlen("\r\n\r\n");
                        size_t body = body_length((char *)c->in);
                        if (body > GTILES_BODY_MAX) {
                            http_status(c, GTILES_HTTP_TOO_LARGE, "Payload Too Large");
                        } else if (c->in_len >= head + body) {
                            end[strlen("\r\n")] = '\0'; /* keep the last header line's CRLF */
                            c->in[head + body] = '\0';
                            http_request(c, (char *)c->in, (char *)c->in + head, cb, i);
                            c->in_len = 0u;
                        }
                    } else if (c->in_len >= SRV_IN_MAX - 1u) {
                        http_status(c, SRV_HTTP_HEADER_TOO_LARGE, "Request Header Fields Too Large");
                    }
                } else if (c->st == C_WS) {
                    ws_input(c, cb, i);
                }
            }
        }
        if (c->st != C_FREE && c->out_len > c->out_pos) {
            int w = (int)send(c->s, (const char *)c->out + c->out_pos, (int)(c->out_len - c->out_pos), 0);
            if (w > 0) {
                c->out_pos += (size_t)w;
            } else if (w < 0 && !sock_would_block()) {
                drop(c);
                continue;
            }
        }
        if (c->st == C_CLOSING && c->out_pos >= c->out_len) {
            drop(c);
        }
    }
}

void server_send(int client, const char *text, size_t len)
{
    int i;
    for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
        client_t *c = &g_c[i];
        if ((client >= 0 && i != client) || c->st != C_WS) continue;
        if (c->out_len - c->out_pos > SRV_OUT_DROP) {
            c->st = C_CLOSING; /* client not reading: drop it */
            continue;
        }
        ws_frame(c, SRV_WS_OP_TEXT, text, len);
    }
}

bool server_send_binary(int client, const void *data, size_t len)
{
    client_t *c;
    if (client < 0 || client >= SERVER_MAX_CLIENTS || g_c[client].st != C_WS) return false;
    c = &g_c[client];
    if (c->out_len - c->out_pos > SRV_OUT_DROP) {
        c->st = C_CLOSING; /* client not reading: drop it */
        return false;
    }
    ws_frame(c, SRV_WS_OP_BINARY, data, len);
    return true;
}

uint32_t server_client_id(int client)
{
    if (client < 0 || client >= SERVER_MAX_CLIENTS || g_c[client].st != C_WS) return 0u;
    return g_c[client].id;
}

size_t server_backlog(int client)
{
    if (client < 0 || client >= SERVER_MAX_CLIENTS || g_c[client].st != C_WS) return 0u;
    return g_c[client].out_len - g_c[client].out_pos;
}

int server_clients(void)
{
    int i, n = 0;
    for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
        n += (g_c[i].st == C_WS) ? 1 : 0;
    }
    return n;
}

void server_close(void)
{
    int i;
    for (i = 0; i < SERVER_MAX_CLIENTS; i++) {
        if (g_c[i].st != C_FREE) drop(&g_c[i]);
    }
    if (g_listen != SOCK_BAD) {
        sock_close(g_listen);
        g_listen = SOCK_BAD;
    }
#ifdef _WIN32
    WSACleanup();
#endif
}
