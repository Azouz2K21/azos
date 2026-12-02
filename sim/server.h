/**
 * @file server.h
 * @brief Minimal HTTP and WebSocket server for the ground station (test equipment, host only).
 *
 * Serves static files from a root directory and upgrades `GET /ws` to a WebSocket
 * (RFC 6455: masked client frames, fragmentation, ping/pong and close). Answers two endpoints
 * to programs on this computer: the Google 3D Tiles budget (gtiles.h) and the app endpoint
 * (SRV_APP_URL, server_cb_t.on_app). Single-threaded, non-blocking, polled from the simulator
 * loop.
 */
#ifndef SERVER_H
#define SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "server_params.h" /* SERVER_MAX_CLIENTS and the protocol constants */

/** Callbacks from server_poll. */
typedef struct {
    void (*on_open)(void *ctx, int client);                   /**< WebSocket opened. */
    void (*on_text)(void *ctx, int client, const char *text); /**< Text message received. */
    void *ctx;                                                /**< Passed to the callbacks. */
    /** A request to the app endpoint (SRV_APP_URL) from this computer: write the JSON answer to
        out and return the HTTP status. NULL: the endpoint answers 503. */
    int (*on_app)(void *ctx, const char *method, const char *body, char *out, size_t out_size);
} server_cb_t;

/** Open the listening socket on a loopback port. Returns 0 on success, -1 when the port is in use. */
int server_open(uint16_t port, const char *root);

/** Open the listening socket on the first free loopback port of first .. first + count - 1, and
    write it to chosen. Returns 0 on success, -1 when every one is in use. */
int server_open_search(uint16_t first, int count, const char *root, uint16_t *chosen);

/** Accept, read and write for up to timeout_ms milliseconds. */
void server_poll(int timeout_ms, const server_cb_t *cb);

/** Queue a text message to one WebSocket client, or to all when client < 0. */
void server_send(int client, const char *text, size_t len);

/** Queue a binary message to one WebSocket client (the camera picture, sim/cam_stream.h); false
    when no WebSocket is open in that slot. */
bool server_send_binary(int client, const void *data, size_t len);

/** Bytes queued for a client (back-pressure), or 0. */
size_t server_backlog(int client);

/** A number that names the WebSocket connection open in a client slot (never 0, different for
    every connection), or 0 when none is open there: a slot is used again after a client leaves. */
uint32_t server_client_id(int client);

/** Number of open WebSocket clients. */
int server_clients(void);

/** Close every socket. */
void server_close(void);

#endif /* SERVER_H */
