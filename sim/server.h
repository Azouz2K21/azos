/**
 * @file server.h
 * @brief Minimal HTTP and WebSocket server for the ground station (test equipment, host only).
 *
 * Serves static files from a root directory and upgrades `GET /ws` to a WebSocket
 * (RFC 6455: masked client frames, fragmentation, ping/pong and close). Single-threaded,
 * non-blocking, polled from the simulator loop.
 */
#ifndef SERVER_H
#define SERVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Largest number of simultaneous connections. */
#define SERVER_MAX_CLIENTS 8

/** Callbacks from server_poll. */
typedef struct {
    void (*on_open)(void *ctx, int client);                   /**< WebSocket opened. */
    void (*on_text)(void *ctx, int client, const char *text); /**< Text message received. */
    void *ctx;                                                /**< Passed to the callbacks. */
} server_cb_t;

/** Open the listening socket. Returns 0 on success. */
int server_open(uint16_t port, const char *root);

/** Accept, read and write for up to timeout_ms milliseconds. */
void server_poll(int timeout_ms, const server_cb_t *cb);

/** Queue a text message to one WebSocket client, or to all when client < 0. */
void server_send(int client, const char *text, size_t len);

/** Bytes queued for a client (back-pressure), or 0. */
size_t server_backlog(int client);

/** Number of open WebSocket clients. */
int server_clients(void);

/** Close every socket. */
void server_close(void);

#endif /* SERVER_H */
