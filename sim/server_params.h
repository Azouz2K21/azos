/* GENERATED from params/sim_server.ini by tools/gen_params.py - do not edit. */
/**
 * @file server_params.h
 * @brief Constants of the simulator's HTTP and WebSocket server for the ground station
 *        (sim/server.c): connection limits and buffer sizes, the HTTP status codes it answers with
 *        (RFC 9110), the WebSocket framing of RFC 6455 and the SHA-1 (FIPS 180-4) and base64 (RFC
 *        4648) of the WebSocket handshake. Test equipment, host only.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_server.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_SERVER_PARAMS_H
#define SIM_SERVER_PARAMS_H

#include "azos/azos_types.h"

/* ---- Connections and buffers ----------------------------------------------------------------- */

/**
 * Largest number of simultaneous connections (WebSockets and HTTP requests), count.
 *
 * each page holds one WebSocket and loads its files over a few short HTTP connections: the
 * launcher, the telemetry window, a ground station, the Unreal IG's four cockpit display pages and
 * a test client, with room for the page loads; below the 64 sockets of select() on Windows
 * (FD_SETSIZE) with the listening socket. Valid range 1 .. 60 count. Source: design. Status:
 * assumed.
 */
#define SERVER_MAX_CLIENTS 32

/**
 * Connections the operating system queues before the server accepts them (listen backlog), count.
 *
 * as many as the connection slots: the loop accepts every waiting connection at each poll. Valid
 * range 1 .. 128 count. Source: design. Status: imported.
 */
#define SRV_LISTEN_BACKLOG (SERVER_MAX_CLIENTS)

/**
 * TCP port of the ground station when --port is not given (http://localhost:8080/).
 *
 * Valid range 1 .. 65535. Source: icd: docs/icd/ground-station-protocol.md, Transport. Status:
 * imported.
 */
#define SRV_DEFAULT_PORT 8080

/**
 * Ports tried, from SRV_DEFAULT_PORT up, when --port is not given and the default port is in use,
 * count.
 *
 * another program often holds 8080 (a development web server): 8080 to 8099. Valid range 1 .. 1000
 * count. Source: design. Status: assumed.
 */
#define SRV_PORT_SEARCH 20

/**
 * Path of the app endpoint: GET the instance (process ID, port), POST "open <page>" (ui open).
 *
 * Source: icd: docs/icd/ground-station-protocol.md, AZOS app. Status: assumed.
 */
#define SRV_APP_URL "/api/app"

/**
 * Largest answer of the app endpoint, bytes.
 *
 * Valid range 128 .. 8192 bytes. Source: design. Status: assumed.
 */
#define SRV_APP_REPLY_MAX 512

/**
 * Receive buffer of each connection: one HTTP request (header and body) or the WebSocket frames not
 * processed yet, bytes.
 *
 * 64 KiB: a browser request header is a few KiB and the tile-budget body at most GTILES_BODY_MAX;
 * client WebSocket messages are single command lines. Valid range 4096 .. 16777216 bytes. Source:
 * design. Status: imported.
 */
#define SRV_IN_MAX (64u * 1024u)

/**
 * Longest WebSocket message kept after joining its fragments (the rest is dropped), bytes.
 *
 * client messages are command lines (docs/icd/ground-station-protocol.md, Client to server), far
 * shorter. Valid range 512 .. 16777216 bytes. Source: design. Status: imported.
 */
#define SRV_MSG_MAX (64u * 1024u)

/**
 * First size of a connection's send buffer; it doubles when a message does not fit, bytes.
 *
 * holds a frame, schema or file without growing in most cases. Valid range 1024 .. 16777216 bytes.
 * Source: design. Status: imported.
 */
#define SRV_OUT_INITIAL 65536u

/**
 * Factor by which a send buffer grows when a message does not fit.
 *
 * Valid range 2 .. 16. Source: design. Status: imported.
 */
#define SRV_OUT_GROWTH 2u

/**
 * Unsent data above which a WebSocket client that does not read is dropped, bytes.
 *
 * 8 MiB, several seconds of frame and status messages: a stalled browser tab must not grow the
 * simulator's memory without bound. Valid range 65536 .. 1073741824 bytes. Source: design. Status:
 * imported.
 */
#define SRV_OUT_DROP (8u * 1024u * 1024u)

/**
 * Longest path of the folder served (--root), with its terminating NUL, bytes.
 *
 * Valid range 16 .. 4096 bytes. Source: design. Status: imported.
 */
#define SRV_ROOT_TEXT 512

/**
 * Longest URL path of a request kept, with its terminating NUL, bytes.
 *
 * the request-line parser reads at most one character less (%511s in http_request). Valid range 16
 * .. 4096 bytes. Source: design. Status: imported.
 */
#define SRV_URL_TEXT 512

/**
 * Longest file path served: the root folder followed by the URL path, bytes.
 *
 * Valid range 32 .. 8192 bytes. Source: design. Status: imported.
 */
#define SRV_FILE_PATH (SRV_ROOT_TEXT + SRV_URL_TEXT)

/**
 * Size of the response header of a file or of an error, bytes.
 *
 * Valid range 128 .. 4096 bytes. Source: design. Status: imported.
 */
#define SRV_HEADER_TEXT 256

/**
 * Longest HTTP method word kept, with its terminating NUL (GET, POST, OPTIONS), bytes.
 *
 * the request-line parser reads at most one character less (%7s in http_request). Valid range 4 ..
 * 64 bytes. Source: design. Status: imported.
 */
#define SRV_METHOD_TEXT 8

/**
 * Fields read from the request line: the method and the URL, count.
 *
 * Valid range 2 .. 2 count. Source: standard: RFC 9112 section 3 (method SP request-target SP
 * HTTP-version). Status: imported.
 */
#define SRV_REQUEST_FIELDS 2

/**
 * Longest Sec-WebSocket-Key header value kept, with its terminating NUL, bytes.
 *
 * the key is 24 base64 characters (RFC 6455 section 4.1). Valid range 32 .. 1024 bytes. Source:
 * design. Status: imported.
 */
#define SRV_WS_KEY_TEXT 128

/**
 * Longest Upgrade header value kept, with its terminating NUL, bytes.
 *
 * Valid range 16 .. 1024 bytes. Source: design. Status: imported.
 */
#define SRV_UPGRADE_TEXT 64

/**
 * Size of the text hashed for Sec-WebSocket-Accept: the client's key followed by SRV_WS_GUID,
 * bytes.
 *
 * Valid range 64 .. 1024 bytes. Source: design. Status: imported.
 */
#define SRV_ACCEPT_INPUT 256

/**
 * Size of the Sec-WebSocket-Accept value: the base64 text of a SHA-1 digest (28 characters) and its
 * terminating NUL, bytes.
 *
 * Valid range 29 .. 1024 bytes. Source: design. Status: imported.
 */
#define SRV_ACCEPT_TEXT 64

/**
 * Size of the 101 Switching Protocols response, bytes.
 *
 * Valid range 128 .. 1024 bytes. Source: design. Status: imported.
 */
#define SRV_RESPONSE_TEXT 256

/* ---- Time units ------------------------------------------------------------------------------ */

/**
 * Milliseconds per second, ms/s.
 *
 * Valid range 1000 .. 1000 ms/s. Source: definition. Status: imported.
 */
#define SRV_MS_PER_S 1000

/**
 * Microseconds per millisecond, us/ms.
 *
 * Valid range 1000 .. 1000 us/ms. Source: definition. Status: imported.
 */
#define SRV_US_PER_MS 1000

/* ---- Windows sockets (Windows builds only) --------------------------------------------------- */

/**
 * Major version of the Windows Sockets interface requested from WSAStartup.
 *
 * Valid range 2 .. 2. Source: standard: Microsoft Windows Sockets 2 API, WSAStartup (version 2.2).
 * Status: imported.
 */
#define SRV_WINSOCK_MAJOR 2

/**
 * Minor version of the Windows Sockets interface requested from WSAStartup.
 *
 * Valid range 0 .. 2. Source: standard: Microsoft Windows Sockets 2 API, WSAStartup (version 2.2).
 * Status: imported.
 */
#define SRV_WINSOCK_MINOR 2

/* ---- HTTP status codes ----------------------------------------------------------------------- */

/*
 * Status codes the server and the Google 3D Tiles budget endpoint (sim/gtiles.c, GTILES_HTTP_*)
 * answer with.
 */

/**
 * HTTP status OK: the request succeeded.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.3.1. Status: imported.
 */
#define SRV_HTTP_OK 200

/**
 * HTTP status Bad Request: the request is malformed.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.5.1. Status: imported.
 */
#define SRV_HTTP_BAD_REQUEST 400

/**
 * HTTP status Forbidden: a path outside the served folder, or an API request from another site.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.5.4. Status: imported.
 */
#define SRV_HTTP_FORBIDDEN 403

/**
 * HTTP status Not Found: no such file.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.5.5. Status: imported.
 */
#define SRV_HTTP_NOT_FOUND 404

/**
 * HTTP status Method Not Allowed: a method other than GET for a file.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.5.6. Status: imported.
 */
#define SRV_HTTP_NOT_ALLOWED 405

/**
 * HTTP status Content Too Large: a request body over GTILES_BODY_MAX.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.5.14. Status: imported.
 */
#define SRV_HTTP_TOO_LARGE 413

/**
 * HTTP status Request Header Fields Too Large: a request header that fills SRV_IN_MAX.
 *
 * Valid range 100 .. 599. Source: standard: RFC 6585 section 5. Status: imported.
 */
#define SRV_HTTP_HEADER_TOO_LARGE 431

/**
 * HTTP status Service Unavailable: the endpoint cannot serve the request now.
 *
 * Valid range 100 .. 599. Source: standard: RFC 9110 section 15.6.4. Status: imported.
 */
#define SRV_HTTP_UNAVAILABLE 503

/* ---- WebSocket framing (RFC 6455) ------------------------------------------------------------ */

/*
 * Frame header: byte 0 holds FIN and the opcode, byte 1 the MASK bit and a 7-bit payload length;
 * the length codes 126 and 127 announce a 16-bit or 64-bit length in the next bytes (network byte
 * order), then come the 4-byte masking key of a client frame and the payload (RFC 6455 section
 * 5.2).
 */

/**
 * FIN bit of header byte 0: last fragment of a message.
 *
 * Valid range 0 .. 255. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_FIN 0x80

/**
 * Opcode bits of header byte 0.
 *
 * Valid range 0 .. 255. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_OPCODE_MASK 0x0F

/**
 * MASK bit of header byte 1: the payload is masked (every client-to-server frame).
 *
 * Valid range 0 .. 255. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_MASKED 0x80

/**
 * Payload length bits of header byte 1.
 *
 * Valid range 0 .. 255. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_LEN_MASK 0x7Fu

/**
 * Payload length code for a 16-bit extended length; shorter payloads have their length in the 7
 * bits.
 *
 * Valid range 126 .. 126. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_LEN16 126u

/**
 * Payload length code for a 64-bit extended length.
 *
 * Valid range 127 .. 127. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_LEN64 127u

/**
 * Payload lengths below this fit the 16-bit extended length, bytes.
 *
 * Valid range 65536 .. 65536 bytes. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_LEN16_LIMIT 65536u

/**
 * Bytes of the basic frame header (header bytes 0 and 1), bytes.
 *
 * Valid range 2 .. 2 bytes. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_HEAD 2u

/**
 * Bytes of the 16-bit extended length, bytes.
 *
 * Valid range 2 .. 2 bytes. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_EXT16_BYTES 2u

/**
 * Bytes of the 64-bit extended length, bytes.
 *
 * Valid range 8 .. 8 bytes. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_EXT64_BYTES 8u

/**
 * Bytes of a frame header with a 16-bit extended length (without masking key), bytes.
 *
 * Valid range 4 .. 4 bytes. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_HEAD16 (SRV_WS_HEAD + SRV_WS_EXT16_BYTES)

/**
 * Bytes of a frame header with a 64-bit extended length (without masking key): the longest header
 * the server sends, bytes.
 *
 * Valid range 10 .. 10 bytes. Source: standard: RFC 6455 section 5.2. Status: imported.
 */
#define SRV_WS_HEAD64 (SRV_WS_HEAD + SRV_WS_EXT64_BYTES)

/**
 * Bytes of the masking key of a client frame, bytes.
 *
 * Valid range 4 .. 4 bytes. Source: standard: RFC 6455 section 5.3. Status: imported.
 */
#define SRV_WS_MASK_BYTES 4u

/**
 * Bytes of a close frame's payload echoed in the reply: the 2-byte status code, bytes.
 *
 * Valid range 2 .. 2 bytes. Source: standard: RFC 6455 section 5.5.1. Status: imported.
 */
#define SRV_WS_CLOSE_ECHO 2u

/**
 * WebSocket opcode: continuation frame.
 *
 * Valid range 0 .. 15. Source: standard: RFC 6455 section 5.2 and 11.8. Status: imported.
 */
#define SRV_WS_OP_CONT 0x0

/**
 * WebSocket opcode: text frame.
 *
 * Valid range 0 .. 15. Source: standard: RFC 6455 section 5.2 and 11.8. Status: imported.
 */
#define SRV_WS_OP_TEXT 0x1

/**
 * WebSocket opcode: binary frame.
 *
 * Valid range 0 .. 15. Source: standard: RFC 6455 section 5.2 and 11.8. Status: imported.
 */
#define SRV_WS_OP_BINARY 0x2

/**
 * WebSocket opcode: connection close.
 *
 * Valid range 0 .. 15. Source: standard: RFC 6455 section 5.2 and 11.8. Status: imported.
 */
#define SRV_WS_OP_CLOSE 0x8

/**
 * WebSocket opcode: ping.
 *
 * Valid range 0 .. 15. Source: standard: RFC 6455 section 5.2 and 11.8. Status: imported.
 */
#define SRV_WS_OP_PING 0x9

/**
 * WebSocket opcode: pong.
 *
 * Valid range 0 .. 15. Source: standard: RFC 6455 section 5.2 and 11.8. Status: imported.
 */
#define SRV_WS_OP_PONG 0xA

/**
 * GUID appended to the client's key before hashing it for Sec-WebSocket-Accept.
 *
 * Source: standard: RFC 6455 section 1.3. Status: imported.
 */
#define SRV_WS_GUID "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

/* ---- SHA-1 (WebSocket handshake) ------------------------------------------------------------- */

/*
 * Constants of the SHA-1 hash computed for the Sec-WebSocket-Accept header (FIPS 180-4 sections
 * 4.1.1, 4.2.1, 5.1.1, 5.3.1 and 6.1.2).
 */

/**
 * Bytes of a SHA-1 message digest (160 bits), bytes.
 *
 * Valid range 20 .. 20 bytes. Source: standard: FIPS 180-4 section 6.1. Status: imported.
 */
#define SRV_SHA1_DIGEST 20u

/**
 * 32-bit words of the SHA-1 hash value (H0 to H4), count.
 *
 * Valid range 5 .. 5 count. Source: standard: FIPS 180-4 section 6.1. Status: imported.
 */
#define SRV_SHA1_WORDS 5

/**
 * Initial hash value H0 to H4.
 *
 * Source: standard: FIPS 180-4 section 5.3.1. Status: imported.
 */
#define SRV_SHA1_H { 0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0 }

/**
 * Round constants, one per stage of SRV_SHA1_STAGE_ROUNDS rounds.
 *
 * Source: standard: FIPS 180-4 section 4.2.1. Status: imported.
 */
#define SRV_SHA1_K { 0x5A827999, 0x6ED9EBA1, 0x8F1BBCDC, 0xCA62C1D6 }

/**
 * Bytes of a message block (512 bits), bytes.
 *
 * Valid range 64 .. 64 bytes. Source: standard: FIPS 180-4 section 5.1.1. Status: imported.
 */
#define SRV_SHA1_BLOCK 64u

/**
 * 32-bit words of a message block, count.
 *
 * Valid range 16 .. 16 count. Source: standard: FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_BLOCK_WORDS 16

/**
 * Bytes of the message length (in bits) at the end of the padded message, bytes.
 *
 * Valid range 8 .. 8 bytes. Source: standard: FIPS 180-4 section 5.1.1. Status: imported.
 */
#define SRV_SHA1_LEN_BYTES 8u

/**
 * First padding byte: a 1 bit, then zeros.
 *
 * Valid range 0 .. 255. Source: standard: FIPS 180-4 section 5.1.1. Status: imported.
 */
#define SRV_SHA1_PAD 0x80u

/**
 * Bytes of a word (big-endian), bytes.
 *
 * Valid range 4 .. 4 bytes. Source: standard: FIPS 180-4 section 3.1. Status: imported.
 */
#define SRV_SHA1_WORD_BYTES 4u

/**
 * Bits of a word, bits.
 *
 * Valid range 32 .. 32 bits. Source: standard: FIPS 180-4 section 2.1. Status: imported.
 */
#define SRV_SHA1_WORD_BITS 32

/**
 * Rounds of the compression function, and words of the message schedule, count.
 *
 * Valid range 80 .. 80 count. Source: standard: FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_ROUNDS 80

/**
 * Rounds of each stage (same function and round constant), count.
 *
 * Valid range 20 .. 20 count. Source: standard: FIPS 180-4 section 4.1.1. Status: imported.
 */
#define SRV_SHA1_STAGE_ROUNDS 20

/**
 * First round of the first Parity stage (rounds 20 to 39).
 *
 * Valid range 20 .. 20. Source: standard: FIPS 180-4 section 4.1.1. Status: imported.
 */
#define SRV_SHA1_PARITY_FIRST (SRV_SHA1_STAGE_ROUNDS)

/**
 * First round of the Maj stage (rounds 40 to 59).
 *
 * Valid range 40 .. 40. Source: standard: FIPS 180-4 section 4.1.1. Status: imported.
 */
#define SRV_SHA1_MAJ_FIRST (2 * SRV_SHA1_STAGE_ROUNDS)

/**
 * First round after the Maj stage (the second Parity stage, rounds 60 to 79).
 *
 * Valid range 60 .. 60. Source: standard: FIPS 180-4 section 4.1.1. Status: imported.
 */
#define SRV_SHA1_MAJ_END (3 * SRV_SHA1_STAGE_ROUNDS)

/**
 * Message schedule: W(t) uses W(t - 3), words.
 *
 * W(t) = ROTL1(W(t-3) ^ W(t-8) ^ W(t-14) ^ W(t-16)). Valid range 3 .. 3 words. Source: standard:
 * FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_TAP_A 3

/**
 * Message schedule: W(t) uses W(t - 8), words.
 *
 * W(t) = ROTL1(W(t-3) ^ W(t-8) ^ W(t-14) ^ W(t-16)). Valid range 8 .. 8 words. Source: standard:
 * FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_TAP_B 8

/**
 * Message schedule: W(t) uses W(t - 14), words.
 *
 * W(t) = ROTL1(W(t-3) ^ W(t-8) ^ W(t-14) ^ W(t-16)). Valid range 14 .. 14 words. Source: standard:
 * FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_TAP_C 14

/**
 * Message schedule: W(t) uses W(t - 16), words.
 *
 * W(t) = ROTL1(W(t-3) ^ W(t-8) ^ W(t-14) ^ W(t-16)). Valid range 16 .. 16 words. Source: standard:
 * FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_TAP_D 16

/**
 * Left rotation of the working variable a in a round, bits.
 *
 * Valid range 5 .. 5 bits. Source: standard: FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_ROT_A 5

/**
 * Left rotation of the working variable b in a round, bits.
 *
 * Valid range 30 .. 30 bits. Source: standard: FIPS 180-4 section 6.1.2. Status: imported.
 */
#define SRV_SHA1_ROT_B 30

/* ---- Base64 (WebSocket handshake) ------------------------------------------------------------ */

/**
 * Bytes encoded by each group of characters, bytes.
 *
 * Valid range 3 .. 3 bytes. Source: standard: RFC 4648 section 4. Status: imported.
 */
#define SRV_B64_IN_BYTES 3u

/**
 * Characters of each group, count.
 *
 * Valid range 4 .. 4 count. Source: standard: RFC 4648 section 4. Status: imported.
 */
#define SRV_B64_OUT_CHARS 4u

/**
 * Bits encoded by each character, bits.
 *
 * Valid range 6 .. 6 bits. Source: standard: RFC 4648 section 4. Status: imported.
 */
#define SRV_B64_BITS 6

/**
 * Mask of the bits of one character (2^6 - 1).
 *
 * Valid range 63 .. 63. Source: standard: RFC 4648 section 4. Status: imported.
 */
#define SRV_B64_MASK 63u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((SERVER_MAX_CLIENTS) >= 1) && ((SERVER_MAX_CLIENTS) <= 60), prm_SERVER_MAX_CLIENTS);
AZOS_STATIC_ASSERT(((SRV_LISTEN_BACKLOG) >= 1) && ((SRV_LISTEN_BACKLOG) <= 128), prm_SRV_LISTEN_BACKLOG);
AZOS_STATIC_ASSERT(((SRV_DEFAULT_PORT) >= 1) && ((SRV_DEFAULT_PORT) <= 65535), prm_SRV_DEFAULT_PORT);
AZOS_STATIC_ASSERT(((SRV_PORT_SEARCH) >= 1) && ((SRV_PORT_SEARCH) <= 1000), prm_SRV_PORT_SEARCH);
AZOS_STATIC_ASSERT(((SRV_APP_REPLY_MAX) >= 128) && ((SRV_APP_REPLY_MAX) <= 8192), prm_SRV_APP_REPLY_MAX);
AZOS_STATIC_ASSERT(((SRV_IN_MAX) >= 4096u) && ((SRV_IN_MAX) <= 16777216u), prm_SRV_IN_MAX);
AZOS_STATIC_ASSERT(((SRV_MSG_MAX) >= 512u) && ((SRV_MSG_MAX) <= 16777216u), prm_SRV_MSG_MAX);
AZOS_STATIC_ASSERT(((SRV_OUT_INITIAL) >= 1024u) && ((SRV_OUT_INITIAL) <= 16777216u), prm_SRV_OUT_INITIAL);
AZOS_STATIC_ASSERT(((SRV_OUT_GROWTH) >= 2u) && ((SRV_OUT_GROWTH) <= 16u), prm_SRV_OUT_GROWTH);
AZOS_STATIC_ASSERT(((SRV_OUT_DROP) >= 65536u) && ((SRV_OUT_DROP) <= 1073741824u), prm_SRV_OUT_DROP);
AZOS_STATIC_ASSERT(((SRV_ROOT_TEXT) >= 16) && ((SRV_ROOT_TEXT) <= 4096), prm_SRV_ROOT_TEXT);
AZOS_STATIC_ASSERT(((SRV_URL_TEXT) >= 16) && ((SRV_URL_TEXT) <= 4096), prm_SRV_URL_TEXT);
AZOS_STATIC_ASSERT(((SRV_FILE_PATH) >= 32) && ((SRV_FILE_PATH) <= 8192), prm_SRV_FILE_PATH);
AZOS_STATIC_ASSERT(((SRV_HEADER_TEXT) >= 128) && ((SRV_HEADER_TEXT) <= 4096), prm_SRV_HEADER_TEXT);
AZOS_STATIC_ASSERT(((SRV_METHOD_TEXT) >= 4) && ((SRV_METHOD_TEXT) <= 64), prm_SRV_METHOD_TEXT);
AZOS_STATIC_ASSERT(((SRV_REQUEST_FIELDS) >= 2) && ((SRV_REQUEST_FIELDS) <= 2), prm_SRV_REQUEST_FIELDS);
AZOS_STATIC_ASSERT(((SRV_WS_KEY_TEXT) >= 32) && ((SRV_WS_KEY_TEXT) <= 1024), prm_SRV_WS_KEY_TEXT);
AZOS_STATIC_ASSERT(((SRV_UPGRADE_TEXT) >= 16) && ((SRV_UPGRADE_TEXT) <= 1024), prm_SRV_UPGRADE_TEXT);
AZOS_STATIC_ASSERT(((SRV_ACCEPT_INPUT) >= 64) && ((SRV_ACCEPT_INPUT) <= 1024), prm_SRV_ACCEPT_INPUT);
AZOS_STATIC_ASSERT(((SRV_ACCEPT_TEXT) >= 29) && ((SRV_ACCEPT_TEXT) <= 1024), prm_SRV_ACCEPT_TEXT);
AZOS_STATIC_ASSERT(((SRV_RESPONSE_TEXT) >= 128) && ((SRV_RESPONSE_TEXT) <= 1024), prm_SRV_RESPONSE_TEXT);
AZOS_STATIC_ASSERT(((SRV_MS_PER_S) >= 1000) && ((SRV_MS_PER_S) <= 1000), prm_SRV_MS_PER_S);
AZOS_STATIC_ASSERT(((SRV_US_PER_MS) >= 1000) && ((SRV_US_PER_MS) <= 1000), prm_SRV_US_PER_MS);
AZOS_STATIC_ASSERT(((SRV_WINSOCK_MAJOR) >= 2) && ((SRV_WINSOCK_MAJOR) <= 2), prm_SRV_WINSOCK_MAJOR);
AZOS_STATIC_ASSERT(((SRV_WINSOCK_MINOR) >= 0) && ((SRV_WINSOCK_MINOR) <= 2), prm_SRV_WINSOCK_MINOR);
AZOS_STATIC_ASSERT(((SRV_HTTP_OK) >= 100) && ((SRV_HTTP_OK) <= 599), prm_SRV_HTTP_OK);
AZOS_STATIC_ASSERT(((SRV_HTTP_BAD_REQUEST) >= 100) && ((SRV_HTTP_BAD_REQUEST) <= 599), prm_SRV_HTTP_BAD_REQUEST);
AZOS_STATIC_ASSERT(((SRV_HTTP_FORBIDDEN) >= 100) && ((SRV_HTTP_FORBIDDEN) <= 599), prm_SRV_HTTP_FORBIDDEN);
AZOS_STATIC_ASSERT(((SRV_HTTP_NOT_FOUND) >= 100) && ((SRV_HTTP_NOT_FOUND) <= 599), prm_SRV_HTTP_NOT_FOUND);
AZOS_STATIC_ASSERT(((SRV_HTTP_NOT_ALLOWED) >= 100) && ((SRV_HTTP_NOT_ALLOWED) <= 599), prm_SRV_HTTP_NOT_ALLOWED);
AZOS_STATIC_ASSERT(((SRV_HTTP_TOO_LARGE) >= 100) && ((SRV_HTTP_TOO_LARGE) <= 599), prm_SRV_HTTP_TOO_LARGE);
AZOS_STATIC_ASSERT(((SRV_HTTP_HEADER_TOO_LARGE) >= 100) && ((SRV_HTTP_HEADER_TOO_LARGE) <= 599), prm_SRV_HTTP_HEADER_TOO_LARGE);
AZOS_STATIC_ASSERT(((SRV_HTTP_UNAVAILABLE) >= 100) && ((SRV_HTTP_UNAVAILABLE) <= 599), prm_SRV_HTTP_UNAVAILABLE);
AZOS_STATIC_ASSERT(((SRV_WS_FIN) >= 0) && ((SRV_WS_FIN) <= 255), prm_SRV_WS_FIN);
AZOS_STATIC_ASSERT(((SRV_WS_OPCODE_MASK) >= 0) && ((SRV_WS_OPCODE_MASK) <= 255), prm_SRV_WS_OPCODE_MASK);
AZOS_STATIC_ASSERT(((SRV_WS_MASKED) >= 0) && ((SRV_WS_MASKED) <= 255), prm_SRV_WS_MASKED);
AZOS_STATIC_ASSERT((SRV_WS_LEN_MASK) <= 255u, prm_SRV_WS_LEN_MASK);
AZOS_STATIC_ASSERT(((SRV_WS_LEN16) >= 126u) && ((SRV_WS_LEN16) <= 126u), prm_SRV_WS_LEN16);
AZOS_STATIC_ASSERT(((SRV_WS_LEN64) >= 127u) && ((SRV_WS_LEN64) <= 127u), prm_SRV_WS_LEN64);
AZOS_STATIC_ASSERT(((SRV_WS_LEN16_LIMIT) >= 65536u) && ((SRV_WS_LEN16_LIMIT) <= 65536u), prm_SRV_WS_LEN16_LIMIT);
AZOS_STATIC_ASSERT(((SRV_WS_HEAD) >= 2u) && ((SRV_WS_HEAD) <= 2u), prm_SRV_WS_HEAD);
AZOS_STATIC_ASSERT(((SRV_WS_EXT16_BYTES) >= 2u) && ((SRV_WS_EXT16_BYTES) <= 2u), prm_SRV_WS_EXT16_BYTES);
AZOS_STATIC_ASSERT(((SRV_WS_EXT64_BYTES) >= 8u) && ((SRV_WS_EXT64_BYTES) <= 8u), prm_SRV_WS_EXT64_BYTES);
AZOS_STATIC_ASSERT(((SRV_WS_HEAD16) >= 4u) && ((SRV_WS_HEAD16) <= 4u), prm_SRV_WS_HEAD16);
AZOS_STATIC_ASSERT(((SRV_WS_HEAD64) >= 10u) && ((SRV_WS_HEAD64) <= 10u), prm_SRV_WS_HEAD64);
AZOS_STATIC_ASSERT(((SRV_WS_MASK_BYTES) >= 4u) && ((SRV_WS_MASK_BYTES) <= 4u), prm_SRV_WS_MASK_BYTES);
AZOS_STATIC_ASSERT(((SRV_WS_CLOSE_ECHO) >= 2u) && ((SRV_WS_CLOSE_ECHO) <= 2u), prm_SRV_WS_CLOSE_ECHO);
AZOS_STATIC_ASSERT(((SRV_WS_OP_CONT) >= 0) && ((SRV_WS_OP_CONT) <= 15), prm_SRV_WS_OP_CONT);
AZOS_STATIC_ASSERT(((SRV_WS_OP_TEXT) >= 0) && ((SRV_WS_OP_TEXT) <= 15), prm_SRV_WS_OP_TEXT);
AZOS_STATIC_ASSERT(((SRV_WS_OP_BINARY) >= 0) && ((SRV_WS_OP_BINARY) <= 15), prm_SRV_WS_OP_BINARY);
AZOS_STATIC_ASSERT(((SRV_WS_OP_CLOSE) >= 0) && ((SRV_WS_OP_CLOSE) <= 15), prm_SRV_WS_OP_CLOSE);
AZOS_STATIC_ASSERT(((SRV_WS_OP_PING) >= 0) && ((SRV_WS_OP_PING) <= 15), prm_SRV_WS_OP_PING);
AZOS_STATIC_ASSERT(((SRV_WS_OP_PONG) >= 0) && ((SRV_WS_OP_PONG) <= 15), prm_SRV_WS_OP_PONG);
AZOS_STATIC_ASSERT(((SRV_SHA1_DIGEST) >= 20u) && ((SRV_SHA1_DIGEST) <= 20u), prm_SRV_SHA1_DIGEST);
AZOS_STATIC_ASSERT(((SRV_SHA1_WORDS) >= 5) && ((SRV_SHA1_WORDS) <= 5), prm_SRV_SHA1_WORDS);
AZOS_STATIC_ASSERT(((SRV_SHA1_BLOCK) >= 64u) && ((SRV_SHA1_BLOCK) <= 64u), prm_SRV_SHA1_BLOCK);
AZOS_STATIC_ASSERT(((SRV_SHA1_BLOCK_WORDS) >= 16) && ((SRV_SHA1_BLOCK_WORDS) <= 16), prm_SRV_SHA1_BLOCK_WORDS);
AZOS_STATIC_ASSERT(((SRV_SHA1_LEN_BYTES) >= 8u) && ((SRV_SHA1_LEN_BYTES) <= 8u), prm_SRV_SHA1_LEN_BYTES);
AZOS_STATIC_ASSERT((SRV_SHA1_PAD) <= 255u, prm_SRV_SHA1_PAD);
AZOS_STATIC_ASSERT(((SRV_SHA1_WORD_BYTES) >= 4u) && ((SRV_SHA1_WORD_BYTES) <= 4u), prm_SRV_SHA1_WORD_BYTES);
AZOS_STATIC_ASSERT(((SRV_SHA1_WORD_BITS) >= 32) && ((SRV_SHA1_WORD_BITS) <= 32), prm_SRV_SHA1_WORD_BITS);
AZOS_STATIC_ASSERT(((SRV_SHA1_ROUNDS) >= 80) && ((SRV_SHA1_ROUNDS) <= 80), prm_SRV_SHA1_ROUNDS);
AZOS_STATIC_ASSERT(((SRV_SHA1_STAGE_ROUNDS) >= 20) && ((SRV_SHA1_STAGE_ROUNDS) <= 20), prm_SRV_SHA1_STAGE_ROUNDS);
AZOS_STATIC_ASSERT(((SRV_SHA1_PARITY_FIRST) >= 20) && ((SRV_SHA1_PARITY_FIRST) <= 20), prm_SRV_SHA1_PARITY_FIRST);
AZOS_STATIC_ASSERT(((SRV_SHA1_MAJ_FIRST) >= 40) && ((SRV_SHA1_MAJ_FIRST) <= 40), prm_SRV_SHA1_MAJ_FIRST);
AZOS_STATIC_ASSERT(((SRV_SHA1_MAJ_END) >= 60) && ((SRV_SHA1_MAJ_END) <= 60), prm_SRV_SHA1_MAJ_END);
AZOS_STATIC_ASSERT(((SRV_SHA1_TAP_A) >= 3) && ((SRV_SHA1_TAP_A) <= 3), prm_SRV_SHA1_TAP_A);
AZOS_STATIC_ASSERT(((SRV_SHA1_TAP_B) >= 8) && ((SRV_SHA1_TAP_B) <= 8), prm_SRV_SHA1_TAP_B);
AZOS_STATIC_ASSERT(((SRV_SHA1_TAP_C) >= 14) && ((SRV_SHA1_TAP_C) <= 14), prm_SRV_SHA1_TAP_C);
AZOS_STATIC_ASSERT(((SRV_SHA1_TAP_D) >= 16) && ((SRV_SHA1_TAP_D) <= 16), prm_SRV_SHA1_TAP_D);
AZOS_STATIC_ASSERT(((SRV_SHA1_ROT_A) >= 5) && ((SRV_SHA1_ROT_A) <= 5), prm_SRV_SHA1_ROT_A);
AZOS_STATIC_ASSERT(((SRV_SHA1_ROT_B) >= 30) && ((SRV_SHA1_ROT_B) <= 30), prm_SRV_SHA1_ROT_B);
AZOS_STATIC_ASSERT(((SRV_B64_IN_BYTES) >= 3u) && ((SRV_B64_IN_BYTES) <= 3u), prm_SRV_B64_IN_BYTES);
AZOS_STATIC_ASSERT(((SRV_B64_OUT_CHARS) >= 4u) && ((SRV_B64_OUT_CHARS) <= 4u), prm_SRV_B64_OUT_CHARS);
AZOS_STATIC_ASSERT(((SRV_B64_BITS) >= 6) && ((SRV_B64_BITS) <= 6), prm_SRV_B64_BITS);
AZOS_STATIC_ASSERT(((SRV_B64_MASK) >= 63u) && ((SRV_B64_MASK) <= 63u), prm_SRV_B64_MASK);

#endif /* SIM_SERVER_PARAMS_H */
