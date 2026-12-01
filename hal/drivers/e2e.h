/**
 * @file e2e.h
 * @brief End-to-end protection of CAN messages, modelled on AUTOSAR E2E profile 1.
 *
 * Layout of a protected payload (2..8 bytes):
 *
 * | Byte | Bits | Content |
 * |------|------|---------|
 * | 0    | 7-0  | CRC-8/SAE-J1850 over the 16-bit data ID (low byte first) and bytes 1..n-1 |
 * | 1    | 3-0  | Alive counter 0..14 (15 is never sent) |
 * | 1    | 7-4  | Message-specific flags |
 * | 2..  |      | Data |
 *
 * The data ID is not sent: it is known to sender and receiver, so a frame that arrives under
 * the wrong identifier, on the wrong bus or from the wrong lane fails the CRC (masquerade).
 * Differences from AUTOSAR profile 1: the CRC uses the catalogued CRC-8/SAE-J1850 parameters
 * (initial value and final XOR 0xFF) over the data ID and the payload in one pass, and the
 * counter is in the low nibble of byte 1. Constants: bus_params.h (BP_E2E_*).
 * Requirements: HLR-HAL-023.
 */
#ifndef HAL_E2E_H
#define HAL_E2E_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Result of checking a received message (after AUTOSAR E2E_P01CheckStatusType). */
typedef enum {
    E2E_OK = 0,        /**< Intact and the next counter value. */
    E2E_OK_SOME_LOST,  /**< Intact; some messages were lost, within the allowed counter jump. */
    E2E_INITIAL,       /**< Intact; first message after start. */
    E2E_REPEATED,      /**< Intact but the counter did not change (stuck or repeated sender). */
    E2E_WRONG_SEQ,     /**< Intact but the counter jumped by more than allowed. */
    E2E_WRONG_CRC      /**< CRC wrong: corrupt, or a different data ID. */
} e2e_status_t;

/** Sender state. */
typedef struct {
    uint8_t counter; /**< Counter of the next message. */
} e2e_tx_t;

/** Receiver state. */
typedef struct {
    uint8_t last;      /**< Counter of the last intact message. */
    uint8_t synced;    /**< 1 once an intact message was received. */
} e2e_rx_t;

uint8_t e2e_crc(uint16_t data_id, const uint8_t *p, uint8_t len);
void e2e_protect(e2e_tx_t *s, uint16_t data_id, uint8_t *p, uint8_t len);
e2e_status_t e2e_check(e2e_rx_t *s, uint16_t data_id, const uint8_t *p, uint8_t len, uint8_t max_delta);
bool e2e_accept(e2e_status_t st);

#ifdef __cplusplus
}
#endif

#endif /* HAL_E2E_H */
