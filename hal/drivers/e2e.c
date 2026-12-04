/**
 * @file e2e.c
 * @brief End-to-end protection of CAN messages. See e2e.h.
 */
#include <stddef.h>

#include "bus_params.h"
#include "crc.h"
#include "e2e.h"

/**
 * @brief CRC of a protected payload.
 *
 * @llr LLR-HAL-E2E-001 e2e_crc shall return the CRC-8/SAE-J1850 of the data ID low byte, the data
 *      ID high byte and payload bytes 1 to len - 1 (byte 0 holds the CRC), or 0 when len is below
 *      2 or the pointer is NULL.
 * @trace HLR-HAL-023
 */
azos_u8 e2e_crc(azos_u16 data_id, const azos_u8 *p, azos_u8 len)
{
    azos_u8 crc = 0u;
    if ((p != NULL) && (len >= BP_E2E_MIN_LEN)) {
        azos_u8 id[BP_E2E_ID_BYTES];
        azos_u8 reg;
        id[0] = (azos_u8)(data_id & BP_BYTE_MASK);
        id[1] = (azos_u8)(data_id >> BP_BITS_PER_BYTE);
        reg = hal_crc8_j1850_update(BP_CRC8_INIT, id, BP_E2E_ID_BYTES);
        reg = hal_crc8_j1850_update(reg, &p[BP_E2E_CTR_BYTE], (azos_u32)len - 1u);
        crc = (azos_u8)(reg ^ BP_CRC8_XOROUT);
    }
    return crc;
}

/**
 * @brief Protect a payload before it is sent.
 *
 * @llr LLR-HAL-E2E-002 e2e_protect shall write the sender's counter into the low nibble of byte
 *      1 (keeping the high nibble), then the CRC of LLR-HAL-E2E-001 into byte 0, and advance the
 *      counter by one, from 14 back to 0; it shall do nothing when len is below 2 or a pointer is
 *      NULL.
 * @trace HLR-HAL-023
 */
void e2e_protect(e2e_tx_t *s, azos_u16 data_id, azos_u8 *p, azos_u8 len)
{
    if ((s != NULL) && (p != NULL) && (len >= BP_E2E_MIN_LEN)) {
        if (s->counter > BP_E2E_COUNTER_MAX) {
            s->counter = 0u;
        }
        p[BP_E2E_CTR_BYTE] = (azos_u8)((p[BP_E2E_CTR_BYTE] & BP_E2E_FLAGS_MASK) | s->counter);
        p[BP_E2E_CRC_BYTE] = e2e_crc(data_id, p, len);
        s->counter = (s->counter >= BP_E2E_COUNTER_MAX) ? 0u : (azos_u8)(s->counter + 1u);
    }
}

/**
 * @brief Check a received payload.
 *
 * @llr LLR-HAL-E2E-003 e2e_check shall return E2E_WRONG_CRC when the CRC differs from that of
 *      LLR-HAL-E2E-001 or the counter is above 14 (state unchanged); otherwise, with d the
 *      counter minus the last counter modulo 15: E2E_INITIAL for the first intact message, then
 *      E2E_REPEATED for d = 0, E2E_OK for d = 1, E2E_OK_SOME_LOST for 1 < d <= max_delta and
 *      E2E_WRONG_SEQ for a larger d; every intact message shall become the last counter.
 * @trace HLR-HAL-023
 */
e2e_status_t e2e_check(e2e_rx_t *s, azos_u16 data_id, const azos_u8 *p, azos_u8 len, azos_u8 max_delta)
{
    e2e_status_t st = E2E_WRONG_CRC;
    if ((s != NULL) && (p != NULL) && (len >= BP_E2E_MIN_LEN)) {
        azos_u8 ctr = (azos_u8)(p[BP_E2E_CTR_BYTE] & BP_NIBBLE_MASK);
        if ((ctr <= BP_E2E_COUNTER_MAX) && (p[BP_E2E_CRC_BYTE] == e2e_crc(data_id, p, len))) {
            if (s->synced == 0u) {
                st = E2E_INITIAL;
            } else {
                azos_u8 d = (azos_u8)((azos_u8)(ctr + BP_E2E_COUNTER_MOD - s->last) % BP_E2E_COUNTER_MOD);
                if (d == 0u) {
                    st = E2E_REPEATED;
                } else if (d == 1u) {
                    st = E2E_OK;
                } else if (d <= max_delta) {
                    st = E2E_OK_SOME_LOST;
                } else {
                    st = E2E_WRONG_SEQ;
                }
            }
            s->last = ctr;
            s->synced = 1u;
        }
    }
    return st;
}

/**
 * @brief Whether a check result lets the data be used.
 *
 * @llr LLR-HAL-E2E-004 e2e_accept shall return true for E2E_OK, E2E_OK_SOME_LOST and E2E_INITIAL
 *      only.
 * @trace HLR-HAL-023
 */
azos_bool e2e_accept(e2e_status_t st)
{
    return (st == E2E_OK) || (st == E2E_OK_SOME_LOST) || (st == E2E_INITIAL);
}
