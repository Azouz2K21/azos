/**
 * @file azos_integrity.c
 * @brief AZOS integrity services: CRC-32, March C- RAM test and configuration check.
 */
#include "azos/azos.h"
#include "azos_internal.h"

/** Reflected CRC-32 polynomial (IEEE 802.3). */
#define CRC32_POLY 0xEDB88320u

/** Word patterns of the March C- test. */
#define MARCH_ZERO 0x00000000u
#define MARCH_ONE 0xFFFFFFFFu

/**
 * @brief Update a CRC-32 with a block of bytes.
 *
 * @llr LLR-AZOS-INT-001 azos_crc32 shall compute the CRC-32 of IEEE 802.3 (reflected
 *      polynomial 0xEDB88320, initial value and final XOR 0xFFFFFFFF) continuing from the
 *      running value given, so that azos_crc32(0, "123456789", 9) equals 0xCBF43926 and two
 *      chained calls equal one call over the concatenated bytes.
 * @llr LLR-AZOS-INT-002 azos_crc32 shall return the input value unchanged for a NULL pointer
 *      or zero length.
 * @trace HLR-AZOS-016
 */
uint32_t azos_crc32(uint32_t crc, const void *data, size_t len)
{
    uint32_t c = crc;
    if ((data != NULL) && (len > 0u)) {
        const uint8_t *p = (const uint8_t *)data;
        size_t i;
        c = ~c;
        for (i = 0u; i < len; i++) {
            uint8_t b;
            c ^= (uint32_t)p[i];
            for (b = 0u; b < 8u; b++) {
                uint32_t mask = (uint32_t)(0u - (c & 1u));
                c = (c >> 1u) ^ (CRC32_POLY & mask);
            }
        }
        c = ~c;
    }
    return c;
}

/**
 * @brief Read one word through the accessor and compare it.
 *
 * @llr LLR-AZOS-INT-003 A March read element shall pass only when the word read equals the
 *      expected pattern.
 * @trace HLR-AZOS-016
 */
static bool march_read(const azos_mem_access_t *mem, uint32_t i, uint32_t expect)
{
    return mem->read(mem->ctx, i) == expect;
}

/**
 * @brief Run the March C- test on a memory region.
 *
 * @llr LLR-AZOS-INT-004 azos_ram_test shall return -2 for a NULL accessor, missing read or
 *      write function, or zero words.
 * @llr LLR-AZOS-INT-005 azos_ram_test shall apply the March C- sequence: write 0 to all words;
 *      ascending read 0 and write 1; ascending read 1 and write 0; descending read 0 and write
 *      1; descending read 1 and write 0; read 0 from all words.
 * @llr LLR-AZOS-INT-006 azos_ram_test shall return the index of the first word whose read
 *      differs from the expected pattern, or -1 when every read matches.
 * @trace HLR-AZOS-016
 */
int32_t azos_ram_test(const azos_mem_access_t *mem, uint32_t words)
{
    int32_t fail = -1;
    uint32_t i;

    if ((mem == NULL) || (mem->read == NULL) || (mem->write == NULL) || (words == 0u)) {
        fail = -2;
    } else {
        for (i = 0u; i < words; i++) {
            mem->write(mem->ctx, i, MARCH_ZERO);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, MARCH_ZERO)) {
                fail = (int32_t)i;
            }
            mem->write(mem->ctx, i, MARCH_ONE);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, MARCH_ONE)) {
                fail = (int32_t)i;
            }
            mem->write(mem->ctx, i, MARCH_ZERO);
        }
        for (i = words; (i > 0u) && (fail < 0); i--) {
            if (!march_read(mem, i - 1u, MARCH_ZERO)) {
                fail = (int32_t)(i - 1u);
            }
            mem->write(mem->ctx, i - 1u, MARCH_ONE);
        }
        for (i = words; (i > 0u) && (fail < 0); i--) {
            if (!march_read(mem, i - 1u, MARCH_ONE)) {
                fail = (int32_t)(i - 1u);
            }
            mem->write(mem->ctx, i - 1u, MARCH_ZERO);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, MARCH_ZERO)) {
                fail = (int32_t)i;
            }
        }
    }
    return fail;
}

/**
 * @brief CRC-32 of the configuration tables.
 *
 * @llr LLR-AZOS-INT-007 The configuration CRC shall cover the configuration record and the
 *      partition, process, slack, port and module health-monitor tables.
 * @trace HLR-AZOS-016
 */
uint32_t azos_config_crc(const azos_config_t *cfg)
{
    uint32_t c = azos_crc32(0u, cfg, sizeof(*cfg));
    c = azos_crc32(c, cfg->partitions, sizeof(azos_partition_cfg_t) * cfg->n_partitions);
    c = azos_crc32(c, cfg->processes, sizeof(azos_process_cfg_t) * cfg->n_processes);
    c = azos_crc32(c, cfg->slack, sizeof(azos_slack_cfg_t) * cfg->n_slack);
    c = azos_crc32(c, cfg->ports, sizeof(azos_port_cfg_t) * cfg->n_ports);
    c = azos_crc32(c, cfg->module_hm, sizeof(azos_hm_rule_t) * (size_t)AZOS_ERR_COUNT);
    return c;
}

/**
 * @brief Check that the configuration tables are unchanged since initialisation.
 *
 * @llr LLR-AZOS-INT-008 azos_config_check shall return false for a NULL or uninitialised
 *      instance.
 * @llr LLR-AZOS-INT-009 azos_config_check shall recompute the configuration CRC; on a mismatch
 *      it shall report AZOS_ERR_CONFIG_CRC at module level (detail: the new CRC) and return
 *      false, and otherwise return true.
 * @trace HLR-AZOS-016
 */
bool azos_config_check(azos_t *os)
{
    bool ok = false;
    if ((os != NULL) && (os->cfg != NULL)) {
        uint32_t c = azos_config_crc(os->cfg);
        ok = (c == os->config_crc);
        if (!ok) {
            azos_hm_raise(os, AZOS_ERR_CONFIG_CRC, AZOS_NO_PARTITION, AZOS_NO_PROCESS, c);
        }
    }
    return ok;
}
