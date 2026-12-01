/**
 * @file azos_integrity.c
 * @brief AZOS integrity services: CRC-32, CRC-16, March C- RAM test, configuration CRC and
 *        check, and identification.
 */
#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_INTEGRITY

/**
 * @brief Update a CRC-32 with a block of bytes.
 *
 * @llr LLR-AZOS-INT-001 azos_crc32 shall compute the CRC-32 of IEEE 802.3 (reflected
 *      polynomial 0xEDB88320, initial value and final XOR 0xFFFFFFFF) continuing from the
 *      running value given, so that azos_crc32(0, "123456789", 9) equals 0xCBF43926 and two
 *      chained calls equal one call over the concatenated bytes. It shall process one byte
 *      per step with a constant table of the CRC of each byte value.
 * @llr LLR-AZOS-INT-002 azos_crc32 shall return the input value unchanged for a NULL pointer
 *      or zero length.
 * @trace HLR-AZOS-016
 */
azos_u32 azos_crc32(azos_u32 crc, const void *data, azos_size len)
{
    azos_u32 c = crc;
    if ((data != NULL) && (len > 0u)) {
        const azos_u8 *p = (const azos_u8 *)data;
        azos_size i;
        c = ~c;
        for (i = 0u; i < len; i++) {
            c = (c >> AZOS_U8_BITS) ^ azos_crc32_table[(c ^ (azos_u32)p[i]) & AZOS_U8_MAX];
        }
        c = ~c;
    }
    return c;
}

/**
 * @brief Update a CRC-16 with a block of bytes.
 *
 * @llr LLR-AZOS-INT-424 azos_crc16 shall compute the CRC-16/CCITT-FALSE (polynomial 0x1021, most
 *      significant bit first, no final XOR) continuing from the running value given, so that
 *      azos_crc16(AZOS_CRC16_INIT, "123456789", 9) equals 0x29B1; it shall return the running
 *      value unchanged for a NULL pointer or zero length.
 * @trace HLR-AZOS-055
 */
azos_u16 azos_crc16(azos_u16 crc, const void *data, azos_size len)
{
    azos_u16 c = crc;
    if ((data != NULL) && (len > 0u)) {
        const azos_u8 *p = (const azos_u8 *)data;
        azos_size i;
        for (i = 0u; i < len; i++) {
            azos_u8 b;
            c = (azos_u16)(c ^ (azos_u16)((azos_u16)p[i] << AZOS_U8_BITS));
            for (b = 0u; b < AZOS_U8_BITS; b++) {
                azos_u16 mask = (azos_u16)(0u - (azos_u32)((c >> (AZOS_U16_BITS - 1u)) & 1u));
                c = (azos_u16)((azos_u16)(c << 1u) ^ (azos_u16)(AZOS_CRC16_POLY & mask));
            }
        }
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
static azos_bool march_read(const azos_mem_access_t *mem, azos_u32 i, azos_u32 expect)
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
azos_s32 azos_ram_test(const azos_mem_access_t *mem, azos_u32 words)
{
    azos_s32 fail = -1;
    azos_u32 i;

    if ((mem == NULL) || (mem->read == NULL) || (mem->write == NULL) || (words == 0u)) {
        fail = AZOS_RAM_TEST_INVALID;
    } else {
        for (i = 0u; i < words; i++) {
            mem->write(mem->ctx, i, AZOS_MARCH_ZERO);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, AZOS_MARCH_ZERO)) {
                fail = (azos_s32)i;
            }
            mem->write(mem->ctx, i, AZOS_MARCH_ONE);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, AZOS_MARCH_ONE)) {
                fail = (azos_s32)i;
            }
            mem->write(mem->ctx, i, AZOS_MARCH_ZERO);
        }
        for (i = words; (i > 0u) && (fail < 0); i--) {
            if (!march_read(mem, i - 1u, AZOS_MARCH_ZERO)) {
                fail = (azos_s32)(i - 1u);
            }
            mem->write(mem->ctx, i - 1u, AZOS_MARCH_ONE);
        }
        for (i = words; (i > 0u) && (fail < 0); i--) {
            if (!march_read(mem, i - 1u, AZOS_MARCH_ONE)) {
                fail = (azos_s32)(i - 1u);
            }
            mem->write(mem->ctx, i - 1u, AZOS_MARCH_ZERO);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, AZOS_MARCH_ZERO)) {
                fail = (azos_s32)i;
            }
        }
    }
    return fail;
}

/** Numbers of the configuration tables covered before the per-partition and per-schedule ones. */
enum {
    CFG_TABLE_CONFIG = 0, /**< The configuration record. */
    CFG_TABLE_PARTITIONS, /**< Partition table. */
    CFG_TABLE_PROCESSES,  /**< Process table. */
    CFG_TABLE_SLACK,      /**< Slack process table. */
    CFG_TABLE_PORTS,      /**< Port table. */
    CFG_TABLE_MODULE_HM,  /**< Module health-monitor rules. */
    CFG_TABLE_SCHEDULES,  /**< Module schedules. */
    CFG_TABLE_REGIONS,    /**< Memory regions. */
    CFG_TABLE_FIXED_      /**< Number of these tables. */
};

AZOS_STATIC_ASSERT((azos_u32)CFG_TABLE_FIXED_ == AZOS_CFG_FIXED_TABLES, cfg_fixed_tables);

/**
 * @brief One table of the configuration, in the order the configuration CRC covers them.
 *
 * @llr LLR-AZOS-INT-007 The configuration CRC shall cover, in this order, the configuration
 *      record; the partition, process, slack, port, module health-monitor, schedule and region
 *      tables; the health-monitor table of each partition that has one; and the window table
 *      of each schedule that has one.
 * @trace HLR-AZOS-016, HLR-AZOS-043
 *
 * @param[in]  cfg  Validated configuration.
 * @param[in]  k    Table number from 0.
 * @param[out] data First byte of the table (NULL when empty).
 * @param[out] len  Bytes in the table.
 * @return False when k is past the last table.
 */
azos_bool azos_config_table(const azos_config_t *cfg, azos_u32 k, const void **data, azos_size *len)
{
    azos_bool exists = AZOS_TRUE;
    azos_u32 np = cfg->n_partitions;
    azos_u32 ns = cfg->n_schedules;
    *data = NULL;
    *len = 0u;
    switch (k) {
    case CFG_TABLE_CONFIG:
        *data = cfg;
        *len = sizeof(*cfg);
        break;
    case CFG_TABLE_PARTITIONS:
        *data = cfg->partitions;
        *len = sizeof(azos_partition_cfg_t) * np;
        break;
    case CFG_TABLE_PROCESSES:
        *data = cfg->processes;
        *len = sizeof(azos_process_cfg_t) * cfg->n_processes;
        break;
    case CFG_TABLE_SLACK:
        *data = cfg->slack;
        *len = sizeof(azos_slack_cfg_t) * cfg->n_slack;
        break;
    case CFG_TABLE_PORTS:
        *data = cfg->ports;
        *len = sizeof(azos_port_cfg_t) * cfg->n_ports;
        break;
    case CFG_TABLE_MODULE_HM:
        *data = cfg->module_hm;
        *len = sizeof(azos_hm_rule_t) * (azos_size)AZOS_ERR_COUNT;
        break;
    case CFG_TABLE_SCHEDULES:
        *data = cfg->schedules;
        *len = sizeof(azos_schedule_cfg_t) * ns;
        break;
    case CFG_TABLE_REGIONS:
        *data = cfg->regions;
        *len = sizeof(azos_region_cfg_t) * cfg->n_regions;
        break;
    default:
        if (k < (AZOS_CFG_FIXED_TABLES + np)) {
            const azos_hm_rule_t *hm = cfg->partitions[k - AZOS_CFG_FIXED_TABLES].hm;
            if (hm != NULL) {
                *data = hm;
                *len = sizeof(azos_hm_rule_t) * (azos_size)AZOS_ERR_COUNT;
            }
        } else if (k < (AZOS_CFG_FIXED_TABLES + np + ns)) {
            const azos_u16 *w = cfg->schedules[k - AZOS_CFG_FIXED_TABLES - np].windows;
            if (w != NULL) {
                *data = w;
                *len = sizeof(azos_u16) * np;
            }
        } else {
            exists = AZOS_FALSE;
        }
        break;
    }
    if (*data == NULL) {
        *len = 0u;
    }
    return exists;
}

/**
 * @brief CRC-32 of the configuration tables.
 *
 * @llr LLR-AZOS-INT-415 The configuration CRC shall be the CRC-32 of the tables of
 *      LLR-AZOS-INT-007 taken one after the other.
 * @trace HLR-AZOS-016
 */
azos_u32 azos_config_crc(const azos_config_t *cfg)
{
    azos_u32 c = 0u;
    azos_u32 k = 0u;
    const void *data = NULL;
    azos_size len = 0u;
    while (azos_config_table(cfg, k, &data, &len)) {
        c = azos_crc32(c, data, len);
        k++;
    }
    return c;
}

/**
 * @brief Check that the configuration tables are unchanged since initialisation.
 *
 * @llr LLR-AZOS-INT-008 azos_config_check shall return false for a NULL or uninitialised
 *      instance.
 * @llr LLR-AZOS-INT-009 azos_config_check shall recompute the configuration CRC; on a mismatch
 *      it shall report AZOS_ERR_CONFIG_CRC at module level (fault AZOS_FLT_CONFIG_CHECK, detail:
 *      the new CRC) and return false, and otherwise return true.
 * @trace HLR-AZOS-016, HLR-AZOS-059
 */
azos_bool azos_config_check(azos_t *os)
{
    azos_bool ok = AZOS_FALSE;
    if ((os != NULL) && (os->cfg != NULL)) {
        azos_u32 c = azos_config_crc(os->cfg);
        ok = (c == os->config_crc);
        if (!ok) {
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CONFIG_CHECK, AZOS_ERR_CONFIG_CRC,
                          AZOS_NO_PARTITION, AZOS_NO_PROCESS, c);
        }
    }
    return ok;
}

/**
 * @brief Identification of the running software and configuration.
 *
 * @llr LLR-AZOS-INT-423 azos_ident shall return AZOS_E_PARAM for a NULL argument or an
 *      uninitialised instance, recording fault AZOS_FLT_IDENT_PARAM (LLR-AZOS-FLT-040), and
 *      otherwise give AZOS_VERSION, the configuration part number
 *      ("" when none is given), the configuration CRC recorded at initialisation and the code
 *      image CRC taken at initialisation (0 when the port gives no code image).
 * @trace HLR-AZOS-050
 */
azos_status_t azos_ident(const azos_t *os, azos_ident_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_IDENT_PARAM, 0);
        st = AZOS_E_PARAM;
    } else {
        out->kernel_version = AZOS_VERSION;
        out->config_ident = (os->cfg->ident != NULL) ? os->cfg->ident : "";
        out->config_crc = os->config_crc;
        out->image_crc = (os->cbit.code_bytes > 0u) ? os->cbit.code_ref : 0u;
    }
    return st;
}
