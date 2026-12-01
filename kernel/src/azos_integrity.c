/**
 * @file azos_integrity.c
 * @brief AZOS integrity services: CRC-32, CRC-16, March C- RAM test, configuration CRC and
 *        check, and identification.
 */
#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_INTEGRITY

/** CRC-32 of each byte value (reflected polynomial AZOS_CRC32_POLY), for azos_crc32. */
static const azos_u32 k_crc32[256] = {
    0x00000000u, 0x77073096u, 0xEE0E612Cu, 0x990951BAu, 0x076DC419u, 0x706AF48Fu,
    0xE963A535u, 0x9E6495A3u, 0x0EDB8832u, 0x79DCB8A4u, 0xE0D5E91Eu, 0x97D2D988u,
    0x09B64C2Bu, 0x7EB17CBDu, 0xE7B82D07u, 0x90BF1D91u, 0x1DB71064u, 0x6AB020F2u,
    0xF3B97148u, 0x84BE41DEu, 0x1ADAD47Du, 0x6DDDE4EBu, 0xF4D4B551u, 0x83D385C7u,
    0x136C9856u, 0x646BA8C0u, 0xFD62F97Au, 0x8A65C9ECu, 0x14015C4Fu, 0x63066CD9u,
    0xFA0F3D63u, 0x8D080DF5u, 0x3B6E20C8u, 0x4C69105Eu, 0xD56041E4u, 0xA2677172u,
    0x3C03E4D1u, 0x4B04D447u, 0xD20D85FDu, 0xA50AB56Bu, 0x35B5A8FAu, 0x42B2986Cu,
    0xDBBBC9D6u, 0xACBCF940u, 0x32D86CE3u, 0x45DF5C75u, 0xDCD60DCFu, 0xABD13D59u,
    0x26D930ACu, 0x51DE003Au, 0xC8D75180u, 0xBFD06116u, 0x21B4F4B5u, 0x56B3C423u,
    0xCFBA9599u, 0xB8BDA50Fu, 0x2802B89Eu, 0x5F058808u, 0xC60CD9B2u, 0xB10BE924u,
    0x2F6F7C87u, 0x58684C11u, 0xC1611DABu, 0xB6662D3Du, 0x76DC4190u, 0x01DB7106u,
    0x98D220BCu, 0xEFD5102Au, 0x71B18589u, 0x06B6B51Fu, 0x9FBFE4A5u, 0xE8B8D433u,
    0x7807C9A2u, 0x0F00F934u, 0x9609A88Eu, 0xE10E9818u, 0x7F6A0DBBu, 0x086D3D2Du,
    0x91646C97u, 0xE6635C01u, 0x6B6B51F4u, 0x1C6C6162u, 0x856530D8u, 0xF262004Eu,
    0x6C0695EDu, 0x1B01A57Bu, 0x8208F4C1u, 0xF50FC457u, 0x65B0D9C6u, 0x12B7E950u,
    0x8BBEB8EAu, 0xFCB9887Cu, 0x62DD1DDFu, 0x15DA2D49u, 0x8CD37CF3u, 0xFBD44C65u,
    0x4DB26158u, 0x3AB551CEu, 0xA3BC0074u, 0xD4BB30E2u, 0x4ADFA541u, 0x3DD895D7u,
    0xA4D1C46Du, 0xD3D6F4FBu, 0x4369E96Au, 0x346ED9FCu, 0xAD678846u, 0xDA60B8D0u,
    0x44042D73u, 0x33031DE5u, 0xAA0A4C5Fu, 0xDD0D7CC9u, 0x5005713Cu, 0x270241AAu,
    0xBE0B1010u, 0xC90C2086u, 0x5768B525u, 0x206F85B3u, 0xB966D409u, 0xCE61E49Fu,
    0x5EDEF90Eu, 0x29D9C998u, 0xB0D09822u, 0xC7D7A8B4u, 0x59B33D17u, 0x2EB40D81u,
    0xB7BD5C3Bu, 0xC0BA6CADu, 0xEDB88320u, 0x9ABFB3B6u, 0x03B6E20Cu, 0x74B1D29Au,
    0xEAD54739u, 0x9DD277AFu, 0x04DB2615u, 0x73DC1683u, 0xE3630B12u, 0x94643B84u,
    0x0D6D6A3Eu, 0x7A6A5AA8u, 0xE40ECF0Bu, 0x9309FF9Du, 0x0A00AE27u, 0x7D079EB1u,
    0xF00F9344u, 0x8708A3D2u, 0x1E01F268u, 0x6906C2FEu, 0xF762575Du, 0x806567CBu,
    0x196C3671u, 0x6E6B06E7u, 0xFED41B76u, 0x89D32BE0u, 0x10DA7A5Au, 0x67DD4ACCu,
    0xF9B9DF6Fu, 0x8EBEEFF9u, 0x17B7BE43u, 0x60B08ED5u, 0xD6D6A3E8u, 0xA1D1937Eu,
    0x38D8C2C4u, 0x4FDFF252u, 0xD1BB67F1u, 0xA6BC5767u, 0x3FB506DDu, 0x48B2364Bu,
    0xD80D2BDAu, 0xAF0A1B4Cu, 0x36034AF6u, 0x41047A60u, 0xDF60EFC3u, 0xA867DF55u,
    0x316E8EEFu, 0x4669BE79u, 0xCB61B38Cu, 0xBC66831Au, 0x256FD2A0u, 0x5268E236u,
    0xCC0C7795u, 0xBB0B4703u, 0x220216B9u, 0x5505262Fu, 0xC5BA3BBEu, 0xB2BD0B28u,
    0x2BB45A92u, 0x5CB36A04u, 0xC2D7FFA7u, 0xB5D0CF31u, 0x2CD99E8Bu, 0x5BDEAE1Du,
    0x9B64C2B0u, 0xEC63F226u, 0x756AA39Cu, 0x026D930Au, 0x9C0906A9u, 0xEB0E363Fu,
    0x72076785u, 0x05005713u, 0x95BF4A82u, 0xE2B87A14u, 0x7BB12BAEu, 0x0CB61B38u,
    0x92D28E9Bu, 0xE5D5BE0Du, 0x7CDCEFB7u, 0x0BDBDF21u, 0x86D3D2D4u, 0xF1D4E242u,
    0x68DDB3F8u, 0x1FDA836Eu, 0x81BE16CDu, 0xF6B9265Bu, 0x6FB077E1u, 0x18B74777u,
    0x88085AE6u, 0xFF0F6A70u, 0x66063BCAu, 0x11010B5Cu, 0x8F659EFFu, 0xF862AE69u,
    0x616BFFD3u, 0x166CCF45u, 0xA00AE278u, 0xD70DD2EEu, 0x4E048354u, 0x3903B3C2u,
    0xA7672661u, 0xD06016F7u, 0x4969474Du, 0x3E6E77DBu, 0xAED16A4Au, 0xD9D65ADCu,
    0x40DF0B66u, 0x37D83BF0u, 0xA9BCAE53u, 0xDEBB9EC5u, 0x47B2CF7Fu, 0x30B5FFE9u,
    0xBDBDF21Cu, 0xCABAC28Au, 0x53B39330u, 0x24B4A3A6u, 0xBAD03605u, 0xCDD70693u,
    0x54DE5729u, 0x23D967BFu, 0xB3667A2Eu, 0xC4614AB8u, 0x5D681B02u, 0x2A6F2B94u,
    0xB40BBE37u, 0xC30C8EA1u, 0x5A05DF1Bu, 0x2D02EF8Du
};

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
            c = (c >> 8u) ^ k_crc32[(c ^ (azos_u32)p[i]) & 0xFFu];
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
            c = (azos_u16)(c ^ (azos_u16)((azos_u16)p[i] << 8u));
            for (b = 0u; b < 8u; b++) {
                azos_u16 mask = (azos_u16)(0u - (azos_u32)((c >> 15u) & 1u));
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
        fail = -2;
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
    case 0u:
        *data = cfg;
        *len = sizeof(*cfg);
        break;
    case 1u:
        *data = cfg->partitions;
        *len = sizeof(azos_partition_cfg_t) * np;
        break;
    case 2u:
        *data = cfg->processes;
        *len = sizeof(azos_process_cfg_t) * cfg->n_processes;
        break;
    case 3u:
        *data = cfg->slack;
        *len = sizeof(azos_slack_cfg_t) * cfg->n_slack;
        break;
    case 4u:
        *data = cfg->ports;
        *len = sizeof(azos_port_cfg_t) * cfg->n_ports;
        break;
    case 5u:
        *data = cfg->module_hm;
        *len = sizeof(azos_hm_rule_t) * (azos_size)AZOS_ERR_COUNT;
        break;
    case 6u:
        *data = cfg->schedules;
        *len = sizeof(azos_schedule_cfg_t) * ns;
        break;
    case 7u:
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
 *      uninitialised instance, and otherwise give AZOS_VERSION, the configuration part number
 *      ("" when none is given), the configuration CRC recorded at initialisation and the code
 *      image CRC taken at initialisation (0 when the port gives no code image).
 * @trace HLR-AZOS-050
 */
azos_status_t azos_ident(const azos_t *os, azos_ident_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL)) {
        st = AZOS_E_PARAM;
    } else {
        out->kernel_version = AZOS_VERSION;
        out->config_ident = (os->cfg->ident != NULL) ? os->cfg->ident : "";
        out->config_crc = os->config_crc;
        out->image_crc = (os->cbit.code_bytes > 0u) ? os->cbit.code_ref : 0u;
    }
    return st;
}
