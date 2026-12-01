/**
 * @file azos_integrity.c
 * @brief AZOS integrity services: CRC-32, March C- RAM test, configuration check, and the
 *        background checks of the configuration tables, code image and RAM run in slack time.
 */
#include <string.h>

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
azos_u32 azos_crc32(azos_u32 crc, const void *data, azos_size len)
{
    azos_u32 c = crc;
    if ((data != NULL) && (len > 0u)) {
        const azos_u8 *p = (const azos_u8 *)data;
        azos_size i;
        c = ~c;
        for (i = 0u; i < len; i++) {
            azos_u8 b;
            c ^= (azos_u32)p[i];
            for (b = 0u; b < 8u; b++) {
                azos_u32 mask = (azos_u32)(0u - (c & 1u));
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
            mem->write(mem->ctx, i, MARCH_ZERO);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, MARCH_ZERO)) {
                fail = (azos_s32)i;
            }
            mem->write(mem->ctx, i, MARCH_ONE);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, MARCH_ONE)) {
                fail = (azos_s32)i;
            }
            mem->write(mem->ctx, i, MARCH_ZERO);
        }
        for (i = words; (i > 0u) && (fail < 0); i--) {
            if (!march_read(mem, i - 1u, MARCH_ZERO)) {
                fail = (azos_s32)(i - 1u);
            }
            mem->write(mem->ctx, i - 1u, MARCH_ONE);
        }
        for (i = words; (i > 0u) && (fail < 0); i--) {
            if (!march_read(mem, i - 1u, MARCH_ONE)) {
                fail = (azos_s32)(i - 1u);
            }
            mem->write(mem->ctx, i - 1u, MARCH_ZERO);
        }
        for (i = 0u; (i < words) && (fail < 0); i++) {
            if (!march_read(mem, i, MARCH_ZERO)) {
                fail = (azos_s32)i;
            }
        }
    }
    return fail;
}

/** Configuration tables before the per-partition and per-schedule ones. */
#define CFG_FIXED_TABLES 8u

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
static azos_bool config_table(const azos_config_t *cfg, azos_u32 k, const void **data, azos_size *len)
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
        if (k < (CFG_FIXED_TABLES + np)) {
            const azos_hm_rule_t *hm = cfg->partitions[k - CFG_FIXED_TABLES].hm;
            if (hm != NULL) {
                *data = hm;
                *len = sizeof(azos_hm_rule_t) * (azos_size)AZOS_ERR_COUNT;
            }
        } else if (k < (CFG_FIXED_TABLES + np + ns)) {
            const azos_u16 *w = cfg->schedules[k - CFG_FIXED_TABLES - np].windows;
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
    while (config_table(cfg, k, &data, &len)) {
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
 *      it shall report AZOS_ERR_CONFIG_CRC at module level (detail: the new CRC) and return
 *      false, and otherwise return true.
 * @trace HLR-AZOS-016
 */
azos_bool azos_config_check(azos_t *os)
{
    azos_bool ok = AZOS_FALSE;
    if ((os != NULL) && (os->cfg != NULL)) {
        azos_u32 c = azos_config_crc(os->cfg);
        ok = (c == os->config_crc);
        if (!ok) {
            azos_hm_raise(os, AZOS_ERR_CONFIG_CRC, AZOS_NO_PARTITION, AZOS_NO_PROCESS, c);
        }
    }
    return ok;
}

/* ---- Background checks (run by AZOS in slack time) ------------------------------------------ */

/** Background checks taken in turn. */
#define BG_PHASES 3u

/** Bytes of one RAM test word. */
#define WORD_BYTES 4u

/**
 * @brief One step of the background configuration check.
 *
 * @llr LLR-AZOS-INT-411 A configuration step shall add up to AZOS_BG_CRC_BYTES bytes of the
 *      tables of LLR-AZOS-INT-007, continuing where the last step stopped, to the running CRC.
 *      After the last table it shall count a pass and compare the CRC with the one recorded at
 *      initialisation; on a difference it shall clear config_ok and report
 *      AZOS_ERR_CONFIG_CRC at module level with the new CRC as detail. The next step shall
 *      start a new pass.
 * @trace HLR-AZOS-043
 */
static void config_step(azos_t *os)
{
    azos_integrity_state_t *g = &os->integ;
    azos_size budget = AZOS_BG_CRC_BYTES;
    const void *data = NULL;
    azos_size len = 0u;
    azos_bool more = config_table(os->cfg, g->cfg_table, &data, &len);

    while (more && (budget > 0u)) {
        azos_size take = len - (azos_size)g->cfg_offset;
        if (take > budget) {
            take = budget;
        }
        if (take > 0u) {
            g->cfg_crc = azos_crc32(g->cfg_crc, (const azos_u8 *)data + g->cfg_offset, take);
        }
        g->cfg_offset += (azos_u32)take;
        budget -= take;
        if (g->cfg_offset >= len) {
            g->cfg_table++;
            g->cfg_offset = 0u;
            more = config_table(os->cfg, g->cfg_table, &data, &len);
        }
    }
    if (!more) {
        azos_u32 c = g->cfg_crc;
        g->st.config_passes++;
        g->cfg_table = 0u;
        g->cfg_offset = 0u;
        g->cfg_crc = 0u;
        if (c != os->config_crc) {
            g->st.config_ok = AZOS_FALSE;
            azos_hm_raise(os, AZOS_ERR_CONFIG_CRC, AZOS_NO_PARTITION, AZOS_NO_PROCESS, c);
        }
    }
}

/**
 * @brief One step of the background code image check.
 *
 * @llr LLR-AZOS-INT-412 An image step shall do nothing and report that it did nothing when the
 *      port gives no code image or an empty one.
 * @llr LLR-AZOS-INT-413 Otherwise it shall add up to AZOS_BG_CRC_BYTES bytes of the image,
 *      continuing where the last step stopped, to the running CRC. At the end of the image it
 *      shall count a pass; the first pass shall record its CRC and the image length as the
 *      image identification, and a later pass with a different CRC shall clear image_ok and
 *      report AZOS_ERR_IMAGE at module level with the new CRC as detail. The next step shall
 *      start a new pass.
 * @trace HLR-AZOS-043, HLR-AZOS-050
 */
static azos_bool image_step(azos_t *os)
{
    azos_integrity_state_t *g = &os->integ;
    const void *base = NULL;
    azos_u32 len = 0u;
    azos_bool done = AZOS_FALSE;

    if ((os->port->image != NULL) && os->port->image(os->port->ctx, &base, &len) &&
        (base != NULL) && (len > 0u)) {
        azos_u32 take = len - g->img_offset;
        if (g->img_offset >= len) {
            take = 0u;
        } else if (take > AZOS_BG_CRC_BYTES) {
            take = AZOS_BG_CRC_BYTES;
        } else {
            /* last piece */
        }
        g->img_crc = azos_crc32(g->img_crc, (const azos_u8 *)base + g->img_offset, take);
        g->img_offset += take;
        if (g->img_offset >= len) {
            if (g->st.image_passes == 0u) {
                g->st.image_crc = g->img_crc;
                g->st.image_bytes = len;
            } else if (g->img_crc != g->st.image_crc) {
                g->st.image_ok = AZOS_FALSE;
                azos_hm_raise(os, AZOS_ERR_IMAGE, AZOS_NO_PARTITION, AZOS_NO_PROCESS, g->img_crc);
            } else {
                /* image unchanged */
            }
            g->st.image_passes++;
            g->img_offset = 0u;
            g->img_crc = 0u;
        }
        done = AZOS_TRUE;
    }
    return done;
}

/** Block of memory under test, seen through the RAM test's word accessor. */
typedef struct {
    const azos_port_t *port; /**< Port, for its RAM access services. */
    azos_u8 *base;           /**< First byte of the block. */
} ram_block_t;

/**
 * @brief Read one word of the block under test.
 *
 * @llr LLR-AZOS-INT-416 A RAM test read shall use the port's RAM read service when present and
 *      otherwise copy the four bytes of the word.
 * @trace HLR-AZOS-043
 */
static azos_u32 block_read(void *ctx, azos_u32 index)
{
    const ram_block_t *b = (const ram_block_t *)ctx;
    azos_u8 *addr = b->base + (index * WORD_BYTES);
    azos_u32 v = 0u;
    if (b->port->ram_read != NULL) {
        v = b->port->ram_read(b->port->ctx, addr);
    } else {
        (void)memcpy(&v, addr, WORD_BYTES);
    }
    return v;
}

/**
 * @brief Write one word of the block under test.
 *
 * @llr LLR-AZOS-INT-417 A RAM test write shall use the port's RAM write service when present
 *      and otherwise copy the four bytes of the word.
 * @trace HLR-AZOS-043
 */
static void block_write(void *ctx, azos_u32 index, azos_u32 value)
{
    const ram_block_t *b = (const ram_block_t *)ctx;
    azos_u8 *addr = b->base + (index * WORD_BYTES);
    if (b->port->ram_write != NULL) {
        b->port->ram_write(b->port->ctx, addr, value);
    } else {
        (void)memcpy(addr, &value, WORD_BYTES);
    }
}

/**
 * @brief Whole 32-bit words of a region: offset of the first one and their number.
 *
 * @llr LLR-AZOS-INT-418 The words of a region tested by the background RAM test shall be the
 *      whole 32-bit-aligned words inside it.
 * @trace HLR-AZOS-043
 */
static azos_u32 region_words(const azos_region_cfg_t *r, azos_u32 *first)
{
    azos_u32 mis = (azos_u32)((azos_uptr)r->base % WORD_BYTES);
    azos_u32 skip = (mis == 0u) ? 0u : (WORD_BYTES - mis);
    *first = skip;
    return (r->size > skip) ? ((r->size - skip) / WORD_BYTES) : 0u;
}

/**
 * @brief One step of the background RAM test.
 *
 * @llr LLR-AZOS-INT-419 A RAM step shall do nothing and report that it did nothing when the
 *      configuration has no memory region.
 * @llr LLR-AZOS-INT-420 Otherwise it shall, inside a critical section, save up to
 *      AZOS_BG_RAM_WORDS words of the current region, continuing where the last step stopped,
 *      run the March C- test of LLR-AZOS-INT-005 on them and restore them. A failing test
 *      shall count a RAM error, clear ram_ok and report AZOS_ERR_HARDWARE at module level with
 *      the region index times 2^24 plus the byte offset of the failing word as detail.
 * @llr LLR-AZOS-INT-421 RAM steps shall take the regions in table order and count a pass after
 *      the last word of the last region.
 * @trace HLR-AZOS-043
 */
static azos_bool ram_step(azos_t *os)
{
    azos_integrity_state_t *g = &os->integ;
    const azos_config_t *cfg = os->cfg;
    azos_bool done = AZOS_FALSE;

    if (cfg->n_regions > 0u) {
        const azos_region_cfg_t *r = &cfg->regions[g->ram_region];
        azos_u32 first = 0u;
        azos_u32 words = region_words(r, &first);
        azos_u32 n = (g->ram_offset < words) ? (words - g->ram_offset) : 0u;
        if (n > AZOS_BG_RAM_WORDS) {
            n = AZOS_BG_RAM_WORDS;
        }
        if (n > 0u) {
            azos_u8 save[AZOS_BG_RAM_WORDS * WORD_BYTES];
            azos_u32 offset = first + (g->ram_offset * WORD_BYTES);
            ram_block_t blk;
            azos_mem_access_t acc;
            azos_u32 key = 0u;
            azos_s32 fail;
            blk.port = os->port;
            blk.base = (azos_u8 *)r->base + offset;
            acc.read = block_read;
            acc.write = block_write;
            acc.ctx = &blk;
            if (os->port->crit_enter != NULL) {
                key = os->port->crit_enter(os->port->ctx);
            }
            (void)memcpy(save, blk.base, n * WORD_BYTES);
            fail = azos_ram_test(&acc, n);
            (void)memcpy(blk.base, save, n * WORD_BYTES);
            if (os->port->crit_exit != NULL) {
                os->port->crit_exit(os->port->ctx, key);
            }
            if (fail >= 0) {
                g->st.ram_errors++;
                g->st.ram_ok = AZOS_FALSE;
                azos_hm_raise(os, AZOS_ERR_HARDWARE, AZOS_NO_PARTITION, AZOS_NO_PROCESS,
                              ((azos_u32)g->ram_region << 24u) |
                                  ((offset + ((azos_u32)fail * WORD_BYTES)) & 0x00FFFFFFu));
            }
        }
        g->ram_offset += n;
        if (g->ram_offset >= words) {
            g->ram_offset = 0u;
            g->ram_region++;
            if (g->ram_region >= cfg->n_regions) {
                g->ram_region = 0u;
                g->st.ram_passes++;
            }
        }
        done = AZOS_TRUE;
    }
    return done;
}

/**
 * @brief Run one background integrity step.
 *
 * @llr LLR-AZOS-INT-410 Each background integrity step shall take the configuration, image and
 *      RAM checks in turn, starting after the check stepped last, skip a check that the
 *      configuration does not enable or that has nothing to check, and step the first
 *      remaining one.
 * @trace HLR-AZOS-043
 */
void azos_integrity_step(azos_t *os)
{
    azos_u8 bg = os->cfg->bg_checks;
    azos_bool done = AZOS_FALSE;
    azos_u8 n;
    for (n = 0u; (n < BG_PHASES) && !done; n++) {
        azos_u8 phase = os->integ.phase;
        os->integ.phase = (azos_u8)((phase + 1u) % BG_PHASES);
        if (phase == 0u) {
            if ((bg & AZOS_BG_CONFIG) != 0u) {
                config_step(os);
                done = AZOS_TRUE;
            }
        } else if (phase == 1u) {
            done = ((bg & AZOS_BG_IMAGE) != 0u) && image_step(os);
        } else {
            done = ((bg & AZOS_BG_RAM) != 0u) && ram_step(os);
        }
    }
}

/**
 * @brief Results of the background integrity checks.
 *
 * @llr LLR-AZOS-INT-422 azos_integrity_status shall return AZOS_E_PARAM for a NULL argument or
 *      an uninitialised instance, and otherwise give the pass counts and results of the
 *      configuration, image and RAM checks, the image identification and the number of bytes
 *      one RAM pass covers.
 * @trace HLR-AZOS-044
 */
azos_status_t azos_integrity_status(const azos_t *os, azos_integrity_status_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL)) {
        st = AZOS_E_PARAM;
    } else {
        azos_u32 bytes = 0u;
        azos_u8 i;
        for (i = 0u; i < os->cfg->n_regions; i++) {
            azos_u32 first = 0u;
            bytes += region_words(&os->cfg->regions[i], &first) * WORD_BYTES;
        }
        *out = os->integ.st;
        out->ram_bytes = bytes;
    }
    return st;
}

/**
 * @brief Identification of the running software and configuration.
 *
 * @llr LLR-AZOS-INT-423 azos_ident shall return AZOS_E_PARAM for a NULL argument or an
 *      uninitialised instance, and otherwise give AZOS_VERSION, the configuration part number
 *      ("" when none is given), the configuration CRC recorded at initialisation and the code
 *      image CRC found by the first background pass (0 before it ends).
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
        out->image_crc = (os->integ.st.image_passes > 0u) ? os->integ.st.image_crc : 0u;
    }
    return st;
}
