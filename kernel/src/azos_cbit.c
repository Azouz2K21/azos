/**
 * @file azos_cbit.c
 * @brief AZOS continuous built-in tests (CBIT), run in slack time on every module: RAM (the AZOS
 *        instance and every memory region), code image, configuration tables, processor
 *        known-answer tests, timer against a reference clock, watchdog, stacks and traps.
 *
 * Each test runs in bounded steps. A step of one due test runs after the slack processes of a
 * tick when time is left. Every failure is recorded in the fault log with the test's own fault
 * code and, for most tests, reported to the health monitor.
 */
#include <string.h>

#include "azos/azos.h"
#include "azos/azos_cbit_params.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_CBIT

/** Names of the CBIT tests, indexed by azos_cbit_id_t. */
static const azos_char *const k_names[AZOS_CBIT_COUNT] = { "RAM",  "CODE",  "CONFIG", "CPU",
                                                           "TIMER", "WDG", "STACK",  "TRAP" };

/** Shortest interval between two steps of each test, ticks. */
static const azos_u16 k_periods[AZOS_CBIT_COUNT] = {
    AZOS_CBIT_PERIOD_RAM,   AZOS_CBIT_PERIOD_CODE, AZOS_CBIT_PERIOD_CONFIG, AZOS_CBIT_PERIOD_CPU,
    AZOS_CBIT_PERIOD_TIMER, AZOS_CBIT_PERIOD_WDG,  AZOS_CBIT_PERIOD_STACK,  AZOS_CBIT_PERIOD_TRAP
};

/** Block of memory under test, seen through the RAM test's word accessor. */
typedef struct {
    const azos_port_t *port; /**< Port, for its RAM access services. */
    azos_u8 *base;           /**< First byte of the block. */
} ram_block_t;

/**
 * @brief Read one word of the block under test.
 *
 * @llr LLR-AZOS-CBT-001 A RAM test read shall use the port's RAM read service when present and
 *      otherwise copy the four bytes of the word.
 * @trace HLR-AZOS-043
 */
static azos_u32 block_read(void *ctx, azos_u32 index)
{
    const ram_block_t *b = (const ram_block_t *)ctx;
    azos_u8 *addr = b->base + (index * AZOS_CBIT_WORD_BYTES);
    azos_u32 v = 0u;
    if (b->port->ram_read != NULL) {
        v = b->port->ram_read(b->port->ctx, addr);
    } else {
        (void)memcpy(&v, addr, AZOS_CBIT_WORD_BYTES);
    }
    return v;
}

/**
 * @brief Write one word of the block under test.
 *
 * @llr LLR-AZOS-CBT-002 A RAM test write shall use the port's RAM write service when present
 *      and otherwise copy the four bytes of the word.
 * @trace HLR-AZOS-043
 */
static void block_write(void *ctx, azos_u32 index, azos_u32 value)
{
    const ram_block_t *b = (const ram_block_t *)ctx;
    azos_u8 *addr = b->base + (index * AZOS_CBIT_WORD_BYTES);
    if (b->port->ram_write != NULL) {
        b->port->ram_write(b->port->ctx, addr, value);
    } else {
        (void)memcpy(addr, &value, AZOS_CBIT_WORD_BYTES);
    }
}

/**
 * @brief One RAM area of the CBIT RAM test: its first whole word and number of words.
 *
 * @llr LLR-AZOS-CBT-003 RAM area 0 shall be the AZOS instance and area k (1 to the region count)
 *      the memory region k - 1; the words of an area shall be the whole 32-bit-aligned words
 *      inside it. Any other area shall have no word.
 * @trace HLR-AZOS-043
 */
azos_u32 azos_ram_area(azos_t *os, azos_u8 area, azos_u8 **base)
{
    azos_u8 *b = NULL;
    azos_u32 size = 0u;
    azos_u32 words = 0u;
    if (area == 0u) {
        b = (azos_u8 *)os;
        size = (azos_u32)sizeof(*os);
    } else if (area <= os->cfg->n_regions) {
        b = (azos_u8 *)os->cfg->regions[area - 1u].base;
        size = os->cfg->regions[area - 1u].size;
    } else {
        /* no such area */
    }
    if (b != NULL) {
        azos_u32 mis = (azos_u32)((azos_uptr)b % AZOS_CBIT_WORD_BYTES);
        azos_u32 skip = (mis == 0u) ? 0u : (AZOS_CBIT_WORD_BYTES - mis);
        words = (size > skip) ? ((size - skip) / AZOS_CBIT_WORD_BYTES) : 0u;
        b += skip;
    }
    *base = b;
    return words;
}

/**
 * @brief Record a failure of a CBIT test.
 *
 * @llr LLR-AZOS-CBT-004 A CBIT failure shall add one to the test's failure count, record the
 *      detail, set the verdict to FAIL and mark the test's current cycle as failed.
 * @trace HLR-AZOS-044
 */
static void cbit_fail(azos_t *os, azos_u8 id, azos_s32 detail)
{
    azos_cbit_result_t *r = &os->cbit.res[id];
    r->fails++;
    r->last_detail = detail;
    r->verdict = (azos_u8)AZOS_CBIT_FAIL;
    os->cbit.cycle_failed = (azos_u8)(os->cbit.cycle_failed | (azos_u8)(1u << id));
}

/**
 * @brief Close a full-coverage cycle of a CBIT test.
 *
 * @llr LLR-AZOS-CBT-005 At the end of a full-coverage cycle the test shall count a cycle, record
 *      the AZOS time the cycle took, start the next cycle and set the verdict to FAIL when the
 *      cycle had a failure and to PASS otherwise.
 * @trace HLR-AZOS-044
 */
static void cbit_cycle(azos_t *os, azos_u8 id)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_u64 now = azos_time_us(os);
    azos_u8 bit = (azos_u8)(1u << id);
    c->res[id].cycles++;
    c->res[id].cycle_us = (azos_u32)(now - c->cycle_start_us[id]);
    c->cycle_start_us[id] = now;
    c->res[id].verdict = ((c->cycle_failed & bit) != 0u) ? (azos_u8)AZOS_CBIT_FAIL
                                                         : (azos_u8)AZOS_CBIT_PASS;
    c->cycle_failed = (azos_u8)(c->cycle_failed & (azos_u8)~bit);
}

/**
 * @brief One step of the RAM test.
 *
 * @llr LLR-AZOS-CBT-006 A RAM step shall, inside a critical section, save up to
 *      AZOS_CBIT_RAM_WORDS words of the current area (LLR-AZOS-CBT-003), continuing where the
 *      last step stopped, run the March C- test of LLR-AZOS-INT-005 on them and restore them,
 *      using only local copies of what it needs from the AZOS instance while the words are
 *      under test.
 * @llr LLR-AZOS-CBT-007 A failing block shall be a CBIT failure and be reported as
 *      AZOS_ERR_HARDWARE at module level with fault AZOS_FLT_CBIT_RAM and the area index times
 *      2^24 plus the byte offset of the failing word in the area as detail.
 * @llr LLR-AZOS-CBT-008 RAM steps shall take the areas in order and close a cycle after the last
 *      word of the last area.
 * @trace HLR-AZOS-043
 */
static void ram_step(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_u8 *base = NULL;
    azos_u32 words = azos_ram_area(os, c->ram_area, &base);
    azos_u32 n = (c->ram_offset < words) ? (words - c->ram_offset) : 0u;
    if (n > AZOS_CBIT_RAM_WORDS) {
        n = AZOS_CBIT_RAM_WORDS;
    }
    if (n > 0u) {
        azos_u8 save[AZOS_CBIT_RAM_WORDS * AZOS_CBIT_WORD_BYTES];
        const azos_port_t *port = os->port;
        azos_u32 offset = c->ram_offset * AZOS_CBIT_WORD_BYTES;
        azos_u8 area = c->ram_area;
        ram_block_t blk;
        azos_mem_access_t acc;
        azos_u32 key = 0u;
        azos_s32 fail;
        blk.port = port;
        blk.base = base + offset;
        acc.read = block_read;
        acc.write = block_write;
        acc.ctx = &blk;
        if (port->crit_enter != NULL) {
            key = port->crit_enter(port->ctx);
        }
        (void)memcpy(save, blk.base, n * AZOS_CBIT_WORD_BYTES);
        fail = azos_ram_test(&acc, n);
        (void)memcpy(blk.base, save, n * AZOS_CBIT_WORD_BYTES);
        if (port->crit_exit != NULL) {
            port->crit_exit(port->ctx, key);
        }
        if (fail >= 0) {
            azos_u32 detail = ((azos_u32)area << AZOS_CBIT_RAM_AREA_SHIFT) |
                              ((offset + ((azos_u32)fail * AZOS_CBIT_WORD_BYTES)) &
                               AZOS_CBIT_RAM_OFFSET_MASK);
            cbit_fail(os, (azos_u8)AZOS_CBIT_RAM, azos_u32_to_s32(detail));
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_RAM, AZOS_ERR_HARDWARE, AZOS_NO_PARTITION,
                          AZOS_NO_PROCESS, detail);
        }
    }
    c->ram_offset += n;
    if (c->ram_offset >= words) {
        c->ram_offset = 0u;
        c->ram_area++;
        if (c->ram_area > os->cfg->n_regions) {
            c->ram_area = 0u;
            cbit_cycle(os, (azos_u8)AZOS_CBIT_RAM);
        }
    }
}

/**
 * @brief One step of the code image test.
 *
 * @llr LLR-AZOS-CBT-009 A code step shall add up to AZOS_CBIT_CRC_BYTES bytes of the code image
 *      given by the port, continuing where the last step stopped, to the running CRC-32. At the
 *      end of the image it shall compare the CRC with the reference taken at initialisation,
 *      close a cycle and start a new one.
 * @llr LLR-AZOS-CBT-010 A CRC different from the reference, or a port that no longer gives an
 *      image of the reference length, shall be a CBIT failure and be reported as AZOS_ERR_IMAGE
 *      at module level with fault AZOS_FLT_CBIT_CODE and the CRC found (or the length given) as
 *      detail; after a missing image the next step shall start a new cycle.
 * @trace HLR-AZOS-043
 */
static void code_step(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    const void *base = NULL;
    azos_u32 len = 0u;
    if ((os->port->image != NULL) && os->port->image(os->port->ctx, &base, &len) &&
        (base != NULL) && (len == c->code_bytes)) {
        azos_u32 take = len - c->code_offset;
        if (take > AZOS_CBIT_CRC_BYTES) {
            take = AZOS_CBIT_CRC_BYTES;
        }
        c->code_crc = azos_crc32(c->code_crc, (const azos_u8 *)base + c->code_offset, take);
        c->code_offset += take;
        if (c->code_offset >= len) {
            if (c->code_crc != c->code_ref) {
                cbit_fail(os, (azos_u8)AZOS_CBIT_CODE, azos_u32_to_s32(c->code_crc));
                AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_CODE, AZOS_ERR_IMAGE, AZOS_NO_PARTITION,
                              AZOS_NO_PROCESS, c->code_crc);
            }
            cbit_cycle(os, (azos_u8)AZOS_CBIT_CODE);
            c->code_offset = 0u;
            c->code_crc = 0u;
        }
    } else {
        cbit_fail(os, (azos_u8)AZOS_CBIT_CODE, azos_u32_to_s32(len));
        AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_CODE, AZOS_ERR_IMAGE, AZOS_NO_PARTITION,
                      AZOS_NO_PROCESS, len);
        c->code_offset = 0u;
        c->code_crc = 0u;
    }
}

/**
 * @brief One step of the configuration test.
 *
 * @llr LLR-AZOS-CBT-011 A configuration step shall add up to AZOS_CBIT_CRC_BYTES bytes of the
 *      tables of LLR-AZOS-INT-007, continuing where the last step stopped, to the running CRC.
 *      After the last table it shall compare the CRC with the one recorded at initialisation,
 *      close a cycle and start a new one. A difference shall be a CBIT failure and be reported
 *      as AZOS_ERR_CONFIG_CRC at module level with fault AZOS_FLT_CBIT_CONFIG and the CRC found
 *      as detail.
 * @trace HLR-AZOS-043
 */
static void config_step(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_size budget = AZOS_CBIT_CRC_BYTES;
    const void *data = NULL;
    azos_size len = 0u;
    azos_bool more = azos_config_table(os->cfg, c->cfg_table, &data, &len);

    while (more && (budget > 0u)) {
        azos_size take = len - (azos_size)c->cfg_offset;
        if (take > budget) {
            take = budget;
        }
        if (take > 0u) {
            c->cfg_crc = azos_crc32(c->cfg_crc, (const azos_u8 *)data + c->cfg_offset, take);
        }
        c->cfg_offset += (azos_u32)take;
        budget -= take;
        if (c->cfg_offset >= len) {
            c->cfg_table++;
            c->cfg_offset = 0u;
            more = azos_config_table(os->cfg, c->cfg_table, &data, &len);
        }
    }
    if (!more) {
        azos_u32 crc = c->cfg_crc;
        c->cfg_table = 0u;
        c->cfg_offset = 0u;
        c->cfg_crc = 0u;
        if (crc != os->config_crc) {
            cbit_fail(os, (azos_u8)AZOS_CBIT_CONFIG, azos_u32_to_s32(crc));
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_CONFIG, AZOS_ERR_CONFIG_CRC,
                          AZOS_NO_PARTITION, AZOS_NO_PROCESS, crc);
        }
        cbit_cycle(os, (azos_u8)AZOS_CBIT_CONFIG);
    }
}

/**
 * @brief Walking-one, checkerboard and byte-order checks of the processor test.
 *
 * @llr LLR-AZOS-CBT-012 The register check shall pass only when a one shifted through each of
 *      the 32 bit positions of a volatile word reads back as that single bit, the checkerboard
 *      words 0xAAAAAAAA and 0x55555555 read back unchanged and complement each other, and the
 *      first byte in memory of the word 0x01020304 is 0x04 on a little-endian port and 0x01 on
 *      a big-endian one (AZOS_ENDIAN).
 * @trace HLR-AZOS-041
 */
static azos_bool register_check(void)
{
    volatile azos_u32 r = 0u;
    volatile azos_u32 a = AZOS_KAT_CHECKER_A;
    volatile azos_u32 b = AZOS_KAT_CHECKER_B;
    azos_u32 w = AZOS_KAT_ORDER_WORD;
    azos_u8 bytes[sizeof(azos_u32)];
    azos_bool ok = AZOS_TRUE;
    azos_u32 i;
    for (i = 0u; i < AZOS_U32_BITS; i++) {
        r = (azos_u32)1u << i;
        ok = ok && (r == ((azos_u32)1u << i)) && ((r & (r - 1u)) == 0u);
    }
    ok = ok && (a == AZOS_KAT_CHECKER_A) && (b == AZOS_KAT_CHECKER_B) &&
         ((a ^ b) == AZOS_U32_MAX) && ((a & b) == 0u);
    (void)memcpy(bytes, &w, sizeof(bytes));
    ok = ok && (bytes[0] == ((AZOS_ENDIAN == AZOS_LITTLE_ENDIAN) ? AZOS_KAT_ORDER_LSB
                                                                 : AZOS_KAT_ORDER_MSB));
    return ok;
}

/** Numbers of the known-answer checks of the processor test (detail of AZOS_FLT_CBIT_CPU). */
enum {
    KAT_ADD = 1,   /**< 32-bit addition with carry. */
    KAT_SUB,       /**< 32-bit subtraction with borrow. */
    KAT_LOGIC,     /**< AND, OR, XOR, NOT. */
    KAT_SHIFT,     /**< Shifts. */
    KAT_ROTATE,    /**< Rotation. */
    KAT_MUL_WIDE,  /**< 32 x 32 to 64-bit multiplication. */
    KAT_MUL,       /**< 32-bit multiplication. */
    KAT_DIV,       /**< Unsigned division and remainder. */
    KAT_SDIV,      /**< Signed division and remainder. */
    KAT_ADD64,     /**< 64-bit addition and shifts. */
    KAT_DIV64,     /**< 64-bit multiplication, division and remainder. */
    KAT_F32,       /**< binary32 arithmetic. */
    KAT_F64,       /**< binary64 arithmetic and conversion to an integer. */
    KAT_DENORMAL,  /**< Gradual underflow. */
    KAT_NAN_INF,   /**< NaN and infinity. */
    KAT_REGISTERS, /**< Register check. */
    KAT_END_       /**< One past the last check. */
};

AZOS_STATIC_ASSERT((azos_u32)(KAT_END_ - 1) == AZOS_CBIT_CPU_CHECKS, kat_checks);

/**
 * @brief One known-answer check of the processor test.
 *
 * @llr LLR-AZOS-CBT-013 The processor test shall run AZOS_CBIT_CPU_CHECKS known-answer checks on
 *      volatile operands, so that the compiler cannot fold them: 32-bit addition with carry,
 *      subtraction with borrow, AND/OR/XOR/NOT, shifts, rotation, 32x32 to 64-bit
 *      multiplication, 32-bit multiplication, unsigned division and remainder, signed division
 *      and remainder (truncation toward zero), 64-bit addition and shifts, 64-bit
 *      multiplication and division, binary32 and binary64 arithmetic with exact results,
 *      gradual underflow (denormals are neither flushed to zero nor lost), NaN and infinity
 *      behaviour, and the register check of LLR-AZOS-CBT-012. Each check shall pass only when
 *      every result equals its known answer.
 * @trace HLR-AZOS-041
 */
static azos_bool cpu_check(azos_u8 k)
{
    volatile azos_u32 x = AZOS_KAT_X;
    volatile azos_u32 y = AZOS_KAT_Y;
    volatile azos_u32 one = 1u;
    volatile azos_u32 ones = AZOS_U32_MAX;
    volatile azos_s32 sn = AZOS_KAT_SN;
    volatile azos_s32 sd = AZOS_KAT_SD;
    volatile azos_u64 qa = AZOS_KAT_QA;
    volatile azos_u64 qb = AZOS_KAT_QB;
    volatile azos_f32 fa = AZOS_KAT_FA;
    volatile azos_f32 fb = AZOS_KAT_FB;
    volatile azos_f32 fz = 0.0f;
    volatile azos_f32 fbig = AZOS_F32_MAX;
    volatile azos_f32 fmin = AZOS_F32_MIN;
    volatile azos_f64 da = AZOS_KAT_DA;
    volatile azos_f64 db = AZOS_KAT_DB;
    volatile azos_f64 dmin = AZOS_F64_MIN;
    azos_bool ok = AZOS_FALSE;
    switch (k) {
    case KAT_ADD:
        ok = ((azos_u32)(ones + one) == 0u) && ((azos_u32)(x + y) == AZOS_KAT_X_PLUS_Y);
        break;
    case KAT_SUB:
        ok = ((azos_u32)(0u - one) == AZOS_U32_MAX) && ((azos_u32)(y - x) == AZOS_KAT_Y_MINUS_X);
        break;
    case KAT_LOGIC:
        ok = ((x & y) == AZOS_KAT_X_AND_Y) && ((x | y) == AZOS_KAT_X_OR_Y) &&
             ((x ^ y) == AZOS_KAT_X_XOR_Y) && ((azos_u32)~x == AZOS_KAT_NOT_X);
        break;
    case KAT_SHIFT:
        ok = ((azos_u32)(one << (AZOS_U32_BITS - 1u)) == AZOS_KAT_U32_MSB) &&
             (((azos_u32)(one << (AZOS_U32_BITS - 1u)) >> (AZOS_U32_BITS - 1u)) == 1u) &&
             ((azos_u32)(x << AZOS_KAT_SHIFT_NIBBLE) == AZOS_KAT_X_SHL) &&
             ((x >> AZOS_KAT_SHIFT_BYTE) == AZOS_KAT_X_SHR);
        break;
    case KAT_ROTATE:
        ok = ((azos_u32)((azos_u32)(x << AZOS_KAT_ROTATE) |
                         (x >> (AZOS_U32_BITS - AZOS_KAT_ROTATE))) == AZOS_KAT_X_ROTL);
        break;
    case KAT_MUL_WIDE:
        ok = (((azos_u64)ones * (azos_u64)ones) == AZOS_KAT_ONES_SQUARED);
        break;
    case KAT_MUL:
        ok = ((azos_u32)(x * y) == AZOS_KAT_X_TIMES_Y);
        break;
    case KAT_DIV:
        ok = ((ones / AZOS_KAT_DIV3) == AZOS_KAT_ONES_DIV3) &&
             ((ones % AZOS_KAT_MOD7) == AZOS_KAT_ONES_MOD7);
        break;
    case KAT_SDIV:
        ok = ((sn / sd) == AZOS_KAT_SN_DIV_SD) && ((sn % sd) == AZOS_KAT_SN_MOD_SD) &&
             (((-sn) / sd) == -AZOS_KAT_SN_DIV_SD) && ((sn / (-sd)) == -AZOS_KAT_SN_DIV_SD);
        break;
    case KAT_ADD64:
        ok = ((azos_u64)(qa + qb) == 0u) && ((qa >> AZOS_KAT_SHIFT_WIDE) == AZOS_KAT_QA_SHR) &&
             ((azos_u64)(qa << AZOS_KAT_SHIFT_MID) == AZOS_KAT_QA_SHL);
        break;
    case KAT_DIV64:
        ok = (((azos_u64)AZOS_U64_MAX / (azos_u64)ones) == AZOS_KAT_U64_DIV_ONES) &&
             (((azos_u64)(qa * AZOS_KAT_DIV3) / AZOS_KAT_DIV3) == qa) &&
             ((qa % AZOS_KAT_POW2_32) == AZOS_KAT_QA_LOW);
        break;
    case KAT_F32:
        ok = ((fa * fb) == AZOS_KAT_FA_TIMES_FB) && ((fa + fb) == AZOS_KAT_FA_PLUS_FB) &&
             ((fb - fa) == AZOS_KAT_FB_MINUS_FA) && ((fb / fa) == AZOS_KAT_FB_DIV_FA);
        break;
    case KAT_F64:
        ok = ((da / db) == AZOS_KAT_DA_DIV_DB) && ((da * db) == AZOS_KAT_DA_TIMES_DB) &&
             ((da - db) == AZOS_KAT_DA_MINUS_DB) &&
             ((azos_s32)(da * AZOS_KAT_TRUNC_SCALE) == AZOS_KAT_TRUNC_RESULT);
        break;
    case KAT_DENORMAL:
        ok = ((fmin * AZOS_KAT_DENORMAL_SCALE) > 0.0f) &&
             ((fmin * AZOS_KAT_DENORMAL_SCALE) < fmin) &&
             (((fmin * AZOS_KAT_DENORMAL_SCALE) * AZOS_KAT_DENORMAL_UNSCALE) == fmin) &&
             ((dmin * AZOS_KAT_DENORMAL_SCALE64) > 0.0) &&
             (((dmin * AZOS_KAT_DENORMAL_SCALE64) * AZOS_KAT_DENORMAL_UNSCALE64) == dmin);
        break;
    case KAT_NAN_INF: {
        azos_f32 nan = fz / fz;
        azos_f32 inf = fbig * AZOS_KAT_OVERFLOW_SCALE;
        ok = (nan != nan) && !(nan < 1.0f) && !(nan > 1.0f) && (inf > fbig) &&
             ((inf - inf) != (inf - inf));
        break;
    }
    case KAT_REGISTERS:
        ok = register_check();
        break;
    default:
        ok = AZOS_FALSE;
        break;
    }
    return ok;
}

/**
 * @brief One step of the processor test: every known-answer check.
 *
 * @llr LLR-AZOS-CBT-014 A processor step shall run checks 1 to AZOS_CBIT_CPU_CHECKS of
 *      LLR-AZOS-CBT-013, treat the check chosen by azos_cbit_cpu_inject (if any) as failed and
 *      then forget that choice, and close a cycle. A failed check shall be a CBIT failure and be
 *      reported as AZOS_ERR_HARDWARE at module level with fault AZOS_FLT_CBIT_CPU and the number
 *      of the first failed check as detail.
 * @trace HLR-AZOS-041
 */
static void cpu_step(azos_t *os)
{
    azos_u8 first = 0u;
    azos_u8 k;
    for (k = 1u; k <= AZOS_CBIT_CPU_CHECKS; k++) {
        azos_bool ok = cpu_check(k) && (os->cbit.cpu_inject != k);
        if (!ok && (first == 0u)) {
            first = k;
        }
    }
    os->cbit.cpu_inject = 0u;
    if (first != 0u) {
        cbit_fail(os, (azos_u8)AZOS_CBIT_CPU, (azos_s32)first);
        AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_CPU, AZOS_ERR_HARDWARE, AZOS_NO_PARTITION,
                      AZOS_NO_PROCESS, first);
    }
    cbit_cycle(os, (azos_u8)AZOS_CBIT_CPU);
}

/**
 * @brief One step of the timer test.
 *
 * @llr LLR-AZOS-CBT-015 A timer step shall read the port's reference clock and the AZOS time.
 *      The first step shall only keep them as the reference point. Each later step shall
 *      compare the AZOS time elapsed since the reference point with the reference clock time
 *      elapsed; a difference larger than AZOS_CBIT_TIMER_TOL_US shall be a CBIT failure and be
 *      reported as AZOS_ERR_HARDWARE at module level with fault AZOS_FLT_CBIT_TIMER and the
 *      difference (AZOS time minus reference, saturated to 32 bits) as detail. The step shall
 *      then keep the new readings as the reference point and close a cycle.
 * @trace HLR-AZOS-042
 */
static void timer_step(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_u64 ref = os->port->ref_clock_us(os->port->ctx);
    azos_u64 now = azos_time_us(os);
    if (c->tmr_valid) {
        azos_u64 d_tick = now - c->tmr_tick_us;
        azos_u64 d_ref = ref - c->tmr_ref_us;
        azos_u64 diff = (d_tick > d_ref) ? (d_tick - d_ref) : (d_ref - d_tick);
        if (diff > AZOS_CBIT_TIMER_TOL_US) {
            azos_s32 detail = (diff > (azos_u64)AZOS_S32_MAX) ? AZOS_S32_MAX : (azos_s32)diff;
            if (d_tick < d_ref) {
                detail = -detail;
            }
            cbit_fail(os, (azos_u8)AZOS_CBIT_TIMER, detail);
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_TIMER, AZOS_ERR_HARDWARE, AZOS_NO_PARTITION,
                          AZOS_NO_PROCESS, (azos_u32)detail);
        }
        cbit_cycle(os, (azos_u8)AZOS_CBIT_TIMER);
    }
    c->tmr_valid = AZOS_TRUE;
    c->tmr_ref_us = ref;
    c->tmr_tick_us = now;
}

/**
 * @brief Record a watchdog service (called by AZOS when it services the watchdog).
 *
 * @llr LLR-AZOS-CBT-016 At each watchdog service AZOS shall record the AZOS time and, from the
 *      second service on, the interval since the previous one.
 * @trace HLR-AZOS-045
 */
void azos_cbit_wdg_serviced(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_u64 now = azos_time_us(os);
    if (c->wdg_services > 0u) {
        c->wdg_interval_us = (azos_u32)(now - c->wdg_last_us);
    }
    c->wdg_last_us = now;
    c->wdg_services++;
}

/**
 * @brief One step of the watchdog test.
 *
 * @llr LLR-AZOS-CBT-017 A watchdog step shall fail when, after at least two services, the last
 *      interval between services is below AZOS_CBIT_WDG_MIN_US or above AZOS_CBIT_WDG_MAX_US
 *      (detail: the interval); when the AZOS time since the last service (since start before
 *      the first) is above AZOS_CBIT_WDG_MAX_US (detail: that age); or when the port reports
 *      that the watchdog itself has not been serviced for more than AZOS_CBIT_WDG_MAX_US
 *      (detail: the port's age). A failure shall be a CBIT failure recorded with fault
 *      AZOS_FLT_CBIT_WDG at module level, without a health-monitor action (the watchdog acts).
 *      The step shall close a cycle.
 * @trace HLR-AZOS-045
 */
static void wdg_step(azos_t *os)
{
    const azos_cbit_state_t *c = &os->cbit;
    azos_u64 age = azos_time_us(os) - c->wdg_last_us;
    azos_u32 bad = 0u;
    azos_bool fail = AZOS_FALSE;
    if ((c->wdg_services >= AZOS_CBIT_WDG_MIN_SERVICES) &&
        ((c->wdg_interval_us < AZOS_CBIT_WDG_MIN_US) ||
         (c->wdg_interval_us > AZOS_CBIT_WDG_MAX_US))) {
        fail = AZOS_TRUE;
        bad = c->wdg_interval_us;
    } else if (age > AZOS_CBIT_WDG_MAX_US) {
        fail = AZOS_TRUE;
        bad = (age > (azos_u64)AZOS_S32_MAX) ? (azos_u32)AZOS_S32_MAX : (azos_u32)age;
    } else if (os->port->wdg_age_us != NULL) {
        azos_u32 hw = os->port->wdg_age_us(os->port->ctx);
        if (hw > AZOS_CBIT_WDG_MAX_US) {
            fail = AZOS_TRUE;
            bad = hw;
        }
    } else {
        /* no watchdog view from the port */
    }
    if (fail) {
        cbit_fail(os, (azos_u8)AZOS_CBIT_WDG, azos_u32_to_s32(bad));
        (void)azos_fault_at(os, (azos_u16)AZOS_FLT_CBIT_WDG, AZOS_NO_PARTITION, AZOS_NO_PROCESS,
                            azos_u32_to_s32(bad), AZOS_SITE);
    }
    cbit_cycle(os, (azos_u8)AZOS_CBIT_WDG);
}

/**
 * @brief One step of the stack test.
 *
 * @llr LLR-AZOS-CBT-018 A stack step shall fail for each process with a stack budget whose stack
 *      high-water mark is above the budget, recording fault AZOS_FLT_CBIT_STACK attributed to
 *      the process (detail: its index) without a health-monitor action (the release that used
 *      the stack was reported already).
 * @llr LLR-AZOS-CBT-019 It shall also fail when a guard word at the start or end of the AZOS
 *      instance differs from AZOS_GUARD_PATTERN, reporting AZOS_ERR_STACK at module level with
 *      fault AZOS_FLT_CBIT_STACK and detail AZOS_FLT_DETAIL_GUARD (start) or
 *      AZOS_FLT_DETAIL_GUARD + 1 (end). The step shall close a cycle.
 * @trace HLR-AZOS-047
 */
static void stack_step(azos_t *os)
{
    const azos_config_t *cfg = os->cfg;
    azos_u8 i;
    for (i = 0u; i < cfg->n_processes; i++) {
        azos_u32 budget = cfg->processes[i].stack_bytes;
        if ((budget != 0u) && (os->proc[i].stack_max > budget)) {
            cbit_fail(os, (azos_u8)AZOS_CBIT_STACK, (azos_s32)i);
            (void)azos_fault_at(os, (azos_u16)AZOS_FLT_CBIT_STACK, cfg->processes[i].partition, i,
                                (azos_s32)i, AZOS_SITE);
        }
    }
    if (os->guard_head != AZOS_GUARD_PATTERN) {
        cbit_fail(os, (azos_u8)AZOS_CBIT_STACK, (azos_s32)AZOS_FLT_DETAIL_GUARD);
        AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_STACK, AZOS_ERR_STACK, AZOS_NO_PARTITION,
                      AZOS_NO_PROCESS, AZOS_FLT_DETAIL_GUARD);
    }
    if (os->guard_tail != AZOS_GUARD_PATTERN) {
        cbit_fail(os, (azos_u8)AZOS_CBIT_STACK, (azos_s32)(AZOS_FLT_DETAIL_GUARD + 1u));
        AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_STACK, AZOS_ERR_STACK, AZOS_NO_PARTITION,
                      AZOS_NO_PROCESS, AZOS_FLT_DETAIL_GUARD + 1u);
    }
    cbit_cycle(os, (azos_u8)AZOS_CBIT_STACK);
}

/**
 * @brief One step of the trap test.
 *
 * @llr LLR-AZOS-CBT-020 A trap step shall read the port's trap count. The first step shall only
 *      keep it. A later count above the one kept shall be a CBIT failure and be reported as
 *      AZOS_ERR_HARDWARE at module level with fault AZOS_FLT_CBIT_TRAP and the number of new
 *      traps as detail. The step shall keep the count and close a cycle.
 * @trace HLR-AZOS-048
 */
static void trap_step(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_u32 n = os->port->trap_count(os->port->ctx);
    if (c->trap_valid) {
        if (n != c->trap_seen) {
            azos_u32 fresh = n - c->trap_seen;
            cbit_fail(os, (azos_u8)AZOS_CBIT_TRAP, azos_u32_to_s32(fresh));
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_CBIT_TRAP, AZOS_ERR_HARDWARE, AZOS_NO_PARTITION,
                          AZOS_NO_PROCESS, fresh);
        }
        cbit_cycle(os, (azos_u8)AZOS_CBIT_TRAP);
    }
    c->trap_valid = AZOS_TRUE;
    c->trap_seen = n;
}

/**
 * @brief Prepare the CBIT tests at initialisation.
 *
 * @llr LLR-AZOS-CBT-021 At initialisation every test shall get its period (AZOS_CBIT_PERIOD_*),
 *      the verdict NOT_RUN when the configuration selects it and the port has what it needs
 *      (CODE: a code image; TIMER: a reference clock; TRAP: a trap count) and UNAVAILABLE
 *      otherwise, and its coverage: bytes of all RAM areas, of the code image and of the
 *      configuration tables; AZOS_CBIT_CPU_CHECKS checks; one check for TIMER, WDG and TRAP;
 *      the number of processes plus two guard words for STACK.
 * @llr LLR-AZOS-CBT-022 At initialisation the CRC-32 of the whole code image given by the port
 *      shall be taken as the code reference, and both guard words of the instance shall be set
 *      to AZOS_GUARD_PATTERN.
 * @trace HLR-AZOS-041, HLR-AZOS-042, HLR-AZOS-043, HLR-AZOS-044, HLR-AZOS-047, HLR-AZOS-048
 */
void azos_cbit_init(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    const azos_port_t *port = os->port;
    const void *base = NULL;
    azos_u32 len = 0u;
    azos_u32 ram = 0u;
    azos_u32 cfg_bytes = 0u;
    const void *data = NULL;
    azos_size tlen = 0u;
    azos_u32 k = 0u;
    azos_u8 i;

    os->guard_head = AZOS_GUARD_PATTERN;
    os->guard_tail = AZOS_GUARD_PATTERN;
    if ((port->image != NULL) && port->image(port->ctx, &base, &len) && (base != NULL) &&
        (len > 0u)) {
        c->code_bytes = len;
        c->code_ref = azos_crc32(0u, base, len);
    }
    for (i = 0u; i <= os->cfg->n_regions; i++) {
        azos_u8 *b = NULL;
        ram += azos_ram_area(os, i, &b) * AZOS_CBIT_WORD_BYTES;
    }
    while (azos_config_table(os->cfg, k, &data, &tlen)) {
        cfg_bytes += (azos_u32)tlen;
        k++;
    }
    for (i = 0u; i < (azos_u8)AZOS_CBIT_COUNT; i++) {
        azos_bool selected = (((azos_u32)os->cfg->cbit >> i) & 1u) != 0u;
        c->res[i].period_ticks = k_periods[i];
        c->res[i].coverage = 1u;
        if ((i == (azos_u8)AZOS_CBIT_CODE) && (c->code_bytes == 0u)) {
            selected = AZOS_FALSE;
        } else if ((i == (azos_u8)AZOS_CBIT_TIMER) && (port->ref_clock_us == NULL)) {
            selected = AZOS_FALSE;
        } else if ((i == (azos_u8)AZOS_CBIT_TRAP) && (port->trap_count == NULL)) {
            selected = AZOS_FALSE;
        } else {
            /* the port has what the test needs */
        }
        c->res[i].verdict = selected ? (azos_u8)AZOS_CBIT_NOT_RUN : (azos_u8)AZOS_CBIT_UNAVAILABLE;
    }
    c->res[AZOS_CBIT_RAM].coverage = ram;
    c->res[AZOS_CBIT_CODE].coverage = c->code_bytes;
    c->res[AZOS_CBIT_CONFIG].coverage = cfg_bytes;
    c->res[AZOS_CBIT_CPU].coverage = AZOS_CBIT_CPU_CHECKS;
    c->res[AZOS_CBIT_STACK].coverage = (azos_u32)os->cfg->n_processes + AZOS_CBIT_STACK_GUARDS;
}

/**
 * @brief Whether a CBIT test is due.
 *
 * @llr LLR-AZOS-CBT-023 A test shall be due when it has not run yet or when at least its period
 *      of ticks has passed since its last step.
 * @trace HLR-AZOS-044
 */
static azos_bool due(const azos_t *os, azos_u8 id)
{
    const azos_cbit_result_t *r = &os->cbit.res[id];
    return (r->runs == 0u) ||
           ((azos_time_us(os) - r->last_run_us) >= ((azos_u64)r->period_ticks * AZOS_TICK_US));
}

/**
 * @brief Run one CBIT step (AZOS calls this in slack time).
 *
 * @llr LLR-AZOS-CBT-024 Each CBIT step shall consider the tests in turn, starting after the test
 *      stepped last, and step the first one that is selected, not UNAVAILABLE and due, then
 *      count a run and record the AZOS time of the step for it.
 * @trace HLR-AZOS-044
 */
void azos_cbit_step(azos_t *os)
{
    azos_cbit_state_t *c = &os->cbit;
    azos_bool done = AZOS_FALSE;
    azos_u8 n;
    for (n = 0u; (n < (azos_u8)AZOS_CBIT_COUNT) && !done; n++) {
        azos_u8 id = (azos_u8)((c->next + n) % (azos_u8)AZOS_CBIT_COUNT);
        azos_bool selected = (((azos_u32)os->cfg->cbit >> id) & 1u) != 0u;
        if (selected && (c->res[id].verdict != (azos_u8)AZOS_CBIT_UNAVAILABLE) && due(os, id)) {
            c->next = (azos_u8)((id + 1u) % (azos_u8)AZOS_CBIT_COUNT);
            c->res[id].runs++;
            c->res[id].last_run_us = azos_time_us(os);
            switch (id) {
            case AZOS_CBIT_RAM:
                ram_step(os);
                break;
            case AZOS_CBIT_CODE:
                code_step(os);
                break;
            case AZOS_CBIT_CONFIG:
                config_step(os);
                break;
            case AZOS_CBIT_CPU:
                cpu_step(os);
                break;
            case AZOS_CBIT_TIMER:
                timer_step(os);
                break;
            case AZOS_CBIT_WDG:
                wdg_step(os);
                break;
            case AZOS_CBIT_STACK:
                stack_step(os);
                break;
            case AZOS_CBIT_TRAP:
            default:
                trap_step(os);
                break;
            }
            done = AZOS_TRUE;
        }
    }
}

/**
 * @brief One row of the CBIT results table.
 *
 * @llr LLR-AZOS-CBT-025 azos_cbit_result shall return AZOS_E_PARAM for a NULL argument, an
 *      uninitialised instance or a test not below AZOS_CBIT_COUNT, recording fault
 *      AZOS_FLT_CBIT_RESULT_PARAM (detail: the test; LLR-AZOS-FLT-040), and otherwise copy the
 *      test's result.
 * @trace HLR-AZOS-044
 */
azos_status_t azos_cbit_result(const azos_t *os, azos_u8 test, azos_cbit_result_t *out)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (out == NULL) || (os->cfg == NULL) || (test >= (azos_u8)AZOS_CBIT_COUNT)) {
        (void)AZOS_FAULT_RO(os, (azos_u16)AZOS_FLT_CBIT_RESULT_PARAM, (azos_s32)test);
        st = AZOS_E_PARAM;
    } else {
        *out = os->cbit.res[test];
    }
    return st;
}

/**
 * @brief Name of a CBIT test.
 *
 * @llr LLR-AZOS-CBT-026 azos_cbit_name shall return the test's name, or "?" for a test not below
 *      AZOS_CBIT_COUNT.
 * @trace HLR-AZOS-044
 */
const azos_char *azos_cbit_name(azos_u8 test)
{
    return (test < (azos_u8)AZOS_CBIT_COUNT) ? k_names[test] : "?";
}

/**
 * @brief Make one check of the next processor test fail (verification of its detection).
 *
 * @llr LLR-AZOS-CBT-027 azos_cbit_cpu_inject shall return AZOS_E_PARAM for a NULL or
 *      uninitialised instance or a check outside 1 to AZOS_CBIT_CPU_CHECKS, recording fault
 *      AZOS_FLT_CBIT_INJECT_PARAM (detail: the check), and otherwise make that check fail at the
 *      next processor step only.
 * @trace HLR-AZOS-041
 */
azos_status_t azos_cbit_cpu_inject(azos_t *os, azos_u8 check)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (check == 0u) || (check > AZOS_CBIT_CPU_CHECKS)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_CBIT_INJECT_PARAM, (azos_s32)check);
        st = AZOS_E_PARAM;
    } else {
        os->cbit.cpu_inject = check;
    }
    return st;
}
