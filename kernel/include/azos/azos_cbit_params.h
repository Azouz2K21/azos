/* GENERATED from params/kernel_cbit.ini by tools/gen_params.py - do not edit. */
/**
 * @file azos_cbit_params.h
 * @brief Constants of the continuous built-in tests (azos_cbit.c): fault detail layout, watchdog
 *        and stack coverage counts, and the operands and known answers of the processor
 *        known-answer test.
 *
 * The known answers are exact: every operation of a check gives a result that is
 * representable without rounding, so a correct processor gives exactly these values (SCS
 * deviation D3 for the floating-point comparisons). Only azos_cbit.c includes this header.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/kernel_cbit.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-KERNEL-CBIT-001 azos_cbit_params.h shall define each parameter of
 *      params/kernel_cbit.ini with the value and type written there, and the compilation shall stop
 *      when an integer parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef AZOS_CBIT_PARAMS_H
#define AZOS_CBIT_PARAMS_H

#include "azos/azos_types.h"

/* ---- Fault details and coverage -------------------------------------------------------------- */

/**
 * Position of the RAM area index in the detail of an AZOS_FLT_CBIT_RAM record, bits.
 *
 * The area index (0 for the AZOS instance, 1 + region index for the regions) takes the top byte;
 * the byte offset the 24 bits below. Valid range 0 .. 31 bits. Source: definition: detail layout of
 * AZOS_FLT_CBIT_RAM in faults/kernel.ini (area x 2^24 + byte offset). Status: imported.
 */
#define AZOS_CBIT_RAM_AREA_SHIFT 24u

/**
 * Bits of the byte offset in the detail of an AZOS_FLT_CBIT_RAM record.
 *
 * The 24 bits below AZOS_CBIT_RAM_AREA_SHIFT: offsets up to 16 MiB per area. Source: definition:
 * detail layout of AZOS_FLT_CBIT_RAM in faults/kernel.ini. Status: imported.
 */
#define AZOS_CBIT_RAM_OFFSET_MASK 0x00FFFFFFu

/**
 * Watchdog services seen before the service interval is checked, count.
 *
 * The interval between the last two services exists only from the second service on. Valid range 2
 * .. 2 count. Source: definition: an interval needs two services. Status: imported.
 */
#define AZOS_CBIT_WDG_MIN_SERVICES 2u

/**
 * Guard words of the AZOS instance counted in the stack test coverage, count.
 *
 * The stack test checks every process's high-water mark and the two guard words at both ends of the
 * instance. Valid range 2 .. 2 count. Source: definition: struct azos guard_head and guard_tail
 * (azos.h). Status: imported.
 */
#define AZOS_CBIT_STACK_GUARDS 2u

/* ---- Processor known-answer test: operands --------------------------------------------------- */

/**
 * First 32-bit integer operand.
 *
 * Every nibble value 1 to 8 once, so that a stuck or swapped bit changes the results. Source:
 * design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_X 0x12345678u

/**
 * Second 32-bit integer operand.
 *
 * Nibbles 9 to 0 with the top bit set, so that additions carry out of bit 31. Source: design:
 * operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_Y 0x9ABCDEF0u

/**
 * Checkerboard word of the register check (odd bits set).
 *
 * Neighbouring bits differ: a short between two register bits shows. Source: design: operand
 * pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_CHECKER_A 0xAAAAAAAAu

/**
 * Checkerboard word of the register check (even bits set), complement of AZOS_KAT_CHECKER_A.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_CHECKER_B 0x55555555u

/**
 * Word whose first byte in memory shows the processor's byte order.
 *
 * Four different bytes: the lowest address holds 0x04 on a little-endian processor and 0x01 on a
 * big-endian one. Source: design: operand pattern of the processor known-answer test
 * (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_ORDER_WORD 0x01020304u

/**
 * Least significant byte of AZOS_KAT_ORDER_WORD (first in memory when little-endian).
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_ORDER_LSB 0x04u

/**
 * Most significant byte of AZOS_KAT_ORDER_WORD (first in memory when big-endian).
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_ORDER_MSB 0x01u

/**
 * Signed dividend.
 *
 * Odd and negative: the quotient and remainder show the truncation toward zero that C99 requires.
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_SN (-7)

/**
 * Signed divisor.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_SD 2

/**
 * First 64-bit operand.
 *
 * Every nibble value once across both halves. Source: design: operand pattern of the processor
 * known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_QA 0x0123456789ABCDEFuLL

/**
 * Second 64-bit operand, 2^64 - AZOS_KAT_QA.
 *
 * The sum is 2^64: the carry must ripple through all 64 bits to give 0. Source: design: operand
 * pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_QB 0xFEDCBA9876543211uLL

/**
 * First binary32 operand.
 *
 * Exact in binary32, and so are its sums, differences, products and quotients with AZOS_KAT_FB.
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_FA 1.5f

/**
 * Second binary32 operand.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_FB 2.25f

/**
 * First binary64 operand.
 *
 * Exact in binary64, and so are the results of check 13. Source: design: operand pattern of the
 * processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_DA 10.0

/**
 * Second binary64 operand.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_DB 4.0

/* ---- Processor known-answer test: shift counts and divisors ---------------------------------- */

/**
 * Short shift of check 4, bits.
 *
 * Valid range 1 .. 31 bits. Source: design: operand pattern of the processor known-answer test
 * (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_SHIFT_NIBBLE 4u

/**
 * Byte shift of check 4, bits.
 *
 * Valid range 1 .. 31 bits. Source: design: operand pattern of the processor known-answer test
 * (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_SHIFT_BYTE 8u

/**
 * Left rotation of check 5, bits.
 *
 * Not a multiple of 4 or 8, so that the rotation is not a nibble or byte move. Valid range 1 .. 31
 * bits. Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013).
 * Status: imported.
 */
#define AZOS_KAT_ROTATE 13u

/**
 * 64-bit right shift across the word boundary of check 10, bits.
 *
 * Valid range 33 .. 63 bits. Source: design: operand pattern of the processor known-answer test
 * (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_SHIFT_WIDE 36u

/**
 * 64-bit left shift of check 10, bits.
 *
 * Valid range 1 .. 31 bits. Source: design: operand pattern of the processor known-answer test
 * (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_SHIFT_MID 20u

/**
 * Divisor of checks 8 and 11.
 *
 * 2^32 - 1 is a multiple of 3: the quotient is exact. Source: design: operand pattern of the
 * processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_DIV3 3u

/**
 * Divisor of the remainder of check 8.
 *
 * 2^32 - 1 is not a multiple of 7: the remainder is not zero. Source: design: operand pattern of
 * the processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_MOD7 7u

/**
 * 2^32, divisor of the 64-bit remainder of check 11.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_POW2_32 0x100000000uLL

/**
 * Factor of the binary64 to integer conversion of check 13.
 *
 * 10 x 1.25 = 12.5: the conversion must truncate to 12. Source: design: operand pattern of the
 * processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_TRUNC_SCALE 1.25

/**
 * Factor that takes the smallest normal number into the denormal range (check 14).
 *
 * Halving is exact: the result is the largest power of two below AZOS_F32_MIN, a denormal. Source:
 * design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status: imported.
 */
#define AZOS_KAT_DENORMAL_SCALE 0.5f

/**
 * Inverse of AZOS_KAT_DENORMAL_SCALE: brings the denormal back to the smallest normal.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_DENORMAL_UNSCALE 2.0f

/**
 * binary64 counterpart of AZOS_KAT_DENORMAL_SCALE.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_DENORMAL_SCALE64 0.5

/**
 * binary64 counterpart of AZOS_KAT_DENORMAL_UNSCALE.
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_DENORMAL_UNSCALE64 2.0

/**
 * Factor that takes AZOS_F32_MAX to infinity (check 15).
 *
 * Source: design: operand pattern of the processor known-answer test (LLR-AZOS-CBT-013). Status:
 * imported.
 */
#define AZOS_KAT_OVERFLOW_SCALE 2.0f

/* ---- Processor known-answer test: known answers ---------------------------------------------- */

/**
 * AZOS_KAT_X + AZOS_KAT_Y modulo 2^32.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_PLUS_Y 0xACF13568u

/**
 * AZOS_KAT_Y - AZOS_KAT_X.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_Y_MINUS_X 0x88888878u

/**
 * AZOS_KAT_X AND AZOS_KAT_Y.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_AND_Y 0x12345670u

/**
 * AZOS_KAT_X OR AZOS_KAT_Y.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_OR_Y 0x9ABCDEF8u

/**
 * AZOS_KAT_X XOR AZOS_KAT_Y.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_XOR_Y 0x88888888u

/**
 * NOT AZOS_KAT_X.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_NOT_X 0xEDCBA987u

/**
 * One shifted to bit 31.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_U32_MSB 0x80000000u

/**
 * AZOS_KAT_X shifted left by AZOS_KAT_SHIFT_NIBBLE.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_SHL 0x23456780u

/**
 * AZOS_KAT_X shifted right by AZOS_KAT_SHIFT_BYTE.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_SHR 0x00123456u

/**
 * AZOS_KAT_X rotated left by AZOS_KAT_ROTATE.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_ROTL 0x8ACF0246u

/**
 * (2^32 - 1) x (2^32 - 1), the full 64-bit product.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_ONES_SQUARED 0xFFFFFFFE00000001uLL

/**
 * AZOS_KAT_X x AZOS_KAT_Y modulo 2^32.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_X_TIMES_Y 0x242D2080u

/**
 * (2^32 - 1) / AZOS_KAT_DIV3.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_ONES_DIV3 0x55555555u

/**
 * (2^32 - 1) modulo AZOS_KAT_MOD7.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_ONES_MOD7 3u

/**
 * AZOS_KAT_SN / AZOS_KAT_SD, truncated toward zero.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_SN_DIV_SD (-3)

/**
 * AZOS_KAT_SN % AZOS_KAT_SD (sign of the dividend).
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_SN_MOD_SD (-1)

/**
 * AZOS_KAT_QA shifted right by AZOS_KAT_SHIFT_WIDE.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_QA_SHR 0x123456uLL

/**
 * AZOS_KAT_QA shifted left by AZOS_KAT_SHIFT_MID modulo 2^64.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_QA_SHL 0x56789ABCDEF00000uLL

/**
 * (2^64 - 1) / (2^32 - 1).
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_U64_DIV_ONES 0x100000001uLL

/**
 * AZOS_KAT_QA modulo 2^32.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_QA_LOW 0x89ABCDEFuLL

/**
 * AZOS_KAT_FA x AZOS_KAT_FB.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_FA_TIMES_FB 3.375f

/**
 * AZOS_KAT_FA + AZOS_KAT_FB.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_FA_PLUS_FB 3.75f

/**
 * AZOS_KAT_FB - AZOS_KAT_FA.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_FB_MINUS_FA 0.75f

/**
 * AZOS_KAT_FB / AZOS_KAT_FA.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_FB_DIV_FA 1.5f

/**
 * AZOS_KAT_DA / AZOS_KAT_DB.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_DA_DIV_DB 2.5

/**
 * AZOS_KAT_DA x AZOS_KAT_DB.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_DA_TIMES_DB 40.0

/**
 * AZOS_KAT_DA - AZOS_KAT_DB.
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_DA_MINUS_DB 6.0

/**
 * AZOS_KAT_DA x AZOS_KAT_TRUNC_SCALE (12.5) converted to an integer (truncation).
 *
 * Source: definition: exact result of the operation, computed independently (Python, arbitrary
 * precision). Status: imported.
 */
#define AZOS_KAT_TRUNC_RESULT 12

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT((AZOS_CBIT_RAM_AREA_SHIFT) <= 31u, prm_AZOS_CBIT_RAM_AREA_SHIFT);
AZOS_STATIC_ASSERT(((AZOS_CBIT_WDG_MIN_SERVICES) >= 2u) && ((AZOS_CBIT_WDG_MIN_SERVICES) <= 2u), prm_AZOS_CBIT_WDG_MIN_SERVICES);
AZOS_STATIC_ASSERT(((AZOS_CBIT_STACK_GUARDS) >= 2u) && ((AZOS_CBIT_STACK_GUARDS) <= 2u), prm_AZOS_CBIT_STACK_GUARDS);
AZOS_STATIC_ASSERT(((AZOS_KAT_SHIFT_NIBBLE) >= 1u) && ((AZOS_KAT_SHIFT_NIBBLE) <= 31u), prm_AZOS_KAT_SHIFT_NIBBLE);
AZOS_STATIC_ASSERT(((AZOS_KAT_SHIFT_BYTE) >= 1u) && ((AZOS_KAT_SHIFT_BYTE) <= 31u), prm_AZOS_KAT_SHIFT_BYTE);
AZOS_STATIC_ASSERT(((AZOS_KAT_ROTATE) >= 1u) && ((AZOS_KAT_ROTATE) <= 31u), prm_AZOS_KAT_ROTATE);
AZOS_STATIC_ASSERT(((AZOS_KAT_SHIFT_WIDE) >= 33u) && ((AZOS_KAT_SHIFT_WIDE) <= 63u), prm_AZOS_KAT_SHIFT_WIDE);
AZOS_STATIC_ASSERT(((AZOS_KAT_SHIFT_MID) >= 1u) && ((AZOS_KAT_SHIFT_MID) <= 31u), prm_AZOS_KAT_SHIFT_MID);

#endif /* AZOS_CBIT_PARAMS_H */
