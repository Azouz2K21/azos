/* GENERATED from params/fcs_bit.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_bit_params.h
 * @brief Steps, times, test patterns and limits of the power-up and initiated BIT of partition P2
 *        (fcs_bit.c).
 *
 * The values were the hand-written constants of fcs_bit.c. The tests are described in
 * docs/design/control-law-design.md section 7 (7.1 power-up BIT, 7.3 initiated BIT). Frame counts
 * are full-rate frames (160 Hz) through FCS_FRAMES().
 *
 * Domain: airborne, DAL B. Every value, its unit, range and source is defined in params/fcs_bit.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-BIT-001 fcs_bit_params.h shall define each parameter of params/fcs_bit.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_BIT_PARAMS_H
#define FCS_BIT_PARAMS_H

#include "fcs_act_params.h"
#include "fcs_core_params.h"
#include "hal.h"
#include "azos/azos_types.h"

/* ---- Power-up BIT ---------------------------------------------------------------------------- */

/**
 * Frames each power-up BIT step takes (120 ms), frames.
 *
 * Within the 16-bit step timer (fcs_p2_t::pbit_timer). Valid range 1 .. 65535 frames. Source:
 * design: docs/design/control-law-design.md section 7.1. Status: imported.
 */
#define FCS_BIT_PBIT_STEP_FRAMES FCS_FRAMES(120u)

/**
 * Frames to wait at power-up for the CCDL links to the other lanes, then for the own sensors to be
 * valid (3 s each), frames.
 *
 * Within the 16-bit step timer (fcs_p2_t::pbit_timer). Valid range 1 .. 65535 frames. Source:
 * design: docs/design/control-law-design.md section 7.1. Status: imported.
 */
#define FCS_BIT_PBIT_WAIT_FRAMES FCS_FRAMES(3000u)

/**
 * Link bits of msg_fcs_status_t::ccdl_ok (one per lane) when the CCDL links to all lanes are up.
 *
 * One bit per lane, lane 0 in bit 0. Valid range 1 .. 255. Source: definition. Status: imported.
 */
#define FCS_BIT_CCDL_ALL ((1u << HAL_LANES) - 1u)

/**
 * NVM address of the power-up BIT test word: the last 8 bytes of the NVM, bytes.
 *
 * After the AZOS fault-log window (FCS_NVM_AZOS_LOG_ADDR); the test writes one 32-bit word, which
 * must fit in the NVM. Valid range 0 .. 8188 bytes. Source: design: NVM map in fcs_lane.h and
 * fcs_core_params.h. Status: imported.
 */
#define FCS_BIT_NVM_TEST_ADDR (HAL_NVM_SIZE - 8u)

/**
 * First pattern of the NVM write and read-back test; the second is its complement.
 *
 * With its complement every bit of the test word is written as 0 and as 1, with mixed neighbours
 * (LLR-FCS-BIT-006). Source: definition. Status: imported.
 */
#define FCS_BIT_NVM_PATTERN 0xA5C30F96u

/* ---- Processor known-answer test ------------------------------------------------------------- */

/**
 * CRC-32 of the ASCII string "123456789" (the check value of the algorithm).
 *
 * Known answer of azos_crc32 (CRC-32/ISO-HDLC, the same as hal/drivers/crc.h). Source: standard:
 * CRC-32/ISO-HDLC check value (ISO/IEC 13239). Status: imported.
 */
#define FCS_BIT_KAT_CRC_CHECK 0xCBF43926u

/**
 * Operand of the exclusive-or and shift tests.
 *
 * Alternating bit pairs, so that a stuck or swapped bit changes the results. Source: definition.
 * Status: imported.
 */
#define FCS_BIT_KAT_WORD 0x5A5A5A5Au

/**
 * Known answer of FCS_BIT_KAT_WORD exclusive-or all ones.
 *
 * Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_WORD_INV 0xA5A5A5A5u

/**
 * Shift of the shift tests, bits.
 *
 * Valid range 1 .. 31 bits. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_SHIFT 4u

/**
 * Known answer of FCS_BIT_KAT_WORD shifted right by FCS_BIT_KAT_SHIFT.
 *
 * Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_WORD_SHR 0x05A5A5A5u

/**
 * Known answer of FCS_BIT_KAT_WORD shifted left by FCS_BIT_KAT_SHIFT (32 bits).
 *
 * Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_WORD_SHL 0xA5A5A5A0u

/**
 * First factor of the multiply and divide tests.
 *
 * Valid range 1 .. 65535. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_MUL_A 12345u

/**
 * Second factor of the multiply and divide tests.
 *
 * Valid range 1 .. 65535. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_MUL_B 6789u

/**
 * Known answer of FCS_BIT_KAT_MUL_A times FCS_BIT_KAT_MUL_B.
 *
 * Written as a number, so the processor result is compared with a value computed independently.
 * Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_PRODUCT 83810205u

/**
 * Operand of the single-precision tests.
 *
 * Exact in binary floating point, as are all results of the test. Valid range 1.5 .. 1.5. Source:
 * definition. Status: imported.
 */
#define FCS_BIT_KAT_F 1.5f

/**
 * Factor of the single-precision multiply test.
 *
 * Valid range 2.0 .. 2.0. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_F_MUL 2.0f

/**
 * Known answer of FCS_BIT_KAT_F times FCS_BIT_KAT_F_MUL.
 *
 * Valid range 3.0 .. 3.0. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_F_PRODUCT 3.0f

/**
 * Addend of the single-precision divide test, 1 / (FCS_BIT_KAT_F + FCS_BIT_KAT_F_ADD).
 *
 * Valid range 2.5 .. 2.5. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_F_ADD 2.5f

/**
 * Known answer of 1 / (FCS_BIT_KAT_F + FCS_BIT_KAT_F_ADD).
 *
 * Valid range 0.25 .. 0.25. Source: definition. Status: imported.
 */
#define FCS_BIT_KAT_F_RECIP 0.25f

/* ---- Initiated BIT --------------------------------------------------------------------------- */

/**
 * Hydraulic pressure a system must reach in the IBIT pressure step, bar.
 *
 * Well above the 100 bar below which a system is low (hydraulic monitor) and the bypass monitor
 * (FCS_ACT_BYPASS_BAR). Valid range 0 .. 350 bar. Source: design: docs/design/control-law-design.md
 * section 7.3. Status: imported.
 */
#define FCS_BIT_IBIT_PRESS_BAR 150.0f

/**
 * Time allowed for the IBIT pressure step (3 s), frames.
 *
 * Within the 16-bit step timer (fcs_p2_t::ibit_timer). Valid range 1 .. 65535 frames. Source:
 * design: docs/design/control-law-design.md section 7.3. Status: imported.
 */
#define FCS_BIT_IBIT_PRESS_FRAMES FCS_FRAMES(3000u)

/**
 * Positions of each servo in the IBIT stroke test (FCS_BIT_IBIT_STROKE_POS), count.
 *
 * Valid range 1 .. 255 count. Source: design: docs/design/control-law-design.md section 7.3.
 * Status: imported.
 */
#define FCS_BIT_IBIT_STROKE_N 3u

/**
 * Positions of the IBIT stroke test, normalised (+0.5, -0.5, then back to neutral).
 *
 * Half the stroke each way, so a jam or a slow servo is found without reaching the end stops. Valid
 * range -1 .. 1. Source: design: docs/design/control-law-design.md section 7.3. Status: imported.
 */
#define FCS_BIT_IBIT_STROKE_POS { 0.5f, -0.5f, 0.0f }

/**
 * Frames each servo position is held in the IBIT stroke test (1.2 s), frames.
 *
 * Longer than the travel from the parked position; 0.6 s failed a healthy aircraft. Valid range 1
 * .. 65535 frames. Source: design: docs/design/control-law-design.md section 7.3. Status: imported.
 */
#define FCS_BIT_IBIT_STROKE_FRAMES FCS_FRAMES(1200u)

/**
 * Servo position tolerance of the IBIT stroke test, normalised.
 *
 * Valid range 0 .. 1. Source: design: docs/design/control-law-design.md section 7.3. Status:
 * imported.
 */
#define FCS_BIT_IBIT_STROKE_TOL 0.1f

/**
 * Frames the engage relay is commanded open in the IBIT engage step (0.3 s), frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: docs/design/control-law-design.md section 7.3.
 * Status: imported.
 */
#define FCS_BIT_IBIT_OPEN_FRAMES FCS_FRAMES(300u)

/**
 * Frames from the start of the IBIT engage step to the check that the relay is closed again (1.8
 * s), frames.
 *
 * Valid range 1 .. 65535 frames. Source: design: docs/design/control-law-design.md section 7.3.
 * Status: imported.
 */
#define FCS_BIT_IBIT_CLOSED_FRAMES FCS_FRAMES(1800u)

/* ---- Initiated BIT progress shown to the crew ------------------------------------------------ */

/**
 * IBIT progress during the pressure step, %.
 *
 * Display only. Valid range 0 .. 100 %. Source: definition. Status: imported.
 */
#define FCS_BIT_PROG_PRESSURE 5u

/**
 * IBIT progress at the start of the stroke step, %.
 *
 * Display only. Valid range 0 .. 100 %. Source: definition. Status: imported.
 */
#define FCS_BIT_PROG_STROKE 10u

/**
 * IBIT progress added over the stroke step, %.
 *
 * The stroke step ends where the channel step starts (FCS_ACT_IBIT_PROGRESS). Valid range 0 .. 100
 * %. Source: definition. Status: imported.
 */
#define FCS_BIT_PROG_STROKE_SPAN (FCS_ACT_IBIT_PROGRESS - FCS_BIT_PROG_STROKE)

/**
 * IBIT progress during the engage step, %.
 *
 * Display only. Valid range 0 .. 100 %. Source: definition. Status: imported.
 */
#define FCS_BIT_PROG_ENGAGE 85u

/**
 * IBIT progress during the memory step, %.
 *
 * Display only. Valid range 0 .. 100 %. Source: definition. Status: imported.
 */
#define FCS_BIT_PROG_MEMORY 95u

/**
 * IBIT progress at the end, passed or failed, %.
 *
 * Valid range 100 .. 100 %. Source: definition. Status: imported.
 */
#define FCS_BIT_PROG_DONE 100u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FCS_BIT_PBIT_STEP_FRAMES) >= 1u) && ((FCS_BIT_PBIT_STEP_FRAMES) <= 65535u), prm_FCS_BIT_PBIT_STEP_FRAMES);
AZOS_STATIC_ASSERT(((FCS_BIT_PBIT_WAIT_FRAMES) >= 1u) && ((FCS_BIT_PBIT_WAIT_FRAMES) <= 65535u), prm_FCS_BIT_PBIT_WAIT_FRAMES);
AZOS_STATIC_ASSERT(((FCS_BIT_CCDL_ALL) >= 1u) && ((FCS_BIT_CCDL_ALL) <= 255u), prm_FCS_BIT_CCDL_ALL);
AZOS_STATIC_ASSERT((FCS_BIT_NVM_TEST_ADDR) <= 8188u, prm_FCS_BIT_NVM_TEST_ADDR);
AZOS_STATIC_ASSERT(((FCS_BIT_KAT_SHIFT) >= 1u) && ((FCS_BIT_KAT_SHIFT) <= 31u), prm_FCS_BIT_KAT_SHIFT);
AZOS_STATIC_ASSERT(((FCS_BIT_KAT_MUL_A) >= 1u) && ((FCS_BIT_KAT_MUL_A) <= 65535u), prm_FCS_BIT_KAT_MUL_A);
AZOS_STATIC_ASSERT(((FCS_BIT_KAT_MUL_B) >= 1u) && ((FCS_BIT_KAT_MUL_B) <= 65535u), prm_FCS_BIT_KAT_MUL_B);
AZOS_STATIC_ASSERT(((FCS_BIT_IBIT_PRESS_FRAMES) >= 1u) && ((FCS_BIT_IBIT_PRESS_FRAMES) <= 65535u), prm_FCS_BIT_IBIT_PRESS_FRAMES);
AZOS_STATIC_ASSERT(((FCS_BIT_IBIT_STROKE_N) >= 1u) && ((FCS_BIT_IBIT_STROKE_N) <= 255u), prm_FCS_BIT_IBIT_STROKE_N);
AZOS_STATIC_ASSERT(((FCS_BIT_IBIT_STROKE_FRAMES) >= 1u) && ((FCS_BIT_IBIT_STROKE_FRAMES) <= 65535u), prm_FCS_BIT_IBIT_STROKE_FRAMES);
AZOS_STATIC_ASSERT(((FCS_BIT_IBIT_OPEN_FRAMES) >= 1u) && ((FCS_BIT_IBIT_OPEN_FRAMES) <= 65535u), prm_FCS_BIT_IBIT_OPEN_FRAMES);
AZOS_STATIC_ASSERT(((FCS_BIT_IBIT_CLOSED_FRAMES) >= 1u) && ((FCS_BIT_IBIT_CLOSED_FRAMES) <= 65535u), prm_FCS_BIT_IBIT_CLOSED_FRAMES);
AZOS_STATIC_ASSERT((FCS_BIT_PROG_PRESSURE) <= 100u, prm_FCS_BIT_PROG_PRESSURE);
AZOS_STATIC_ASSERT((FCS_BIT_PROG_STROKE) <= 100u, prm_FCS_BIT_PROG_STROKE);
AZOS_STATIC_ASSERT((FCS_BIT_PROG_STROKE_SPAN) <= 100u, prm_FCS_BIT_PROG_STROKE_SPAN);
AZOS_STATIC_ASSERT((FCS_BIT_PROG_ENGAGE) <= 100u, prm_FCS_BIT_PROG_ENGAGE);
AZOS_STATIC_ASSERT((FCS_BIT_PROG_MEMORY) <= 100u, prm_FCS_BIT_PROG_MEMORY);
AZOS_STATIC_ASSERT(((FCS_BIT_PROG_DONE) >= 100u) && ((FCS_BIT_PROG_DONE) <= 100u), prm_FCS_BIT_PROG_DONE);

/* ---- Consistency checks ---------------------------------------------------------------------- */

#if ((FCS_BIT_KAT_WORD ^ 0xFFFFFFFFu) != FCS_BIT_KAT_WORD_INV) || ((FCS_BIT_KAT_WORD >> FCS_BIT_KAT_SHIFT) != FCS_BIT_KAT_WORD_SHR) || (((FCS_BIT_KAT_WORD << FCS_BIT_KAT_SHIFT) & 0xFFFFFFFFu) != FCS_BIT_KAT_WORD_SHL) || ((FCS_BIT_KAT_MUL_A * FCS_BIT_KAT_MUL_B) != FCS_BIT_KAT_PRODUCT)
#error "the known answers of the processor test do not match their operands"
#endif

#endif /* FCS_BIT_PARAMS_H */
