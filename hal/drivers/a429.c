/**
 * @file a429.c
 * @brief ARINC 429 word encoding and decoding. See a429.h.
 */
#include <math.h>
#include <stddef.h>

#include "a429.h"
#include "bus_params.h"

/**
 * @brief XOR of all the bits of a word.
 *
 * @llr LLR-HAL-A429-001 ones_odd shall return 1 when the word has an odd number of ones and 0
 *      otherwise.
 * @trace HLR-HAL-020
 */
static uint32_t ones_odd(uint32_t w)
{
    uint32_t p = w;
    uint32_t s;
    for (s = BP_WORD32_BITS / 2u; s > 0u; s = s / 2u) {
        p ^= p >> s;
    }
    return p & 1u;
}

/**
 * @brief Reverse the bit order of a byte.
 *
 * @llr LLR-HAL-A429-002 a429_reverse8 shall return the byte with bit i moved to bit 7 - i.
 * @trace HLR-HAL-020
 */
uint8_t a429_reverse8(uint8_t b)
{
    uint8_t r = 0u;
    uint8_t i;
    for (i = 0u; i < BP_BITS_PER_BYTE; i++) {
        if ((b & (uint8_t)(1u << i)) != 0u) {
            r = (uint8_t)(r | (uint8_t)(BP_BYTE_MSB >> i));
        }
    }
    return r;
}

/**
 * @brief Assemble a word.
 *
 * @llr LLR-HAL-A429-003 a429_word shall place the label bit-reversed in bits 0-7, the low two
 *      bits of the SDI in bits 8-9, OR in the data bits 8-28 given, place the low two bits of the
 *      SSM in bits 29-30 and set bit 31 so that the word has odd parity.
 * @trace HLR-HAL-020
 */
uint32_t a429_word(uint8_t label, uint8_t sdi, uint32_t data, uint8_t ssm)
{
    uint32_t w = (uint32_t)a429_reverse8(label);
    w |= ((uint32_t)sdi & BP_A429_SDI_MASK) << BP_A429_SDI_SHIFT;
    w |= data & BP_A429_DATA_MASK;
    w |= ((uint32_t)ssm & BP_A429_SSM_MASK) << BP_A429_SSM_SHIFT;
    if (ones_odd(w) == 0u) {
        w |= BP_A429_PARITY;
    }
    return w;
}

/**
 * @brief Label of a word.
 *
 * @llr LLR-HAL-A429-004 a429_label shall return bits 0-7 of the word bit-reversed (the label as
 *      written in octal).
 * @trace HLR-HAL-020
 */
uint8_t a429_label(uint32_t w)
{
    return a429_reverse8((uint8_t)(w & BP_A429_LABEL_MASK));
}

/**
 * @brief SDI of a word.
 *
 * @llr LLR-HAL-A429-005 a429_sdi shall return bits 8-9 of the word.
 * @trace HLR-HAL-020
 */
uint8_t a429_sdi(uint32_t w)
{
    return (uint8_t)((w >> BP_A429_SDI_SHIFT) & BP_A429_SDI_MASK);
}

/**
 * @brief SSM of a word.
 *
 * @llr LLR-HAL-A429-006 a429_ssm shall return bits 29-30 of the word.
 * @trace HLR-HAL-020
 */
uint8_t a429_ssm(uint32_t w)
{
    return (uint8_t)((w >> BP_A429_SSM_SHIFT) & BP_A429_SSM_MASK);
}

/**
 * @brief Parity check.
 *
 * @llr LLR-HAL-A429-007 a429_parity_ok shall return true when the 32 bits of the word hold an
 *      odd number of ones.
 * @trace HLR-HAL-021
 */
bool a429_parity_ok(uint32_t w)
{
    return ones_odd(w) == 1u;
}

/**
 * @brief Quantize a value to a BNR code.
 *
 * @llr LLR-HAL-A429-008 a429_bnr_quantize shall return value / resolution rounded to the
 *      nearest integer (halves away from zero), limited to -2^sig .. 2^sig - 1; it shall return 0
 *      for a value that is not a number, a resolution not above zero or sig above 20.
 * @trace HLR-HAL-020
 */
int32_t a429_bnr_quantize(float value, float resolution, uint8_t sig)
{
    int32_t code = 0;
    if ((sig <= BP_A429_SIG_MAX) && (resolution > 0.0f) && (value == value)) {
        float hi = (float)(((int32_t)1 << sig) - 1);
        float lo = -(float)((int32_t)1 << sig);
        float v = value / resolution;
        v = (v >= 0.0f) ? floorf(v + BP_HALF) : -floorf(BP_HALF - v);
        if (v > hi) {
            v = hi;
        }
        if (v < lo) {
            v = lo;
        }
        code = (int32_t)v;
    }
    return code;
}

/**
 * @brief Place a BNR code in the data field.
 *
 * @llr LLR-HAL-A429-009 a429_bnr_bits shall return the low sig + 1 bits of the code shifted so
 *      that its sign is in bit 28 (ARINC bit 29), or 0 for sig above 20.
 * @trace HLR-HAL-020
 */
uint32_t a429_bnr_bits(int32_t code, uint8_t sig)
{
    uint32_t f = 0u;
    if (sig <= BP_A429_SIG_MAX) {
        uint32_t mask = (1u << (sig + 1u)) - 1u;
        f = ((uint32_t)code & mask) << (BP_A429_SIGN_BIT - sig);
    }
    return f;
}

/**
 * @brief BNR code of a word.
 *
 * @llr LLR-HAL-A429-010 a429_bnr_code shall return the sig + 1 bits ending at bit 28 as a
 *      two's-complement integer, or 0 for sig above 20.
 * @trace HLR-HAL-020
 */
int32_t a429_bnr_code(uint32_t w, uint8_t sig)
{
    int32_t code = 0;
    if (sig <= BP_A429_SIG_MAX) {
        uint32_t mask = (1u << (sig + 1u)) - 1u;
        uint32_t raw = (w >> (BP_A429_SIGN_BIT - sig)) & mask;
        if ((raw & (1u << sig)) != 0u) {
            code = -(int32_t)((mask + 1u) - raw);
        } else {
            code = (int32_t)raw;
        }
    }
    return code;
}

/**
 * @brief BNR value of a word.
 *
 * @llr LLR-HAL-A429-011 a429_bnr_value shall return the BNR code of the word times the
 *      resolution.
 * @trace HLR-HAL-020
 */
float a429_bnr_value(uint32_t w, uint8_t sig, float resolution)
{
    return (float)a429_bnr_code(w, sig) * resolution;
}

/**
 * @brief Unsigned bit field of a word.
 *
 * @llr LLR-HAL-A429-012 a429_field shall return the width bits starting at integer bit lsb, or 0
 *      when the field does not lie within the 32 bits or is wider than 31 bits.
 * @trace HLR-HAL-020
 */
uint32_t a429_field(uint32_t w, uint8_t lsb, uint8_t width)
{
    uint32_t f = 0u;
    if ((width > 0u) && (width < BP_WORD32_BITS) && (((uint32_t)lsb + (uint32_t)width) <= BP_WORD32_BITS)) {
        f = (w >> lsb) & ((1u << width) - 1u);
    }
    return f;
}

/**
 * @brief Integer bit of a BCD digit.
 *
 * @llr LLR-HAL-A429-013 bcd_shift shall return 26 for digit 0 and 26 - 4 i for digit i.
 * @trace HLR-HAL-020
 */
static uint32_t bcd_shift(uint8_t i)
{
    return BP_A429_BCD_MSD_SHIFT - (BP_NIBBLE_BITS * (uint32_t)i);
}

/**
 * @brief Place BCD digits in the data field.
 *
 * @llr LLR-HAL-A429-014 a429_bcd_bits shall place digit 0 (the most significant, low 3 bits) in
 *      bits 26-28 and digits 1 to 4 (low 4 bits each) in bits 22-25, 18-21, 14-17 and 10-13, for
 *      the first n digits (at most 5), the remaining positions zero.
 * @trace HLR-HAL-020
 */
uint32_t a429_bcd_bits(const uint8_t *digits, uint8_t n)
{
    uint32_t f = 0u;
    uint8_t i;
    if (digits != NULL) {
        for (i = 0u; (i < n) && (i < BP_A429_BCD_DIGITS); i++) {
            uint32_t mask = (i == 0u) ? BP_A429_BCD_MSD_MASK : BP_A429_BCD_DIGIT_MASK;
            f |= ((uint32_t)digits[i] & mask) << bcd_shift(i);
        }
    }
    return f;
}

/**
 * @brief BCD digits of a word.
 *
 * @llr LLR-HAL-A429-015 a429_bcd_digits shall extract the first n digits (at most 5) from the
 *      positions of LLR-HAL-A429-014 and return false when a digit is above 9 or n is above 5.
 * @trace HLR-HAL-020, HLR-HAL-021
 */
bool a429_bcd_digits(uint32_t w, uint8_t n, uint8_t *digits)
{
    bool ok = (digits != NULL) && (n <= BP_A429_BCD_DIGITS);
    uint8_t i;
    for (i = 0u; ok && (i < n); i++) {
        uint32_t mask = (i == 0u) ? BP_A429_BCD_MSD_MASK : BP_A429_BCD_DIGIT_MASK;
        uint8_t d = (uint8_t)((w >> bcd_shift(i)) & mask);
        digits[i] = d;
        if (d > BP_A429_BCD_MAX_DIGIT) {
            ok = false;
        }
    }
    return ok;
}
