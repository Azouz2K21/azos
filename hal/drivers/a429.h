/**
 * @file a429.h
 * @brief ARINC 429 word encoding and decoding.
 *
 * A word is held as a 32-bit integer with ARINC bit n in integer bit n - 1, the order in which
 * the bits are transmitted (bit 1 first):
 *
 * | ARINC bits | Integer bits | Field |
 * |---|---|---|
 * | 1-8   | 0-7   | Label, sent most significant bit first, so it appears bit-reversed |
 * | 9-10  | 8-9   | Source/destination identifier (SDI), or data for 20-bit fields |
 * | 11-29 | 10-28 | Data; bit 29 is the sign of BNR data |
 * | 30-31 | 29-30 | Sign/status matrix (SSM) |
 * | 32    | 31    | Odd parity |
 *
 * BNR data of N significant bits occupy ARINC bits 29-N..28 with the sign in bit 29; a value is
 * code x resolution, the code a two's-complement integer of N + 1 bits. BCD data hold up to five
 * digits: the most significant in bits 27-29 (3 bits), then four of 4 bits down to bit 11.
 * Constants: bus_params.h (BP_A429_*). Requirements: HLR-HAL-020, HLR-HAL-021.
 */
#ifndef HAL_A429_H
#define HAL_A429_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint8_t a429_reverse8(uint8_t b);
uint32_t a429_word(uint8_t label, uint8_t sdi, uint32_t data, uint8_t ssm);
uint8_t a429_label(uint32_t w);
uint8_t a429_sdi(uint32_t w);
uint8_t a429_ssm(uint32_t w);
bool a429_parity_ok(uint32_t w);
int32_t a429_bnr_quantize(float value, float resolution, uint8_t sig);
uint32_t a429_bnr_bits(int32_t code, uint8_t sig);
int32_t a429_bnr_code(uint32_t w, uint8_t sig);
float a429_bnr_value(uint32_t w, uint8_t sig, float resolution);
uint32_t a429_field(uint32_t w, uint8_t lsb, uint8_t width);
uint32_t a429_bcd_bits(const uint8_t *digits, uint8_t n);
bool a429_bcd_digits(uint32_t w, uint8_t n, uint8_t *digits);

#ifdef __cplusplus
}
#endif

#endif /* HAL_A429_H */
