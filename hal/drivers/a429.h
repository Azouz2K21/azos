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

#include "azos/azos_types.h"

#ifdef __cplusplus
extern "C" {
#endif

azos_u8 a429_reverse8(azos_u8 b);
azos_u32 a429_word(azos_u8 label, azos_u8 sdi, azos_u32 data, azos_u8 ssm);
azos_u8 a429_label(azos_u32 w);
azos_u8 a429_sdi(azos_u32 w);
azos_u8 a429_ssm(azos_u32 w);
azos_bool a429_parity_ok(azos_u32 w);
azos_s32 a429_bnr_quantize(azos_f32 value, azos_f32 resolution, azos_u8 sig);
azos_u32 a429_bnr_bits(azos_s32 code, azos_u8 sig);
azos_s32 a429_bnr_code(azos_u32 w, azos_u8 sig);
azos_f32 a429_bnr_value(azos_u32 w, azos_u8 sig, azos_f32 resolution);
azos_u32 a429_field(azos_u32 w, azos_u8 lsb, azos_u8 width);
azos_u32 a429_bcd_bits(const azos_u8 *digits, azos_u8 n);
azos_bool a429_bcd_digits(azos_u32 w, azos_u8 n, azos_u8 *digits);

#ifdef __cplusplus
}
#endif

#endif /* HAL_A429_H */
