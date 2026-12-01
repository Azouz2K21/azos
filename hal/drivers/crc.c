/**
 * @file crc.c
 * @brief Cyclic redundancy checks used by the avionics data buses. See crc.h.
 */
#include <stddef.h>

#include "bus_params.h"
#include "crc.h"

/** CRC-32 (reflected polynomial 0xEDB88320) of each value of a 4-bit nibble. */
static const azos_u32 k_crc32_nibble[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

/**
 * @brief Advance a CRC-8/SAE-J1850 register over some bytes.
 *
 * @llr LLR-HAL-CRC-001 hal_crc8_j1850_update shall shift each byte, most significant bit first,
 *      through the 8-bit register given, with polynomial 0x1D, and return the register without
 *      any final XOR; a NULL pointer shall leave the register unchanged.
 * @trace HLR-HAL-034, HLR-HAL-023
 */
azos_u8 hal_crc8_j1850_update(azos_u8 reg, const azos_u8 *data, azos_u32 len)
{
    azos_u8 c = reg;
    azos_u32 i;
    if (data != NULL) {
        for (i = 0u; i < len; i++) {
            azos_u8 b;
            c = (azos_u8)(c ^ data[i]);
            for (b = 0u; b < BP_BITS_PER_BYTE; b++) {
                c = ((c & BP_BYTE_MSB) != 0u) ? (azos_u8)((azos_u8)(c << 1) ^ BP_CRC8_POLY) : (azos_u8)(c << 1);
            }
        }
    }
    return c;
}

/**
 * @brief CRC-8/SAE-J1850 of a block.
 *
 * @llr LLR-HAL-CRC-002 hal_crc8_j1850 shall return the CRC-8/SAE-J1850 (initial value 0xFF,
 *      final XOR 0xFF) of the bytes, so that the CRC of "123456789" is 0x4B.
 * @trace HLR-HAL-034, HLR-HAL-023
 */
azos_u8 hal_crc8_j1850(const azos_u8 *data, azos_u32 len)
{
    return (azos_u8)(hal_crc8_j1850_update(BP_CRC8_INIT, data, len) ^ BP_CRC8_XOROUT);
}

/**
 * @brief Shift one bit into a CRC-15/CAN register.
 *
 * @llr LLR-HAL-CRC-003 crc15_bit shall shift the register left by one within 15 bits and XOR
 *      the polynomial 0x4599 when the input bit differs from the bit shifted out.
 * @trace HLR-HAL-034, HLR-HAL-022
 */
static azos_u16 crc15_bit(azos_u16 c, azos_u16 in)
{
    azos_u16 top = (azos_u16)((c >> BP_CRC15_TOP) & 1u);
    azos_u16 r = (azos_u16)((azos_u16)(c << 1) & BP_CRC15_MASK);
    if ((in ^ top) != 0u) {
        r = (azos_u16)(r ^ BP_CRC15_POLY);
    }
    return r;
}

/**
 * @brief CRC-15/CAN of a bit sequence.
 *
 * @llr LLR-HAL-CRC-004 hal_crc15_can_bits shall shift the bits given (one per byte, any
 *      non-zero byte a one) through a 15-bit register starting at zero, as the CAN protocol
 *      computes its CRC sequence, and return the register.
 * @trace HLR-HAL-034, HLR-HAL-022
 */
azos_u16 hal_crc15_can_bits(const azos_u8 *bits, azos_u32 nbits)
{
    azos_u16 c = 0u;
    azos_u32 i;
    if (bits != NULL) {
        for (i = 0u; i < nbits; i++) {
            c = crc15_bit(c, (bits[i] != 0u) ? 1u : 0u);
        }
    }
    return c;
}

/**
 * @brief CRC-15/CAN of a byte string (most significant bit of each byte first).
 *
 * @llr LLR-HAL-CRC-005 hal_crc15_can shall return the CRC-15/CAN of the bits of the bytes taken
 *      most significant bit first, so that the CRC of "123456789" is 0x059E.
 * @trace HLR-HAL-034, HLR-HAL-022
 */
azos_u16 hal_crc15_can(const azos_u8 *data, azos_u32 len)
{
    azos_u16 c = 0u;
    azos_u32 i;
    if (data != NULL) {
        for (i = 0u; i < len; i++) {
            azos_u8 b;
            for (b = 0u; b < BP_BITS_PER_BYTE; b++) {
                c = crc15_bit(c, (azos_u16)((azos_u16)(data[i] >> ((BP_BITS_PER_BYTE - 1u) - b)) & 1u));
            }
        }
    }
    return c;
}

/**
 * @brief CRC-16/CCITT-FALSE of a block.
 *
 * @llr LLR-HAL-CRC-006 hal_crc16_ccitt shall return the CRC-16/CCITT-FALSE (polynomial 0x1021,
 *      initial value 0xFFFF, not reflected, no final XOR) of the bytes, so that the CRC of
 *      "123456789" is 0x29B1; a NULL pointer shall give 0xFFFF.
 * @trace HLR-HAL-034, HLR-HAL-027
 */
azos_u16 hal_crc16_ccitt(const azos_u8 *data, azos_u32 len)
{
    azos_u16 c = BP_CRC16_INIT;
    azos_u32 i;
    if (data != NULL) {
        for (i = 0u; i < len; i++) {
            azos_u8 b;
            c = (azos_u16)(c ^ (azos_u16)((azos_u16)data[i] << BP_BITS_PER_BYTE));
            for (b = 0u; b < BP_BITS_PER_BYTE; b++) {
                c = ((c & BP_CRC16_TOP) != 0u) ? (azos_u16)((azos_u16)(c << 1) ^ BP_CRC16_POLY) : (azos_u16)(c << 1);
            }
        }
    }
    return c;
}

/**
 * @brief Continue a CRC-32 over more bytes.
 *
 * @llr LLR-HAL-CRC-007 hal_crc32_update shall continue the CRC-32 (ISO-HDLC: reflected
 *      polynomial 0xEDB88320, initial value and final XOR 0xFFFFFFFF) given over the bytes, four
 *      bits at a time from a table, so that hal_crc32_update(0, "123456789", 9) is 0xCBF43926
 *      and two calls over consecutive parts equal one call over the whole; a NULL pointer shall
 *      return the CRC given.
 * @trace HLR-HAL-034, HLR-HAL-025
 */
azos_u32 hal_crc32_update(azos_u32 crc, const azos_u8 *data, azos_u32 len)
{
    azos_u32 c = crc;
    azos_u32 i;
    if (data != NULL) {
        c = ~c;
        for (i = 0u; i < len; i++) {
            c = (c >> BP_NIBBLE_BITS) ^ k_crc32_nibble[(c ^ (azos_u32)data[i]) & BP_NIBBLE_MASK];
            c = (c >> BP_NIBBLE_BITS) ^
                k_crc32_nibble[(c ^ ((azos_u32)data[i] >> BP_NIBBLE_BITS)) & BP_NIBBLE_MASK];
        }
        c = ~c;
    }
    return c;
}

/**
 * @brief CRC-32 of a block.
 *
 * @llr LLR-HAL-CRC-008 hal_crc32 shall return hal_crc32_update(0, data, len).
 * @trace HLR-HAL-034, HLR-HAL-025
 */
azos_u32 hal_crc32(const azos_u8 *data, azos_u32 len)
{
    return hal_crc32_update(0u, data, len);
}
