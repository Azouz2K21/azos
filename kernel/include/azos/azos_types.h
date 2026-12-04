/**
 * @file azos_types.h
 * @brief Project types of AZOS (MISRA C:2012 Directive 4.6), their limits, compile-time checks
 *        of their size and signedness, and byte-order helpers.
 *
 * AZOS code names no built-in C type. Every integer, floating-point, Boolean, character and
 * size is one of the types below. They are mapped onto the compiler's types in one place, the
 * processor port's azos_port_types.h (for the host: ports/host/azos_port_types.h), which the
 * build selects through the include path. Porting AZOS to another processor changes that file
 * only; the checks at the end of this header stop a build whose mapping is wrong.
 *
 * | Type        | Meaning                                    | Limits                       |
 * |-------------|--------------------------------------------|------------------------------|
 * | azos_u8     | unsigned 8-bit integer                     | 0 .. AZOS_U8_MAX             |
 * | azos_u16    | unsigned 16-bit integer                    | 0 .. AZOS_U16_MAX            |
 * | azos_u32    | unsigned 32-bit integer                    | 0 .. AZOS_U32_MAX            |
 * | azos_u64    | unsigned 64-bit integer                    | 0 .. AZOS_U64_MAX            |
 * | azos_s8     | signed 8-bit integer (two's complement)    | AZOS_S8_MIN .. AZOS_S8_MAX   |
 * | azos_s16    | signed 16-bit integer                      | AZOS_S16_MIN .. AZOS_S16_MAX |
 * | azos_s32    | signed 32-bit integer                      | AZOS_S32_MIN .. AZOS_S32_MAX |
 * | azos_s64    | signed 64-bit integer                      | AZOS_S64_MIN .. AZOS_S64_MAX |
 * | azos_f32    | IEEE 754 binary32                          | AZOS_F32_MAX, AZOS_F32_EPS   |
 * | azos_f64    | IEEE 754 binary64                          | AZOS_F64_MAX, AZOS_F64_EPS   |
 * | azos_bool   | Boolean, values AZOS_TRUE and AZOS_FALSE   |                              |
 * | azos_char   | character of text (names, messages)        |                              |
 * | azos_size   | object size and array index                | unsigned                     |
 * | azos_uptr   | unsigned integer holding an object address | AZOS_PTR_BYTES bytes         |
 *
 * The byte-order helpers encode and decode values byte by byte, so bus messages and
 * non-volatile records have the same layout on every processor whatever its byte order
 * (AZOS_ENDIAN).
 */
#ifndef AZOS_TYPES_H
#define AZOS_TYPES_H

#include <stddef.h> /* NULL */

#include "azos_port_types.h"

typedef azos_port_u8 azos_u8;     /**< Unsigned 8-bit integer. */
typedef azos_port_u16 azos_u16;   /**< Unsigned 16-bit integer. */
typedef azos_port_u32 azos_u32;   /**< Unsigned 32-bit integer. */
typedef azos_port_u64 azos_u64;   /**< Unsigned 64-bit integer. */
typedef azos_port_s8 azos_s8;     /**< Signed 8-bit integer. */
typedef azos_port_s16 azos_s16;   /**< Signed 16-bit integer. */
typedef azos_port_s32 azos_s32;   /**< Signed 32-bit integer. */
typedef azos_port_s64 azos_s64;   /**< Signed 64-bit integer. */
typedef azos_port_f32 azos_f32;   /**< IEEE 754 binary32. */
typedef azos_port_f64 azos_f64;   /**< IEEE 754 binary64. */
typedef azos_port_bool azos_bool; /**< Boolean. */
typedef azos_port_char azos_char; /**< Character of text. */
typedef azos_port_size azos_size; /**< Object size and array index. */
typedef azos_port_uptr azos_uptr; /**< Unsigned integer holding an object address. */

/** Boolean values. */
#define AZOS_TRUE ((azos_bool)1)
#define AZOS_FALSE ((azos_bool)0)

/** Integer limits. */
#define AZOS_U8_MAX 0xFFu
#define AZOS_U16_MAX 0xFFFFu
#define AZOS_U32_MAX 0xFFFFFFFFu
#define AZOS_U64_MAX 0xFFFFFFFFFFFFFFFFu
#define AZOS_S8_MAX 127
#define AZOS_S8_MIN (-127 - 1)
#define AZOS_S16_MAX 32767
#define AZOS_S16_MIN (-32767 - 1)
#define AZOS_S32_MAX 2147483647
#define AZOS_S32_MIN (-2147483647 - 1)
#define AZOS_S64_MAX 9223372036854775807
#define AZOS_S64_MIN (-9223372036854775807 - 1)

/** Bits of each unsigned integer type (shift counts, bit masks, byte assembly). */
#define AZOS_U8_BITS 8u
#define AZOS_U16_BITS 16u
#define AZOS_U32_BITS 32u
#define AZOS_U64_BITS 64u

/**
 * Floating-point limits: largest finite value, smallest normal value and the difference between
 * 1 and the next value.
 */
#define AZOS_F32_MAX 3.40282347e+38f
#define AZOS_F32_MIN 1.17549435e-38f
#define AZOS_F32_EPS 1.19209290e-7f
#define AZOS_F64_MAX 1.7976931348623157e+308
#define AZOS_F64_MIN 2.2250738585072014e-308
#define AZOS_F64_EPS 2.2204460492503131e-16

/** Bytes of an object address. */
#define AZOS_PTR_BYTES AZOS_PORT_PTR_BYTES

/** Byte orders, and the processor's (from the port). */
#define AZOS_LITTLE_ENDIAN AZOS_PORT_LITTLE
#define AZOS_BIG_ENDIAN AZOS_PORT_BIG
#define AZOS_ENDIAN AZOS_PORT_ENDIAN

#if (AZOS_ENDIAN != AZOS_LITTLE_ENDIAN) && (AZOS_ENDIAN != AZOS_BIG_ENDIAN)
#error "azos_port_types.h: AZOS_PORT_ENDIAN must be AZOS_PORT_LITTLE or AZOS_PORT_BIG"
#endif

/**
 * Compile-time check (C99 has no static_assert): an array type of negative size when the
 * constant condition is false stops the build.
 */
#define AZOS_STATIC_ASSERT(cond, name) typedef azos_char azos_static_assert_##name[(cond) ? 1 : -1]

AZOS_STATIC_ASSERT(sizeof(azos_u8) == 1u, u8_size);
AZOS_STATIC_ASSERT(sizeof(azos_u16) == 2u, u16_size);
AZOS_STATIC_ASSERT(sizeof(azos_u32) == 4u, u32_size);
AZOS_STATIC_ASSERT(sizeof(azos_u64) == 8u, u64_size);
AZOS_STATIC_ASSERT(sizeof(azos_s8) == 1u, s8_size);
AZOS_STATIC_ASSERT(sizeof(azos_s16) == 2u, s16_size);
AZOS_STATIC_ASSERT(sizeof(azos_s32) == 4u, s32_size);
AZOS_STATIC_ASSERT(sizeof(azos_s64) == 8u, s64_size);
AZOS_STATIC_ASSERT(sizeof(azos_f32) == 4u, f32_size);
AZOS_STATIC_ASSERT(sizeof(azos_f64) == 8u, f64_size);
AZOS_STATIC_ASSERT(sizeof(azos_char) == 1u, char_size);
AZOS_STATIC_ASSERT(sizeof(azos_uptr) == AZOS_PTR_BYTES, uptr_size);
AZOS_STATIC_ASSERT(sizeof(void *) <= sizeof(azos_uptr), uptr_holds_pointer);
AZOS_STATIC_ASSERT(sizeof(azos_size) >= 4u, size_size);
AZOS_STATIC_ASSERT((azos_u8)(-1) > (azos_u8)0, u8_unsigned);
AZOS_STATIC_ASSERT((azos_u16)(-1) > (azos_u16)0, u16_unsigned);
AZOS_STATIC_ASSERT((azos_u32)(-1) > (azos_u32)0, u32_unsigned);
AZOS_STATIC_ASSERT((azos_u64)(-1) > (azos_u64)0, u64_unsigned);
AZOS_STATIC_ASSERT((azos_size)(-1) > (azos_size)0, size_unsigned);
AZOS_STATIC_ASSERT((azos_uptr)(-1) > (azos_uptr)0, uptr_unsigned);
AZOS_STATIC_ASSERT((azos_s8)(-1) < (azos_s8)0, s8_signed);
AZOS_STATIC_ASSERT((azos_s16)(-1) < (azos_s16)0, s16_signed);
AZOS_STATIC_ASSERT((azos_s32)(-1) < (azos_s32)0, s32_signed);
AZOS_STATIC_ASSERT((azos_s64)(-1) < (azos_s64)0, s64_signed);
AZOS_STATIC_ASSERT((azos_u32)AZOS_U32_MAX == (azos_u32)(-1), u32_max);
AZOS_STATIC_ASSERT((azos_u64)AZOS_U64_MAX == (azos_u64)(-1), u64_max);
AZOS_STATIC_ASSERT((azos_bool)2 == AZOS_TRUE, bool_normalises);
AZOS_STATIC_ASSERT(((azos_u8)AZOS_U8_MAX >> (AZOS_U8_BITS - 1u)) == 1u, u8_bits);
AZOS_STATIC_ASSERT(((azos_u16)AZOS_U16_MAX >> (AZOS_U16_BITS - 1u)) == 1u, u16_bits);
AZOS_STATIC_ASSERT(((azos_u32)AZOS_U32_MAX >> (AZOS_U32_BITS - 1u)) == 1u, u32_bits);
AZOS_STATIC_ASSERT(((azos_u64)AZOS_U64_MAX >> (AZOS_U64_BITS - 1u)) == 1u, u64_bits);

/* ---- Conversion helper -------------------------------------------------------------------- */

/**
 * @brief Signed value of the two's complement bit pattern of a 32-bit unsigned value.
 *
 * @llr LLR-AZOS-TYP-013 azos_u32_to_s32 shall return its argument when it is at most
 *      AZOS_S32_MAX and otherwise the argument minus 2^32, without relying on the
 *      implementation-defined conversion of an out-of-range value to a signed type.
 * @trace HLR-AZOS-054
 */
static inline azos_s32 azos_u32_to_s32(azos_u32 v)
{
    azos_s32 r;
    if (v <= (azos_u32)AZOS_S32_MAX) {
        r = (azos_s32)v;
    } else {
        r = -(azos_s32)(~v) - 1;
    }
    return r;
}

/* ---- Byte-order helpers ------------------------------------------------------------------- */

/**
 * @brief Load a 16-bit value stored least significant byte first.
 *
 * @llr LLR-AZOS-TYP-001 azos_load_le16, azos_load_le32 and azos_load_le64 shall assemble the
 *      value from 2, 4 or 8 bytes with the byte at the lowest address as the least significant,
 *      whatever the processor's byte order.
 * @trace HLR-AZOS-053
 */
static inline azos_u16 azos_load_le16(const azos_u8 *p)
{
    return (azos_u16)((azos_u16)p[0] | (azos_u16)((azos_u16)p[1] << 8u));
}

/**
 * @brief Load a 16-bit value stored most significant byte first.
 *
 * @llr LLR-AZOS-TYP-002 azos_load_be16, azos_load_be32 and azos_load_be64 shall assemble the
 *      value from 2, 4 or 8 bytes with the byte at the lowest address as the most significant,
 *      whatever the processor's byte order.
 * @trace HLR-AZOS-053
 */
static inline azos_u16 azos_load_be16(const azos_u8 *p)
{
    return (azos_u16)((azos_u16)((azos_u16)p[0] << 8u) | (azos_u16)p[1]);
}

/**
 * @brief Load a 32-bit value stored least significant byte first.
 *
 * @llr LLR-AZOS-TYP-003 azos_load_le32 shall follow LLR-AZOS-TYP-001 for four bytes.
 * @trace HLR-AZOS-053
 */
static inline azos_u32 azos_load_le32(const azos_u8 *p)
{
    return (azos_u32)p[0] | ((azos_u32)p[1] << 8u) | ((azos_u32)p[2] << 16u) |
           ((azos_u32)p[3] << 24u);
}

/**
 * @brief Load a 32-bit value stored most significant byte first.
 *
 * @llr LLR-AZOS-TYP-004 azos_load_be32 shall follow LLR-AZOS-TYP-002 for four bytes.
 * @trace HLR-AZOS-053
 */
static inline azos_u32 azos_load_be32(const azos_u8 *p)
{
    return ((azos_u32)p[0] << 24u) | ((azos_u32)p[1] << 16u) | ((azos_u32)p[2] << 8u) |
           (azos_u32)p[3];
}

/**
 * @brief Load a 64-bit value stored least significant byte first.
 *
 * @llr LLR-AZOS-TYP-005 azos_load_le64 shall follow LLR-AZOS-TYP-001 for eight bytes.
 * @trace HLR-AZOS-053
 */
static inline azos_u64 azos_load_le64(const azos_u8 *p)
{
    return (azos_u64)azos_load_le32(p) | ((azos_u64)azos_load_le32(&p[4]) << 32u);
}

/**
 * @brief Load a 64-bit value stored most significant byte first.
 *
 * @llr LLR-AZOS-TYP-006 azos_load_be64 shall follow LLR-AZOS-TYP-002 for eight bytes.
 * @trace HLR-AZOS-053
 */
static inline azos_u64 azos_load_be64(const azos_u8 *p)
{
    return ((azos_u64)azos_load_be32(p) << 32u) | (azos_u64)azos_load_be32(&p[4]);
}

/**
 * @brief Store a 16-bit value least significant byte first.
 *
 * @llr LLR-AZOS-TYP-007 azos_store_le16, azos_store_le32 and azos_store_le64 shall write the
 *      value to 2, 4 or 8 bytes with the least significant byte at the lowest address, whatever
 *      the processor's byte order.
 * @trace HLR-AZOS-053
 */
static inline void azos_store_le16(azos_u8 *p, azos_u16 v)
{
    p[0] = (azos_u8)(v & 0xFFu);
    p[1] = (azos_u8)(v >> 8u);
}

/**
 * @brief Store a 16-bit value most significant byte first.
 *
 * @llr LLR-AZOS-TYP-008 azos_store_be16, azos_store_be32 and azos_store_be64 shall write the
 *      value to 2, 4 or 8 bytes with the most significant byte at the lowest address, whatever
 *      the processor's byte order.
 * @trace HLR-AZOS-053
 */
static inline void azos_store_be16(azos_u8 *p, azos_u16 v)
{
    p[0] = (azos_u8)(v >> 8u);
    p[1] = (azos_u8)(v & 0xFFu);
}

/**
 * @brief Store a 32-bit value least significant byte first.
 *
 * @llr LLR-AZOS-TYP-009 azos_store_le32 shall follow LLR-AZOS-TYP-007 for four bytes.
 * @trace HLR-AZOS-053
 */
static inline void azos_store_le32(azos_u8 *p, azos_u32 v)
{
    p[0] = (azos_u8)(v & 0xFFu);
    p[1] = (azos_u8)((v >> 8u) & 0xFFu);
    p[2] = (azos_u8)((v >> 16u) & 0xFFu);
    p[3] = (azos_u8)(v >> 24u);
}

/**
 * @brief Store a 32-bit value most significant byte first.
 *
 * @llr LLR-AZOS-TYP-010 azos_store_be32 shall follow LLR-AZOS-TYP-008 for four bytes.
 * @trace HLR-AZOS-053
 */
static inline void azos_store_be32(azos_u8 *p, azos_u32 v)
{
    p[0] = (azos_u8)(v >> 24u);
    p[1] = (azos_u8)((v >> 16u) & 0xFFu);
    p[2] = (azos_u8)((v >> 8u) & 0xFFu);
    p[3] = (azos_u8)(v & 0xFFu);
}

/**
 * @brief Store a 64-bit value least significant byte first.
 *
 * @llr LLR-AZOS-TYP-011 azos_store_le64 shall follow LLR-AZOS-TYP-007 for eight bytes.
 * @trace HLR-AZOS-053
 */
static inline void azos_store_le64(azos_u8 *p, azos_u64 v)
{
    azos_store_le32(p, (azos_u32)(v & AZOS_U32_MAX));
    azos_store_le32(&p[4], (azos_u32)(v >> 32u));
}

/**
 * @brief Store a 64-bit value most significant byte first.
 *
 * @llr LLR-AZOS-TYP-012 azos_store_be64 shall follow LLR-AZOS-TYP-008 for eight bytes.
 * @trace HLR-AZOS-053
 */
static inline void azos_store_be64(azos_u8 *p, azos_u64 v)
{
    azos_store_be32(p, (azos_u32)(v >> 32u));
    azos_store_be32(&p[4], (azos_u32)(v & AZOS_U32_MAX));
}

#endif /* AZOS_TYPES_H */
