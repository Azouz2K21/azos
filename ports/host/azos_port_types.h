/**
 * @file azos_port_types.h
 * @brief Type mapping of the host processor port (x86-64 and AArch64 with GCC or Clang).
 *
 * The only file of the host port that names the compiler's built-in types. azos_types.h takes
 * its project types from the azos_port_* names below and checks their sizes and signedness at
 * compile time. A new processor port supplies its own azos_port_types.h with the same names in
 * its directory; the build selects it through the include path (-Iports/<port>).
 *
 * The host compiler provides exact-width types, so they are used here: application code that
 * still uses `uint32_t` and friends then passes pointers to AZOS without conversion.
 */
#ifndef AZOS_PORT_TYPES_H
#define AZOS_PORT_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint8_t azos_port_u8;     /**< Unsigned 8-bit integer. */
typedef uint16_t azos_port_u16;   /**< Unsigned 16-bit integer. */
typedef uint32_t azos_port_u32;   /**< Unsigned 32-bit integer. */
typedef uint64_t azos_port_u64;   /**< Unsigned 64-bit integer. */
typedef int8_t azos_port_s8;      /**< Signed 8-bit integer. */
typedef int16_t azos_port_s16;    /**< Signed 16-bit integer. */
typedef int32_t azos_port_s32;    /**< Signed 32-bit integer. */
typedef int64_t azos_port_s64;    /**< Signed 64-bit integer. */
typedef float azos_port_f32;      /**< IEEE 754 binary32. */
typedef double azos_port_f64;     /**< IEEE 754 binary64. */
typedef bool azos_port_bool;      /**< Boolean (C99 _Bool). */
typedef char azos_port_char;      /**< Character of text. */
typedef size_t azos_port_size;    /**< Object size and array index. */
typedef uintptr_t azos_port_uptr; /**< Unsigned integer that holds an object address. */

/** Bytes of an object address on this processor. */
#if UINTPTR_MAX > 0xFFFFFFFFu
#define AZOS_PORT_PTR_BYTES 8u
#else
#define AZOS_PORT_PTR_BYTES 4u
#endif

/** Byte order of the processor: AZOS_PORT_LITTLE (least significant byte first) or BIG. */
#define AZOS_PORT_LITTLE 1u
#define AZOS_PORT_BIG 2u
#define AZOS_PORT_ENDIAN AZOS_PORT_LITTLE

#endif /* AZOS_PORT_TYPES_H */
