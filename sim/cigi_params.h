/* GENERATED from params/sim_cigi.ini by tools/gen_params.py - do not edit. */
/**
 * @file cigi_params.h
 * @brief Constants of the CIGI 3.3 subset used between the simulator (host) and the image generator
 *        (docs/icd/cigi-ig.md). Values are from the CIGI 3.3 ICD (SISO, Nov. 2008): packet
 *        identifiers and sizes (Table 1), field positions and bit fields (one figure per packet).
 *        Test equipment: not airborne software.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_cigi.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef CIGI_PARAMS_H
#define CIGI_PARAMS_H

/* ---- Interface version and framing ----------------------------------------------------------- */

/**
 * Major version.
 *
 * IG Control and Start of Frame, byte 2. Source: assumed. Status: assumed.
 */
#define CIGI_MAJOR_VERSION 3u

/**
 * Minor version 3 = CIGI 3.3.
 *
 * ICD section 1.3. Source: standard: Minor version 3 = CIGI 3.3. Status: assumed.
 */
#define CIGI_MINOR_VERSION 3u

/**
 * Byte-swap magic number as written by the sender.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_MAGIC 0x8000u

/**
 * The magic number read with the wrong byte order.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_MAGIC_SWAPPED 0x0080u

/**
 * Packet ID and Packet Size, bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HEADER_BYTES 2u

/**
 * Timestamp unit: 10 us.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_TICK_S 1.0e-5

/**
 * Microseconds per timestamp tick.
 *
 * Source: definition. Status: assumed.
 */
#define CIGI_US_PER_TICK 10u

/**
 * Component Data words in a Component Control packet.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_COMPONENT_WORDS 6u

/**
 * Byte of the major version in IG Control / Start of Frame.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VERSION_OFFSET 2u

/**
 * First byte of the magic number in IG Control / Start of Frame.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_MAGIC_OFFSET 6u

/* ---- Packet identifiers (Table 1) ------------------------------------------------------------ */

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_IG_CTRL 1u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_ENTITY_CTRL 2u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_COMPONENT_CTRL 4u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_ARTPART_CTRL 6u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_RATE_CTRL 8u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_CELESTIAL_CTRL 9u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_ATMOS_CTRL 10u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_WEATHER_CTRL 12u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_VIEW_CTRL 16u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_VIEW_DEF 21u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_HOT_REQ 24u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_SOF 101u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_HOT_RESP 102u

/**
 * (Packet identifiers).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ID_HOT_XRESP 103u

/* ---- Packet sizes, bytes (Table 1) ----------------------------------------------------------- */

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_IG_CTRL 24u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_ENTITY_CTRL 48u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_COMPONENT_CTRL 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_ARTPART_CTRL 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_RATE_CTRL 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_CELESTIAL_CTRL 16u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_ATMOS_CTRL 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_WEATHER_CTRL 56u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_VIEW_CTRL 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_VIEW_DEF 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_HOT_REQ 32u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_SOF 24u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_HOT_RESP 16u

/**
 * (Packet sizes), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SIZE_HOT_XRESP 40u

/* ---- Byte packing ---------------------------------------------------------------------------- */

/**
 * (Byte packing).
 *
 * Source: definition. Status: assumed.
 */
#define CIGI_BITS_PER_BYTE 8u

/**
 * (Byte packing), mask.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_BYTE_MASK 0xFFu

/**
 * (Byte packing), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_U16_BYTES 2u

/**
 * (Byte packing), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_U32_BYTES 4u

/**
 * (Byte packing), bytes.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_U64_BYTES 8u

/**
 * (Byte packing), bits.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_U32_BITS 32u

/**
 * One-bit field, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_FLAG_MASK 0x01u

/**
 * Two-bit field, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_2BIT_MASK 0x03u

/**
 * Three-bit field, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_3BIT_MASK 0x07u

/**
 * Four-bit field, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_4BIT_MASK 0x0Fu

/**
 * Six-bit field, mask.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_6BIT_MASK 0x3Fu

/* ---- Bit positions in the packed bytes (bit 0 = least significant) --------------------------- */

/**
 * IG Mode, 2 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_MODE_SHIFT 0u

/**
 * Timestamp Valid, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_TSVALID_SHIFT 2u

/**
 * IG Control: Extrapolation/Interpolation Enable, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_IGC_EXTRAP_SHIFT 3u

/**
 * Start of Frame: Earth Reference Model, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SOF_ERM_SHIFT 3u

/**
 * Minor Version, 4 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_MINOR_SHIFT 4u

/**
 * Entity State, 2 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_STATE_SHIFT 0u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_ATTACH_SHIFT 2u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_COLLISION_SHIFT 3u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_INHERIT_SHIFT 4u

/**
 * Ground/Ocean Clamp, 2 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_CLAMP_SHIFT 5u

/**
 * Entity Control byte 5, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_ANIM_DIR_SHIFT 0u

/**
 * Entity Control byte 5, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_ANIM_LOOP_SHIFT 1u

/**
 * Animation State, 2 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_ANIM_STATE_SHIFT 2u

/**
 * Linear Extrapolation/Interpolation Enable, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENT_EXTRAP_SHIFT 4u

/**
 * Articulated Part Enable, bit.
 *
 * Articulated Part Control only. Source: assumed. Status: assumed.
 */
#define CIGI_ART_ENABLE_SHIFT 0u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ART_X_SHIFT 1u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ART_Y_SHIFT 2u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ART_Z_SHIFT 3u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ART_ROLL_SHIFT 4u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ART_PITCH_SHIFT 5u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ART_YAW_SHIFT 6u

/**
 * View Control: X Offset Enable; the others follow, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VIEW_X_SHIFT 0u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VIEW_Y_SHIFT 1u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VIEW_Z_SHIFT 2u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VIEW_ROLL_SHIFT 3u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VIEW_PITCH_SHIFT 4u

/**
 * (Bit positions in the packed bytes), bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VIEW_YAW_SHIFT 5u

/**
 * Apply to Articulated Part, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_RATE_PART_SHIFT 0u

/**
 * Coordinate System, bit.
 *
 * 0 world/parent, 1 local. Source: assumed. Status: assumed.
 */
#define CIGI_RATE_LOCAL_SHIFT 1u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CEL_EPHEMERIS_SHIFT 0u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CEL_SUN_SHIFT 1u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CEL_MOON_SHIFT 2u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CEL_STARS_SHIFT 3u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CEL_DATE_VALID_SHIFT 4u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_WX_ENABLE_SHIFT 0u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_WX_SCUD_SHIFT 1u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_WX_RANDOM_WINDS_SHIFT 2u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_WX_LIGHTNING_SHIFT 3u

/**
 * Cloud Type, 4 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_WX_CLOUD_TYPE_SHIFT 4u

/**
 * Scope, 2 bits, bit.
 *
 * byte 7. Source: assumed. Status: assumed.
 */
#define CIGI_WX_SCOPE_SHIFT 0u

/**
 * Severity, 3 bits, bit.
 *
 * byte 7. Source: assumed. Status: assumed.
 */
#define CIGI_WX_SEVERITY_SHIFT 2u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_NEAR_SHIFT 0u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_FAR_SHIFT 1u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_LEFT_SHIFT 2u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_RIGHT_SHIFT 3u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_TOP_SHIFT 4u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_BOTTOM_SHIFT 5u

/**
 * Mirror Mode, 2 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_MIRROR_SHIFT 6u

/**
 * Pixel Replication Mode, 3 bits, bit.
 *
 * byte 6. Source: definition. Status: imported.
 */
#define CIGI_VDEF_PIXREP_SHIFT 0u

/**
 * Projection Type, bit.
 *
 * byte 6. Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_PROJ_SHIFT 3u

/**
 * Reorder, bit.
 *
 * byte 6. Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_REORDER_SHIFT 4u

/**
 * View Type, 3 bits, bit.
 *
 * byte 6. Source: assumed. Status: assumed.
 */
#define CIGI_VDEF_TYPE_SHIFT 5u

/**
 * Request Type, 2 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOTQ_TYPE_SHIFT 0u

/**
 * Coordinate System, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOTQ_COORD_SHIFT 2u

/**
 * HAT/HOT Response byte 4 and HAT/HOT Extended Response byte 4, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOTR_VALID_SHIFT 0u

/**
 * Response Type, bit.
 *
 * HAT/HOT Response only. Source: assumed. Status: assumed.
 */
#define CIGI_HOTR_TYPE_SHIFT 1u

/**
 * Host Frame Number LSN, 4 bits, bit.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOTR_LSN_SHIFT 4u

/* ---- Enumerated values ----------------------------------------------------------------------- */

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_IG_MODE_STANDBY 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_IG_MODE_OPERATE 1u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_IG_MODE_DEBUG 2u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENTITY_INACTIVE 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_ENTITY_ACTIVE 1u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOT_TYPE_HAT 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOT_TYPE_HOT 1u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOT_TYPE_EXTENDED 2u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOT_COORD_GEODETIC 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_HOT_COORD_ENTITY 1u

/**
 * Component Class values.
 *
 * Table 9. Source: assumed. Status: assumed.
 */
#define CIGI_CLASS_ENTITY 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLASS_VIEW 1u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLASS_SYSTEM 13u

/**
 * Weather layer identifiers.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_LAYER_GROUND_FOG 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_LAYER_CLOUD1 1u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_LAYER_RAIN 4u

/**
 * Cloud types.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLOUD_NONE 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLOUD_CUMULONIMBUS 6u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLOUD_CUMULUS 7u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLOUD_NIMBOSTRATUS 8u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLOUD_STRATOCUMULUS 9u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_CLOUD_STRATUS 10u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SCOPE_GLOBAL 0u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_SEVERITY_MAX 5u

/**
 * Date = month x 1000000 + day x 10000 + year.
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_DATE_MONTH_SCALE 1000000u

/**
 * (Enumerated values).
 *
 * Source: assumed. Status: assumed.
 */
#define CIGI_DATE_DAY_SCALE 10000u

#endif /* CIGI_PARAMS_H */
