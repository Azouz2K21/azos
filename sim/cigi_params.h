/**
 * @file cigi_params.h
 * @brief Constants of the CIGI 3.3 subset used between the simulator (host) and the image
 *        generator (docs/icd/cigi-ig.md). Values are from the CIGI 3.3 ICD (SISO, Nov. 2008):
 *        packet identifiers and sizes (Table 1), field positions and bit fields (one figure per
 *        packet). Test equipment: not airborne software.
 */
#ifndef CIGI_PARAMS_H
#define CIGI_PARAMS_H

/* ---- Interface version and framing -------------------------------------------------------- */
#define CIGI_MAJOR_VERSION 3u         /**< Major version (IG Control and Start of Frame, byte 2). */
#define CIGI_MINOR_VERSION 3u         /**< Minor version 3 = CIGI 3.3 (ICD section 1.3). */
#define CIGI_MAGIC 0x8000u            /**< Byte-swap magic number as written by the sender. */
#define CIGI_MAGIC_SWAPPED 0x0080u    /**< The magic number read with the wrong byte order. */
#define CIGI_HEADER_BYTES 2u          /**< Packet ID and Packet Size. */
#define CIGI_TICK_S 1.0e-5            /**< Timestamp unit: 10 us. */
#define CIGI_US_PER_TICK 10u          /**< Microseconds per timestamp tick. */
#define CIGI_COMPONENT_WORDS 6u       /**< Component Data words in a Component Control packet. */
#define CIGI_VERSION_OFFSET 2u        /**< Byte of the major version in IG Control / Start of Frame. */
#define CIGI_MAGIC_OFFSET 6u          /**< First byte of the magic number in IG Control / Start of Frame. */

/* ---- Packet identifiers (Table 1) ----------------------------------------------------------- */
#define CIGI_ID_IG_CTRL 1u
#define CIGI_ID_ENTITY_CTRL 2u
#define CIGI_ID_COMPONENT_CTRL 4u
#define CIGI_ID_ARTPART_CTRL 6u
#define CIGI_ID_RATE_CTRL 8u
#define CIGI_ID_CELESTIAL_CTRL 9u
#define CIGI_ID_ATMOS_CTRL 10u
#define CIGI_ID_WEATHER_CTRL 12u
#define CIGI_ID_VIEW_CTRL 16u
#define CIGI_ID_VIEW_DEF 21u
#define CIGI_ID_HOT_REQ 24u
#define CIGI_ID_SOF 101u
#define CIGI_ID_HOT_RESP 102u
#define CIGI_ID_HOT_XRESP 103u

/* ---- Packet sizes, bytes (Table 1) ---------------------------------------------------------- */
#define CIGI_SIZE_IG_CTRL 24u
#define CIGI_SIZE_ENTITY_CTRL 48u
#define CIGI_SIZE_COMPONENT_CTRL 32u
#define CIGI_SIZE_ARTPART_CTRL 32u
#define CIGI_SIZE_RATE_CTRL 32u
#define CIGI_SIZE_CELESTIAL_CTRL 16u
#define CIGI_SIZE_ATMOS_CTRL 32u
#define CIGI_SIZE_WEATHER_CTRL 56u
#define CIGI_SIZE_VIEW_CTRL 32u
#define CIGI_SIZE_VIEW_DEF 32u
#define CIGI_SIZE_HOT_REQ 32u
#define CIGI_SIZE_SOF 24u
#define CIGI_SIZE_HOT_RESP 16u
#define CIGI_SIZE_HOT_XRESP 40u

/* ---- Byte packing --------------------------------------------------------------------------- */
#define CIGI_BITS_PER_BYTE 8u
#define CIGI_BYTE_MASK 0xFFu
#define CIGI_U16_BYTES 2u
#define CIGI_U32_BYTES 4u
#define CIGI_U64_BYTES 8u
#define CIGI_U32_BITS 32u
#define CIGI_FLAG_MASK 0x01u          /**< One-bit field. */
#define CIGI_2BIT_MASK 0x03u          /**< Two-bit field. */
#define CIGI_3BIT_MASK 0x07u          /**< Three-bit field. */
#define CIGI_4BIT_MASK 0x0Fu          /**< Four-bit field. */
#define CIGI_6BIT_MASK 0x3Fu          /**< Six-bit field. */

/* ---- Bit positions in the packed bytes (bit 0 = least significant) ------------------------- */
/* IG Control byte 4 and Start of Frame byte 5 */
#define CIGI_MODE_SHIFT 0u            /**< IG Mode, 2 bits. */
#define CIGI_TSVALID_SHIFT 2u         /**< Timestamp Valid. */
#define CIGI_IGC_EXTRAP_SHIFT 3u      /**< IG Control: Extrapolation/Interpolation Enable. */
#define CIGI_SOF_ERM_SHIFT 3u         /**< Start of Frame: Earth Reference Model. */
#define CIGI_MINOR_SHIFT 4u           /**< Minor Version, 4 bits. */
/* Entity Control byte 4 */
#define CIGI_ENT_STATE_SHIFT 0u       /**< Entity State, 2 bits. */
#define CIGI_ENT_ATTACH_SHIFT 2u
#define CIGI_ENT_COLLISION_SHIFT 3u
#define CIGI_ENT_INHERIT_SHIFT 4u
#define CIGI_ENT_CLAMP_SHIFT 5u       /**< Ground/Ocean Clamp, 2 bits. */
/* Entity Control byte 5 */
#define CIGI_ENT_ANIM_DIR_SHIFT 0u
#define CIGI_ENT_ANIM_LOOP_SHIFT 1u
#define CIGI_ENT_ANIM_STATE_SHIFT 2u  /**< Animation State, 2 bits. */
#define CIGI_ENT_EXTRAP_SHIFT 4u      /**< Linear Extrapolation/Interpolation Enable. */
/* Articulated Part Control byte 5 and View Control byte 5: enable flags from bit 0 */
#define CIGI_ART_ENABLE_SHIFT 0u      /**< Articulated Part Enable (Articulated Part Control only). */
#define CIGI_ART_X_SHIFT 1u
#define CIGI_ART_Y_SHIFT 2u
#define CIGI_ART_Z_SHIFT 3u
#define CIGI_ART_ROLL_SHIFT 4u
#define CIGI_ART_PITCH_SHIFT 5u
#define CIGI_ART_YAW_SHIFT 6u
#define CIGI_VIEW_X_SHIFT 0u          /**< View Control: X Offset Enable; the others follow. */
#define CIGI_VIEW_Y_SHIFT 1u
#define CIGI_VIEW_Z_SHIFT 2u
#define CIGI_VIEW_ROLL_SHIFT 3u
#define CIGI_VIEW_PITCH_SHIFT 4u
#define CIGI_VIEW_YAW_SHIFT 5u
/* Rate Control byte 5 */
#define CIGI_RATE_PART_SHIFT 0u       /**< Apply to Articulated Part. */
#define CIGI_RATE_LOCAL_SHIFT 1u      /**< Coordinate System (0 world/parent, 1 local). */
/* Celestial Sphere Control byte 4 */
#define CIGI_CEL_EPHEMERIS_SHIFT 0u
#define CIGI_CEL_SUN_SHIFT 1u
#define CIGI_CEL_MOON_SHIFT 2u
#define CIGI_CEL_STARS_SHIFT 3u
#define CIGI_CEL_DATE_VALID_SHIFT 4u
/* Weather Control byte 6 and byte 7 */
#define CIGI_WX_ENABLE_SHIFT 0u
#define CIGI_WX_SCUD_SHIFT 1u
#define CIGI_WX_RANDOM_WINDS_SHIFT 2u
#define CIGI_WX_LIGHTNING_SHIFT 3u
#define CIGI_WX_CLOUD_TYPE_SHIFT 4u   /**< Cloud Type, 4 bits. */
#define CIGI_WX_SCOPE_SHIFT 0u        /**< Scope, 2 bits (byte 7). */
#define CIGI_WX_SEVERITY_SHIFT 2u     /**< Severity, 3 bits (byte 7). */
/* View Definition byte 5 and byte 6 */
#define CIGI_VDEF_NEAR_SHIFT 0u
#define CIGI_VDEF_FAR_SHIFT 1u
#define CIGI_VDEF_LEFT_SHIFT 2u
#define CIGI_VDEF_RIGHT_SHIFT 3u
#define CIGI_VDEF_TOP_SHIFT 4u
#define CIGI_VDEF_BOTTOM_SHIFT 5u
#define CIGI_VDEF_MIRROR_SHIFT 6u     /**< Mirror Mode, 2 bits. */
#define CIGI_VDEF_PIXREP_SHIFT 0u     /**< Pixel Replication Mode, 3 bits (byte 6). */
#define CIGI_VDEF_PROJ_SHIFT 3u       /**< Projection Type (byte 6). */
#define CIGI_VDEF_REORDER_SHIFT 4u    /**< Reorder (byte 6). */
#define CIGI_VDEF_TYPE_SHIFT 5u       /**< View Type, 3 bits (byte 6). */
/* HAT/HOT Request byte 4 */
#define CIGI_HOTQ_TYPE_SHIFT 0u       /**< Request Type, 2 bits. */
#define CIGI_HOTQ_COORD_SHIFT 2u      /**< Coordinate System. */
/* HAT/HOT Response byte 4 and HAT/HOT Extended Response byte 4 */
#define CIGI_HOTR_VALID_SHIFT 0u
#define CIGI_HOTR_TYPE_SHIFT 1u       /**< Response Type (HAT/HOT Response only). */
#define CIGI_HOTR_LSN_SHIFT 4u        /**< Host Frame Number LSN, 4 bits. */

/* ---- Enumerated values ---------------------------------------------------------------------- */
#define CIGI_IG_MODE_STANDBY 0u
#define CIGI_IG_MODE_OPERATE 1u
#define CIGI_IG_MODE_DEBUG 2u
#define CIGI_ENTITY_INACTIVE 0u
#define CIGI_ENTITY_ACTIVE 1u
#define CIGI_HOT_TYPE_HAT 0u
#define CIGI_HOT_TYPE_HOT 1u
#define CIGI_HOT_TYPE_EXTENDED 2u
#define CIGI_HOT_COORD_GEODETIC 0u
#define CIGI_HOT_COORD_ENTITY 1u
#define CIGI_CLASS_ENTITY 0u          /**< Component Class values (Table 9). */
#define CIGI_CLASS_VIEW 1u
#define CIGI_CLASS_SYSTEM 13u
#define CIGI_LAYER_GROUND_FOG 0u      /**< Weather layer identifiers. */
#define CIGI_LAYER_CLOUD1 1u
#define CIGI_LAYER_RAIN 4u
#define CIGI_CLOUD_NONE 0u            /**< Cloud types. */
#define CIGI_CLOUD_CUMULONIMBUS 6u
#define CIGI_CLOUD_CUMULUS 7u
#define CIGI_CLOUD_NIMBOSTRATUS 8u
#define CIGI_CLOUD_STRATOCUMULUS 9u
#define CIGI_CLOUD_STRATUS 10u
#define CIGI_SCOPE_GLOBAL 0u
#define CIGI_SEVERITY_MAX 5u
#define CIGI_DATE_MONTH_SCALE 1000000u /**< Date = month x 1000000 + day x 10000 + year. */
#define CIGI_DATE_DAY_SCALE 10000u

#endif /* CIGI_PARAMS_H */
