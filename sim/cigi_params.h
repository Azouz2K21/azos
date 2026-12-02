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

#include "azos/azos_types.h"

/* ---- Interface version and framing ----------------------------------------------------------- */

/**
 * Major version.
 *
 * IG Control and Start of Frame, byte 2. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008),
 * IG Control and Start of Frame, byte 2. Status: imported.
 */
#define CIGI_MAJOR_VERSION 3u

/**
 * Minor version 3 = CIGI 3.3.
 *
 * ICD section 1.3. Source: standard: CIGI ICD version 3.3 (SISO), minor version 3 in IG Control.
 */
#define CIGI_MINOR_VERSION 3u

/**
 * Byte-swap magic number as written by the sender.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, Byte
 * Swap Magic Number. Status: imported.
 */
#define CIGI_MAGIC 0x8000u

/**
 * The magic number read with the wrong byte order.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Byte Swap Magic Number read in the
 * other byte order. Status: imported.
 */
#define CIGI_MAGIC_SWAPPED 0x0080u

/**
 * Packet ID and Packet Size, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), packet header: Packet ID and Packet
 * Size, one byte each. Status: imported.
 */
#define CIGI_HEADER_BYTES 2u

/**
 * Microseconds per timestamp tick, us.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO), IG Control timestamp in 10 us ticks.
 */
#define CIGI_US_PER_TICK 10u

/**
 * Component Data words in a Component Control packet, count.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Data 1 to
 * 6. Status: imported.
 */
#define CIGI_COMPONENT_WORDS 6u

/**
 * Byte of the major version in IG Control / Start of Frame, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, byte 2.
 * Status: imported.
 */
#define CIGI_VERSION_OFFSET 2u

/**
 * First byte of the magic number in IG Control / Start of Frame, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame, bytes
 * 6-7. Status: imported.
 */
#define CIGI_MAGIC_OFFSET 6u

/* ---- Packet identifiers (Table 1) ------------------------------------------------------------ */

/**
 * Packet ID of IG Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_IG_CTRL 1u

/**
 * Packet ID of Entity Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_ENTITY_CTRL 2u

/**
 * Packet ID of Component Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_COMPONENT_CTRL 4u

/**
 * Packet ID of Articulated Part Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_ARTPART_CTRL 6u

/**
 * Packet ID of Rate Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_RATE_CTRL 8u

/**
 * Packet ID of Celestial Sphere Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_CELESTIAL_CTRL 9u

/**
 * Packet ID of Atmosphere Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_ATMOS_CTRL 10u

/**
 * Packet ID of Weather Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_WEATHER_CTRL 12u

/**
 * Packet ID of View Control.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_VIEW_CTRL 16u

/**
 * Packet ID of View Definition.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_VIEW_DEF 21u

/**
 * Packet ID of HAT/HOT Request.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_HOT_REQ 24u

/**
 * Packet ID of Start of Frame.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_SOF 101u

/**
 * Packet ID of HAT/HOT Response.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_HOT_RESP 102u

/**
 * Packet ID of HAT/HOT Extended Response.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_HOT_XRESP 103u

/**
 * Packet ID of Collision Detection Segment Definition (host to IG).
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_COLL_SEG_DEF 22u

/**
 * Packet ID of Collision Detection Segment Notification (IG to host).
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_COLL_SEG_NOTIF 113u

/**
 * Packet ID of Event Notification (IG to host).
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet identifiers). Status:
 * imported.
 */
#define CIGI_ID_EVENT 116u

/* ---- Packet sizes, bytes (Table 1) ----------------------------------------------------------- */

/**
 * Size of the IG Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_IG_CTRL 24u

/**
 * Size of the Entity Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_ENTITY_CTRL 48u

/**
 * Size of the Component Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_COMPONENT_CTRL 32u

/**
 * Size of the Articulated Part Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_ARTPART_CTRL 32u

/**
 * Size of the Rate Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_RATE_CTRL 32u

/**
 * Size of the Celestial Sphere Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_CELESTIAL_CTRL 16u

/**
 * Size of the Atmosphere Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_ATMOS_CTRL 32u

/**
 * Size of the Weather Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_WEATHER_CTRL 56u

/**
 * Size of the View Control packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_VIEW_CTRL 32u

/**
 * Size of the View Definition packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_VIEW_DEF 32u

/**
 * Size of the HAT/HOT Request packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_HOT_REQ 32u

/**
 * Size of the Start of Frame packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_SOF 24u

/**
 * Size of the HAT/HOT Response packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_HOT_RESP 16u

/**
 * Size of the HAT/HOT Extended Response packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_HOT_XRESP 40u

/**
 * Size of the Collision Detection Segment Definition packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_COLL_SEG_DEF 40u

/**
 * Size of the Collision Detection Segment Notification packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_COLL_SEG_NOTIF 16u

/**
 * Size of the Event Notification packet, bytes.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Table 1 (packet sizes). Status:
 * imported.
 */
#define CIGI_SIZE_EVENT 16u

/**
 * Event Data words of an Event Notification, words.
 *
 * Valid range 3 .. 3 words. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Event
 * Notification (Event Data 1 to 3). Status: imported.
 */
#define CIGI_EVENT_WORDS 3u

/* ---- Byte packing ---------------------------------------------------------------------------- */

/**
 * Bits per byte, bits.
 *
 * Source: definition: 8 bits per byte.
 */
#define CIGI_BITS_PER_BYTE 8u

/**
 * Mask of one byte, mask.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_BYTE_MASK 0xFFu

/**
 * Bytes of a 16-bit field, bytes.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_U16_BYTES 2u

/**
 * Bytes of a 32-bit field, bytes.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_U32_BYTES 4u

/**
 * Bytes of a 64-bit field, bytes.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_U64_BYTES 8u

/**
 * Bits of a 32-bit field, bits.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_U32_BITS 32u

/**
 * One-bit field, mask.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_FLAG_MASK 0x01u

/**
 * Two-bit field, mask.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_2BIT_MASK 0x03u

/**
 * Three-bit field, mask.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_3BIT_MASK 0x07u

/**
 * Four-bit field, mask.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_4BIT_MASK 0x0Fu

/**
 * Six-bit field, mask.
 *
 * Source: definition. Status: imported.
 */
#define CIGI_6BIT_MASK 0x3Fu

/* ---- Bit positions in the packed bytes (bit 0 = least significant) --------------------------- */

/**
 * IG Mode, 2 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame packet
 * layout. Status: imported.
 */
#define CIGI_MODE_SHIFT 0u

/**
 * Timestamp Valid, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame packet
 * layout. Status: imported.
 */
#define CIGI_TSVALID_SHIFT 2u

/**
 * IG Control: Extrapolation/Interpolation Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control packet layout. Status:
 * imported.
 */
#define CIGI_IGC_EXTRAP_SHIFT 3u

/**
 * Start of Frame: Earth Reference Model, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Start of Frame packet layout. Status:
 * imported.
 */
#define CIGI_SOF_ERM_SHIFT 3u

/**
 * Minor Version, 4 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control and Start of Frame packet
 * layout. Status: imported.
 */
#define CIGI_MINOR_SHIFT 4u

/**
 * Entity State, 2 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_STATE_SHIFT 0u

/**
 * Entity Control: Attach State, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_ATTACH_SHIFT 2u

/**
 * Entity Control: Collision Detection Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_COLLISION_SHIFT 3u

/**
 * Entity Control: Inherit Alpha, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_INHERIT_SHIFT 4u

/**
 * Ground/Ocean Clamp, 2 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_CLAMP_SHIFT 5u

/**
 * Entity Control byte 5, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_ANIM_DIR_SHIFT 0u

/**
 * Entity Control byte 5, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_ANIM_LOOP_SHIFT 1u

/**
 * Animation State, 2 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_ANIM_STATE_SHIFT 2u

/**
 * Linear Extrapolation/Interpolation Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control packet layout. Status:
 * imported.
 */
#define CIGI_ENT_EXTRAP_SHIFT 4u

/**
 * Articulated Part Enable, bit.
 *
 * Articulated Part Control only. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008),
 * Articulated Part Control packet layout. Status: imported.
 */
#define CIGI_ART_ENABLE_SHIFT 0u

/**
 * Articulated Part Control: X Offset Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout.
 * Status: imported.
 */
#define CIGI_ART_X_SHIFT 1u

/**
 * Articulated Part Control: Y Offset Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout.
 * Status: imported.
 */
#define CIGI_ART_Y_SHIFT 2u

/**
 * Articulated Part Control: Z Offset Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout.
 * Status: imported.
 */
#define CIGI_ART_Z_SHIFT 3u

/**
 * Articulated Part Control: Roll Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout.
 * Status: imported.
 */
#define CIGI_ART_ROLL_SHIFT 4u

/**
 * Articulated Part Control: Pitch Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout.
 * Status: imported.
 */
#define CIGI_ART_PITCH_SHIFT 5u

/**
 * Articulated Part Control: Yaw Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Articulated Part Control packet layout.
 * Status: imported.
 */
#define CIGI_ART_YAW_SHIFT 6u

/**
 * View Control: X Offset Enable; the others follow, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout. Status:
 * imported.
 */
#define CIGI_VIEW_X_SHIFT 0u

/**
 * View Control: Y Offset Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout. Status:
 * imported.
 */
#define CIGI_VIEW_Y_SHIFT 1u

/**
 * View Control: Z Offset Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout. Status:
 * imported.
 */
#define CIGI_VIEW_Z_SHIFT 2u

/**
 * View Control: Roll Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout. Status:
 * imported.
 */
#define CIGI_VIEW_ROLL_SHIFT 3u

/**
 * View Control: Pitch Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout. Status:
 * imported.
 */
#define CIGI_VIEW_PITCH_SHIFT 4u

/**
 * View Control: Yaw Enable, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Control packet layout. Status:
 * imported.
 */
#define CIGI_VIEW_YAW_SHIFT 5u

/**
 * Apply to Articulated Part, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Rate Control packet layout. Status:
 * imported.
 */
#define CIGI_RATE_PART_SHIFT 0u

/**
 * Coordinate System, bit.
 *
 * 0 world/parent, 1 local. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Rate Control
 * packet layout. Status: imported.
 */
#define CIGI_RATE_LOCAL_SHIFT 1u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout.
 * Status: imported.
 */
#define CIGI_CEL_EPHEMERIS_SHIFT 0u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout.
 * Status: imported.
 */
#define CIGI_CEL_SUN_SHIFT 1u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout.
 * Status: imported.
 */
#define CIGI_CEL_MOON_SHIFT 2u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout.
 * Status: imported.
 */
#define CIGI_CEL_STARS_SHIFT 3u

/**
 * Celestial Sphere Control byte 4, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control packet layout.
 * Status: imported.
 */
#define CIGI_CEL_DATE_VALID_SHIFT 4u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout. Status:
 * imported.
 */
#define CIGI_WX_ENABLE_SHIFT 0u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout. Status:
 * imported.
 */
#define CIGI_WX_SCUD_SHIFT 1u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout. Status:
 * imported.
 */
#define CIGI_WX_RANDOM_WINDS_SHIFT 2u

/**
 * Weather Control byte 6 and byte 7, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout. Status:
 * imported.
 */
#define CIGI_WX_LIGHTNING_SHIFT 3u

/**
 * Cloud Type, 4 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout. Status:
 * imported.
 */
#define CIGI_WX_CLOUD_TYPE_SHIFT 4u

/**
 * Scope, 2 bits, bit.
 *
 * byte 7. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout.
 * Status: imported.
 */
#define CIGI_WX_SCOPE_SHIFT 0u

/**
 * Severity, 3 bits, bit.
 *
 * byte 7. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control packet layout.
 * Status: imported.
 */
#define CIGI_WX_SEVERITY_SHIFT 2u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
 */
#define CIGI_VDEF_NEAR_SHIFT 0u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
 */
#define CIGI_VDEF_FAR_SHIFT 1u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
 */
#define CIGI_VDEF_LEFT_SHIFT 2u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
 */
#define CIGI_VDEF_RIGHT_SHIFT 3u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
 */
#define CIGI_VDEF_TOP_SHIFT 4u

/**
 * View Definition byte 5 and byte 6, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
 */
#define CIGI_VDEF_BOTTOM_SHIFT 5u

/**
 * Mirror Mode, 2 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout. Status:
 * imported.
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
 * byte 6. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout.
 * Status: imported.
 */
#define CIGI_VDEF_PROJ_SHIFT 3u

/**
 * Reorder, bit.
 *
 * byte 6. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout.
 * Status: imported.
 */
#define CIGI_VDEF_REORDER_SHIFT 4u

/**
 * View Type, 3 bits, bit.
 *
 * byte 6. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), View Definition packet layout.
 * Status: imported.
 */
#define CIGI_VDEF_TYPE_SHIFT 5u

/**
 * Request Type, 2 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request packet layout. Status:
 * imported.
 */
#define CIGI_HOTQ_TYPE_SHIFT 0u

/**
 * Coordinate System, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request packet layout. Status:
 * imported.
 */
#define CIGI_HOTQ_COORD_SHIFT 2u

/**
 * HAT/HOT Response byte 4 and HAT/HOT Extended Response byte 4, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Response packet layout. Status:
 * imported.
 */
#define CIGI_HOTR_VALID_SHIFT 0u

/**
 * Response Type, bit.
 *
 * HAT/HOT Response only. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Response
 * packet layout. Status: imported.
 */
#define CIGI_HOTR_TYPE_SHIFT 1u

/**
 * Host Frame Number LSN, 4 bits, bit.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Response packet layout. Status:
 * imported.
 */
#define CIGI_HOTR_LSN_SHIFT 4u

/* ---- Enumerated values ----------------------------------------------------------------------- */

/**
 * IG Mode value Operate.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), IG Control, IG Mode. Status: imported.
 */
#define CIGI_IG_MODE_OPERATE 1u

/**
 * Entity State value Active.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control, Entity State. Status:
 * imported.
 */
#define CIGI_ENTITY_ACTIVE 1u

/**
 * Entity State value Destroyed: the IG removes the entity.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control, Entity State. Status:
 * imported.
 */
#define CIGI_ENTITY_DESTROYED 2u

/**
 * Ground/Ocean Clamp value Non-Conformal: the IG puts the entity on its terrain, attitude as sent.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Entity Control, Ground/Ocean Clamp.
 * Status: imported.
 */
#define CIGI_CLAMP_NON_CONFORMAL 1u

/**
 * HAT/HOT Request Type value HOT.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Request Type. Status:
 * imported.
 */
#define CIGI_HOT_TYPE_HOT 1u

/**
 * HAT/HOT Request Type value Extended.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Request Type. Status:
 * imported.
 */
#define CIGI_HOT_TYPE_EXTENDED 2u

/**
 * HAT/HOT Request Coordinate System value Geodetic.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Coordinate System.
 * Status: imported.
 */
#define CIGI_HOT_COORD_GEODETIC 0u

/**
 * HAT/HOT Request Coordinate System value Entity.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), HAT/HOT Request, Coordinate System.
 * Status: imported.
 */
#define CIGI_HOT_COORD_ENTITY 1u

/**
 * Component Class value Entity.
 *
 * Table 9. Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component
 * Class. Status: imported.
 */
#define CIGI_CLASS_ENTITY 0u

/**
 * Component Class value View.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Class.
 * Status: imported.
 */
#define CIGI_CLASS_VIEW 1u

/**
 * Component Class value System.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Component Control, Component Class.
 * Status: imported.
 */
#define CIGI_CLASS_SYSTEM 13u

/**
 * Weather layer identifier Cloud 1.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Layer ID. Status:
 * imported.
 */
#define CIGI_LAYER_CLOUD1 1u

/**
 * Weather layer identifier Rain.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Layer ID. Status:
 * imported.
 */
#define CIGI_LAYER_RAIN 4u

/**
 * Cloud Type value None.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type. Status:
 * imported.
 */
#define CIGI_CLOUD_NONE 0u

/**
 * Cloud Type value Cumulonimbus.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type. Status:
 * imported.
 */
#define CIGI_CLOUD_CUMULONIMBUS 6u

/**
 * Cloud Type value Cumulus.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type. Status:
 * imported.
 */
#define CIGI_CLOUD_CUMULUS 7u

/**
 * Cloud Type value Nimbostratus.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type. Status:
 * imported.
 */
#define CIGI_CLOUD_NIMBOSTRATUS 8u

/**
 * Cloud Type value Stratocumulus.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type. Status:
 * imported.
 */
#define CIGI_CLOUD_STRATOCUMULUS 9u

/**
 * Cloud Type value Stratus.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Cloud Type. Status:
 * imported.
 */
#define CIGI_CLOUD_STRATUS 10u

/**
 * Weather Scope value Global.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Scope. Status:
 * imported.
 */
#define CIGI_SCOPE_GLOBAL 0u

/**
 * Largest weather Severity.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Weather Control, Severity (0 to 5).
 * Status: imported.
 */
#define CIGI_SEVERITY_MAX 5u

/**
 * Date = month x 1000000 + day x 10000 + year: weight of the month.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control, Date
 * (MMDDYYYY). Status: imported.
 */
#define CIGI_DATE_MONTH_SCALE 1000000u

/**
 * Weight of the day in the Date.
 *
 * Source: standard: CIGI ICD version 3.3 (SISO, Nov. 2008), Celestial Sphere Control, Date
 * (MMDDYYYY). Status: imported.
 */
#define CIGI_DATE_DAY_SCALE 10000u

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((CIGI_EVENT_WORDS) >= 3u) && ((CIGI_EVENT_WORDS) <= 3u), prm_CIGI_EVENT_WORDS);

#endif /* CIGI_PARAMS_H */
