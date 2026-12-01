/**
 * @file fcs_maint_params.h
 * @brief Parameters of the NVM fault log (fcs_maint.c), each with its unit and source.
 *
 * Source "layout" means the value is fixed by the fault-log format in NVM (version LOG_VERSION,
 * docs/icd/avionics-buses.md, section "Fault log in NVM"); "sized" means chosen here for the
 * stated purpose.
 */
#ifndef FCS_MAINT_PARAMS_H
#define FCS_MAINT_PARAMS_H

/* ---- Fault log --------------------------------------------------------------------------------- */

/** Fault-log header marker ("AZFL"). Layout. */
#define LOG_MAGIC 0x4C465A41u
/** Fault-log format version: 2, byte-wise records with 16-bit fault codes. Layout. */
#define LOG_VERSION 2u
/** Format version 1 (8-bit fault codes, records as laid out in RAM): at power-up its power-cycle
    count and sequence number are kept and its records erased. Layout. */
#define LOG_VERSION_V1 1u
/** NVM address of the fault-log header. Layout. */
#define LOG_HDR_ADDR 0u
/** Header: marker (4), version (2), record count (2), head (2), power cycles (2), next sequence
    number (4) and CRC-32 of these (4) bytes, little-endian. Layout. */
#define LOG_HDR_BYTES 20u
/** NVM address of the first fault record. Layout. */
#define LOG_REC_ADDR 64u
/** Record: sequence number (4), time since power-up in 10 ms (4), power cycle (2), fault code (2),
    detail, flight phase, law and lane (1 each) and CRC-32 of these (4) bytes, little-endian.
    Layout. */
#define LOG_REC_BYTES 20u
/** Fault records held (oldest overwritten). Sized. */
#define LOG_CAP 256u
/** Records listed by the faultlog command. Sized. */
#define LOG_LIST 20u
/** Time stamp unit of a record: 10 ms per count. Layout. */
#define LOG_US_PER_CS 10000u
/** Time stamp counts per second. Layout. */
#define LOG_CS_PER_S 100u
/** Fault detail that matches any detail when asking whether a fault is active. */
#define FCS_DETAIL_ANY 0xFFu

#endif /* FCS_MAINT_PARAMS_H */
