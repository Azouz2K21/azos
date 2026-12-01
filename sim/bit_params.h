/* GENERATED from params/sim_bit.ini by tools/gen_params.py - do not edit. */
/**
 * @file bit_params.h
 * @brief Sizes of the built-in-test view of the lanes (sim/bit_json.c): faults tracked, records
 *        sent and text buffers. Test equipment, host only.
 *
 * Domain: simulator. Every value, its unit, range and source is defined in params/sim_bit.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 */
#ifndef SIM_BIT_PARAMS_H
#define SIM_BIT_PARAMS_H

/**
 * FCS faults (code and detail) tracked per lane since the simulator started.
 *
 * Source: assumed. Status: assumed.
 */
#define BIT_FAULTS_MAX 96u

/**
 * Latest bus CBIT fault records of each lane in the status message.
 *
 * Source: assumed. Status: assumed.
 */
#define BIT_BUS_RECS 8u

/**
 * FCS fault codes looked up for the name catalogue.
 *
 * 16-bit codes, allocated below 512. Source: assumed. Status: assumed.
 */
#define BIT_FCS_CODES 512u

/**
 * Bytes of the "bit" object of the status message.
 *
 * Source: assumed. Status: assumed.
 */
#define BIT_STATUS_MAX 49152u

/**
 * Bytes of the {"type":"bit_config"} message.
 *
 * Source: assumed. Status: assumed.
 */
#define BIT_CONFIG_MAX 12288u

#endif /* SIM_BIT_PARAMS_H */
