/**
 * @file bit_params.h
 * @brief Sizes of the built-in-test view of the lanes (sim/bit_json.c): faults tracked, records
 *        sent and text buffers. Test equipment, host only.
 */
#ifndef SIM_BIT_PARAMS_H
#define SIM_BIT_PARAMS_H

#define BIT_FAULTS_MAX 96u        /**< FCS faults (code and detail) tracked per lane since the simulator started. */
#define BIT_BUS_RECS 8u           /**< Latest bus CBIT fault records of each lane in the status message. */
#define BIT_FCS_CODES 512u        /**< FCS fault codes looked up for the name catalogue (16-bit codes, allocated below 512). */
#define BIT_STATUS_MAX 49152u     /**< Bytes of the "bit" object of the status message. */
#define BIT_CONFIG_MAX 12288u     /**< Bytes of the {"type":"bit_config"} message. */

#endif /* SIM_BIT_PARAMS_H */
