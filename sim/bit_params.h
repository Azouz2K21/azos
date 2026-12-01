/**
 * @file bit_params.h
 * @brief Sizes of the built-in-test view of the lanes (sim/bit_json.c): faults tracked, records
 *        sent and text buffers. Test equipment, host only.
 */
#ifndef SIM_BIT_PARAMS_H
#define SIM_BIT_PARAMS_H

#define BIT_FAULTS_MAX 96u        /**< FCS faults (code and detail) tracked per lane since the simulator started. */
#define BIT_BUS_RECS 8u           /**< Latest bus CBIT fault records of each lane in the status message. */
#define BIT_FCS_CODES 256u        /**< FCS fault codes (8 bits) looked up for the name catalogue. */
#define BIT_STATUS_MAX 49152u     /**< Bytes of the "bit" object of the status message. */
#define BIT_CONFIG_MAX 12288u     /**< Bytes of the {"type":"bit_config"} message. */
#define BIT_WORD_BITS 32u         /**< Bits of an MCE BIT word. */

#endif /* SIM_BIT_PARAMS_H */
