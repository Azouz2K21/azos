/**
 * @file fcs_elec.h
 * @brief Monitoring of the aircraft's electrical power system in partition P2: generators, buses,
 *        battery and bus ties as the electrical power monitor reports them (hal_elec_t), the
 *        battery endurance, and the crew alerts. Requirements: HLR-FCS-275 to HLR-FCS-278.
 */
#ifndef FCS_ELEC_H
#define FCS_ELEC_H

#include "fcs_elec_params.h"
#include "fcs_types.h"

/** Monitors of the electrical power system: indices of fcs_elec_t::det and bit numbers of
    fcs_elec_tlm_t::det. */
typedef enum {
    ELC_M_DATA = 0,   /**< Electrical data missing or invalid (FLT_ELEC_DATA). */
    ELC_M_GEN1,       /**< Generator 1 off line with engine 1 running (FLT_ELEC_GEN_OFF, 0). */
    ELC_M_GEN2,       /**< Generator 2 off line with engine 2 running (FLT_ELEC_GEN_OFF, 1). */
    ELC_M_BUS1,       /**< DC BUS 1 off (FLT_ELEC_BUS_OFF, 0). */
    ELC_M_BUS2,       /**< DC BUS 2 off (FLT_ELEC_BUS_OFF, 1). */
    ELC_M_ESS,        /**< Essential bus off (FLT_ELEC_BUS_OFF, 2). */
    ELC_M_BATT_ONLY,  /**< The battery is the only source (FLT_ELEC_BATT_ONLY). */
    ELC_M_BATT_LOW,   /**< On battery only with little endurance left (FLT_ELEC_BATT_LOW). */
    ELC_M_BATT_OFF,   /**< Battery not connected (FLT_ELEC_BATT_OFF). */
    ELC_M_BATT_DISCH, /**< Battery discharging with a generator on line (FLT_ELEC_BATT_DISCH). */
    ELC_M_TIE1,       /**< Bus tie 1 open (FLT_ELEC_TIE_OPEN, 0). */
    ELC_M_TIE2,       /**< Bus tie 2 open (FLT_ELEC_TIE_OPEN, 1). */
    ELC_M_COUNT
} fcs_elec_mon_t;

/** Electrical monitoring data of P2. */
typedef struct {
    hal_elec_t d;                /**< Last valid data of the electrical power monitor. */
    azos_bool ok;                /**< The data were valid in the last run. */
    azos_u16 count[ELC_M_COUNT]; /**< Persistence counters, 80 Hz runs. */
    azos_bool det[ELC_M_COUNT];  /**< Confirmed detections. */
    azos_f32 endurance_min;      /**< Battery endurance, min; ELC_ENDURANCE_NONE unless on battery only. */
} fcs_elec_t;

azos_f32 fcs_elec_endurance(const hal_elec_t *d);
void fcs_elec_monitor(fcs_elec_t *e, const hal_elec_t *d, azos_bool valid,
                      const azos_bool eng_run[HAL_ENGINES], azos_bool airborne);
void fcs_elec_tlm(const fcs_elec_t *e, fcs_elec_tlm_t *t);

#endif /* FCS_ELEC_H */
