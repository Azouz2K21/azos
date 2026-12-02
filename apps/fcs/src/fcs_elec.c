/**
 * @file fcs_elec.c
 * @brief Partition P2: monitoring of the aircraft's electrical power system. See fcs_elec.h.
 */
#include <string.h>

#include "fcs_elec.h"
#include "fcs_fault_log.h"
#include "fcs_internal.h"

#define AZOS_FILE_ID AZOS_FILE_FCS_ELEC

/**
 * @brief Battery endurance at the present discharge current.
 *
 * @llr LLR-FCS-ELC-001 With a battery current above ELC_BAT_DISCH_A, fcs_elec_endurance shall
 *      return the charge above ELC_SOC_RESERVE (state of charge less the reserve, as a fraction
 *      of ELC_BAT_CAP_AH) divided by the current, in minutes, not below 0 and not above
 *      ELC_ENDURANCE_MAX_MIN; otherwise it shall return ELC_ENDURANCE_MAX_MIN.
 * @trace HLR-FCS-276
 */
azos_f32 fcs_elec_endurance(const hal_elec_t *d)
{
    azos_f32 out = ELC_ENDURANCE_MAX_MIN;
    if (d->bat_amps > ELC_BAT_DISCH_A) {
        azos_f32 usable_ah = ((d->bat_soc - ELC_SOC_RESERVE) / ELC_PCT) * ELC_BAT_CAP_AH;
        azos_f32 minutes = (usable_ah > 0.0f) ? ((usable_ah / d->bat_amps) * ELC_MIN_PER_H) : 0.0f;
        out = (minutes < ELC_ENDURANCE_MAX_MIN) ? minutes : ELC_ENDURANCE_MAX_MIN;
    }
    return out;
}

/**
 * @brief Count the persistence of one monitor.
 *
 * @llr LLR-FCS-ELC-002 confirm shall count the consecutive runs in which the condition is true
 *      (saturating), clear the count when it is false, and set the monitor's detection while the
 *      condition is true and the count has reached the limit.
 * @trace HLR-FCS-275
 */
static void confirm(fcs_elec_t *e, fcs_elec_mon_t m, azos_bool cond, azos_u32 limit)
{
    if (!cond) {
        e->count[m] = 0u;
    } else if (e->count[m] < AZOS_U16_MAX) {
        e->count[m]++;
    } else {
        /* saturated */
    }
    e->det[m] = cond && ((azos_u32)e->count[m] >= limit);
}

/**
 * @brief Run the monitors of the electrical power system on one sample.
 *
 * @llr LLR-FCS-ELC-003 fcs_elec_monitor shall confirm "data" after ELC_PERSIST_DATA runs without
 *      valid data. With invalid data every other detection, the last valid data and the
 *      endurance shall stay as they are.
 * @llr LLR-FCS-ELC-004 With valid data it shall keep the data and confirm: a generator off line
 *      while its engine runs, after ELC_PERSIST_GEN; a bus (DC BUS 1, DC BUS 2, essential bus)
 *      below ELC_BUS_OFF_V, after ELC_PERSIST_BUS; the battery not connected, and each bus tie
 *      open, after ELC_PERSIST_BATT; the battery discharging (current above ELC_BAT_DISCH_A) with
 *      a generator or external power on line, after ELC_PERSIST_DISCH.
 * @llr LLR-FCS-ELC-005 "Battery only" is: no generator and no external power on line and the
 *      battery discharging. While it is so the endurance shall be fcs_elec_endurance, otherwise
 *      ELC_ENDURANCE_NONE. Battery only in flight or with an engine running shall be confirmed
 *      after ELC_PERSIST_BATT, and with an endurance below ELC_ENDURANCE_LOW_MIN "battery low"
 *      shall be confirmed after ELC_PERSIST_BATT.
 * @trace HLR-FCS-275, HLR-FCS-276
 */
void fcs_elec_monitor(fcs_elec_t *e, const hal_elec_t *d, azos_bool valid,
                      const azos_bool eng_run[HAL_ENGINES], azos_bool airborne)
{
    confirm(e, ELC_M_DATA, !valid, ELC_PERSIST_DATA);
    e->ok = valid;
    if (valid) {
        azos_bool gen1 = (d->status & (azos_u16)HAL_ELEC_ST_GEN1) != 0u;
        azos_bool gen2 = (d->status & (azos_u16)HAL_ELEC_ST_GEN2) != 0u;
        azos_bool ext = (d->status & (azos_u16)HAL_ELEC_ST_EPU) != 0u;
        azos_bool disch = d->bat_amps > ELC_BAT_DISCH_A;
        azos_bool only = !gen1 && !gen2 && !ext && disch;
        azos_bool need = airborne || eng_run[0] || eng_run[1];
        e->d = *d;
        e->endurance_min = only ? fcs_elec_endurance(d) : ELC_ENDURANCE_NONE;
        confirm(e, ELC_M_GEN1, !gen1 && eng_run[0], ELC_PERSIST_GEN);
        confirm(e, ELC_M_GEN2, !gen2 && eng_run[1], ELC_PERSIST_GEN);
        confirm(e, ELC_M_BUS1, d->bus_volts[HAL_ELEC_BUS1] < ELC_BUS_OFF_V, ELC_PERSIST_BUS);
        confirm(e, ELC_M_BUS2, d->bus_volts[HAL_ELEC_BUS2] < ELC_BUS_OFF_V, ELC_PERSIST_BUS);
        confirm(e, ELC_M_ESS, d->bus_volts[HAL_ELEC_ESS] < ELC_BUS_OFF_V, ELC_PERSIST_BUS);
        confirm(e, ELC_M_BATT_ONLY, only && need, ELC_PERSIST_BATT);
        confirm(e, ELC_M_BATT_LOW, only && need && (e->endurance_min < ELC_ENDURANCE_LOW_MIN), ELC_PERSIST_BATT);
        confirm(e, ELC_M_BATT_OFF, (d->status & (azos_u16)HAL_ELEC_ST_BAT) == 0u, ELC_PERSIST_BATT);
        confirm(e, ELC_M_BATT_DISCH, (gen1 || gen2 || ext) && disch, ELC_PERSIST_DISCH);
        confirm(e, ELC_M_TIE1, (d->status & (azos_u16)HAL_ELEC_ST_TIE1) == 0u, ELC_PERSIST_BATT);
        confirm(e, ELC_M_TIE2, (d->status & (azos_u16)HAL_ELEC_ST_TIE2) == 0u, ELC_PERSIST_BATT);
    }
}

/**
 * @brief Whether an engine control state is a running engine (its generator can be on line).
 *
 * @llr LLR-FCS-ELC-006 eng_running shall be true for the states IDLE, FLY and OEI.
 * @trace HLR-FCS-275
 */
static azos_bool eng_running(azos_u8 st)
{
    return (st == (azos_u8)ENG_IDLE) || (st == (azos_u8)ENG_FLY) || (st == (azos_u8)ENG_OEI);
}

/**
 * @brief Read the electrical power system, run its monitors and report their faults.
 *
 * @llr LLR-FCS-ELC-007 fcs_elec_cbit shall read the electrical data through the HAL (invalid when
 *      the read does not return HAL_OK), take an engine as running from the engine status when
 *      it is available, take the aircraft as airborne when the FCS status is available and
 *      reports no weight on wheels, and run fcs_elec_monitor.
 * @llr LLR-FCS-ELC-008 It shall then report FLT_ELEC_DATA, FLT_ELEC_GEN_OFF (detail 0, 1),
 *      FLT_ELEC_BUS_OFF (detail 0 DC BUS 1, 1 DC BUS 2, 2 essential bus), FLT_ELEC_BATT_ONLY,
 *      FLT_ELEC_BATT_LOW, FLT_ELEC_BATT_OFF, FLT_ELEC_BATT_DISCH and FLT_ELEC_TIE_OPEN (detail 0,
 *      1) as detected or not, each from its monitor. On a platform whose HAL has no electrical
 *      read it shall report nothing.
 * @trace HLR-FCS-061, HLR-FCS-275, HLR-HAL-080
 */
void fcs_elec_cbit(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    fcs_elec_t *e = &p2->elec;
    const hal_ops_t *h = l->hal->ops;
    hal_elec_t d;
    azos_bool run[HAL_ENGINES];
    azos_u8 i;

    if (h->elec_read != NULL) {
        azos_bool valid;
        (void)memset(&d, 0, sizeof(d));
        valid = (h->elec_read(l->hal->ctx, &d) == HAL_OK);
        for (i = 0u; i < HAL_ENGINES; i++) {
            run[i] = p2->eng_ok && eng_running(p2->eng.state[i]);
        }
        fcs_elec_monitor(e, &d, valid, run, p2->fcs_ok && !p2->fcs.on_ground);
        FCS_FAULT_IF(p2, FLT_ELEC_DATA, 0u, e->det[ELC_M_DATA]);
        FCS_FAULT_IF(p2, FLT_ELEC_GEN_OFF, 0u, e->det[ELC_M_GEN1]);
        FCS_FAULT_IF(p2, FLT_ELEC_GEN_OFF, 1u, e->det[ELC_M_GEN2]);
        FCS_FAULT_IF(p2, FLT_ELEC_BUS_OFF, (azos_u8)HAL_ELEC_BUS1, e->det[ELC_M_BUS1]);
        FCS_FAULT_IF(p2, FLT_ELEC_BUS_OFF, (azos_u8)HAL_ELEC_BUS2, e->det[ELC_M_BUS2]);
        FCS_FAULT_IF(p2, FLT_ELEC_BUS_OFF, (azos_u8)HAL_ELEC_ESS, e->det[ELC_M_ESS]);
        FCS_FAULT_IF(p2, FLT_ELEC_BATT_ONLY, 0u, e->det[ELC_M_BATT_ONLY]);
        FCS_FAULT_IF(p2, FLT_ELEC_BATT_LOW, 0u, e->det[ELC_M_BATT_LOW]);
        FCS_FAULT_IF(p2, FLT_ELEC_BATT_OFF, 0u, e->det[ELC_M_BATT_OFF]);
        FCS_FAULT_IF(p2, FLT_ELEC_BATT_DISCH, 0u, e->det[ELC_M_BATT_DISCH]);
        FCS_FAULT_IF(p2, FLT_ELEC_TIE_OPEN, 0u, e->det[ELC_M_TIE1]);
        FCS_FAULT_IF(p2, FLT_ELEC_TIE_OPEN, 1u, e->det[ELC_M_TIE2]);
    }
}

/**
 * @brief Crew alerts of the electrical power system.
 *
 * @llr LLR-FCS-ELC-009 fcs_elec_cas shall set GEN 1 DISCON and GEN 2 DISCON from the generator
 *      detections, DC BUS 1 OFF, DC BUS 2 OFF and ESS BUS OFF from the bus detections, BATT ONLY,
 *      BATT LOW, BATT DISCON and BATT DISCH from the battery detections, and BUS TIE OPEN when
 *      either bus tie is detected open.
 * @trace HLR-FCS-072, HLR-FCS-277
 */
void fcs_elec_cas(const fcs_p2_t *p2, azos_bool cond[CAS_COUNT])
{
    const fcs_elec_t *e = &p2->elec;
    cond[CAS_GEN1_DISCON] = e->det[ELC_M_GEN1];
    cond[CAS_GEN2_DISCON] = e->det[ELC_M_GEN2];
    cond[CAS_BUS1_OFF] = e->det[ELC_M_BUS1];
    cond[CAS_BUS2_OFF] = e->det[ELC_M_BUS2];
    cond[CAS_ESS_OFF] = e->det[ELC_M_ESS];
    cond[CAS_BATT_ONLY] = e->det[ELC_M_BATT_ONLY];
    cond[CAS_BATT_LOW] = e->det[ELC_M_BATT_LOW];
    cond[CAS_BATT_DISCON] = e->det[ELC_M_BATT_OFF];
    cond[CAS_BATT_DISCH] = e->det[ELC_M_BATT_DISCH];
    cond[CAS_BUS_TIE_OPEN] = e->det[ELC_M_TIE1] || e->det[ELC_M_TIE2];
}

/**
 * @brief Telemetry of the electrical power system.
 *
 * @llr LLR-FCS-ELC-010 fcs_elec_tlm shall give the last valid data, the endurance, the validity
 *      of the data and one bit per confirmed detection, bit m for monitor m.
 * @trace HLR-FCS-090, HLR-FCS-278
 */
void fcs_elec_tlm(const fcs_elec_t *e, fcs_elec_tlm_t *t)
{
    azos_u8 m;
    t->d = e->d;
    t->endurance_min = e->endurance_min;
    t->ok = e->ok ? 1u : 0u;
    t->pad = 0u;
    t->det = 0u;
    for (m = 0u; m < (azos_u8)ELC_M_COUNT; m++) {
        if (e->det[m]) {
            t->det = (azos_u16)(t->det | (azos_u16)(1u << m));
        }
    }
}
