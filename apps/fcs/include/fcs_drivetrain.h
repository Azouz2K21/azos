/**
 * @file fcs_drivetrain.h
 * @brief Drive-train, engine-oil and fuel monitoring (partition P1), N2 overspeed protection,
 *        fuel quantity and endurance, and the faults and crew alerts they give (partition P2).
 *        Requirements HLR-FCS-150 to HLR-FCS-169; limits in fcs_drivetrain_params.h.
 */
#ifndef FCS_DRIVETRAIN_H
#define FCS_DRIVETRAIN_H

#include "fcs_lane.h"

/* P1, full rate (160 Hz). */
void fcs_dt_read_engines(fcs_dt_t *d, const hal_t *hal);
azos_bool fcs_dt_overspeed(fcs_dt_t *d, azos_u8 eng, azos_bool armed, azos_bool clear);
azos_f32 fcs_dt_n2_topping(const fcs_dt_t *d, azos_u8 eng, azos_f32 wf_now);

/* P1, half rate (80 Hz). */
void fcs_dt_read_aircraft(fcs_dt_t *d, const hal_t *hal);
void fcs_dt_evaluate(fcs_dt_t *d, const fcs_dt_ctx_t *c);
void fcs_dt_telemetry(const fcs_dt_t *d, const azos_f32 oil_press[HAL_ENGINES], fcs_dt_tlm_t *t);

/* P2. */
void fcs_dt_report_faults(fcs_p2_t *p2, const fcs_dt_status_t *s);
void fcs_dt_cas(const fcs_dt_status_t *s, azos_bool ok, azos_bool cond[CAS_COUNT]);

#endif /* FCS_DRIVETRAIN_H */
