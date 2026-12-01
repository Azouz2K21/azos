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
bool fcs_dt_overspeed(fcs_dt_t *d, uint8_t eng, bool armed, bool clear);
float fcs_dt_n2_topping(const fcs_dt_t *d, uint8_t eng, float wf_now);

/* P1, half rate (80 Hz). */
void fcs_dt_read_aircraft(fcs_dt_t *d, const hal_t *hal);
void fcs_dt_evaluate(fcs_dt_t *d, const fcs_dt_ctx_t *c);
void fcs_dt_telemetry(const fcs_dt_t *d, const float oil_press[HAL_ENGINES], fcs_dt_tlm_t *t);

/* P2. */
void fcs_dt_report_faults(fcs_p2_t *p2, const fcs_dt_status_t *s);
void fcs_dt_cas(const fcs_dt_status_t *s, bool ok, bool cond[CAS_COUNT]);

#endif /* FCS_DRIVETRAIN_H */
