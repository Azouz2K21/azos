/**
 * @file fcs_internal.h
 * @brief Process entry points and services shared between FCS modules.
 */
#ifndef FCS_INTERNAL_H
#define FCS_INTERNAL_H

#include "fcs_lane.h"

/* Partition initialisation hooks. */
void fcs_p0_init(void *arg, azos_start_t start);
void fcs_p1_init(void *arg, azos_start_t start);
void fcs_p2_init(void *arg, azos_start_t start);
void fcs_p3_init(void *arg, azos_start_t start);

/* P0 processes. */
void fcs_proc_input(void *arg);
void fcs_proc_vote(void *arg);
void fcs_proc_nav(void *arg);
void fcs_proc_modes(void *arg);
void fcs_proc_guidance(void *arg);
void fcs_proc_fms(void *arg);
void fcs_proc_claw(void *arg);
void fcs_proc_output(void *arg);

/* P1 processes. */
void fcs_proc_engine(void *arg);
void fcs_proc_eng_monitor(void *arg);

/* P2 processes and slack. */
void fcs_proc_cbit(void *arg);
void fcs_proc_os_health(void *arg);
void fcs_proc_faults(void *arg);
void fcs_proc_bit(void *arg);
bool fcs_slack_health(void *arg);

/* P3 processes. */
void fcs_proc_telemetry(void *arg);
void fcs_proc_maint_io(void *arg);

/* Voting (fcs_vote.c). */
float fcs_vote_value(const float v[HAL_LANES], const bool use[HAL_LANES], bool angle,
                     uint8_t *n_used);
bool fcs_vote_majority(const bool v[HAL_LANES], const bool use[HAL_LANES]);
void fcs_vote_sensors(fcs_p0_t *p0);

/* Tactile cues of the active inceptors (fcs_cue.c). */
void fcs_cue_compute(fcs_p0_t *p0);
void fcs_cue_pack(const fcs_p0_t *p0, ccdl_cmd_msg_t *m);
void fcs_cue_output(fcs_lane_t *l, const bool use[HAL_LANES]); /* rules: allow TYPES -- until azos_types.h */
/* Input conditioning (fcs_cond.c). */
void fcs_bq_lowpass(fcs_bq_coef_t *c, float fc, float fs);
void fcs_bq_notch(fcs_bq_coef_t *c, float f0, float q, float fs);
float fcs_bq_run(fcs_bq_state_t *s, const fcs_bq_coef_t *c, float x, bool *diverged);
float fcs_air_cas(float qc);
float fcs_air_alt(float ps);
float fcs_air_mach(float qc, float ps);
void fcs_cond_input(fcs_p0_t *p0, ccdl_sensor_msg_t *m);
void fcs_cond_pilot(fcs_p0_t *p0);
bool fcs_cond_invalid(fcs_p0_t *p0, uint8_t g, uint8_t lane, bool invalid);
void fcs_cond_cbit(fcs_p2_t *p2, const msg_fcs_status_t *s, uint8_t lane);

/* Health services used by several P2 modules. */
void fcs_fault_set(fcs_p2_t *p2, fcs_fault_t code, uint8_t detail, bool active);
void fcs_maint_step(fcs_lane_t *l);
void fcs_maint_command(fcs_lane_t *l, const char *line);
void fcs_maint_reply(fcs_lane_t *l, const char *text);
const char *fcs_fault_name(uint8_t code); /* rules: allow TYPES -- until azos_types.h */
void fcs_bit_pbit_step(fcs_lane_t *l);
void fcs_bit_ibit_start(fcs_lane_t *l);
void fcs_bit_ibit_step(fcs_lane_t *l);
void fcs_log_init(fcs_lane_t *l);
bool fcs_log_write_pending(fcs_lane_t *l);
void fcs_log_clear(fcs_lane_t *l);
bool fcs_log_read(fcs_lane_t *l, uint16_t age, char *line, uint32_t size);

/* Actuator health (fcs_act_health.c). */
void fcs_act_cbit(fcs_lane_t *l);
void fcs_act_cas(const fcs_lane_t *l, bool cond[CAS_COUNT]);

/* Control-law implementations (apps/fcs/lanes). */
extern const fcs_claw_ops_t fcs_claw_a;
extern const fcs_claw_ops_t fcs_claw_b;
extern const fcs_claw_ops_t fcs_claw_c;

#endif /* FCS_INTERNAL_H */
