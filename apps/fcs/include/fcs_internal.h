/**
 * @file fcs_internal.h
 * @brief Process entry points and services shared between FCS modules.
 */
#ifndef FCS_INTERNAL_H
#define FCS_INTERNAL_H

#include "fcs_lane.h"
#include "fcs_tail_params.h"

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

/* The vision computer's reports in the lane (fcs_vis_lane.c), in the FMS process. */
void fcs_vis_lane_in(fcs_lane_t *l);
void fcs_vis_lane_out(fcs_lane_t *l);

/* P1 processes. */
void fcs_proc_engine(void *arg);
void fcs_proc_eng_monitor(void *arg);

/* P2 processes and slack. */
void fcs_proc_cbit(void *arg);
void fcs_proc_os_health(void *arg);
void fcs_proc_faults(void *arg);
void fcs_proc_bit(void *arg);
azos_bool fcs_slack_health(void *arg);

/* P3 processes. */
void fcs_proc_telemetry(void *arg);
void fcs_proc_maint_io(void *arg);

/* Voting (fcs_vote.c). */
azos_f32 fcs_vote_value(const azos_f32 v[HAL_LANES], const azos_bool use[HAL_LANES], azos_bool angle,
                        azos_u8 *n_used);
azos_bool fcs_vote_majority(const azos_bool v[HAL_LANES], const azos_bool use[HAL_LANES]);
void fcs_vote_sensors(fcs_p0_t *p0);
void fcs_nav_anchor(fcs_p0_t *p0);
void fcs_nav_delta(const fcs_p0_t *p0, hal_geo_t to, azos_f32 *dn, azos_f32 *de);

/* Tactile cues of the active inceptors (fcs_cue.c). */
void fcs_cue_compute(fcs_p0_t *p0);
void fcs_cue_pack(const fcs_p0_t *p0, ccdl_cmd_msg_t *m);
void fcs_cue_output(fcs_lane_t *l, const azos_bool take[HAL_LANES]);
/* Input conditioning (fcs_cond.c). */
void fcs_bq_lowpass(fcs_bq_coef_t *c, azos_f32 fc, azos_f32 fs);
void fcs_bq_notch(fcs_bq_coef_t *c, azos_f32 f0, azos_f32 q, azos_f32 fs);
azos_f32 fcs_bq_run(fcs_bq_state_t *s, const fcs_bq_coef_t *c, azos_f32 x, azos_bool *diverged);
azos_f32 fcs_air_cas(azos_f32 qc);
azos_f32 fcs_air_alt(azos_f32 ps);
azos_f32 fcs_air_mach(azos_f32 qc, azos_f32 ps);
void fcs_cond_input(fcs_p0_t *p0, ccdl_sensor_msg_t *m);
void fcs_cond_pilot(fcs_p0_t *p0);
azos_bool fcs_cond_invalid(fcs_p0_t *p0, azos_u8 g, azos_u8 lane, azos_bool invalid);
void fcs_cond_cbit(fcs_p2_t *p2, const msg_fcs_status_t *s, azos_u8 lane);

/* Health services used by several P2 modules. */
void fcs_fault_set(fcs_p2_t *p2, fcs_fault_t code, azos_u8 detail, azos_bool active);
void fcs_maint_step(fcs_lane_t *l);
void fcs_maint_command(fcs_lane_t *l, const azos_char *line);
void fcs_maint_reply(fcs_lane_t *l, const azos_char *text);
const azos_char *fcs_fault_name(azos_u16 code);
void fcs_bit_pbit_step(fcs_lane_t *l);
void fcs_bit_ibit_start(fcs_lane_t *l);
void fcs_bit_ibit_step(fcs_lane_t *l);
void fcs_log_init(fcs_lane_t *l);
azos_bool fcs_log_write_pending(fcs_lane_t *l);
void fcs_log_clear(fcs_lane_t *l);
azos_bool fcs_log_read(fcs_lane_t *l, azos_u16 age, azos_char *line, azos_u32 size);
azos_bool fcs_log_read_site(fcs_lane_t *l, azos_u16 age, azos_char *line, azos_u32 size);

/* Actuator health (fcs_act_health.c). */
void fcs_act_cbit(fcs_lane_t *l);
void fcs_act_cas(const fcs_lane_t *l, azos_bool cond[CAS_COUNT]);

/* Electrical power system monitoring (fcs_elec.c). */
void fcs_elec_cbit(fcs_lane_t *l);
void fcs_elec_cas(const fcs_p2_t *p2, azos_bool cond[CAS_COUNT]);

/* Control-law implementations (apps/fcs/lanes). */
void fcs_tail_step(fcs_lane_t *l);
azos_bool fcs_tail_band_speed(const fcs_p0_t *p0, azos_f32 *spd);
void fcs_tail_cbit(fcs_p2_t *p2, const msg_fcs_status_t *s);

extern const fcs_claw_ops_t fcs_claw_a;
extern const fcs_claw_ops_t fcs_claw_b;
extern const fcs_claw_ops_t fcs_claw_c;

#endif /* FCS_INTERNAL_H */
