/* GENERATED from params/fcs_claw.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_claw_params.h
 * @brief Gains, limits and mixing of the common control-law specification, used by the three
 *        dissimilar lanes (claw_a.c, claw_b.c, claw_c.c), and the number formats of lanes B and C.
 *
 * Lane A uses the gains as azos_f32; lane B converts them to Q16.16 at compile time
 * (Q() in claw_b.c, with the frame period CLB_DT folded into the integral gains); lane C holds
 * them in its gain-set tables. Axis commands are fractions of full authority (collective 0 .. 1,
 * the others -1 .. 1), so a gain of 1/rad gives full authority at 1 rad of error.
 * docs/design/control-law-design.md section 3.8 gives the reasoning and the closed-loop poles.
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_claw.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-CLAW-001 fcs_claw_params.h shall define each parameter of params/fcs_claw.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_CLAW_PARAMS_H
#define FCS_CLAW_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Axes and integrators -------------------------------------------------------------------- */

/**
 * Axis commands of the control law: collective, longitudinal, lateral, pedal (AXIS_COLL ..
 * AXIS_PED), count.
 *
 * Valid range 4 .. 4 count. Source: definition: fcs_types.h AXIS_COLL .. AXIS_PED.
 */
#define CLAW_AXES ((azos_u32)AXIS_PED + 1u)

/**
 * Control-law integrators exchanged for equalisation: pitch, roll, yaw, heave (INT_PITCH ..
 * INT_HEAVE), count.
 *
 * Valid range 4 .. 4 count. Source: definition: fcs_types.h INT_PITCH .. INT_HEAVE.
 */
#define CLAW_INTEGRATORS ((azos_u32)INT_HEAVE + 1u)

/* ---- NORMAL law: pitch and roll attitude, yaw rate (control-law-design.md 3.2) --------------- */

/**
 * Pitch attitude gain, 1/rad.
 *
 * Full longitudinal authority at 0.30 rad (17 deg) of pitch error; with CLAW_KQ the pitch poles are
 * -3.84 +- 0.35j (zeta 0.99). Valid range 0 .. 100 1/rad. Source: design: control-law-design.md
 * 3.8.
 */
#define CLAW_KTH 3.3f

/**
 * Pitch attitude integral gain, 1/(rad s).
 *
 * Trims out a steady pitch error in about 3 s (slow pole -0.37 rad/s, below the attitude poles).
 * Valid range 0 .. 100 1/(rad s). Source: design: control-law-design.md 3.8.
 */
#define CLAW_KITH 1.0f

/**
 * Pitch rate damping, s/rad.
 *
 * Makes the pitch response critically damped with the model's control power (4.5 rad/s^2 per unit)
 * and M_q (-1.24 /s). Valid range 0 .. 100 s/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KQ 1.43f

/**
 * Roll attitude gain, 1/rad.
 *
 * Full lateral authority at 0.41 rad (24 deg) of bank error; roll poles -7.3, -4.0. Valid range 0
 * .. 100 1/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KPH 2.41f

/**
 * Roll attitude integral gain, 1/(rad s).
 *
 * Slow trim pole (-0.33 rad/s), well below the roll attitude poles. Valid range 0 .. 100 1/(rad s).
 * Source: design: control-law-design.md 3.8.
 */
#define CLAW_KIPH 0.7f

/**
 * Roll rate damping, s/rad.
 *
 * The roll axis is lighter (12.2 rad/s^2 per unit) and more damped (L_p -4.8 /s) than pitch, so it
 * needs less damping. Valid range 0 .. 100 s/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KP 0.535f

/**
 * Yaw rate gain, s/rad.
 *
 * Yaw-rate pole at -5.7 rad/s (control power 5 rad/s^2 per unit pedal, N_r -0.72 /s). Valid range 0
 * .. 100 s/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KR 1.0f

/**
 * Yaw rate integral gain, 1/rad.
 *
 * Holds the heading against the torque changes (poles -3.7, -2.0 rad/s). Valid range 0 .. 100
 * 1/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KIR 1.5f

/**
 * Collective-to-pedal feedforward, pedal per unit collective above CLAW_COLL_MID.
 *
 * More collective means more rotor torque; the feedforward adds the tail-rotor pedal at once. Zero
 * at collective 0.5, close to the hover collective 0.52. Valid range 0 .. 2. Source: design:
 * control-law-design.md 3.8.
 */
#define CLAW_KPED_FF 0.6f

/**
 * Collective at which the pedal feedforward is zero (the middle of the 0 .. 1 travel).
 *
 * Close to the hover collective 0.52, so the feedforward is small in the hover. Valid range 0 .. 1.
 * Source: design: control-law-design.md 3.2.
 */
#define CLAW_COLL_MID 0.5f

/**
 * Pitch and roll integrator limit (fraction of the cyclic authority).
 *
 * Half of the authority for trim leaves the other half to the proportional and damping terms. Valid
 * range 0 .. 1. Source: design: control-law-design.md 3.8.
 */
#define CLAW_INT_ATT 0.5f

/**
 * Yaw integrator limit (fraction of the pedal authority).
 *
 * Most of the authority: the tail rotor's trim pedal changes widely with speed and power. Valid
 * range 0 .. 1. Source: design: control-law-design.md 3.8.
 */
#define CLAW_INT_YAW 0.8f

/* ---- Heave axis (control-law-design.md 3.2) -------------------------------------------------- */

/**
 * Vertical-speed gain (collective per m/s of error), s/m.
 *
 * With CLAW_KIH: heave poles at omega_n 0.94 rad/s, zeta 0.92 (22 m/s^2 per unit collective, Z_w
 * -0.4 /s). Valid range 0 .. 10 s/m. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KH 0.06f

/**
 * Vertical-speed integral gain, 1/m.
 *
 * Valid range 0 .. 10 1/m. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KIH 0.04f

/**
 * Largest vertical-speed error used by the heave loop, m/s.
 *
 * Stops a large error from slamming the collective (commit 2df2e4d). Valid range 0 .. 20 m/s.
 * Source: design: control-law-design.md 3.8.
 */
#define CLAW_HV_ERR_MAX 4.0f

/**
 * Collective ramp added on the ground while a climb is commanded (take-off), 1/s.
 *
 * Flat pitch to the hover collective in about 2 s. Valid range 0 .. 10 1/s. Source: design:
 * control-law-design.md 3.8.
 */
#define CLAW_GROUND_RAMP 0.25f

/**
 * Ground collective (flat pitch), and the heave integrator after a reset.
 *
 * Valid range 0 .. 1. Source: design: control-law-design.md 3.8.
 */
#define CLAW_FLAT_PITCH 0.05f

/**
 * Rate at which the ground heave mode (HV_GROUND) moves the collective to flat pitch, 1/s.
 *
 * Valid range 0 .. 10 1/s. Source: design: control-law-design.md 3.2.
 */
#define CLAW_GROUND_SLEW 0.3f

/**
 * Rotor speed the collective governs to in autorotation (HV_NR_GOV), %.
 *
 * The nominal rotor speed: above it the rotor has energy to spare and the collective goes up. Valid
 * range 90 .. 110 %. Source: design: control-law-design.md 3.2.
 */
#define CLAW_NR_REF 100.0f

/**
 * Autorotation rotor-speed gain (collective per % of NR error), 1/%.
 *
 * 5 % of NR error moves the collective by 0.1. Valid range 0 .. 1 1/%. Source: design:
 * control-law-design.md 3.8.
 */
#define CLAW_KNR 0.02f

/**
 * Autorotation rotor-speed integral gain, 1/(% s).
 *
 * Valid range 0 .. 1 1/(% s). Source: design: control-law-design.md 3.8.
 */
#define CLAW_KINR 0.01f

/* ---- DEGRADED law: pitch and roll rate (control-law-design.md 3.3) --------------------------- */

/**
 * DEGRADED pitch-rate gain, s/rad.
 *
 * Poles -3.6, -1.26 rad/s. Valid range 0 .. 100 s/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KQR 0.8f

/**
 * DEGRADED pitch-rate integral gain (the integral of a rate error is an attitude error: a centred
 * stick holds the attitude), 1/rad.
 *
 * Valid range 0 .. 100 1/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KIQR 1.0f

/**
 * DEGRADED roll-rate gain, s/rad.
 *
 * Poles -8.5, -1.14 rad/s. Valid range 0 .. 100 s/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KPR 0.4f

/**
 * DEGRADED roll-rate integral gain, 1/rad.
 *
 * Valid range 0 .. 100 1/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KIPR 0.8f

/* ---- DIRECT law and the ground (control-law-design.md 3.4, 3.5) ------------------------------ */

/**
 * DIRECT-law stick gain, also the pedal gain on the ground.
 *
 * 0.6 of full authority at full stick. Valid range 0 .. 1. Source: design: control-law-design.md
 * 3.8.
 */
#define CLAW_KDIR 0.6f

/**
 * DIRECT-law pitch damping, s/rad.
 *
 * Damping without integrators: pitch pole -3.5 rad/s against -1.24 for the bare aircraft. Valid
 * range 0 .. 10 s/rad. Source: design: control-law-design.md 3.8.
 */
#define CLAW_KQD 0.5f

/**
 * DIRECT-law roll damping, s/rad.
 *
 * Roll pole -8.5 rad/s against -4.8 for the bare aircraft. Valid range 0 .. 10 s/rad. Source:
 * design: control-law-design.md 3.8.
 */
#define CLAW_KPD 0.3f

/**
 * DIRECT-law yaw damping, s/rad.
 *
 * Yaw pole -3.2 rad/s against -0.72 for the bare aircraft. Valid range 0 .. 10 s/rad. Source:
 * design: control-law-design.md 3.8.
 */
#define CLAW_KRD 0.5f

/**
 * Cyclic authority on the ground in NORMAL law (axis per unit stick).
 *
 * A helicopter on its skids cannot follow an attitude command; a reduced direct authority avoids
 * dynamic rollover. Valid range 0 .. 1. Source: design: control-law-design.md 3.5.
 */
#define CLAW_GROUND_STICK 0.3f

/* ---- Mixing (control-law-design.md 3.7) ------------------------------------------------------ */

/**
 * Collective 0 .. 1 to the symmetric -1 .. 1: z0 = CLAW_MIX_COLL (CLAW_COLL_SCALE u_coll - 1).
 *
 * 1 / CLAW_COLL_MID: the middle collective gives z0 = 0. Valid range 2 .. 2. Source: design:
 * control-law-design.md 3.7.
 */
#define CLAW_COLL_SCALE 2.0f

/**
 * Travel of the three swashplate servos per unit symmetric collective (z0).
 *
 * Leaves 1 - CLAW_MIX_COLL = CLAW_MIX_CYC of servo travel for the cyclic; the simulator decodes the
 * same geometry (sim/heli.c heli_decode_swash). Valid range 0 .. 1. Source: design:
 * control-law-design.md 3.7.
 */
#define CLAW_MIX_COLL 0.6f

/**
 * Servo travel per unit cyclic axis: forward servo against the longitudinal axis, left and right
 * servos with and against the lateral axis.
 *
 * Valid range 0 .. 1. Source: design: control-law-design.md 3.7.
 */
#define CLAW_MIX_CYC 0.4f

/* ---- Lane B number format (Q16.16, control-law-design.md 3.9) -------------------------------- */

/**
 * 1.0 in Q16.16 (16 fractional bits).
 *
 * 16 fractional bits resolve 1.5e-5 of authority; 16 integer bits hold every signal of the control
 * law (rates, angles, NR in %). Valid range 65536 .. 65536. Source: design: control-law-design.md
 * 3.9.
 */
#define CLB_ONE 65536

/**
 * Half a Q16.16 step of a 64-bit product (2^15), added before the floor division to round to
 * nearest.
 *
 * Valid range 32768 .. 32768. Source: design: control-law-design.md 3.9.
 */
#define CLB_HALF_LSB (CLB_ONE / 2)

/**
 * Q16.16 scale for the conversion of the inputs and outputs (q_from, q_to).
 *
 * Valid range 65536 .. 65536. Source: design: control-law-design.md 3.9.
 */
#define CLB_SCALE ((azos_f32)CLB_ONE)

/**
 * Q16.16 scale in double precision, for the constants built at compile time (Q() in claw_b.c).
 *
 * Valid range 65536 .. 65536. Source: design: control-law-design.md 3.9.
 */
#define CLB_SCALE_D ((azos_f64)CLB_ONE)

/**
 * Half a step, added (or taken off below zero) before the conversion to an integer rounds to
 * nearest.
 *
 * Valid range 0.5 .. 0.5. Source: design: control-law-design.md 3.9.
 */
#define CLB_ROUND 0.5f

/**
 * CLB_ROUND in double precision, for the constants built at compile time.
 *
 * Valid range 0.5 .. 0.5. Source: design: control-law-design.md 3.9.
 */
#define CLB_ROUND_D 0.5

/**
 * Scaled input from which q_from saturates to the azos_s32 range.
 *
 * 2^31 - 128, the largest azos_f32 below 2^31: every scaled value below it converts to azos_s32
 * without overflow. Valid range 2147483520 .. 2147483520. Source: design: control-law-design.md
 * 3.9.
 */
#define CLB_SAT 2147483520.0f

/**
 * Frame period in double precision, folded into lane B's integral gains and fader at compile time,
 * s.
 *
 * The same period as FCS_DT (one minor frame), without the azos_f32 rounding before the Q16.16
 * conversion. Valid range 0.001 .. 0.02 s. Source: design: control-law-design.md 3.9.
 */
#define CLB_DT ((azos_f64)AZOS_MINOR_US * 1.0e-6)

/* ---- Lane C (control-law-design.md 3.9) ------------------------------------------------------ */

/**
 * Weight of each of the two error samples of the trapezoidal (Tustin) step: x += ki dt (e + e_prev)
 * CLC_TUSTIN.
 *
 * Valid range 0.5 .. 0.5. Source: design: control-law-design.md 3.9.
 */
#define CLC_TUSTIN 0.5f

/**
 * Limit of lane C's heave Tustin step before the 0 .. 1 clamp.
 *
 * The 0 .. 1 clamp that follows decides the result; any limit of 1 or more gives the same
 * integrator. Valid range 1 .. 10. Source: design: control-law-design.md 3.9.
 */
#define CLC_HEAVE_STEP_LIM 2.0f

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((CLAW_AXES) >= 4u) && ((CLAW_AXES) <= 4u), prm_CLAW_AXES);
AZOS_STATIC_ASSERT(((CLAW_INTEGRATORS) >= 4u) && ((CLAW_INTEGRATORS) <= 4u), prm_CLAW_INTEGRATORS);
AZOS_STATIC_ASSERT(((CLB_ONE) >= 65536) && ((CLB_ONE) <= 65536), prm_CLB_ONE);
AZOS_STATIC_ASSERT(((CLB_HALF_LSB) >= 32768) && ((CLB_HALF_LSB) <= 32768), prm_CLB_HALF_LSB);

#endif /* FCS_CLAW_PARAMS_H */
