/* GENERATED from params/fcs_nav.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_nav_params.h
 * @brief Constants of the navigation filters and air-data reliability monitors (fcs_nav.c).
 *
 * Each value gives its unit and its design reason (docs/design/noise-models.md).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_nav.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-NAV-001 fcs_nav_params.h shall define each parameter of params/fcs_nav.ini with
 *      the value and type written there, and the compilation shall stop when an integer parameter
 *      is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_NAV_PARAMS_H
#define FCS_NAV_PARAMS_H

#include "fcs_types.h"

/* ---- Horizontal complementary filter (inertial + GNSS) --------------------------------------- */

/**
 * GNSS delay compensation, frames.
 *
 * 100 ms: receiver latency 30-80 ms + half of the 10 Hz update. Source: design: noise-models.md
 * section 4 (16-frame, 100 ms buffer).
 */
#define FNP_DELAY 16u

/**
 * Velocity correction from the velocity innovation, 1/s.
 *
 * Source: design: noise-models.md section 4 (Kv 0.8/s).
 */
#define FNP_KV 0.8f

/**
 * Velocity correction from the position innovation, 1/s^2.
 *
 * Source: design: noise-models.md section 4 (Kpv 0.1/s^2).
 */
#define FNP_KPV 0.1f

/**
 * Position correction from the position innovation, 1/s.
 *
 * Source: design: noise-models.md section 4 (Kp 0.5/s).
 */
#define FNP_KP 0.5f

/**
 * GNSS position innovation gate, m.
 *
 * above 3 x the common-mode error at level high. Source: design: noise-models.md section 4 (gates
 * 30 m and 5 m/s).
 */
#define FNP_GATE_POS 30.0f

/**
 * GNSS velocity innovation gate, m/s.
 *
 * Source: design: noise-models.md section 4 (gates 30 m and 5 m/s).
 */
#define FNP_GATE_VEL 5.0f

/**
 * Frames of continuous rejection before the filter is reset to the GNSS, frames.
 *
 * 2 s: a consistent GNSS outweighs the inertial estimate, whose drift after a 5 s coast stays
 * inside the gates. Source: design: SRS-HLR.md HLR-FCS-118.
 */
#define FNP_REJECT_RESET FCS_FRAMES(2000u)

/**
 * Frames of continuous rejection before it is reported, frames.
 *
 * 1 s: a single bad epoch is not reported. Source: design: SRS-HLR.md HLR-FCS-118.
 */
#define FNP_REJECT_REPORT FCS_FRAMES(1000u)

/**
 * Inertial coasting allowed without GNSS (5 s), frames.
 *
 * Short GNSS outages must not drop the hold modes. Source: design: SRS-HLR.md HLR-FCS-114.
 */
#define FNP_COAST FCS_FRAMES(5000u)

/**
 * Consecutive frames using the GNSS before the filter counts as settled, frames.
 *
 * 5 s, about 3.5 time constants. Source: analysis: 5 s, about 3.5 time constants. Status: imported.
 */
#define FNP_SETTLE FCS_FRAMES(5000u)

/**
 * Filter states beyond this magnitude count as diverged.
 *
 * Far beyond any real state (1000 km, 1000 km/s), so divergence is found long before an overflow.
 * Source: assumed. Status: assumed.
 */
#define FNP_FINITE_MAX 1.0e6f

/**
 * Distance north, south, east or west of the navigation anchor at which the anchor is moved to the
 * aircraft, m.
 *
 * The position estimates are metres from the anchor on a plane (north = radius x latitude
 * difference, east = that x cos(anchor latitude) x longitude difference). Within 500 m the plane
 * differs from the sphere by 500 x 500 x tan(latitude) / radius: 3 cm at 35 deg, 11 cm at 70 deg,
 * and single precision resolves 0.03 mm, at any distance from the start of the flight. Valid range
 * 50.0 .. 5000.0 m. Source: analysis: long-range-navigation.md section 3.
 */
#define FNP_ANCHOR_D 500.0f

/* ---- Vertical complementary filter (inertial + GNSS, barometric back-up) --------------------- */

/**
 * Vertical-speed correction from the vertical-speed innovation, 1/s.
 *
 * as before. Source: design. Status: imported.
 */
#define FNP_K_HDOT 1.2f

/**
 * Altitude correction from the altitude innovation, 1/s.
 *
 * as before. Source: design. Status: imported.
 */
#define FNP_K_ALT 0.8f

/**
 * Barometric-minus-GNSS altitude bias estimator time constant, s.
 *
 * Source: design: noise-models.md section 4 (barometric bias with tau 60 s).
 */
#define FNP_BARO_TAU 60.0f

/**
 * Frames with GNSS and air data valid before the barometric bias is initialised (1 s), frames.
 *
 * Lets the air data and GNSS settle after power-up before the bias is taken. Source: assumed.
 * Status: assumed.
 */
#define FNP_BARO_INIT FCS_FRAMES(1000u)

/**
 * Largest radar-altimeter height used, m.
 *
 * as before. Source: design. Status: imported.
 */
#define FNP_RADALT_MAX 400.0f

/**
 * Least height above ground at which a radar altimeter's no computed data is confirmed out of
 * range: the voted radar height of another radar that tracks, or the height above ground without
 * the radar when none tracks, m.
 *
 * The radar altimeter tracks to 2500 ft (762 m) and sends no computed data above it
 * (docs/icd/avionics-buses.md, label 164). While another radar tracks below this height, a radar
 * without data is failed (the cross-check of HLR-FCS-350). When none tracks, the height above
 * ground without the radar (altitude above the flight plan's aerodrome or the ground last learned,
 * LLR-FCS-NAV-202) must be at least this to use that height; below it, or without it, the height
 * above ground is declared invalid (HLR-FCS-351), since the radars and the reference disagree and
 * either may be wrong. 162 m below the range: the returns weaken near the top of the range; well
 * above FNP_RADALT_MAX (400 m), the highest radar height used. Valid range 0 .. 762 m. Source:
 * design. Status: assumed.
 */
#define FNP_RA_OOR_MIN 600.0f

/**
 * Time for which no radar tracks and the height without the radar does not confirm the radars out
 * of range before the height above ground is declared invalid (2 s), frames.
 *
 * The radar altimeter's own invalid persistence (2 s, HLR-FCS-103): a radar that loses its track
 * for a moment near the top of its range, or the votes changing over as the radars lose their
 * tracks one after the other, does not declare the height invalid. Source: design: SRS-HLR.md
 * HLR-FCS-351. Status: assumed.
 */
#define FNP_HGT_PERSIST FCS_FRAMES(2000u)

/**
 * Hysteresis above FNP_RA_OOR_MIN of the height without the radar that ends a declaration of an
 * invalid height above ground, m.
 *
 * A climb or descent at FNP_RA_OOR_MIN with the altitude's noise (a few metres) does not switch the
 * declaration on and off; 20 m is 10 s of climb at the slowest rate the FMS flies (2 m/s) and far
 * less than the 162 m to the top of the range. Valid range 0 .. 162 m. Source: design: SRS-HLR.md
 * HLR-FCS-351. Status: assumed.
 */
#define FNP_HGT_HYST 20.0f

/**
 * Bank or pitch beyond which a radar altimeter without a track is expected (its beam misses the
 * ground) and does not count toward declaring the height above ground invalid, rad.
 *
 * 25 deg. A radar altimeter's antennas track within about 40 deg of bank and pitch and lose the
 * ground beyond (the simulated radar loses its track at 40 deg and drops out more often from 25
 * deg: sim NZP_RA_ATT_MAX, NZP_RA_DROP_ATT). An upset or a steep turn low down is not a
 * disagreement between the radars and the height without them: the height without the radar is kept
 * there, as the radar altimeters themselves only stop tracking. Valid range 0 .. 0.7 rad. Source:
 * design: SRS-HLR.md HLR-FCS-351. Status: assumed.
 */
#define FNP_HGT_ATT 0.436f

/**
 * Longest time for which an attitude beyond FNP_HGT_ATT keeps the height without the radar in use
 * while no radar tracks (10 s); after it the height is declared invalid as within the beam, frames.
 *
 * The longest unusual attitude a recovery should take: an upset is recovered within a few seconds
 * (the attitude envelope and its references, HLR-FCS-333, 334), and a steep turn held longer than
 * that is a manoeuvre (a 30 deg orbit at 40 m/s takes 44 s). Beyond it the held height would again
 * be the stale elevation measured elsewhere that HLR-FCS-351 does not fly on. Source: design:
 * SRS-HLR.md HLR-FCS-351. Status: assumed.
 */
#define FNP_HGT_BEAM_HOLD FCS_FRAMES(10000u)

/**
 * Frames before a vertical filter started on an unbiased pressure altitude is valid, frames.
 *
 * 1 s: two FCP_RATE_TAU. Source: design: noise-models.md section 4 (valid only after 1 s).
 */
#define FNP_V_ALIGN FCS_FRAMES(1000u)

/**
 * Radar-aided altitude below this radar height, m.
 *
 * low hover and landing: GNSS height noise of 1-2 m with multipath near the ground is too large.
 * Source: analysis: low hover and landing: GNSS height noise of 1-2 m with multipath. Status:
 * imported.
 */
#define FNP_RA_AID_MAX 50.0f

/**
 * Ground elevation estimator time constant at and above FNP_GROUND_SPEED, s.
 *
 * averages GNSS height noise. Source: analysis: averages GNSS height noise. Status: imported.
 */
#define FNP_GROUND_TAU 30.0f

/**
 * Ground speed below which the ground elevation time constant grows as 1 / speed, m/s.
 *
 * averaging over 300 m of track; with the 30 s time constant in a hover the height followed the
 * GNSS height error, 27-40 m in a 30 m hover at level high. Source: design: noise-models.md section
 * 4 (tau 30 s at and above 10 m/s).
 */
#define FNP_GROUND_SPEED 10.0f

/**
 * Frames without radar aiding after which the ground elevation estimate restarts (2 s), frames.
 *
 * Same time as the radar altimeter invalid persistence (2 s, noise-models.md section 3). Source:
 * assumed. Status: assumed.
 */
#define FNP_RA_STALE FCS_FRAMES(2000u)

/* ---- Air data, wind and reliability monitors ------------------------------------------------- */

/**
 * Wind estimator time constant, s.
 *
 * Source: design: SRS-HLR.md HLR-FCS-110.
 */
#define FNP_WIND_TAU 60.0f

/**
 * Wind estimated only above this true airspeed, m/s.
 *
 * Source: design: SRS-HLR.md HLR-FCS-110.
 */
#define FNP_WIND_TAS_MIN 15.0f

/**
 * Wind estimate frozen while airspeed and predicted airspeed differ by more than this, m/s.
 *
 * half the disagreement threshold, so a failing pitot does not drag the wind along. Source: design:
 * noise-models.md section 4 (wind frozen while the difference exceeds 5 m/s).
 */
#define FNP_WIND_FREEZE 5.0f

/**
 * Airspeed checked when the measured or predicted airspeed exceeds this, m/s.
 *
 * Source: analysis: Airspeed checked when the measured or predicted airspeed exceeds. Status:
 * imported.
 */
#define FNP_IAS_CHECK_MIN 20.0f

/**
 * Airspeed minus (GNSS velocity - wind) beyond this is a disagreement, m/s.
 *
 * A blocked pitot or static port gives a plausible but wrong airspeed in all lanes at once, which
 * the vote cannot find. Source: design: SRS-HLR.md HLR-FCS-115.
 */
#define FNP_IAS_DIFF 10.0f

/**
 * Disagreement persistence before airspeed is unreliable (3 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-115.
 */
#define FNP_IAS_PERSIST FCS_FRAMES(3000u)

/**
 * Agreement persistence before an unreliable declaration clears (10 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-115, HLR-FCS-116, HLR-FCS-117.
 */
#define FNP_CLEAR_PERSIST FCS_FRAMES(10000u)

/**
 * Pressure altitude minus bias minus GNSS altitude beyond this is a disagreement, m.
 *
 * A blocked static port freezes the pressure altitude and vertical speed in all lanes at once.
 * Source: design: SRS-HLR.md HLR-FCS-116.
 */
#define FNP_BARO_ALT_DIFF 60.0f

/**
 * Pressure vertical speed minus GNSS vertical speed: fixed part, m/s.
 *
 * Source: design: SRS-HLR.md HLR-FCS-116.
 */
#define FNP_BARO_VS_DIFF 3.0f

/**
 * ... plus this fraction of the GNSS vertical speed.
 *
 * The pressure vertical speed error grows with the temperature deviation from ISA. Source: design:
 * HLR-FCS-116 (3 m/s plus 20 %).
 */
#define FNP_BARO_VS_REL 0.2f

/**
 * Barometric disagreement persistence (5 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-116.
 */
#define FNP_BARO_PERSIST FCS_FRAMES(5000u)

/**
 * Magnetic minus AHRS heading beyond this is a disagreement, rad.
 *
 * 10 deg. Source: design: SRS-HLR.md HLR-FCS-117.
 */
#define FNP_HDG_DIFF 0.1745329f

/**
 * Heading disagreement persistence (5 s), frames.
 *
 * Source: design: SRS-HLR.md HLR-FCS-117.
 */
#define FNP_HDG_PERSIST FCS_FRAMES(5000u)

/**
 * Magnetic heading computed only below this bank and pitch, rad.
 *
 * 40 deg. Source: analysis: Magnetic heading computed only below this bank and pitch, rad. Status:
 * imported.
 */
#define FNP_MAG_ATT_MAX 0.7f

/* ---- Sideslip estimate from the lateral specific force (control-law-design.md 5.5) ----------- */

/**
 * Aircraft mass used to turn the lateral specific force into a side force, kg.
 *
 * Reference mass of the aircraft model (HELI_MASS); 20 % of mass error is about 1 deg of sideslip
 * at 50 m/s. Valid range 1000 .. 5000 kg. Source: assumed: data of the aircraft model,
 * params/sim_heli.ini HELI_MASS. Status: assumed.
 */
#define FNP_SLIP_MASS 2700.0f

/**
 * Tail rotor thrust per degree of blade pitch at 100 % rotor speed and sea-level density, N/deg.
 *
 * Valid range 0 .. 5000 N/deg. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_K_TR. Status: assumed.
 */
#define FNP_SLIP_TR_K 250.0f

/**
 * Rotor speed at which the tail rotor thrust constants are given, %.
 *
 * Valid range 50 .. 150 %. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_K_TR (thrust at 100 % rotor speed). Status: assumed.
 */
#define FNP_SLIP_NR_REF 100.0f

/**
 * Tail rotor thrust lost per m/s of sideways airspeed at the tail, at 100 % rotor speed and
 * sea-level density, N s/m.
 *
 * Valid range 0 .. 5000 N s/m. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_KV_TR. Status: assumed.
 */
#define FNP_SLIP_TR_KV 120.0f

/**
 * Tail rotor blade pitch with the tail actuator at mid-travel, deg.
 *
 * Valid range -30 .. 30 deg. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_TR_PITCH0. Status: assumed.
 */
#define FNP_SLIP_TR_PITCH0 7.0f

/**
 * Tail rotor blade pitch removed per unit of tail actuator position (nose-right pedal lowers the
 * pitch), deg.
 *
 * Valid range 0 .. 60 deg. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_TR_PITCH_RANGE. Status: assumed.
 */
#define FNP_SLIP_TR_RANGE 18.0f

/**
 * Distance of the tail rotor behind the reference point (sideways airspeed at the tail from the yaw
 * rate), m.
 *
 * Valid range 0 .. 20 m. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_L_TR. Status: assumed.
 */
#define FNP_SLIP_TR_ARM 6.0f

/**
 * Share of the tail rotor thrust that remains as side force on the aircraft.
 *
 * The tail rotor sits 1 m above the reference point; in steady flight the main rotor disc tilts to
 * balance its rolling moment, T_tr x 1 m = (1.5 m x weight + hub stiffness) x tilt, and the tilted
 * thrust takes 26 487 / 179 730 = 0.147 of the tail rotor thrust back. Valid range 0 .. 1. Source:
 * analysis: control-law-design.md 5.5 (model data HELI_Z_TR, HELI_HUB_Z, HELI_K_HUB, HELI_MASS).
 * Status: assumed.
 */
#define FNP_SLIP_TR_SHARE 0.853f

/**
 * Side force of the fin per unit of dynamic pressure and radian of sideslip (area 1.26 m^2 x lift
 * slope 3.5 /rad), m^2.
 *
 * Valid range 0 .. 50 m^2. Source: assumed: data of the aircraft model, params/sim_heli.ini
 * HELI_S_VF x HELI_A_SURF. Status: assumed.
 */
#define FNP_SLIP_FIN_SA 4.41f

/**
 * Sideslip of zero side force of the fin (camber and incidence, 8 deg): at zero sideslip the fin
 * pushes to the right and carries anti-torque, rad.
 *
 * Without it the balance read the fin's anti-torque in cruise as 4.4 deg of sideslip from the left,
 * and the yaw law flew 4 deg of real sideslip. Valid range 0 .. 0.3 rad. Source: assumed: data of
 * the aircraft model, params/sim_heli.ini HELI_VF_CAMBER_DEG. Status: assumed.
 */
#define FNP_SLIP_FIN_B0 0.1396f

/**
 * Calibrated airspeed below which the lateral specific force is not used for the sideslip, m/s.
 *
 * The lowest airspeed the software uses (HLR-FCS-109); the side force per degree of sideslip falls
 * with the speed (20 N/deg at 15 m/s, 200 N/deg at 50 m/s). Valid range 0 .. FNP_SLIP_V1 m/s.
 * Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_V0 15.0f

/**
 * Calibrated airspeed from which the lateral specific force is used in full, m/s.
 *
 * Valid range 1 .. 100 m/s. Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_V1 25.0f

/**
 * Time constant of the filter of the side-force balance (lateral specific force, tail rotor pitch,
 * yaw rate), s.
 *
 * Removes the rotor vibration and the disc tilt of a roll input (about 0.2 m/s^2 for 1 s). Valid
 * range 0.05 .. 30 s. Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_AY_TAU 1.0f

/**
 * Time constant with which the cross-heading wind follows the sideslip measured from the side
 * force, s.
 *
 * As fast as the yaw law removes a sideslip (GUI_K_BETA, 5 s), twelve times faster than the
 * along-heading wind (FNP_WIND_TAU). Valid range 0.5 .. 120 s. Source: design:
 * control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_TAU 5.0f

/**
 * Largest sideslip the side-force balance reports, rad.
 *
 * 20 deg: the fin is linear to 23 deg in the model; beyond, the estimate is not trusted further.
 * Valid range 0 .. 1.5 rad. Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_MAX 0.35f

/**
 * Smallest side force per radian of sideslip for which the balance is solved, N/rad.
 *
 * Below it (under 5 m/s of airspeed) the division is not made; the confidence is already 0 there.
 * Valid range 1 .. 100000 N/rad. Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_DEN_MIN 500.0f

/**
 * Smallest density ratio used for the tail rotor thrust.
 *
 * Density altitude of about 8500 m, far above the ceiling; guards the ratio of calibrated to true
 * airspeed. Valid range 0.05 .. 1. Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_SIGMA_MIN 0.4f

/**
 * Largest density ratio used for the tail rotor thrust.
 *
 * Sea level at -40 deg C is 1.24. Valid range 1 .. 2. Source: design: control-law-design.md 5.5.
 * Status: assumed.
 */
#define FNP_SLIP_SIGMA_MAX 1.3f

/**
 * Side area of the fuselage: its side force is dynamic pressure x this x sideslip x |sideslip|,
 * m^2.
 *
 * Quadratic in the sideslip: 4 % of the fin's side force at 3 deg, 30 % at 11 deg (flight on the
 * fin alone after a tail rotor drive failure). Valid range 0 .. 100 m^2. Source: assumed: data of
 * the aircraft model, params/sim_heli.ini HELI_FY_AREA. Status: assumed.
 */
#define FNP_SLIP_FUS_S 8.0f

/**
 * Smallest quadratic coefficient for which the quadratic balance is solved, N/rad^2.
 *
 * Valid range 0 .. 1000 N/rad^2. Source: design: control-law-design.md 5.5. Status: assumed.
 */
#define FNP_SLIP_CQ_MIN 1.0f

/**
 * Factor 4 of the discriminant of the quadratic side-force balance.
 *
 * Valid range 4 .. 4. Source: definition: roots of a x^2 + b x - c = 0.
 */
#define FNP_SLIP_FOUR 4.0f

#endif /* FCS_NAV_PARAMS_H */
