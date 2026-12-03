/* GENERATED from params/fcs_filter.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_filter_params.h
 * @brief Constants of the input conditioning (fcs_cond.c): filters, pilot-input shaping, button
 *        debounce, raw air-data computation and the sensor monitors added for noise tolerance.
 *
 * Each value gives its unit and its source or design reason (docs/design/noise-models.md).
 * FCS frame rate 160 Hz (FCS_DT).
 *
 * Domain: airborne, DAL A. Every value, its unit, range and source is defined in params/fcs_filter.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-FILTER-001 fcs_filter_params.h shall define each parameter of
 *      params/fcs_filter.ini with the value and type written there, and the compilation shall stop
 *      when an integer parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_FILTER_PARAMS_H
#define FCS_FILTER_PARAMS_H

#include "fcs_types.h"
#include "azos/azos_types.h"

/* ---- Physical constants ---------------------------------------------------------------------- */

/**
 * pi.
 *
 * Source: definition. Status: imported.
 */
#define FCP_PI 3.14159265f

/**
 * ISA sea-level pressure, Pa.
 *
 * ICAO Doc 7488. Source: standard: ICAO Doc 7488. Status: imported.
 */
#define FCP_P0 101325.0f

/**
 * ISA sea-level speed of sound, m/s.
 *
 * ICAO Doc 7488. Source: standard: ICAO Doc 7488. Status: imported.
 */
#define FCP_A0 340.294f

/**
 * ISA sea-level temperature, K.
 *
 * Source: standard: ISA sea-level temperature, K. Status: imported.
 */
#define FCP_T0_K 288.15f

/**
 * Celsius to kelvin, K.
 *
 * Source: definition. Status: imported.
 */
#define FCP_C_TO_K 273.15f

/**
 * Specific gas constant of dry air, J/(kg K).
 *
 * Source: standard: ISO 2533 (standard atmosphere). Status: imported.
 */
#define FCP_R_AIR 287.05287f

/**
 * Ratio of specific heats.
 *
 * Source: standard: ISO 2533 (standard atmosphere). Status: imported.
 */
#define FCP_GAMMA 1.4f

/**
 * ISA sea-level density, kg/m^3.
 *
 * Source: standard: ISA sea-level density, kg/m^3. Status: imported.
 */
#define FCP_RHO0 1.225f

/**
 * Saint-Venant: (gamma - 1) / 2.
 *
 * Saint-Venant compressible-flow relation with FCP_GAMMA. Source: definition. Status: imported.
 */
#define FCP_ST_A 0.2f

/**
 * Saint-Venant: gamma /.
 *
 * Saint-Venant compressible-flow relation with FCP_GAMMA. Source: definition. Status: imported.
 */
#define FCP_ST_E 3.5f

/**
 * 1 / FCP_ST_E = 2/7.
 *
 * Saint-Venant compressible-flow relation with FCP_GAMMA. Source: definition. Status: imported.
 */
#define FCP_ST_INV_E 0.2857143f

/**
 * 2 /.
 *
 * Saint-Venant compressible-flow relation with FCP_GAMMA. Source: definition. Status: imported.
 */
#define FCP_ST_K 5.0f

/**
 * ISA troposphere: h = K (1 - (p/p0)^N), m.
 *
 * Source: standard: ISA troposphere: h = K. Status: imported.
 */
#define FCP_ISA_H_K 44330.77f

/**
 * ISA troposphere exponent R L / g.
 *
 * ISA troposphere: lapse rate L 0.0065 K/m, FCP_R_AIR, g 9.80665 m/s^2. Source: standard: ISO 2533
 * (standard atmosphere). Status: imported.
 */
#define FCP_ISA_H_N 0.1902632f

/**
 * ISA troposphere density exponent 1 / (g / (L R) - 1).
 *
 * ISA troposphere: lapse rate L 0.0065 K/m, FCP_R_AIR, g 9.80665 m/s^2. Source: standard: ISO 2533
 * (standard atmosphere). Status: imported.
 */
#define FCP_ISA_RHO_N 0.2349690f

/**
 * 1 / FCP_ISA_H_N: p / p0 = (1 - h / K)^5.255876.
 *
 * ISA troposphere: lapse rate L 0.0065 K/m, FCP_R_AIR, g 9.80665 m/s^2. Source: standard: ISO 2533
 * (standard atmosphere). Status: imported.
 */
#define FCP_ISA_H_INV_N 5.255876f

/**
 * ISA troposphere temperature lapse rate, K/m.
 *
 * Source: standard: ISA troposphere temperature lapse rate, K/m. Status: imported.
 */
#define FCP_ISA_LAPSE 0.0065f

/**
 * Lowest 1 - h / K used (h about 22 km), keeps powf in range.
 *
 * Source: analysis: ISA (ICAO Doc 7488) pressure altitude h = K (1 - (p / p0)^0.1903), K 44330.8 m:
 * a ratio of 0.5 is h 22 km.
 */
#define FCP_ISA_RATIO_MIN 0.5f

/**
 * Highest 1 - h / K used.
 *
 * h about -8.9 km. Source: analysis: ISA (ICAO Doc 7488) pressure altitude h = K (1 - (p /
 * p0)^0.1903), K 44330.8 m: a ratio of 1.2 is h -8.9 km.
 */
#define FCP_ISA_RATIO_MAX 1.2f

/**
 * Lowest static temperature used, K.
 *
 * -93 deg C. Plausibility bound below any static temperature met in flight (ISA 216.65 K above 11
 * km, ICAO Doc 7488, less a cold day). Source: assumed. Status: assumed.
 */
#define FCP_TS_MIN_K 180.0f

/**
 * Highest static temperature used, K.
 *
 * 77 deg C. Plausibility bound above any static temperature met in flight (hot day at sea level).
 * Source: assumed. Status: assumed.
 */
#define FCP_TS_MAX_K 350.0f

/**
 * Air temperature probe recovery factor.
 *
 * Typical recovery factor of a heated total air temperature probe; no probe chosen. Source:
 * assumed. Status: assumed.
 */
#define FCP_TAT_RECOVERY 0.98f

/* ---- Rotor notch and low-pass filters (IMU, before the cross-lane exchange) ------------------ */

/**
 * Main-rotor blades: notch at the 4/rev blade-passage frequency.
 *
 * Main rotor of the simulated aircraft (params/sim_heli.ini HELI_N_BLADES). Source: design:
 * docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_BLADES 4.0f

/**
 * Rotor frequency at 100 % NR (41.5 rad/s), Hz.
 *
 * 41.5 rad/s / 2 pi: main rotor speed at 100 % of the simulated aircraft (params/sim_pad.ini
 * PAD_OMEGA0). Source: design: params/sim_pad.ini PAD_OMEGA0. Status: imported.
 */
#define FCP_ROTOR_HZ_100 6.605f

/**
 * NR of FCP_ROTOR_HZ_100, %.
 *
 * Source: definition. Status: imported.
 */
#define FCP_NR_FULL 100.0f

/**
 * Below this NR the notch is bypassed (no rotor vibration to remove), %.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_NOTCH_NR_MIN 50.0f

/**
 * Notch quality factor: -3 dB width f0/3 (8.8 Hz at 26.4 Hz), 2.2 deg lag at 3 Hz.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_NOTCH_Q 3.0f

/**
 * Accelerometer 2nd-order Butterworth low-pass, Hz.
 *
 * navigation only. Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_ACC_LP_HZ 10.0f

/**
 * Filter sample rate (FCS frame), Hz.
 *
 * The conditioning runs every minor frame (FCS_RATE_HZ). Valid range 1 .. inf Hz. Source:
 * definition. Status: imported.
 */
#define FCP_FS_HZ ((azos_f32)FCS_RATE_HZ)

/**
 * Constant 2/T of the bilinear (Tustin) transform s = (2/T) (z - 1) / (z + 1) at the filter sample
 * rate (TOT lead compensation), 1/s.
 *
 * T is one frame, 1 / FCP_FS_HZ. Valid range 0 .. inf 1/s. Source: definition. Status: imported.
 */
#define FCP_TUSTIN_K (2.0f * FCP_FS_HZ)

/**
 * Highest notch frequency as a fraction of the sample rate.
 *
 * Keeps the notch below the Nyquist frequency (0.5 of the sample rate) with a margin. Source:
 * assumed. Status: assumed.
 */
#define FCP_NYQ_MARGIN 0.45f

/**
 * Butterworth quality factor 1/sqrt(2).
 *
 * Source: definition. Status: imported.
 */
#define FCP_BW_Q 0.70710678f

/**
 * Frames a one-frame event (filter reset) stays reported, so the 40 Hz fault process sees it (1 s),
 * frames.
 *
 * Much longer than the 25 ms period of the 40 Hz fault process. Source: assumed. Status: assumed.
 */
#define FCP_EVENT_HOLD FCS_FRAMES(1000u)

/**
 * Frames after start before an invalid rotor speed is reported (1 s), frames.
 *
 * Source: design: HLR-FCS-113 (after the first second of operation).
 */
#define FCP_NR_STARTUP FCS_FRAMES(1000u)

/* ---- Engine sensors -------------------------------------------------------------------------- */

/**
 * TOT thermocouple time constant cancelled by the lead compensation, s.
 *
 * probe data; the sim assumes 0.6 s +/-3 %. Source: datasheet. Status: imported.
 */
#define FCP_TOT_TAU 0.6f

/**
 * Lead-compensation filter time constant, s.
 *
 * high-frequency gain 12; 0.1 s left the TOT topping loop oscillating +/-15 deg C at hot and high,
 * 0.05 s keeps it within +/-5 deg C. Source: design: docs/design/noise-models.md section 3. Status:
 * imported.
 */
#define FCP_TOT_LEAD_F 0.05f

/* ---- Pilot inceptors ------------------------------------------------------------------------- */

/**
 * Inceptor 2nd-order low-pass, Hz.
 *
 * removes tremor and 4/rev feedthrough above it. Source: design: docs/design/noise-models.md
 * section 3. Status: imported.
 */
#define FCP_STICK_LP_HZ 8.0f

/**
 * A sample this far from both neighbours, in the same direction, is a spike (10x tremor, 1 % of
 * span), fraction of half-span.
 *
 * Ten times the hand tremor of the inceptor noise model (noise-models.md section 2). Source:
 * assumed. Status: assumed.
 */
#define FCP_SPIKE_THR 0.02f

/**
 * Spike-rate window, frames (1 s).
 *
 * Source: design: noise-models.md section 5 (FLT_INCEPT_SPIKE: more than 8 spikes in 1 s).
 */
#define FCP_SPIKE_WINDOW FCS_FRAMES(1000u)

/**
 * More spikes than this in a window: intermittent inceptor sensor, count.
 *
 * Source: design: noise-models.md section 5 (FLT_INCEPT_SPIKE: more than 8 spikes in 1 s).
 */
#define FCP_SPIKE_MAX 8u

/**
 * Cyclic and pedal dead band, fraction.
 *
 * as guidance STICK_DB. Source: design: control-law-design.md 5.1 (dead band of 0.05).
 */
#define FCP_STICK_DB 0.05f

/**
 * Hysteresis above the dead band to leave the centre.
 *
 * 5x tremor. Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_STICK_HYST 0.01f

/**
 * Collective detent half-width around mid lever.
 *
 * as guidance DETENT. Source: design: control-law-design.md 5.1 (detent 0.45..0.55).
 */
#define FCP_DETENT 0.05f

/**
 * Hysteresis to leave the detent.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_DETENT_HYST 0.01f

/**
 * Collective detent centre.
 *
 * Source: design: control-law-design.md 5.1 (detent 0.45..0.55).
 */
#define FCP_LEVER_MID 0.5f

/* ---- Push buttons ---------------------------------------------------------------------------- */

/**
 * Buttons in the button word, count.
 *
 * Source: definition: the low 16 bits of the button word, which hold the 13 HAL_BTN_* buttons
 * (hal.h).
 */
#define FCP_BTNS 16u

/**
 * Frames a button is ignored after an accepted press, frames.
 *
 * covers press and release bounce of a press up to 0.35 s. Source: design: covers press and release
 * bounce of a press up to 0.35 s. Status: imported.
 */
#define FCP_BTN_LOCKOUT FCS_FRAMES(350u)

/**
 * Frames pressed without a break before the button counts as stuck (5 s), frames.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_BTN_STUCK FCS_FRAMES(5000u)

/* ---- IMU monitors ---------------------------------------------------------------------------- */

/**
 * Lowest operating IMU temperature, deg C.
 *
 * STIM300 datasheet. Source: datasheet: STIM300 datasheet. Status: imported.
 */
#define FCP_IMU_TEMP_MIN (-40.0f)

/**
 * Highest operating IMU temperature, deg C.
 *
 * STIM300 datasheet. Source: datasheet: STIM300 datasheet. Status: imported.
 */
#define FCP_IMU_TEMP_MAX 85.0f

/**
 * Over-temperature persistence (1 s), frames.
 *
 * Source: design: HLR-FCS-106 (outside -40 to 85 deg C for 1 s).
 */
#define FCP_IMU_TEMP_PERSIST FCS_FRAMES(1000u)

/**
 * Status bits that invalidate the IMU data.
 *
 * Source: design: HLR-FCS-106 (a saturation or a BIT failure).
 */
#define FCP_IMU_STATUS_BAD (HAL_IMU_ST_GYRO_SAT | HAL_IMU_ST_ACC_SAT | HAL_IMU_ST_BIT_FAIL)

/**
 * IMU values: p, q, r, ax, ay, az, count.
 *
 * Matches the CND_* index enumerations of fcs_cond.h (static assertions in fcs_cond.c). Valid range
 * 6 .. 6 count. Source: definition. Status: imported.
 */
#define FCP_IMU_N 6u

/**
 * Index of the first acceleration, count.
 *
 * Matches the CND_* index enumerations of fcs_cond.h (static assertions in fcs_cond.c). Valid range
 * 3 .. 3 count. Source: definition. Status: imported.
 */
#define FCP_IMU_ACC0 3u

/**
 * Magnetometer values: bx, by, bz, count.
 *
 * Matches the CND_* index enumerations of fcs_cond.h (static assertions in fcs_cond.c). Valid range
 * 3 .. 3 count. Source: definition. Status: imported.
 */
#define FCP_MAG_N 3u

/**
 * Inceptors: lon, lat, coll, ped, count.
 *
 * Matches the CND_* index enumerations of fcs_cond.h (static assertions in fcs_cond.c). Valid range
 * 4 .. 4 count. Source: definition. Status: imported.
 */
#define FCP_INC_N 4u

/**
 * Past raw samples kept per inceptor for the spike filter (fcs_cond_t::stick_hist), count.
 *
 * With the current sample they give the median of three, which removes a one-sample spike
 * (LLR-FCS-CND-016). Valid range 2 .. 2 count. Source: definition. Status: imported.
 */
#define FCP_MEDIAN_HIST 2u

/**
 * Identical raw IMU frames, while the vote changes, that mean a frozen IMU (100 ms), frames.
 *
 * Source: design: HLR-FCS-107 (identical for 100 ms).
 */
#define FCP_IMU_STUCK FCS_FRAMES(100u)

/**
 * Identical raw magnetometer frames, while the vote changes, that mean a frozen sensor, frames.
 *
 * 1 s, 50 samples. Source: design: HLR-FCS-108 (identical for 1 s).
 */
#define FCP_MAG_STUCK FCS_FRAMES(1000u)

/**
 * Voted rate change per frame that counts as motion, rad/s.
 *
 * above filter rounding, below sensor noise. Source: analysis: above filter rounding, below sensor
 * noise. Status: imported.
 */
#define FCP_MOVE_RATE 1.0e-4f

/**
 * Voted acceleration change per frame that counts as motion, m/s^2.
 *
 * Far below the accelerometer noise, so any real motion of the voted value counts. Source: assumed.
 * Status: assumed.
 */
#define FCP_MOVE_ACC 1.0e-3f

/**
 * Voted field change per frame that counts as motion, nT.
 *
 * Below the 6.7 nT resolution, so any change of the voted field counts. Source: assumed. Status:
 * assumed.
 */
#define FCP_MOVE_MAG 1.0f

/* ---- Raw air data ---------------------------------------------------------------------------- */

/**
 * Lowest plausible static pressure, Pa.
 *
 * above 16 km. Source: analysis: ISA (ICAO Doc 7488): 10 kPa is about 16.2 km, above the service
 * ceiling.
 */
#define FCP_PS_MIN 10000.0f

/**
 * Highest plausible static pressure, Pa.
 *
 * Source: analysis: ISA (ICAO Doc 7488): 110 kPa is about -700 m, below any airfield on a
 * low-pressure day.
 */
#define FCP_PS_MAX 110000.0f

/**
 * Lowest plausible impact pressure, Pa.
 *
 * negative: noise and gusts at rest. Source: analysis: negative: noise and gusts at rest. Status:
 * imported.
 */
#define FCP_QC_MIN (-500.0f)

/**
 * Highest plausible impact pressure, Pa.
 *
 * about 175 m/s. Source: analysis: about 175 m/s. Status: imported.
 */
#define FCP_QC_MAX 20000.0f

/**
 * Pressure out-of-range persistence (100 ms), frames.
 *
 * Source: design: HLR-FCS-104 (reported after 100 ms).
 */
#define FCP_PRESS_PERSIST FCS_FRAMES(100u)

/**
 * Pressure vertical-speed filter time constant, s.
 *
 * Valid range 0.01 .. 10 s. Source: design: docs/design/noise-models.md section 3. Status:
 * imported.
 */
#define FCP_RATE_TAU 0.5f

/**
 * Lowest plausible air temperature probe reading, deg C.
 *
 * Source: design: noise-models.md section 5 (FLT_TAT_RANGE: TAT outside -70 to 100 deg C).
 */
#define FCP_TAT_MIN (-70.0f)

/**
 * Highest plausible air temperature probe reading, deg C.
 *
 * Source: design: noise-models.md section 5 (FLT_TAT_RANGE: TAT outside -70 to 100 deg C).
 */
#define FCP_TAT_MAX 100.0f

/**
 * Probe heater current below which the heater has failed, A.
 *
 * nominal 4 A pitot, 2 A TAT. Source: design: docs/design/noise-models.md section 3. Status:
 * imported.
 */
#define FCP_HEAT_MIN_A 1.0f

/**
 * Heater-current persistence (2 s), frames.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_HEAT_PERSIST FCS_FRAMES(2000u)

/* ---- Magnetometer ---------------------------------------------------------------------------- */

/**
 * Expected field strength at the operating area, nT.
 *
 * WMM2025 at 52 N 5 E. Source: standard: WMM2025 at 52 N 5 E. Status: imported.
 */
#define FCP_MAG_F_NOM 49500.0f

/**
 * Allowed field-strength deviation, fraction.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_MAG_F_TOL 0.3f

/**
 * Field-strength persistence (1 s), frames.
 *
 * Source: design: docs/design/noise-models.md section 3. Status: imported.
 */
#define FCP_MAG_RANGE_PERSIST FCS_FRAMES(1000u)

/* ---- Cross-lane monitor tuning for noise tolerance (fcs_vote.c) ------------------------------ */

/**
 * Radar-altimeter miscompare threshold growth with height (2 x 3 sigma of 0.5 % scale error, high
 * level), fraction.
 *
 * Source: analysis: 2 x 3 sigma of 0.5 % scale error, high level. Status: imported.
 */
#define FCP_RADALT_THR_K 0.06f

/**
 * Below this voted airspeed the airspeed and pressure vertical-speed miscompares are not counted
 * (rotor downwash), m/s.
 *
 * Source: design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c). Status: imported.
 */
#define FCP_AIR_LOWSPEED 15.0f

/**
 * Magnetometer miscompare threshold per axis, nT.
 *
 * above 3.5 sigma of the lane-to-lane difference at level high: residual soft iron 1.5 % of 49.5 uT
 * and hard iron 150 nT per lane and axis give 1.1 uT; 1.5 uT failed healthy sensors at level high.
 * Source: analysis: above 3.5 sigma of the lane-to-lane difference at level high:. Status:
 * imported.
 */
#define FCP_MAG_THR 4000.0f

/**
 * Air temperature probe miscompare threshold, deg C.
 *
 * Source: design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c). Status: imported.
 */
#define FCP_TAT_THR 5.0f

/**
 * Air temperature probe miscompare persistence (10 s), frames.
 *
 * Source: design: Cross-lane monitor tuning for noise tolerance (fcs_vote.c). Status: imported.
 */
#define FCP_TAT_PERSIST FCS_FRAMES(10000u)

/**
 * Persistence of a sensor's invalid indication before it is reported, frames, by sensor group: IMU,
 * AHRS 100 ms; air data 0.5 s; radar altimeter 2 s (dropouts at the range limit and in steep bank);
 * GNSS 5 s (short outages); inceptors, rotor speed, LVDTs 100 ms; engines 0.5 s; magnetometer 1 s,
 * frames.
 *
 * The data are excluded from the vote at once. Source: design: Cross-lane monitor tuning for noise
 * tolerance (fcs_vote.c). Status: imported.
 */
#define FCP_INVALID_PERSIST { FCS_FRAMES(100u), FCS_FRAMES(100u), FCS_FRAMES(500u), \
                              FCS_FRAMES(2000u), FCS_FRAMES(5000u), FCS_FRAMES(100u), \
                              FCS_FRAMES(100u), FCS_FRAMES(500u), FCS_FRAMES(500u), \
                              FCS_FRAMES(100u), FCS_FRAMES(1000u) }

/* ---- Engine exceedance persistence (P1, fcs_engine.c) ---------------------------------------- */

/**
 * TOT above the limit for 1 s (thermocouple noise and lag), monitor frames, half-rate frames.
 *
 * Source: analysis: thermocouple noise and lag. Status: imported.
 */
#define FCP_ENG_TOT_PERSIST FCS_HALF_FRAMES(1000u)

/**
 * Torque above the limit for 0.5 s, monitor frames, half-rate frames.
 *
 * Source: design: HLR-FCS-119 (0.5 s for torque).
 */
#define FCP_ENG_TQ_PERSIST FCS_HALF_FRAMES(500u)

/**
 * N1 above the limit for 0.5 s, monitor frames, half-rate frames.
 *
 * Source: design: HLR-FCS-119 (0.5 s for N1).
 */
#define FCP_ENG_N1_PERSIST FCS_HALF_FRAMES(500u)

/* ---- Engine control unit monitoring persistence (P1, fcs_engine.c) --------------------------- */

/**
 * The transfer valve of a fuel metering unit reported on its reversion governor for 50 ms, monitor
 * frames, before ENG n FUEL REV, half-rate frames.
 *
 * agreed with the project lead: the caution comes at once; four monitor frames only cover one
 * corrupted frame and the bounce of the position switch. Valid range 1 .. 80 half-rate frames.
 * Source: design: docs/design/engine-control-units.md section 8.1.
 */
#define FCP_ECU_REV_PERSIST FCS_HALF_FRAMES(50u)

/**
 * No status from either channel of the unit of a running engine for 0.5 s, monitor frames, before
 * ENG n FUEL REV, half-rate frames.
 *
 * longer than the self-test of both channels at a common power-up (100 ms) and the start of their
 * status; with no channel the metering unit has reverted. Valid range 8 .. 400 half-rate frames.
 * Source: design: docs/design/engine-control-units.md section 8.1.
 */
#define FCP_ECU_SILENT_PERSIST FCS_HALF_FRAMES(500u)

/**
 * A channel of a unit not healthy or not heard for 1 s, monitor frames, before ENG n ECU, half-rate
 * frames.
 *
 * longer than the unit's own caution delay (200 ms), the self-test of a channel that powers up
 * after its partner and one aircraft bus coming up after the other at the start. Valid range 8 ..
 * 800 half-rate frames. Source: design: docs/design/engine-control-units.md section 8.1.
 */
#define FCP_ECU_CH_PERSIST FCS_HALF_FRAMES(1000u)

/**
 * The channel in control reporting that it hears no lane for 1 s, monitor frames, before ENG n ECU,
 * half-rate frames.
 *
 * a unit starts AUTONOMOUS and takes 0.5 s of fresh supervision to become SUPERVISED; the alert
 * must not come at every power-up. Valid range 50 .. 800 half-rate frames. Source: design:
 * docs/design/engine-control-units.md section 8.1.
 */
#define FCP_ECU_LANES_PERSIST FCS_HALF_FRAMES(1000u)

/**
 * FLY selected on the ground with a running engine and no reversion test passed for 0.5 s, monitor
 * frames, before ENG n REV UNTESTED, half-rate frames.
 *
 * longer than the debounce of the engine switch and two status intervals. Valid range 8 .. 800
 * half-rate frames. Source: design: docs/design/engine-control-units.md section 8.1.
 */
#define FCP_ECU_UNTESTED_PERSIST FCS_HALF_FRAMES(500u)

/**
 * Longest time the report "reversion test running" keeps ENG n FUEL REV off, on the ground (4 s),
 * monitor frames, half-rate frames.
 *
 * agreed with the project lead: the test (3 s without coil current, at most 0.5 s for the valve to
 * come back) plus 0.5 s; a unit that reports the test longer does not hide a reversion. Valid range
 * 280 .. 480 half-rate frames. Source: design: docs/design/engine-control-units.md section 8.1.
 */
#define FCP_ECU_TEST_HOLD FCS_HALF_FRAMES(4000u)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((FCP_IMU_N) >= 6u) && ((FCP_IMU_N) <= 6u), prm_FCP_IMU_N);
AZOS_STATIC_ASSERT(((FCP_IMU_ACC0) >= 3u) && ((FCP_IMU_ACC0) <= 3u), prm_FCP_IMU_ACC0);
AZOS_STATIC_ASSERT(((FCP_MAG_N) >= 3u) && ((FCP_MAG_N) <= 3u), prm_FCP_MAG_N);
AZOS_STATIC_ASSERT(((FCP_INC_N) >= 4u) && ((FCP_INC_N) <= 4u), prm_FCP_INC_N);
AZOS_STATIC_ASSERT(((FCP_MEDIAN_HIST) >= 2u) && ((FCP_MEDIAN_HIST) <= 2u), prm_FCP_MEDIAN_HIST);
AZOS_STATIC_ASSERT(((FCP_ECU_REV_PERSIST) >= 1u) && ((FCP_ECU_REV_PERSIST) <= 80u), prm_FCP_ECU_REV_PERSIST);
AZOS_STATIC_ASSERT(((FCP_ECU_SILENT_PERSIST) >= 8u) && ((FCP_ECU_SILENT_PERSIST) <= 400u), prm_FCP_ECU_SILENT_PERSIST);
AZOS_STATIC_ASSERT(((FCP_ECU_CH_PERSIST) >= 8u) && ((FCP_ECU_CH_PERSIST) <= 800u), prm_FCP_ECU_CH_PERSIST);
AZOS_STATIC_ASSERT(((FCP_ECU_LANES_PERSIST) >= 50u) && ((FCP_ECU_LANES_PERSIST) <= 800u), prm_FCP_ECU_LANES_PERSIST);
AZOS_STATIC_ASSERT(((FCP_ECU_UNTESTED_PERSIST) >= 8u) && ((FCP_ECU_UNTESTED_PERSIST) <= 800u), prm_FCP_ECU_UNTESTED_PERSIST);
AZOS_STATIC_ASSERT(((FCP_ECU_TEST_HOLD) >= 280u) && ((FCP_ECU_TEST_HOLD) <= 480u), prm_FCP_ECU_TEST_HOLD);

#endif /* FCS_FILTER_PARAMS_H */
