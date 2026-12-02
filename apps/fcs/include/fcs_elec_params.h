/* GENERATED from params/fcs_elec.ini by tools/gen_params.py - do not edit. */
/**
 * @file fcs_elec_params.h
 * @brief Parameters of the electrical power system monitoring of partition P2 (fcs_elec.c).
 *
 * Thresholds and persistence times of the monitors of the aircraft's electrical power
 * system and the battery data used for the endurance. Design: docs/design/electrical-power.md
 * section 5.
 *
 * Domain: airborne, DAL B. Every value, its unit, range and source is defined in params/fcs_elec.ini;
 * change it there and run python tools/gen_params.py (docs/design/parameters.md).
 *
 * @llr LLR-PRM-FCS-ELC-001 fcs_elec_params.h shall define each parameter of params/fcs_elec.ini
 *      with the value and type written there, and the compilation shall stop when an integer
 *      parameter is outside its min .. max range.
 * @trace HLR-AZOS-060
 */
#ifndef FCS_ELEC_PARAMS_H
#define FCS_ELEC_PARAMS_H

#include "fcs_core_params.h"
#include "azos/azos_types.h"

/* ---- Thresholds ------------------------------------------------------------------------------ */

/**
 * Bus voltage below which a bus is off, V.
 *
 * below any normal, abnormal or emergency steady-state voltage of a 28 V DC system; the value at
 * which the lane power supplies stop (PWR_INT_V). Valid range 0.0 .. 28.0 V. Source: design:
 * docs/design/electrical-power.md section 5.
 */
#define ELC_BUS_OFF_V 16.0f

/**
 * Battery current above which the battery is discharging, A.
 *
 * above the measurement error of the current sensor, below the smallest load. Valid range 0.0 ..
 * 100.0 A. Source: assumed. Status: assumed.
 */
#define ELC_BAT_DISCH_A 2.0f

/**
 * Battery capacity used for the endurance, Ah.
 *
 * the capacity of the battery fitted (ELEC_BAT_CAP_AH of the simulated one). Valid range 1.0 ..
 * 200.0 Ah. Source: assumed. Status: assumed.
 */
#define ELC_BAT_CAP_AH 40.0f

/**
 * State of charge taken as not usable, %.
 *
 * the bus voltage falls quickly below it (ELEC_BAT_SOC_KNEE of the simulated battery). Valid range
 * 0.0 .. 50.0 %. Source: assumed. Status: assumed.
 */
#define ELC_SOC_RESERVE 10.0f

/**
 * Battery endurance below which BATT LOW is raised, min.
 *
 * time for an immediate landing from a low height. Valid range 0.0 .. 60.0 min. Source: assumed.
 * Status: assumed.
 */
#define ELC_ENDURANCE_LOW_MIN 5.0f

/**
 * Largest endurance reported, min.
 *
 * three digits on the display. Valid range 1.0 .. 10000.0 min. Source: design:
 * docs/design/electrical-power.md section 5.
 */
#define ELC_ENDURANCE_MAX_MIN 999.0f

/**
 * Endurance reported while the battery is not the only source, min.
 *
 * a negative value: no endurance to show. Valid range -1.0 .. -1.0 min. Source: design:
 * docs/design/electrical-power.md section 5.
 */
#define ELC_ENDURANCE_NONE (-1.0f)

/**
 * Minutes per hour, min/h.
 *
 * SI definition. Valid range 60.0 .. 60.0 min/h. Source: definition.
 */
#define ELC_MIN_PER_H 60.0f

/**
 * Percent of a ratio of 1, %.
 *
 * definition of percent. Valid range 100.0 .. 100.0 %. Source: definition.
 */
#define ELC_PCT 100.0f

/* ---- Persistence (80 Hz runs) ---------------------------------------------------------------- */

/**
 * Electrical data missing or invalid, 1 s, frames.
 *
 * five transmit intervals of the electrical data. Valid range 1 .. 65535 frames. Source: design:
 * docs/design/electrical-power.md section 5.
 */
#define ELC_PERSIST_DATA FCS_HALF_FRAMES(1000u)

/**
 * Generator off line with its engine running, 1 s, frames.
 *
 * longer than a contactor operation and a bus transfer. Valid range 1 .. 65535 frames. Source:
 * design: docs/design/electrical-power.md section 5.
 */
#define ELC_PERSIST_GEN FCS_HALF_FRAMES(1000u)

/**
 * Bus off, 0.5 s, frames.
 *
 * longer than the clearing of a fault on another bus (0.07 s at most) and than the hold-up time of
 * the computers. Valid range 1 .. 65535 frames. Source: design: docs/design/electrical-power.md
 * section 5.
 */
#define ELC_PERSIST_BUS FCS_HALF_FRAMES(500u)

/**
 * Battery only, battery low, battery off line or bus tie open, 1 s, frames.
 *
 * longer than a contactor operation and a bus transfer. Valid range 1 .. 65535 frames. Source:
 * design: docs/design/electrical-power.md section 5.
 */
#define ELC_PERSIST_BATT FCS_HALF_FRAMES(1000u)

/**
 * Battery discharging with a generator on line, 10 s, frames.
 *
 * the battery supports a short overload without an alert. Valid range 1 .. 65535 frames. Source:
 * design: docs/design/electrical-power.md section 5.
 */
#define ELC_PERSIST_DISCH FCS_HALF_FRAMES(10000u)

/* ---- Range checks (generated from min and max) ----------------------------------------------- */

AZOS_STATIC_ASSERT(((ELC_PERSIST_DATA) >= 1u) && ((ELC_PERSIST_DATA) <= 65535u), prm_ELC_PERSIST_DATA);
AZOS_STATIC_ASSERT(((ELC_PERSIST_GEN) >= 1u) && ((ELC_PERSIST_GEN) <= 65535u), prm_ELC_PERSIST_GEN);
AZOS_STATIC_ASSERT(((ELC_PERSIST_BUS) >= 1u) && ((ELC_PERSIST_BUS) <= 65535u), prm_ELC_PERSIST_BUS);
AZOS_STATIC_ASSERT(((ELC_PERSIST_BATT) >= 1u) && ((ELC_PERSIST_BATT) <= 65535u), prm_ELC_PERSIST_BATT);
AZOS_STATIC_ASSERT(((ELC_PERSIST_DISCH) >= 1u) && ((ELC_PERSIST_DISCH) <= 65535u), prm_ELC_PERSIST_DISCH);

#endif /* FCS_ELEC_PARAMS_H */
