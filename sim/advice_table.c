/* GENERATED from advice/ by tools/gen_advice.py - do not edit. */
/**
 * @file advice_table.c
 * @brief Advice of the crew alerts: why each one is on and what to do, as the simulator serves it
 *        with the status (sim/advice.c).
 *
 * One entry per message of the CAS table (apps/fcs/src/fcs_lane.c), in its order: why, do, source,
 * the injected failures and fault records that name the cause, the live values. Every text is
 * defined in advice/; change it there and run python tools/gen_advice.py
 * (docs/design/alert-advice.md). Test equipment: not airborne software.
 */
#include "advice.h"
#include "fcs_faults.h"
#include "drivetrain_params.h"
#include "fcs_drivetrain_params.h"
#include "fcs_elec_params.h"
#include "fcs_engine_params.h"
#include "fcs_health_params.h"
#include "fcs_plan_params.h"

static const advice_cause_t k_cause_0[] = { /* ENG 1 FAIL */
    { "eng 1 flameout", "Engine 1 flamed out and cannot relight" },
    { "fuel 1 starve", "Engine 1 flamed out: its fuel feed is blocked" },
    { "fuel 1 pump", "Engine 1 flamed out: its boost pump failed and suction feed was not enough" },
    { "oil 1 leak", "Engine 1 lost its oil and seized" },
    { "freewheel 1 slip", "Engine 1 was shut down by its overspeed protection" },
    { "chip eng1 on", "Engine 1 failed: a bearing wore out" },
};
static const advice_fault_ref_t k_fault_0[] = { /* ENG 1 FAIL */
    { (uint16_t)FLT_ENG_FLAMEOUT, 0, 0 },
    { (uint16_t)FLT_ENG_FAIL, 0, 0 },
    { (uint16_t)FLT_ENG_OSP_TRIP, 0, 0 },
};
static const advice_value_t k_value_0[] = { /* ENG 1 FAIL */
    { "N1 1", "sim.eng1_n1", "%", ADVICE_LIMIT_NONE, 0.0 },
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MIN, (double)(HLT_NR_LOW) },
};
static const advice_cause_t k_cause_1[] = { /* ENG 2 FAIL */
    { "eng 2 flameout", "Engine 2 flamed out and cannot relight" },
    { "fuel 2 starve", "Engine 2 flamed out: its fuel feed is blocked" },
    { "fuel 2 pump", "Engine 2 flamed out: its boost pump failed and suction feed was not enough" },
    { "oil 2 leak", "Engine 2 lost its oil and seized" },
    { "freewheel 2 slip", "Engine 2 was shut down by its overspeed protection" },
    { "chip eng2 on", "Engine 2 failed: a bearing wore out" },
};
static const advice_fault_ref_t k_fault_1[] = { /* ENG 2 FAIL */
    { (uint16_t)FLT_ENG_FLAMEOUT, 1, 1 },
    { (uint16_t)FLT_ENG_FAIL, 1, 1 },
    { (uint16_t)FLT_ENG_OSP_TRIP, 1, 1 },
};
static const advice_value_t k_value_1[] = { /* ENG 2 FAIL */
    { "N1 2", "sim.eng2_n1", "%", ADVICE_LIMIT_NONE, 0.0 },
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MIN, (double)(HLT_NR_LOW) },
};
static const advice_fault_ref_t k_fault_2[] = { /* ROTOR LOW */
    { (uint16_t)FLT_NR_LOW, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_2[] = { /* ROTOR LOW */
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MIN, (double)(HLT_NR_LOW) },
};
static const advice_fault_ref_t k_fault_3[] = { /* ROTOR HIGH */
    { (uint16_t)FLT_NR_HIGH, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_3[] = { /* ROTOR HIGH */
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MAX, (double)(HLT_NR_HIGH) },
};
static const advice_cause_t k_cause_4[] = { /* FCS DIRECT */
    { "imu * *", "The rate sensors (IMU) are lost: the stick moves the servos directly" },
    { "imu_hw * *", "The rate sensors (IMU) are lost: the stick moves the servos directly" },
};
static const advice_fault_ref_t k_fault_4[] = { /* FCS DIRECT */
    { (uint16_t)FLT_LAW_DIRECT, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_5[] = { /* DUAL ENG OUT */
    { "eng 1 flameout", "Both engines have failed" },
    { "eng 2 flameout", "Both engines have failed" },
    { "fuel 1 starve", "Both engines have failed" },
    { "fuel 2 starve", "Both engines have failed" },
};
static const advice_value_t k_value_5[] = { /* DUAL ENG OUT */
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MIN, (double)(HLT_NR_LOW_OFF) },
};
static const advice_cause_t k_cause_6[] = { /* FCS DEGRADED */
    { "ahrs * *", "Attitude data (AHRS) is lost: the stick now commands turn rates" },
};
static const advice_fault_ref_t k_fault_6[] = { /* FCS DEGRADED */
    { (uint16_t)FLT_LAW_DEGRADED, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_7[] = { /* FCC LANE A */
    { "lane A halt", "Lane A's processor has stopped" },
    { "lane A hardover", "Lane A drove its servos hard over and was voted out" },
    { "lane A babble", "Lane A floods the cross-channel link and was voted out" },
    { "elec bus 1 short", "Lane A has no power: DC BUS 1 is shorted to ground" },
    { "elec interrupt 1", "Lane A lost its power for a moment: it restarts and rejoins by itself" },
};
static const advice_fault_ref_t k_fault_7[] = { /* FCC LANE A */
    { (uint16_t)FLT_LANE_VOTED_OUT, 0, 0 },
    { (uint16_t)FLT_CCDL_LINK, 0, 0 },
    { (uint16_t)FLT_PWR_LANE_AWAY, 0, 0 },
};
static const advice_cause_t k_cause_8[] = { /* FCC LANE B */
    { "lane B halt", "Lane B's processor has stopped" },
    { "lane B hardover", "Lane B drove its servos hard over and was voted out" },
    { "lane B babble", "Lane B floods the cross-channel link and was voted out" },
    { "elec bus 2 short", "Lane B has no power: DC BUS 2 is shorted to ground" },
    { "elec interrupt 2", "Lane B lost its power for a moment: it restarts and rejoins by itself" },
};
static const advice_fault_ref_t k_fault_8[] = { /* FCC LANE B */
    { (uint16_t)FLT_LANE_VOTED_OUT, 1, 1 },
    { (uint16_t)FLT_CCDL_LINK, 1, 1 },
    { (uint16_t)FLT_PWR_LANE_AWAY, 1, 1 },
};
static const advice_cause_t k_cause_9[] = { /* FCC LANE C */
    { "lane C halt", "Lane C's processor has stopped" },
    { "lane C hardover", "Lane C drove its servos hard over and was voted out" },
    { "lane C babble", "Lane C floods the cross-channel link and was voted out" },
    { "elec bus ess short", "Lane C has no power: the essential bus is shorted to ground" },
    { "elec interrupt ess", "Lane C lost its power for a moment: it restarts and rejoins by itself" },
};
static const advice_fault_ref_t k_fault_9[] = { /* FCC LANE C */
    { (uint16_t)FLT_LANE_VOTED_OUT, 2, 2 },
    { (uint16_t)FLT_CCDL_LINK, 2, 2 },
    { (uint16_t)FLT_PWR_LANE_AWAY, 2, 2 },
};
static const advice_cause_t k_cause_10[] = { /* HYD 1 PRESS */
    { "hyd 1 fail", "Hydraulic system 1 has failed: system 2 alone moves the servos, more slowly" },
};
static const advice_fault_ref_t k_fault_10[] = { /* HYD 1 PRESS */
    { (uint16_t)FLT_HYD_LOW, 0, 0 },
};
static const advice_value_t k_value_10[] = { /* HYD 1 PRESS */
    { "HYD 1", "sim.hyd1", "bar", ADVICE_LIMIT_MIN, (double)(HLT_HYD_LOW_BAR) },
    { "HYD 2", "sim.hyd2", "bar", ADVICE_LIMIT_MIN, (double)(HLT_HYD_LOW_BAR) },
};
static const advice_cause_t k_cause_11[] = { /* HYD 2 PRESS */
    { "hyd 2 fail", "Hydraulic system 2 has failed: system 1 alone moves the servos, more slowly" },
};
static const advice_fault_ref_t k_fault_11[] = { /* HYD 2 PRESS */
    { (uint16_t)FLT_HYD_LOW, 1, 1 },
};
static const advice_value_t k_value_11[] = { /* HYD 2 PRESS */
    { "HYD 2", "sim.hyd2", "bar", ADVICE_LIMIT_MIN, (double)(HLT_HYD_LOW_BAR) },
    { "HYD 1", "sim.hyd1", "bar", ADVICE_LIMIT_MIN, (double)(HLT_HYD_LOW_BAR) },
};
static const advice_cause_t k_cause_12[] = { /* OEI */
    { "eng 1 flameout", "Engine 1 is out: engine 2 runs at its one-engine limits" },
    { "eng 2 flameout", "Engine 2 is out: engine 1 runs at its one-engine limits" },
};
static const advice_value_t k_value_12[] = { /* OEI */
    { "TQ 1", "sim.eng1_tq", "%", ADVICE_LIMIT_MAX, (double)(FCS_ENG_OEI_TQ_MAX) },
    { "TQ 2", "sim.eng2_tq", "%", ADVICE_LIMIT_MAX, (double)(FCS_ENG_OEI_TQ_MAX) },
};
static const advice_fault_ref_t k_fault_13[] = { /* ENG 1 TOT HIGH */
    { (uint16_t)FLT_ENG_OVERTEMP, 0, 0 },
};
static const advice_value_t k_value_13[] = { /* ENG 1 TOT HIGH */
    { "TOT 1", "sim.eng1_tot", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_ENG_AEO_TOT_MAX) },
};
static const advice_fault_ref_t k_fault_14[] = { /* ENG 2 TOT HIGH */
    { (uint16_t)FLT_ENG_OVERTEMP, 1, 1 },
};
static const advice_value_t k_value_14[] = { /* ENG 2 TOT HIGH */
    { "TOT 2", "sim.eng2_tot", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_ENG_AEO_TOT_MAX) },
};
static const advice_fault_ref_t k_fault_15[] = { /* ENG 1 OVERTORQUE */
    { (uint16_t)FLT_ENG_OVERTORQUE, 0, 0 },
};
static const advice_value_t k_value_15[] = { /* ENG 1 OVERTORQUE */
    { "TQ 1", "sim.eng1_tq", "%", ADVICE_LIMIT_MAX, (double)(FCS_ENG_AEO_TQ_MAX) },
};
static const advice_fault_ref_t k_fault_16[] = { /* ENG 2 OVERTORQUE */
    { (uint16_t)FLT_ENG_OVERTORQUE, 1, 1 },
};
static const advice_value_t k_value_16[] = { /* ENG 2 OVERTORQUE */
    { "TQ 2", "sim.eng2_tq", "%", ADVICE_LIMIT_MAX, (double)(FCS_ENG_AEO_TQ_MAX) },
};
static const advice_cause_t k_cause_17[] = { /* ACTUATOR */
    { "act * slow", "A servo moves too slowly to follow its command" },
    { "act * jam", "A servo is jammed and does not follow its command" },
};
static const advice_fault_ref_t k_fault_17[] = { /* ACTUATOR */
    { (uint16_t)FLT_ACT_TRACK, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_18[] = { /* AHRS FAIL */
    { "ahrs * *", "The attitude sources (AHRS) have failed" },
};
static const advice_fault_ref_t k_fault_18[] = { /* AHRS FAIL */
    { (uint16_t)FLT_SENSOR, 16, 18 },
    { (uint16_t)FLT_SENSOR_INVALID, 16, 18 },
};
static const advice_cause_t k_cause_19[] = { /* IMU FAIL */
    { "imu * *", "The rate sensors (IMU) have failed" },
    { "imu_hw * *", "The rate sensors (IMU) have failed" },
};
static const advice_fault_ref_t k_fault_19[] = { /* IMU FAIL */
    { (uint16_t)FLT_SENSOR, 0, 2 },
    { (uint16_t)FLT_SENSOR_INVALID, 0, 2 },
};
static const advice_cause_t k_cause_20[] = { /* ENG 1 START ABORT */
    { "eng 1 hotstart", "The start of engine 1 was stopped: too hot (TOT above 819 deg C)" },
    { "eng 1 hungstart", "The start of engine 1 was stopped: it hung (N1 not rising)" },
    { "eng 1 flameout", "The start of engine 1 was stopped: no light-off" },
    { "fuel 1 starve", "The start of engine 1 was stopped: no fuel, no light-off" },
};
static const advice_fault_ref_t k_fault_20[] = { /* ENG 1 START ABORT */
    { (uint16_t)FLT_ENG_START_ABORT, 0, 0 },
};
static const advice_value_t k_value_20[] = { /* ENG 1 START ABORT */
    { "TOT 1", "sim.eng1_tot", "deg C", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_21[] = { /* ENG 2 START ABORT */
    { "eng 2 hotstart", "The start of engine 2 was stopped: too hot (TOT above 819 deg C)" },
    { "eng 2 hungstart", "The start of engine 2 was stopped: it hung (N1 not rising)" },
    { "eng 2 flameout", "The start of engine 2 was stopped: no light-off" },
    { "fuel 2 starve", "The start of engine 2 was stopped: no fuel, no light-off" },
};
static const advice_fault_ref_t k_fault_21[] = { /* ENG 2 START ABORT */
    { (uint16_t)FLT_ENG_START_ABORT, 1, 1 },
};
static const advice_value_t k_value_21[] = { /* ENG 2 START ABORT */
    { "TOT 2", "sim.eng2_tot", "deg C", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_22[] = { /* FCC POWER */
    { "elec bus 1 short", "DC BUS 1 is shorted to ground: flight computer A has shut down" },
    { "elec bus 2 short", "DC BUS 2 is shorted to ground: flight computer B has shut down" },
    { "elec bus ess short", "The essential bus is shorted to ground: flight computer C has shut down" },
    { "elec interrupt *", "A bus was cut off for a moment: its flight computer rides through or restarts" },
};
static const advice_fault_ref_t k_fault_22[] = { /* FCC POWER */
    { (uint16_t)FLT_POWER_LOW, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_PWR_SHUTDOWN, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_PWR_LANE_AWAY, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_23[] = { /* GNSS FAIL */
    { "gnss * *", "Satellite position (GNSS) has failed" },
};
static const advice_fault_ref_t k_fault_23[] = { /* GNSS FAIL */
    { (uint16_t)FLT_NAV_GNSS_REJECT, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_SENSOR, 64, 66 },
    { (uint16_t)FLT_SENSOR_INVALID, 64, 66 },
};
static const advice_cause_t k_cause_24[] = { /* RADALT FAIL */
    { "radalt * *", "The radar altimeters have failed" },
};
static const advice_fault_ref_t k_fault_24[] = { /* RADALT FAIL */
    { (uint16_t)FLT_SENSOR, 48, 50 },
    { (uint16_t)FLT_SENSOR_INVALID, 48, 50 },
};
static const advice_cause_t k_cause_25[] = { /* AIR DATA FAIL */
    { "air * *", "The air data units have failed" },
    { "pitot * *", "A pitot probe is blocked or its heater failed: airspeed is unreliable" },
    { "static * *", "A static port is blocked: pressure altitude is unreliable" },
    { "tat * *", "An air temperature probe has failed" },
};
static const advice_fault_ref_t k_fault_25[] = { /* AIR DATA FAIL */
    { (uint16_t)FLT_AIRSPEED_UNREL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_BARO_ALT_UNREL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_BARO_VS_UNREL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_SENSOR, 32, 34 },
    { (uint16_t)FLT_SENSOR_INVALID, 32, 34 },
};
static const advice_cause_t k_cause_26[] = { /* SENSOR DEGRADED */
    { "imu * *", "" },
    { "imu_hw * *", "" },
    { "ahrs * *", "" },
    { "air * *", "" },
    { "radalt * *", "" },
    { "gnss * *", "" },
    { "incept * *", "" },
    { "lvdt * *", "" },
    { "nr * *", "" },
    { "pitot * *", "" },
    { "static * *", "" },
    { "tat * *", "" },
    { "mag * *", "" },
};
static const advice_fault_ref_t k_fault_26[] = { /* SENSOR DEGRADED */
    { (uint16_t)FLT_SENSOR, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_SENSOR_INVALID, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_INPUT, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_29[] = { /* ENG 1 STARTING */
    { "N1 1", "sim.eng1_n1", "%", ADVICE_LIMIT_NONE, 0.0 },
    { "TOT 1", "sim.eng1_tot", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_ENG_TOT_START_MAX) },
};
static const advice_value_t k_value_30[] = { /* ENG 2 STARTING */
    { "N1 2", "sim.eng2_n1", "%", ADVICE_LIMIT_NONE, 0.0 },
    { "TOT 2", "sim.eng2_tot", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_ENG_TOT_START_MAX) },
};
static const advice_cause_t k_cause_33[] = { /* ENG 1 RELIGHT */
    { "eng 1 flameout", "Engine 1 flamed out: this relight cannot succeed" },
};
static const advice_fault_ref_t k_fault_33[] = { /* ENG 1 RELIGHT */
    { (uint16_t)FLT_ENG_FLAMEOUT, 0, 0 },
};
static const advice_value_t k_value_33[] = { /* ENG 1 RELIGHT */
    { "N1 1", "sim.eng1_n1", "%", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_34[] = { /* ENG 2 RELIGHT */
    { "eng 2 flameout", "Engine 2 flamed out: this relight cannot succeed" },
};
static const advice_fault_ref_t k_fault_34[] = { /* ENG 2 RELIGHT */
    { (uint16_t)FLT_ENG_FLAMEOUT, 1, 1 },
};
static const advice_value_t k_value_34[] = { /* ENG 2 RELIGHT */
    { "N1 2", "sim.eng2_n1", "%", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_35[] = { /* ENG 1 OIL PRESS */
    { "oil 1 leak", "Engine 1 is losing its oil" },
};
static const advice_fault_ref_t k_fault_35[] = { /* ENG 1 OIL PRESS */
    { (uint16_t)FLT_ENG_OIL_PRESS, 0, 0 },
};
static const advice_value_t k_value_35[] = { /* ENG 1 OIL PRESS */
    { "OIL P 1", "fcs.eng1_oil_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_ENG_OIL_P_MIN) },
};
static const advice_cause_t k_cause_36[] = { /* ENG 2 OIL PRESS */
    { "oil 2 leak", "Engine 2 is losing its oil" },
};
static const advice_fault_ref_t k_fault_36[] = { /* ENG 2 OIL PRESS */
    { (uint16_t)FLT_ENG_OIL_PRESS, 1, 1 },
};
static const advice_value_t k_value_36[] = { /* ENG 2 OIL PRESS */
    { "OIL P 2", "fcs.eng2_oil_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_ENG_OIL_P_MIN) },
};
static const advice_cause_t k_cause_37[] = { /* MGB OIL PRESS */
    { "oil mgb loss", "The main gearbox has lost its oil pressure" },
    { "chip mgb on", "The main gearbox oil pump has failed after the chip warning" },
};
static const advice_fault_ref_t k_fault_37[] = { /* MGB OIL PRESS */
    { (uint16_t)FLT_MGB_OIL_PRESS, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_37[] = { /* MGB OIL PRESS */
    { "MGB OIL P", "fcs.mgb_oil_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_MGB_OIL_P_MIN) },
    { "MGB OIL T", "fcs.mgb_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_MGB_OIL_T_MAX) },
};
static const advice_cause_t k_cause_38[] = { /* MGB OIL TEMP */
    { "oil mgb loss", "The main gearbox runs without oil pressure and is overheating" },
    { "chip mgb on", "A worn main gearbox bearing is heating the oil" },
};
static const advice_fault_ref_t k_fault_38[] = { /* MGB OIL TEMP */
    { (uint16_t)FLT_MGB_OIL_TEMP, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_38[] = { /* MGB OIL TEMP */
    { "MGB OIL T", "fcs.mgb_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_MGB_OIL_T_MAX) },
    { "MGB OIL P", "fcs.mgb_oil_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_MGB_OIL_P_MIN) },
};
static const advice_cause_t k_cause_39[] = { /* ENG 1 OVERSPEED */
    { "freewheel 1 slip", "Engine 1's freewheel slips: the engine runs away without load" },
};
static const advice_fault_ref_t k_fault_39[] = { /* ENG 1 OVERSPEED */
    { (uint16_t)FLT_ENG_N2_HIGH, 0, 0 },
    { (uint16_t)FLT_ENG_OSP_TRIP, 0, 0 },
};
static const advice_value_t k_value_39[] = { /* ENG 1 OVERSPEED */
    { "N2 1", "fcs.eng1_n2", "%", ADVICE_LIMIT_MAX, (double)(FCS_DRV_N2_HIGH) },
};
static const advice_cause_t k_cause_40[] = { /* ENG 2 OVERSPEED */
    { "freewheel 2 slip", "Engine 2's freewheel slips: the engine runs away without load" },
};
static const advice_fault_ref_t k_fault_40[] = { /* ENG 2 OVERSPEED */
    { (uint16_t)FLT_ENG_N2_HIGH, 1, 1 },
    { (uint16_t)FLT_ENG_OSP_TRIP, 1, 1 },
};
static const advice_value_t k_value_40[] = { /* ENG 2 OVERSPEED */
    { "N2 2", "fcs.eng2_n2", "%", ADVICE_LIMIT_MAX, (double)(FCS_DRV_N2_HIGH) },
};
static const advice_cause_t k_cause_41[] = { /* ENG 1 OIL TEMP */
    { "oil 1 hot", "Engine 1's oil cooler has failed" },
    { "oil 1 leak", "Engine 1 is running out of oil" },
    { "chip eng1 on", "A worn bearing is heating engine 1's oil" },
};
static const advice_fault_ref_t k_fault_41[] = { /* ENG 1 OIL TEMP */
    { (uint16_t)FLT_ENG_OIL_TEMP, 0, 0 },
};
static const advice_value_t k_value_41[] = { /* ENG 1 OIL TEMP */
    { "OIL T 1", "fcs.eng1_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_ENG_OIL_T_MAX) },
};
static const advice_cause_t k_cause_42[] = { /* ENG 2 OIL TEMP */
    { "oil 2 hot", "Engine 2's oil cooler has failed" },
    { "oil 2 leak", "Engine 2 is running out of oil" },
    { "chip eng2 on", "A worn bearing is heating engine 2's oil" },
};
static const advice_fault_ref_t k_fault_42[] = { /* ENG 2 OIL TEMP */
    { (uint16_t)FLT_ENG_OIL_TEMP, 1, 1 },
};
static const advice_value_t k_value_42[] = { /* ENG 2 OIL TEMP */
    { "OIL T 2", "fcs.eng2_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_ENG_OIL_T_MAX) },
};
static const advice_cause_t k_cause_43[] = { /* ENG 1 CHIP */
    { "chip eng1 on", "Metal on engine 1's chip detector: a bearing is wearing" },
};
static const advice_fault_ref_t k_fault_43[] = { /* ENG 1 CHIP */
    { (uint16_t)FLT_ENG_CHIP, 0, 0 },
};
static const advice_cause_t k_cause_44[] = { /* ENG 2 CHIP */
    { "chip eng2 on", "Metal on engine 2's chip detector: a bearing is wearing" },
};
static const advice_fault_ref_t k_fault_44[] = { /* ENG 2 CHIP */
    { (uint16_t)FLT_ENG_CHIP, 1, 1 },
};
static const advice_cause_t k_cause_45[] = { /* MGB CHIP */
    { "chip mgb on", "Metal on the main gearbox chip detector: a bearing is wearing" },
};
static const advice_fault_ref_t k_fault_45[] = { /* MGB CHIP */
    { (uint16_t)FLT_MGB_CHIP, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_45[] = { /* MGB CHIP */
    { "MGB OIL T", "fcs.mgb_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_MGB_OIL_T_MAX) },
};
static const advice_cause_t k_cause_46[] = { /* TGB CHIP */
    { "chip tgb on", "Metal on the tail gearbox chip detector: a bearing is wearing" },
};
static const advice_fault_ref_t k_fault_46[] = { /* TGB CHIP */
    { (uint16_t)FLT_TGB_CHIP, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_46[] = { /* TGB CHIP */
    { "TGB OIL T", "fcs.tgb_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_TGB_OIL_T_MAX) },
};
static const advice_cause_t k_cause_47[] = { /* TGB OIL TEMP */
    { "chip tgb on", "A worn tail gearbox bearing is heating its oil" },
};
static const advice_fault_ref_t k_fault_47[] = { /* TGB OIL TEMP */
    { (uint16_t)FLT_TGB_OIL_TEMP, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_47[] = { /* TGB OIL TEMP */
    { "TGB OIL T", "fcs.tgb_oil_temp", "deg C", ADVICE_LIMIT_MAX, (double)(FCS_DRV_TGB_OIL_T_MAX) },
};
static const advice_cause_t k_cause_48[] = { /* FUEL LOW */
    { "fuel main leak", "Fuel is low: the main tank is leaking" },
    { "fuel * xfer", "A supply tank is running empty: its transfer pump has failed" },
};
static const advice_fault_ref_t k_fault_48[] = { /* FUEL LOW */
    { (uint16_t)FLT_FUEL_LOW_QTY, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_FUEL_LOW_LEVEL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_48[] = { /* FUEL LOW */
    { "FUEL", "fcs.fuel_qty", "kg", ADVICE_LIMIT_MIN, (double)(FCS_DRV_FUEL_LOW_KG) },
    { "ENDURANCE", "fcs.fuel_endurance", "min", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_49[] = { /* FUEL 1 PRESS */
    { "fuel 1 starve", "Engine 1's fuel feed is blocked: it flames out in 3 s" },
    { "fuel 1 pump", "Engine 1's boost pump has failed: it draws its fuel by suction" },
};
static const advice_fault_ref_t k_fault_49[] = { /* FUEL 1 PRESS */
    { (uint16_t)FLT_FUEL_PRESS, 0, 0 },
};
static const advice_value_t k_value_49[] = { /* FUEL 1 PRESS */
    { "FUEL P 1", "fcs.eng1_fuel_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_FUEL_P_MIN) },
};
static const advice_cause_t k_cause_50[] = { /* FUEL 2 PRESS */
    { "fuel 2 starve", "Engine 2's fuel feed is blocked: it flames out in 3 s" },
    { "fuel 2 pump", "Engine 2's boost pump has failed: it draws its fuel by suction" },
};
static const advice_fault_ref_t k_fault_50[] = { /* FUEL 2 PRESS */
    { (uint16_t)FLT_FUEL_PRESS, 1, 1 },
};
static const advice_value_t k_value_50[] = { /* FUEL 2 PRESS */
    { "FUEL P 2", "fcs.eng2_fuel_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_FUEL_P_MIN) },
};
static const advice_cause_t k_cause_51[] = { /* FUEL 1 FILTER */
    { "fuel 1 filter", "Engine 1's fuel filter is clogging" },
};
static const advice_fault_ref_t k_fault_51[] = { /* FUEL 1 FILTER */
    { (uint16_t)FLT_FUEL_FILTER, 0, 0 },
};
static const advice_cause_t k_cause_52[] = { /* FUEL 2 FILTER */
    { "fuel 2 filter", "Engine 2's fuel filter is clogging" },
};
static const advice_fault_ref_t k_fault_52[] = { /* FUEL 2 FILTER */
    { (uint16_t)FLT_FUEL_FILTER, 1, 1 },
};
static const advice_cause_t k_cause_53[] = { /* FUEL 1 PUMP */
    { "fuel 1 pump", "The boost pump of supply tank 1 has failed" },
};
static const advice_fault_ref_t k_fault_53[] = { /* FUEL 1 PUMP */
    { (uint16_t)FLT_FUEL_PUMP, 0, 0 },
};
static const advice_value_t k_value_53[] = { /* FUEL 1 PUMP */
    { "FUEL P 1", "fcs.eng1_fuel_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_FUEL_P_MIN) },
};
static const advice_cause_t k_cause_54[] = { /* FUEL 2 PUMP */
    { "fuel 2 pump", "The boost pump of supply tank 2 has failed" },
};
static const advice_fault_ref_t k_fault_54[] = { /* FUEL 2 PUMP */
    { (uint16_t)FLT_FUEL_PUMP, 1, 1 },
};
static const advice_value_t k_value_54[] = { /* FUEL 2 PUMP */
    { "FUEL P 2", "fcs.eng2_fuel_press", "bar", ADVICE_LIMIT_MIN, (double)(FCS_DRV_FUEL_P_MIN) },
};
static const advice_cause_t k_cause_55[] = { /* XFER PUMP */
    { "fuel 1 xfer", "Transfer pump 1 has failed: supply tank 1 is no longer filled" },
    { "fuel 2 xfer", "Transfer pump 2 has failed: supply tank 2 is no longer filled" },
};
static const advice_fault_ref_t k_fault_55[] = { /* XFER PUMP */
    { (uint16_t)FLT_FUEL_XFER, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_55[] = { /* XFER PUMP */
    { "SUPPLY 1", "fcs.fuel_supply1", "kg", ADVICE_LIMIT_MIN, (double)(DT_LOW_LEVEL_KG) },
    { "SUPPLY 2", "fcs.fuel_supply2", "kg", ADVICE_LIMIT_MIN, (double)(DT_LOW_LEVEL_KG) },
};
static const advice_cause_t k_cause_56[] = { /* FUEL LEAK */
    { "fuel main leak", "The main tank is leaking" },
};
static const advice_fault_ref_t k_fault_56[] = { /* FUEL LEAK */
    { (uint16_t)FLT_FUEL_LEAK, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_56[] = { /* FUEL LEAK */
    { "FUEL", "fcs.fuel_qty", "kg", ADVICE_LIMIT_MIN, (double)(FCS_DRV_FUEL_LOW_KG) },
    { "ENDURANCE", "fcs.fuel_endurance", "min", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_57[] = { /* VIBRATION */
    { "vib tr on", "A tail drive shaft bearing is failing: the shaft breaks within minutes" },
    { "vib mr on", "A main rotor blade is damaged or out of track" },
    { "chip tgb on", "A worn tail gearbox bearing shakes the tail drive shaft" },
};
static const advice_fault_ref_t k_fault_57[] = { /* VIBRATION */
    { (uint16_t)FLT_VIB_TR_SHAFT, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_VIB_MR_1R, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_VIB_MR_NR, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_57[] = { /* VIBRATION */
    { "1/REV", "fcs.vib_1r", "in/s", ADVICE_LIMIT_MAX, (double)(FCS_DRV_VIB_1R_MAX) },
    { "4/REV", "fcs.vib_nr", "in/s", ADVICE_LIMIT_MAX, (double)(FCS_DRV_VIB_NR_MAX) },
    { "TAIL SHAFT", "fcs.vib_tr", "in/s", ADVICE_LIMIT_MAX, (double)(FCS_DRV_VIB_TR_MAX) },
};
static const advice_cause_t k_cause_58[] = { /* ACT FWD FAIL */
    { "act fwd jam", "The forward swashplate servo is jammed" },
    { "mce fwd * *", "The forward swashplate servo has no working control channel" },
};
static const advice_fault_ref_t k_fault_58[] = { /* ACT FWD FAIL */
    { (uint16_t)FLT_ACT_RAM_JAM, 0, 0 },
    { (uint16_t)FLT_ACT_NO_CHANNEL, 0, 0 },
};
static const advice_cause_t k_cause_59[] = { /* ACT LEFT FAIL */
    { "act left jam", "The left swashplate servo is jammed" },
    { "mce left * *", "The left swashplate servo has no working control channel" },
};
static const advice_fault_ref_t k_fault_59[] = { /* ACT LEFT FAIL */
    { (uint16_t)FLT_ACT_RAM_JAM, 1, 1 },
    { (uint16_t)FLT_ACT_NO_CHANNEL, 1, 1 },
};
static const advice_cause_t k_cause_60[] = { /* ACT RIGHT FAIL */
    { "act right jam", "The right swashplate servo is jammed" },
    { "mce right * *", "The right swashplate servo has no working control channel" },
};
static const advice_fault_ref_t k_fault_60[] = { /* ACT RIGHT FAIL */
    { (uint16_t)FLT_ACT_RAM_JAM, 2, 2 },
    { (uint16_t)FLT_ACT_NO_CHANNEL, 2, 2 },
};
static const advice_cause_t k_cause_61[] = { /* ACT TAIL FAIL */
    { "act tail jam", "The tail rotor actuator is jammed" },
    { "mce tail * *", "The tail rotor actuator has no working control channel" },
};
static const advice_fault_ref_t k_fault_61[] = { /* ACT TAIL FAIL */
    { (uint16_t)FLT_ACT_RAM_JAM, 3, 3 },
    { (uint16_t)FLT_ACT_NO_CHANNEL, 3, 3 },
};
static const advice_cause_t k_cause_62[] = { /* ACT FWD DEGRADED */
    { "mce fwd * *", "A control channel of the forward servo has failed and is isolated" },
    { "act fwd spool", "The control valve slide of the forward servo is jammed: its second slide works" },
    { "act fwd bypass1", "Ram half 1 of the forward servo is bypassed" },
    { "act fwd bypass2", "Ram half 2 of the forward servo is bypassed" },
};
static const advice_fault_ref_t k_fault_62[] = { /* ACT FWD DEGRADED */
    { (uint16_t)FLT_ACT_SPOOL_JAM, 0, 0 },
    { (uint16_t)FLT_ACT_BYPASS1, 0, 0 },
    { (uint16_t)FLT_ACT_BYPASS2, 0, 0 },
    { (uint16_t)FLT_ACT_FORCE_FIGHT, 0, 2 },
    { (uint16_t)FLT_MCE_CMD_TIMEOUT, 0, 2 },
    { (uint16_t)FLT_MCE_CMD_INVALID, 0, 2 },
    { (uint16_t)FLT_MCE_LVDT, 0, 2 },
    { (uint16_t)FLT_MCE_COIL_OPEN, 0, 2 },
    { (uint16_t)FLT_MCE_COIL_SHORT, 0, 2 },
    { (uint16_t)FLT_MCE_PWR_STAGE, 0, 2 },
    { (uint16_t)FLT_MCE_ISENSE, 0, 2 },
    { (uint16_t)FLT_MCE_OVERTEMP, 0, 2 },
    { (uint16_t)FLT_MCE_UNDERVOLT, 0, 2 },
    { (uint16_t)FLT_MCE_HALT, 0, 2 },
    { (uint16_t)FLT_MCE_BUS_LOSS, 0, 2 },
    { (uint16_t)FLT_MCE_STATUS_INVALID, 0, 2 },
    { (uint16_t)FLT_MCE_NO_STATUS, 0, 2 },
    { (uint16_t)FLT_MCE_PBIT, 0, 2 },
    { (uint16_t)FLT_MCE_TEMP_WARN, 0, 2 },
};
static const advice_cause_t k_cause_63[] = { /* ACT LEFT DEGRADED */
    { "mce left * *", "A control channel of the left servo has failed and is isolated" },
    { "act left spool", "The control valve slide of the left servo is jammed: its second slide works" },
    { "act left bypass1", "Ram half 1 of the left servo is bypassed" },
    { "act left bypass2", "Ram half 2 of the left servo is bypassed" },
};
static const advice_fault_ref_t k_fault_63[] = { /* ACT LEFT DEGRADED */
    { (uint16_t)FLT_ACT_SPOOL_JAM, 1, 1 },
    { (uint16_t)FLT_ACT_BYPASS1, 1, 1 },
    { (uint16_t)FLT_ACT_BYPASS2, 1, 1 },
    { (uint16_t)FLT_ACT_FORCE_FIGHT, 16, 18 },
    { (uint16_t)FLT_MCE_CMD_TIMEOUT, 16, 18 },
    { (uint16_t)FLT_MCE_CMD_INVALID, 16, 18 },
    { (uint16_t)FLT_MCE_LVDT, 16, 18 },
    { (uint16_t)FLT_MCE_COIL_OPEN, 16, 18 },
    { (uint16_t)FLT_MCE_COIL_SHORT, 16, 18 },
    { (uint16_t)FLT_MCE_PWR_STAGE, 16, 18 },
    { (uint16_t)FLT_MCE_ISENSE, 16, 18 },
    { (uint16_t)FLT_MCE_OVERTEMP, 16, 18 },
    { (uint16_t)FLT_MCE_UNDERVOLT, 16, 18 },
    { (uint16_t)FLT_MCE_HALT, 16, 18 },
    { (uint16_t)FLT_MCE_BUS_LOSS, 16, 18 },
    { (uint16_t)FLT_MCE_STATUS_INVALID, 16, 18 },
    { (uint16_t)FLT_MCE_NO_STATUS, 16, 18 },
    { (uint16_t)FLT_MCE_PBIT, 16, 18 },
    { (uint16_t)FLT_MCE_TEMP_WARN, 16, 18 },
};
static const advice_cause_t k_cause_64[] = { /* ACT RIGHT DEGRADED */
    { "mce right * *", "A control channel of the right servo has failed and is isolated" },
    { "act right spool", "The control valve slide of the right servo is jammed: its second slide works" },
    { "act right bypass1", "Ram half 1 of the right servo is bypassed" },
    { "act right bypass2", "Ram half 2 of the right servo is bypassed" },
};
static const advice_fault_ref_t k_fault_64[] = { /* ACT RIGHT DEGRADED */
    { (uint16_t)FLT_ACT_SPOOL_JAM, 2, 2 },
    { (uint16_t)FLT_ACT_BYPASS1, 2, 2 },
    { (uint16_t)FLT_ACT_BYPASS2, 2, 2 },
    { (uint16_t)FLT_ACT_FORCE_FIGHT, 32, 34 },
    { (uint16_t)FLT_MCE_CMD_TIMEOUT, 32, 34 },
    { (uint16_t)FLT_MCE_CMD_INVALID, 32, 34 },
    { (uint16_t)FLT_MCE_LVDT, 32, 34 },
    { (uint16_t)FLT_MCE_COIL_OPEN, 32, 34 },
    { (uint16_t)FLT_MCE_COIL_SHORT, 32, 34 },
    { (uint16_t)FLT_MCE_PWR_STAGE, 32, 34 },
    { (uint16_t)FLT_MCE_ISENSE, 32, 34 },
    { (uint16_t)FLT_MCE_OVERTEMP, 32, 34 },
    { (uint16_t)FLT_MCE_UNDERVOLT, 32, 34 },
    { (uint16_t)FLT_MCE_HALT, 32, 34 },
    { (uint16_t)FLT_MCE_BUS_LOSS, 32, 34 },
    { (uint16_t)FLT_MCE_STATUS_INVALID, 32, 34 },
    { (uint16_t)FLT_MCE_NO_STATUS, 32, 34 },
    { (uint16_t)FLT_MCE_PBIT, 32, 34 },
    { (uint16_t)FLT_MCE_TEMP_WARN, 32, 34 },
};
static const advice_cause_t k_cause_65[] = { /* ACT TAIL DEGRADED */
    { "mce tail * *", "A control channel of the tail rotor actuator has failed and is isolated" },
};
static const advice_fault_ref_t k_fault_65[] = { /* ACT TAIL DEGRADED */
    { (uint16_t)FLT_ACT_FORCE_FIGHT, 48, 50 },
    { (uint16_t)FLT_MCE_CMD_TIMEOUT, 48, 50 },
    { (uint16_t)FLT_MCE_CMD_INVALID, 48, 50 },
    { (uint16_t)FLT_MCE_LVDT, 48, 50 },
    { (uint16_t)FLT_MCE_COIL_OPEN, 48, 50 },
    { (uint16_t)FLT_MCE_COIL_SHORT, 48, 50 },
    { (uint16_t)FLT_MCE_PWR_STAGE, 48, 50 },
    { (uint16_t)FLT_MCE_ISENSE, 48, 50 },
    { (uint16_t)FLT_MCE_OVERTEMP, 48, 50 },
    { (uint16_t)FLT_MCE_UNDERVOLT, 48, 50 },
    { (uint16_t)FLT_MCE_HALT, 48, 50 },
    { (uint16_t)FLT_MCE_BUS_LOSS, 48, 50 },
    { (uint16_t)FLT_MCE_STATUS_INVALID, 48, 50 },
    { (uint16_t)FLT_MCE_NO_STATUS, 48, 50 },
    { (uint16_t)FLT_MCE_PBIT, 48, 50 },
    { (uint16_t)FLT_MCE_TEMP_WARN, 48, 50 },
};
static const advice_fault_ref_t k_fault_66[] = { /* FMS DISAGREE */
    { (uint16_t)FLT_FMS_DISAGREE, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_67[] = { /* OBSTACLE */
    { (uint16_t)FLT_FMS_PROXIMITY, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_67[] = { /* OBSTACLE */
    { "CLOSEST", "obs.closest", "m", ADVICE_LIMIT_MIN, (double)(PLN_PROX_D) },
};
static const advice_fault_ref_t k_fault_68[] = { /* FMS NO PATH */
    { (uint16_t)FLT_FMS_OBST_MISSING, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_FMS_PLAN_GOAL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_FMS_NO_PATH, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_FMS_GA_BLOCKED, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_69[] = { /* FCS GND SPEED */
    { "air * *", "No usable airspeed: the air data units have failed" },
    { "pitot * *", "No usable airspeed: a pitot probe is blocked or its heater failed" },
};
static const advice_fault_ref_t k_fault_69[] = { /* FCS GND SPEED */
    { (uint16_t)FLT_LAW_GND_SPEED, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_69[] = { /* FCS GND SPEED */
    { "IAS", "fcs.ias", "m/s", ADVICE_LIMIT_NONE, 0.0 },
    { "GS", "fcs.gs", "m/s", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_70[] = { /* GEN 1 DISCON */
    { "elec gen 1 fail", "Generator 1 has failed: generator 2 alone is enough for every bus" },
    { "elec bus 1 short", "DC BUS 1 is shorted to ground: its protection took generator 1 off line" },
};
static const advice_fault_ref_t k_fault_70[] = { /* GEN 1 DISCON */
    { (uint16_t)FLT_ELEC_GEN_OFF, 0, 0 },
};
static const advice_value_t k_value_70[] = { /* GEN 1 DISCON */
    { "GEN 1", "fcs.elec_gen1_a", "A", ADVICE_LIMIT_NONE, 0.0 },
    { "GEN 2", "fcs.elec_gen2_a", "A", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_71[] = { /* GEN 2 DISCON */
    { "elec gen 2 fail", "Generator 2 has failed: generator 1 alone is enough for every bus" },
    { "elec bus 2 short", "DC BUS 2 is shorted to ground: its protection took generator 2 off line" },
};
static const advice_fault_ref_t k_fault_71[] = { /* GEN 2 DISCON */
    { (uint16_t)FLT_ELEC_GEN_OFF, 1, 1 },
};
static const advice_value_t k_value_71[] = { /* GEN 2 DISCON */
    { "GEN 1", "fcs.elec_gen1_a", "A", ADVICE_LIMIT_NONE, 0.0 },
    { "GEN 2", "fcs.elec_gen2_a", "A", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_72[] = { /* DC BUS 1 OFF */
    { "elec bus 1 short", "DC BUS 1 is shorted to ground: its bus tie and generator 1 have tripped" },
    { "elec interrupt 1", "DC BUS 1 is cut off for a moment: it comes back by itself" },
    { "elec tie 1 open", "Bus tie 1 is open and generator 1 is off line: nothing feeds DC BUS 1" },
};
static const advice_fault_ref_t k_fault_72[] = { /* DC BUS 1 OFF */
    { (uint16_t)FLT_ELEC_BUS_OFF, 0, 0 },
};
static const advice_value_t k_value_72[] = { /* DC BUS 1 OFF */
    { "DC BUS 1", "fcs.elec_bus1_v", "V", ADVICE_LIMIT_MIN, (double)(ELC_BUS_OFF_V) },
};
static const advice_cause_t k_cause_73[] = { /* DC BUS 2 OFF */
    { "elec bus 2 short", "DC BUS 2 is shorted to ground: its bus tie and generator 2 have tripped" },
    { "elec interrupt 2", "DC BUS 2 is cut off for a moment: it comes back by itself" },
    { "elec tie 2 open", "Bus tie 2 is open and generator 2 is off line: nothing feeds DC BUS 2" },
};
static const advice_fault_ref_t k_fault_73[] = { /* DC BUS 2 OFF */
    { (uint16_t)FLT_ELEC_BUS_OFF, 1, 1 },
};
static const advice_value_t k_value_73[] = { /* DC BUS 2 OFF */
    { "DC BUS 2", "fcs.elec_bus2_v", "V", ADVICE_LIMIT_MIN, (double)(ELC_BUS_OFF_V) },
};
static const advice_cause_t k_cause_74[] = { /* ESS BUS OFF */
    { "elec bus ess short", "The essential bus is shorted to ground: its three feeders have tripped" },
    { "elec interrupt ess", "The essential bus is cut off for a moment: it comes back by itself" },
};
static const advice_fault_ref_t k_fault_74[] = { /* ESS BUS OFF */
    { (uint16_t)FLT_ELEC_BUS_OFF, 2, 2 },
};
static const advice_value_t k_value_74[] = { /* ESS BUS OFF */
    { "ESS BUS", "fcs.elec_ess_v", "V", ADVICE_LIMIT_MIN, (double)(ELC_BUS_OFF_V) },
};
static const advice_cause_t k_cause_75[] = { /* BATT ONLY */
    { "elec gen * fail", "" },
    { "elec bus * short", "" },
    { "eng * flameout", "A stopped engine drives no generator: the battery alone feeds the aircraft and runs down" },
};
static const advice_fault_ref_t k_fault_75[] = { /* BATT ONLY */
    { (uint16_t)FLT_ELEC_BATT_ONLY, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_75[] = { /* BATT ONLY */
    { "ENDURANCE", "fcs.elec_endurance", "min", ADVICE_LIMIT_MIN, (double)(ELC_ENDURANCE_LOW_MIN) },
    { "CHARGE", "fcs.elec_batt_soc", "%", ADVICE_LIMIT_NONE, 0.0 },
};
static const uint8_t k_follows_75[] = { /* BATT ONLY */
    5u, /* DUAL ENG OUT */
};
static const advice_cause_t k_cause_76[] = { /* BATT LOW */
    { "elec gen * fail", "" },
    { "elec bus * short", "" },
};
static const advice_fault_ref_t k_fault_76[] = { /* BATT LOW */
    { (uint16_t)FLT_ELEC_BATT_LOW, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_76[] = { /* BATT LOW */
    { "ENDURANCE", "fcs.elec_endurance", "min", ADVICE_LIMIT_MIN, (double)(ELC_ENDURANCE_LOW_MIN) },
    { "CHARGE", "fcs.elec_batt_soc", "%", ADVICE_LIMIT_NONE, 0.0 },
};
static const uint8_t k_follows_76[] = { /* BATT LOW */
    5u, /* DUAL ENG OUT */
};
static const advice_cause_t k_cause_77[] = { /* BATT DISCON */
    { "elec batt fail", "The battery has failed (open circuit): nothing is in reserve if both generators fail" },
    { "elec bus batt short", "The battery bus is shorted to ground: the battery and both bus ties are off" },
};
static const advice_fault_ref_t k_fault_77[] = { /* BATT DISCON */
    { (uint16_t)FLT_ELEC_BATT_OFF, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_77[] = { /* BATT DISCON */
    { "BATT", "fcs.elec_batt_v", "V", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_78[] = { /* BATT DISCH */
    { "elec tie * open", "A bus tie is stuck open: the generator on line cannot reach the battery bus" },
};
static const advice_fault_ref_t k_fault_78[] = { /* BATT DISCH */
    { (uint16_t)FLT_ELEC_BATT_DISCH, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_78[] = { /* BATT DISCH */
    { "BATT", "fcs.elec_batt_a", "A", ADVICE_LIMIT_NONE, 0.0 },
    { "CHARGE", "fcs.elec_batt_soc", "%", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_79[] = { /* BUS TIE OPEN */
    { "elec tie * open", "A bus tie is stuck open: that DC bus has only its own generator, no battery behind it" },
    { "elec bus * short", "A bus is shorted to ground: the protection opened the ties to keep the others apart from it" },
};
static const advice_fault_ref_t k_fault_79[] = { /* BUS TIE OPEN */
    { (uint16_t)FLT_ELEC_TIE_OPEN, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_80[] = { /* BELOW MSA */
    { (uint16_t)FLT_FMS_BELOW_MSA, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_80[] = { /* BELOW MSA */
    { "ALT", "fcs.alt", "m", ADVICE_LIMIT_NONE, 0.0 },
    { "TARGET", "fms.alt_tgt", "m", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_cause_t k_cause_81[] = { /* TAIL ROTOR */
    { "tr drive", "The tail rotor drive shaft has broken: the fan gives no thrust and the nose swings right" },
};
static const advice_fault_ref_t k_fault_81[] = { /* TAIL ROTOR */
    { (uint16_t)FLT_TR_DRIVE_FAIL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_TR_SPEED_LOW, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_81[] = { /* TAIL ROTOR */
    { "IAS", "fcs.ias", "m/s", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_fault_ref_t k_fault_82[] = { /* HOVER UNAVAIL */
    { (uint16_t)FLT_TR_NO_HOVER, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const uint8_t k_follows_82[] = { /* HOVER UNAVAIL */
    81u, /* TAIL ROTOR */
};
static const advice_cause_t k_cause_83[] = { /* AUTOROT LAND */
    { "tr drive", "The tail rotor drive has failed: the computers put the engines to idle and land in autorotation" },
};
static const advice_fault_ref_t k_fault_83[] = { /* AUTOROT LAND */
    { (uint16_t)FLT_TR_AUTOROT, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_83[] = { /* AUTOROT LAND */
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MIN, (double)(HLT_NR_LOW_OFF) },
};
static const uint8_t k_follows_83[] = { /* AUTOROT LAND */
    81u, /* TAIL ROTOR */
};
static const advice_cause_t k_cause_84[] = { /* BACKUP FCS */
    { "common halt", "All three flight computers have halted: the backup unit flies the aircraft" },
    { "common freeze", "All three flight computers sent frozen commands: the backup unit flies the aircraft" },
    { "common ramp", "All three flight computers sent a runaway command: the backup unit flies the aircraft" },
};
static const advice_fault_ref_t k_fault_84[] = { /* BACKUP FCS */
    { (uint16_t)FLT_BACKUP_ACTIVE, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_84[] = { /* BACKUP FCS */
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MIN, (double)(HLT_NR_LOW) },
};
static const advice_cause_t k_cause_85[] = { /* BACKUP FCS FAIL */
    { "bcu *", "The backup control unit has failed" },
};
static const advice_fault_ref_t k_fault_85[] = { /* BACKUP FCS FAIL */
    { (uint16_t)FLT_BACKUP_UNAVAIL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_86[] = { /* DEST FUEL LOW */
    { (uint16_t)FLT_FMS_FUEL_DEST, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_86[] = { /* DEST FUEL LOW */
    { "FUEL", "fcs.fuel_qty", "kg", ADVICE_LIMIT_NONE, 0.0 },
    { "ENDURANCE", "fcs.fuel_endurance", "min", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_fault_ref_t k_fault_87[] = { /* OBSTACLE AHEAD */
    { (uint16_t)FLT_VIS_AHEAD, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_VIS_FULL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_88[] = { /* VISION FAIL */
    { (uint16_t)FLT_VIS_FAIL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_89[] = { /* MON TRIP */
    { "common ramp", "All three lanes sent a runaway command: every monitor cut its lane off" },
};
static const advice_fault_ref_t k_fault_89[] = { /* MON TRIP */
    { (uint16_t)FLT_MON_TRIP, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_90[] = { /* MON FAIL */
    { "mon *", "A lane monitor has failed" },
};
static const advice_fault_ref_t k_fault_90[] = { /* MON FAIL */
    { (uint16_t)FLT_MON_FAIL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_91[] = { /* FMS GA STRAIGHT */
    { (uint16_t)FLT_FMS_GA_STRAIGHT, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_cause_t k_cause_92[] = { /* HEIGHT INVALID */
    { "bus ra * ncd", "The radar altimeters send no data (no track)" },
};
static const advice_fault_ref_t k_fault_92[] = { /* HEIGHT INVALID */
    { (uint16_t)FLT_HGT_INVALID, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_RA_NO_TRACK, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_92[] = { /* HEIGHT INVALID */
    { "ALT", "fcs.alt", "m", ADVICE_LIMIT_NONE, 0.0 },
};
static const advice_fault_ref_t k_fault_93[] = { /* LIDAR FAIL */
    { (uint16_t)FLT_VIS_LIDAR, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_94[] = { /* ENG 1 FUEL REV */
    { (uint16_t)FLT_ECU_FUEL_REV, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_95[] = { /* ENG 2 FUEL REV */
    { (uint16_t)FLT_ECU_FUEL_REV, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_96[] = { /* ENG 1 REV FAIL */
    { (uint16_t)FLT_ECU_REV_FAIL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_97[] = { /* ENG 2 REV FAIL */
    { (uint16_t)FLT_ECU_REV_FAIL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_98[] = { /* ENG 1 ECU */
    { (uint16_t)FLT_ECU_CHANNEL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_ECU_NO_LANE, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_99[] = { /* ENG 2 ECU */
    { (uint16_t)FLT_ECU_CHANNEL, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_ECU_NO_LANE, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_100[] = { /* ENG 1 REV UNTESTED */
    { (uint16_t)FLT_ECU_REV_UNTESTED, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_101[] = { /* ENG 2 REV UNTESTED */
    { (uint16_t)FLT_ECU_REV_UNTESTED, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_fault_ref_t k_fault_102[] = { /* ROTOR BRAKE */
    { (uint16_t)FLT_RBRK_START, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_RBRK_ENG_RUN, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
    { (uint16_t)FLT_RBRK_NR_HIGH, ADVICE_FAULT_ANY, ADVICE_FAULT_ANY },
};
static const advice_value_t k_value_102[] = { /* ROTOR BRAKE */
    { "NR", "fcs.nr", "%", ADVICE_LIMIT_MAX, (double)(HLT_RBRK_NR_MAX) },
};

const advice_entry_t advice_table[ADVICE_ENTRIES] = {
    { "ENG 1 FAIL", /* 0, warning */
      "Engine 1 gives no power; the computers try a relight for 10 s, then it stays failed.",
      { "Keep flying on engine 2: ease the lever down, hold 60 to 70 kt.", "Check which engine failed (ENG page) before you touch a switch.", "Land as soon as practicable." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Multiengine Emergency Operations, Single-Engine Failure; AZOS design: LLR-FCS-ENG-016 and -032, automatic relight, then FAILED until the switch is OFF; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_0, 6u, k_fault_0, 3u, k_value_0, 2u, NULL, 0u },
    { "ENG 2 FAIL", /* 1, warning */
      "Engine 2 gives no power; the computers try a relight for 10 s, then it stays failed.",
      { "Keep flying on engine 1: ease the lever down, hold 60 to 70 kt.", "Check which engine failed (ENG page) before you touch a switch.", "Land as soon as practicable." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Multiengine Emergency Operations, Single-Engine Failure; AZOS design: LLR-FCS-ENG-016 and -032, automatic relight, then FAILED until the switch is OFF; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_1, 6u, k_fault_1, 3u, k_value_1, 2u, NULL, 0u },
    { "ROTOR LOW", /* 2, warning */
      "Rotor speed is below 97 % (85 % with no engine power): the rotor is losing lift.",
      { "Lower the lever now until the rotor speed is back.", "Then raise it slowly and stay below the soft stop.", "With no engine power: fly the autorotation (DUAL ENG OUT)." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Low Rotor RPM and Rotor Stall (lower the collective at once); EC135 type-certificate data sheet: rotor speed 97 to 104 % power on, at least 85 % power off; AZOS design: HLT_NR_LOW, HLT_NR_LOW_OFF; LLR-FCS-GUI rotor-droop collective limit (GUI_NR_DROOP)",
      NULL, 0u, k_fault_2, 1u, k_value_2, 1u, NULL, 0u },
    { "ROTOR HIGH", /* 3, warning */
      "Rotor speed is above 106 %: the rotor is overspeeding.",
      { "Raise the lever a little: load on the rotor slows it.", "Avoid a fast descent with the lever fully down.", "If it stays high: land as soon as possible." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Autorotation (the collective controls the rotor RPM); Governor or Fuel Control Failure; EC135 type-certificate data sheet: rotor speed at most 106 % power off; AZOS design: HLT_NR_HIGH",
      NULL, 0u, k_fault_3, 1u, k_value_3, 1u, NULL, 0u },
    { "FCS DIRECT", /* 4, warning */
      "The rate sensors (IMU) are lost, or DIRECT law is selected: the stick moves the servos directly.",
      { "Fly with small, smooth inputs: nothing holds attitude or height.", "Do not use the autopilot: every mode is lost.", "Land as soon as possible; then FCC RESET (FCS tab)." }, 3u,
      "AZOS design: LLR-FCS-MOD-006, -007 and -012 (law selection, latch, autopilot off), LLR-FCS-GUI-018; EHEST leaflet HE 11: land as soon as possible",
      k_cause_4, 2u, k_fault_4, 1u, NULL, 0u, NULL, 0u },
    { "DUAL ENG OUT", /* 5, warning */
      "No engine gives power in flight: the aircraft is in autorotation.",
      { "Lever to the detent: the computers hold the rotor speed. Steer to a clear place.", "NORMAL law: centre the stick; the computers glide at 60 kt, flare and land.", "FCS DEGRADED or DIRECT: fly 60 to 70 kt, flare by hand, raise the lever to cushion." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Autorotation; Multiengine Emergency Operations, Dual-Engine Failure; AZOS design: HLR-FCS-238, LLR-FCS-GUI-230 to -239, the automatic autorotative landing in NORMAL law (glide at GUI_AR_V_GLIDE, flare with the stick centred, level at 4.5 m); in DEGRADED law rotor speed and cushion only, the pilot flares (LLR-FCS-GUI-019); in DIRECT law all by hand; EHEST leaflet HE 11: land immediately",
      k_cause_5, 4u, NULL, 0u, k_value_5, 1u, NULL, 0u },
    { "FCS DEGRADED", /* 6, caution */
      "Attitude data (AHRS) is lost: the stick now commands turn rates, nothing holds attitude.",
      { "Hold the attitude yourself with small inputs, by the view outside.", "Do not use the autopilot: every mode is lost. Hold height with the lever.", "Land as soon as practicable; then FCC RESET (FCS tab)." }, 3u,
      "AZOS design: LLR-FCS-MOD-006, -007 and -012, LLR-FCS-GUI-018 (rate command, heave direct); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_6, 1u, k_fault_6, 1u, NULL, 0u, NULL, 0u },
    { "FCC LANE A", /* 7, caution */
      "Flight computer lane A is out: disengaged, voted out, silent or without power.",
      { "Carry on: lanes B and C fly the aircraft.", "Press FCC RESET once (FCS tab) to try to get it back.", "If a second lane goes: land as soon as possible." }, 3u,
      "AZOS design: LLR-FCS-CAS-003 (lane not engaged, voted out or link lost); 2-out-of-3 voting, docs/architecture.md \"Redundancy\"; docs/design/electrical-power.md section 5.3 (a lane without power is away and rejoins by itself)",
      k_cause_7, 5u, k_fault_7, 3u, NULL, 0u, NULL, 0u },
    { "FCC LANE B", /* 8, caution */
      "Flight computer lane B is out: disengaged, voted out, silent or without power.",
      { "Carry on: lanes A and C fly the aircraft.", "Press FCC RESET once (FCS tab) to try to get it back.", "If a second lane goes: land as soon as possible." }, 3u,
      "AZOS design: LLR-FCS-CAS-003 (lane not engaged, voted out or link lost); 2-out-of-3 voting, docs/architecture.md \"Redundancy\"; docs/design/electrical-power.md section 5.3 (a lane without power is away and rejoins by itself)",
      k_cause_8, 5u, k_fault_8, 3u, NULL, 0u, NULL, 0u },
    { "FCC LANE C", /* 9, caution */
      "Flight computer lane C is out: disengaged, voted out, silent or without power.",
      { "Carry on: lanes A and B fly the aircraft.", "Press FCC RESET once (FCS tab) to try to get it back.", "If a second lane goes: land as soon as possible." }, 3u,
      "AZOS design: LLR-FCS-CAS-003 (lane not engaged, voted out or link lost); 2-out-of-3 voting, docs/architecture.md \"Redundancy\"; docs/design/electrical-power.md section 5.3 (a lane without power is away and rejoins by itself)",
      k_cause_9, 5u, k_fault_9, 3u, NULL, 0u, NULL, 0u },
    { "HYD 1 PRESS", /* 10, caution */
      "Hydraulic system 1 is below 100 bar: system 2 alone moves the servos, more slowly.",
      { "Fly smoothly: the servos move at 60 % of their rate.", "Land as soon as practicable.", "If HYD 2 PRESS comes on too: land immediately, the servos stop." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Hydraulic Failure; AZOS design: HLT_HYD_LOW_BAR, HELI_ACT_RATE_ONE_SYS (tandem rams, one half per system); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_10, 1u, k_fault_10, 1u, k_value_10, 2u, NULL, 0u },
    { "HYD 2 PRESS", /* 11, caution */
      "Hydraulic system 2 is below 100 bar: system 1 alone moves the servos, more slowly.",
      { "Fly smoothly: the servos move at 60 % of their rate.", "Land as soon as practicable.", "If HYD 1 PRESS comes on too: land immediately, the servos stop." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Hydraulic Failure; AZOS design: HLT_HYD_LOW_BAR, HELI_ACT_RATE_ONE_SYS (tandem rams, one half per system); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_11, 1u, k_fault_11, 1u, k_value_11, 2u, NULL, 0u },
    { "OEI", /* 12, caution */
      "One engine is inoperative: the other runs at its one-engine limits (30-second rating).",
      { "Ease the lever down: keep torque, TOT and N1 out of the red.", "Hold 60 to 70 kt; do not hover high above the ground.", "Land as soon as practicable." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Multiengine Emergency Operations, Single-Engine Failure; EC135 type-certificate data sheet: one engine inoperative, 30 s: 128 % torque, 105 % N1, 1024 deg C; AZOS design: LLR-FCS-ENG-017 and -022 (OEI state, topping on the OEI limits)",
      k_cause_12, 2u, NULL, 0u, k_value_12, 2u, NULL, 0u },
    { "ENG 1 TOT HIGH", /* 13, caution */
      "Engine 1 turbine temperature is above its limit (897 deg C; 1024 with one engine out).",
      { "Lower the lever until the alert goes out.", "Fly with less power: slower, or climb more gently.", "If it stays on at low power: land as soon as practicable." }, 3u,
      "Arrius 2 type-certificate data sheet: TOT limits (take-off 897, 30 s one engine inoperative 1024 deg C); AZOS design: LLR-FCS-ENG-022 and -028 (topping, exceedance reported after its persistence)",
      NULL, 0u, k_fault_13, 1u, k_value_13, 1u, NULL, 0u },
    { "ENG 2 TOT HIGH", /* 14, caution */
      "Engine 2 turbine temperature is above its limit (897 deg C; 1024 with one engine out).",
      { "Lower the lever until the alert goes out.", "Fly with less power: slower, or climb more gently.", "If it stays on at low power: land as soon as practicable." }, 3u,
      "Arrius 2 type-certificate data sheet: TOT limits (take-off 897, 30 s one engine inoperative 1024 deg C); AZOS design: LLR-FCS-ENG-022 and -028 (topping, exceedance reported after its persistence)",
      NULL, 0u, k_fault_14, 1u, k_value_14, 1u, NULL, 0u },
    { "ENG 1 OVERTORQUE", /* 15, caution */
      "Engine 1 torque is more than 2 % above its limit (78 %; 128 % with one engine out).",
      { "Lower the lever until the alert goes out.", "Stay below the lever's soft stop: it marks the power limit.", "If it comes back at normal power: land as soon as practicable." }, 3u,
      "EC135 type-certificate data sheet: torque limits (take-off 2 x 78 %, 30 s one engine inoperative 128 %); AZOS design: LLR-FCS-ENG-022 and -028; collective soft stop, docs/controller.md",
      NULL, 0u, k_fault_15, 1u, k_value_15, 1u, NULL, 0u },
    { "ENG 2 OVERTORQUE", /* 16, caution */
      "Engine 2 torque is more than 2 % above its limit (78 %; 128 % with one engine out).",
      { "Lower the lever until the alert goes out.", "Stay below the lever's soft stop: it marks the power limit.", "If it comes back at normal power: land as soon as practicable." }, 3u,
      "EC135 type-certificate data sheet: torque limits (take-off 2 x 78 %, 30 s one engine inoperative 128 %); AZOS design: LLR-FCS-ENG-022 and -028; collective soft stop, docs/controller.md",
      NULL, 0u, k_fault_16, 1u, k_value_16, 1u, NULL, 0u },
    { "ACTUATOR", /* 17, caution */
      "A servo does not follow its command (error above 15 % of travel): it is slow or stuck.",
      { "Use small, slow inputs.", "Look for ACT ... FAIL, ACT ... DEGRADED or HYD alerts: they name the cause.", "Land as soon as possible." }, 3u,
      "AZOS design: LLR-FCS-HLT-009 (servo tracking monitor, HLT_ACT_TRACK_ERR); FAA Helicopter Flying Handbook ch. 11: Hydraulic Failure (limited control movement); EHEST leaflet HE 11: land as soon as possible",
      k_cause_17, 2u, k_fault_17, 1u, NULL, 0u, NULL, 0u },
    { "AHRS FAIL", /* 18, caution */
      "The attitude sources (AHRS) are invalid: the computers have no attitude or heading.",
      { "Expect FCS DEGRADED: hold the attitude yourself, by the view outside.", "Do not trust the horizon or the heading of the PFD.", "Land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-CAS-003 (voted AHRS group invalid), LLR-FCS-MOD-006 (law DEGRADED); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_18, 1u, k_fault_18, 2u, NULL, 0u, NULL, 0u },
    { "IMU FAIL", /* 19, caution */
      "The rate sensors (IMU) are invalid: the computers cannot stabilise the aircraft.",
      { "Expect FCS DIRECT: fly with small, smooth inputs.", "Do not use the autopilot.", "Land as soon as possible." }, 3u,
      "AZOS design: LLR-FCS-CAS-003 (voted IMU group invalid), LLR-FCS-MOD-006 (law DIRECT); EHEST leaflet HE 11: land as soon as possible",
      k_cause_19, 2u, k_fault_19, 2u, NULL, 0u, NULL, 0u },
    { "ENG 1 START ABORT", /* 20, caution */
      "The start of engine 1 was stopped: no light-off, too hot, hung, or too long.",
      { "Wait 10 s: the starter turns the engine to clear the fuel.", "Set engine 1 switch to OFF (D-pad down for 1 s on the ground).", "Start again; if it stops again, leave it off." }, 3u,
      "Arrius 2 type-certificate data sheet: TOT at the start at most 819 deg C; AZOS design: LLR-FCS-ENG-030, -031 and -018 (abort reasons, dry motoring, OFF clears it)",
      k_cause_20, 4u, k_fault_20, 1u, k_value_20, 1u, NULL, 0u },
    { "ENG 2 START ABORT", /* 21, caution */
      "The start of engine 2 was stopped: no light-off, too hot, hung, or too long.",
      { "Wait 10 s: the starter turns the engine to clear the fuel.", "Set engine 2 switch to OFF (D-pad down for 1 s on the ground).", "Start again; if it stops again, leave it off." }, 3u,
      "Arrius 2 type-certificate data sheet: TOT at the start at most 819 deg C; AZOS design: LLR-FCS-ENG-030, -031 and -018 (abort reasons, dry motoring, OFF clears it)",
      k_cause_21, 4u, k_fault_21, 1u, k_value_21, 1u, NULL, 0u },
    { "FCC POWER", /* 22, caution */
      "A flight computer's supply is below 22 V, or a computer has shut down for lack of power.",
      { "Carry on: a computer that lost its power restarts and rejoins by itself.", "ELEC tab: see which bus is low or off.", "If it stays on: land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-CAS-802, LLR-FCS-HLT-801 (HLT_BUS_LOW_V), -802; docs/design/electrical-power.md sections 5.1 to 5.3; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_22, 4u, k_fault_22, 3u, NULL, 0u, NULL, 0u },
    { "GNSS FAIL", /* 23, advisory */
      "Satellite position is lost: ground speed and position stop being valid after a short coast.",
      { "Fly by the view outside: the stick then commands attitude, not speed.", "Do not count on HOVER, NAV or the mission: they need position.", "Carry on; they come back with the signal." }, 3u,
      "AZOS design: LLR-FCS-GUI-007 (attitude command without valid velocity), LLR-FCS-MOD-010",
      k_cause_23, 1u, k_fault_23, 3u, NULL, 0u, NULL, 0u },
    { "RADALT FAIL", /* 24, advisory */
      "No radar height: the radars failed. Height above ground: plan, last ground or none.",
      { "Judge the height by the altimeter and the view outside.", "Land by eye; AUTO LAND still works, at its slow descent." }, 2u,
      "AZOS design: LLR-FCS-GUI-013 and -014 (descent without a valid height above ground)",
      k_cause_24, 1u, k_fault_24, 2u, NULL, 0u, NULL, 0u },
    { "AIR DATA FAIL", /* 25, advisory */
      "Air data is invalid or disagrees with GNSS: airspeed or pressure altitude is unreliable.",
      { "Fly by ground speed and attitude; check altitude against radar height.", "Stay well inside the speed limits.", "Carry on; have it checked after landing." }, 3u,
      "AZOS design: fcs_cond.c monitors FLT_AIRSPEED_UNREL, FLT_BARO_ALT_UNREL, FLT_BARO_VS_UNREL (docs/design/noise-models.md)",
      k_cause_25, 4u, k_fault_25, 5u, NULL, 0u, NULL, 0u },
    { "SENSOR DEGRADED", /* 26, advisory */
      "One sensor of a triplex set has failed or disagrees: the other two are in use.",
      { "Carry on: nothing changes in the handling.", "Remember: a second failure of that sensor can degrade the control law.", "Have it checked after landing (BIT tab, fault log)." }, 3u,
      "AZOS design: LLR-FCS-CAS-003, mid-value voting with persistence monitoring (docs/architecture.md \"Sensors and voting\")",
      k_cause_26, 13u, k_fault_26, 3u, NULL, 0u, NULL, 0u },
    { "MAINT MODE", /* 27, advisory */
      "Maintenance mode is on (ground, engines off): the engines cannot be started.",
      { "Set the maintenance switch to OFF before flight (MAINT tab)." }, 1u,
      "AZOS design: docs/architecture.md \"Maintenance mode\"; LLR-FCS-ENG-013 (start inhibit)",
      NULL, 0u, NULL, 0u, NULL, 0u, NULL, 0u },
    { "IBIT IN PROGRESS", /* 28, advisory */
      "The initiated built-in test is running: it moves the servos and opens the engage relays.",
      { "Wait until it ends; keep off the controls.", "Read the result on the BIT tab." }, 2u,
      "AZOS design: docs/ground-station.md \"Built-in tests\" (IBIT: pressure, servo stroke, relay, memory)",
      NULL, 0u, NULL, 0u, NULL, 0u, NULL, 0u },
    { "ENG 1 STARTING", /* 29, advisory */
      "Engine 1 is starting: starter, then ignition and fuel, under the computers' control.",
      { "Wait for IDLE; TOT must stay below 819 deg C.", "Then set the switch to FLY (D-pad up)." }, 2u,
      "AZOS design: LLR-FCS-ENG-014 and -019 (CRANK, LIGHTOFF, ACCEL, IDLE); Arrius 2 type-certificate data sheet: TOT at the start at most 819 deg C",
      NULL, 0u, NULL, 0u, k_value_29, 2u, NULL, 0u },
    { "ENG 2 STARTING", /* 30, advisory */
      "Engine 2 is starting: starter, then ignition and fuel, under the computers' control.",
      { "Wait for IDLE; TOT must stay below 819 deg C.", "Then set the switch to FLY (D-pad up)." }, 2u,
      "AZOS design: LLR-FCS-ENG-014 and -019 (CRANK, LIGHTOFF, ACCEL, IDLE); Arrius 2 type-certificate data sheet: TOT at the start at most 819 deg C",
      NULL, 0u, NULL, 0u, k_value_30, 2u, NULL, 0u },
    { "AP DISCONNECT", /* 31, advisory */
      "Autopilot modes were dropped: a control left its centre or detent, or the law changed.",
      { "Fly by hand.", "To engage again: centre the stick, lever to the detent, then the mode." }, 2u,
      "AZOS design: LLR-FCS-MOD-008, -011 and -012 (pilot overrides, shown for 2 s)",
      NULL, 0u, NULL, 0u, NULL, 0u, NULL, 0u },
    { "FCC FAULT LOGGED", /* 32, advisory */
      "On the ground: the fault log of the flight computers holds faults that are still present.",
      { "Read it: MAINT tab, FAULT LOG.", "Clear it there once it is understood (CLEAR LOG)." }, 2u,
      "AZOS design: LLR-FCS-CAS-003; docs/flying.md \"MAINT tab\" (status, faultlog, clearlog)",
      NULL, 0u, NULL, 0u, NULL, 0u, NULL, 0u },
    { "ENG 1 RELIGHT", /* 33, advisory */
      "Engine 1 went out in flight: the computers are relighting it (up to 10 s).",
      { "Hold the lever where it is; watch the rotor speed.", "Wait: it goes back to FLY, or ENG 1 FAIL stays on." }, 2u,
      "AZOS design: LLR-FCS-ENG-016, -032 and -033 (automatic relight)",
      k_cause_33, 1u, k_fault_33, 1u, k_value_33, 1u, NULL, 0u },
    { "ENG 2 RELIGHT", /* 34, advisory */
      "Engine 2 went out in flight: the computers are relighting it (up to 10 s).",
      { "Hold the lever where it is; watch the rotor speed.", "Wait: it goes back to FLY, or ENG 2 FAIL stays on." }, 2u,
      "AZOS design: LLR-FCS-ENG-016, -032 and -033 (automatic relight)",
      k_cause_34, 1u, k_fault_34, 1u, k_value_34, 1u, NULL, 0u },
    { "ENG 1 OIL PRESS", /* 35, warning */
      "Engine 1 oil pressure is below 1.3 bar: its bearings seize after about a minute at power.",
      { "Check it is engine 1, then set its switch to OFF (cockpit or ENGINES tab).", "Fly on engine 2: ease the lever down, hold 60 to 70 kt.", "Land as soon as practicable." }, 3u,
      "Arrius 2 type-certificate data sheet: oil pressure at least 130 kPa above 60 % N1; FAA Helicopter Flying Handbook ch. 11: Multiengine Emergency Operations (identify the engine before shutting one down); AZOS design: DT_OIL_DRY_RUN_S, DT_OIL_DRY_N1 (seizure 60 s without oil above 50 % N1)",
      k_cause_35, 1u, k_fault_35, 1u, k_value_35, 1u, NULL, 0u },
    { "ENG 2 OIL PRESS", /* 36, warning */
      "Engine 2 oil pressure is below 1.3 bar: its bearings seize after about a minute at power.",
      { "Check it is engine 2, then set its switch to OFF (cockpit or ENGINES tab).", "Fly on engine 1: ease the lever down, hold 60 to 70 kt.", "Land as soon as practicable." }, 3u,
      "Arrius 2 type-certificate data sheet: oil pressure at least 130 kPa above 60 % N1; FAA Helicopter Flying Handbook ch. 11: Multiengine Emergency Operations (identify the engine before shutting one down); AZOS design: DT_OIL_DRY_RUN_S, DT_OIL_DRY_N1 (seizure 60 s without oil above 50 % N1)",
      k_cause_36, 1u, k_fault_36, 1u, k_value_36, 1u, NULL, 0u },
    { "MGB OIL PRESS", /* 37, warning */
      "Main gearbox oil pressure is below 1.5 bar: the gearbox heats up and fails at 160 deg C.",
      { "Lower the lever: less power heats the gearbox less.", "Land as soon as possible: about 10 minutes at cruise power.", "If MGB OIL TEMP comes on too: land immediately." }, 3u,
      "AZOS design: FCS_DRV_MGB_OIL_P_MIN; DT_MGB_T_DRY_RISE, DT_MGB_T_DRY_TAU_S, DT_MGB_T_SEIZE; EHEST leaflet HE 11: land as soon as possible",
      k_cause_37, 2u, k_fault_37, 1u, k_value_37, 2u, NULL, 0u },
    { "MGB OIL TEMP", /* 38, warning */
      "Main gearbox oil is above 110 deg C: at 160 deg C the gearbox fails and the rotor drive is lost.",
      { "Lower the lever to reduce the power.", "Land as soon as possible.", "If the temperature keeps rising: land immediately." }, 3u,
      "AZOS design: FCS_DRV_MGB_OIL_T_MAX, DT_MGB_T_SEIZE; FAA Helicopter Flying Handbook ch. 11: Main Drive Shaft or Clutch Failure (a drive failure means autorotation); EHEST leaflet HE 11: land as soon as possible",
      k_cause_38, 2u, k_fault_38, 1u, k_value_38, 2u, NULL, 0u },
    { "ENG 1 OVERSPEED", /* 39, warning */
      "Engine 1 power turbine (N2) is above 110 %: its drive to the rotor is slipping.",
      { "Expect engine 1 to be shut down at 118 %: be ready to fly on engine 2.", "If N2 stays high: set engine 1 switch to OFF.", "Land as soon as practicable." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Main Drive Shaft or Clutch Failure (an unloaded engine overspeeds: cut its fuel); AZOS design: FCS_DRV_N2_HIGH, FCS_DRV_N2_TRIP; LLR-FCS-ENG-504 and -505 (overspeed protection)",
      k_cause_39, 1u, k_fault_39, 2u, k_value_39, 1u, NULL, 0u },
    { "ENG 2 OVERSPEED", /* 40, warning */
      "Engine 2 power turbine (N2) is above 110 %: its drive to the rotor is slipping.",
      { "Expect engine 2 to be shut down at 118 %: be ready to fly on engine 1.", "If N2 stays high: set engine 2 switch to OFF.", "Land as soon as practicable." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Main Drive Shaft or Clutch Failure (an unloaded engine overspeeds: cut its fuel); AZOS design: FCS_DRV_N2_HIGH, FCS_DRV_N2_TRIP; LLR-FCS-ENG-504 and -505 (overspeed protection)",
      k_cause_40, 1u, k_fault_40, 2u, k_value_40, 1u, NULL, 0u },
    { "ENG 1 OIL TEMP", /* 41, caution */
      "Engine 1 oil is above 115 deg C: its cooler has failed, or a bearing is wearing.",
      { "Lower the lever: less power, less heat.", "Watch for ENG 1 OIL PRESS and ENG 1 CHIP.", "Land as soon as practicable." }, 3u,
      "AZOS design: FCS_DRV_ENG_OIL_T_MAX; DT_OIL_T_COOLER_FAIL, DT_OIL_T_DISTRESS; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_41, 3u, k_fault_41, 1u, k_value_41, 1u, NULL, 0u },
    { "ENG 2 OIL TEMP", /* 42, caution */
      "Engine 2 oil is above 115 deg C: its cooler has failed, or a bearing is wearing.",
      { "Lower the lever: less power, less heat.", "Watch for ENG 2 OIL PRESS and ENG 2 CHIP.", "Land as soon as practicable." }, 3u,
      "AZOS design: FCS_DRV_ENG_OIL_T_MAX; DT_OIL_T_COOLER_FAIL, DT_OIL_T_DISTRESS; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_42, 3u, k_fault_42, 1u, k_value_42, 1u, NULL, 0u },
    { "ENG 1 CHIP", /* 43, caution */
      "Metal in engine 1's oil: a bearing is wearing and fails after about 15 minutes of running.",
      { "Ease the lever down; watch ENG 1 OIL TEMP and ENG 1 OIL PRESS.", "Land as soon as practicable, within 15 minutes.", "Or set engine 1 switch to OFF and fly on engine 2." }, 3u,
      "AZOS design: DT_ENG_CHIP_FAIL_S (bearing failure 900 s after the detector bridges); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_43, 1u, k_fault_43, 1u, NULL, 0u, NULL, 0u },
    { "ENG 2 CHIP", /* 44, caution */
      "Metal in engine 2's oil: a bearing is wearing and fails after about 15 minutes of running.",
      { "Ease the lever down; watch ENG 2 OIL TEMP and ENG 2 OIL PRESS.", "Land as soon as practicable, within 15 minutes.", "Or set engine 2 switch to OFF and fly on engine 1." }, 3u,
      "AZOS design: DT_ENG_CHIP_FAIL_S (bearing failure 900 s after the detector bridges); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_44, 1u, k_fault_44, 1u, NULL, 0u, NULL, 0u },
    { "MGB CHIP", /* 45, caution */
      "Metal in the main gearbox oil: a bearing is wearing; the oil pump fails in about 30 minutes.",
      { "Lower the lever: less power through the gearbox.", "Land as soon as possible.", "Watch for MGB OIL PRESS and MGB OIL TEMP." }, 3u,
      "AZOS design: DT_MGB_CHIP_FAIL_S (oil pump lost 1800 s after the detector bridges, under load); EHEST leaflet HE 11: land as soon as possible",
      k_cause_45, 1u, k_fault_45, 1u, k_value_45, 1u, NULL, 0u },
    { "TGB CHIP", /* 46, caution */
      "Metal in the tail gearbox oil: the tail rotor drive fails in about 20 minutes.",
      { "Land as soon as possible.", "Keep the speed up on the way: the fin holds the nose if the tail rotor stops.", "If yaw control goes: lower the lever and land with forward speed." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Antitorque System Failure (reduce power; speed streamlines the helicopter); AZOS design: DT_TGB_CHIP_FAIL_S (tail rotor drive lost 1200 s after the detector bridges); EHEST leaflet HE 11: land as soon as possible",
      k_cause_46, 1u, k_fault_46, 1u, k_value_46, 1u, NULL, 0u },
    { "TGB OIL TEMP", /* 47, caution */
      "Tail gearbox oil is above 110 deg C: a bearing is failing and the tail rotor drive with it.",
      { "Land as soon as possible.", "Keep the speed up on the way: the fin holds the nose if the tail rotor stops.", "If yaw control goes: lower the lever and land with forward speed." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Antitorque System Failure (reduce power; speed streamlines the helicopter); AZOS design: FCS_DRV_TGB_OIL_T_MAX, DT_TGB_T_DISTRESS; EHEST leaflet HE 11: land as soon as possible",
      k_cause_47, 1u, k_fault_47, 1u, k_value_47, 1u, NULL, 0u },
    { "FUEL LOW", /* 48, caution */
      "Less than 50 kg of fuel is on board, or a supply tank is nearly empty.",
      { "Read the endurance on the CAS line: minutes left at this power.", "Land as soon as possible, well inside that time." }, 2u,
      "AZOS design: FCS_DRV_FUEL_LOW_KG, DT_LOW_LEVEL_KG; docs/architecture.md \"Drive train and fuel\"; EHEST leaflet HE 11: land as soon as possible",
      k_cause_48, 2u, k_fault_48, 2u, k_value_48, 2u, NULL, 0u },
    { "FUEL 1 PRESS", /* 49, caution */
      "Fuel pressure at engine 1 is below 0.5 bar: the engine may flame out within seconds.",
      { "Be ready for ENG 1 FAIL: engine 2 then carries the aircraft.", "If you are above 3000 m: descend, suction feed needs denser air.", "Land as soon as practicable." }, 3u,
      "AZOS design: FCS_DRV_FUEL_P_MIN; DT_STARVE_DELAY_S, DT_SUCTION_PRESS_BAR, DT_SUCTION_DELTA_MIN; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_49, 2u, k_fault_49, 1u, k_value_49, 1u, NULL, 0u },
    { "FUEL 2 PRESS", /* 50, caution */
      "Fuel pressure at engine 2 is below 0.5 bar: the engine may flame out within seconds.",
      { "Be ready for ENG 2 FAIL: engine 1 then carries the aircraft.", "If you are above 3000 m: descend, suction feed needs denser air.", "Land as soon as practicable." }, 3u,
      "AZOS design: FCS_DRV_FUEL_P_MIN; DT_STARVE_DELAY_S, DT_SUCTION_PRESS_BAR, DT_SUCTION_DELTA_MIN; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_50, 2u, k_fault_50, 1u, k_value_50, 1u, NULL, 0u },
    { "FUEL 1 FILTER", /* 51, caution */
      "Engine 1's fuel filter is clogging: it will soon be bypassed and the fuel goes on unfiltered.",
      { "Carry on; watch for FUEL 1 PRESS.", "Land as soon as practicable." }, 2u,
      "AZOS design: DT_FILTER_DP_IMPENDING, DT_FILTER_DP_BYPASS, DT_FILTER_CLOG_S; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_51, 1u, k_fault_51, 1u, NULL, 0u, NULL, 0u },
    { "FUEL 2 FILTER", /* 52, caution */
      "Engine 2's fuel filter is clogging: it will soon be bypassed and the fuel goes on unfiltered.",
      { "Carry on; watch for FUEL 2 PRESS.", "Land as soon as practicable." }, 2u,
      "AZOS design: DT_FILTER_DP_IMPENDING, DT_FILTER_DP_BYPASS, DT_FILTER_CLOG_S; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_52, 1u, k_fault_52, 1u, NULL, 0u, NULL, 0u },
    { "FUEL 1 PUMP", /* 53, caution */
      "The boost pump of supply tank 1 gives no pressure: engine 1 draws its fuel by suction.",
      { "Stay below 3000 m: above it suction feed is not enough.", "Watch FUEL 1 PRESS; be ready for ENG 1 FAIL.", "Land as soon as practicable." }, 3u,
      "AZOS design: DT_SUCTION_PRESS_BAR, DT_SUCTION_DELTA_MIN (suction feed fails below 0.692 of sea-level pressure); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_53, 1u, k_fault_53, 1u, k_value_53, 1u, NULL, 0u },
    { "FUEL 2 PUMP", /* 54, caution */
      "The boost pump of supply tank 2 gives no pressure: engine 2 draws its fuel by suction.",
      { "Stay below 3000 m: above it suction feed is not enough.", "Watch FUEL 2 PRESS; be ready for ENG 2 FAIL.", "Land as soon as practicable." }, 3u,
      "AZOS design: DT_SUCTION_PRESS_BAR, DT_SUCTION_DELTA_MIN (suction feed fails below 0.692 of sea-level pressure); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_54, 1u, k_fault_54, 1u, k_value_54, 1u, NULL, 0u },
    { "XFER PUMP", /* 55, caution */
      "A transfer pump gives no flow: its supply tank (30 kg) is no longer filled from the main tank.",
      { "Watch for FUEL LOW: that engine has about 20 minutes of fuel.", "Land as soon as practicable, before that tank is empty." }, 2u,
      "AZOS design: DT_SUPPLY_CAP_KG, DT_XFER_CAP_KGH, FCS_DRV_XFER_MAIN_MIN; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_55, 2u, k_fault_55, 1u, k_value_55, 2u, NULL, 0u },
    { "FUEL LEAK", /* 56, caution */
      "Fuel on board is falling faster than the engines burn it: a tank or a line is leaking.",
      { "Read the endurance on the CAS line: it now falls fast.", "Land as soon as possible." }, 2u,
      "AZOS design: FCS_DRV_LEAK_KGH, FCS_DRV_LEAK_WINDOW_S (loss above the measured burn); EHEST leaflet HE 11: land as soon as possible",
      k_cause_56, 1u, k_fault_56, 1u, k_value_56, 2u, NULL, 0u },
    { "VIBRATION", /* 57, caution */
      "Rotor or tail shaft vibration is above its limit: a blade is damaged or a bearing is failing.",
      { "Slow down and lower the lever: vibration falls with speed and load.", "Land as soon as possible.", "If yaw control goes: lower the lever and land with forward speed." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Abnormal Vibration; Antitorque System Failure; AZOS design: FCS_DRV_VIB_1R_MAX, FCS_DRV_VIB_NR_MAX, FCS_DRV_VIB_TR_MAX; DT_VIB_TR_FAIL (the shaft breaks); EHEST leaflet HE 11: land as soon as possible",
      k_cause_57, 3u, k_fault_57, 3u, k_value_57, 3u, NULL, 0u },
    { "ACT FWD FAIL", /* 58, warning */
      "The forward swashplate servo is jammed or has no working channel: it does not move.",
      { "Land immediately: pitch and collective control are limited.", "Use small, slow inputs; keep some forward speed.", "Do not use the autopilot." }, 3u,
      "AZOS design: LLR-FCS-ACT-033 (jam, no engaged channel, both bypass valves open); docs/design/actuators-mce.md; EHEST leaflet HE 11: land immediately",
      k_cause_58, 2u, k_fault_58, 2u, NULL, 0u, NULL, 0u },
    { "ACT LEFT FAIL", /* 59, warning */
      "The left swashplate servo is jammed or has no working channel: it does not move.",
      { "Land immediately: roll and collective control are limited.", "Use small, slow inputs; keep some forward speed.", "Do not use the autopilot." }, 3u,
      "AZOS design: LLR-FCS-ACT-033 (jam, no engaged channel, both bypass valves open); docs/design/actuators-mce.md; EHEST leaflet HE 11: land immediately",
      k_cause_59, 2u, k_fault_59, 2u, NULL, 0u, NULL, 0u },
    { "ACT RIGHT FAIL", /* 60, warning */
      "The right swashplate servo is jammed or has no working channel: it does not move.",
      { "Land immediately: roll and collective control are limited.", "Use small, slow inputs; keep some forward speed.", "Do not use the autopilot." }, 3u,
      "AZOS design: LLR-FCS-ACT-033 (jam, no engaged channel, both bypass valves open); docs/design/actuators-mce.md; EHEST leaflet HE 11: land immediately",
      k_cause_60, 2u, k_fault_60, 2u, NULL, 0u, NULL, 0u },
    { "ACT TAIL FAIL", /* 61, warning */
      "The tail rotor actuator is jammed or has no working channel: the pedals do nothing.",
      { "Keep forward speed: the fin holds the nose.", "Move the lever gently: every power change turns the nose.", "Land as soon as possible, shallow, with forward speed." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Antitorque System Failure (control failure: no autorotation needed; landing with speed); AZOS design: LLR-FCS-ACT-033; docs/design/actuators-mce.md; EHEST leaflet HE 11: land as soon as possible",
      k_cause_61, 2u, k_fault_61, 2u, NULL, 0u, NULL, 0u },
    { "ACT FWD DEGRADED", /* 62, caution */
      "The forward swashplate servo has lost part of its redundancy: a channel, a valve or a ram half.",
      { "Carry on: the rest of the servo moves it as before.", "Avoid abrupt inputs.", "Land as soon as practicable: one more failure can stop it." }, 3u,
      "AZOS design: LLR-FCS-ACT-034; docs/design/actuators-mce.md (three channels, tandem ram, jam-tolerant valve); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_62, 4u, k_fault_62, 19u, NULL, 0u, NULL, 0u },
    { "ACT LEFT DEGRADED", /* 63, caution */
      "The left swashplate servo has lost part of its redundancy: a channel, a valve or a ram half.",
      { "Carry on: the rest of the servo moves it as before.", "Avoid abrupt inputs.", "Land as soon as practicable: one more failure can stop it." }, 3u,
      "AZOS design: LLR-FCS-ACT-034; docs/design/actuators-mce.md (three channels, tandem ram, jam-tolerant valve); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_63, 4u, k_fault_63, 19u, NULL, 0u, NULL, 0u },
    { "ACT RIGHT DEGRADED", /* 64, caution */
      "The right swashplate servo has lost part of its redundancy: a channel, a valve or a ram half.",
      { "Carry on: the rest of the servo moves it as before.", "Avoid abrupt inputs.", "Land as soon as practicable: one more failure can stop it." }, 3u,
      "AZOS design: LLR-FCS-ACT-034; docs/design/actuators-mce.md (three channels, tandem ram, jam-tolerant valve); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_64, 4u, k_fault_64, 19u, NULL, 0u, NULL, 0u },
    { "ACT TAIL DEGRADED", /* 65, caution */
      "The tail rotor actuator has lost part of its redundancy: a control channel is out.",
      { "Carry on: the other channels move it as before.", "Avoid abrupt pedal inputs.", "Land as soon as practicable: one more failure can stop it." }, 3u,
      "AZOS design: LLR-FCS-ACT-034; docs/design/actuators-mce.md (electromechanical actuator, three channels); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_65, 1u, k_fault_65, 16u, NULL, 0u, NULL, 0u },
    { "FMS DISAGREE", /* 66, caution */
      "The three flight computers do not agree on the mission: route, waypoint or phase.",
      { "Take over: autopilot off, fly by hand.", "Upload the route again (MISSION tab) before you engage the mission." }, 2u,
      "AZOS design: LLR-FCS-CAS-603; docs/architecture.md \"Avionics buses\" (the lanes share their flight-management state)",
      NULL, 0u, k_fault_66, 1u, NULL, 0u, NULL, 0u },
    { "OBSTACLE", /* 67, caution */
      "The aircraft is within 15 m of a known obstacle (beside it, or less than 10 m above its top).",
      { "Climb or turn away from it now.", "If the mission was flying, it now hovers: fly clear by hand." }, 2u,
      "AZOS design: LLR-FCS-CAS-604, PLN_PROX_D, PLN_PROX_V; docs/flying.md \"How the helicopter avoids obstacles\"",
      NULL, 0u, k_fault_67, 1u, k_value_67, 1u, NULL, 0u },
    { "FMS NO PATH", /* 68, caution */
      "The flight computers found no safe path round the obstacles for this route.",
      { "Fly by hand: the mission cannot be engaged, or has stopped in a hover.", "Move the route or the obstacles (MISSION tab) and upload again." }, 2u,
      "AZOS design: LLR-FCS-CAS-604; docs/flying.md \"How the helicopter avoids obstacles\" (No path); HLR-FCS-149, HLR-FCS-344 (a go-around whose climb-out, or the rest of its racetrack, is blocked: a hover climbing to the go-around altitude)",
      NULL, 0u, k_fault_68, 4u, NULL, 0u, NULL, 0u },
    { "FCS GND SPEED", /* 69, advisory */
      "No usable airspeed: the forward-flight law is now chosen from ground speed less the last known wind.",
      { "Carry on: the handling does not change at the moment of the loss.", "Expect the hover law to give way to forward flight at another speed than usual.", "Look for AIR DATA FAIL; have the air data checked after landing." }, 3u,
      "AZOS design: LLR-FCS-CAS-241, FLT_LAW_GND_SPEED; docs/design/control-law-design.md section 4.3",
      k_cause_69, 2u, k_fault_69, 1u, k_value_69, 2u, NULL, 0u },
    { "GEN 1 DISCON", /* 70, caution */
      "Generator 1 is off line: generator 2 alone is enough for every bus.",
      { "Carry on while generator 2 runs: it feeds everything.", "ELEC tab: GEN 1 switch OFF then ON, once, to reset it.", "If it stays off: land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 and -009; docs/design/electrical-power.md section 2 (single failures: the other generator carries both buses and the shed buses); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_70, 2u, k_fault_70, 1u, k_value_70, 2u, NULL, 0u },
    { "GEN 2 DISCON", /* 71, caution */
      "Generator 2 is off line: generator 1 alone is enough for every bus.",
      { "Carry on while generator 1 runs: it feeds everything.", "ELEC tab: GEN 2 switch OFF then ON, once, to reset it.", "If it stays off: land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 and -009; docs/design/electrical-power.md section 2 (single failures: the other generator carries both buses and the shed buses); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_71, 2u, k_fault_71, 1u, k_value_71, 2u, NULL, 0u },
    { "DC BUS 1 OFF", /* 72, caution */
      "DC BUS 1 is below 16 V: flight computer A and the engine display have no power.",
      { "Carry on: computers B and C fly the aircraft; the ENG display is dark.", "At most one reset of GEN 1 and BUS TIE 1 (ELEC tab): a short trips them again.", "Land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 (ELC_BUS_OFF_V); docs/design/electrical-power.md section 2 (feed table: one bus, one lane) and section 4 (DC BUS 1 short); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_72, 3u, k_fault_72, 1u, k_value_72, 1u, NULL, 0u },
    { "DC BUS 2 OFF", /* 73, caution */
      "DC BUS 2 is below 16 V: flight computer B and the navigation display have no power.",
      { "Carry on: computers A and C fly the aircraft; the ND is dark.", "At most one reset of GEN 2 and BUS TIE 2 (ELEC tab): a short trips them again.", "Land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 (ELC_BUS_OFF_V); docs/design/electrical-power.md section 2 (feed table: one bus, one lane) and section 4 (DC BUS 2 short); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_73, 3u, k_fault_73, 1u, k_value_73, 1u, NULL, 0u },
    { "ESS BUS OFF", /* 74, caution */
      "The essential bus is below 16 V: flight computer C, the PFD and the CAS display have no power.",
      { "Carry on: computers A and B fly the aircraft.", "The PFD and the CAS display are dark: fly by the view outside.", "Land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 (ELC_BUS_OFF_V); docs/design/electrical-power.md section 2 (feed table: one bus, one lane) and section 4 (ESS BUS short); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_74, 2u, k_fault_74, 1u, k_value_74, 1u, NULL, 0u },
    { "BATT ONLY", /* 75, warning */
      "Both generators are off line: the battery alone feeds the aircraft and runs down.",
      { "Land as soon as possible: with an empty battery the flight computers stop.", "If the engines run: GEN 1 and GEN 2 switches OFF then ON, once (ELEC tab).", "Leave SHED BUS in NORM: the shed loads would shorten the endurance." }, 3u,
      "AZOS design: LLR-FCS-ELC-005 and -001 (endurance); docs/design/electrical-power.md section 4 (battery only, to the end: every lane stops when the buses collapse) and section 1 (the battery supplies the aircraft with both generators off line; shed buses); EHEST leaflet HE 11: land as soon as possible",
      k_cause_75, 3u, k_fault_75, 1u, k_value_75, 2u, k_follows_75, 1u },
    { "BATT LOW", /* 76, warning */
      "On the battery alone with less than 5 minutes left: the flight computers stop when it is empty.",
      { "Land immediately.", "Be on the ground before the endurance is zero: then nothing flies the aircraft." }, 2u,
      "AZOS design: LLR-FCS-ELC-005 (ELC_ENDURANCE_LOW_MIN); docs/design/electrical-power.md section 4 (battery only, to the end); EHEST leaflet HE 11: land immediately",
      k_cause_76, 2u, k_fault_76, 1u, k_value_76, 2u, k_follows_76, 1u },
    { "BATT DISCON", /* 77, caution */
      "The battery is off line: nothing is in reserve if both generators fail.",
      { "Carry on: the generators feed every bus.", "ELEC tab: check that BAT MSTR is ON.", "Land as soon as practicable: without generators the computers would stop." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 and -009; docs/design/electrical-power.md section 2 (the battery is the reserve for a double generator failure); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_77, 2u, k_fault_77, 1u, k_value_77, 1u, NULL, 0u },
    { "BATT DISCH", /* 78, caution */
      "The battery is discharging although a generator is on line: a bus is fed by the battery alone.",
      { "ELEC tab: set BUS TIE 1 and BUS TIE 2 to NORM so the generator reaches every bus.", "If it stays on: the battery runs down; watch its charge.", "Land as soon as practicable." }, 3u,
      "AZOS design: LLR-FCS-ELC-004 (ELC_BAT_DISCH_A, 10 s) and -009; docs/design/electrical-power.md section 1 (the ties parallel the generators through the battery bus); EHEST leaflet HE 11: land as soon as practicable",
      k_cause_78, 1u, k_fault_78, 1u, k_value_78, 2u, NULL, 0u },
    { "BUS TIE OPEN", /* 79, advisory */
      "A bus tie is open: that DC bus has only its own generator, and no battery behind it.",
      { "Carry on: nothing is lost while both generators run.", "ELEC tab: set BUS TIE 1 and BUS TIE 2 to NORM, unless a bus is shorted." }, 2u,
      "AZOS design: LLR-FCS-ELC-004 and -009; docs/design/electrical-power.md section 2 (bus tie stuck open: nothing until its generator fails) and section 3 (protection)",
      k_cause_79, 2u, k_fault_79, 1u, NULL, 0u, NULL, 0u },
    { "BELOW MSA", /* 80, caution */
      "In a mission the aircraft is more than 30 m below the minimum safe altitude that applies here.",
      { "Climb now: to the mission's target altitude or above.", "If the mission is flying, it climbs back by itself: check that it does.", "Do not descend again until the terrain is behind you." }, 3u,
      "AZOS design: LLR-FCS-FMS-265 (FMS_MSA_TOL, FMS_MSA_MS); docs/design/mission-planning.md (the monitor; the minimum safe altitude of a leg from the terrain, the climb-out line and the approach path)",
      NULL, 0u, k_fault_80, 1u, k_value_80, 2u, NULL, 0u },
    { "TAIL ROTOR", /* 81, warning */
      "The tail rotor drive has failed, or its speed reads low: expect the nose to swing right.",
      { "Above 70 kt: let the computers fly 100 to 125 kt on the fin; do not slow down.", "Slow or in the hover: centre the stick; engines go to idle and the computers land.", "To land from cruise: over a clear place, into the wind, select AUTO LAND." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Antitorque System Failure; AZOS design: HLR-FCS-230 to -239, on the fin at 52 to 65 m/s from 36 m/s up (TRF_V_LO, TRF_V_HI, TRF_V_IDLE), else engines to idle and the autorotative landing; DIRECT law: warning only; EHEST leaflet HE 11: land as soon as possible",
      k_cause_81, 1u, k_fault_81, 2u, k_value_81, 1u, NULL, 0u },
    { "HOVER UNAVAIL", /* 82, advisory */
      "Without the tail rotor the aircraft cannot hover: HOVER, AUTO T/O and a hover landing are refused.",
      { "Keep above 70 kt: ALT, HDG, SPD and NAV still work, HDG holds the track.", "Land with AUTO LAND: an autorotative landing with the engines at idle." }, 2u,
      "FAA Helicopter Flying Handbook ch. 11: Antitorque System Failure; AZOS design: HLR-FCS-235, HOVER, AUTO T/O and AUTO LAND as a hover landing disengaged and refused",
      NULL, 0u, k_fault_82, 1u, NULL, 0u, k_follows_82, 1u },
    { "AUTOROT LAND", /* 83, caution */
      "The computers have put the engines to idle and are landing the aircraft in autorotation.",
      { "Centre the stick, lever in the detent: the computers glide, flare and land.", "Steer only to miss an obstacle. FCS DEGRADED: flare by hand near the ground.", "On the ground: both engine switches OFF." }, 3u,
      "FAA Helicopter Flying Handbook ch. 11: Antitorque System Failure; Autorotation; AZOS design: HLR-FCS-238 and -239, glide at 30 m/s (GUI_AR_V_GLIDE), flare with the stick centred, level at 4.5 m, engines at flight idle (65 % N1); NORMAL law only, in DEGRADED law the old law (LLR-FCS-GUI-019): rotor speed and cushion, the pilot flares; EHEST leaflet HE 11: land immediately",
      k_cause_83, 1u, k_fault_83, 1u, k_value_83, 1u, k_follows_83, 1u },
    { "BACKUP FCS", /* 84, warning */
      "The backup control unit flies the aircraft: rate damping only, no attitude, height or speed hold.",
      { "Fly by hand with small, smooth inputs, by the view outside: no autopilot.", "Watch rotor speed and torque yourself: nothing protects the limits.", "Land as soon as possible; on the ground: BACKUP FCS switch off, BACKUP RESET." }, 3u,
      "AZOS design: HLR-BCU-004, -005 and -009 (one law, rates only, latched until reset on the ground), HLR-FCS-279; docs/design/backup-fcs.md section 8 (how it flies); EHEST leaflet HE 11: land as soon as possible",
      k_cause_84, 3u, k_fault_84, 1u, k_value_84, 1u, NULL, 0u },
    { "BACKUP FCS FAIL", /* 85, caution */
      "The backup control unit is not available: off, halted, not heard, a sensor failed, or it claims the servos.",
      { "Carry on: the flight computers fly the aircraft.", "Land as soon as practicable: there is no backup if the computers fail." }, 2u,
      "AZOS design: HLR-FCS-280, FLT_BACKUP_UNAVAIL after HLT_PERSIST_BACKUP (1 s); docs/design/backup-fcs.md; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_85, 1u, k_fault_85, 1u, NULL, 0u, NULL, 0u },
    { "DEST FUEL LOW", /* 86, caution */
      "In a mission the fuel left at the destination would be less than the 30 minute reserve.",
      { "The mission flies on: compare FUEL AT DEST with its reserve on the Mission card.", "Choose a nearer landing place that leaves the reserve in the tanks.", "Take over (any stick, pedal or lever input) and fly there." }, 3u,
      "AZOS design: LLR-FCS-FMS-270, LLR-FCS-FMS-271 (FMS_FUEL_RESERVE_S, FMS_FUEL_MS, FMS_FUEL_HYST); docs/design/mission-planning.md section 8 (the prediction, and the reserve of 14 CFR 91.167); EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_86, 1u, k_value_86, 2u, NULL, 0u },
    { "OBSTACLE AHEAD", /* 87, caution */
      "The cameras have found an obstacle on the track within 15 s, or the FMS is going round one they found.",
      { "In a mission: check that the FMS turns away, or stops in a hover.", "Flying by hand: turn or climb away from it now.", "Look for it on the MAP and in the CAMERA window." }, 3u,
      "AZOS design: HLR-FCS-305, HLR-FCS-306, HLR-FCS-307, FVS_AHEAD_S; docs/design/sensed-obstacles.md",
      NULL, 0u, k_fault_87, 2u, NULL, 0u, NULL, 0u },
    { "VISION FAIL", /* 88, caution */
      "No usable obstacle report for 1 s: cameras and lidar cannot see, or the vision computer or its links failed.",
      { "Carry on: uploaded obstacles and those already found stay in the map.", "Keep clear of anything not on the map by eye; in a mission, watch the path ahead.", "Land as soon as practicable if you must fly low among unknown obstacles." }, 3u,
      "AZOS design: HLR-FCS-308, FVS_FAIL_MS; docs/design/sensed-obstacles.md; EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_88, 1u, NULL, 0u, NULL, 0u },
    { "MON TRIP", /* 89, caution */
      "A lane monitor found its lane's servo command out of the band a correct one stays in: lane cut off.",
      { "Carry on: the other lanes fly; with every lane cut off the backup unit flies.", "Fly gently and land as soon as practicable.", "On the ground: maintenance checks the lane, then MON RESET." }, 3u,
      "AZOS design: HLR-MON-008 and HLR-MON-010 (trip after 200 ms out of the band, latched until reset on the ground), HLR-FCS-330; docs/design/lane-monitor.md; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_89, 1u, k_fault_89, 1u, NULL, 0u, NULL, 0u },
    { "MON FAIL", /* 90, caution */
      "A lane monitor cannot check its lane: its sensors, servo link, clock or relay failed. The lane flies on.",
      { "Carry on: the flight computers fly the aircraft.", "Land as soon as practicable: a wrong command common to the lanes is not caught." }, 2u,
      "AZOS design: HLR-MON-014 (fail passive), HLR-FCS-331, HLT_PERSIST_MON (1 s); docs/design/lane-monitor.md; EHEST leaflet HE 11: land as soon as practicable",
      k_cause_90, 1u, k_fault_90, 1u, NULL, 0u, NULL, 0u },
    { "FMS GA STRAIGHT", /* 91, caution */
      "No go-around turn back to the approach is clear: the mission climbs straight ahead and hovers.",
      { "Let it climb: it stops above what blocks the turns.", "Then fly by hand: choose a way back clear of the obstacles on the map.", "Go-around terrain not checked (status): keep above the highest ground in sight." }, 3u,
      "AZOS design: HLR-FCS-342 (straight ahead to the highest obstacle in the way, at most PLN_ALT_MAX above the origin), HLR-FCS-341, HLR-FCS-343; docs/design/obstacle-avoidance.md section 7",
      NULL, 0u, k_fault_91, 1u, NULL, 0u, NULL, 0u },
    { "HEIGHT INVALID", /* 92, caution */
      "No radar has a track and nothing shows you above 600 m: height above ground unknown.",
      { "Fly by the altimeter, the safe altitude and the view outside; climb if in doubt.", "No AUTO LAND: land by hand, or descend until the radar height comes back.", "A mission holds its hover at the landing point: take over to land." }, 3u,
      "AZOS design: HLR-FCS-351 (FNP_RA_OOR_MIN 600 m, FNP_HGT_PERSIST 2 s, FNP_HGT_HYST 20 m), HLR-FCS-353 (AUTO LAND not available); docs/design/control-law-design.md section 5.6; EHEST leaflet HE 11: continue flight",
      k_cause_92, 1u, k_fault_92, 2u, k_value_92, 1u, NULL, 0u },
    { "LIDAR FAIL", /* 93, caution */
      "The obstacle lidar has given no usable report for 1 s: failed, switched off, or limited by weather.",
      { "In daylight carry on: the cameras still look, but wires are seen later.", "At night, or with VISION FAIL also on: keep clear of anything not on the map by eye.", "Climb above known obstacles; land as soon as practicable if you must fly low." }, 3u,
      "AZOS design: HLR-FCS-361, FVS_FAIL_MS; docs/design/night-sensing.md; EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_93, 1u, NULL, 0u, NULL, 0u },
    { "ENG 1 FUEL REV", /* 94, caution */
      "Engine 1's control unit no longer drives its fuel: the fuel unit governs by itself (mechanical backup).",
      { "Carry on: the engine runs and holds the rotor, with some droop.", "Move the collective slowly: engine 1 has no limits. Do not shut it down in flight.", "Land as soon as practicable. ENG 1 at IDLE keeps its fuel; OFF stops it." }, 3u,
      "AZOS design: HLR-ECU-016, HLR-FCS-402, FCP_ECU_REV_PERSIST; docs/design/engine-control-units.md section 8; EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_94, 1u, NULL, 0u, NULL, 0u },
    { "ENG 2 FUEL REV", /* 95, caution */
      "Engine 2's control unit no longer drives its fuel: the fuel unit governs by itself (mechanical backup).",
      { "Carry on: the engine runs and holds the rotor, with some droop.", "Move the collective slowly: engine 2 has no limits. Do not shut it down in flight.", "Land as soon as practicable. ENG 2 at IDLE keeps its fuel; OFF stops it." }, 3u,
      "AZOS design: HLR-ECU-016, HLR-FCS-402, FCP_ECU_REV_PERSIST; docs/design/engine-control-units.md section 8; EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_95, 1u, NULL, 0u, NULL, 0u },
    { "ENG 1 REV FAIL", /* 96, caution */
      "The start test of engine 1's mechanical fuel backup failed: it may not hold the engine if needed.",
      { "Do not take off.", "Shut engine 1 down and call maintenance: transfer valve, its switch or lamp line." }, 2u,
      "AZOS design: HLR-ECU-017, HLR-FCS-403; docs/design/engine-control-units.md section 8",
      NULL, 0u, k_fault_96, 1u, NULL, 0u, NULL, 0u },
    { "ENG 2 REV FAIL", /* 97, caution */
      "The start test of engine 2's mechanical fuel backup failed: it may not hold the engine if needed.",
      { "Do not take off.", "Shut engine 2 down and call maintenance: transfer valve, its switch or lamp line." }, 2u,
      "AZOS design: HLR-ECU-017, HLR-FCS-403; docs/design/engine-control-units.md section 8",
      NULL, 0u, k_fault_97, 1u, NULL, 0u, NULL, 0u },
    { "ENG 1 ECU", /* 98, caution */
      "Engine 1's control unit lost a channel, or hears no flight computer and governs alone. The engine runs.",
      { "Carry on: the other channel controls engine 1.", "On the ground: do not take off. In flight: land as soon as practicable.", "The next failure leaves engine 1 on its mechanical backup." }, 3u,
      "AZOS design: HLR-ECU-006, HLR-ECU-013, HLR-ECU-018, HLR-FCS-404, FCP_ECU_CH_PERSIST; docs/design/engine-control-units.md sections 4, 6 and 8.1; EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_98, 2u, NULL, 0u, NULL, 0u },
    { "ENG 2 ECU", /* 99, caution */
      "Engine 2's control unit lost a channel, or hears no flight computer and governs alone. The engine runs.",
      { "Carry on: the other channel controls engine 2.", "On the ground: do not take off. In flight: land as soon as practicable.", "The next failure leaves engine 2 on its mechanical backup." }, 3u,
      "AZOS design: HLR-ECU-006, HLR-ECU-013, HLR-ECU-018, HLR-FCS-404, FCP_ECU_CH_PERSIST; docs/design/engine-control-units.md sections 4, 6 and 8.1; EHEST leaflet HE 11: land as soon as practicable",
      NULL, 0u, k_fault_99, 2u, NULL, 0u, NULL, 0u },
    { "ENG 1 REV UNTESTED", /* 100, advisory */
      "FLY was selected before engine 1's mechanical fuel backup was tested (13 s at IDLE on the ground).",
      { "Return ENG 1 to IDLE for 15 s to test, or accept.", "The test runs by itself with the collective down.", "The ENG 1 FUEL REV lamp lights for 3 s during the test." }, 3u,
      "AZOS design: HLR-ECU-017, HLR-ECU-021, HLR-FCS-405, ECU_REV_WAIT_FRAMES, ECU_REV_OPEN_FRAMES; docs/design/engine-control-units.md section 8",
      NULL, 0u, k_fault_100, 1u, NULL, 0u, NULL, 0u },
    { "ENG 2 REV UNTESTED", /* 101, advisory */
      "FLY was selected before engine 2's mechanical fuel backup was tested (13 s at IDLE on the ground).",
      { "Return ENG 2 to IDLE for 15 s to test, or accept.", "The test runs by itself with the collective down.", "The ENG 2 FUEL REV lamp lights for 3 s during the test." }, 3u,
      "AZOS design: HLR-ECU-017, HLR-ECU-021, HLR-FCS-405, ECU_REV_WAIT_FRAMES, ECU_REV_OPEN_FRAMES; docs/design/engine-control-units.md section 8",
      NULL, 0u, k_fault_101, 1u, NULL, 0u, NULL, 0u },
    { "ROTOR BRAKE", /* 102, caution */
      "The rotor brake is on with an engine switched on or running, the rotor above 50 % NR, or in flight.",
      { "Release the rotor brake.", "An engine start waits until the brake is released.", "Brake used above 50 % NR or against an engine: tell maintenance." }, 3u,
      "AAIB bulletins on rotor brakes: brake only below 50 % NR with the engines shut down; above it a maintenance assessment; Airbus Helicopters SIN 2868-S-00: EC135, apply only with both engines shut down; AZOS design: HLR-FCS-408, HLR-FCS-409, HLT_RBRK_NR_MAX; the brake overheats and fades (DT_RBRK_T_DAMAGE)",
      NULL, 0u, k_fault_102, 3u, k_value_102, 1u, NULL, 0u },
};
