/**
 * @file fcs_drivetrain.c
 * @brief Drive-train, engine-oil and fuel monitoring. Partition P1 reads the monitoring
 *        sensors of its own lane through the HAL, confirms each detection with its persistence
 *        time, protects the power turbines against overspeed and computes the fuel state;
 *        partition P2 turns every detection into its own fault code and into the crew alerts.
 *        Limits and times are in fcs_drivetrain_params.h.
 */
#include <string.h>

#include "fcs_drivetrain.h"
#include "fcs_drivetrain_params.h"
#include "fcs_fault_log.h"
#include "fcs_internal.h"
#include "fcs_util.h"

#define AZOS_FILE_ID AZOS_FILE_FCS_DRIVETRAIN

/** Persistence of the per-engine detections, half-rate frames (index DTE_*). */
static const azos_u16 k_eng_persist[DTE_COUNT] = {
    FCS_HALF_FRAMES(FCS_DRV_ENG_OIL_P_MS),   /* DTE_OIL_PRESS */
    FCS_HALF_FRAMES(FCS_DRV_TEMP_MS),        /* DTE_OIL_TEMP */
    FCS_HALF_FRAMES(FCS_DRV_CHIP_MS),        /* DTE_CHIP */
    FCS_HALF_FRAMES(FCS_DRV_N2_HIGH_MS),     /* DTE_N2_HIGH */
    FCS_HALF_FRAMES(FCS_DRV_LATCHED_MS),     /* DTE_OSP_TRIP */
    FCS_HALF_FRAMES(FCS_DRV_FREEWHEEL_MS),   /* DTE_FREEWHEEL */
    FCS_HALF_FRAMES(FCS_DRV_FUEL_P_MS),      /* DTE_FUEL_PRESS */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTE_FUEL_FILTER */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTE_FUEL_PUMP */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTE_XFER_PUMP */
    FCS_HALF_FRAMES(FCS_DRV_LOW_LEVEL_MS),   /* DTE_LOW_LEVEL */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTE_SENS_INVALID */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS)     /* DTE_SENS_RANGE */
};

/** Persistence of the aircraft detections, half-rate frames (index DTS_*). */
static const azos_u16 k_sys_persist[DTS_COUNT] = {
    FCS_HALF_FRAMES(FCS_DRV_TEMP_MS),        /* DTS_MGB_OIL_PRESS */
    FCS_HALF_FRAMES(FCS_DRV_TEMP_MS),        /* DTS_MGB_OIL_TEMP */
    FCS_HALF_FRAMES(FCS_DRV_CHIP_MS),        /* DTS_MGB_CHIP */
    FCS_HALF_FRAMES(FCS_DRV_CHIP_MS),        /* DTS_TGB_CHIP */
    FCS_HALF_FRAMES(FCS_DRV_TEMP_MS),        /* DTS_TGB_OIL_TEMP */
    FCS_HALF_FRAMES(FCS_DRV_VIB_MS),         /* DTS_VIB_1R */
    FCS_HALF_FRAMES(FCS_DRV_VIB_MS),         /* DTS_VIB_NR */
    FCS_HALF_FRAMES(FCS_DRV_VIB_MS),         /* DTS_VIB_TR */
    FCS_HALF_FRAMES(FCS_DRV_FUEL_LOW_MS),    /* DTS_FUEL_LOW */
    FCS_HALF_FRAMES(FCS_DRV_LATCHED_MS),     /* DTS_FUEL_LEAK */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTS_DT_SENS_INVALID */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTS_DT_SENS_RANGE */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTS_FUEL_SENS_INVALID */
    FCS_HALF_FRAMES(FCS_DRV_DISCRETE_MS),    /* DTS_FUEL_SENS_RANGE */
    FCS_HALF_FRAMES(FCS_DRV_TR_SPD_MS)       /* DTS_TR_SPEED */
};

/**
 * @brief Bit of a detection.
 *
 * @llr LLR-FCS-DRV-001 bit shall return the 16-bit mask with only bit k set.
 * @trace HLR-FCS-166
 */
static azos_u16 bit(azos_u8 k)
{
    return (azos_u16)(1u << k);
}

/**
 * @brief Whether a reading lies in its range.
 *
 * @llr LLR-FCS-DRV-002 in_range shall be true when the value is at or above lo and at or below
 *      hi, and false otherwise, a value that is not a number included.
 * @trace HLR-FCS-150
 */
static azos_bool in_range(azos_f32 v, azos_f32 lo, azos_f32 hi)
{
    return (v >= lo) && (v <= hi);
}

/**
 * @brief Persistence filter of one detection.
 *
 * @llr LLR-FCS-DRV-003 persist shall count consecutive calls with the condition true
 *      (saturating at AZOS_U16_MAX), reset the count when it is false, and return true when the
 *      condition is true and the count has reached the limit.
 * @trace HLR-FCS-166
 */
static azos_bool persist(azos_u16 *cnt, azos_bool cond, azos_u16 limit)
{
    if (cond) {
        if (*cnt < AZOS_U16_MAX) {
            (*cnt)++;
        }
    } else {
        *cnt = 0u;
    }
    return cond && (*cnt >= limit);
}

/**
 * @brief Read the engine monitoring sensors (every minor frame).
 *
 * @llr LLR-FCS-DRV-004 fcs_dt_read_engines shall read each engine's monitoring sensors through
 *      the HAL, record whether the read is valid (an absent HAL service is invalid) and keep
 *      the last valid reading.
 * @trace HLR-FCS-150
 */
void fcs_dt_read_engines(fcs_dt_t *d, const hal_t *hal)
{
    azos_u8 i;
    for (i = 0u; i < HAL_ENGINES; i++) {
        hal_engine_mon_t m;
        azos_bool ok = (hal->ops->engine_mon_read != NULL) &&
                  (hal->ops->engine_mon_read(hal->ctx, i, &m) == HAL_OK);
        d->mon_ok[i] = ok;
        if (ok) {
            d->mon[i] = m;
        }
    }
}

/**
 * @brief Whether an engine's N2 reading is valid and in range.
 *
 * @llr LLR-FCS-DRV-005 n2_usable shall be true when the engine's monitoring read is valid and
 *      its N2 lies within FCS_DRV_N2_MIN..FCS_DRV_N2_MAX.
 * @trace HLR-FCS-150, HLR-FCS-155
 */
static azos_bool n2_usable(const fcs_dt_t *d, azos_u8 eng)
{
    return d->mon_ok[eng] && in_range(d->mon[eng].n2, FCS_DRV_N2_MIN, FCS_DRV_N2_MAX);
}

/**
 * @brief N2 overspeed protection of one engine (every minor frame).
 *
 * @llr LLR-FCS-ENG-501 fcs_dt_overspeed shall clear the engine's trip latch when clear is set.
 * @llr LLR-FCS-ENG-502 With the protection armed and a usable N2 above FCS_DRV_N2_TRIP for
 *      FCS_DRV_N2_TRIP_MS, it shall latch the trip and return true once, on the frame the trip
 *      is latched; it shall return false otherwise.
 * @trace HLR-FCS-155
 */
azos_bool fcs_dt_overspeed(fcs_dt_t *d, azos_u8 eng, azos_bool armed, azos_bool clear)
{
    azos_bool trip = false;
    if (eng < HAL_ENGINES) {
        azos_bool over = armed && n2_usable(d, eng) && (d->mon[eng].n2 > FCS_DRV_N2_TRIP);
        if (clear) {
            d->osp_trip[eng] = false;
        }
        if (persist(&d->osp_cnt[eng], over, (azos_u16)FCS_FRAMES(FCS_DRV_N2_TRIP_MS)) && !d->osp_trip[eng]) {
            d->osp_trip[eng] = true;
            trip = true;
        }
    }
    return trip;
}

/**
 * @brief Fuel limit of the N2 topping loop.
 *
 * @llr LLR-FCS-ENG-503 fcs_dt_n2_topping shall return, for a usable N2 above FCS_DRV_N2_TOP, the
 *      present fuel demand plus FCS_DRV_K_N2_TOP times (FCS_DRV_N2_TOP - N2), and FCS_DRV_WF_MAX
 *      (no limit) otherwise.
 * @trace HLR-FCS-156
 */
azos_f32 fcs_dt_n2_topping(const fcs_dt_t *d, azos_u8 eng, azos_f32 wf_now)
{
    azos_f32 lim = FCS_DRV_WF_MAX;
    if ((eng < HAL_ENGINES) && n2_usable(d, eng) && (d->mon[eng].n2 > FCS_DRV_N2_TOP)) {
        lim = wf_now + (FCS_DRV_K_N2_TOP * (FCS_DRV_N2_TOP - d->mon[eng].n2));
    }
    return lim;
}

/**
 * @brief Read the transmission and fuel sensors (alternate minor frames).
 *
 * @llr LLR-FCS-DRV-006 fcs_dt_read_aircraft shall read the transmission and the fuel system
 *      sensors through the HAL, record whether each read is valid (an absent HAL service is
 *      invalid) and keep the last valid readings.
 * @trace HLR-FCS-150
 */
void fcs_dt_read_aircraft(fcs_dt_t *d, const hal_t *hal)
{
    hal_drivetrain_t t;
    hal_fuel_t f;
    d->dt_ok = (hal->ops->drivetrain_read != NULL) && (hal->ops->drivetrain_read(hal->ctx, &t) == HAL_OK);
    if (d->dt_ok) {
        d->dt = t;
    }
    d->fuel_ok = (hal->ops->fuel_read != NULL) && (hal->ops->fuel_read(hal->ctx, &f) == HAL_OK);
    if (d->fuel_ok) {
        d->fuel = f;
    }
}

/**
 * @brief Whether every fuel quantity reading is in range.
 *
 * @llr LLR-FCS-FUEL-001 qty_in_range shall be true when every tank quantity lies within
 *      FCS_DRV_QTY_MIN_KG..FCS_DRV_QTY_MAX_KG.
 * @trace HLR-FCS-150, HLR-FCS-163
 */
static azos_bool qty_in_range(const hal_fuel_t *f)
{
    azos_bool ok = true;
    azos_u8 k;
    for (k = 0u; k < HAL_FUEL_TANKS; k++) {
        ok = ok && in_range(f->qty[k], FCS_DRV_QTY_MIN_KG, FCS_DRV_QTY_MAX_KG);
    }
    return ok;
}

/**
 * @brief Whether every transmission reading is in range.
 *
 * @llr LLR-FCS-DRV-007 dt_in_range shall be true when the gearbox oil pressure lies within
 *      FCS_DRV_PRESS_MIN..MAX, both gearbox oil temperatures within FCS_DRV_TEMP_MIN..MAX, the
 *      gearbox torque within FCS_DRV_TQ_MIN..MAX and the three vibration levels within
 *      FCS_DRV_VIB_MIN..MAX.
 * @trace HLR-FCS-150
 */
static azos_bool dt_in_range(const hal_drivetrain_t *t)
{
    return in_range(t->mgb_oil_press, FCS_DRV_PRESS_MIN, FCS_DRV_PRESS_MAX) &&
           in_range(t->mgb_oil_temp, FCS_DRV_TEMP_MIN, FCS_DRV_TEMP_MAX) &&
           in_range(t->tgb_oil_temp, FCS_DRV_TEMP_MIN, FCS_DRV_TEMP_MAX) &&
           in_range(t->mgb_torque, FCS_DRV_TQ_MIN, FCS_DRV_TQ_MAX) &&
           in_range(t->vib_1r, FCS_DRV_VIB_MIN, FCS_DRV_VIB_MAX) &&
           in_range(t->vib_nr, FCS_DRV_VIB_MIN, FCS_DRV_VIB_MAX) &&
           in_range(t->vib_tr_shaft, FCS_DRV_VIB_MIN, FCS_DRV_VIB_MAX) &&
           in_range(t->tr_speed, FCS_DRV_TR_SPD_MIN, FCS_DRV_TR_SPD_MAX);
}

/**
 * @brief Whether an engine's fuel flow reading is valid and in range.
 *
 * @llr LLR-FCS-FUEL-002 ff_usable shall be true when the engine's monitoring read is valid and
 *      its fuel flow lies within FCS_DRV_FF_MIN..FCS_DRV_FF_MAX.
 * @trace HLR-FCS-163
 */
static azos_bool ff_usable(const fcs_dt_t *d, azos_u8 eng)
{
    return d->mon_ok[eng] && in_range(d->mon[eng].fuel_flow, FCS_DRV_FF_MIN, FCS_DRV_FF_MAX);
}

/**
 * @brief Fuel quantity, burn, endurance and leak windows (alternate minor frames).
 *
 * @llr LLR-FCS-FUEL-003 With valid fuel readings in range, the fuel on board shall be the sum of
 *      the tank quantities filtered with the time constant FCS_DRV_QTY_TAU_S, set to the sum on
 *      the first valid frame.
 * @llr LLR-FCS-FUEL-004 With both fuel flow readings usable, the burn shall be their sum
 *      filtered with the time constant FCS_DRV_BURN_TAU_S, set to the sum on the first usable
 *      frame.
 * @llr LLR-FCS-FUEL-005 The endurance shall be (fuel on board - FCS_DRV_UNUSABLE_KG) / burn x 60
 *      minutes, limited to 0..FCS_DRV_ENDURANCE_MAX_MIN, when the quantity is valid, both flows
 *      are usable and the burn is at least FCS_DRV_BURN_MIN_KGH; otherwise it shall be 0 and not
 *      computed.
 * @llr LLR-FCS-FUEL-006 With the quantity valid and both flows usable, the fuel measured burned
 *      shall be integrated over windows of FCS_DRV_LEAK_WINDOW_S; at the end of each window a
 *      loss of fuel on board exceeding the fuel burned by more than FCS_DRV_LEAK_KGH (as a rate
 *      over the window) shall count one window, and any other window shall reset the count.
 *      Without valid data the count and the window shall restart.
 * @trace HLR-FCS-163, HLR-FCS-165
 */
static void fuel_state(fcs_dt_t *d, azos_bool qty_ok)
{
    fcs_fuel_state_t *s = &d->st.fuel;
    azos_bool ff_ok = ff_usable(d, 0u) && ff_usable(d, 1u);
    azos_f32 ff = ff_ok ? (d->mon[0].fuel_flow + d->mon[1].fuel_flow) : 0.0f;
    if (qty_ok) {
        azos_f32 q = 0.0f;
        azos_u8 k;
        for (k = 0u; k < HAL_FUEL_TANKS; k++) {
            q += d->fuel.qty[k];
        }
        if (!d->fuel_init) {
            d->qty_f = q;
            d->leak_q0 = q;
            d->fuel_init = true;
        } else {
            d->qty_f += (q - d->qty_f) * (FCS_DT_HALF / FCS_DRV_QTY_TAU_S);
        }
    }
    if (ff_ok) {
        if (!d->burn_init) {
            d->burn_f = ff;
            d->burn_init = true;
        } else {
            d->burn_f += (ff - d->burn_f) * (FCS_DT_HALF / FCS_DRV_BURN_TAU_S);
        }
    }
    if (qty_ok && ff_ok && d->fuel_init) {
        d->leak_burn += ff * (FCS_DT_HALF / FCS_DRV_S_PER_H);
        d->leak_t += FCS_DT_HALF;
        if (d->leak_t >= FCS_DRV_LEAK_WINDOW_S) {
            azos_f32 excess = (d->leak_q0 - d->qty_f) - d->leak_burn;
            if ((excess * (FCS_DRV_S_PER_H / d->leak_t)) > FCS_DRV_LEAK_KGH) {
                if (d->leak_n < AZOS_U8_MAX) {
                    d->leak_n++;
                }
            } else {
                d->leak_n = 0u;
            }
            d->leak_q0 = d->qty_f;
            d->leak_burn = 0.0f;
            d->leak_t = 0.0f;
        }
    } else {
        d->leak_n = 0u;
        d->leak_q0 = d->qty_f;
        d->leak_burn = 0.0f;
        d->leak_t = 0.0f;
    }
    s->valid = qty_ok && d->fuel_init;
    s->qty_kg = d->qty_f;
    s->burn_kgh = d->burn_f;
    s->endurance_ok = s->valid && ff_ok && (d->burn_f >= FCS_DRV_BURN_MIN_KGH);
    s->endurance_min = s->endurance_ok
                           ? fcs_clamp(((d->qty_f - FCS_DRV_UNUSABLE_KG) / d->burn_f) * FCS_DRV_S_PER_MIN, 0.0f,
                                       FCS_DRV_ENDURANCE_MAX_MIN)
                           : 0.0f;
}

/**
 * @brief Monitors of one engine (alternate minor frames).
 *
 * @llr LLR-FCS-DRV-008 An engine's monitoring readings shall be usable when the read is valid
 *      and N2, fuel flow, fuel pressure and oil temperature are in their ranges; an invalid read
 *      shall be the SENS_INVALID condition and a valid read with a reading out of range the
 *      SENS_RANGE condition.
 * @llr LLR-FCS-DRV-009 The conditions shall be: OIL_PRESS, the engine running (IDLE, FLY or OEI)
 *      with valid voted data, N1 at or above FCS_DRV_N1_MON and voted oil pressure below
 *      FCS_DRV_ENG_OIL_P_MIN; OIL_TEMP, usable oil temperature above FCS_DRV_ENG_OIL_T_MAX; CHIP,
 *      a valid read with the chip detector bridged; N2_HIGH, usable N2 above FCS_DRV_N2_HIGH;
 *      OSP_TRIP, the overspeed trip latched; FREEWHEEL, the engine running with usable N2 more
 *      than FCS_DRV_FREEWHEEL_SPLIT above a valid rotor speed; FUEL_PRESS, the engine running
 *      with usable fuel pressure below FCS_DRV_FUEL_P_MIN; FUEL_FILTER, a valid read with the
 *      impending-bypass switch closed.
 * @llr LLR-FCS-DRV-010 The conditions from the fuel system readings of the engine's side shall
 *      be: FUEL_PUMP, a valid read with the boost pump pressure switch open; XFER_PUMP, a valid
 *      read with the main
 *      tank quantity in range and above FCS_DRV_XFER_MAIN_MIN and the transfer pump pressure
 *      switch open; LOW_LEVEL, a valid read with the supply-tank low-level switch closed.
 * @llr LLR-FCS-DRV-011 Each condition shall be confirmed by its persistence time (k_eng_persist,
 *      from fcs_drivetrain_params.h) and set its bit DTE_* in the result.
 * @trace HLR-FCS-150, HLR-FCS-151, HLR-FCS-152, HLR-FCS-154, HLR-FCS-155, HLR-FCS-157,
 *        HLR-FCS-158, HLR-FCS-159, HLR-FCS-160, HLR-FCS-162
 */
static azos_u16 eng_monitors(fcs_dt_t *d, const fcs_dt_ctx_t *c, azos_u8 i)
{
    const hal_engine_mon_t *m = &d->mon[i];
    const hal_fuel_t *f = &d->fuel;
    azos_bool range_ok = in_range(m->n2, FCS_DRV_N2_MIN, FCS_DRV_N2_MAX) &&
                    in_range(m->fuel_flow, FCS_DRV_FF_MIN, FCS_DRV_FF_MAX) &&
                    in_range(m->fuel_press, FCS_DRV_PRESS_MIN, FCS_DRV_PRESS_MAX) &&
                    in_range(m->oil_temp, FCS_DRV_TEMP_MIN, FCS_DRV_TEMP_MAX);
    azos_bool use = d->mon_ok[i] && range_ok;
    azos_bool run = c->running[i];
    azos_bool cond[DTE_COUNT];
    azos_u16 det = 0u;
    azos_u8 k;

    cond[DTE_OIL_PRESS] = run && c->eng_ok[i] && (c->n1[i] >= FCS_DRV_N1_MON) &&
                          (c->oil_press[i] < FCS_DRV_ENG_OIL_P_MIN);
    cond[DTE_OIL_TEMP] = use && (m->oil_temp > FCS_DRV_ENG_OIL_T_MAX);
    cond[DTE_CHIP] = d->mon_ok[i] && m->chip;
    cond[DTE_N2_HIGH] = use && (m->n2 > FCS_DRV_N2_HIGH);
    cond[DTE_OSP_TRIP] = d->osp_trip[i];
    cond[DTE_FREEWHEEL] = use && run && c->nr_ok && (m->n2 > (c->nr + FCS_DRV_FREEWHEEL_SPLIT));
    cond[DTE_FUEL_PRESS] = use && run && (m->fuel_press < FCS_DRV_FUEL_P_MIN);
    cond[DTE_FUEL_FILTER] = d->mon_ok[i] && m->filter_bypass;
    cond[DTE_FUEL_PUMP] = d->fuel_ok && !f->boost_press[i];
    cond[DTE_XFER_PUMP] = d->fuel_ok && in_range(f->qty[HAL_TANK_MAIN], FCS_DRV_QTY_MIN_KG, FCS_DRV_QTY_MAX_KG) &&
                          (f->qty[HAL_TANK_MAIN] > FCS_DRV_XFER_MAIN_MIN) && !f->xfer_press[i];
    cond[DTE_LOW_LEVEL] = d->fuel_ok && f->low_level[i];
    cond[DTE_SENS_INVALID] = !d->mon_ok[i];
    cond[DTE_SENS_RANGE] = d->mon_ok[i] && !range_ok;
    for (k = 0u; k < (azos_u8)DTE_COUNT; k++) {
        if (persist(&d->eng_cnt[i][k], cond[k], k_eng_persist[k])) {
            det = (azos_u16)(det | bit(k));
        }
    }
    return det;
}

/**
 * @brief Monitors of the transmission and fuel system (alternate minor frames).
 *
 * @llr LLR-FCS-DRV-012 The transmission readings shall be usable when the read is valid and in
 *      range (LLR-FCS-DRV-007); an invalid read shall be the DT_SENS_INVALID condition and a valid
 *      read out of range the DT_SENS_RANGE condition. An invalid fuel read shall be the
 *      FUEL_SENS_INVALID condition and a valid read with a quantity out of range the
 *      FUEL_SENS_RANGE condition.
 * @llr LLR-FCS-DRV-013 The conditions shall be: MGB_OIL_PRESS, usable readings with a valid rotor
 *      speed above FCS_DRV_NR_DRIVEN and gearbox oil pressure below FCS_DRV_MGB_OIL_P_MIN;
 *      MGB_OIL_TEMP and TGB_OIL_TEMP, usable temperature above FCS_DRV_MGB_OIL_T_MAX and
 *      FCS_DRV_TGB_OIL_T_MAX; MGB_CHIP and TGB_CHIP, a valid read with the chip detector bridged;
 *      VIB_1R, VIB_NR and VIB_TR, usable vibration above FCS_DRV_VIB_1R_MAX, FCS_DRV_VIB_NR_MAX and
 *      FCS_DRV_VIB_TR_MAX; FUEL_LOW, a valid fuel on board below FCS_DRV_FUEL_LOW_KG; FUEL_LEAK,
 *      FCS_DRV_LEAK_WINDOWS leak windows in a row (LLR-FCS-FUEL-006).
 * @llr LLR-FCS-DRV-240 The tail gearbox speed shall be monitored with usable transmission
 *      readings and a valid rotor speed above FCS_DRV_NR_DRIVEN; the condition TR_SPEED shall be
 *      a monitored tail gearbox output speed more than FCS_DRV_TR_SPD_DIFF below the rotor speed
 *      (persistence FCS_DRV_TR_SPD_MS).
 * @llr LLR-FCS-DRV-014 Each condition shall be confirmed by its persistence time (k_sys_persist)
 *      and set its bit DTS_* in the result.
 * @trace HLR-FCS-150, HLR-FCS-152, HLR-FCS-153, HLR-FCS-161, HLR-FCS-162, HLR-FCS-165, HLR-FCS-230
 */
static azos_u16 sys_monitors(fcs_dt_t *d, const fcs_dt_ctx_t *c, azos_bool qty_ok)
{
    const hal_drivetrain_t *t = &d->dt;
    azos_bool range_ok = dt_in_range(t);
    azos_bool use = d->dt_ok && range_ok;
    azos_bool cond[DTS_COUNT];
    azos_u16 det = 0u;
    azos_u8 k;

    cond[DTS_MGB_OIL_PRESS] = use && c->nr_ok && (c->nr > FCS_DRV_NR_DRIVEN) &&
                              (t->mgb_oil_press < FCS_DRV_MGB_OIL_P_MIN);
    cond[DTS_MGB_OIL_TEMP] = use && (t->mgb_oil_temp > FCS_DRV_MGB_OIL_T_MAX);
    cond[DTS_MGB_CHIP] = d->dt_ok && t->mgb_chip;
    cond[DTS_TGB_CHIP] = d->dt_ok && t->tgb_chip;
    cond[DTS_TGB_OIL_TEMP] = use && (t->tgb_oil_temp > FCS_DRV_TGB_OIL_T_MAX);
    cond[DTS_VIB_1R] = use && (t->vib_1r > FCS_DRV_VIB_1R_MAX);
    cond[DTS_VIB_NR] = use && (t->vib_nr > FCS_DRV_VIB_NR_MAX);
    cond[DTS_VIB_TR] = use && (t->vib_tr_shaft > FCS_DRV_VIB_TR_MAX);
    cond[DTS_FUEL_LOW] = qty_ok && d->fuel_init && (d->qty_f < FCS_DRV_FUEL_LOW_KG);
    cond[DTS_FUEL_LEAK] = d->leak_n >= FCS_DRV_LEAK_WINDOWS;
    cond[DTS_DT_SENS_INVALID] = !d->dt_ok;
    cond[DTS_DT_SENS_RANGE] = d->dt_ok && !range_ok;
    cond[DTS_FUEL_SENS_INVALID] = !d->fuel_ok;
    cond[DTS_FUEL_SENS_RANGE] = d->fuel_ok && !qty_ok;
    d->tr_ok = use && c->nr_ok && (c->nr > FCS_DRV_NR_DRIVEN);
    cond[DTS_TR_SPEED] = d->tr_ok && (t->tr_speed < (c->nr - FCS_DRV_TR_SPD_DIFF));
    for (k = 0u; k < (azos_u8)DTS_COUNT; k++) {
        if (persist(&d->sys_cnt[k], cond[k], k_sys_persist[k])) {
            det = (azos_u16)(det | bit(k));
        }
    }
    return det;
}

/**
 * @brief Drive-train and fuel monitoring (alternate minor frames).
 *
 * @llr LLR-FCS-DRV-015 fcs_dt_evaluate shall update the fuel state (LLR-FCS-FUEL-003 to 006),
 *      then run the aircraft and per-engine monitors, and publish their detections with the
 *      fuel state, FUEL LOW being set when FUEL_LOW or either engine's LOW_LEVEL is confirmed.
 * @trace HLR-FCS-160, HLR-FCS-163, HLR-FCS-165
 */
void fcs_dt_evaluate(fcs_dt_t *d, const fcs_dt_ctx_t *c)
{
    azos_bool qty_ok = d->fuel_ok && qty_in_range(&d->fuel);
    azos_u8 i;
    fuel_state(d, qty_ok);
    d->st.sys = sys_monitors(d, c, qty_ok);
    for (i = 0u; i < HAL_ENGINES; i++) {
        d->st.eng[i] = eng_monitors(d, c, i);
    }
    d->st.fuel.low = ((d->st.sys & bit((azos_u8)DTS_FUEL_LOW)) != 0u) ||
                     ((d->st.eng[0] & bit((azos_u8)DTE_LOW_LEVEL)) != 0u) ||
                     ((d->st.eng[1] & bit((azos_u8)DTE_LOW_LEVEL)) != 0u);
}

/**
 * @brief Drive-train and fuel telemetry.
 *
 * @llr LLR-FCS-DRV-016 fcs_dt_telemetry shall fill the telemetry with the last valid engine,
 *      transmission and fuel readings, the voted engine oil pressures, the chip, filter,
 *      pump and low-level discretes, the detections and the fuel state.
 * @trace HLR-FCS-167
 */
void fcs_dt_telemetry(const fcs_dt_t *d, const azos_f32 oil_press[HAL_ENGINES], fcs_dt_tlm_t *t)
{
    static const azos_u16 k_chip[HAL_ENGINES] = { DTD_CHIP_ENG1, DTD_CHIP_ENG2 };
    static const azos_u16 k_bypass[HAL_ENGINES] = { DTD_BYPASS1, DTD_BYPASS2 };
    static const azos_u16 k_boost[HAL_ENGINES] = { DTD_BOOST1, DTD_BOOST2 };
    static const azos_u16 k_xfer[HAL_ENGINES] = { DTD_XFER1, DTD_XFER2 };
    static const azos_u16 k_low[HAL_ENGINES] = { DTD_LOW1, DTD_LOW2 };
    azos_u16 disc = 0u;
    azos_u8 i;
    (void)memset(t, 0, sizeof(*t));
    for (i = 0u; i < HAL_ENGINES; i++) {
        const hal_engine_mon_t *m = &d->mon[i];
        t->n2[i] = m->n2;
        t->fuel_flow[i] = m->fuel_flow;
        t->fuel_press[i] = m->fuel_press;
        t->oil_temp[i] = m->oil_temp;
        t->oil_press[i] = oil_press[i];
        disc = (azos_u16)(disc | (m->chip ? k_chip[i] : 0u) | (m->filter_bypass ? k_bypass[i] : 0u) |
                          (d->fuel.boost_press[i] ? k_boost[i] : 0u) | (d->fuel.xfer_press[i] ? k_xfer[i] : 0u) |
                          (d->fuel.low_level[i] ? k_low[i] : 0u));
    }
    disc = (azos_u16)(disc | (d->dt.mgb_chip ? (azos_u16)DTD_CHIP_MGB : 0u) |
                      (d->dt.tgb_chip ? (azos_u16)DTD_CHIP_TGB : 0u));
    t->mgb_press = d->dt.mgb_oil_press;
    t->mgb_temp = d->dt.mgb_oil_temp;
    t->tgb_temp = d->dt.tgb_oil_temp;
    t->mgb_tq = d->dt.mgb_torque;
    t->vib[DT_VIB_1R] = d->dt.vib_1r;
    t->vib[DT_VIB_NR] = d->dt.vib_nr;
    t->vib[DT_VIB_TR] = d->dt.vib_tr_shaft;
    for (i = 0u; i < HAL_FUEL_TANKS; i++) {
        t->qty[i] = d->fuel.qty[i];
    }
    t->discretes = disc;
    t->st = d->st;
}

/**
 * @brief Whether a detection's bit is set in a detection word.
 *
 * @llr LLR-FCS-DRV-017 detected shall be true when bit k (LLR-FCS-DRV-001) of the word is set.
 * @trace HLR-FCS-166
 */
static azos_bool detected(azos_u16 word, azos_u8 k)
{
    return (word & bit(k)) != 0u;
}

/**
 * @brief Report every drive-train detection as a fault (P2).
 *
 * @llr LLR-FCS-HLT-501 fcs_dt_report_faults shall set, for each engine and each per-engine
 *      detection, the fault of that detection with the engine as detail, and for each aircraft
 *      detection the fault of that detection with detail 0, active while the detection's bit is
 *      set; each detection has its own fault code.
 * @llr LLR-FCS-DRV-018 Each detection shall be reported by its own FCS_FAULT_IF call, so that the
 *      line of its fault record (fcs_fault_log.h) differs from that of every other detection and
 *      the record names the detection point, the detail naming the engine.
 * @trace HLR-FCS-166, HLR-FCS-215
 */
void fcs_dt_report_faults(fcs_p2_t *p2, const fcs_dt_status_t *s)
{
    azos_u8 i;
    azos_u16 y = s->sys;
    for (i = 0u; i < HAL_ENGINES; i++) {
        azos_u16 e = s->eng[i];
        FCS_FAULT_IF(p2, FLT_ENG_OIL_PRESS, i, detected(e, (azos_u8)DTE_OIL_PRESS));
        FCS_FAULT_IF(p2, FLT_ENG_OIL_TEMP, i, detected(e, (azos_u8)DTE_OIL_TEMP));
        FCS_FAULT_IF(p2, FLT_ENG_CHIP, i, detected(e, (azos_u8)DTE_CHIP));
        FCS_FAULT_IF(p2, FLT_ENG_N2_HIGH, i, detected(e, (azos_u8)DTE_N2_HIGH));
        FCS_FAULT_IF(p2, FLT_ENG_OSP_TRIP, i, detected(e, (azos_u8)DTE_OSP_TRIP));
        FCS_FAULT_IF(p2, FLT_ENG_FREEWHEEL, i, detected(e, (azos_u8)DTE_FREEWHEEL));
        FCS_FAULT_IF(p2, FLT_FUEL_PRESS, i, detected(e, (azos_u8)DTE_FUEL_PRESS));
        FCS_FAULT_IF(p2, FLT_FUEL_FILTER, i, detected(e, (azos_u8)DTE_FUEL_FILTER));
        FCS_FAULT_IF(p2, FLT_FUEL_PUMP, i, detected(e, (azos_u8)DTE_FUEL_PUMP));
        FCS_FAULT_IF(p2, FLT_FUEL_XFER, i, detected(e, (azos_u8)DTE_XFER_PUMP));
        FCS_FAULT_IF(p2, FLT_FUEL_LOW_LEVEL, i, detected(e, (azos_u8)DTE_LOW_LEVEL));
        FCS_FAULT_IF(p2, FLT_ENG_MON_INVALID, i, detected(e, (azos_u8)DTE_SENS_INVALID));
        FCS_FAULT_IF(p2, FLT_ENG_MON_RANGE, i, detected(e, (azos_u8)DTE_SENS_RANGE));
    }
    FCS_FAULT_IF(p2, FLT_MGB_OIL_PRESS, 0u, detected(y, (azos_u8)DTS_MGB_OIL_PRESS));
    FCS_FAULT_IF(p2, FLT_MGB_OIL_TEMP, 0u, detected(y, (azos_u8)DTS_MGB_OIL_TEMP));
    FCS_FAULT_IF(p2, FLT_MGB_CHIP, 0u, detected(y, (azos_u8)DTS_MGB_CHIP));
    FCS_FAULT_IF(p2, FLT_TGB_CHIP, 0u, detected(y, (azos_u8)DTS_TGB_CHIP));
    FCS_FAULT_IF(p2, FLT_TGB_OIL_TEMP, 0u, detected(y, (azos_u8)DTS_TGB_OIL_TEMP));
    FCS_FAULT_IF(p2, FLT_VIB_MR_1R, 0u, detected(y, (azos_u8)DTS_VIB_1R));
    FCS_FAULT_IF(p2, FLT_VIB_MR_NR, 0u, detected(y, (azos_u8)DTS_VIB_NR));
    FCS_FAULT_IF(p2, FLT_VIB_TR_SHAFT, 0u, detected(y, (azos_u8)DTS_VIB_TR));
    FCS_FAULT_IF(p2, FLT_TR_SPEED_LOW, 0u, detected(y, (azos_u8)DTS_TR_SPEED));
    FCS_FAULT_IF(p2, FLT_FUEL_LOW_QTY, 0u, detected(y, (azos_u8)DTS_FUEL_LOW));
    FCS_FAULT_IF(p2, FLT_FUEL_LEAK, 0u, detected(y, (azos_u8)DTS_FUEL_LEAK));
    FCS_FAULT_IF(p2, FLT_DT_SENS_INVALID, 0u, detected(y, (azos_u8)DTS_DT_SENS_INVALID));
    FCS_FAULT_IF(p2, FLT_DT_SENS_RANGE, 0u, detected(y, (azos_u8)DTS_DT_SENS_RANGE));
    FCS_FAULT_IF(p2, FLT_FUEL_SENS_INVALID, 0u, detected(y, (azos_u8)DTS_FUEL_SENS_INVALID));
    FCS_FAULT_IF(p2, FLT_FUEL_SENS_RANGE, 0u, detected(y, (azos_u8)DTS_FUEL_SENS_RANGE));
}

/**
 * @brief Crew alerts of the drive train, engine oil and fuel (P2).
 *
 * @llr LLR-FCS-CAS-501 With the engine status available, fcs_dt_cas shall set, for each engine,
 *      ENG n OIL PRESS on OIL_PRESS, ENG n OIL TEMP on OIL_TEMP, ENG n CHIP on CHIP, ENG n
 *      OVERSPEED on N2_HIGH or OSP_TRIP, FUEL n PRESS on FUEL_PRESS, FUEL n FILTER on
 *      FUEL_FILTER, FUEL n PUMP on FUEL_PUMP, and XFER PUMP on XFER_PUMP of either side.
 * @llr LLR-FCS-CAS-502 It shall set MGB OIL PRESS, MGB OIL TEMP, MGB CHIP, TGB CHIP, TGB OIL TEMP
 *      and FUEL LEAK on the matching aircraft detection, VIBRATION on any vibration detection,
 *      FUEL LOW on the FUEL LOW state, and SENSOR DEGRADED on any monitoring sensor detection;
 *      it shall clear none of the alerts set before it.
 * @trace HLR-FCS-072, HLR-FCS-151, HLR-FCS-152, HLR-FCS-153, HLR-FCS-155, HLR-FCS-157,
 *        HLR-FCS-158, HLR-FCS-159, HLR-FCS-160, HLR-FCS-161, HLR-FCS-162, HLR-FCS-164,
 *        HLR-FCS-165
 */
void fcs_dt_cas(const fcs_dt_status_t *s, azos_bool ok, azos_bool cond[CAS_COUNT])
{
    static const fcs_cas_t k_oil_p[HAL_ENGINES] = { CAS_ENG1_OIL_PRESS, CAS_ENG2_OIL_PRESS };
    static const fcs_cas_t k_oil_t[HAL_ENGINES] = { CAS_ENG1_OIL_TEMP, CAS_ENG2_OIL_TEMP };
    static const fcs_cas_t k_chip[HAL_ENGINES] = { CAS_ENG1_CHIP, CAS_ENG2_CHIP };
    static const fcs_cas_t k_ovspd[HAL_ENGINES] = { CAS_ENG1_OVSPD, CAS_ENG2_OVSPD };
    static const fcs_cas_t k_fuel_p[HAL_ENGINES] = { CAS_FUEL1_PRESS, CAS_FUEL2_PRESS };
    static const fcs_cas_t k_filter[HAL_ENGINES] = { CAS_FUEL1_FILTER, CAS_FUEL2_FILTER };
    static const fcs_cas_t k_pump[HAL_ENGINES] = { CAS_FUEL1_PUMP, CAS_FUEL2_PUMP };
    azos_u8 i;
    if (ok) {
        for (i = 0u; i < HAL_ENGINES; i++) {
            azos_u16 e = s->eng[i];
            cond[k_oil_p[i]] = (e & bit((azos_u8)DTE_OIL_PRESS)) != 0u;
            cond[k_oil_t[i]] = (e & bit((azos_u8)DTE_OIL_TEMP)) != 0u;
            cond[k_chip[i]] = (e & bit((azos_u8)DTE_CHIP)) != 0u;
            cond[k_ovspd[i]] = (e & (azos_u16)(bit((azos_u8)DTE_N2_HIGH) | bit((azos_u8)DTE_OSP_TRIP))) != 0u;
            cond[k_fuel_p[i]] = (e & bit((azos_u8)DTE_FUEL_PRESS)) != 0u;
            cond[k_filter[i]] = (e & bit((azos_u8)DTE_FUEL_FILTER)) != 0u;
            cond[k_pump[i]] = (e & bit((azos_u8)DTE_FUEL_PUMP)) != 0u;
            if ((e & bit((azos_u8)DTE_XFER_PUMP)) != 0u) {
                cond[CAS_XFER_PUMP] = true;
            }
            if ((e & (azos_u16)(bit((azos_u8)DTE_SENS_INVALID) | bit((azos_u8)DTE_SENS_RANGE))) != 0u) {
                cond[CAS_SENSOR_DEGRADED] = true;
            }
        }
        cond[CAS_MGB_OIL_PRESS] = (s->sys & bit((azos_u8)DTS_MGB_OIL_PRESS)) != 0u;
        cond[CAS_MGB_OIL_TEMP] = (s->sys & bit((azos_u8)DTS_MGB_OIL_TEMP)) != 0u;
        cond[CAS_MGB_CHIP] = (s->sys & bit((azos_u8)DTS_MGB_CHIP)) != 0u;
        cond[CAS_TGB_CHIP] = (s->sys & bit((azos_u8)DTS_TGB_CHIP)) != 0u;
        cond[CAS_TGB_OIL_TEMP] = (s->sys & bit((azos_u8)DTS_TGB_OIL_TEMP)) != 0u;
        cond[CAS_TAIL_ROTOR] = (s->sys & bit((azos_u8)DTS_TR_SPEED)) != 0u;
        cond[CAS_FUEL_LEAK] = (s->sys & bit((azos_u8)DTS_FUEL_LEAK)) != 0u;
        cond[CAS_VIBRATION] = (s->sys & (azos_u16)(bit((azos_u8)DTS_VIB_1R) | bit((azos_u8)DTS_VIB_NR) |
                                                   bit((azos_u8)DTS_VIB_TR))) != 0u;
        cond[CAS_FUEL_LOW] = s->fuel.low;
        if ((s->sys & (azos_u16)(bit((azos_u8)DTS_DT_SENS_INVALID) | bit((azos_u8)DTS_DT_SENS_RANGE) |
                                 bit((azos_u8)DTS_FUEL_SENS_INVALID) | bit((azos_u8)DTS_FUEL_SENS_RANGE))) != 0u) {
            cond[CAS_SENSOR_DEGRADED] = true;
        }
    }
}
