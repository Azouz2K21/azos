/**
 * @file ecu_rev.c
 * @brief Engine control unit channel: the pre-flight test of the reversion of the fuel metering
 *        unit (docs/design/engine-control-units.md section 8). On the ground at ground idle the
 *        channel in control removes its coil current for ECU_REV_OPEN_FRAMES: the transfer valve
 *        must report the reversion on the line that lights the ENG n FUEL REV lamp, N1 must stay
 *        above ECU_REV_N1_FLOOR, and the valve must come back when the channel drives again. The
 *        coil current is restored at once when a condition of the test is lost.
 */
#include "ecu.h"

#define ECU_FILE_ID ECU_FILE_REV

/**
 * @brief Whether the conditions of the test hold, and which one does not.
 *
 * @llr LLR-ECU-REV-001 The conditions of the reversion test shall be, in this order of reporting:
 *      the channel in control, healthy, with its partner healthy, a fresh cross-channel frame and
 *      its own N1 and lever sensors usable (FAULT otherwise); the engine in IDLE with the engine
 *      switch, as debounced, at IDLE (SWITCH); the channel's own weight-on-wheels contact and the
 *      ground state in use both on the ground (WOW); the lever below ECU_REV_LEVER_MAX (LEVER).
 * @trace HLR-ECU-017
 */
static ecu_rev_why_t conditions(const ecu_t *u)
{
    ecu_rev_why_t why = ECU_REV_WHY_NONE;
    if (!u->driving || !u->partner_ok || !u->xch_ok || !u->sens[ECU_S_N1].ok || !u->sens[ECU_S_LEVER].ok) {
        why = ECU_REV_WHY_FAULT;
    } else if ((u->e.state != (azos_u8)ECU_ENG_IDLE) || (u->sw != (azos_u8)ECU_SW_IDLE)) {
        why = ECU_REV_WHY_SWITCH;
    } else if (!u->wow || !u->ground) {
        why = ECU_REV_WHY_WOW;
    } else if (u->sens[ECU_S_LEVER].v >= ECU_REV_LEVER_MAX) {
        why = ECU_REV_WHY_LEVER;
    } else {
        /* all hold */
    }
    return why;
}

/**
 * @brief End a test as failed.
 *
 * @llr LLR-ECU-REV-002 A failed test shall end the test (the channel drives its coil again from the
 *      next output), latch the failure, leave the test of this start as done and record
 *      ECU_FLT_REV_TEST with the cause.
 * @trace HLR-ECU-017
 */
static void fail(ecu_t *u, ecu_rev_why_t why)
{
    u->rev.phase = (azos_u8)ECU_REV_WAIT;
    u->rev.timer = 0u;
    u->rev.failed = true;
    u->rev.due = false;
    ECU_FAULT(u, ECU_FLT_REV_TEST, false, 0u);
    ECU_FAULT(u, ECU_FLT_REV_TEST, true, (azos_u32)why);
}

/**
 * @brief Starts taken to FLY without a tested reversion.
 *
 * @llr LLR-ECU-REV-003 The test of a start shall become due when the engine leaves OFF (and is due
 *      at power-up). When the engine delivers power on the ground with the test still due, the
 *      start shall be counted once (at most ECU_REV_SKIP_MAX in a row) and recorded
 *      (ECU_FLT_REV_SKIP, detail the count); a passed test clears the count.
 * @trace HLR-ECU-021
 */
static void starts(ecu_t *u)
{
    ecu_rev_t *r = &u->rev;
    azos_u8 st = u->e.state;
    if ((r->prev_state == (azos_u8)ECU_ENG_OFF) && (st != (azos_u8)ECU_ENG_OFF)) {
        r->due = true;
        r->noted = false;
    }
    r->prev_state = st;
    if (r->due && !r->noted && ecu_delivering(st) && u->ground) {
        r->noted = true;
        if ((azos_u32)r->skipped < ECU_REV_SKIP_MAX) {
            r->skipped++;
        }
        ECU_FAULT(u, ECU_FLT_REV_SKIP, false, 0u);
        ECU_FAULT(u, ECU_FLT_REV_SKIP, true, r->skipped);
    }
}

/**
 * @brief One frame of the reversion test, in the channel in control.
 *
 * @llr LLR-ECU-REV-004 Not running: with the test due, the conditions of LLR-ECU-REV-001 holding,
 *      the engine in IDLE for ECU_REV_WAIT_FRAMES and ECU_REV_WAIT_FRAMES since the last test ended
 *      or the channel took control, the test shall begin: the coil current is removed
 *      (LLR-ECU-OUT-002) and N1 noted.
 * @llr LLR-ECU-REV-005 Coil current removed: the lowest N1 shall be kept. N1 below
 *      ECU_REV_N1_FLOOR shall fail the test (N1). A condition of LLR-ECU-REV-001 lost shall abort
 *      it: the test stays due, ECU_FLT_REV_ABORT is recorded with the cause. After
 *      ECU_REV_SW_FRAMES the transfer valve not reporting the reversion shall fail it (NO_REV).
 *      After ECU_REV_OPEN_FRAMES the channel shall drive again and wait for the valve. In every
 *      one of these cases the coil current is restored in the same frame.
 * @llr LLR-ECU-REV-006 Driving again: when the transfer valve no longer reports the reversion the
 *      test has passed: passed since power-up, the failure and the skipped starts cleared, the
 *      test of this start done, the N1 dip (N1 at the start less the lowest) kept and recorded
 *      (ECU_FLT_REV_PASS, detail the dip in 0.01 %). The valve still reporting it after
 *      ECU_REV_SW_FRAMES shall fail the test (NO_BACK).
 * @llr LLR-ECU-REV-007 While the coil current is removed, the fuel demand and the governor
 *      integrator of the channel shall follow the metering valve position, so that the fuel does
 *      not step when it drives again.
 * @trace HLR-ECU-017, HLR-ECU-021
 */
void ecu_rev_test(ecu_t *u)
{
    ecu_rev_t *r = &u->rev;
    azos_bool rev = ((azos_u32)u->io->din & ECU_DIN_REV) != 0u;
    ecu_rev_why_t why = conditions(u);
    azos_f32 n1 = u->sens[ECU_S_N1].v;
    starts(u);
    if (r->timer < AZOS_U16_MAX) {
        r->timer++;
    }
    if (r->phase == (azos_u8)ECU_REV_OPEN) {
        if (n1 < r->n1_min) {
            r->n1_min = n1;
        }
        if (u->sens[ECU_S_N1].ok && (n1 < ECU_REV_N1_FLOOR)) {
            fail(u, ECU_REV_WHY_N1);
        } else if (why != ECU_REV_WHY_NONE) {
            r->phase = (azos_u8)ECU_REV_WAIT;
            r->timer = 0u;
            ECU_FAULT(u, ECU_FLT_REV_ABORT, false, 0u);
            ECU_FAULT(u, ECU_FLT_REV_ABORT, true, (azos_u32)why);
        } else if (((azos_u32)r->timer >= ECU_REV_SW_FRAMES) && !rev) {
            fail(u, ECU_REV_WHY_NO_REV);
        } else if ((azos_u32)r->timer >= ECU_REV_OPEN_FRAMES) {
            r->phase = (azos_u8)ECU_REV_CLOSE;
            r->timer = 0u;
        } else {
            /* the metering unit governs */
        }
    } else if (r->phase == (azos_u8)ECU_REV_CLOSE) {
        if (!rev) {
            r->phase = (azos_u8)ECU_REV_WAIT;
            r->timer = 0u;
            r->passed = true;
            r->failed = false;
            r->due = false;
            r->skipped = 0u;
            r->dip = r->n1_start - r->n1_min;
            ECU_FAULT(u, ECU_FLT_REV_TEST, false, 0u);
            ECU_FAULT(u, ECU_FLT_REV_SKIP, false, 0u);
            ECU_FAULT(u, ECU_FLT_REV_PASS, false, 0u);
            ECU_FAULT(u, ECU_FLT_REV_PASS, true, ecu_clamp(r->dip, 0.0f, ECU_N1_MAX) / ECU_SCALE_PCT);
        } else if ((azos_u32)r->timer >= ECU_REV_SW_FRAMES) {
            fail(u, ECU_REV_WHY_NO_BACK);
        } else {
            /* waiting for the valve */
        }
    } else if (r->due && (why == ECU_REV_WHY_NONE) && ((azos_u32)u->e.timer >= ECU_REV_WAIT_FRAMES) &&
               ((azos_u32)r->timer >= ECU_REV_WAIT_FRAMES)) {
        r->phase = (azos_u8)ECU_REV_OPEN;
        r->timer = 0u;
        r->n1_start = n1;
        r->n1_min = n1;
    } else {
        /* not running */
    }
    if (r->phase == (azos_u8)ECU_REV_OPEN) {
        u->e.wf = ecu_clamp(u->io->fmv, 0.0f, 1.0f);
        u->e.gov_int = u->e.wf;
    }
}
