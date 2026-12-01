/**
 * @file fcs_bit.c
 * @brief Partition P2: power-up BIT, initiated BIT and the BIT/maintenance process.
 */
#include <string.h>

#include "fcs_act_params.h"
#include "fcs_internal.h"
#include "fcs_util.h"

/** Frames each power-up BIT step takes (120 ms). */
#define PBIT_STEP_FRAMES FCS_FRAMES(120u)
/** Frames to wait for the CCDL partners and the sensors at power-up (3 s). */
#define PBIT_WAIT_FRAMES FCS_FRAMES(3000u)
/** NVM address of the power-up BIT test word. */
#define NVM_TEST_ADDR (HAL_NVM_SIZE - 8u)
/** Frames each servo position is held in the IBIT stroke test (1.2 s). */
#define IBIT_STROKE_FRAMES FCS_FRAMES(1200u)
/** Frames allowed for the IBIT pressure step (3 s). */
#define IBIT_PRESS_FRAMES FCS_FRAMES(3000u)
/** Frames the engage relay is commanded open in the IBIT engage step (0.3 s). */
#define IBIT_OPEN_FRAMES FCS_FRAMES(300u)
/** Frames from the start of the IBIT engage step to the closed check (1.8 s). */
#define IBIT_CLOSED_FRAMES FCS_FRAMES(1800u)
/** Servo position tolerance of the IBIT stroke test. */
#define IBIT_STROKE_TOL 0.1f
/** Hydraulic pressure needed by IBIT, bar. */
#define IBIT_PRESS_BAR 150.0f

/** Power-up BIT steps. */
enum { PB_CPU = 0, PB_RAM, PB_ROM, PB_CONFIG, PB_NVM, PB_WDG, PB_IO, PB_CCDL, PB_SENSORS, PB_DONE };

/** Initiated BIT steps. */
enum { IB_PRESSURE = 0, IB_STROKE, IB_CHANNELS, IB_ENGAGE, IB_MEMORY, IB_DONE };

/** IBIT stroke positions. */
static const azos_f32 k_stroke[3] = { 0.5f, -0.5f, 0.0f };

/**
 * @brief Processor known-answer test.
 *
 * @llr LLR-FCS-BIT-001 The processor test shall pass when the CRC-32 of "123456789" is
 *      0xCBF43926, integer exclusive-or, shift, multiply and divide give their known results,
 *      and 1.5 x 2 = 3 and 1 / 4 = 0.25 in single precision.
 * @trace HLR-FCS-060
 */
static azos_bool cpu_test(void)
{
    static const azos_char k_check[] = "123456789";
    volatile azos_u32 a = 0x5A5A5A5Au;
    volatile azos_u32 m = 12345u;
    volatile azos_f32 f = 1.5f;
    azos_bool ok = (azos_crc32(0u, k_check, 9u) == 0xCBF43926u);
    ok = ok && ((a ^ 0xFFFFFFFFu) == 0xA5A5A5A5u);
    ok = ok && ((a >> 4) == 0x05A5A5A5u) && ((a << 4) == 0xA5A5A5A0u);
    ok = ok && ((m * 6789u) == 83810205u) && ((83810205u / m) == 6789u);
    ok = ok && ((f * 2.0f) == 3.0f) && ((1.0f / (f + 2.5f)) == 0.25f);
    return ok;
}

/**
 * @brief Read one word of the P2 RAM test region.
 *
 * @llr LLR-FCS-BIT-002 ram_read shall return the given word of the lane's RAM test region.
 * @trace HLR-FCS-060
 */
static azos_u32 ram_read(void *ctx, azos_u32 index)
{
    const azos_u32 *w = (const azos_u32 *)ctx;
    return w[index];
}

/**
 * @brief Write one word of the P2 RAM test region.
 *
 * @llr LLR-FCS-BIT-003 ram_write shall write the given word of the lane's RAM test region.
 * @trace HLR-FCS-060
 */
static void ram_write(void *ctx, azos_u32 index, azos_u32 value)
{
    azos_u32 *w = (azos_u32 *)ctx;
    w[index] = value;
}

/**
 * @brief Memory tests shared by PBIT and IBIT.
 *
 * @llr LLR-FCS-BIT-004 The RAM test shall pass when the HAL RAM test passes and the March C-
 *      test of the P2 test region finds no fault.
 * @trace HLR-FCS-060, HLR-FCS-065
 */
static azos_bool ram_test(fcs_lane_t *l)
{
    azos_mem_access_t m = { ram_read, ram_write, NULL };
    m.ctx = l->p2.scrub;
    return (l->hal->ops->bit_ram(l->hal->ctx) == HAL_OK) &&
           (azos_ram_test(&m, (azos_u32)(sizeof(l->p2.scrub) / sizeof(l->p2.scrub[0]))) == -1);
}

/**
 * @brief Program memory test.
 *
 * @llr LLR-FCS-BIT-005 The program memory test shall pass when the HAL returns OK and the
 *      computed program CRC equals the expected one.
 * @trace HLR-FCS-060, HLR-FCS-065
 */
static azos_bool rom_test(const fcs_lane_t *l)
{
    azos_u32 c = 0u;
    azos_u32 e = 1u;
    return (l->hal->ops->bit_rom(l->hal->ctx, &c, &e) == HAL_OK) && (c == e);
}

/**
 * @brief NVM write and read-back test.
 *
 * @llr LLR-FCS-BIT-006 The NVM test shall write the patterns 0xA5C3 0F96 and its complement to
 *      the test word and pass when both read back unchanged.
 * @trace HLR-FCS-060
 */
static azos_bool nvm_test(const fcs_lane_t *l)
{
    static const azos_u32 k_pat[2] = { 0xA5C30F96u, 0x5A3CF069u };
    const hal_ops_t *h = l->hal->ops;
    azos_bool ok = true;
    azos_u8 i;
    for (i = 0u; i < 2u; i++) {
        azos_u32 r = 0u;
        ok = ok && (h->nvm_write(l->hal->ctx, NVM_TEST_ADDR, &k_pat[i], 4u) == HAL_OK) &&
             (h->nvm_read(l->hal->ctx, NVM_TEST_ADDR, &r, 4u) == HAL_OK) && (r == k_pat[i]);
    }
    return ok;
}

/**
 * @brief End the power-up BIT with a failure.
 *
 * @llr LLR-FCS-BIT-007 A power-up BIT failure shall set the status FAIL, record the failing
 *      check and raise its fault.
 * @trace HLR-FCS-060
 */
static void pbit_fail(fcs_lane_t *l, fcs_fault_t code)
{
    l->p2.pbit = BIT_FAIL;
    l->p2.pbit_fault = (azos_u16)code;
    fcs_fault_set(&l->p2, code, l->lane, true);
}

/**
 * @brief One frame of the power-up BIT.
 *
 * @llr LLR-FCS-BIT-008 The power-up BIT shall run, one step each PBIT_STEP_FRAMES frames, the
 *      processor, RAM, program memory, configuration CRC, NVM, watchdog and I/O wrap-around
 *      tests; the first failing test shall end the BIT with FAIL.
 * @llr LLR-FCS-BIT-009 In triplex operation the BIT shall then wait up to PBIT_WAIT_FRAMES for
 *      healthy CCDL links to both other lanes; a timeout shall raise the CCDL fault without
 *      failing the BIT.
 * @llr LLR-FCS-BIT-010 The BIT shall then wait up to PBIT_WAIT_FRAMES for this lane's IMU, AHRS,
 *      inceptor, rotor-speed and servo-position data to be valid, and fail on a timeout;
 *      otherwise it shall end with PASS.
 * @trace HLR-FCS-060
 */
void fcs_bit_pbit_step(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    const hal_ops_t *h = l->hal->ops;
    p2->pbit_timer++;
    if (p2->pbit_step < PB_CCDL) {
        if (p2->pbit_timer >= PBIT_STEP_FRAMES) {
            azos_bool ok = true;
            fcs_fault_t code = FLT_NONE;
            switch (p2->pbit_step) {
            case PB_CPU: ok = cpu_test(); code = FLT_PBIT_CPU; break;
            case PB_RAM: ok = ram_test(l); code = FLT_PBIT_RAM; break;
            case PB_ROM: ok = rom_test(l); code = FLT_PBIT_ROM; break;
            case PB_CONFIG: ok = azos_config_check(l->os); code = FLT_PBIT_CONFIG; break;
            case PB_NVM: ok = nvm_test(l); code = FLT_PBIT_NVM; break;
            case PB_WDG: ok = (h->bit_wdg(l->hal->ctx) == HAL_OK); code = FLT_PBIT_WDG; break;
            case PB_IO:
            default: ok = (h->bit_io(l->hal->ctx) == HAL_OK); code = FLT_PBIT_IO; break;
            }
            if (ok) {
                p2->pbit_step++;
                p2->pbit_timer = 0u;
            } else {
                pbit_fail(l, code);
            }
        }
    } else if (p2->pbit_step == PB_CCDL) {
        azos_bool all = l->simplex ||
                   (p2->fcs_ok && ((p2->fcs.ccdl_ok & 0x07u) == 0x07u));
        if (all || (p2->pbit_timer >= PBIT_WAIT_FRAMES)) {
            if (!all) {
                fcs_fault_set(p2, FLT_PBIT_CCDL, l->lane, true);
                fcs_fault_set(p2, FLT_PBIT_CCDL, l->lane, false);
            }
            p2->pbit_step = PB_SENSORS;
            p2->pbit_timer = 0u;
        }
    } else {
        static const azos_u8 k_req[5] = { SG_IMU, SG_AHRS, SG_INCEPT, SG_NR, SG_LVDT };
        azos_bool ok = p2->fcs_ok;
        azos_u8 i;
        for (i = 0u; i < 5u; i++) {
            ok = ok && ((p2->fcs.sens_invalid_now[k_req[i]] & (azos_u8)(1u << l->lane)) == 0u);
        }
        if (ok) {
            p2->pbit_step = PB_DONE;
            p2->pbit = BIT_PASS;
        } else if (p2->pbit_timer >= PBIT_WAIT_FRAMES) {
            pbit_fail(l, FLT_PBIT_SENSORS);
        } else {
            /* waiting */
        }
    }
}

/**
 * @brief Start the initiated BIT.
 *
 * @llr LLR-FCS-BIT-011 The initiated BIT shall start only on the ground with the rotor below
 *      5 %, both engines OFF, the power-up BIT passed and no IBIT running; otherwise the request
 *      shall be rejected with a maintenance reply giving the reason.
 * @trace HLR-FCS-065, HLR-FCS-081
 */
void fcs_bit_ibit_start(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    const azos_char *why = NULL;
    if (p2->ibit == BIT_RUNNING) {
        why = "IBIT REJECTED: already running";
    } else if (p2->pbit != BIT_PASS) {
        why = "IBIT REJECTED: PBIT not passed";
    } else if (!p2->fcs_ok || !p2->fcs.on_ground || (p2->fcs.nr >= FCS_MAINT_NR_MAX)) {
        why = "IBIT REJECTED: aircraft not on ground with rotor stopped";
    } else if (!p2->eng_ok || (p2->eng.state[0] != (azos_u8)ENG_OFF) ||
               (p2->eng.state[1] != (azos_u8)ENG_OFF)) {
        why = "IBIT REJECTED: engines not off";
    } else {
        p2->ibit = BIT_RUNNING;
        p2->ibit_step = IB_PRESSURE;
        p2->ibit_timer = 0u;
        p2->ibit_progress = 0u;
        p2->ibit_drive = false;
        p2->ibit_disengage = false;
        p2->rig_active = false;
        (void)memset(p2->ibit_cmd, 0, sizeof(p2->ibit_cmd));
        fcs_maint_reply(l, "IBIT STARTED");
    }
    if (why != NULL) {
        fcs_maint_reply(l, why);
    }
}

/**
 * @brief End the initiated BIT.
 *
 * @llr LLR-FCS-BIT-012 The end of IBIT shall release the servos and the engage relay, set the
 *      result, log an IBIT failure with the failing step, and send the result as a maintenance
 *      reply.
 * @trace HLR-FCS-065
 */
static void ibit_end(fcs_lane_t *l, azos_bool pass)
{
    fcs_p2_t *p2 = &l->p2;
    p2->ibit = pass ? BIT_PASS : BIT_FAIL;
    p2->ibit_drive = false;
    p2->ibit_disengage = false;
    p2->ibit_progress = 100u;
    if (!pass) {
        fcs_fault_set(p2, FLT_IBIT_FAIL, p2->ibit_step, true);
        fcs_fault_set(p2, FLT_IBIT_FAIL, p2->ibit_step, false);
    }
    fcs_maint_reply(l, pass ? "IBIT PASS" : "IBIT FAIL");
}

/**
 * @brief IBIT channel step: each lane's MCE channels drive every actuator alone.
 *
 * @llr LLR-FCS-BIT-602 For each lane in turn for FCS_ACT_IBIT_SLOT_FRAMES, only that lane's MCE
 *      channels shall be engaged (ibit_solo) and every actuator commanded to FCS_ACT_IBIT_STROKE
 *      for FCS_ACT_IBIT_CHECK_FRAMES, then to 0; at FCS_ACT_IBIT_CHECK_FRAMES an actuator more
 *      than FCS_ACT_IBIT_TOL from the command shall log FLT_ACT_IBIT_CHANNEL (actuator * 16 +
 *      lane) and end IBIT with FAIL. After the three lanes the servos shall be released and the
 *      engage step started.
 * @trace HLR-FCS-183
 */
static void ibit_channels(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    const msg_fcs_status_t *s = &p2->fcs;
    azos_u16 slot = (azos_u16)((p2->ibit_timer - 1u) / FCS_ACT_IBIT_SLOT_FRAMES);
    azos_u16 f = (azos_u16)(((p2->ibit_timer - 1u) % FCS_ACT_IBIT_SLOT_FRAMES) + 1u);
    azos_u8 a;
    if (slot >= HAL_LANES) {
        p2->ibit_drive = false;
        p2->ibit_solo = FCS_ACT_SOLO_NONE;
        p2->ibit_step = IB_ENGAGE;
        p2->ibit_timer = 0u;
        return;
    }
    p2->ibit_solo = (azos_u8)slot;
    p2->ibit_progress = (azos_u8)(FCS_ACT_IBIT_PROGRESS + slot);
    for (a = 0u; a < HAL_ACTS; a++) {
        p2->ibit_cmd[a] = (f <= FCS_ACT_IBIT_CHECK_FRAMES) ? FCS_ACT_IBIT_STROKE : 0.0f;
        if ((f == FCS_ACT_IBIT_CHECK_FRAMES) && (p2->ibit == BIT_RUNNING) &&
            (!s->lvdt_ok || (fcs_absf(s->act_pos[a] - FCS_ACT_IBIT_STROKE) > FCS_ACT_IBIT_TOL))) {
            fcs_fault_set(p2, FLT_ACT_IBIT_CHANNEL, (azos_u8)((a * FCS_ACT_DETAIL_STRIDE) + slot), true);
            fcs_fault_set(p2, FLT_ACT_IBIT_CHANNEL, (azos_u8)((a * FCS_ACT_DETAIL_STRIDE) + slot), false);
            ibit_end(l, false);
        }
    }
}

/**
 * @brief One frame of the initiated BIT.
 *
 * @llr LLR-FCS-BIT-013 IBIT shall abort with FAIL if the aircraft leaves the ground or an
 *      engine leaves OFF.
 * @llr LLR-FCS-BIT-014 Pressure step: with the auxiliary pump running, a hydraulic system shall
 *      reach IBIT_PRESS_BAR within IBIT_PRESS_FRAMES (3 s).
 * @llr LLR-FCS-BIT-015 Stroke step: each servo in turn shall be driven to +0.5, -0.5 and 0 for
 *      IBIT_STROKE_FRAMES each, the others held at 0, and at the end of each position its
 *      measured position shall be within IBIT_STROKE_TOL of the command.
 * @llr LLR-FCS-BIT-601 After the stroke step, the channel step (ibit_channels) shall run before
 *      the engage step.
 * @llr LLR-FCS-BIT-016 Engage step: with the engage relay commanded open for IBIT_OPEN_FRAMES
 *      (0.3 s) the relay read back shall show open, and at IBIT_CLOSED_FRAMES (1.8 s from the
 *      start of the step) it shall show closed.
 * @llr LLR-FCS-BIT-017 Memory step: the RAM and program memory tests shall pass; IBIT shall then
 *      end with PASS. Progress shall be reported in percent.
 * @trace HLR-FCS-065, HLR-FCS-183
 */
void fcs_bit_ibit_step(fcs_lane_t *l)
{
    fcs_p2_t *p2 = &l->p2;
    const msg_fcs_status_t *s = &p2->fcs;
    p2->ibit_timer++;
    if (!s->on_ground || (p2->eng_ok && ((p2->eng.state[0] != (azos_u8)ENG_OFF) ||
                                         (p2->eng.state[1] != (azos_u8)ENG_OFF)))) {
        ibit_end(l, false);
    } else if (p2->ibit_step == IB_PRESSURE) {
        azos_f32 hyd = (s->hyd[0] > s->hyd[1]) ? s->hyd[0] : s->hyd[1];
        p2->ibit_progress = 5u;
        if (hyd >= IBIT_PRESS_BAR) {
            p2->ibit_step = IB_STROKE;
            p2->ibit_timer = 0u;
            p2->ibit_drive = true;
        } else if (p2->ibit_timer > IBIT_PRESS_FRAMES) {
            ibit_end(l, false);
        } else {
            /* pressurising */
        }
    } else if (p2->ibit_step == IB_STROKE) {
        azos_u16 slot = (azos_u16)((p2->ibit_timer - 1u) / IBIT_STROKE_FRAMES);
        azos_u16 total = (azos_u16)(HAL_ACTS * 3u);
        if (slot >= total) {
            p2->ibit_step = IB_CHANNELS;
            p2->ibit_timer = 0u;
        } else {
            azos_u8 act = (azos_u8)(slot / 3u);
            azos_f32 cmd = k_stroke[slot % 3u];
            (void)memset(p2->ibit_cmd, 0, sizeof(p2->ibit_cmd));
            p2->ibit_cmd[act] = cmd;
            p2->ibit_progress = (azos_u8)(10u + ((70u * slot) / total));
            if ((((p2->ibit_timer) % IBIT_STROKE_FRAMES) == 0u) &&
                (!s->lvdt_ok || (fcs_absf(s->act_pos[act] - cmd) > IBIT_STROKE_TOL))) {
                ibit_end(l, false);
            }
        }
    } else if (p2->ibit_step == IB_CHANNELS) {
        ibit_channels(l);
    } else if (p2->ibit_step == IB_ENGAGE) {
        hal_act_fb_t fb;
        azos_bool rd = (l->hal->ops->act_fb_read(l->hal->ctx, &fb) == HAL_OK);
        p2->ibit_progress = 85u;
        p2->ibit_disengage = (p2->ibit_timer <= IBIT_OPEN_FRAMES);
        if ((p2->ibit_timer == IBIT_OPEN_FRAMES) && (!rd || fb.engaged)) {
            ibit_end(l, false);
        } else if (p2->ibit_timer == IBIT_CLOSED_FRAMES) {
            if (!rd || !fb.engaged) {
                ibit_end(l, false);
            } else {
                p2->ibit_step = IB_MEMORY;
                p2->ibit_timer = 0u;
            }
        } else {
            /* waiting */
        }
    } else {
        p2->ibit_progress = 95u;
        if (ram_test(l) && rom_test(l)) {
            p2->ibit_step = IB_DONE;
            ibit_end(l, true);
        } else {
            ibit_end(l, false);
        }
    }
}

/**
 * @brief BIT and maintenance process (160 Hz, every minor frame).
 *
 * @llr LLR-FCS-BIT-018 The process shall count the frames since start and read the FCS status
 *      port.
 * @llr LLR-FCS-BIT-019 For each new FCS status (new counter): FCC RESET pressed shall add one
 *      to the reset count once the power-up BIT has ended; IBIT pressed shall request the
 *      initiated BIT.
 * @llr LLR-FCS-BIT-020 The process shall run the power-up BIT while it runs, then the
 *      maintenance logic, then the initiated BIT while it runs.
 * @llr LLR-FCS-BIT-022 A fresh FCS status with the MASTER WARNING or MASTER CAUTION button
 *      pressed shall request the acknowledgement of the warnings or of the cautions.
 * @llr LLR-FCS-BIT-021 The process shall publish to P0 the power-up BIT status, maintenance
 *      mode, the servo drive of rigging or IBIT, the auxiliary pump (IBIT or rigging), the reset
 *      count and the IBIT engage-relay test; and to P1 the engine start inhibit (maintenance
 *      mode or IBIT running).
 * @llr LLR-FCS-BIT-603 The process shall publish to P0 the lane whose MCE channels alone are
 *      to be engaged in the IBIT channel test, FCS_ACT_SOLO_NONE otherwise.
 * @trace HLR-FCS-018, HLR-FCS-060, HLR-FCS-065, HLR-FCS-074, HLR-FCS-080, HLR-FCS-081, HLR-FCS-183
 */
void fcs_proc_bit(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_p2_t *p2 = &l->p2;
    msg_health_to_fcs_t h;
    msg_health_to_eng_t e;
    azos_u8 a;

    p2->uptime_frames++;
    p2->fcs_ok = (azos_sampling_read(l->os, PORT_FCS_STATUS, &p2->fcs, (azos_u16)sizeof(p2->fcs),
                                     NULL, NULL) == AZOS_OK);
    if (p2->fcs_ok && (p2->fcs.seq != p2->status_seq)) {
        p2->status_seq = p2->fcs.seq;
        if (((p2->fcs.buttons & HAL_BTN_FCC_RESET) != 0u) &&
            ((p2->pbit == BIT_PASS) || (p2->pbit == BIT_FAIL))) {
            p2->reset_count++;
        }
        if ((p2->fcs.buttons & HAL_BTN_IBIT) != 0u) {
            fcs_bit_ibit_start(l);
        }
        if ((p2->fcs.buttons & HAL_BTN_MW_ACK) != 0u) {
            p2->ack_warn = true;
        }
        if ((p2->fcs.buttons & HAL_BTN_MC_ACK) != 0u) {
            p2->ack_caut = true;
        }
    }
    if (p2->pbit == BIT_RUNNING) {
        fcs_bit_pbit_step(l);
    }
    fcs_maint_step(l);
    if (p2->ibit == BIT_RUNNING) {
        fcs_bit_ibit_step(l);
    }

    (void)memset(&h, 0, sizeof(h));
    h.pbit = (azos_u8)p2->pbit;
    h.maint_active = p2->maint;
    h.rig_active = p2->rig_active || p2->ibit_drive;
    h.act_solo = ((p2->ibit == BIT_RUNNING) && (p2->ibit_step == IB_CHANNELS)) ? p2->ibit_solo : FCS_ACT_SOLO_NONE;
    for (a = 0u; a < HAL_ACTS; a++) {
        if (p2->ibit_drive) {
            h.rig[a] = p2->ibit_cmd[a];
        } else if (p2->rig_active && (a == p2->rig_act)) {
            h.rig[a] = p2->rig_pos;
        } else {
            h.rig[a] = 0.0f;
        }
    }
    h.aux_pump = (p2->ibit == BIT_RUNNING) || p2->rig_active;
    h.reset_count = p2->reset_count;
    h.force_disengage = p2->ibit_disengage;
    (void)azos_sampling_write(l->os, PORT_HEALTH_TO_FCS, &h, (azos_u16)sizeof(h));

    (void)memset(&e, 0, sizeof(e));
    e.inhibit_start = p2->maint || (p2->ibit == BIT_RUNNING);
    (void)azos_sampling_write(l->os, PORT_HEALTH_TO_ENG, &e, (azos_u16)sizeof(e));
}
