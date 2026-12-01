/**
 * @file fcs_io.c
 * @brief Partition P3: display data bus telemetry and the maintenance port.
 */
#include <string.h>

#include "fcs_internal.h"

/** Maintenance replies forwarded per frame. */
#define MAINT_LINES_PER_FRAME 8u

/**
 * @brief Initialise partition P3.
 *
 * @llr LLR-FCS-IO-001 The P3 initialisation shall clear the P3 data.
 * @trace HLR-FCS-090
 */
void fcs_p3_init(void *arg, azos_start_t start)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    (void)start;
    (void)memset(&l->p3, 0, sizeof(l->p3));
}

/**
 * @brief Telemetry process (80 Hz, alternate minor frames).
 *
 * @llr LLR-FCS-IO-002 The telemetry process shall read the P0, P1 and P2 telemetry ports,
 *      keeping the last accepted message of each.
 * @llr LLR-FCS-IO-003 It shall complete the bus frame with the marker, a frame counter, the
 *      lane, the AZOS processor load (last and largest), the control-law process execution
 *      time (last and largest), the total budget overruns and the AZOS event count, and send it
 *      on the display data bus.
 * @trace HLR-FCS-090, HLR-AZOS-012
 */
void fcs_proc_telemetry(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    fcs_bus_msg_t *b = &l->p3.bus;
    azos_process_stats_t st;
    azos_u32 over = 0u;
    azos_u8 i;

    (void)azos_sampling_read(l->os, PORT_TLM_FCS, &b->fcs, (azos_u16)sizeof(b->fcs), NULL, NULL);
    (void)azos_sampling_read(l->os, PORT_TLM_ENG, &b->eng, (azos_u16)sizeof(b->eng), NULL, NULL);
    (void)azos_sampling_read(l->os, PORT_TLM_HEALTH, &b->health, (azos_u16)sizeof(b->health), NULL, NULL);
    l->p3.seq++;
    b->magic = FCS_BUS_MAGIC;
    b->seq = l->p3.seq;
    b->lane = l->lane;
    b->cpu_pct10 = (azos_u16)azos_utilisation_pct10(l->os, false);
    b->cpu_max_pct10 = (azos_u16)azos_utilisation_pct10(l->os, true);
    if (azos_process_stats(l->os, PROC_CLAW, &st) == AZOS_OK) {
        b->claw_us = (azos_u16)((st.last_us > 0xFFFFu) ? 0xFFFFu : st.last_us);
        b->claw_max_us = (azos_u16)((st.max_us > 0xFFFFu) ? 0xFFFFu : st.max_us);
    }
    for (i = 0u; i < PROC_COUNT; i++) {
        if (azos_process_stats(l->os, i, &st) == AZOS_OK) {
            over += st.overruns;
        }
    }
    b->overruns = over;
    b->os_events = azos_log_count(l->os);
    (void)l->hal->ops->bus_send(l->hal->ctx, b, (azos_u16)sizeof(*b));
}

/**
 * @brief Maintenance port process (80 Hz, alternate minor frames).
 *
 * @llr LLR-FCS-IO-004 The maintenance I/O process shall read one line from the maintenance
 *      port and, when one was received, pass it (terminated) to P2 on the request queue.
 * @llr LLR-FCS-IO-005 It shall then send up to MAINT_LINES_PER_FRAME reply lines from the
 *      reply queue on the maintenance port.
 * @trace HLR-FCS-082
 */
void fcs_proc_maint_io(void *arg)
{
    fcs_lane_t *l = (fcs_lane_t *)arg;
    msg_maint_line_t m;
    azos_u16 n;
    azos_u8 k;

    (void)memset(&m, 0, sizeof(m));
    n = l->hal->ops->maint_recv(l->hal->ctx, m.text, (azos_u16)(sizeof(m.text) - 1u));
    if (n > 0u) {
        m.text[(n < sizeof(m.text)) ? n : (sizeof(m.text) - 1u)] = '\0';
        (void)azos_queuing_send(l->os, PORT_MAINT_REQ, &m, (azos_u16)sizeof(m));
    }
    for (k = 0u; k < MAINT_LINES_PER_FRAME; k++) {
        azos_u16 len = 0u;
        if (azos_queuing_receive(l->os, PORT_MAINT_RSP, &m, (azos_u16)sizeof(m), &len) == AZOS_OK) {
            m.text[sizeof(m.text) - 1u] = '\0';
            (void)l->hal->ops->maint_send(l->hal->ctx, m.text, (azos_u16)strlen(m.text));
        }
    }
}
