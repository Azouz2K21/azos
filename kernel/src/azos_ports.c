/**
 * @file azos_ports.c
 * @brief AZOS sampling and queuing ports.
 *
 * Each message slot in the pool is a 16-bit length followed by msg_size bytes.
 */
#include <string.h>

#include "azos/azos.h"
#include "azos_internal.h"

#define AZOS_FILE_ID AZOS_FILE_KERNEL_PORTS

/**
 * @brief Bytes of one message slot of a port.
 *
 * @llr LLR-AZOS-PRT-001 A message slot shall occupy the message size plus two bytes for the
 *      message length.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static azos_u32 slot_size(const azos_port_cfg_t *p)
{
    return (azos_u32)p->msg_size + AZOS_PORT_SLOT_HEADER;
}

/**
 * @brief Pool bytes needed by all ports of a configuration.
 *
 * @llr LLR-AZOS-PRT-002 A sampling port shall use one slot and a queuing port depth slots.
 * @trace HLR-AZOS-009, HLR-AZOS-010, HLR-AZOS-018
 */
azos_u32 azos_ports_pool_size(const azos_config_t *cfg)
{
    azos_u32 total = 0u;
    azos_u8 i;
    for (i = 0u; i < cfg->n_ports; i++) {
        const azos_port_cfg_t *p = &cfg->ports[i];
        azos_u32 slots = (p->kind == AZOS_PORT_QUEUING) ? (azos_u32)p->depth : 1u;
        total += slots * slot_size(p);
    }
    return total;
}

/**
 * @brief Assign each port its buffer in the pool.
 *
 * @llr LLR-AZOS-PRT-003 Port buffers shall be laid out in the pool in port-table order without
 *      overlap.
 * @trace HLR-AZOS-009, HLR-AZOS-010, HLR-AZOS-018
 */
void azos_ports_layout(azos_t *os)
{
    azos_u32 offset = 0u;
    azos_u8 i;
    for (i = 0u; i < os->cfg->n_ports; i++) {
        const azos_port_cfg_t *p = &os->cfg->ports[i];
        azos_u32 slots = (p->kind == AZOS_PORT_QUEUING) ? (azos_u32)p->depth : 1u;
        os->ports[i].offset = (azos_u16)offset;
        offset += slots * slot_size(p);
    }
}

/**
 * @brief Address of a message slot.
 *
 * @llr LLR-AZOS-PRT-004 The address of slot s of a port shall be the port's offset plus s
 *      times the slot size.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static azos_u8 *slot_ptr(azos_t *os, azos_u8 port, azos_u32 slot)
{
    const azos_port_cfg_t *p = &os->cfg->ports[port];
    return &os->pool[(azos_u32)os->ports[port].offset + (slot * slot_size(p))];
}

/**
 * @brief Store a message in a slot.
 *
 * @llr LLR-AZOS-PRT-005 Storing a message shall write its length (low byte first) and copy
 *      its bytes into the slot.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static void slot_store(azos_u8 *slot, const void *msg, azos_u16 len)
{
    azos_store_le16(slot, len);
    (void)memcpy(&slot[AZOS_PORT_SLOT_HEADER], msg, len);
}

/**
 * @brief Length of the message held in a slot.
 *
 * @llr LLR-AZOS-PRT-006 The length of a stored message shall be read from the slot's first two
 *      bytes, low byte first.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static azos_u16 slot_len(const azos_u8 *slot)
{
    return azos_load_le16(slot);
}

/**
 * @brief Check a port access and report a violation.
 *
 * @llr LLR-AZOS-PRT-007 A port service shall return AZOS_E_PARAM when the instance is NULL or
 *      uninitialised, the index is invalid or a buffer pointer is NULL, recording fault
 *      AZOS_FLT_PORT_PARAM, or when the port is of the other kind, recording fault
 *      AZOS_FLT_PORT_KIND (detail of both: port index).
 * @llr LLR-AZOS-PRT-008 A write or send shall be allowed only from the port's source
 *      partition and a read or receive only from its destination partition; otherwise the
 *      service shall report AZOS_ERR_ACCESS (fault AZOS_FLT_PORT_ACCESS, detail: port index)
 *      while the instance is RUNNING, record fault AZOS_FLT_PORT_ACCESS in any other state, and
 *      return AZOS_E_ACCESS.
 * @trace HLR-AZOS-011
 */
static azos_status_t check_access(azos_t *os, azos_u8 port, azos_port_kind_t kind,
                                  const void *buf, azos_bool writing)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (buf == NULL) || (port >= os->cfg->n_ports)) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_PARAM, (azos_s32)port);
        st = AZOS_E_PARAM;
    } else if (os->cfg->ports[port].kind != kind) {
        (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_KIND, (azos_s32)port);
        st = AZOS_E_PARAM;
    } else {
        const azos_port_cfg_t *p = &os->cfg->ports[port];
        azos_u8 owner = writing ? p->src_partition : p->dst_partition;
        if (os->current_partition != owner) {
            if (os->state == AZOS_STATE_RUNNING) {
                AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_PORT_ACCESS, AZOS_ERR_ACCESS,
                              os->current_partition, os->current_process,
                              (azos_u32)port);
            } else {
                (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_ACCESS, (azos_s32)port);
            }
            st = AZOS_E_ACCESS;
        }
    }
    return st;
}

/**
 * @brief Check the output buffers of a read or receive service.
 *
 * @llr LLR-AZOS-PRT-422 The output check of a read or receive service shall return AZOS_OK when
 *      the service buffer check (LLR-AZOS-MEM-008) allows the caller write access to the buffer
 *      (when its size is not zero) and to each length or age output given, checked in this
 *      order, and otherwise the result of the first check that refuses.
 * @trace HLR-AZOS-037
 */
static azos_status_t outputs_check(azos_t *os, void *buf, azos_u16 size, azos_u16 *len,
                                   azos_u32 *age_us)
{
    azos_status_t st = AZOS_OK;
    if (size != 0u) {
        st = azos_mem_buffer_check(os, buf, size, AZOS_TRUE);
    }
    if ((st == AZOS_OK) && (len != NULL)) {
        st = azos_mem_buffer_check(os, len, (azos_u32)sizeof(*len), AZOS_TRUE);
    }
    if ((st == AZOS_OK) && (age_us != NULL)) {
        st = azos_mem_buffer_check(os, age_us, (azos_u32)sizeof(*age_us), AZOS_TRUE);
    }
    return st;
}

/**
 * @brief Write the latest message of a sampling port.
 *
 * @llr LLR-AZOS-PRT-009 azos_sampling_write shall return AZOS_E_SIZE for a length of zero or
 *      above the port's message size, recording fault AZOS_FLT_PORT_WRITE_SIZE (detail: the
 *      length).
 * @llr LLR-AZOS-PRT-419 azos_sampling_write shall return AZOS_E_ACCESS when the service buffer
 *      check (LLR-AZOS-MEM-008) refuses the caller read access to the message.
 * @llr LLR-AZOS-PRT-010 azos_sampling_write shall replace the held message with the new one,
 *      inside a critical section, and record the current time and that a message is held.
 * @trace HLR-AZOS-009, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_sampling_write(azos_t *os, azos_u8 port, const void *msg, azos_u16 len)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_SAMPLING, msg, AZOS_TRUE);
    if (st == AZOS_OK) {
        if ((len == 0u) || (len > os->cfg->ports[port].msg_size)) {
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_WRITE_SIZE, (azos_s32)len);
            st = AZOS_E_SIZE;
        } else {
            st = azos_mem_buffer_check(os, msg, len, AZOS_FALSE);
        }
    }
    if (st == AZOS_OK) {
        azos_u32 key = 0u;
        if (os->port->crit_enter != NULL) {
            key = os->port->crit_enter(os->port->ctx);
        }
        slot_store(slot_ptr(os, port, 0u), msg, len);
        os->ports[port].len = len;
        os->ports[port].stamp_us = (azos_u32)azos_time_us(os);
        os->ports[port].written = AZOS_TRUE;
        os->ports[port].writes++;
        if (os->port->crit_exit != NULL) {
            os->port->crit_exit(os->port->ctx, key);
        }
    }
    return st;
}

/**
 * @brief Read the latest message of a sampling port.
 *
 * @llr LLR-AZOS-PRT-011 azos_sampling_read shall return AZOS_E_EMPTY when no message has been
 *      written and AZOS_E_SIZE when the buffer is smaller than the held message, recording fault
 *      AZOS_FLT_PORT_READ_SIZE (detail: the message length).
 * @llr LLR-AZOS-PRT-012 azos_sampling_read shall copy the held message and give its length and
 *      age; it shall return AZOS_E_STALE when the age exceeds the port's refresh period,
 *      recording fault AZOS_FLT_PORT_STALE (detail: port index), and AZOS_OK otherwise.
 * @llr LLR-AZOS-PRT-420 Before any other check of the message, azos_sampling_read shall return
 *      AZOS_E_ACCESS when the output check (LLR-AZOS-PRT-422) of the buffer, length and age
 *      fails.
 * @trace HLR-AZOS-009, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_sampling_read(azos_t *os, azos_u8 port, void *buf, azos_u16 size,
                                 azos_u16 *len, azos_u32 *age_us)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_SAMPLING, buf, AZOS_FALSE);
    if (st == AZOS_OK) {
        st = outputs_check(os, buf, size, len, age_us);
    }
    if (st == AZOS_OK) {
        const azos_port_state_t *ps = &os->ports[port];
        if (!ps->written) {
            st = AZOS_E_EMPTY;
        } else if (size < ps->len) {
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_READ_SIZE, (azos_s32)ps->len);
            st = AZOS_E_SIZE;
        } else {
            azos_u32 age = (azos_u32)azos_time_us(os) - ps->stamp_us;
            (void)memcpy(buf, &slot_ptr(os, port, 0u)[AZOS_PORT_SLOT_HEADER], ps->len);
            if (len != NULL) {
                *len = ps->len;
            }
            if (age_us != NULL) {
                *age_us = age;
            }
            if (age > os->cfg->ports[port].refresh_us) {
                (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_STALE, (azos_s32)port);
                st = AZOS_E_STALE;
            }
        }
    }
    return st;
}

/**
 * @brief Append a message to a queuing port.
 *
 * @llr LLR-AZOS-PRT-013 azos_queuing_send shall return AZOS_E_SIZE for a length of zero or
 *      above the port's message size, recording fault AZOS_FLT_PORT_SEND_SIZE (detail: the
 *      length).
 * @llr LLR-AZOS-PRT-014 When the queue holds depth messages, azos_queuing_send shall discard
 *      the new message, count an overflow, report AZOS_ERR_PORT_OVERFLOW (fault
 *      AZOS_FLT_PORT_OVERFLOW, detail: port index) and return AZOS_E_FULL.
 * @llr LLR-AZOS-PRT-015 Otherwise azos_queuing_send shall store the message after the newest
 *      one, inside a critical section.
 * @llr LLR-AZOS-PRT-421 After the size check, azos_queuing_send shall return AZOS_E_ACCESS when
 *      the service buffer check refuses the caller read access to the message.
 * @trace HLR-AZOS-010, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_queuing_send(azos_t *os, azos_u8 port, const void *msg, azos_u16 len)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_QUEUING, msg, AZOS_TRUE);
    if (st == AZOS_OK) {
        if ((len == 0u) || (len > os->cfg->ports[port].msg_size)) {
            (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_SEND_SIZE, (azos_s32)len);
            st = AZOS_E_SIZE;
        } else {
            st = azos_mem_buffer_check(os, msg, len, AZOS_FALSE);
        }
    }
    if (st == AZOS_OK) {
        azos_port_state_t *ps = &os->ports[port];
        const azos_port_cfg_t *p = &os->cfg->ports[port];
        if (ps->count >= p->depth) {
            ps->overflows++;
            AZOS_HM_RAISE(os, (azos_u16)AZOS_FLT_PORT_OVERFLOW, AZOS_ERR_PORT_OVERFLOW,
                          os->current_partition, os->current_process,
                          (azos_u32)port);
            st = AZOS_E_FULL; /* rules: allow FAULT -- AZOS_HM_RAISE above records it */
        } else {
            azos_u32 key = 0u;
            azos_u32 slot = ((azos_u32)ps->head + (azos_u32)ps->count) % (azos_u32)p->depth;
            if (os->port->crit_enter != NULL) {
                key = os->port->crit_enter(os->port->ctx);
            }
            slot_store(slot_ptr(os, port, slot), msg, len);
            ps->count++;
            ps->writes++;
            if (os->port->crit_exit != NULL) {
                os->port->crit_exit(os->port->ctx, key);
            }
        }
    }
    return st;
}

/**
 * @brief Remove the oldest message of a queuing port.
 *
 * @llr LLR-AZOS-PRT-016 azos_queuing_receive shall return AZOS_E_EMPTY when the queue is empty
 *      and AZOS_E_SIZE (leaving the message queued) when the buffer is smaller than the oldest
 *      message, recording fault AZOS_FLT_PORT_RECEIVE_SIZE (detail: the message length).
 * @llr LLR-AZOS-PRT-017 Otherwise azos_queuing_receive shall copy the oldest message, give its
 *      length and remove it from the queue, inside a critical section.
 * @llr LLR-AZOS-PRT-423 Before any other check of the queue, azos_queuing_receive shall return
 *      AZOS_E_ACCESS when the output check (LLR-AZOS-PRT-422) of the buffer and length fails.
 * @trace HLR-AZOS-010, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_queuing_receive(azos_t *os, azos_u8 port, void *buf, azos_u16 size,
                                   azos_u16 *len)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_QUEUING, buf, AZOS_FALSE);
    if (st == AZOS_OK) {
        st = outputs_check(os, buf, size, len, NULL);
    }
    if (st == AZOS_OK) {
        azos_port_state_t *ps = &os->ports[port];
        const azos_port_cfg_t *p = &os->cfg->ports[port];
        if (ps->count == 0u) {
            st = AZOS_E_EMPTY;
        } else {
            const azos_u8 *slot = slot_ptr(os, port, ps->head);
            azos_u16 n = slot_len(slot);
            if (size < n) {
                (void)AZOS_FAULT(os, (azos_u16)AZOS_FLT_PORT_RECEIVE_SIZE, (azos_s32)n);
                st = AZOS_E_SIZE;
            } else {
                azos_u32 key = 0u;
                if (os->port->crit_enter != NULL) {
                    key = os->port->crit_enter(os->port->ctx);
                }
                (void)memcpy(buf, &slot[AZOS_PORT_SLOT_HEADER], n);
                ps->head = (azos_u16)(((azos_u32)ps->head + 1u) % (azos_u32)p->depth);
                ps->count--;
                if (os->port->crit_exit != NULL) {
                    os->port->crit_exit(os->port->ctx, key);
                }
                if (len != NULL) {
                    *len = n;
                }
            }
        }
    }
    return st;
}

/**
 * @brief Messages held by a queuing port.
 *
 * @llr LLR-AZOS-PRT-018 azos_queuing_count shall return the number of messages held, or zero
 *      for a NULL instance, an invalid index or a sampling port.
 * @trace HLR-AZOS-010
 */
azos_u16 azos_queuing_count(const azos_t *os, azos_u8 port)
{
    azos_u16 n = 0u;
    if ((os != NULL) && (os->cfg != NULL) && (port < os->cfg->n_ports) &&
        (os->cfg->ports[port].kind == AZOS_PORT_QUEUING)) {
        n = os->ports[port].count;
    }
    return n;
}
