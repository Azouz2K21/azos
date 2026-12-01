/**
 * @file azos_ports.c
 * @brief AZOS sampling and queuing ports.
 *
 * Each message slot in the pool is a 16-bit length followed by msg_size bytes.
 */
#include <string.h>

#include "azos/azos.h"
#include "azos_internal.h"

/** Bytes of the length field that precedes each message slot. */
#define SLOT_HEADER 2u

/**
 * @brief Bytes of one message slot of a port.
 *
 * @llr LLR-AZOS-PRT-001 A message slot shall occupy the message size plus two bytes for the
 *      message length.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static uint32_t slot_size(const azos_port_cfg_t *p)
{
    return (uint32_t)p->msg_size + SLOT_HEADER;
}

/**
 * @brief Pool bytes needed by all ports of a configuration.
 *
 * @llr LLR-AZOS-PRT-002 A sampling port shall use one slot and a queuing port depth slots.
 * @trace HLR-AZOS-009, HLR-AZOS-010, HLR-AZOS-018
 */
uint32_t azos_ports_pool_size(const azos_config_t *cfg)
{
    uint32_t total = 0u;
    uint8_t i;
    for (i = 0u; i < cfg->n_ports; i++) {
        const azos_port_cfg_t *p = &cfg->ports[i];
        uint32_t slots = (p->kind == AZOS_PORT_QUEUING) ? (uint32_t)p->depth : 1u;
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
    uint32_t offset = 0u;
    uint8_t i;
    for (i = 0u; i < os->cfg->n_ports; i++) {
        const azos_port_cfg_t *p = &os->cfg->ports[i];
        uint32_t slots = (p->kind == AZOS_PORT_QUEUING) ? (uint32_t)p->depth : 1u;
        os->ports[i].offset = (uint16_t)offset;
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
static uint8_t *slot_ptr(azos_t *os, uint8_t port, uint32_t slot)
{
    const azos_port_cfg_t *p = &os->cfg->ports[port];
    return &os->pool[(uint32_t)os->ports[port].offset + (slot * slot_size(p))];
}

/**
 * @brief Store a message in a slot.
 *
 * @llr LLR-AZOS-PRT-005 Storing a message shall write its length (low byte first) and copy
 *      its bytes into the slot.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static void slot_store(uint8_t *slot, const void *msg, uint16_t len)
{
    slot[0] = (uint8_t)(len & 0xFFu);
    slot[1] = (uint8_t)(len >> 8u);
    (void)memcpy(&slot[SLOT_HEADER], msg, len);
}

/**
 * @brief Length of the message held in a slot.
 *
 * @llr LLR-AZOS-PRT-006 The length of a stored message shall be read from the slot's first two
 *      bytes, low byte first.
 * @trace HLR-AZOS-009, HLR-AZOS-010
 */
static uint16_t slot_len(const uint8_t *slot)
{
    return (uint16_t)((uint16_t)slot[0] | (uint16_t)((uint16_t)slot[1] << 8u));
}

/**
 * @brief Check a port access and report a violation.
 *
 * @llr LLR-AZOS-PRT-007 A port service shall return AZOS_E_PARAM when the instance is NULL or
 *      uninitialised, the index is invalid, the port is of the other kind, or a buffer
 *      pointer is NULL.
 * @llr LLR-AZOS-PRT-008 A write or send shall be allowed only from the port's source
 *      partition and a read or receive only from its destination partition; otherwise the
 *      service shall report AZOS_ERR_ACCESS (detail: port index) and return AZOS_E_ACCESS.
 * @trace HLR-AZOS-011
 */
static azos_status_t check_access(azos_t *os, uint8_t port, azos_port_kind_t kind,
                                  const void *buf, bool writing)
{
    azos_status_t st = AZOS_OK;
    if ((os == NULL) || (os->cfg == NULL) || (buf == NULL) || (port >= os->cfg->n_ports)) {
        st = AZOS_E_PARAM;
    } else if (os->cfg->ports[port].kind != kind) {
        st = AZOS_E_PARAM;
    } else {
        const azos_port_cfg_t *p = &os->cfg->ports[port];
        uint8_t owner = writing ? p->src_partition : p->dst_partition;
        if (os->current_partition != owner) {
            st = AZOS_E_ACCESS;
            if (os->state == AZOS_STATE_RUNNING) {
                azos_hm_raise(os, AZOS_ERR_ACCESS, os->current_partition, os->current_process,
                              (uint32_t)port);
            }
        }
    }
    return st;
}

/**
 * @brief Check the output buffers of a read or receive service.
 *
 * @llr LLR-AZOS-PRT-422 The output check of a read or receive service shall pass when the
 *      service buffer check (LLR-AZOS-MEM-008) allows the caller write access to the buffer
 *      (when its size is not zero) and to each length or age output given.
 * @trace HLR-AZOS-037
 */
static bool outputs_ok(azos_t *os, void *buf, uint16_t size, uint16_t *len, uint32_t *age_us)
{
    bool ok = (size == 0u) || azos_mem_buffer_ok(os, buf, size, true);
    if (ok && (len != NULL)) {
        ok = azos_mem_buffer_ok(os, len, (uint32_t)sizeof(*len), true);
    }
    if (ok && (age_us != NULL)) {
        ok = azos_mem_buffer_ok(os, age_us, (uint32_t)sizeof(*age_us), true);
    }
    return ok;
}

/**
 * @brief Write the latest message of a sampling port.
 *
 * @llr LLR-AZOS-PRT-009 azos_sampling_write shall return AZOS_E_SIZE for a length of zero or
 *      above the port's message size.
 * @llr LLR-AZOS-PRT-419 azos_sampling_write shall return AZOS_E_ACCESS when the service buffer
 *      check (LLR-AZOS-MEM-008) refuses the caller read access to the message.
 * @llr LLR-AZOS-PRT-010 azos_sampling_write shall replace the held message with the new one,
 *      inside a critical section, and record the current time and that a message is held.
 * @trace HLR-AZOS-009, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_sampling_write(azos_t *os, uint8_t port, const void *msg, uint16_t len)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_SAMPLING, msg, true);
    if (st == AZOS_OK) {
        if ((len == 0u) || (len > os->cfg->ports[port].msg_size)) {
            st = AZOS_E_SIZE;
        } else if (!azos_mem_buffer_ok(os, msg, len, false)) {
            st = AZOS_E_ACCESS;
        } else {
            uint32_t key = 0u;
            if (os->port->crit_enter != NULL) {
                key = os->port->crit_enter(os->port->ctx);
            }
            slot_store(slot_ptr(os, port, 0u), msg, len);
            os->ports[port].len = len;
            os->ports[port].stamp_us = (uint32_t)azos_time_us(os);
            os->ports[port].written = true;
            os->ports[port].writes++;
            if (os->port->crit_exit != NULL) {
                os->port->crit_exit(os->port->ctx, key);
            }
        }
    }
    return st;
}

/**
 * @brief Read the latest message of a sampling port.
 *
 * @llr LLR-AZOS-PRT-011 azos_sampling_read shall return AZOS_E_EMPTY when no message has been
 *      written and AZOS_E_SIZE when the buffer is smaller than the held message.
 * @llr LLR-AZOS-PRT-012 azos_sampling_read shall copy the held message and give its length and
 *      age; it shall return AZOS_E_STALE when the age exceeds the port's refresh period and
 *      AZOS_OK otherwise.
 * @llr LLR-AZOS-PRT-420 Before any other check of the message, azos_sampling_read shall return
 *      AZOS_E_ACCESS when the output check (LLR-AZOS-PRT-422) of the buffer, length and age
 *      fails.
 * @trace HLR-AZOS-009, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_sampling_read(azos_t *os, uint8_t port, void *buf, uint16_t size,
                                 uint16_t *len, uint32_t *age_us)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_SAMPLING, buf, false);
    if ((st == AZOS_OK) && !outputs_ok(os, buf, size, len, age_us)) {
        st = AZOS_E_ACCESS;
    }
    if (st == AZOS_OK) {
        const azos_port_state_t *ps = &os->ports[port];
        if (!ps->written) {
            st = AZOS_E_EMPTY;
        } else if (size < ps->len) {
            st = AZOS_E_SIZE;
        } else {
            uint32_t age = (uint32_t)azos_time_us(os) - ps->stamp_us;
            (void)memcpy(buf, &slot_ptr(os, port, 0u)[SLOT_HEADER], ps->len);
            if (len != NULL) {
                *len = ps->len;
            }
            if (age_us != NULL) {
                *age_us = age;
            }
            if (age > os->cfg->ports[port].refresh_us) {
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
 *      above the port's message size.
 * @llr LLR-AZOS-PRT-014 When the queue holds depth messages, azos_queuing_send shall discard
 *      the new message, count an overflow, report AZOS_ERR_PORT_OVERFLOW (detail: port index)
 *      and return AZOS_E_FULL.
 * @llr LLR-AZOS-PRT-015 Otherwise azos_queuing_send shall store the message after the newest
 *      one, inside a critical section.
 * @llr LLR-AZOS-PRT-421 After the size check, azos_queuing_send shall return AZOS_E_ACCESS when
 *      the service buffer check refuses the caller read access to the message.
 * @trace HLR-AZOS-010, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_queuing_send(azos_t *os, uint8_t port, const void *msg, uint16_t len)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_QUEUING, msg, true);
    if (st == AZOS_OK) {
        azos_port_state_t *ps = &os->ports[port];
        const azos_port_cfg_t *p = &os->cfg->ports[port];
        if ((len == 0u) || (len > p->msg_size)) {
            st = AZOS_E_SIZE;
        } else if (!azos_mem_buffer_ok(os, msg, len, false)) {
            st = AZOS_E_ACCESS;
        } else if (ps->count >= p->depth) {
            ps->overflows++;
            st = AZOS_E_FULL;
            azos_hm_raise(os, AZOS_ERR_PORT_OVERFLOW, os->current_partition, os->current_process,
                          (uint32_t)port);
        } else {
            uint32_t key = 0u;
            uint32_t slot = ((uint32_t)ps->head + (uint32_t)ps->count) % (uint32_t)p->depth;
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
 *      message.
 * @llr LLR-AZOS-PRT-017 Otherwise azos_queuing_receive shall copy the oldest message, give its
 *      length and remove it from the queue, inside a critical section.
 * @llr LLR-AZOS-PRT-423 Before any other check of the queue, azos_queuing_receive shall return
 *      AZOS_E_ACCESS when the output check (LLR-AZOS-PRT-422) of the buffer and length fails.
 * @trace HLR-AZOS-010, HLR-AZOS-011, HLR-AZOS-037
 */
azos_status_t azos_queuing_receive(azos_t *os, uint8_t port, void *buf, uint16_t size,
                                   uint16_t *len)
{
    azos_status_t st = check_access(os, port, AZOS_PORT_QUEUING, buf, false);
    if ((st == AZOS_OK) && !outputs_ok(os, buf, size, len, NULL)) {
        st = AZOS_E_ACCESS;
    }
    if (st == AZOS_OK) {
        azos_port_state_t *ps = &os->ports[port];
        const azos_port_cfg_t *p = &os->cfg->ports[port];
        if (ps->count == 0u) {
            st = AZOS_E_EMPTY;
        } else {
            const uint8_t *slot = slot_ptr(os, port, ps->head);
            uint16_t n = slot_len(slot);
            if (size < n) {
                st = AZOS_E_SIZE;
            } else {
                uint32_t key = 0u;
                if (os->port->crit_enter != NULL) {
                    key = os->port->crit_enter(os->port->ctx);
                }
                (void)memcpy(buf, &slot[SLOT_HEADER], n);
                ps->head = (uint16_t)(((uint32_t)ps->head + 1u) % (uint32_t)p->depth);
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
uint16_t azos_queuing_count(const azos_t *os, uint8_t port)
{
    uint16_t n = 0u;
    if ((os != NULL) && (os->cfg != NULL) && (port < os->cfg->n_ports) &&
        (os->cfg->ports[port].kind == AZOS_PORT_QUEUING)) {
        n = os->ports[port].count;
    }
    return n;
}
