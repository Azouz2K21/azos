/**
 * @file buses.h
 * @brief Avionics bus models of the simulator: the hardware between the lanes and their
 *        sensors, actuators, engines and each other (docs/icd/avionics-buses.md).
 *
 * Every step the world calls buses_lane_pre() for each running lane before its AZOS tick: it
 * sets the lane's timer, lets the sensor LRUs put their ARINC 429 words on the lines, delivers
 * the words and CAN frames whose transmission has ended into the receivers, and sets the
 * discrete inputs and the rotor speed capture. SPI and I2C devices answer synchronously while
 * the lane runs. After all lanes have ticked, buses_step() runs the two CAN buses of each lane
 * (arbitration, bit timing, errors; CAN-A with the lane's channel of each actuator MCE, CAN-B with
 * the EIU, DMU, FQU and MDL nodes), the CCDL link and the FCC ARINC 429 output. The servo commands
 * go to the MCE firmware of sim/actuator.c, which sends its status frames back; the EIU model
 * writes the engine commands it accepts into the lane's eng_cmd register and the MCE bus
 * interfaces the servo engage interlock into act_cmd, which the backplane then uses.
 *
 * Fault injection: `bus <bus> <lane> <fault> [value]` (see buses_command()).
 */
#ifndef SIM_BUSES_H
#define SIM_BUSES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bus_types.h"

/** Power-up of the simulator: no faults, no monitor watcher. */
void buses_init(sim_buses_t *b, void *world);
/** Simulator restart (reset, start condition, scenario): remove every bus fault. */
void buses_restart(sim_buses_t *b);
/** Power-on reset of a lane: device state cleared, transfer functions bound to its registers. */
void buses_lane_boot(void *world, uint8_t lane);
/** Before a lane's tick: timer, sensor transmissions, deliveries, discretes. */
void buses_lane_pre(void *world, uint8_t lane);
/** After all lanes' ticks: CAN buses, CCDL link, ARINC 429 output, node commands. */
void buses_step(void *world);
/** True while both engine interface units accept this lane's engine commands. */
bool buses_eiu_channel_ok(const void *world, uint8_t lane);
/**
 * Execute a `bus` command (tok[0] == "bus"): `bus <bus> <lane> <fault> [value]`,
 * `bus <bus> <lane> none`, `bus clear`, `bus watch <lane>|off`. False when not understood.
 */
bool buses_command(void *world, char **tok, int n);
/** Remove every bus fault (no event). */
void buses_fault_clear(sim_buses_t *b);
/** Injected bus faults as text, one per call: false when index i is past the last. */
bool buses_fault_text(const sim_buses_t *b, uint32_t i, char *buf, size_t size);
/** Bus names (BUS_* order) and fault names (BF_* order). */
extern const char *const buses_bus_names[BUS_N];
extern const char *const buses_fault_names[BF_N];

/* Device models (dev_*.c), called by buses.c. */
void dev_a429_pre(void *world, uint8_t lane);
void dev_a429_out(void *world, uint8_t lane);
void dev_a429_prime(void *world, uint8_t lane);
void dev_can_pre(void *world, uint8_t lane);
void dev_can_step(void *world, uint8_t lane);
void dev_can_boot(void *world, uint8_t lane);
/** An engine control unit channel's status payload (already protected) onto a lane's engine bus. */
void dev_can_ecu_send(void *world, uint8_t lane, uint8_t def, uint8_t inst, const uint8_t *data);
void dev_ccdl_step(void *world);
bool dev_spi_xfer(void *dev, uint8_t cs, const uint8_t *tx, uint8_t *rx, uint16_t len);
bool dev_i2c_xfer(void *dev, hal_i2c_msg_t *msgs, uint8_t n);

/* Helpers shared by the device models (buses.c). */
/** True when a command received at at_us (end of frame, possibly later in this step) is not older
 *  than the node command timeout at now_us. */
bool dev_cmd_fresh(uint64_t now_us, uint64_t at_us);
double dev_rand(sim_buses_t *b);
bool dev_hit(sim_buses_t *b, double p);
uint32_t dev_flip_bits(sim_buses_t *b, double ber, uint8_t *data, uint32_t nbits);
void dev_stat(dev_lane_t *d, uint8_t bus, uint32_t bits, bool err);
void busmon_add(sim_buses_t *b, uint64_t t_us, uint8_t lane, uint8_t bus, uint32_t id, const uint8_t *data,
                uint8_t len, bool err);

#endif /* SIM_BUSES_H */
