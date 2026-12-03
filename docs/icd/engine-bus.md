# ICD: engine bus and the engine control units' interfaces

This document defines the interfaces of the engine control units (ECU 1, ECU 2, two channels A and
B each; design: [engine-control-units.md](../design/engine-control-units.md)):

1. the **engine bus** (CAN-E) between each flight control lane and the four ECU channels;
2. the **cross-channel link** inside each unit and the **cross-engine link** between the units;
3. the **hard-wired interfaces** of each channel: engine sensors, collective lever sensor, engine
   switch, weight on wheels, fuel metering unit, discretes.

The same numbers are in `params/hal_bus.ini` (lane side: `BP_*ECU*`, `BP_CAN_E*`) and
`params/ecu.ini` (unit side: `ECU_*`); the unit test `ECU link: lane and unit agree on the engine
bus` checks that both sides encode and decode the same frames.

## 1. Engine bus (CAN-E)

| Item | Value |
| --- | --- |
| Buses | three: CAN-E A, B, C, one per lane (`BP_CAN_E` in the lane's HAL, its third CAN controller) |
| Nodes on each | FCC lane x, ECU 1 channel A, ECU 1 channel B, ECU 2 channel A, ECU 2 channel B |
| Physical | CAN 2.0B, 29-bit identifiers, 500 kbit/s (`BP_CAN_E_BPS`), ARINC 825 |
| Payload protection | as CAN-A and CAN-B ([avionics-buses.md](avionics-buses.md) section 3): byte 0 CRC-8/SAE-J1850 over the data ID and bytes 1..7, byte 1 alive counter 0..14 and four flags, bytes 2-7 three 16-bit big-endian fields |
| Isolation | each ECU channel has three CAN controllers, one per lane's bus; a babbling or failed bus removes one lane's supervision of the units and the units' status in that lane only |

### 1.1 Identifiers

ID = base(FID) + ((DOC + instance) << 2) + lane, as on the lanes' other CAN buses (LCC 2, LCL 1,
PVT 0, RCI = the lane of the bus). The data ID of the end-to-end protection is
(DOC + instance) | lane << 14.

| Sender | FID | Base |
| --- | --- | --- |
| FCC | 27 | `0x08DA0000` |
| ECU | 76 (ATA 76, engine controls) | `0x0A620000` |

Verified vectors (unit test): supervision of engine 2 on lane B → `0x08DA1405`; status 1 of
ECU 2 channel B on lane C → `0x0A62160E`.

### 1.2 Message catalogue

Interval of each message, worst-case response from queueing to complete reception
(non-preemptive fixed priority, all frames fully stuffed: 160 bits each), and load.

| Message | DOC | Inst. | Direction | DLC | Interval | Flags (byte 1, bits 4-7) | Field 0 | Field 1 | Field 2 |
|---|---|---|---|---|---|---|---|---|---|
| Supervision | 0x500 + engine (0 ENG 1, 1 ENG 2) | 2 | FCC → ECU (both channels) | 8 | 6.25 ms | 0x10 valid, 0x20 on ground, 0x40 idle request, 0x80 start inhibit | collective output uint16, 1/65535 (0..1) | NR reference uint16, 0.01 % | selection word uint16: bits 0-1 OEI training (0 none, 1 ENG 1 simulated failed, 2 ENG 2 simulated failed, 3 not used); bits 2-15 0 |
| ECU status 1 | 0x580 + 2 x engine + channel (0 A, 1 B) | 4 | ECU channel → FCC | 8 | 10 ms | 0x10 valid (channel running, self-test passed), 0x20 in control, 0x40 healthy, 0x80 AUTONOMOUS (no lane heard) | state word uint16: bits 0-3 engine state, 4-7 abort reason of the last start, 8-11 automatic relights (saturating at 15), bit 12 OEI ratings in use, 13 failure latched, 14 overspeed trip latched, 15 start inhibited | fuel demand uint16, 1/65535 of maximum | N2 reference in use uint16, 0.01 % |
| ECU status 2 | 0x590 + 2 x engine + channel | 4 | ECU channel → FCC | 8 | 20 ms | 0x10 valid, 0x20 a topping limit acts, 0x40 reversion test passed since power-up, 0x80 reversion test failed (until a test passes or a power cycle) | fault word uint16 (section 1.4) | information word uint16: bits 0-2 lanes heard (A, B, C), bits 4-5 engine switch as debounced (0 OFF, 1 IDLE, 2 FLY), bit 6 ground as used, bits 8-9 OEI training in use, bit 10 cross-channel link fresh, bit 11 cross-engine link fresh, bit 12 caution discrete set, bit 13 the transfer valve of the fuel metering unit reports the reversion, bit 14 the reversion test runs (coil current removed, or waiting for the valve to come back) | torque margin to the active limit int16, 0.01 % (100 % when the engine does not deliver power; an engine that delivers reports its margin as it is, which is more than 100 % with the OEI limit in use under 28 % of torque: whether it delivers is in status 1) |

Engine states (status 1, bits 0-3): 0 OFF, 1 CRANK, 2 LIGHTOFF, 3 ACCEL, 4 IDLE, 5 FLY, 6 OEI,
7 RELIGHT, 8 SHUTDOWN, 9 MOTOR, 10 ABORT, 11 FAILED (the order of `fcs_eng_state_t`). Abort
reasons (bits 4-7): 0 none, 1 switch, 2 crank, 3 no light-off, 4 hot, 5 hung, 6 timeout.

**Load of each CAN-E** (worst case): supervision 2 x 160 bits / 6.25 ms = 51.2 kbit/s, status 1
4 x 160 bits / 10 ms = 64.0 kbit/s, status 2 4 x 160 bits / 20 ms = 32.0 kbit/s: 147.2 kbit/s,
**29.4 %** of 500 kbit/s (design limit 50 %, HLR-HAL-066; computed by `bus_can_load_pct(BP_CAN_E)`). Measured on lane A's bus in the hover: about 25 % (scenario "buses: nominal frames decoded, no false alarm, loads in budget").
Worst-case responses (320 us per frame, the supervision with 625 us of release jitter and one
frame of blocking): supervision 1.59 ms, status 1 2.24 ms, status 2 3.20 ms, inside the 2 ms
command budget and the 5 ms budget of the other messages.

### 1.3 Receive checks in an ECU channel (HLR-ECU-005)

A supervision frame on lane l's bus is accepted when:

- its identifier is the supervision of the channel's own engine from lane l (any other identifier
  on the bus is ignored);
- its DLC is 8, its CRC matches with the data ID of that engine and lane, and its alive counter is
  0..14 and has moved by 1 or 2 since the last accepted frame (the first frame after a start is
  taken as it is); a repeated counter is not new data;
- its valid flag is set, the collective is within -0.05..1.05 and the NR reference within
  95..105 %.

An accepted frame keeps lane l **fresh** for `ECU_SUP_STALE_FRAMES` (4 frames of 5 ms, three
intervals of the supervision). A refused frame is recorded once until a frame is accepted again
(`ECU_FLT_SUP_E2E`, `ECU_FLT_SUP_RANGE`). Values from the fresh lanes: median of three, mean of
two, or the one; each flag by majority (at least half); OEI training only when every fresh lane
sends the same selection.

### 1.4 Fault word (status 2, field 0)

| Bit | Meaning |
| --- | --- |
| 0 | own N1 sensor not usable |
| 1 | own N2 sensor not usable |
| 2 | own TOT sensor not usable |
| 3 | own torque sensor not usable |
| 4 | own lever sensor not usable |
| 5 | engine switch: both contacts closed |
| 6 | cross-channel link lost |
| 7 | cross-engine link lost |
| 8 | no lane heard (AUTONOMOUS) |
| 9 | coil drive fault (current read-back) |
| 10 | self-test failed |
| 11 | partner channel not healthy |
| 12-15 | 0 |

### 1.5 In the lanes

The lane's HAL sends the supervision of both engines with `ecu_write` (one call per minor frame,
`hal_ecu_sup_t`) and reads the status of each engine and channel with `ecu_read`
(`hal_ecu_status_t`, valid only when fresh within three intervals and flagged valid). The lanes'
P1 builds the supervision from its data (HLR-FCS-400): the collective output and the ground,
idle-request and start-inhibit states it already uses, the NR reference `FCS_ENG_NR_REF`, and no
OEI training. P1 reads the status of the four channels every frame: the engine state it
publishes is that of the channel in control (HLR-FCS-401), and the alerts ENG n FUEL REV,
ENG n REV FAIL, ENG n ECU and ENG n REV UNTESTED come from the flags and words above
(HLR-FCS-402 to HLR-FCS-405; design note section 8.1). The engine command to the engine interface
unit (CAN-B) is still sent by the lanes' own model of the engine control, but the fuel metering
units do not take it: it is used only by the simulator's comparison configuration
(`ecu authority off`); see the design note, sections 4.1 and 11.

## 2. Cross-channel link (inside each unit)

A serial link between channels A and B of one unit, one frame per channel every 5 ms
(`ECU_XCH_BYTES` = 24 bytes, most significant byte first):

| Offset | Content |
| --- | --- |
| 0 | sync `ECU_SYNC_XCH` (0xC5) |
| 1 | sequence number (+1 per frame, wraps) |
| 2 | flags: 0x01 in control, 0x02 healthy, 0x04 AUTONOMOUS, 0x08 governor on, 0x10 OEI, 0x20 failure latched |
| 3 | engine state |
| 4 | abort reason (low nibble), relights (high nibble) |
| 5-6 | fuel demand uint16, 1/65535 |
| 7-8 | governor integrator int16, 1/32767 of `ECU_GOV_INT_MAX` |
| 9-10 | N2 reference uint16, 0.01 % |
| 11-12 | own N1 uint16, 0.01 % (0xFFFF: not usable) |
| 13-14 | own N2 uint16, 0.01 % (0xFFFF: not usable) |
| 15-16 | own TOT int16, 0.1 deg C (0x7FFF: not usable) |
| 17-18 | own torque int16, 0.01 % (0x7FFF: not usable) |
| 19-20 | own lever uint16, 1/65535 (0xFFFF: not usable) |
| 21 | start timer, s (saturating) |
| 22 | reversion test: 0x01 passed since power-up, 0x02 failed, 0x04 running, 0x08 due (the test of this start has not been done); bits 4-7 starts in a row taken to FLY without a passed test (saturating at 15) |
| 23 | CRC-8 (polynomial 0x1D, start 0xFF, no reflection, no final inversion) of bytes 0..22 |

A frame with a wrong sync byte or CRC is refused; the link is lost after `ECU_XCH_STALE_FRAMES`
(20 ms) without a frame with a new sequence number.

## 3. Cross-engine link (between the units)

A serial link from each channel of each unit to both channels of the other unit, one frame every
5 ms (`ECU_XENG_BYTES` = 12 bytes); the receiving channel uses the frame of the other unit's
channel in control:

| Offset | Content |
| --- | --- |
| 0 | sync `ECU_SYNC_XENG` (0x3A) |
| 1 | sequence number |
| 2 | flags: 0x01 in control, 0x02 delivering power (FLY or OEI), 0x04 N1 and torque usable |
| 3 | engine state |
| 4-5 | N1 uint16, 0.01 % |
| 6-7 | torque int16, 0.01 % |
| 8-9 | N2 uint16, 0.01 % |
| 10 | engine number (0, 1) |
| 11 | CRC-8 as above, of bytes 0..10 |

Lost after `ECU_XENG_STALE_FRAMES` (20 ms) without a new frame; then section 7.3 of the design note.

## 4. Hard-wired interfaces of a channel

| Signal | Kind | Notes |
| --- | --- | --- |
| N1 (gas generator speed) | frequency, own pick-up winding | % ; range -5..130 % |
| N2 (power turbine speed) | frequency, own pick-up winding | % ; range -5..160 % |
| TOT | thermocouple, own harness | deg C; range -60..1200 |
| Torque | own element of the torque meter | %; range -10..200 |
| Collective lever | own RVDT element | 0..1; range -0.05..1.05 |
| Converter status | per sensor | new conversion counter, wire break |
| Engine switch | two contacts (IDLE, FLY) of its own engine's switch | neither OFF, both invalid (section 7.1 of the design note) |
| Weight on wheels | one contact | debounced 50 ms |
| Pin programming | discretes | engine number, channel letter |
| SELECTED | discrete in | from the unit's channel selection logic: this channel is in control |
| HEALTHY | discrete out | to the channel selection logic and the partner |
| Torque motor coil | current out | the channel's own coil of the metering valve torque motor, 0..1 of the demand range; current read back. No current in either coil: the transfer valve passes the metering to the hydromechanical governor |
| Transfer valve position | discrete in | the position switch of the transfer valve (on the reversion governor), on the line that also lights the ENG n FUEL REV lamp and goes to the engine interface unit |
| Metering valve position | resolver, own winding | the fuel demand actually metered, 0..1 |
| Shut-off valve | solenoid out | through a contact of the engine switch: OFF closes the valve whatever the unit commands, after the hold time of the solenoid (100 ms assumed) so that the transit between FLY and IDLE does not |
| Starter, igniters | discretes out | the channel in control only |
| Caution | discrete out | to the engine annunciator, ORed with the partner: lights the ENG n ECU lamp and MASTER CAUTION (design note section 8.1) |
| Test | discrete out | to the engine annunciator: the reversion test runs. On the ground, and for at most 4 s (the annunciator's own timer), it keeps the ENG n FUEL REV lamp from lighting MASTER CAUTION |
| Watchdog | discrete out | toggled every frame; a channel that stops toggling for 15 ms is taken as not healthy |
| Power | own alternator winding above 40 % N1; DC BUS 1 (channel A) or DC BUS 2 (B) below | assumed |
