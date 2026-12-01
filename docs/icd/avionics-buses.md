# ICD: avionics buses

This document controls every message between a flight control computer (FCC) lane and its
sensors, actuators, engines, board devices and the other two lanes. The bit layouts here
match the encoders and decoders in `hal/drivers/` (byte by byte, explicit bit positions,
fixed-width types). Every constant comes from `hal/drivers/bus_params.h`, which also gives each
one's unit and meaning. The simulator models (`sim/devices/`) use the same catalogue, so the
SITL HAL decodes real frames.

Requirements: HLR-HAL-020 to HLR-HAL-039 in `docs/do178c/SRS-HLR.md`. Tests:
`tests/unit/test_buses.c` (protocol vectors) and `tests/scenarios/test_bus_faults.c` (fault
injection in the loop).

## 1. Architecture

Each lane has its own sensor set (installation 1, 2 or 3), its own CAN bus and its own board
devices. The lanes share only the CCDL and the actuators, engines and gearbox monitors. Each of
those has one independent channel per lane. Lanes B and C are wired the same way as lane A.

```mermaid
flowchart LR
  subgraph LANE_A["FCC lane A (lanes B, C identical)"]
    direction TB
    HAL["SITL HAL / drivers<br/>a429 can e2e hdlc spi i2c crc"]
  end
  AHRS["AHRS-1"] -- "A429 HS 100 kbit/s<br/>324 325 314" --> HAL
  ADC["Air data computer-1<br/>+ air data module"] -- "A429 HS<br/>203 206 212 242 246 211 213 270" --> HAL
  RA["Radar altimeter-1"] -- "A429 LS 12.5 kbit/s<br/>164" --> HAL
  GNSS["GNSS-1"] -- "A429 HS<br/>110 111 120 121 076 166 174 165 125" --> HAL
  HAL -- "A429 HS 350<br/>(maintenance word)" --> MR["Maintenance recorder"]
  HAL -. "wrap-around receiver 4" .-> HAL
  subgraph CANA["CAN-A 1 Mbit/s, ARINC 825, E2E"]
    MCE["MCE channel A<br/>FWD LEFT RIGHT TAIL"]
    EIU["EIU channel A<br/>ENG 1, ENG 2"]
    DMU["Drive-train monitor ch A"]
    FQU["Fuel quantity unit ch A"]
  end
  HAL <--> CANA
  HAL -- "SPI 2 MHz, burst + checksum" --- IMU["IMU (ADIS1647x-like)"]
  HAL -- "SPI 8 MHz, CRC-16" --- AIN["ADC (ADS131M08-like)<br/>RVDTs, hydraulics, excitation"]
  HAL -- "SPI 1 MHz, CRC-16" --- MAG["Magnetometer"]
  HAL -- "I2C 400 kHz" --- BRD["TMP117 0x48, INA226 0x40, FRAM 0x50"]
  DIS["Discretes: WOW, engine switches,<br/>MAINT, DIRECT, relay read-back"] --> HAL
  HAL --> DOUT["ENGAGE coil (via MCE interlock),<br/>AUX PUMP, MW, MC lamps"]
  NR["Phonic wheel (NR)"] -- "frequency capture" --> HAL
  HAL <== "CCDL RS-422 10 Mbit/s<br/>HDLC + CRC-32" ==> LB["Lane B"]
  HAL <== "CCDL" ==> LC["Lane C"]
  LB <== "CCDL" ==> LC
```

| Bus | Physical | Rate | Per lane | Nominal load | Worst case |
|---|---|---|---|---|---|
| A429 AHRS | ARINC 429 HS | 100 kbit/s | receiver 0 | 9.0 % | 9.0 % |
| A429 ADC | ARINC 429 HS | 100 kbit/s | receiver 1 | 9.5 % | 9.5 % |
| A429 RA | ARINC 429 LS | 12.5 kbit/s | receiver 2 | 14.4 % | 14.4 % |
| A429 GNSS | ARINC 429 HS | 100 kbit/s | receiver 3 | 2.9 % | 2.9 % |
| A429 FCC out | ARINC 429 HS | 100 kbit/s | transmitter, looped to receiver 4 | 0.4 % | 0.4 % |
| CAN-x | CAN 2.0B, 29-bit IDs | 1 Mbit/s | one bus per lane | 45 % (measured) | 51.9 % (all frames fully stuffed) |
| CCDL | RS-422 UART 8N1 | 10 Mbit/s | one transmitter wired to both partners | 4.8 % | 9.6 % (every byte escaped) |
| SPI | 4-wire, CS0 IMU, CS1 ADC, CS2 MAG | 2 / 8 / 1 MHz | lane board | n/a | n/a |
| I2C | 2-wire, fast mode | 400 kHz | lane board | n/a | n/a |

The CBIT bus-load limit for CAN is 70 % (`BP_CB_LOAD_PCT`). An ARINC 429 word occupies 36 bit
times: 32 bits plus a 4-bit gap.

### Timing model (simulator)

- **Before each lane's 625 us tick** (`buses_lane_pre`), the simulator does four things. It
  sets the lane's timer. The sensor LRUs put their words on the ARINC 429 lines at their own
  rates, with per-instance phase offsets. Words and CAN frames whose transmission has ended are
  delivered to the receivers. The discretes and the NR capture are set.
- **During the tick**, SPI and I2C devices answer synchronously when the HAL clocks them.
- **After all ticks** (`buses_step`), the CAN buses arbitrate bit by bit in time, by identifier,
  including bit stuffing, error frames and the TEC/REC rules. The MCE, EIU, DMU and FQU nodes
  then transmit and receive. The CCDL UART then moves at most 625 bytes per tick. Last comes the
  FCC's ARINC 429 output.
- **At power-up** the receivers are primed, so the FCS starts with valid data.
- **Cost:** the whole bus layer adds about 10 us to each 625 us simulator step (39.5 us in
  total, against 28.8 us without the buses).

## 2. ARINC 429

### Word format

Bit numbers are integer bit numbers (ARINC bit − 1).

| Bits | Field | Notes |
|---|---|---|
| 0-7 | Label | Octal label, transmitted MSB first, so stored bit-reversed (label 203 → 0xC1) |
| 8-9 | SDI | Installation: lane A = 1, B = 2, C = 3. Not present on 20-bit fields. |
| 10-28 | Data | BNR: sign at bit 28, MSB at bit 27, n significant bits down to bit 28 − n. BCD: digit 0 (3 bits) at 26-28, then 4-bit digits. Discrete: bits from 10. |
| 29-30 | SSM | BNR: 0 failure warning, 1 no computed data, 2 functional test, 3 normal. BCD and discrete: 0 normal (+), 1 NCD, 2 test, 3 minus (BCD) or failure (discrete). |
| 31 | Parity | Odd parity over the 32 bits |

BNR value = two's-complement code × resolution. The range is ± resolution × 2^n.

Verified vector: label 203, 1000 ft, SDI 0, SSM normal → `0x601F40C1`.

### Receive validation (per receiver, HLR-HAL-021)

A word is discarded and reported in each of these cases:

- even parity: `0x0101`;
- the SDI of another installation: `0x0102`;
- a label not in that receiver's catalogue: `0x0106`;
- a BCD digit above 9: `0x0105`.

A label is valid when all three of these hold:

- it was refreshed within 3 transmit intervals (`BP_TMO_PERIODS`); the timeout onset is `0x0104`;
- its SSM is normal; failure warning and test have onset `0x0103`, and NCD makes the label
  invalid without a fault (the radar altimeter out of track and the GNSS receiver without a fix
  send NCD; a failed GNSS receiver sends failure warning);
- it decoded without error.

A HAL read returns `HAL_OK` only when every label it uses is valid. Otherwise it returns
`HAL_E_INVALID`, which clears the FCS sensor-group valid bit.

### Label catalogue

"Age" in this section and in §3 to §5 is the latency budget. It runs from the source's sample
to the value being in the FCC receive buffer. The data age when the FCS reads it, at the next
160 Hz minor frame, is at most this budget plus the transmit interval.

| Label | Receiver | Signal | Fmt | Sig bits | Resolution | Range | SDI | Interval | Destination | Age |
|---|---|---|---|---|---|---|---|---|---|---|
| 324 | AHRS | Pitch, + nose up | BNR | 14 | 0.010986 deg | ±180 deg | yes | 10 ms | `hal_ahrs_t.theta` | 2 ms |
| 325 | AHRS | Roll, + right wing down | BNR | 14 | 0.010986 deg | ±180 deg | yes | 10 ms | `hal_ahrs_t.phi` | 2 ms |
| 314 | AHRS | True heading | BNR | 15 | 0.005493 deg | ±180 deg (0..360 cw) | yes | 20 ms | `hal_ahrs_t.psi` | 2 ms |
| 203 | ADC | Pressure altitude | BNR | 17 | 1 ft | ±131072 ft | yes | 20 ms | `hal_air_t.baro_alt` (m) | 2 ms |
| 206 | ADC | Computed airspeed | BNR | 14 | 0.0625 kt | 1024 kt | yes | 20 ms | `hal_air_t.ias` (m/s) | 2 ms |
| 212 | ADC | Altitude rate, + up | BNR | 11 | 16 ft/min | ±32768 ft/min | yes | 20 ms | `hal_air_t.baro_rate` | 2 ms |
| 242 | ADC | Total (pitot) pressure | BNR | 16 | 0.03125 hPa | 2048 hPa | yes | 20 ms | `ext.p_total_pa` (Pa) | 2 ms |
| 246 | ADC | Static pressure, corrected | BNR | 16 | 0.03125 hPa | 2048 hPa | yes | 20 ms | `ext.p_static_pa` (Pa) | 2 ms |
| 211 | ADC | Total air temperature | BNR | 11 | 0.25 deg C | ±512 deg C | yes | 200 ms | `ext.tat_c` | 2 ms |
| 213 | ADC | Static (outside) air temperature | BNR | 11 | 0.25 deg C | ±512 deg C | yes | 200 ms | `ext.sat_c` | 2 ms |
| 270 | ADC | Probe heat: bit 10 pitot heat on, bit 11 pitot heater failed, bit 12 TAT heater failed | DIS | 3 | n/a | n/a | yes | 200 ms | `ext.probe_dis` | 2 ms |
| 164 | RA | Radio height | BNR | 16 | 0.125 ft | 8192 ft | yes | 20 ms | `hal_radalt_t.height` | 5 ms |
| 110 | GNSS | Latitude, coarse: top 21 bits of the 32-bit position code | BNR | 20 | 2^11 codes | ±180 deg | no | 100 ms | `hal_gnss_t.pos_n` | 10 ms |
| 120 | GNSS | Latitude, fine: next 11 bits, at bits 18-28 | FINE | 11 | 1 code (pi/2^31 rad) | n/a | yes | 100 ms | `hal_gnss_t.pos_n` | 10 ms |
| 111 | GNSS | Longitude, coarse | BNR | 20 | 2^11 codes | ±180 deg | no | 100 ms | `hal_gnss_t.pos_e` | 10 ms |
| 121 | GNSS | Longitude, fine | FINE | 11 | 1 code | n/a | yes | 100 ms | `hal_gnss_t.pos_e` | 10 ms |
| 076 | GNSS | Altitude (MSL) | BNR | 20 | 0.125 ft | ±131072 ft | no | 100 ms | `hal_gnss_t.alt` | 10 ms |
| 166 | GNSS | N-S velocity, + north | BNR | 15 | 0.125 kt | ±4096 kt | yes | 100 ms | `hal_gnss_t.vel_n` | 10 ms |
| 174 | GNSS | E-W velocity, + east | BNR | 15 | 0.125 kt | ±4096 kt | yes | 100 ms | `hal_gnss_t.vel_e` | 10 ms |
| 165 | GNSS | Vertical velocity, + up | BNR | 15 | 1 ft/min | ±32768 ft/min | yes | 100 ms | `hal_gnss_t.vel_d` | 10 ms |
| 125 | GNSS | UTC hh mm.m | BCD | 5 digits | 0.1 min | 0-23:59.9 | yes | 1 s | monitor only | 10 ms |
| 350 | FCC out | Maintenance word: bits 10-12 sequence, bits 13-28 CBIT tests 0-15 not passing (bit 13 + test id; the word has no room for test 16) | DIS | 19 | n/a | n/a | yes | 100 ms | maintenance recorder; wrap-around to receiver 4 | 1 ms |

GNSS position:

- **Position code.** The position is a 32-bit two's-complement code with an LSB of
  pi / 2^31 rad. The coarse word carries code >> 11 (20 bits and a sign). The fine word carries
  code & 0x7FF.
- **Fix acceptance.** A fix is used only when all eight position, altitude and velocity labels
  are valid and arrived within 5 ms of the latitude word (`BP_GNSS_BURST_US`). A torn fix is
  rejected (`0x0109`).
- **Local frame.** North and east are produced by an equirectangular projection about 52 N, 5 E.

Verified vector: code 0x25555555 → coarse 0x04AAAA, fine 0x555.

## 3. CAN 2.0B with ARINC 825 (bus CAN-x of lane x)

### Identifier (29 bits)

| Bits | 28-26 | 25-19 | 18 | 17 | 16 | 15-2 | 1-0 |
|---|---|---|---|---|---|---|---|
| Field | LCC | FID | RSD | LCL | PVT | DOC | RCI |
| Value | 2 (normal operation) | sender's function code | 0 | 1 (never gatewayed) | 0 | data object code + instance | lane (A 0, B 1, C 2) |

Function codes: FCC 27, FQU 28, DMU 63, MCE 67, EIU 73.

ID = base(FID) + ((DOC + instance) << 2) + lane. The bases are:

| Sender | Base |
|---|---|
| FCC | `0x08DA0000` |
| FQU | `0x08E20000` |
| DMU | `0x09FA0000` |
| MCE | `0x0A1A0000` |
| EIU | `0x0A4A0000` |

Verified vector: servo command, instance 0, lane B → `0x08DA0801`.

Priority follows the identifier: FCC commands first, then fuel, drive train, MCE and EIU.

### Payload and end-to-end protection (HLR-HAL-023)

| Byte | Content |
|---|---|
| 0 | CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF) over the data ID (DOC \| RCI << 14, low byte first) and bytes 1..n−1 |
| 1 | Bits 0-3: alive counter 0..14 (15 never sent). Bits 4-7: message flags (MCE slow status: channel state) |
| 2-3, 4-5, 6-7 | Fields 0, 1, 2: 16-bit big-endian, int16 or uint16 × LSB |

The receiver rejects the following, each with its own fault code:

- a wrong CRC (corruption or masquerade): `0x0201`;
- a repeated counter (stuck sender): `0x0202`;
- a counter jump of more than 2: `0x0203`.

A jump of exactly 2 means one message was lost; the data is still accepted and `0x020D` is
reported. The receiver also rejects an unknown identifier (`0x0204`), the RCI of another lane
(`0x0205`) and a wrong DLC (`0x0206`).

A message is valid when it is fresh (within 3 intervals; the timeout onset is `0x0207`), has
passed E2E and carries the data-valid flag. A node reporting invalid data has onset `0x020B`.

Verified vector: E2E CRC 0x96 for data ID 0x1234 with payload [x, 0x50, 1..6].

### Frame length and bus timing

The worst-case stuffed length is g + 8s + ⌊(g + 8s − 1)/4⌋ + 13 bits, including the 3-bit
intermission. g = 54 for extended frames and 34 for standard frames; s is the data length in
bytes.

| Frame | Worst-case length |
|---|---|
| Extended frame, 8 bytes | 160 bits |
| Extended frame, 4 bytes | 120 bits |
| Standard frame, 8 bytes | 135 bits |

Verified stuffed totals (standard ID 0 with DLC 0 → 53 bits, and others) are in
`test_buses.c`. The tests also confirm that every single-bit error is detected.

Each controller has the following:

- a 64-frame receive FIFO;
- a 16-frame transmit queue;
- TEC and REC counters with the ISO 11898 rules: +8 per transmit error, +1 per receive error,
  −1 per success;
- error passive at 128 and bus-off at 256 (`0x020C`, `0x0208`);
- automatic recovery after 128 × 11 recessive bits;
- bus-error reporting with the number of error frames (`0x020E`).

### Message catalogue

Worst-case response is from queueing to complete reception. It comes from a non-preemptive
fixed-priority analysis (Davis et al. 2007) with all frames fully stuffed, at a utilisation
of 51.9 %. Commands carry 625 us of release jitter. The worst case is reached by the last
instance of each message.

**Servo command**

| | |
|---|---|
| DOC | 0x200 + actuator (0 FWD, 1 LEFT, 2 RIGHT, 3 TAIL) |
| Instances | 4 |
| Direction | FCC → MCE |
| DLC | 4 |
| Interval | 6.25 ms (160 Hz) |
| Worst-case response | 1.27 ms |
| Flags | 0x10 engage request, 0x20 reset latched MCE faults |
| Field 0 | position, int16, LSB 1/32767 (−1..1) |
| Destination | MCE: position demand and engagement |

**Engine command**

| | |
|---|---|
| DOC | 0x300 + engine |
| Instances | 2 |
| Direction | FCC → EIU |
| DLC | 4 |
| Interval | 6.25 ms |
| Worst-case response | 1.51 ms |
| Flags | 0x10 starter, 0x20 igniters, 0x40 fuel shut-off valve open |
| Field 0 | fuel demand, uint16, LSB 1/65535 of maximum |
| Destination | EIU: fuel metering |

**MCE fast status**

| | |
|---|---|
| DOC | 0x280 + actuator |
| Instances | 4 |
| Direction | MCE → FCC |
| DLC | 8 |
| Interval | 2.5 ms (400 Hz) |
| Worst-case response | 2.00 ms |
| Flags | 0x10 channel active, 0x20 LVDT valid, 0x40 a BIT bit is set |
| Field 0 | LVDT position, int16, LSB 1/32767 |
| Field 1 | drive echo, int16, LSB 1/32767 |
| Field 2 | force-fight level, int16, LSB 0.01 % of stall force |
| Destination | `hal_act_fb_t.pos`, `.wrap`; `ext.act_force` |

**MCE slow status**

| | |
|---|---|
| DOC | 0x2A0 + actuator |
| Instances | 4 |
| Direction | MCE → FCC |
| DLC | 8 |
| Interval | 20 ms (50 Hz) |
| Worst-case response | 2.64 ms |
| Byte 1, high nibble | channel state: 0 off, 2 standby, 3 active, 4 failed |
| Field 0 | motor current, int16, LSB 0.01 A |
| Field 1 | electronics temperature, int16, LSB 0.1 deg C |
| Field 2 | BIT word, uint16 (bits listed below) |
| Destination | `ext.act_current`, `.act_temp`, `.act_bit`, `.act_state` |

The BIT word bits are:

| Bit | Meaning |
|---|---|
| 0x0001 | LVDT |
| 0x0002 | driver |
| 0x0004 | over-temperature |
| 0x0008 | over-current |
| 0x0010 | command timeout |
| 0x0020 | command E2E failure |
| 0x0040 | force-fight limit |

**Engine data 1**

| | |
|---|---|
| DOC | 0x380 + engine |
| Instances | 2 |
| Direction | EIU → FCC |
| DLC | 8 |
| Interval | 5 ms (200 Hz) |
| Worst-case response | 3.60 ms |
| Flags | 0x10 valid |
| Field 0 | N1, uint16, 0.01 % |
| Field 1 | TOT, int16, 0.1 deg C |
| Field 2 | torque, int16, 0.01 % |
| Destination | `hal_engine_sens_t` |

**Engine data 2**

| | |
|---|---|
| DOC | 0x390 + engine |
| Instances | 2 |
| Direction | EIU → FCC |
| DLC | 8 |
| Interval | 20 ms (50 Hz) |
| Worst-case response | 3.92 ms |
| Flags | 0x10 valid, 0x20 engine chip detector |
| Field 0 | oil pressure, uint16, 0.01 bar |
| Field 1 | oil temperature, int16, 0.1 deg C |
| Field 2 | vibration, uint16, 0.001 in/s |
| Destination | `hal_engine_sens_t.oil_press`; `ext.eng_oil_temp`, `.eng_vib`, `.eng_chip` |

**Engine data 3**

| | |
|---|---|
| DOC | 0x3A0 + engine |
| Instances | 2 |
| Direction | EIU → FCC |
| DLC | 8 |
| Interval | 10 ms (100 Hz) |
| Worst-case response | 4.08 ms |
| Flags | 0x10 valid |
| Field 0 | N2, uint16, 0.01 % |
| Field 1 | fuel flow, uint16, 0.1 kg/h |
| Field 2 | fuel pressure, uint16, 0.01 bar |
| Destination | `ext.eng_n2`, `.eng_ff`, `.eng_fuel_p` |

**Drive train 1**

| | |
|---|---|
| DOC | 0x3C0 |
| Instances | 1 |
| Direction | DMU → FCC |
| DLC | 8 |
| Interval | 100 ms (10 Hz) |
| Worst-case response | 1.20 ms |
| Flags | 0x10 valid, 0x20 MGB chip, 0x40 TGB chip, 0x80 IGB chip |
| Field 0 | MGB oil pressure, uint16, 0.01 bar |
| Field 1 | MGB oil temperature, int16, 0.1 deg C |
| Field 2 | TGB oil temperature, int16, 0.1 deg C |
| Destination | `ext.mgb_oil_p`, `.mgb_oil_t`, `.tgb_oil_t`, `.chips` |

**Drive train 2**

| | |
|---|---|
| DOC | 0x3C1 |
| Instances | 1 |
| Direction | DMU → FCC |
| DLC | 8 |
| Interval | 100 ms |
| Worst-case response | 1.36 ms |
| Flags | 0x10 valid |
| Field 0 | MGB vibration, uint16, 0.001 in/s |
| Field 1 | TGB vibration, uint16, 0.001 in/s |
| Field 2 | TGB oil pressure, uint16, 0.01 bar |
| Destination | `ext.mgb_vib`, `.tgb_vib`, `.tgb_oil_p` |

**Fuel quantity**

| | |
|---|---|
| DOC | 0x3D0 |
| Instances | 1 |
| Direction | FQU → FCC |
| DLC | 8 |
| Interval | 200 ms (5 Hz) |
| Worst-case response | 1.04 ms |
| Flags | 0x10 valid, 0x20 tank 1 low, 0x40 tank 2 low |
| Field 0 | tank 1, uint16, 0.1 kg |
| Field 1 | tank 2, uint16, 0.1 kg |
| Field 2 | fuel temperature, int16, 0.1 deg C |
| Destination | `ext.fuel_kg`, `.fuel_temp`, `.fuel_low` |

Latency budgets:

| Messages | Budget |
|---|---|
| Commands, from FCC write to node acceptance | 2 ms |
| MCE fast status | 2.5 ms |
| All other messages | 5 ms |

Every worst-case response above is inside its budget.

Each lane sends 6 messages and receives 17. The bus carries 3485 frames/s.

Note: the third field of drive train 2 replaced IGB oil temperature with TGB oil pressure.
The IGB is still covered by its chip detector in drive train 1.

### MCE channel model (HLR-HAL-032)

- **One channel per lane.** Each of the four smart actuators has three independent MCE
  channels. Channel x listens only to CAN-x and to its own lane's commands, checked by RCI and
  E2E.
- **Engagement.** A channel is active while two conditions hold:
  - a command has passed E2E within 18.75 ms (3 minor frames, `BP_CMD_TMO_US`);
  - that command requests engagement.

  Otherwise the channel drops to standby and sets the command-timeout or E2E BIT bit.
- **Interlock.** The lane's servo ENGAGE relay coil is fed through an interlock loop. That
  loop closes only when all four of the lane's MCE channels are active. A lane that loses its
  CAN bus (bus-off, cut, babbling node) therefore disengages its own servo drive. The other
  two lanes keep flying.
- **Force fight.** The force-fight level is 500 % per unit of difference between this
  channel's drive and the mean drive of the other engaged channels on the same ram, limited to
  100 %. It is 0 when the channel is not engaged. It is reported at 400 Hz for the FCS force-fight monitor.
- **Placeholder values.** The status structures carry placeholder physics: current 0.4 A plus
  12 A per unit of position error, and temperature 42 deg C plus 1.5 deg C per A.

## 4. Cross-channel data link (CCDL)

Each lane has one RS-422 transmitter at 10 Mbit/s, 8N1 (1 byte per us). It is wired to a
receiver in each of the other two lanes, and each receiver has its own deframer per sending
lane.

### HDLC frame (HLR-HAL-025)

| Field | Bytes | Content |
|---|---|---|
| Flag | 1 | 0x7E |
| Address | 1 | 0xA0 + sending lane |
| Control | 1 | 0x03 (unnumbered information) |
| Channel | 1 | 0 sensors, 1 commands |
| Information | 1-256 | application message |
| FCS | 4 | CRC-32 (IEEE, reflected, init and xorout 0xFFFFFFFF) over address..information, least significant byte first |
| Flag | 1 | 0x7E |

Byte stuffing: 0x7E and 0x7D between the flags are sent as 0x7D followed by the byte XOR
0x20.

Verified wire vector: `7E A1 03 00 7D 5E 7D 5D 11 2B 7B 6C 8A 7E`.

Rejected frames:

| Fault | Code |
|---|---|
| Wrong FCS | `0x0301` |
| Abort or too long | `0x0302` |
| Another lane's address | `0x0303` |
| Bad control or channel | `0x0304` |
| Shorter than header plus FCS | `0x0307` |
| Receive FIFO overrun | `0x0305` |

The CRC-32 check value is `0xCBF43926`.

### Messages

| Channel | Message | Information | Wire bytes (no escapes) | Interval | Age |
|---|---|---|---|---|---|
| 0 | `ccdl_sensor_msg_t`: the sender's own sensor readings, validity, switches and selections | 200 bytes | 209 | 6.25 ms (every minor frame) | ≤ 1.25 ms (two ticks) |
| 1 | `ccdl_cmd_msg_t`: the sender's state, votes, servo commands before voting, integrators, guidance states | 84 bytes | 93 | 6.25 ms | ≤ 1.25 ms |

Open item: the HDLC layer is byte-exact, but the information field is still the FCS-owned
C struct. Its layout depends on the compiler, with native float, little-endian byte order and
padding, and it carries its own CRC-32. A byte-by-byte encoding of the two CCDL application
messages belongs to the FCS owner.

## 5. SPI devices (lane board)

| CS | Device | Clock | Frame | Check | Read interval | Transfer | Destination |
|---|---|---|---|---|---|---|---|
| 0 | IMU, ADIS1647x-like, 16-bit burst | 2 MHz | 22 bytes: command 0x6800, then DIAG_STAT, X/Y/Z gyro, X/Y/Z accel, TEMP_OUT, DATA_CNTR, CHECKSUM (big-endian words) | 16-bit sum of the 18 bytes DIAG_STAT..DATA_CNTR | every minor frame (device output 2 kHz) | 88 us | `hal_imu_t`; `ext.imu_temp_c`, `.imu_diag` |
| 1 | ADC, ADS131M08-like | 8 MHz | 30 bytes: STATUS, CH0..CH7 (24-bit signed, full scale 1.2 V), CRC | CRC-16/CCITT-FALSE over 27 bytes, top 16 bits of word 9 | every minor frame | 30 us | inceptors (CH0-3, 1 V per unit), hydraulics (CH4-5, 300 bar/V), RVDT excitation (CH6, valid 0.8-1.0 V) |
| 2 | Magnetometer | 1 MHz | 15 bytes: command 0xA4, STATUS, X/Y/Z int24 nT, TEMP int16 0.01 deg C, CRC-16 | CRC-16/CCITT-FALSE over STATUS..TEMP (12 bytes) | 10 ms | 120 us | `ext.mag_nt`, `.mag_temp_c`, `.mag_ok` |

IMU details:

- **Scaling.** Gyro LSB is 0.025 deg/s; accelerometer LSB is 0.25 mg; temperature LSB is
  0.1 deg C.
- **DIAG_STAT.** Data is invalid when any bit in mask 0x00EE is set:
  - 0x02 overrun;
  - 0x08 SPI error;
  - 0x20 sensor failure, also the self-test result;
  - 0x40 memory;
  - 0x80 clock.
- **Self-test.** Write GLOB_CMD with 0xE804 then 0xE900.
- **Faults.** A stopped sample counter makes the data invalid after 5 ms (`0x0404`). A checksum
  error is `0x0402`, a failed transfer `0x0401`, and a set diagnostic flag `0x0403`.

ADC faults:

| Fault | Code |
|---|---|
| CRC error | `0x0412` |
| Transfer failure | `0x0411` |
| Status: data not ready or device error | `0x0413` |
| Excitation out of range | `0x0414` |

Magnetometer faults:

| Fault | Code |
|---|---|
| CRC error | `0x0416` |
| Transfer failure | `0x0415` |
| Overflow or self-test failure | `0x0417` |

Verified vectors:

- ADIS checksum 0x00AB;
- ADC and magnetometer encode and decode round trips;
- CRC-16/CCITT-FALSE check value 0x29B1.

## 6. I2C devices (lane board, 400 kHz)

Registers are 16-bit big-endian. A transaction that is not acknowledged is retried twice
(`0x0502`) and then reported (`0x0501`).

| Address | Device | Register | Content | Scaling | Used by |
|---|---|---|---|---|---|
| 0x48 | TMP117 | 0x00 | Temperature | int16 × 0.0078125 deg C (25 deg C = 0x0C80, −40 deg C = 0xEC00) | CBIT board temperature, 1 s |
| 0x48 | TMP117 | 0x0F | Device ID | low 12 bits = 0x117 | I/O test (`0x0505`) |
| 0x40 | INA226 | 0x02 | Bus voltage | uint16 × 1.25 mV (28 V = 0x5780) | CBIT power rail, 100 ms; two reads must agree within 0.25 V (`0x0504`) |
| 0x40 | INA226 | 0x04 | Current (calibrated) | int16 × 0.1 mA (1.2 A = 0x2EE0) | CBIT lane current, 100 ms |
| 0x40 | INA226 | 0xFE | Manufacturer ID | 0x5449 | I/O test |
| 0x50 | FRAM 8 KiB | 2-byte address | NVM, 64-byte chunks | n/a | `nvm_read`/`nvm_write`; CBIT checks one 1 KiB page per second against its learned CRC-32 |

Out-of-range values are reported: implausible readings use `0x0503` and `0x0506`, and an NVM
address outside the FRAM uses `0x0507`.

Bus time at 400 kHz:

- one register read is about 50 bits, roughly 125 us;
- one 64-byte FRAM chunk is about 605 bits, roughly 1.5 ms.

## 7. Discretes and frequency input

| Signal | Direction | Bit | Meaning |
|---|---|---|---|
| WOW | in | 0x01 | Weight on wheels (closed on ground) |
| ENG1 IDLE / FLY | in | 0x02 / 0x04 | Engine 1 switch contacts. Both closed is reported as `0x0601`. |
| ENG2 IDLE / FLY | in | 0x08 / 0x10 | Engine 2 switch contacts |
| MAINT | in | 0x20 | Ground maintenance switch |
| DIRECT | in | 0x40 | Direct-law switch |
| RELAY | in | 0x80 | Servo engage relay auxiliary contact (read back) |
| ENGAGE | out | 0x01 | Servo engage relay coil, through the MCE interlock loop |
| AUX PUMP | out | 0x02 | Electric hydraulic pump |
| MW / MC | out | 0x04 / 0x08 | Master warning and master caution lamps |
| NR | in | capture | Period of the phonic wheel at a 10 MHz timer, with 1 kHz at 100 % NR. 0 means no signal (`0x0602`); 0xFFFFFF means stopped. |

The discretes are read every minor frame.

## 8. Fault reporting (HLR-HAL-035)

Every detection site has its own code. Each report is passed to `hal_sitl_bus_fault()` with
the time, code, severity, source, file, function, line and a detail word (the 8-field
fault-log format).

- **Counting.** Every detection is counted.
- **Records.** A record of the same code is kept at most every 100 ms. The last 64 records are
  kept.
- **Severity.**
  - 0 info: recovered;
  - 1 warning: one message lost, data still valid;
  - 2 fault: data invalid.
- **Codes.** The code groups are:

  | Code range | Group |
  |---|---|
  | 0x01xx | A429 |
  | 0x02xx | CAN |
  | 0x03xx | CCDL |
  | 0x04xx | SPI |
  | 0x05xx | I2C and NVM |
  | 0x06xx | Discretes |
  | 0x07xx | CBIT |

  The full list, with the detail word of each code, is in `bus_params.h` (`BP_FLT_*`).
- **Where to see them.** The ground station's BUS tab shows the counters and the records.

## 9. Continuous built-in test (HLR-HAL-036 to 038)

These 17 tests run in each lane. Each result is pass, warn or fail. A failure needs the stated
number of consecutive failing runs (persistence). Results are in the status JSON as `bus_cbit`
(see the ground-station ICD) and in the BUS tab.

| Id | Test | Period | Limit | Persistence | Fault code |
|---|---|---|---|---|---|
| 0 | A429 parity rate | 1 s | > 1 % of words and ≥ 3 errors per receiver | 1 | 0x0701 |
| 1 | A429 SSM rate | 1 s | ≥ 10 failure or test words per receiver | 1 | 0x0702 |
| 2 | A429 label refresh | 100 ms | any catalogue label timed out | 1 | 0x0703 |
| 3 | A429 wrap-around | 100 ms | label 350 not received back within 3 intervals, or different | 2 | 0x0704 |
| 4 | CAN error state | 10 ms | error passive (warn) or bus-off (fail) | 1 | 0x0705, 0x0706 |
| 5 | CAN E2E rate | 1 s | ≥ 5 E2E errors | 1 | 0x0707 |
| 6 | CAN refresh | 100 ms | any catalogue message timed out | 1 | 0x0708 |
| 7 | CAN bus load | 1 s | > 70 % | 2 | 0x0709 |
| 8 | CAN self-reception | 100 ms | transmitted frames not echoed by the controller | 2 | 0x070A |
| 9 | CCDL framing | 1 s | ≥ 5 frame errors from a partner | 1 | 0x070B |
| 10 | IMU SPI | 1 s | ≥ 3 checksum or transfer failures | 1 | 0x070C |
| 11 | ADC SPI | 1 s | ≥ 3 CRC or transfer failures | 1 | 0x070D |
| 12 | MAG SPI | 1 s | ≥ 3 CRC or transfer failures | 1 | 0x070E |
| 13 | I2C | 1 s | ≥ 3 failed transactions | 1 | 0x070F |
| 14 | Board temperature | 1 s | warn > 85 deg C, fail > 105 deg C or unreadable | 1 | 0x0710, 0x0711 |
| 15 | Power rail | 100 ms | voltage warn outside 24-30.5 V, fail outside 22-32 V; current warn > 2.5 A, fail > 3.0 A | 2 | 0x0712 to 0x0715 |
| 16 | NVM page CRC | 1 s | read-back CRC-32 of the page differs from the CRC learned at start-up or after the last write | 1 | 0x0716 |

## 10. Fault injection (simulator)

The simulator command is `bus <bus> <lane> <fault> [value]`. `bus <bus> <lane> none` restores
one bus and `bus clear` restores all of them. The faults act on the transmitter or wire feeding
that lane (for the CCDL, on that lane's transmitter, so the partners detect it).

| Bus | Faults (default value) | Detected by |
|---|---|---|
| ahrs, adc, ra, gnss | `ber` (1e-3 per bit), `drop` (0.5), `babble`, `label` (XOR 0200), `ssm` (failure), `sdi` (wrong installation), `off` | parity, label, SDI, SSM, timeout; CBIT 0-2 |
| wrap | `ber`, `drop`, `off` | CBIT 3 |
| can | `ber`, `drop`, `babble` (an EEC-priority node, 50 % of arbitrations), `stuck` (frozen counters), `crc`, `rci`, `dlc`, `off` (cut stub), `busoff`, `echo` | E2E, ID, RCI, DLC, timeout, bus errors, passive, bus-off; CBIT 4-8 |
| ccdl | `ber`, `drop`, `babble`, `off` | FCS, abort, format at both partners; CBIT 9; FCS CCDL monitor |
| imu | `ber`, `stuck` (DATA_CNTR frozen), `off` | checksum, stale, transfer; CBIT 10 |
| ain, mag | `ber`, `off` | CRC, transfer; CBIT 11, 12 |
| i2c | `ber`, `nack` (1.0) | retries, NACK, agreement; CBIT 13 |
| board | `temp` (110 deg C), `volt` (20 V), `current` (3.5 A), `fram` (page 7, or the page given) | CBIT 14-16 |
| din | `switch` (engine 1 or 2) | `0x0601` |

`tests/scenarios/test_bus_faults.c` injects 38 of these on lane B in hover. For each one it
checks four things:

- the expected fault code appears on the faulty lane only, or on both partners for the CCDL;
- the CBIT test fails;
- the affected FCS sensor group goes invalid;
- the aircraft keeps flying.
