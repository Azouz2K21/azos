# ICD: avionics buses

This document controls every message between a flight control computer (FCC) lane and its
sensors, actuators, engines, airframe units, board devices and the other two lanes. The bit
layouts here match the encoders and decoders in `hal/drivers/` and `apps/fcs/src/fcs_ccdl.c`
(byte by byte, explicit bit positions, fixed-width types). Every bus constant comes from
`hal/drivers/bus_params.h`, which also gives each one's unit and meaning. The simulator models
(`sim/devices/`, `sim/mce.c`) use the same catalogue and the same encoders, so the SITL HAL
decodes real frames.

Requirements: HLR-HAL-020 to HLR-HAL-039, HLR-HAL-060 to HLR-HAL-069, HLR-HAL-100 and HLR-HAL-101
and HLR-FCS-210 to HLR-FCS-214 in `docs/do178c/SRS-HLR.md`. Tests: `tests/unit/test_buses.c` (protocol vectors and
the bus-load analysis), `tests/unit/test_act.c` (MCE protocol), `tests/unit/test_obstacles.c`
(obstacle list), `tests/unit/test_fcs.c` (CCDL layout and checks, fault log),
`tests/unit/test_vision.c` (vision report layout and checks) and
`tests/scenarios/test_bus_faults.c` (fault injection in the loop).

## 1. Architecture

Each lane has its own sensor set (installation 1, 2 or 3), its own three CAN buses (CAN-A,
CAN-B and CAN-E, the engine bus to the engine control units, [engine-bus.md](engine-bus.md)) and
its own board devices. The lanes share only the CCDL and the actuators, engines, gearbox monitors, fuel
quantity unit and mission data loader. Each of those has one independent channel per lane.
Lanes B and C are wired the same way as lane A.

```mermaid
flowchart LR
  subgraph LANE_A["FCC lane A (lanes B, C identical)"]
    direction TB
    HAL["SITL HAL / drivers<br/>a429 can e2e mce_icd hdlc spi i2c crc"]
  end
  AHRS["AHRS-1"] -- "A429 HS 100 kbit/s<br/>324 325 314" --> HAL
  ADC["Air data computer-1<br/>+ air data module"] -- "A429 HS<br/>203 206 212 242 246 211 263 264" --> HAL
  RA["Radar altimeter-1"] -- "A429 LS 12.5 kbit/s<br/>164" --> HAL
  GNSS["GNSS-1"] -- "A429 HS<br/>110 111 120 121 076 166 174 165 147 125" --> HAL
  HAL -- "A429 HS 350, two pages<br/>(maintenance word)" --> MR["Maintenance recorder"]
  HAL -. "wrap-around receiver 4" .-> HAL
  subgraph CANA["CAN-A 1 Mbit/s, ARINC 825, E2E: actuator bus"]
    MCE["MCE channel A<br/>FWD LEFT RIGHT TAIL"]
  end
  subgraph CANB["CAN-B 500 kbit/s, ARINC 825, E2E: engine and airframe bus"]
    EIU["EIU channel A<br/>ENG 1, ENG 2"]
    DMU["Drive-train monitor ch A"]
    FQU["Fuel quantity unit ch A"]
    MDL["Mission data loader ch A"]
  end
  HAL <--> CANA
  HAL <--> CANB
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

### Signal routing

Every signal reaches the flight software through a HAL read operation decoded from the bus
that carries it. There is no other path from a device model to the lane (the former register
pass-through of raw sensor, MCE, engine-monitoring, drive-train, fuel and route data is gone).

| Data | Bus | Messages | HAL read |
|---|---|---|---|
| Attitude and heading | A429 AHRS | 324 325 314 | `ahrs_read` |
| Computed air data | A429 ADC | 203 206 212 | `air_read` |
| Raw air data: total and static pressure, TAT, probe heater currents | A429 ADC | 242 246 211 263 264 | `air_read` (`p_total`, `p_static`, `tat`, `pitot_heat_a`, `tat_heat_a`) |
| Radio height | A429 RA | 164 | `radalt_read` |
| GNSS fix and magnetic variation | A429 GNSS | 110 111 120 121 076 166 174 165 147 | `gnss_read` (`mag_var`) |
| Rates, accelerations, IMU temperature, status bits, self-test | SPI CS0 | ADIS burst | `imu_read` (`temp`, `status`, `self_test`) |
| Inceptors, hydraulics | SPI CS1 | ADS frame | `inceptors_read`, `act_fb_read` (`hyd`) |
| Magnetic field | SPI CS2 | MAG frame | `mag_read` |
| Servo commands, MCE status | CAN-A | servo command, MCE status 1 and 2 | `act_write`, `act_fb_read` (`mce[]`) |
| Engine commands, N1, TOT, torque, oil pressure | CAN-B | engine command, engine data 1 and 2 | `engine_write`, `engine_read` |
| Engine monitoring: N2, fuel flow and pressure, oil temperature, chip, filter bypass | CAN-B | engine data 2 and 3 | `engine_mon_read` |
| Drive train: gearbox oil, chips, vibration, torque, tail gearbox output speed | CAN-B | drive train 1 to 3 | `drivetrain_read` |
| Fuel quantity and switches | CAN-B | fuel quantity, fuel switches | `fuel_read` |
| Electrical power system: bus voltages, generator and battery currents, battery charge, status | CAN-B | electrical voltage (4), electrical current (3), battery charge, electrical status | `elec_read` |
| Flight-management route | CAN-B | route segment | `route_read` |
| Obstacle list | CAN-B | obstacle segment | `obstacles_read` |
| Board temperature, rail, current, NVM | I2C | TMP117, INA226, FRAM | CBIT, `nvm_read`/`nvm_write` |
| Other lanes' sensors, commands and vision messages | CCDL | channels 0, 1 and 2 | `ccdl_recv` |
| Vision computer's sensed-obstacle report | RS-422 vision link (section 12) | report | `vis_recv` |

### Bus load (HLR-HAL-066)

Worst case: every frame at its longest (CAN fully stuffed, CCDL with every byte escaped) at
its catalogue interval. The A429, CAN and CCDL figures are computed from the schedule tables
by `bus_a429_load_pct`, `bus_can_load_pct` and `bus_ccdl_load_pct` (`hal/drivers/bus_icd.c`);
the unit test "buses: worst-case load of every bus within 50 %" fails if any of them exceeds
`BP_BUS_LOAD_MAX_PCT` (50 %). The design limit is 50 %; the CBIT alarm for a measured CAN load
stays at 70 % (`BP_CB_LOAD_PCT`).

| Bus | Physical | Rate | Per lane | Worst-case load | Measured in hover (lane A) |
|---|---|---|---|---|---|
| A429 AHRS | ARINC 429 HS | 100 kbit/s | receiver 0 | 9.0 % | 9.0 % |
| A429 ADC | ARINC 429 HS | 100 kbit/s | receiver 1 | 9.7 % | 9.7 % |
| A429 RA | ARINC 429 LS | 12.5 kbit/s | receiver 2 | 14.4 % | 14.4 % |
| A429 GNSS | ARINC 429 HS | 100 kbit/s | receiver 3 | 3.3 % | 3.3-3.6 % (10 or 11 fixes in a 1 s window) |
| A429 FCC out | ARINC 429 HS | 100 kbit/s | transmitter, looped to receiver 4 | 0.7 % | 0.7 % |
| CAN-A | CAN 2.0B, 29-bit IDs | 1 Mbit/s | actuator bus | 26.9 % | about 24 % |
| CAN-B | CAN 2.0B, 29-bit IDs | 500 kbit/s | engine and airframe bus | 48.0 % | about 42 % |
| CAN-E | CAN 2.0B, 29-bit IDs | 500 kbit/s | engine bus: supervision of the engine control units, their status ([engine-bus.md](engine-bus.md)) | 29.4 % | about 25 % |
| CCDL | RS-422 UART 8N1 | 10 Mbit/s | one transmitter wired to both partners | 16.2 % | about 7 % |
| SPI | 4-wire, CS0 IMU, CS1 ADC, CS2 MAG | 2 / 8 / 1 MHz | lane board | 3.1 % (bus time) | n/a |
| I2C | 2-wire, fast mode | 400 kHz | lane board | 2.8 % periodic (see note) | n/a |

An ARINC 429 word occupies 36 bit times: 32 bits plus a 4-bit gap. The CCDL figure is the two
messages of each minor frame, 252 and 173 bytes, as frames of 520 and 362 bytes with every
byte escaped, and the vision message of each major frame, 255 bytes, as a frame of 526 bytes. SPI: 88 us (IMU) and 30 us (ADC) every 6.25 ms and 120 us (MAG) every 10 ms.
I2C, periodic: power rail (three register reads) every 100 ms, board temperature every 1 s and
one 1 KiB NVM page check (16 chunks of 64 bytes) every 1 s, about 11.4 kbit/s. Note: an NVM
write (a fault-log record, an AZOS NVM fault record) is followed by a read-back of each 1 KiB
page it touched (about 10 kbit per page); a burst of fault-log writes is not bounded by this
analysis (see the open items).

### Timing model (simulator)

- **Before each lane's 625 us tick** (`buses_lane_pre`), the simulator does four things. It
  sets the lane's timer. The sensor LRUs put their words on the ARINC 429 lines at their own
  rates, with per-instance phase offsets. Words and CAN frames whose transmission has ended are
  delivered to the receivers. The discretes and the NR capture are set.
- **During the tick**, SPI and I2C devices answer synchronously when the HAL clocks them.
- **After all ticks** (`buses_step`), each CAN bus arbitrates bit by bit in time, by identifier,
  including bit stuffing, error frames and the TEC/REC rules. The MCE channels (CAN-A) and the
  EIU, DMU, FQU and MDL nodes (CAN-B) then transmit and receive. The CCDL UART then moves at
  most 625 bytes per tick. Last comes the FCC's ARINC 429 output.
- **At power-up** the receivers are primed, so the FCS starts with valid data.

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
  send NCD; a failed radar altimeter or GNSS receiver sends failure warning);
- it decoded without error.

A HAL read returns `HAL_OK` only when every label it uses is valid. Otherwise it returns
`HAL_E_INVALID`, which clears the FCS sensor-group valid bit. The radar altimeter's read returns
`HAL_E_NCD` instead for a fresh label with NCD, and the lane sets `FCS_CCDL_RA_NCD` in its sensor
message: in flight the lanes take it as no track (out of range), not failed, unless another radar
tracks below 600 m (`FNP_RA_OOR_MIN`, HLR-FCS-136, HLR-FCS-350); when no radar tracks and the
height without the radar does not confirm 600 m, the height above ground is declared invalid
(HEIGHT INVALID, HLR-FCS-351).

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
| 242 | ADC | Total (pitot) pressure, raw | BNR | 20 (bits 9-28) | 0.001953 hPa | 2048 hPa | no | 20 ms | `hal_air_t.p_total` (Pa) | 2 ms |
| 246 | ADC | Static pressure, uncorrected, raw | BNR | 20 (bits 9-28) | 0.001953 hPa | 2048 hPa | no | 20 ms | `hal_air_t.p_static` (Pa) | 2 ms |
| 211 | ADC | Total air temperature | BNR | 11 | 0.25 deg C | ±512 deg C | yes | 100 ms | `hal_air_t.tat` | 2 ms |
| 263 | ADC | Pitot probe heater current | BNR | 12 | 0.0078 A | 32 A | yes | 200 ms | `hal_air_t.pitot_heat_a` | 2 ms |
| 264 | ADC | Air temperature probe heater current | BNR | 12 | 0.0078 A | 32 A | yes | 200 ms | `hal_air_t.tat_heat_a` | 2 ms |
| 164 | RA | Radio height | BNR | 16 | 0.125 ft | 8192 ft | yes | 20 ms | `hal_radalt_t.height` | 5 ms |
| 110 | GNSS | Latitude, coarse: top 21 bits of the 32-bit position code | BNR | 20 | 2^11 codes | ±180 deg | no | 100 ms | `hal_gnss_t.pos.lat` | 10 ms |
| 120 | GNSS | Latitude, fine: next 11 bits, at bits 18-28 | FINE | 11 | 1 code (pi/2^31 rad) | n/a | yes | 100 ms | `hal_gnss_t.pos.lat` | 10 ms |
| 111 | GNSS | Longitude, coarse | BNR | 20 | 2^11 codes | ±180 deg | no | 100 ms | `hal_gnss_t.pos.lon` | 10 ms |
| 121 | GNSS | Longitude, fine | FINE | 11 | 1 code | n/a | yes | 100 ms | `hal_gnss_t.pos.lon` | 10 ms |
| 076 | GNSS | Altitude (MSL) | BNR | 20 | 0.125 ft | ±131072 ft | no | 100 ms | `hal_gnss_t.alt` | 10 ms |
| 166 | GNSS | N-S velocity, + true north | BNR | 15 | 0.125 kt | ±4096 kt | yes | 100 ms | `hal_gnss_t.vel_n` | 10 ms |
| 174 | GNSS | E-W velocity, + true east | BNR | 15 | 0.125 kt | ±4096 kt | yes | 100 ms | `hal_gnss_t.vel_e` | 10 ms |
| 165 | GNSS | Vertical velocity, + up | BNR | 15 | 1 ft/min | ±32768 ft/min | yes | 100 ms | `hal_gnss_t.vel_d` | 10 ms |
| 147 | GNSS | Magnetic variation, + east (WMM2025 at the position) | BNR | 15 | 0.005493 deg | ±180 deg | yes | 100 ms | `hal_gnss_t.mag_var` (rad) | 10 ms |
| 125 | GNSS | UTC hh mm.m | BCD | 5 digits | 0.1 min | 0-23:59.9 | yes | 1 s | monitor only | 10 ms |
| 350 | FCC out | Maintenance word, paged (below) | DIS | 19 | n/a | n/a | yes | 50 ms (each page 100 ms) | maintenance recorder; wrap-around to receiver 4 | 1 ms |

`air_read` returns `HAL_OK` only when all eight ADC labels are valid.

### Maintenance word, label 350 (HLR-HAL-067)

Two pages are sent in turn every 50 ms, so each of the 17 CBIT tests (§9) is reported at
10 Hz.

| Bits | Content |
|---|---|
| 10-11 | Sequence count, +1 every word |
| 12 | Page: 0 tests 0-15, 1 tests 16-31 |
| 13-28 | Bit i: CBIT test 16 × page + i declared failed (page 1: only bit 13, test 16, is used) |
| 29-30 | SSM normal |

The word sent is the word expected back on the wrap-around receiver (CBIT test 3). The ground
station decodes both pages in its BUS tab.

GNSS position:

- **Position code.** The latitude and the longitude (WGS-84) are each a 32-bit two's-complement
  code with an LSB of pi / 2^31 rad (9.3 mm of latitude), north and east positive; 180 deg east
  and west are the same code, so longitude differences wrap by themselves. The coarse word
  carries code >> 11 (20 bits and a sign). The fine word carries code & 0x7FF.
- **Fix acceptance.** A fix is used only when all eight position, altitude and velocity labels
  are valid and arrived within 5 ms of the latitude word (`BP_GNSS_BURST_US`). A torn fix is
  rejected (`0x0109`).
- **No local frame.** `gnss_read` gives the two codes as they are (`hal_gnss_t.pos`, a
  `hal_geo_t`). The flight software keeps positions as codes and computes metres from their
  differences only (HLR-FCS-250, [long-range-navigation.md](../design/long-range-navigation.md)).
  The velocities are along true north and east at the position.

Verified vector: code 0x25555555 → coarse 0x04AAAA, fine 0x555.

## 3. CAN 2.0B with ARINC 825 (CAN-A, CAN-B and CAN-E of each lane, HLR-HAL-060)

| Bus | Rate | Nodes | Traffic |
|---|---|---|---|
| CAN-A (`BP_CAN_A`) | 1 Mbit/s | FCC lane x, MCE channel x of the four actuators | servo commands, MCE status 1 and 2 |
| CAN-B (`BP_CAN_B`) | 500 kbit/s | FCC lane x, EIU channel x of both engines, DMU, FQU and MDL channel x | engine commands, engine data 1 to 3, drive train 1 to 3, fuel quantity and switches, route and obstacle segments |
| CAN-E (`BP_CAN_E`) | 500 kbit/s | FCC lane x, both channels of both engine control units | supervision of the units, their status 1 and 2 ([engine-bus.md](engine-bus.md)) |

Each bus has its own controller, receive FIFO, transmit queue, error counters, faults (detail
carries the bus) and CBIT results. A babbling or failed CAN-B node cannot delay a servo
command.

### Identifier (29 bits)

| Bits | 28-26 | 25-19 | 18 | 17 | 16 | 15-2 | 1-0 |
|---|---|---|---|---|---|---|---|
| Field | LCC | FID | RSD | LCL | PVT | DOC | RCI |
| Value | 2 (normal operation) | sender's function code | 0 | 1 (never gatewayed) | 0 | data object code + instance | lane (A 0, B 1, C 2) |

Function codes: FCC 27, FQU 28, MDL 46, DMU 63, MCE 67, EIU 73.

ID = base(FID) + ((DOC + instance) << 2) + lane. The bases are:

| Sender | Base |
|---|---|
| FCC | `0x08DA0000` |
| FQU | `0x08E20000` |
| MDL | `0x09720000` |
| DMU | `0x09FA0000` |
| MCE | `0x0A1A0000` |
| EIU | `0x0A4A0000` |

Verified vector: servo command, instance 0, lane B → `0x08DA0801`.

Priority follows the identifier: FCC commands first, then fuel, route and obstacle segments,
drive train, MCE and EIU.

### Payload and end-to-end protection (HLR-HAL-023)

| Byte | Content |
|---|---|
| 0 | CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF) over the data ID (DOC \| RCI << 14, low byte first) and bytes 1..n−1 |
| 1 | Bits 0-3: alive counter 0..14 (15 never sent). Bits 4-7: message flags |
| 2-3, 4-5, 6-7 | Fields 0, 1, 2: 16-bit big-endian, int16 or uint16 × LSB (route and obstacle segments: bytes) |

The receiver rejects the following, each with its own fault code:

- a wrong CRC (corruption or masquerade): `0x0201`;
- a repeated counter (stuck sender): `0x0202`;
- a counter jump of more than 2: `0x0203`.

A jump of exactly 2 means one message was lost; the data is still accepted and `0x020D` is
reported. The receiver also rejects an unknown identifier (`0x0204`), the RCI of another lane
(`0x0205`) and a wrong DLC (`0x0206`). A route segment out of turn restarts the route
assembly (`0x020F`); a route header with more than `HAL_ROUTE_MAX` waypoints is `0x0210`. An
obstacle segment out of turn restarts the obstacle list assembly (`0x0211`); an obstacle list
with more than `HAL_OBST_MAX` obstacles (`0x0212`), a wrong CRC-32 (`0x0213`) or a bad value
(`0x0214`) is refused.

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
| Extended frame, 6 bytes | 140 bits |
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
fixed-priority analysis (Davis et al. 2007, with the busy-period check) with all frames fully
stuffed, at the utilisations of the bus-load table. Commands carry 625 us of release jitter.
The worst case is reached by the last instance of each message.

**CAN-A, 1 Mbit/s** (1920 frames/s, 26.9 %)

| Message | DOC | Inst. | Direction | DLC | Interval | Worst-case response | Flags (byte 1, bits 4-7) | Fields |
|---|---|---|---|---|---|---|---|---|
| Servo command | 0x200 + actuator (0 FWD, 1 LEFT, 2 RIGHT, 3 TAIL) | 4 | FCC → MCE | 4 | 6.25 ms | 1.26 ms | 0x10 engage, 0x20 reset latched faults | position int16, 1/32767 (−1..1) |
| MCE status 1 | 0x280 + actuator | 4 | MCE → FCC | 6 | 6.25 ms (2.5 ms after each command) | 1.20 ms | 0x10 LVDT valid | LVDT position int16 1/32767; command echo int16 1/32767 |
| MCE status 2 | 0x2A0 + actuator | 4 | MCE → FCC | 8 | 6.25 ms (3.05 ms after each command) | 1.84 ms | discretes: 0x10 bypass 1, 0x20 bypass 2, 0x40 engage discrete seen, 0x80 EMA | BIT word uint16 (bits 0-15 of `HAL_MCE_BIT_*`); link word uint16: bits 0-2 channels heard on the intra-actuator link, bits 8-9 state (0 test, 1 standby, 2 engaged, 3 failed), bit 10 backup mode (the channel follows the backup control unit, §11), bit 11 backup available, bit 12 the lane's monitor able to check, bit 13 the lane's monitor tripped (§11, lane monitor link); current int16 0.001 A |

**CAN-B, 500 kbit/s** (1605 frames/s, 48.0 %)

| Message | DOC | Inst. | Direction | DLC | Interval | Worst-case response | Flags (byte 1, bits 4-7) | Fields | HAL destination |
|---|---|---|---|---|---|---|---|---|---|
| Engine command | 0x300 + engine | 2 | FCC → EIU | 4 | 6.25 ms | 1.43 ms | 0x10 starter, 0x20 igniters, 0x40 fuel shut-off valve open | fuel demand uint16, 1/65535 of maximum | EIU fuel metering |
| Engine data 1 | 0x380 + engine | 2 | EIU → FCC | 8 | 5 ms | 3.56 ms | 0x10 valid | N1 uint16 0.01 %; TOT int16 0.1 deg C; torque int16 0.01 % | `hal_engine_sens_t` |
| Engine data 2 | 0x390 + engine | 2 | EIU → FCC | 6 | 20 ms | 4.12 ms | 0x10 valid, 0x20 chip, 0x40 filter impending bypass, 0x80 monitoring valid | oil pressure uint16 0.01 bar; oil temperature int16 0.1 deg C | `hal_engine_sens_t.oil_press`; `hal_engine_mon_t.oil_temp`, `.chip`, `.filter_bypass` |
| Engine data 3 | 0x3A0 + engine | 2 | EIU → FCC | 8 | 5 ms | 4.76 ms | 0x10 valid, 0x20 fuel metering unit on its reversion governor (position switch of the transfer valve) | N2 uint16 0.01 %; fuel flow uint16 0.1 kg/h; fuel pressure uint16 0.01 bar | `hal_engine_mon_t.n2`, `.fuel_flow`, `.fuel_press`, `.fuel_rev` |
| Drive train 1 | 0x3C0 | 1 | DMU → FCC | 8 | 100 ms | 2.32 ms | 0x10 valid, 0x20 MGB chip, 0x40 TGB chip | MGB oil pressure uint16 0.01 bar; MGB oil temperature int16 0.1 deg C; TGB oil temperature int16 0.1 deg C | `hal_drivetrain_t` |
| Drive train 2 | 0x3C1 | 1 | DMU → FCC | 8 | 100 ms | 2.64 ms | 0x10 valid | main rotor 1/rev, n/rev and tail shaft vibration, uint16 0.001 in/s | `hal_drivetrain_t.vib_*` |
| Drive train 3 | 0x3C2 | 1 | DMU → FCC | 6 | 100 ms | 2.92 ms | 0x10 valid | MGB torque int16 0.01 %; tail gearbox output speed uint16 0.01 % (of its speed at 100 % NR) | `hal_drivetrain_t.mgb_torque`, `.tr_speed` |
| Fuel quantity | 0x3D0 | 1 | FQU → FCC | 8 | 200 ms | 1.12 ms | 0x10 valid | main, supply 1, supply 2 tanks uint16 0.1 kg | `hal_fuel_t.qty` |
| Fuel switches | 0x3D1 | 1 | FQU → FCC | 4 | 200 ms | 1.36 ms | 0x10 valid | switch word: bits 0-1 low level 1, 2; bits 2-3 boost pressure 1, 2; bits 4-5 transfer pressure 1, 2 | `hal_fuel_t.low_level`, `.boost_press`, `.xfer_press` |
| Route segment | 0x3E0 | 1 | MDL → FCC | 8 | 5 ms | 1.68 ms | 0x10 a route is loaded | byte 2 segment index, bytes 3-7 five route bytes | `hal_route_t` (`route_read`) |
| Obstacle segment | 0x3E1 | 1 | MDL → FCC | 8 | 10 ms | 2.00 ms | 0x10 an obstacle list is loaded | byte 2 segment index, bytes 3-7 five obstacle list bytes | `hal_obstacles_t` (`obstacles_read`) |
| Electrical voltage | 0x3F0 + bus (0 DC BUS 1, 1 DC BUS 2, 2 ESS BUS, 3 BATT BUS) | 4 | EPM → FCC | 4 | 200 ms | 7.80 ms | 0x10 valid | voltage uint16 0.01 V | `hal_elec_t.bus_volts`, `.bat_volts` (`elec_read`) |
| Electrical current | 0x3F8 + source (0 GEN 1, 1 GEN 2, 2 battery) | 3 | EPM → FCC | 4 | 200 ms | 8.52 ms | 0x10 valid | current int16 0.1 A (battery: positive when discharging) | `hal_elec_t.gen_amps`, `.bat_amps` |
| Battery charge | 0x3FC | 1 | EPM → FCC | 4 | 200 ms | 8.76 ms | 0x10 valid | state of charge uint16 0.01 % | `hal_elec_t.bat_soc` |
| Electrical status | 0x3FD | 1 | EPM → FCC | 4 | 200 ms | 9.00 ms | 0x10 valid | status word (`HAL_ELEC_ST_*`): bit 0 generator 1 on line, 1 generator 2 on line, 2 battery connected, 3 bus tie 1 closed, 4 bus tie 2 closed, 5 shed bus 1 connected, 6 shed bus 2 connected, 7 external power, 8 a contactor held open by its protection | `hal_elec_t.status` |

The electrical power monitor (EPM) has the function code 124, above every other node of CAN-B,
so its nine short frames have the lowest priority of the bus: the worst-case responses of the
other messages are unchanged (they already count one longest frame of blocking). A function code
of 24 (ATA 24) would put the electrical data above the engine commands and take them outside
their 2 ms budget.

Latency budgets:

| Messages | Budget |
|---|---|
| Commands, from FCC write to node acceptance | 2 ms |
| MCE statuses | 2.5 ms |
| Electrical data (EPM) | 20 ms |
| All other messages | 5 ms |

Every worst-case response above is inside its budget. Each lane sends 6 messages (4 on CAN-A,
2 on CAN-B) and receives 30 (8 on CAN-A, 22 on CAN-B).

### Route segments (HLR-HAL-065)

The route is geodetic: scaled integers, little-endian, signed values in two's complement, in
the order of its CRC (`fcs_fms_route_crc`):

| Offset | Bytes | Field | Type | Unit, range |
|---|---|---|---|---|
| 0 | 4 | Upload number (`id`) | u32 | 1 and up; changes with every upload |
| 4 | 1 | Waypoint count (`n`) | u8 | 1 to `HAL_ROUTE_MAX` (16) |
| 5 | 4 | Reference point latitude (`ref.lat`) | s32 | position code (pi / 2^31 rad), within ±89 deg |
| 9 | 4 | Reference point longitude (`ref.lon`) | s32 | position code |
| 13 | 4 | Reference elevation (`ref_elev_cm`) | s32 | cm above mean sea level, −500 m to 6000 m |
| 17 + 19 i | 19 | Waypoint i, i = 0 to n − 1 (table below) | | |
| 17 + 19 n | 4 | CRC-32 (reflected 0xEDB88320, init and xorout 0xFFFFFFFF) of bytes 0 to 16 + 19 n | u32 | |

| Offset in the waypoint | Bytes | Field | Type | Unit, range |
|---|---|---|---|---|
| 0 | 4 | Latitude (`pos.lat`) | s32 | position code, within ±89 deg |
| 4 | 4 | Longitude (`pos.lon`) | s32 | position code |
| 8 | 4 | Altitude (`alt_cm`) | s32 | cm above mean sea level, −500 m to 6000 m |
| 12 | 4 | Minimum safe altitude of the leg to this waypoint (`msa_cm`); at the landing point, the go-around terrain minimum | s32 | cm above mean sea level, −500 m to 6000 m; 0x80000000 (`HAL_ROUTE_MSA_NONE`): none declared |
| 16 | 2 | Ground speed on the leg to this waypoint (`spd_cms`) | u16 | cm/s, 5 to 75 m/s |
| 18 | 1 | Type (`type`) | u8 | 0 fly-by, 1 fly-over, 2 hover, 3 landing point (last) |

At the landing point (type 3) `msa_cm` is not a minimum of the approach: it is the go-around
terrain minimum, the highest terrain under any go-around racetrack the flight computers may fly
from the final plus the go-around clearance (HLR-FCS-343; the simulator's planner fills it from
its terrain grids with `route terrain on`, `sim/route_plan.c`). A racetrack whose turns would be
below it is not flown: the go-around climbs straight ahead to it. `HAL_ROUTE_MSA_NONE` means the
loader did not check the terrain there (manual routes, mission files and older loaders): the
racetrack is flown with the obstacles checked and the status says the terrain was not
(`FLT_FMS_GA_NO_TERRAIN`). A value out of −500 m to 6000 m refuses the route like any other
minimum; a value in range is accepted whatever the approach's altitudes, the CRC covering it.

The reference point is the departure: the centre of the frame of the route's obstacle list
(below) and, with its elevation, the datum of the obstacle heights and the departure aerodrome
elevation. A waypoint may be up to 4000 km from it and a leg up to 4000 km long (`FMS_POS_MAX`).
Pad bytes and unused waypoints are not sent and do not count in the CRC. Segment k carries
bytes 5k to 5k + 4 (zero after the end). The loader sends segments 0 to the last in turn and
again, so a 16-waypoint route (325 bytes, 65 segments) is repeated every 0.33 s.

Check vector (`tests/unit/test_fms.c`, built independently of the encoder): the waypoint count
is at byte 4, the top byte of a reference longitude of 122.6 deg W (byte 12) is 0xA8, and a
waypoint without a minimum has 0x80 in byte 15 of its 19.

The HAL stores each expected segment; segment 0 gives the length from the waypoint count (a
count above `HAL_ROUTE_MAX` is reported, `0x0210`, and restarts). A segment out of turn restarts
the assembly and is reported (`0x020F`). A clear valid flag (no route loaded) forgets the route. `route_read`
returns the last complete route while the route message is fresh; the flight management checks
the route CRC itself (HLR-FCS-121).

### Obstacle segments (HLR-HAL-068, HLR-HAL-069)

The mission data loader sends with every route the obstacle list of the mission area, under the
route's upload number: an empty list when there are no obstacles, or when the ground station is
set not to tell the flight computers about them. Each obstacle is a vertical prism: a box (a wall
is a thin box) or a vertical cylinder, from its bottom to its top above the route's reference
elevation, in the frame of the route's reference point: metres north and east of it on the
azimuthal-equidistant projection about it (the simulator's flat world when the reference point
is its origin; [long-range-navigation.md](../design/long-range-navigation.md) section 4). A
bottom above 0 leaves a gap
under it (a bridge, an overhang, the roof of a tunnel). The group byte ties the walls and roof of
a channel together for the ground-station editor; the flight software does not use it.

The list is serialised by `obst_icd_encode` (`hal/drivers/obst_icd.c`: the one encoder, decoder,
CRC and check, shared by the HAL, the loader model and the flight software), integers least
significant byte first, floats as their IEEE-754 bits:

| Offset | Bytes | Field | Type | Unit, range |
|---|---|---|---|---|
| 0 | 4 | Upload number (`id`), that of the route | u32 | 1 and up |
| 4 | 1 | Obstacle count (`n`) | u8 | 0 to `HAL_OBST_MAX` (32) |
| 5 + 30 i | 30 | Obstacle i, i = 0 to n − 1 (table below) | | |
| 5 + 30 n | 4 | CRC-32 (ISO-HDLC: reflected 0xEDB88320, init and xorout 0xFFFFFFFF) of bytes 0 to 4 + 30 n | u32 | |

| Offset in the obstacle | Bytes | Field | Type | Unit, range |
|---|---|---|---|---|
| 0 | 1 | Kind (`kind`): 0 box, 1 vertical cylinder | u8 | `HAL_OBST_*` |
| 1 | 4 | Centre north (`n`) | f32 | m, ±4000000 |
| 5 | 4 | Centre east (`e`) | f32 | m, ±4000000 |
| 9 | 4 | Half length along the heading (`half_len`); cylinder: radius | f32 | m, above 0 to 5000 |
| 13 | 4 | Half width across the heading (`half_wid`); cylinder: equal to the radius | f32 | m, above 0 to 5000 |
| 17 | 4 | Heading of the length axis (`hdg_deg`) | f32 | deg true, 0 to below 360 |
| 21 | 4 | Bottom above the reference elevation (`bottom`) | f32 | m, −1000 and up |
| 25 | 4 | Top above the reference elevation (`top`) | f32 | m, above the bottom, up to 10000 |
| 29 | 1 | Editor group (`group`), 0 none | u8 | 0 to 255 |

Pad bytes of `hal_obst_t` and unused entries are not sent and do not count in the CRC. The
longest list (32 obstacles) is 969 bytes, 194 segments. Segment k carries bytes 5k to 5k + 4 in
bytes 3-7 (zero after the end) and its index in byte 2; the loader sends segments 0 to the last
in turn and again, one every 10 ms, so a full list repeats every 1.94 s and an empty list
(9 bytes, two segments) every 20 ms.

Check vectors (computed independently of the encoder, in `tests/unit/test_obstacles.c`): the
empty list with upload number 1 is `01 00 00 00 00` with CRC `0xFB42DEAD`; upload number 7 with
a box (group 3, north 100, east −50, half sizes 20 and 2.5, heading 45, bottom 0, top 60) and a
cylinder (north −300.5, east 400.25, radius 15, heading 0, bottom 10, top 120) has CRC
`0x3FEDBE6D`.

The HAL stores each expected segment; segment 0 gives the length from the obstacle count (a
count above `HAL_OBST_MAX` refuses the list, `0x0212`). A segment out of turn restarts the
assembly and is reported (`0x0211`, detail segment << 8 | expected segment). When the length is
complete the list is decoded and checked (`obst_icd_decode`). The whole list is refused when its
CRC-32 does not match (`0x0213`, detail the upload number) or when an obstacle has an unknown
kind, a centre, size or heading out of range or not finite, a bottom below −1000 m, a top above
10000 m or a top not above its bottom (`0x0214`, detail obstacle index << 8 | check: 3 kind,
4 position, 5 size, 6 heading, 7 heights). `obstacles_read` returns the last list accepted while
the obstacle message is fresh (30 ms) and no list has been refused since, and `HAL_E_INVALID`
otherwise; a clear valid flag (no list loaded) forgets the list. An empty list is a valid upload
(`HAL_OK` with `n` = 0).

### MCE protocol (HLR-HAL-062)

One definition, one encoder and decoder: `hal/drivers/mce_icd.c`, used by the FCC HAL
(`act_write`, `act_fb_read`) and by the simulated MCE firmware (`sim/mce.c`). The functions
fill or read bytes 1-7; bytes 0-1 (CRC-8 and counter) are the E2E protection of
`e2e_protect`/`e2e_check` with the data ID of the message instance and lane.

| Frame | Encode | Decode | Acceptance |
|---|---|---|---|
| Servo command | `mce_icd_cmd_encode`: position saturated to ±1, flags engage and reset | `mce_icd_cmd_decode`: false for a position beyond ±1.05 (`BP_MCE_CMD_RANGE`) | MCE: a repeated counter is not a new command; a counter jump with an intact frame is used; a wrong CRC, a wrong length or a position out of range counts as an invalid command (`HAL_MCE_BIT_CMD_INVALID` after 4 in a row) |
| MCE status 1 | `mce_icd_sts1_encode` | `mce_icd_sts1_decode`: false when the LVDT-valid flag is clear | HAL: E2E; the position is valid only with the flag |
| MCE status 2 | `mce_icd_sts2_encode` | `mce_icd_sts2_decode` | HAL: E2E; `hal_mce_status_t.seq` counts the status 2 frames accepted |

The HAL gives for each actuator (`hal_act_fb_t.mce[]`): state, discretes, BIT word, link bits
and current of the latest status 2, position and command echo of the latest status 1, the
number of status 2 frames accepted (`seq`) and the larger count of frames rejected in a row
(`rejects`). The FCS accepts a status when `seq` changes and declares the channel LOST after 3
frames without one or after 3 rejects in a row (HLR-FCS-171).

Channel model: see `docs/design/actuators-mce.md`. The lane's servo ENGAGE relay coil is fed
through an interlock loop that closes only while each of the lane's four MCE bus interfaces
receives fresh servo commands, so a lane that loses CAN-A (bus-off, cut, babbling node)
disengages its own servo drive; the other two lanes keep flying. A channel that its lane
commands to standby (engage flag clear) does not open the loop.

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
| Channel | 1 | 0 sensors, 1 commands, 2 vision |
| Information | 1-256 | application message (below) |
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

### Application messages, layout version 7 (HLR-FCS-210, HLR-FCS-253, HLR-FCS-231, HLR-FCS-301, HLR-FCS-136)

Serialised byte by byte by `fcs_ccdl_sens_encode` and `fcs_ccdl_cmd_encode`
(`apps/fcs/src/fcs_ccdl.c`, serialiser `fcs_ser.c`): integers little-endian, floats as their
IEEE-754 bits little-endian, positions as two signed 32-bit position codes (latitude, then
longitude, two's complement), no padding; the layout does not depend on the C structures. The
constants are in `apps/fcs/include/fcs_ccdl_params.h`. Version 4 replaced the three positions
that version 3 carried as single-precision metres (GNSS, selected waypoint, position-hold
reference) by position codes; the sizes did not change. Version 5 added the tail rotor drive
flags at the end of the command message, which grew from 172 to 173 bytes. Version 6 added
channel 2, the vision message (`fcs_vis_msg_encode`, `apps/fcs/src/fcs_vis.c`); channels 0 and 1
did not change. Version 7 gave the sensor message's validity word its top bit,
`FCS_CCDL_RA_NCD` (0x8000): this lane's radar altimeter sends no computed data; the sizes did
not change.

| Offset | Bytes | Header field (both messages) |
|---|---|---|
| 0 | 1 | Layout version, `FCS_CCDL_VERSION` = 6 |
| 1 | 1 | Type: `'S'` (0x53) sensors, `'C'` (0x43) commands, `'V'` (0x56) vision |
| 2 | 1 | Sending lane (0 A, 1 B, 2 C) |
| 3 | 1 | Sender's lane state |
| 4 | 4 | Sequence number, u32, +1 every message |
| n − 4 | 4 | CRC-32 (`azos_crc32`, from 0) of bytes 0 .. n − 5 |

**Channel 0, sensor message** (`ccdl_sensor_msg_t`, 252 bytes, every minor frame):

| Offset | Bytes | Fields |
|---|---|---|
| 8 | 2 | valid: sensor-group bits (u16, bit `SG_*`); bit 15 `FCS_CCDL_RA_NCD`: the radar altimeter sends no computed data (out of track; its group bit is then clear) |
| 10 | 28 | IMU p, q, r (rad/s), ax, ay, az (m/s²), temperature (deg C) |
| 38 | 3 | IMU status bits (u16), self-test result (u8) |
| 41 | 12 | AHRS phi, theta, psi (rad) |
| 53 | 32 | air: ias, baro_alt, baro_rate, p_total, p_static, tat, pitot_heat_a, tat_heat_a |
| 85 | 4 | radio height (m) |
| 89 | 8 | GNSS latitude and longitude (position codes, s32) |
| 97 | 20 | GNSS alt, vel_n, vel_e, vel_d, magnetic variation (rad) |
| 117 | 16 | inceptors lon, lat, coll, ped |
| 133 | 4 | rotor speed (%) |
| 137 | 32 | engines 1, 2: N1, TOT, torque, oil pressure |
| 169 | 12 | magnetic field bx, by, bz (nT) |
| 181 | 24 | actuator positions (4), hydraulic pressures (2) |
| 205 | 4 | bus voltage |
| 209 | 12 | selections (3): heading, altitude, speed |
| 221 | 8 | selected waypoint: latitude and longitude (position codes, s32) |
| 229 | 4 | buttons (u32) |
| 233 | 7 | WOW, engine switches 1, 2, MAINT, DIRECT, raw-data valid, route validation result (u8 each) |
| 240 | 8 | route upload number, route CRC (u32) |
| 248 | 4 | CRC-32 |

**Channel 1, command message** (`ccdl_cmd_msg_t`, 173 bytes, every minor frame):

| Offset | Bytes | Fields |
|---|---|---|
| 8 | 4 | engaged, vote-out ballot, phase, law (u8 each) |
| 12 | 2 | autopilot modes (u16) |
| 14 | 16 | servo commands before voting (4) |
| 30 | 16 | integrator states (4) |
| 46 | 44 | guidance states (11) |
| 90 | 8 | position-hold reference: latitude and longitude (position codes, s32) |
| 98 | 3 | cue source, cue flags, cue stop (u8 each) |
| 101 | 12 | cue values (3) |
| 113 | 32 | actuator channel requests (32 × u8) |
| 145 | 8 | FMS active route upload number and CRC (u32; 0 without a loaded route) |
| 153 | 2 | FMS active path point, FMS mission phase (u8) |
| 155 | 8 | FMS latest obstacle list: upload number and CRC (u32; 0 for none) |
| 163 | 1 | its check (`obst_icd_result_t`, 0 valid) |
| 164 | 4 | FMS path CRC (u32; 0 without a path; the route CRC when the route is flown as uploaded) |
| 168 | 1 | tail rotor drive flags of the sender (u8, `TLB_*`): bit 0 tail gearbox speed low, 1 yaw not answering, 2 this lane detects the failure, 3 failure latched, 4 engines commanded to idle, 5 hover modes not available, 6 speed evidence alone |
| 169 | 4 | CRC-32 |

**Channel 2, vision message** (`fcs_vis_msg_t`, 255 bytes, every major frame, sent by the flight
management process after its step; design in [sensed-obstacles.md](../design/sensed-obstacles.md)):

| Offset | Bytes | Fields |
|---|---|---|
| 8 | 1 | offered: 1 when the sender accepted a report from its vision link within 150 ms (`FVS_FRESH_MS`), else 0 and the report fields are 0 |
| 9 | 4 | the report's message counter (u32) |
| 13 | 4 | its frame counter (u32) |
| 17 | 4 | its exposure, ms (u32) |
| 21 | 1 | its status bits (`HAL_VIS_ST_*`) |
| 22 | 1 | its obstacle count (0 to 8; above 8 the message offers no report) |
| 23 + 28 i | 28 | obstacle i (8, zero beyond the count): identity, confidence, flags, age (u8 each), latitude and longitude (position codes, s32), half length, half width, heading, top (f32): the report's fields in its order (section 12) |
| 247 | 4 | CRC-32 of the sender's kept sensed obstacles (`fcs_vis_set_t::crc`, 0 for none) |
| 251 | 4 | CRC-32 |

| Channel | Message | Information | Wire bytes, no escapes / every byte escaped | Interval | Age |
|---|---|---|---|---|---|
| 0 | sensors | 252 bytes | 261 / 520 | 6.25 ms (every minor frame) | ≤ 1.25 ms (two ticks) |
| 1 | commands | 173 bytes | 182 / 362 | 6.25 ms | ≤ 1.25 ms |
| 2 | vision | 255 bytes | 264 / 526 | 25 ms (every major frame) | one major frame: voted in the receiver's next step |

### Receive checks (HLR-FCS-211)

`fcs_ccdl_sens_decode`, `fcs_ccdl_cmd_decode` and `fcs_vis_msg_decode` check, in this order, and
stop at the first failure; a rejected message changes nothing in the receiver:

| Check | Result | FCS fault | Code |
|---|---|---|---|
| Length equals the message length | `FCS_CCDL_E_LENGTH` | `FLT_CCDL_LENGTH` | 300 |
| CRC-32 trailer matches | `FCS_CCDL_E_CRC` | `FLT_CCDL_CRC` | 301 |
| Layout version is 6 | `FCS_CCDL_E_VERSION` | `FLT_CCDL_VERSION` | 302 |
| Type matches the channel | `FCS_CCDL_E_TYPE` | `FLT_CCDL_TYPE` | 303 |
| Sending-lane field is the link's lane | `FCS_CCDL_E_LANE` | `FLT_CCDL_LANE` | 304 |

Then the sequence number must be newer than the last accepted (modulo 2^32, within half the
range); after the link has been lost any new number is taken. A reject sets bit `1 << result`
of the link's indication, held for 16 frames (`FCS_CCDL_REJ_HOLD`) and sent to the health
partition in the FCS status; the fault detail is channel × 16 + sending lane.

### Flight-management equalisation (HLR-FCS-212, HLR-FCS-213)

Each lane compares, at the start of its 40 Hz FMS step, its own active route, path (by its CRC),
active path point and phase with those in the latest command message of each other operating
lane whose message is fresh. Every lane plans its path round the obstacles from the same inputs
rounded to 1 m and 1 m/s, so the lanes find the same path.

- **Obstacle list.** A lane uses the obstacle list of its loaded route only when every other
  fresh, operating lane reports the same upload number and CRC with a valid check; a
  disagreement lasting 1 s (`FMS_AGREE_MS`) raises `FLT_FMS_OBST_MISMATCH` (312; detail: bit per
  disagreeing lane). Design: [obstacle-avoidance.md](../design/obstacle-avoidance.md) section 8.

- **Equalisation.** A lane with a route loaded that alone differs from two other lanes, which
  agree among themselves on its route and path, takes their path point and phase after 250 ms
  (`FMS_EQ_MS`). A route is never taken from another lane.
- **Disagreement monitor.** A disagreement with any lane that lasts 1 s (`FMS_DISAGREE_MS`)
  raises `FLT_FMS_DISAGREE` (305; detail: bit per disagreeing lane), the caution FMS DISAGREE
  and the maintenance message FMS LANE DISAGREE. It clears in the first step without
  disagreement.

### NVM fault log, layout version 3 (HLR-FCS-214)

Each lane's fault log is in its FRAM (I2C, §6), serialised byte by byte, little-endian
(`apps/fcs/src/fcs_maint.c`, constants in `fcs_maint_params.h`).

| Address | Bytes | Content |
|---|---|---|
| 0 | 20 | Header: marker `0x4C465A41` ("AZFL", u32), layout version 3 (u16), record count (u16), head slot (u16), power cycles (u16), next sequence number (u32), CRC-32 of bytes 0-15 |
| 64 + 28 k | 28 | Record k (k = 0..199): sequence number (u32), time since power-up in 10 ms (u32), power cycle (u16), fault code (u16), detail (u8), flight phase (u8), law (u8), lane (u8), site of the detection: source (u16, lane << 12 \| partition << 8 \| process, as in the AZOS fault log), file ID (u16, `azos_files.h`), CRC-16 of the function name (u16, CRC-16/CCITT-FALSE as in the AZOS fault log) and line (u16); CRC-32 of bytes 0-23 |

The records end at byte 5663, before the AZOS fault-log window (`FCS_NVM_AZOS_LOG_ADDR`, 6400).
FCS fault codes are 16-bit wherever they are stored or sent (fault table, this log, the
maintenance text). At power-up a version 1 header (8-bit codes) or version 2 header (20-byte
records without the site of the detection) keeps its power-cycle count and sequence number and
its records are erased; any other version, a wrong marker or CRC, or an impossible count formats
the log. The maintenance port lists the records (`faultlog`, two lines each:
[ground-station-protocol.md](ground-station-protocol.md) `maint_reply`).

## 5. SPI devices (lane board)

| CS | Device | Clock | Frame | Check | Read interval | Transfer | Destination |
|---|---|---|---|---|---|---|---|
| 0 | IMU, ADIS1647x-like, 16-bit burst | 2 MHz | 22 bytes: command 0x6800, then DIAG_STAT, X/Y/Z gyro, X/Y/Z accel, TEMP_OUT, DATA_CNTR, CHECKSUM (big-endian words) | 16-bit sum of the 18 bytes DIAG_STAT..DATA_CNTR | every minor frame (device output 2 kHz) | 88 us | `hal_imu_t` (rates, accelerations, `temp`, `status`, `self_test`) |
| 1 | ADC, ADS131M08-like | 8 MHz | 30 bytes: STATUS, CH0..CH7 (24-bit signed, full scale 1.2 V), CRC | CRC-16/CCITT-FALSE over 27 bytes, top 16 bits of word 9 | every minor frame | 30 us | inceptors (CH0-3, 1 V per unit), hydraulics (CH4-5, 300 bar/V), RVDT excitation (CH6, valid 0.8-1.0 V) |
| 2 | Magnetometer | 1 MHz | 15 bytes: command 0xA4, STATUS, X/Y/Z int24 nT, TEMP int16 0.01 deg C, CRC-16 | CRC-16/CCITT-FALSE over STATUS..TEMP (12 bytes) | 10 ms | 120 us | `hal_mag_t` (`mag_read`: valid while the last good frame is at most 30 ms old and STATUS does not report a failure) |

IMU details (HLR-HAL-064):

- **Scaling.** Gyro LSB is 0.025 deg/s; accelerometer LSB is 0.25 mg; temperature LSB is
  0.1 deg C.
- **DIAG_STAT.** Data is invalid when any bit in mask 0x00EE is set:
  - 0x02 overrun;
  - 0x08 SPI error;
  - 0x20 sensor failure, also the self-test result;
  - 0x40 memory;
  - 0x80 clock.
- **Status bits** (`hal_imu_t.status`): DIAG_STAT bits 8, 9, 10 and 11 give gyro saturation,
  accelerometer saturation, temperature and BIT failure (`HAL_IMU_ST_*`).
- **Self-test.** Write GLOB_CMD with 0xE804 then 0xE900. The result (`hal_imu_t.self_test`) is
  "not run" until DIAG_STAT bit 12 (done) is set, then failed (bit 13) or passed.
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
| 0x50 | FRAM 8 KiB | 2-byte address | NVM, 64-byte chunks | n/a | `nvm_read`/`nvm_write` (fault log §4, AZOS NVM window); CBIT checks one 1 KiB page per second against its learned CRC-32 |

Out-of-range values are reported: implausible readings use `0x0503` and `0x0506`, and an NVM
address outside the FRAM uses `0x0507`.

Bus time at 400 kHz:

- one register read is about 50 bits, roughly 125 us;
- one 64-byte FRAM chunk is about 616 bits, roughly 1.5 ms.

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
  | 0x00xx | HAL interface: arguments of the HAL operations, processor BIT, maintenance port, tactile cue |
  | 0x01xx | A429 |
  | 0x02xx | CAN (both buses; the detail carries the bus where it matters) |
  | 0x03xx | CCDL |
  | 0x04xx | SPI |
  | 0x05xx | I2C and NVM |
  | 0x06xx | Discretes |
  | 0x07xx | CBIT |

  The full list, with the detail word of each code, is the catalogue `faults/hal_bus.ini`,
  generated into `bus_faults.h` (`BP_FLT_*`) and `docs/design/fault-catalogue.md`.
- **FCS faults.** The CCDL message checks and the FMS disagreement monitor report FCS faults
  300 to 305 (§4) in the FCS fault table and log.
- **Where to see them.** The ground station's BUS tab shows the counters and the records.

## 9. Continuous built-in test (HLR-HAL-036 to 038)

These 17 tests run in each lane. Each result is pass, warn or fail. A failure needs the stated
number of consecutive failing runs (persistence). Results are in the status JSON as `bus_cbit`
(see the ground-station ICD), in the maintenance word (label 350, both pages) and in the BUS
tab. The CAN tests 4 to 8 cover both CAN buses; their detail carries the bus.

| Id | Test | Period | Limit | Persistence | Fault code |
|---|---|---|---|---|---|
| 0 | A429 parity rate | 1 s | > 1 % of words and ≥ 3 errors per receiver | 1 | 0x0701 |
| 1 | A429 SSM rate | 1 s | ≥ 10 failure or test words per receiver | 1 | 0x0702 |
| 2 | A429 label refresh | 100 ms | any catalogue label timed out | 1 | 0x0703 |
| 3 | A429 wrap-around | 100 ms | label 350 not received back within 3 intervals, or different | 2 | 0x0704 |
| 4 | CAN error state | 10 ms | error passive (warn) or bus-off (fail) on either bus | 1 | 0x0705, 0x0706 |
| 5 | CAN E2E rate | 1 s | ≥ 5 E2E errors on a bus | 1 | 0x0707 |
| 6 | CAN refresh | 100 ms | any catalogue message timed out | 1 | 0x0708 |
| 7 | CAN bus load | 1 s | > 70 % on a bus | 2 | 0x0709 |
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
| ahrs, adc, ra, gnss | `ber` (1e-3 per bit), `drop` (0.5), `babble`, `label` (XOR 0200), `ssm` (failure), `ncd` (no computed data, BNR words), `sdi` (wrong installation), `off` | parity, label, SDI, SSM, timeout; CBIT 0-2; `ncd`: the label is invalid without a bus fault (the radar altimeter's: no track, HLR-FCS-136, HLR-FCS-350; all three low down: HEIGHT INVALID, HLR-FCS-351) |
| wrap | `ber`, `drop`, `off` | CBIT 3 |
| can (CAN-A) | `ber`, `drop`, `babble` (a high-priority node, 50 % of arbitrations), `stuck` (frozen counters), `crc`, `rci`, `dlc`, `off` (cut stub), `busoff`, `echo` | E2E, ID, RCI, DLC, timeout, bus errors, passive, bus-off; CBIT 4-8 |
| canb (CAN-B) | as for `can` | as for `can`, on CAN-B |
| ccdl | `ber`, `drop`, `babble`, `off` | FCS, abort, format at both partners; CBIT 9; FCS CCDL monitor |
| imu | `ber`, `stuck` (DATA_CNTR frozen), `off` | checksum, stale, transfer; CBIT 10 |
| ain, mag | `ber`, `off` | CRC, transfer; CBIT 11, 12 |
| i2c | `ber`, `nack` (1.0) | retries, NACK, agreement; CBIT 13 |
| board | `temp` (110 deg C), `volt` (20 V), `current` (3.5 A), `fram` (page 7, or the page given) | CBIT 14-16 |
| din | `switch` (engine 1 or 2) | `0x0601` |

`tests/scenarios/test_bus_faults.c` injects 45 of these on lane B in hover. For each one it
checks four things:

- the expected fault code appears on the faulty lane only, or on both partners for the CCDL;
- the CBIT test fails;
- the affected FCS sensor group goes invalid;
- the aircraft keeps flying.

It also injects, into lane A's CCDL receiver, HDLC frames from lane B that pass the frame check
but fail each application check in turn (length, CRC, version, type, lane), and checks that
lane A reports the matching FCS fault (300 to 304) for that channel and sender only.

## 11. Backup link (backup control unit to the MCE, HLR-BCU-006, HLR-HAL-082)

The backup control unit ([backup-fcs.md](../design/backup-fcs.md)) has its own link to the
twelve MCE channels: point to multipoint, one command frame from the unit to every channel and
one status frame back from each channel in every 5 ms frame of the unit. It is not CAN-A (the
lanes' actuator bus) and it does not pass through any lane. Frames are serialised byte by byte,
most significant byte first, by one encoder and decoder (`apps/backup/bcu_link.c`) used by the
unit and by the simulated MCE firmware. Constants: `params/bcu.ini` (`BCU_CMD_*`, `BCU_STS_*`,
`BCU_CRC_*`).

**CRC-8:** polynomial 0x9B, start value 0xFF, no reflection, no final XOR (CRC-8/CDMA2000, check
value 0xDA for "123456789"), over every byte before it.

Command frame, 12 bytes:

| Byte | Field | Value |
|---|---|---|
| 0 | Sync | 0xB5 |
| 1 | Sequence number | +1 per frame, wraps; a channel does not take the same number twice |
| 2 | Flags | bit 0 engage (the unit is engaged), bit 1 reset (on the ground: back to the lanes), bit 2 fault (the unit reports a fault of its own) |
| 3-4, 5-6, 7-8, 9-10 | Position command of FWD, LEFT, RIGHT, TAIL | int16, Q15: 32767 is the full half stroke |
| 11 | CRC-8 | of bytes 0-10 |

Status frame, 7 bytes:

| Byte | Field | Value |
|---|---|---|
| 0 | Sync | 0x5B |
| 1 | Identity | actuator x 4 + channel (channel 0-2; a frame with another identity than its place is refused) |
| 2 | Sequence number | of the last command frame the channel took. The unit takes a channel whose number has not moved for 25 ms as not following it (HLR-BCU-017) |
| 3 | Flags | bit 0 its lane drives it (engage relay closed, fresh intact commands with the engage flag, no latched failure of the channel; stays set while a low supply keeps the power stage off), bit 1 engaged in backup mode (latched and its power stage on: it follows the unit), bit 2 latched hardware failure (the unit does not use the ram position of such a frame), bit 3 guarded switch seen closed, bit 4 latched in backup mode, whether engaged or standing by (revision 2) |
| 4-5 | Ram position | int16, Q15, from the channel's LVDT |
| 6 | CRC-8 | of bytes 0-5 |

Timing: a channel hears the unit for 25 ms after a frame it took (`MCE_BACKUP_TIMEOUT`); the unit
hears a channel for 25 ms after a status frame (`BCU_LINK_TIMEOUT_FRAMES`). What a channel does
with the frames is IR-MCE-01 to IR-MCE-06 of backup-fcs.md section 5.

Revisions of the backup link frames. The frames carry no version number: the unit and the MCE
channels of an aircraft are of the same revision.

| Revision | Date | Change |
|---|---|---|
| 1 | with the backup control unit | First issue |
| 2 | 2026-12-03 | Status frame, flags: bit 4 "latched in backup mode" added; bit 1 is defined as "engaged in backup mode", which is what the channels always sent. No change of length or of any other field. A unit of revision 2 with channels of revision 1 would never take the engagement back after a restart and never report a failed hand-back (review findings R1-001, R1-006) |

Discretes of the unit (hard-wired, not on the link): inputs guarded switch (its own pole),
weight on wheels (its own switch), BACKUP RESET; outputs "engaged" (MASTER WARNING, BACKUP FCS
annunciator, voice) and "fault". The second pole of the guarded switch goes to every MCE channel.
The guarded switch is a two-pole toggle switch under a guard: it stays where it is put, so it is
normally still closed long after the pilot has selected the backup (he opens it on the ground,
before BACKUP RESET). BACKUP RESET is a push-button.

Registers of the unit's watchdog (hardware of the unit, not on the link; IR-BCU-01 to 03 of
backup-fcs.md section 10): the watchdog output the software toggles every frame; the count of the
watchdog's own 1 MHz oscillator, 16 bits, which the software compares with its frame; the number
of restarts the watchdog has made since power-up; and the number it may make in all, which the
software writes every frame (1 while it stands by, 3 while it is engaged).

To the lanes, each MCE channel reports in its status 2 frame (§3) bit 10 of the link word,
backup mode, and bit 11, backup available (the unit is heard, reports no fault and does not
claim the actuator from a lane that drives it). `hal_mce_status_t.disc` carries them as
`HAL_MCE_DISC_BACKUP` and `HAL_MCE_DISC_BK_LINK`.

### Lane monitor link (HLR-MON-004, HLR-MON-013)

Each lane's monitor ([lane-monitor.md](../design/lane-monitor.md)) has its own point-to-point
link with the four MCE channels of its lane (one per actuator). It is not CAN-A and does not pass
through the lane. Encoder and decoder: `apps/monitor/mon_link.c`, used by the monitor and by the
simulated MCE firmware. Constants: `params/mon.ini` (`MON_TAP_*`, `MON_STS_*`, `MON_CRC_*`).

**CRC-8:** polynomial 0x2F, start value 0xFF, no reflection, no final XOR, over every byte before
it.

Tap frame, MCE channel to monitor, 6 bytes every 5 ms:

| Byte | Field | Value |
|---|---|---|
| 0 | Sync | 0xA7 |
| 1 | Identity | actuator x 16 + the 4-bit alive counter of the lane command frame the command came from |
| 2 | Flags | bit 0 the channel's lane drives it, bit 1 the channel is in backup mode |
| 3-4 | Position command the channel took | int16, Q15 |
| 5 | CRC-8 | of bytes 0-4 |

Status frame, monitor to its lane's four channels, 4 bytes every 5 ms:

| Byte | Field | Value |
|---|---|---|
| 0 | Sync | 0xA9 |
| 1 | Sequence number | +1 per frame, wraps; a channel does not take the same number twice |
| 2 | Flags | bits 0-3 the read-back of actuator 0-3 heard and valid, bit 4 able to check, bit 5 tripped |
| 3 | CRC-8 | of bytes 0-2 |

A channel reports bit 12 of its status 2 link word (`HAL_MCE_DISC_MON_OK`) while the last status
frame it took is at most 25 ms old (`MCE_MON_TIMEOUT`), says "able to check" and hears this
actuator, and bit 13 (`HAL_MCE_DISC_MON_TRIP`) while it says "tripped" (IR-MCE-07 to IR-MCE-09 of
lane-monitor.md section 11). The relay that cuts a lane off is hard-wired from the monitor, in
series with the lane's engage relay; it is not on the link.

## 12. Vision computer link (HLR-HAL-100, HLR-HAL-101)

The vision computer (`apps/vision`, its own processor module, DAL C) sends the sensed-obstacle
report to each lane on a point-to-point RS-422 line of its own: 1 Mbit/s, 8N1, one transmitter
per lane, nothing sent back. Each report is one HDLC frame as on the CCDL (section 4): address
`0xB0` (`HAL_VIS_LINK_ADDR`), control `0x03`, channel `0` (`HAL_VIS_LINK_CH`), the report as the
information field, CRC-32 FCS. The report is sent every major frame (40 Hz), whether or not a
new picture has been worked, so a silent line means a failed unit or line.

### Report, layout version 2

Version 2 (the night-sensing change, [night-sensing.md](../design/night-sensing.md)) has the
layout of version 1; only the status changed: bit 7 is LIDAR and VALID may come from the lidar
instead of the cameras. A lane refuses a version 1 report (`E_VERSION`), so a unit without the
lidar bit cannot be taken for one whose VALID still means "both cameras".

Serialised byte by byte by `vis_icd_encode` and read back by `vis_icd_decode`
(`hal/drivers/vis_icd.c`): integers little-endian, floats as their IEEE-754 single bit pattern,
little-endian. 17 bytes of header, 28 bytes per obstacle (0 to 8), 4 bytes of CRC: 21 to 245
bytes (`HAL_VIS_RPT_MAX_BYTES`).

| Offset | Bytes | Field | Content |
|---|---|---|---|
| 0 | 1 | version | `HAL_VIS_RPT_VERSION` (2) |
| 1 | 4 | count | Message counter: +1 every report (wraps) |
| 5 | 4 | seq | Frame counter of the exposure the obstacle list comes from: the picture pair's, or the lidar scan's when no pair came (both are counted from the same frame sync; 0: none yet) |
| 9 | 4 | t_ms | Exposure of that pair on the vision computer's clock, ms (wraps) |
| 13 | 2 | age_ms | Time from the exposure to this report, ms (65535: unknown or longer) |
| 15 | 1 | status | Bits below |
| 16 | 1 | n | Obstacles that follow, 0 to 8 |
| 17 + 28 i | 1 | id | Identity, kept while the obstacle is tracked (1 to 255) |
| +1 | 1 | conf | Confidence, percent (0 to 100): mean evidence of its map cells |
| +2 | 1 | flags | bit 0 OPEN: its top was not seen (it is at least the value given); bit 1 NEW: first report |
| +3 | 1 | age | Pictures in a row it has kept its identity (saturates at 255) |
| +4 | 4 | lat | Centre latitude, WGS-84, signed code of 180 / 2^31 deg (as `hal_geo_t`) |
| +8 | 4 | lon | Centre longitude, the same |
| +12 | 4 | half_len | Half length along the heading, m (above 0, at most 1500) |
| +16 | 4 | half_wid | Half width across it, m (the same) |
| +20 | 4 | hdg_deg | Heading of the length axis from true north, deg, 0 to below 180 |
| +24 | 4 | top | Top above mean sea level, m (-1000 to 10000) |
| 17 + 28 n | 4 | crc | CRC-32 (as the FCS) over every byte before it |

Status bits (set: healthy): bit 0 CAM_L, bit 1 CAM_R (pictures coming, not frozen, with
contrast, held over 2 bad or 3 good pictures), bit 2 ALIGN (the rows of the pair agree with the
calibration), bit 3 NAV (attitude, position and height known; the two sources agree), bit 4 PACE
(the list is from a picture at most 400 ms old and the sensing partition is alive), bit 5 VALID
(NAV and PACE, and either bits 0 to 2 all set or bit 7: the list may be used), bit 6 MORE (more
obstacles were found than are sent; the nearest are sent), bit 7 LIDAR (the obstacle lidar's
scans are coming, pass their own check and its reach for the reference wire is not short:
HLR-VIS-058). Obstacles are reported only after 3 pictures with the same identity and when their
near side is within 400 m (`VIS_RPT_RANGE_MAX_M`).

Verified vector (one obstacle; `t_icd_layout_round_trip` encodes it): count 7, seq 42, t_ms
123456, age_ms 150, status 0xBF; id 3, conf 80, flags NEW, age 5, lat 543826234, lon -1463095705,
12.5 x 4.0 m half, heading 90 deg, top 95.5 m:

```
02 07 00 00 00 2A 00 00 00 40 E2 01 00 96 00 BF
01 03 50 02 05 3A 21 6A 20 67 EE CA A8 00 00 48
41 00 00 80 40 00 00 B4 42 00 00 BF 42 5F B6 18
C2
```

### Receive checks (HLR-HAL-101)

`vis_icd_decode` refuses a report, clears the output and says why (`vis_icd_result_t`) when:
it is shorter than a header or not the length its count gives (`E_LENGTH`); the count is above 8
(`E_COUNT`); the CRC does not match (`E_CRC`); the version is not 2 (`E_VERSION`, HLR-FCS-360); or an obstacle
(its index is given) has identity 0 or the identity of an earlier one (`E_ID`), a latitude beyond
the poles (`E_POS`), a half size not finite, not above 0 or above 1500 m (`E_SIZE`), a heading not
in 0 to below 180 (`E_HDG`), a top outside -1000 to 10000 m (`E_TOP`), or a confidence above 100 or
an unknown flag (`E_CONF`).

### In the lanes (HLR-HAL-102, HLR-FCS-300)

Each lane's HAL deframes its line through a receive FIFO of its own (`hal_sitl_bus.c`), keeps
the information field of the last good frame of address `0xB0`, control `0x03`, channel 0 that is
at most 256 bytes long, and counts such frames and, apart, the frame ends it refuses (a wrong
frame check, an abort, another address, control or channel, too long); `vis_recv` gives the latest
report and both counts.
The flight management process reads it every major frame and decodes it with `vis_icd_decode`;
then it refuses a report whose message counter is not ahead of the last one accepted (unless
it has accepted none for 0.5 s and this is the third good report in a row whose counter rose by
1: a unit that started again, `FLT_VIS_RESTART` 392), and a
report that says VALID whose pictures are more than 400 ms old (`FVS_AGE_MAX_MS`). An accepted
report is offered to the other lanes on CCDL channel 2 (section 4), and the lanes vote on what
they use. Refusals are recorded as `FLT_VIS_REPORT` (282), a line without an accepted report for
0.5 s as `FLT_VIS_LINK` (281); neither alerts the crew. A frame end of either kind, good or
refused, tells the lane that a unit is fitted and talking: 10 s after the first one VISION FAIL
comes when no valid report has been voted (HLR-FCS-308), with `FLT_VIS_NO_REPORT` (391) when none
is voted at all.

### Load

At 40 Hz the longest report is 245 bytes plus 8 bytes of frame and at most a few stuffed bytes:
about 10.4 kB/s, 10 % of the line.

## 13. Open items

- **I2C during fault-log bursts.** Each NVM write is followed by a read-back of the 1 KiB
  pages it touched. One fault-log record (record and header pages) costs about 20 kbit; a burst
  of records logged in consecutive 80 Hz frames would exceed the I2C capacity. The periodic
  I2C load is 2.8 %. Options: verify only the bytes written, or limit the log write rate.
