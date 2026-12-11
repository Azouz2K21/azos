# Flight model validation

The simulator's helicopter model (`sim/heli.c`, section 8 of
[control-law-design.md](control-law-design.md)) is the test equipment every closed-loop test of the
flight software runs against. A control law tuned on an aircraft that cannot stall, spin or run
out of rotor speed proves little. This note gives the public data the model was mapped to, how
each parameter was set from it, the comparison of the model with the data, and what is still
different.

Run the comparison with:

```
make fdm                                     # build/fdm_probe: trim, linearisation, runs
python tools/validate_flight_model.py        # table, plots in docs/images/validation-*.svg
python tools/validate_flight_model.py --check --no-plots   # exit 1 if a checked case fails (CI)
python tools/validate_flight_model.py --markdown           # the table of section 4
make validate                                # the same as --check --no-plots
```

`tests/fdm/fdm_probe.c` drives the model alone, without the flight computers: trim (Newton on
the six accelerations, from the present state for a continuation), derivatives by central
differences, power available from the engine model at the installed limits, hover ceilings and
masses by bisection, steady autorotation, the vortex-ring inflow curve, both engines cut, and
frequency sweeps of the bare airframe. The tool uses only the Python standard library.

## 1 What was unrealistic, and why

Flown before this change (`develop` at 931d816, NORMAL law unless stated):

| Case | What happened | Why |
|---|---|---|
| One engine off, hover at 2700 kg | lost 8 m, NR held at 97 to 98 %, the other engine at 128 % for as long as wanted | the model hovered at 2700 kg on 553 kW (100 % torque was 432 kW, so 128 % was 553 kW, not the 526 kW gearbox limit); the 30 s rating had no timer |
| One engine off, cruise | NR 97.8 %, yaw rate 2 deg/s | correct in kind: cruise needs far less than one engine's power |
| Both engines off, hover | the flight computers lowered the collective at once and NR stayed up; touchdown at 8 to 9 m/s | the droop protection acts on the collective in every law, also DIRECT |
| Both engines off, cruise | an automatic NR governor flew the autorotation: NR 97 to 104 %, pitch +9.7 to -4.8 deg | no realistic rotor deceleration (rotor inertia 2000 kg m², not sourced) and no blade stall |
| Tail rotor drive failure, NORMAL | the flight computers idled both engines within 1 s, yaw rate about 50 deg/s | an automatic response the real aircraft does not have |
| Tail rotor drive failure, DIRECT | the spin grew to 650 deg/s, then bank -67 deg, pitch 47 deg | no yaw drag of the boom and fin; a Fenestron with no thrust limit had masked the torque |
| Full forward stick in cruise; full collective in hover | benign; climb at 5 to 6 m/s at the transmission limit | no blade stall: thrust grew without limit with collective |
| Steep descent at low speed | no thrust loss | the vortex ring fit was blended in and out, with no region where more collective made it worse |

The aircraft never departed because the model had no way to (no blade stall, no vortex ring
state, an unlimited Fenestron, no yaw drag, a heavy rotor) and because the flight computers had
automatic saves the EC135 does not have. This note covers the model. The control laws are covered
in [control-law-design.md](control-law-design.md).

## 2 Data and sources

| Key | Source | Used for |
|---|---|---|
| TD | Eurocopter, EC135 Technical Data 135.08.101.01 E (01/2006), T2i/P2i, section 8 | hover ceilings, OEI hover masses, VH, rates of climb, transmission limits (2 x 320 kW take-off, 2 x 283 kW continuous; OEI 526, 513 and 368 kW) |
| TCDS | UK CAA TCDS UK.TC.R.00064 Issue 04 (EC135 T2+), III.5.3.1 and III.9 | installed engine and transmission limits per rating (torque, N1, TOT), rotor speeds |
| E.029 | EASA TCDS E.029 Arrius 2 series, Issue 09 | engine ratings (take-off 480 kW, OEI 557 kW 30 s, 544 kW 2 min, 485 kW continuous) |
| DT | Doleschel and Emmerling, The EC135 Drive Train, 33rd ERF (2007) | 100 % torque = 665 N m at 5898 rpm = 410.7 kW; rotor 395 rpm |
| KAMPA | Kampa, Enenkl, Polz, Roth, Aeromechanic Aspects in the Design of the EC135, 23rd ERF (1997), table 4 | hub moment 2000 N m/deg, cyclic ranges (21.8 deg longitudinal, 15 deg lateral), bare-airframe bandwidth and phase delay at 75 kt, stabiliser and fin areas |
| SW14 | Seher-Weiss, Comparing Different Approaches for Modeling the Vertical Motion of the EC 135, 40th ERF (2014), table 1 | solidity 0.0724, lift slope 5.6, Lock number 7.35 |
| AAIB | AAIB Aircraft Accident Report 3/2015, G-SPAO (EC135 T2+) | Vy 65 kt; autorotation about 2000 ft/min at 75 kt, least descent at 60 kt; double engine failure at 40 kt with full collective held: NR 60 to 70 % in 2 to 3 s, 50 % at about 4.5 s; least recoverable NR 75 %; yaw nose left |
| IN3540 | Airbus Helicopters Information Notice 3540-I-00 (2020) | main rotor turns anticlockwise seen from above |
| ZW93 | Zwicker, Configuration and Program Status EC135, 19th ERF (1993) | fin shaped for flight without tail thrust |
| KG89, KG95 | Kaletka et al., BO 105 identification, 15th ERF (1989) table 2 (80 kt); Kaletka and Gimonet, 21st ERF (1995) table 1 (hover) | identified derivatives of the Bo 105, the EC135's hingeless predecessor of the same class, used as a class reference |
| J05 | Johnson, Model for Vortex Ring State Influence on Rotorcraft Flight Dynamics, NASA/TP-2005-213477 | vortex ring state inflow (tables 3 and 4), boundaries of measured roughness |
| H15 | Harris, NASA/SP-2015-215959 vol III, figure 2-23 (McHugh's data) | blade stall boundary C_T/σ against μ |
| HAY76 | Hayden, The Effect of the Ground on Helicopter Hovering Power Required, 32nd AHS Forum (1976) | ground effect, fitted to flight tests |
| PAD | Padfield, Helicopter Flight Dynamics, 2nd ed., sections 3.2 and 4 | flapping cross-coupling; Bo 105 inertia (I_xx 1803 kg m² at 2200 kg) |

Not found in public data: the EC135's inertias, product of inertia, fuselage drag areas,
rotor polar inertia, actuator rates and Fenestron speed. These stay assumed (section 5).

## 3 How the model was mapped to the data

Each value is in `params/sim_heli.ini` with its source (see [parameters.md](parameters.md)).

| What | Before | Now | From |
|---|---|---|---|
| Rotor speed | 41.5 rad/s | 41.36 rad/s (395 rpm) | DT, KAMPA |
| Solidity, lift slope, Lock number | 0.075, 5.7, 8 | 0.0724, 5.6, 7.35 | SW14 |
| Hub stiffness | 140 000 N m/rad | 114 600 N m/rad (2000 N m/deg) | KAMPA |
| Cyclic ranges | ±10, ±7 deg | ±10.9, ±7.5 deg | KAMPA |
| Rotor polar inertia | 2000 kg m² | 1150 kg m², fitted to the NR decay of AAIB | AAIB |
| 100 % torque | 432 kW (engine continuous rating) | 410.7 kW | DT; 2 x 78 % = 640 kW and 128 % = 526 kW are then the gearbox limits of TD |
| Engine power above 100 % N1 | x^1.8 continued | linear, slope 1.22, through the OEI ratings | E.029 |
| TOT near the ratings | below 897 °C at 100 % N1 | a term that puts 897, 994 and 1024 °C at the take-off, 2 min and 30 s OEI powers | TCDS, E.029 |
| Blade stall | none (C_T clamped at 0.02) | McHugh boundary 0.153 - 0.11 μ, soft above 85 %, deep-stall drop, drag; pitch-up and roll past the boundary | H15 |
| Vortex ring state | Johnson's axial fit blended by speed | Johnson 2005 model (tables 3 and 4), with its boundaries in descent rate and speed | J05 |
| Ground effect | Cheeseman-Bennett image (R/4z)² | Hayden's flight-test fit | HAY76 |
| Flapping | on-axis damping only | plus the gyroscopic cross-coupling (p in pitch, q in roll) | PAD |
| Fenestron | unlimited thrust | 3800 N blade-stall limit (twice the hover need at 2700 kg), stall power | fan geometry of Vialle and Arnaud (19th ERF, 1993); blade C_T/σ assumed |
| Yaw drag | none | cross-flow drag of fin, shroud, boom and cabin turning in yaw | strip estimate, drag coefficients assumed |
| Fin | symmetric | 8 deg camber: carries the anti-torque in cruise | ZW93 (assumed angle) |
| Fuselage | no moments | Munk moments, unstable in pitch (6 m³) and yaw (12 m³) | assumed, set against KAMPA pitch bandwidth |
| Horizontal stabiliser | free stream | 40 % of the angle of attack left after the rotor downwash | assumed |
| Stabiliser and fin areas | 1.5 and 1.2 m² | 1.35 and 1.26 m² | KAMPA |

The flight software's torque scale (`CUE_W_PER_TQ`) and the drive-train model's
(`DT_P_MCP_W`) follow the new 100 % torque.

## 4 Model against data

51 cases, 43 checked, 0 out of tolerance (8 for information, with the reason). Derivative cases
pass within a factor of 2 with the same sign: the Bo 105 is a reference of the class, not of the
aircraft.

| Case | Quantity | Data | Model | Tolerance | Unit | Source | Result |
|---|---|---|---|---|---|---|---|
| HOGE-1 | Hover ceiling OGE, 2910 kg, ISA, take-off power | 6600 | 6647 | +-1000 | ft | TD | pass |
| HOGE-2 | Hover ceiling OGE, 2910 kg, ISA+20, take-off power | 4750 | 4375 | +-1000 | ft | TD | pass |
| HOGE-3 | Hover ceiling OGE, 2720 kg, ISA, take-off power | 11050 | 13307 | +-1000 | ft | TD | info: engine power at altitude about 12 % high |
| HIGE-1 | Hover ceiling IGE, 2910 kg, ISA+20, take-off power | 7850 | 12813 | +-1000 | ft | TD | info: engine power at altitude about 12 % high |
| HIGE-2 | Hover ceiling IGE, 2720 kg, ISA, take-off power | 14200 | 16840 | +-1000 | ft | TD | info: engine power at altitude about 12 % high |
| OEI-1 | Largest OEI hover mass OGE, sea level ISA, 30 s power | 2665 | 2620 | +-75.0 | kg | TD | pass |
| OEI-2 | Largest OEI hover mass IGE, sea level ISA, 2 min power | 2870 | 2925 | +-75.0 | kg | TD | pass |
| LVL-1 | Power at VH 137 kt, 2910 kg, sea level ISA (max. continuous) | 567 | 570 | +-28.3 | kW | TD | pass |
| LVL-2 | Speed of least power (Vy), 2910 kg, sea level | 65.0 | 70.0 | +-8 | kt | AAIB | pass |
| CLB-1 | Rate of climb at Vy, take-off power, 2910 kg, sea level | 1500 | 1724 | +-250 | ft/min | TD | pass |
| CLB-2 | Rate of climb at Vy, OEI max. continuous, 2910 kg, sea level | 215 | 217 | +-200 | ft/min | TD | pass |
| AUT-1 | Rate of descent in autorotation at 75 kt, 2828 kg | 2000 | 2332 | +-400 | ft/min | AAIB | pass |
| AUT-2 | Speed of least descent rate in autorotation, 2828 kg | 60.0 | 60.3 | +-8 | kt | AAIB | pass |
| NR-1 | NR 2.5 s after a double engine failure at 40 kt, collective held (upper bound) | 60.0 to 70.0 | 70.9 | +-5 | % | AAIB | pass |
| NR-2 | NR 2.5 s after a double engine failure at 40 kt, full collective (lower bound) | 60.0 to 70.0 | 59.0 | +-15.0 | % | AAIB | pass |
| NR-3 | NR 4.5 s after a double engine failure at 40 kt, collective held | 50.0 | 63.0 | +-15.0 | % | AAIB | pass |
| NR-4 | Yaw rate 1 s after a double engine failure (RFM cue: nose left) | -90.0 to -2 | -8.58 | +-0 | deg/s | AAIB | pass |
| VRS-1 | Descent ratio Vz / vh where thrust at fixed collective starts to fall | -0.62 to -0.23 | -0.5 | +-0.05 | - | J05 | pass |
| HQ-1 | Bare-airframe roll bandwidth at 75 kt | 3.7 | 3.5 | +-1.2 | rad/s | KAMPA | pass |
| HQ-2 | Bare-airframe roll phase delay at 75 kt | 0.055 | 0.0491 | +-0.04 | s | KAMPA | pass |
| HQ-3 | Bare-airframe pitch bandwidth at 75 kt | 1.84 | 1.61 | +-0.8 | rad/s | KAMPA | pass |
| HQ-4 | Bare-airframe pitch phase delay at 75 kt | 0.092 | 0.0581 | +-0.05 | s | KAMPA | pass |
| DER-hover-Xu | Xu, hover (Bo 105 class reference) | -0.345 to -0.338 | -0.0141 | x/2 | SI | KG95 | info: identified hover Xu far above theory (Bo 105 Helisim -0.02) |
| DER-hover-Yv | Yv, hover (Bo 105 class reference) | -0.148 to -0.131 | -0.0672 | x/2 | SI | KG95 | pass |
| DER-hover-Zw | Zw, hover (Bo 105 class reference) | -0.295 to -0.251 | -0.311 | x/2 | SI | KG95 | pass |
| DER-hover-Lp | Lp, hover (Bo 105 class reference) | -10.9 to -8.54 | -4.58 | x/2 | SI | KG95 | pass |
| DER-hover-Lq | Lq, hover (Bo 105 class reference) | 2.38 to 2.42 | 1.99 | x/2 | SI | KG95 | pass |
| DER-hover-Mu | Mu, hover (Bo 105 class reference) | 0.0431 to 0.0583 | 0.0302 | x/2 | SI | KG95 | pass |
| DER-hover-Mq | Mq, hover (Bo 105 class reference) | -2.32 to -1.79 | -1.16 | x/2 | SI | KG95 | pass |
| DER-hover-Mp | Mp, hover (Bo 105 class reference) | -1.9 to -1.1 | -0.513 | x/2 | SI | KG95 | info: quasi-steady flapping: half the identified cross-coupling |
| DER-hover-Nv | Nv, hover (Bo 105 class reference) | 0.066 to 0.096 | 0.119 | x/2 | SI | KG95 | pass |
| DER-hover-Nr | Nr, hover (Bo 105 class reference) | -1.1 to -0.974 | -0.724 | x/2 | SI | KG95 | pass |
| DER-hover-Zcol | Zcol, hover (Bo 105 class reference) | -0.238 to -0.23 | -0.273 | x/2 | SI | KG95 | pass |
| DER-hover-Mlon | Mlon, hover (Bo 105 class reference) | 0.0719 to 0.0724 | 0.0807 | x/2 | SI | KG95 | pass |
| DER-hover-Llat | Llat, hover (Bo 105 class reference) | 0.171 to 0.196 | 0.216 | x/2 | SI | KG95 | pass |
| DER-hover-Nped | Nped, hover (Bo 105 class reference) | 0.0474 to 0.0477 | 0.09 | x/2 | SI | KG95 | pass |
| DER-80kt-Xu | Xu, 80 kt (Bo 105 class reference) | -0.059 to -0.047 | -0.0411 | x/2 | SI | KG89 | pass |
| DER-80kt-Yv | Yv, 80 kt (Bo 105 class reference) | -0.287 to -0.17 | -0.105 | x/2 | SI | KG89 | pass |
| DER-80kt-Zw | Zw, 80 kt (Bo 105 class reference) | -1.2 to -0.998 | -0.712 | x/2 | SI | KG89 | pass |
| DER-80kt-Lv | Lv, 80 kt (Bo 105 class reference) | -0.324 to -0.271 | -0.162 | x/2 | SI | KG89 | pass |
| DER-80kt-Nv | Nv, 80 kt (Bo 105 class reference) | 0.089 to 0.117 | 0.165 | x/2 | SI | KG89 | pass |
| DER-80kt-Np | Np, 80 kt (Bo 105 class reference) | -1.06 to -0.665 | 0.2 | x/2 | SI | KG89 | info: no product of inertia Ixz in the model (Ixz / Izz x Lp) |
| DER-80kt-Lp | Lp, 80 kt (Bo 105 class reference) | -11.1 to -8.5 | -4.56 | x/2 | SI | KG89 | pass |
| DER-80kt-Lq | Lq, 80 kt (Bo 105 class reference) | 3.04 to 4.37 | 2 | x/2 | SI | KG89 | pass |
| DER-80kt-Mq | Mq, 80 kt (Bo 105 class reference) | -5.11 to -3.5 | -1.63 | x/2 | SI | KG89 | info: EC135 hub moment 2000 N m/deg, Bo 105 about twice |
| DER-80kt-Mw | Mw, 80 kt (Bo 105 class reference) | 0.053 to 0.113 | -0.00157 | x/2 | SI | KG89 | info: EC135 pitch bandwidth data kept the fuselage moment low |
| DER-80kt-Nr | Nr, 80 kt (Bo 105 class reference) | -1.29 to -0.858 | -1.27 | x/2 | SI | KG89 | pass |
| DER-80kt-Llat | Llat, 80 kt (Bo 105 class reference) | 0.185 to 0.216 | 0.216 | x/2 | SI | KG89 | pass |
| DER-80kt-Mlon | Mlon, 80 kt (Bo 105 class reference) | 0.093 to 0.112 | 0.0808 | x/2 | SI | KG89 | pass |
| DER-80kt-Zcol | Zcol, 80 kt (Bo 105 class reference) | -0.365 to -0.349 | -0.317 | x/2 | SI | KG89 | pass |
| DER-80kt-Nped | Nped, 80 kt (Bo 105 class reference) | 0.049 to 0.054 | 0.0824 | x/2 | SI | KG89 | pass |

Notes on the cases:

- **NR-1 to NR-3.** The AAIB quotes the manufacturer's simulation with "full collective pitch
  applied and maintained". The model brackets it: with the trim collective held NR is just above
  the band, with full collective just below. A pilot holding the attitude and heading of the trim
  with cyclic and pedals is simulated (`cut hold=1`).
- **Derivatives.** Control derivatives are per % of stick travel (lateral 15 deg, longitudinal
  21.8 deg, collective 18 deg, pedals 18 deg of fan pitch), the units of KG89 and KG95.

![Power required](../images/validation-power.svg)

![Hover ceilings](../images/validation-hover.svg)

![NR after a double engine failure](../images/validation-nr-decay.svg)

![Autorotation](../images/validation-autorotation.svg)

![Vortex ring inflow](../images/validation-vrs.svg)

![Thrust in a vertical descent](../images/validation-vrs-thrust.svg)

![Bare-airframe bandwidth](../images/validation-bandwidth.svg)

![Derivatives](../images/validation-derivatives.svg)

## 5 What is still different

| Difference | Effect | What would fix it |
|---|---|---|
| Engine power falls too slowly with altitude (about 12 % high at 10 000 ft) | hover ceilings above 8000 ft are 2000 to 5000 ft too high; sea-level cases are right | the Arrius 2B2 installed power curves (not public) |
| No product of inertia I_xz | yaw due to roll rate (Np) has the wrong sign at 80 kt | the EC135's mass properties (not public) |
| Inertias assumed (I_xx 1800, I_yy 7000, I_zz 6000 kg m²) | the roll and pitch bandwidth match KAMPA, so the ratios to the rotor moments are right | the same |
| Pitch damping Mq at 80 kt is half the Bo 105's | the EC135's hub moment is half the Bo 105's; KAMPA's pitch bandwidth is matched | none needed |
| Quasi-steady flapping (no flap or inflow states beyond first-order lags) | the cross-coupling Mp is half the identified value | a flap and dynamic-inflow state model (Pitt-Peters) |
| Fenestron thrust limit and fuselage moments assumed | the yaw margin in a hover in wind and the spin rate after a drive failure rest on them | Fenestron and fuselage wind-tunnel data |
| Rotor polar inertia fitted, not measured | NR decay matches the AAIB numbers within their band | the drive train's inertia |

## 6 Test-equipment requirements

The model is test equipment: it is not flown. Its requirements are checked by
`tools/validate_flight_model.py --check` (CI part `flight-model`).

| Requirement | Statement | Verified by |
|---|---|---|
| TE-FDM-001 | The model shall need, at sea level ISA, the power of the EC135 technical data in the hover and level flight within 5 %, and hover OGE and IGE at the masses of the data within 75 kg. | HOGE-1, HOGE-2, OEI-1, OEI-2, LVL-1, LVL-2, CLB-1, CLB-2 |
| TE-FDM-002 | The engines shall deliver at most the installed limits of each rating (torque, N1, TOT) and 100 % torque shall be 410.7 kW. | HOGE-1, OEI-1, CLB-2 (power available at the limits) |
| TE-FDM-003 | After both engines fail, the rotor speed shall decay as the AAIB data, and lowering the collective within 1 s shall keep it above 75 %. | NR-1 to NR-4, plot validation-nr-decay |
| TE-FDM-004 | In autorotation the descent rate and the speed of least descent shall match the RFM data within 400 ft/min and 8 kt. | AUT-1, AUT-2 |
| TE-FDM-005 | The induced velocity in a descent at low speed shall follow Johnson's vortex ring model, so that the thrust at a fixed collective first rises and then falls with the descent rate. | VRS-1, plots validation-vrs and validation-vrs-thrust |
| TE-FDM-006 | The blade loading shall not exceed McHugh's boundary, and a stalled rotor shall lose thrust and need more power. | NR-2 (full collective), plot validation-nr-decay |
| TE-FDM-007 | The bare airframe at 75 kt shall have the roll and pitch bandwidth and phase delay of the EC135 within the stated tolerances, and the stability and control derivatives of its class (Bo 105) within a factor of 2 where no reason to differ is given. | HQ-1 to HQ-4, DER-* |
| TE-FDM-008 | With the tail rotor drive failed in the hover under power and no protection acting (DIRECT law), the fuselage shall spin up past 60 deg/s within 3 s. | scenario "departure: tail rotor drive failure in the hover in DIRECT law" |
| TE-FDM-009 | With both engines lost at 40 m/s and the collective held (DIRECT law), the rotor shall fall below 75 % and the aircraft depart (attitude past 45 deg) within 8 s; with the lever down within 1.5 s the rotor shall stay above 75 %. | scenario "departure: both engines lost in DIRECT law" |
| TE-FDM-010 | In a vertical descent with the spot held, more collective shall deepen the descent (vortex ring state); with the nose down the same collective shall recover. | scenario "departure: vortex ring state in a vertical descent" |
