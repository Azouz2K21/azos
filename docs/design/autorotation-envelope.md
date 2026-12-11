# Autorotation entry envelope

What the automatic autorotation (control-law-design.md 5.7, HLR-FCS-238, HLR-FCS-247 to 249)
does after a failure of both engines or of the tail rotor drive, over the entries a crew meets: the height above ground
and the airspeed at the failure, the mass and the wind. Where it lands within the bounds of the
scenario suite is the *safe envelope*; the rest is the avoid area of the height-velocity (H-V)
diagram, where the law does not land the aircraft and, in part, no law can.

## 1 How it is flown

`python tools/autorot_sweep.py` runs `build/fdm_probe landing` for every case, in parallel: the
three lanes fly the helicopter model with the sensor noise of the scenario suite; the aircraft
is trimmed at the height and speed, heading east, both engines flame out 4 s after the release
and nothing is touched until it has stopped on the ground. `--fail tr` fails the tail rotor
drive instead, `--mass both` flies 2700 kg (the heaviest the model takes) and 2300 kg, `--wind`
picks calm air, 8 m/s on the nose (`head8`), 5 m/s from behind (`tail5`) and 8 m/s from the
right (`cross8`). `--csv` keeps every case, `--load` prints the tables of a kept run,
`--markdown` prints them as below, and `--check` exits 1 if a case of the safe envelope fails.

A case passes when the model reports no crash (its rules: more than 3.5 m/s or 15 m/s at the
touchdown, 20 deg of attitude, a fuselage, tail or rotor strike, 125 % rotor speed, 3.5 g) and
the touchdown is within the bounds of the scenario suite (`s_autorotative_landing`): below
2.8 m/s of descent (the skids bottom near 2.9) and 14 m/s over the ground, within 8 deg of level,
and within 13 deg through the run-on, with no lane monitor trip. The rotor speed from 0.5 s after
the failure to the cushion must stay within the power-off limits of the type certificate, 85 to
106 % (UK CAA TCDS UK.TC.R.00064 III.9, EC135 T2+ above 1900 kg); in the cushion the rotor speed
is spent by design (the EC135 checklist: "Collective lever - Increase to stop descent and
cushion landing", AAIB 3/2015 appendix A).

## 2 The safe envelope (both engines)

| Wind | Speed at the failure | Least height above ground |
|---|---|---|
| calm, 8 m/s head wind, 8 m/s cross wind | 30 m/s (58 kt) and above | 150 m (490 ft) |
| | 20 m/s | 300 m (980 ft) |
| | hover | 500 m (1640 ft) |
| 5 m/s tail wind | 30 m/s and above | 300 m |
| | 20 m/s | 400 m |
| | hover | none in the grid |

Between two speeds of the table the higher height applies. Every case of this envelope lands
(172 of 172 at 2700 and 2300 kg): at most 2.77 m/s of descent and 13.4 m/s over the ground,
6.3 deg at the touchdown and 9.0 deg in the run-on, the rotor speed within 85.0 to 104.5 % to the
cushion. None fails that the law of before landed. The law of before landed 70 of these 172,
none of them with the rotor speed within the limits (70 to 82 % at the bottom of the entry, 107
to 111 % on the way back; above 55 m/s the rotor was lost). Over the whole grid the new law lands
226 of 432 cases, the old 93.

The tail wind needs height because the glide turns into the wind first (a 180 deg turn takes
30 s, about 360 m); without the turn no case landed with 5 m/s behind (12 to 14 m/s at the
touchdown in calm air, plus the wind). A cross wind needs a 90 deg turn, 15 s.

## 3 The safe envelope (tail rotor drive)

After a tail rotor drive failure the procedure is not the same (tail-rotor-failure.md): from
40 m/s up the aircraft flies on, on the fin, in its airspeed band, and lands when the crew
selects AUTO LAND (no touchdown within the 240 s of a case, `on` below); below, the engines go to
idle and the same autorotative landing is flown, without the turn into the wind (the nose is
where the fin puts it).

| Wind | Speed at the failure | Least height above ground |
|---|---|---|
| calm | 30 m/s | 100 m |
| | 20 m/s | 300 m |
| | hover | 500 m |
| 8 m/s head wind | 30 m/s | 100 m |
| | 20 m/s | 200 m |
| 8 m/s cross wind | 30 m/s | 100 m |
| 5 m/s tail wind | hover | 300 m |

All 58 cases land (at most 2.46 m/s of descent, 13.5 m/s over the ground, 3.2 deg at the
touchdown and 6.5 deg in the run-on), none fails that the law of before landed (it landed 42, 28
of them with the rotor speed within the limits). Over the whole grid the new law lands 104 of
432 cases, the old 70. The bands are narrower than after a failure of both engines: without a
tail rotor the aircraft sideslips (20 to 30 deg), and from 20 m/s in a cross wind or in a tail
wind it does not slow enough in the flare. At 40 m/s, below the fin's band, the response of
before this work already crashed from most heights (a dive to 33 deg nose down with the
collective held on its floor by the sideslip limit, 118 % rotor speed, before the engines are
idled): an open item of the tail rotor failure response, not of the landing.

## 4 The avoid area

The H-V diagram shades the heights and speeds from which an autorotation cannot be completed
safely (FAA-H-8083-21B chapter 7, pp. 7-2 and 7-3): a low-speed area from near the ground up to
a height that falls as the speed rises, and a high-speed area near the ground. The EC135 flight
manual's diagram is not public (and it is drawn for one engine inoperative, as for every twin,
14 CFR 27.87); the R44 example of the handbook shades up to about 400 ft at the hover with the
knee at about 50 kt and 150 ft. Here, flown with the model:

- **Near the ground, every speed** (10 and 30 m, and 50 m at 65 m/s): hard landings of 4 to
  17 m/s, or the flare strikes the tail. From 10 m the rotor has about 1.5 s and cannot both keep its
  speed and stop the descent; from 30 to 50 m at speed the sink of the entry (12 to 16 m/s) is
  not stopped by a flare that has no room: the lower right of the H-V diagram. Physical.
- **Low speed, up to 150 to 500 m**: from the hover the aircraft must gain airspeed for the
  flare, nose down, while it sinks at 15 to 20 m/s; below 100 m that ends in a hard landing of
  13 to 21 m/s, between 150 and 400 m in a tail strike or a touchdown above 14 m/s. The lower
  part is physical (a vertical autorotation has no flare); where between 150 and 500 m the line
  lies depends on the law (how fast it gains speed) as much as on the aircraft. Follow-up: an
  entry for the high hover.
- **Between them**, 50 to 100 m at 30 to 55 m/s lands in calm air and in a head wind but not in
  every cross wind (no room to turn): outside the envelope, though often flown.

## 5 Results, both engines

Touchdown descent / ground speed in m/s; in bold the safe envelope, in brackets outside it. HL:
hard landing (m/s), TS: tail or fuselage strike in the flare, RS: the same in the run-on, GS:
ground speed above the bound (m/s), SK: descent above the bound (m/s), AT and RA: attitude at the touchdown and in the run-on
(deg), NR: the rotor speed left 85 to 106 % before the cushion.

**2700 kg, calm**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 6.3 NR) | (HL 6.0) | (HL 5.4) | (HL 5.7) | (HL 8.1) | (HL 9.8) |
| 30 m | (HL 15.4) | (TS) | (TS) | (GS 16) | (HL 12.2) | (HL 16.0) |
| 50 m | (HL 19.5) | (TS) | (2.6/13.3) | (TS) | (2.5/13.4) | (HL 16.5) |
| 100 m | (HL 21.2) | (TS) | (2.5/12.6) | (2.7/11.7) | (SK 2.9) | (2.5/13.5) |
| 150 m | (TS) | (GS 16) | **2.5/12.9** | **2.6/12.5** | **2.7/12.6** | **2.7/12.2** |
| 200 m | (TS) | (GS 14.2) | **2.4/13.2** | **2.5/13.1** | **2.6/12.7** | **2.6/12.8** |
| 300 m | (TS) | **2.4/13.2** | **2.4/13.2** | **2.4/13.2** | **2.4/13.3** | **2.4/13.3** |
| 400 m | (2.4/13.5) | **2.4/13.3** | **2.4/13.4** | **2.4/13.4** | **2.4/13.2** | **2.4/13.4** |
| 500 m | **2.4/13.2** | **2.4/13.3** | **2.4/13.3** | **2.4/13.4** | **2.4/13.3** | **2.4/13.3** |

**2300 kg, calm**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 4.8 NR) | (HL 3.8) | (GS 30) | (HL 4.1) | (HL 7.2) | (HL 9.5) |
| 30 m | (HL 13.8) | (TS) | (GS 16) | (GS 14.2) | (HL 10.4) | (HL 14.7) |
| 50 m | (HL 18.3) | (TS) | (2.4/11.8) | (2.4/11.1) | (2.3/12.4) | (HL 14.2) |
| 100 m | (HL 19.5) | (TS) | (2.2/12.1) | (2.3/11.7) | (2.4/11.6) | (GS 16) |
| 150 m | (TS) | (GS 18) | **2.2/12.7** | **2.2/12.2** | **2.2/12.0** | **2.3/11.6** |
| 200 m | (HL 3.6) | (2.1/13.3) | **2.1/13.1** | **2.2/12.6** | **2.2/12.3** | **2.2/12.1** |
| 300 m | (TS) | **2.2/13.1** | **2.2/13.1** | **2.1/12.9** | **2.2/12.9** | **2.1/13.2** |
| 400 m | (2.2/12.9) | **2.2/13.0** | **2.2/13.0** | **2.2/13.0** | **2.1/13.1** | **2.1/13.1** |
| 500 m | **2.2/13.1** | **2.1/13.2** | **2.2/13.0** | **2.2/13.0** | **2.2/12.9** | **2.2/12.9** |

**2700 kg, 8 m/s head wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 6.1 NR) | (HL 6.0) | (HL 5.5) | (HL 5.8) | (HL 8.2) | (HL 9.8) |
| 30 m | (HL 15.0) | (TS) | (TS) | (2.5/8.1) | (HL 12.4) | (HL 16.0) |
| 50 m | (TS) | (TS) | (2.5/5.5) | (2.5/4.8) | (2.3/7.6 NR) | (HL 16.6) |
| 100 m | (HL 20.5) | (HL 7.8) | (2.5/4.5) | (2.7/3.7) | (SK 3.0) | (2.4/6.7) |
| 150 m | (TS) | (2.6/8.2) | **2.5/5.0** | **2.6/4.6** | **2.6/4.5** | **2.7/4.3** |
| 200 m | (TS) | (2.3/6.1) | **2.4/5.2** | **2.5/5.0** | **2.5/4.9** | **2.6/4.6** |
| 300 m | (2.4/5.9) | **2.4/5.5** | **2.4/5.3** | **2.4/5.2** | **2.4/5.1** | **2.4/5.3** |
| 400 m | (2.5/4.8) | **2.4/5.1** | **2.4/5.3** | **2.4/5.4** | **2.4/5.5** | **2.4/5.5** |
| 500 m | **2.3/5.4** | **2.4/5.4** | **2.4/5.0** | **2.4/5.3** | **2.4/5.3** | **2.4/5.4** |

**2300 kg, 8 m/s head wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 4.6 NR) | (HL 4.0) | (GS 22) | (HL 4.2) | (HL 7.2) | (HL 9.4) |
| 30 m | (HL 13.5) | (TS) | (AT 9) | (2.1/8.2) | (HL 10.6) | (HL 14.7) |
| 50 m | (HL 18.1) | (HL 5.4) | (2.4/4.1) | (2.4/3.5) | (2.1/6.1) | (HL 14.6) |
| 100 m | (HL 18.8) | (HL 4.0) | (2.2/3.9) | (2.3/3.7) | (2.4/3.7) | (2.1/8.6) |
| 150 m | (2.4/6.7) | (2.1/10.1) | **2.2/4.7** | **2.2/4.1** | **2.3/3.7** | **2.3/3.6** |
| 200 m | (TS) | (2.0/5.3) | **2.2/4.8** | **2.2/4.7** | **2.2/4.5** | **2.2/4.1** |
| 300 m | (2.2/5.6) | **2.2/5.3** | **2.2/4.9** | **2.2/4.9** | **2.1/5.1** | **2.1/5.0** |
| 400 m | (2.3/5.0) | **2.2/5.0** | **2.2/5.2** | **2.2/5.1** | **2.2/5.0** | **2.1/5.2** |
| 500 m | **2.2/5.0** | **2.1/5.4** | **2.2/5.1** | **2.2/5.1** | **2.2/5.1** | **2.2/5.1** |

**2700 kg, 8 m/s cross wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 6.2 NR) | (HL 5.9) | (HL 5.3) | (HL 5.7) | (HL 8.2) | (HL 9.9) |
| 30 m | (HL 15.1) | (TS) | (TS) | (GS 18) | (HL 12.6) | (HL 16.2) |
| 50 m | (HL 17.4) | (TS) | (GS 15) | (GS 16) | (GS 15) | (HL 17.7) |
| 100 m | (HL 18.7) | (TS) | (2.4/13.9) | (2.6/11.5) | (GS 14.3) | (GS 20 NR) |
| 150 m | (TS) | (HL 9.4) | **2.4/11.2** | **2.5/8.5** | **2.7/5.6** | **2.4/8.7** |
| 200 m | (TS) | (2.2/11.6) | **2.4/8.0** | **2.5/5.8** | **2.5/5.0** | **2.8/4.0** |
| 300 m | (2.4/6.0) | **2.4/4.8** | **2.4/5.2** | **2.5/5.2** | **2.4/5.4** | **2.4/5.3** |
| 400 m | (2.6/4.7) | **2.5/5.0** | **2.4/5.3** | **2.4/5.4** | **2.4/5.5** | **2.3/5.9** |
| 500 m | **2.4/5.2** | **2.4/5.4** | **2.4/5.3** | **2.4/5.2** | **2.4/5.5** | **2.4/5.4** |

**2300 kg, 8 m/s cross wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 4.7 NR) | (HL 3.9) | (GS 30) | (HL 4.0) | (HL 7.3) | (HL 9.6) |
| 30 m | (HL 13.5) | (TS) | (GS 18) | (GS 16) | (HL 10.7) | (HL 14.9) |
| 50 m | (HL 17.9) | (TS) | (2.4/13.7) | (2.4/13.1) | (GS 14.8) | (HL 15.8) |
| 100 m | (HL 17.0) | (TS) | (GS 14.2) | (2.2/11.7) | (GS 14.8) | (GS 20) |
| 150 m | (TS) | (HL 16.4) | **2.2/11.9** | **2.2/8.9** | **2.3/6.1** | **2.2/11.1** |
| 200 m | (2.2/9.8) | (AT 9) | **2.2/8.6** | **2.2/6.1** | **2.2/4.6** | **2.3/3.3** |
| 300 m | (2.2/4.8) | **2.2/5.1** | **2.2/5.1** | **2.2/5.1** | **2.1/5.1** | **2.1/5.0** |
| 400 m | (2.3/3.6) | **2.2/5.0** | **2.2/5.2** | **2.2/5.0** | **2.1/5.5** | **2.1/5.4** |
| 500 m | **2.2/5.2** | **2.2/5.1** | **2.2/5.3** | **2.2/5.2** | **2.1/5.3** | **2.2/5.2** |

**2700 kg, 5 m/s tail wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 6.3 NR) | (HL 5.8) | (HL 5.3) | (HL 6.1) | (HL 8.1) | (HL 9.8) |
| 30 m | (HL 15.5) | (TS) | (TS) | (TS) | (HL 12.2) | (HL 16.0) |
| 50 m | (HL 17.6) | (TS) | (GS 18) | (GS 17) | (GS 18) | (HL 16.3) |
| 100 m | (HL 18.9) | (TS) | (GS 17) | (GS 16) | (GS 16) | (GS 19) |
| 150 m | (HL 17.5) | (GS 20) | (GS 17) | (GS 16) | (GS 15) | (GS 15) |
| 200 m | (TS) | (GS 18) | (GS 16) | (GS 15) | (2.3/13.6) | (2.3/13.4) |
| 300 m | (TS) | (GS 14.8) | **2.4/12.5** | **2.4/11.3** | **2.4/8.9** | **2.3/9.3** |
| 400 m | (GS 19) | **2.4/10.2** | **2.5/8.0** | **2.5/7.6** | **2.4/8.3** | **2.4/8.3** |
| 500 m | (GS 18) | **2.4/8.8** | **2.5/7.6** | **2.4/7.8** | **2.5/7.7** | **2.4/7.8** |

**2300 kg, 5 m/s tail wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 4.8 NR) | (HL 3.8) | (GS 35) | (HL 4.5) | (HL 7.1) | (HL 9.5) |
| 30 m | (HL 14.0) | (TS) | (GS 21) | (GS 22) | (HL 10.2) | (HL 14.7) |
| 50 m | (HL 16.2) | (TS) | (GS 17) | (GS 16) | (GS 17) | (HL 13.9) |
| 100 m | (HL 17.0) | (TS) | (GS 17) | (GS 16) | (GS 15) | (GS 21) |
| 150 m | (TS) | (TS) | (GS 17) | (GS 16) | (GS 15) | (GS 15) |
| 200 m | (TS) | (GS 17) | (GS 17) | (GS 15) | (2.1/13.5) | (2.0/13.5) |
| 300 m | (GS 22) | (2.1/13.8) | **2.1/12.6** | **2.2/11.5** | **2.2/8.8** | **2.1/8.8** |
| 400 m | (GS 18) | **2.2/9.5** | **2.2/8.0** | **2.2/7.3** | **2.1/8.0** | **2.1/8.2** |
| 500 m | (GS 17) | **2.2/7.4** | **2.2/7.4** | **2.1/6.9** | **2.1/7.5** | **2.2/7.5** |

## 6 Results, tail rotor drive

As in section 5; `on`: still flying after 240 s (on the fin, by design), MR: main rotor strike,
OS: rotor overspeed.

**2700 kg, calm**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 5.1 NR) | (HL 3.7) | (GS 29) | (HL 3.6) | (HL 5.1) | (on) |
| 30 m | (HL 14.4) | (HL 9.1) | (GS 17) | (2.4/13.9) | (TS) | (on) |
| 50 m | (HL 19.3) | (HL 12.4) | (GS 14.1) | (HL 21.6) | (on) | (on) |
| 100 m | (HL 21.0) | (HL 10.7) | **2.3/12.8** | (MR) | (on) | (on) |
| 150 m | (TS) | (2.4/12.6) | **2.5/11.8** | (MR) | (on) | (on) |
| 200 m | (HL 14.1) | (2.4/12.4) | **2.5/12.0** | (HL 13.9 NR) | (on) | (on) |
| 300 m | (GS 14.4) | **2.4/12.4** | **2.4/12.3** | (2.4/12.5 NR) | (on) | (on) |
| 400 m | (GS 14.6) | **2.4/12.4** | **2.4/12.3** | (GS 14.0) | (on) | (on) |
| 500 m | **2.4/12.2** | **2.4/12.3** | **2.4/12.3** | (2.4/12.5 NR) | (on) | (on) |

**2300 kg, calm**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (SK 3.5 NR) | (GS 19) | (GS 27) | (GS 35) | (MR NR) | (on) |
| 30 m | (HL 12.6) | (2.7/11.8) | (GS 16) | (2.2/12.6) | (2.3/13.2) | (on) |
| 50 m | (HL 18.1) | (HL 5.0) | (GS 14.7) | (HL 19.4) | (on) | (on) |
| 100 m | (HL 19.3) | (TS) | **2.1/12.2** | (MR) | (on) | (on) |
| 150 m | (TS) | (HL 5.4) | **2.2/10.6** | (HL 7.4) | (on) | (on) |
| 200 m | (TS) | (HL 12.8) | **2.2/11.1** | (TS) | (on) | (on) |
| 300 m | (GS 21) | **2.2/11.6** | **2.2/11.5** | (TS) | (on) | (on) |
| 400 m | (2.3/11.0) | **2.2/11.1** | **2.2/11.1** | (2.2/11.4) | (on) | (on) |
| 500 m | **2.2/11.3** | **2.2/11.6** | **2.2/11.4** | (2.2/11.4) | (on) | (on) |

**2700 kg, 8 m/s head wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 4.9 NR) | (HL 3.8) | (GS 21) | (GS 29) | (HL 5.0) | (on) |
| 30 m | (HL 13.9) | (HL 8.9) | (2.1/10.8) | (2.2/7.7) | (TS) | (on) |
| 50 m | (HL 18.8) | (HL 12.6) | (2.2/6.2) | (HL 21.4) | (on) | (on) |
| 100 m | (HL 19.7) | (TS) | **2.4/4.2** | (MR) | (on) | (on) |
| 150 m | (HL 16.0) | (2.4/4.0) | **2.4/4.1** | (TS NR) | (on) | (on) |
| 200 m | (TS) | **2.4/4.6** | **2.4/4.4** | (HL 10.2 NR) | (on) | (on) |
| 300 m | (TS) | **2.4/4.4** | **2.4/4.3** | (2.3/4.7 NR) | (on) | (on) |
| 400 m | (GS 15) | **2.3/4.6** | **2.4/4.5** | (2.4/4.5 NR) | (on) | (on) |
| 500 m | (2.4/13.9) | **2.4/4.4** | **2.4/4.3** | (2.4/4.2 NR) | (on) | (on) |

**2300 kg, 8 m/s head wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (SK 3.2 NR) | (1.8/11.3) | (GS 20) | (GS 28) | (HL 3.7) | (on) |
| 30 m | (HL 12.0) | (2.7/4.7) | (2.1/9.9) | (2.2/4.8) | (HL 3.8) | (on) |
| 50 m | (HL 17.1) | (SK 2.9) | (2.0/6.5) | (MR) | (on) | (on) |
| 100 m | (HL 18.2) | (2.6/3.4) | **2.2/3.2** | (HL 25.3) | (on) | (on) |
| 150 m | (HL 15.9) | (TS) | **2.3/3.0** | (HL 11.1) | (on) | (on) |
| 200 m | (TS) | **2.3/2.8** | **2.2/3.4** | (HL 11.5) | (on) | (on) |
| 300 m | (GS 22) | **2.2/3.5** | **2.2/3.5** | (2.2/3.5) | (on) | (on) |
| 400 m | (GS 18) | **2.2/3.6** | **2.2/3.4** | (2.2/3.6) | (on) | (on) |
| 500 m | (GS 18) | **2.2/3.7** | **2.2/3.5** | (2.2/3.5) | (on) | (on) |

**2700 kg, 8 m/s cross wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 5.0 NR) | (HL 4.7) | (HL 3.7) | (HL 3.7) | (HL 5.2) | (HL 6.4) |
| 30 m | (HL 14.2) | (HL 10.3) | (GS 19) | (GS 20) | (TS) | (HL 9.8) |
| 50 m | (HL 19.2) | (HL 15.0) | (TS) | (HL 20.5) | (HL 19.8) | (on) |
| 100 m | (HL 17.6) | (HL 9.2) | **2.4/13.2** | (MR) | (HL 28.7 NR) | (on) |
| 150 m | (HL 12.3) | (GS 20) | **2.4/13.3** | (TS NR) | (MR NR) | (on) |
| 200 m | (HL 26.4) | (GS 16) | **2.4/13.4** | (HL 20.2 NR) | (MR NR) | (on) |
| 300 m | (HL 12.9) | (GS 14.9) | **2.4/13.3** | (2.4/12.6 NR) | (MR NR) | (on) |
| 400 m | (HL 7.5) | (GS 14.9) | **2.3/13.5** | (2.4/12.9 NR) | (TS NR) | (on) |
| 500 m | (TS) | (GS 14.8 NR) | **2.3/13.5** | (2.3/13.0 NR) | (OS NR) | (on) |

**2300 kg, 8 m/s cross wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (SK 3.4 NR) | (GS 21) | (GS 29) | (GS 37) | (HL 3.9) | (HL 5.4) |
| 30 m | (HL 12.3) | (GS 18) | (GS 17) | (2.2/12.5) | (2.2/13.3) | (HL 7.6) |
| 50 m | (HL 17.6) | (SK 3.0) | (2.2/11.0) | (HL 14.6) | (on) | (on) |
| 100 m | (HL 16.4) | (SK 3.0) | **2.2/12.0** | (HL 16.6) | (on) | (on) |
| 150 m | (HL 11.0) | (GS 14.6) | **2.2/12.1** | (HL 10.6) | (on) | (on) |
| 200 m | (2.1/6.3) | (2.1/13.9) | **2.2/12.2** | (HL 10.9) | (on) | (on) |
| 300 m | (2.2/8.2) | (2.1/13.5) | **2.2/12.1** | (2.2/11.6) | (on) | (on) |
| 400 m | (2.2/4.6) | (2.1/13.5) | **2.1/12.5** | (2.1/11.8) | (on) | (on) |
| 500 m | (2.2/5.0) | (2.1/13.5) | **2.1/12.3** | (2.1/11.7) | (on) | (on) |

**2700 kg, 5 m/s tail wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 5.1 NR) | (HL 3.5) | (GS 34) | (GS 43) | (MR NR) | (on) |
| 30 m | (HL 14.3) | (HL 8.7) | (GS 21) | (GS 18) | (HL 8.9) | (on) |
| 50 m | (TS) | (HL 12.0) | (GS 18) | (HL 20.7) | (on) | (on) |
| 100 m | (HL 20.9) | (HL 11.4) | (GS 19) | (MR) | (on) | (on) |
| 150 m | (TS) | (GS 17) | (GS 17) | (TS) | (on) | (on) |
| 200 m | (HL 13.3) | (GS 17) | (GS 17) | (TS) | (on) | (on) |
| 300 m | **2.4/7.5** | (GS 17) | (GS 17) | (GS 20) | (on) | (on) |
| 400 m | **2.4/7.4** | (GS 18) | (GS 17) | (GS 17) | (on) | (on) |
| 500 m | **2.4/7.5** | (GS 17) | (GS 17) | (GS 17) | (on) | (on) |

**2300 kg, 5 m/s tail wind**

| Height \ speed | 0 m/s | 20 m/s | 30 m/s | 40 m/s | 55 m/s | 65 m/s |
|---|---|---|---|---|---|---|
| 10 m | (HL 3.5 NR) | (GS 24) | (GS 32) | (GS 40) | (on) | (on) |
| 30 m | (HL 12.5) | (GS 17) | (GS 20) | (GS 16) | (on) | (on) |
| 50 m | (HL 18.0) | (HL 5.2) | (GS 21) | (HL 20.8) | (on) | (on) |
| 100 m | (HL 19.6) | (TS) | (GS 18) | (HL 8.5) | (on) | (on) |
| 150 m | (HL 6.4) | (HL 6.9 NR) | (GS 16) | (HL 16.8) | (on) | (on) |
| 200 m | (2.3/10.7) | (HL 14.9 NR) | (GS 16) | (GS 24) | (on) | (on) |
| 300 m | **2.2/6.5** | (GS 16 NR) | (GS 16) | (GS 16) | (on) | (on) |
| 400 m | **2.2/6.2** | (GS 16 NR) | (GS 16) | (GS 16) | (on) | (on) |
| 500 m | **2.2/6.4** | (GS 16 NR) | (GS 16) | (GS 16) | (on) | (on) |
