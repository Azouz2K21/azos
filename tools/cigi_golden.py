#!/usr/bin/env python3
"""Golden byte vectors for the CIGI 3.3 subset of docs/icd/cigi-ig.md.

Each packet is packed with Python's struct module straight from the field layout of the CIGI 3.3
ICD figures (one format string per packet), so the vectors are independent of the C encoder in
sim/cigi.c and of the image generator's C++ decoder in ig/unreal. Both are tested against them:

    tests/unit/test_cigi.c                       (simulator encoder and decoder)
    ig/unreal/AzosIG/Source/AzosIG/Tests/        (IG decoder, built stand-alone with g++)

Usage:  python tools/cigi_golden.py > tests/unit/cigi_golden.inc
"""
import struct

# Values used by every vector; the tests fill the same values into their structures.
BE = '>'
LE = '<'


def packets(o):
    """{name: bytes} in byte order o ('>' big-endian as the simulator sends, '<' for the swap test)."""
    v = {}
    # IG Control: byte 4 = IG Mode 1 | Timestamp Valid | Extrapolation | Minor Version 3
    v['ig_ctrl'] = struct.pack(o + 'BBBbBBHIIII', 1, 24, 3, 5, 0x01 | 0x04 | 0x08 | (3 << 4), 0, 0x8000,
                               0x01020304, 0x0A0B0C0D, 0x11223344, 0)
    # Entity Control: state 1, collision, clamp 2 | anim dir, anim state 3, extrapolation
    v['entity'] = struct.pack(o + 'BBHBBBBHHfffddd', 2, 48, 0x0102, 1 | (1 << 3) | (2 << 5), 1 | (3 << 2) | (1 << 4),
                              200, 0, 135, 7, -12.5, 3.25, 271.75, 52.3105, 4.7683, 123.456)
    # Component Control: class 13 (System), state 2
    v['component'] = struct.pack(o + 'BBHHBB6I', 4, 32, 7, 0, 13, 2, 0x3F800000, 2, 3, 4, 5, 0xFFFFFFFF)
    # Articulated Part Control: enable, roll, pitch, yaw
    v['artpart'] = struct.pack(o + 'BBHBBH6f', 6, 32, 0, 2, 1 | 16 | 32 | 64, 0, 0.5, -0.25, 0.125, 8.5, -1.75, 0.0)
    # Rate Control: apply to articulated part
    v['rate'] = struct.pack(o + 'BBHBBH6f', 8, 32, 0, 1, 1, 0, 1.0, 2.0, -3.0, 0.0, 0.0, 2377.75)
    # Celestial Sphere Control: all five flags, 21 June 2026
    v['celestial'] = struct.pack(o + 'BBBBB3xIf', 9, 16, 14, 30, 0x1F, 6212026, 100.0)
    # Atmosphere Control
    v['atmos'] = struct.pack(o + 'BBBB6fI', 10, 32, 1, 80, 15.0, 9999.0, 5.5, -0.5, 270.0, 1013.25, 0)
    # Weather Control: enable, scud, lightning, stratocumulus | severity 3
    v['weather'] = struct.pack(o + 'BBHBBBB12f', 12, 56, 0, 1, 90, 1 | 2 | 8 | (9 << 4), 3 << 2,
                               10.0, 60.0, 0.0, 62.5, 450.0, 1237.5, 150.0, 7.0, 0.0, 225.0, 1013.25, 0.0)
    # View Control: all six enables
    v['view_ctrl'] = struct.pack(o + 'BBHBBH6f', 16, 32, 0, 0, 0x3F, 0, 1.875, 0.5, -0.5, 0.0, -5.0, 10.0)
    # View Definition: near, far, left, right, mirror 1 | pixel replication 2, ortho, reorder, view type 5
    v['view_def'] = struct.pack(o + 'BBHBBBB6f', 21, 32, 0, 0, 0x0F | (1 << 6), 2 | (1 << 3) | (1 << 4) | (5 << 5), 0,
                                0.0625, 300000.0, -45.0, 45.0, 0.0, 0.0)
    # HAT/HOT Request: extended, entity coordinates, update period 9
    v['hot_req'] = struct.pack(o + 'BBHBBHddd', 24, 32, 3, 2 | (1 << 2), 9, 0, 52.0, 5.0, 10.0)
    # Start of Frame: database -3, IG Mode 1 | Timestamp Valid | Minor Version 3
    v['sof'] = struct.pack(o + 'BBBbBBHIIII', 101, 24, 3, -3, 0, 1 | 4 | (3 << 4), 0x8000, 0x00ABCDEF, 12345678, 0x55, 0)
    # HAT/HOT Response: valid, HOT, host frame LSN 10
    v['hot_resp'] = struct.pack(o + 'BBHB3xd', 102, 16, 0, 1 | 2 | (0xA << 4), -3.25)
    # HAT/HOT Extended Response: valid, LSN 2
    v['hot_xresp'] = struct.pack(o + 'BBHB3xddIffI', 103, 40, 5, 1 | (2 << 4), 12.5, -1.5, 7, 90.0, 80.0, 0)
    # Event Notification: event 1, three data words (AZOS IG state: flags, volume 0.5, request)
    v['event'] = struct.pack(o + 'BBHIII', 116, 16, 1, 0x00000307, 0x3F000000, 0x00050002)
    # Collision Detection Segment Definition: entity 0, segment 7, enabled; a diameter of the main
    # rotor disc in body axes (z down); Material Mask terrain | building
    v['coll_seg_def'] = struct.pack(o + 'BBHBBH6fII', 22, 40, 0, 7, 1, 0, 5.125, 0.0, -1.5, -5.125, 0.25, -1.5, 3, 0)
    # Collision Detection Segment Notification: entity 0, segment 7, Collision Type 0 (non-entity),
    # Material Code 2 (a building), 3.25 m from the segment's start
    v['coll_seg_notif'] = struct.pack(o + 'BBHBBHIf', 113, 16, 0, 7, 0, 0, 2, 3.25)
    # Event Notification, event 2: the IG's start check answer (serial 5, result 2 = a clear spot is
    # at the offsets, reason 1 = in or under a building), 12.5 m north and 40 m west
    v['event_spot'] = struct.pack(o + 'BBHIff', 116, 16, 2, 5 | (2 << 16) | (1 << 24), 12.5, -40.0)
    # Component Control, Simulation state (System 13, component 2): crashed, speed 1, start check 5,
    # flags on the ground | check wanted | ground given, the simulator's ground 37.5 m MSL, moved 0 m
    v['comp_sim_state'] = struct.pack(o + 'BBHHBBfIIffI', 4, 32, 2, 0, 13, 2, 1.0, 5, 1 | 2 | 8, 37.5, 0.0, 0)
    # Component Control, Crash text (System 13, component 7), part 0, State 1 (something was hit):
    # 24 characters, 4 a word, the first in the high byte
    v['comp_crash_text'] = struct.pack(o + 'BBHHBB6I', 4, 32, 7, 0, 13, 1, *struct.unpack('>6I', b'Collision: main rotor wi'))
    # Component Control, Pilot aids (System 13, component 8), State 1: engaged autopilot modes ALT |
    # HOVER (the flight computers' AP_* bits 1 | 16), flags: the simulator takes the menu's requests |
    # the modes are the flight computers' | the pilot guidance is there | its advice is on | the
    # MASTER CAUTION lamp is lit
    v['comp_pilot_aids'] = struct.pack(o + 'BBHHBB6I', 4, 32, 8, 0, 13, 1, 1 | 16, 1 | 2 | 4 | 8 | 64, 0, 0, 0, 0)
    # Component Control, Engine 1 (Entity 0, component 5), running: N1 98.5 %, TOT 640 degC, torque
    # 55 %, the engine control switch FLY (2) + 1, the engine control state FLY (5) + 1
    v['comp_engine'] = struct.pack(o + 'BBHHBBfffIII', 4, 32, 5, 0, 0, 1, 98.5, 640.0, 55.0, 2 + 1, 5 + 1, 0)
    # Component Control, Obstacle shape (Entity class 0, component 20, Instance ID = the obstacle's
    # entity 1000), State 0 (a block): half length 10 m, half width 5 m, height 25 m, flags: on the
    # ground, obstacle number 1 in channel group 0
    v['comp_obst_shape'] = struct.pack(o + 'BBHHBBfffIII', 4, 32, 20, 1000, 0, 0, 10.0, 5.0, 25.0, 1, 1, 0)
    # Component Control, Obstacle set (System 13, component 9), State 1: revision 7, 2 obstacles,
    # the proximity alert on obstacle 2, none hit, a destination is marked
    v['comp_obst_set'] = struct.pack(o + 'BBHHBB6I', 4, 32, 9, 0, 13, 1, 7, 2, 2, 0, 1, 0)
    # Component Control, Route (System 13, component 10), State 1: reference point 47.5 deg N,
    # 122.25 deg W (doubles, high word first), route serial 3, 4 points, active point 2, path READY
    # (2), flags FMS engaged + turning (1 + 4)
    v['comp_route'] = struct.pack(o + 'BBHHBBddII', 4, 32, 10, 0, 13, 1, 47.5, -122.25, 3,
                                  4 | (2 << 8) | (2 << 16) | (5 << 24))
    # Component Control, Route point (System 13, component 11, Instance ID = point 1), State 1:
    # 0.0078125 deg north and 0.015625 deg west of the reference point, 187.5 m MSL, fly-by turn
    # radius 252 m, fly-by (0) with no planner flag, route waypoint 1, route serial 3
    v['comp_route_pt'] = struct.pack(o + 'BBHHBBffffII', 4, 32, 11, 1, 13, 1, 0.0078125, -0.015625, 187.5,
                                     252.0, 0 | (0 << 8) | (1 << 16), 3)
    # Component Control, Vision camera (View class 1, component 4, Instance ID = view 1), State 1
    # (cameras powered): 2 m ahead, 1 m left, 0.9 m below the reference point, pitched 3 deg down,
    # focal length 500 px, 480 x 270 px at 10 frames a second
    v['comp_viscam'] = struct.pack(o + 'BBHHBBfffffI', 4, 32, 4, 1, 1, 1, 2.0, -1.0, 0.9, -3.0, 500.0,
                                   480 | (270 << 12) | (10 << 24))
    # Component Control, Vision report (System 13, component 12), State 1: powered, a report,
    # cameras powered (1 + 2 + 4); status valid and its parts (63), 1 obstacle, report 9, picture
    # 42, 85 ms old
    v['comp_vision'] = struct.pack(o + 'BBHHBB6I', 4, 32, 12, 0, 13, 1, 7, 63, 1, 9, 42, 85)
    # Component Control, Sensed box (Entity class 0, component 21, Instance ID = its entity 1200),
    # State 3 (top not seen, new): half length 6 m, half width 4 m, height 30 m, identity 5,
    # confidence 80 %, in 1 picture, picture 42
    v['comp_sensed_box'] = struct.pack(o + 'BBHHBBfffIII', 4, 32, 21, 1200, 0, 3, 6.0, 4.0, 30.0,
                                       5 | (80 << 8) | (1 << 16), 42, 0)
    return v


def c_array(name, b):
    rows = [', '.join('0x%02X' % x for x in b[i:i + 16]) for i in range(0, len(b), 16)]
    return 'static const unsigned char %s[%d] = {\n    %s\n};' % (name, len(b), ',\n    '.join(rows))


def main():
    print('/* Generated by tools/cigi_golden.py from the CIGI 3.3 ICD layouts. Do not edit. */')
    for k, b in packets(BE).items():
        print(c_array('g_' + k, b))
    le = packets(LE)
    print(c_array('g_le_host_msg', le['ig_ctrl'] + le['entity'] + le['component'] + le['hot_req']))
    print(c_array('g_le_ig_msg', le['sof'] + le['hot_resp'] + le['hot_xresp'] + le['event']))


if __name__ == '__main__':
    main()
