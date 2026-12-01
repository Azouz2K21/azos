#!/usr/bin/env python3
"""Regenerate the data dictionary of docs/design/glossary.md from the source tree.

The glossary mixes hand-written text with tables that this script builds from the code. Each
generated table sits between two marker comments:

    <!-- BEGIN GENERATED: <id> -->
    ...
    <!-- END GENERATED: <id> -->

Only the text between a pair of markers is replaced; everything outside the markers is kept as
written. A section whose markers are missing is appended at the end of the file. Run the script
again after merging changes to the code:

    python3 tools/gen_glossary.py           rewrite the generated tables
    python3 tools/gen_glossary.py --check   exit 1 if the tables are out of date (for CI)

What it reads (the globs below pick up new files by themselves):

    signals    the ground-station schema built by signals() in sim/sitl_main.c
    status     the status message of docs/icd/ground-station-protocol.md
    structs    every typedef struct in the headers of STRUCT_GLOBS
    constants  every #define at file level in CONST_GLOBS
    enums      every enum in the headers of STRUCT_GLOBS

Meanings, units and groups come from the comments next to each item in the source. Items that
have no comment there take their text from the CURATED_* tables of this script (add an entry
when you add an uncommented item), or from simple rules (Q16.16 copies of lane A gains, unit of
FCS_FRAMES() counts, angles converted from degrees). The output does not depend on the date, the
machine or the order in which the file system lists files, so a second run changes nothing.

Plain Python 3.6 or later, standard library only.
"""

import argparse
import glob
import json
import os
import re
import sys

# --------------------------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------------------------

GLOSSARY = "docs/design/glossary.md"
SIGNAL_SOURCE = "sim/sitl_main.c"
SIGNAL_FUNCTION = "signals"
STATUS_SOURCE = "docs/icd/ground-station-protocol.md"

STRUCT_GLOBS = [
    "apps/*/include/*.h",
    "apps/*/src/*.h",
    "hal/include/*.h",
    "kernel/include/azos/*.h",
    "sim/*.h",
]
CONST_GLOBS = [
    "apps/*/include/*.h",
    "apps/*/src/*.h",
    "apps/*/src/*.c",
    "apps/*/lanes/*.c",
    "hal/include/*.h",
    "kernel/include/azos/*.h",
    "sim/*.h",
    "sim/*.c",
]

SECTION_TITLES = {
    "signals": "Ground-station signals",
    "status": "Status message fields",
    "structs": "Structures",
    "constants": "Constants",
    "enums": "Enumerations",
}
SECTION_ORDER = ["signals", "status", "structs", "constants", "enums"]

# Meanings of ground-station signals. The schema in sim/sitl_main.c gives name, unit and group
# but no description; add a line here when you add a signal. Keys are the names as shown in the
# table (loop-expanded names use the {a,b} form).
CURATED_SIGNALS = {
    "sim.pos_n": "Aircraft position north of the start origin",
    "sim.pos_e": "Aircraft position east of the start origin",
    "sim.alt": "Height of the aircraft reference point above the ground (field)",
    "sim.vn": "Ground velocity, north component",
    "sim.ve": "Ground velocity, east component",
    "sim.vd": "Ground velocity, down component (positive = descending)",
    "sim.u": "Body-axis velocity, forward",
    "sim.v": "Body-axis velocity, right",
    "sim.w": "Body-axis velocity, down",
    "sim.tas": "True airspeed (velocity relative to the air mass, wind and gusts included)",
    "sim.gs": "Ground speed (horizontal)",
    "sim.phi": "Roll (bank) angle, right wing down positive",
    "sim.theta": "Pitch angle, nose up positive",
    "sim.psi": "Heading, 0 to 360 deg",
    "sim.p": "Roll rate (body x)",
    "sim.q": "Pitch rate (body y)",
    "sim.r": "Yaw rate (body z)",
    "sim.nz": "Normal load factor (1 g in steady level flight)",
    "sim.wow": "Weight on wheels: skids loaded (0/1)",
    "sim.wind_n": "Total wind at the aircraft, north component (mean wind, shear, gusts, turbulence, microburst)",
    "sim.wind_e": "Total wind at the aircraft, east component",
    "sim.wind_d": "Total wind at the aircraft, down component (positive = downdraft)",
    "sim.oat": "Outside air temperature at the aircraft (field temperature less 6.5 K/km)",
    "sim.dens_alt": "Density altitude at the aircraft",
    "sim.agl": "Skid height above the simulator's ground (flat, or the terrain grid), truth",
    "sim.nr": "Main rotor speed, percent of nominal (41.5 rad/s)",
    "sim.thrust_kn": "Main rotor thrust",
    "sim.power_kw": "Shaft power required by the main rotor, tail rotor and accessories",
    "sim.tr_thrust_kn": "Tail rotor thrust (positive pushes the tail right)",
    "sim.flap_fwd_deg": "Main rotor tip-path plane tilt forward, relative to the shaft (3D view)",
    "sim.flap_right_deg": "Main rotor tip-path plane tilt to the right, relative to the shaft (3D view)",
    "sim.coning_deg": "Main rotor blade coning angle (3D view)",
    "sim.inflow": "Induced velocity through the main rotor disc (3D view downwash)",
    "sim.eng{1,2}_n1": "Engine gas-generator speed N1 (model truth)",
    "sim.eng{1,2}_tot": "Engine turbine outlet temperature (model truth)",
    "sim.eng{1,2}_tq": "Engine torque, percent of maximum continuous (model truth)",
    "sim.eng{1,2}_running": "Engine combustion lit (0/1)",
    "sim.eng{1,2}_starter": "Engine starter motor engaged (0/1)",
    "sim.act_fwd": "Forward swashplate servo position, -1 to 1",
    "sim.act_left": "Left swashplate servo position, -1 to 1",
    "sim.act_right": "Right swashplate servo position, -1 to 1",
    "sim.act_tail": "Tail rotor pitch servo position, -1 to 1",
    "sim.coll_deg": "Main rotor collective blade pitch",
    "sim.lon_deg": "Longitudinal cyclic blade pitch (B1, forward positive)",
    "sim.lat_deg": "Lateral cyclic blade pitch (A1, right positive)",
    "sim.tr_deg": "Tail rotor blade pitch",
    "sim.hyd1": "Hydraulic system 1 pressure",
    "sim.hyd2": "Hydraulic system 2 pressure",
    "fcs.phase": "Flight phase (fcs_phase_t)",
    "fcs.law": "Control law in use (fcs_law_t), pilot direct-law selection included",
    "fcs.hover": "Automatic hover phase for the flight-mode annunciator",
    "fcs.phi": "Roll angle from the voted AHRS (navigation solution)",
    "fcs.theta": "Pitch angle from the voted AHRS",
    "fcs.psi": "Heading from the voted AHRS",
    "fcs.p": "Roll rate from the voted IMU",
    "fcs.q": "Pitch rate from the voted IMU",
    "fcs.r": "Yaw rate from the voted IMU",
    "fcs.ias": "Airspeed used by the FCS (indicated airspeed, or ground speed without air data)",
    "fcs.gs": "Ground speed from the voted GNSS",
    "fcs.alt": "Altitude from the vertical complementary filter",
    "fcs.agl": "Height above ground: radar altimeter in range, else altitude minus the flight plan's aerodrome elevation or the learned ground elevation; null when none is valid",
    "fcs.ra": "Radar altimeter height; null when the radar is invalid or above its 400 m range (PFD shows RA ---)",
    "fcs.agl_src": "Source of fcs.agl: radar, flight-plan elevation, held learned elevation, or none",
    "fcs.gnd_elev": "Ground elevation learned from altitude minus radar height (held above the radar's range)",
    "fms.phase": "Mission phase of the flight-management system",
    "fms.leg": "Index of the active waypoint (0 = first)",
    "fms.engaged": "FMS mode engaged (1) or not (0)",
    "fms.dtg": "Distance to go along the route to the landing point",
    "fms.eta": "Time to go to the landing point",
    "fms.xte": "Cross-track error from the active leg, positive right",
    "fms.alt_tgt": "Altitude target of the vertical profile (above mean sea level)",
    "fms.alt_dev": "Altitude minus the altitude target",
    "fms.spd_tgt": "Ground speed target",
    "fms.wpt_dist": "Distance to the active waypoint",
    "fms.go_arounds": "Go-arounds flown in this mission",
    "fcs.hdot": "Vertical speed from the complementary filter, up positive",
    "fcs.vx": "Ground speed forward along the heading",
    "fcs.vy": "Ground speed to the right of the heading",
    "fcs.nr": "Rotor speed as seen by the engine partition P1",
    "fcs.pilot_lon": "Voted longitudinal cyclic, -1 to 1, forward positive",
    "fcs.pilot_lat": "Voted lateral cyclic, -1 to 1, right positive",
    "fcs.pilot_coll": "Voted collective lever, 0 to 1",
    "fcs.pilot_ped": "Voted pedals, -1 to 1, right positive",
    "fcs.cmd_theta": "Pitch attitude command from guidance",
    "fcs.cmd_phi": "Bank angle command from guidance",
    "fcs.cmd_psi": "Heading reference",
    "fcs.cmd_hdot": "Vertical speed command",
    "fcs.cmd_vx": "Forward velocity command (TRC) or speed reference (forward flight)",
    "fcs.cmd_vy": "Lateral velocity command",
    "fcs.cmd_alt": "Altitude reference",
    "fcs.out_coll": "Control-law collective axis output, 0 to 1",
    "fcs.out_lon": "Control-law longitudinal axis output, -1 to 1 (nose-down positive)",
    "fcs.out_lat": "Control-law lateral axis output, -1 to 1",
    "fcs.out_ped": "Control-law pedal axis output, -1 to 1",
    "fcs.servo_fwd": "Voted forward servo command",
    "fcs.servo_left": "Voted left servo command",
    "fcs.servo_right": "Voted right servo command",
    "fcs.servo_tail": "Voted tail servo command",
    "fcs.eng{1,2}_state": "Engine control state of the FADEC (fcs_eng_state_t)",
    "fcs.eng{1,2}_wf": "Fuel flow demand (0..1 of maximum, shown as kg/h with 1.0 = DT_FF_MAX_KGH, 200 kg/h)",
    "fcs.eng{1,2}_abort": "Reason of the last start abort (fcs_abort_t)",
    "fcs.eng{1,2}_relights": "Automatic relight attempts since power-up",
    "fcs.cas_warn": "Number of active warnings",
    "fcs.cas_caut": "Number of active cautions",
    "fcs.cas_adv": "Number of active advisories",
    "sim.master_warning": "MASTER WARNING lamp as lit by the lanes through the HAL (0/1)",
    "sim.master_caution": "MASTER CAUTION lamp as lit by the lanes through the HAL (0/1)",
    "lane{A,B,C}.engaged": "Servo engage relay of the lane closed (hardware, 0/1)",
    "lane{A,B,C}.health": "Lane health from P2 (FAILED when the lane is not running)",
    "lane{A,B,C}.servo_fwd": "The lane's own forward servo command before voting",
    "lane{A,B,C}.servo_left": "The lane's own left servo command before voting",
    "lane{A,B,C}.servo_right": "The lane's own right servo command before voting",
    "lane{A,B,C}.servo_tail": "The lane's own tail servo command before voting",
    "lane{A,B,C}.miscompare": "Largest difference between this lane's servo commands and the vote, as seen by the telemetry lane",
    "lane{A,B,C}.cpu": "Processor load of the last minor frame",
    "lane{A,B,C}.claw_us": "Execution time of the control-law process",
    "lane{A,B,C}.overruns": "Execution-budget overruns of all processes since boot",
}

# Meanings of status-message fields that the ICD does not describe in a bullet of its own.
CURATED_STATUS = {
    "type": "Message type, always \"status\"",
    "t": "Simulation time, s",
    "paused": "Simulation paused",
    "speed": "Simulation speed factor (0.25 to 4)",
    "crashed": "The crash detector of the model has fired; the model is frozen",
    "crash_reason": "Why the model crashed (empty otherwise)",
    "phase": "Flight phase of the lane used for telemetry",
    "law": "Control law in use",
    "modes.pitch": "Pitch axis mode (fcs_axis_mode_t)",
    "modes.roll": "Roll axis mode (fcs_axis_mode_t)",
    "modes.yaw": "Yaw axis mode (fcs_yaw_mode_t)",
    "modes.heave": "Heave (collective) axis mode (fcs_heave_mode_t)",
    "modes.ap": "Engaged autopilot modes",
    "modes.armed": "Armed autopilot modes (always empty in this version)",
    "sel.hdg": "Selected heading, deg",
    "sel.alt": "Selected altitude, m",
    "sel.spd": "Selected speed, m/s",
    "sel.wp_n": "Waypoint north, m",
    "sel.wp_e": "Waypoint east, m",
    "lanes[].id": "Lane letter",
    "lanes[].engaged": "Servo engage relay closed",
    "lanes[].pbit": "Power-up BIT status",
    "lanes[].impl": "Control-law implementation of the lane (from fcs_claw_ops_t::name)",
    "lanes[].cpu_pct": "Processor load of the last minor frame, %",
    "lanes[].max_exec_us": "Largest control-law execution time, us",
    "lanes[].overruns": "Execution-budget overruns",
    "lanes[].miscompares": "Times the lane's command miscompared with the vote (counted by the simulator)",
    "lanes[].faults": "Faults active in the lane's P2",
    "engines[].id": "Engine number",
    "engines[].switch": "Engine control switch: OFF, IDLE, FLY",
    "cas[].text": "Message text",
    "annunc.master_warning": "MASTER WARNING lamp",
    "annunc.master_caution": "MASTER CAUTION lamp",
    "annunc.aural": "Text of the alert the aural generator sounds, or null",
    "maint.active": "Maintenance mode active",
    "maint.ibit": "Initiated BIT status",
    "maint.ibit_progress": "Initiated BIT progress, %",
    "maint.rig": "Servo being rigged, empty when none",
    "injected": "Faults injected in the simulator, as short texts",
    "scenario.active": "A scenario is running",
    "scenario.id": "Scenario identifier (file name without .scn)",
    "scenario.name": "Scenario name",
    "scenario.t": "Seconds since the aircraft release, or null",
    "scenario.pending": "Timed commands still to run",
    "scenario.next": "Seconds until the next timed command, or null",
    "lanes[].state": "Lane state",
    "lanes[].health": "Lane health from P2",
    "engines[].state": "Engine control state of the FADEC",
    "cas[].level": "Alert level",
    "env.wind_from": "Direction the mean wind blows from, deg",
    "env.wind_speed": "Mean wind speed at 10 m above the ground, m/s",
    "env.turb": "Turbulence intensity, 0..1",
    "env.shear": "Wind shear exponent: the wind at height h is the 10 m wind times (h / 10 m)^shear (to 300 m)",
    "env.gust_amp": "Largest peak of the discrete gusts, m/s (0 = no gusts)",
    "env.gust_period": "Mean time between gusts, s",
    "env.oat": "Outside air temperature at the field, deg C",
    "env.elev": "Field elevation, m",
    "env.vis": "Visibility, m (display and camera only)",
    "env.cloud_base": "Cloud base above the field, m (display and camera only)",
    "env.cloud_cover": "Cloud cover, 0..1 (display and camera only)",
    "env.rain": "Rain, 0..1 (display and camera only)",
    "env.hour": "Local time of day, h (display and camera only)",
    "env.dens_alt": "Density altitude at the aircraft, m",
    "env.sigma": "Air density at the aircraft divided by the ISA sea-level density",
    "env.microburst": "Microburst, or null when there is none",
    "env.microburst.n": "Microburst centre north, m",
    "env.microburst.e": "Microburst centre east, m",
    "env.microburst.radius": "Microburst core radius, m",
    "env.microburst.speed": "Microburst peak downdraft, m/s",
}

# Units and meanings of #define constants that have no comment in the source, by file name.
CURATED_CONSTANTS = {
    "heli.c": {
        "PI": ("", "Pi"),
        "D2R": ("rad/deg", "Degrees to radians"),
        "R2D": ("deg/rad", "Radians to degrees"),
        "RHO": ("kg/m^3", "ISA sea-level air density"),
        "G": ("m/s^2", "Gravity"),
        "MASS": ("kg", "Aircraft mass"),
        "IXX": ("kg m^2", "Roll moment of inertia"),
        "IYY": ("kg m^2", "Pitch moment of inertia"),
        "IZZ": ("kg m^2", "Yaw moment of inertia"),
        "R_MR": ("m", "Main rotor radius"),
        "A_MR": ("m^2", "Main rotor disc area"),
        "SIGMA": ("", "Main rotor solidity (blade area / disc area)"),
        "A_LIFT": ("1/rad", "Blade lift-curve slope"),
        "CD0": ("", "Blade profile drag coefficient"),
        "OMEGA0": ("rad/s", "Nominal main rotor speed (100 % NR, about 396 rpm)"),
        "LOCK": ("", "Blade Lock number (aerodynamic to inertia forces); sets flapping damping and lag"),
        "K_HUB": ("N m/rad", "Hub stiffness: moment per radian of disc tilt at 100 % NR"),
        "HUB_Z": ("m", "Rotor hub height above the reference point (z down, so negative)"),
        "KAPPA": ("", "Induced-power factor (non-ideal inflow)"),
        "COLL_MAX_DEG": ("deg", "Collective blade pitch at full collective (1.0)"),
        "LON_MAX_DEG": ("deg", "Longitudinal cyclic pitch at full longitudinal axis (1.0)"),
        "LAT_MAX_DEG": ("deg", "Lateral cyclic pitch at full lateral axis (1.0)"),
        "I_ROTOR": ("kg m^2", "Rotor and drive-train polar moment of inertia"),
        "TAU_INFLOW": ("s", "Dynamic-inflow time constant"),
        "L_TR": ("m", "Tail rotor arm behind the reference point"),
        "Z_TR": ("m", "Tail rotor height above the reference point (z down, so negative)"),
        "K_TR": ("N/deg", "Tail rotor thrust per degree of blade pitch at 100 % NR"),
        "KV_TR": ("N s/m", "Tail rotor thrust lost per m/s of sideways air through the duct"),
        "A_TR": ("m^2", "Tail rotor (duct) disc area"),
        "TR_PITCH0": ("deg", "Tail rotor pitch with the tail servo centred"),
        "TR_PITCH_RANGE": ("deg", "Tail rotor pitch change from centre to full tail servo"),
        "FX_AREA": ("m^2", "Fuselage drag area, forward"),
        "FY_AREA": ("m^2", "Fuselage drag area, sideways"),
        "FZ_AREA": ("m^2", "Fuselage drag area, vertical"),
        "S_HS": ("m^2", "Horizontal stabiliser area"),
        "L_HS": ("m", "Horizontal stabiliser arm"),
        "S_VF": ("m^2", "Vertical fin area"),
        "L_VF": ("m", "Vertical fin arm"),
        "A_SURF": ("1/rad", "Lift-curve slope of the stabiliser and fin"),
        "P_ENG_REF": ("W", "Engine power at N1 100 % (sea level, ISA)"),
        "P_MCP": ("W", "Maximum continuous power of one engine: 100 % torque at 100 % NR"),
        "P_ACC": ("W", "Accessory (gearbox, pumps, generators) power at 100 % NR"),
        "ACT_RATE": ("1/s", "Servo rate limit with both hydraulic systems (full travel is 2)"),
        "ACT_TAU": ("s", "Servo time constant"),
        "HYD_NOMINAL": ("bar", "Hydraulic pressure delivered by the gearbox pumps at speed"),
        "SKID_K": ("N/m", "Skid contact stiffness per contact point"),
        "SKID_C": ("N s/m", "Skid contact damping per contact point"),
        "SKID_MU": ("", "Skid friction coefficient (sliding)"),
        "SKID_CT": ("N s/m", "Skid friction slope at low sliding speed"),
        "SKID_Z": ("m", "Skid contact points below the reference point"),
    },
    "heli.h": {
        "HELI_ACTS": ("", "Servo actuators in the model (forward, left, right, tail)"),
        "HELI_ENGINES": ("", "Engines in the model"),
    },
    "world.c": {
        "PI": ("", "Pi"),
        "D2R": ("rad/deg", "Degrees to radians"),
        "WDG_TIMEOUT_MS": ("ms", "Lane watchdog: time without a service before the lane is reset"),
        "REBOOT_DELAY_MS": ("ms", "Delay from a lane reset to its reboot (aligned to a major frame)"),
        "SKID_HEIGHT": ("m", "Height of the reference point when the aircraft rests on its skids (radar altimeter zero)"),
        "ROM_CRC": ("", "Program CRC the simulated lanes report to the PBIT program-memory test"),
    },
    "world.h": {
        "WORLD_EVENTS": ("", "Events kept in the event ring for the ground station"),
        "WORLD_REPLIES": ("", "Maintenance reply lines kept for the ground station"),
        "WORLD_SCHED": ("", "Timed commands that can wait at once"),
    },
    "sitl_main.c": {
        "FRAME_HZ": ("Hz", "Rate of the frame messages (signal values) to the ground station"),
        "STATUS_HZ": ("Hz", "Rate of the status messages to the ground station"),
        "R2D": ("deg/rad", "Radians to degrees"),
        "WF_TO_KGH": ("kg/h", "Fuel flow at a fuel demand of 1.0 (display scaling of fcs.engN_wf)"),
        "k_sw": ("", "Alias of sim_sw_names (engine switch names)"),
        "k_act": ("", "Alias of sim_act_names (actuator names)"),
        "k_lane_fault": ("", "Alias of sim_lane_fault_names (lane fault names)"),
        "N_OF": ("", "Number of elements of an array"),
        "S": ("", "Add one signal (name, unit, value) to the schema or to a frame"),
        "SE": ("", "Add one enumerated signal (name, name table, value)"),
    },
    "commands.c": {
        "PI": ("", "Pi"),
        "N_OF": ("", "Number of elements of an array"),
    },
    "server.c": {
        "SOCK_BAD": ("", "Invalid socket value of the platform"),
        "sock_close": ("", "Socket close function of the platform"),
        "IN_MAX": ("bytes", "Largest buffered input from one client"),
        "MSG_MAX": ("bytes", "Largest WebSocket message accepted"),
        "OUT_DROP": ("bytes", "Output backlog above which a slow client's frames are dropped"),
    },
    "server.h": {
        "SERVER_MAX_CLIENTS": ("", "Ground-station connections served at once"),
    },
    "claw_b.c": {
        "Q_ONE": ("Q16.16", "1.0 in Q16.16"),
        "Q": ("", "Convert a real constant to Q16.16, rounding to the nearest integer"),
        "B_GROUND_STEP": ("Q16.16", "Largest ground-collective change per frame (0.3 /s times the frame period)"),
        "B_GROUND_STICK": ("Q16.16", "Cyclic gain on the ground (0.3 of flight authority)"),
        "B_MIX_C": ("Q16.16", "Collective gain of the swashplate mixing (0.6)"),
        "B_MIX_CYC": ("Q16.16", "Cyclic gain of the swashplate mixing (0.4)"),
        "B_HALF": ("Q16.16", "0.5: collective at which the pedal feedforward is zero"),
        "B_HUNDRED": ("Q16.16", "100 %: governed rotor speed in NR_GOV"),
    },
}

# Units and meanings of structure fields that have no comment in the source ("struct.field").
CURATED_FIELDS = {
    "heli_in_t.fuel_valve": ("", "Engine fuel shut-off valve open"),
    "heli_in_t.ignition": ("", "Engine igniters on"),
    "heli_in_t.starter": ("", "Engine starter motor engaged"),
    "heli_in_t.turbulence": ("0..1", "Turbulence intensity"),
    "scn_event_t.t": ("s", "Time after the aircraft release"),
    "scn_event_t.t2": ("s", "Latest time; when larger than t the command runs at a random time in t..t2"),
    "scn_event_t.cmd": ("", "Simulator command"),
    "scenario_t.env": ("", "Setup commands run before the start (env and geo lines)"),
    "scenario_t.ev": ("", "Timed commands after the release"),
    "world_event_t.t": ("s", "Simulation time of the event"),
    "world_event_t.level": ("", "Event level: INFO, WARN or ALERT"),
    "world_event_t.text": ("", "Event text"),
    "world_reply_t.lane": ("", "Lane that sent the reply (0..2)"),
    "world_reply_t.text": ("", "Reply line"),
}

# Meanings of enum members that have no comment in the source. Crew-alerting messages, processes
# and ports are described from the tables in the code instead (code_enum_meanings).
CURATED_ENUMS = {
    "PART_FCS": "P0, flight control (DAL A)",
    "PART_ENGINE": "P1, engine control (DAL A)",
    "PART_HEALTH": "P2, health monitoring, BIT and maintenance (DAL B)",
    "PART_IO": "P3, telemetry and maintenance input/output (DAL D)",
    "PH_POWER_UP": "Value at boot, before the first frame of the modes process",
    "PH_PBIT": "Power-up BIT running",
    "PH_GROUND_OFF": "On the ground, no engine running, rotor stopped (NR 10 % or less)",
    "PH_MAINTENANCE": "Maintenance mode active",
    "PH_ENGINE_START": "On the ground, an engine is starting",
    "PH_GROUND_IDLE": "On the ground, an engine running, NR below 95 %",
    "PH_GROUND_RUN": "On the ground, an engine running, NR 95 % or more",
    "PH_TAKEOFF": "Airborne after a ground phase, until 3 m above the ground",
    "PH_HOVER": "Airborne at low speed (not in forward-flight mode)",
    "PH_FORWARD_FLIGHT": "Airborne in forward-flight mode",
    "PH_LANDING": "Below 3 m and descending faster than 0.2 m/s",
    "PH_AUTOROTATION": "Airborne with no engine delivering power",
    "PH_SHUTDOWN": "On the ground, no engine running, rotor still turning (NR above 10 %)",
    "PH_PBIT_FAIL": "Power-up BIT failed",
    "LAW_NORMAL": "Full law: attitude command in pitch and roll, yaw-rate command",
    "LAW_DEGRADED": "Attitude lost: rate command in pitch and roll, lever drives the collective",
    "LAW_DIRECT": "Body rates lost or pilot selection: stick to servo, rate damping when rates are valid",
    "AX_GROUND": "On the ground: 0.3 of the cyclic authority, integrators held at zero",
    "AX_TRC": "Translational rate command: the stick commands ground velocity",
    "AX_ACAH": "Attitude command, attitude hold (low speed without velocity data)",
    "AX_SPEED": "Forward flight, pitch: holds the speed reference",
    "AX_ATTITUDE": "Forward flight, roll: the stick commands bank; heading hold when centred",
    "AX_RATE": "DEGRADED law: the stick commands pitch or roll rate",
    "AX_DIRECT": "DIRECT law",
    "AX_MAINT": "Maintenance phase",
    "YAW_GROUND": "On the ground: the pedals drive the tail rotor directly",
    "YAW_HDG_HOLD": "Heading hold",
    "YAW_RATE": "The pedals command yaw rate",
    "YAW_COORD": "Forward flight: turn coordination plus a pedal yaw rate",
    "YAW_DIRECT": "DIRECT law",
    "HV_GROUND": "Collective moves to flat pitch (0.05) at 0.3 per second",
    "HV_ALT_HOLD": "Altitude hold, through the vertical-speed loop",
    "HV_VSPEED": "Vertical-speed command from the lever or an autopilot mode",
    "HV_NR_GOV": "Autorotation: the collective governs rotor speed to 100 %",
    "HV_DIRECT": "The lever drives the collective",
    "AP_ALT": "ALT: fly to and hold the selected altitude",
    "AP_HDG": "HDG: fly the selected heading",
    "AP_SPD": "SPD: fly the selected speed",
    "AP_NAV": "NAV: fly to the selected waypoint and hover over it",
    "AP_HOVER": "HOVER: slow down and hold the position",
    "AP_AUTO_TO": "AUTO T/O: climb at 1.5 m/s to a 10 m hover",
    "AP_AUTO_LAND": "AUTO LAND: descend at 1 m/s, 0.5 m/s below 5 m, until touchdown",
    "LS_OFF": "Not running: reported by the other lanes for a lane whose messages are not fresh",
    "LS_BOOT": "Booting: an observer's state (simulator status); the flight software never sets it",
    "LS_PBIT": "Power-up BIT running",
    "LS_OPERATE": "Operating; may engage",
    "LS_FAILED": "A self-detected fault is latched; outputs disengaged until an FCC reset",
    "LS_HALTED": "Processor halted: an observer's state (simulator status); the flight software never sets it",
    "HEALTH_OK": "No fault active",
    "HEALTH_DEGRADED": "At least one fault active",
    "HEALTH_FAILED": "Power-up BIT failed or the lane is FAILED",
    "BIT_IDLE": "Not run",
    "BIT_RUNNING": "In progress",
    "BIT_PASS": "Passed",
    "BIT_FAIL": "Failed",
    "SG_IMU": "Body rates p, q, r and specific forces ax, ay, az",
    "SG_AHRS": "Roll, pitch and heading",
    "SG_AIR": "Indicated airspeed, pressure altitude and its rate",
    "SG_RADALT": "Radar altitude",
    "SG_GNSS": "Position (north, east, altitude) and velocity (north, east, down)",
    "SG_INCEPT": "Pilot inceptors: cyclic, collective lever, pedals",
    "SG_NR": "Rotor speed",
    "SG_ENG1": "Engine 1 N1, TOT, torque and oil pressure",
    "SG_ENG2": "Engine 2 N1, TOT, torque and oil pressure",
    "SG_LVDT": "Servo position feedback",
    "IN_HYD1": "Hydraulic system 1 pressure",
    "IN_HYD2": "Hydraulic system 2 pressure",
    "IN_BUS": "Electrical bus voltage",
    "IN_SEL_HDG": "Selected heading",
    "IN_SEL_ALT": "Selected altitude",
    "IN_SEL_SPD": "Selected speed",
    "IN_SEL_WPN": "Waypoint north",
    "IN_SEL_WPE": "Waypoint east",
    "IN_WOW": "Weight on wheels",
    "IN_MAINT_SW": "Maintenance switch",
    "IN_DIRECT_SW": "Direct-law switch",
    "IN_ENG_SW1": "Engine 1 control switch",
    "IN_ENG_SW2": "Engine 2 control switch",
    "IN_BUTTONS": "Cockpit button word",
    "CAS_NONE": "No alert",
    "CAS_ADVISORY": "Advisory (cyan): no master lamp",
    "CAS_CAUTION": "Caution (amber): MASTER CAUTION",
    "CAS_WARNING": "Warning (red): MASTER WARNING and aural alert",
    "FLT_NONE": "No fault",
    "FLT_PBIT_CPU": "PBIT: processor test failed",
    "FLT_PBIT_RAM": "PBIT: RAM test failed",
    "FLT_PBIT_ROM": "PBIT: program CRC wrong",
    "FLT_PBIT_NVM": "PBIT: NVM test failed",
    "FLT_PBIT_WDG": "PBIT: watchdog test failed",
    "FLT_PBIT_CONFIG": "PBIT: AZOS configuration CRC wrong",
    "FLT_PBIT_IO": "PBIT: input/output wrap-around test failed",
    "FLT_PBIT_CCDL": "PBIT: a CCDL partner did not answer within 3 s (recorded, not a failure)",
    "FLT_PBIT_SENSORS": "PBIT: one of this lane's own IMU, AHRS, inceptor, rotor-speed or servo-position sensors was not valid within 3 s",
    "FLT_LANE_MISCOMPARE": "This lane's command miscompared with the vote",
    "FLT_OS_OVERRUN": "AZOS frame overrun",
    "FLT_OS_SEQUENCE": "AZOS sequence error (a critical process missed its release)",
    "FLT_OS_OTHER": "Other AZOS health-monitor error (detail: error class)",
    "FLT_POWER_LOW": "Bus voltage below 24 V",
    "FLT_ENG_START_ABORT": "Engine start aborted (detail: engine)",
    "FLT_ENG_OVERTEMP": "TOT above its limit (detail: engine)",
    "FLT_ENG_OVERTORQUE": "Torque above its limit plus 2 % (detail: engine)",
    "FLT_ENG_N1_HIGH": "N1 above its limit (detail: engine)",
    "FLT_NR_LOW": "Rotor speed below 95 % in flight",
    "FLT_NR_HIGH": "Rotor speed above 108 %",
    "FLT_LAW_DEGRADED": "Control law DEGRADED",
    "FLT_LAW_DIRECT": "Control law DIRECT",
    "CCDL_CH_SENSORS": "Channel 0: sensor message, sent by the input process",
    "CCDL_CH_COMMANDS": "Channel 1: command message, sent by the control-law process",
    "AXIS_COLL": "Collective, 0..1",
    "AXIS_LON": "Longitudinal cyclic, -1..1 (nose-down positive)",
    "AXIS_LAT": "Lateral cyclic, -1..1 (right positive)",
    "AXIS_PED": "Pedal (tail rotor), -1..1 (right positive)",
    "INT_PITCH": "Pitch integrator",
    "INT_ROLL": "Roll integrator",
    "INT_YAW": "Yaw integrator",
    "INT_HEAVE": "Heave (collective) integrator",
    "HELI_RESET_GROUND": "On the ground, engines off",
    "HELI_RESET_HOVER": "Trimmed hover at 30 m",
    "HELI_RESET_CRUISE": "Trimmed cruise at 300 m and 40 m/s",
    "SF_IMU": "IMU", "SF_AHRS": "AHRS", "SF_AIR": "Air data", "SF_RADALT": "Radar altimeter",
    "SF_GNSS": "GNSS receiver", "SF_INCEPT": "Inceptor sensors", "SF_LVDT": "Servo position sensors",
    "SF_NR": "Rotor speed sensor",
    "FM_NONE": "No fault",
    "FM_FREEZE": "The value freezes at the moment of injection",
    "FM_BIAS": "A fixed offset is added",
    "FM_NOISE": "Extra random noise is added",
    "FM_HARDOVER": "The value goes to an extreme",
    "FM_INVALID": "The sensor reports invalid data",
    "FM_DRIFT": "An offset grows with time",
    "LF_NONE": "No fault",
    "LF_HALT": "The lane processor stops (the watchdog then opens its relay)",
    "LF_HARDOVER": "The lane drives the forward servo to full travel",
    "LF_BABBLE": "The lane corrupts its CCDL messages",
    "LP_OFF": "Lane power off",
    "LP_WAIT_BOOT": "Powered, waiting for its boot time",
    "LP_RUNNING": "Running",
    "LP_HALTED": "Halted",
}

# Unit from the end of a constant's name, when its comment gives none.
NAME_UNITS = [
    ("_BAR", "bar"), ("_V", "V"), ("_MS", "ms"), ("_US", "us"), ("_HZ", "Hz"), ("_DEG", "deg"),
    ("_BYTES", "bytes"), ("_KG", "kg"), ("_M", "m"),
]

# Lane B constants named after the lane A gain they copy (when the names differ).
LANE_B_ALIASES = {
    "FLAT": "A_FLAT_PITCH",
    "RAMP_DT": "A_GROUND_RAMP",
    "HV_ERR_MAX": "HV_ERR_MAX",
}

# Types that a C cast may name, for the constant evaluator.
FLOAT_TYPES = {"float", "double"}
INT_TYPES = {
    "int": None, "unsigned": 32, "long": None, "short": None, "char": None,
    "int8_t": None, "int16_t": None, "int32_t": None, "int64_t": None,
    "uint8_t": 8, "uint16_t": 16, "uint32_t": 32, "uint64_t": 64,
    "size_t": 64, "q16_t": None, "sig_atomic_t": None,
}

# Words that may start the unit part of a comment ("Rotor speed, %." gives the unit "%").
UNIT_START = re.compile(
    r"^(%|percent\b|deg\b|deg/s|deg C\b|degC\b|degrees\b|rad\b|rad/s|rad/rad|m\b|m/s|m\^|s\b|ms\b|us\b|"
    r"Hz\b|bar\b|V\b|W\b|kW\b|N\b|kN\b|kg\b|kg/|g\b|1/s|per\b|fuel per\b|bytes\b|frames\b|half-rate frames\b|"
    r"lane bits\b|bits\b|0\.\.|-1\.\.|-?\d+(\.\d+)?\s*\.\.|Q16\.16\b|% of\b|fraction\b|ratio\b)"
)
RANGE_ONLY = re.compile(r"^-?\d+(\.\d+)?\s*\.\.\s*-?\d+(\.\d+)?( pi)?$")


# --------------------------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------------------------

def read_text(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return f.read().replace("\r\n", "\n")


def expand_globs(root, patterns):
    files = set()
    for pat in patterns:
        for p in glob.glob(os.path.join(root, pat)):
            if os.path.isfile(p):
                files.add(os.path.relpath(p, root).replace(os.sep, "/"))
    return sorted(files)


def md_text(s):
    """Plain table-cell text: escape what would break a Markdown table or start markup."""
    s = " ".join(str(s).split())
    s = s.replace("\\", "\\\\").replace("|", "\\|").replace("*", "\\*").replace("<", "&lt;")
    return s


def md_code(s):
    """Inline code in a table cell."""
    s = " ".join(str(s).split())
    if not s:
        return ""
    s = s.replace("|", "\\|")
    if "`" in s:
        return "`` " + s + " ``"
    return "`" + s + "`"


def table(header, rows):
    out = ["| " + " | ".join(header) + " |", "|" + "|".join(["---"] * len(header)) + "|"]
    for r in rows:
        out.append("| " + " | ".join(r) + " |")
    return out


def split_unit(text):
    """Split 'Rotor speed, %' into ('Rotor speed', '%'). Returns (meaning, unit)."""
    t = " ".join(text.split()).strip()
    t = t.rstrip(".").strip()
    if not t:
        return "", ""
    if RANGE_ONLY.match(t):
        return "", t
    k = t.rfind(", ")
    if k < 0:
        return t, ""
    cand = t[k + 2:].strip()
    note = ""
    m = re.match(r"^(.*?)\s*(\(.*\))$", cand)
    if m:
        cand, note = m.group(1).strip(), m.group(2)
    if cand and len(cand) <= 32 and UNIT_START.match(cand):
        meaning = t[:k].strip()
        if note:
            meaning = meaning + " " + note
        return meaning, cand
    return t, ""


def first_sentence(text):
    t = " ".join(text.split())
    m = re.match(r"^(.+?\.)(\s|$)", t)
    return (m.group(1) if m else t).rstrip(".")


# --------------------------------------------------------------------------------------------
# C lexer: comments, strings and brace depth
# --------------------------------------------------------------------------------------------

class CFile(object):
    """A C source with its comments located and a copy in which comments and strings are blank."""

    def __init__(self, path, text):
        self.path = path
        self.text = text
        self.comments = []      # (start, end, raw)
        code = list(text)       # comments blanked, strings kept
        blank = list(text)      # comments and string contents blanked
        i, n = 0, len(text)
        while i < n:
            c = text[i]
            if c == '"' or c == "'":
                j = i + 1
                while j < n and text[j] != c and text[j] != "\n":
                    j += 2 if text[j] == "\\" else 1
                for k in range(i + 1, min(j, n)):
                    if blank[k] != "\n":
                        blank[k] = " "
                i = j + 1
                continue
            if text.startswith("/*", i):
                j = text.find("*/", i + 2)
                j = n if j < 0 else j + 2
                self.comments.append((i, j, text[i:j]))
                for k in range(i, j):
                    if text[k] != "\n":
                        code[k] = " "
                        blank[k] = " "
                i = j
                continue
            if text.startswith("//", i):
                j = text.find("\n", i)
                j = n if j < 0 else j
                self.comments.append((i, j, text[i:j]))
                for k in range(i, j):
                    code[k] = " "
                    blank[k] = " "
                i = j
                continue
            i += 1
        self.code = "".join(code)
        # braces of 'extern "C" {' blocks (inside #ifdef __cplusplus) do not open a scope
        blank_lines = "".join(blank).split("\n")
        in_cpp = False
        for k, ln in enumerate(blank_lines):
            s = ln.strip()
            if re.match(r"#\s*(ifdef\s+__cplusplus|if\s+defined\s*\(\s*__cplusplus\s*\))", s):
                in_cpp = True
            elif in_cpp and re.match(r"#\s*endif\b", s):
                in_cpp = False
            elif in_cpp:
                blank_lines[k] = ln.replace("{", " ").replace("}", " ")
        self.blank = "\n".join(blank_lines)
        self.line_starts = [0]
        for m in re.finditer("\n", text):
            self.line_starts.append(m.end())
        self.code_lines = self.code.split("\n")
        self.blank_lines = self.blank.split("\n")
        self.depth_before = []  # brace depth at the start of each line
        d = 0
        for ln in self.blank_lines:
            self.depth_before.append(d)
            d += ln.count("{") - ln.count("}")
        # comments by the line they start and end on
        self.comment_start_line = {}
        self.comment_end_line = {}
        for idx, (s, e, raw) in enumerate(self.comments):
            self.comment_start_line.setdefault(self.line_of(s), []).append(idx)
            self.comment_end_line.setdefault(self.line_of(max(s, e - 1)), []).append(idx)

    def line_of(self, offset):
        lo, hi = 0, len(self.line_starts) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if self.line_starts[mid] <= offset:
                lo = mid
            else:
                hi = mid - 1
        return lo


def comment_kind(raw):
    if raw.startswith("/**<") or raw.startswith("//!<") or raw.startswith("///<"):
        return "after"
    if raw.startswith("/**") or raw.startswith("/*!") or raw.startswith("///"):
        return "doc"
    return "plain"


def comment_text(raw):
    """Text of a comment without its markers, Doxygen tags reduced to the brief description."""
    s = raw
    for p in ("/**<", "//!<", "///<", "/**", "/*!", "/*", "///", "//"):
        if s.startswith(p):
            s = s[len(p):]
            break
    if s.endswith("*/"):
        s = s[:-2]
    lines = []
    for ln in s.split("\n"):
        ln = ln.strip()
        if ln.startswith("*"):
            ln = ln[1:].strip()
        lines.append(ln)
    text = "\n".join(lines).strip()
    if "@brief" in text:
        text = text.split("@brief", 1)[1]
    out = []
    for ln in text.split("\n"):
        if ln.startswith("@"):
            break
        if not ln and out:
            break
        out.append(ln)
    return " ".join(" ".join(out).split())


# --------------------------------------------------------------------------------------------
# C constant-expression evaluator (enough for the constants of this project)
# --------------------------------------------------------------------------------------------

class EvalError(Exception):
    pass


TOKEN_RE = re.compile(
    r"\s*(?:(?P<num>0[xX][0-9A-Fa-f]+[uUlL]*|(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?[uUlLfF]*)"
    r"|(?P<id>[A-Za-z_]\w*)|(?P<op><<|>>|<=|>=|==|!=|&&|\|\||[-+*/%()<>?:~!&|^,]))"
)


def tokenize(expr):
    toks, pos = [], 0
    expr = expr.strip()
    while pos < len(expr):
        m = TOKEN_RE.match(expr, pos)
        if not m or m.end() == pos:
            raise EvalError("bad token at " + expr[pos:])
        pos = m.end()
        if m.group("num") is not None:
            toks.append(("num", m.group("num")))
        elif m.group("id") is not None:
            toks.append(("id", m.group("id")))
        else:
            toks.append(("op", m.group("op")))
    return toks


def parse_number(s):
    t = s.rstrip("uUlLfF") if not s.lower().startswith("0x") else s.rstrip("uUlL")
    if t.lower().startswith("0x"):
        return int(t, 16)
    if "." in t or "e" in t.lower() or s[-1:] in "fF":
        return float(t)
    return int(t)


def c_div(a, b):
    if b == 0:
        raise EvalError("division by zero")
    if isinstance(a, int) and isinstance(b, int):
        q = abs(a) // abs(b)
        return q if (a >= 0) == (b >= 0) else -q
    return float(a) / float(b)


def c_mod(a, b):
    if not (isinstance(a, int) and isinstance(b, int)) or b == 0:
        raise EvalError("bad %")
    return a - c_div(a, b) * b


class Parser(object):
    """Precedence-climbing parser of a C constant expression."""

    BIN = [
        ("?", 1), ("||", 2), ("&&", 3), ("|", 4), ("^", 5), ("&", 6), ("==", 7), ("!=", 7),
        ("<", 8), (">", 8), ("<=", 8), (">=", 8), ("<<", 9), (">>", 9), ("+", 10), ("-", 10),
        ("*", 11), ("/", 11), ("%", 11),
    ]

    def __init__(self, toks, lookup):
        self.toks = toks
        self.i = 0
        self.lookup = lookup
        self.prec = dict(self.BIN)

    def peek(self):
        return self.toks[self.i] if self.i < len(self.toks) else (None, None)

    def take(self, value=None):
        t = self.peek()
        if t[0] is None or (value is not None and t[1] != value):
            raise EvalError("expected " + str(value))
        self.i += 1
        return t

    def parse(self):
        v = self.expr(0)
        if self.i != len(self.toks):
            raise EvalError("trailing tokens")
        return v

    def expr(self, min_prec):
        left = self.unary()
        while True:
            kind, op = self.peek()
            if kind != "op" or op not in self.prec or self.prec[op] < min_prec:
                return left
            p = self.prec[op]
            self.i += 1
            if op == "?":
                a = self.expr(0)
                self.take(":")
                b = self.expr(p)
                left = a if left else b
                continue
            right = self.expr(p + 1)
            left = self.apply(op, left, right)

    def apply(self, op, a, b):
        if op == "+":
            return a + b
        if op == "-":
            return a - b
        if op == "*":
            return a * b
        if op == "/":
            return c_div(a, b)
        if op == "%":
            return c_mod(a, b)
        if op in ("<<", ">>", "&", "|", "^"):
            if not (isinstance(a, int) and isinstance(b, int)):
                raise EvalError("bit operation on a real")
            return {"<<": a << b, ">>": a >> b, "&": a & b, "|": a | b, "^": a ^ b}[op]
        if op == "==":
            return int(a == b)
        if op == "!=":
            return int(a != b)
        if op == "<":
            return int(a < b)
        if op == ">":
            return int(a > b)
        if op == "<=":
            return int(a <= b)
        if op == ">=":
            return int(a >= b)
        if op == "&&":
            return int(bool(a) and bool(b))
        if op == "||":
            return int(bool(a) or bool(b))
        raise EvalError("operator " + op)

    def unary(self):
        kind, val = self.peek()
        if kind == "op" and val in ("-", "+", "~", "!"):
            self.i += 1
            v = self.unary()
            if val == "-":
                return -v
            if val == "+":
                return v
            if val == "~":
                if not isinstance(v, int):
                    raise EvalError("~ on a real")
                return ~v
            return int(not v)
        if kind == "op" and val == "(":
            # cast?
            if self.i + 2 < len(self.toks) and self.toks[self.i + 1][0] == "id" and \
                    self.toks[self.i + 2] == ("op", ")") and \
                    (self.toks[self.i + 1][1] in FLOAT_TYPES or self.toks[self.i + 1][1] in INT_TYPES):
                typ = self.toks[self.i + 1][1]
                self.i += 3
                v = self.unary()
                if typ in FLOAT_TYPES:
                    return float(v)
                iv = int(v)  # truncates toward zero, like C
                bits = INT_TYPES[typ]
                if bits:
                    iv &= (1 << bits) - 1
                return iv
            self.i += 1
            v = self.expr(0)
            self.take(")")
            return v
        if kind == "num":
            self.i += 1
            return parse_number(val)
        if kind == "id":
            self.i += 1
            if val == "sizeof":
                raise EvalError("sizeof")
            return self.lookup(val)
        raise EvalError("unexpected " + str(val))


def expand_macros(expr, macros, depth=0):
    """Expand function-like macros (textually), innermost calls first."""
    if depth > 20:
        raise EvalError("macro depth")
    changed = True
    rounds = 0
    while changed and rounds < 50:
        changed = False
        rounds += 1
        for name, (params, body) in macros.items():
            m = re.search(r"\b" + re.escape(name) + r"\s*\(", expr)
            if not m:
                continue
            start = m.end()
            depth_p, k, args, cur = 1, start, [], ""
            while k < len(expr) and depth_p > 0:
                ch = expr[k]
                if ch == "(":
                    depth_p += 1
                elif ch == ")":
                    depth_p -= 1
                    if depth_p == 0:
                        break
                if ch == "," and depth_p == 1:
                    args.append(cur)
                    cur = ""
                else:
                    cur += ch
                k += 1
            if depth_p != 0:
                raise EvalError("unbalanced macro call")
            args.append(cur)
            if len(params) != len(args):
                raise EvalError("macro arity")
            out = body
            for p, a in zip(params, args):
                out = re.sub(r"\b" + re.escape(p) + r"\b", "(" + a.strip() + ")", out)
            expr = expr[:m.start()] + "(" + out + ")" + expr[k + 1:]
            changed = True
            break
    return expr


class Evaluator(object):
    """Evaluates #define values, looking names up in the file first and then in the headers."""

    def __init__(self):
        self.objects = {}     # file -> {name: value text}
        self.functions = {}   # file -> {name: (params, body)}
        self.header_objects = {}
        self.header_functions = {}
        self.cache = {}

    def add(self, path, name, params, value):
        if params is None:
            self.objects.setdefault(path, {})[name] = value
            if path.endswith(".h"):
                self.header_objects.setdefault(name, value)
        else:
            self.functions.setdefault(path, {})[name] = (params, value)
            if path.endswith(".h"):
                self.header_functions.setdefault(name, (params, value))

    def value(self, path, expr, extra=None, seen=None):
        seen = set() if seen is None else seen
        macros = dict(self.header_functions)
        macros.update(self.functions.get(path, {}))
        text = expand_macros(expr, macros)
        local = self.objects.get(path, {})

        def lookup(name):
            if extra is not None and name in extra:
                return extra[name]
            key = (path, name) if name in local else ("<h>", name)
            if key in self.cache:
                return self.cache[key]
            if name in seen:
                raise EvalError("recursive " + name)
            src = local.get(name, self.header_objects.get(name))
            if src is None:
                raise EvalError("unknown " + name)
            v = self.value(path if name in local else "<h>", src, None, seen | {name})
            self.cache[key] = v
            return v

        return Parser(tokenize(text), lookup).parse()


def fmt_value(v):
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, int):
        return str(v)
    if v == int(v) and abs(v) < 1e15:
        return "%.1f" % v if abs(v) < 1e6 else "%.6g" % v
    return "%.6g" % v


# --------------------------------------------------------------------------------------------
# #define extraction
# --------------------------------------------------------------------------------------------

class Define(object):
    def __init__(self, path, line, name, params, value, comment, section, cond):
        self.path, self.line, self.name, self.params = path, line, name, params
        self.value, self.comment, self.section, self.cond = value, comment, section, cond


def parse_defines(cf):
    out = []
    lines = cf.code_lines
    n = len(lines)
    section = ""
    cond = []   # stack of (directive, macro)
    i = 0
    while i < n:
        raw = lines[i]
        s = raw.strip()
        start_line = i
        # join continuation lines
        while s.endswith("\\") and i + 1 < n:
            i += 1
            s = s[:-1] + " " + lines[i].strip()
        depth = cf.depth_before[start_line]
        # a plain block comment standing on its own lines at file level is a section label
        for idx in cf.comment_start_line.get(start_line, []):
            cs, ce, craw = cf.comments[idx]
            if comment_kind(craw) == "plain" and not s and depth == 0:
                section = first_sentence(comment_text(craw))
        m_if = re.match(r"#\s*(ifdef|ifndef|if)\s+(.*)$", s)
        if m_if:
            cond.append((m_if.group(1), m_if.group(2).strip()))
        elif re.match(r"#\s*else\b", s) and cond:
            d, mac = cond[-1]
            cond[-1] = ("else", mac)
        elif re.match(r"#\s*endif\b", s) and cond:
            cond.pop()
        m = re.match(r"#\s*define\s+(\w+)(\(([^)]*)\))?\s*(.*)$", s)
        if m and depth == 0:
            name = m.group(1)
            params = None
            if m.group(2) is not None and raw.strip().startswith("#") and \
                    re.match(r"#\s*define\s+\w+\(", raw.strip()):
                params = [p.strip() for p in m.group(3).split(",") if p.strip()]
            value = m.group(4).strip() if params is not None else (
                (m.group(2) or "") + " " + m.group(4)).strip()
            if value:
                comment = trailing_comment(cf, start_line, i)
                if not comment:
                    comment = leading_comment(cf, start_line)
                c = condition_note(cond, name)
                out.append(Define(cf.path, start_line + 1, name, params, value, comment, section, c))
        elif s and not s.startswith("#") and depth == 0 and not s.startswith("}"):
            # ordinary code at file level ends a section
            if re.match(r"(typedef|static|const|struct|enum|extern|void|int|bool|float|double|uint|char)\b", s):
                section = ""
        i += 1
    return out


def trailing_comment(cf, first, last):
    for ln in range(first, last + 1):
        for idx in cf.comment_start_line.get(ln, []):
            cs, ce, raw = cf.comments[idx]
            line_text = cf.code_lines[ln]
            col = cs - cf.line_starts[ln]
            if line_text[:col].strip():
                return comment_text(raw)
    return ""


def leading_comment(cf, line):
    """Doc comment that ends just above a #define, or above a run of #defines it introduces."""
    k = line - 1
    while k >= 0:
        s = cf.code_lines[k].strip()
        ends = cf.comment_end_line.get(k, [])
        if ends:
            cs, ce, raw = cf.comments[ends[-1]]
            col = cs - cf.line_starts[cf.line_of(cs)]
            starts_alone = not cf.code_lines[cf.line_of(cs)][:col].strip()
            if starts_alone and comment_kind(raw) == "doc":
                return comment_text(raw)
            if not starts_alone:
                # a trailing comment of the previous define: that define has its own meaning
                return ""
            return ""
        if not s:
            return ""
        if re.match(r"#\s*(define|ifndef|ifdef|if|endif|else)\b", s):
            k -= 1
            continue
        return ""
    return ""


def condition_note(cond, name):
    notes = []
    for d, mac in cond:
        if mac.endswith("_H") or mac == "__cplusplus":
            continue
        if d == "ifndef" and mac == name:
            notes.append("can be overridden with -D" + name + "=...")
        elif d == "ifdef":
            notes.append("when " + mac + " is defined")
        elif d == "ifndef":
            notes.append("when " + mac + " is not defined")
        elif d == "if":
            notes.append("when " + mac)
        elif d == "else":
            notes.append("otherwise (#else of " + mac + ")")
    return "; ".join(notes)


# --------------------------------------------------------------------------------------------
# struct and enum extraction
# --------------------------------------------------------------------------------------------

def find_block_end(blank, open_pos):
    d = 0
    for k in range(open_pos, len(blank)):
        if blank[k] == "{":
            d += 1
        elif blank[k] == "}":
            d -= 1
            if d == 0:
                return k
    return -1


def doc_before(cf, offset):
    """Doc comment just before a declaration (skipping blank and preprocessor lines)."""
    line = cf.line_of(offset) - 1
    while line >= 0:
        ends = cf.comment_end_line.get(line, [])
        if ends:
            cs, ce, raw = cf.comments[ends[-1]]
            if comment_kind(raw) in ("doc", "plain"):
                return comment_text(raw)
            return ""
        s = cf.code_lines[line].strip()
        if s and not s.startswith("#"):
            return ""
        line -= 1
    return ""


def body_items(cf, start, end):
    """Split a struct or enum body into declarations and comments, in order."""
    items = []
    comments = [(s, e, raw) for (s, e, raw) in cf.comments if s >= start and e <= end]
    ci = 0
    pos = start
    cur = ""
    cur_start = None
    depth = 0   # nesting of (), [] and {} inside the body (nested unions, macro calls)
    while pos < end:
        if ci < len(comments) and comments[ci][0] == pos:
            if depth == 0:
                if cur.strip():
                    # the last enumerator has no comma: end it before its trailing comment
                    items.append(("decl", cur, cur_start if cur_start is not None else pos))
                    cur, cur_start = "", None
                items.append(("comment", comments[ci][2], pos))
            pos = comments[ci][1]
            ci += 1
            continue
        ch = cf.code[pos]
        bch = cf.blank[pos]
        if cur_start is None and not ch.isspace():
            cur_start = pos
        cur += ch
        if bch in "([{":
            depth += 1
        elif bch in ")]}":
            depth -= 1
        elif (ch == ";" or ch == ",") and depth == 0:
            items.append(("decl", cur, cur_start if cur_start is not None else pos))
            cur, cur_start = "", None
        pos += 1
    if cur.strip():
        items.append(("decl", cur, cur_start if cur_start is not None else pos))
    return items


def parse_structs(cf):
    out = []
    for m in re.finditer(r"\b(typedef\s+)?(struct|union)\s*(\w+)?\s*\{", cf.blank):
        if cf.depth_before[cf.line_of(m.start())] != 0:
            continue    # nested inside another structure or a function
        open_pos = m.end() - 1
        close = find_block_end(cf.blank, open_pos)
        if close < 0:
            continue
        if m.group(1):
            tail = re.match(r"\}\s*(\w+)\s*;", cf.blank[close:])
            if not tail:
                continue
            name = tail.group(1)
        elif m.group(3):
            name = m.group(2) + " " + m.group(3)
        else:
            continue
        doc = doc_before(cf, m.start())
        fields = []
        items = body_items(cf, open_pos + 1, close)
        # rebuild declarations ending in ';' (commas inside declarators are joined back)
        decls = []
        buf, bstart = "", None
        pending_doc = ""
        section = ""
        for kind, text, at in items:
            if kind == "comment":
                ck = comment_kind(text)
                if ck == "after":
                    if decls and not buf.strip():
                        decls[-1][2] = comment_text(text)
                    elif buf.strip():
                        pass
                elif ck == "doc":
                    pending_doc = comment_text(text)
                else:
                    if not buf.strip():
                        section = comment_text(text)
                continue
            buf += text
            if bstart is None:
                bstart = at
            if text.rstrip().endswith(";"):
                decls.append([buf.strip().rstrip(";").strip(), pending_doc, "", section])
                pending_doc = ""
                buf, bstart = "", None
        for decl, pre_doc, post_doc, sect in decls:
            comment = post_doc or pre_doc
            for fname, ftype in parse_declaration(decl):
                fields.append((fname, ftype, comment, sect))
        out.append((name, doc, fields))
    return out


def parse_declaration(decl):
    """'float phi, theta, psi' -> [('phi','float'), ...]; function pointers handled."""
    d = " ".join(decl.split())
    # nested 'struct { ... } name' or 'union { ... } name': show the type as 'union {...}'
    d = re.sub(r"\b(struct|union)\s*(\w*)\s*\{.*\}", lambda m: (m.group(1) + " " + m.group(2)).strip() + " {...}", d)
    fp = re.match(r"^(.*?)\(\s*\*\s*(\w+)\s*\)\s*\((.*)\)$", d)
    if fp:
        return [(fp.group(2), fp.group(1).strip() + " (*)(" + fp.group(3).strip() + ")")]
    parts = split_top(d, ",")
    # bit fields: 'uint8_t a : 4, b : 4'
    bits = []
    for k, p in enumerate(parts):
        mb = re.match(r"^(.*?)\s*:\s*(\w+)\s*$", p)
        bits.append(mb.group(2) if mb else "")
        if mb:
            parts[k] = mb.group(1)
    if any(bits):
        res = parse_declaration(",".join(parts))
        return [(n, t + (" : " + b if b else "")) for (n, t), b in zip(res, bits)]
    first = re.match(r"^(.*?)(\**)\s*(\w+)\s*((?:\[[^\]]*\])*)$", parts[0].strip())
    if not first:
        return [(d, "")]
    base = first.group(1).strip()
    res = [(first.group(3), type_text(base, first.group(2), first.group(4)))]
    for p in parts[1:]:
        mm = re.match(r"^(\**)\s*(\w+)\s*((?:\[[^\]]*\])*)$", p.strip())
        if mm:
            res.append((mm.group(2), type_text(base, mm.group(1), mm.group(3))))
    return res


def type_text(base, stars, dims):
    t = base + (" " + stars if stars else "")
    return (t + dims.replace(" ", "")).strip()


def split_top(s, sep):
    parts, depth, cur = [], 0, ""
    for ch in s:
        if ch in "([{":
            depth += 1
        elif ch in ")]}":
            depth -= 1
        if ch == sep and depth == 0:
            parts.append(cur)
            cur = ""
        else:
            cur += ch
    parts.append(cur)
    return parts


def parse_enums(cf, ev):
    out = []
    for m in re.finditer(r"\b(typedef\s+)?enum\s*(\w+)?\s*\{", cf.blank):
        open_pos = m.end() - 1
        close = find_block_end(cf.blank, open_pos)
        if close < 0:
            continue
        tail = re.match(r"\}\s*(\w+)?\s*;", cf.blank[close:])
        name = tail.group(1) if (tail and tail.group(1)) else (m.group(2) or "")
        doc = doc_before(cf, m.start())
        items = body_items(cf, open_pos + 1, close)
        members = []
        pending = ""
        nextval = 0
        known = {}
        for kind, text, at in items:
            if kind == "comment":
                ck = comment_kind(text)
                if ck == "after" and members:
                    members[-1][3] = comment_text(text)
                elif ck in ("doc", "plain"):
                    pending = comment_text(text)
                continue
            t = text.strip().rstrip(",").strip()
            if not t:
                continue
            mm = re.match(r"^(\w+)\s*(?:=\s*(.+))?$", t)
            if not mm:
                continue
            mname, init = mm.group(1), mm.group(2)
            val = None
            if init is not None:
                try:
                    val = ev.value(cf.path, init, extra=known)
                except (EvalError, RecursionError):
                    val = None
            else:
                val = nextval
            if isinstance(val, (int, float)):
                known[mname] = val
                nextval = int(val) + 1
            members.append([mname, init or "", val, pending])
            pending = ""
        out.append((name, doc, members))
    return out


# --------------------------------------------------------------------------------------------
# Section: constants
# --------------------------------------------------------------------------------------------

def collect_defines(root):
    ev = Evaluator()
    files = expand_globs(root, CONST_GLOBS)
    # headers first so that .c files can use their constants
    all_defs = {}
    for path in files:
        cf = CFile(path, read_text(os.path.join(root, path)))
        defs = parse_defines(cf)
        all_defs[path] = defs
        for d in defs:
            ev.add(path, d.name, d.params, d.value)
    return ev, files, all_defs


def lane_a_meanings(all_defs):
    res = {}
    for path, defs in all_defs.items():
        if "/lanes/" in path:
            for d in defs:
                if d.name.startswith("A_") or d.name == "HV_ERR_MAX":
                    meaning, unit = split_unit(d.comment)
                    res.setdefault(d.name, (meaning, unit))
    return res


def derive_unit(d, meaning):
    v = d.value
    if "FCS_HALF_FRAMES(" in v:
        return "half-rate frames (80 Hz)"
    if "FCS_FRAMES(" in v:
        return "frames (160 Hz)"
    if "FCS_D2R" in v or re.search(r"\bD2R\b", v):
        return "rad/s" if re.search(r"\brate\b", meaning, re.I) else "rad"
    if re.match(r"^Q\(", v):
        return "Q16.16"
    for suffix, unit in NAME_UNITS:
        if d.name.endswith(suffix) and d.params is None:
            return unit
    return ""


def gen_constants(root):
    ev, files, all_defs = collect_defines(root)
    a_mean = lane_a_meanings(all_defs)
    lines = []
    total = sum(len(v) for v in all_defs.values())
    lines.append("Generated from %d files: every `#define` at file level (include guards and macros "
                 "defined inside functions are left out). *Value* is the text in the source; "
                 "*Evaluates to* is its value worked out from the other constants (blank when the "
                 "script cannot evaluate it). %d constants." % (len(files), total))
    lines.append("")
    by_name = {}
    for path in files:
        defs = all_defs[path]
        if not defs:
            continue
        base = os.path.basename(path)
        curated = CURATED_CONSTANTS.get(base, {})
        lines.append("#### `%s`" % path)
        lines.append("")
        rows = []
        for d in defs:
            meaning, unit = split_unit(d.comment)
            if not meaning and not unit and d.name in curated:
                unit, meaning = curated[d.name]
            elif d.name in curated and not unit:
                unit = curated[d.name][0]
            if not meaning and re.match(r"^B_\w+$", d.name) and "q16_t" in read_text(os.path.join(root, path)):
                rest = d.name[2:]
                cands = []
                if rest in LANE_B_ALIASES:
                    cands.append(LANE_B_ALIASES[rest])
                cands.append("A_" + rest)
                if rest.endswith("_DT"):
                    cands.append("A_" + rest[:-3])
                for c in cands:
                    if c in a_mean and a_mean[c][0]:
                        meaning = "Lane B copy of %s: %s" % (c, a_mean[c][0])
                        if rest.endswith("_DT") and not c.endswith("_DT"):
                            meaning += " (times the frame period, for the per-frame sum)"
                        break
            if not unit:
                unit = derive_unit(d, meaning)
            if not meaning and d.section:
                meaning = "(" + d.section + ")"
            if d.cond:
                meaning = (meaning + " " if meaning else "") + "[" + d.cond + "]"
            shown_name = d.name + ("(" + ", ".join(d.params) + ")" if d.params is not None else "")
            evaluated = ""
            if d.params is None:
                try:
                    v = ev.value(path, d.value)
                    evaluated = fmt_value(v)
                    if re.match(r"^Q\(", d.value) and isinstance(v, int):
                        evaluated += " (= %s)" % fmt_value(v / 65536.0)
                    if evaluated == strip_literal(d.value):
                        evaluated = ""
                    by_name.setdefault(d.name, []).append((path, evaluated or strip_literal(d.value)))
                except (EvalError, RecursionError, ValueError, OverflowError, TypeError):
                    evaluated = ""
                    by_name.setdefault(d.name, []).append((path, d.value))
            rows.append([md_code(shown_name), md_code(d.value), md_code(evaluated) if evaluated else "",
                         md_text(unit), md_text(meaning)])
        lines.extend(table(["Name", "Value", "Evaluates to", "Unit", "Meaning"], rows))
        lines.append("")
    # names defined in more than one file with different values
    dup = []
    for name in sorted(by_name):
        vals = by_name[name]
        paths = sorted(set(p for p, _ in vals))
        distinct = sorted(set(v for _, v in vals))
        if len(paths) > 1 and len(distinct) > 1:
            dup.append([md_code(name), "; ".join("%s in %s" % (md_code(v), md_code(p)) for p, v in sorted(vals))])
    lines.append("#### Same name, different values")
    lines.append("")
    if dup:
        lines.append("These names are local to each file but mean different things; read the file you are in.")
        lines.append("")
        lines.extend(table(["Name", "Values"], dup))
    else:
        lines.append("None.")
    return lines


def strip_literal(v):
    t = v.strip()
    m = re.match(r"^\(?\s*(-?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?)[uUlLfF]*\s*\)?$", t)
    if not m:
        return None
    try:
        return fmt_value(parse_number(m.group(1)))
    except ValueError:
        return None


# --------------------------------------------------------------------------------------------
# Section: structs and enums
# --------------------------------------------------------------------------------------------

def gen_structs(root):
    files = expand_globs(root, STRUCT_GLOBS)
    lines = []
    n_structs = 0
    n_fields = 0
    body = []
    for path in files:
        cf = CFile(path, read_text(os.path.join(root, path)))
        structs = parse_structs(cf)
        if not structs:
            continue
        body.append("#### `%s`" % path)
        body.append("")
        for name, doc, fields in structs:
            n_structs += 1
            body.append("**`%s`**%s" % (name, (": " + md_text(doc)) if doc else ""))
            body.append("")
            rows = []
            for fname, ftype, comment, sect in fields:
                n_fields += 1
                meaning, unit = split_unit(comment)
                cur = CURATED_FIELDS.get(name + "." + fname)
                if cur and not meaning:
                    unit, meaning = unit or cur[0], cur[1]
                if sect and not meaning:
                    meaning = "(" + sect + ")"
                rows.append([md_code(fname), md_code(ftype), md_text(unit), md_text(meaning)])
            body.extend(table(["Field", "Type", "Unit", "Meaning"], rows))
            body.append("")
    lines.append("Generated from %d headers: every `typedef struct`, %d structures with %d fields. "
                 "Unit and meaning come from the comment of each field." % (len(files), n_structs, n_fields))
    lines.append("")
    lines.extend(body)
    while lines and not lines[-1]:
        lines.pop()
    return lines


MASK_NAMES = {"ALL": "every minor frame (160 Hz)", "EVEN": "even minor frames (80 Hz)",
              "ODD": "odd minor frames (80 Hz)", "MAJOR": "first minor frame of each major frame (40 Hz)"}


def code_enum_meanings(root, all_enums):
    """Meanings of enum members taken from tables in the code: the crew-alerting table, the
    schedule (set_proc calls) and the port table (set_port calls) of the lane configuration."""
    out = {}
    cas_members = []
    for path, enums in all_enums:
        for name, doc, members in enums:
            if name == "fcs_cas_t":
                cas_members = [m[0] for m in members if not m[0].endswith("_COUNT")]
    for path in expand_globs(root, ["apps/*/src/*.c"]):
        text = read_text(os.path.join(root, path))
        mt = re.search(r"\bk_cas\s*\[[^\]]*\]\s*=\s*\{(.*?)\};", text, re.S)
        if mt and cas_members:
            entries = re.findall(r'\{\s*"((?:[^"\\]|\\.)*)"\s*,\s*CAS_(\w+)\s*\}', mt.group(1))
            for member, (txt, level) in zip(cas_members, entries):
                out[member] = "%s \"%s\" (from k_cas in %s)" % (level.capitalize(), txt, os.path.basename(path))
        for m in re.finditer(r"set_proc\(\s*\w+\s*,\s*(\w+)\s*,\s*\"([^\"]+)\"\s*,\s*(\w+)\s*,\s*(\w+)\s*,\s*(\w+)"
                             r"\s*,\s*(\d+)u?\s*,\s*(\d+)u?\s*,\s*(true|false)\s*\)", text):
            out[m.group(1)] = "Process \"%s\" of %s: %s(), tick %s, %s, budget %s us%s" % (
                m.group(2), m.group(3), m.group(4), m.group(6), MASK_NAMES.get(m.group(5), m.group(5)),
                m.group(7), ", critical" if m.group(8) == "true" else "")
        for m in re.finditer(r"set_port\(\s*\w+\s*,\s*(\w+)\s*,\s*\"([^\"]+)\"\s*,\s*AZOS_PORT_(\w+)\s*,\s*(\w+)\s*,"
                             r"\s*(\w+)\s*,\s*sizeof\((\w+)\)\s*,\s*(\d+)u?\s*,\s*(\d+)u?\s*\)", text, re.S):
            kind = m.group(3).lower()
            extra = ("refresh %g ms" % (int(m.group(8)) / 1000.0)) if kind == "sampling" else \
                ("depth %s" % m.group(7))
            out[m.group(1)] = "Port \"%s\": %s, %s to %s, message %s, %s" % (
                m.group(2), kind, m.group(4), m.group(5), m.group(6), extra)
    return out


def gen_enums(root):
    ev, _, _ = collect_defines(root)
    files = expand_globs(root, STRUCT_GLOBS)
    body = []
    n_enums = 0
    n_members = 0
    all_enums = []
    for path in files:
        cf = CFile(path, read_text(os.path.join(root, path)))
        all_enums.append((path, parse_enums(cf, ev)))
    from_code = code_enum_meanings(root, all_enums)
    for path, enums in all_enums:
        if not enums:
            continue
        body.append("#### `%s`" % path)
        body.append("")
        for name, doc, members in enums:
            n_enums += 1
            title = ("**`%s`**" % name) if name else "**(unnamed `enum`)**"
            body.append(title + ((": " + md_text(doc)) if doc else ""))
            body.append("")
            rows = []
            for mname, init, val, comment in members:
                n_members += 1
                shown = fmt_value(val) if isinstance(val, (int, float)) else ""
                if init and "<<" in init and isinstance(val, int):
                    shown += " (0x%X)" % val
                meaning = comment or from_code.get(mname) or CURATED_ENUMS.get(mname, "")
                if not meaning and mname.endswith("_COUNT"):
                    meaning = "Number of members (not a value)"
                rows.append([md_code(mname), md_code(shown) if shown else md_code(init), md_text(meaning)])
            body.extend(table(["Member", "Value", "Meaning"], rows))
            body.append("")
    lines = ["Generated from %d headers: %d enumerations with %d members. A member without a value "
             "in the source has the previous value plus one." % (len(files), n_enums, n_members), ""]
    lines.extend(body)
    while lines and not lines[-1]:
        lines.pop()
    return lines


# --------------------------------------------------------------------------------------------
# Section: ground-station signals
# --------------------------------------------------------------------------------------------

def function_body(cf, name):
    m = re.search(r"\b" + re.escape(name) + r"\s*\([^;{]*\)\s*\{", cf.blank)
    if not m:
        return None
    open_pos = m.end() - 1
    close = find_block_end(cf.blank, open_pos)
    if close < 0:
        return None
    return open_pos + 1, close


def string_tables(root):
    """static const char *const k_x[] = { "A", "B" }; in sim/*.c, plus #define aliases."""
    tabs = {}
    aliases = {}
    for path in expand_globs(root, ["sim/*.c"]):
        text = read_text(os.path.join(root, path))
        for m in re.finditer(r"const\s+char\s*\*\s*const\s+(\w+)\s*\[[^\]]*\]\s*=\s*\{(.*?)\};", text, re.S):
            tabs[m.group(1)] = re.findall(r'"((?:[^"\\]|\\.)*)"', m.group(2))
        for m in re.finditer(r"^#define\s+(\w+)\s+(\w+)\s*$", text, re.M):
            aliases[m.group(1)] = m.group(2)
    return tabs, aliases


def c_args(s):
    """Split the argument list of a call starting just after its '('."""
    depth, cur, args, k = 1, "", [], 0
    in_str = False
    while k < len(s):
        ch = s[k]
        if in_str:
            cur += ch
            if ch == "\\":
                cur += s[k + 1]
                k += 2
                continue
            if ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
            cur += ch
        elif ch == "(":
            depth += 1
            cur += ch
        elif ch == ")":
            depth -= 1
            if depth == 0:
                args.append(cur.strip())
                return args, k
            cur += ch
        elif ch == "," and depth == 1:
            args.append(cur.strip())
            cur = ""
        else:
            cur += ch
        k += 1
    return None, k


def c_string_concat(expr, params=None):
    """'"lane%c." suffix' with params {'suffix': '"engaged"'} -> 'lane%c.engaged'."""
    out = ""
    for tok in re.findall(r'"(?:[^"\\]|\\.)*"|\w+', expr):
        if tok.startswith('"'):
            out += tok[1:-1]
        elif params and tok in params:
            out += c_string_concat(params[tok])
        else:
            return None
    return out


def format_c(fmt, args, env):
    vals = []
    for a in args:
        e = a.replace("'A'", "65").replace("'a'", "97")
        try:
            vals.append(Parser(tokenize(e), lambda nme: env[nme] if nme in env else _raise(nme)).parse())
        except (EvalError, KeyError):
            return None
    res, vi, k = "", 0, 0
    while k < len(fmt):
        if fmt[k] == "%" and k + 1 < len(fmt):
            spec = fmt[k + 1]
            if spec == "%":
                res += "%"
            elif vi < len(vals):
                v = vals[vi]
                vi += 1
                res += chr(int(v)) if spec == "c" else str(int(v))
            k += 2
            continue
        res += fmt[k]
        k += 1
    return res


def _raise(name):
    raise EvalError("unknown " + name)


def brace_join(names):
    """['laneA.x', 'laneB.x'] -> 'lane{A,B}.x'."""
    names = list(dict.fromkeys(names))
    if len(names) == 1:
        return names[0]
    pre = os.path.commonprefix(names)
    rev = [n[::-1] for n in names]
    suf = os.path.commonprefix(rev)[::-1]
    if len(pre) + len(suf) > min(len(n) for n in names):
        suf = ""
    mids = [n[len(pre):len(n) - len(suf)] for n in names]
    return pre + "{" + ",".join(mids) + "}" + suf


def curated_expanded():
    """CURATED_SIGNALS with every 'x{1,2}y' key also present as 'x1y' and 'x2y'."""
    out = {}
    for key, text in CURATED_SIGNALS.items():
        m = re.search(r"\{([^}]*)\}", key)
        if m:
            for part in m.group(1).split(","):
                out.setdefault(key[:m.start()] + part + key[m.end():], text)
        out.setdefault(key, text)
    return out


def clean_value_expr(e):
    e = " ".join(e.split())
    m = re.match(r"^\w+\s*\?\s*(.+?)\s*:\s*(X|\(double\)\w+)$", e)
    if m:
        return m.group(1)
    return e


def gen_signals(root):
    path = os.path.join(root, SIGNAL_SOURCE)
    if not os.path.isfile(path):
        return ["`%s` not found: no signal table." % SIGNAL_SOURCE]
    cf = CFile(SIGNAL_SOURCE, read_text(path))
    span = function_body(cf, SIGNAL_FUNCTION)
    if span is None:
        return ["Function `%s()` not found in `%s`: no signal table." % (SIGNAL_FUNCTION, SIGNAL_SOURCE)]
    tabs, aliases = string_tables(root)
    ev, _, _ = collect_defines(root)
    consts = {}

    def const(name):
        if name not in consts:
            consts[name] = ev.value(SIGNAL_SOURCE, name)
        return consts[name]

    body = cf.code[span[0]:span[1]]
    blank_body = cf.blank[span[0]:span[1]]
    # statements: join lines until the parentheses balance
    stmts = []
    cur, cur_blank, depth_p = "", "", 0
    for ln, lb in zip(body.split("\n"), blank_body.split("\n")):
        cur += " " + ln.strip()
        cur_blank += " " + lb.strip()
        depth_p += lb.count("(") - lb.count(")")
        if depth_p <= 0:
            stmts.append((cur.strip(), cur_blank.strip()))
            cur, cur_blank, depth_p = "", "", 0
    loops = []          # stack of [brace_depth_at_open, var, count]
    brace = 0
    group_tmpl = ("", [])
    str_vars = {}       # var -> (fmt, args)
    local_macros = {}   # name -> (param, fmt_expr, args)
    rows = []
    order = []
    for stmt, sb in stmts:
        if not stmt:
            continue
        mloop = re.match(r"for\s*\(\s*(\w+)\s*=\s*0\s*;\s*\1\s*<\s*([^;]+);", stmt)
        if mloop:
            try:
                count = int(Parser(tokenize(mloop.group(2)), const).parse())
            except (EvalError, RecursionError):
                count = 1
            loops.append([brace + 1, mloop.group(1), count])
        mdef = re.match(r"#\s*define\s+(\w+)\((\w+)\)\s*\(\s*snprintf\s*\(\s*(\w+)\s*,\s*sizeof\s*\(\s*\3\s*\)\s*,\s*(.*)\)\s*,\s*\3\s*\)\s*$", stmt)
        if mdef:
            args, _ = c_args(mdef.group(4) + ")")
            if args:
                local_macros[mdef.group(1)] = (mdef.group(2), args[0], args[1:])
        msn = re.match(r'snprintf\s*\(\s*(\w+)\s*,\s*sizeof\s*\(\s*\1\s*\)\s*,(.*)\)\s*;', stmt)
        if msn:
            args, _ = c_args(msn.group(2).strip() + ")")
            if args:
                fmt = c_string_concat(args[0])
                if fmt is not None:
                    str_vars[msn.group(1)] = (fmt, args[1:])
        mg = re.match(r'grp\s*=\s*(.+?)\s*;', stmt)
        if mg:
            g = mg.group(1).strip()
            if g.startswith('"'):
                group_tmpl = (c_string_concat(g) or g, [])
            elif g in str_vars:
                group_tmpl = str_vars[g]
        for ms in re.finditer(r"\b(S|SE)\s*\(", stmt):
            args, _ = c_args(stmt[ms.end():])
            if not args or len(args) < 3:
                continue
            kind = ms.group(1)
            name_arg, second, value = args[0], args[1], ",".join(args[2:])
            name_fmt, name_args = None, []
            if name_arg.startswith('"'):
                name_fmt = c_string_concat(name_arg)
            elif name_arg in str_vars:
                name_fmt, name_args = str_vars[name_arg]
            else:
                mm = re.match(r"^(\w+)\s*\((.*)\)$", name_arg)
                if mm and mm.group(1) in local_macros:
                    param, fexpr, margs = local_macros[mm.group(1)]
                    name_fmt = c_string_concat(fexpr, {param: mm.group(2)})
                    name_args = margs
            if name_fmt is None:
                name_fmt = name_arg
            combos = [{}]
            for _, var, count in loops:
                combos = [dict(c, **{var: k}) for c in combos for k in range(max(count, 1))]
            names, groups = [], []
            for env in combos:
                nm = format_c(name_fmt, name_args, env) if name_args else name_fmt
                gp = format_c(group_tmpl[0], group_tmpl[1], env) if group_tmpl[1] else group_tmpl[0]
                names.append(nm if nm is not None else name_fmt)
                groups.append(gp if gp is not None else group_tmpl[0])
            shown = brace_join(names)
            group = brace_join(groups)
            if kind == "SE":
                tab = aliases.get(second, second)
                unit = "enum: " + ", ".join(tabs.get(tab, [])) if tab in tabs else "enum " + second
            else:
                unit = c_string_concat(second) or ""
            key = (shown, group)
            if key in order:
                continue
            order.append(key)
            meaning = CURATED_SIGNALS.get(shown) or curated_expanded().get(names[0], "")
            rows.append((group, shown, unit, meaning, clean_value_expr(value)))
        brace += sb.count("{") - sb.count("}")
        while loops and brace < loops[-1][0]:
            loops.pop()
    n_sig = 0
    for g, shown, unit, meaning, value in rows:
        m = re.search(r"\{([^}]*)\}", shown)
        n_sig += len(m.group(1).split(",")) if m else 1
    lines = ["Generated from `%s()` in `%s`: %d signals (%d rows; `{A,B,C}` stands for one signal per "
             "letter). The order is the order of the values in every `frame` message. *Computed from* is "
             "the expression in the source (`h` is the aircraft model, `f`, `e` and `hl` the P0, P1 and "
             "P2 telemetry of the lane shown, `L` a backplane lane); FCS values are NaN (JSON `null`) "
             "while that lane's telemetry is not available." % (SIGNAL_FUNCTION, SIGNAL_SOURCE, n_sig, len(rows)), ""]
    current = None
    block = []
    for g, shown, unit, meaning, value in rows:
        if g != current:
            if block:
                lines.extend(table(["Signal", "Unit / values", "Meaning", "Computed from"], block))
                lines.append("")
                block = []
            current = g
            lines.append("#### %s" % md_text(g))
            lines.append("")
        block.append([md_code(shown), md_text(unit), md_text(meaning or "(no description yet: add it to "
                                                              "CURATED_SIGNALS in tools/gen_glossary.py)"),
                      md_code(value)])
    if block:
        lines.extend(table(["Signal", "Unit / values", "Meaning", "Computed from"], block))
    return lines


# --------------------------------------------------------------------------------------------
# Section: status message
# --------------------------------------------------------------------------------------------

def flatten_json(v, prefix, out):
    if isinstance(v, dict):
        for k in v:
            flatten_json(v[k], (prefix + "." + k) if prefix else k, out)
    elif isinstance(v, list):
        if v and isinstance(v[0], dict):
            merged = {}
            for item in v:
                if isinstance(item, dict):
                    for k in item:
                        merged.setdefault(k, item[k])
            for k in merged:
                flatten_json(merged[k], prefix + "[]." + k, out)
        else:
            kind = ("array of " + json_type(v[0])) if v else "array"
            out.append((prefix, kind, v))
    else:
        out.append((prefix, json_type(v), v))


def json_type(v):
    if isinstance(v, bool):
        return "boolean"
    if isinstance(v, (int, float)):
        return "number"
    if v is None:
        return "null"
    if isinstance(v, str):
        return "string"
    return type(v).__name__


def gen_status(root):
    path = os.path.join(root, STATUS_SOURCE)
    if not os.path.isfile(path):
        return ["`%s` not found: no status table." % STATUS_SOURCE]
    text = read_text(path)
    m = re.search(r"^###\s*`status`.*?$(.*?)^```json\s*$(.*?)^```\s*$(.*?)(?=^###|^## )", text, re.S | re.M)
    if not m:
        return ["No `status` example found in `%s`." % STATUS_SOURCE]
    try:
        data = json.loads(m.group(2))
    except ValueError as exc:
        return ["The `status` example in `%s` is not valid JSON (%s)." % (STATUS_SOURCE, exc)]
    bullets = {}
    para = m.group(3)
    for bm in re.finditer(r"^- (`[^:]+?`(?:,\s*`[^`]+`)*):\s*(.*?)(?=^- |\Z)", para, re.S | re.M):
        keys = re.findall(r"`([^`]+)`", bm.group(1))
        desc = " ".join(bm.group(2).split())
        # "... `t`: seconds since ... `pending`: ..." describes sub-fields inside one bullet
        parts = re.split(r"(?:(?<=\. )|^)`([\w.\[\]]+)`:\s+", desc)
        own = parts[0].strip()
        for k in keys:
            bullets[k] = own
        for j in range(1, len(parts) - 1, 2):
            sub = parts[j]
            full = sub if ("." in sub or "[" in sub) else keys[0] + "." + sub
            bullets[full] = parts[j + 1].strip()
    fields = []
    flatten_json(data, "", fields)
    rows = []
    for p, kind, example in fields:
        meaning = bullets.get(p, "")
        if meaning.startswith("`") and p in CURATED_STATUS:
            meaning = CURATED_STATUS[p] + ": " + meaning
        elif meaning.startswith("`"):
            meaning = "One of " + meaning
        if not meaning:
            meaning = CURATED_STATUS.get(p, "")
        if not meaning:
            parent = p.rsplit(".", 1)[0] if "." in p else ""
            last = p.rsplit(".", 1)[-1]
            ptext = bullets.get(parent, "")
            for sent in re.split(r"(?<=\.)\s+", ptext):
                if "`" + last + "`" in sent:
                    meaning = sent
                    break
        meaning = meaning[:1].upper() + meaning[1:]
        ex = json.dumps(example, ensure_ascii=False)
        if len(ex) > 40:
            ex = ex[:37] + "..."
        rows.append([md_code(p), kind, md_code(ex), md_text(meaning)])
    lines = ["Generated from the `status` example and its notes in `%s`: %d fields. "
             "`[]` marks a field of every element of an array." % (STATUS_SOURCE, len(rows)), ""]
    lines.extend(table(["Field", "Type", "Example", "Meaning"], rows))
    return lines


# --------------------------------------------------------------------------------------------
# Glossary file update
# --------------------------------------------------------------------------------------------

GENERATORS = {
    "signals": gen_signals,
    "status": gen_status,
    "structs": gen_structs,
    "constants": gen_constants,
    "enums": gen_enums,
}

BEGIN = "<!-- BEGIN GENERATED: %s (tools/gen_glossary.py; edits here are overwritten) -->"
END = "<!-- END GENERATED: %s -->"
BLOCK_RE = re.compile(r"<!-- BEGIN GENERATED: (\w+)[^>]*-->\n.*?<!-- END GENERATED: \1 -->", re.S)


def render(section_id, root):
    lines = GENERATORS[section_id](root)
    return BEGIN % section_id + "\n\n" + "\n".join(lines).rstrip() + "\n\n" + END % section_id


def update(text, root):
    done = set()

    def repl(m):
        sid = m.group(1)
        if sid not in GENERATORS:
            sys.stderr.write("gen_glossary: unknown section '%s' left as it is\n" % sid)
            return m.group(0)
        done.add(sid)
        return render(sid, root)

    new = BLOCK_RE.sub(repl, text)
    for sid in SECTION_ORDER:
        if sid not in done:
            new = new.rstrip("\n") + "\n\n### " + SECTION_TITLES[sid] + "\n\n" + render(sid, root) + "\n"
    if not new.endswith("\n"):
        new += "\n"
    return new


def main(argv=None):
    ap = argparse.ArgumentParser(description="Regenerate the data dictionary of the glossary.")
    ap.add_argument("--root", default=os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")),
                    help="repository root (default: the parent of tools/)")
    ap.add_argument("--out", default=None, help="glossary file (default: %s)" % GLOSSARY)
    ap.add_argument("--check", action="store_true", help="do not write; exit 1 when the file is out of date")
    args = ap.parse_args(argv)
    root = args.root
    out = os.path.normpath(args.out or os.path.join(root, GLOSSARY))
    if os.path.isfile(out):
        old = read_text(out)
    else:
        old = "# Glossary and data dictionary\n"
    new = update(old, root)
    if args.check:
        if new != old:
            sys.stderr.write("gen_glossary: %s is out of date; run python3 tools/gen_glossary.py\n" % out)
            return 1
        print("gen_glossary: %s is up to date" % out)
        return 0
    if new != old:
        with open(out, "w", encoding="utf-8", newline="\n") as f:
            f.write(new)
        print("gen_glossary: wrote %s" % out)
    else:
        print("gen_glossary: %s already up to date" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
