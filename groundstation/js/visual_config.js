// Every constant of the 3D view, its aircraft model, cockpit, cameras, sky, weather visuals,
// particles, sound and quality presets, in one place. Units are given for each value.
//
// Coordinates: body axes from the aircraft's centre of gravity, X forward, Y up, Z right (m).
// Section keyframes and outlines are in these axes; "aft" outlines (tail) use aft distance = -X.
// Colours are sRGB hex. Angles in degrees unless the name ends in _RAD.

// ------------------------------------------------------------------ aircraft (from sim/heli.c)

export const AIRCRAFT = {
  ROTOR_RADIUS: 5.1, // m, R_MR
  BLADES: 4, // HELI_N_BLADES
  OMEGA0: 41.5, // rad/s at 100 % NR, OMEGA0
  HUB_Y: 1.5, // m above the CG, -HUB_Z
  HINGE: 0.45, // m, virtual flap hinge offset of the bearingless hub (about 9 % R)
  CHORD: 0.3, // m, SIGMA * pi * R / BLADES
  TR_X: -6.0, // m, fenestron centre, -L_TR
  TR_Y: 1.0, // m, -Z_TR
  TR_RADIUS: 0.5, // m, duct radius (1.0 m fan)
  TR_BLADES: 10, // fenestron blades
  TR_RATIO: 9.07, // fenestron speed / main rotor speed: = IG_TR_GEAR_RATIO (params/sim_ig.ini, check_rules.py)
  SKID_Y: -1.6, // m, skid contact points below the CG, -SKID_Z
  SKID_FRONT_X: 1.4, // m, contact points ahead of the CG
  SKID_REAR_X: -1.6, // m, behind the CG
  SKID_HALF_TRACK: 1.1, // m, either side
  // pilot's design eye in the right seat (X, Y, Z), m: 0.76 m above the seat pan, 0.8 m from the
  // displays, 16 deg down over the glareshield; sim/ig_params.h IG_EYE_* copies it (tools/check_rules.py)
  EYE: [1.42, 0.18, 0.38],
  COLL_MAX_DEG: 18, // deg, collective blade pitch range (fallback when sim.coll_deg is missing)
  TR_PITCH0_DEG: 7, // deg, tail rotor pitch at centred pedals (fallback)
};

// ------------------------------------------------------------------ airframe

export const AIRFRAME = {
  // cabin section keyframes [X, yTop, yWidest, yBottom, halfWidth, superellipse exponent top, bottom] (m)
  CABIN: [
    [3.19, -0.43, -0.5, -0.57, 0.012, 2, 2],
    [3.12, -0.24, -0.52, -0.73, 0.2, 2, 2],
    [2.98, -0.02, -0.52, -0.86, 0.4, 2.1, 2.1],
    [2.72, 0.24, -0.47, -0.95, 0.59, 2.2, 2.3],
    [2.36, 0.46, -0.41, -1.0, 0.71, 2.35, 2.6],
    [1.95, 0.62, -0.35, -1.03, 0.775, 2.5, 2.9],
    [1.45, 0.71, -0.3, -1.04, 0.8, 2.6, 3.1],
    [0.7, 0.745, -0.28, -1.045, 0.805, 2.7, 3.2],
    [-0.3, 0.745, -0.28, -1.045, 0.805, 2.7, 3.2],
    [-1.2, 0.73, -0.28, -1.025, 0.79, 2.7, 3.1],
    [-1.8, 0.7, -0.24, -0.93, 0.75, 2.6, 2.8],
    [-2.3, 0.66, -0.12, -0.63, 0.64, 2.5, 2.4],
    [-2.75, 0.6, 0.06, -0.26, 0.47, 2.3, 2.2],
    [-3.1, 0.565, 0.24, 0.03, 0.33, 2.2, 2.1],
    [-3.3, 0.56, 0.36, 0.16, 0.25, 2.1, 2.0],
  ],
  CABIN_RINGS: 120, // stations along the cabin
  CABIN_SEGMENTS: 72, // vertices around a section
  STATION_BIAS: 1.25, // >1: stations denser toward the nose
  LINING_INSET: 0.03, // m, cabin lining inside the skin
  GLASS_OFFSET: 0.004, // m, glass outside the skin
  GLASS_THICKNESS: 0.008, // m, inner face of the glass this far inside the outer one
  EDGE_STEPS: 8, // samples per rounded corner of a window or door edge strip (skin to lining)
  EDGE_TRIM: [0.005, 0.014], // m, trim moulding on the lining along an edge: overlap into the opening, width
  EDGE_TRIM_LIFT: 0.002, // m, trim this far inside the lining
  // engine and transmission cowling keyframes, same columns as CABIN
  COWL: [
    [0.97, 0.745, 0.73, 0.7, 0.06, 2, 4],
    [0.86, 0.9, 0.78, 0.66, 0.36, 2.6, 4],
    [0.6, 0.99, 0.8, 0.64, 0.5, 2.8, 4],
    [0.0, 1.04, 0.82, 0.63, 0.56, 3.0, 4],
    [-0.85, 1.06, 0.83, 0.63, 0.57, 3.0, 4],
    [-1.6, 1.05, 0.82, 0.62, 0.55, 3.0, 4],
    [-2.2, 0.98, 0.78, 0.6, 0.46, 2.8, 4],
    [-2.7, 0.86, 0.71, 0.56, 0.34, 2.6, 4],
    [-3.15, 0.74, 0.64, 0.52, 0.22, 2.3, 3],
  ],
  COWL_RINGS: 60,
  COWL_SEGMENTS: 48,
  COWL_SEAMS_X: [0.62, -0.25, -1.3, -2.15], // m, panel seams
  COWL_SEAM_RADIUS: 0.006, // m
  // tail boom: [X, centre height, radius] (m); the section is 8 % taller than wide
  BOOM: [[-5.8, 0.8, 0.15], [-4.0, 0.56, 0.2], [-2.6, 0.38, 0.3]],
  BOOM_HEIGHT_RATIO: 1.08,
  BOOM_RINGS: 40,
  BOOM_SEGMENTS: 32,
  ANTENNAS: [[-1.0, -1.12, 0.3], [-3.5, 0.82, -0.4]], // [X, Y, rake rad] blade antennas
  ANTENNA_SIZE: [0.02, 0.22, 0.12], // m (thickness, height, chord)
  PITOTS: { X: 2.95, Y: 0.08, Z: 0.3, LENGTH: 0.32, R: [0.008, 0.012] }, // m
};

// livery and window layout, painted into the cabin texture (side view, right side, mirrored)
export const LIVERY = {
  TEX_W: 2048, // px, along the cabin
  TEX_H: 1024, // px, around the section
  BAND_TEX: 512, // px, boom texture
  WHITE: '#eceeec',
  GRAPHITE: '#1f2a35',
  ACCENT: '#e07a1f',
  PINSTRIPE: '#ffffff',
  RADOME: '#2a3036',
  FRAME: '#15191d', // window seals
  PANEL_LINE: 'rgba(20,24,28,0.75)',
  HANDLE: '#9aa1a6',
  NOISE_SPECKS: 2600, // faint paint variation specks
  NOISE_SEED: 135, // seed of their placement
  LOWER_EDGE: [-0.62, 0.42, 0.12], // graphite edge height y = a + b t^2 + c sin(pi t), t = 0 nose .. 1 tail (m)
  ACCENT_OFFSET: [0.07, 0.03], // accent line above the edge: a + b t (m)
  PINSTRIPE_OFFSET: 0.035, // m above the accent line
  ACCENT_WIDTH: 7, // px
  PINSTRIPE_WIDTH: 2, // px
  FRAME_WIDTH: 9, // px
  PANEL_LINE_WIDTH: 3, // px
  BELLY_BAND: 0.02, // fraction of the texture height either side of the belly seam
  RADOME_X: 3.1, // m, radome cap ahead of this station
  OUTLINE_STEP: 0.05, // m, sampling of the livery edge
  TOP: 9, // Y value meaning "top centre line" in outlines
  CENTRE_POST_RAD: 0.035, // windscreen centre post half-width at the top, rad of section angle
  // windows [X, Y] (m)
  WINDSCREEN: [[3.07, -0.36], [2.8, -0.2], [2.4, -0.12], [1.9, -0.08], [1.63, -0.06], [1.6, 0.42], [1.5, 0.63], [1.38, 9], [3.08, 9]],
  CHIN: [[2.99, -0.5], [2.72, -0.35], [2.25, -0.27], [1.76, -0.23], [1.67, -0.31], [1.7, -0.8], [2.2, -0.93], [2.74, -0.86], [2.97, -0.7]],
  FRONT_DOOR_WINDOW: [[1.47, -0.42], [1.47, 0.5], [1.3, 0.63], [0.52, 0.64], [0.46, -0.44]],
  REAR_DOOR_WINDOW: [[0.22, -0.4], [0.22, 0.6], [-0.86, 0.6], [-0.86, -0.4]],
  ROOF_WINDOW: [[1.33, 0.735], [1.3, 9], [0.66, 9], [0.62, 0.74]],
  // panel lines [X, Y] polylines (m); the door outlines are drawn from DOORS
  PANEL_LINES: [
    [[0.33, 0.715], [-1.62, 0.715]], // upper rail
    [[-1.0, -0.9], [-1.62, -0.9]], // lower rail
    [[3.1, -0.62], [3.1, -0.3]], // nose bay
    [[-1.75, -0.86], [-1.75, 0.62]], // rear clamshell doors
    [[-2.15, -0.7], [-2.25, 0.55]],
  ],
  HANDLES: [[0.55, -0.55], [0.12, -0.52]], // [X, Y] m
  HANDLE_PX: [36, 10], // px
  LOGO: { TEXT: 'AZOS', X: -1.35, Y: 0.15, FONT: 'bold 54px "Segoe UI", Arial, sans-serif' },
  BOOM_LOWER: 0.2, // fraction of the boom section angle that is graphite (from the bottom)
  BOOM_ACCENT_PX: 7,
};

// Doors (both sides): separate panels cut out of the cabin skin, each in its own node with the pivot
// at the hinge (see docs/design/heli-model.md). OUTLINE: closed side-view outline [X, Y] (m).
export const DOORS = {
  GAP: 0.0015, // m, door panels sit this far outside the skin surface
  MARGIN: 0.03, // m, panel geometry margin around the outline (the texture alpha trims it)
  FRONT: { // crew doors, hinged at the forward edge
    OUTLINE: [[1.57, -0.96], [1.57, 0.47], [1.52, 0.66], [1.4, 0.72], [0.38, 0.73], [0.36, -0.96]],
    HINGE_X: 1.57, HINGE_Y: [-0.9, 0.47], // m, hinge line on the skin
  },
  SLIDE: { // rear sliding doors, run aft on rails
    OUTLINE: [[0.33, -0.96], [0.33, 0.69], [-0.99, 0.69], [-0.99, -0.96]],
    PIVOT: [0.33, 0.69], // m, forward upper corner (upper rail roller)
  },
};

export const TAIL = {
  // fin outline [aft distance, height] (m)
  FIN: [[5.38, 0.68], [5.43, 1.08], [5.56, 1.44], [5.76, 1.76], [5.98, 2.02], [6.18, 2.2], [6.42, 2.25],
    [6.56, 2.19], [6.63, 1.9], [6.71, 1.55], [6.75, 1.2], [6.73, 0.8], [6.63, 0.45], [6.72, 0.15], [6.84, -0.22],
    [6.94, -0.52], [6.72, -0.5], [6.46, -0.24], [6.2, 0.1], [5.95, 0.34], [5.62, 0.45], [5.42, 0.55]],
  FIN_THICKNESS: 0.12, // m
  FIN_BEVEL: 0.025, // m
  FIN_HOLE_R: 0.66, // m, fin cut-out around the shroud
  SHROUD_OUTER_R: 0.74, // m
  SHROUD_DEPTH: 0.3, // m (plus bevel either side)
  SHROUD_BEVEL: 0.05, // m
  LINER_DEPTH: 0.38, // m
  LINER_COLOR: 0x2a2e33,
  FIN_BAND: [[6.0, 1.95], [6.4, 2.23], [6.57, 2.18], [6.6, 2.02], [6.1, 1.86]], // graphite band [aft, height]
  FIN_BAND_THICKNESS: 0.176, // m
  STAB: { X: -5.3, Y: 0.74, CHORD: 0.56, SPAN: 2.66, CAMBER: -0.015, THICK: 0.6 }, // m; thickness scale of a 20 % section
  ENDPLATE: [[-0.32, 0.5], [0.22, 0.46], [0.34, 1.12], [-0.02, 1.16]], // [aft offset from STAB.X, height] m
  ENDPLATE_THICKNESS: 0.035, // m
  ENDPLATE_Z: 1.345, // m
  BUMPER: { X: -6.86, Y: -0.55, R: 0.025, LENGTH: 0.42, RAKE_RAD: 0.25 },
};

export const SKIDS = {
  TUBE_R: 0.045, // m
  // skid tube centre line [X, rise above the bottom] (m)
  PATH: [[2.3, 0.32], [2.12, 0.12], [1.86, 0.012], [1.5, 0], [-1.6, 0], [-1.98, 0.012], [-2.16, 0.06]],
  CROSS_X: [1.05, -1.2], // m, cross tubes
  CROSS_ATTACH: [-0.99, 0.5], // m, [Y, |Z|] attachment to the belly
  CROSS_R: 0.04, // m
  CROSS_BEND: [[0.26, -0.06], [0.5, -0.3]], // [lateral, vertical] m, bend points from the attachment
  FAIRING_R: 0.11, // m, belly fairing over a cross-tube attachment
  FAIRING_SCALE: [1.2, 0.45, 0.9], // ellipsoid scale of the fairing
  STEP: { X: 0.95, SIZE: [0.2, 0.02, 0.32], INBOARD: 0.12 }, // m
  SHOE_SIZE: [0.035, 0.02, 0.5], // m
  MAX_COMPRESSION: 0.14, // m
  COMPRESSION_RATE: 20, // 1/s, filter of the visual compression
};

export const ENGINES = {
  // intake: elliptic opening on the cowl side at section angle ANGLE_RAD above the widest line;
  // SIZE = semi-axes (m); grille bars BAR = [height, depth] (m) every BAR_GAP; LIP_TUBE = lip / semi-axis
  INTAKE: { X: -0.55, ANGLE_RAD: 0.28, SIZE: [0.26, 0.12], BARS: 5, BAR_GAP: 0.04, BAR: [0.008, 0.01], NORMAL_UP: 0.32, LIP_TUBE: 0.08 },
  // exhaust pipe, DIR = [out, up, aft]; R = [outlet, root] (m); *_AT = fraction of LENGTH along the pipe
  EXHAUST: {
    X: -2.2, Y: 0.9, Z: 0.27, DIR: [0.32, 0.5, 0.8], R: [0.105, 0.125], LENGTH: 0.42,
    PIPE_AT: 0.3, INNER_AT: 0.6, INNER_FRAC: 0.95, LIP_AT: 0.8, LIP_TUBE: 0.012,
  },
  OIL_COOLER: { X: -1.85, Y: 1.025, SIZE: [0.42, 0.01, 0.3] }, // m
};

export const ROTOR_HEAD = {
  MAST: { R: [0.07, 0.08], LENGTH: 0.58 }, // m
  MAST_FAIRING: { Y: 1.06, R: [0.2, 0.3], H: 0.08 }, // m
  SWASH_Y: 1.205, // m, stationary plate height at mid stroke
  SERVO_RADIUS: 0.27, // m, servo rod ends from the mast
  SERVO_STROKE: 0.064, // m per unit servo position (sim.act_*): full collective then moves the pitch horns as far as 18 deg of pitch does
  SERVO_ROD_LENGTH: 0.26, // m, piston rod from its upper eye down into the servo body
  SERVO_BODY: { R: 0.038, LENGTH: 0.24, BELOW: 0.3 }, // m
  SERVO_ROD_R: 0.016, // m
  SERVO_ROD_BOTTOM: 0.18, // m below mid stroke
  PLATE_S: { R: 0.24, TUBE: 0.034 }, // stationary ring, m
  PLATE_R: { R: 0.22, TUBE: 0.028, ABOVE: 0.045 }, // rotating ring, m
  LINK_RADIUS: 0.25, // m, pitch links on the rotating plate
  LINK_LENGTH: 0.2, // m
  // typical hover coning (deg): the horn tip, inboard of the flap hinge, is placed for it so the
  // pitch links keep about LINK_LENGTH in flight
  HORN_CONING_DEG: 4,
  LINK_LEAD_RAD: Math.PI / 2, // pitch horns lead their blade by 90 deg
  HORN_ROOT: [0.09, -0.02, 0.3], // [chordwise, up, radius] m on the cuff
  HUB: { R: [0.22, 0.24], H: 0.09, CAP_R: 0.2, CAP_FLAT: 0.62 }, // m
  CUFF: { R0: 0.22, R1: 1.25, HALF_WIDTH: 0.075, TAPER: 0.025, BULGE: 0.02, CHORD_SCALE: 1.25, THICK_SCALE: 0.6 },
  FLEXBEAM: [0.1, 0.03], // m, width and thickness
  LUG_S: [0.07, 0.04, 0.07], // m, servo lugs on the stationary plate
  LUG_R: [0.05, 0.035, 0.08], // m, pitch-link lugs on the rotating plate
  HORN_ARM_R: 0.014, // m, pitch horn arm
  LINK_R: 0.011, // m, pitch link rod
  BALL_R: 0.02, // m, rod-end balls
  DROOP_DEG: -1.6, // deg, static droop of the stopped rotor
  DROOP_NR: 0.45, // rotor speed / 100 % where the droop has gone
};

export const BLADE = {
  ROOT_R: 1.15, // m, start of the aerofoil
  ROOT_TAPER_R: 1.45, // m, root chord ramp ends
  ROOT_CHORD_FRAC: 0.55, // chord at the root, fraction of the chord
  TIP_START_R: 4.62, // m, parabolic swept tip starts
  TIP_CHORD_LOSS: 0.7, // chord reduction at the tip (fraction)
  TIP_SWEEP: 0.17, // m, leading edge set back at the tip
  TIP_DROOP: 0.012, // m, anhedral at the tip
  TWIST_DEG: -8, // deg, linear twist root to tip, zero at 0.7 R
  TWIST_REF: 0.7,
  THICKNESS: 0.6, // scale of a 20 % NACA thickness law -> 12 %
  CAMBER: 0.02, // fraction of the chord
  FOIL_POINTS: 14, // per surface
  INNER_STEP: 0.25, // m, station spacing inboard
  TIP_STEP: 0.06, // m, near the tip
  EROSION_FRAC: 0.08, // leading-edge strip, fraction of the chord
  BODY_RGB: [0.17, 0.18, 0.19], // linear vertex colour
  EROSION_RGB: [0.62, 0.63, 0.62],
};

export const BLUR = {
  // blades fade into the swept disc as the angle swept in one frame grows
  SWEEP_START_RAD: 0.12,
  SWEEP_RANGE_RAD: 0.25,
  EXPOSURE_MIN_S: 1 / 240,
  EXPOSURE_MAX_S: 1 / 20,
  DISC_INNER_R: 0.28, // m
  DISC_SEGMENTS: [96, 8],
  CUFF_CHORD: 0.16, // m, apparent chord of the cuffs in the disc
  CUFF_END_R: 1.2,
  TIP_FADE: 0.05, // m
  FAN_SWEEP_START_RAD: 0.25,
  FAN_SWEEP_RANGE_RAD: 0.6,
  FAN_DISC_OPACITY: 0.55,
};

export const FENESTRON = {
  LATERAL: 0.05, // m, fan plane right of the fin centre
  HUB: { R: [0.13, 0.15], LENGTH: 0.2, SPINNER_R: 0.13 }, // m
  BLADE: { R0: 0.15, LENGTH: 0.33, CHORD: 0.085, THICK: 0.014 }, // m
  SPACING_MOD: [0, 0.55, 0.15, -0.35, 0.4, -0.2, 0.3, -0.45, 0.1, -0.25], // uneven spacing, x SPACING_GAIN rad
  SPACING_GAIN: 0.12, // rad
  STATORS: 10,
  STATOR: { X: -0.12, R: 0.31, SIZE: [0.012, 0.36, 0.07], LEAN_RAD: 0.25, PHASE_RAD: 0.15 }, // m
  DISC_INNER_R: 0.15, // m
  // pitch-change servo on the fan axis, left of the fan; its rod moves along the axis (+x = right)
  SERVO: { OFFSET: 0.24, BODY_R: 0.028, BODY_LENGTH: 0.14, ROD_R: 0.011, ROD_LENGTH: 0.14, STROKE: 0.02 }, // m; STROKE m per unit sim.act_tail
};

export const LIGHTS = {
  // [X, Y, Z] m, colour, glow size m, kind
  // [X, Y, Z] m, colour, glow size m, kind, node name
  LIST: [
    [[-5.08, 1.0, -1.37], 0xff2a1a, 0.5, 'nav', 'light_nav_left'],
    [[-5.08, 1.0, 1.37], 0x22ff55, 0.5, 'nav', 'light_nav_right'],
    [[-6.76, 1.25, 0], 0xffffff, 0.45, 'nav', 'light_nav_tail'],
    [[-6.32, 2.28, 0], 0xff2010, 0.9, 'beacon', 'light_beacon_top'],
    [[-0.3, -1.08, 0], 0xff2010, 0.9, 'beacon2', 'light_beacon_bottom'],
    [[-5.28, 1.13, -1.37], 0xffffff, 1.3, 'strobe', 'light_strobe_left'],
    [[-5.28, 1.13, 1.37], 0xffffff, 1.3, 'strobe', 'light_strobe_right'],
  ],
  BULB_R: 0.03, // m
  BEACON_HZ: 1.1, // rotations per second
  BEACON_SHARPNESS: 6, // exponent of the rotating pulse
  STROBE_PERIOD_S: 1.3,
  STROBE_FLASHES: [[0, 0.05], [0.14, 0.19]], // s within the period
  GLOW_DAY: 0.4, // glow scale by day (x size)
  GLOW_REF_DIST: 25, // m, glow keeps its size beyond this camera distance
  GLOW_SCALE_RANGE: [0.6, 6],
  GLOW_OPACITY_DAY: 0.35,
  BEACON_LIGHT: { POS: [-6.32, 2.4, 0], RANGE: 14, INTENSITY: 6 }, // m, m, cd at night
  // landing light: lens at POS aimed at TARGET (body m); INTENSITY cd, RANGE m (0 = unlimited);
  // on when the daylight factor is below NIGHT_BELOW
  LANDING: {
    POS: [2.62, -0.97, 0.18], LENS_R: 0.07, TARGET: [12, -10, 0.18], COLOR: 0xfff1d8, INTENSITY: 900, RANGE: 0,
    ANGLE_RAD: 0.42, PENUMBRA: 0.55, NIGHT_BELOW: 0.35,
  },
  LENS_OFF: 0.45, // grey level of the lens when off
};

export const CABIN = {
  FLOOR: { X: 0.25, Y: -0.9, SIZE: [1.45, 0.04, 4.2] },
  BENCHES_X: [-0.55, -1.25], // m
  BENCH: { Y: -0.55, SIZE: [1.3, 0.12, 0.5], BACK: [1.3, 0.62, 0.1], BACK_DX: -0.27, BACK_Y: -0.2, RAKE_RAD: 0.12 },
  PILOT_SUIT: 0x4a5040,
  PILOT_HELMET: 0xe8e8e2,
  PILOT_VISOR: 0x15181c,
  // pilot figure, relative to his eye point (model axes x right, y up, z aft; m); capsules are
  // [radius, length, position, pitch rad], limbs are mirrored left / right
  PILOT: {
    EYE_BACK: 0.05, HEAD_R: 0.135, HEAD_POS: [0, 0.11, 0.02],
    TORSO: [0.17, 0.4, [0, -0.29, 0.04], -0.12],
    LIMBS: [
      [0.075, 0.38, [0.1, -0.66, -0.2], Math.PI / 2 - 0.1], // thighs
      [0.06, 0.4, [0.1, -0.86, -0.53], 0.5], // shins
      [0.055, 0.42, [0.21, -0.34, -0.13], 0.7], // arms
    ],
  },
};

// Cockpit (cockpit.js): an H135-class layout without branding. Body axes (X forward, Y up, Z right,
// m) unless a part says otherwise; seats and controls repeat at Z = -+AIRCRAFT.EYE[2] (left =
// copilot, right = pilot). Panel parts are in the panel's own frame: x right, y up along the tilted
// face, z toward the crew, origin at the panel centre. Console and overhead layouts are fractions
// of their printed face (fx 0 left .. 1 right, fy 0 top .. 1 bottom), so the printed legends and the
// 3D knobs and switches use the same numbers.
export const COCKPIT = {
  CURVE_SEGMENTS: 5, // per rounded corner of an extruded part
  BEVEL_SEGMENTS: 2,
  STUD_SEGMENTS: 10, // around a knob, switch or circuit breaker
  TEX_ANISOTROPY: 4,
  DRAW_INSIDE_MS: 66, // ms, display redraw period with the camera inside
  DRAW_OUTSIDE_MS: 1000, // ms, with the camera outside
  LINING_CLEAR: 0.02, // m kept free between a part and the cabin lining
  FONT: '"Segoe UI", Arial, sans-serif', // printed legends
  COLORS: {
    panel: 0x2a2d31, glare: 0x111214, bezel: 0x17191c, key: 0x3c4046, knob: 0x1c1e21, console: 0x272a2e,
    overhead: 0x2a2d31, switchBase: 0x16181a, switchBat: 0xc4c9ce, cb: 0x121314, cbCollar: 0xd8dcdf,
    metal: 0x2b2e32, grip: 0x141517, boot: 0x101113, button: 0xa02020, hat: 0x5a5e63, guard: 0xb02a1e,
    seat: 0x2b2f34, seatShell: 0x3b3e43, rail: 0x6e757b, harness: 0x3a3d40, buckle: 0x80868c, pedal: 0x4b5056,
    mwOn: 0xff2a1a, mwOff: 0x3a0806, mcOn: 0xffb020, mcOff: 0x3a2804,
    // printed faces (CSS colours)
    face: '#26292d', faceLine: '#3a3e43', label: '#dfe3e7', labelDim: '#8d969e', lcd: '#070a07', lcdText: '#3ee45e',
    lcdAmber: '#ffb526', cduText: '#3ee45e', cduCyan: '#3ad7f5', cduWhite: '#e8ecef', keyWell: '#151719',
    lampFace: '#ffffff', lampText: '#151515',
  },
  // surface grain of the panel, consoles and seats: seeded value noise, one tile across each part;
  // SHADE = brightness range of the colour map, SLOPE = height-to-normal gain, NORMAL_SCALE in the material
  GRAIN: { PX: 256, CELLS: 8, OCTAVES: 4, SEED: 1351, SHADE: [0.84, 1.0], SLOPE: 3, NORMAL_SCALE: 0.45 },
  ROUGHNESS: { panel: 0.78, glare: 0.95, bezel: 0.5, key: 0.6, knob: 0.45, face: 0.72, seat: 0.95, shell: 0.55, harness: 0.85 },
  // instrument panel: TILT_DEG = top leaning forward; TOP / WING_BOTTOM / STACK_BOTTOM = edges (panel y,
  // m); the centre stack (STACK_HALF_W either side) runs down to the console; DEPTH behind the face
  PANEL: {
    X: 2.1, Y: -0.22, TILT_DEG: 18, TOP: 0.205, WING_BOTTOM: -0.15, STACK_HALF_W: 0.145, STACK_BOTTOM: -0.35,
    DEPTH: 0.07, BEVEL: 0.008, SIDE_STEPS: 8,
  },
  // glareshield above the panel: from OVERHANG aft of the panel top forward to FRONT_X; brow roll of
  // radius BROW_R along its aft edge, which curves forward by BROW_CURVE at the sides (m)
  GLARESHIELD: { OVERHANG: 0.075, FRONT_X: 2.4, THICK: 0.018, BEVEL: 0.006, BROW_R: 0.018, BROW_CURVE: 0.06, STEPS: 12 },
  // screens: centre in the panel frame, active area w x h (m), bezel type (BEZELS); the canvas size is
  // DISPLAYS.PX; the standby shows the PFD page
  SCREENS: {
    ND: { x: -0.36, y: 0, w: 0.2, h: 0.15, bezel: 'MFD' },
    ENG: { x: 0, y: 0, w: 0.2, h: 0.15, bezel: 'MFD' },
    PFD: { x: 0.36, y: 0, w: 0.2, h: 0.15, bezel: 'MFD' },
    CAS: { x: 0, y: -0.205, w: 0.13, h: 0.0975, bezel: 'SMALL' },
    STBY: { x: 0.18, y: -0.022, w: 0.066, h: 0.0495, bezel: 'STBY' },
  },
  // bezels: margins (m) around the screen, soft KEYS below it and KNOBS at the bottom corners; KEY size
  // [w, h, d] spread over KEY_SPAN of the screen width, KEY_DROP below the screen; knob radius, height, inset
  BEZELS: {
    MFD: { SIDE: 0.022, TOP: 0.018, BOTTOM: 0.036, KEYS: 5, KNOBS: 2 },
    SMALL: { SIDE: 0.015, TOP: 0.014, BOTTOM: 0.03, KEYS: 4, KNOBS: 1 },
    STBY: { SIDE: 0.01, TOP: 0.01, BOTTOM: 0.024, KEYS: 0, KNOBS: 1 },
    DEPTH: 0.016, R: 0.008, BEVEL: 0.003, SCREEN_GAP: 0.0012,
    KEY: [0.022, 0.01, 0.006], KEY_SPAN: 0.66, KEY_DROP: 0.018, KNOB_R: 0.0085, KNOB_H: 0.012, KNOB_IN: 0.012,
  },
  // master warning / caution lamps above the pilot's PFD (panel frame): housing [w, h, d], lens [w, h] (m)
  LAMPS: { X: 0.36, Y: 0.152, HOUSING: [0.13, 0.034, 0.016], LENS: [0.056, 0.024], GAP: 0.004, PX: [256, 112] },
  LAMP_BLINK_MS: [700, 420], // ms, master warning flash period and on time
  // small knobs on the panel wings below the side displays (panel frame x, y)
  WING_KNOBS: { Y: -0.128, X: [-0.46, -0.36, -0.26, 0.26, 0.46], R: 0.007, H: 0.01 },
  // engine control strip on the centre stack: printed face [w, h] at y; two rotary switches (OFF /
  // IDLE / FLT) and two guarded toggles at panel x (m). Each rotary's pointer [w, l, h] sits
  // POINTER_OFFSET up the face from its centre (its tip past the knob's rim) and turns about the face
  // normal to SW_DEG of the switch position (SW_NAMES as status.engines[i].switch; + = to the left,
  // toward the printed OFF) at SW_RATE_DPS
  ENG_STRIP: {
    Y: -0.318, SIZE: [0.27, 0.06], PX: [512, 114], ROTARY_X: [-0.075, 0.075], ROTARY_R: 0.013, ROTARY_H: 0.014,
    POINTER: [0.004, 0.022, 0.006], POINTER_OFFSET: 0.005, TOGGLE_X: [-0.014, 0.014], GUARD: [0.014, 0.022, 0.012],
    SW_NAMES: ['OFF', 'IDLE', 'FLY'], SW_DEG: [60, 0, -60], SW_IDLE: 1, SW_RATE_DPS: 600,
  },
  // centre console: side profile (X, Y) from the stack down to the floor, HALF_W either side; the
  // printed face (FACE_W wide) runs from FACE[0] (front, top) to FACE[1] (aft, low)
  CONSOLE: {
    FACE: [[1.985, -0.555], [1.72, -0.7]], FRONT_X: 2.06, HALF_W: 0.09, BEVEL: 0.006, FACE_W: 0.164, PX: [384, 704],
    // radio control panel: two frequency windows [w, h] and two dual knobs
    RADIO: { FY: [0, 0.25], WINDOWS_FX: [0.08, 0.52], WINDOW: [0.4, 0.36], KNOBS_FX: [0.14, 0.86], KNOB_FY: 0.75 },
    SPAN_FX: [0.12, 0.88], // key grids and knob rows spread between these face fractions
    // FMS control and display unit: screen [w, h] SCREEN_FY below the section top, line select keys
    // LSK_FX either side of it, key grid
    CDU: {
      FY: [0.25, 0.77], SCREEN: [0.62, 0.36], SCREEN_FY: 0.05, LSK_FX: 0.07, LSK_ROWS: 4, KEY_COLS: 6, KEY_ROWS: 4, GRID_FY: [0.52, 0.96],
      KEY: [0.017, 0.012, 0.005], LSK: [0.013, 0.01, 0.005],
      LINES: [' ACTIVE FPL     1/2', 'KSEA          H1', ' DTK 160   DIS 2.4', 'WPT1         ----', '<DIRECT     PERF>'],
    },
    // audio panel: receiver volume knobs and transmitter selector keys
    AUDIO: { FY: [0.77, 1], KNOBS: 5, KNOB_FY: 0.4, KEYS: 4, KEY_FY: 0.78 },
    KNOB: { R: 0.009, H: 0.012, R_OUTER: 0.013, H_OUTER: 0.006 },
  },
  // overhead console under the roof: bottom face from BOTTOM[0] (front) to BOTTOM[1] (aft), top
  // following the roof lining, front face raked forward by FRONT_RAKE; HALF_W either side; the printed
  // face is PX (portrait, aft end at the top, so it reads right to a pilot looking up)
  OVERHEAD: {
    BOTTOM: [[1.42, 0.6], [0.7, 0.625]], HALF_W: 0.14, BEVEL: 0.006, FRONT_RAKE: 0.04, ROOF_STEPS: 10, PX: [336, 896],
    // switch rows near the front (fy), five toggles each at SWITCH_FX, their title and legends
    SWITCH_ROWS: [
      { FY: 0.66, TITLE: 'ELECTRICAL', LABELS: ['BAT', 'GEN 1', 'GEN 2', 'EPU', 'BUS TIE'] },
      { FY: 0.78, TITLE: 'FUEL / ANTI-ICE', LABELS: ['FUEL 1', 'FUEL 2', 'XFEED', 'PITOT', 'HTR'] },
      { FY: 0.9, TITLE: 'EXTERNAL LIGHTS', LABELS: ['NAV', 'ACOL', 'STROBE', 'LDG', 'CABIN'] },
    ],
    SWITCH_FX: [0.14, 0.32, 0.5, 0.68, 0.86],
    SWITCH: { BASE_R: 0.0065, BASE_H: 0.004, BAT_R: 0.0028, BAT_LENGTH: 0.018, BAT_TILT_RAD: 0.35 },
    // circuit-breaker rows (fy) in the aft part, CB_PER_ROW between CB_FX, with group legends
    CB_ROWS: [0.08, 0.16, 0.24, 0.32, 0.4, 0.48], CB_PER_ROW: 8, CB_FX: [0.1, 0.9],
    CB: { R: 0.0045, H: 0.007, COLLAR_R: 0.0062, COLLAR_H: 0.002 },
    CB_LABELS: ['ENG', 'FCS', 'AVIONICS', 'ELEC', 'LIGHTS', 'MISC'],
  },
  // seats: SRP = seat reference point (where back and pan meet), seat frame there (x right, y up, z
  // aft); PAN and BACK cushions (width, depth or height, thickness, corner radius), BOLSTER strips on
  // their sides, HEAD rest on two posts, SHELL behind, BASE down to the floor, RAILS on the floor
  SEAT: {
    SRP: { X: 1.3, Y: -0.58 },
    PAN: { W: 0.44, D: 0.44, T: 0.075, R: 0.05, TILT_RAD: 0.1 },
    BACK: { W: 0.44, H: 0.6, T: 0.075, R: 0.05, RECLINE_RAD: 0.22 },
    BOLSTER: { W: 0.05, T: 0.035, BACK_H: 0.46, PAN_D: 0.36 },
    HEAD: { W: 0.26, H: 0.16, T: 0.08, R: 0.04, GAP: 0.05, POST_R: 0.008, POST_X: 0.07 },
    SHELL: { MARGIN: 0.01, T: 0.022 },
    BASE: { W_FRAC: 0.8, D_FRAC: 0.8 },
    RAILS: { X: 0.15, SIZE: [0.03, 0.02, 0.62] },
  },
  // five-point harness: strap width, samples along each strap, lift above the cushions; buckle disc
  // (radius, thickness) on the pan at BUCKLE_Z (seat frame); shoulder straps at -+SHOULDER_X, lap belts
  // from -+LAP_X
  HARNESS: { W: 0.045, SAMPLES: 24, LIFT: 0.007, BUCKLE_R: 0.03, BUCKLE_T: 0.012, BUCKLE_Z: -0.3, SHOULDER_X: 0.075, LAP_X: 0.21 },
  // cyclic: pivot at the floor; stick deflects MAX_DEG either way at full input
  CYCLIC: {
    X: 1.8, Y: -0.88, LENGTH: 0.5, R: [0.014, 0.018], RAKE_RAD: 0.14, MAX_DEG: 11, BOOT_R: 0.06,
    GRIP: { R: 0.022, LENGTH: 0.1, POS: [0, 0.54, 0.035], RAKE_RAD: 0.22 },
    BUTTON: { R: 0.008, H: 0.01, POS: [0, 0.625, 0.045] }, // red push button on top
    HAT: { R: 0.006, H: 0.012, POS: [0.013, 0.615, 0.03] }, // trim hat
    TRIGGER: { SIZE: [0.012, 0.03, 0.01], POS: [0, 0.55, 0.0] },
  },
  // collective: pivot behind, lever forward at the pilot's left (INBOARD from the seat centre line);
  // HEAD switch box with SWITCHES [x, z from the head's forward end] on top, GRIP sleeve between AT[0]
  // and AT[1] from the pivot (m)
  COLLECTIVE: {
    X: 1.1, Y: -0.68, INBOARD: -0.255, LENGTH: 0.6, R: 0.016, BASE_DEG: 6, RANGE_DEG: 17,
    HEAD: [0.055, 0.07, 0.11], SWITCHES: [[-0.015, 0.03], [0.015, 0.03], [0, 0.06], [0, 0.085]], SWITCH: { R: 0.006, H: 0.012 },
    GRIP: { R: 0.021, AT: [0.4, 0.53] },
  },
  // pedals swing about a lateral hinge PIVOT_DROP below the pad; TRAVEL = pad travel at full pedal (m)
  PEDALS: { X: 2.24, Y: -0.78, SPREAD: 0.12, TRAVEL: 0.06, RAKE_RAD: -0.35, SIZE: [0.09, 0.14, 0.02], PIVOT_DROP: 0.17, ARM_R: 0.012 },
  COMPASS: { X: 1.78, DROP: 0.07, SIZE: [0.07, 0.06, 0.06], ROD_R: 0.006 }, // m, hangs DROP below the roof centre line
};

// Live displays (displays.js): canvas size per page (px), shared by the cockpit screens and
// display.html; MIN / MAX_PX = accepted w and h on the display page
export const DISPLAYS = {
  PX: { pfd: [640, 480], nd: [512, 384], eng: [512, 384], cas: [512, 384] },
  MIN_PX: 64,
  MAX_PX: 4096,
  REDRAW_MS: 500, // ms, redraw at least this often even without new data
  // navigation display layout (fractions of the canvas, px); MIN_TRACK_SPEED m/s
  ND: { CY_FRAC: 0.6, R_FRAC: 0.42, TICK_PX: [14, 7], LABEL_IN_PX: 30, FONT_PX: 18, MIN_TRACK_SPEED: 2 },
  // crew alerting display: font and line height (fractions of the height), margin (px), flash period
  // of new messages (ms), header lamp boxes [w, h] (px)
  CAS: {
    FONT_FRAC: 0.06, LINE_FRAC: 0.082, MARGIN_PX: 14, FLASH_MS: 800, LAMP_PX: [118, 26],
    // advice of the newest alert under the list: share of the height, font and line height
    // (fractions of the height), most lines of the why
    ADVICE_FRAC: 0.5, ADVICE_FONT_FRAC: 0.0415, ADVICE_LINE_FRAC: 0.051, ADVICE_WHY_LINES: 3,
  },
  // flight-mode annunciator on the PFD (cockpit displays): height (fraction of the display height,
  // within MIN..MAX px) of the strip between the speed and altitude tape labels
  FMA: { H_FRAC: 0.056, MIN_PX: 16, MAX_PX: 30 },
};

export const MATERIALS = {
  PAINT_ROUGHNESS: 0.38,
  CLEARCOAT: 0.7,
  CLEARCOAT_ROUGHNESS: 0.08,
  LINING: 0x3b3f44,
  GLASS: { color: 0x0c1a24, roughness: 0.03, opacity: 0.32, envMapIntensity: 1.6 },
  METAL: 0x9ba3a8,
  DARK_METAL: 0x3a3f44,
  HOT_METAL: 0x6d635a,
  BLACK: 0x0b0c0d,
  SKID: 0x8d969c,
  HYDRAULIC: 0xc9cfd3,
  FAN: 0x2c3034,
  INTERIOR: 0x2c2f33,
  SEAT: 0x23272c,
  GRILLE: 0x101214,
  SEAL: 0x16191c, // window seals and door edges
  DISC: 0x24272a,
};

// ------------------------------------------------------------------ cameras

export const CAMERA = {
  NEAR: 0.3, // m
  NEAR_INSIDE: 0.05, // m, cockpit
  FAR: 6000, // m (a world with a larger world.viewDistance raises it)
  FOV: { CHASE: 55, COCKPIT: 64, ORBIT: 50, TOWER: 40 }, // deg, vertical
  TARGET_Y: 0.6, // m above the CG: where the outside cameras look
  // chase: BACK / UP behind and above (m, UP scales with the distance); the camera moves with the
  // aircraft and swings behind it with SWING_RATE smoothing (1/s); MIN_AGL above the ground (m);
  // ZOOM = distance range (m)
  CHASE: { BACK: 19, UP: 5.0, SWING_RATE: 3.0, MIN_AGL: 1.2, ZOOM: [8, 120] },
  // orbit: start azimuth / elevation (rad), distance (m); drag gains (rad/px)
  ORBIT: { AZ: 2.4, EL: 0.32, DIST: 26, EL_RANGE: [-0.2, 1.5], DIST_RANGE: [6, 600], MIN_AGL: 0.5, DRAG_AZ: 0.006, DRAG_EL: 0.005 },
  WHEEL_ZOOM: 0.0012, // per wheel delta unit (exponential)
  DRAG_SWITCH_PX: 4, // px dragged in CHASE / TOWER that switch to the orbit camera
  // cockpit head look: yaw +-YAW_RANGE and PITCH_RANGE from the aircraft's nose (deg); DRAG deg/px;
  // zoom FOV range (deg); HEAD_RATE smoothing (1/s). Resting look (double click): BASE_YAW to the
  // left (deg), BASE_PITCH down, FOV.COCKPIT: straight ahead from the right seat with the horizon in
  // the upper third of the view, the PFD and the engine display whole, from 1280 x 720 to
  // 1920 x 1080. GLANCE (P key, D-pad left): the panel framing with all five displays, eased in and
  // out over TIME_S (s); a P press held HOLD_S (s) or longer ends it on release
  COCKPIT: {
    YAW_RANGE: 150, PITCH_RANGE: [-80, 50], DRAG: 0.2, FOV_RANGE: [30, 95], HEAD_RATE: 10, BASE_YAW: 0, BASE_PITCH: -12,
    GLANCE: { YAW: 15, PITCH: -24, FOV: 64, TIME_S: 0.6, HOLD_S: 0.35 },
  },
  // tower: observer on the control-tower balcony: tower axis N / E of the origin (m), eye H above the
  // ground (m), BALCONY_R from the axis on the side facing the aircraft (m); re-placed for a fly-by when the
  // aircraft is beyond MAX_DIST (m): AHEAD along its track, SIDE off it, at most FLYBY_MAX_H above the ground;
  // FRAME = width of the scene kept in view at the aircraft (m); ZOOM_RANGE = wheel factor; HOME_FRAC of MAX_DIST
  // to go back home; MIN_SPEED (m/s) below which the heading replaces the track
  TOWER: {
    N: -34, E: -42, H: 17.5, BALCONY_R: 5.5, MAX_DIST: 1500, AHEAD: 900, SIDE: 120, FLYBY_MAX_H: 80, FRAME: 22,
    FOV_RANGE: [3, 60], ZOOM_RANGE: [0.1, 3], HOME_FRAC: 0.8, MIN_SPEED: 3,
  },
};

// ------------------------------------------------------------------ scene bookkeeping

export const SCENE = {
  INTERP_DELAY_MS: 50, // render this far behind the newest 30 Hz frame to interpolate the pose
  SNAPS: 8, // pose frames kept for interpolation
  TELEPORT_M: 200, // a jump larger than this between frames is a reset (no interpolation)
  // drawn ground vs the simulator's ground: on the ground, the sim's skid height above the drawn ground
  // is learned when within RANGE (m) and, beyond the skid compression, taken off the drawn height (RATE 1/s)
  GROUND_FIT: { RANGE: [-2.6, 1.4], RATE: 3 },
  SIGNAL_RATE: 25, // 1/s, smoothing of the rotor and actuator signals between frames
  FRAME_DT_SMOOTH: 0.1, // smoothing of the frame time used as the rotor-blur exposure
  TRAIL_MAX: 600, // points (60 s of trail)
  TRAIL_DT_MS: 100, // ms between trail points
  TRAIL_MIN_STEP: 0.15, // m, minimum spacing of trail points
  TRAIL_Y: 0, // m, trail drawn this far above the CG
  TRAIL_COLOR: 0x38d8ff,
  DROP_LINE_MIN: 1.5, // m of skid height above which the height line shows
  DROP_LINE_OPACITY: 0.35,
  LIGHTS_NR: 5, // %, nav / anti-collision lights on above this rotor speed ...
  LIGHTS_N1: 10, // %, ... or this gas generator speed
  WET_RAIN: 0.3, // rain level above which the downwash is spray
  HUD_MS: 100, // ms, HUD text refresh
  FPS_MS: 500, // ms, frame-rate averaging window
  NOTE_MS: 6000, // ms a HUD note stays
  FLYBY_SEED: 5, // seed of the fly-by side choice
};

// ------------------------------------------------------------------ sky, light, weather

export const SKY = {
  LATITUDE: 47, // deg, for the sun's path
  DECLINATION: 15, // deg (early May)
  TURBIDITY: [2.2, 10], // clear .. hazy (low visibility)
  RAYLEIGH: [1.2, 3.0], // Rayleigh scattering, clear .. hazy
  MIE: 0.005, // Mie coefficient
  MIE_G: 0.8, // Mie directional g
  HAZE_VIS: 8000, // m, visibility below which the sky gets hazy
  BOX: 450000, // m, sky box size (drawn at the far plane)
  DOME_R: 1000, // m, overcast dome and star sphere around the camera (drawn at the far plane)
  STARS: 1600,
  STAR_SIZE: 1.6, // px
  DAY_SIN_EL: [-0.1, 0.22], // sine of the sun elevation: night below, full day above
  DUSK_SIN_EL: 0.3, // sunset tint below this sine of elevation
  SUN_LIGHT_SIN_EL: [-0.02, 0.15], // direct sunlight fades in over this range
  OVERCAST_COVER: 0.7, // dome opacity per unit cloud cover ...
  OVERCAST_RAIN: 0.3, // ... and per unit rain
  OVERCAST_MAX: 0.92,
  OVERCAST_ZENITH: '#9aa1a8',
  OVERCAST_HORIZON: '#b3b9be',
  OVERCAST_GAIN: 1.6, // radiance scale of the overcast colours (sky radiance is not limited to 1)
  NIGHT_SKY: '#03060c',
  NIGHT_ALPHA: 0.97, // dome opacity at night (hides the clear-sky model's residual glow)
  NIGHT_LEVEL: 0.06, // brightness of grey things at night (fraction of day)
  FOG_SAMPLE_EL_DEG: 3, // fog colour: sky radiance this far above the horizon ...
  FOG_SAMPLES: 8, // ... averaged over this many azimuths
  ENV_NEAR: 0.5, // m, reflection cube camera
  ENV_FAR: 1500, // m
  ENV_GROUND_R: 1200, // m, ground disc seen in the reflections
  ENV_MIN_MS: 1000, // ms between reflection map rebuilds
};

export const LIGHT = {
  EXPOSURE: 0.55, // tone mapping exposure (ACES filmic)
  SUN: 3.4, // directional light at full sun
  SUN_COLOR: '#fff3e0',
  SUN_LOW_COLOR: '#ffb070', // near the horizon
  MOON: 0.25,
  MOON_COLOR: '#9fb4d8',
  MOON_DIR: [-0.4, 0.6, 0.5], // direction toward the moon (three.js axes)
  HEMI_SKY: '#cfe0ff',
  HEMI_GROUND: '#4b5034',
  HEMI: 1.1, // hemisphere light at full day (lights the world's Lambert materials)
  HEMI_NIGHT: 0.08,
  HEMI_COVER_DIM: 0.35, // hemisphere loss at full cloud cover
  ENV: 1.0, // image-based light from the sky (aircraft)
  ENV_GROUND: '#59603f', // ground colour in the reflections
  ENV_GROUND_Y: -5, // m, ground disc below the cube camera
  CLOUD_DIM: 0.75, // sun loss at full cloud cover
  RAIN_DIM: 0.4, // sun loss at full rain
};

export const SHADOW = {
  HALF_SIZE: 14, // m, shadow camera half width around the aircraft
  HALF_SIZE_HIGH: 22, // m, with the larger shadow map
  DISTANCE: 250, // m, light placed this far up-sun of the aircraft
  BIAS: -0.0004,
  NORMAL_BIAS: 0.03,
  TEX_PX: 128, // contact shadow texture
  CONTACT: { SIZE: [4.2, 7.5], OPACITY: 0.55, FADE_H: 9, LIFT: 0.03 }, // m; soft contact shadow under the aircraft
  BLOB: { SIZE: [3.2, 8.4], OPACITY: 0.42, MIN: 0.08, FADE_PER_M: 0.003, GROW_PER_M: 0.01 }, // LOW quality blob shadow
  RECEIVER_SCAN_MS: 2000, // ms, look for new world meshes that should receive shadows
};

export const WEATHER = {
  FOG_NEAR_FRAC: 0.12, // fog starts at this fraction of the fog end
  FOG_FAR_VIS: 1.15, // fog end = visibility x this
  FOG_FAR_RANGE: [120, 5500], // m
  FOG_NEAR_RANGE: [8, 600], // m
  MURK_VIS: 5000, // m, below this the fog colour turns grey
  MURK_COLOR: '#a3abb3',
  CLOUD_PLANE: 16000, // m, cloud layer size (follows the camera)
  CLOUD_SNAP: 100, // m, the layer moves in steps (the noise is in world space)
  CLOUD_BASE_RANGE: [30, 5500], // m
  CLOUD_MIN_COVER: 0.03, // no layer below this cover
  CLOUD_SCALE: 1 / 2200, // noise cells per metre
  CLOUD_SOFT: 0.09, // edge softness (noise units)
  CLOUD_DRIFT: 1, // x wind speed
  CLOUD_WRAP: 2200 * 256, // m, drift offset wraps (keeps shader precision)
  CLOUD_SHADOW: '#6f7882', // thick cloud seen from below
  CLOUD_LIT: '#ffffff',
  CLOUD_GAIN: 1.5, // radiance scale of the cloud colours
  RAIN_MAX: 4000, // streaks at full rain (x quality rain scale)
  RAIN_BOX: 90, // m, rain volume around the camera
  RAIN_FALL: 9, // m/s
  RAIN_STREAK: 0.08, // s, streak length in time
  RAIN_COLOR: 0xb4c2d0,
  RAIN_OPACITY: 0.5,
  MB_COLOR: 0x59636e, // microburst rain shaft
  MB_OPACITY: 0.32,
  MB_RING: 0xffb526, // outflow ring on the ground
  MB_TOP_RANGE: [150, 2500], // m
};

// ------------------------------------------------------------------ particles (downwash)

export const DOWNWASH = {
  MAX_HEIGHT_R: 2.4, // rotor radii: no dust above this hub height
  MIN_THRUST_KN: 4, // kN, none below this thrust
  REF_THRUST_KN: 26.5, // kN, full effect (hover weight)
  RATE: 900, // particles per second at full effect with REF_PARTICLES
  REF_PARTICLES: 1400, // the rate scales with the quality's particle budget
  RING: [0.35, 1.15], // spawn annulus, rotor radii
  SPAWN_H: 0.3, // m, spawn height range above the ground
  SPEED: [6, 15], // m/s outward at the reference inflow
  RISE: [0.3, 2.2], // m/s
  DRAG: 0.9, // 1/s
  LIFE: [1.4, 3.2], // s
  FADE_IN: 6, // 1 / (fraction of the life spent fading in)
  SIZE: [1.2, 6.5], // m, start and end
  DUST: { color: 0xb9a688, opacity: 0.16 },
  GRASS: { color: 0xa9ad8a, opacity: 0.09 },
  SPRAY: { color: 0xe6edf2, opacity: 0.22 },
  REF_INFLOW: 11, // m/s, hover induced velocity of the model
  TEX_PX: 64,
};

// ------------------------------------------------------------------ sound

export const AUDIO = {
  VOLUME: 0.6, // default master volume 0..1
  SPEED_OF_SOUND: 343, // m/s
  REF_DIST: 9, // m, full level inside this distance (inverse-distance law beyond)
  ABSORB_DIST: 900, // m, air absorption length scale
  ABSORB_HZ: [700, 18000], // Hz, low-pass range (far .. near)
  CABIN_LOWPASS_HZ: 1700, // Hz, outside sounds heard inside
  OPEN_LOWPASS_HZ: 18000, // Hz
  DOPPLER_RANGE: [0.6, 1.6], // frequency factor limits
  DOPPLER_SMOOTH: 4, // 1/s, smoothing of the range rate
  RAMP_S: 0.08, // s, parameter smoothing time constant
  COMPRESSOR: { threshold: -14, knee: 12, ratio: 4, attack: 0.005, release: 0.25 }, // dB, dB, -, s, s
  NOISE_S: 2, // s, length of the noise buffer
  INSIDE_GAIN: 0.75, // outside sources heard inside (after the cabin low-pass)
  // main rotor blade-passage pulse train: harmonic k amplitude exp(-k / DECAY); level BASE + thrust share;
  // SPOOL_NR: rotor speed fraction over which it fades in
  ROTOR: { GAIN: 0.55, HARMONICS: 32, DECAY: 6, THRUST_REF_KN: 26.5, BASE: 0.25, SPOOL_NR: 0.3 },
  SWISH: { GAIN: 0.16, HZ: 650, Q: 0.7, DEPTH: 0.8, BASE: 0.5 }, // band-passed noise, AM depth at blade passage
  // blade slap: impulsive wave above HIGHPASS_HZ; descent ramp (m/s), airspeed ramp in / out (m/s), load factor ramp (g)
  SLAP: { GAIN: 0.6, HARMONICS: 64, HIGHPASS_HZ: 140, DESCENT: [1.5, 6], SPEED_IN: [10, 22], SPEED_OUT: [45, 70], NZ: [1.25, 1.8] },
  // turbine: whine HZ_PER_N1 x N1 (%) plus 2nd harmonic HARM2; roar band (Hz, idle .. full) while lit with
  // ROAR_IDLE share at zero N1; starter whine STARTER_HZ[0] + STARTER_HZ[1] x N1 (Hz) while
  // sim.engN_starter is set (without that signal: unlit below STARTER_N1 %)
  TURBINE: {
    GAIN: 0.07, HZ_PER_N1: 31, HARM2: 0.35, ROAR_GAIN: 0.12, ROAR_HZ: [180, 520], ROAR_Q: 0.9, ROAR_IDLE: 0.3,
    STARTER_GAIN: 0.05, STARTER_HZ: [260, 46], STARTER_N1: 28, STARTER_LOWPASS_HZ: 900,
  },
  // fenestron: buzz at blade passage with two side tones (x SIDEBAND); level BASE + thrust share
  TAIL: { GAIN: 0.06, Q: 1.2, SIDEBAND: [0.94, 1.07], SIDEBAND_GAIN: 0.45, THRUST_REF_KN: 2.5, BASE: 0.4 },
  GEARBOX: { GAIN: 0.025, HZ: [2450, 3640], TONE_GAINS: [1, 0.6], INSIDE: 2.2 }, // Hz at 100 % NR; INSIDE = level heard inside
  WIND: { GAIN: 0.22, REF_TAS: 60, HZ: [250, 32], INSIDE: 0.6 }, // m/s; low-pass Hz = HZ[0] + HZ[1] x TAS
  RAIN: { GAIN: 0.18, HIGHPASS_HZ: 2200, INSIDE: 1.8 }, // INSIDE: drumming on the canopy
  // aural alerts: warning tone pair (Hz) and note (s), caution chime (Hz) and note (s), repeat (ms),
  // speech delay after the tones (ms), speech rate
  ALERT: { GAIN: 0.5, WARN_HZ: [1000, 800], WARN_NOTE_S: 0.12, CHIME_HZ: [660, 880], CHIME_NOTE_S: 0.22, REPEAT_MS: 3000, SPEAK_DELAY_MS: 520, SPEECH_RATE: 1.05 },
};

// ------------------------------------------------------------------ quality presets

// maxPixelRatio: render resolution cap; antialias: MSAA (reload); shadows / shadowSize (px): sun shadow
// map; post / bloom: post-processing; particles: downwash budget; physicalPaint: clear-coat
// paint (reload); envSize (px): reflection cube map; rainScale: rain streak share; anisotropy: texture filtering.
export const QUALITY_PRESETS = {
  LOW: {
    maxPixelRatio: 1, antialias: false, shadows: false, shadowSize: 0, post: false, bloom: false,
    particles: 500, physicalPaint: false, envSize: 64, rainScale: 0.5, anisotropy: 2,
  },
  MEDIUM: {
    maxPixelRatio: 1.25, antialias: true, shadows: true, shadowSize: 2048, post: false, bloom: false,
    particles: 1400, physicalPaint: true, envSize: 128, rainScale: 1, anisotropy: 4,
  },
  HIGH: {
    maxPixelRatio: 2, antialias: true, shadows: true, shadowSize: 4096, post: true, bloom: true,
    particles: 2800, physicalPaint: true, envSize: 256, rainScale: 1, anisotropy: 8,
  },
};
export const QUALITY_DEFAULT = 'MEDIUM';

export const POST = {
  MSAA: 4, // samples of the post-processing target
  // bloom: THRESHOLD in display terms (linear radiance x exposure): only what clips after tone
  // mapping blooms (sun, lamps), not the bright sky
  BLOOM: { STRENGTH: 0.35, RADIUS: 0.4, THRESHOLD: 2.0 },
};

// ------------------------------------------------------------------ glTF export (tools/export_heli_glb.py)

export const EXPORT = {
  ROOT: 'azos_heli', // name of the exported root node (turns the model so its nose faces glTF +Z)
  MAX_TEXTURE_PX: 2048, // textures larger than this are scaled down in the file
  PHYSICAL_PAINT: false, // clear-coat paint (KHR_materials_clearcoat) in the file
};
