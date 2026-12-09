// The TBS Chupito: drone_duels.physics.wing.airframe's numbers, derived the same way. Where each
// came from (TBS's manual, the GLB model, UIUC's prop data, the literature, a pilot's INAV log,
// estimates) and what was calibrated to what is that module's docstring; the comments here are
// short. test/sim-wing.test.ts holds the derived strips and vortex lattice to Python's.

import { aspectRatio, type Geometry } from "./aero.ts";
import type { Airframe } from "./aircraft.ts";
import type { PowerTrain } from "./propulsion.ts";
import { pySum, RAD } from "./pyfloat.ts";
import {
  liftingLine,
  type Planform,
  SECTION_DEFAULTS,
  type Section,
  type Strip,
  stripArea,
  type Wing,
  wingStrips,
} from "./strips.ts";

/** TBS span; GLB area: aspect ratio 4.35, chord 0.184 m. */
export const REFERENCE: Geometry = { span: 0.8, area: 0.147 };

export const PLANFORM: Planform = {
  // GLB, x forward from the model's origin: (y, leading edge, trailing edge), m. Inboard of
  // 80 mm the pod covers the wing; its edges there run on straight.
  stations: [
    [0.0, -0.011, -0.241],
    [0.08, -0.001, -0.203],
    [0.12, 0.004, -0.184],
    [0.16, 0.012, -0.168],
    [0.2, 0.018, -0.149],
    [0.24, 0.025, -0.133],
    [0.28, 0.031, -0.118],
    [0.32, 0.035, -0.1],
    [0.36, 0.028, -0.083],
    [0.388, 0.003, -0.072],
    [0.4, -0.015, -0.055],
  ],
  cuts: [0.0, 0.057, 0.12, 0.2, 0.275, 0.34, 0.4], // strip edges at the elevons' ends
  dihedral: 0,
};
/** GLB x, and its height in the wing's plane (EST), m. Calibrated to the log's pulls: a static
 * margin of 3.1 %. */
export const CENTRE_OF_MASS: readonly [number, number] = [-0.022, 0.0];
/** GLB: the elevon's inner and outer edge, and its chord, m. */
export const ELEVON: readonly [number, number, number] = [0.057, 0.275, 0.045];

/** Each elevon's deflection at full servo travel (500 µs): TBS's throws. */
export const ELEVON_MAX = 25 * RAD;
/** Times thin-aerofoil theory's plain flap: the log's rolls. */
export const ELEVON_EFFECTIVENESS = 1.0;
/** The log's rolls: the foam wing's twist halves the elevons' effect at this dynamic pressure. */
export const FLEX_PA = 700.0;

/** Goman and Khrabrov's τ1, in chord times (LIT). */
export const SEPARATION_LAG = 3.75;
/** Goman and Khrabrov's τ2, chord times (EST): the gentle stall TBS describes. */
export const SEPARATION_DELAY = 2.0;
export const SECTION: Section = {
  ...SECTION_DEFAULTS,
  liftSlope: 0.9 * 2 * Math.PI, // a thick foam section's, 90 % of thin aerofoil's
  zeroLift: -1.64 * RAD, // calibrated
  cm0: 0.008, // calibrated: the reflex, trimming at 28 m/s
  cd0: 0.012, // EST: the section's profile drag
  alphaStall: 12.5 * RAD, // calibrated: TBS's 35 km/h, CL max 0.74
  alphaStallNeg: 14 * RAD, // EST
  stallSharpness: 30.0, // Beard and McLain's typical value
  cd90: 2.2 * (1 - 0.41 * (1 - Math.exp(-17 / aspectRatio(REFERENCE)))), // Lindenburg
  reattach: 2 * RAD, // EST: low Reynolds number aerofoils' loops are 1 to 4 deg
  separationLag: SEPARATION_LAG,
  separationDelay: SEPARATION_DELAY,
};
// No washout: none is known; without it the stall starts inboard and spreads out to the tips.
export const WING_STRIPS = wingStrips(
  PLANFORM,
  SECTION,
  CENTRE_OF_MASS,
  ELEVON,
  ELEVON_EFFECTIVENESS,
);
/** GLB: on the pod's tail, from 60 to 160 mm up. */
export const FIN_HEIGHT = 0.1;
export const FIN_AREA = 0.009;
export const FIN: Strip = {
  quarterChord: [-0.165 - CENTRE_OF_MASS[0], 0.0, CENTRE_OF_MASS[1] - 0.11], // GLB
  forward: [1, 0, 0],
  up: [0, 1, 0],
  chord: FIN_AREA / FIN_HEIGHT,
  width: FIN_HEIGHT,
  section: {
    ...SECTION_DEFAULTS,
    liftSlope: 3.0, // aspect ratio 2.5 with the pod as an end plate
    zeroLift: 0,
    cm0: 0,
    cd0: 0.012,
    alphaStall: 20 * RAD,
    alphaStallNeg: 20 * RAD,
    stallSharpness: 30.0,
    cd90: 1.2,
    inducedDrag: 1 / (Math.PI * 0.8 * 2.5),
    separationLag: SEPARATION_LAG,
    separationDelay: SEPARATION_DELAY,
  },
  elevon: -1,
  elevonFraction: 0,
  stallOffset: 0,
  twist: 0,
};
/** GLB: 470 x 98 x 85 mm. */
export const POD_VOLUME = (Math.PI / 6) * 0.47 * 0.098 * 0.085;
/** The whole wing's zero-lift drag: the log, through the power train. */
export const CD0 = 0.028;

export const WING: Wing = {
  reference: REFERENCE,
  strips: [...WING_STRIPS, FIN],
  // Everything the sections' profile drag leaves of CD0: the pod, the camera, the gaps.
  bodyCd: CD0 - (SECTION.cd0 * (pySum(WING_STRIPS.map(stripArea)) + FIN_AREA)) / REFERENCE.area,
  flexPa: FLEX_PA,
  bodyVolume: POD_VOLUME,
  bodyMunk: 0.88 * 0.55, // k2 - k1 at fineness 5, times the share real bodies show
  loading: liftingLine(WING_STRIPS),
};

export const INERTIA = {
  mass: 0.65, // TBS all-up weight
  // EST, summed from its parts.
  ixx: 0.01,
  iyy: 0.0085,
  izz: 0.018,
  ixz: 0.0004,
};

/** EST: a LiPo cell's resting voltage against the charge left. */
export const LIPO_CELL: readonly (readonly [number, number])[] = [
  [0.0, 3.27],
  [0.05, 3.61],
  [0.1, 3.69],
  [0.2, 3.73],
  [0.3, 3.77],
  [0.4, 3.8],
  [0.5, 3.84],
  [0.6, 3.87],
  [0.7, 3.95],
  [0.8, 4.02],
  [0.9, 4.11],
  [1.0, 4.2],
];

export const POWER_TRAIN: PowerTrain = {
  // The prop's coefficients and the resistance are fitted together.
  kv: 2200, // TBS
  resistance: 0.095, // fitted
  noLoadCurrent: 1.0, // EST
  rotorInertia: 6.0e-6, // EST
  propDiameter: 5 * 0.0254, // TBS: 5x3x3
  ct0: 0.118, // fitted: 16 N static on a full pack
  cp0: 0.0651, // fitted
  jZero: 0.661, // fitted: about a 3.3 in pitch
  cells: 6,
  cellCurve: LIPO_CELL,
  capacityMah: 1300,
  packResistance: 0.06, // EST
  polarizationResistance: 0.07,
  polarizationTime: 7.0,
  torqueSign: 1.0, // the log: it rolls right with power
  propPosition: [-0.253, 0.0, -0.01], // GLB: the hub, behind the centre of mass
  momentumDrag: 0.9,
  normalForce: 0.2,
};

export const CHUPITO: Airframe = {
  wing: WING,
  inertia: INERTIA,
  powerTrain: POWER_TRAIN,
  elevonMax: ELEVON_MAX,
  launch: {
    height: 1.8, // thrown from overhead (TBS)
    speed: 12.0, // m/s at release
    climb: 15 * RAD,
    pitch: 20 * RAD,
    duration: 0.25, // the arm's swing: about 5 g, enough for INAV's launch detection
  },
  ground: {
    landingDescent: 2.0, // m/s: softer than this onto belly foam is a landing
    landingBank: 25 * RAD,
    landingSpeed: 20.0,
    friction: 0.6, // EPP on grass
  },
};
