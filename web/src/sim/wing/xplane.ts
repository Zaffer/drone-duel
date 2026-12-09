// The wing behind INAV, as X-Plane: the pure parts of drone_duels.bridges.xplane (its sockets
// and thread are the worker's business here). INAV SITL's xplane.c reads its sensors from
// X-Plane's datarefs and drives its servos through X-Plane's throttle and yoke ratios; `WingSim`
// takes those outputs (`output`), steps the wing at the physics rate (`step`, `tick`), and gives
// every dataref INAV reads (`readings`), same quantities, same units, for its own conversion
// code to read.
//
// The RC rides along as X-Plane's joystick (INAV's receiver type SIM): eight channels in µs
// (1000-2000, AETR then four switches), or null when the radio's link is lost: then there is no
// joystick (has_joystick 0) and INAV's own RX failsafe runs.

import { type Air, Aircraft, type Airframe, type Controls } from "./aircraft.ts";
import { CHUPITO } from "./airframe.ts";
import { EARTH_RADIUS } from "./ground.ts";
import { DEG, hypot, pyMod, RAD } from "./pyfloat.ts";
import type { Vec } from "./rigidbody.ts";

/** Pascals per inch of mercury. */
export const INHG = 3386.39;

/** Which of INAV's servo outputs (0, 1, 2: --chanmap order, X-Plane's roll, pitch and heading
 * yokes) drives each elevon, and which way: `sign` +1 when more microseconds lower the trailing
 * edge. TBS's mixer, as Python's ElevonMap: servo 1 the left elevon, its trailing edge up with
 * more microseconds; servo 2 the right, down with more. */
export interface ElevonMap {
  left: number;
  leftSign: number;
  right: number;
  rightSign: number;
}

export const TBS_ELEVONS: Readonly<ElevonMap> = { left: 0, leftSign: -1, right: 1, rightSign: 1 };

/** Standard atmosphere, Pa, at `altitude` m above sea level. */
export const isaPressure = (altitude: number): number =>
  101325.0 * (1 - 2.25577e-5 * altitude) ** 5.25588;

export const centred = (us: number): number => Math.max(-1, Math.min(1, (us - 1500) / 500));

export const upward = (us: number): number => Math.max(0, Math.min(1, (us - 1000) / 1000));

/** Every dataref INAV may ask for, as X-Plane would give it, by its last name (`DATAREFS` has
 * the whole names). Degrees, metres, m/s, g, deg/s, inches of mercury, ratios. */
export interface Readings {
  /** 0: plain X-Plane, not INAV's own plugin. */
  xitlDrefVersion: number;
  latitude: number;
  longitude: number;
  /** Above sea level, m. */
  elevation: number;
  /** Above the ground, m. */
  y_agl: number;
  /** X-Plane's local frame: x east, y up, z south, m/s. */
  local_vx: number;
  local_vy: number;
  local_vz: number;
  groundspeed: number;
  true_airspeed: number;
  /** Roll, pitch, heading (0..360), deg. */
  phi: number;
  theta: number;
  psi: number;
  /** The track over the ground, deg 0..360 (the heading when slower than 0.5 m/s). */
  hpath: number;
  /** INAV reads these as its accelerometer: forward -g_axil, left g_side, up g_nrml. */
  g_axil: number;
  g_side: number;
  g_nrml: number;
  /** Body rates, deg/s. */
  P: number;
  Q: number;
  R: number;
  barometer_current_inhg: number;
  has_joystick: number;
  /** joy_mapped_axis_value[i]: roll CH1 (2), pitch CH2 (1), throttle CH3 (57), yaw CH4 (3),
   * then CH5-8 (58-61). Centred ones -1..1, upward ones 0..1. */
  axis2: number;
  axis1: number;
  axis57: number;
  axis3: number;
  axis58: number;
  axis59: number;
  axis60: number;
  axis61: number;
}

/** X-Plane's whole names for the readings, in Python's order (bridges.xplane.readings). */
export const DATAREFS: readonly (readonly [string, keyof Readings])[] = [
  ["inav_xitl/plugin/xitlDrefVersion", "xitlDrefVersion"],
  ["sim/flightmodel/position/latitude", "latitude"],
  ["sim/flightmodel/position/longitude", "longitude"],
  ["sim/flightmodel/position/elevation", "elevation"],
  ["sim/flightmodel/position/y_agl", "y_agl"],
  ["sim/flightmodel/position/local_vx", "local_vx"],
  ["sim/flightmodel/position/local_vy", "local_vy"],
  ["sim/flightmodel/position/local_vz", "local_vz"],
  ["sim/flightmodel/position/groundspeed", "groundspeed"],
  ["sim/flightmodel/position/true_airspeed", "true_airspeed"],
  ["sim/flightmodel/position/phi", "phi"],
  ["sim/flightmodel/position/theta", "theta"],
  ["sim/flightmodel/position/psi", "psi"],
  ["sim/flightmodel/position/hpath", "hpath"],
  ["sim/flightmodel/forces/g_axil", "g_axil"],
  ["sim/flightmodel/forces/g_side", "g_side"],
  ["sim/flightmodel/forces/g_nrml", "g_nrml"],
  ["sim/flightmodel/position/P", "P"],
  ["sim/flightmodel/position/Q", "Q"],
  ["sim/flightmodel/position/R", "R"],
  ["sim/weather/barometer_current_inhg", "barometer_current_inhg"],
  ["sim/joystick/has_joystick", "has_joystick"],
  ["sim/joystick/joy_mapped_axis_value[2]", "axis2"],
  ["sim/joystick/joy_mapped_axis_value[1]", "axis1"],
  ["sim/joystick/joy_mapped_axis_value[57]", "axis57"],
  ["sim/joystick/joy_mapped_axis_value[3]", "axis3"],
  ["sim/joystick/joy_mapped_axis_value[58]", "axis58"],
  ["sim/joystick/joy_mapped_axis_value[59]", "axis59"],
  ["sim/joystick/joy_mapped_axis_value[60]", "axis60"],
  ["sim/joystick/joy_mapped_axis_value[61]", "axis61"],
];

/** INAV's outputs, as X-Plane takes them, by their names. */
export const THROTTLE = "sim/cockpit2/engine/actuators/throttle_ratio_all";
export const YOKES = [
  "sim/joystick/yoke_roll_ratio",
  "sim/joystick/yoke_pitch_ratio",
  "sim/joystick/yoke_heading_ratio",
] as const;

export interface WingSimOptions {
  airframe?: Airframe;
  /** Faces this way in the hand, deg true. */
  headingDeg?: number;
  /** A steady wind, NED, m/s; or `air`, which steps (../weather.ts's Weather). */
  wind?: Readonly<Vec>;
  air?: Air | null;
  /** The ground's height above sea level at a latitude and longitude (default: flat, the
   * origin's; a MapGround's `at` for the map's). */
  ground?: (lat: number, lon: number) => number;
  /** INAV's tick rate, Hz: `tick` steps one of its periods. */
  rate?: number;
  /** The physics' step rate, Hz. */
  physicsRate?: number;
  elevons?: ElevonMap;
}

/** Plays X-Plane to INAV for the wing (Python's XPlaneServer, without its socket): in the hand
 * at `origin` (latitude, longitude, the ground's m above sea level). */
export class WingSim {
  readonly aircraft: Aircraft;
  readonly ground: (lat: number, lon: number) => number;
  readonly elevonMap: ElevonMap;
  readonly rate: number;
  readonly physicsRate: number;
  /** INAV's latest outputs: the throttle ratio (-1 from INAV as it starts: none), and the three
   * yokes' ratios (-1..1), in --chanmap order. */
  throttle = 0;
  yokes: [number, number, number] = [0, 0, 0];
  /** The eight RC channels as last given to INAV, µs; [] while the link is lost. */
  sticks: number[] = [];
  /** The flight model's time, s. */
  time = 0;

  constructor(
    readonly origin: readonly [number, number, number],
    options: WingSimOptions = {},
  ) {
    const heading = (options.headingDeg ?? 0) * RAD;
    this.aircraft = new Aircraft(
      options.airframe ?? CHUPITO,
      heading,
      options.wind,
      options.air ?? null,
    );
    this.ground = options.ground ?? (() => origin[2]);
    this.elevonMap = options.elevons ?? TBS_ELEVONS;
    this.rate = options.rate ?? 250;
    this.physicsRate = options.physicsRate ?? 1000;
  }

  /** INAV's outputs: X-Plane's throttle ratio, and its roll, pitch and heading yokes'. */
  output(throttle: number, roll: number, pitch: number, heading: number): void {
    this.throttle = throttle;
    this.yokes = [roll, pitch, heading];
  }

  /** What INAV's outputs ask of the wing (Python's _controls). */
  controls(): Controls {
    const m = this.elevonMap;
    return {
      throttle: this.throttle,
      left: m.leftSign * this.yokes[m.left]!,
      right: m.rightSign * this.yokes[m.right]!,
    };
  }

  throw(): void {
    this.aircraft.throw();
  }

  /** Back in the hand at the start. */
  reset(): void {
    const ac = this.aircraft;
    ac.body.position = [0, 0, ac.body.position[2]];
    ac.reset(null, this.groundDown(), [0, 0]);
  }

  /** `ms` milliseconds on, in physics steps (1 ms at 1 kHz) at INAV's latest outputs, the
   * ground found once, where the wing is now. */
  step(ms: number): void {
    const steps = Math.max(1, Math.round((ms * this.physicsRate) / 1000));
    const period = ms / 1000;
    const dt = period / steps;
    const controls = this.controls();
    const groundDown = this.groundDown();
    for (let i = 0; i < steps; i++) this.aircraft.step(controls, dt, groundDown);
    this.time += period;
  }

  /** One of INAV's ticks (Python's XPlaneServer loop's): 1 / `rate` s. */
  tick(): void {
    this.step(1000 / this.rate);
  }

  /** Latitude, longitude (deg) and height above sea level (m). */
  position(): [number, number, number] {
    const [north, east, down] = this.aircraft.body.position;
    const [lat0, lon0, alt0] = this.origin;
    const lat = lat0 + (north / EARTH_RADIUS) * DEG;
    const lon = lon0 + (east / (EARTH_RADIUS * Math.cos(lat0 * RAD))) * DEG;
    return [lat, lon, alt0 - down];
  }

  /** The ground under the wing, NED down from the origin, m. */
  groundDown(): number {
    const [lat, lon] = this.position();
    return this.origin[2] - this.ground(lat, lon);
  }

  /** Every dataref INAV may ask for, the RC `sticks` (µs, up to eight; null: the link lost)
   * as its joystick. Into `out` if given. */
  readings(sticks: ArrayLike<number> | null, out?: Readings): Readings {
    const ac = this.aircraft;
    const b = ac.body;
    const g = ac.gravity;
    const [lat, lon, alt] = this.position();
    const [roll, pitch, yaw] = ac.euler;
    const [vn, ve, vd] = b.velocity;
    const speed = hypot(vn, ve);
    const heading = pyMod(yaw * DEG, 360);
    const ch: number[] = [];
    for (let i = 0; i < 8; i++) ch.push(sticks && i < sticks.length ? sticks[i]! : 1500);
    this.sticks = sticks ? ch : [];
    const r = out ?? ({} as Readings);
    r.xitlDrefVersion = 0;
    r.latitude = lat;
    r.longitude = lon;
    r.elevation = alt;
    r.y_agl = alt - this.ground(lat, lon);
    r.local_vx = ve;
    r.local_vy = -vd;
    r.local_vz = -vn;
    r.groundspeed = speed;
    r.true_airspeed = ac.airData.airspeed;
    r.phi = roll * DEG;
    r.theta = pitch * DEG;
    r.psi = heading;
    r.hpath = speed > 0.5 ? pyMod(Math.atan2(ve, vn) * DEG, 360) : heading;
    r.g_axil = -ac.specificForce[0] / g;
    r.g_side = -ac.specificForce[1] / g;
    r.g_nrml = -ac.specificForce[2] / g;
    r.P = b.rates[0] * DEG;
    r.Q = b.rates[1] * DEG;
    r.R = b.rates[2] * DEG;
    r.barometer_current_inhg = isaPressure(alt) / INHG;
    r.has_joystick = sticks ? 1 : 0;
    r.axis2 = centred(ch[0]!);
    r.axis1 = centred(ch[1]!);
    r.axis57 = upward(ch[2]!);
    r.axis3 = centred(ch[3]!);
    r.axis58 = upward(ch[4]!);
    r.axis59 = upward(ch[5]!);
    r.axis60 = upward(ch[6]!);
    r.axis61 = upward(ch[7]!);
    return r;
  }

  /** `readings`, by X-Plane's whole names (DATAREFS), as INAV subscribes to them. */
  datarefs(sticks: ArrayLike<number> | null): Record<string, number> {
    const r = this.readings(sticks);
    const out: Record<string, number> = {};
    for (const [name, field] of DATAREFS) out[name] = r[field];
    return out;
  }

  /** The page's pose, as Python's WingBackend.pose (protocol.POSE_FIELDS): t, lat, lon, alt,
   * q (NED ← FRD), v NED, rates FRD, then the elevons (rad, trailing edge down +), the prop's
   * speed (rad/s) and 0. Into `out` (18 doubles). */
  pose(out: Float64Array): void {
    const ac = this.aircraft;
    const b = ac.body;
    const [lat, lon, alt] = this.position();
    out[0] = this.time;
    out[1] = lat;
    out[2] = lon;
    out[3] = alt;
    out.set(b.attitude, 4);
    out.set(b.velocity, 8);
    out.set(b.rates, 11);
    out[14] = ac.elevons[0];
    out[15] = ac.elevons[1];
    out[16] = ac.power.omega;
    out[17] = 0;
  }
}
