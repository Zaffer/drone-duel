// The power train: drone_duels.physics.wing.propulsion, line for line (its docstring has the
// model and its sources). A LiPo pack sagging at once through its resistance and over seconds
// through its polarization; the ESC's duty on its voltage; a DC motor; a prop whose thrust and
// power coefficients fall with the advance ratio (UIUC's GWS 5x3's shape), windmilling past
// zero thrust; the rotor's speed integrated, the motor's torque on the airframe. And the air
// crossing the spinning disc: its momentum drag and normal force (`momentumDrag`).

import { copysign } from "./pyfloat.ts";
import type { Vec } from "./rigidbody.ts";

export interface PowerTrain {
  /** Motor speed constant, rpm per volt. */
  kv: number;
  /** Winding plus ESC and wiring, ohms. */
  resistance: number;
  noLoadCurrent: number;
  /** Motor bell and prop, kg m². */
  rotorInertia: number;
  propDiameter: number;
  /** Static thrust coefficient: thrust = CT rho n² D⁴. */
  ct0: number;
  /** Static power coefficient: power = CP rho n³ D⁵. */
  cp0: number;
  /** The advance ratio of no thrust, about the pitch over the diameter. */
  jZero: number;
  cells: number;
  /** A cell's resting voltage against the charge left (0 to 1, rising): (charge, volts). */
  cellCurve: readonly (readonly [number, number])[];
  capacityMah: number;
  /** Its sag at once, ohms. */
  packResistance: number;
  /** Its slow sag at a steady current, ohms. */
  polarizationResistance: number;
  /** How fast the slow sag builds and recovers, s. */
  polarizationTime: number;
  /** The motor's reaction on the airframe about the thrust axis: -1 for a prop turning
   * clockwise seen from behind, which rolls the wing left; +1 counterclockwise, right. */
  torqueSign: number;
  /** The prop's hub from the centre of mass, body frame, m. */
  propPosition: Vec;
  /** The share of the flow across the disc that the induced flow turns. */
  momentumDrag: number;
  /** In forward flight, the prop's normal force per unit of crossflow, as a share of the air
   * coming through its disc. */
  normalForce: number;
}

export const discArea = (pt: PowerTrain): number =>
  (Math.PI * (pt.propDiameter * pt.propDiameter)) / 4;

/** Volts per rad/s, and newton-metres per amp. */
export const backEmf = (pt: PowerTrain): number => 60 / (2 * Math.PI * pt.kv);

/** CT and CP at advance ratio `j` (negative: the air comes from behind). */
export function coefficients(pt: PowerTrain, j: number): [number, number] {
  const x = Math.max(-0.5, Math.min(1.6, j / pt.jZero));
  return [pt.ct0 * (1 - 0.8 * x - 0.2 * x * x), pt.cp0 * (1 - 0.18 * x - 0.52 * x * x)];
}

/** A cell's resting voltage with `charge` (0 to 1) left. */
export function cellVoltage(pt: PowerTrain, charge: number): number {
  const curve = pt.cellCurve;
  const c = Math.max(curve[0]![0], Math.min(curve[curve.length - 1]![0], charge));
  for (let i = 1; i < curve.length; i++) {
    const [c0, v0] = curve[i - 1]!;
    const [c1, v1] = curve[i]!;
    if (c <= c1) return v0 + ((v1 - v0) * (c - c0)) / (c1 - c0);
  }
  return curve[curve.length - 1]![1];
}

export class PowerTrainState {
  /** Prop speed, rad/s. */
  omega = 0;
  usedMah = 0;
  thrust = 0;
  /** The motor's reaction on the airframe about the thrust axis (PowerTrain.torqueSign). */
  torque = 0;
  packVoltage = 0;
  packCurrent = 0;
  /** The pack's slow sag, volts. */
  polarization = 0;
  motorCurrent = 0;
  /** J = V / (n D). */
  advanceRatio = 0;
  /** What the air takes to turn the prop, N m. */
  propTorque = 0;

  /** Advance the rotor by `dt` at `throttle` (0..1), the air coming at the prop at
   * `axialSpeed` m/s. */
  step(pt: PowerTrain, throttle: number, axialSpeed: number, rho: number, dt: number): void {
    const duty = Math.max(0, Math.min(1, throttle));
    const charge = Math.max(0, 1 - this.usedMah / pt.capacityMah);
    const source = pt.cells * cellVoltage(pt, charge) - this.polarization;
    const ke = backEmf(pt);
    const omega = Math.max(0, this.omega);
    // The pack sags under the motor's current, which depends on the pack's voltage: solve the
    // loop for the motor current once, linear in it.
    const motorCurrent =
      (duty * source - ke * omega) / (pt.resistance + duty * duty * pt.packResistance);
    const packCurrent = Math.max(0, duty * motorCurrent);
    this.packVoltage = source - packCurrent * pt.packResistance;
    this.packCurrent = packCurrent;
    const settle = 1 - Math.exp(-dt / pt.polarizationTime);
    const slowSag = packCurrent * pt.polarizationResistance;
    this.polarization += (slowSag - this.polarization) * settle;

    const n = omega / (2 * Math.PI);
    const d = pt.propDiameter;
    this.advanceRatio = n > 1 ? axialSpeed / (n * d) : 0;
    let thrust: number;
    let propTorque: number;
    if (n > 1) {
      const [ct, cp] = coefficients(pt, this.advanceRatio);
      // d ** 4 and d ** 5 as Python's pow gives them for the Chupito's 5 in (test/sim-wing).
      thrust = ct * rho * n * n * (d * d * d * d);
      propTorque = (cp * rho * n * n * (d * d * d * d * d)) / (2 * Math.PI);
    } else {
      // Stopped, or nearly: the air turns it, if it flows hard enough; a stopped prop drags.
      thrust = -0.5 * rho * discArea(pt) * 0.06 * axialSpeed * Math.abs(axialSpeed);
      propTorque = 0;
    }
    let motorTorque = ke * (motorCurrent - copysign(pt.noLoadCurrent, motorCurrent));
    if (omega <= 0 && motorTorque < 0) motorTorque = 0;
    this.omega = Math.max(0, omega + ((motorTorque - propTorque) / pt.rotorInertia) * dt);
    this.thrust = thrust;
    this.torque = pt.torqueSign * motorTorque;
    this.motorCurrent = motorCurrent;
    this.propTorque = propTorque;
    this.usedMah += (packCurrent * dt) / 3.6;
  }
}

/** The side force (body y, z; N) on the spinning prop from the air crossing its disc at
 * (`acrossY`, `acrossZ`) m/s, the air coming at it axially at `axial`: the induced flow takes
 * the crossing air's momentum with it, and the blades meeting the flow at an angle push it
 * aside. */
export function momentumDrag(
  pt: PowerTrain,
  state: PowerTrainState,
  axial: number,
  acrossY: number,
  acrossZ: number,
  rho: number,
): [number, number] {
  if (state.omega < 2 * Math.PI) return [0, 0];
  const area = discArea(pt);
  const v = Math.max(0, axial);
  const thrust = Math.max(0, state.thrust);
  const induced = -v / 2 + Math.sqrt((v * v) / 4 + thrust / (2 * rho * area));
  const k = rho * area * (pt.momentumDrag * induced + pt.normalForce * v);
  return [-k * acrossY, -k * acrossZ];
}
