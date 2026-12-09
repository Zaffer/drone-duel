// The wing's rigid body: drone_duels.physics.core.rigidbody, line for line (the same frames as
// ../frames.ts: NED world from the launch point, FRD body, attitude a unit quaternion (w, x, y,
// z) turning body vectors into world ones, rates p, q, r body-frame rad/s). Its own copy, so the
// wing imports only its own directory; and every sum in Python's order, so the bits agree.

import { pySum } from "./pyfloat.ts";

export type Vec = [number, number, number];
export type Quat = [number, number, number, number];

export const add = (a: Readonly<Vec>, b: Readonly<Vec>): Vec => [
  a[0] + b[0],
  a[1] + b[1],
  a[2] + b[2],
];

export const sub = (a: Readonly<Vec>, b: Readonly<Vec>): Vec => [
  a[0] - b[0],
  a[1] - b[1],
  a[2] - b[2],
];

export const scale = (a: Readonly<Vec>, k: number): Vec => [a[0] * k, a[1] * k, a[2] * k];

export const dot = (a: Readonly<Vec>, b: Readonly<Vec>): number =>
  a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

export const cross = (a: Readonly<Vec>, b: Readonly<Vec>): Vec => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

export const norm = (a: Readonly<Vec>): number =>
  Math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

/** Body vector `v` in the world. */
export function rotate(q: Readonly<Quat>, v: Readonly<Vec>): Vec {
  const [w, x, y, z] = q;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + y * tz - z * ty,
    v[1] + w * ty + z * tx - x * tz,
    v[2] + w * tz + x * ty - y * tx,
  ];
}

/** World vector `v` in the body. */
export function unrotate(q: Readonly<Quat>, v: Readonly<Vec>): Vec {
  return rotate([q[0], -q[1], -q[2], -q[3]], v);
}

/** Aerospace Z-Y-X Euler angles (rad) to a quaternion. */
export function fromEuler(roll: number, pitch: number, yaw: number): Quat {
  const cr = Math.cos(roll / 2);
  const sr = Math.sin(roll / 2);
  const cp = Math.cos(pitch / 2);
  const sp = Math.sin(pitch / 2);
  const cy = Math.cos(yaw / 2);
  const sy = Math.sin(yaw / 2);
  return [
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  ];
}

/** Roll, pitch, yaw (rad; yaw from north, clockwise) of a quaternion. */
export function toEuler(q: Readonly<Quat>): Vec {
  const [w, x, y, z] = q;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw];
}

/** `q` turned by body rates `rates` for `dt`, exactly for constant rates. */
export function integrateAttitude(q: Readonly<Quat>, rates: Readonly<Vec>, dt: number): Quat {
  const [p, qq, r] = rates;
  const angle = Math.sqrt(p * p + qq * qq + r * r) * dt;
  if (angle < 1e-12) return [q[0], q[1], q[2], q[3]];
  const k = Math.sin(angle / 2) / (angle / dt);
  const dw = Math.cos(angle / 2);
  const dx = p * k;
  const dy = qq * k;
  const dz = r * k;
  const [w, x, y, z] = q;
  const out: Quat = [
    w * dw - x * dx - y * dy - z * dz,
    w * dx + x * dw + y * dz - z * dy,
    w * dy - x * dz + y * dw + z * dx,
    w * dz + x * dy - y * dx + z * dw,
  ];
  const n = Math.sqrt(pySum([out[0] * out[0], out[1] * out[1], out[2] * out[2], out[3] * out[3]]));
  return [out[0] / n, out[1] / n, out[2] / n, out[3] / n];
}

/** Mass (kg) and inertia about the centre of mass (kg m², body axes; xz the only product). */
export interface Inertia {
  mass: number;
  ixx: number;
  iyy: number;
  izz: number;
  ixz: number;
}

/** Euler's equations with the xz product, body frame: the angular acceleration under `moment`. */
export function angularAcceleration(i: Inertia, moment: Readonly<Vec>, rates: Readonly<Vec>): Vec {
  const [p, q, r] = rates;
  const [roll, pitch, yaw] = moment;
  const { ixx, iyy, izz, ixz } = i;
  // The rigid body's own gyroscopic moments, then I^-1 for an inertia with only Ixz.
  const gl = roll - (q * r * (izz - iyy) - p * q * ixz);
  const gm = pitch - (r * p * (ixx - izz) + (p * p - r * r) * ixz);
  const gn = yaw - (p * q * (iyy - ixx) + q * r * ixz);
  const det = ixx * izz - ixz * ixz;
  return [(izz * gl + ixz * gn) / det, gm / iyy, (ixz * gl + ixx * gn) / det];
}

export class BodyState {
  position: Vec = [0, 0, 0];
  velocity: Vec = [0, 0, 0];
  attitude: Quat = [1, 0, 0, 0];
  rates: Vec = [0, 0, 0];

  /** Advance by `dt` under body-frame `force` and `moment` (gravity aside), semi-implicitly:
   * the new velocities move the body. */
  step(
    inertia: Inertia,
    force: Readonly<Vec>,
    moment: Readonly<Vec>,
    gravity: number,
    dt: number,
  ): void {
    const accel = add(scale(rotate(this.attitude, force), 1 / inertia.mass), [0, 0, gravity]);
    this.velocity = add(this.velocity, scale(accel, dt));
    this.position = add(this.position, scale(this.velocity, dt));
    const alpha = angularAcceleration(inertia, moment, this.rates);
    this.rates = add(this.rates, scale(alpha, dt));
    this.attitude = integrateAttitude(this.attitude, this.rates, dt);
  }
}
