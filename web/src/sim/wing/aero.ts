// Reference geometry and air data: drone_duels.physics.wing.aero, what the strips (strips.ts)
// are measured against.

import { norm, type Vec } from "./rigidbody.ts";

/** The reference wing: span and area, m and m². */
export interface Geometry {
  span: number;
  area: number;
}

export const aspectRatio = (g: Geometry): number => (g.span * g.span) / g.area;

export interface AirData {
  airspeed: number;
  alpha: number;
  beta: number;
  dynamicPressure: number;
}

export const STILL_AIR: Readonly<AirData> = { airspeed: 0, alpha: 0, beta: 0, dynamicPressure: 0 };

/** Airspeed, angle of attack and sideslip of body-frame air-relative velocity `v`. */
export function airData(v: Readonly<Vec>, rho: number): AirData {
  const speed = norm(v);
  if (speed < 1e-6) return { ...STILL_AIR };
  return {
    airspeed: speed,
    alpha: Math.atan2(v[2], v[0]),
    beta: Math.asin(Math.max(-1, Math.min(1, v[1] / speed))),
    dynamicPressure: 0.5 * rho * speed * speed,
  };
}
