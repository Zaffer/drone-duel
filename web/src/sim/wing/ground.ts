// The ground under the wing as the page's map has it, its 3D tiles' roofs and trees too:
// drone_duels.physics.wing.ground.MapGround, line for line. The page reports the ground where
// the wing is about to be, a little ahead, so a report is late by the time the wing gets there.
// The ground at a place is the latest report within NEAR_M of it, or else the latest of all; at
// the start, the start's. Flat at the origin's height until a page reports.

import { hypot, RAD } from "./pyfloat.ts";

export const EARTH_RADIUS = 6378137.0;

export class MapGround {
  static readonly NEAR_M = 4.0;
  static readonly KEPT = 64;
  /** Latitude, longitude, the ground's m above sea level: the latest last. */
  readonly reports: [number, number, number][] = [];
  home: number | null = null;

  /** `origin`: the start pad, latitude, longitude, m above sea level. */
  constructor(readonly origin: readonly [number, number, number]) {}

  report(lat: number, lon: number, alt: number): void {
    this.reports.push([lat, lon, alt]);
    if (this.reports.length > MapGround.KEPT) this.reports.shift();
    if (metres(lat, lon, this.origin[0], this.origin[1]) < MapGround.NEAR_M) this.home = alt;
  }

  /** The ground's height above sea level at `lat`, `lon`. */
  at(lat: number, lon: number): number {
    for (let i = this.reports.length - 1; i >= 0; i--) {
      const [rLat, rLon, alt] = this.reports[i]!;
      if (metres(lat, lon, rLat, rLon) < MapGround.NEAR_M) return alt;
    }
    if (this.home !== null && metres(lat, lon, this.origin[0], this.origin[1]) < MapGround.NEAR_M) {
      return this.home;
    }
    const last = this.reports[this.reports.length - 1];
    return last ? last[2] : this.origin[2];
  }
}

function metres(lat0: number, lon0: number, lat1: number, lon1: number): number {
  const north = (lat1 - lat0) * RAD * EARTH_RADIUS;
  const east = (lon1 - lon0) * RAD * EARTH_RADIUS * Math.cos(lat0 * RAD);
  return hypot(north, east);
}
