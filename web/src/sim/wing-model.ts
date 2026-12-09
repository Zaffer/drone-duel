// The wing's flight model (wing/, a port of drone_duels.physics.wing held to it by
// test/sim-wing.test.ts) as INAV's wing meets it (inav-wing.ts's WingModel), with what the
// server's WingBackend puts round it: the place's weather (weather.ts, as physics.core.weather,
// over the airframe's span) and the map's ground under the wing (wing/ground.ts's MapGround, as
// the page reports it).

import type { SimField } from "./inav.ts";
import type { WingModel } from "./inav-wing.ts";
import { Weather, type Wind } from "./weather.ts";
import type { Airframe } from "./wing/aircraft.ts";
import { CHUPITO, REFERENCE } from "./wing/airframe.ts";
import { MapGround } from "./wing/ground.ts";
import { WingSim } from "./wing/xplane.ts";

/** The wing airframes by the name a vehicle's physics gives (physics.wing.backend.AIRFRAMES). */
const AIRFRAMES: Record<string, { frame: Airframe; span: number }> = {
  chupito: { frame: CHUPITO, span: REFERENCE.span },
};

/** The wing `airframe` in the hand at `origin` (lat, lon, the ground's m above sea level),
 * facing `headingDeg`, in `wind`. */
export function wingModel(
  airframe: string,
  origin: readonly [number, number, number],
  headingDeg: number,
  wind: Partial<Wind>,
): WingModel {
  const found = AIRFRAMES[airframe];
  if (!found) throw new Error(`no wing airframe ${airframe}`);
  const weather = new Weather(wind, found.span);
  const ground = new MapGround(origin);
  const sim = new WingSim(origin, {
    airframe: found.frame,
    headingDeg,
    air: weather,
    ground: (lat, lon) => ground.at(lat, lon),
  });
  return {
    get phase() {
      return sim.aircraft.phase;
    },
    readings: (sticks) => sim.datarefs(sticks) as Record<SimField, number>,
    outputs: (out) => sim.output(out.throttle, ...out.yokes),
    step: () => sim.step(1),
    throw: () => sim.throw(),
    reset: () => sim.reset(),
    // The page says the ground's height under the wing as it is now.
    setGround: (alt) => {
      const [lat, lon] = sim.position();
      ground.report(lat, lon, alt);
    },
    setWind: (w, gustNow) => weather.update(w, gustNow),
    pose: (out) => {
      sim.pose(out);
      return true;
    },
    startClock: () => {
      sim.time = 0;
    },
  };
}
