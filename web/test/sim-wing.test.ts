// The page's wing (src/sim/wing/, behind its X-Plane layer) against the game's own
// (drone_duels.physics.wing behind bridges.xplane.XPlaneServer): the reference flight Python flew
// (fixtures/wing-flight.json, drone_duels.webdata_wing), flown again here tick for tick on the
// same INAV outputs: in the hand while INAV starts, throttle up, the throw, a climb, rolls and
// pitches each way, a stall at full up elevon and its recovery, the motor off, down onto the
// ground and sliding to rest, and back in the hand. In a steady wind, over sloping ground.
//
// How close, measured (bun 1.4 on Linux, whose JavaScriptCore calls glibc's sin, cos, exp,
// atan2... as CPython does): bit for bit until the stall (10.4 s); from there the last bits
// differ, never more than 2.8e-12 m in position, 2.1e-13 m/s, 7e-15 in the quaternion, 1.7e-13
// rad/s, through the stall and the landing alike. The one cause: Python's downwash taper,
// math.cos(α) ** 2, is glibc's pow, which is a hair off cos(α) * cos(α) about once in a thousand
// (with glibc's pow there, through bun:ffi, the whole flight agrees to the bit). The tolerances
// below are about a thousand times what was measured, so a libm of another make (V8's own, in
// Chrome; macOS's) shows as a failure only if it does more than nudge the last bits.

import { describe, expect, test } from "bun:test";
import { Weather } from "../src/sim/weather.ts";
import { type Air, Aircraft } from "../src/sim/wing/aircraft.ts";
import { CHUPITO, POWER_TRAIN, WING } from "../src/sim/wing/airframe.ts";
import { MapGround } from "../src/sim/wing/ground.ts";
import { discArea } from "../src/sim/wing/propulsion.ts";
import { DEG, hypot, pyMod, pySum } from "../src/sim/wing/pyfloat.ts";
import { DATAREFS, type Readings, WingSim } from "../src/sim/wing/xplane.ts";
import flight from "./fixtures/wing-flight.json";

type V = [number, number, number];
const origin = flight.origin as V;
const [north, west] = flight.ground_slope as [number, number];
/** webdata_wing.ground_alt. */
const groundAlt = (lat: number, lon: number): number =>
  origin[2] + north * (lat - origin[0]) - west * (lon - origin[1]);

/** NED down to the ground, m, for flights that are not to meet it. */
const HIGH = 1000;

const newSim = (): WingSim =>
  new WingSim(origin, {
    headingDeg: flight.heading_deg,
    wind: flight.wind as V,
    ground: groundAlt,
  });

/** The worst difference of each quantity, and where. */
class Worst {
  readonly worst = new Map<string, { diff: number; tick: number }>();

  see(what: string, got: ArrayLike<number>, want: readonly number[], tick: number): void {
    expect(got.length, what).toBe(want.length);
    for (let i = 0; i < want.length; i++) {
      const diff = Math.abs(got[i]! - want[i]!);
      const was = this.worst.get(what);
      if (!was || diff > was.diff) this.worst.set(what, { diff, tick });
    }
  }

  within(what: string, tol: number): void {
    const w = this.worst.get(what)!;
    if (w.diff > tol) throw new Error(`${what}: off by ${w.diff} at tick ${w.tick} (> ${tol})`);
  }
}

describe("the page's wing", () => {
  test("derives the Chupito's strips and vortex lattice as Python does, to the bit", () => {
    const af = flight.airframe;
    expect(WING.strips.length).toBe(af.strips.length);
    af.strips.forEach((s, i) => {
      const t = WING.strips[i]!;
      expect(t.quarterChord).toEqual(s.quarter_chord as V);
      expect(t.forward).toEqual(s.forward as V);
      expect(t.up).toEqual(s.up as V);
      expect([t.chord, t.width, t.elevon, t.elevonFraction]).toEqual([
        s.chord,
        s.width,
        s.elevon,
        s.elevon_fraction,
      ]);
      expect([t.section.flapLift, t.section.flapMoment]).toEqual([s.flap_lift, s.flap_moment]);
    });
    expect(WING.loading).toEqual(af.loading);
    expect([WING.bodyCd, WING.bodyVolume, discArea(POWER_TRAIN)]).toEqual([
      af.body_cd,
      af.body_volume,
      af.disc_area,
    ]);
  });

  test("flies Python's reference flight, through INAV's outputs and readings", () => {
    const sim = newSim();
    expect(sim.rate).toBe(flight.rate);
    expect(DATAREFS.map(([name]) => name)).toEqual(flight.datarefs);
    const events = new Map(flight.events.map(([t, e]) => [t as number, e as string]));
    const radio = new Map(flight.sticks.map(([t, s]) => [t as number, s as number[] | null]));
    let sticks: number[] | null = null;
    const worst = new Worst();
    const phases: string[] = [];
    const readings = {} as Readings;
    let tick = 0;
    let at = 0;
    for (const [count, throttle, s0, s1, s2] of flight.ticks as number[][]) {
      for (let i = 0; i < count!; i++) {
        const event = events.get(tick);
        if (event === "throw") sim.throw();
        else if (event === "reset") sim.reset();
        if (radio.has(tick)) sticks = radio.get(tick)!;
        sim.output(throttle!, s0! / 500, s1! / 500, s2! / 500);
        sim.tick();
        tick++;
        const want = flight.samples[at];
        if (!want || want.tick !== tick) continue;
        at++;
        const ac = sim.aircraft;
        const b = ac.body;
        const p = ac.power;
        expect(ac.phase, `tick ${tick}`).toBe(want.phase as typeof ac.phase);
        if (phases[phases.length - 1] !== ac.phase) phases.push(ac.phase);
        expect(sim.time).toBeCloseTo(want.time, 12);
        worst.see("position", b.position, want.position, tick);
        worst.see("velocity", b.velocity, want.velocity, tick);
        worst.see("attitude", b.attitude, want.attitude, tick);
        worst.see("rates", b.rates, want.rates, tick);
        worst.see("elevons", ac.elevons, want.elevons, tick);
        worst.see("specific force", ac.specificForce, want.specific_force, tick);
        const air = ac.airData;
        worst.see("air", [air.airspeed, air.alpha, air.beta, air.dynamicPressure], want.air, tick);
        worst.see(
          "power",
          [p.omega, p.thrust, p.torque, p.packVoltage, p.packCurrent, p.polarization, p.usedMah],
          want.power,
          tick,
        );
        worst.see("attached", ac.flow.attached, want.attached, tick);
        worst.see("impact", ac.impact, want.impact, tick);
        sim.readings(sticks, readings);
        DATAREFS.forEach(([, field], k) => {
          worst.see(field, [readings[field]], [want.readings[k] as number], tick);
        });
      }
    }
    expect(at).toBe(flight.samples.length);
    expect(phases).toEqual(["hand", "throw", "flying", "landed", "hand"]);
    const summary = [...worst.worst].map(([k, w]) => `${k} ${w.diff.toExponential(1)}`);
    console.log(`the wing against Python, worst: ${summary.join(", ")}`);
    worst.within("position", 1e-9);
    worst.within("velocity", 1e-10);
    worst.within("attitude", 1e-11);
    worst.within("rates", 1e-10);
    worst.within("elevons", 1e-12);
    worst.within("specific force", 1e-9);
    worst.within("air", 1e-9);
    worst.within("power", 1e-9);
    worst.within("attached", 1e-10);
    worst.within("impact", 1e-9);
    for (const [, field] of DATAREFS) {
      // Degrees of latitude and longitude: 1e-13 is about 10 nm.
      worst.within(field, field === "latitude" || field === "longitude" ? 1e-13 : 1e-8);
    }
  });

  test("takes the page's weather as its air: still air flies as no wind at all", () => {
    const calm = new Weather({ speed_ms: 0 }, CHUPITO.wing.reference.span, () => 0.5);
    const air: Air = calm;
    const a = new Aircraft(CHUPITO, 1.0, [0, 0, 0], air);
    const b = new Aircraft(CHUPITO, 1.0);
    const controls = { throttle: 0.7, left: -0.1, right: -0.1 };
    a.throw();
    b.throw();
    for (let i = 0; i < 2000; i++) {
      a.step(controls, 0.001, HIGH);
      b.step(controls, 0.001, HIGH);
    }
    expect(a.phase).toBe("flying");
    expect(a.body.position).toEqual(b.body.position);
    expect(a.body.attitude).toEqual(b.body.attitude);
  });

  test("a reset puts it back in the hand at the pad, over the ground there", () => {
    const sim = newSim();
    sim.output(0.7, 0.1, -0.1, 0);
    sim.throw();
    for (let i = 0; i < 100; i++) sim.tick();
    expect(sim.aircraft.phase).toBe("flying");
    sim.reset();
    expect(sim.aircraft.phase).toBe("hand");
    const r = sim.readings(null);
    expect(r.y_agl).toBeCloseTo(CHUPITO.launch.height, 12);
    expect(r.latitude).toBe(origin[0]);
    expect(r.theta).toBeCloseTo(20, 12);
    expect(r.has_joystick).toBe(0);
    expect(sim.sticks).toEqual([]);
  });

  test("the map's ground: the latest report near, the start's at the start, else the last", () => {
    const g = new MapGround([43.6, -79.4, 77]);
    expect(g.at(43.7, -79.4)).toBe(77);
    g.report(43.6, -79.4, 80);
    g.report(43.61, -79.4, 90);
    expect(g.at(43.61, -79.40001)).toBe(90);
    expect(g.at(43.6, -79.4)).toBe(80);
    expect(g.at(43.7, -79.4)).toBe(90);
    for (let i = 0; i < 70; i++) g.report(43.65, -79.4, 100 + i);
    expect(g.reports.length).toBe(MapGround.KEPT);
    expect(g.at(43.6, -79.4)).toBe(80);
  });

  test("its steps cost microseconds: 1 kHz in real time beside INAV and the quad", () => {
    const ac = new Aircraft(CHUPITO, 0);
    ac.throw();
    // Flown level by a stand-in for INAV's ANGLE mode (webdata_wing's), in deg and deg/s.
    const controls = { throttle: 0.5, left: 0, right: 0 };
    const fly = (ms: number): void => {
      for (let i = 0; i < ms; i++) {
        const [roll, pitch] = ac.euler;
        const [p, q] = ac.body.rates;
        const bank = 0.025 * -roll * DEG - 0.0025 * p * DEG;
        const up = 0.08 + 0.03 * (4 - pitch * DEG) - 0.003 * q * DEG;
        controls.left = Math.max(-1, Math.min(1, bank - up));
        controls.right = Math.max(-1, Math.min(1, -bank - up));
        ac.step(controls, 0.001, HIGH);
      }
    };
    fly(5000); // thrown, and warmed up
    const seconds = 20;
    const t0 = performance.now();
    fly(seconds * 1000);
    const ms = (performance.now() - t0) / seconds;
    console.log(`the wing: ${ms.toFixed(2)} ms a simulated second (${ms.toFixed(2)} µs a step)`);
    expect(ac.phase).toBe("flying");
    expect(ms).toBeLessThan(30);
  });
});

test("Python's float arithmetic where JavaScript's differs", () => {
  expect(pyMod(-1, 360)).toBe(359);
  expect(pyMod(-0.5, 2 * Math.PI)).toBe(2 * Math.PI - 0.5);
  expect(Object.is(pyMod(-360, 360), 0)).toBe(true);
  expect(pySum([0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1])).toBe(1);
  expect(pySum([1e100, 1, -1e100])).toBe(1);
  // math.hypot, correctly rounded: where Math.hypot differs in the last bit.
  expect(hypot(3, 4)).toBe(5);
  expect(hypot(2.0719258233207247, 2.8996929369515865)).toBe(3.563859669789227);
  expect(Math.hypot(2.0719258233207247, 2.8996929369515865)).not.toBe(3.563859669789227);
});
