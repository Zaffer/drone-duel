// The whole wing, in the hand, thrown, flying, and back on the ground:
// drone_duels.physics.wing.aircraft, line for line.
//
// `Aircraft.step` advances it by one physics step under `Controls`: the throttle and each
// elevon's servo, as the flight controller drives them. Between steps it keeps what an IMU, a
// pitot and a GPS would read (specific force, rates, airspeed, position) for the flight
// controller, and the forces and moments that moved it, by where they came from.
//
// The air: a steady `wind`, or an `air` that steps (../weather.ts's Weather fits: a wing's
// `rates`, the turbulence's rotation, it doesn't give, so the rotation is left out with it).
//
// Left out: Python's `detail` (Forces.loads, the strips' loads for the 3D viewer's overlay).

import { type AirData, airData, STILL_AIR } from "./aero.ts";
import { momentumDrag, type PowerTrain, PowerTrainState } from "./propulsion.ts";
import { hypot } from "./pyfloat.ts";
import {
  add,
  BodyState,
  cross,
  fromEuler,
  type Inertia,
  type Quat,
  scale,
  sub,
  toEuler,
  unrotate,
  type Vec,
} from "./rigidbody.ts";
import { Flow, forcesAndMoments, type Wing } from "./strips.ts";

export const STANDARD_GRAVITY = 9.80665;
export const SEA_LEVEL_DENSITY = 1.225;
/** How fast an elevon servo moves, rad/s (EST: a typical 0.1 s per 60 degrees). */
export const SERVO_RATE = 600 * (Math.PI / 180);
/** The belly's height below the centre of mass, m: where the wing touches the ground (EST). */
export const BELLY = 0.04;
/** Found this far, m, below the ground in one step, the wing has flown into something that
 * rose in its way, not come down onto it (EST). */
export const OBSTACLE = 0.3;

export type Phase = "hand" | "throw" | "flying" | "landed" | "crashed";

export interface Launch {
  /** Above the ground, m. */
  height: number;
  /** At release, m/s. */
  speed: number;
  /** The throw's path above the horizon, rad. */
  climb: number;
  /** The nose above the horizon, in the hand and at release, rad. */
  pitch: number;
  /** Of the arm's swing, s. */
  duration: number;
}

export interface GroundContact {
  /** Coming down slower than this, m/s, is a landing. */
  landingDescent: number;
  landingBank: number;
  /** Along the ground, m/s. */
  landingSpeed: number;
  friction: number;
}

export interface Airframe {
  wing: Wing;
  inertia: Inertia;
  powerTrain: PowerTrain;
  /** Each elevon's deflection at full servo travel, rad. */
  elevonMax: number;
  launch: Launch;
  ground: GroundContact;
}

/** One step's forces (N) and moments (N m, about the centre of mass), body frame, by where they
 * come from; gravity aside. Nothing but in flight. */
export interface Forces {
  /** The strips' and the pod's. */
  aero: Vec;
  aeroMoment: Vec;
  /** Its thrust, and the air crossing its disc. */
  prop: Vec;
  /** The prop's force off the centre of mass, and the motor's reaction. */
  propMoment: Vec;
  /** The spinning rotor's. */
  gyroscopic: Vec;
}

const still = (): Forces => ({
  aero: [0, 0, 0],
  aeroMoment: [0, 0, 0],
  prop: [0, 0, 0],
  propMoment: [0, 0, 0],
  gyroscopic: [0, 0, 0],
});

export interface Controls {
  /** 0..1. */
  throttle: number;
  /** Each elevon's servo, -1..1 of full travel, trailing edge down positive. */
  left: number;
  right: number;
}

/** The air the wing flies through, stepped with it: ../weather.ts's Weather is one. */
export interface Air {
  /** NED, m/s, at the wing, once stepped. */
  readonly wind: Readonly<Vec>;
  /** The turbulence's rotation, body frame, rad/s (none: still). */
  readonly rates?: Readonly<Vec>;
  step(dt: number, height: number, airspeed: number, attitude: Readonly<Quat>): void;
}

export class Aircraft {
  /** Faces this way in the hand, rad from north, clockwise. */
  heading: number;
  /** NED, m/s: steady, or the `air`'s where the wing is. */
  wind: Vec;
  /** The wind's shear, turbulence and gusts (null: just `wind`). */
  air: Air | null;
  rho = SEA_LEVEL_DENSITY;
  gravity = STANDARD_GRAVITY;
  body = new BodyState();
  power = new PowerTrainState();
  /** Each strip's flow, separating and reattaching. */
  flow = new Flow();
  phase: Phase = "hand";
  /** Where the elevons are, rad, trailing edge down positive. */
  elevons: [number, number] = [0, 0];
  /** Where the flight controller has sent them, rad: the servos follow at their own speed. */
  servos: [number, number] = [0, 0];
  forces: Forces = still();
  /** What an accelerometer at the centre of mass reads, body frame, m/s². */
  specificForce: Vec = [0, 0, 0];
  airData: AirData = { ...STILL_AIR };
  /** Descent and ground speed, m/s, when it last came down. */
  impact: [number, number] = [0, 0];
  private throwT = 0;

  constructor(
    readonly airframe: Airframe,
    heading = 0,
    wind: Readonly<Vec> = [0, 0, 0],
    air: Air | null = null,
  ) {
    this.heading = heading;
    this.wind = [wind[0], wind[1], wind[2]];
    this.air = air;
    this.reset(heading);
  }

  /** Back in the hand, facing `heading` (or as before), over the ground at NED down
   * `groundDown`, at `at` (north, east; or where it is). */
  reset(heading: number | null = null, groundDown = 0, at: [number, number] | null = null): void {
    if (heading !== null) this.heading = heading;
    const [north, east] = at ?? [this.body.position[0], this.body.position[1]];
    const launch = this.airframe.launch;
    this.body = new BodyState();
    this.body.position = [north, east, groundDown - launch.height];
    this.body.attitude = fromEuler(0, launch.pitch, this.heading);
    this.phase = "hand";
    this.elevons = [0, 0];
    this.flow.forget();
    this.held();
  }

  throw(): void {
    if (this.phase === "hand") {
      this.phase = "throw";
      this.throwT = 0;
    }
  }

  /** Roll, pitch, yaw, rad. */
  get euler(): Vec {
    return toEuler(this.body.attitude);
  }

  /** Advance by `dt` s. `groundDown`: the ground under the wing, NED down, m. */
  step(controls: Controls, dt: number, groundDown = 0): void {
    const af = this.airframe;
    this.moveElevons(controls, dt);
    const height = groundDown - this.body.position[2];
    if (this.air !== null) {
      this.air.step(dt, height, this.airData.airspeed, this.body.attitude);
      const w = this.air.wind;
      this.wind = [w[0], w[1], w[2]];
    }
    const vAirBody = unrotate(this.body.attitude, sub(this.body.velocity, this.wind));
    const vProp = add(vAirBody, cross(this.body.rates, af.powerTrain.propPosition));
    this.power.step(af.powerTrain, controls.throttle, vProp[0], this.rho, dt);
    if (this.phase !== "flying") this.forces = still();
    switch (this.phase) {
      case "hand":
        this.held();
        break;
      case "throw":
        this.swing(dt);
        break;
      case "flying": {
        this.fly(dt, vAirBody, height);
        const depth = this.body.position[2] - (groundDown - BELLY);
        if (depth >= 0) this.touchDown(groundDown, depth > OBSTACLE);
        break;
      }
      case "landed":
        this.slide(dt, groundDown);
        break;
      default:
        this.body.velocity = [0, 0, 0];
        this.body.rates = [0, 0, 0];
        this.held();
    }
  }

  private moveElevons(controls: Controls, dt: number): void {
    const travel = SERVO_RATE * dt;
    const full = this.airframe.elevonMax;
    this.servos = [controls.left * full, controls.right * full];
    const toward = (now: number, servo: number): number =>
      now + Math.max(-travel, Math.min(travel, servo - now));
    this.elevons = [
      toward(this.elevons[0], this.servos[0]),
      toward(this.elevons[1], this.servos[1]),
    ];
  }

  /** Still: the accelerometer reads the ground's or hand's push against gravity. */
  private held(): void {
    this.specificForce = unrotate(this.body.attitude, [0, 0, -this.gravity]);
    this.airData = airData(
      unrotate(this.body.attitude, sub(this.body.velocity, this.wind)),
      this.rho,
    );
  }

  /** The throw: the arm accelerates it along the throw's path, nose held, until release. */
  private swing(dt: number): void {
    const launch = this.airframe.launch;
    const path: Vec = [
      Math.cos(launch.climb) * Math.cos(this.heading),
      Math.cos(launch.climb) * Math.sin(this.heading),
      -Math.sin(launch.climb),
    ];
    const accel = launch.speed / launch.duration;
    this.throwT += dt;
    const b = this.body;
    b.velocity = add(b.velocity, scale(path, accel * dt));
    b.position = add(b.position, scale(b.velocity, dt));
    this.specificForce = unrotate(b.attitude, sub(scale(path, accel), [0, 0, this.gravity]));
    this.airData = airData(unrotate(b.attitude, sub(b.velocity, this.wind)), this.rho);
    if (this.throwT >= launch.duration) {
      b.velocity = scale(path, launch.speed);
      this.phase = "flying";
    }
  }

  private fly(dt: number, vAirBody: Vec, height: number): void {
    const af = this.airframe;
    const b = this.body;
    // Through the air: the turbulence turns with it.
    const turning = this.air?.rates;
    const rates = turning ? sub(b.rates, turning) : b.rates;
    const up = unrotate(b.attitude, [0, 0, -1]);
    const aero = forcesAndMoments(
      af.wing,
      vAirBody,
      rates,
      this.elevons,
      this.rho,
      this.flow,
      dt,
      height,
      up,
    );
    this.airData = aero.air;
    const pt = af.powerTrain;
    const vProp = add(vAirBody, cross(rates, pt.propPosition));
    const [side, normal] = momentumDrag(pt, this.power, vProp[0], vProp[1], vProp[2], this.rho);
    const propForce: Vec = [this.power.thrust, side, normal];
    const propMoment = add(cross(pt.propPosition, propForce), [this.power.torque, 0, 0]);
    // The spinning rotor's gyroscopic moment, -ω × H: pitching yaws it, yawing pitches it.
    const spin = -pt.torqueSign * pt.rotorInertia * this.power.omega;
    const [, q, r] = b.rates;
    const gyroscopic: Vec = [0, -r * spin, q * spin];
    this.forces = {
      aero: aero.force,
      aeroMoment: aero.moment,
      prop: propForce,
      propMoment,
      gyroscopic,
    };
    const force = add(aero.force, propForce);
    const moment = add(add(aero.moment, propMoment), gyroscopic);
    this.specificForce = scale(force, 1 / af.inertia.mass);
    b.step(af.inertia, force, moment, this.gravity, dt);
  }

  /** On the ground; `struck`, into something that rose above it (a roof, a tree): a crash
   * however gently it was coming down. */
  private touchDown(groundDown: number, struck = false): void {
    const g = this.airframe.ground;
    const b = this.body;
    const descent = b.velocity[2];
    const speed = hypot(b.velocity[0], b.velocity[1]);
    const [roll, , yaw] = this.euler;
    this.impact = [descent, speed];
    const gentle =
      !struck &&
      descent <= g.landingDescent &&
      Math.abs(roll) <= g.landingBank &&
      speed <= g.landingSpeed;
    this.phase = gentle ? "landed" : "crashed";
    b.position = [b.position[0], b.position[1], groundDown - BELLY];
    b.velocity = gentle ? [b.velocity[0], b.velocity[1], 0] : [0, 0, 0];
    b.rates = [0, 0, 0];
    if (gentle) b.attitude = fromEuler(0, 0, yaw);
    this.held();
  }

  /** On its belly: friction stops it. */
  private slide(dt: number, groundDown: number): void {
    const b = this.body;
    const [vn, ve] = b.velocity;
    const speed = hypot(vn, ve);
    const decel = Math.min(this.airframe.ground.friction * this.gravity, speed / dt);
    const along: Vec = speed > 1e-6 ? [vn / speed, ve / speed, 0] : [0, 0, 0];
    b.velocity = sub([vn, ve, 0], scale(along, decel * dt));
    b.position = [
      b.position[0] + b.velocity[0] * dt,
      b.position[1] + b.velocity[1] * dt,
      groundDown - BELLY,
    ];
    this.held();
    this.specificForce = sub(this.specificForce, unrotate(b.attitude, scale(along, decel)));
  }
}
