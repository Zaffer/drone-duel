// The wing as strips, each flying in its own air: drone_duels.physics.wing.strips, line for line.
// Its docstring has the model and its sources; in short: Selig's full-envelope strip method
// (each strip meets the air at its own 3/4 chord, v + ω × r, and finds its own angle of attack,
// stall and elevon), less the downwash a Weissinger vortex lattice of the planform gives each
// strip (solved once, `liftingLine`, a matrix), tapered to nothing broadside on; section data
// over ±180° (attached flow, the elevon as a plain flap, a flat plate past the stall, a weak
// reversed aerofoil), blended by sigmoids; the fin a strip of its own; the pod's drag and Munk
// moment; Goman and Khrabrov's lagging separation with hysteresis (`Flow`); McCormick's ground
// effect strip by strip.
//
// Left out: Python's `Loads` (each strip's load, for the 3D viewer's overlay, which the web
// version doesn't have): it changes nothing of the flight.
//
// One difference from Python is kept: its downwash taper, math.cos(α) ** 2, is glibc's pow,
// here cos(α) * cos(α), which is the correctly rounded square; they differ in the last bit about
// once in a thousand. test/sim-wing.test.ts measures what that does to a flight.

import { type AirData, airData, type Geometry } from "./aero.ts";
import { hypot, pyMod } from "./pyfloat.ts";
import { cross, type Vec } from "./rigidbody.ts";

/** Trailing edge first, the section holds attached flow only this far either side of 180°. */
export const REVERSED_STALL = 8 * (Math.PI / 180);
/** The most a rising angle of attack can outrun the stall by, rad. */
export const DYNAMIC_STALL_MAX = 10 * (Math.PI / 180);
const TWO_PI = 2 * Math.PI;

/** A strip's aerofoil data, over the full ±180°. */
export interface Section {
  /** Per rad: the wing's own lift slope, so the downwash is accounted for (strip theory). */
  liftSlope: number;
  /** Angle of attack of zero lift, rad. */
  zeroLift: number;
  /** Pitching moment about the quarter chord in attached flow. */
  cm0: number;
  cd0: number;
  /** Attached flow up to here, rad, nose up. */
  alphaStall: number;
  /** And down to minus this, rad. */
  alphaStallNeg: number;
  /** The blend's steepness, 1/rad. */
  stallSharpness: number;
  /** Broadside drag coefficient, corrected to the wing's aspect ratio (Lindenburg). */
  cd90: number;
  /** The elevon's angle-of-attack effectiveness τ: dα per dδ. */
  flapLift: number;
  /** d cm (quarter chord) per dδ, rad: trailing edge down noses the section down. */
  flapMoment: number;
  /** The fraction of τ still at work once the flow is separated. */
  flapSeparated: number;
  /** The fraction of the flap's angle (τ δ) by which it brings the stall closer. */
  flapStall: number;
  /** Lift slope trailing edge first, per rad. */
  reverseSlope: number;
  /** 1 / (π e AR) for a surface outside the wing's vortex lattice (a fin). */
  inducedDrag: number;
  /** Once separated, the flow reattaches only this far below the stall angle, rad. */
  reattach: number;
  /** Goman and Khrabrov's τ1, in chord times: how slowly the flow settles. 0: at once. */
  separationLag: number;
  /** Goman and Khrabrov's τ2, likewise: how far a rising angle of attack outruns the stall. */
  separationDelay: number;
}

/** Python's Section defaults, for what a section leaves out. */
export const SECTION_DEFAULTS = {
  flapLift: 0,
  flapMoment: 0,
  flapSeparated: 0.3,
  flapStall: 0.35,
  reverseSlope: 1.5,
  inducedDrag: 0,
  reattach: 0,
  separationLag: 0,
  separationDelay: 0,
} as const;

/** A spanwise piece of a lifting surface, its directions in the body frame (FRD) from the
 * centre of mass. */
export interface Strip {
  /** Where its forces act, m. */
  quarterChord: Vec;
  /** Unit: along its chord, leading edge forward. */
  forward: Vec;
  /** Unit: its lift side, normal to the chord and the span. */
  up: Vec;
  chord: number;
  /** Spanwise, m. */
  width: number;
  section: Section;
  /** Which elevon it carries, 0 left, 1 right; -1 none. */
  elevon: number;
  /** How much of its width the elevon spans. */
  elevonFraction: number;
  /** Added to its section's stall angles, rad. */
  stallOffset: number;
  /** Its incidence over the wing's, rad: washout, nose down, is negative. */
  twist: number;
}

export const stripArea = (s: Strip): number => s.chord * s.width;

export function threeQuarterChord(s: Strip): Vec {
  const h = 0.5 * s.chord;
  return [
    s.quarterChord[0] - s.forward[0] * h,
    s.quarterChord[1] - s.forward[1] * h,
    s.quarterChord[2] - s.forward[2] * h,
  ];
}

/** Unit: about which its pitching moment noses it up (toward its up side). */
export const pitchAxis = (s: Strip): Vec => cross(s.forward, s.up);

/** The whole aircraft's aerodynamics: its strips, the pod's drag, how far the elevons twist the
 * foam wing. */
export interface Wing {
  reference: Geometry;
  strips: readonly Strip[];
  /** The pod's and everything else's drag, on the reference area, along the flow. */
  bodyCd: number;
  /** Dynamic pressure, Pa, at which the wing's twist under the elevons' load halves their
   * effect. 0: rigid. */
  flexPa: number;
  /** The pod's, m³, for its Munk moment. */
  bodyVolume: number;
  /** The pod's k2 - k1, from its fineness ratio. */
  bodyMunk: number;
  /** The vortex lattice's answer for the first `loading.length` strips: each strip's angle of
   * attack once the downwash is taken off, per radian of every strip's (liftingLine). */
  loading: readonly (readonly number[])[];
}

/** What each strip's flow remembers from one step to the next: the share of it attached, and
 * the angle of attack it last saw. Empty: settle afresh at the next step. */
export class Flow {
  attached: number[] = [];
  alpha: number[] = [];

  forget(): void {
    this.attached.length = 0;
    this.alpha.length = 0;
  }
}

function sigmoid(x: number): number {
  if (x > 40) return 1;
  if (x < -40) return 0;
  return 1 / (1 + Math.exp(-x));
}

/** The share of the section's flow attached once settled at angle of attack `alpha` (-π..π)
 * with the flap at `flap`; `separated`: coming from separated flow, which reattaches lower. */
export function attachment(
  sec: Section,
  alpha: number,
  flap: number,
  stallOffset = 0,
  separated = false,
): number {
  const m = sec.stallSharpness;
  if (Math.abs(alpha) <= Math.PI / 2) {
    const loading = alpha + sec.flapStall * sec.flapLift * flap;
    const lower = separated ? sec.reattach : 0;
    const up = sec.alphaStall + stallOffset - lower;
    const down = sec.alphaStallNeg + stallOffset - lower;
    return (1 - sigmoid(m * (loading - up))) * (1 - sigmoid(-m * (loading + down)));
  }
  const backwards = alpha - (alpha < 0 ? -Math.PI : Math.PI);
  return (
    (1 - sigmoid(m * (backwards - REVERSED_STALL))) *
    (1 - sigmoid(-m * (backwards + REVERSED_STALL)))
  );
}

/** Lift, drag and quarter-chord moment coefficients at angle of attack `alpha` (-π..π) with the
 * flap at `flap` (rad, trailing edge down +), and the attached-flow lift alone, for the induced
 * drag; into `out`. `attached`: the share of the flow attached. */
export function sectionCoefficients(
  sec: Section,
  alpha: number,
  flap: number,
  attached: number,
  out: Float64Array,
): void {
  const separated = 1 - attached;
  const sa = Math.sin(alpha);
  const ca = Math.cos(alpha);
  let clAtt: number;
  let cmAtt: number;
  let centre: number;
  if (Math.abs(alpha) <= Math.PI / 2) {
    const effective = alpha + sec.flapLift * flap;
    clAtt = sec.liftSlope * (effective - sec.zeroLift);
    cmAtt = sec.cm0 + sec.flapMoment * flap;
    centre = 0.25 + 0.25 * Math.abs(sa);
  } else {
    const backwards = alpha - (alpha < 0 ? -Math.PI : Math.PI);
    clAtt = sec.reverseSlope * backwards;
    cmAtt = -0.5 * clAtt; // its lift acts near the 3/4 chord, now the leading quarter
    centre = 0.75 - 0.25 * Math.abs(sa);
  }
  const normal = sec.cd90 * Math.sin(alpha + sec.flapSeparated * sec.flapLift * flap);
  out[0] = attached * clAtt + separated * normal * ca;
  out[1] = sec.cd0 + separated * normal * sa;
  out[2] = attached * cmAtt - separated * normal * (centre - 0.25);
  out[3] = attached * clAtt;
}

/** The elevons' effective deflections, rad, after the wing's twist under their load. */
export function elevonDeflections(
  wing: Wing,
  left: number,
  right: number,
  qbar: number,
): [number, number] {
  if (wing.flexPa <= 0) return [left, right];
  const k = 1 / (1 + qbar / wing.flexPa);
  return [left * k, right * k];
}

/** McCormick's: the share of the downwash left at `height` above the ground, m, strip by
 * strip. */
function groundEffect(height: number, span: number): number {
  const x = (16 * Math.max(0, height)) / span;
  return (x * x) / (1 + x * x);
}

/** A Wing's constants per strip, worked out once (Python works them out each step, the same
 * way, so to the same bits). */
interface Prepared {
  n: number;
  /** The vortex lattice's rows (its strips), and columns. */
  lattice: number;
  cols: number;
  /** Per strip: 3/4 chord, forward, up, quarter chord, pitch axis (3 each). */
  geom: Float64Array;
  area: Float64Array;
  loading: Float64Array;
  // Scratch, one per strip.
  u: Float64Array;
  w: Float64Array;
  alpha: Float64Array;
  flap: Float64Array;
  loaded: Float64Array;
  downwash: Float64Array;
  seen: Float64Array;
  coeffs: Float64Array;
}

const prepared = new WeakMap<Wing, Prepared>();

function prepare(wing: Wing): Prepared {
  let p = prepared.get(wing);
  if (p) return p;
  const n = wing.strips.length;
  const lattice = wing.loading.length;
  const cols = wing.loading[0]?.length ?? 0;
  const geom = new Float64Array(n * 15);
  const area = new Float64Array(n);
  wing.strips.forEach((s, i) => {
    geom.set(threeQuarterChord(s), i * 15);
    geom.set(s.forward, i * 15 + 3);
    geom.set(s.up, i * 15 + 6);
    geom.set(s.quarterChord, i * 15 + 9);
    geom.set(pitchAxis(s), i * 15 + 12);
    area[i] = stripArea(s);
  });
  const loading = new Float64Array(lattice * cols);
  wing.loading.forEach((row, i) => {
    loading.set(row, i * cols);
  });
  const f = () => new Float64Array(n);
  p = {
    n,
    lattice,
    cols,
    geom,
    area,
    loading,
    u: f(),
    w: f(),
    alpha: f(),
    flap: f(),
    loaded: f(),
    downwash: f(),
    seen: f(),
    coeffs: new Float64Array(4),
  };
  prepared.set(wing, p);
  return p;
}

/** What `forcesAndMoments` found: body-frame force (N) and moment (N m) about the centre of
 * mass, and the air data. */
export interface Aero {
  force: Vec;
  moment: Vec;
  air: AirData;
}

/** Body-frame aerodynamic force and moment about the centre of mass, the air's velocity being
 * `v` (the aircraft's through the air), its rotation `rates`; elevons in rad, trailing edge down
 * positive. `flow`: the strips' memory, from the step `dt` s ago (null or dt 0: none, the flow
 * settled). `height`, `up`: the centre of mass's height above flat ground, m, and the body-frame
 * unit vector up from it (height null: no ground near). */
export function forcesAndMoments(
  wing: Wing,
  v: Readonly<Vec>,
  rates: Readonly<Vec>,
  elevons: readonly [number, number],
  rho: number,
  flow: Flow | null = null,
  dt = 0,
  height: number | null = null,
  up: Readonly<Vec> = [0, 0, -1],
): Aero {
  const P = prepare(wing);
  const { n, geom, u: U, w: W, alpha: A, flap: F, loaded, downwash, seen } = P;
  const strips = wing.strips;
  const ad = airData(v, rho);
  const [d0, d1] = elevonDeflections(wing, elevons[0], elevons[1], ad.dynamicPressure);
  const [p, q, r] = rates;
  // Each strip's flow, angle of attack and flap.
  for (let i = 0; i < n; i++) {
    const s = strips[i]!;
    const g = i * 15;
    const rx = geom[g]!;
    const ry = geom[g + 1]!;
    const rz = geom[g + 2]!;
    const vx = v[0] + (q * rz - r * ry);
    const vy = v[1] + (r * rx - p * rz);
    const vz = v[2] + (p * ry - q * rx);
    const u = vx * geom[g + 3]! + vy * geom[g + 4]! + vz * geom[g + 5]!;
    const w = -(vx * geom[g + 6]! + vy * geom[g + 7]! + vz * geom[g + 8]!);
    const flap = s.elevon >= 0 ? (s.elevon === 0 ? d0 : d1) * s.elevonFraction : 0;
    const alpha = u * u + w * w > 1e-12 ? Math.atan2(w, u) + s.twist : 0;
    U[i] = u;
    W[i] = w;
    A[i] = pyMod(alpha + Math.PI, TWO_PI) - Math.PI;
    F[i] = flap;
    loaded[i] = A[i]! + s.section.flapLift * flap - s.section.zeroLift;
  }
  // The downwash: the vortex lattice, linear in the angles from zero lift, flap included;
  // tapered to nothing broadside on and beyond. (Python's sum(): Neumaier's.)
  const loading = P.loading;
  const span = wing.reference.span;
  for (let i = 0; i < n; i++) {
    downwash[i] = 0;
    if (i >= P.lattice) continue;
    const alpha = A[i]!;
    let taper = 0;
    if (Math.abs(alpha) < Math.PI / 2) {
      const c = Math.cos(alpha);
      taper = c * c;
    }
    let sum = 0;
    let comp = 0;
    const row = i * P.cols;
    for (let j = 0; j < P.cols; j++) {
      const x = loading[row + j]! * loaded[j]!;
      const t = sum + x;
      if (Math.abs(sum) >= Math.abs(x)) comp += sum - t + x;
      else comp += x - t + sum;
      sum = t;
    }
    if (comp !== 0 && Number.isFinite(comp)) sum += comp;
    let eps = taper * (loaded[i]! - sum);
    if (height !== null) {
      const g = i * 15 + 9;
      const above = height + (geom[g]! * up[0] + geom[g + 1]! * up[1] + geom[g + 2]! * up[2]);
      eps *= groundEffect(above, span);
    }
    downwash[i] = eps;
  }
  // What each strip's section sees.
  for (let i = 0; i < n; i++) {
    seen[i] = pyMod(A[i]! - downwash[i]! + Math.PI, TWO_PI) - Math.PI;
  }
  const memory = flow !== null && dt > 0 ? flow : null;
  if (memory !== null && memory.attached.length !== n) {
    memory.attached = strips.map((s, i) => attachment(s.section, seen[i]!, F[i]!, s.stallOffset));
    memory.alpha = Array.from(seen);
  }
  let fx = 0;
  let fy = 0;
  let fz = 0;
  let mx = 0;
  let my = 0;
  let mz = 0;
  const c = P.coeffs;
  for (let i = 0; i < n; i++) {
    const s = strips[i]!;
    const sec = s.section;
    const u = U[i]!;
    const w = W[i]!;
    const flap = F[i]!;
    const eps = downwash[i]!;
    const speed2 = u * u + w * w;
    const speed = Math.sqrt(speed2);
    let attached: number;
    if (memory === null) {
      attached = attachment(sec, seen[i]!, flap, s.stallOffset);
    } else {
      // Goman and Khrabrov (Python's _settle): the attached share relaxes toward the settled
      // one, at an angle of attack lagging the strip's own by its delay.
      const chordTime = s.chord / Math.max(speed, 0.5);
      const rate = (pyMod(seen[i]! - memory.alpha[i]! + Math.PI, TWO_PI) - Math.PI) / dt;
      const ahead = Math.max(
        -DYNAMIC_STALL_MAX,
        Math.min(DYNAMIC_STALL_MAX, sec.separationDelay * chordTime * rate),
      );
      const before = memory.attached[i]!;
      attached = attachment(sec, seen[i]! - ahead, flap, s.stallOffset, before < 0.5);
      const lag = sec.separationLag * chordTime;
      if (lag > 0) attached += (before - attached) * Math.exp(-dt / lag);
      memory.attached[i] = attached;
      memory.alpha[i] = seen[i]!;
    }
    if (speed2 < 1e-6) continue;
    sectionCoefficients(sec, seen[i]!, flap, attached, c);
    const cl = c[0]!;
    const cd = c[1]! + c[3]! * c[3]! * sec.inducedDrag;
    const cm = c[2]!;
    const qArea = 0.5 * rho * speed2 * P.area[i]!;
    // Lift across the strip's flow, toward its up side, drag along it; both turned back by the
    // downwash, which so brings the induced drag.
    const g = i * 15;
    const f0 = geom[g + 3]!;
    const f1 = geom[g + 4]!;
    const f2 = geom[g + 5]!;
    const n0 = geom[g + 6]!;
    const n1 = geom[g + 7]!;
    const n2 = geom[g + 8]!;
    const ce = Math.cos(eps);
    const se = Math.sin(eps);
    const lu = (u * ce + w * se) / speed;
    const lw = (w * ce - u * se) / speed;
    const kl = qArea * cl;
    const kd = qArea * cd;
    const x = (lw * f0 + lu * n0) * kl + (lw * n0 - lu * f0) * kd;
    const y = (lw * f1 + lu * n1) * kl + (lw * n1 - lu * f1) * kd;
    const z = (lw * f2 + lu * n2) * kl + (lw * n2 - lu * f2) * kd;
    const ax = geom[g + 9]!;
    const ay = geom[g + 10]!;
    const az = geom[g + 11]!;
    const km = qArea * s.chord * cm;
    fx += x;
    fy += y;
    fz += z;
    mx += ay * z - az * y + geom[g + 12]! * km;
    my += az * x - ax * z + geom[g + 13]! * km;
    mz += ax * y - ay * x + geom[g + 14]! * km;
  }
  if (ad.airspeed > 1e-3) {
    const bodyDrag = (ad.dynamicPressure * wing.reference.area * wing.bodyCd) / ad.airspeed;
    fx += v[0] * -bodyDrag;
    fy += v[1] * -bodyDrag;
    fz += v[2] * -bodyDrag;
    // Munk: q Vol (k2 - k1) sin 2α, nose further up; and yawing away from the sideslip.
    const munk = 0.5 * rho * wing.bodyVolume * wing.bodyMunk;
    my += munk * 2 * v[0] * v[2];
    mz += -munk * 2 * v[0] * v[1];
  }
  return { force: [fx, fy, fz], moment: [mx, my, mz], air: ad };
}

/** One half of a wing, seen from above: `stations` are (y out from the centre line, leading
 * edge x, trailing edge x), x forward from any datum, m; `cuts`, the strips' edges, y from the
 * centre line to the tip. `dihedral` raises the tips, rad. */
export interface Planform {
  stations: readonly (readonly [number, number, number])[];
  cuts: readonly number[];
  dihedral: number;
}

/** Leading and trailing edge x at `y`, linearly between stations. */
export function edges(pf: Planform, y: number): [number, number] {
  const st = pf.stations;
  for (let i = 1; i < st.length; i++) {
    const [y0, le0, te0] = st[i - 1]!;
    const [y1, le1, te1] = st[i]!;
    if (y <= y1 || i === st.length - 1) {
      const k = (y - y0) / (y1 - y0);
      return [le0 + k * (le1 - le0), te0 + k * (te1 - te0)];
    }
  }
  throw new Error(`no edges at ${y}`);
}

export function planformQuarterChord(pf: Planform, y: number): number {
  const [le, te] = edges(pf, y);
  return le - 0.25 * (le - te);
}

/** Thin-aerofoil theory for a plain flap of `chordRatio` (flap chord over chord): the angle of
 * attack per radian of flap, and the quarter-chord moment coefficient per radian. */
export function flapEffectiveness(chordRatio: number): [number, number] {
  const hinge = Math.acos(2 * chordRatio - 1);
  const tau = 1 - (hinge - Math.sin(hinge)) / Math.PI;
  const cm = -0.5 * Math.sin(hinge) * (1 - Math.cos(hinge));
  return [tau, cm];
}

/** Both halves' strips, left then right (Python's wing_strips; its docstring has the
 * arguments). */
export function wingStrips(
  pf: Planform,
  section: Section,
  centreOfMass: readonly [number, number],
  elevon: readonly [number, number, number],
  flapEfficiency: number,
  stallSpread = 0,
  washout = 0,
): Strip[] {
  const [cgX, cgH] = centreOfMass;
  const tip = pf.cuts[pf.cuts.length - 1]!;
  const tanDihedral = Math.tan(pf.dihedral);
  const strips: Strip[] = [];
  for (const side of [-1, 1]) {
    for (let c = 1; c < pf.cuts.length; c++) {
      const y0 = pf.cuts[c - 1]!;
      const y1 = pf.cuts[c]!;
      const ym = (y0 + y1) / 2;
      const [le, te] = edges(pf, ym);
      const chord = le - te;
      const dx = planformQuarterChord(pf, y1) - planformQuarterChord(pf, y0);
      const dy = y1 - y0;
      const dz = -dy * tanDihedral;
      const run = hypot(dx, dy);
      const forward: Vec = [dy / run, (-side * dx) / run, 0];
      const length = Math.sqrt(dx * dx + dy * dy + dz * dz);
      const along: Vec = [dx / length, (side * dy) / length, dz / length];
      const up = side > 0 ? cross(along, forward) : cross(forward, along);
      const covered = Math.max(0, Math.min(y1, elevon[1]) - Math.max(y0, elevon[0])) / dy;
      const [tau, cm] = covered ? flapEffectiveness(Math.min(0.9, elevon[2] / chord)) : [0, 0];
      strips.push({
        quarterChord: [planformQuarterChord(pf, ym) - cgX, side * ym, cgH - ym * tanDihedral],
        forward,
        up,
        chord: (chord * dy) / run,
        width: length,
        section: { ...section, flapLift: tau * flapEfficiency, flapMoment: cm * flapEfficiency },
        elevon: side < 0 ? 0 : 1,
        elevonFraction: covered,
        stallOffset: stallSpread * ((2 * ym) / tip - 1),
        twist: (-washout * ym) / tip,
      });
    }
  }
  return strips;
}

/** Weissinger's vortex lattice for `strips`, a planar wing seen from above: a horseshoe vortex
 * on each strip's quarter chord, its legs trailing downstream, the flow tangent half a chord
 * straight behind each one's middle (the 3/4 chord). Returns the matrix turning the strips'
 * angles of attack (from zero lift) into the angles their sections see once the downwash is
 * off: lift over 2π. */
export function liftingLine(strips: readonly Strip[]): number[][] {
  const n = strips.length;
  const far = 1e3;
  type P2 = [number, number];
  const bound: [P2, P2][] = strips.map((s) => {
    const half = s.width / 2;
    const span = cross(s.up, s.forward);
    const a: P2 = [s.quarterChord[0] - span[0] * half, s.quarterChord[1] - span[1] * half];
    const b: P2 = [s.quarterChord[0] + span[0] * half, s.quarterChord[1] + span[1] * half];
    return a[1] < b[1] ? [a, b] : [b, a];
  });
  /** Downward velocity at `p` from a unit vortex filament a to b, all in the wing's plane. */
  const segment = (p: P2, a: P2, b: P2): number => {
    const r1: P2 = [p[0] - a[0], p[1] - a[1]];
    const r2: P2 = [p[0] - b[0], p[1] - b[1]];
    const r0: P2 = [b[0] - a[0], b[1] - a[1]];
    const crossz = r1[0] * r2[1] - r1[1] * r2[0];
    if (Math.abs(crossz) < 1e-12) return 0;
    const l1 = hypot(r1[0], r1[1]);
    const l2 = hypot(r2[0], r2[1]);
    const along = (r0[0] * r1[0] + r0[1] * r1[1]) / l1 - (r0[0] * r2[0] + r0[1] * r2[1]) / l2;
    return ((crossz / (crossz * crossz)) * along) / (4 * Math.PI);
  };
  // Streamwise chords; each control point half of one behind its bound vortex's middle.
  const chord = strips.map((s, i) => {
    const [a, b] = bound[i]!;
    return (s.chord * s.width) / Math.abs(b[1] - a[1]);
  });
  const controls: P2[] = strips.map((s, i) => [
    s.quarterChord[0] - chord[i]! / 2,
    s.quarterChord[1],
  ]);
  const influence = strips.map(() => new Array<number>(n).fill(0));
  bound.forEach(([a, b], j) => {
    const aFar: P2 = [a[0] - far, a[1]];
    const bFar: P2 = [b[0] - far, b[1]];
    controls.forEach((p, i) => {
      influence[i]![j] = segment(p, aFar, a) + segment(p, a, b) + segment(p, b, bFar);
    });
  });
  // Circulation for unit angles, per unit airspeed: influence · Γ = α.
  const inverse = invert(influence);
  // Lift per unit span ρVΓ, so the section's lift coefficient 2Γ / (V c); over 2π.
  return inverse.map((row, i) => row.map((k) => (2 * k) / (chord[i]! * 2 * Math.PI)));
}

/** Gauss-Jordan, with partial pivoting. */
function invert(m: number[][]): number[][] {
  const n = m.length;
  const a = m.map((row, i) => [...row, ...row.map((_, j) => (i === j ? 1 : 0))]);
  for (let col = 0; col < n; col++) {
    let pivot = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(a[r]![col]!) > Math.abs(a[pivot]![col]!)) pivot = r;
    }
    [a[col], a[pivot]] = [a[pivot]!, a[col]!];
    const k = a[col]![col]!;
    a[col] = a[col]!.map((x) => x / k);
    for (let r = 0; r < n; r++) {
      const f = a[r]![col]!;
      if (r !== col && f) {
        const pivotRow = a[col]!;
        a[r] = a[r]!.map((x, j) => x - f * pivotRow[j]!);
      }
    }
  }
  return a.map((row) => row.slice(n));
}
