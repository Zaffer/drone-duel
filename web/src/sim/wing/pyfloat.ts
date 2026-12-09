// Python's float arithmetic where JavaScript's differs, so the wing flies as
// drone_duels.physics.wing does, bit for bit where it can (web/test/sim-wing.test.ts).
//
// The same: + - * /, Math.sqrt (both correctly rounded), and on Linux Math.sin, cos, exp, log,
// atan2, asin, acos and a non-integer `**` (JavaScriptCore and CPython both call glibc's).
// Different, and so here: Python's `%` (floored, not truncated), `sum()` (Neumaier's compensated
// sum since Python 3.12), `math.hypot` (correctly rounded, since 3.10), `math.copysign`,
// `math.degrees` and `math.radians` (a multiplication by a constant). One is left different:
// Python's `x ** 2` is glibc's pow, a hair off x * x in about one case in a thousand (see
// strips.ts, where the wing's one per-step use of it is).

/** math.radians(1): CPython multiplies by π / 180. */
export const RAD = Math.PI / 180;
/** math.degrees(1). */
export const DEG = 180 / Math.PI;

/** Python's `a % b`: the remainder with the divisor's sign. */
export function pyMod(a: number, b: number): number {
  let m = a % b;
  if (m !== 0) {
    if (b < 0 !== m < 0) m += b;
  } else {
    m = b < 0 ? -0 : 0;
  }
  return m;
}

/** math.copysign(a, b). */
export function copysign(a: number, b: number): number {
  return b < 0 || (b === 0 && 1 / b < 0) ? -Math.abs(a) : Math.abs(a);
}

/** Python's sum() of floats: Neumaier's compensated sum (CPython 3.12's builtin_sum). */
export function pySum(xs: ArrayLike<number>): number {
  let f = 0;
  let c = 0;
  for (let i = 0; i < xs.length; i++) {
    const x = xs[i]!;
    const t = f + x;
    if (Math.abs(f) >= Math.abs(x)) c += f - t + x;
    else c += x - t + f;
    f = t;
  }
  return c !== 0 && Number.isFinite(c) ? f + c : f;
}

const SPLIT = 134217729; // 2^27 + 1, Veltkamp's
let productLow = 0;

/** a * b; its rounding error, exactly, in `productLow` (Dekker's). */
function twoProduct(a: number, b: number): number {
  const p = a * b;
  let t = SPLIT * a;
  const ah = t - (t - a);
  const al = a - ah;
  t = SPLIT * b;
  const bh = t - (t - b);
  const bl = b - bh;
  productLow = ah * bh - p + ah * bl + al * bh + al * bl;
  return p;
}

/** math.hypot(x, y): CPython's vector_norm, correctly rounded but for the rarest cases. */
export function hypot(x: number, y: number): number {
  const ax = Math.abs(x);
  const ay = Math.abs(y);
  const max = Math.max(ax, ay);
  if (max === 0 || !Number.isFinite(max)) return Math.hypot(x, y); // 0, inf, NaN: as Python
  // frexp: max = m 2^e, m in [0.5, 1).
  let e = Math.floor(Math.log2(max)) + 1;
  while (max * 2 ** -e >= 1) e++;
  while (max * 2 ** -e < 0.5) e--;
  if (e < -1021) return Math.hypot(x, y); // subnormal: never in the wing
  const scale = 2 ** -e;
  let csum = 1;
  let frac1 = 0;
  let frac2 = 0;
  for (const v of [ax, ay]) {
    const s = v * scale;
    const hi = twoProduct(s, s);
    const sum = csum + hi;
    frac2 += csum - sum + hi;
    csum = sum;
    frac1 += productLow;
  }
  let h = Math.sqrt(csum - 1 + (frac1 + frac2));
  const hi = twoProduct(-h, h);
  const sum = csum + hi;
  frac2 += csum - sum + hi;
  csum = sum;
  frac1 += productLow;
  h += (csum - 1 + (frac1 + frac2)) / (2 * h);
  return h / scale;
}
