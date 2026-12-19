// Split each wheel chord at mesh boundaries. Callback discontinuities
// are estimated using local slopes on either side of a sample interval.
import { cross } from "./geometry.js";
import { local, norm, type Point, type Pose } from "./motion.js";
import type { Ground, Profile, Triangle } from "./site.js";

function plane(t: Triangle) {
  const [a, b, c] = t.map(([x, y]): Point => [x, y]) as [Point, Point, Point];
  const area = cross(a, b, c);
  if (!area) throw new RangeError("degenerate triangle");
  const weights = (p: Point) => [cross(b, c, p), cross(c, a, p), cross(a, b, p)].map(w => w / area);
  return { weights, z: (p: Point) => weights(p).reduce((sum, w, i) => sum + w * t[i]![2], 0) };
}

function mesh(triangles: Triangle[], p: Point, q: Point) {
  const planes = triangles.map(plane);
  const cuts = [0, 1];
  for (const { weights } of planes) {
    const end = weights(q);
    weights(p).forEach((w, i) => {
      const t = w / (w - end[i]!);
      if (t > 0 && t < 1) cuts.push(t);
    });
  }
  const at = (t: number): Point => [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
  cuts.sort((a, b) => a - b);
  const boundary = (point: Point) => {
    const face = planes.find(f => f.weights(point).every(w => w >= -1e-10));
    const z = face?.z(point) ?? NaN;
    return { start: z, end: z, span: 0 };
  };
  const interior = cuts.slice(1).flatMap((b, i) => {
    const a = cuts[i]!;
    if (b - a < 1e-10) return [];
    const mid = at((a + b) / 2);
    const face = planes.find(f => f.weights(mid).every(w => w >= -1e-10));
    return [{ start: face?.z(at(a)) ?? NaN, end: face?.z(at(b)) ?? NaN, span: b - a }];
  });
  return [boundary(p), ...interior, boundary(q)];
}

function sample(height: Exclude<Ground, Triangle[]>, p: Point, q: Point) {
  const at = (t: number) => height(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t);
  const z = [0, 0.25, 0.5, 0.75, 1].map(at);
  const rises = z.slice(1).map((h, i) => h - z[i]!);
  const typical = [...rises].sort((a, b) => a - b)[1]!;
  return rises.map((rise, i) => {
    const jump = Math.abs(rise - typical) > 1e-7 && Math.abs(rise) > 3 * Math.abs(typical);
    return { start: z[i]!, end: jump ? z[i]! + typical : z[i + 1]!, span: 0.25,
      step: jump ? Math.abs(rise - typical) : 0, actual: z[i + 1]! };
  });
}

export function track(a: Pose, b: Pose, v: Profile, ground?: Ground) {
  if (!ground) return { low: 0, high: 0 };
  let low = Infinity;
  let high = -Infinity;
  for (const axle of [0, v.wheelbase]) {
    for (const side of [-v.width / 2, v.width / 2]) {
      const p = local(a, axle, side);
      const q = local(b, axle, side);
      const distance = norm(q[0] - p[0], q[1] - p[1]);
      const spans: Span[] = typeof ground === "function" ? sample(ground, p, q) : mesh(ground, p, q);
      let previous: number | undefined;
      for (const span of spans) {
        const { start, end } = span;
        const actual = span.actual ?? end;
        if (![start, end, actual].every(Number.isFinite)) return "step";
        const jump = span.step ?? Math.abs(start - (previous ?? start));
        if (jump > v.maxStep + 1e-8) return "step";
        if (Math.abs(start - end) > v.maxGrade * distance * span.span + 1e-8) return "grade";
        previous = end;
        low = Math.min(low, start, actual);
        high = Math.max(high, start, actual);
      }
    }
  }
  return { low, high };
}

interface Span {
  start: number;
  end: number;
  span: number;
  actual?: number;
  step?: number;
}
