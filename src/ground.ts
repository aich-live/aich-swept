// Split each wheel chord at mesh boundaries. Callback discontinuities
// are estimated using local slopes on either side of a sample interval.
import { chord, cross } from "./geometry.js";
import { local, norm, cos, sin, type Point, type Pose } from "./motion.js";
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

function intervals(distance: number, width: number) {
  const count = Math.max(1, Math.ceil(2 * distance / width));
  if (count > 100000) throw new RangeError("feature width too small");
  return count;
}

function sample(width: number, height: Exclude<Ground, Triangle[]>, p: Point, q: Point) {
  const at = (t: number) => height(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t);
  const count = Math.max(4, intervals(norm(q[0] - p[0], q[1] - p[1]), width));
  const z = Array.from({ length: count + 1 }, (_, i) => at(i / count));
  const rises = z.slice(1).map((h, i) => h - z[i]!);
  const typical = [...rises].sort((a, b) => a - b)[Math.floor(count / 2)]!;
  return rises.map((rise, i) => {
    const jump = Math.abs(rise - typical) > 1e-7 && Math.abs(rise) > 3 * Math.abs(typical);
    return { start: z[i]!, end: jump ? z[i]! + typical : z[i + 1]!, span: 1 / count,
      step: jump ? Math.abs(rise - typical) : 0, actual: z[i + 1]! };
  });
}

export function track(a: Pose, b: Pose, v: Profile, ground?: Ground, width = 0) {
  if (!ground) return { low: 0, high: 0 };
  let low = Infinity;
  let high = -Infinity;
  const from: number[] = [];
  const to: number[] = [];
  for (const axle of [0, v.wheelbase]) {
    for (const side of [-v.trackWidth / 2, v.trackWidth / 2]) {
      const p = local(a, axle, side);
      const q = local(b, axle, side);
      const distance = norm(q[0] - p[0], q[1] - p[1]);
      const spans: Span[] = typeof ground === "function" ? sample(width, ground, p, q) : mesh(ground, p, q);
      from.push(spans[0]!.start);
      const last = spans.at(-1)!;
      to.push(last.actual ?? last.end);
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
  const start = floor(a, v, from);
  const end = floor(b, v, to);
  // Overlapping straight footprints cover the chord. Keep each overhang
  // paired with its own contacts as the axle crosses a grade break.
  if (a.heading === b.heading && norm(a.x - b.x, a.y - b.y) < v.length) {
    return underbody(ground, chord(a, a, v), width, start, a, v) ??
      underbody(ground, chord(b, b, v), width, end, b, v) ?? { low, high };
  }
  const limit = (x: number, y: number) => Math.min(start(x, y), end(x, y));
  const fault = underbody(ground, chord(a, b, v), width, limit, a, v);
  return fault ?? { low, high };
}

// Least-squares plane for four contacts, ordered by axle then lateral offset.
// Extend the same plane beyond both axles to test approach and departure.
function floor(p: Pose, v: Profile, z: number[]) {
  const rear = (z[0]! + z[1]!) / 2;
  const front = (z[2]! + z[3]!) / 2;
  const pitch = (front - rear) / v.wheelbase;
  const roll = (z[1]! - z[0]! + z[3]! - z[2]!) / (2 * v.trackWidth);
  const c = cos(p.heading);
  const s = sin(p.heading);
  const dx = pitch * c - roll * s;
  const dy = pitch * s + roll * c;
  return (x: number, y: number) => rear + v.clearance + 1e-8 + dx * (x - p.x) + dy * (y - p.y);
}

function underbody(ground: Ground, ring: Point[], width: number, limit: ReturnType<typeof floor>,
  a: Pose, v: Profile) {
  if (typeof ground === "function") {
    const hit = raised(ground, ring, width, limit);
    if (hit) return obstruction(ground, hit, a, v, Math.min(width / 8, 0.01));
  } else {
    for (const t of ground) {
      if (t.every(([x, y, z]) => z <= limit(x, y))) continue;
      const face = plane(t);
      const hit = clip(t, ring).find(p => face.z(p) > limit(...p));
      if (hit) return obstruction((x, y) => face.z([x, y]), hit, a, v, 0.01);
    }
  }
}

interface Span {
  start: number;
  end: number;
  span: number;
  actual?: number;
  step?: number;
}

// A linear face reaches its maximum at a vertex of the clipped polygon.
function clip(t: Triangle, ring: Point[]) {
  let points = t.map(([x, y]): Point => [x, y]);
  let a = ring.at(-1)!;
  for (const b of ring) {
    if (!points.length) break;
    const next: Point[] = [];
    let p = points.at(-1)!;
    let d = cross(a, b, p);
    for (const q of points) {
      const e = cross(a, b, q);
      if ((d < 0) !== (e < 0)) {
        const f = d / (d - e);
        next.push([p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])]);
      }
      if (e >= 0) next.push(q);
      p = q;
      d = e;
    }
    a = b;
    points = next;
  }
  return points;
}

// Scan the convex swept footprint, including both ends of every section.
function raised(height: Exclude<Ground, Triangle[]>, ring: Point[], width: number,
  limit: ReturnType<typeof floor>) {
  const xs = ring.map(p => p[0]);
  const left = Math.min(...xs);
  const span = Math.max(...xs) - left;
  const n = intervals(span, width);
  for (let i = 0; i <= n; i++) {
    const x = left + span * i / n;
    let low = Infinity;
    let high = -Infinity;
    let a = ring.at(-1)!;
    for (const b of ring) {
      if (a[0] !== b[0] && (a[0] - x) * (b[0] - x) <= 0) {
        const y = a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
        low = Math.min(low, y);
        high = Math.max(high, y);
      }
      a = b;
    }
    const m = intervals(high - low, width);
    for (let j = 0; j <= m; j++) {
      const y = low + (high - low) * j / m;
      const z = height(x, y);
      if (!Number.isFinite(z) || z > limit(x, y)) return [x, y] as Point;
    }
  }
}

// A step has a discontinuity on at least one side. A continuous incline
// has matching one-sided slopes even before the first tyre reaches it.
function obstruction(height: Exclude<Ground, Triangle[]>, [x, y]: Point, a: Pose, v: Profile, d: number) {
  const dx = cos(a.heading) * d;
  const dy = sin(a.heading) * d;
  const z = height(x, y);
  const left = z - height(x - dx, y - dy);
  const right = height(x + dx, y + dy) - z;
  return Math.abs(left - right) <= 1e-8 && Math.abs(left) > v.maxGrade * d + 1e-8 ? "grade" : "step";
}
