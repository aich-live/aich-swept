// Convex chord enclosures and Euclidean separation for simple rings.
// Arc sagitta bounds the deviation of every moving body point.
import clipping from "polygon-clipping";
import { sin, cos, norm, type Pose, type Point } from "./motion.js";
import { axleRadius, type Profile } from "./site.js";

export function cross(a: Point, b: Point, p: Point) {
  return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
}
function chain(points: Point[]) {
  const out: Point[] = [];
  for (const p of points) {
    while (out.length >= 2 && cross(out.at(-2)!, out.at(-1)!, p) <= 0) out.pop();
    out.push(p);
  }
  return out.slice(0, -1);
}
export function chord(a: Pose, b: Pose, v: Profile, padding = 0) {
  const front = v.length - v.rearOverhang;
  const reach = norm(Math.max(front, v.rearOverhang) + padding,
    axleRadius(v) + v.width / 2 + padding);
  const margin = padding + reach * (1 - cos((a.heading - b.heading) / 2));
  const w = v.width / 2 + margin;
  const corners: Point[] = [];
  for (const p of [a, b]) {
    const c = cos(p.heading);
    const s = sin(p.heading);
    for (const x of [-v.rearOverhang - margin, front + margin]) {
      const u = p.x + x * c;
      const y = p.y + x * s;
      corners.push([u - w * s, y + w * c], [u + w * s, y - w * c]);
    }
  }
  return hull(corners);
}

function hull(points: Point[]) {
  points.sort(([x, y], [u, z]) => x - u || y - z);
  return [...chain(points), ...chain(points.reverse())];
}

function contains(ring: Point[], [x, y]: Point) {
  let inside = false;
  let [u, v] = ring.at(-1)!;
  for (const [a, b] of ring) {
    if ((b > y) !== (v > y) && x < a + (u - a) * (y - b) / (v - b)) inside = !inside;
    u = a;
    v = b;
  }
  return inside;
}

function distance(p: Point, a: Point, b: Point) {
  const x = b[0] - a[0];
  const y = b[1] - a[1];
  const u = p[0] - a[0];
  const v = p[1] - a[1];
  const t = Math.max(0, Math.min(1, (x * u + y * v) / (x * x + y * y || 1)));
  return norm(u - t * x, v - t * y);
}

export function gap(r: Point[], s: Point[]) {
  if (contains(r, s[0]!) || contains(s, r[0]!)) return 0;
  let best = Infinity;
  let a = r.at(-1)!;
  for (const b of r) {
    let c = s.at(-1)!;
    for (const d of s) {
      if (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0) return 0;
      best = Math.min(best, distance(a, c, d), distance(c, a, b));
      c = d;
    }
    a = b;
  }
  return best;
}

// Merge neighbours first so the clipper never has to intersect all the
// overlapping body rectangles in a long turn at once.
function merge(rings: Point[][]): Point[][][] {
  if (rings.length === 1) {
    const snap = (x: number) => Math.round(x * 1e9) / 1e9;
    const ring = rings[0]!.map(([x, y]): Point => [snap(x), snap(y)]);
    return [[[...ring, ring[0]!]]];
  }
  const mid = Math.floor(rings.length / 2);
  const left = merge(rings.slice(0, mid));
  const right = merge(rings.slice(mid));
  return left.length && right.length ? clipping.union(left, right) : [];
}

export function union(moves: Point[][][]) {
  try {
    const parts = moves.map(merge);
    if (parts.every(p => p.length)) {
      const merged = parts.length === 1 ? parts[0]! : clipping.union(parts[0]!, ...parts.slice(1));
      if (merged.length) return merged;
    }
  } catch {
    // Near-coincident edges can prevent the clipper from closing a ring.
  }
  const ring = hull(moves.flat(2));
  return [[[...ring, ring[0]!]]];
}

export function bounds(points: Point[]) {
  let left = Infinity;
  let right = -Infinity;
  let bottom = Infinity;
  let top = -Infinity;
  for (const [x, y] of points) {
    left = Math.min(left, x);
    right = Math.max(right, x);
    bottom = Math.min(bottom, y);
    top = Math.max(top, y);
  }
  return { left, right, bottom, top };
}

export function separate(a: ReturnType<typeof bounds>, b: ReturnType<typeof bounds>) {
  return a.left > b.right + 1e-9 || b.left > a.right + 1e-9 ||
    a.bottom > b.top + 1e-9 || b.bottom > a.top + 1e-9;
}
