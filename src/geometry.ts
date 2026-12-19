// Convex chord enclosures and Euclidean separation for simple rings.
// Arc sagitta bounds the deviation of every moving body point.
import clipping from "polygon-clipping";
import { local, cos, norm, type Pose, type Point } from "./motion.js";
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
export function chord(a: Pose, b: Pose, v: Profile) {
  const front = v.length - v.rearOverhang;
  const reach = norm(Math.max(front, v.rearOverhang), axleRadius(v) + v.width / 2);
  const margin = reach * (1 - cos((a.heading - b.heading) / 2));
  const w = v.width / 2 + margin;
  const corners = [a, b].flatMap(p => [-v.rearOverhang - margin, front + margin]
    .flatMap(x => [local(p, x, w), local(p, x, -w)]));
  corners.sort(([x, y], [u, z]) => x - u || y - z);
  return [...chain(corners), ...chain(corners.reverse())];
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

export function union(rings: Point[][]) {
  const snap = (x: number) => Math.round(x * 1e9) / 1e9;
  let parts = rings.map(r => [r.map(([x, y]): Point => [snap(x), snap(y)])]);
  let merged = parts.map(p => [p]);
  while (merged.length > 1) {
    const next = [];
    for (let i = 0; i < merged.length; i += 2) {
      const right = merged[i + 1];
      next.push(right ? clipping.union(merged[i]!, right) : merged[i]!);
    }
    merged = next;
  }
  return clipping.union(merged[0]!);
}
