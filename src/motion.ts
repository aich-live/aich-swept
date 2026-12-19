// Rear-axle bicycle model.
// Signed travel is positive in forward gear.
import sin from "@stdlib/math-base-special-sin";
import cos from "@stdlib/math-base-special-cos";
import atan2 from "@stdlib/math-base-special-atan2";
export { sin, cos, atan2 };

export type Point = [number, number];
export interface Pose {
  x: number;
  y: number;
  heading: number;
}
export interface Move {
  steer: number;
  distance: number;
}
export const wrap = (a: number) => atan2(sin(a), cos(a));
export const norm = (x: number, y: number) => Math.sqrt(x * x + y * y);
export function local(p: Pose, x: number, y = 0): Point {
  const c = cos(p.heading);
  const s = sin(p.heading);
  return [p.x + x * c - y * s, p.y + x * s + y * c];
}

export function advance(p: Pose, m: Move, radius: number): Pose {
  const turn = m.steer * m.distance / radius;
  const r = radius / m.steer;
  const [x, y] = m.steer ? local(p, r * sin(turn), r * (1 - cos(turn))) : local(p, m.distance);
  return { x, y, heading: p.heading + turn };
}

export function relative(p: Pose, q: Pose): Pose {
  const [x, y] = local({ x: 0, y: 0, heading: -p.heading }, q.x - p.x, q.y - p.y);
  return { x, y, heading: wrap(q.heading - p.heading) };
}
