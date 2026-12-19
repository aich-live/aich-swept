// The planner and path receipts share the same chord checks.
// Obstacle heights are absolute, headroom is relative to the ground.
import { bounds, separate, chord, gap, union } from "./geometry.js";
import { track } from "./ground.js";
import { advance, local, cos, type Move, type Point, type Pose } from "./motion.js";
import { axleRadius, type Site } from "./site.js";
import { lengthOf } from "./reeds.js";

export interface Fault {
  reason: "body collision" | "headroom" | "step" | "grade" | "turning radius" | "search cap";
  ids: string[];
}
interface Readings {
  minima: number[];
}
export function prepare(s: Site) {
  return { ...s, boxes: s.obstacles?.map(o => bounds(o.polygon)) ?? [] };
}
export type Prepared = ReturnType<typeof prepare>;

export function check(site: Prepared, a: Pose, b: Pose, readings?: Readings): Fault | undefined {
  const v = site.profile;
  const z = track(a, b, v, site.ground, site.minFeatureWidth);
  if (typeof z === "string") return { reason: z, ids: [] };
  if ((site.headroomM ?? Infinity) < v.height) return { reason: "headroom", ids: [] };
  if (!readings && !site.obstacles?.length) return;
  const ring = chord(a, b, v, site.collisionMargin);
  const box = bounds(ring);
  const ids: string[] = [];
  let body = false;
  for (const [i, o] of (site.obstacles ?? []).entries()) {
    if (!readings && separate(box, site.boxes[i]!)) continue;
    const space = Math.min(o.bottomM - z.high, o.headroomM ?? Infinity);
    const vertical = Math.max(0, space - v.height, z.low + v.clearance - o.topM);
    const lowHead = (o.headroomM ?? Infinity) < v.height;
    if (!readings && vertical > 0 && !lowHead) continue;
    const horizontal = gap(ring, o.polygon);
    if (readings) {
      const dz = Math.min(vertical, (o.headroomM ?? Infinity) - v.height);
      const d = Math.sqrt(horizontal * horizontal + dz * dz);
      readings.minima[i] = Math.min(readings.minima[i]!, d);
    }
    if (horizontal > 1e-9 || (!lowHead && (vertical > 0 || space >= v.height))) continue;
    ids.push(o.id);
    if (o.bottomM <= z.high + v.clearance && !vertical) body = true;
  }
  if (ids.length) return { reason: body ? "body collision" : "headroom", ids };
}

export function* samples(start: Pose, moves: Move[], r: number) {
  let p = start;
  for (const [index, m] of moves.entries()) {
    const count = Math.ceil(Math.abs(m.distance) / (m.steer ? Math.min(0.1, r * 0.04) : 0.1));
    const from = p;
    for (let i = 1; i <= count; i++) {
      const move = i === count ? m : { ...m, distance: m.distance * i / count };
      p = advance(from, move, r);
      yield { pose: p, move, index, delta: m.distance / count };
    }
  }
}

export function receipt(s: Prepared, moves: Move[], poseCount: number) {
  const poses = [s.start];
  const gearChanges: number[] = [];
  const minima = (s.obstacles ?? []).map(() => Infinity);
  const readings: Readings = { minima };
  const rings: Point[][] = [];
  let from = 0;
  let gear = 0;
  for (const { pose, move, index } of samples(s.start, moves, axleRadius(s.profile))) {
    if (gear * move.distance < 0) gearChanges.push(poses.length - 1);
    gear = Math.sign(move.distance);
    check(s, poses.at(-1)!, pose, readings);
    poses.push(pose);
    if (move === moves[index]) {
      envelope(s, poses.slice(from), move.steer, rings);
      from = poses.length - 1;
    }
  }
  if (!moves.length) {
    check(s, s.start, s.start, readings);
    rings.push(chord(s.start, s.start, s.profile, s.collisionMargin));
  }
  const clearances = minima.map((distance, i) => ({ id: s.obstacles![i]!.id, distance }));
  return { ok: true as const, poseCount, poses, moves, length: lengthOf(moves), gearChanges,
    directionChanges: gearChanges.length, envelope: union(rings), clearances };
}

// In each quadrant around the turn centre the box intersects each circle
// in a single interval. Rotating that interval sweeps its endpoint copies
// plus the arc of any one point in it. A diagonal supplies one per radius.
function envelope(s: Site, poses: Pose[], steer: number, rings: Point[][]) {
  const a = poses[0]!;
  const b = poses.at(-1)!;
  const v = s.profile;
  // Cover nanometre rounding at curved and oblique boundaries.
  const rounding = steer || a.heading % (Math.PI / 2) ? 3e-9 : 0;
  const pad = (s.collisionMargin ?? 0) + rounding;
  if (!steer) {
    rings.push(chord(a, b, v, pad));
    return;
  }
  rings.push(chord(a, a, v, pad), chord(b, b, v, pad));
  const r = axleRadius(v);
  const w = v.width / 2 + pad;
  for (const x of [v.length - v.rearOverhang + pad, -v.rearOverhang - pad]) {
    sector(poses, steer, r, x, w, rings);
    if (w > r) sector(poses, steer, r, x, -w, rings);
  }
}

function sector(poses: Pose[], steer: number, r: number, x: number, w: number, rings: Point[][]) {
  const a = poses[0]!;
  const b = poses.at(-1)!;
  const inner = poses.map(p => local(p, 0, steer * Math.min(Math.abs(w), r)));
  const outer: Point[] = [local(a, x, -steer * w)];
  // Tangent intersections enclose the outer arc. Inner chords cut inward.
  for (let i = 1; i < poses.length; i++) {
    const p = poses[i - 1]!;
    const q = poses[i]!;
    const scale = 1 / cos((q.heading - p.heading) / 2);
    const [u, y] = local(p, 0, steer * r);
    const heading = (p.heading + q.heading) / 2;
    outer.push(local({ x: u, y, heading }, x * scale, -steer * (w + r) * scale));
  }
  outer.push(local(b, x, -steer * w));
  rings.push(outer.concat(inner.reverse()));
}
