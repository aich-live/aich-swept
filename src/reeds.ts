// Reeds & Shepp (1990). Match the vector between the first and last
// circle centres, solving for the free middle length before rotating.
import { advance, atan2, sin, cos, norm, relative, wrap, type Pose, type Move } from "./motion.js";

const quarter = Math.PI / 2;
const arc = (steer: number, turn: number): Move => ({ steer, distance: steer * turn });
const line = (distance: number): Move => ({ steer: 0, distance });
export const lengthOf = (moves: Move[]) => moves.reduce((l, m) => l + Math.abs(m.distance), 0);

function vector(first: number, last: number, middle: Move[]) {
  let p = { x: 0, y: -first, heading: 0 };
  for (const m of middle) p = advance(p, m, 1);
  return { x: p.x - last * sin(p.heading), y: p.y + last * cos(p.heading), turn: p.heading };
}

function angles(c: number) {
  if (Math.abs(c) > 1 + 1e-12) return [];
  const t = atan2(Math.sqrt(Math.max(0, 1 - c * c)), c);
  return [t, -t];
}

function curves(a: number, b: number, d: number): Move[][] {
  // CCC has centre separation 4 |sin(u/2)|.
  if (a === b) return angles(1 - d * d / 8).map(u => [arc(-a, u)]);
  // CCCC with equal middle lengths: 2 |2 - exp(iu)| or 2 |2 cos(u) - 1|.
  const opposite = angles((5 - d * d / 4) / 4);
  const same = [...angles(0.5 + d / 4), ...angles(0.5 - d / 4)];
  return [...opposite.map(u => [arc(-a, u), arc(a, -u)]),
    ...same.map(u => [arc(-a, u), arc(a, u)])];
}

function straights(a: number, b: number, d: number): Move[][] {
  const result: Move[][] = [];
  // CSC, CCSC, CSCC and CCSCC. Resolve the fixed offsets along and
  // perpendicular to S. Both roots are valid signed travel candidates.
  for (const left of [0, quarter, -quarter]) {
    for (const right of [0, quarter, -quarter]) {
      if (left && right && a === b) continue;
      const before = left ? [arc(-a, left)] : [];
      const after = right ? [arc(-b, right)] : [];
      const v = vector(a, b, [...before, ...after]);
      const along = v.x * cos(left) + v.y * sin(left);
      const across = v.y * cos(left) - v.x * sin(left);
      if (d + 1e-12 < Math.abs(across)) continue;
      const root = Math.sqrt(Math.max(0, d * d - across * across));
      for (const s of [root, -root]) result.push([...before, line(s - along), ...after]);
    }
  }
  return result;
}

export function reedsShepp(p: Pose, q: Pose, radius: number, preferredGear = 0): Move[] {
  if (!(radius > 0 && Number.isFinite(radius))) throw new RangeError("radius");
  const g = relative(p, q);
  let best: Move[] = [];
  let length = Infinity;
  let matched = false;
  for (const a of [1, -1]) {
    for (const b of [1, -1]) {
      const x = g.x / radius - b * sin(g.heading);
      const y = g.y / radius + b * cos(g.heading) - a;
      const d = norm(x, y);
      for (const mid of [...curves(a, b, d), ...straights(a, b, d)]) {
        if (lengthOf(mid) >= length) continue;
        const v = vector(a, b, mid);
        const t = d < 1e-12 ? 0 : wrap(atan2(y, x) - atan2(v.y, v.x));
        const moves = [arc(a, t), ...mid, arc(b, wrap(g.heading - t - v.turn))];
        const l = lengthOf(moves);
        const last = [...moves].reverse().find(m => Math.abs(m.distance) > 1e-12);
        const match = !!last && preferredGear * last.distance > 0;
        if (l > length + 1e-12 || (l >= length - 1e-12 && (!match || matched))) continue;
        matched = match;
        length = l;
        best = moves;
      }
    }
  }
  return best.filter(m => Math.abs(m.distance) > 1e-12)
    .map(m => ({ ...m, distance: m.distance * radius }));
}

// Straight, one circular bend and straight, in a single gear.
export function direct(p: Pose, q: Pose, radius: number, gear: number): Move[] {
  const g = relative(p, q);
  if (Math.abs(g.heading) < 1e-10) return Math.abs(g.y) < 1e-10 ? [line(g.x)] : [];
  const bend = arc(Math.sign(g.heading) * gear, g.heading);
  bend.distance *= radius;
  const end = advance({ x: 0, y: 0, heading: 0 }, bend, radius);
  const after = (g.y - end.y) / sin(g.heading);
  const before = g.x - end.x - after * cos(g.heading);
  if (before * gear < -1e-10 || after * gear < -1e-10) return [];
  if (Math.abs(before) + Math.abs(after) > 60) return [];
  return [line(before), bend, line(after)].filter(m => Math.abs(m.distance) > 1e-10);
}
