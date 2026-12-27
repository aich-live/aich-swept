// Random parking courts of ordinary houses: a road, a gate, a court or a side drive, and a garage or bay.
// Measures of 5 cm. Nothing here is a real house.
import { cos, sin, atan2 } from "../../dist/motion.js";

const R = (x, y, w, h) => [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
export function randoms(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
const profile = { basis: "Synthetic", length: 4.91, width: 1.87, height: 2.2, wheelbase: 2.8,
  rearOverhang: 1.1, frontOverhang: 1.01, trackWidth: 1.87, kerbRadius: Math.hypot(5.135, 2.8),
  clearance: 0.275, maxStep: 0, maxGrade: 0.25 };
function flat(p) {
  const [a, b, c, d] = p.map(q => [...q, 0]);
  return [[d, a, b], [b, c, d]];
}

/** Free rectangles (x, y, w, h) joined by openings; everything else is wall. */
export function layout(random) {
  const pick = (low, high) => Math.round((low + random() * (high - low)) * 20) / 20;
  const one = (...v) => v[Math.floor(random() * v.length)];
  const kind = one("court-back", "court-side", "drive-back", "drive-side");
  const gate = pick(2.8, 5);
  const free = [];
  let court;
  if (kind.startsWith("court")) {
    court = { x: 0, y: 0, w: pick(Math.max(6, gate), 14), h: pick(5.5, 13) };
  } else {
    const [w, length] = [pick(Math.max(2.8, gate - 1), gate), pick(8, 30)];
    const wide = pick(6, 12);
    const left = random() < 0.5 ? 0 : wide - w;
    free.push([left, 0, w, length + 0.001]);
    court = { x: 0, y: length, w: wide, h: pick(5.5, 10) };
  }
  free.push([court.x, court.y, court.w, court.h]);
  const [drive] = free;
  const at = pick(0, Math.max(0, drive[2] - Math.min(gate, drive[2])));
  const width = Math.min(gate, drive[2]);
  const mouth = [drive[0] + at, drive[0] + at + width];
  const double = random() < 0.35;
  const [bw, bl] = [double ? pick(5.4, 6) : pick(2.7, 3.5), pick(5.6, 6.5)];
  const door = Math.min(bw, double ? pick(4.6, 5.4) : pick(2.5, 3));
  const back = kind.endsWith("back");
  const room = back ? pick(0, Math.max(0, court.w - bw)) : pick(0, Math.max(0, court.h - bw));
  const right = random() < 0.5;
  // Entry edge first, its bay beyond it. The wall with the door is 20 cm thick.
  const side = (bw - door) / 2;
  let bay, opening, inward;
  if (back) {
    const [x, y] = [court.x + room, court.y + court.h + 0.2];
    bay = [[x, y], [x + bw, y], [x + bw, y + bl], [x, y + bl]];
    opening = [x + side, y - 0.201, door, 0.202];
    inward = [0, 1];
  } else {
    const y = court.y + room;
    const x = right ? court.x + court.w + 0.2 : court.x - 0.2;
    const far = right ? x + bl : x - bl;
    bay = [[x, y], [x, y + bw], [far, y + bw], [far, y]];
    opening = [right ? x - 0.201 : x - 0.001, y + side, 0.202, door];
    inward = [right ? 1 : -1, 0];
  }
  const xs = bay.map(p => p[0]), ys = bay.map(p => p[1]);
  free.push(opening, [Math.min(...xs), Math.min(...ys), back ? bw : bl, back ? bl : bw]);
  const reverse = random() < 0.3;
  return { kind, gate: width, mouth, court, free, bay, inward, door, bw, bl, double, reverse };
}

/** The complement of the free rectangles as boxes, by a sweep over their edges. */
function walls(free, [x0, x1], y1) {
  const cuts = (v, low, high) => [...new Set([low, high, ...v])].filter(n => n >= low && n <= high)
    .sort((a, b) => a - b);
  const xs = cuts(free.flatMap(([x, , w]) => [x, x + w]), x0, x1);
  const ys = cuts(free.flatMap(([, y, , h]) => [y, y + h]), 0, y1);
  const boxes = [];
  for (let j = 1; j < ys.length; j++) {
    let open;
    for (let i = 1; i < xs.length; i++) {
      const [mx, my] = [(xs[i - 1] + xs[i]) / 2, (ys[j - 1] + ys[j]) / 2];
      const solid = !free.some(([x, y, w, h]) => mx > x && mx < x + w && my > y && my < y + h);
      if (!solid) {
        open = undefined;
        continue;
      }
      if (open) open[2] = xs[i] - open[0];
      else {
        open = [xs[i - 1], ys[j - 1], xs[i] - xs[i - 1], ys[j] - ys[j - 1]];
        boxes.push(open);
      }
    }
  }
  return boxes.filter(([, , w, h]) => w > 1e-6 && h > 1e-6);
}

export function site(l) {
  const xs = l.free.flatMap(([x, , w]) => [x, x + w]);
  const [x0, x1] = [Math.min(...xs) - 1, Math.max(...xs) + 1];
  const y1 = Math.max(...l.free.map(([, y, , h]) => y + h)) + 1;
  const boxes = walls(l.free, [x0, x1], y1);
  boxes.push([x0, -1e-7, l.mouth[0] - x0, 1e-7], [l.mouth[1], -1e-7, x1 - l.mouth[1], 1e-7]);
  const obstacles = boxes.map(([x, y, w, h], i) => ({ id: `w${i}`, kind: "wall", polygon: R(x, y, w, h),
    bottomM: 0, topM: Infinity }));
  const heading = atan2(l.inward[1], l.inward[0]) + (l.reverse ? Math.PI : 0);
  const centre = i => l.bay.reduce((sum, p) => sum + p[i] / 4, 0);
  const offset = (1.1 - 3.81) / 2;
  const start = { x: (l.mouth[0] + l.mouth[1]) / 2, y: -3.81, heading: Math.PI / 2 };
  const target = { x: centre(0) + offset * cos(heading), y: centre(1) + offset * sin(heading), heading,
    direction: l.reverse ? "reverse-in" : "nose-in",
    bayFit: { width: l.bw, length: l.bl, sideMargin: 0.3, endMargin: 0.245 } };
  return { profile, start, target, collisionMargin: 0.3, obstacles,
    ground: [...flat(R(x0 - 6, -6, x1 - x0 + 12, 6)), ...flat(R(x0, 0, x1 - x0, y1))] };
}
