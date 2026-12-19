// Synthetic parking sites from aich 74cc0711, in metres.
// Keep the road and driveway meshes separate at the crossover.
import { cos, sin, atan2 } from "../dist/motion.js";

function R(x, y, w, h) {
  return [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
}
function corridor(clearWidthM, clearHeightM, ramp = false) {
  return { road: R(-4.5, -17, 3, 5), crossover: [[-4.5, -12], [-1.5, -12]],
    walls: [[[-4.5, -12], [-4.5, -1]], [[-1.5, -12], [-1.5, -1]], [[-4.5, -1], [-1.5, -1]]],
    ...(ramp ? {} : { gate: { start: [-4.5, -8], end: [-1.5, -8], clearWidthM, clearHeightM } }),
    ramp, bay: R(-4.3, -7, 2.6, 5.5) };
}

const sites = {
  S1: { road: R(-4.5, -17, 3, 5),
    crossover: [[-4.5, -12], [-1.5, -12]],
    walls: [[[-15, -1], [-0.5, -1]], [[-0.5, -12], [-0.5, -1]], [[-14.5, -7], [-14.5, -4]],
      [[-14.5, -4], [-8.5, -4]],
      [[-14.5, -7], [-8.5, -7]], [[-8.5, -7], [-8.5, -6.9]], [[-8.5, -4.1], [-8.5, -4]]],
    bay: [[-8.8, -6.8], [-8.8, -4.2], [-14.3, -4.2], [-14.3, -6.8]], reverse: true },
  S2: { road: R(-4.5, -17, 3.5, 5),
    crossover: [[-4.5, -12], [-1, -12]],
    walls: [[[-4.5, -12], [-4.5, -4.5]], [[-1, -12], [-1, -1]], [[-11, -1], [-1, -1]],
      [[-11, -4.5], [-4.5, -4.5]],
      [[-11, -4.5], [-11, -1]]],
    bay: [[-5.3, -4.05], [-5.3, -1.45], [-10.8, -1.45], [-10.8, -4.05]] },
  S3: { road: R(-4.5, -17, 3, 5),
    crossover: [[-4.5, -12], [-1.5, -12]],
    walls: [[[-10, -12], [-10, -4]], [[-1, -12], [-1, -4]], [[-10, -4], [-1, -4]]],
    bay: [[-6.2, -6.2], [-8.8, -6.2], [-8.8, -11.7], [-6.2, -11.7]] },
  S4: { road: R(-15, -18, 28, 6), crossover: [[-6, -12], [-1, -12]],
    walls: [[[-15, -7], [-1.3, -7]], [[1.7, -7], [13, -7]], [[-15, -1], [13, -1]]],
    gate: { start: [-1.3, -7], end: [1.7, -7], clearWidthM: 2.8, clearHeightM: 2.3 },
    bay: R(-1.1, -6.5, 2.6, 5.5) },
  C1: corridor(1.8, 2.3),
  C2: corridor(2.8, 2),
  C3: corridor(0, 0, true),
};

function surface(points, low = 0, high = low) {
  const [a, b, c, d] = points.map((p, i) => [...p, i < 2 ? low : high]);
  return [[d, a, b], [b, c, d]];
}

function obstacles({ walls, crossover, gate }) {
  const boxes = [];
  function add(kind, x, y, w, h, headroomM) {
    boxes.push({ id: kind + boxes.length, polygon: R(x, y, w, h), kind, headroomM,
      bottomM: headroomM ? Infinity : 0, topM: Infinity });
  }
  for (const [[x, y], [u, v]] of walls) {
    if (x === u) add("wall", x - 0.1, y, 0.2, v - y);
    else add("wall", x, y - 0.1, u - x, 0.2);
  }
  if (gate) {
    const { start: [x, y], end: [u], clearWidthM: w, clearHeightM: h } = gate;
    const d = (u - x - w) / 2;
    add("post", x - 0.001, y - 0.06, d + 0.001, 0.12);
    add("post", u - d, y - 0.06, d + 0.001, 0.12);
    add("beam", x + d, y - 0.06, w, 0.12, h);
  }
  const [[a], [b]] = crossover;
  add("parcel", -15, -12, a + 15, 1e-7);
  add("parcel", b, -12, 13 - b, 1e-7);
  add("parcel", -15, -12, 1e-7, 26);
  add("parcel", 13 - 1e-7, -12, 1e-7, 26);
  add("parcel", -15, 14 - 1e-7, 28, 1e-7);
  return boxes;
}

const profile = { basis: "Synthetic", length: 3.81 + 1.1, width: 1.87, height: 2.2,
  wheelbase: 2.8, rearOverhang: 1.1, frontOverhang: 3.81 - 2.8, trackWidth: 1.87,
  kerbRadius: Math.hypot(4.2 + 0.935, 2.8), clearance: 1.1 * 0.25, maxStep: 0, maxGrade: 0.25 };

function site(s) {
  const [[a], [b]] = s.crossover;
  const start = { x: (a + b) / 2 - 3.81 * cos(Math.PI / 2), y: -15.81, heading: Math.PI / 2 };
  const [[x, y], [u, v]] = s.bay;
  const heading = atan2(v - y, u - x) + Math.PI / 2 + (s.reverse ? Math.PI : 0);
  const centre = i => s.bay.reduce((sum, p) => sum + p[i] / 4, 0);
  const offset = (1.1 - 3.81) / 2;
  const target = { x: centre(0) + offset * cos(heading), y: centre(1) + offset * sin(heading),
    heading, direction: s.reverse ? "reverse-in" : "nose-in",
    bayFit: { width: Math.hypot(u - x, v - y), length: 5.5, sideMargin: 0.3, endMargin: 0.245 } };
  if (Math.abs(target.x - start.x) < 1e-8) target.y = start.y + Math.round((target.y - start.y) * 10) / 10;
  const drive = s.ramp ? [...surface(R(-15, -12, 28, 2)), ...surface(R(-15, -10, 28, 1), 0, 0.125),
    ...surface(R(-15, -9, 28, 8.5), 0.125)] : surface(R(-15, -12, 28, 11.5));
  return { profile, start, target, collisionMargin: 0.3, obstacles: obstacles(s),
    ground: [...surface(s.road), ...drive], poseCap: 200000 };
}

export const cases = Object.entries(sites).map(([id, s]) => [id, site(s)]);
