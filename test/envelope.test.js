// Dense replay of corner and side points between collision samples.
// Include the exact endpoints so coordinate rounding cannot shrink a turn.
import test from "node:test";
import assert from "node:assert/strict";
import clipping from "polygon-clipping";
import { car, plan, advance, axleRadius } from "../dist/index.js";

function inside(polygons, [x, y]) {
  let hit = false;
  for (const polygon of polygons) {
    for (const ring of polygon) {
      let [u, v] = ring.at(-1);
      for (const [a, b] of ring) {
        if ((b > y) !== (v > y) && x < a + (u - a) * (y - b) / (v - b)) hit = !hit;
        u = a;
        v = b;
      }
    }
  }
  return hit;
}

const start = { x: 0, y: 0, heading: 0 };
const radius = axleRadius(car);
test("a failed union preserves the path and reports a closed conservative hull", t => {
  const target = advance(start, { steer: 1, distance: 3 }, radius);
  const site = { start, target, profile: car };
  const expected = plan(site);
  const union = t.mock.method(clipping, "union", () => {
    throw new Error("Unable to complete output ring");
  });
  const result = plan(site);
  assert.ok(union.mock.callCount());
  assert.ok(result.ok);
  assert.deepEqual(result.moves, expected.moves);
  const [ring] = result.envelope[0];
  assert.deepEqual(ring[0], ring.at(-1));
  for (const p of result.poses) assert.ok(inside(result.envelope, [p.x, p.y]));
});

for (const steer of [-1, 1]) {
  test(`conservative quarter turn with steer ${steer}`, () => {
    const distance = radius * Math.PI / 2;
    const target = advance(start, { distance, steer }, radius);
    const result = plan({ start, target, profile: car });
    assert.ok(result.ok);
    for (let i = 0; i <= 2000; i++) {
      const p = advance(start, { distance: distance * i / 2000, steer }, radius);
      const c = Math.cos(p.heading);
      const s = Math.sin(p.heading);
      for (const x of [-car.rearOverhang, 0, car.length - car.rearOverhang]) {
        for (const y of [-car.width / 2, car.width / 2]) {
          assert.ok(inside(result.envelope, [p.x + x * c - y * s, p.y + x * s + y * c]));
        }
      }
    }
  });
}

test("a side wall on a later angled attempt does not replace the beam", () => {
  const wall = (id, y, v, bottomM = 0) => ({ id, kind: "gate", bottomM, topM: 5,
    polygon: [[0, y], [0.2, y], [0.2, v], [0, v]] });
  const obstacles = [wall("left", -5, -1.5), wall("right", 1.5, 5), wall("beam", -1.5, 1.5, 1.4)];
  const result = plan({ start: { ...start, x: -6 }, target: { ...start, x: 6 },
    profile: car, obstacles, poseCap: 300 });
  assert.deepEqual(result.obstruction, { reason: "headroom", ids: ["beam"] });
});

const profile = { basis: "benchmark", length: 4.91, width: 1.87, height: 2.2,
  frontOverhang: 1.01, rearOverhang: 1.1, wheelbase: 2.8, trackWidth: 1.87,
  kerbRadius: Math.hypot(5.135, 2.8), clearance: 0.15, maxGrade: 0.25, maxStep: 0 };

test("open-site return path encloses the outline every 2 mm", () => {
  let p = { x: 4.5, y: -9.5, heading: 3 * Math.PI / 2 };
  const target = { x: -9, y: -9.5, heading: 3 * Math.PI / 4 };
  const result = plan({ start: p, target, profile });
  assert.ok(result.ok);
  for (const { steer, distance } of result.moves) {
    const count = Math.ceil(Math.abs(distance) / 0.002);
    for (let i = 0; i <= count; i++) {
      const q = advance(p, { steer, distance: distance * i / count }, axleRadius(profile));
      const c = Math.cos(q.heading);
      const s = Math.sin(q.heading);
      for (const x of [-1.1, 0, 1.4, 2.8, 3.81]) {
        for (const y of [-0.935, 0, 0.935]) {
          const point = [q.x + x * c - y * s, q.y + x * s + y * c];
          if (!inside(result.envelope, point)) assert.fail(JSON.stringify({ point, q, x, y, steer, i }));
        }
      }
    }
    p = advance(p, { steer, distance }, axleRadius(profile));
  }
});

test("2,000 seeded open-site plans with grid and arbitrary headings", () => {
  let seed = 7;
  function random() {
    seed = (seed * 1103515245 + 12345) % 2147483648;
    return seed / 2147483648;
  }
  const coord = () => Math.round(random() * 200) / 10 - 10;
  for (let i = 0; i < 2000; i++) {
    const heading = () => (i % 2 ? Math.round(random() * 8) / 8 : random()) * 2 * Math.PI;
    const start = { heading: heading(), x: coord(), y: coord() };
    const target = { x: coord(), y: coord(), heading: heading() };
    const result = plan({ start, target, profile, collisionMargin: i < 1000 ? 0 : 0.3 });
    assert.ok(result.ok && result.envelope.length);
  }
});
