// Dense replay of corner and side points between collision samples.
// Include the exact endpoints so coordinate rounding cannot shrink a turn.
import test from "node:test";
import assert from "node:assert/strict";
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
