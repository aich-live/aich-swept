// Synthetic sites and published turning dimensions.
// Gate coordinates are in the plane of the original service crossover.
import test from "node:test";
import assert from "node:assert/strict";
import { plan, axleRadius, advance, car, van, perpendicular, thaiBays } from "../dist/index.js";

function box(id, x, y, u, v, bottomM = 0, topM = 5) {
  return { id, kind: "solid", bottomM, topM, polygon: [[x, y], [u, y], [u, v], [x, v]] };
}
const start = { x: 0, y: 0, heading: 0 };
const site = { start, target: { ...start, x: 6 }, profile: car, poseCap: 30 };
// These enclosures were sized for the original synthetic 3.654 m axle radius.
const confined = { ...site, profile: { ...car, trackWidth: 1.745 } };
const service = { ...van, trackWidth: 2.3, width: 2.3, height: 3.5, length: 6.4, wheelbase: 4,
  rearOverhang: 1.1, frontOverhang: 1.3, kerbRadius: Math.sqrt(8.25 * 8.25 + 16) };

function gate(width, height) {
  const p = { x: -8, y: -17.3, heading: Math.PI / 2 };
  return { start: p, target: { ...p, y: -9, direction: "nose-in" }, profile: service, poseCap: 40,
    obstacles: [box("west", -11, -19, -10, -2), box("east", -6, -19, -5, -2),
      box("left", -10, -12, -8 - width / 2, -11.95), box("right", -8 + width / 2, -12, -6, -11.95),
      box("service-gate", -10, -12, -6, -11.95, height)] };
}

test("service parity: 3.6 m opening admits truck", () => {
  assert.equal(plan(gate(3.6, 3.6)).directionChanges, 0);
});
test("service parity: 3.2 m beam", () => {
  const result = plan(gate(3.6, 3.2));
  assert.equal(result.reason, "headroom");
  assert.deepEqual(result.ids, ["service-gate"]);
});
test("service parity: 1 m gate", () => {
  assert.equal(plan(gate(1, 3.6)).reason, "body collision");
});
test("widening a gate preserves access, adding a blocker preserves failure", () => {
  let pass = false;
  let failures = 0;
  for (let i = 10; i <= 39; i++) {
    const s = gate(i / 10, 3.6);
    const result = plan(s);
    if (pass) assert.ok(result.ok);
    pass = result.ok;
    if (pass) continue;
    failures++;
    s.obstacles.push(box("stop", -10, -11, -6, -10));
    assert.equal(plan(s).ok, false);
  }
  assert.ok(pass && failures > 0);
});
test("straight rectangle and vertical separation", () => {
  const result = plan({ ...site, obstacles: [box("low", 4, 0, 5, 1, 0, 0.1),
    box("high", 3, 0, 4, 1, 2), box("side", 0, 1, 2, 2)] });
  assert.ok(result.ok);
  assert.equal(result.envelope[0][0].length, 5);
  assert.equal(result.envelope[0][0][2][0], 9.35);
  assert.deepEqual(result.clearances.map(c => +c.distance.toFixed(4)), [0.03, 0.5, 0.1275]);
});
test("minimum quarter turn follows annulus bounds and Toyota body radius", () => {
  const r = axleRadius(car);
  const target = advance(start, { steer: 1, distance: r * Math.PI / 2 }, r);
  const result = plan({ ...site, target: { ...target, headingTolerance: 0, positionTolerance: 0 } });
  assert.ok(result.ok);
  const radii = result.envelope[0][0].map(([x, y]) => Math.sqrt(x * x + (y - r) * (y - r)));
  const outer = Math.sqrt((r + car.width / 2) ** 2 + 3.35 ** 2);
  assert.ok(Math.abs(Math.max(...radii) - outer) < 0.002);
  assert.ok(Math.abs(Math.min(...radii) - (r - car.width / 2)) < 0.002);
  assert.ok(Math.max(...radii) >= 5.5);
  assert.equal(plan({ ...site, target, poseCap: 1, obstacles: [box("wall", 5.49, -5, 6, 9)] }).ok, false);
});
test("terrain and deterministic budget", () => {
  const ground = x => x * 0.4;
  assert.equal(plan({ ...site, ground, minFeatureWidth: 0.2, poseCap: 1 }).obstruction.reason, "grade");
  const step = plan({ ...site, minFeatureWidth: 0.2, ground: x => x >= 4 ? 0.2 : 0, poseCap: 1 });
  assert.equal(step.obstruction.reason, "step");
  assert.equal(step.reason, "search cap");
  assert.equal(step.poseCount, 1);
  assert.equal(step.targetFree, true);
  const mesh = [[[-5, -5, 0], [20, -5, 1], [-5, 20, 0]]];
  assert.ok(plan({ ...site, ground: mesh }).ok);
});
test("bay centres the body and reverses its heading", () => {
  const b = perpendicular({ centre: start, profile: car, ...thaiBays.perpendicular,
    direction: "reverse-in" });
  assert.equal(b.target.heading, 1.5 * Math.PI);
  assert.equal(b.polygon.length, 4);
});
function timed(name, s, changes) {
  const begin = performance.now();
  const result = plan(s);
  console.log(name, performance.now() - begin, "ms", result.poseCount, "settled");
  assert.ok(result.ok);
  assert.equal(result.directionChanges, changes);
}
test("reverse garage", () => {
  timed("garage", { ...site, start: { ...start, x: 7 }, target: { ...start, direction: "reverse-in" },
    obstacles: [box("left", -1, 1.2, 4, 2), box("right", -1, -2, 4, -1.2),
      box("back", -2, -2, -1, 2)] }, 0);
});
test("confined three-point turn", () => {
  timed("turn", { ...confined, target: { ...start, heading: Math.PI, direction: "nose-in" },
    obstacles: [box("north", -6, 5.25, 6, 6), box("south", -6, -6, 6, -5.25),
      box("east", 5.7, -6, 6, 6), box("west", -6, -6, -5.7, 6)] }, 2);
});

test("9.2 m enclosure needs additional shunting", () => {
  const result = plan({ ...confined, target: { ...start, heading: Math.PI, direction: "nose-in" },
    obstacles: [box("north", -6, 4.6, 6, 5), box("south", -6, -5, 6, -4.6),
      box("east", 5.7, -5, 6, 5), box("west", -6, -5, -5.7, 5)] });
  assert.ok(result.ok);
  assert.equal(result.directionChanges, 4);
  assert.ok(result.poseCount > 1);
});

test("mesh step on a sample boundary", () => {
  const strip = (a, b, z) => [[[a, -5, z], [b, -5, z], [a, 5, z]],
    [[b, -5, z], [b, 5, z], [a, 5, z]]];
  const ground = [...strip(-5, 3.56, 0), ...strip(3.56, 15, 0.25)];
  const result = plan({ ...site, ground, poseCap: 1 });
  assert.equal(result.ok, false);
  assert.equal(result.obstruction.reason, "step");
  assert.ok(result.closest >= 5 - 1e-8);
});

test("a drained queue reports the blocked target separately from local contacts", () => {
  const obstacles = [box("front", 3.4, -5, 3.5, 5), box("rear", -1, -5, -0.7, 5),
    box("north", 8, -5, 9, 5)];
  const result = plan({ ...site, obstacles });
  assert.equal(result.termination, "search exhausted");
  assert.deepEqual(result.targetObstruction, { reason: "body collision", ids: ["north"] });
});
