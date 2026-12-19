// Terrain regressions for discontinuities and partial footprint contact.
// The patch lies entirely between the two wheel paths.
import test from "node:test";
import assert from "node:assert/strict";
import { car, plan, axleRadius } from "../dist/index.js";

const start = { x: 0, y: 0, heading: 0 };
const site = { start, target: { ...start, x: 6 }, profile: car, poseCap: 1 };
function patch(x, u, y, v, z) {
  return [[[x, y, z], [u, y, z], [x, v, z]], [[u, y, z], [u, v, z], [x, v, z]]];
}

test("callback ground requires a finite positive feature width", () => {
  for (const minFeatureWidth of [undefined, 0, -1, Infinity, NaN]) {
    assert.throws(() => plan({ ...site, ground: () => 0, minFeatureWidth }), RangeError);
  }
});

for (const width of [0.005, 0.01, 0.02]) {
  const x = 3.001;
  test(`callback rib ${width} m`, () => {
    const ground = u => u >= x && u < x + width ? 0.15 : 0;
    assert.equal(plan({ ...site, ground, minFeatureWidth: width }).obstruction?.reason, "step");
  });
  test(`mesh rib ${width} m`, () => {
    const ground = [...patch(-5, x, -5, 5, 0), ...patch(x, x + width, -5, 5, 0.15),
      ...patch(x + width, 15, -5, 5, 0)];
    assert.equal(plan({ ...site, ground }).obstruction?.reason, "step");
  });
}

test("a raised drive patch between the wheel tracks blocks the swept body", () => {
  const start = { x: -3, y: -15.81, heading: Math.PI / 2 };
  const ground = [...patch(-10, 10, -20, 10, 0), ...patch(-3.3, -2.7, -11.8, -10.8, 1)];
  const result = plan({ ...site, start, target: { ...start, y: -6 }, ground });
  assert.equal(result.obstruction?.reason, "step");
});

test("turning radius uses tyre track independently of body width", () => {
  assert.equal(axleRadius({ ...car, width: 2.5 }), axleRadius(car));
});

test("callback checks the belly even when the wheels stay level", () => {
  const ground = (x, y) => x > 4 && x < 5 && Math.abs(y) < 0.3 ? 0.25 : 0;
  const result = plan({ ...site, ground, minFeatureWidth: 0.6 });
  assert.equal(result.obstruction.reason, "step");
});

test("feature-width sampling also catches ribs shorter than body clearance", () => {
  for (const width of [0.005, 0.01, 0.02]) {
    const ground = x => x >= 2.601 && x < 2.601 + width ? 0.09 : 0;
    const result = plan({ ...site, ground, minFeatureWidth: width });
    assert.equal(result.obstruction.reason, "step");
  }
});

test("the body follows steady pitch and roll up to the grade limit", () => {
  for (const grade of [0.165, 0.25, -0.25]) {
    const ground = (x, y) => grade * x + 0.1 * y;
    assert.ok(plan({ ...site, ground, minFeatureWidth: 0.5 }).ok);
  }
});

test("front and rear overhangs block at abrupt ramp transitions", () => {
  for (const direction of [1, -1]) {
    const target = { ...start, x: 6 * direction };
    const ground = x => Math.max(0, direction * x - 3) * (direction > 0 ? 0.2 : 0.25);
    const result = plan({ ...site, target, ground, minFeatureWidth: 0.5 });
    assert.equal(result.obstruction?.reason, "step");
  }
});

test("forward descent of a 14% ramp with metre-long half-grade transitions", () => {
  const profile = { ...car, length: 4.91, width: 1.87, wheelbase: 2.8, trackWidth: 1.87,
    frontOverhang: 1.01, rearOverhang: 1.1, clearance: 0.15, maxStep: 0 };
  const start = { x: -3, y: -4, heading: -Math.PI / 2 };
  const heights = [[-19, 0], [-11, 0], [-10, 0.07], [-5, 0.77], [-4, 0.84], [15, 0.84]];
  const ground = heights.slice(1).flatMap(([y, z], i) => {
    const [a, h] = heights[i];
    return [[[-16, a, h], [14, a, h], [-16, y, z]], [[14, a, h], [14, y, z], [-16, y, z]]];
  });
  assert.ok(plan({ ...site, start, target: { ...start, y: -10.5 }, profile, ground }).ok);
});

test("a level mesh still needs support between consecutive wheel samples", () => {
  const left = patch(-5, 2.60, -5, 5, 0);
  const right = patch(2.61, 15, -5, 5, 0);
  const result = plan({ ...site, ground: [...left, ...right] });
  assert.equal(result.ok, false);
  assert.equal(result.obstruction.reason, "step");
  const bridge = patch(2.60, 2.61, -5, 5, 0);
  const ground = [...left, ...bridge, ...right];
  assert.deepEqual(plan({ ...site, ground }), plan(site));
});

test("zero mesh support is independent of triangle winding", () => {
  const ground = patch(-5, 15, -5, 5, 0).map(t => t.reverse());
  assert.deepEqual(plan({ ...site, ground }), plan(site));
});
