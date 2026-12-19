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
