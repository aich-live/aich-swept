// Recheck every returned chord with full clearance readings.
// Test directed entry and all four parked corners in bay coordinates.
import assert from "node:assert/strict";
import { relative, local } from "../dist/motion.js";
import { prepare, check } from "../dist/sweep.js";

export function replay(site, result) {
  const prepared = prepare(site);
  const readings = { minima: site.obstacles.map(() => Infinity) };
  const { target, profile } = site;
  const { width, length, endMargin, sideMargin } = target.bayFit;
  const centre = profile.length / 2 - profile.rearOverhang;
  const gear = target.direction === "reverse-in" ? -1 : 1;
  const edge = centre - gear * length / 2;
  let entered = false;
  let direction = 0;
  for (let i = 1; i < result.poses.length; i++) {
    const a = result.poses[i - 1];
    const b = result.poses[i];
    assert.equal(check(prepared, a, b, readings), undefined);
    direction = Math.sign(relative(a, b).x);
    const p = relative(target, a);
    const q = relative(target, b);
    if (Math.abs(q.x - centre) > length / 2 || Math.abs(q.y) > width / 2) {
      entered = false;
    } else if (direction === gear && (p.x - edge) * gear <= 0 && p.x !== q.x) {
      const t = (edge - p.x) / (q.x - p.x);
      entered ||= Math.abs(p.y + t * (q.y - p.y)) <= width / 2;
    }
  }
  assert.ok(entered);
  assert.equal(direction, gear);
  const stop = relative(target, result.poses.at(-1));
  for (const sign of [-1, 1]) {
    for (const side of [-1, 1]) {
      const [x, y] = local(stop, centre + sign * (profile.length / 2 + endMargin),
        side * (profile.width / 2 + sideMargin));
      assert.ok(Math.abs(x - centre) <= length / 2 + 1e-9);
      assert.ok(Math.abs(y) <= width / 2 + 1e-9);
    }
  }
}
