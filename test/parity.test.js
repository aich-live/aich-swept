// Vehicle drive and service geometry in rear-axle coordinates.
// Model-level delivery and crossover selection live outside the planner.
import test from "node:test";
import assert from "node:assert/strict";
import { advance, axleRadius, car, plan, van } from "../dist/index.js";

const profile = { ...car, length: 4.91, width: 1.87, height: 2.2, rearOverhang: 1.1, frontOverhang: 1.01,
  wheelbase: 2.8, trackWidth: 1.87, kerbRadius: Math.hypot(5.135, 2.8), clearance: 0.21, maxStep: 0 };
const start = { x: -3, y: -15.81, heading: Math.PI / 2 };
const bayFit = { length: 5.5, width: 2.6, sideMargin: 0.3, endMargin: 0.245 };
const target = { ...start, y: -8.605, direction: "nose-in", bayFit };
const drive = { profile, start, target, collisionMargin: 0.3, poseCap: 10 };

function wall(id, x, y, u, v, bottomM = 0) {
  return { id, bottomM, topM: 6, kind: "wall", polygon: [[x, y], [u, y], [u, v], [x, v]] };
}
function strip(y, v, z, h, x = -5, u = -1) {
  return [[[x, y, z], [u, y, z], [x, v, h]], [[x, v, h], [u, y, z], [u, v, h]]];
}
test("B85 primitives are reversible", () => {
  const r = axleRadius(profile);
  for (const steer of [0, 1, -1]) {
    const end = advance(start, { distance: 0.5, steer }, r);
    const back = advance(end, { distance: -0.5, steer }, r);
    assert.equal((end.y - start.y).toFixed(9), steer ? "0.498819809" : "0.500000000");
    assert.ok(Math.hypot(back.x - start.x, back.y - start.y, back.heading - start.heading) < 1e-12);
  }
});

for (const rise of [0, 2]) {
  test(`straight bay accepts a stop between primitive endpoints, rise ${rise} m`, () => {
    const ground = [...strip(-20, -12, 0, 0), ...strip(-12, -2, 0, rise)];
    const result = plan({ ...drive, ground });
    assert.ok(result.ok);
    assert.ok(Math.abs(result.poses.at(-1).y + 8.605) <= 0.05);
  });
}
test("bay fit rejects a rotated corner inside the pose tolerances", () => {
  const pose = { ...target, direction: undefined };
  const site = { ...drive, start: { ...pose, x: -3.04, heading: pose.heading + 0.018 }, poseCap: 0 };
  assert.equal(plan({ ...site, target: pose }).ok, false);
  assert.equal(plan({ ...site, target: { ...pose, bayFit: undefined } }).ok, true);
});

test("beam precedes a wall on the same chord regardless of input order", () => {
  const beam = wall("beam", -5, -11.68, -1, -11.67, 2);
  const bend = wall("bend", -5, -11.64, -1, -11.63);
  for (const obstacles of [[beam, bend], [bend, beam]]) {
    const result = plan({ ...drive, obstacles, poseCap: 1 });
    assert.deepEqual(result.obstruction, { reason: "headroom", ids: ["beam"] });
  }
});

test("drive gate posts, bend wall and authored step", () => {
  const posts = [wall("left", -6, -12, -4.24, -11.95), wall("right", -1.54, -12, 0, -11.95)];
  assert.ok(plan({ ...drive, obstacles: posts }).ok);
  for (const obstacle of [wall("bend", -4.35, -9.3, -1.65, -9.25),
    wall("gate", -4.35, -12, -3.5, -11.95), wall("inner", -4.6, -11.7, -1.4, -11.65),
    wall("step", -4.35, -11.9, -1.65, -11)]) {
    const result = plan({ ...drive, obstacles: [obstacle] });
    assert.equal(result.ok, false);
    assert.deepEqual(result.ids, [obstacle.id]);
    assert.ok(Number.isFinite(result.pose.heading));
  }
});

test("service truck clears the interior gate with its rear and cannot stop short", () => {
  const truck = { ...van, width: 2.3, height: 3.5, length: 6.4, wheelbase: 4,
    trackWidth: 2.3, rearOverhang: 1.1, frontOverhang: 1.3, kerbRadius: Math.hypot(8.25, 4) };
  const p = { ...start, x: -8, y: -17.3 };
  const site = { start: p, profile: truck, target: { ...p, y: -7.8 }, poseCap: 20 };
  const obstacles = [wall("neighbour", -13, -12, -10, -11.95), wall("gate", -10, -9, -6, -8.95, 3.6)];
  const result = plan({ ...site, obstacles });
  assert.ok(result.poses.at(-1).y - truck.rearOverhang > -9);
  const dead = wall("dead-end", -10, 2.3, -6, 2.4);
  assert.equal(plan({ ...site, target: { ...p, y: -2.8 }, obstacles: [dead] }).ok, false);
});
