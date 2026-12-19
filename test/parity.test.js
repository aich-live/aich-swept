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
// At the foot of a 20% incline the 1.1 m rear overhang needs 220 mm.
const rampDrive = { ...drive, profile: { ...profile, clearance: 0.22 } };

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
    if (rise) assert.equal(plan({ ...drive, ground }).obstruction?.reason, "step");
    const result = plan({ ...(rise ? rampDrive : drive), ground });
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

test("wide drive enters the carport without shunting, tight twin meets the bend wall", () => {
  const bay = { length: 6.3, width: 6.2, sideMargin: 0.3, endMargin: 0.245 };
  const goal = { x: -8.65 + 1.355, y: -4.5, heading: Math.PI, direction: "nose-in", bayFit: bay };
  const posts = [-11.8, -5.5].flatMap(x => [-7.6, -1.4].map(y =>
    wall("post", x - 0.075, y - 0.075, x + 0.075, y + 0.075)));
  const roof = wall("carport", -11.8, -7.6, -5.5, -1.4, 2.5);
  const site = { ...drive, target: goal };
  const wide = plan({ ...site, obstacles: [roof, ...posts] });
  assert.ok(wide.ok);
  assert.equal(wide.directionChanges, 0);
  assert.ok(wide.envelope.length);
  const bend = wall("bend-wall", -4.35, -9.3, -1.65, -9.25);
  const tight = plan({ ...site, obstacles: [bend, { ...roof, bottomM: 2 }] });
  assert.equal(tight.ok, false);
  assert.deepEqual(tight.ids, ["bend-wall"]);
});

test("a buried patch below the sloping driveway leaves the path clear", () => {
  const ground = [...strip(-20, -12, 0, 0), ...strip(-12, -2, 0, 2),
    ...strip(-8.5, -8, 0.1, 0.69, -3.5, -3.1)];
  assert.equal(plan({ ...drive, ground }).obstruction?.reason, "step");
  assert.ok(plan({ ...rampDrive, ground }).ok);
});

test("a callback step at 3 m already touches the front overhang", () => {
  const ground = x => x >= 3 ? 0.2 : 0;
  const p = { x: 0, y: 0, heading: 0 };
  const result = plan({ start: p, target: { ...p, x: 6 }, profile: car, minFeatureWidth: 0.2, ground });
  assert.equal(result.reason, "step");
  assert.equal(result.poseCount, 0);
});

// Express the 40 mm strips as relief above the 20% reference plane.
// This isolates the exposed 5 mm edge with a zero-clearance test profile.
for (const [kind, z, h] of [["step", 0.701, 0.701], ["slope", 0.7015, 0.539]]) {
  for (const tied of [false, true]) {
    test(`exposed ${kind} strip between the wheels, tied supports ${tied}`, () => {
      const heights = tied ? [0.02 - 5e-8, 0.02, 0.02 + 7.5e-8] : [0];
      const layers = heights.flatMap(d => strip(-8.5, -8, z + d - 0.7, h + d - 0.8, -3.02, -2.98));
      const ground = [...strip(-20, -2, 0, 0), ...layers];
      const result = plan({ ...drive, profile: { ...profile, clearance: 0 }, ground });
      assert.equal(result.ok, false);
      assert.equal(result.obstruction.reason, kind === "step" ? "step" : "grade");
    });
  }
}

test("a steep approach is reported as grade before the axle climbs it", () => {
  const ground = [...strip(-20, -12, 0, 0), ...strip(-12, -10, 0, 2 / 3), ...strip(-10, 0, 2 / 3, 2 / 3)];
  const ramp = (x, y) => Math.max(0, Math.min(2, y + 12)) / 3;
  for (const surface of [ground, ramp]) {
    const result = plan({ ...drive, ground: surface, minFeatureWidth: 0.2, poseCap: 1 });
    assert.equal(result.obstruction.reason, "grade");
  }
});

test("a directed bay requires entry through its approach edge", () => {
  const inside = { ...start, y: -9 };
  const result = plan({ ...drive, start: inside, poseCap: 1 });
  assert.equal(result.ok, false);
  const reverse = { ...target, direction: "reverse-in" };
  const approach = { ...start, y: -3 };
  assert.ok(plan({ ...drive, start: approach, target: reverse }).ok);
});
