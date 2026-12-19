// Independent midpoint integration with exact chord lengths.
// Enumerate every signed steering word up to depth four.
import test from "node:test";
import assert from "node:assert/strict";
import sin from "@stdlib/math-base-special-sin";
import cos from "@stdlib/math-base-special-cos";
import { reedsShepp, lengthOf } from "../dist/index.js";

const start = { x: 1, y: -2, heading: 0.7 };
function integrate(p, moves, r) {
  let { x, y, heading } = p;
  for (const { steer, distance } of moves) {
    assert.ok([-1, 0, 1].includes(steer));
    const half = steer * distance / (2 * r);
    const chord = half ? distance * sin(half) / half : distance;
    x += chord * cos(heading + half);
    y += chord * sin(heading + half);
    heading += 2 * half;
  }
  return { x, y, heading };
}
function verify(goal, r) {
  const path = reedsShepp(start, goal, r);
  const end = integrate(start, path, r);
  const err = Math.abs(end.x - goal.x) + Math.abs(end.y - goal.y)
    + Math.abs(sin((end.heading - goal.heading) / 2));
  assert.ok(err < 1e-7, JSON.stringify({ goal, end, path }));
  return lengthOf(path);
}

test("dense position and heading grid", () => {
  for (let x = -6; x <= 6; x++) {
    for (let y = -6; y <= 6; y++) {
      for (let h = -12; h <= 12; h++) verify({ x, y, heading: h * Math.PI / 12 }, 1.7);
    }
  }
});

test("no longer than any short combination", () => {
  function visit(p, length, depth) {
    const actual = verify(p, 1);
    assert.ok(actual <= length + 1e-7, JSON.stringify({ p, actual, length }));
    if (!depth) return;
    for (const steer of [0, 1, -1]) {
      for (const distance of [0.4, -0.4, Math.PI / 2, -Math.PI / 2]) {
        visit(integrate(p, [{ steer, distance }], 1), length + Math.abs(distance), depth - 1);
      }
    }
  }
  visit(start, 0, 4);
});
