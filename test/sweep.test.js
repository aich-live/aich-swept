// Exercise the sweep as a command so empty runs and non-reproducible inputs are visible.
// Compare deterministic fields only. The planner's elapsed time depends on the host.
import assert from "node:assert/strict";
import { spawnSync } from "node:child_process";
import { test } from "node:test";

function sweep(...args) {
  return spawnSync(process.execPath, ["bench/sweep/run.js", ...args], { encoding: "utf8" });
}

test("a sweep rejects empty batches and invalid seeds or pose caps", () => {
  for (const args of [["1", "0", "50"], ["4294967296", "2", "50"], ["1", "2", "-1"]]) {
    const run = sweep(...args);
    assert.equal(run.status, 1);
    assert.match(run.stderr, /RangeError: Expected a 32-bit unsigned seed/);
    assert.equal(run.stdout, "");
  }
});

test("repeating a seed preserves every court and its search outcome", () => {
  function batch() {
    const run = sweep("17", "4", "20");
    assert.equal(run.status, 0, run.stderr);
    return run.stdout.trim().split("\n").map(line => {
      const { ms, ...row } = JSON.parse(line);
      assert.ok(Number.isInteger(ms) && ms >= 0);
      assert.ok(row.poses >= 0 && row.poses <= 20);
      assert.equal(row.seed, 17);
      return row;
    });
  }
  const rows = batch();
  assert.deepEqual(rows.map(row => row.i), [0, 1, 2, 3]);
  assert.deepEqual(rows, batch());
});
