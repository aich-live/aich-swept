// Run a repeatable set of synthetic parking searches and replay every successful route.
// Report elapsed milliseconds for the planner alone, excluding scene construction and replay.
import { plan } from "../../dist/index.js";
import { replay } from "../replay.js";
import { layout, randoms, site } from "./sites.js";

const args = process.argv.slice(2);
const [seed, count, cap] = args.map(Number);
if (args.length !== 3 || !args.every(s => /^\d+$/.test(s) && Number.isSafeInteger(Number(s)))
    || seed > 0xffffffff || count < 1 || cap < 1) {
  throw new RangeError("Expected a 32-bit unsigned seed, positive count and positive pose cap");
}
const random = randoms(seed);
for (let i = 0; i < count; i++) {
  const sample = layout(random);
  const input = { ...site(sample), poseCap: cap };
  const start = performance.now();
  const result = plan(input);
  const ms = Math.round(performance.now() - start);
  if (result.ok) replay(input, result);
  const { kind, reverse, double, gate, door, bw, bl, court, free } = sample;
  const outcome = result.ok
    ? { m: Math.round(result.length * 10) / 10, gears: result.directionChanges }
    : { termination: result.termination, targetFree: result.targetFree, reason: result.obstruction?.reason };
  console.log(JSON.stringify({
    seed, i, kind, reverse, double, gate, door, bw, bl, court: [court.w, court.h],
    m2: Math.round(free.reduce((sum, [, , w, h]) => sum + w * h, 0)),
    ok: result.ok, poses: result.poseCount, ms, ...outcome,
  }));
}
