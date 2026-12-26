// node bench/sweep/run.js SEED COUNT CAP: one JSON line for each random court.
import { plan } from "../../dist/index.js";
import { layout, randoms, site } from "./sites.js";

const [seed, count, cap] = process.argv.slice(2).map(Number);
const random = randoms(seed);
for (let i = 0; i < count; i++) {
  const l = layout(random);
  const s = site(l);
  const at = performance.now();
  const r = plan({ ...s, poseCap: cap });
  console.log(JSON.stringify({ seed, i, kind: l.kind, reverse: l.reverse, double: l.double, gate: l.gate, door: l.door,
    bw: l.bw, bl: l.bl, court: [l.court.w, l.court.h],
    m2: Math.round(l.free.reduce((sum, [, , w, h]) => sum + w * h, 0)), ok: r.ok, poses: r.poseCount,
    ms: Math.round(performance.now() - at), ...(r.ok ? { m: Math.round(r.length * 10) / 10,
      gears: r.directionChanges } : { termination: r.termination, targetFree: r.targetFree,
      reason: r.obstruction?.reason }) }));
}
