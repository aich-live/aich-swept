// Time only planning. Fingerprint the complete result including the envelope.
// An optional site name selects one call for CPU profiling.
import { createHash } from "node:crypto";
import { plan } from "../dist/index.js";
import { cases } from "./sites.js";
import { replay } from "./replay.js";

const only = process.argv[2];
if (only && !cases.some(([id]) => id === only)) throw Error("Unknown site");
for (const [id, site] of cases) {
  if (only && only !== id) continue;
  const times = [];
  for (let i = 0; i < (only ? 1 : 3); i++) {
    const start = performance.now();
    const r = plan(site);
    times.push(performance.now() - start);
    if (r.ok) replay(site, r);
    const hash = createHash("sha256").update(JSON.stringify(r)).digest("hex");
    console.log(id, times.at(-1), r.poseCount, r.ok ? [r.length, r.directionChanges] : r.obstruction, hash);
  }
  console.log(id, "median", times.sort((a, b) => a - b)[times.length >> 1]);
}
