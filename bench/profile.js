// Attribute V8 sample hits to disjoint planner phases, innermost match first.
// GC samples indicate memory pressure but cannot measure allocated bytes.
import { readFileSync } from "node:fs";

const { nodes } = JSON.parse(readFileSync(process.argv[2], "utf8"));
const parents = new Map();
for (const node of nodes) {
  for (const id of node.children ?? []) parents.set(id, node);
}

function phase(node) {
  let reeds = false;
  for (let n = node; n; n = parents.get(n.id)) {
    const { functionName: name, url } = n.callFrame;
    if (name === "(garbage collector)") return "GC";
    if (url.endsWith("/dist/ground.js")) return "terrain";
    if (url.endsWith("/dist/sweep.js") && name === "check") return "collision";
    if (url.endsWith("/dist/sweep.js") && name === "receipt") return "receipt";
    if (url.endsWith("/dist/reeds.js")) reeds = true;
    if (!url.endsWith("/dist/search.js")) continue;
    if (name === "expand") return "analytic expansion";
    if (name === "attempt") return "trial traversal";
    if (name === "distance" || (name === "plan" && reeds)) return "heuristic";
    if (name === "plan") return "queue, ranking and expansion";
  }
  return "other";
}

const hits = new Map();
let total = 0;
for (const node of nodes) {
  const key = phase(node);
  hits.set(key, (hits.get(key) ?? 0) + node.hitCount);
  total += node.hitCount;
}
if (!total) throw Error("No samples");
for (const [key, count] of hits) console.log(key, count, (100 * count / total).toFixed(2) + "%");
