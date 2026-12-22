// Measure only plan(), using the same level entrance as the home page.
// Verify the published answers outside the timed intervals.
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { arch, cpus, platform, release } from "node:os";
import { fileURLToPath } from "node:url";
import { plan } from "../dist/index.js";
import { drive } from "../site/drive.mjs";

const root = fileURLToPath(new URL("../", import.meta.url));
const examples = execFileSync(process.execPath, ["--test", "--test-reporter=tap", "test/examples.mjs"],
  { cwd: root, encoding: "utf8" });
const matches = examples.match(/^ok \d+ - README example \d+\s*$/gm);
assert.equal(matches?.length, 3, "Expected all three published examples to pass");

/** @param {"van" | "car"} vehicle */
function measure(vehicle) {
  const input = drive(vehicle, 3.2);
  const reference = plan(input);
  assert.ok(reference.ok, vehicle);
  const times = [];
  const deadline = performance.now() + 28_000;
  do {
    const start = performance.now();
    const route = plan(input);
    times.push(performance.now() - start);
    assert.deepEqual(route, reference);
  } while (performance.now() < deadline || times.length < 3);
  times.sort((a, b) => a - b);
  const middle = Math.floor(times.length / 2);
  const median = (times[middle] + times[Math.floor((times.length - 1) / 2)]) / 2;
  assert.ok(median > 0);
  return [median.toFixed(2), (1000 / median).toFixed(2)].join(" | ");
}

const van = measure("van");
const car = measure("car");
const cpu = cpus();
const machine = `${platform()} ${release()} ${arch()}, ${cpu[0].model}, ${cpu.length} logical CPUs`;
console.log(`${machine}, Node.js ${process.version}.

| Vehicle | Median ms | Plans/s |
| --- | ---: | ---: |
| Transit Custom | ${van} |
| Yaris | ${car} |

${matches.length} of 3 published examples matched their printed answers.`);
