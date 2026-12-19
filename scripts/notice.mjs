// Regenerate the dependency section from npm's production dependency graph.
// Run with node scripts/notice.mjs from the package root.
import { readFileSync, writeFileSync } from "node:fs";

const { packages } = JSON.parse(readFileSync("package-lock.json", "utf8"));
const heading = "Production dependencies";
const prefix = readFileSync("NOTICE", "utf8").split(heading)[0].trimEnd();
const entries = [];
for (const [path, pkg] of Object.entries(packages)) {
  if (!path || pkg.dev) continue;
  if (!pkg.license) throw new Error(`Missing licence for ${path}`);
  const name = path.split("node_modules/").at(-1);
  entries.push(`${name}@${pkg.version}  ${pkg.license}`);
}
writeFileSync("NOTICE", [prefix, "", heading, ...entries.sort(), ""].join("\n"));
