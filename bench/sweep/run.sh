#!/usr/bin/env bash
# bash bench/sweep/run.sh FIRST_SEED PROCESSES COUNT CAP
set -euo pipefail
npm ci --ignore-scripts >/dev/null 2>&1
npm run build >/dev/null
echo "machine $(nproc) cpus, $(node --version), $(uptime)"
out=$(mktemp -d)
for ((p = 0; p < $2; p++)); do
  nice -n 10 node bench/sweep/run.js $(($1 + p)) "$3" "$4" >"$out/$p.jsonl" &
done
wait
cat "$out"/*.jsonl
echo "done $(uptime)"
