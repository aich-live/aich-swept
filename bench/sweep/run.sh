#!/usr/bin/env bash
# Run consecutive seeds against an existing build. Only print complete batches, in seed order.
set -euo pipefail
cd "$(dirname "$0")/../.."
if [[ $# != 4 || ! $1 =~ ^(0|[1-9][0-9]{0,9})$ || ! $2 =~ ^[1-9][0-9]{0,9}$ ]]; then
  echo "Usage: bash bench/sweep/run.sh FIRST_SEED PROCESSES COUNT CAP" >&2
  exit 2
fi
if (( $1 + $2 > 4294967296 || $2 > $(node -p "require('node:os').availableParallelism()") )); then
  echo "Seed range or available parallelism exceeded" >&2
  exit 2
fi
out=$(mktemp -d)
trap 'rm -f "$out"/*.jsonl; rmdir "$out"' EXIT
pids=()
for ((p = 0; p < $2; p++)); do
  node bench/sweep/run.js "$(($1 + p))" "$3" "$4" >"$out/$p.jsonl" &
  pids+=("$!")
done
failed=0
for pid in "${pids[@]}"; do
  wait "$pid" || failed=1
done
if ((failed)); then
  exit 1
fi
for ((p = 0; p < $2; p++)); do
  cat "$out/$p.jsonl"
done
