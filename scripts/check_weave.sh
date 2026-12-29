#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
out=${1:-results/revision/weave.jsonl}
mkdir -p "$(dirname "$out")"
for seed in 130 131 132; do
    for controller in jerk_aware alternating; do
        python -m pearls.sitl --base 20 --speedup 3 --scenario erratic --controller "$controller" --seed "$seed" --out "$out"
    done
done
for scenario in nominal curved outage; do
    python -m pearls.sitl --base 20 --speedup 3 --scenario "$scenario" --controller alternating --seed 133 --out "$out"
done
