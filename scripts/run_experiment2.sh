#!/usr/bin/env bash
# Experiment 2: both sensing-radius variants, one after another (never in parallel), both patches, all pairs.
# Output: results/benchmark/exp2_<variant>/. Rerunning skips finished missions.
set -euo pipefail
for variant in sensor_10 sensor_5; do
    python scripts/run_benchmark.py --name "exp2_$variant" --variants configs/experiment2.yaml --variant "$variant" "$@"
done
