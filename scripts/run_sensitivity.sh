#!/usr/bin/env bash
# All sensitivity variants, one after another (never in parallel): rough patch, first 15 pairs.
# Output: results/benchmark/sens_<variant>/. Rerunning skips finished missions.
set -euo pipefail
for variant in $(grep -o '^[a-z][^:]*' configs/sensitivity.yaml); do
    python scripts/run_benchmark.py --name "sens_$variant" --variant "$variant" --patches rough --pairs 15
done
