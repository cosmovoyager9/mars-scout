"""Summarise a benchmark run by the analysis plan in docs/REPORT_NOTES.md (fixed before any run).

Prints, per patch and planner: the paired route-cost difference of each scouting strategy
against no helicopter (mean with a 95 % bootstrap interval), then the mean of every metric
per strategy. The primary result is rough patch + bias-corrected planner.

    python scripts/summarize_benchmark.py --name main
"""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

from marsscout.metrics import paired_bootstrap

STRATEGIES = ("none", "fixed_lookahead", "uncertainty_driven")
PLANNERS = ("bias_corrected", "prior")
MEANS = ("wasted_cost", "wasted_length", "exposure_2_3_m", "exposure_1_2_m", "exposure_5_6_m", "flights", "flown_m", "steps", "replans")
COUNTS = ("failed", "hazard_entries", "in_excluded_box")


def usable(row: dict) -> bool:
    """A route cost only means something if the rover arrived without entering a hazard."""
    return row["failed"] == "False" and row["hazard_entries"] == "0"


def paired(missions: dict, patch: str, a: tuple[str, str], b: tuple[str, str], best: dict) -> str:
    """Route cost of setting a minus setting b on the same pairs, in % of the best route's cost and in cost units."""
    pairs = sorted(set(missions[patch, *a]) & set(missions[patch, *b]))
    kept = [i for i in pairs if usable(missions[patch, *a][i]) and usable(missions[patch, *b][i])]
    if not kept:
        return f"no usable pairs ({len(pairs)} run)"
    gap = np.array([float(missions[patch, *a][i]["true_cost"]) - float(missions[patch, *b][i]["true_cost"]) for i in kept])
    mean, low, high = paired_bootstrap(100 * gap / np.array([best[patch][i] for i in kept]))
    return (f"{mean:+.2f} % of best-route cost, 95 % CI [{low:+.2f}, {high:+.2f}]; {gap.mean():+.1f} cost units; "
            f"{len(kept)} pairs used, {len(pairs) - len(kept)} left out")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    args = parser.parse_args()
    folder = Path("results/benchmark") / args.name

    missions: dict = defaultdict(dict)  # (patch, strategy, planner) -> pair -> row
    with open(folder / "missions.csv", newline="") as f:
        for row in csv.DictReader(f):
            missions[row["patch"], row["strategy"], row["unseen_cost"]][int(row["pair"])] = row
    patches = sorted({key[0] for key in missions}, reverse=True)  # rough first: it carries the primary question
    best = {}
    for patch in patches:
        with open(folder / f"pairs_{patch}.csv", newline="") as f:
            best[patch] = {int(row["pair"]): float(row["best_cost"]) for row in csv.DictReader(f)}

    for patch in patches:
        for planner in PLANNERS:
            primary = " (PRIMARY)" if (patch, planner) == ("rough", "bias_corrected") else " (secondary)"
            print(f"\n== {patch} patch, planner {planner}{primary}: route cost against no helicopter, paired by start/goal pair")
            for strategy in STRATEGIES[1:]:
                print(f"  {strategy:18s} - none: {paired(missions, patch, (strategy, planner), ('none', planner), best)}")
            print(f"  uncertainty_driven - fixed_lookahead: "
                  f"{paired(missions, patch, ('uncertainty_driven', planner), ('fixed_lookahead', planner), best)}")
            for strategy in STRATEGIES:
                rows = list(missions[patch, strategy, planner].values())
                means = ", ".join(f"{name} {np.nanmean([float(row[name]) for row in rows]):.4g}" for name in MEANS)
                counts = ", ".join(f"{name} {sum(row[name] not in ('False', '0') for row in rows)}" for name in COUNTS)
                print(f"  {strategy:18s} {len(rows)} missions | missions with: {counts} | means: {means}")
        print(f"\n== {patch} patch (secondary): bias-corrected planner against the uncorrected one, same strategy")
        for strategy in STRATEGIES:
            print(f"  {strategy:18s}: {paired(missions, patch, (strategy, 'bias_corrected'), (strategy, 'prior'), best)}")


if __name__ == "__main__":
    main()
