"""Summarise a benchmark run by the analysis plan in docs/REPORT_NOTES.md (fixed before any run).

Prints, per patch and planner: the paired route-cost difference of each scouting strategy
against no helicopter (mean with a 95 % bootstrap interval), then the mean of every metric
per strategy. The primary result is rough patch + bias-corrected planner.

    python scripts/summarize_benchmark.py --name main
    python scripts/summarize_benchmark.py --name main --patches rough --pairs 15    # baseline of the sensitivity runs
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
COUNTS = ("failed", "hazard_entries", "centre_hazard_entries", "margin_entries", "blocked_cells", "back_out_steps", "in_excluded_box")


def usable(row: dict) -> bool:
    """A route cost only means something if the rover arrived without entering a hazard."""
    return row["failed"] == "False" and row["hazard_entries"] == "0"


def load_run(folder: Path, patches: list[str] | None = None, pairs: int | None = None) -> tuple[dict, dict]:
    """Missions as (patch, strategy, planner) -> pair -> row, and best-route cost as patch -> pair -> cost
    (only pairs that have a route on the true map), optionally for some patches and the first `pairs` pairs."""
    missions: dict = defaultdict(dict)
    with open(folder / "missions.csv", newline="") as f:
        for row in csv.DictReader(f):
            if (not patches or row["patch"] in patches) and (pairs is None or int(row["pair"]) < pairs):
                missions[row["patch"], row["strategy"], row["unseen_cost"]][int(row["pair"])] = row
    best = {}
    for patch in {key[0] for key in missions}:
        with open(folder / f"pairs_{patch}.csv", newline="") as f:
            best[patch] = {int(row["pair"]): float(row["best_cost"]) for row in csv.DictReader(f)
                           if row["best_cost"] != "nan" and (pairs is None or int(row["pair"]) < pairs)}
    return missions, best


def paired_stats(missions: dict, patch: str, a: tuple[str, str], b: tuple[str, str], best: dict) -> dict | None:
    """Route cost of setting a minus setting b on the same pairs: mean and 95 % interval in % of the best
    route's cost, mean in cost units, pairs used and left out. None if no pair is usable."""
    pairs = sorted(set(missions[patch, *a]) & set(missions[patch, *b]))
    kept = [i for i in pairs if usable(missions[patch, *a][i]) and usable(missions[patch, *b][i])]
    if not kept:
        return None
    gap = np.array([float(missions[patch, *a][i]["true_cost"]) - float(missions[patch, *b][i]["true_cost"]) for i in kept])
    mean, low, high = paired_bootstrap(100 * gap / np.array([best[patch][i] for i in kept]))
    return {"mean": mean, "low": low, "high": high, "cost_units": float(gap.mean()), "used": len(kept), "left_out": len(pairs) - len(kept)}


def paired(missions: dict, patch: str, a: tuple[str, str], b: tuple[str, str], best: dict) -> str:
    stats = paired_stats(missions, patch, a, b, best)
    if stats is None:
        return "no usable pairs"
    return ("{mean:+.2f} % of best-route cost, 95 % CI [{low:+.2f}, {high:+.2f}]; {cost_units:+.1f} cost units; "
            "{used} pairs used, {left_out} left out").format(**stats)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--patches", nargs="+")
    parser.add_argument("--pairs", type=int, help="use only the first N pairs")
    args = parser.parse_args()
    missions, best = load_run(Path("results/benchmark") / args.name, args.patches, args.pairs)
    patches = sorted(best, reverse=True)  # rough first: it carries the primary question

    for patch in patches:
        print(f"\n{patch} patch: {len(best[patch])} pairs have a route on the true map")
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
