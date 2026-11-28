"""Summarise a benchmark run by the analysis plan (docs/ANALYSIS_PLAN.md).

Prints, per patch, with and without map correction: the paired route-cost difference of each
scouting strategy against no helicopter (mean with a 95 % bootstrap interval), then the mean of
every metric per strategy. The primary result is the rough patch with map correction.

    python scripts/summarize_benchmark.py --name main
    python scripts/summarize_benchmark.py --name main --patches rough --pairs 15    # sensitivity baseline
    python scripts/summarize_benchmark.py --name main --patches rugged --without 26 35 45 47
"""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

from marsscout.metrics import paired_bootstrap

STRATEGIES = ("none", "fixed_lookahead", "most_unseen")
CORRECTIONS = ("corrected", "uncorrected")
PATCHES = ("rough", "rugged", "landing")  # rough first: it carries the primary question
MEANS = ("wasted_cost", "wasted_length", "exposure_m", "flights", "flown_m", "steps", "replans")
COUNTS = ("failed", "hazard_entries", "blocked_cells", "back_out_steps", "in_excluded_box")


def usable(row: dict) -> bool:
    """A route cost only means something if the rover arrived without a hazard under its body."""
    return row["failed"] == "False" and row["hazard_entries"] == "0"


def load_run(
    folder: Path, patches: list[str] | None = None, pairs: int | None = None, without: tuple[int, ...] = ()
) -> tuple[dict, dict]:
    """Missions as (patch, strategy, map correction) -> pair -> row, and the reference route's cost as
    patch -> pair -> cost (only pairs that have a route on the true map), optionally for some patches,
    the first `pairs` pairs, and without some pairs."""
    missions: dict = defaultdict(dict)
    with open(folder / "missions.csv", newline="") as f:
        for row in csv.DictReader(f):
            keep = (pairs is None or int(row["pair"]) < pairs) and int(row["pair"]) not in without
            if (not patches or row["patch"] in patches) and keep:
                missions[row["patch"], row["strategy"], row["map_correction"]][int(row["pair"])] = row
    reference = {}
    for patch in {key[0] for key in missions}:
        with open(folder / f"pairs_{patch}.csv", newline="") as f:
            reference[patch] = {
                int(row["pair"]): float(row["reference_cost"])
                for row in csv.DictReader(f)
                if row["reference_cost"] != "nan" and int(row["pair"]) in missions[patch, "none", "corrected"]
            }
    return missions, reference


def paired_stats(
    missions: dict, patch: str, a: tuple[str, str], b: tuple[str, str], reference: dict
) -> dict | None:
    """Route cost of setting a minus setting b on the same pairs: mean and 95 % interval in % of the
    reference route's cost, mean in cost units, pairs used and left out. None if no pair is usable."""
    rows_a, rows_b = missions[(patch, *a)], missions[(patch, *b)]
    pairs = sorted(set(rows_a) & set(rows_b))
    kept = [i for i in pairs if usable(rows_a[i]) and usable(rows_b[i])]
    if not kept:
        return None
    gap = np.array([float(rows_a[i]["true_cost"]) - float(rows_b[i]["true_cost"]) for i in kept])
    mean, low, high = paired_bootstrap(100 * gap / np.array([reference[patch][i] for i in kept]))
    return {
        "mean": mean,
        "low": low,
        "high": high,
        "cost_units": float(gap.mean()),
        "used": len(kept),
        "left_out": len(pairs) - len(kept),
    }


def paired(missions: dict, patch: str, a: tuple[str, str], b: tuple[str, str], reference: dict) -> str:
    stats = paired_stats(missions, patch, a, b, reference)
    if stats is None:
        return "no usable pairs"
    return (
        "{mean:+.2f} % of reference-route cost, 95 % CI [{low:+.2f}, {high:+.2f}]; {cost_units:+.1f} cost "
        "units; "
        "{used} pairs used, {left_out} left out"
    ).format(**stats)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--patches", nargs="+")
    parser.add_argument("--pairs", type=int, help="use only the first N pairs")
    parser.add_argument("--without", type=int, nargs="+", default=(), help="leave these pairs out")
    args = parser.parse_args()
    missions, reference = load_run(
        Path("results/benchmark") / args.name, args.patches, args.pairs, tuple(args.without)
    )

    for patch in (p for p in PATCHES if p in reference):
        print(f"\n{patch} patch: {len(reference[patch])} pairs have a route on the true map")
        for correction in CORRECTIONS:
            role = "PRIMARY" if (patch, correction) == ("rough", "corrected") else "secondary"
            print(
                f"\n== {patch} patch, map {correction} ({role}): route cost against no helicopter, paired by "
                "start/goal pair"
            )
            for strategy in STRATEGIES[1:]:
                print(
                    f"  {strategy:15s} - none: "
                    f"{paired(missions, patch, (strategy, correction), ('none', correction), reference)}"
                )
            between = paired(
                missions, patch, ("most_unseen", correction), ("fixed_lookahead", correction), reference
            )
            print(f"  most_unseen - fixed_lookahead: {between}")
            for strategy in STRATEGIES:
                rows = list(missions[patch, strategy, correction].values())
                means = ", ".join(
                    f"{name} {np.nanmean([float(row[name]) for row in rows]):.4g}" for name in MEANS
                )
                counts = ", ".join(
                    f"{name} {sum(row[name] not in ('False', '0') for row in rows)}" for name in COUNTS
                )
                print(f"  {strategy:15s} {len(rows)} missions | missions with: {counts} | means: {means}")
        print(f"\n== {patch} patch (secondary): map corrected against uncorrected, same strategy")
        for strategy in STRATEGIES:
            print(
                f"  {strategy:15s}: "
                f"{paired(missions, patch, (strategy, 'corrected'), (strategy, 'uncorrected'), reference)}"
            )


if __name__ == "__main__":
    main()
