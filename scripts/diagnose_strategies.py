"""Why does the uncertainty-driven strategy not beat the fixed look-ahead? Evidence from a benchmark run.

Three checks, per patch (bias-corrected planner):
  1. Does the belief's starting uncertainty tell where the orbital map is wrong? Correlation, over
     drivable cells, between the uncertainty and the size of the prior's cost error.
  2. How much does the uncertainty vary along a route? If it is nearly the same everywhere, "the
     flight over the most uncertain part of the plan" is just the flight over the longest unseen part.
  3. Do the two strategies fly different flights? Length of the scanning leg, and how much of the
     ground one strategy scanned the other scanned too.

    python scripts/diagnose_strategies.py --name main | tee results/benchmark/main/strategies.txt
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.stats import spearmanr

from marsscout.belief import Truth, prior_from_config
from marsscout.config import load_config
from marsscout.terrain import from_config
from summarize_benchmark import load_run

STRATEGIES = ("fixed_lookahead", "uncertainty_driven")


def scanned(flights: np.ndarray, shape: tuple[int, int], radius_cells: float) -> np.ndarray:
    """Cells within the scan radius of any flight leg."""
    on_leg = np.zeros(shape, dtype=bool)
    for flight in flights:
        for a, b in zip(flight, flight[1:]):
            steps = int(np.ceil(np.hypot(*(b - a)))) + 1
            rows, cols = np.rint(np.linspace(a, b, steps)).astype(int).T
            on_leg[rows, cols] = True
    return distance_transform_edt(~on_leg) <= radius_cells if on_leg.any() else on_leg


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--name", required=True)
    parser.add_argument("--planner", default="bias_corrected")
    args = parser.parse_args()
    folder = Path("results/benchmark") / args.name
    missions, best = load_run(folder)

    for patch in sorted(best, reverse=True):
        cfg = load_config("configs/default.yaml", patch)
        terrain = from_config(cfg["terrain"], cfg["seed"])
        truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
        prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])
        radius = cfg["helicopter"]["scan_radius_m"] / terrain.cell_m
        print(f"\n{patch} patch, run {args.name}, planner {args.planner}")

        drivable = np.isfinite(truth.ground) & np.isfinite(prior.ground)
        error = np.abs(truth.ground[drivable] - prior.ground[drivable])
        sample = np.random.default_rng(0).choice(error.size, 200_000, replace=False)
        rho = spearmanr(prior.uncertainty[drivable][sample], error[sample]).statistic
        missed = truth.hazard & ~prior.hazard
        print(f"  1. starting uncertainty against the prior's cost error, drivable cells: rank correlation {rho:+.3f}; "
              f"mean uncertainty on true hazards the prior missed {prior.uncertainty[missed].mean():.3f}, on all other cells {prior.uncertainty[~missed].mean():.3f}")
        print(f"     uncertainty over the patch: 5th / 50th / 95th percentile {np.percentile(prior.uncertainty, 5):.3f} / {np.median(prior.uncertainty):.3f} / {np.percentile(prior.uncertainty, 95):.3f}")

        spread, legs, shared = [], {s: [] for s in STRATEGIES}, []
        for pair in sorted(best[patch]):
            routes = {s: np.load(folder / "routes" / f"{patch}_{pair:02d}_{s}_{args.planner}.npz") for s in STRATEGIES}
            rows, cols = np.rint(routes["fixed_lookahead"]["track"]).astype(int).T
            along = prior.uncertainty[rows, cols]
            spread.append(along.std() / along.mean())
            for s in STRATEGIES:
                legs[s] += [float(np.hypot(*(f[1] - f[0]))) * terrain.cell_m for f in routes[s]["flights"]]
            a, b = (scanned(routes[s]["flights"], terrain.shape, radius) for s in STRATEGIES)
            if a.any() and b.any():
                shared.append((a & b).sum() / a.sum())
        print(f"  2. starting uncertainty along the driven routes: spread (standard deviation / mean) {np.mean(spread):.3f} on average over {len(spread)} routes")
        print("  3. scanning leg per flight (take-off to target), mean / median: "
              + "; ".join(f"{s} {np.mean(legs[s]):.0f} / {np.median(legs[s]):.0f} m over {len(legs[s])} flights" for s in STRATEGIES))
        print(f"     ground scanned by the fixed look-ahead that the uncertainty-driven strategy scanned too: {100 * np.mean(shared):.0f} % on average")


if __name__ == "__main__":
    main()
