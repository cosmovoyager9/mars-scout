"""Why did choosing flight targets by uncertainty not beat the fixed look-ahead? Evidence, per patch.

The first benchmark gave every unseen cell an uncertainty that rose with the orbital map's slope
(0.5 on flat ground, 1 at the slope limit), and its "uncertainty-driven" strategy flew over the
part of the route where that sum was largest. Three checks:
  1. Does that uncertainty tell where the orbital map is wrong? Correlation, over drivable cells,
     between it and the size of the orbital map's cost error.
  2. How much does it vary along a route? If hardly, the strategy just flies over the longest
     unseen part of the route, which is what it is now called and does: `most_unseen`.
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
from summarize_benchmark import load_run

from marsscout.belief import Truth, prior_from_config
from marsscout.config import load_config
from marsscout.terrain import from_config
from marsscout.traversability import slope_deg

STRATEGIES = ("fixed_lookahead", "most_unseen")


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
    args = parser.parse_args()
    folder = Path("results/benchmark") / args.name
    missions, best = load_run(folder)

    for patch in sorted(best, reverse=True):
        cfg = load_config("configs/default.yaml", patch)
        terrain = from_config(cfg["terrain"])
        truth = Truth.from_terrain(terrain, cfg["traversability"], cfg["footprint"])
        prior = prior_from_config(terrain, cfg["prior"], cfg["traversability"], cfg["seed"], cfg["footprint"])
        radius = cfg["helicopter"]["scan_radius_m"] / terrain.cell_m
        slope = slope_deg(prior.terrain.height, terrain.cell_m)
        uncertainty = 0.5 + 0.5 * np.clip(slope / cfg["traversability"]["max_slope_deg"], 0.0, 1.0)
        print(f"\n{patch} patch, run {args.name}, map corrected")

        drivable = np.isfinite(truth.ground) & np.isfinite(prior.ground)
        error = np.abs(truth.ground[drivable] - prior.ground[drivable])
        sample = np.random.default_rng(0).choice(error.size, 200_000, replace=False)
        rho = spearmanr(uncertainty[drivable][sample], error[sample]).statistic
        missed = truth.hazard & ~prior.hazard
        print(
            "  1. slope-based uncertainty against the prior's cost error, drivable cells: rank correlation "
            f"{rho:+.3f}; "
            f"mean uncertainty on true hazards the prior missed {uncertainty[missed].mean():.3f}, on all "
            f"other cells {uncertainty[~missed].mean():.3f}"
        )
        print(
            "     uncertainty over the patch: 5th / 50th / 95th percentile "
            f"{np.percentile(uncertainty, 5):.3f} / {np.median(uncertainty):.3f} / "
            f"{np.percentile(uncertainty, 95):.3f}"
        )

        spread, legs, shared = [], {s: [] for s in STRATEGIES}, []
        for pair in sorted(best[patch]):
            routes = {
                s: np.load(folder / "routes" / f"{patch}_{pair:02d}_{s}_corrected.npz") for s in STRATEGIES
            }
            rows, cols = np.rint(routes["fixed_lookahead"]["track"]).astype(int).T
            along = uncertainty[rows, cols]
            spread.append(along.std() / along.mean())
            for s in STRATEGIES:
                legs[s] += [float(np.hypot(*(f[1] - f[0]))) * terrain.cell_m for f in routes[s]["flights"]]
            a, b = (scanned(routes[s]["flights"], terrain.shape, radius) for s in STRATEGIES)
            if a.any() and b.any():
                shared.append((a & b).sum() / a.sum())
        print(
            "  2. slope-based uncertainty along the driven routes: spread (standard deviation / mean) "
            f"{np.mean(spread):.3f} on average over {len(spread)} routes"
        )
        print(
            "  3. scanning leg per flight (take-off to target), mean / median: "
            + "; ".join(
                f"{s} {np.mean(legs[s]):.0f} / {np.median(legs[s]):.0f} m over {len(legs[s])} flights"
                for s in STRATEGIES
            )
        )
        print(
            "     ground scanned by the fixed look-ahead that most_unseen scanned too: "
            f"{100 * np.mean(shared):.0f} % on average"
        )


if __name__ == "__main__":
    main()
