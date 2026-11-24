"""Evaluate the real CTX DEM as the rover's prior, next to our simulated prior.

The CTX crop of each patch (20 m cells, mean offset to HiRISE removed) is interpolated onto
the 1 m grid and passed through the same traversability function. Prints prior slope, cost
and hazard error rates for both priors, then drives the demo mission on each.
Needs the files from fetch_dem.sh and fetch_ctx.sh.

    python scripts/ctx_as_prior.py
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from scipy.ndimage import map_coordinates

from ctx_error import BLOCK, WINDOWS, crop_ctx
from dem_io import read_dem
from marsscout.belief import Belief, Truth, make_prior, prior_error_rates, prior_uncertainty
from marsscout.config import load_config
from marsscout.planners import astar, path_cost
from marsscout.sim import run_mission, to_cell
from marsscout.terrain import Terrain, load_dem, resample_to_square
from marsscout.traversability import slope_deg, traversability_maps

SEEDS = range(5)


def ctx_prior(name: str, cfg: dict) -> Belief:
    hirise = read_dem(Path(f"data/raw/jezero_{name}_2km.tif"))
    ctx = crop_ctx(WINDOWS[name])
    ctx -= (ctx - hirise.reshape(ctx.shape[0], BLOCK, ctx.shape[1], BLOCK).mean(axis=(1, 3))).mean()

    # Each CTX value sits at its cell's centre; interpolate to the HiRISE pixels, then to square 1 m cells.
    rows = (np.arange(hirise.shape[0]) + 0.5) / BLOCK - 0.5
    cols = (np.arange(hirise.shape[1]) + 0.5) / BLOCK - 0.5
    fine = map_coordinates(ctx, np.meshgrid(rows, cols, indexing="ij"), order=1, mode="nearest")
    cell_x_m = float(np.load(cfg["terrain"]["dem_file"])["cell_x_m"])
    terrain = Terrain(resample_to_square(fine, cell_x_m, 1.0, cfg["terrain"]["cell_m"]), cfg["terrain"]["cell_m"])

    trav = cfg["traversability"]
    uncertainty = prior_uncertainty(terrain.height, terrain.cell_m, cfg["prior"]["uncertainty_mode"], trav["max_slope_deg"])
    return Belief(terrain, uncertainty, *traversability_maps(terrain, **trav))


def describe(label: str, prior: Belief, truth: Truth) -> None:
    slope = slope_deg(prior.terrain.height, prior.terrain.cell_m)
    rates = prior_error_rates(prior.hazard, truth.hazard)
    error = prior.terrain.height - truth.terrain.height
    print(f"  {label:18s} height error std {error.std():.2f} m | slope median {np.median(slope):.2f}, p95 {np.percentile(slope, 95):.2f} deg"
          f" | median cost {np.median(prior.cost[~prior.hazard]):.3f} | hazard {rates['prior_hazard_pct']:.3f} %"
          f" | missed {100 * rates['missed_rate']:.1f} % | false {100 * rates['false_rate']:.1f} %"
          f" | uncertainty mean {prior.uncertainty.mean():.3f}")


def drive(label: str, prior: Belief, truth: Truth, cfg: dict) -> None:
    start, goal = (to_cell(cfg["mission"][key], truth.terrain.cell_m) for key in ("start_m", "goal_m"))
    plan = astar(prior.cost, start, goal)
    believed, actual = path_cost(prior.cost, plan), path_cost(truth.cost, plan)
    result = run_mission(truth, prior, cfg["mission"])
    print(f"  {label:18s} first plan believed {believed:.1f}, true {actual:.1f} | mission: reached goal {result.reached_goal}, "
          f"{result.steps} steps, true path cost {path_cost(truth.cost, result.path):.1f}, risk events {result.risk_events}")


def main() -> None:
    for name in WINDOWS:
        cfg = load_config("configs/default.yaml", name)
        terrain = load_dem(cfg["terrain"]["dem_file"])
        truth = Truth.from_terrain(terrain, cfg["traversability"])
        slope = slope_deg(terrain.height, terrain.cell_m)
        print(f"\n{name}: truth slope median {np.median(slope):.2f}, p95 {np.percentile(slope, 95):.2f} deg, "
              f"median cost {np.median(truth.cost[~truth.hazard]):.3f}, hazard {100 * truth.hazard.mean():.3f} %")
        simulated = [make_prior(terrain, cfg["prior"], cfg["traversability"], seed) for seed in SEEDS]
        for seed, prior in zip(SEEDS, simulated):
            describe(f"simulated, seed {seed}", prior, truth)
        real = ctx_prior(name, cfg)
        describe("real CTX", real, truth)
        best = astar(truth.cost, *(to_cell(cfg["mission"][key], terrain.cell_m) for key in ("start_m", "goal_m")))
        print(f"  best route on the true map: cost {path_cost(truth.cost, best):.1f}")
        drive("simulated, seed 0", simulated[0], truth, cfg)
        drive("real CTX", real, truth, cfg)


if __name__ == "__main__":
    main()
