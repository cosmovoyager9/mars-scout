"""How wrong is the prior? For each DEM patch: slope, driving cost and hazard error rates of
the real CTX prior and of the simulated prior over several seeds, next to the truth, plus a
side-by-side figure (truth vs. CTX prior).

    python scripts/prior_stats.py
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from marsscout.belief import Belief, Truth, prior_error_rates, prior_from_config
from marsscout.config import load_config
from marsscout.terrain import load_dem
from marsscout.traversability import slope_deg

PATCHES = ("landing", "rough", "rugged")
SEEDS = range(5)


def save_figure(name: str, truth: Truth, prior: Belief) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(10, 10))
    cell_m = truth.terrain.cell_m
    for ax, height, title in (
        (axes[0, 0], truth.terrain.height, "truth slope (deg)"),
        (axes[0, 1], prior.terrain.height, "CTX prior slope (deg)"),
    ):
        image = ax.imshow(slope_deg(height, cell_m), cmap="viridis", vmin=0, vmax=35.0)
        ax.set_title(title)
    fig.colorbar(image, ax=axes[0, :], shrink=0.8)
    axes[1, 0].imshow(truth.hazard, cmap="Greys", interpolation="nearest")
    axes[1, 0].set_title("truth hazards")
    axes[1, 1].imshow(prior.hazard, cmap="Greys", interpolation="nearest")
    axes[1, 1].set_title("CTX prior hazards")
    fig.suptitle(f"{name} patch: truth vs. prior")
    fig.savefig(f"docs/figures/{name}_prior_vs_truth.png", dpi=110)
    plt.close(fig)


def describe(label: str, prior: Belief, truth: Truth) -> None:
    slope = slope_deg(prior.terrain.height, prior.terrain.cell_m)
    rates = prior_error_rates(prior.hazard, truth.hazard)
    error = prior.terrain.height - truth.terrain.height
    print(
        f"  {label:17s} height error std {error.std():.2f} m | slope median {np.median(slope):.2f}, p95 "
        f"{np.percentile(slope, 95):.2f} deg"
        f" | median cost {np.median(prior.ground[~prior.hazard]):.3f} | hazard "
        f"{rates['prior_hazard_pct']:.3f} %"
        f" | missed {100 * rates['missed_rate']:.1f} % | false {100 * rates['false_rate']:.1f} %"
    )


def main() -> None:
    for name in PATCHES:
        cfg = load_config("configs/default.yaml", name)
        trav_cfg, prior_cfg = cfg["traversability"], cfg["prior"]
        terrain = load_dem(cfg["terrain"]["dem_file"])
        truth = Truth.from_terrain(terrain, trav_cfg, cfg["footprint"])
        slope = slope_deg(terrain.height, terrain.cell_m)
        print(
            f"\n{name}: truth slope median {np.median(slope):.2f}, p95 {np.percentile(slope, 95):.2f} deg, "
            f"median cost {np.median(truth.ground[~truth.hazard]):.3f}, hazard "
            f"{100 * truth.hazard.mean():.3f} %"
        )
        print(f"  prior settings: {prior_cfg}")

        ctx = prior_from_config(terrain, {**prior_cfg, "source": "ctx"}, trav_cfg, 0, cfg["footprint"])
        describe("real CTX", ctx, truth)
        save_figure(name, truth, ctx)
        for seed in SEEDS:
            describe(
                f"simulated, seed {seed}",
                prior_from_config(
                    terrain, {**prior_cfg, "source": "simulated"}, trav_cfg, seed, cfg["footprint"]
                ),
                truth,
            )


if __name__ == "__main__":
    main()
