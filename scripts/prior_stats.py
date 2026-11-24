"""How wrong is the prior? Hazard error rates and typical driving cost (believed vs. true)
for both DEM patches over several seeds, plus a side-by-side figure (truth vs. prior heights and hazards) for seed 0.

    python scripts/prior_stats.py
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from marsscout.belief import make_prior, prior_error_rates
from marsscout.config import load_config
from marsscout.terrain import load_dem
from marsscout.traversability import slope_deg, traversability_maps

PATCHES = ("landing", "rough")
SEEDS = range(5)


def save_figure(name: str, truth_height, prior_height, truth_hazard, prior_hazard, cell_m: float) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(10, 10))
    vmax = 35.0
    for ax, height, title in ((axes[0, 0], truth_height, "truth slope (deg)"), (axes[0, 1], prior_height, "prior slope (deg)")):
        image = ax.imshow(slope_deg(height, cell_m), cmap="viridis", vmin=0, vmax=vmax)
        ax.set_title(title)
    fig.colorbar(image, ax=axes[0, :], shrink=0.8)
    axes[1, 0].imshow(truth_hazard, cmap="Greys", interpolation="nearest")
    axes[1, 0].set_title("truth hazards")
    axes[1, 1].imshow(prior_hazard, cmap="Greys", interpolation="nearest")
    axes[1, 1].set_title("prior hazards (seed 0)")
    fig.suptitle(f"{name} patch: truth vs. prior")
    fig.savefig(f"docs/figures/step6_prior_{name}.png", dpi=110)
    plt.close(fig)


def main() -> None:
    for name in PATCHES:
        cfg = load_config("configs/default.yaml", name)
        trav_cfg, prior_cfg = cfg["traversability"], cfg["prior"]
        truth = load_dem(cfg["terrain"]["dem_file"])
        print(f"\n{name} prior: {prior_cfg}")
        truth_cost, truth_hazard = traversability_maps(truth, **trav_cfg)
        print(f"{name}: truth hazard {100 * truth_hazard.mean():.3f} %, "
              f"median cost {np.median(truth_cost[~truth_hazard]):.3f}")
        for seed in SEEDS:
            prior = make_prior(truth, prior_cfg, trav_cfg, seed)
            rates = prior_error_rates(prior.hazard, truth_hazard)
            print(f"  seed {seed}: prior hazard {rates['prior_hazard_pct']:.3f} %, "
                  f"missed {100 * rates['missed_rate']:.1f} % of true hazards, "
                  f"false {100 * rates['false_rate']:.1f} % of prior hazards, "
                  f"median cost {np.median(prior.cost[~prior.hazard]):.3f}, "
                  f"uncertainty mean {prior.uncertainty.mean():.3f}")
            if seed == 0:
                save_figure(name, truth.height, prior.terrain.height, truth_hazard, prior.hazard, truth.cell_m)


if __name__ == "__main__":
    main()
