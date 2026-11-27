"""Slope and hazard statistics for the DEM patches, plus a hazard map figure for each.

Prints slope percentiles, then how much of each patch each limit flags, for both step
definitions (raw neighbour difference vs. the detrended step we use) and three roughness limits,
and how much of each patch the helicopter could land on.

    python scripts/patch_stats.py
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from marsscout.belief import Truth
from marsscout.config import load_config
from marsscout.helicopter import safe_pads
from marsscout.terrain import load_dem
from marsscout.traversability import (
    NEIGHBOUR_OFFSETS,
    roughness_m,
    slope_deg,
    step_height_m,
)

PATCHES = ("landing", "rough", "rugged")
ROUGHNESS_LIMITS = (0.05, 0.10, 0.20)


def raw_step_m(height: np.ndarray) -> np.ndarray:
    step = np.zeros_like(height)
    for d_row, d_col in NEIGHBOUR_OFFSETS:
        neighbour = np.roll(height, (-d_row, -d_col), axis=(0, 1))
        step[1:-1, 1:-1] = np.maximum(step, np.abs(neighbour - height))[
            1:-1, 1:-1
        ]  # the border would wrap around
    return step


def percent(mask: np.ndarray) -> str:
    return f"{100 * mask.mean():7.3f} %"


def save_figure(name: str, hazard: np.ndarray) -> None:
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.imshow(hazard, cmap="Greys", interpolation="nearest")
    ax.set_title(f"{name} patch: hazard cells (black), 1 m grid")
    ax.set_xlabel("column (m, east)")
    ax.set_ylabel("row (m, south)")
    fig.tight_layout()
    fig.savefig(f"docs/figures/{name}_hazards.png", dpi=150)
    plt.close(fig)


def main() -> None:
    cfg = load_config("configs/default.yaml")
    limits, heli = cfg["traversability"], cfg["helicopter"]
    max_slope, max_step = limits["max_slope_deg"], limits["max_step_m"]
    print(f"Limits: slope > {max_slope} deg, step > {max_step} m, roughness > {limits['max_roughness_m']} m")

    for name in PATCHES:
        terrain = load_dem(load_config("configs/default.yaml", name)["terrain"]["dem_file"])
        slope = slope_deg(terrain.height, terrain.cell_m)
        rough = roughness_m(terrain.height, limits["window_cells"])
        step = step_height_m(terrain.height)
        raw = raw_step_m(terrain.height)

        median, p90, p99 = np.percentile(slope, [50, 90, 99])
        print(f"\n{name}: {terrain.shape[0]} x {terrain.shape[1]} cells")
        print(
            f"  slope median {median:.2f}, p90 {p90:.2f}, p99 {p99:.2f}, max {slope.max():.2f} deg; "
            f"> 15 deg {percent(slope > 15).strip()}; relief {np.ptp(terrain.height):.1f} m"
        )
        print(f"  slope alone              {percent(slope > max_slope)}")
        print(f"  raw step alone           {percent(raw > max_step)}")
        print(f"  step alone               {percent(step > max_step)}")
        for limit in ROUGHNESS_LIMITS:
            total = (slope > max_slope) | (rough > limit) | (step > max_step)
            print(f"  roughness > {limit:.2f} alone {percent(rough > limit)}   total hazard {percent(total)}")

        hazard = (slope > max_slope) | (rough > limits["max_roughness_m"]) | (step > max_step)
        save_figure(name, hazard)

        truth = Truth.from_terrain(terrain, limits, cfg["footprint"])
        foot = cfg["footprint"]
        print(
            f"  a hazard under the rover's body (closer than {foot['half_width_m']} m)   "
            f"{percent(truth.contact)}"
        )
        print(
            f"  no-go for the planner (closer than {foot['half_width_m'] + foot['safety_margin_m']:.2f} m) "
            f"       {percent(~np.isfinite(truth.cost))}"
        )
        print(
            f"  helicopter: safe landing pads {percent(safe_pads(truth, heli)).strip()} of cells "
            f"(slope <= {heli['max_landing_slope_deg']} deg, step <= {heli['max_landing_step_m']} m within "
            f"{heli['pad_radius_m']} m)"
        )


if __name__ == "__main__":
    main()
