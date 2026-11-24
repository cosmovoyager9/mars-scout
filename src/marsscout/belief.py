"""Belief: what the team thinks the terrain is, and how unsure it is.

The prior imitates an orbital DEM: true heights averaged over coarse blocks, plus
smooth (correlated) and per-cell height noise. It depends only on the truth terrain
and a seed, never on start, goal or routes, so every strategy gets the same prior.

Uncertainty runs from 0 (seen up close) to 1 (no information). Sensing a patch copies
true heights into the belief there, sets its uncertainty to 0, and recomputes cost
and hazard around it.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

from marsscout.terrain import Terrain
from marsscout.traversability import slope_deg, traversability_maps

# Height changes reach cost/hazard up to 2 cells away (roughness filters twice; step uses
# a 3 x 3 plane and then the neighbours), so local updates recompute a margin around the change.
INFLUENCE_CELLS = 2


@dataclass
class Belief:
    terrain: Terrain
    uncertainty: np.ndarray
    cost: np.ndarray
    hazard: np.ndarray


def block_average(height: np.ndarray, block: int) -> np.ndarray:
    """Average heights over block x block cells, then interpolate back to the full grid."""
    rows, cols = height.shape
    padded = np.pad(height, ((0, -rows % block), (0, -cols % block)), mode="edge")
    coarse = padded.reshape(padded.shape[0] // block, block, padded.shape[1] // block, block).mean(axis=(1, 3))
    # Fine cell centres measured in coarse cells, so each block mean sits at its block's centre.
    fine_rows = (np.arange(rows) + 0.5) / block - 0.5
    fine_cols = (np.arange(cols) + 0.5) / block - 0.5
    grid_rows, grid_cols = np.meshgrid(fine_rows, fine_cols, indexing="ij")
    return map_coordinates(coarse, [grid_rows, grid_cols], order=1, mode="nearest")


def correlated_noise(shape: tuple[int, int], sigma_m: float, length_cells: float, rng: np.random.Generator) -> np.ndarray:
    field = gaussian_filter(rng.standard_normal(shape), length_cells)
    return sigma_m * field / field.std()


def prior_uncertainty(prior_height: np.ndarray, cell_m: float, mode: str, max_slope_deg: float) -> np.ndarray:
    """uniform: 1 everywhere. terrain_aware: 0.5 on flat prior ground, rising to 1 at the slope limit."""
    if mode == "uniform":
        return np.ones_like(prior_height)
    if mode == "terrain_aware":
        steepness = np.clip(slope_deg(prior_height, cell_m) / max_slope_deg, 0.0, 1.0)
        return 0.5 + 0.5 * steepness
    raise ValueError(f"unknown uncertainty_mode {mode!r}")


def make_prior(truth: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any], seed: int) -> Belief:
    rng = np.random.default_rng(seed)
    cell_m = truth.cell_m
    height = block_average(truth.height, round(prior_cfg["block_m"] / cell_m))
    height += correlated_noise(truth.shape, prior_cfg["correlated_sigma_m"], prior_cfg["correlation_m"] / cell_m, rng)
    height += prior_cfg["cell_sigma_m"] * rng.standard_normal(truth.shape)

    terrain = Terrain(height=height, cell_m=cell_m)
    cost, hazard = traversability_maps(terrain, **trav_cfg)
    uncertainty = prior_uncertainty(height, cell_m, prior_cfg["uncertainty_mode"], trav_cfg["max_slope_deg"])
    return Belief(terrain, uncertainty, cost, hazard)


def reveal(belief: Belief, truth: Terrain, center: tuple[int, int], radius_cells: float, trav_cfg: dict[str, Any]) -> None:
    """Copy true heights within radius_cells of center into the belief and update cost/hazard there."""
    rows, cols = truth.shape
    r0, c0 = center
    reach = int(np.ceil(radius_cells))
    top, bottom = max(0, r0 - reach), min(rows, r0 + reach + 1)
    left, right = max(0, c0 - reach), min(cols, c0 + reach + 1)

    rr, cc = np.mgrid[top:bottom, left:right]
    seen = (rr - r0) ** 2 + (cc - c0) ** 2 <= radius_cells**2
    belief.terrain.height[top:bottom, left:right][seen] = truth.height[top:bottom, left:right][seen]
    belief.uncertainty[top:bottom, left:right][seen] = 0.0

    # Recompute on a window with twice the margin, keep only the inner part, so edge effects
    # of the window never reach the cells we write back.
    out = (slice(max(0, top - INFLUENCE_CELLS), min(rows, bottom + INFLUENCE_CELLS)),
           slice(max(0, left - INFLUENCE_CELLS), min(cols, right + INFLUENCE_CELLS)))
    win = (slice(max(0, top - 2 * INFLUENCE_CELLS), min(rows, bottom + 2 * INFLUENCE_CELLS)),
           slice(max(0, left - 2 * INFLUENCE_CELLS), min(cols, right + 2 * INFLUENCE_CELLS)))
    cost, hazard = traversability_maps(Terrain(belief.terrain.height[win], truth.cell_m), **trav_cfg)
    inner = (slice(out[0].start - win[0].start, out[0].stop - win[0].start),
             slice(out[1].start - win[1].start, out[1].stop - win[1].start))
    belief.cost[out] = cost[inner]
    belief.hazard[out] = hazard[inner]


def prior_error_rates(prior_hazard: np.ndarray, truth_hazard: np.ndarray) -> dict[str, float]:
    """missed: share of true hazards the prior calls safe. false: share of prior hazards that are safe."""
    true_count = np.count_nonzero(truth_hazard)
    prior_count = np.count_nonzero(prior_hazard)
    missed = np.count_nonzero(truth_hazard & ~prior_hazard)
    false = np.count_nonzero(prior_hazard & ~truth_hazard)
    return {
        "truth_hazard_pct": 100 * true_count / truth_hazard.size,
        "prior_hazard_pct": 100 * prior_count / prior_hazard.size,
        "missed_rate": missed / true_count if true_count else 0.0,
        "false_rate": false / prior_count if prior_count else 0.0,
    }
