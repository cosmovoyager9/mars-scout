"""Belief: what the team thinks the terrain is, and how unsure it is.

The prior is an orbital height map passed through the same traversability function as the
truth. Two sources:
  - the real CTX DEM of the patch (main prior; prepared by scripts/prepare_ctx_prior.py);
  - a simulated one (robustness check): true heights averaged over coarse blocks, smoothed to
    CTX's real resolution, plus smooth (correlated) and per-block height noise. All noise lives
    at the prior's own resolution: noise per 1 m cell would be read as roughness the orbiter
    never saw. It depends only on the truth terrain and a seed.
Neither depends on start, goal or routes, so every strategy gets the same prior.

Uncertainty runs from 0 (seen up close) to 1 (no information). Sensing a patch (the rover's
cameras around it, or a helicopter scan along its flight path) copies
the truth's heights, cost and hazard into the belief there and sets its uncertainty to 0.
Cost and hazard are copied, not recomputed from the belief's heights: the prior's height
errors would turn the seam between seen and unseen ground into a fake cliff.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates, uniform_filter

from marsscout.terrain import Terrain, load_dem
from marsscout.traversability import slope_deg, traversability_maps

@dataclass
class Truth:
    terrain: Terrain
    cost: np.ndarray
    hazard: np.ndarray

    @classmethod
    def from_terrain(cls, terrain: Terrain, trav_cfg: dict[str, Any]) -> Truth:
        return cls(terrain, *traversability_maps(terrain, **trav_cfg))


@dataclass
class Belief:
    terrain: Terrain
    uncertainty: np.ndarray
    cost: np.ndarray
    hazard: np.ndarray


def block_means(height: np.ndarray, block: int) -> np.ndarray:
    rows, cols = height.shape
    padded = np.pad(height, ((0, -rows % block), (0, -cols % block)), mode="edge")
    return padded.reshape(padded.shape[0] // block, block, padded.shape[1] // block, block).mean(axis=(1, 3))


def upsample(coarse: np.ndarray, block: int, shape: tuple[int, int]) -> np.ndarray:
    """Interpolate block values back to a full grid of the given shape."""
    # Fine cell centres measured in coarse cells, so each block value sits at its block's centre.
    fine_rows = (np.arange(shape[0]) + 0.5) / block - 0.5
    fine_cols = (np.arange(shape[1]) + 0.5) / block - 0.5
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


def terrain_prior(terrain: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any]) -> Belief:
    """Belief from a prior height map: its own cost, hazard and starting uncertainty."""
    cost, hazard = traversability_maps(terrain, **trav_cfg)
    uncertainty = prior_uncertainty(terrain.height, terrain.cell_m, prior_cfg["uncertainty_mode"], trav_cfg["max_slope_deg"])
    return Belief(terrain, uncertainty, cost, hazard)


def make_prior(truth: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any], seed: int) -> Belief:
    """Simulated orbital prior of the truth terrain."""
    rng = np.random.default_rng(seed)
    cell_m = truth.cell_m
    block = round(prior_cfg["block_m"] / cell_m)
    smooth_error = correlated_noise(truth.shape, prior_cfg["correlated_sigma_m"], prior_cfg["correlation_m"] / cell_m, rng)
    coarse = uniform_filter(block_means(truth.height, block), size=round(prior_cfg["smooth_m"] / prior_cfg["block_m"]), mode="nearest")
    coarse += prior_cfg["block_sigma_m"] * rng.standard_normal(coarse.shape)
    height = upsample(coarse, block, truth.shape) + smooth_error
    return terrain_prior(Terrain(height=height, cell_m=cell_m), prior_cfg, trav_cfg)


def prior_from_config(truth: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any], seed: int) -> Belief:
    if prior_cfg["source"] == "ctx":
        return terrain_prior(load_dem(prior_cfg["ctx_file"], truth.cell_m), prior_cfg, trav_cfg)
    if prior_cfg["source"] == "simulated":
        return make_prior(truth, prior_cfg, trav_cfg, seed)
    raise ValueError(f"unknown prior source {prior_cfg['source']!r}")


def reveal(belief: Belief, truth: Truth, center: tuple[int, int], radius_cells: float) -> np.ndarray:
    """Show the belief the truth within radius_cells of center; return the newly seen cells (flat indices).

    The copied cost and hazard were computed from true heights up to 2 cells beyond the
    radius (the size of the traversability windows), so the sensor sees slightly further.
    """
    rows, cols = truth.terrain.shape
    r0, c0 = center
    reach = int(np.ceil(radius_cells))
    box = (slice(max(0, r0 - reach), min(rows, r0 + reach + 1)), slice(max(0, c0 - reach), min(cols, c0 + reach + 1)))
    rr, cc = np.mgrid[box]
    seen = (rr - r0) ** 2 + (cc - c0) ** 2 <= radius_cells**2
    new = seen & (belief.uncertainty[box] > 0.0)

    belief.terrain.height[box][seen] = truth.terrain.height[box][seen]
    belief.cost[box][seen] = truth.cost[box][seen]
    belief.hazard[box][seen] = truth.hazard[box][seen]
    belief.uncertainty[box][seen] = 0.0
    return rr[new] * cols + cc[new]


def reveal_along(belief: Belief, truth: Truth, route: list[tuple[int, int]], radius_cells: float) -> np.ndarray:
    """Reveal a swath of the given half-width along straight legs between the route's cells (an aerial scan)."""
    new = [reveal(belief, truth, route[0], radius_cells)]
    for a, b in zip(route, route[1:]):
        samples = int(np.ceil(np.hypot(b[0] - a[0], b[1] - a[1]) / (radius_cells / 2)))  # overlapping circles leave no gaps
        for t in np.arange(1, samples + 1) / max(samples, 1):
            center = (round(a[0] + t * (b[0] - a[0])), round(a[1] + t * (b[1] - a[1])))
            new.append(reveal(belief, truth, center, radius_cells))
    return np.concatenate(new)


class CostBias:
    """Corrects the prior's cost on unseen ground by what the robots have learned so far.

    The prior cannot see metre-scale roughness, so it believes ground is cheaper than it is,
    and a planner then prefers unseen ground over ground it has seen. Here every newly seen
    drivable cell adds one sample of (true cost - prior cost); their mean is added to the
    prior cost of all unseen cells. Only the robots' own observations are used. Hazards are
    not predicted: the estimate is the expected cost of drivable ground.
    """

    def __init__(self, belief: Belief) -> None:
        self.prior_cost = belief.cost.copy()
        self.total = 0.0
        self.count = 0
        self.applied = 0.0  # the offset currently in the belief

    def observe(self, belief: Belief, newly_seen: np.ndarray) -> None:
        gap = belief.cost.flat[newly_seen] - self.prior_cost.flat[newly_seen]
        gap = gap[np.isfinite(gap)]  # hazards (in the truth or the prior) carry no cost information
        self.total += float(gap.sum())
        self.count += gap.size

    def estimate(self) -> float:
        return self.total / self.count if self.count else 0.0

    def apply(self, belief: Belief) -> None:
        """Rewrite the cost of every unseen cell with the current estimate (never below 1, the planners' floor)."""
        self.applied = self.estimate()
        unseen = belief.uncertainty > 0.0
        belief.cost[unseen] = np.maximum(1.0, self.prior_cost[unseen] + self.applied)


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
