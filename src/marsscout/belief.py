"""Belief: what the team thinks the terrain is, and how unsure it is.

The prior is an orbital height map passed through the same traversability function as the
truth. Two sources:
  - the real CTX DEM of the patch (main prior; prepared by scripts/prepare_ctx_prior.py);
  - a simulated one (robustness check): true heights averaged over coarse blocks, smoothed to
    CTX's real resolution, plus smooth (correlated) and per-block height noise. All noise lives
    at the prior's own resolution: noise per 1 m cell would be read as roughness the orbiter
    never saw. It depends only on the truth terrain and a seed.
Neither depends on start, goal or routes, so every strategy gets the same prior.

Uncertainty runs from 0 (seen up close) to 1 (no information). Sensing (the rover's mast
cameras, or a helicopter scan along its flight path) copies the truth's heights into the belief
for the cells it sees. The rover sees a cell only if the straight line from its mast camera to
that ground is clear of terrain; the helicopter looks down and sees its whole strip. A cell's
cost and hazard need its neighbours' heights too (slope, roughness and step look two cells
around), so they become known, and its uncertainty 0, only once all of those have been seen.
They are copied from the truth, not recomputed from the belief's heights: the prior's height
errors would turn the seam between seen and unseen ground into a fake cliff.

Ground within the rover's sensing radius that it looked towards but could not see (behind a
crest, at the foot of a drop) is a shadow. Cells whose cost is unknown because of a shadow are
`hidden`. For planning they cost at least `hidden_cost`: finite, but more than known flat ground,
as Perseverance's navigation software prices ground it has not imaged (Abcouwer et al. 2020,
arXiv:2011.06022, sec. II-B; the value is ours). And the rover does not drive onto ground it
could not check: when its next step would put its body over hidden cells, they are blocked
(`block`) and count as hazards until somebody sees them: the rover from another side, or the
helicopter from above. (Our assumption; see docs/REPORT_NOTES.md.)

The planner's cost is the ground's cost plus the inflation of the hazards believed so far
(traversability.inflation): a newly found hazard also makes the ground around it no-go.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from numba import njit
from scipy.ndimage import gaussian_filter, map_coordinates, maximum_filter, minimum_filter, uniform_filter

from marsscout.terrain import Terrain, load_dem
from marsscout.traversability import clearance_m, inflation, slope_deg, traversability_maps

SUPPORT = 2  # a cell's slope, roughness and step are computed from heights up to this many cells away

@dataclass
class Truth:
    terrain: Terrain
    cost: np.ndarray  # what driving costs the planner: the ground's cost plus hazard inflation; inf = no-go
    hazard: np.ndarray  # the ground itself is over a limit
    ground: np.ndarray | None = None  # the ground's cost alone; None: the same array as cost (no inflation)
    contact: np.ndarray | None = None  # a hazard would be under the rover's body here; None: wherever cost is inf
    scoring: np.ndarray | None = None  # cost for pricing a driven route: as `cost`, but inf only where there is contact

    def __post_init__(self) -> None:
        if self.ground is None:
            self.ground = self.cost
        if self.contact is None:
            self.contact = ~np.isfinite(self.cost)
        if self.scoring is None:
            self.scoring = self.cost

    @classmethod
    def from_terrain(cls, terrain: Terrain, trav_cfg: dict[str, Any], footprint_cfg: dict[str, Any]) -> Truth:
        ground, hazard = traversability_maps(terrain, **trav_cfg)
        cost = ground + inflation(hazard, terrain.cell_m, **footprint_cfg)
        contact = clearance_m(hazard, terrain.cell_m) < footprint_cfg["half_width_m"]
        # Inside the tracking margin nothing is hit: such ground is priced like the innermost soft zone.
        scoring = np.where(np.isfinite(cost) | contact, cost, ground + footprint_cfg["soft_cost"])
        return cls(terrain, cost, hazard, ground, contact, scoring)


@dataclass
class Belief:
    terrain: Terrain
    uncertainty: np.ndarray
    cost: np.ndarray  # as in Truth: ground cost plus inflation of the hazards believed so far
    hazard: np.ndarray
    footprint: dict[str, Any] | None = None  # the rover's size for hazard inflation; None: no inflation
    ground: np.ndarray | None = None
    seen: np.ndarray | None = None  # cells whose height has been seen up close
    shadow: np.ndarray | None = None  # cells the rover looked towards but could not see, and nobody has seen since
    blocked: np.ndarray | None = None  # cells the rover will not drive onto; count as hazards
    keep_out: np.ndarray | None = None  # blocked cells that stay blocked when seen (the rover could not hold its route there)
    hidden_cost: float = 0.0  # least planning cost of a hidden cell (0: no raise)

    def __post_init__(self) -> None:
        if self.ground is None:
            self.ground = self.cost.copy()
        if self.seen is None:
            self.seen = np.zeros(self.cost.shape, dtype=bool)
        if self.shadow is None:
            self.shadow = np.zeros(self.cost.shape, dtype=bool)
        if self.blocked is None:
            self.blocked = np.zeros(self.cost.shape, dtype=bool)
        if self.keep_out is None:
            self.keep_out = np.zeros(self.cost.shape, dtype=bool)
        self.hidden = np.zeros(self.cost.shape, dtype=bool)  # cells whose cost is unknown because of a shadow
        self.extra = self.inflation_of(self.hazard)
        self.cost = self.ground + self.extra

    def inflation_of(self, hazard: np.ndarray) -> np.ndarray:
        """Extra cost around hazards: no-go on them, and with a footprint also where the rover's body would reach them."""
        if self.footprint is None:
            return np.where(hazard, np.inf, 0.0)
        return inflation(hazard, self.terrain.cell_m, **self.footprint)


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


def terrain_prior(terrain: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any], footprint_cfg: dict[str, Any] | None) -> Belief:
    """Belief from a prior height map: its own cost, hazard and starting uncertainty."""
    ground, hazard = traversability_maps(terrain, **trav_cfg)
    uncertainty = prior_uncertainty(terrain.height, terrain.cell_m, prior_cfg["uncertainty_mode"], trav_cfg["max_slope_deg"])
    return Belief(terrain, uncertainty, ground, hazard, footprint_cfg)


def make_prior(truth: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any], seed: int, footprint_cfg: dict[str, Any] | None = None) -> Belief:
    """Simulated orbital prior of the truth terrain."""
    rng = np.random.default_rng(seed)
    cell_m = truth.cell_m
    block = round(prior_cfg["block_m"] / cell_m)
    smooth_error = correlated_noise(truth.shape, prior_cfg["correlated_sigma_m"], prior_cfg["correlation_m"] / cell_m, rng)
    coarse = uniform_filter(block_means(truth.height, block), size=round(prior_cfg["smooth_m"] / prior_cfg["block_m"]), mode="nearest")
    coarse += prior_cfg["block_sigma_m"] * rng.standard_normal(coarse.shape)
    height = upsample(coarse, block, truth.shape) + smooth_error
    return terrain_prior(Terrain(height=height, cell_m=cell_m), prior_cfg, trav_cfg, footprint_cfg)


def prior_from_config(truth: Terrain, prior_cfg: dict[str, Any], trav_cfg: dict[str, Any], seed: int, footprint_cfg: dict[str, Any] | None = None) -> Belief:
    if prior_cfg["source"] == "ctx":
        return terrain_prior(load_dem(prior_cfg["ctx_file"], truth.cell_m), prior_cfg, trav_cfg, footprint_cfg)
    if prior_cfg["source"] == "simulated":
        return make_prior(truth, prior_cfg, trav_cfg, seed, footprint_cfg)
    raise ValueError(f"unknown prior source {prior_cfg['source']!r}")


@njit(cache=True)
def line_of_sight(height: np.ndarray, row: int, col: int, eye_m: float, radius_cells: float) -> np.ndarray:
    """Cells within the radius whose ground an eye `eye_m` above (row, col) can see: a square of side 2 * reach + 1.

    The sight line to a cell's ground is walked a cell at a time; ground standing above it on the way hides the cell.
    """
    rows, cols = height.shape
    reach = int(np.ceil(radius_cells))
    visible = np.zeros((2 * reach + 1, 2 * reach + 1), dtype=np.bool_)
    eye = height[row, col] + eye_m
    for d_row in range(-reach, reach + 1):
        for d_col in range(-reach, reach + 1):
            r, c = row + d_row, col + d_col
            if d_row * d_row + d_col * d_col > radius_cells * radius_cells or r < 0 or c < 0 or r >= rows or c >= cols:
                continue
            steps = max(abs(d_row), abs(d_col))
            clear = True
            for k in range(1, steps):
                share = k / steps
                on_the_way = height[int(np.floor(row + share * d_row + 0.5)), int(np.floor(col + share * d_col + 0.5))]
                if on_the_way > eye + share * (height[r, c] - eye) + 1e-9:
                    clear = False
                    break
            visible[d_row + reach, d_col + reach] = clear
    return visible


def grown(box: tuple[slice, slice], by: int, shape: tuple[int, int]) -> tuple[slice, slice]:
    return tuple(slice(max(0, s.start - by), min(n, s.stop + by)) for s, n in zip(box, shape))


def reveal(belief: Belief, truth: Truth, center: tuple[int, int], radius_cells: float, eye_m: float | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Look at the ground within radius_cells of center: from `eye_m` above it (line of sight), or from overhead (None).

    Returns the cells whose cost and hazard became known, and all cells whose planning cost changed
    (those, plus ground around newly found hazards), both as flat indices.
    """
    shape = truth.terrain.shape
    cols = shape[1]
    r0, c0 = center
    reach = int(np.ceil(radius_cells))
    box = (slice(max(0, r0 - reach), min(shape[0], r0 + reach + 1)), slice(max(0, c0 - reach), min(shape[1], c0 + reach + 1)))
    rr, cc = np.mgrid[box]
    visible = (rr - r0) ** 2 + (cc - c0) ** 2 <= radius_cells**2
    if eye_m is not None:
        in_range = visible
        visible = in_range & line_of_sight(truth.terrain.height, r0, c0, eye_m, radius_cells)[rr - r0 + reach, cc - c0 + reach]
        belief.shadow[box] |= in_range & ~visible
    belief.terrain.height[box][visible] = truth.terrain.height[box][visible]
    belief.seen[box] |= visible
    belief.shadow[box] &= ~belief.seen[box]

    # Cost and hazard become known where the cell and everything within SUPPORT cells of it has been seen.
    wide, wider = grown(box, SUPPORT, shape), grown(box, 2 * SUPPORT, shape)
    inner = (slice(wide[0].start - wider[0].start, wide[0].stop - wider[0].start), slice(wide[1].start - wider[1].start, wide[1].stop - wider[1].start))
    known = minimum_filter(belief.seen[wider], size=2 * SUPPORT + 1, mode="nearest")[inner] & (belief.uncertainty[wide] > 0.0)
    belief.ground[wide][known] = truth.ground[wide][known]
    belief.hazard[wide][known] = truth.hazard[wide][known]
    belief.uncertainty[wide][known] = 0.0

    belief.blocked[wide] &= ~known | belief.keep_out[wide]
    wide_rows, wide_cols = np.mgrid[wide]
    return wide_rows[known] * cols + wide_cols[known], np.union1d(wide_rows[known] * cols + wide_cols[known], refresh_cost(belief, wide))


def refresh_cost(belief: Belief, box: tuple[slice, slice]) -> np.ndarray:
    """Recompute the planning cost in and around a box whose hazards or blocked cells changed
    (their inflation reaches further than the box). Returns the cells whose cost changed, as flat indices."""
    shape = belief.cost.shape
    reach_m = 0.0 if belief.footprint is None else belief.footprint["turning_radius_m"] + belief.footprint.get("tracking_margin_m", 0.0)
    margin = 0 if belief.footprint is None else int(np.ceil(reach_m / belief.terrain.cell_m)) + 1
    area, around = grown(box, margin, shape), grown(box, max(2 * margin, margin + SUPPORT), shape)
    inner = (slice(area[0].start - around[0].start, area[0].stop - around[0].start), slice(area[1].start - around[1].start, area[1].stop - around[1].start))
    belief.extra[area] = belief.inflation_of(belief.hazard[around] | belief.blocked[around])[inner]
    belief.hidden[area] = maximum_filter(belief.shadow[around], size=2 * SUPPORT + 1, mode="constant")[inner] & (belief.uncertainty[area] > 0.0)
    cost = planning_cost(belief, area)
    changed = cost != belief.cost[area]
    belief.cost[area] = cost
    rows, cols = np.mgrid[area]
    return rows[changed] * shape[1] + cols[changed]


def planning_cost(belief: Belief, where: tuple[slice, slice] | np.ndarray) -> np.ndarray:
    """Ground cost plus inflation; hidden cells cost at least `hidden_cost`."""
    cost = belief.ground[where] + belief.extra[where]
    return np.where(belief.hidden[where], np.maximum(cost, belief.hidden_cost), cost)


def unchecked(belief: Belief, cell: tuple[int, int]) -> list[tuple[int, int]]:
    """Hidden cells under the rover's body at `cell` (the cell and its 8 neighbours) that are not blocked yet."""
    rows, cols = belief.cost.shape
    return [(r, c) for r in range(max(0, cell[0] - 1), min(rows, cell[0] + 2)) for c in range(max(0, cell[1] - 1), min(cols, cell[1] + 2))
            if belief.hidden[r, c] and not belief.blocked[r, c]]  # fmt: skip


def block(belief: Belief, cells: list[tuple[int, int]]) -> np.ndarray:
    """Mark cells as not to be driven onto: hidden ones until they are seen, known ones for good.
    Returns the cells whose planning cost changed."""
    rows, cols = np.array(cells).T
    belief.blocked[rows, cols] = True
    belief.keep_out[rows, cols] = belief.uncertainty[rows, cols] == 0.0
    return refresh_cost(belief, (slice(rows.min(), rows.max() + 1), slice(cols.min(), cols.max() + 1)))


def reveal_along(belief: Belief, truth: Truth, route: list[tuple[int, int]], radius_cells: float) -> tuple[np.ndarray, np.ndarray]:
    """Reveal a swath of the given half-width along straight legs between the route's cells (an aerial scan)."""
    looks = [reveal(belief, truth, route[0], radius_cells)]
    for a, b in zip(route, route[1:]):
        samples = int(np.ceil(np.hypot(b[0] - a[0], b[1] - a[1]) / (radius_cells / 2)))  # overlapping circles leave no gaps
        for t in np.arange(1, samples + 1) / max(samples, 1):
            center = (round(a[0] + t * (b[0] - a[0])), round(a[1] + t * (b[1] - a[1])))
            looks.append(reveal(belief, truth, center, radius_cells))
    known, changed = zip(*looks)
    return np.concatenate(known), np.unique(np.concatenate(changed))


class CostBias:
    """Corrects the prior's cost on unseen ground by what the robots have learned so far.

    The prior cannot see metre-scale roughness, so it believes ground is cheaper than it is,
    and a planner then prefers unseen ground over ground it has seen. Here every newly seen
    drivable cell adds one sample of (true cost - prior cost); their mean is added to the
    prior cost of all unseen cells. Only the robots' own observations are used. Hazards are
    not predicted: the estimate is the expected cost of drivable ground, before hazard inflation.
    """

    def __init__(self, belief: Belief) -> None:
        self.prior_cost = belief.ground.copy()
        self.total = 0.0
        self.count = 0
        self.applied = 0.0  # the offset currently in the belief

    def observe(self, belief: Belief, newly_seen: np.ndarray) -> None:
        gap = belief.ground.flat[newly_seen] - self.prior_cost.flat[newly_seen]
        gap = gap[np.isfinite(gap)]  # hazards (in the truth or the prior) carry no cost information
        self.total += float(gap.sum())
        self.count += gap.size

    def estimate(self) -> float:
        return self.total / self.count if self.count else 0.0

    def apply(self, belief: Belief) -> None:
        """Rewrite the cost of every unseen cell with the current estimate (never below 1, the planners' floor)."""
        self.applied = self.estimate()
        unseen = belief.uncertainty > 0.0
        belief.ground[unseen] = np.maximum(1.0, self.prior_cost[unseen] + self.applied)
        belief.cost[unseen] = planning_cost(belief, unseen)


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
