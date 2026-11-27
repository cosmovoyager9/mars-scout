"""Traversability: how hard and how dangerous each grid cell is for the rover.

Three terrain measurements per cell, each the same shape as the height map:
  - slope:     how tilted the ground is (degrees)
  - roughness: how bumpy the ground is after ignoring its overall tilt (metres)
  - step:      the biggest height jump to a neighbour that the slope around it doesn't explain (metres)

From them we build:
  - hazard: True where the ground itself is over a limit
  - cost:   driving cost per cell (1.0 = flat and smooth; inf = hazard)
The planner drives a rover, not a point, so it uses the cost with the hazards inflated
(`inflation`): no-go wherever a hazard would be under the rover, costlier close to that.
"""

from __future__ import annotations

import numpy as np
from scipy.ndimage import distance_transform_edt, uniform_filter

from marsscout.terrain import Terrain

NEIGHBOUR_OFFSETS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def slope_deg(height: np.ndarray, cell_m: float) -> np.ndarray:
    d_rows, d_cols = np.gradient(height, cell_m)
    return np.degrees(np.arctan(np.hypot(d_rows, d_cols)))


def roughness_m(height: np.ndarray, window_cells: int = 3) -> np.ndarray:
    """RMS deviation of heights from their local mean over a square window."""
    local_mean = uniform_filter(height, size=window_cells, mode="nearest")
    residual = height - local_mean
    mean_square = uniform_filter(residual**2, size=window_cells, mode="nearest")
    # The filter's running sums can leave tiny negative values where the true answer is 0.
    return np.sqrt(np.maximum(mean_square, 0.0))


def step_height_m(height: np.ndarray) -> np.ndarray:
    """Biggest height jump to any of the 8 neighbours that the slope on either side does not explain.

    NASA's 0.40 m step limit is a rock or ledge height. A raw 0.40 m difference between 1 m cells
    also occurs on plain 16-22 degree slopes, so each jump is compared with the slope just before
    it (from the cell behind) and just after it (beyond the neighbour), and the smaller mismatch
    counts. An even slope then reads 0, a ledge or a lone rock its full height.
    """
    rows, cols = height.shape
    padded = np.pad(height, 2, mode="reflect", reflect_type="odd")  # continues the slope past the border

    def shifted(d_row: int, d_col: int) -> np.ndarray:
        return padded[2 + d_row : 2 + d_row + rows, 2 + d_col : 2 + d_col + cols]

    step = np.zeros_like(height)
    for d_row, d_col in NEIGHBOUR_OFFSETS:
        jump = shifted(d_row, d_col) - height
        before = height - shifted(-d_row, -d_col)
        after = shifted(2 * d_row, 2 * d_col) - shifted(d_row, d_col)
        step = np.maximum(step, np.minimum(np.abs(jump - before), np.abs(jump - after)))
    return step


def hazard_mask(
    slope: np.ndarray,
    roughness: np.ndarray,
    step: np.ndarray,
    max_slope_deg: float,
    max_roughness_m: float,
    max_step_m: float,
) -> np.ndarray:
    """True where any measurement is strictly over its limit (exactly at the limit is safe)."""
    return (slope > max_slope_deg) | (roughness > max_roughness_m) | (step > max_step_m)


def limit_ratio(
    terrain: Terrain, max_slope_deg: float, max_roughness_m: float, max_step_m: float, window_cells: int = 3
) -> np.ndarray:
    """How close each cell is to a hazard limit: the largest of slope, roughness and step over its limit (> 1
    = hazard)."""
    slope = slope_deg(terrain.height, terrain.cell_m) / max_slope_deg
    roughness = roughness_m(terrain.height, window_cells) / max_roughness_m
    return np.maximum(np.maximum(slope, roughness), step_height_m(terrain.height) / max_step_m)


def cost_map(
    slope: np.ndarray,
    roughness: np.ndarray,
    hazard: np.ndarray,
    max_slope_deg: float,
    max_roughness_m: float,
) -> np.ndarray:
    """cost = 1 + slope / max_slope + roughness / max_roughness, and inf on hazards."""
    cost = 1.0 + slope / max_slope_deg + roughness / max_roughness_m
    cost[hazard] = np.inf
    return cost


def traversability_maps(
    terrain: Terrain,
    max_slope_deg: float,
    max_roughness_m: float,
    max_step_m: float,
    window_cells: int = 3,
) -> tuple[np.ndarray, np.ndarray]:
    """Return (cost, hazard) for a terrain."""
    slope = slope_deg(terrain.height, terrain.cell_m)
    roughness = roughness_m(terrain.height, window_cells)
    step = step_height_m(terrain.height)
    hazard = hazard_mask(slope, roughness, step, max_slope_deg, max_roughness_m, max_step_m)
    return cost_map(slope, roughness, hazard, max_slope_deg, max_roughness_m), hazard


def clearance_m(hazard: np.ndarray, cell_m: float) -> np.ndarray:
    """Distance from each cell's centre to the edge of the nearest hazard cell (0 on hazards)."""
    if not hazard.any():
        return np.full(hazard.shape, np.inf)
    return np.maximum(distance_transform_edt(~hazard) * cell_m - cell_m / 2, 0.0)


def inflation(
    hazard: np.ndarray,
    cell_m: float,
    half_width_m: float,
    turning_radius_m: float,
    soft_cost: float,
    safety_margin_m: float = 0.0,
) -> np.ndarray:
    """Extra cost that keeps the rover's body off hazards, in the two zones usual for robot cost maps.

    No-go (inf): a hazard closer than the rover's half-width would be under its wheels.
    Soft: from there out to the turning radius (the reach of its corners when it turns) the
    extra cost falls evenly from `soft_cost` to 0, so routes keep their distance when it is cheap to.
    Both zones are pushed out by a safety margin: a rover does not hold its line exactly.
    """
    clear = clearance_m(hazard, cell_m) - safety_margin_m
    extra = soft_cost * np.clip((turning_radius_m - clear) / (turning_radius_m - half_width_m), 0.0, 1.0)
    extra[clear < half_width_m] = np.inf
    return extra
