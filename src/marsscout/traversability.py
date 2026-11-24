"""Traversability: how hard and how dangerous each grid cell is for the rover.

Three terrain measurements per cell, each the same shape as the height map:
  - slope:     how tilted the ground is (degrees)
  - roughness: how bumpy the ground is after ignoring its overall tilt (metres)
  - step:      the biggest height jump to a neighbour that the local tilt doesn't explain (metres)

From them we build the two maps the planner uses:
  - hazard: True where the rover must not drive (any measurement over its limit)
  - cost:   driving cost per cell (1.0 = flat and smooth; inf = hazard)
"""

from __future__ import annotations

import numpy as np
from scipy.ndimage import uniform_filter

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


def neighbour_slices(d_row: int, d_col: int, shape: tuple[int, int]) -> tuple[tuple[slice, slice], tuple[slice, slice]]:
    """Slices selecting every cell that has a neighbour at (d_row, d_col), and those neighbours."""
    rows, cols = shape
    cells = (slice(max(0, -d_row), rows - max(0, d_row)), slice(max(0, -d_col), cols - max(0, d_col)))
    neighbours = (slice(max(0, d_row), rows - max(0, -d_row)), slice(max(0, d_col), cols - max(0, -d_col)))
    return cells, neighbours


def local_tilt(height: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Rise per row and per column of the least-squares plane over each cell's 3 x 3 window.

    For offsets -1, 0, 1 the fit reduces to sum(offset * height) / 6.
    """
    rows, cols = height.shape
    padded = np.pad(height, 1, mode="edge")
    rise_per_row = np.zeros_like(height)
    rise_per_col = np.zeros_like(height)
    for d_row in (-1, 0, 1):
        for d_col in (-1, 0, 1):
            shifted = padded[1 + d_row : 1 + d_row + rows, 1 + d_col : 1 + d_col + cols]
            rise_per_row += d_row * shifted
            rise_per_col += d_col * shifted
    return rise_per_row / 6.0, rise_per_col / 6.0


def step_height_m(height: np.ndarray) -> np.ndarray:
    """Biggest height jump to any of the 8 neighbours after removing the local tilt.

    NASA's 0.40 m step limit is a rock height. A raw 0.40 m difference between 1 m cells
    also occurs on plain 16-22 degree slopes, so we subtract what the local plane predicts.
    """
    rise_per_row, rise_per_col = local_tilt(height)
    step = np.zeros_like(height)
    for d_row, d_col in NEIGHBOUR_OFFSETS:
        cells, neighbours = neighbour_slices(d_row, d_col, height.shape)
        jump = height[neighbours] - height[cells]
        predicted = d_row * rise_per_row[cells] + d_col * rise_per_col[cells]
        step[cells] = np.maximum(step[cells], np.abs(jump - predicted))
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


def limit_ratio(terrain: Terrain, max_slope_deg: float, max_roughness_m: float, max_step_m: float, window_cells: int = 3) -> np.ndarray:
    """How close each cell is to a hazard limit: the largest of slope, roughness and step over its limit (> 1 = hazard)."""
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
