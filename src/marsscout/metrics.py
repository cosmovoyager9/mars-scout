"""Benchmark metrics, as defined in docs/REPORT_NOTES.md before any benchmark run.

Per mission (scored on the truth, which only the simulator sees):
  - wasted cost / length: the driven route against the best route on the true map, minus 1
  - risk exposure: metres driven on ground close to a hazard limit, but not over it
  - hazard entries: moves into a true hazard (a safety check, expected to be 0)
  - failure: the rover did not reach the goal
Across missions: paired differences between two settings on the same start/goal pairs,
with a bootstrap confidence interval.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from marsscout.belief import Truth
from marsscout.planners import Cell, path_cost

EXPOSURE_SHARES = {"1_2": 1 / 2, "2_3": 2 / 3, "5_6": 5 / 6}  # main threshold 2/3; the others are sensitivity


def move_lengths_m(path: list[Cell], cell_m: float) -> np.ndarray:
    """Length of each move along the path (one per cell after the first)."""
    return cell_m * np.hypot(*np.diff(np.array(path), axis=0).T) if len(path) > 1 else np.zeros(0)


def exposure_m(ratio: np.ndarray, path: list[Cell], share: float, cell_m: float) -> float:
    """Metres of moves into cells above `share` of a hazard limit that are not hazards (ratio from limit_ratio)."""
    rows, cols = np.array(path[1:], dtype=int).reshape(-1, 2).T
    entered = ratio[rows, cols]
    return float(move_lengths_m(path, cell_m)[(entered > share) & (entered <= 1.0)].sum())


def mission_metrics(truth: Truth, ratio: np.ndarray, path: list[Cell], goal: Cell, best_cost: float, best_length_m: float,
                    exclude_boxes: list[list[int]]) -> dict[str, Any]:
    cell_m = truth.terrain.cell_m
    rows, cols = np.array(path).T
    reached = path[-1] == goal
    cost = path_cost(truth.cost, path)  # inf if the route entered a true hazard
    length_m = float(move_lengths_m(path, cell_m).sum())
    metrics = {
        "failed": not reached,
        "hazard_entries": int(truth.hazard[rows[1:], cols[1:]].sum()),
        "true_cost": cost,
        "length_m": length_m,
        # Only a finished route can be compared with the best route between the same two points.
        "wasted_cost": cost / best_cost - 1 if reached else np.nan,
        "wasted_length": length_m / best_length_m - 1 if reached else np.nan,
        "in_excluded_box": any(((rows >= r0) & (rows < r1) & (cols >= c0) & (cols < c1)).any() for r0, r1, c0, c1 in exclude_boxes),
    }
    for name, share in EXPOSURE_SHARES.items():
        metrics[f"exposure_{name}_m"] = exposure_m(ratio, path, share, cell_m)
    return metrics


def paired_bootstrap(differences: np.ndarray, resamples: int = 10_000, seed: int = 2026) -> tuple[float, float, float]:
    """Mean of paired differences and its 95 % percentile bootstrap interval (pairs resampled with replacement)."""
    rng = np.random.default_rng(seed)
    means = differences[rng.integers(0, differences.size, size=(resamples, differences.size))].mean(axis=1)
    low, high = np.percentile(means, [2.5, 97.5])
    return float(differences.mean()), float(low), float(high)
