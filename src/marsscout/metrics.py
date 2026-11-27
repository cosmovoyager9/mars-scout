"""Benchmark metrics, as defined in docs/REPORT_NOTES.md.

Per mission (scored on the truth, which only the simulator sees), along the rover's track:
  - wasted cost / length: the driven route against the best route on the true map, minus 1
  - risk exposure: metres driven on ground close to a hazard limit, but not over it
  - hazard entries: steps that ended with a true hazard under the rover's body (closer than its
    half-width); centre hazard entries: with a hazard under its centre; margin entries: steps into
    the tracking margin around the no-go zone, where nothing is hit
  - failure: the rover did not reach the goal
Across missions: paired differences between two settings on the same start/goal pairs,
with a bootstrap confidence interval.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from marsscout.belief import Truth
from marsscout.planners import Cell, track_cost

EXPOSURE_SHARES = {"1_2": 1 / 2, "2_3": 2 / 3, "5_6": 5 / 6}  # main threshold 2/3; the others are sensitivity


def cells_of(track: np.ndarray) -> np.ndarray:
    return np.floor(np.asarray(track, dtype=float).reshape(-1, 2) + 0.5).astype(int)


def step_lengths_m(track: np.ndarray, cell_m: float) -> np.ndarray:
    """Length of each step along the track (one per point after the first)."""
    points = np.asarray(track, dtype=float).reshape(-1, 2)
    return cell_m * np.hypot(*np.diff(points, axis=0).T)


def exposure_m(ratio: np.ndarray, track: np.ndarray, share: float, cell_m: float) -> float:
    """Metres of steps onto cells above `share` of a hazard limit that are not hazards (ratio from limit_ratio)."""
    rows, cols = cells_of(track)[1:].T
    entered = ratio[rows, cols]
    return float(step_lengths_m(track, cell_m)[(entered > share) & (entered <= 1.0)].sum())


def mission_metrics(truth: Truth, ratio: np.ndarray, track: list[tuple[float, float]], goal: Cell, best_cost: float, best_length_m: float,
                    exclude_boxes: list[list[int]]) -> dict[str, Any]:
    cell_m = truth.terrain.cell_m
    points = np.asarray(track, dtype=float).reshape(-1, 2)
    rows, cols = cells_of(points).T
    reached = (rows[-1], cols[-1]) == tuple(goal)
    cost = float(track_cost(truth.scoring, points))  # inf if the rover's body went over a true hazard
    length_m = float(step_lengths_m(points, cell_m).sum())
    metrics = {
        "failed": not reached,
        "hazard_entries": int(truth.contact[rows[1:], cols[1:]].sum()),
        "margin_entries": int((~np.isfinite(truth.cost[rows[1:], cols[1:]]) & ~truth.contact[rows[1:], cols[1:]]).sum()),
        "centre_hazard_entries": int(truth.hazard[rows[1:], cols[1:]].sum()),
        "true_cost": cost,
        "length_m": length_m,
        # Only a finished route can be compared with the best route between the same two points.
        "wasted_cost": cost / best_cost - 1 if reached else np.nan,
        "wasted_length": length_m / best_length_m - 1 if reached else np.nan,
        "in_excluded_box": any(((rows >= r0) & (rows < r1) & (cols >= c0) & (cols < c1)).any() for r0, r1, c0, c1 in exclude_boxes),
    }
    for name, share in EXPOSURE_SHARES.items():
        metrics[f"exposure_{name}_m"] = exposure_m(ratio, points, share, cell_m)
    return metrics


def paired_bootstrap(differences: np.ndarray, resamples: int = 10_000, seed: int = 2026) -> tuple[float, float, float]:
    """Mean of paired differences and its 95 % percentile bootstrap interval (pairs resampled with replacement)."""
    rng = np.random.default_rng(seed)
    means = differences[rng.integers(0, differences.size, size=(resamples, differences.size))].mean(axis=1)
    low, high = np.percentile(means, [2.5, 97.5])
    return float(differences.mean()), float(low), float(high)
