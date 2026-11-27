"""Benchmark set-up: the start/goal pairs every strategy and planner is run on.

Pairs are drawn on the true map with a fixed seed, by rules written down before any run
(docs/REPORT_NOTES.md): both ends on ground with no hazard nearby, a set distance apart,
connected by some hazard-free route, and outside any excluded box. The truth is used
only to place the missions, identically for every strategy.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy.ndimage import binary_erosion, label

from marsscout.belief import Belief, Truth
from marsscout.helicopter import disk
from marsscout.planners import Cell
from marsscout.terrain import Terrain


def allowed_ends(truth: Truth, bench_cfg: dict[str, Any]) -> np.ndarray:
    """Cells that may be a start or goal: no hazard within the clear radius, outside the excluded boxes."""
    allowed = binary_erosion(~truth.hazard, disk(bench_cfg["clear_radius_m"] / truth.terrain.cell_m))
    for row0, row1, col0, col1 in bench_cfg["exclude_boxes"]:
        allowed[row0:row1, col0:col1] = False
    return allowed


def sample_pairs(truth: Truth, bench_cfg: dict[str, Any]) -> list[tuple[Cell, Cell]]:
    rng = np.random.default_rng(bench_cfg["pairs_seed"])
    cell_m = truth.terrain.cell_m
    allowed = allowed_ends(truth, bench_cfg)
    region, _ = label(~truth.hazard, structure=np.ones((3, 3)))  # 8-connected, like the planners' moves

    pairs: list[tuple[Cell, Cell]] = []
    while len(pairs) < bench_cfg["pairs"]:
        start, goal = (tuple(int(v) for v in rng.integers(0, truth.terrain.shape)) for _ in range(2))
        apart_m = cell_m * math.dist(start, goal)
        if (allowed[start] and allowed[goal] and region[start] == region[goal]
                and bench_cfg["min_distance_m"] <= apart_m <= bench_cfg["max_distance_m"]):
            pairs.append((start, goal))
    return pairs


def fresh_copy(prior: Belief) -> Belief:
    """A mission changes its belief in place, so each one starts from its own copy of the prior."""
    terrain = Terrain(prior.terrain.height.copy(), prior.terrain.cell_m)
    return Belief(terrain, prior.uncertainty.copy(), prior.ground.copy(), prior.hazard.copy(), prior.footprint, seen=prior.seen.copy())


def load_pairs(path: str | Path) -> list[tuple[Cell, Cell]]:
    """Start/goal pairs kept in a file (configs/pairs/): the ones the first benchmark drew, so that every later run uses the same."""
    with open(path, newline="", encoding="utf-8") as f:
        return [((int(row["start_row"]), int(row["start_col"])), (int(row["goal_row"]), int(row["goal_col"]))) for row in csv.DictReader(f)]
