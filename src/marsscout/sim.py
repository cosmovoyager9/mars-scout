"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

Each simulation step the rover moves one cell (8-connected), senses the ground around
it (true heights replace the belief there), and a risk event is counted whenever it
enters a cell that is hazardous in the truth.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

from marsscout.belief import Belief, reveal
from marsscout.terrain import Terrain

Cell = tuple[int, int]
Planner = Callable[[Belief, Cell, Cell], list[Cell]]


@dataclass
class MissionResult:
    path: list[Cell] = field(default_factory=list)
    reached_goal: bool = False
    risk_events: int = 0

    @property
    def steps(self) -> int:
        return len(self.path) - 1


def straight_line(belief: Belief, start: Cell, goal: Cell) -> list[Cell]:
    """Cells on the straight line from start to goal; ignores the belief (placeholder until A*)."""
    n = max(abs(goal[0] - start[0]), abs(goal[1] - start[1]))
    rows = np.rint(np.linspace(start[0], goal[0], n + 1)).astype(int)
    cols = np.rint(np.linspace(start[1], goal[1], n + 1)).astype(int)
    return list(zip(rows.tolist(), cols.tolist()))


def to_cell(point_m: list[float], cell_m: float) -> Cell:
    return round(point_m[0] / cell_m), round(point_m[1] / cell_m)


def run_mission(
    truth: Terrain,
    truth_hazard: np.ndarray,
    belief: Belief,
    mission_cfg: dict[str, Any],
    trav_cfg: dict[str, Any],
    planner: Planner = straight_line,
) -> MissionResult:
    start = to_cell(mission_cfg["start_m"], truth.cell_m)
    goal = to_cell(mission_cfg["goal_m"], truth.cell_m)
    sensor_cells = mission_cfg["sensor_radius_m"] / truth.cell_m

    result = MissionResult(path=[start])
    reveal(belief, truth, start, sensor_cells, trav_cfg)
    plan = planner(belief, start, goal)

    for cell in plan[1 : mission_cfg["max_steps"] + 1]:
        result.path.append(cell)
        if truth_hazard[cell]:
            result.risk_events += 1
        reveal(belief, truth, cell, sensor_cells, trav_cfg)

    result.reached_goal = result.path[-1] == goal
    return result
