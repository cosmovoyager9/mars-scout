"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

The rover plans once on its belief at the start (replanning comes in step 9). Each
simulation step it moves one cell (8-connected), senses the ground around it (true
heights replace the belief there), and a risk event is counted whenever it enters a
cell that is hazardous in the truth.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np

from marsscout.belief import Belief, Truth, reveal
from marsscout.planners import Cell, astar

Planner = Callable[[np.ndarray, Cell, Cell], list[Cell]]


@dataclass
class MissionResult:
    path: list[Cell] = field(default_factory=list)
    reached_goal: bool = False
    risk_events: int = 0

    @property
    def steps(self) -> int:
        return len(self.path) - 1


def to_cell(point_m: list[float], cell_m: float) -> Cell:
    return round(point_m[0] / cell_m), round(point_m[1] / cell_m)


def run_mission(truth: Truth, belief: Belief, mission_cfg: dict[str, Any], planner: Planner = astar) -> MissionResult:
    cell_m = truth.terrain.cell_m
    start = to_cell(mission_cfg["start_m"], cell_m)
    goal = to_cell(mission_cfg["goal_m"], cell_m)
    sensor_cells = mission_cfg["sensor_radius_m"] / cell_m

    result = MissionResult(path=[start])
    reveal(belief, truth, start, sensor_cells)
    plan = planner(belief.cost, start, goal)

    for cell in plan[1 : mission_cfg["max_steps"] + 1]:
        result.path.append(cell)
        if truth.hazard[cell]:
            result.risk_events += 1
        reveal(belief, truth, cell, sensor_cells)

    result.reached_goal = result.path[-1] == goal
    return result
