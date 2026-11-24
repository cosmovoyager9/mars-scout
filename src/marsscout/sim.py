"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

Each simulation step the rover senses the ground around it (the truth replaces the
belief there), replans (always, or only once its route is blocked or has become costlier
than planned by more than `replan_cost_rise`), and moves one cell (8-connected). A risk event is counted whenever it enters a cell
that is hazardous in the truth.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

from marsscout.belief import Belief, Truth, reveal
from marsscout.planners import PLANNERS, Cell, path_cost


@dataclass
class MissionResult:
    path: list[Cell] = field(default_factory=list)
    reached_goal: bool = False
    risk_events: int = 0
    replans: int = 0  # planner calls after the first plan
    planning_s: float = 0.0  # wall time of all planner calls (for D* Lite: including its map updates)

    @property
    def steps(self) -> int:
        return len(self.path) - 1


def to_cell(point_m: list[float], cell_m: float) -> Cell:
    return round(point_m[0] / cell_m), round(point_m[1] / cell_m)


def run_mission(truth: Truth, belief: Belief, mission_cfg: dict[str, Any]) -> MissionResult:
    cell_m = truth.terrain.cell_m
    start = to_cell(mission_cfg["start_m"], cell_m)
    goal = to_cell(mission_cfg["goal_m"], cell_m)
    sensor_cells = mission_cfg["sensor_radius_m"] / cell_m

    planner = PLANNERS[mission_cfg["planner"]](belief.cost, goal)
    result = MissionResult(path=[start])
    plan: list[Cell] = []  # remaining route, starting at the rover's cell
    planned_cost = 0.0  # what the remaining route was believed to cost when it was planned

    while result.path[-1] != goal and result.steps < mission_cfg["max_steps"]:
        planner.update(reveal(belief, truth, result.path[-1], sensor_cells))
        believed_cost = path_cost(belief.cost, plan)
        if not plan or not math.isfinite(believed_cost) or believed_cost - planned_cost > mission_cfg["replan_cost_rise"]:
            tic = time.perf_counter()
            new_plan = planner.plan(result.path[-1])
            result.planning_s += time.perf_counter() - tic
            result.replans += bool(plan)
            plan = new_plan
            if not plan:
                break  # no route on the belief: stop rather than drive into a known hazard
            planned_cost = path_cost(belief.cost, plan)

        # The move just ahead is already sensed, so its cost is the same now as at planning time.
        planned_cost -= path_cost(belief.cost, plan[:2])
        plan = plan[1:]
        result.path.append(plan[0])
        if truth.hazard[plan[0]]:
            result.risk_events += 1

    result.reached_goal = result.path[-1] == goal
    return result
