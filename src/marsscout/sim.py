"""Mission loop: the rover follows a plan on the belief map while the simulator checks the truth.

Each simulation step the rover senses the ground around it (the truth replaces the
belief there), replans (always, or only once its route is blocked or has become costlier
than planned by more than `replan_cost_rise`), lets the helicopter scout if a strategy is set (a flight is instant on the rover's clock
and is followed by a replan), and moves one cell (8-connected). A risk event is counted whenever it enters a cell
that is hazardous in the truth.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from marsscout.belief import Belief, CostBias, Truth, reveal
from marsscout.planners import PLANNERS, Cell, path_cost
from marsscout.scouting import Scout


@dataclass
class MissionResult:
    path: list[Cell] = field(default_factory=list)
    reached_goal: bool = False
    risk_events: int = 0
    plans: int = 0  # planner calls, including the first
    planning_s: float = 0.0  # wall time of all planner calls (for D* Lite: including its map updates)
    flights: list[list[Cell]] = field(default_factory=list)  # per flight: take-off, target, landing
    flown_m: float = 0.0
    bias_updates: int = 0  # times the cost of unseen ground was re-estimated (bias-corrected planning only)

    @property
    def steps(self) -> int:
        return len(self.path) - 1

    @property
    def replans(self) -> int:
        return max(self.plans - 1, 0)


def to_cell(point_m: list[float], cell_m: float) -> Cell:
    return round(point_m[0] / cell_m), round(point_m[1] / cell_m)


def run_mission(truth: Truth, belief: Belief, cfg: dict[str, Any]) -> MissionResult:
    mission = cfg["mission"]
    cell_m = truth.terrain.cell_m
    start = to_cell(mission["start_m"], cell_m)
    goal = to_cell(mission["goal_m"], cell_m)
    sensor_cells = mission["sensor_radius_m"] / cell_m

    planner = PLANNERS[mission["planner"]](belief.cost, goal)
    scout = Scout(truth, start, cfg) if cfg["scouting"]["strategy"] != "none" else None
    bias = CostBias(belief) if mission["unseen_cost"] == "bias_corrected" else None
    result = MissionResult(path=[start])
    plan: list[Cell] = []  # remaining route, starting at the rover's cell
    planned_cost = 0.0  # what the remaining route was believed to cost when it was planned

    def learn(newly_seen: np.ndarray) -> None:
        """Pass newly seen cells to the planner; with bias correction, re-estimate unseen ground when it has drifted."""
        nonlocal planner, plan
        planner.update(newly_seen)
        if bias:
            bias.observe(belief, newly_seen)
            if abs(bias.estimate() - bias.applied) > mission["bias_tolerance"]:
                bias.apply(belief)
                result.bias_updates += 1
                planner = PLANNERS[mission["planner"]](belief.cost, goal)  # every unseen cell changed: start afresh
                plan = []

    def replan() -> bool:
        nonlocal plan, planned_cost
        tic = time.perf_counter()
        new_plan = planner.plan(result.path[-1])
        result.planning_s += time.perf_counter() - tic
        result.plans += 1
        plan = new_plan
        planned_cost = path_cost(belief.cost, plan)
        return bool(plan)

    while result.path[-1] != goal and result.steps < mission["max_steps"]:
        learn(reveal(belief, truth, result.path[-1], sensor_cells))
        believed_cost = path_cost(belief.cost, plan)
        stale = not plan or not math.isfinite(believed_cost) or believed_cost - planned_cost > mission["replan_cost_rise"]
        if stale and not replan():
            break  # no route on the belief: stop rather than drive into a known hazard

        if scout:
            scanned = scout.step(belief, plan)
            if scanned is not None:
                learn(scanned)
                if not replan():
                    break

        # The move just ahead is already sensed, so its cost is the same now as at planning time.
        planned_cost -= path_cost(belief.cost, plan[:2])
        plan = plan[1:]
        result.path.append(plan[0])
        if truth.hazard[plan[0]]:
            result.risk_events += 1

    result.reached_goal = result.path[-1] == goal
    if scout:
        result.flights, result.flown_m = scout.flights, scout.heli.flown_m
    return result
